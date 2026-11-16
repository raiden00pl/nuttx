/****************************************************************************
 * drivers/serial/netdev_console.c
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Licensed to the Apache Software Foundation (ASF) under one or more
 * contributor license agreements.  See the NOTICE file distributed with
 * this work for additional information regarding copyright ownership.  The
 * ASF licenses this file to you under the Apache License, Version 2.0 (the
 * "License"); you may not use this file except in compliance with the
 * License.  You may obtain a copy of the License at
 *
 *   http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS, WITHOUT
 * WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.  See the
 * License for the specific language governing permissions and limitations
 * under the License.
 *
 ****************************************************************************/

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <errno.h>
#include <debug.h>
#include <string.h>

#include <net/if.h>
#include <sys/types.h>
#include <sys/socket.h>
#include <nuttx/poll.h>
#include <netinet/in.h>

#include <nuttx/clock.h>
#include <nuttx/wqueue.h>
#include <nuttx/net/net.h>
#include <nuttx/serial/serial.h>

#ifdef CONFIG_NET_CAN
#  include <nuttx/can.h>
#  ifdef CONFIG_NET_CAN_ISOTP
#    include <nuttx/can/isotp.h>
#  endif
#endif

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Requests to the console work, see netdev_console_request() */

#define NETDEV_CONSOLE_OPEN (1 << 0) /* Open the socket */
#define NETDEV_CONSOLE_RX   (1 << 1) /* Receive into the RX buffer */
#define NETDEV_CONSOLE_TX   (1 << 2) /* Send the TX DMA window */

/* Delay before a failed send is retried, e.g. while the network is down */

#define NETDEV_CONSOLE_RETRY SEC2TICK(1)

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct netdev_consol_s
{
  struct uart_dev_s dev;
  struct socket     psock;
  uint16_t          rxdgram_off;
  uint16_t          rxdgram_len;
  uint8_t           rxdgram[CONFIG_CONSOLE_NETDEV_RXBUFSIZE];
  bool              rxint;
  bool              sockopen; /* Socket open, used by the work only */
  bool              busy;     /* The work is running */
  bool              txretry;  /* A failed send is retried later */
  uint8_t           pending;  /* NETDEV_CONSOLE_* requests */
  struct pollfd_s   fds;
  struct work_s     work;
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

#ifdef CONFIG_NET_UDP
static int  netdev_console_udp_init(FAR struct uart_dev_s *dev);
#endif
#ifdef CONFIG_NET_CAN
static int  netdev_console_can_init(FAR struct uart_dev_s *dev);
#endif

static int  netdev_console_setup(FAR struct uart_dev_s *dev);
static void netdev_console_shutdown(FAR struct uart_dev_s *dev);
static int  netdev_console_attach(FAR struct uart_dev_s *dev);
static void netdev_console_detach(FAR struct uart_dev_s *dev);
static void netdev_console_rxint(FAR struct uart_dev_s *dev, bool enable);
#ifdef CONFIG_SERIAL_IFLOWCONTROL
static bool netdev_console_rxflowcontrol(FAR struct uart_dev_s *dev,
                                         unsigned int nbuffered,
                                         bool upper);
#endif
static void netdev_console_dmasend(FAR struct uart_dev_s *dev);
static void netdev_console_dmareceive(FAR struct uart_dev_s *dev);
static void netdev_console_dmarxfree(FAR struct uart_dev_s *dev);
static void netdev_console_dmatxavail(FAR struct uart_dev_s *dev);
static void netdev_console_work(FAR void *arg);
static void netdev_console_send(FAR struct uart_dev_s *dev, int ch);
static void netdev_console_txint(FAR struct uart_dev_s *dev, bool enable);
static bool netdev_console_txready(FAR struct uart_dev_s *dev);
static bool netdev_console_txempty(FAR struct uart_dev_s *dev);
static void netdev_console_poll(FAR struct pollfd_s *fds);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static char g_netdev_console_rxbuf[CONFIG_CONSOLE_NETDEV_RXBUFSIZE];
static char g_netdev_console_txbuf[CONFIG_CONSOLE_NETDEV_TXBUFSIZE];

static const struct uart_ops_s g_netdev_console_ops =
{
  .setup         = netdev_console_setup,
  .shutdown      = netdev_console_shutdown,
  .attach        = netdev_console_attach,
  .detach        = netdev_console_detach,
  .rxint         = netdev_console_rxint,
#ifdef CONFIG_SERIAL_IFLOWCONTROL
  .rxflowcontrol = netdev_console_rxflowcontrol,
#endif
  .dmasend       = netdev_console_dmasend,
  .dmareceive    = netdev_console_dmareceive,
  .dmarxfree     = netdev_console_dmarxfree,
  .dmatxavail    = netdev_console_dmatxavail,
  .send          = netdev_console_send,
  .txint         = netdev_console_txint,
  .txready       = netdev_console_txready,
  .txempty       = netdev_console_txempty,
};

static struct netdev_consol_s g_netdev_console =
{
  .dev =
  {
    .ops = &g_netdev_console_ops,
    .xmit =
    {
      .size   = CONFIG_CONSOLE_NETDEV_TXBUFSIZE,
      .buffer = g_netdev_console_txbuf,
    },
    .recv =
    {
      .size   = CONFIG_CONSOLE_NETDEV_RXBUFSIZE,
      .buffer = g_netdev_console_rxbuf,
    },
    .isconsole = true
  },
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

#ifdef CONFIG_CONSOLE_NETDEV_UDP
/****************************************************************************
 * Name: netdev_console_udp_init
 ****************************************************************************/

static int netdev_console_udp_init(FAR struct uart_dev_s *dev)
{
  FAR struct netdev_consol_s *priv = (FAR struct netdev_consol_s *)dev;
  struct sockaddr_in          addr;
  int                         ret;

  /* Initialize UDP socket for CONSOLE TX/RX */

  ret = psock_socket(PF_INET, SOCK_DGRAM, 0, &priv->psock);
  if (ret < 0)
    {
      nerr("ERROR: Failed to create a socket: %d\n", ret);
      return ret;
    }

  /* Bind with source socket */

  addr.sin_family = AF_INET;
  addr.sin_addr.s_addr = htonl(CONFIG_CONSOLE_NETDEV_IPADDR);
  addr.sin_port = htons(CONFIG_CONSOLE_NETDEV_PORT);

  ret = psock_connect(&priv->psock, (FAR struct sockaddr *)&addr,
                      sizeof(addr));
  if (ret < 0)
    {
      psock_close(&priv->psock);
      nerr("ERROR: Failed to connect socket: %d\n", ret);
      return ret;
    }

  return OK;
}
#endif

#ifdef CONFIG_CONSOLE_NETDEV_CAN
/****************************************************************************
 * Name: netdev_console_can_init
 ****************************************************************************/

static int netdev_console_can_init(FAR struct uart_dev_s *dev)
{
  FAR struct netdev_consol_s  *priv = (FAR struct netdev_consol_s *)dev;
#ifdef CONFIG_NET_CAN_CANFD
  struct can_isotp_ll_options  ll;
#endif
  struct sockaddr_can          addr;
  int                          ret;

  ret = psock_socket(PF_CAN, SOCK_DGRAM, CAN_ISOTP, &priv->psock);
  if (ret < 0)
    {
      nerr("ERROR: Failed to create ISO-TP socket: %d\n", ret);
      return ret;
    }

  memset(&addr, 0, sizeof(addr));
  addr.can_family        = AF_CAN;
#ifdef CONFIG_NETDEV_IFINDEX
  addr.can_ifindex       = if_nametoindex(CONFIG_CONSOLE_NETDEV_INTF);
#else
  addr.can_ifindex       = 0;
#endif
  addr.can_addr.tp.tx_id = CONFIG_CONSOLE_NETDEV_PORT;
  addr.can_addr.tp.rx_id = CONFIG_CONSOLE_NETDEV_PORT + 1;

  ret = psock_bind(&priv->psock, (FAR struct sockaddr *)&addr,
                   sizeof(addr));
  if (ret < 0)
    {
      psock_close(&priv->psock);
      nerr("ERROR: Failed to bind ISO-TP socket: %d\n", ret);
      return ret;
    }

#ifdef CONFIG_NET_CAN_CANFD
  /* Always use CAN FD if enabled */

  ll.mtu      = CANFD_MTU;
  ll.tx_dl    = CANFD_MAX_DLEN;
  ll.tx_flags = 0;

  psock_setsockopt(&priv->psock, SOL_CAN_ISOTP, CAN_ISOTP_LL_OPTS, &ll,
                   sizeof(ll));
#endif

  return OK;
}
#endif

/****************************************************************************
 * Name: netdev_console_setup
 ****************************************************************************/

static int netdev_console_setup(FAR struct uart_dev_s *dev)
{
  return OK;
}

/****************************************************************************
 * Name: netdev_console_shutdown
 ****************************************************************************/

static void netdev_console_shutdown(FAR struct uart_dev_s *dev)
{
}

/****************************************************************************
 * Name: netdev_console_request
 *
 * Description:
 *   Request socket work.  Called with the serial lock held.  The work runs
 *   one instance at a time: a request made while it runs is picked up by
 *   the running instance before it ends.  Queueing replaces a delayed
 *   retry, which then runs at once.
 *
 ****************************************************************************/

static void netdev_console_request(FAR struct netdev_consol_s *priv,
                                   uint8_t request)
{
  priv->pending |= request;
  if (!priv->busy)
    {
      work_queue(LPWORK, &priv->work, netdev_console_work, priv, 0);
    }
}

/****************************************************************************
 * Name: netdev_console_open
 ****************************************************************************/

static void netdev_console_open(FAR struct netdev_consol_s *priv)
{
  FAR struct uart_dev_s *dev = &priv->dev;
  int ret = -EINVAL;

  priv->rxdgram_off = 0;
  priv->rxdgram_len = 0;

#ifdef CONFIG_CONSOLE_NETDEV_CAN
  ret = netdev_console_can_init(dev);
  if (ret < 0)
#endif
    {
#ifdef CONFIG_CONSOLE_NETDEV_UDP
      ret = netdev_console_udp_init(dev);
#endif
    }

  if (ret < 0)
    {
      return;
    }

  /* Register the poll callback so that received data and free send space
   * wake us up on demand.  POLLOUT is set up here and then reported only
   * while a send waits for space, see netdev_console_txsend().
   */

  priv->fds.arg    = priv;
  priv->fds.events = POLLIN | POLLOUT;
  priv->fds.cb     = netdev_console_poll;
  ret = psock_poll(&priv->psock, &priv->fds, true);
  priv->fds.events = POLLIN;
  if (ret < 0)
    {
      psock_close(&priv->psock);
      nerr("ERROR: Failed to setup socket poll: %d\n", ret);
      return;
    }

  priv->sockopen = true;
}

/****************************************************************************
 * Name: netdev_console_attach
 *
 * Description:
 *   Called with the serial lock held, so the socket is opened by the work.
 *
 ****************************************************************************/

static int netdev_console_attach(FAR struct uart_dev_s *dev)
{
  netdev_console_request((FAR struct netdev_consol_s *)dev,
                         NETDEV_CONSOLE_OPEN);
  return OK;
}

/****************************************************************************
 * Name: netdev_console_detach
 *
 * Description:
 *   The socket is kept open.  Closing it waits until the data already
 *   queued is sent, which may need the work queue of the network driver,
 *   and the work must not wait.
 *
 ****************************************************************************/

static void netdev_console_detach(FAR struct uart_dev_s *dev)
{
}

/****************************************************************************
 * Name: netdev_console_rxint
 ****************************************************************************/

static void netdev_console_rxint(FAR struct uart_dev_s *dev, bool enable)
{
  FAR struct netdev_consol_s *priv = (FAR struct netdev_consol_s *)dev;

  priv->rxint = enable;
}

#ifdef CONFIG_SERIAL_IFLOWCONTROL
/****************************************************************************
 * Name: netdev_console_rxflowcontrol
 ****************************************************************************/

static bool netdev_console_rxflowcontrol(FAR struct uart_dev_s *dev,
                                         unsigned int nbuffered, bool upper)
{
  return false;
}
#endif

/****************************************************************************
 * Name: netdev_console_txsend
 *
 * Description:
 *   Send the TX DMA window set up by uart_xmitchars_dma() and complete the
 *   transfer under the serial lock, as a DMA completion interrupt would do.
 *   The send does not wait: on failure the window stays pending and the
 *   send is retried after a delay.  If the socket has no space, it is
 *   retried as soon as the socket reports POLLOUT.  A UDP socket reports
 *   POLLOUT only from polls of the device that it sent through, so the
 *   delay also covers a socket that has not sent yet.
 *
 * Returned Value:
 *   True if the send failed and must be retried.
 *
 ****************************************************************************/

static bool netdev_console_txsend(FAR struct netdev_consol_s *priv)
{
  FAR struct uart_dev_s *dev = &priv->dev;
  irqstate_t             flags;
  ssize_t                ret;

  if (dev->dmatx.length == 0)
    {
      return false;
    }

  if (!priv->sockopen)
    {
      /* Without a socket the data cannot be sent, drop it */

      ret = dev->dmatx.length;
    }
  else
    {
      /* Ask for POLLOUT before the send, so that space freed after the
       * send failed is not missed.
       */

      priv->fds.events |= POLLOUT;
      ret = psock_send(&priv->psock, dev->dmatx.buffer, dev->dmatx.length,
                       MSG_DONTWAIT);
      if (ret == -EAGAIN)
        {
          return true;
        }

      priv->fds.events &= ~POLLOUT;
      if (ret < 0)
        {
          nerr("ERROR: Failed to send: %zd\n", ret);
          return true;
        }
    }

  flags = uart_spinlock(dev, true);
  dev->dmatx.nbytes = ret;
  uart_xmitchars_done(dev);

  /* Continue with the data that is still buffered */

  if (ret > 0)
    {
      uart_xmitchars_dma(dev);
    }

  uart_spinunlock(dev, true, flags);
  return false;
}

/****************************************************************************
 * Name: netdev_console_rxrecv
 *
 * Description:
 *   Receive datagrams into the staging buffer without the serial lock and
 *   without waiting, then move them to the RX ring buffer under the serial
 *   lock through uart_recvchars_dma().
 *
 ****************************************************************************/

static void netdev_console_rxrecv(FAR struct netdev_consol_s *priv)
{
  FAR struct uart_dev_s *dev = &priv->dev;
  irqstate_t             flags;
  ssize_t                ret;

  while (priv->sockopen)
    {
      /* Console expects a continuous byte stream.  UDP/ISO-TP recv returns
       * one datagram, and any bytes that do not fit in the RX ring buffer
       * are lost.  Keep one datagram here and drain it over multiple DMA
       * windows.
       */

      if (priv->rxdgram_off >= priv->rxdgram_len)
        {
          ret = psock_recv(&priv->psock, priv->rxdgram,
                           sizeof(priv->rxdgram), MSG_DONTWAIT);
          if (ret <= 0)
            {
              return;
            }

          priv->rxdgram_off = 0;
          priv->rxdgram_len = ret;
        }

      flags = uart_spinlock(dev, true);
      uart_recvchars_dma(dev);
      uart_spinunlock(dev, true, flags);

      /* The RX ring buffer is full, the next dmarxfree() continues */

      if (priv->rxdgram_off < priv->rxdgram_len)
        {
          return;
        }
    }
}

/****************************************************************************
 * Name: netdev_console_work
 *
 * Description:
 *   Do the socket I/O requested with netdev_console_request().  The serial
 *   upper half calls the lower half with the serial lock held, and the
 *   socket calls may sleep, so they run here.  Nothing here waits for
 *   other work, because the network driver may run on this work queue.
 *
 *   A work structure can be queued again while its callback runs, and then
 *   run on another worker thread at the same time.  The busy flag keeps the
 *   socket I/O in one instance.
 *
 ****************************************************************************/

static void netdev_console_work(FAR void *arg)
{
  FAR struct netdev_consol_s *priv = arg;
  FAR struct uart_dev_s      *dev  = &priv->dev;
  irqstate_t                  flags;
  uint8_t                     pending;
  bool                        retry = false;

  flags = uart_spinlock(dev, true);
  if (priv->busy)
    {
      uart_spinunlock(dev, true, flags);
      return;
    }

  priv->busy = true;
  if (priv->txretry)
    {
      priv->txretry  = false;
      priv->pending |= NETDEV_CONSOLE_TX;
    }

  while ((pending = priv->pending) != 0)
    {
      priv->pending = 0;
      uart_spinunlock(dev, true, flags);

      if ((pending & NETDEV_CONSOLE_OPEN) != 0 && !priv->sockopen)
        {
          netdev_console_open(priv);
        }

      if ((pending & NETDEV_CONSOLE_RX) != 0)
        {
          netdev_console_rxrecv(priv);
        }

      if ((pending & NETDEV_CONSOLE_TX) != 0)
        {
          retry = netdev_console_txsend(priv);
        }

      flags = uart_spinlock(dev, true);
    }

  if (retry)
    {
      priv->txretry = true;
      work_queue(LPWORK, &priv->work, netdev_console_work, priv,
                 NETDEV_CONSOLE_RETRY);
    }

  priv->busy = false;
  uart_spinunlock(dev, true, flags);
}

/****************************************************************************
 * Name: netdev_console_dmasend
 ****************************************************************************/

static void netdev_console_dmasend(FAR struct uart_dev_s *dev)
{
  netdev_console_request((FAR struct netdev_consol_s *)dev,
                         NETDEV_CONSOLE_TX);
}

/****************************************************************************
 * Name: netdev_console_dmareceive
 *
 * Description:
 *   Copy the staged datagram into the RX DMA window.  Called with the
 *   serial lock held from netdev_console_rxrecv() only.
 *
 ****************************************************************************/

static void netdev_console_dmareceive(FAR struct uart_dev_s *dev)
{
  FAR struct netdev_consol_s *priv = (FAR struct netdev_consol_s *)dev;
  uint16_t                    copylen;
  uint16_t                    first;
  uint16_t                    second;

  copylen = dev->dmarx.length + dev->dmarx.nlength;
  if (copylen > priv->rxdgram_len - priv->rxdgram_off)
    {
      copylen = priv->rxdgram_len - priv->rxdgram_off;
    }

  /* First DMA segment */

  first = copylen > dev->dmarx.length ? dev->dmarx.length : copylen;
  memcpy(dev->dmarx.buffer, &priv->rxdgram[priv->rxdgram_off], first);

  /* Second DMA segment */

  second = copylen - first;
  if (second > 0 && dev->dmarx.nbuffer != NULL)
    {
      memcpy(dev->dmarx.nbuffer, &priv->rxdgram[priv->rxdgram_off + first],
             second);
    }

  priv->rxdgram_off += copylen;
  if (priv->rxdgram_off >= priv->rxdgram_len)
    {
      priv->rxdgram_off = 0;
      priv->rxdgram_len = 0;
    }

  dev->dmarx.nbytes = copylen;
  uart_recvchars_done(dev);
}

/****************************************************************************
 * Name: netdev_console_dmarxfree
 *
 * Description:
 *   Called with the serial lock held.  Defer the socket receive to the
 *   work queue.
 *
 ****************************************************************************/

static void netdev_console_dmarxfree(FAR struct uart_dev_s *dev)
{
  netdev_console_request((FAR struct netdev_consol_s *)dev,
                         NETDEV_CONSOLE_RX);
}

/****************************************************************************
 * Name: netdev_console_dmatxavail
 *
 * Description:
 *   Called with the serial lock held.  Start a TX DMA window unless one is
 *   already in flight.
 *
 ****************************************************************************/

static void netdev_console_dmatxavail(FAR struct uart_dev_s *dev)
{
  if (dev->dmatx.length == 0)
    {
      uart_xmitchars_dma(dev);
    }
}

/****************************************************************************
 * Name: netdev_console_send
 ****************************************************************************/

static void netdev_console_send(FAR struct uart_dev_s *dev, int ch)
{
  FAR struct netdev_consol_s *priv = (FAR struct netdev_consol_s *)dev;
  char                        tmp  = ch;

  psock_send(&priv->psock, &tmp, 1, 0);
}

/****************************************************************************
 * Name: netdev_console_txint
 ****************************************************************************/

static void netdev_console_txint(FAR struct uart_dev_s *dev, bool enable)
{
}

/****************************************************************************
 * Name: netdev_console_txready
 ****************************************************************************/

static bool netdev_console_txready(FAR struct uart_dev_s *dev)
{
  return true;
}

/****************************************************************************
 * Name: netdev_console_txempty
 ****************************************************************************/

static bool netdev_console_txempty(FAR struct uart_dev_s *dev)
{
  return true;
}

/****************************************************************************
 * Name: netdev_console_poll
 *
 * Description:
 *   Socket poll callback.  Invoked by the network stack when the console
 *   socket becomes readable, or writable while a send waits for space.
 *
 ****************************************************************************/

static void netdev_console_poll(FAR struct pollfd_s *fds)
{
  FAR struct netdev_consol_s *priv = fds->arg;
  FAR struct uart_dev_s      *dev  = &priv->dev;
  pollevent_t                 revents;
  irqstate_t                  flags;

  revents      = fds->revents;
  fds->revents = 0;

  if ((revents & POLLOUT) != 0)
    {
      flags = uart_spinlock(dev, true);
      netdev_console_request(priv, NETDEV_CONSOLE_TX);
      uart_spinunlock(dev, true, flags);
    }

  if ((revents & POLLIN) != 0 && priv->rxint)
    {
      /* Do not pull here.  This callback runs inside the network RX
       * path before the datagram is buffered to the socket read-ahead.
       * Queue the RX work instead: its psock_recv() takes the connection
       * lock, which the RX path holds until the datagram is buffered, so
       * it sees the data even if no reader is waiting.  That lets the
       * serial upper half see special characters such as Ctrl-C without a
       * pending read().
       */

      flags = uart_spinlock(dev, true);
      netdev_console_request(priv, NETDEV_CONSOLE_RX);
      uart_spinunlock(dev, true, flags);

      uart_datareceived(dev);
    }
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: netdev_console_init
 *
 * Description:
 *   Register a NETDEV console channel
 *
 * Input Parameters:
 *   dev - The lower half device driver structure to be registered.
 *
 * Returned Value:
 *   Zero on success. A negated errno value is returned on a failure.
 *
 ****************************************************************************/

int netdev_console_init(void)
{
  /* Register as console */

  return uart_register("/dev/console", &g_netdev_console.dev);
}
