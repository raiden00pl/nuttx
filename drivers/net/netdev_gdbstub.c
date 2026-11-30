/****************************************************************************
 * drivers/net/netdev_gdbstub.c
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
#include <poll.h>
#include <string.h>
#include <sys/param.h>
#include <sys/socket.h>
#include <netinet/in.h>

#include <nuttx/clock.h>
#include <nuttx/debug.h>
#include <nuttx/gdbstub.h>
#include <nuttx/irq.h>
#include <nuttx/net/net.h>
#include <nuttx/net/netdev_gdbstub.h>
#include <nuttx/net/netpoll.h>
#include <nuttx/nuttx.h>
#include <nuttx/panic_notifier.h>
#include <nuttx/kthread.h>
#include <nuttx/semaphore.h>
#include <nuttx/signal.h>
#include <nuttx/syslog/syslog.h>

/****************************************************************************
 * Pre-processor definitions
 ****************************************************************************/

/* Interval between link state checks while waiting for the interface to
 * become ready at boot.
 */

#define NETDEV_GDBSTUB_LINK_POLL_MSEC  10

/* Size of the datagram buffers */

#define NETDEV_GDBSTUB_BUFSIZE         512

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct netdev_gdbstub_s
{
  FAR struct gdb_state_s        *state;
  FAR struct netdev_lowerhalf_s *dev;
  struct netpoll_s               np;

  /* The gdbstub reads and writes a byte stream, netpoll moves datagrams */

  uint8_t                        rxbuf[NETDEV_GDBSTUB_BUFSIZE];
  size_t                         rxlen;
  size_t                         rxpos;
  char                           txbuf[NETDEV_GDBSTUB_BUFSIZE];
  size_t                         txlen;

#if CONFIG_GDBSTUB_NETDEV_PANIC_TIMEOUT != 0
  struct notifier_block          nb;
#endif

#if defined(CONFIG_GDBSTUB_NETDEV_AUTO_ATTACH) || \
    defined(CONFIG_GDBSTUB_NETDEV_WAIT_CONNECT)
  sem_t                          sem;     /* Wakes the stub thread */
#endif

#ifdef CONFIG_GDBSTUB_NETDEV_AUTO_ATTACH
  /* Doorbell socket: it only tells us that GDB sent something while the
   * stub was not running; all debug-session I/O goes through netpoll.
   */

  struct socket                  psock;
  struct pollfd_s                fds;
#endif
};

/****************************************************************************
 * Private Data
 ****************************************************************************/

static struct netdev_gdbstub_s g_netdev_gdbstub;

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: netdev_gdbstub_flush
 *
 * Description:
 *   Send the buffered bytes as one datagram.  The device has no interrupts
 *   while the stub runs, so reclaim the TX descriptors when it is busy.
 *
 ****************************************************************************/

static int netdev_gdbstub_flush(FAR struct netdev_gdbstub_s *gdbstub)
{
  FAR struct netdev_lowerhalf_s *dev = gdbstub->dev;
  int ret;

  if (gdbstub->txlen == 0)
    {
      return OK;
    }

  do
    {
      ret = netpoll_udp_send(&gdbstub->np, gdbstub->txbuf, gdbstub->txlen);
      if (ret == -EBUSY)
        {
          dev->ops->txpoll(dev);
        }
    }
  while (ret == -EBUSY);

  gdbstub->txlen = 0;
  return ret;
}

/****************************************************************************
 * Name: netdev_gdbstub_recv
 *
 * Description:
 *   This is gdbstub receive char function.  It waits for a datagram when
 *   the buffered one is used up.
 *
 ****************************************************************************/

static ssize_t netdev_gdbstub_recv(FAR void *priv, FAR void *buf, size_t len)
{
  FAR struct netdev_gdbstub_s *gdbstub = priv;
  ssize_t ret;

  while (gdbstub->rxpos >= gdbstub->rxlen)
    {
      ret = netpoll_udp_recv(&gdbstub->np, gdbstub->rxbuf,
                             sizeof(gdbstub->rxbuf));
      if (ret < 0)
        {
          return ret;
        }

      gdbstub->rxlen = ret;
      gdbstub->rxpos = 0;
    }

  len = MIN(len, gdbstub->rxlen - gdbstub->rxpos);
  memcpy(buf, &gdbstub->rxbuf[gdbstub->rxpos], len);
  gdbstub->rxpos += len;
  return len;
}

/****************************************************************************
 * Name: netdev_gdbstub_send
 *
 * Description:
 *   This is gdbstub send char function.  The bytes are buffered until the
 *   end of a packet ("#xx") or of a lone acknowledge.
 *
 ****************************************************************************/

static ssize_t netdev_gdbstub_send(FAR void *priv, FAR const char *buf,
                                   size_t len)
{
  FAR struct netdev_gdbstub_s *gdbstub = priv;
  size_t i;
  int ret;

  for (i = 0; i < len; i++)
    {
      gdbstub->txbuf[gdbstub->txlen++] = buf[i];

      if (gdbstub->txlen == sizeof(gdbstub->txbuf) ||
          (gdbstub->txlen >= 3 &&
           gdbstub->txbuf[gdbstub->txlen - 3] == '#') ||
          (gdbstub->txlen == 1 &&
           (buf[i] == '+' || buf[i] == '-')))
        {
          ret = netdev_gdbstub_flush(gdbstub);
          if (ret < 0)
            {
              return ret;
            }
        }
    }

  return len;
}

/****************************************************************************
 * Name: netdev_gdbstub_enter
 *
 * Description:
 *   Run the GDB command loop from the stub thread.  The device is locked
 *   and interrupts are disabled, so netpoll owns the device RX/TX path and
 *   never races the network stack.
 *
 ****************************************************************************/

#if defined(CONFIG_GDBSTUB_NETDEV_AUTO_ATTACH) || \
    defined(CONFIG_GDBSTUB_NETDEV_WAIT_CONNECT)
static int netdev_gdbstub_enter(FAR struct netdev_gdbstub_s *gdbstub,
                                int stopreason)
{
  FAR struct net_driver_s *netdev = &gdbstub->dev->netdev;
  irqstate_t flags;
  int ret;

  if (!IFF_IS_RUNNING(netdev->d_flags))
    {
      return -ENODEV;
    }

  netdev_lock(netdev);
  flags = up_irq_save();

  gdbstub->rxlen = 0;
  gdbstub->rxpos = 0;
  gdbstub->txlen = 0;
  ret = gdb_process(gdbstub->state, stopreason, NULL);

  up_irq_restore(flags);
  netdev_unlock(netdev);
  return ret;
}
#endif

#ifdef CONFIG_GDBSTUB_NETDEV_AUTO_ATTACH
/****************************************************************************
 * Name: netdev_gdbstub_poll
 *
 * Description:
 *   Poll callback of the doorbell socket.  It only wakes the stub thread,
 *   it runs in the network RX path with the connection locked.
 *
 ****************************************************************************/

static void netdev_gdbstub_poll(FAR struct pollfd_s *fds)
{
  FAR struct netdev_gdbstub_s *gdbstub = fds->arg;

  if ((fds->revents & POLLIN) != 0)
    {
      nxsem_post(&gdbstub->sem);
    }

  fds->revents = 0;
}

/****************************************************************************
 * Name: netdev_gdbstub_attach
 *
 * Description:
 *   Open a kernel doorbell socket on the gdbstub port so that GDB can
 *   attach to the running system at any time.
 *
 ****************************************************************************/

static int netdev_gdbstub_attach(FAR struct netdev_gdbstub_s *gdbstub)
{
  struct sockaddr_in addr;
  int ret;

  ret = psock_socket(AF_INET, SOCK_DGRAM, 0, &gdbstub->psock);
  if (ret < 0)
    {
      return ret;
    }

  memset(&addr, 0, sizeof(addr));
  addr.sin_family      = AF_INET;
  addr.sin_port        = htons(CONFIG_GDBSTUB_NETDEV_PORT);
  addr.sin_addr.s_addr = htonl(INADDR_ANY);

  ret = psock_bind(&gdbstub->psock,
                   (FAR struct sockaddr *)&addr, sizeof(addr));
  if (ret < 0)
    {
      goto errout;
    }

  gdbstub->fds.arg    = gdbstub;
  gdbstub->fds.events = POLLIN;
  gdbstub->fds.cb     = netdev_gdbstub_poll;

  ret = psock_poll(&gdbstub->psock, &gdbstub->fds, true);
  if (ret < 0)
    {
      goto errout;
    }

  return OK;

errout:
  psock_close(&gdbstub->psock);
  return ret;
}
#endif /* CONFIG_GDBSTUB_NETDEV_AUTO_ATTACH */

/****************************************************************************
 * Name: netdev_gdbstub_thread
 *
 * Description:
 *   Run the debug sessions on an own stack.  With WAIT_CONNECT the first
 *   session starts as soon as the interface is running; with AUTO_ATTACH
 *   each one starts when the doorbell socket gets data.
 *
 ****************************************************************************/

#if defined(CONFIG_GDBSTUB_NETDEV_AUTO_ATTACH) || \
    defined(CONFIG_GDBSTUB_NETDEV_WAIT_CONNECT)
static int netdev_gdbstub_thread(int argc, FAR char *argv[])
{
  FAR struct netdev_gdbstub_s *gdbstub = &g_netdev_gdbstub;
#ifdef CONFIG_GDBSTUB_NETDEV_AUTO_ATTACH
  char buf[16];
#endif

#ifdef CONFIG_GDBSTUB_NETDEV_WAIT_CONNECT
  while (!IFF_IS_RUNNING(gdbstub->dev->netdev.d_flags))
    {
      nxsched_usleep(NETDEV_GDBSTUB_LINK_POLL_MSEC * 1000);
    }

  _alert("gdbstub: waiting for GDB on %s port %d\n",
         gdbstub->dev->netdev.d_ifname, CONFIG_GDBSTUB_NETDEV_PORT);
  netdev_gdbstub_enter(gdbstub, GDB_STOPREASON_NONE);
#endif

  for (; ; )
    {
      nxsem_wait_uninterruptible(&gdbstub->sem);

#ifdef CONFIG_GDBSTUB_NETDEV_AUTO_ATTACH
      /* The doorbell only woke us; drop what it buffered, GDB resends it */

      while (psock_recvfrom(&gdbstub->psock, buf, sizeof(buf),
                            MSG_DONTWAIT, NULL, NULL) > 0);

      netdev_gdbstub_enter(gdbstub, GDB_STOPREASON_CTRLC);
#endif
    }

  return OK;
}
#endif

/****************************************************************************
 * Name: netdev_gdbstub_panic_callback
 *
 * Description:
 *   Enter the GDB stub on panic and wait for GDB.
 *
 ****************************************************************************/

#if CONFIG_GDBSTUB_NETDEV_PANIC_TIMEOUT != 0
static int netdev_gdbstub_panic_callback(FAR struct notifier_block *nb,
                                         unsigned long action,
                                         FAR void *data)
{
  FAR struct netdev_gdbstub_s *gdbstub =
    container_of(nb, struct netdev_gdbstub_s, nb);

  if (action != PANIC_KERNEL_FINAL ||
      !IFF_IS_RUNNING(gdbstub->dev->netdev.d_flags))
    {
      return 0;
    }

  _alert("Enter panic gdbstub mode, connect GDB to %s UDP port %d\n",
         gdbstub->dev->netdev.d_ifname, CONFIG_GDBSTUB_NETDEV_PORT);
  syslog_flush();

  gdbstub->rxlen = 0;
  gdbstub->rxpos = 0;
  gdbstub->txlen = 0;
  gdb_process(gdbstub->state, GDB_STOPREASON_NONE, NULL);
  return 0;
}
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: netdev_gdbstub_init
 *
 * Description:
 *   Register a NETDEV gdbstub channel
 *
 * Input Parameters:
 *   dev - The lower half device driver structure to be registered.
 *
 * Returned Value:
 *   Zero on success. A negated errno value is returned on a failure.
 *
 ****************************************************************************/

int netdev_gdbstub_init(FAR struct netdev_lowerhalf_s *dev)
{
  FAR struct netdev_gdbstub_s *gdbstub = &g_netdev_gdbstub;
  int ret;
  struct gdb_state_init_s init =
    {
      0
    };

  /* Init runs on every ifup, set up only once */

  if (gdbstub->state != NULL)
    {
      return OK;
    }

  gdbstub->dev = dev;

  ret = netpoll_udp_init(&gdbstub->np, dev, CONFIG_GDBSTUB_NETDEV_PORT,
                         0, 0, NULL);
  if (ret < 0)
    {
      return ret;
    }

  init.send = netdev_gdbstub_send;
  init.recv = netdev_gdbstub_recv;
  init.priv = gdbstub;

  gdbstub->state = gdb_state_init(&init);
  if (gdbstub->state == NULL)
    {
      return -ENOMEM;
    }

#if CONFIG_GDBSTUB_NETDEV_PANIC_TIMEOUT != 0
  gdbstub->nb.notifier_call = netdev_gdbstub_panic_callback;
  panic_notifier_chain_register(&gdbstub->nb);
#endif

#if defined(CONFIG_GDBSTUB_NETDEV_AUTO_ATTACH) || \
    defined(CONFIG_GDBSTUB_NETDEV_WAIT_CONNECT)
  nxsem_init(&gdbstub->sem, 0, 0);
#endif

#ifdef CONFIG_GDBSTUB_NETDEV_AUTO_ATTACH
  ret = netdev_gdbstub_attach(gdbstub);
  if (ret < 0)
    {
      nerr("ERROR: gdbstub auto attach failed: %d\n", ret);
      return ret;
    }
#endif

#if defined(CONFIG_GDBSTUB_NETDEV_AUTO_ATTACH) || \
    defined(CONFIG_GDBSTUB_NETDEV_WAIT_CONNECT)
  ret = kthread_create("gdbstub", CONFIG_GDBSTUB_NETDEV_PRIORITY,
                       CONFIG_GDBSTUB_NETDEV_STACKSIZE,
                       netdev_gdbstub_thread, NULL);
  if (ret < 0)
    {
      return ret;
    }
#endif

  return OK;
}
