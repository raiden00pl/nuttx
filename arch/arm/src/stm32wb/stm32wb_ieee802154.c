/****************************************************************************
 * arch/arm/src/stm32wb/stm32wb_ieee802154.c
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

#include <assert.h>
#include <errno.h>
#include <stdint.h>
#include <string.h>
#include <sys/param.h>

#include <nuttx/clock.h>
#include <nuttx/debug.h>
#include <nuttx/irq.h>
#include <nuttx/mm/iob.h>
#include <nuttx/mutex.h>
#include <nuttx/queue.h>
#include <nuttx/semaphore.h>
#include <nuttx/wqueue.h>
#include <nuttx/wireless/ieee802154/ieee802154_mac.h>
#include <nuttx/wireless/ieee802154/mac802154.h>

#include "stm32wb_mbox.h"
#include "stm32wb_mbox_shci.h"
#include "stm32wb_ieee802154.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* CPU2 MAC command opcodes */

#define STM32_I8_OPCODE(id)           ((0x3f << 9) | (0x280 + (id)))

/* CPU1 to CPU2 MAC messages */

#define STM32_I8_ASSOCIATE_REQ        0x00
#define STM32_I8_ASSOCIATE_RES        0x01
#define STM32_I8_DISASSOCIATE_REQ     0x02
#define STM32_I8_GET_REQ              0x03
#define STM32_I8_RESET_REQ            0x06
#define STM32_I8_RX_ENABLE_REQ        0x07
#define STM32_I8_SCAN_REQ             0x08
#define STM32_I8_SET_REQ              0x09
#define STM32_I8_START_REQ            0x0a
#define STM32_I8_SYNC_REQ             0x0b
#define STM32_I8_POLL_REQ             0x0c
#define STM32_I8_DATA_REQ             0x10
#define STM32_I8_PURGE_REQ            0x11

/* CPU2 to CPU1 MAC messages */

#define STM32_I8_ASSOCIATE_CNF        0x00
#define STM32_I8_DISASSOCIATE_CNF     0x01
#define STM32_I8_GET_CNF              0x02
#define STM32_I8_RESET_CNF            0x04
#define STM32_I8_RX_ENABLE_CNF        0x05
#define STM32_I8_SCAN_CNF             0x06
#define STM32_I8_SET_CNF              0x07
#define STM32_I8_START_CNF            0x08
#define STM32_I8_POLL_CNF             0x09
#define STM32_I8_DATA_CNF             0x0d
#define STM32_I8_PURGE_CNF            0x0e
#define STM32_I8_ASSOCIATE_IND        0x0f
#define STM32_I8_DISASSOCIATE_IND     0x10
#define STM32_I8_BEACON_NOTIFY_IND    0x11
#define STM32_I8_COMM_STATUS_IND      0x12
#define STM32_I8_ORPHAN_IND           0x14
#define STM32_I8_SYNC_LOSS_IND        0x15
#define STM32_I8_DATA_IND             0x17

#define STM32_I8_NO_CNF               0xffff

/* PIB attribute identifiers */

#define STM32_I8_PHY_CURRENT_CHANNEL  0x00
#define STM32_I8_PHY_TRANSMIT_POWER   0x02
#define STM32_I8_ASSOCIATION_PERMIT   0x41
#define STM32_I8_AUTO_REQUEST         0x42
#define STM32_I8_BEACON_ORDER         0x47
#define STM32_I8_BSN                  0x49
#define STM32_I8_COORD_EXTENDED_ADDR  0x4a
#define STM32_I8_COORD_SHORT_ADDR     0x4b
#define STM32_I8_DSN                  0x4c
#define STM32_I8_MAX_CSMA_BACKOFFS    0x4e
#define STM32_I8_MIN_BE               0x4f
#define STM32_I8_PAN_ID               0x50
#define STM32_I8_PROMISCUOUS_MODE     0x51
#define STM32_I8_RX_ON_WHEN_IDLE      0x52
#define STM32_I8_SHORT_ADDRESS        0x53
#define STM32_I8_SUPERFRAME_ORDER     0x54
#define STM32_I8_TRANSACTION_PERSIST  0x55
#define STM32_I8_MAX_BE               0x57
#define STM32_I8_MAX_FRAME_RETRIES    0x59
#define STM32_I8_RESPONSE_WAIT_TIME   0x5a
#define STM32_I8_EXTENDED_ADDRESS     0x6f

/* Number of descriptors/results carried by the CPU2 messages */

#define STM32_I8_NPANDESC             6
#define STM32_I8_NEDRESULTS           16
#define STM32_I8_NPENDADDR            7

/* Timeouts */

#define STM32_I8_READY_TIMEOUT        MSEC2TICK(5000)
#define STM32_I8_CNF_TIMEOUT          MSEC2TICK(1000)

/* Largest synchronous confirm: get confirm followed by the value */

#define STM32_I8_CNF_SIZE             (8 + STM32_MBOX_MACATTR_SIZE)

#define STM32_I8_GETU16(p)            ((uint16_t)(p)[0] | \
                                       ((uint16_t)(p)[1] << 8))
#define STM32_I8_GETU32(p)            ((uint32_t)STM32_I8_GETU16(p) | \
                                       ((uint32_t)STM32_I8_GETU16(&(p)[2]) \
                                        << 16))

/* 2.4 GHz O-QPSK PHY */

#define STM32_I8_SYMBOL_DURATION_PS   16000000
#define STM32_I8_FCS_LEN              2

/****************************************************************************
 * Private Types
 ****************************************************************************/

/* CPU2 MAC message parameters, laid out as the CPU2 firmware expects */

begin_packed_struct struct stm32_i8_addr_s
{
  uint8_t addr[8];                 /* Short (2 bytes) or extended address */
} end_packed_struct;

begin_packed_struct struct stm32_i8_pandesc_s
{
  uint8_t panid[2];
  uint8_t coord_addr_mode;
  uint8_t chan;
  struct stm32_i8_addr_s coord_addr;
  uint8_t chpage;
  uint8_t gts_permit;
  uint8_t sfspec[2];
  uint8_t timestamp[4];
  uint8_t lqi;
  uint8_t sec_level;
  uint8_t pad[2];
} end_packed_struct;

begin_packed_struct struct stm32_i8_assoc_req_s
{
  uint8_t chan;
  uint8_t chpage;
  uint8_t coord_addr_mode;
  uint8_t capinfo;
  uint8_t coord_panid[2];
  uint8_t sec_level;
  uint8_t key_id_mode;
  uint8_t key_source[8];
  struct stm32_i8_addr_s coord_addr;
  uint8_t key_index;
} end_packed_struct;

begin_packed_struct struct stm32_i8_disassoc_req_s
{
  uint8_t dev_addr_mode;
  uint8_t dev_panid[2];
  uint8_t reason;
  struct stm32_i8_addr_s dev_addr;
  uint8_t tx_indirect;
  uint8_t sec_level;
  uint8_t key_id_mode;
  uint8_t key_index;
  uint8_t key_source[8];
} end_packed_struct;

begin_packed_struct struct stm32_i8_get_req_s
{
  uint8_t attr;
  uint8_t pad[3];
} end_packed_struct;

begin_packed_struct struct stm32_i8_reset_req_s
{
  uint8_t set_default_pib;
  uint8_t pad[3];
} end_packed_struct;

begin_packed_struct struct stm32_i8_rxenable_req_s
{
  uint8_t defer_permit;
  uint8_t ranging_rx_control;
  uint8_t pad[2];
  uint8_t rxon_time[4];
  uint8_t rxon_dur[4];
} end_packed_struct;

begin_packed_struct struct stm32_i8_scan_req_s
{
  uint8_t type;
  uint8_t duration;
  uint8_t chpage;
  uint8_t sec_level;
  uint8_t channels[4];
  uint8_t key_source[8];
  uint8_t key_id_mode;
  uint8_t key_index;
  uint8_t pad[2];
} end_packed_struct;

begin_packed_struct struct stm32_i8_set_req_s
{
  uint32_t value;                  /* CPU2 address of the value */
  uint8_t attr;
  uint8_t pad[3];
} end_packed_struct;

begin_packed_struct struct stm32_i8_start_req_s
{
  uint8_t panid[2];
  uint8_t chan;
  uint8_t chpage;
  uint8_t starttime[4];
  uint8_t beacon_order;
  uint8_t sf_order;
  uint8_t pancoord;
  uint8_t battlifeext;
  uint8_t coordrealign;
  uint8_t realign_sec_level;
  uint8_t realign_key_id_mode;
  uint8_t realign_key_index;
  uint8_t realign_key_source[8];
  uint8_t beacon_sec_level;
  uint8_t beacon_key_id_mode;
  uint8_t beacon_key_index;
  uint8_t beacon_key_source[8];
} end_packed_struct;

begin_packed_struct struct stm32_i8_sync_req_s
{
  uint8_t chan;
  uint8_t chpage;
  uint8_t track_beacon;
  uint8_t pad;
} end_packed_struct;

begin_packed_struct struct stm32_i8_poll_req_s
{
  uint8_t coord_addr_mode;
  uint8_t sec_level;
  uint8_t key_id_mode;
  uint8_t key_index;
  struct stm32_i8_addr_s coord_addr;
  uint8_t key_source[8];
  uint8_t coord_panid[2];
  uint8_t pad[2];
} end_packed_struct;

begin_packed_struct struct stm32_i8_data_req_s
{
  uint32_t msdu;                   /* CPU2 address of the MSDU */
  uint8_t src_addr_mode;
  uint8_t dst_addr_mode;
  uint8_t dst_panid[2];
  struct stm32_i8_addr_s dst_addr;
  uint8_t msdu_len;
  uint8_t msdu_handle;
  uint8_t ack_tx;
  uint8_t gts_tx;
  uint8_t indirect_tx;
  uint8_t sec_level;
  uint8_t key_id_mode;
  uint8_t key_index;
  uint8_t key_source[8];
  uint8_t uwbprf;
  uint8_t ranging;
  uint8_t uwb_presym_rep;
  uint8_t data_rate;
} end_packed_struct;

begin_packed_struct struct stm32_i8_purge_req_s
{
  uint8_t msdu_handle;
  uint8_t pad[3];
} end_packed_struct;

begin_packed_struct struct stm32_i8_assoc_res_s
{
  uint8_t dev_addr[8];
  uint8_t assoc_saddr[2];
  uint8_t status;
  uint8_t sec_level;
  uint8_t key_source[8];
  uint8_t key_id_mode;
  uint8_t key_index;
  uint8_t pad[2];
} end_packed_struct;

begin_packed_struct struct stm32_i8_assoc_cnf_s
{
  uint8_t saddr[2];
  uint8_t status;
  uint8_t sec_level;
  uint8_t key_source[8];
  uint8_t key_id_mode;
  uint8_t key_index;
  uint8_t pad[2];
} end_packed_struct;

begin_packed_struct struct stm32_i8_disassoc_cnf_s
{
  uint8_t status;
  uint8_t dev_addr_mode;
  uint8_t dev_panid[2];
  struct stm32_i8_addr_s dev_addr;
} end_packed_struct;

begin_packed_struct struct stm32_i8_get_cnf_s
{
  uint32_t value;                  /* CPU2 address of the value */
  uint8_t status;
  uint8_t attr;
  uint8_t len;
  uint8_t pad;
} end_packed_struct;

begin_packed_struct struct stm32_i8_scan_cnf_s
{
  uint8_t status;
  uint8_t type;
  uint8_t chpage;
  uint8_t unscanned[4];
  uint8_t nresults;
  uint8_t edlist[STM32_I8_NEDRESULTS];
  struct stm32_i8_pandesc_s pandescs[STM32_I8_NPANDESC];
  uint8_t detected_category;
  uint8_t uwb_edlist[STM32_I8_NEDRESULTS];
} end_packed_struct;

begin_packed_struct struct stm32_i8_data_cnf_s
{
  uint8_t msdu_handle;
  uint8_t timestamp[4];
  uint8_t ranging_received;
  uint8_t status;
  uint8_t pad1;
  uint32_t ranging_counter_start;
  uint32_t ranging_counter_stop;
  uint32_t ranging_tracking_interval;
  uint32_t ranging_offset;
  uint8_t ranging_fom;
  uint8_t pad2[3];
} end_packed_struct;

begin_packed_struct struct stm32_i8_purge_cnf_s
{
  uint8_t msdu_handle;
  uint8_t status;
  uint8_t pad[2];
} end_packed_struct;

begin_packed_struct struct stm32_i8_assoc_ind_s
{
  uint8_t dev_addr[8];
  uint8_t capinfo;
  uint8_t sec_level;
  uint8_t key_id_mode;
  uint8_t key_index;
  uint8_t key_source[8];
} end_packed_struct;

begin_packed_struct struct stm32_i8_disassoc_ind_s
{
  uint8_t dev_addr[8];
  uint8_t reason;
  uint8_t sec_level;
  uint8_t key_id_mode;
  uint8_t key_index;
  uint8_t key_source[8];
} end_packed_struct;

begin_packed_struct struct stm32_i8_beacon_ind_s
{
  uint32_t sdu;                    /* CPU2 address of the beacon payload */
  struct stm32_i8_pandesc_s pandesc;
  struct stm32_i8_addr_s pendaddr[STM32_I8_NPENDADDR];
  uint8_t bsn;
  uint8_t pendaddr_spec;
  uint8_t sdu_len;
  uint8_t pad;
} end_packed_struct;

begin_packed_struct struct stm32_i8_commstatus_ind_s
{
  uint8_t panid[2];
  uint8_t src_addr_mode;
  uint8_t dst_addr_mode;
  struct stm32_i8_addr_s src_addr;
  struct stm32_i8_addr_s dst_addr;
  uint8_t status;
  uint8_t sec_level;
  uint8_t key_id_mode;
  uint8_t key_index;
  uint8_t key_source[8];
} end_packed_struct;

begin_packed_struct struct stm32_i8_orphan_ind_s
{
  uint8_t orphan_addr[8];
  uint8_t key_source[8];
  uint8_t sec_level;
  uint8_t key_id_mode;
  uint8_t key_index;
  uint8_t pad;
} end_packed_struct;

begin_packed_struct struct stm32_i8_syncloss_ind_s
{
  uint8_t panid[2];
  uint8_t reason;
  uint8_t chan;
  uint8_t chpage;
  uint8_t sec_level;
  uint8_t key_id_mode;
  uint8_t key_index;
  uint8_t key_source[8];
} end_packed_struct;

begin_packed_struct struct stm32_i8_data_ind_s
{
  uint32_t msdu;                   /* CPU2 address of the MSDU */
  uint8_t src_addr_mode;
  uint8_t src_panid[2];
  struct stm32_i8_addr_s src_addr;
  uint8_t dst_addr_mode;
  uint8_t dst_panid[2];
  struct stm32_i8_addr_s dst_addr;
  uint8_t msdu_len;
  uint8_t lqi;
  uint8_t dsn;
  uint8_t timestamp[4];
  uint8_t sec_level;
  uint8_t key_id_mode;
  uint8_t key_source[8];
  uint8_t key_index;
  uint8_t uwbprf;
  uint8_t uwb_presym_rep;
  uint8_t data_rate;
  uint8_t ranging_received;
  uint32_t ranging_counter_start;
  uint32_t ranging_counter_stop;
  uint32_t ranging_tracking_interval;
  uint32_t ranging_offset;
  uint8_t ranging_fom;
  int8_t rssi;
  uint8_t pad[2];
} end_packed_struct;

static_assert(sizeof(struct stm32_i8_pandesc_s) == 24, "layout");
static_assert(sizeof(struct stm32_i8_assoc_req_s) == 25, "layout");
static_assert(sizeof(struct stm32_i8_disassoc_req_s) == 24, "layout");
static_assert(sizeof(struct stm32_i8_rxenable_req_s) == 12, "layout");
static_assert(sizeof(struct stm32_i8_scan_req_s) == 20, "layout");
static_assert(sizeof(struct stm32_i8_set_req_s) == 8, "layout");
static_assert(sizeof(struct stm32_i8_start_req_s) == 35, "layout");
static_assert(sizeof(struct stm32_i8_poll_req_s) == 24, "layout");
static_assert(sizeof(struct stm32_i8_data_req_s) == 36, "layout");
static_assert(sizeof(struct stm32_i8_assoc_res_s) == 24, "layout");
static_assert(sizeof(struct stm32_i8_assoc_cnf_s) == 16, "layout");
static_assert(sizeof(struct stm32_i8_disassoc_cnf_s) == 12, "layout");
static_assert(sizeof(struct stm32_i8_get_cnf_s) == 8, "layout");
static_assert(sizeof(struct stm32_i8_scan_cnf_s) == 185, "layout");
static_assert(sizeof(struct stm32_i8_data_cnf_s) == 28, "layout");
static_assert(sizeof(struct stm32_i8_assoc_ind_s) == 20, "layout");
static_assert(sizeof(struct stm32_i8_disassoc_ind_s) == 20, "layout");
static_assert(sizeof(struct stm32_i8_beacon_ind_s) == 88, "layout");
static_assert(sizeof(struct stm32_i8_commstatus_ind_s) == 32, "layout");
static_assert(sizeof(struct stm32_i8_orphan_ind_s) == 20, "layout");
static_assert(sizeof(struct stm32_i8_syncloss_ind_s) == 16, "layout");
static_assert(sizeof(struct stm32_i8_data_ind_s) == 68, "layout");

/* MAC driver state */

struct stm32_i8mac_s
{
  FAR struct mac802154_maccb_s *cb;     /* Registered MAC clients */
  uint8_t nclients;                     /* Clients with a notify callback */

  mutex_t lock;                         /* Serializes MAC requests */
  sem_t readysem;                       /* CPU2 MAC init completed */
  int initstatus;                       /* CPU2 MAC init status */

  sem_t cnfsem;                         /* Synchronous confirm received */
  volatile uint16_t cnfid;              /* Awaited synchronous confirm */
  uint8_t cnf[STM32_I8_CNF_SIZE];       /* Confirm and get value copy */

  sq_queue_t primq;                     /* Primitives to dispatch */
  struct work_s notifwork;              /* Dispatches primitives */

  /* Pending MSDUs in CPU2 shared memory */

  sem_t txsem;                          /* Free MSDU buffers */
  FAR uint8_t *msdu;                    /* MSDU buffers */
  FAR uint8_t *attr;                    /* Set request value */
  bool txbusy[CONFIG_STM32_IEEE802154_NTXBUF];
  uint8_t txhandle[CONFIG_STM32_IEEE802154_NTXBUF];

  /* MAC state needed by the frame meta-data handling */

  enum ieee802154_devmode_e devmode;
  uint8_t panid[IEEE802154_PANIDSIZE];
  uint8_t assocpanid[IEEE802154_PANIDSIZE];

  /* Requested scan channels, results are reported in this order */

  uint8_t scanchan[15];
  uint8_t nscanchan;
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int stm32_i8_sysevt(FAR struct stm32_mbox_evt_s *evt);
static void stm32_i8_notify(FAR const uint8_t *payload, size_t len);
static void stm32_i8_notifworker(FAR void *arg);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static struct stm32_i8mac_s g_i8mac;

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: stm32_i8_status
 *
 * Description:
 *   Convert a CPU2 MAC status into the IEEE 802.15.4 status enumeration.
 *
 ****************************************************************************/

static enum ieee802154_status_e stm32_i8_status(uint8_t status)
{
  switch (status)
    {
      case 0x00:
        return IEEE802154_STATUS_SUCCESS;
      case 0x01:
        return IEEE802154_STATUS_OUT_OF_CAPACITY;
      case 0x02:
        return IEEE802154_STATUS_DENIED;
      case 0xe0:
        return IEEE802154_STATUS_BEACON_LOSS;
      case 0xe1:
        return IEEE802154_STATUS_CHANNEL_ACCESS_FAILURE;
      case 0xe2:
        return IEEE802154_STATUS_DENIED;
      case 0xe3:
        return IEEE802154_STATUS_DISABLE_TRX_FAILURE;
      case 0xe4:
        return IEEE802154_STATUS_FAILED_SECURITY_CHECK;
      case 0xe5:
        return IEEE802154_STATUS_FRAME_TOO_LONG;
      case 0xe6:
        return IEEE802154_STATUS_INVALID_GTS;
      case 0xe7:
        return IEEE802154_STATUS_INVALID_HANDLE;
      case 0xe8:
        return IEEE802154_STATUS_INVALID_PARAMETER;
      case 0xe9:
        return IEEE802154_STATUS_NO_ACK;
      case 0xea:
        return IEEE802154_STATUS_NO_BEACON;
      case 0xeb:
        return IEEE802154_STATUS_NO_DATA;
      case 0xec:
        return IEEE802154_STATUS_NO_SHORT_ADDRESS;
      case 0xee:
        return IEEE802154_STATUS_PAN_ID_CONFLICT;
      case 0xef:
        return IEEE802154_STATUS_REALIGNMENT;
      case 0xf0:
        return IEEE802154_STATUS_TRANSACTION_EXPIRED;
      case 0xf1:
        return IEEE802154_STATUS_TRANSACTION_OVERFLOW;
      case 0xf2:
        return IEEE802154_STATUS_TX_ACTIVE;
      case 0xf3:
        return IEEE802154_STATUS_UNAVAILABLE_KEY;
      case 0xf4:
        return IEEE802154_STATUS_UNSUPPORTED_ATTRIBUTE;
      case 0xfa:
        return IEEE802154_STATUS_LIMITREACHED;
      default:
        return IEEE802154_STATUS_FAILURE;
    }
}

/****************************************************************************
 * Name: stm32_i8_putaddr / stm32_i8_getaddr
 *
 * Description:
 *   Convert between a NuttX address and the CPU2 address field.  The
 *   CPU2 keeps the extended address in transmission (reversed) order.
 *
 ****************************************************************************/

static void stm32_i8_geteaddr(FAR uint8_t *dst, FAR const uint8_t *src)
{
  int i;

  for (i = 0; i < IEEE802154_EADDRSIZE; i++)
    {
      dst[i] = src[IEEE802154_EADDRSIZE - 1 - i];
    }
}

static void stm32_i8_putaddr(FAR struct stm32_i8_addr_s *dst,
                             FAR const struct ieee802154_addr_s *src)
{
  memset(dst, 0, sizeof(*dst));

  if (src->mode == IEEE802154_ADDRMODE_SHORT)
    {
      IEEE802154_SADDRCOPY(dst->addr, src->saddr);
    }
  else if (src->mode == IEEE802154_ADDRMODE_EXTENDED)
    {
      stm32_i8_geteaddr(dst->addr, src->eaddr);
    }
}

static void stm32_i8_getaddr(FAR struct ieee802154_addr_s *dst,
                             uint8_t mode, FAR const uint8_t *panid,
                             FAR const struct stm32_i8_addr_s *src)
{
  memset(dst, 0, sizeof(*dst));

  dst->mode = (enum ieee802154_addrmode_e)mode;
  IEEE802154_PANIDCOPY(dst->panid, panid);

  if (mode == IEEE802154_ADDRMODE_SHORT)
    {
      IEEE802154_SADDRCOPY(dst->saddr, src->addr);
    }
  else if (mode == IEEE802154_ADDRMODE_EXTENDED)
    {
      stm32_i8_geteaddr(dst->eaddr, src->addr);
    }
}

/****************************************************************************
 * Name: stm32_i8_getpandesc
 ****************************************************************************/

static void stm32_i8_getpandesc(FAR struct ieee802154_pandesc_s *dst,
                                FAR const struct stm32_i8_pandesc_s *src)
{
  uint16_t sfspec = STM32_I8_GETU16(src->sfspec);

  memset(dst, 0, sizeof(*dst));

  stm32_i8_getaddr(&dst->coordaddr, src->coord_addr_mode, src->panid,
                   &src->coord_addr);

  dst->chan                 = src->chan;
  dst->chpage               = src->chpage;
  dst->sfspec.beaconorder   = sfspec & 0x0f;
  dst->sfspec.sforder       = (sfspec >> 4) & 0x0f;
  dst->sfspec.final_capslot = (sfspec >> 8) & 0x0f;
  dst->sfspec.ble           = (sfspec >> 12) & 1;
  dst->sfspec.pancoord      = (sfspec >> 14) & 1;
  dst->sfspec.assocpermit   = (sfspec >> 15) & 1;
  dst->gtspermit            = src->gts_permit;
  dst->lqi                  = src->lqi;
  dst->timestamp            = STM32_I8_GETU32(src->timestamp);
}

/****************************************************************************
 * Name: stm32_i8_cmd
 *
 * Description:
 *   Send a MAC request to CPU2.  CPU2 returns a status for the request
 *   itself, the result of the operation follows in a confirm.
 *
 ****************************************************************************/

static int stm32_i8_cmd(uint8_t id, FAR const void *param, size_t len)
{
  uint8_t status;
  int ret;

  ret = stm32_mbox_maccmd(STM32_I8_OPCODE(id), param, len, &status);
  if (ret < 0)
    {
      wlerr("ERROR: MAC request 0x%02x failed: %d\n", id, ret);
      return ret;
    }

  if (status != 0)
    {
      wlerr("ERROR: MAC request 0x%02x rejected: 0x%02x\n", id, status);
      return -EIO;
    }

  return OK;
}

/****************************************************************************
 * Name: stm32_i8_cmdcnf
 *
 * Description:
 *   Send a MAC request and wait for its confirm.  Called with the lock
 *   held.  Returns the confirm status.
 *
 ****************************************************************************/

static int stm32_i8_cmdcnf(FAR struct stm32_i8mac_s *priv, uint8_t id,
                           FAR const void *param, size_t len,
                           uint8_t cnfid)
{
  int ret;

  while (nxsem_trywait(&priv->cnfsem) == OK)
    {
    }

  priv->cnfid = cnfid;

  ret = stm32_i8_cmd(id, param, len);
  if (ret >= 0)
    {
      ret = nxsem_tickwait_uninterruptible(&priv->cnfsem,
                                           STM32_I8_CNF_TIMEOUT);
    }

  priv->cnfid = STM32_I8_NO_CNF;
  return ret;
}

/****************************************************************************
 * Name: stm32_i8_queue
 *
 * Description:
 *   Queue a primitive for the MAC clients.
 *
 ****************************************************************************/

static void stm32_i8_queue(FAR struct stm32_i8mac_s *priv,
                           FAR struct ieee802154_primitive_s *primitive)
{
  irqstate_t flags;

  flags = enter_critical_section();
  sq_addlast((FAR sq_entry_t *)primitive, &priv->primq);
  leave_critical_section(flags);

  if (work_available(&priv->notifwork))
    {
      work_queue(LPWORK, &priv->notifwork, stm32_i8_notifworker, priv, 0);
    }
}

/****************************************************************************
 * Name: stm32_i8_notifworker
 *
 * Description:
 *   Pass queued primitives to the MAC clients.  A data indication goes to
 *   the first client accepting it, other primitives go to all clients.
 *
 ****************************************************************************/

static void stm32_i8_notifworker(FAR void *arg)
{
  FAR struct stm32_i8mac_s *priv = arg;
  FAR struct ieee802154_primitive_s *primitive;
  FAR struct mac802154_maccb_s *cb;
  irqstate_t flags;
  bool dispose;

  for (; ; )
    {
      flags = enter_critical_section();
      primitive = (FAR struct ieee802154_primitive_s *)
                  sq_remfirst(&priv->primq);
      leave_critical_section(flags);

      if (primitive == NULL)
        {
          break;
        }

      if (primitive->type == IEEE802154_PRIMITIVE_IND_DATA)
        {
          dispose = true;
          primitive->nclients = 1;

          for (cb = priv->cb; cb != NULL; cb = cb->flink)
            {
              if (cb->notify != NULL && cb->notify(cb, primitive) >= 0)
                {
                  dispose = false;
                  break;
                }
            }

          if (dispose)
            {
              ieee802154_primitive_free(primitive);
            }
        }
      else if (priv->nclients == 0)
        {
          primitive->nclients = 1;
          ieee802154_primitive_free(primitive);
        }
      else
        {
          primitive->nclients = priv->nclients;

          for (cb = priv->cb; cb != NULL; cb = cb->flink)
            {
              if (cb->notify != NULL && cb->notify(cb, primitive) < 0)
                {
                  ieee802154_primitive_free(primitive);
                }
            }
        }
    }
}

/****************************************************************************
 * Name: stm32_i8_txrelease
 *
 * Description:
 *   Release the MSDU buffer of a confirmed or purged transmission.
 *
 ****************************************************************************/

static void stm32_i8_txrelease(FAR struct stm32_i8mac_s *priv,
                               uint8_t handle)
{
  irqstate_t flags;
  int i;

  flags = enter_critical_section();

  for (i = 0; i < CONFIG_STM32_IEEE802154_NTXBUF; i++)
    {
      if (priv->txbusy[i] && priv->txhandle[i] == handle)
        {
          priv->txbusy[i] = false;
          leave_critical_section(flags);
          nxsem_post(&priv->txsem);
          return;
        }
    }

  leave_critical_section(flags);
}

/****************************************************************************
 * Name: stm32_i8_dataind
 ****************************************************************************/

static FAR struct ieee802154_primitive_s *
stm32_i8_dataind(FAR const struct stm32_i8_data_ind_s *ind)
{
  FAR struct ieee802154_primitive_s *primitive;
  FAR struct ieee802154_data_ind_s *dataind;
  FAR struct iob_s *iob;

  /* The MSDU belongs to CPU2 until the notification is acknowledged */

  if (ind->msdu == 0 || ind->msdu_len > CONFIG_IOB_BUFSIZE)
    {
      return NULL;
    }

  iob = iob_tryalloc(false);
  if (iob == NULL)
    {
      wlwarn("WARNING: no IOB, frame dropped\n");
      return NULL;
    }

  primitive = ieee802154_primitive_allocate();
  if (primitive == NULL)
    {
      iob_free(iob);
      return NULL;
    }

  memcpy(iob->io_data, (FAR const void *)(uintptr_t)ind->msdu,
         ind->msdu_len);
  iob->io_offset = 0;
  iob->io_len    = ind->msdu_len;
  iob->io_pktlen = ind->msdu_len;

  primitive->type = IEEE802154_PRIMITIVE_IND_DATA;
  dataind = &primitive->u.dataind;

  dataind->frame     = iob;
  dataind->lqi       = ind->lqi;
  dataind->rssi      = (uint8_t)ind->rssi;
  dataind->dsn       = ind->dsn;
  dataind->timestamp = STM32_I8_GETU32(ind->timestamp);

  stm32_i8_getaddr(&dataind->src, ind->src_addr_mode, ind->src_panid,
                   &ind->src_addr);
  stm32_i8_getaddr(&dataind->dest, ind->dst_addr_mode, ind->dst_panid,
                   &ind->dst_addr);

  return primitive;
}

/****************************************************************************
 * Name: stm32_i8_scanconf
 ****************************************************************************/

static void stm32_i8_scanconf(FAR struct stm32_i8mac_s *priv,
                              FAR struct ieee802154_scan_conf_s *conf,
                              FAR const struct stm32_i8_scan_cnf_s *cnf)
{
  uint32_t unscanned = STM32_I8_GETU32(cnf->unscanned);
  int n;
  int i;

  conf->status = stm32_i8_status(cnf->status);
  conf->type   = (enum ieee802154_scantype_e)cnf->type;
  conf->chpage = cnf->chpage;

  if (conf->type == IEEE802154_SCANTYPE_ED)
    {
      n = MIN(cnf->nresults, priv->nscanchan);
      n = MIN(n, STM32_I8_NEDRESULTS);

      memcpy(conf->chlist, priv->scanchan, n);
      memcpy(conf->edlist, cnf->edlist, n);
      conf->numresults = n;
    }
  else
    {
      n = MIN(cnf->nresults, STM32_I8_NPANDESC);
      n = MIN(n, MAC802154_NPANDESC);

      for (i = 0; i < n; i++)
        {
          stm32_i8_getpandesc(&conf->pandescs[i], &cnf->pandescs[i]);
        }

      conf->numresults = n;

      for (i = 0, n = 0; i < 32 && n < sizeof(conf->chlist); i++)
        {
          if (unscanned & (1 << i))
            {
              conf->chlist[n++] = i;
            }
        }

      conf->numunscanned = n;
    }
}

/****************************************************************************
 * Name: stm32_i8_beaconind
 ****************************************************************************/

static void stm32_i8_beaconind(FAR struct ieee802154_beacon_ind_s *ind,
                               FAR const struct stm32_i8_beacon_ind_s *bcn)
{
  uint8_t nsaddr = bcn->pendaddr_spec & 0x07;
  uint8_t neaddr = (bcn->pendaddr_spec >> 4) & 0x07;
  FAR struct ieee802154_addr_s *addr;
  int i;

  ind->bsn = bcn->bsn;
  stm32_i8_getpandesc(&ind->pandesc, &bcn->pandesc);

  if (nsaddr + neaddr > STM32_I8_NPENDADDR)
    {
      nsaddr = 0;
      neaddr = 0;
    }

  ind->pendaddr.nsaddr = nsaddr;
  ind->pendaddr.neaddr = neaddr;

  /* Short addresses are listed first */

  for (i = 0; i < nsaddr + neaddr; i++)
    {
      addr = &ind->pendaddr.addr[i];
      memset(addr, 0, sizeof(*addr));

      if (i < nsaddr)
        {
          addr->mode = IEEE802154_ADDRMODE_SHORT;
          IEEE802154_SADDRCOPY(addr->saddr, bcn->pendaddr[i].addr);
        }
      else
        {
          addr->mode = IEEE802154_ADDRMODE_EXTENDED;
          stm32_i8_geteaddr(addr->eaddr, bcn->pendaddr[i].addr);
        }
    }

  ind->payloadlength = MIN(bcn->sdu_len, IEEE802154_MAX_BEACON_PAYLOAD_LEN);
  if (ind->payloadlength > 0 && bcn->sdu != 0)
    {
      memcpy(ind->payload, (FAR const void *)(uintptr_t)bcn->sdu,
             ind->payloadlength);
    }
}

/****************************************************************************
 * Name: stm32_i8_notify
 *
 * Description:
 *   Handle a CPU2 MAC notification.  Runs on the high priority work queue
 *   and must not block: the data it references belongs to CPU2 once this
 *   returns.
 *
 ****************************************************************************/

static void stm32_i8_notify(FAR const uint8_t *payload, size_t len)
{
  FAR struct stm32_i8mac_s *priv = &g_i8mac;
  FAR struct ieee802154_primitive_s *primitive = NULL;
  FAR const struct stm32_i8_get_cnf_s *getcnf;
  FAR const uint8_t *msg;
  uint8_t id;

  if (len < 2)
    {
      return;
    }

  /* Only the low byte of the 16-bit sub-event code identifies it */

  id  = payload[0];
  msg = &payload[2];
  len -= 2;

  if (id == priv->cnfid)
    {
      memset(priv->cnf, 0, sizeof(priv->cnf));
      memcpy(priv->cnf, msg, MIN(len, sizeof(priv->cnf)));

      /* The get value is referenced in CPU2 memory, copy it now */

      getcnf = (FAR const struct stm32_i8_get_cnf_s *)msg;
      if (id == STM32_I8_GET_CNF && len >= sizeof(*getcnf) &&
          getcnf->value != 0)
        {
          memcpy(&priv->cnf[sizeof(*getcnf)],
                 (FAR const void *)(uintptr_t)getcnf->value,
                 MIN(getcnf->len, STM32_MBOX_MACATTR_SIZE));
        }

      priv->cnfid = STM32_I8_NO_CNF;
      nxsem_post(&priv->cnfsem);
      return;
    }

  switch (id)
    {
      case STM32_I8_DATA_CNF:
        {
          FAR const struct stm32_i8_data_cnf_s *cnf =
            (FAR const struct stm32_i8_data_cnf_s *)msg;

          if (len < sizeof(*cnf))
            {
              break;
            }

          stm32_i8_txrelease(priv, cnf->msdu_handle);

          primitive = ieee802154_primitive_allocate();
          if (primitive != NULL)
            {
              primitive->type = IEEE802154_PRIMITIVE_CONF_DATA;
              primitive->u.dataconf.handle = cnf->msdu_handle;
              primitive->u.dataconf.status = stm32_i8_status(cnf->status);
              primitive->u.dataconf.timestamp =
                STM32_I8_GETU32(cnf->timestamp);
            }
        }
        break;

      case STM32_I8_DATA_IND:
        if (len >= sizeof(struct stm32_i8_data_ind_s))
          {
            primitive =
              stm32_i8_dataind((FAR const struct stm32_i8_data_ind_s *)msg);
          }
        break;

      case STM32_I8_ASSOCIATE_CNF:
        {
          FAR const struct stm32_i8_assoc_cnf_s *cnf =
            (FAR const struct stm32_i8_assoc_cnf_s *)msg;

          if (len < sizeof(*cnf))
            {
              break;
            }

          if (cnf->status == 0)
            {
              IEEE802154_PANIDCOPY(priv->panid, priv->assocpanid);
            }

          primitive = ieee802154_primitive_allocate();
          if (primitive != NULL)
            {
              primitive->type = IEEE802154_PRIMITIVE_CONF_ASSOC;
              IEEE802154_SADDRCOPY(primitive->u.assocconf.saddr,
                                   cnf->saddr);
              primitive->u.assocconf.status = stm32_i8_status(cnf->status);
            }
        }
        break;

      case STM32_I8_ASSOCIATE_IND:
        {
          FAR const struct stm32_i8_assoc_ind_s *ind =
            (FAR const struct stm32_i8_assoc_ind_s *)msg;
          FAR struct ieee802154_capability_info_s *cap;

          if (len < sizeof(*ind) ||
              (primitive = ieee802154_primitive_allocate()) == NULL)
            {
              break;
            }

          primitive->type = IEEE802154_PRIMITIVE_IND_ASSOC;
          stm32_i8_geteaddr(primitive->u.assocind.devaddr, ind->dev_addr);

          cap = &primitive->u.assocind.capabilities;
          cap->devtype     = (ind->capinfo >> 1) & 1;
          cap->powersource = (ind->capinfo >> 2) & 1;
          cap->rxonidle    = (ind->capinfo >> 3) & 1;
          cap->security    = (ind->capinfo >> 6) & 1;
          cap->allocaddr   = (ind->capinfo >> 7) & 1;
        }
        break;

      case STM32_I8_DISASSOCIATE_CNF:
        {
          FAR const struct stm32_i8_disassoc_cnf_s *cnf =
            (FAR const struct stm32_i8_disassoc_cnf_s *)msg;

          if (len < sizeof(*cnf) ||
              (primitive = ieee802154_primitive_allocate()) == NULL)
            {
              break;
            }

          primitive->type = IEEE802154_PRIMITIVE_CONF_DISASSOC;
          primitive->u.disassocconf.status = stm32_i8_status(cnf->status);
          stm32_i8_getaddr(&primitive->u.disassocconf.dev_addr,
                           cnf->dev_addr_mode, cnf->dev_panid,
                           &cnf->dev_addr);
        }
        break;

      case STM32_I8_DISASSOCIATE_IND:
        {
          FAR const struct stm32_i8_disassoc_ind_s *ind =
            (FAR const struct stm32_i8_disassoc_ind_s *)msg;
          FAR struct ieee802154_disassoc_ind_s *dind;

          if (len < sizeof(*ind) ||
              (primitive = ieee802154_primitive_allocate()) == NULL)
            {
              break;
            }

          primitive->type = IEEE802154_PRIMITIVE_IND_DISASSOC;
          dind = &primitive->u.disassocind;
          memset(&dind->dev_addr, 0, sizeof(dind->dev_addr));
          dind->dev_addr.mode = IEEE802154_ADDRMODE_EXTENDED;
          IEEE802154_PANIDCOPY(dind->dev_addr.panid, priv->panid);
          stm32_i8_geteaddr(dind->dev_addr.eaddr, ind->dev_addr);
          dind->disassoc_reason = ind->reason;
        }
        break;

      case STM32_I8_POLL_CNF:
        if (len >= 1 &&
            (primitive = ieee802154_primitive_allocate()) != NULL)
          {
            primitive->type = IEEE802154_PRIMITIVE_CONF_POLL;
            primitive->u.pollconf.status = stm32_i8_status(msg[0]);
          }
        break;

      case STM32_I8_SCAN_CNF:
        if (len >= sizeof(struct stm32_i8_scan_cnf_s) &&
            (primitive = ieee802154_primitive_allocate()) != NULL)
          {
            primitive->type = IEEE802154_PRIMITIVE_CONF_SCAN;
            stm32_i8_scanconf(priv, &primitive->u.scanconf,
                              (FAR const struct stm32_i8_scan_cnf_s *)msg);
          }
        break;

      case STM32_I8_BEACON_NOTIFY_IND:
        if (len >= sizeof(struct stm32_i8_beacon_ind_s) &&
            (primitive = ieee802154_primitive_allocate()) != NULL)
          {
            primitive->type = IEEE802154_PRIMITIVE_IND_BEACONNOTIFY;
            stm32_i8_beaconind(&primitive->u.beaconind,
                               (FAR const struct stm32_i8_beacon_ind_s *)
                               msg);
          }
        break;

      case STM32_I8_COMM_STATUS_IND:
        {
          FAR const struct stm32_i8_commstatus_ind_s *ind =
            (FAR const struct stm32_i8_commstatus_ind_s *)msg;
          FAR struct ieee802154_commstatus_ind_s *cind;

          if (len < sizeof(*ind) ||
              (primitive = ieee802154_primitive_allocate()) == NULL)
            {
              break;
            }

          primitive->type = IEEE802154_PRIMITIVE_IND_COMMSTATUS;
          cind = &primitive->u.commstatusind;
          stm32_i8_getaddr(&cind->src_addr, ind->src_addr_mode, ind->panid,
                           &ind->src_addr);
          stm32_i8_getaddr(&cind->dest_addr, ind->dst_addr_mode, ind->panid,
                           &ind->dst_addr);
          cind->status = stm32_i8_status(ind->status);
        }
        break;

      case STM32_I8_ORPHAN_IND:
        if (len >= sizeof(struct stm32_i8_orphan_ind_s) &&
            (primitive = ieee802154_primitive_allocate()) != NULL)
          {
            primitive->type = IEEE802154_PRIMITIVE_IND_ORPHAN;
            stm32_i8_geteaddr(primitive->u.orphanind.orphan_addr,
                              ((FAR const struct stm32_i8_orphan_ind_s *)
                               msg)->orphan_addr);
          }
        break;

      case STM32_I8_SYNC_LOSS_IND:
        {
          FAR const struct stm32_i8_syncloss_ind_s *ind =
            (FAR const struct stm32_i8_syncloss_ind_s *)msg;
          FAR struct ieee802154_syncloss_ind_s *sind;

          if (len < sizeof(*ind) ||
              (primitive = ieee802154_primitive_allocate()) == NULL)
            {
              break;
            }

          primitive->type = IEEE802154_PRIMITIVE_IND_SYNCLOSS;
          sind = &primitive->u.synclossind;
          sind->loss_reason = stm32_i8_status(ind->reason);
          sind->pan_id      = STM32_I8_GETU16(ind->panid);
          sind->ch_num      = ind->chan;
          sind->ch_page     = ind->chpage;
        }
        break;

      default:
        wlinfo("MAC notification 0x%02x ignored\n", id);
        break;
    }

  if (primitive != NULL)
    {
      stm32_i8_queue(priv, primitive);
    }
}

/****************************************************************************
 * Name: stm32_i8_sysevt
 *
 * Description:
 *   Handle the system channel events: start the MAC once CPU2 is ready and
 *   report the MAC init result.
 *
 ****************************************************************************/

static int stm32_i8_sysevt(FAR struct stm32_mbox_evt_s *evt)
{
  FAR uint8_t *data = (FAR uint8_t *)(&evt->evt_hdr + 1);

  switch (evt->type)
    {
      case STM32_MBOX_SYSEVT:
        if (evt->evt_hdr.evt == STM32_SHCI_ASYNC_EVT &&
            STM32_I8_GETU16(data) == STM32_SHCI_ASYNC_EVT_C2RDY)
          {
            stm32_mbox_macinit(stm32_i8_notify);
          }
        break;

      /* MAC init is the only system command sent.  CPU2 answers it with
       * the event code and opcode left zero, only the status is valid.
       */

      case STM32_MBOX_SYSACK:
        g_i8mac.initstatus = data[3] == 0 ? OK : -EIO;
        nxsem_post(&g_i8mac.readysem);
        break;

      default:
        break;
    }

  return 0;
}

/****************************************************************************
 * Name: stm32_i8_reqdone
 *
 * Description:
 *   Convert the result of a synchronous request into a return value.
 *
 ****************************************************************************/

static int stm32_i8_reqdone(FAR struct stm32_i8mac_s *priv, int ret)
{
  if (ret >= 0 && priv->cnf[0] != 0)
    {
      wlerr("ERROR: MAC confirm status 0x%02x\n", priv->cnf[0]);
      ret = -EIO;
    }

  nxmutex_unlock(&priv->lock);
  return ret;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: mac802154_bind
 ****************************************************************************/

int mac802154_bind(MACHANDLE mac, FAR struct mac802154_maccb_s *cb)
{
  FAR struct stm32_i8mac_s *priv = (FAR struct stm32_i8mac_s *)mac;
  FAR struct mac802154_maccb_s *next;
  FAR struct mac802154_maccb_s *prev;

  /* Keep the clients in priority order */

  for (prev = NULL, next = priv->cb;
       next != NULL && cb->prio <= next->prio;
       prev = next, next = next->flink)
    {
    }

  cb->flink = next;
  if (prev == NULL)
    {
      priv->cb = cb;
    }
  else
    {
      prev->flink = cb;
    }

  if (cb->notify != NULL)
    {
      priv->nclients++;
    }

  return OK;
}

/****************************************************************************
 * Name: mac802154_get_mhrlen
 ****************************************************************************/

int mac802154_get_mhrlen(MACHANDLE mac,
                         FAR const struct ieee802154_frame_meta_s *meta)
{
  FAR struct stm32_i8mac_s *priv = (FAR struct stm32_i8mac_s *)mac;
  static const uint8_t addrlen[4] =
  {
    0, 0, 2, 8
  };

  int ret = 3;

  if (meta->destaddr.mode == IEEE802154_ADDRMODE_NONE &&
      meta->srcmode == IEEE802154_ADDRMODE_NONE)
    {
      return -EINVAL;
    }

  if (meta->srcmode == IEEE802154_ADDRMODE_NONE &&
      priv->devmode != IEEE802154_DEVMODE_PANCOORD)
    {
      return -EINVAL;
    }

  ret += addrlen[meta->destaddr.mode] + addrlen[meta->srcmode];

  if (meta->destaddr.mode != IEEE802154_ADDRMODE_NONE)
    {
      ret += IEEE802154_PANIDSIZE;
    }

  if (meta->srcmode != IEEE802154_ADDRMODE_NONE &&
      (meta->destaddr.mode == IEEE802154_ADDRMODE_NONE ||
       !IEEE802154_PANIDCMP(meta->destaddr.panid, priv->panid)))
    {
      ret += IEEE802154_PANIDSIZE;
    }

  return ret;
}

/****************************************************************************
 * Name: mac802154_req_data
 *
 * Description:
 *   Pass the MSDU following the reserved MAC header to CPU2.  The frame
 *   is freed on success, it is kept by the caller on failure.
 *
 ****************************************************************************/

int mac802154_req_data(MACHANDLE mac,
                       FAR const struct ieee802154_frame_meta_s *meta,
                       FAR struct iob_s *frame)
{
  FAR struct stm32_i8mac_s *priv = (FAR struct stm32_i8mac_s *)mac;
  struct stm32_i8_data_req_s req;
  FAR uint8_t *msdu;
  irqstate_t flags;
  size_t len;
  int ret;
  int i;

  if (frame->io_len < frame->io_offset)
    {
      return -EINVAL;
    }

  len = frame->io_len - frame->io_offset;
  if (len > IEEE802154_MAX_MAC_PAYLOAD_SIZE)
    {
      return -E2BIG;
    }

  ret = nxsem_wait(&priv->txsem);
  if (ret < 0)
    {
      return ret;
    }

  /* The MAC lock keeps a reset from freeing the buffer before CPU2 owns
   * it
   */

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      nxsem_post(&priv->txsem);
      return ret;
    }

  flags = enter_critical_section();
  for (i = 0; priv->txbusy[i]; i++)
    {
    }

  priv->txbusy[i]   = true;
  priv->txhandle[i] = meta->handle;
  leave_critical_section(flags);

  msdu = &priv->msdu[i * STM32_MBOX_MACMSDU_SIZE];
  memcpy(msdu, &frame->io_data[frame->io_offset], len);

  memset(&req, 0, sizeof(req));
  req.msdu          = (uint32_t)(uintptr_t)msdu;
  req.src_addr_mode = meta->srcmode;
  req.dst_addr_mode = meta->destaddr.mode;
  IEEE802154_PANIDCOPY(req.dst_panid, meta->destaddr.panid);
  stm32_i8_putaddr(&req.dst_addr, &meta->destaddr);
  req.msdu_len      = len;
  req.msdu_handle   = meta->handle;
  req.ack_tx        = meta->flags.ackreq;
  req.gts_tx        = meta->flags.usegts;
  req.indirect_tx   = meta->flags.indirect;

  ret = stm32_i8_cmd(STM32_I8_DATA_REQ, &req, sizeof(req));
  nxmutex_unlock(&priv->lock);

  if (ret < 0)
    {
      flags = enter_critical_section();
      priv->txbusy[i] = false;
      leave_critical_section(flags);
      nxsem_post(&priv->txsem);
      return ret;
    }

  iob_free(frame);
  return OK;
}

/****************************************************************************
 * Name: mac802154_req_purge
 ****************************************************************************/

int mac802154_req_purge(MACHANDLE mac, uint8_t msdu_handle)
{
  FAR struct stm32_i8mac_s *priv = (FAR struct stm32_i8mac_s *)mac;
  FAR struct stm32_i8_purge_cnf_s *cnf =
    (FAR struct stm32_i8_purge_cnf_s *)priv->cnf;
  struct stm32_i8_purge_req_s req;
  int ret;

  memset(&req, 0, sizeof(req));
  req.msdu_handle = msdu_handle;

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  ret = stm32_i8_cmdcnf(priv, STM32_I8_PURGE_REQ, &req, sizeof(req),
                        STM32_I8_PURGE_CNF);
  if (ret >= 0)
    {
      ret = stm32_i8_status(cnf->status);
      if (ret == IEEE802154_STATUS_SUCCESS)
        {
          stm32_i8_txrelease(priv, msdu_handle);
        }
    }

  nxmutex_unlock(&priv->lock);
  return ret;
}

/****************************************************************************
 * Name: mac802154_req_associate
 ****************************************************************************/

int mac802154_req_associate(MACHANDLE mac,
                            FAR struct ieee802154_assoc_req_s *req)
{
  FAR struct stm32_i8mac_s *priv = (FAR struct stm32_i8mac_s *)mac;
  FAR const struct ieee802154_capability_info_s *cap = &req->capabilities;
  struct stm32_i8_assoc_req_s msg;
  int ret;

  memset(&msg, 0, sizeof(msg));
  msg.chan            = req->chan;
  msg.chpage          = req->chpage;
  msg.coord_addr_mode = req->coordaddr.mode;
  msg.capinfo         = (cap->devtype << 1) | (cap->powersource << 2) |
                        (cap->rxonidle << 3) | (cap->security << 6) |
                        (cap->allocaddr << 7);
  IEEE802154_PANIDCOPY(msg.coord_panid, req->coordaddr.panid);
  stm32_i8_putaddr(&msg.coord_addr, &req->coordaddr);

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  IEEE802154_PANIDCOPY(priv->assocpanid, req->coordaddr.panid);
  ret = stm32_i8_cmd(STM32_I8_ASSOCIATE_REQ, &msg, sizeof(msg));
  if (ret >= 0)
    {
      priv->devmode = IEEE802154_DEVMODE_ENDPOINT;
    }

  nxmutex_unlock(&priv->lock);
  return ret;
}

/****************************************************************************
 * Name: mac802154_resp_associate
 ****************************************************************************/

int mac802154_resp_associate(MACHANDLE mac,
                             FAR struct ieee802154_assoc_resp_s *resp)
{
  FAR struct stm32_i8mac_s *priv = (FAR struct stm32_i8mac_s *)mac;
  struct stm32_i8_assoc_res_s msg;
  int ret;

  memset(&msg, 0, sizeof(msg));
  stm32_i8_geteaddr(msg.dev_addr, resp->devaddr);

  IEEE802154_SADDRCOPY(msg.assoc_saddr, resp->assocsaddr);

  /* Association status values are the first status enumerations */

  msg.status = resp->status;

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  ret = stm32_i8_cmd(STM32_I8_ASSOCIATE_RES, &msg, sizeof(msg));
  nxmutex_unlock(&priv->lock);
  return ret;
}

/****************************************************************************
 * Name: mac802154_req_disassociate
 ****************************************************************************/

int mac802154_req_disassociate(MACHANDLE mac,
                               FAR struct ieee802154_disassoc_req_s *req)
{
  FAR struct stm32_i8mac_s *priv = (FAR struct stm32_i8mac_s *)mac;
  struct stm32_i8_disassoc_req_s msg;
  int ret;

  memset(&msg, 0, sizeof(msg));
  msg.dev_addr_mode = req->dev_addr.mode;
  IEEE802154_PANIDCOPY(msg.dev_panid, req->dev_addr.panid);
  msg.reason        = req->disassoc_reason;
  stm32_i8_putaddr(&msg.dev_addr, &req->dev_addr);
  msg.tx_indirect   = req->tx_indirect;

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  ret = stm32_i8_cmd(STM32_I8_DISASSOCIATE_REQ, &msg, sizeof(msg));
  nxmutex_unlock(&priv->lock);
  return ret;
}

/****************************************************************************
 * Name: mac802154_req_gts
 ****************************************************************************/

int mac802154_req_gts(MACHANDLE mac, FAR struct ieee802154_gts_req_s *req)
{
  return -ENOTTY;
}

/****************************************************************************
 * Name: mac802154_resp_orphan
 ****************************************************************************/

int mac802154_resp_orphan(MACHANDLE mac,
                          FAR struct ieee802154_orphan_resp_s *resp)
{
  /* The response lacks the short address and association member fields
   * the CPU2 request needs.
   */

  return -ENOTTY;
}

/****************************************************************************
 * Name: mac802154_req_reset
 ****************************************************************************/

int mac802154_req_reset(MACHANDLE mac, bool resetattr)
{
  FAR struct stm32_i8mac_s *priv = (FAR struct stm32_i8mac_s *)mac;
  struct stm32_i8_reset_req_s req;
  irqstate_t flags;
  int ret;
  int i;

  memset(&req, 0, sizeof(req));
  req.set_default_pib = resetattr;

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  ret = stm32_i8_cmdcnf(priv, STM32_I8_RESET_REQ, &req, sizeof(req),
                        STM32_I8_RESET_CNF);
  if (ret >= 0 && priv->cnf[0] == 0)
    {
      /* The reset discards pending transactions without a confirm */

      flags = enter_critical_section();
      for (i = 0; i < CONFIG_STM32_IEEE802154_NTXBUF; i++)
        {
          if (priv->txbusy[i])
            {
              priv->txbusy[i] = false;
              nxsem_post(&priv->txsem);
            }
        }

      leave_critical_section(flags);

      priv->devmode = IEEE802154_DEVMODE_ENDPOINT;
      if (resetattr)
        {
          IEEE802154_PANIDCOPY(priv->panid, IEEE802154_PANID_UNSPEC);
        }
    }

  return stm32_i8_reqdone(priv, ret);
}

/****************************************************************************
 * Name: mac802154_req_rxenable
 ****************************************************************************/

int mac802154_req_rxenable(MACHANDLE mac,
                           FAR struct ieee802154_rxenable_req_s *req)
{
  FAR struct stm32_i8mac_s *priv = (FAR struct stm32_i8mac_s *)mac;
  struct stm32_i8_rxenable_req_s msg;
  int ret;

  memset(&msg, 0, sizeof(msg));
  msg.defer_permit       = req->defer_permit;
  msg.ranging_rx_control = req->rng_rxctrl;
  memcpy(msg.rxon_time, &req->rxon_time, sizeof(msg.rxon_time));
  memcpy(msg.rxon_dur, &req->rxon_dur, sizeof(msg.rxon_dur));

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  ret = stm32_i8_cmdcnf(priv, STM32_I8_RX_ENABLE_REQ, &msg, sizeof(msg),
                        STM32_I8_RX_ENABLE_CNF);
  return stm32_i8_reqdone(priv, ret);
}

/****************************************************************************
 * Name: mac802154_req_scan
 ****************************************************************************/

int mac802154_req_scan(MACHANDLE mac, FAR struct ieee802154_scan_req_s *req)
{
  FAR struct stm32_i8mac_s *priv = (FAR struct stm32_i8mac_s *)mac;
  struct stm32_i8_scan_req_s msg;
  uint32_t channels = 0;
  int ret;
  int i;

  if (req->numchan > sizeof(req->channels))
    {
      return -EINVAL;
    }

  for (i = 0; i < req->numchan; i++)
    {
      if (req->channels[i] > 31)
        {
          return -EINVAL;
        }

      channels |= 1 << req->channels[i];
    }

  memset(&msg, 0, sizeof(msg));
  msg.type     = req->type;
  msg.duration = req->duration;
  msg.chpage   = req->chpage;
  memcpy(msg.channels, &channels, sizeof(msg.channels));

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  /* CPU2 scans in increasing channel order */

  for (i = 0, priv->nscanchan = 0; i < 32; i++)
    {
      if (channels & (1 << i))
        {
          priv->scanchan[priv->nscanchan++] = i;
        }
    }

  ret = stm32_i8_cmd(STM32_I8_SCAN_REQ, &msg, sizeof(msg));
  nxmutex_unlock(&priv->lock);
  return ret;
}

/****************************************************************************
 * Name: mac802154_req_get
 ****************************************************************************/

int mac802154_req_get(MACHANDLE mac, enum ieee802154_attr_e attr,
                      FAR union ieee802154_attr_u *attrval)
{
  FAR struct stm32_i8mac_s *priv = (FAR struct stm32_i8mac_s *)mac;
  FAR struct stm32_i8_get_cnf_s *cnf =
    (FAR struct stm32_i8_get_cnf_s *)priv->cnf;
  FAR const uint8_t *val = &priv->cnf[sizeof(*cnf)];
  struct stm32_i8_get_req_s req;
  uint8_t len;
  int ret;

  memset(&req, 0, sizeof(req));

  switch (attr)
    {
      case IEEE802154_ATTR_MAC_DEVMODE:
        attrval->mac.devmode = priv->devmode;
        return OK;
      case IEEE802154_ATTR_PHY_FCS_LEN:
        attrval->phy.fcslen = STM32_I8_FCS_LEN;
        return OK;
      case IEEE802154_ATTR_PHY_SYMBOL_DURATION:
        attrval->phy.symdur_picosec = STM32_I8_SYMBOL_DURATION_PS;
        return OK;
      case IEEE802154_ATTR_PHY_CHAN:
        req.attr = STM32_I8_PHY_CURRENT_CHANNEL;
        len = 1;
        break;
      case IEEE802154_ATTR_PHY_TX_POWER:
        req.attr = STM32_I8_PHY_TRANSMIT_POWER;
        len = 1;
        break;
      case IEEE802154_ATTR_MAC_ASSOCIATION_PERMIT:
        req.attr = STM32_I8_ASSOCIATION_PERMIT;
        len = 1;
        break;
      case IEEE802154_ATTR_MAC_AUTO_REQUEST:
        req.attr = STM32_I8_AUTO_REQUEST;
        len = 1;
        break;
      case IEEE802154_ATTR_MAC_BEACON_ORDER:
        req.attr = STM32_I8_BEACON_ORDER;
        len = 1;
        break;
      case IEEE802154_ATTR_MAC_BSN:
        req.attr = STM32_I8_BSN;
        len = 1;
        break;
      case IEEE802154_ATTR_MAC_COORD_EADDR:
        req.attr = STM32_I8_COORD_EXTENDED_ADDR;
        len = IEEE802154_EADDRSIZE;
        break;
      case IEEE802154_ATTR_MAC_COORD_SADDR:
        req.attr = STM32_I8_COORD_SHORT_ADDR;
        len = IEEE802154_SADDRSIZE;
        break;
      case IEEE802154_ATTR_MAC_DSN:
        req.attr = STM32_I8_DSN;
        len = 1;
        break;
      case IEEE802154_ATTR_MAC_MAX_CSMA_BACKOFFS:
        req.attr = STM32_I8_MAX_CSMA_BACKOFFS;
        len = 1;
        break;
      case IEEE802154_ATTR_MAC_MIN_BE:
        req.attr = STM32_I8_MIN_BE;
        len = 1;
        break;
      case IEEE802154_ATTR_MAC_PANID:
        req.attr = STM32_I8_PAN_ID;
        len = IEEE802154_PANIDSIZE;
        break;
      case IEEE802154_ATTR_MAC_PROMISCUOUS_MODE:
        req.attr = STM32_I8_PROMISCUOUS_MODE;
        len = 1;
        break;
      case IEEE802154_ATTR_MAC_RX_ON_WHEN_IDLE:
        req.attr = STM32_I8_RX_ON_WHEN_IDLE;
        len = 1;
        break;
      case IEEE802154_ATTR_MAC_SADDR:
        req.attr = STM32_I8_SHORT_ADDRESS;
        len = IEEE802154_SADDRSIZE;
        break;
      case IEEE802154_ATTR_MAC_SUPERFRAME_ORDER:
        req.attr = STM32_I8_SUPERFRAME_ORDER;
        len = 1;
        break;
      case IEEE802154_ATTR_MAC_TRANSACTION_PERSIST_TIME:
        req.attr = STM32_I8_TRANSACTION_PERSIST;
        len = 2;
        break;
      case IEEE802154_ATTR_MAC_MAX_BE:
        req.attr = STM32_I8_MAX_BE;
        len = 1;
        break;
      case IEEE802154_ATTR_MAC_MAX_FRAME_RETRIES:
        req.attr = STM32_I8_MAX_FRAME_RETRIES;
        len = 1;
        break;
      case IEEE802154_ATTR_MAC_RESPONSE_WAIT_TIME:
        req.attr = STM32_I8_RESPONSE_WAIT_TIME;
        len = 1;
        break;
      case IEEE802154_ATTR_MAC_EADDR:
        req.attr = STM32_I8_EXTENDED_ADDRESS;
        len = IEEE802154_EADDRSIZE;
        break;
      default:
        return -ENOTTY;
    }

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  ret = stm32_i8_cmdcnf(priv, STM32_I8_GET_REQ, &req, sizeof(req),
                        STM32_I8_GET_CNF);
  if (ret < 0 || cnf->status != 0)
    {
      goto out;
    }

  if (cnf->len < len)
    {
      ret = -EIO;
      goto out;
    }

  switch (attr)
    {
      case IEEE802154_ATTR_PHY_CHAN:
        attrval->phy.chan = val[0];
        break;
      case IEEE802154_ATTR_PHY_TX_POWER:
        attrval->phy.txpwr = (int8_t)val[0];
        break;
      case IEEE802154_ATTR_MAC_ASSOCIATION_PERMIT:
        attrval->mac.assocpermit = val[0] != 0;
        break;
      case IEEE802154_ATTR_MAC_AUTO_REQUEST:
        attrval->mac.autoreq = val[0] != 0;
        break;
      case IEEE802154_ATTR_MAC_BEACON_ORDER:
        attrval->mac.beacon_order = val[0];
        break;
      case IEEE802154_ATTR_MAC_BSN:
        attrval->mac.bsn = val[0];
        break;
      case IEEE802154_ATTR_MAC_COORD_EADDR:
        stm32_i8_geteaddr(attrval->mac.coordeaddr, val);
        break;
      case IEEE802154_ATTR_MAC_COORD_SADDR:
        IEEE802154_SADDRCOPY(attrval->mac.coordsaddr, val);
        break;
      case IEEE802154_ATTR_MAC_DSN:
        attrval->mac.dsn = val[0];
        break;
      case IEEE802154_ATTR_MAC_MAX_CSMA_BACKOFFS:
        attrval->mac.max_csma_backoffs = val[0];
        break;
      case IEEE802154_ATTR_MAC_MIN_BE:
        attrval->mac.min_be = val[0];
        break;
      case IEEE802154_ATTR_MAC_PANID:
        IEEE802154_PANIDCOPY(attrval->mac.panid, val);
        break;
      case IEEE802154_ATTR_MAC_PROMISCUOUS_MODE:
        attrval->mac.promisc_mode = val[0] != 0;
        break;
      case IEEE802154_ATTR_MAC_RX_ON_WHEN_IDLE:
        attrval->mac.rxonidle = val[0] != 0;
        break;
      case IEEE802154_ATTR_MAC_SADDR:
        IEEE802154_SADDRCOPY(attrval->mac.saddr, val);
        break;
      case IEEE802154_ATTR_MAC_SUPERFRAME_ORDER:
        attrval->mac.superframeorder = val[0];
        break;
      case IEEE802154_ATTR_MAC_TRANSACTION_PERSIST_TIME:
        attrval->mac.trans_persist_time = STM32_I8_GETU16(val);
        break;
      case IEEE802154_ATTR_MAC_MAX_BE:
        attrval->mac.max_be = val[0];
        break;
      case IEEE802154_ATTR_MAC_MAX_FRAME_RETRIES:
        attrval->mac.max_retries = val[0];
        break;
      case IEEE802154_ATTR_MAC_RESPONSE_WAIT_TIME:
        attrval->mac.resp_waittime = val[0];
        break;
      case IEEE802154_ATTR_MAC_EADDR:
        stm32_i8_geteaddr(attrval->mac.eaddr, val);
        break;
      default:
        break;
    }

out:
  if (ret >= 0)
    {
      ret = stm32_i8_status(cnf->status);
    }

  nxmutex_unlock(&priv->lock);
  return ret;
}

/****************************************************************************
 * Name: mac802154_req_set
 ****************************************************************************/

int mac802154_req_set(MACHANDLE mac, enum ieee802154_attr_e attr,
                      FAR const union ieee802154_attr_u *attrval)
{
  FAR struct stm32_i8mac_s *priv = (FAR struct stm32_i8mac_s *)mac;
  struct stm32_i8_set_req_s req;
  FAR uint8_t *val = priv->attr;
  int ret;

  memset(&req, 0, sizeof(req));
  req.value = (uint32_t)(uintptr_t)val;

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  switch (attr)
    {
      case IEEE802154_ATTR_PHY_CHAN:
        req.attr = STM32_I8_PHY_CURRENT_CHANNEL;
        val[0] = attrval->phy.chan;
        break;
      case IEEE802154_ATTR_PHY_TX_POWER:
        req.attr = STM32_I8_PHY_TRANSMIT_POWER;
        val[0] = (uint8_t)(int8_t)attrval->phy.txpwr;
        break;
      case IEEE802154_ATTR_MAC_ASSOCIATION_PERMIT:
        req.attr = STM32_I8_ASSOCIATION_PERMIT;
        val[0] = attrval->mac.assocpermit;
        break;
      case IEEE802154_ATTR_MAC_AUTO_REQUEST:
        req.attr = STM32_I8_AUTO_REQUEST;
        val[0] = attrval->mac.autoreq;
        break;
      case IEEE802154_ATTR_MAC_BEACON_ORDER:
        req.attr = STM32_I8_BEACON_ORDER;
        val[0] = attrval->mac.beacon_order;
        break;
      case IEEE802154_ATTR_MAC_BSN:
        req.attr = STM32_I8_BSN;
        val[0] = attrval->mac.bsn;
        break;
      case IEEE802154_ATTR_MAC_COORD_EADDR:
        req.attr = STM32_I8_COORD_EXTENDED_ADDR;
        stm32_i8_geteaddr(val, attrval->mac.coordeaddr);
        break;
      case IEEE802154_ATTR_MAC_COORD_SADDR:
        req.attr = STM32_I8_COORD_SHORT_ADDR;
        IEEE802154_SADDRCOPY(val, attrval->mac.coordsaddr);
        break;
      case IEEE802154_ATTR_MAC_DSN:
        req.attr = STM32_I8_DSN;
        val[0] = attrval->mac.dsn;
        break;
      case IEEE802154_ATTR_MAC_MAX_CSMA_BACKOFFS:
        req.attr = STM32_I8_MAX_CSMA_BACKOFFS;
        val[0] = attrval->mac.max_csma_backoffs;
        break;
      case IEEE802154_ATTR_MAC_MIN_BE:
        req.attr = STM32_I8_MIN_BE;
        val[0] = attrval->mac.min_be;
        break;
      case IEEE802154_ATTR_MAC_PANID:
        req.attr = STM32_I8_PAN_ID;
        IEEE802154_PANIDCOPY(val, attrval->mac.panid);
        break;
      case IEEE802154_ATTR_MAC_PROMISCUOUS_MODE:
        req.attr = STM32_I8_PROMISCUOUS_MODE;
        val[0] = attrval->mac.promisc_mode;
        break;
      case IEEE802154_ATTR_MAC_RX_ON_WHEN_IDLE:
        req.attr = STM32_I8_RX_ON_WHEN_IDLE;
        val[0] = attrval->mac.rxonidle;
        break;
      case IEEE802154_ATTR_MAC_SADDR:
        req.attr = STM32_I8_SHORT_ADDRESS;
        IEEE802154_SADDRCOPY(val, attrval->mac.saddr);
        break;
      case IEEE802154_ATTR_MAC_SUPERFRAME_ORDER:
        req.attr = STM32_I8_SUPERFRAME_ORDER;
        val[0] = attrval->mac.superframeorder;
        break;
      case IEEE802154_ATTR_MAC_TRANSACTION_PERSIST_TIME:
        req.attr = STM32_I8_TRANSACTION_PERSIST;
        val[0] = attrval->mac.trans_persist_time & 0xff;
        val[1] = attrval->mac.trans_persist_time >> 8;
        break;
      case IEEE802154_ATTR_MAC_MAX_BE:
        req.attr = STM32_I8_MAX_BE;
        val[0] = attrval->mac.max_be;
        break;
      case IEEE802154_ATTR_MAC_MAX_FRAME_RETRIES:
        req.attr = STM32_I8_MAX_FRAME_RETRIES;
        val[0] = attrval->mac.max_retries;
        break;
      case IEEE802154_ATTR_MAC_RESPONSE_WAIT_TIME:
        req.attr = STM32_I8_RESPONSE_WAIT_TIME;
        val[0] = attrval->mac.resp_waittime;
        break;
      case IEEE802154_ATTR_MAC_EADDR:
        req.attr = STM32_I8_EXTENDED_ADDRESS;
        stm32_i8_geteaddr(val, attrval->mac.eaddr);
        break;
      default:
        nxmutex_unlock(&priv->lock);
        return -ENOTTY;
    }

  ret = stm32_i8_cmdcnf(priv, STM32_I8_SET_REQ, &req, sizeof(req),
                        STM32_I8_SET_CNF);
  if (ret >= 0)
    {
      ret = stm32_i8_status(priv->cnf[0]);
      if (ret == IEEE802154_STATUS_SUCCESS &&
          attr == IEEE802154_ATTR_MAC_PANID)
        {
          IEEE802154_PANIDCOPY(priv->panid, attrval->mac.panid);
        }
    }

  nxmutex_unlock(&priv->lock);
  return ret;
}

/****************************************************************************
 * Name: mac802154_req_start
 ****************************************************************************/

int mac802154_req_start(MACHANDLE mac,
                        FAR struct ieee802154_start_req_s *req)
{
  FAR struct stm32_i8mac_s *priv = (FAR struct stm32_i8mac_s *)mac;
  struct stm32_i8_start_req_s msg;
  uint32_t starttime = req->starttime;
  int ret;

  memset(&msg, 0, sizeof(msg));
  IEEE802154_PANIDCOPY(msg.panid, req->panid);
  msg.chan         = req->chan;
  msg.chpage       = req->chpage;
  memcpy(msg.starttime, &starttime, sizeof(msg.starttime));
  msg.beacon_order = req->beaconorder;
  msg.sf_order     = req->superframeorder;
  msg.pancoord     = req->pancoord;
  msg.battlifeext  = req->battlifeext;
  msg.coordrealign = req->coordrealign;

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  ret = stm32_i8_cmdcnf(priv, STM32_I8_START_REQ, &msg, sizeof(msg),
                        STM32_I8_START_CNF);
  if (ret >= 0 && priv->cnf[0] == 0)
    {
      IEEE802154_PANIDCOPY(priv->panid, req->panid);
      priv->devmode = req->pancoord ? IEEE802154_DEVMODE_PANCOORD :
                                      IEEE802154_DEVMODE_COORD;
    }

  return stm32_i8_reqdone(priv, ret);
}

/****************************************************************************
 * Name: mac802154_req_sync
 ****************************************************************************/

int mac802154_req_sync(MACHANDLE mac, FAR struct ieee802154_sync_req_s *req)
{
  FAR struct stm32_i8mac_s *priv = (FAR struct stm32_i8mac_s *)mac;
  struct stm32_i8_sync_req_s msg;
  int ret;

  memset(&msg, 0, sizeof(msg));
  msg.chan         = req->ch_num;
  msg.chpage       = req->ch_page;
  msg.track_beacon = req->track_beacon;

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  ret = stm32_i8_cmd(STM32_I8_SYNC_REQ, &msg, sizeof(msg));
  nxmutex_unlock(&priv->lock);
  return ret;
}

/****************************************************************************
 * Name: mac802154_req_poll
 ****************************************************************************/

int mac802154_req_poll(MACHANDLE mac, FAR struct ieee802154_poll_req_s *req)
{
  FAR struct stm32_i8mac_s *priv = (FAR struct stm32_i8mac_s *)mac;
  struct stm32_i8_poll_req_s msg;
  int ret;

  memset(&msg, 0, sizeof(msg));
  msg.coord_addr_mode = req->coordaddr.mode;
  stm32_i8_putaddr(&msg.coord_addr, &req->coordaddr);
  IEEE802154_PANIDCOPY(msg.coord_panid, req->coordaddr.panid);

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  ret = stm32_i8_cmd(STM32_I8_POLL_REQ, &msg, sizeof(msg));
  nxmutex_unlock(&priv->lock);
  return ret;
}

/****************************************************************************
 * Name: stm32_ieee802154_initialize
 *
 * Description:
 *   Boot CPU2 and start its IEEE 802.15.4 MAC.  The returned handle
 *   implements the MAC interface used by the MAC character device and
 *   network device.
 *
 * Returned Value:
 *   MAC handle on success; NULL on failure.
 *
 ****************************************************************************/

MACHANDLE stm32_ieee802154_initialize(void)
{
  FAR struct stm32_i8mac_s *priv = &g_i8mac;
  size_t size;
  int ret;

  memset(priv, 0, sizeof(*priv));
  nxmutex_init(&priv->lock);
  nxsem_init(&priv->readysem, 0, 0);
  nxsem_init(&priv->cnfsem, 0, 0);
  nxsem_init(&priv->txsem, 0, CONFIG_STM32_IEEE802154_NTXBUF);
  sq_init(&priv->primq);

  priv->cnfid   = STM32_I8_NO_CNF;
  priv->devmode = IEEE802154_DEVMODE_ENDPOINT;
  IEEE802154_PANIDCOPY(priv->panid, IEEE802154_PANID_UNSPEC);

  priv->msdu = stm32_mbox_macbuf(&size);
  priv->attr = &priv->msdu[CONFIG_STM32_IEEE802154_NTXBUF *
                           STM32_MBOX_MACMSDU_SIZE];
  DEBUGASSERT(size == CONFIG_STM32_IEEE802154_NTXBUF *
                      STM32_MBOX_MACMSDU_SIZE + STM32_MBOX_MACATTR_SIZE);

  ieee802154_primitivepool_initialize();

  /* Boot CPU2, the MAC is started once CPU2 reports it is ready */

  stm32_mboxinitialize(stm32_i8_sysevt);
  stm32_mboxenable();

  ret = nxsem_tickwait_uninterruptible(&priv->readysem,
                                       STM32_I8_READY_TIMEOUT);
  if (ret < 0 || priv->initstatus < 0)
    {
      wlerr("ERROR: CPU2 MAC not started: %d %d\n", ret, priv->initstatus);
      return NULL;
    }

  return (MACHANDLE)priv;
}
