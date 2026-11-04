/****************************************************************************
 * arch/arm/src/stm32wb/stm32wb_mbox.h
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

#ifndef __ARCH_ARM_SRC_STM32WB_STM32WB_MBOX_H
#define __ARCH_ARM_SRC_STM32WB_STM32WB_MBOX_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdint.h>

#include "stm32wb_mbox_list.h"
#include "stm32wb_mbox_shci.h"

/****************************************************************************
 * Pre-Processor Declarations
 ****************************************************************************/

/* Mailbox channels */

#define STM32_MBOX_BLEEVT_CHANNEL       1
#define STM32_MBOX_BLECMD_CHANNEL       1
#define STM32_MBOX_SYSEVT_CHANNEL       2
#define STM32_MBOX_SYSCMD_CHANNEL       2
#define STM32_MBOX_MACCMD_CHANNEL       3
#define STM32_MBOX_MACNTF_CHANNEL       3
#define STM32_MBOX_EVT_RELEASE_CHANNEL  4
#define STM32_MBOX_TRACES_CHANNEL       4
#define STM32_MBOX_BLEACL_CHANNEL       6

/* Mailbox packet types */

#define STM32_MBOX_HCICMD               0x01
#define STM32_MBOX_HCIACL               0x02
#define STM32_MBOX_HCIEVT               0x04
#define STM32_MBOX_MACCMD               0x08
#define STM32_MBOX_MACACK               0x0d
#define STM32_MBOX_SYSCMD               0x10
#define STM32_MBOX_SYSEVT               0x12
#define STM32_MBOX_SYSACK               0xe0

/* Mailbox configuration helpers */

#define STM32_MBOX_BLE_ATT_DEFAULT_MTU  23
#define STM32_MBOX_C2_MEM_BLOCK_SZ      32

#define DIV_UP(a, b)    (((a) + (b) - 1) / (b))

/* Shared data referenced by MAC commands: one buffer per pending MSDU and
 * one for the attribute value of a set request.
 */

#define STM32_MBOX_MACMSDU_SIZE         128
#define STM32_MBOX_MACATTR_SIZE         64

#define STM32_MBOX_DEFAULT_BLE_PREP_WRITE_NUM(max_mtu) \
  (DIV_UP((max_mtu), STM32_MBOX_BLE_ATT_DEFAULT_MTU - 5) * 2)

#define STM32_MBOX_DEFAULT_C2_MEM_BLOCK_NUM(max_mtu, max_conn, pw) \
  ((pw) + ((max_conn) + 1) * (DIV_UP((max_mtu) + 4, STM32_MBOX_C2_MEM_BLOCK_SZ) + 2))

/****************************************************************************
 * Public Types
 ****************************************************************************/

/* Mailbox packet headers */

begin_packed_struct struct stm32_mbox_evt_hdr_s
{
  uint8_t                       evt;
  uint8_t                       len;
} end_packed_struct;

begin_packed_struct struct stm32_mbox_cmd_hdr_s
{
  uint16_t                      opcode;
  uint8_t                       param_len;
} end_packed_struct;

begin_packed_struct struct stm32_mbox_acl_hdr_s
{
  uint16_t                      handle;
  uint16_t                      len;
} end_packed_struct;

/* Mailbox data transfer packets */

begin_packed_struct struct stm32_mbox_evt_s
{
  uint8_t                       type;
  union
    {
      struct stm32_mbox_evt_hdr_s evt_hdr;
      struct stm32_mbox_acl_hdr_s acl_hdr;
    };
} end_packed_struct;

begin_packed_struct struct stm32_mbox_cmd_s
{
  stm32_mbox_list_t           list_hdr;
  uint8_t                       type;
  union
  {
    struct stm32_mbox_cmd_hdr_s cmd_hdr;
    struct stm32_mbox_acl_hdr_s acl_hdr;
  };
} end_packed_struct;

/* Mailbox receive event handler type */

typedef int (*stm32_mbox_evt_handler_t)(struct stm32_mbox_evt_s *);

/* Mailbox MAC notification handler type */

typedef void (*stm32_mbox_mac_handler_t)(const uint8_t *payload,
                                         size_t len);

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

/****************************************************************************
 * Name: stm32_mboxinitialize
 *
 * Description:
 *   Initialize mailbox driver memory.
 *
 * Input Parameters:
 *   evt_handler - the function to call on event receive
 *
 ****************************************************************************/

void stm32_mboxinitialize(stm32_mbox_evt_handler_t evt_handler);

/****************************************************************************
 * Name: stm32_mboxenable
 *
 * Description:
 *   Enable mailbox hardware and start communication.  The CPU2 responses
 *   with C2Ready event on success.
 *
 ****************************************************************************/

void stm32_mboxenable(void);

/****************************************************************************
 * Name: stm32_mbox_syscmd
 *
 * Description:
 *   Send command over mailbox system channel.  Command data must be
 *   prepended with HCI header.
 *
 ****************************************************************************/

int stm32_mbox_syscmd(void *data, size_t len);

/****************************************************************************
 * Name: stm32_mbox_blecmd
 *
 * Description:
 *   Send command over mailbox BLE channel.  Command data must be
 *   prepended with HCI header.
 *
 ****************************************************************************/

int stm32_mbox_blecmd(void *data, size_t len);

/****************************************************************************
 * Name: stm32_mbox_bleacl
 *
 * Description:
 *   Send BLE ACL data over mailbox BLE ACL channel.  Data must be
 *   prepended with HCI ACL header.
 *
 ****************************************************************************/

int stm32_mbox_bleacl(void *data, size_t len);

/****************************************************************************
 * Name: stm32_mbox_bleinit
 *
 * Description:
 *   Initialize and start BLE subsystem with provided configuration params.
 *
 ****************************************************************************/

void stm32_mbox_bleinit(struct stm32_shci_ble_init_cfg_s *params);

#ifdef CONFIG_STM32_IEEE802154
/****************************************************************************
 * Name: stm32_mbox_macinit
 *
 * Description:
 *   Initialize the MAC 802.15.4 channel and start the CPU2 MAC.  Each
 *   notification is passed to the handler from the high priority work
 *   queue and acknowledged once the handler returns.
 *
 ****************************************************************************/

void stm32_mbox_macinit(stm32_mbox_mac_handler_t handler);

/****************************************************************************
 * Name: stm32_mbox_maccmd
 *
 * Description:
 *   Send a command over the MAC 802.15.4 channel and wait for the CPU2
 *   response.  The response status is returned in status.
 *
 ****************************************************************************/

int stm32_mbox_maccmd(uint16_t opcode, const void *param, size_t len,
                      uint8_t *status);

/****************************************************************************
 * Name: stm32_mbox_macbuf
 *
 * Description:
 *   Return the shared memory buffer for data referenced by MAC commands.
 *
 ****************************************************************************/

uint8_t *stm32_mbox_macbuf(size_t *size);
#endif

#endif /* __ARCH_ARM_SRC_STM32WB_STM32WB_MBOX_H */
