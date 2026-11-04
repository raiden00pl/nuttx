/****************************************************************************
 * arch/arm/src/stm32wb/stm32wb_ieee802154.h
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

#ifndef __ARCH_ARM_SRC_STM32WB_STM32WB_IEEE802154_H
#define __ARCH_ARM_SRC_STM32WB_STM32WB_IEEE802154_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <nuttx/wireless/ieee802154/ieee802154_mac.h>

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef __cplusplus
extern "C"
{
#endif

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

MACHANDLE stm32_ieee802154_initialize(void);

#ifdef __cplusplus
}
#endif

#endif /* __ARCH_ARM_SRC_STM32WB_STM32WB_IEEE802154_H */
