/****************************************************************************
 * arch/arm/src/stm32f7/stm32_otg_phyif.h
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

#ifndef __ARCH_ARM_SRC_STM32F7_STM32_OTG_PHYIF_H
#define __ARCH_ARM_SRC_STM32F7_STM32_OTG_PHYIF_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <stdint.h>

#include <nuttx/arch.h>

#include "arm_internal.h"
#include "hardware/stm32_usbphyc.h"

/****************************************************************************
 * Inline Functions
 ****************************************************************************/

/* The OTG cores need no PHY or supply setup before use */

static inline int stm32_otg_phyinit(void)
{
  return 0;
}

#ifdef CONFIG_STM32_OTGHS_INTERNAL_ULPI
/* Start the embedded HS PHY: LDO, then the PHY PLL for a 25 MHz HSE */

static inline void stm32_otg_utmiinit(void)
{
  uint32_t regval;

  putreg32(USBPHYC_LDO_ENABLE, STM32_USBPHYC_LDO);
  while ((getreg32(STM32_USBPHYC_LDO) & USBPHYC_LDO_STATUS) == 0)
    {
    }

  putreg32(USBPHYC_PLL1_SEL_25MHz, STM32_USBPHYC_PLL1);

  regval  = getreg32(STM32_USBPHYC_TUNE);
  regval |= 0x00000f13;
  putreg32(regval, STM32_USBPHYC_TUNE);

  regval  = getreg32(STM32_USBPHYC_PLL1);
  regval |= USBPHYC_PLL1_EN;
  putreg32(regval, STM32_USBPHYC_PLL1);

  /* The PHY clock needs 2 ms to settle */

  up_udelay(2000);
}
#endif

#endif /* __ARCH_ARM_SRC_STM32F7_STM32_OTG_PHYIF_H */
