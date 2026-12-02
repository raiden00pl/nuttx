/****************************************************************************
 * arch/arm/src/stm32u5/stm32_otg_phyif.h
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

#ifndef __ARCH_ARM_SRC_STM32U5_STM32_OTG_PHYIF_H
#define __ARCH_ARM_SRC_STM32U5_STM32_OTG_PHYIF_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <errno.h>

#include <arch/board/board.h>

#include "arm_internal.h"
#include "hardware/stm32_rcc.h"
#include "hardware/stm32u5xx_pwr.h"
#include "hardware/stm32u5xx_syscfg.h"
#include "stm32_pwr.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#ifdef CONFIG_STM32_OTGHS
/* OTG HS uses the embedded HS PHY, clocked from HSE */

#  define STM32_OTG_EMBEDDED_HSPHY 1

#  if !defined(STM32_HSE_FREQUENCY)
#    error "OTG HS needs STM32_HSE_FREQUENCY in board.h"
#  elif STM32_HSE_FREQUENCY == 16000000
#    define STM32_OTGHS_PHY_CLKSEL SYSCFG_OTGHSPHYCR_CLKSEL_16MHZ
#  elif STM32_HSE_FREQUENCY == 19200000
#    define STM32_OTGHS_PHY_CLKSEL SYSCFG_OTGHSPHYCR_CLKSEL_19_2MHZ
#  elif STM32_HSE_FREQUENCY == 20000000
#    define STM32_OTGHS_PHY_CLKSEL SYSCFG_OTGHSPHYCR_CLKSEL_20MHZ
#  elif STM32_HSE_FREQUENCY == 24000000
#    define STM32_OTGHS_PHY_CLKSEL SYSCFG_OTGHSPHYCR_CLKSEL_24MHZ
#  elif STM32_HSE_FREQUENCY == 26000000
#    define STM32_OTGHS_PHY_CLKSEL SYSCFG_OTGHSPHYCR_CLKSEL_26MHZ
#  elif STM32_HSE_FREQUENCY == 32000000
#    define STM32_OTGHS_PHY_CLKSEL SYSCFG_OTGHSPHYCR_CLKSEL_32MHZ
#  else
#    error "Unsupported OTG HS PHY clock (16/19.2/20/24/26/32 MHz HSE)"
#  endif

/* The HS PHY supply needs voltage range 1 or 2 */

#  if STM32_SYSCLK_FREQUENCY <= 55000000
#    error "OTG HS needs SYSCLK > 55 MHz (voltage range 1 or 2)"
#  endif
#endif

/****************************************************************************
 * Inline Functions
 ****************************************************************************/

/* Mark VDDUSB valid (PWR_SVMCR.USV); for OTG HS also power and enable the
 * HS PHY.  Sequence as ST HAL HAL_PCD_MspInit() for NUCLEO-U5A5ZJ-Q.
 */

static inline int stm32_otg_phyinit(void)
{
  stm32_pwr_enableclk(true);
  modifyreg32(STM32_PWR_SVMCR, 0, PWR_SVMCR_USV);

#ifdef CONFIG_STM32_OTGHS
  modifyreg32(STM32_RCC_APB3ENR, 0, RCC_APB3ENR_SYSCFGEN);
  modifyreg32(STM32_SYSCFG_OTGHSPHYCR, SYSCFG_OTGHSPHYCR_CLKSEL_MASK,
              STM32_OTGHS_PHY_CLKSEL);
  modifyreg32(STM32_PWR_VOSR, 0, PWR_VOSR_USBPWREN | PWR_VOSR_USBBOOSTEN);
  modifyreg32(STM32_SYSCFG_OTGHSPHYCR, 0, SYSCFG_OTGHSPHYCR_EN);
#endif

  return OK;
}

#endif /* __ARCH_ARM_SRC_STM32U5_STM32_OTG_PHYIF_H */
