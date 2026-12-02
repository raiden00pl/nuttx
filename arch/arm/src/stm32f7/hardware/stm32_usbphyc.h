/****************************************************************************
 * arch/arm/src/stm32f7/hardware/stm32_usbphyc.h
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

#ifndef __ARCH_ARM_SRC_STM32F7_HARDWARE_STM32_USBPHYC_H
#define __ARCH_ARM_SRC_STM32F7_HARDWARE_STM32_USBPHYC_H

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Embedded USB HS PHY controller (F72x/F73x) */

/* Register Offsets *********************************************************/

#define STM32_USBPHYC_PLL1_OFFSET     0x0000 /* USBPHYC PLL1 control register */
#define STM32_USBPHYC_TUNE_OFFSET     0x000c /* USBPHYC tuning control register */
#define STM32_USBPHYC_LDO_OFFSET      0x0018 /* USBPHYC LDO control and status register */

/* Register Addresses *******************************************************/

#define STM32_USBPHYC_PLL1            (STM32_USBPHYC_BASE+STM32_USBPHYC_PLL1_OFFSET)
#define STM32_USBPHYC_TUNE            (STM32_USBPHYC_BASE+STM32_USBPHYC_TUNE_OFFSET)
#define STM32_USBPHYC_LDO             (STM32_USBPHYC_BASE+STM32_USBPHYC_LDO_OFFSET)

/* Register Bitfield Definitions ********************************************/

/* USBPHYC PLL1 control register */

#define USBPHYC_PLL1_EN                 (1 << 0)  /* Bit 0: Enable the PLL1 inside PHY */
#define USBPHYC_PLL1_SEL_SHIFT          (1)       /* Bits 1-3: Controls the PHY PLL1 input clock frequency selection */
#define USBPHYC_PLL1_SEL_MASK           (7 << USBPHYC_PLL1_SEL_SHIFT)
#  define USBPHYC_PLL1_SEL_12MHz        (0 << USBPHYC_PLL1_SEL_SHIFT)  /* 12 MHz */
#  define USBPHYC_PLL1_SEL_12_5MHz      (1 << USBPHYC_PLL1_SEL_SHIFT)  /* 12.5 MHz */
#  define USBPHYC_PLL1_SEL_12_5bMHz     (2 << USBPHYC_PLL1_SEL_SHIFT)  /* 12.5 MHz */
#  define USBPHYC_PLL1_SEL_16MHz        (3 << USBPHYC_PLL1_SEL_SHIFT)  /* 16 MHz */
#  define USBPHYC_PLL1_SEL_24MHz        (4 << USBPHYC_PLL1_SEL_SHIFT)  /* 24 MHz */
#  define USBPHYC_PLL1_SEL_25MHz        (5 << USBPHYC_PLL1_SEL_SHIFT)  /* 25 MHz */
#  define USBPHYC_PLL1_SEL_25bMHz       (6 << USBPHYC_PLL1_SEL_SHIFT)  /* 25 MHz */

/* USBPHYC tuning control register */

#define USBPHYC_TUNE_INCURREN           (1 << 0)  /* Bit 0: Controls the current boosting function */
#define USBPHYC_TUNE_INCURRINT          (1 << 1)  /* Bit 1: Controls PHY current boosting */
#define USBPHYC_TUNE_LFSCAPEN           (1 << 2)  /* Bit 2: Enables the Low Full Speed feedback capacitor */
#define USBPHYC_TUNE_HSDRVSLEW          (1 << 3)  /* Bit 3: Controls the HS driver slew rate */
#define USBPHYC_TUNE_HSDRVDCLEV         (1 << 4)  /* Bit 4: Decreases the HS driver DC level */
#define USBPHYC_TUNE_HSDRVDCCUR         (1 << 5)  /* Bit 5: Increases the HS Driver DC level. Not applicable
                                                   *        during the HS Test J and Test K data transfer */
#define USBPHYC_TUNE_HSDRVCURINCR       (1 << 6)  /* Bit 6: Enable the HS driver current increase feature */
#define USBPHYC_TUNE_FSDRVRFADJ         (1 << 7)  /* Bit 7: Tuning pin to adjust the full speed rise/fall time */
#define USBPHYC_TUNE_HSDRVRFRED         (1 << 8)  /* Bit 8: High Speed rise-fall reduction enable */
#define USBPHYC_TUNE_HSDRVCHKITRM_SHIFT (9)       /* Bits 9-12 : HS Driver current trimming pins for choke compensation */
#define USBPHYC_TUNE_HSDRVCHKITRM_MASK  (0xF << USBPHYC_TUNE_HSDRVCHKITRM_SHIFT)
#define USBPHYC_TUNE_HSDRVCHKZTRM_SHIFT (13)      /* Bits 13-14 : Controls the PHY bus HS driver impedance tuning for choke  */
#define USBPHYC_TUNE_HSDRVCHKZTRM_MASK  (3 << USBPHYC_TUNE_HSDRVCHKZTRM_SHIFT)
#define USBPHYC_TUNE_SQLCHCTL_SHIFT     (15)      /* Bits 15-16 :  Adjust the squelch DC threshold value */
#define USBPHYC_TUNE_SQLCHCTL_MASK      (3 << USBPHYC_TUNE_SQLCHCTL_SHIFT)
#define USBPHYC_TUNE_HDRXGNEQEN         (1 << 17) /* Bit 17: Enables the HS Rx Gain Equalizer */
#define USBPHYC_TUNE_STAGSEL            (1 << 18) /* Bit 18: HS Tx staggering enable */
#define USBPHYC_TUNE_HSFALLPREEM        (1 << 19) /* Bit 19: HS Fall time control of single ended signals during pre-emphasis */
#define USBPHYC_TUNE_HSRXOFF_SHIFT      (20)      /* Bits 20-21 : HS Receiver Offset adjustment  */
#define USBPHYC_TUNE_HSRXOFF_MASK       (3 << USBPHYC_TUNE_HSRXOFF_SHIFT)
#define USBPHYC_TUNE_SHTCCTCTLPROT      (1 << 22) /* Bit 22: Enables the short circuit protection circuitry in LS/FS driver */
#define USBPHYC_TUNE_SQLBYP             (1 << 23) /* Bit 23: This pin is used to bypass the squelch inter-locking circuitry */

/* USBPHYC LDO control and status register */

#define USBPHYC_LDO_USED                (1 << 0)  /* Bit 0: Indicates the presence of the LDO in the chip. */
#define USBPHYC_LDO_STATUS              (1 << 1)  /* Bit 1: Monitors the status of the PHY's LDO. */

#define USBPHYC_LDO_ENABLE             (1 << 2)  /* Bit 2: Controls disable of the High Speed PHY's LDO. */

#endif /* __ARCH_ARM_SRC_STM32F7_HARDWARE_STM32_USBPHYC_H */
