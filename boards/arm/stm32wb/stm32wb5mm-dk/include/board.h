/****************************************************************************
 * boards/arm/stm32wb/stm32wb5mm-dk/include/board.h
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

#ifndef __BOARDS_ARM_STM32WB_STM32WB5MM_DK_INCLUDE_BOARD_H
#define __BOARDS_ARM_STM32WB_STM32WB5MM_DK_INCLUDE_BOARD_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#ifndef __ASSEMBLY__
#  include <stdint.h>
#endif

#include "stm32wb5mm-dk.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* DMA Channel Selections ***************************************************/

#define DMAMAP_SPI1_RX       DMAMAP_SPI1_RX_0
#define DMAMAP_SPI1_TX       DMAMAP_SPI1_TX_0
#define DMAMAP_SPI2_RX       DMAMAP_SPI2_RX_0
#define DMAMAP_SPI2_TX       DMAMAP_SPI2_TX_0
#define DMAMAP_USART1_RX     DMAMAP_USART1_RX_0
#define DMAMAP_USART1_TX     DMAMAP_USART1_TX_0
#define DMAMAP_LPUART1_RX    DMAMAP_LPUART1_RX_0
#define DMAMAP_LPUART1_TX    DMAMAP_LPUART1_TX_0
#define DMAMAP_QUADSPI       DMAMAP_QSPI_0

/* Alternate Function Pin Selections ****************************************/

/* USART1 is connected to the on-board ST-LINK virtual COM port. */

#define GPIO_USART1_RX       GPIO_USART1_RX_2       /* PB7 */
#define GPIO_USART1_TX       GPIO_USART1_TX_2       /* PB6 */

/* LPUART1 is available on the STMod+ connector. */

#define GPIO_LPUART1_RX      GPIO_LPUART1_RX_4      /* PC0 */
#define GPIO_LPUART1_TX      GPIO_LPUART1_TX_2      /* PB5 */
#define GPIO_LPUART1_CTS     GPIO_LPUART1_CTS_1     /* PA6 */
#define GPIO_LPUART1_RTS     GPIO_LPUART1_RTS_DE_2  /* PB12 */

/* I2C1 is available on the Arduino and STMod+ connectors. */

#define GPIO_I2C1_SCL        GPIO_I2C1_SCL_2        /* PB8 */
#define GPIO_I2C1_SDA        GPIO_I2C1_SDA_3        /* PA10 */

/* I2C3 connects the on-board environmental and motion sensors. */

#define GPIO_I2C3_SCL        GPIO_I2C3_SCL_3        /* PB13 */
#define GPIO_I2C3_SDA        GPIO_I2C3_SDA_2        /* PB11 */

/* SPI1 connects the on-board OLED display. */

#define GPIO_SPI1_SCK        GPIO_SPI1_SCK_1        /* PA1 */
#define GPIO_SPI1_MISO       GPIO_SPI1_MISO_3       /* PB4 */
#define GPIO_SPI1_MOSI       GPIO_SPI1_MOSI_1       /* PA7 */

/* SPI2 is available on the STMod+ connector. */

#define GPIO_SPI2_NSS        GPIO_SPI2_NSS_3        /* PD0 */
#define GPIO_SPI2_SCK        GPIO_SPI2_SCK_3        /* PD1 */
#define GPIO_SPI2_MISO       GPIO_SPI2_MISO_1       /* PB14 */
#define GPIO_SPI2_MOSI       GPIO_SPI2_MOSI_1       /* PB15 */

/* The on-board S25FL128S QSPI flash. */

#define GPIO_QSPI_CS         (GPIO_QSPI_NCS_3 | GPIO_FLOAT | \
                              GPIO_PUSHPULL | GPIO_SPEED_50MHz) /* PD3 */
#define GPIO_QSPI_SCK        (GPIO_QSPI_CLK_1 | GPIO_FLOAT | \
                              GPIO_PUSHPULL | GPIO_SPEED_50MHz) /* PA3 */
#define GPIO_QSPI_IO0        (GPIO_QSPI_BK1_IO0_1 | GPIO_FLOAT | \
                              GPIO_PUSHPULL | GPIO_SPEED_50MHz) /* PB9 */
#define GPIO_QSPI_IO1        (GPIO_QSPI_BK1_IO1_2 | GPIO_FLOAT | \
                              GPIO_PUSHPULL | GPIO_SPEED_50MHz) /* PD5 */
#define GPIO_QSPI_IO2        (GPIO_QSPI_BK1_IO2_2 | GPIO_FLOAT | \
                              GPIO_PUSHPULL | GPIO_SPEED_50MHz) /* PD6 */
#define GPIO_QSPI_IO3        (GPIO_QSPI_BK1_IO3_2 | GPIO_FLOAT | \
                              GPIO_PUSHPULL | GPIO_SPEED_50MHz) /* PD7 */

/* The board BSP samples QSPI data one half-cycle after the clock edge. */

#define STM32_QSPI_SAMPLE_SHIFT  1

/* RGB LED ******************************************************************/

#define BOARD_LED_RED        0
#define BOARD_LED_GREEN      1
#define BOARD_LED_BLUE       2
#define BOARD_NLEDS          3

#define BOARD_LED_RED_BIT    (1 << BOARD_LED_RED)
#define BOARD_LED_GREEN_BIT  (1 << BOARD_LED_GREEN)
#define BOARD_LED_BLUE_BIT   (1 << BOARD_LED_BLUE)

/* Buttons ******************************************************************/

#define BUTTON_USER1         0
#define BUTTON_USER2         1
#define NUM_BUTTONS          2

#define BUTTON_USER1_BIT     (1 << BUTTON_USER1)
#define BUTTON_USER2_BIT     (1 << BUTTON_USER2)

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifndef __ASSEMBLY__

#undef EXTERN
#if defined(__cplusplus)
#define EXTERN extern "C"
extern "C"
{
#else
#define EXTERN extern
#endif

void stm32_board_initialize(void);

#undef EXTERN
#if defined(__cplusplus)
}
#endif

#endif /* __ASSEMBLY__ */
#endif /* __BOARDS_ARM_STM32WB_STM32WB5MM_DK_INCLUDE_BOARD_H */
