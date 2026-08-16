/****************************************************************************
 * boards/arm/stm32wb/stm32wb5mm-dk/src/stm32wb5mm-dk.h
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

#ifndef __BOARDS_ARM_STM32WB_STM32WB5MM_DK_SRC_STM32WB5MM_DK_H
#define __BOARDS_ARM_STM32WB_STM32WB5MM_DK_SRC_STM32WB5MM_DK_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#include <nuttx/compiler.h>

#include <stdint.h>

#include <arch/board/board.h>

#include "stm32wb_gpio.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* Device paths *************************************************************/

#define STM32WB5MM_DK_BUTTONS_DEVPATH  "/dev/buttons"
#define STM32WB5MM_DK_FLASH_DEVPATH    "/dev/mtd0"
#define LED_DRIVER_PATH                 "/dev/userleds"

/* RGB LED ******************************************************************/

/* PA7 is shared by the TLC59731 serial input and the OLED SPI1 MOSI signal.
 * PH1 selects the LED controller while it is being programmed.
 */

#define GPIO_RGBLED_SDI       (GPIO_OUTPUT | GPIO_PUSHPULL | \
                               GPIO_SPEED_50MHz | GPIO_OUTPUT_CLEAR | \
                               GPIO_PORTA | GPIO_PIN7)
#define GPIO_RGBLED_SELECT    (GPIO_OUTPUT | GPIO_PUSHPULL | \
                               GPIO_SPEED_50MHz | GPIO_OUTPUT_CLEAR | \
                               GPIO_PORTH | GPIO_PIN1)

/* Buttons are active low and require their internal pull-ups. */

#define MIN_IRQBUTTON         BUTTON_USER1
#define MAX_IRQBUTTON         BUTTON_USER2
#define NUM_IRQBUTTONS        2

#define GPIO_BTN_USER1        (GPIO_INPUT | GPIO_PULLUP | GPIO_EXTI | \
                               GPIO_PORTC | GPIO_PIN12)
#define GPIO_BTN_USER2        (GPIO_INPUT | GPIO_PULLUP | GPIO_EXTI | \
                               GPIO_PORTC | GPIO_PIN13)

/* OLED display *************************************************************/

#define GPIO_OLED_CS          (GPIO_OUTPUT | GPIO_PUSHPULL | \
                               GPIO_SPEED_50MHz | GPIO_OUTPUT_SET | \
                               GPIO_PORTH | GPIO_PIN0)
#define GPIO_OLED_CMD         (GPIO_OUTPUT | GPIO_PUSHPULL | \
                               GPIO_SPEED_50MHz | GPIO_OUTPUT_CLEAR | \
                               GPIO_PORTC | GPIO_PIN9)

/* STMod+ SPI chip select. */

#define GPIO_SPI2_CS          (GPIO_OUTPUT | GPIO_PUSHPULL | \
                               GPIO_SPEED_50MHz | GPIO_OUTPUT_SET | \
                               GPIO_PORTD | GPIO_PIN0)

/* On-board sensor interrupt signals. */

#define GPIO_TOF_INT          (GPIO_INPUT | GPIO_FLOAT | GPIO_EXTI | \
                               GPIO_PORTD | GPIO_PIN9)
#define GPIO_MOTION_INT       (GPIO_INPUT | GPIO_FLOAT | GPIO_EXTI | \
                               GPIO_PORTD | GPIO_PIN2)
#define GPIO_TEMP_INT         (GPIO_INPUT | GPIO_FLOAT | GPIO_EXTI | \
                               GPIO_PORTE | GPIO_PIN1)

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifndef __ASSEMBLY__

struct spi_dev_s;

int stm32_bringup(void);

#if defined(CONFIG_STM32_SPI1) || defined(CONFIG_STM32_SPI2)
void stm32_spidev_initialize(void);
#  ifdef CONFIG_SPI_DRIVER
int stm32_spiregister(void);
#  endif
#endif

void stm32_rgbled_write(uint32_t ledset);

#endif /* __ASSEMBLY__ */
#endif /* __BOARDS_ARM_STM32WB_STM32WB5MM_DK_SRC_STM32WB5MM_DK_H */
