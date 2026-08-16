/****************************************************************************
 * boards/arm/stm32wb/stm32wb5mm-dk/src/stm32_rgbled.c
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

#include <stdbool.h>
#include <stdint.h>

#include <nuttx/arch.h>
#include <nuttx/irq.h>
#include <nuttx/spi/spi.h>

#include "stm32wb_gpio.h"
#include "stm32_spi.h"

#include "stm32wb5mm-dk.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define TLC59731_COMMAND       0x3a
#define TLC59731_DELAY_US      5
#define TLC59731_TCYCLE0_US    20
#define TLC59731_TCYCLE1_US    5

/****************************************************************************
 * Public Data
 ****************************************************************************/

#ifdef CONFIG_STM32_SPI1
extern struct spi_dev_s *g_spi1;
#endif

/****************************************************************************
 * Private Functions
 ****************************************************************************/

static void stm32_rgbled_sendbit(bool bit)
{
  stm32_gpiowrite(GPIO_RGBLED_SDI, true);
  up_udelay(TLC59731_DELAY_US);
  stm32_gpiowrite(GPIO_RGBLED_SDI, false);
  up_udelay(TLC59731_DELAY_US);

  if (bit)
    {
      stm32_gpiowrite(GPIO_RGBLED_SDI, true);
      up_udelay(TLC59731_DELAY_US);
      stm32_gpiowrite(GPIO_RGBLED_SDI, false);
      up_udelay(TLC59731_TCYCLE1_US);
    }
  else
    {
      up_udelay(TLC59731_TCYCLE0_US);
    }
}

static void stm32_rgbled_sendbyte(uint8_t value)
{
  int bit;

  for (bit = 7; bit >= 0; bit--)
    {
      stm32_rgbled_sendbit((value & (1 << bit)) != 0);
    }
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: stm32_rgbled_write
 *
 * Description:
 *   Update the TLC59731 RGB LED controller.  The serial data pin is shared
 *   with SPI1 MOSI, so the SPI bus is locked while the GPIO is repurposed
 *   and the alternate-function configuration is restored afterwards.
 *
 ****************************************************************************/

void stm32_rgbled_write(uint32_t ledset)
{
  irqstate_t flags;
  uint8_t red;
  uint8_t green;
  uint8_t blue;

  red   = (ledset & BOARD_LED_RED_BIT) != 0 ? UINT8_MAX : 0;
  green = (ledset & BOARD_LED_GREEN_BIT) != 0 ? UINT8_MAX : 0;
  blue  = (ledset & BOARD_LED_BLUE_BIT) != 0 ? UINT8_MAX : 0;

#ifdef CONFIG_STM32_SPI1
  if (g_spi1 != NULL)
    {
      SPI_LOCK(g_spi1, true);
    }
#endif

  stm32_configgpio(GPIO_RGBLED_SDI);
  stm32_configgpio(GPIO_RGBLED_SELECT);

  /* Enable grayscale control and allow the selector to settle. */

  stm32_gpiowrite(GPIO_RGBLED_SELECT, false);
  stm32_gpiowrite(GPIO_RGBLED_SDI, false);
  up_mdelay(10);
  stm32_gpiowrite(GPIO_RGBLED_SELECT, true);

  /* Timing must remain uninterrupted for the TLC59731 transaction. */

  flags = enter_critical_section();

  stm32_gpiowrite(GPIO_RGBLED_SDI, false);
  up_udelay(TLC59731_DELAY_US);
  stm32_gpiowrite(GPIO_RGBLED_SDI, true);
  up_udelay(TLC59731_TCYCLE0_US);
  stm32_gpiowrite(GPIO_RGBLED_SDI, false);
  up_udelay(TLC59731_DELAY_US);
  stm32_gpiowrite(GPIO_RGBLED_SDI, true);
  up_udelay(TLC59731_TCYCLE0_US);

  stm32_rgbled_sendbyte(TLC59731_COMMAND);
  stm32_rgbled_sendbyte(red);
  stm32_rgbled_sendbyte(green);
  stm32_rgbled_sendbyte(blue);

  stm32_gpiowrite(GPIO_RGBLED_SELECT, false);
  stm32_gpiowrite(GPIO_RGBLED_SDI, false);

  leave_critical_section(flags);

#ifdef CONFIG_STM32_SPI1
  stm32_configgpio(GPIO_SPI1_MOSI);

  if (g_spi1 != NULL)
    {
      SPI_LOCK(g_spi1, false);
    }
#endif
}
