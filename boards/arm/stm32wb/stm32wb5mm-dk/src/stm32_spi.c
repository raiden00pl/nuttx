/****************************************************************************
 * boards/arm/stm32wb/stm32wb5mm-dk/src/stm32_spi.c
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
#include <stdbool.h>
#include <stdint.h>

#include <nuttx/debug.h>
#include <nuttx/spi/spi.h>
#include <nuttx/spi/spi_transfer.h>

#include "stm32wb_gpio.h"
#include "stm32_spi.h"

#include "stm32wb5mm-dk.h"

#if defined(CONFIG_STM32_SPI1) || defined(CONFIG_STM32_SPI2)

/****************************************************************************
 * Public Data
 ****************************************************************************/

#ifdef CONFIG_STM32_SPI1
struct spi_dev_s *g_spi1;
#endif

#ifdef CONFIG_STM32_SPI2
struct spi_dev_s *g_spi2;
#endif

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: stm32_spidev_initialize
 ****************************************************************************/

void stm32_spidev_initialize(void)
{
#ifdef CONFIG_STM32_SPI1
  g_spi1 = stm32_spibus_initialize(1);
  if (g_spi1 == NULL)
    {
      spierr("ERROR: Failed to initialize SPI1\n");
    }

#  ifdef CONFIG_LCD_SSD1306_SPI
  stm32_configgpio(GPIO_OLED_CS);
  stm32_configgpio(GPIO_OLED_CMD);
#  endif
#endif

#ifdef CONFIG_STM32_SPI2
  g_spi2 = stm32_spibus_initialize(2);
  if (g_spi2 == NULL)
    {
      spierr("ERROR: Failed to initialize SPI2\n");
    }

  stm32_configgpio(GPIO_SPI2_CS);
#endif
}

/****************************************************************************
 * Name: stm32_spiregister
 ****************************************************************************/

#ifdef CONFIG_SPI_DRIVER
int stm32_spiregister(void)
{
  int ret = OK;
  int tmp;

#ifdef CONFIG_STM32_SPI1
  if (g_spi1 != NULL)
    {
      tmp = spi_register(g_spi1, 1);
      if (tmp < 0)
        {
          spierr("ERROR: Failed to register /dev/spi1: %d\n", tmp);
          ret = tmp;
        }
    }
  else
    {
      ret = -ENODEV;
    }
#endif

#ifdef CONFIG_STM32_SPI2
  if (g_spi2 != NULL)
    {
      tmp = spi_register(g_spi2, 2);
      if (tmp < 0)
        {
          spierr("ERROR: Failed to register /dev/spi2: %d\n", tmp);
          if (ret == OK)
            {
              ret = tmp;
            }
        }
    }
  else if (ret == OK)
    {
      ret = -ENODEV;
    }
#endif

  return ret;
}
#endif

#ifdef CONFIG_STM32_SPI1
void stm32_spi1select(struct spi_dev_s *dev, uint32_t devid, bool selected)
{
  spiinfo("devid: %08lx CS: %s\n", (unsigned long)devid,
          selected ? "assert" : "de-assert");

#ifdef CONFIG_LCD_SSD1306_SPI
  if (devid == SPIDEV_DISPLAY(0))
    {
      stm32_gpiowrite(GPIO_OLED_CS, !selected);
    }
#endif
}

uint8_t stm32_spi1status(struct spi_dev_s *dev, uint32_t devid)
{
  return 0;
}
#endif

#ifdef CONFIG_STM32_SPI2
void stm32_spi2select(struct spi_dev_s *dev, uint32_t devid, bool selected)
{
  spiinfo("devid: %08lx CS: %s\n", (unsigned long)devid,
          selected ? "assert" : "de-assert");

  stm32_gpiowrite(GPIO_SPI2_CS, !selected);
}

uint8_t stm32_spi2status(struct spi_dev_s *dev, uint32_t devid)
{
  return 0;
}
#endif

#ifdef CONFIG_SPI_CMDDATA
#  ifdef CONFIG_STM32_SPI1
int stm32_spi1cmddata(struct spi_dev_s *dev, uint32_t devid, bool cmd)
{
#    ifdef CONFIG_LCD_SSD1306_SPI
  if (devid == SPIDEV_DISPLAY(0))
    {
      stm32_gpiowrite(GPIO_OLED_CMD, !cmd);
    }
#    endif

  return OK;
}
#  endif

#  ifdef CONFIG_STM32_SPI2
int stm32_spi2cmddata(struct spi_dev_s *dev, uint32_t devid, bool cmd)
{
  return OK;
}
#  endif
#endif

#endif /* CONFIG_STM32_SPI1 || CONFIG_STM32_SPI2 */
