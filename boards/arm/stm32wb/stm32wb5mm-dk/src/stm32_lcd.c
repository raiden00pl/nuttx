/****************************************************************************
 * boards/arm/stm32wb/stm32wb5mm-dk/src/stm32_lcd.c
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

#include <nuttx/board.h>
#include <nuttx/debug.h>
#include <nuttx/lcd/lcd.h>
#include <nuttx/lcd/ssd1306.h>
#include <nuttx/spi/spi.h>

#include "stm32wb5mm-dk.h"

#ifdef CONFIG_LCD_SSD1306_SPI

/****************************************************************************
 * Public Data
 ****************************************************************************/

extern struct spi_dev_s *g_spi1;

/****************************************************************************
 * Private Data
 ****************************************************************************/

static struct lcd_dev_s *g_lcd;

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: board_lcd_initialize
 ****************************************************************************/

int board_lcd_initialize(void)
{
  if (g_spi1 == NULL)
    {
      lcderr("ERROR: SPI1 is not initialized\n");
      return -ENODEV;
    }

  /* The on-board SSD1315 is command-compatible with the SSD1306. */

  g_lcd = ssd1306_initialize(g_spi1, NULL, 0);
  if (g_lcd == NULL)
    {
      lcderr("ERROR: Failed to bind SPI1 to the OLED\n");
      return -ENODEV;
    }

  g_lcd->setpower(g_lcd, CONFIG_LCD_MAXPOWER);
  return OK;
}

/****************************************************************************
 * Name: board_lcd_getdev
 ****************************************************************************/

struct lcd_dev_s *board_lcd_getdev(int devno)
{
  return devno == 0 ? g_lcd : NULL;
}

/****************************************************************************
 * Name: board_lcd_uninitialize
 ****************************************************************************/

void board_lcd_uninitialize(void)
{
  if (g_lcd != NULL)
    {
      g_lcd->setpower(g_lcd, 0);
      g_lcd = NULL;
    }
}

#endif /* CONFIG_LCD_SSD1306_SPI */
