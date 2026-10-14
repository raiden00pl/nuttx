/****************************************************************************
 * boards/arm/common/stm32/src/board_leds.c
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

#include <stdint.h>
#include <stdbool.h>

#include <nuttx/board.h>
#include <arch/board/board.h>

#include "stm32.h"

#ifdef BOARD_LED1_GPIO

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#if BOARD_NLEDS > 3
#  error "The common STM32 board LEDs support up to three LEDs"
#endif

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const uint32_t g_ledmap[BOARD_NLEDS] =
{
  BOARD_LED1_GPIO,
#if BOARD_NLEDS > 1
  BOARD_LED2_GPIO,
#endif
#if BOARD_NLEDS > 2
  BOARD_LED3_GPIO,
#endif
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: board_leds_configure
 ****************************************************************************/

static void board_leds_configure(void)
{
  int i;

  for (i = 0; i < BOARD_NLEDS; i++)
    {
      stm32_configgpio(g_ledmap[i]);
    }
}

/****************************************************************************
 * Name: board_led_set
 ****************************************************************************/

static void board_led_set(int led, bool on)
{
  stm32_gpiowrite(g_ledmap[led], on);
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

#ifdef CONFIG_ARCH_LEDS

/****************************************************************************
 * Name: board_autoled_initialize
 ****************************************************************************/

void board_autoled_initialize(void)
{
  board_leds_configure();
}

#if BOARD_NLEDS == 3

/****************************************************************************
 * Name: board_autoled_on
 *
 * Description:
 *   LED1 is on once the system is up and glows on signals, LED2 glows in
 *   interrupts and LED3 glows on assertions and blinks on a panic.
 *
 ****************************************************************************/

void board_autoled_on(int led)
{
  switch (led)
    {
      case LED_HEAPALLOCATE:
        board_led_set(1, true);
        break;

      case LED_IRQSENABLED:
        board_led_set(1, false);
        board_led_set(0, true);
        break;

      case LED_STACKCREATED:
        board_led_set(0, true);
        board_led_set(1, true);
        break;

      case LED_INIRQ:
        board_led_set(1, true);
        break;

      case LED_SIGNAL:
        board_led_set(0, true);
        break;

      case LED_ASSERTION:
        board_led_set(2, true);
        board_led_set(1, true);
        break;

      case LED_PANIC:
        board_led_set(2, true);
        break;

#ifdef LED_IDLE
      case LED_IDLE:
        board_led_set(2, true);
        break;
#endif

      default:
        break;
    }
}

/****************************************************************************
 * Name: board_autoled_off
 ****************************************************************************/

void board_autoled_off(int led)
{
  switch (led)
    {
      case LED_INIRQ:
        board_led_set(1, false);
        break;

      case LED_SIGNAL:
        board_led_set(0, false);
        break;

      case LED_ASSERTION:
        board_led_set(2, false);
        board_led_set(1, false);
        break;

      case LED_PANIC:
        board_led_set(2, false);
        break;

#ifdef LED_IDLE
      case LED_IDLE:
        board_led_set(2, false);
        break;
#endif

      default:
        break;
    }
}

#else /* BOARD_NLEDS == 3 */

/****************************************************************************
 * Name: board_autoled_on
 *
 * Description:
 *   LED1 is on once the system is up and blinks on a panic.
 *
 ****************************************************************************/

void board_autoled_on(int led)
{
  if (led == LED_STACKCREATED || led == LED_PANIC)
    {
      board_led_set(0, true);
    }
}

/****************************************************************************
 * Name: board_autoled_off
 ****************************************************************************/

void board_autoled_off(int led)
{
  if (led == LED_PANIC)
    {
      board_led_set(0, false);
    }
}

#endif /* BOARD_NLEDS == 3 */

#else /* CONFIG_ARCH_LEDS */

/****************************************************************************
 * Name: board_userled_initialize
 ****************************************************************************/

uint32_t board_userled_initialize(void)
{
  board_leds_configure();
  return BOARD_NLEDS;
}

/****************************************************************************
 * Name: board_userled
 ****************************************************************************/

void board_userled(int led, bool ledon)
{
  if ((unsigned int)led < BOARD_NLEDS)
    {
      board_led_set(led, ledon);
    }
}

/****************************************************************************
 * Name: board_userled_all
 ****************************************************************************/

void board_userled_all(uint32_t ledset)
{
  int i;

  for (i = 0; i < BOARD_NLEDS; i++)
    {
      board_led_set(i, (ledset & (1 << i)) != 0);
    }
}

#endif /* CONFIG_ARCH_LEDS */
#endif /* BOARD_LED1_GPIO */
