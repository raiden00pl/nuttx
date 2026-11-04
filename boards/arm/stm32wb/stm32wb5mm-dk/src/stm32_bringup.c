/****************************************************************************
 * boards/arm/stm32wb/stm32wb5mm-dk/src/stm32_bringup.c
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
#include <sys/mount.h>
#include <syslog.h>

#include <nuttx/board.h>
#include <nuttx/fs/fs.h>

#ifdef CONFIG_I2C_DRIVER
#  include <nuttx/i2c/i2c_master.h>
#endif

#ifdef CONFIG_INPUT_BUTTONS_LOWER
#  include <nuttx/input/buttons.h>
#endif

#ifdef CONFIG_USERLED_LOWER
#  include <nuttx/leds/userled.h>
#endif

#ifdef CONFIG_RTC_DRIVER
#  include <nuttx/timers/rtc.h>
#  include "stm32wb_rtc.h"
#endif

#ifdef CONFIG_MTD_S25FL1
#  include <nuttx/mtd/mtd.h>
#  include <nuttx/spi/qspi.h>
#  include "stm32_qspi.h"
#endif

#if defined(CONFIG_STM32_I2C1) || defined(CONFIG_STM32_I2C3)
#  include "stm32_i2c.h"
#endif

#ifdef CONFIG_TIMER
#  include "stm32_tim.h"
#endif

#ifdef CONFIG_STM32_BLE
#  include "stm32wb_blehci.h"
#endif

#ifdef CONFIG_STM32_IEEE802154
#  include <nuttx/wireless/ieee802154/ieee802154_mac.h>
#  include "stm32wb_ieee802154.h"
#endif

#include "stm32wb5mm-dk.h"

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define BRINGUP_CHECK(r, op) \
  do \
    { \
      if ((r) < 0) \
        { \
          syslog(LOG_ERR, "ERROR: %s failed: %d\n", (op), (r)); \
          if (result == OK) \
            { \
              result = (r); \
            } \
        } \
    } \
  while (0)

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: stm32_bringup
 ****************************************************************************/

int stm32_bringup(void)
{
#if defined(CONFIG_I2C_DRIVER) && \
    (defined(CONFIG_STM32_I2C1) || defined(CONFIG_STM32_I2C3))
  struct i2c_master_s *i2c;
#endif
#ifdef CONFIG_RTC_DRIVER
  struct rtc_lowerhalf_s *rtclower;
#endif
#ifdef CONFIG_MTD_S25FL1
  struct qspi_dev_s *qspi;
  struct mtd_dev_s *mtd;
#endif
#ifdef CONFIG_STM32_IEEE802154
  MACHANDLE mac;
#endif
  int result = OK;
  int ret;

#if defined(CONFIG_FS_PROCFS) && !defined(CONFIG_DISABLE_MOUNTPOINT)
  ret = nx_mount(NULL, CONFIG_NSH_PROC_MOUNTPOINT, "procfs", 0, NULL);
  BRINGUP_CHECK(ret, "mounting procfs");
#endif

#if !defined(CONFIG_ARCH_LEDS) && defined(CONFIG_USERLED_LOWER)
  ret = userled_lower_initialize(LED_DRIVER_PATH);
  BRINGUP_CHECK(ret, "registering the RGB LED driver");
#endif

#ifdef CONFIG_INPUT_BUTTONS_LOWER
  ret = btn_lower_initialize(STM32WB5MM_DK_BUTTONS_DEVPATH);
  BRINGUP_CHECK(ret, "registering the button driver");
#endif

#ifdef CONFIG_I2C_DRIVER
#  ifdef CONFIG_STM32_I2C1
  i2c = stm32_i2cbus_initialize(1);
  if (i2c == NULL)
    {
      ret = -ENODEV;
      BRINGUP_CHECK(ret, "initializing I2C1");
    }
  else
    {
      ret = i2c_register(i2c, 1);
      BRINGUP_CHECK(ret, "registering /dev/i2c1");
    }
#  endif

#  ifdef CONFIG_STM32_I2C3
  i2c = stm32_i2cbus_initialize(3);
  if (i2c == NULL)
    {
      ret = -ENODEV;
      BRINGUP_CHECK(ret, "initializing I2C3");
    }
  else
    {
      ret = i2c_register(i2c, 3);
      BRINGUP_CHECK(ret, "registering /dev/i2c3");
    }
#  endif
#endif

#ifdef CONFIG_SPI_DRIVER
  ret = stm32_spiregister();
  BRINGUP_CHECK(ret, "registering the SPI buses");
#endif

#ifdef CONFIG_MTD_S25FL1
  qspi = stm32_qspi_initialize(0);
  if (qspi == NULL)
    {
      ret = -ENODEV;
      BRINGUP_CHECK(ret, "initializing QSPI");
    }
  else
    {
      mtd = s25fl1_initialize(qspi, true);
      if (mtd == NULL)
        {
          ret = -ENODEV;
          BRINGUP_CHECK(ret, "initializing the S25FL128S");
        }
      else
        {
          ret = register_mtddriver(STM32WB5MM_DK_FLASH_DEVPATH, mtd,
                                   0755, NULL);
          BRINGUP_CHECK(ret, "registering /dev/mtd0");

          ret = ftl_initialize(0, mtd);
          BRINGUP_CHECK(ret, "registering /dev/mtdblock0");
        }
    }
#endif

#ifdef CONFIG_LCD_SSD1306_SPI
  ret = board_lcd_initialize();
  BRINGUP_CHECK(ret, "initializing the OLED");
#endif

#ifdef CONFIG_RTC_DRIVER
  rtclower = stm32_rtc_lowerhalf();
  if (rtclower == NULL)
    {
      ret = -ENODEV;
      BRINGUP_CHECK(ret, "instantiating the RTC lower half");
    }
  else
    {
      ret = rtc_initialize(0, rtclower);
      BRINGUP_CHECK(ret, "registering /dev/rtc0");
    }
#endif

#ifdef CONFIG_TIMER
  ret = stm32_timer_initialize("/dev/timer0", 1);
  BRINGUP_CHECK(ret, "registering /dev/timer0");
#endif

#ifdef CONFIG_STM32_BLE
  stm32_blehci_initialize();
#endif

#ifdef CONFIG_STM32_IEEE802154
  mac = stm32_ieee802154_initialize();
  if (mac == NULL)
    {
      ret = -ENODEV;
      BRINGUP_CHECK(ret, "starting the IEEE 802.15.4 MAC");
    }
  else
    {
#  ifdef CONFIG_IEEE802154_MACDEV
      ret = mac802154dev_register(mac, 0);
      BRINGUP_CHECK(ret, "registering /dev/ieee0");
#  endif

#  ifdef CONFIG_IEEE802154_NETDEV
      ret = mac802154netdev_register(mac);
      BRINGUP_CHECK(ret, "registering wpan0");
#  endif
    }
#endif

  UNUSED(ret);
  return result;
}
