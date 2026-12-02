/****************************************************************************
 * boards/arm/stm32f3/nucleo-f303ze/src/stm32_usb.c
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

#include <nuttx/usb/usbdev.h>
#include <nuttx/usb/usbdev_trace.h>

#include "stm32.h"
#include "nucleo-f303ze.h"

#ifdef CONFIG_STM32_USB

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: stm32_usbinitialize
 *
 * Description:
 *   Configure the D+ pull-up switch, disconnected.
 *
 ****************************************************************************/

void stm32_usbinitialize(void)
{
  stm32_configgpio(GPIO_USB_PULLUP);
}

/****************************************************************************
 * Name: stm32_usbpullup
 *
 * Description:
 *   Connect or disconnect the D+ pull-up.
 *
 ****************************************************************************/

int stm32_usbpullup(struct usbdev_s *dev, bool enable)
{
  usbtrace(TRACE_DEVPULLUP, (uint16_t)enable);
  stm32_gpiowrite(GPIO_USB_PULLUP, enable);
  return OK;
}

/****************************************************************************
 * Name: stm32_usbsuspend
 *
 * Description:
 *   Called when the USB enters or leaves suspend mode.
 *
 ****************************************************************************/

void stm32_usbsuspend(struct usbdev_s *dev, bool resume)
{
}

#endif /* CONFIG_STM32_USB */
