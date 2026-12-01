/****************************************************************************
 * include/nuttx/crypto/atecc608.h
 *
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

#ifndef __INCLUDE_NUTTX_CRYPTO_ATECC608_H
#define __INCLUDE_NUTTX_CRYPTO_ATECC608_H

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>
#include <nuttx/fs/ioctl.h>

#include <stdint.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define ATECC608_I2C_ADDR        0x60  /* Default 7-bit I2C address */

#define ATECC608_SERIAL_SIZE     9
#define ATECC608_INFO_SIZE       4

/* Arg: uint8_t[ATECC608_SERIAL_SIZE] */

#define ATECC608_IOC_GET_SERIAL  _SEIOC(0x0100)

/* Arg: uint8_t[ATECC608_INFO_SIZE], revision from the Info command */

#define ATECC608_IOC_GET_INFO    _SEIOC(0x0101)

/****************************************************************************
 * Public Function Prototypes
 ****************************************************************************/

#ifdef __cplusplus
extern "C"
{
#endif

struct i2c_master_s;

/****************************************************************************
 * Name: atecc608_register
 *
 * Description:
 *   Register the ATECC608 character device.  read() returns random bytes
 *   from the TRNG of the chip.
 *
 * Input Parameters:
 *   devpath - The full path to the driver, e.g. "/dev/atecc608"
 *   i2c     - The I2C bus of the ATECC608
 *   addr    - The I2C address (ATECC608_I2C_ADDR)
 *
 * Returned Value:
 *   Zero on success or a negated errno value on failure.
 *
 ****************************************************************************/

int atecc608_register(FAR const char *devpath, FAR struct i2c_master_s *i2c,
                      uint8_t addr);

#ifdef __cplusplus
}
#endif
#endif /* __INCLUDE_NUTTX_CRYPTO_ATECC608_H */
