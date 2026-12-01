/****************************************************************************
 * drivers/crypto/atecc608.c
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

/* Character driver for the Microchip ATECC608 secure element: random
 * numbers from its TRNG, serial number and revision.
 */

/****************************************************************************
 * Included Files
 ****************************************************************************/

#include <nuttx/config.h>

#include <sys/param.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <errno.h>
#include <assert.h>

#include <nuttx/arch.h>
#include <nuttx/debug.h>
#include <nuttx/kmalloc.h>
#include <nuttx/mutex.h>
#include <nuttx/fs/fs.h>
#include <nuttx/i2c/i2c_master.h>
#include <nuttx/crypto/atecc608.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

#define ATECC608_I2C_FREQ        400000

/* The wake token is a low pulse on SDA of at least 60 us: a write to the
 * general call address at 100 kHz.
 */

#define ATECC608_WAKE_FREQ       100000
#define ATECC608_WAKE_DELAY_US   1500
#define ATECC608_WAKE_RETRIES    3

/* Word addresses */

#define ATECC608_WA_SLEEP        0x01
#define ATECC608_WA_IDLE         0x02
#define ATECC608_WA_COMMAND      0x03

/* Commands */

#define ATECC608_OP_INFO         0x30
#define ATECC608_OP_RANDOM       0x1b
#define ATECC608_OP_READ         0x02

#define ATECC608_READ_CONFIG32   0x80  /* 32 bytes from the config zone */

/* Maximum execution times in ms */

#define ATECC608_TIME_INFO       1
#define ATECC608_TIME_RANDOM     23
#define ATECC608_TIME_READ       1

/* Response polling while the device executes a command */

#define ATECC608_POLL_RETRIES    20

#define ATECC608_RANDOM_SIZE     32

/* Config zone, block 0 and block 2 */

#define CONFIG_SN03              0
#define CONFIG_SN48              8
#define CONFIG_LOCKCONFIG        (87 - 64)
#define CONFIG_UNLOCKED          0x55

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct atecc608_dev_s
{
  FAR struct i2c_master_s *i2c;    /* I2C interface */
  uint8_t                  addr;   /* I2C address */
  bool                     locked; /* Config zone locked */
  mutex_t                  lock;   /* Exclusive access */
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static ssize_t atecc608_read(FAR struct file *filep, FAR char *buffer,
                             size_t buflen);
static int atecc608_ioctl(FAR struct file *filep, int cmd,
                          unsigned long arg);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct file_operations g_atecc608_fops =
{
  NULL,            /* open */
  NULL,            /* close */
  atecc608_read,   /* read */
  NULL,            /* write */
  NULL,            /* seek */
  atecc608_ioctl,  /* ioctl */
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: atecc608_i2c_config
 *
 * Description:
 *   Fill an I2C configuration.
 *
 ****************************************************************************/

static void atecc608_i2c_config(FAR struct i2c_config_s *config,
                                uint32_t frequency, uint8_t address)
{
  config->frequency = frequency;
  config->address   = address;
  config->addrlen   = 7;
}

/****************************************************************************
 * Name: atecc608_crc16
 *
 * Description:
 *   CRC-16 of a packet, polynomial 0x8005, data bits LSB first.
 *
 ****************************************************************************/

static uint16_t atecc608_crc16(FAR const uint8_t *data, size_t len)
{
  uint16_t crc = 0;
  size_t i;

  for (i = 0; i < len; i++)
    {
      uint8_t shift;

      for (shift = 0x01; shift != 0; shift <<= 1)
        {
          bool dbit = (data[i] & shift) != 0;
          bool cbit = (crc & 0x8000) != 0;

          crc <<= 1;
          if (dbit != cbit)
            {
              crc ^= 0x8005;
            }
        }
    }

  return crc;
}

/****************************************************************************
 * Name: atecc608_check
 *
 * Description:
 *   Check the count and the CRC of a response.
 *
 ****************************************************************************/

static bool atecc608_check(FAR const uint8_t *response, size_t len)
{
  uint16_t crc;

  if (len < 4 || response[0] != len)
    {
      return false;
    }

  crc = atecc608_crc16(response, len - 2);
  return response[len - 2] == (crc & 0xff) && response[len - 1] == crc >> 8;
}

/****************************************************************************
 * Name: atecc608_wakeup
 *
 * Description:
 *   Send the wake token and check the wake response.
 *
 ****************************************************************************/

static int atecc608_wakeup(FAR struct atecc608_dev_s *priv)
{
  struct i2c_config_s config;
  uint8_t response[4];
  uint8_t token = 0;
  int retries;
  int ret = -EIO;

  for (retries = 0; retries < ATECC608_WAKE_RETRIES; retries++)
    {
      /* The device does not acknowledge the wake token */

      atecc608_i2c_config(&config, ATECC608_WAKE_FREQ, 0);
      i2c_write(priv->i2c, &config, &token, 1);
      up_udelay(ATECC608_WAKE_DELAY_US);

      atecc608_i2c_config(&config, ATECC608_I2C_FREQ, priv->addr);
      ret = i2c_read(priv->i2c, &config, response, sizeof(response));
      if (ret >= 0 && response[0] == 0x04 && response[1] == 0x11 &&
          response[2] == 0x33 && response[3] == 0x43)
        {
          return OK;
        }
    }

  crypterr("ERROR: wake failed: %d\n", ret);
  return -EIO;
}

/****************************************************************************
 * Name: atecc608_sleep
 *
 * Description:
 *   Put the device to sleep.
 *
 ****************************************************************************/

static void atecc608_sleep(FAR struct atecc608_dev_s *priv)
{
  struct i2c_config_s config;
  uint8_t wa = ATECC608_WA_SLEEP;

  atecc608_i2c_config(&config, ATECC608_I2C_FREQ, priv->addr);
  i2c_write(priv->i2c, &config, &wa, 1);
}

/****************************************************************************
 * Name: atecc608_command
 *
 * Description:
 *   Wake the device, send a command and read its response.
 *
 ****************************************************************************/

static int atecc608_command(FAR struct atecc608_dev_s *priv, uint8_t opcode,
                            uint8_t param1, uint16_t param2,
                            unsigned int exectime, FAR uint8_t *response,
                            size_t resplen)
{
  struct i2c_config_s config;
  uint8_t packet[8];
  uint16_t crc;
  int retries;
  int ret;

  ret = atecc608_wakeup(priv);
  if (ret < 0)
    {
      return ret;
    }

  packet[0] = ATECC608_WA_COMMAND;
  packet[1] = 7;                    /* Count, without data */
  packet[2] = opcode;
  packet[3] = param1;
  packet[4] = param2 & 0xff;
  packet[5] = param2 >> 8;

  crc       = atecc608_crc16(&packet[1], 5);
  packet[6] = crc & 0xff;
  packet[7] = crc >> 8;

  atecc608_i2c_config(&config, ATECC608_I2C_FREQ, priv->addr);
  ret = i2c_write(priv->i2c, &config, packet, sizeof(packet));
  if (ret < 0)
    {
      goto out;
    }

  /* The device does not acknowledge while it executes the command */

  up_mdelay(exectime);

  for (retries = 0; retries < ATECC608_POLL_RETRIES; retries++)
    {
      ret = i2c_read(priv->i2c, &config, response, resplen);
      if (ret >= 0)
        {
          break;
        }

      up_mdelay(1);
    }

  if (ret >= 0 && !atecc608_check(response, resplen))
    {
      crypterr("ERROR: bad response to 0x%02x: 0x%02x\n", opcode,
               response[1]);
      ret = -EIO;
    }

out:
  atecc608_sleep(priv);
  return ret < 0 ? ret : OK;
}

/****************************************************************************
 * Name: atecc608_read_config
 *
 * Description:
 *   Read a 32-byte block of the config zone.
 *
 ****************************************************************************/

static int atecc608_read_config(FAR struct atecc608_dev_s *priv,
                                uint8_t block, FAR uint8_t *data)
{
  uint8_t response[1 + 32 + 2];
  int ret;

  ret = atecc608_command(priv, ATECC608_OP_READ, ATECC608_READ_CONFIG32,
                         block << 3, ATECC608_TIME_READ, response,
                         sizeof(response));
  if (ret < 0)
    {
      return ret;
    }

  memcpy(data, &response[1], 32);
  return OK;
}

/****************************************************************************
 * Name: atecc608_read
 *
 * Description:
 *   Return random bytes from the TRNG.
 *
 ****************************************************************************/

static ssize_t atecc608_read(FAR struct file *filep, FAR char *buffer,
                             size_t buflen)
{
  FAR struct inode *inode = filep->f_inode;
  FAR struct atecc608_dev_s *priv = inode->i_private;
  uint8_t response[1 + ATECC608_RANDOM_SIZE + 2];
  ssize_t nread = 0;
  int ret = OK;

  /* With the config zone unlocked the Random command returns a fixed
   * pattern.
   */

  if (!priv->locked)
    {
      return -EACCES;
    }

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  while ((size_t)nread < buflen)
    {
      size_t n;

      ret = atecc608_command(priv, ATECC608_OP_RANDOM, 0, 0,
                             ATECC608_TIME_RANDOM, response,
                             sizeof(response));
      if (ret < 0)
        {
          break;
        }

      n = MIN(buflen - nread, ATECC608_RANDOM_SIZE);
      memcpy(buffer + nread, &response[1], n);
      nread += n;
    }

  nxmutex_unlock(&priv->lock);
  return nread > 0 ? nread : ret;
}

/****************************************************************************
 * Name: atecc608_ioctl
 *
 * Description:
 *   Return the serial number or the revision.
 *
 ****************************************************************************/

static int atecc608_ioctl(FAR struct file *filep, int cmd,
                          unsigned long arg)
{
  FAR struct inode *inode = filep->f_inode;
  FAR struct atecc608_dev_s *priv = inode->i_private;
  FAR uint8_t *data = (FAR uint8_t *)((uintptr_t)arg);
  uint8_t response[1 + ATECC608_INFO_SIZE + 2];
  uint8_t config[32];
  int ret;

  if (data == NULL)
    {
      return -EINVAL;
    }

  ret = nxmutex_lock(&priv->lock);
  if (ret < 0)
    {
      return ret;
    }

  switch (cmd)
    {
      case ATECC608_IOC_GET_SERIAL:
        ret = atecc608_read_config(priv, 0, config);
        if (ret >= 0)
          {
            memcpy(data, &config[CONFIG_SN03], 4);
            memcpy(data + 4, &config[CONFIG_SN48], 5);
          }
        break;

      case ATECC608_IOC_GET_INFO:
        ret = atecc608_command(priv, ATECC608_OP_INFO, 0, 0,
                               ATECC608_TIME_INFO, response,
                               sizeof(response));
        if (ret >= 0)
          {
            memcpy(data, &response[1], ATECC608_INFO_SIZE);
          }
        break;

      default:
        ret = -ENOTTY;
        break;
    }

  nxmutex_unlock(&priv->lock);
  return ret;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: atecc608_register
 *
 * Description:
 *   Register the ATECC608 character device.
 *
 ****************************************************************************/

int atecc608_register(FAR const char *devpath, FAR struct i2c_master_s *i2c,
                      uint8_t addr)
{
  FAR struct atecc608_dev_s *priv;
  uint8_t config[32];
  int ret;

  DEBUGASSERT(devpath != NULL && i2c != NULL);

  priv = kmm_zalloc(sizeof(struct atecc608_dev_s));
  if (priv == NULL)
    {
      return -ENOMEM;
    }

  priv->i2c  = i2c;
  priv->addr = addr;
  nxmutex_init(&priv->lock);

  /* Check that the device answers and read the lock state */

  ret = atecc608_read_config(priv, 2, config);
  if (ret < 0)
    {
      crypterr("ERROR: ATECC608 not found: %d\n", ret);
      goto errout;
    }

  priv->locked = config[CONFIG_LOCKCONFIG] != CONFIG_UNLOCKED;

  ret = register_driver(devpath, &g_atecc608_fops, 0444, priv);
  if (ret < 0)
    {
      goto errout;
    }

  return OK;

errout:
  nxmutex_destroy(&priv->lock);
  kmm_free(priv);
  return ret;
}
