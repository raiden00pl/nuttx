/****************************************************************************
 * drivers/sensors/max31855_uorb.c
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
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <nuttx/debug.h>
#include <nuttx/kmalloc.h>
#include <nuttx/kthread.h>
#include <nuttx/semaphore.h>
#include <nuttx/sensors/max31855.h>
#include <nuttx/sensors/sensor.h>
#include <nuttx/signal.h>
#include <nuttx/spi/spi.h>

/****************************************************************************
 * Pre-processor Definitions
 ****************************************************************************/

/* One reading a second by default */

#define MAX31855_DEFAULT_INTERVAL 1000000

/* Conversion time, a conversion starts when CS goes high */

#define MAX31855_CONVERSION_TIME  100000

/* Frame bits: D31-D18 thermocouple, D16 fault, D15-D4 internal,
 * D2-D0 fault cause.
 */

#define MAX31855_FAULT            (1 << 16)
#define MAX31855_SHORT_VCC        (1 << 2)
#define MAX31855_SHORT_GND        (1 << 1)
#define MAX31855_OPEN_CIRCUIT     (1 << 0)

/****************************************************************************
 * Private Types
 ****************************************************************************/

struct max31855_dev_s;

/* The thermocouple or the cold junction topic */

struct max31855_sensor_s
{
  struct sensor_lowerhalf_s  lower;    /* Must be first */
  FAR struct max31855_dev_s *dev;
  bool                       enabled;
};

struct max31855_dev_s
{
  struct max31855_sensor_s temp;     /* Thermocouple */
  struct max31855_sensor_s cold;     /* Cold junction */
  FAR struct spi_dev_s    *spi;
  sem_t                    run;      /* Wakes up the polling thread */
  uint32_t                 interval; /* Microseconds */
  int                      devno;
};

/****************************************************************************
 * Private Function Prototypes
 ****************************************************************************/

static int max31855_activate(FAR struct sensor_lowerhalf_s *lower,
                             FAR struct file *filep, bool enable);
static int max31855_set_interval(FAR struct sensor_lowerhalf_s *lower,
                                 FAR struct file *filep,
                                 FAR uint32_t *period_us);
static int max31855_get_info(FAR struct sensor_lowerhalf_s *lower,
                             FAR struct file *filep,
                             FAR struct sensor_device_info_s *info);

/****************************************************************************
 * Private Data
 ****************************************************************************/

static const struct sensor_ops_s g_max31855_ops =
{
  .activate     = max31855_activate,
  .set_interval = max31855_set_interval,
  .get_info     = max31855_get_info,
};

/****************************************************************************
 * Private Functions
 ****************************************************************************/

/****************************************************************************
 * Name: max31855_measure
 *
 * Description:
 *   Start a conversion, wait for it and read the 32 bit frame.  The bus is
 *   held for the whole conversion, so a board input multiplexer driven from
 *   the chip select cannot switch meanwhile.
 *
 ****************************************************************************/

static uint32_t max31855_measure(FAR struct max31855_dev_s *priv)
{
  uint8_t buf[4];

  SPI_LOCK(priv->spi, true);
  SPI_SETMODE(priv->spi, SPIDEV_MODE0);
  SPI_SETBITS(priv->spi, 8);
  SPI_HWFEATURES(priv->spi, 0);
  SPI_SETFREQUENCY(priv->spi, MAX31855_SPI_MAXFREQ);

  SPI_SELECT(priv->spi, SPIDEV_TEMPERATURE(priv->devno), true);
  SPI_SELECT(priv->spi, SPIDEV_TEMPERATURE(priv->devno), false);
  nxsched_usleep(MAX31855_CONVERSION_TIME);

  SPI_SELECT(priv->spi, SPIDEV_TEMPERATURE(priv->devno), true);
  SPI_RECVBLOCK(priv->spi, buf, sizeof(buf));
  SPI_SELECT(priv->spi, SPIDEV_TEMPERATURE(priv->devno), false);
  SPI_LOCK(priv->spi, false);

  return ((uint32_t)buf[0] << 24) | ((uint32_t)buf[1] << 16) |
         ((uint32_t)buf[2] << 8) | buf[3];
}

/****************************************************************************
 * Name: max31855_thread
 *
 * Description:
 *   Read and publish the enabled topics every interval.
 *
 ****************************************************************************/

static int max31855_thread(int argc, FAR char **argv)
{
  FAR struct max31855_dev_s *priv =
    (FAR struct max31855_dev_s *)((uintptr_t)strtoul(argv[1], NULL, 16));
  struct sensor_temp temp;
  uint32_t frame;
  int16_t raw;

  while (true)
    {
      if (!priv->temp.enabled && !priv->cold.enabled)
        {
          nxsem_wait(&priv->run);
          continue;
        }

      frame = max31855_measure(priv);
      temp.timestamp = sensor_get_timestamp();

      if (priv->cold.enabled)
        {
          /* D15-D4, 12 bit signed, 0.0625 C */

          raw = (int16_t)(frame & 0xfff0) >> 4;
          temp.temperature = sensor_data_divi(sensor_data_itof(raw), 16);
          priv->cold.lower.push_event(priv->cold.lower.priv, &temp,
                                      sizeof(temp));
        }

      if (priv->temp.enabled && (frame & MAX31855_FAULT) != 0)
        {
          snwarn("WARNING:%s%s%s\n",
                 (frame & MAX31855_OPEN_CIRCUIT) ? " open circuit" : "",
                 (frame & MAX31855_SHORT_GND) ? " short to GND" : "",
                 (frame & MAX31855_SHORT_VCC) ? " short to VCC" : "");
        }
      else if (priv->temp.enabled)
        {
          /* D31-D18, 14 bit signed, 0.25 C */

          raw = (int16_t)(frame >> 16) >> 2;
          temp.temperature = sensor_data_divi(sensor_data_itof(raw), 4);
          priv->temp.lower.push_event(priv->temp.lower.priv, &temp,
                                      sizeof(temp));
        }

      nxsched_usleep(priv->interval);
    }

  return OK;
}

/****************************************************************************
 * Name: max31855_activate
 ****************************************************************************/

static int max31855_activate(FAR struct sensor_lowerhalf_s *lower,
                             FAR struct file *filep, bool enable)
{
  FAR struct max31855_sensor_s *sens = (FAR struct max31855_sensor_s *)lower;
  FAR struct max31855_dev_s *priv = sens->dev;
  bool start = enable && !priv->temp.enabled && !priv->cold.enabled;

  sens->enabled = enable;
  if (start)
    {
      nxsem_post(&priv->run);
    }

  return OK;
}

/****************************************************************************
 * Name: max31855_set_interval
 *
 * Description:
 *   The interval is shared by the thermocouple and the cold junction.
 *
 ****************************************************************************/

static int max31855_set_interval(FAR struct sensor_lowerhalf_s *lower,
                                 FAR struct file *filep,
                                 FAR uint32_t *period_us)
{
  FAR struct max31855_sensor_s *sens = (FAR struct max31855_sensor_s *)lower;

  sens->dev->interval = *period_us;
  return OK;
}

/****************************************************************************
 * Name: max31855_get_info
 ****************************************************************************/

static int max31855_get_info(FAR struct sensor_lowerhalf_s *lower,
                             FAR struct file *filep,
                             FAR struct sensor_device_info_s *info)
{
  FAR struct max31855_sensor_s *sens = (FAR struct max31855_sensor_s *)lower;
  bool cold = sens == &sens->dev->cold;

  memset(info, 0, sizeof(*info));
  info->power      = 0.9f;                     /* 900uA typical */
  info->max_range  = cold ? 125.0f : 1800.0f;
  info->resolution = cold ? 0.0625f : 0.25f;
  info->min_delay  = MAX31855_CONVERSION_TIME;
  strlcpy(info->name, "MAX31855", sizeof(info->name));
  strlcpy(info->vendor, "Maxim", sizeof(info->vendor));
  return OK;
}

/****************************************************************************
 * Public Functions
 ****************************************************************************/

/****************************************************************************
 * Name: max31855_register_uorb
 *
 * Description:
 *   Register the thermocouple as the uORB topic /dev/uorb/sensor_temp<devno>
 *   and the cold junction as /dev/uorb/sensor_ambient_temp<devno>.
 *
 * Input Parameters:
 *   devno - The topic number and the SPIDEV_TEMPERATURE() chip select
 *   spi   - The SPI bus
 *
 * Returned Value:
 *   Zero (OK) on success; a negated errno value on failure.
 *
 ****************************************************************************/

int max31855_register_uorb(int devno, FAR struct spi_dev_s *spi)
{
  FAR struct max31855_dev_s *priv;
  FAR char *argv[2];
  char arg1[32];
  int ret;

  DEBUGASSERT(spi != NULL);

  priv = kmm_zalloc(sizeof(struct max31855_dev_s));
  if (priv == NULL)
    {
      return -ENOMEM;
    }

  priv->spi      = spi;
  priv->devno    = devno;
  priv->interval = MAX31855_DEFAULT_INTERVAL;
  nxsem_init(&priv->run, 0, 0);

  priv->temp.dev        = priv;
  priv->temp.lower.ops  = &g_max31855_ops;
  priv->temp.lower.type = SENSOR_TYPE_TEMPERATURE;
  priv->cold.dev        = priv;
  priv->cold.lower.ops  = &g_max31855_ops;
  priv->cold.lower.type = SENSOR_TYPE_AMBIENT_TEMPERATURE;

  ret = sensor_register(&priv->temp.lower, devno);
  if (ret < 0)
    {
      goto errout;
    }

  ret = sensor_register(&priv->cold.lower, devno);
  if (ret < 0)
    {
      goto errout_with_temp;
    }

  snprintf(arg1, sizeof(arg1), "%p", priv);
  argv[0] = arg1;
  argv[1] = NULL;
  ret = kthread_create("max31855", SCHED_PRIORITY_DEFAULT,
                       CONFIG_MAX31855_THREAD_STACKSIZE, max31855_thread,
                       argv);
  if (ret < 0)
    {
      goto errout_with_cold;
    }

  return OK;

errout_with_cold:
  sensor_unregister(&priv->cold.lower, devno);

errout_with_temp:
  sensor_unregister(&priv->temp.lower, devno);

errout:
  snerr("ERROR: cannot register: %d\n", ret);
  nxsem_destroy(&priv->run);
  kmm_free(priv);
  return ret;
}
