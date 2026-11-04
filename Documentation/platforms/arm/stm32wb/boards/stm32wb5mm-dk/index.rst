=============
STM32WB5MM-DK
=============

.. tags:: chip:stm32, chip:stm32wb, chip:stm32wb55

The `STM32WB5MM-DK <https://www.st.com/en/evaluation-tools/stm32wb5mm-dk.html>`_
is a discovery kit for the STM32WB5MMG module.  The module contains an
STM32WB55VG dual-core microcontroller with 1 MiB of flash and 256 KiB of
SRAM.  The Cortex-M4 runs NuttX while the Cortex-M0+ runs an ST wireless
stack.

Supported peripherals
=====================

The board port supports the following on-board and expansion peripherals:

* USART1 console through the ST-LINK virtual COM port
* LPUART1 on the STMod+ connector
* two user buttons, including interrupt-driven button events
* TLC59731 RGB LED through the user LED interface
* 128 x 64 SSD1315-compatible OLED through the SSD1306 SPI driver
* S25FL128S 16 MiB QSPI flash as ``/dev/mtd0`` and ``/dev/mtdblock0``
* I2C1 on the Arduino and STMod+ connectors
* I2C3 on-board sensor bus as ``/dev/i2c3``
* SPI2 on the STMod+ connector
* RTC and timer lower halves
* Bluetooth through the STM32WB mailbox and NimBLE
* IEEE 802.15.4 MAC through the STM32WB mailbox

The VL53L0CX time-of-flight sensor at address ``0x29``, ISM330DHCX motion
sensor at address ``0x6b``, and STTS22H temperature sensor at address
``0x38`` are accessible through ``/dev/i2c3``.  NuttX does not currently
provide dedicated drivers for these three parts.

The OLED and RGB LED share PA7.  The board logic serializes access, switches
PA7 to GPIO while updating the LED, and restores the SPI1 MOSI configuration
afterwards.  Automatic status LEDs are not supported because those callbacks
can run in contexts where the required bus locking and timed serial transfer
are unsafe; use the user LED interface instead.

The STM32WB architecture does not yet provide lower-half drivers for the
board's SAI microphone, USB device peripheral, or touch-sensing controller.
Those devices are therefore not enabled by either configuration.

Serial console
==============

USART1 on PB6/PB7 is connected to the on-board ST-LINK/V2-1 virtual COM
port.  Both supplied configurations use 115200 8N1.

Configurations
==============

nsh
---

Provides a small NuttShell configuration with only the USART1 console and
the platform services needed to boot the shell.

jumbo
-----

Enables every peripheral supported by this board port, together with NSH
commands and examples useful for exercising them.  This includes ``i2c``,
``spi``, ``buttons``, ``leds``, ``timer``, ``alarm``, ``nxhello``,
``nxlines``, ``nimble``, and ``ostest``.

NimBLE requires the ST HCI-layer wireless coprocessor firmware, not the full
BLE stack firmware.  Install
``Projects/STM32WB_Copro_Wireless_Binaries/STM32WB5x/stm32wb5x_BLE_HCILayer_fw.bin``
from STM32CubeWB with the STM32CubeProgrammer Firmware Upgrade Service.  Use
the installation address listed for the selected STM32CubeWB release; version
1.13.2 uses ``0x080db000`` on the 1 MiB STM32WB55VG.

After programming the Jumbo configuration, start the network device before
the example::

  nsh> ifup bnep0
  ifup bnep0...OK
  nsh> nimble
  advertise

ieee802154_mac
--------------

Provides the IEEE 802.15.4 MAC character device ``/dev/ieee0`` and the
``i8`` tool.  The MAC runs on CPU2 and needs the MAC coprocessor firmware
``Projects/STM32WB_Copro_Wireless_Binaries/STM32WB5x/stm32wb5x_Mac_802_15_4_fw.bin``
instead of the BLE firmware.  STM32CubeWB lists ``0x080e1000`` as the
installation address of version 1.24.0 on the 1 MiB STM32WB55VG.

Programming
===========

The board includes an ST-LINK/V2-1 debugger.  A Jumbo image can be built and
programmed with OpenOCD as follows::

  $ tools/configure.sh stm32wb5mm-dk:jumbo
  $ make -j
  $ openocd -f interface/stlink.cfg -f target/stm32wbx.cfg \
      -c "program nuttx verify reset exit"
