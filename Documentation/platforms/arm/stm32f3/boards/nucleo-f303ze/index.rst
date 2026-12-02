================
ST Nucleo F303ZE
================

.. tags:: arch:arm, chip:stm32f3, part:stm32f303, vendor:st

The Nucleo F303ZE is a member of the Nucleo-144 board family.

Configurations
==============

usbnsh
------

NSH on USART3 (ST-LINK virtual COM port) with a USB CDC/ACM device on the
USB connector (PA11/PA12).  PG6 switches the D+ pull-up.  Start it from NSH
with ``sercon``.
