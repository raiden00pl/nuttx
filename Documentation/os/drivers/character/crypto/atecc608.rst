===============
ATECC608 Driver
===============

The ATECC608 driver (``drivers/crypto/atecc608.c``) gives access to the
Microchip ATECC608 secure element, an I2C device at address ``0x60``. It is
enabled with ``CONFIG_DEV_ATECC608``.

``atecc608_register()`` registers a character device (for example
``/dev/atecc608``):

============================ ================================================
Operation                    Behavior
============================ ================================================
``read()``                   Random bytes from the TRNG of the chip, 32 bytes
                             per Random command. Fails with ``EACCES`` if the
                             config zone is not locked: the chip then returns a
                             fixed test pattern.
``ATECC608_IOC_GET_SERIAL``  9-byte serial number.
``ATECC608_IOC_GET_INFO``    4-byte revision from the Info command.
============================ ================================================

The driver does not lock or write the configuration and data zones: locking
cannot be undone and is part of the provisioning of the device.
