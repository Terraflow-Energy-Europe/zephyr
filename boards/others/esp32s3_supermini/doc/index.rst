.. zephyr:board:: esp32s3_supermini

Overview
********

The ESP32-S3 SuperMini is a small, low-cost development board based on the ESP32-S3FH4R2, a
dual-core Xtensa LX7 SoC with 4 MB of in-package flash and 2 MB of in-package quad PSRAM. The
USB-C connector is wired to the native USB Serial/JTAG controller. There is no USB-UART bridge.
The board is made by several vendors, and details vary between them. For more information, see
`ESP32-S3 SuperMini`_.

The SuperMini is a different board from the larger WeAct Studio ESP32-S3-MINI
(:zephyr:board:`weact_esp32s3_mini`). The two use the same SoC, but have different sizes and pin
layouts.

Hardware
********

.. include:: ../../../espressif/common/soc-esp32s3-features.rst
   :start-after: espressif-soc-esp32s3-features

The ESP32-S3 SuperMini has the following features:

- ESP32-S3FH4R2: 4 MB quad SPI flash, 2 MB quad PSRAM
- USB-C connected to the USB Serial/JTAG controller (console, flashing and debugging)
- WS2812 RGB LED on GPIO48
- BOOT button on GPIO0 and RESET button
- On-board ceramic antenna
- 35 GPIOs on the side headers and the castellated pads underneath: GPIO1 to GPIO18, GPIO21
  and GPIO33 to GPIO48

Default Peripheral Pins
=======================

The board has no labelled buses. The board devicetree assigns the pins below. Peripherals marked
as disabled have their pins set up but must be enabled with ``status = "okay"`` in an overlay.

+------------+----------------------------------------+----------+
| Peripheral | Pins                                   | Status   |
+============+========================================+==========+
| USB Serial | GPIO19 (D-), GPIO20 (D+)               | console  |
+------------+----------------------------------------+----------+
| UART0      | TX: GPIO43, RX: GPIO44                 | enabled  |
+------------+----------------------------------------+----------+
| UART1      | TX: GPIO17, RX: GPIO18                 | disabled |
+------------+----------------------------------------+----------+
| I2C0       | SDA: GPIO8, SCL: GPIO9                 | disabled |
+------------+----------------------------------------+----------+
| SPI2       | SCLK: GPIO12, MOSI: GPIO11,            | disabled |
|            | MISO: GPIO13, CS: GPIO10               |          |
+------------+----------------------------------------+----------+
| SPI3       | MOSI: GPIO48 (WS2812 RGB LED)          | enabled  |
+------------+----------------------------------------+----------+

GPIO0, GPIO3, GPIO45 and GPIO46 are strapping pins. GPIO39 to GPIO42 carry the optional
external JTAG signals (MTCK, MTDO, MTDI, MTMS).

Notes:

- Some boards also have a red LED on GPIO48. It shares the pin with the WS2812, so the board
  defines no ``led0`` alias. Use the ``led-strip`` alias, for example with
  :zephyr:code-sample:`led-strip`.
- PSRAM is described in the devicetree but not enabled. Set ``CONFIG_ESP_SPIRAM=y`` to use it.
- Some boards ship with the ceramic antenna mounted the wrong way round, which reduces Wi-Fi
  and Bluetooth range.

Supported Features
==================

.. zephyr:board-supported-hw::

System Requirements
*******************

.. include:: ../../../espressif/common/system-requirements.rst
   :start-after: espressif-system-requirements

Programming and Debugging
*************************

.. zephyr:board-supported-runners::

If flashing fails, put the SoC in download mode: hold BOOT, press and release RESET, then
release BOOT.

.. include:: ../../../espressif/common/building-flashing.rst
   :start-after: espressif-building-flashing

.. include:: ../../../espressif/common/board-variants.rst
   :start-after: espressif-board-variants

Debugging
=========

.. include:: ../../../espressif/common/openocd-debugging.rst
   :start-after: espressif-openocd-debugging

References
**********

.. target-notes::

.. _`ESP32-S3 SuperMini`: https://www.espboards.dev/esp32/esp32-s3-super-mini/
