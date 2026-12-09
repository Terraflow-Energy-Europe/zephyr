.. _native_sim_arduino:

Arduino R3 header for native_sim
################################

Overview
********

This shield gives :zephyr:board:`native_sim` the ``arduino_header``,
``arduino_spi`` and ``arduino_i2c`` labels that Arduino shields use, so a
shield whose devices have emulators can be built and run on the host.

- ``arduino_header`` maps A0 to A5 and D0 to D15 to pins 8 to 29 of the
  emulated GPIO controller ``gpio0``. Pin 0 stays with the board's LED.
- ``arduino_spi`` is the emulated SPI controller ``spi0``.
- ``arduino_i2c`` is the emulated I2C controller ``i2c0``.

Devices on the shield only respond when an emulator for them is enabled.

Programming
***********

List this shield before the Arduino shield it serves:

.. zephyr-app-commands::
   :zephyr-app: samples/hello_world
   :board: native_sim/native/64
   :shield: native_sim_arduino,eval_ad74416h_ardz
   :goals: build
