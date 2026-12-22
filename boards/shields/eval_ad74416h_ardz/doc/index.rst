.. _eval_ad74416h_ardz:

EVAL-AD74416H-ARDZ
##################

Overview
********

The EVAL-AD74416H-ARDZ is an evaluation board for the Analog Devices AD74416H,
a quad-channel, software configurable input and output with HART modem. Each
channel can be a voltage or current input or output, an RTD or thermocouple
input, or a digital input or output.

The board has three isolated zones. The host side (MGND) connects to the
Arduino R3 headers and a PMOD connector. The field side (GND) carries the
AD74416H and its front end. The power side (PGND) takes a 24 V supply
(19.2 V to 28.8 V) on connector P54. Besides the AD74416H the board carries:

- a MAX17691B isolated flyback that generates AVDD_HI (21 V), AVDD_LO (13 V),
  AVCC and DVCC (5 V) and AVSS (-16 V). Each rail can instead be supplied from
  its own connector.
- ADuM341E and ADuM342E digital isolators for SPI, RESET, ALERT, ADC_RDY and
  GPIO_F.
- an ADR4525 2.5 V reference connected to REFIO through header P44.
- a 33 kOhm NTC thermistor on the LVIN pin for thermocouple cold junction
  compensation, selected by header P12.
- per-channel external PMOS FETs for the digital output function and smart
  blocking diodes controlled by GPIO_A to GPIO_D.
- green LEDs DS1 to DS6 on GPIO_A to GPIO_F, and red (ALERT) and orange
  (ADC_RDY) LEDs on the host side.
- a 24AA32A I2C EEPROM holding the board identification.

Programming
***********

Set ``--shield eval_ad74416h_ardz`` when you invoke ``west build``. For
example:

.. zephyr-app-commands::
   :zephyr-app: samples/drivers/mfd/ad74416h
   :board: stm32h573i_dk
   :shield: eval_ad74416h_ardz
   :goals: build

The shield describes the AD74416H with its ADC, DAC and GPIO child nodes,
labelled ``ad74416h``, ``ad74416h_adc``, ``ad74416h_dac`` and
``ad74416h_gpio``. It does not configure any channel. Add ``channel@N`` nodes
and diagnostics in the application overlay, for example:

.. code-block:: devicetree

   &ad74416h {
           adi,diag-assign = <AD74416H_DIAG_TEMP AD74416H_DIAG_AVDD_HI
                              AD74416H_DIAG_AVCC AD74416H_DIAG_LVIN>;

           channel@0 {
                   reg = <0>;
                   adi,ch-func = <AD74416H_CH_FUNC_VIN>;
           };
   };

Requirements
************

This shield can only be used with a board which provides a configuration for
Arduino connectors and defines node aliases for SPI, I2C and GPIO interfaces
(see :ref:`shields` for more details). The Arduino side isolators are powered
from IOREF through header P7, so the host must provide IOREF between 2.25 V
and 5.5 V.

SYNC must rise after every 40-bit frame, so the shield drives D10 as a GPIO
chip select. On boards where D10 is also the hardware NSS pin, the shield
provides a board overlay that removes NSS from the SPI pin control. One is
provided for :zephyr:board:`stm32h573i_dk`.

Jumper Settings
===============

The shield assumes the default jumper positions of the user guide (Table 1).
The settings that change what the host sees are:

+---------+-------------------------------+-----------------------------------+
| Header  | Default                       | Effect on the devicetree          |
+=========+===============================+===================================+
| P8      | Pin 1 to Pin 3, SYNC on D10   | Other positions move SYNC to A0,  |
|         |                               | A1 or A2: change ``cs-gpios``.    |
+---------+-------------------------------+-----------------------------------+
| P11     | Both jumpers on, address 0    | Change ``adi,dev-addr``.          |
+---------+-------------------------------+-----------------------------------+
| P40     | Open, RESET not connected     | Close it and add ``reset-gpios``  |
|         |                               | on D4 to use the hardware reset.  |
|         |                               | Without it the driver uses the    |
|         |                               | software reset.                   |
+---------+-------------------------------+-----------------------------------+
| P41     | Open, GPIO_F not driven       | When closed, A5 drives GPIO_F.    |
|         |                               | Configure GPIO_F as an input.     |
+---------+-------------------------------+-----------------------------------+
| P42,    | Closed, ALERT and ADC_RDY     | Remove ``alert-gpios`` or         |
| P43     | connected                     | ``adc-rdy-gpios`` when opened.    |
+---------+-------------------------------+-----------------------------------+
| P44     | Closed, ADR4525 on REFIO      | When opened, add                  |
|         |                               | ``adi,internal-ref``, see         |
|         |                               | `Voltage Reference`_.             |
+---------+-------------------------------+-----------------------------------+

Pin Assignments
===============

+--------------+----------------------------------------------------------+
| Arduino Pin  | Function                                                 |
+==============+==========================================================+
| A0, A1, A2   | Alternative SYNC lines, selected by header P8            |
+--------------+----------------------------------------------------------+
| A5           | GPIO_F input of the AD74416H, through header P41 (open)  |
+--------------+----------------------------------------------------------+
| D2           | ADC_RDY (active low, open drain, pulled up on the board) |
+--------------+----------------------------------------------------------+
| D4           | RESET (active low), through header P40 (open)            |
+--------------+----------------------------------------------------------+
| D7           | ALERT (active low, open drain, pulled up on the board)   |
+--------------+----------------------------------------------------------+
| D10          | SYNC, SPI chip select (active low)                       |
+--------------+----------------------------------------------------------+
| D11          | SPI MOSI (SDI)                                           |
+--------------+----------------------------------------------------------+
| D12          | SPI MISO (SDO), high impedance while SYNC is high        |
+--------------+----------------------------------------------------------+
| D13          | SPI SCLK                                                 |
+--------------+----------------------------------------------------------+
| SDA, SCL     | 24AA32A EEPROM at address 0x52, 10 kOhm pull-ups         |
+--------------+----------------------------------------------------------+

Supplies
========

The shield describes the flyback outputs as ``regulator-fixed`` nodes and links
them to the AD74416H with the ``*-supply`` properties: AVDD_HI 21 V, AVDD_LO
13 V, AVCC and DVCC 5 V, AVSS -16 V, and the ADR4525 2.5 V reference. The nodes
only describe the board; nothing switches them. Self-tests compare the supply
diagnostics with these voltages.

DO_VDD comes from connector P32 by default (P33 pin 1 to pin 2). P32 is not
fitted, so the shield has no ``do-vdd-supply`` and
``SUPPLY_ALERT_STATUS.DO_VDD_ERR`` stays set. When DO_VDD is powered, from P32
or from the AVDD_HI domain (P33 pin 2 to pin 3), describe it in the
application overlay:

.. code-block:: devicetree

   &ad74416h {
           do-vdd-supply = <&eval_ad74416h_ardz_avdd_hi>;
   };

Voltage Reference
=================

By default header P44 connects the ADR4525 to REFIO and the AD74416H runs from this external
2.5 V reference. To use the AD74416H internal reference instead, remove the jumper from P44 and
enable it in the application overlay:

.. code-block:: devicetree

   &ad74416h {
           adi,internal-ref;
           /delete-property/ refio-supply;
   };

The internal reference drives REFIO, so never set ``adi,internal-ref`` with P44 closed: it
would drive against the ADR4525 output. The LVIN thermistor divider is supplied from the
ADR4525 output and is not affected by P44.

LEDs
====

The ``ad74416h_leds`` node describes DS1 to DS6 on GPIO_A to GPIO_F. It is
disabled because the LED driver configures every pin as an output at boot.
With the default jumpers the GPIOs only drive the LEDs: the smart blocking
diode headers P45, P47, P49 and P51 and the GPIO_F header P41 are open. An
output would conflict with a fitted smart diode header, with GPIO controlled
digital outputs and with GPIO_F driven from A5 through a fitted P41. Enable
the node in the application overlay when the GPIOs are used only for the
LEDs:

.. code-block:: devicetree

   &ad74416h_leds {
           status = "okay";
   };

EEPROM
======

The 24AA32A is described as ``eeprom_eval_ad74416h_ardz``. It is marked
``read-only`` because it holds the board identification that the ADI ACE
software reads.

Emulation on native_sim
***********************

On :zephyr:board:`native_sim`, an emulator stands in for the evaluation board
and the AD74416H on it, so applications and their tests run on the host. List
the :ref:`native_sim_arduino` shield first, which gives native_sim an Arduino
header:

.. zephyr-app-commands::
   :zephyr-app: samples/drivers/mfd/ad74416h
   :board: native_sim/native/64
   :shield: native_sim_arduino,eval_ad74416h_ardz
   :goals: build

The shield's native_sim overlay adds the board emulator,
``adi,eval-ad74416h-ardz-emul``. It enables the emulators and sets a 10 us
system tick, so conversions take their data sheet times and the DAC slews at
the configured rate.

The board emulator models:

- Each channel's 12 ohm RSENSE between SENSEHF and the I/OP_x terminal, and
  the ISP_x and ISN_x sense terminals. I/ON_x is the field ground.
- Loads from a terminal to ground (short, resistor, voltage or current source)
  and wires between terminals. The network is solved at each conversion, with
  the voltage output current limit and compliance.
- The jumpers, with the defaults in `EVAL-AD74416H-ARDZ user guide UG-2153`_.
  Properties ending in ``-open`` or ``-closed`` change a default, and tests can
  move them at run time:

  - P36 or P38 open, P8 off D10 or a P11 address that differs from
    ``adi,dev-addr`` leave the driver without a working bus.
  - P37, P42 and P43 cut ALERT and ADC_RDY.
  - P39 with P40 connects RESET to D4, and with P41 connects GPIO_F to A5.
  - P44 open without ``adi,internal-ref`` leaves the ADC without a reference,
    so conversions read full scale.
  - P46, P48, P50 and P52 connect ISP_x to I/OP_x.
  - P7, P45, P47, P49 and P51 are stored only. P34 and P35 turn LEDs DS8 and
    DS9 off. The power jumpers are not modelled.

- The GPIO_x lines and the LEDs DS1 to DS6 on them, DS7 for the supply, DS8 for
  ALERT and DS9 for ADC_RDY.
- The 24 V supply on P54, with a power-on reset when it returns, and the
  diagnostics: temperature, AVDD_HI, AVCC, DVCC and the sense pins.
- The 24AA32A EEPROM, through the AT24 emulator.

With the shell enabled, ``emul eval`` commands change the board while the
application runs, as a test rig changes the real one. For example, with
channel B driving 5 V, the loopback from I/OP_B to I/OP_A, and GPIO_C driven
high from outside:

.. code-block:: console

   uart:~$ emul eval wire b.op a.op
   uart:~$ emul eval gpio set c 1
   uart:~$ emul eval led
   ds1=0
   ds2=0
   ds3=1
   ...
   uart:~$ emul eval node a lf
   lf_a_uv=5000000

Tests in C use the same functions from ``eval_ad74416h_ardz_emul.h``.

SPICE waveforms and sources
===========================

Waveform files from the host drive a terminal source or a GPIO_x line, so a
circuit simulation can stand in for what is connected to the board. LTspice
PWL files, ngspice ``wrdata`` output and CSV files work, with SPICE scale
suffixes. Each line is a time in seconds and values; pick the value column
when there are several:

.. code-block:: console

   uart:~$ emul eval wave load a.op sensor.pwl
   uart:~$ emul eval wave start a.op loop
   uart:~$ emul eval wave load gpio_c sim.csv 3
   uart:~$ emul eval wave start gpio_c

``a.op`` is a voltage source on I/OP_A, ``a.op:i`` a current source into it,
and ``gpio_c`` the GPIO_C line, high above 1.65 V.

The other way round, the DAC outputs and GPIO_x levels that the application
drives are recorded and written as SPICE sources: a PWL file per signal and a
netlist fragment to include in a simulation:

.. code-block:: console

   uart:~$ emul eval rec add dac_b gpio_a
   uart:~$ emul eval rec start
   ...
   uart:~$ emul eval rec stop
   uart:~$ emul eval rec write run1

.. code-block:: spice

   .include run1.inc
   * VDAC_B drives node dac_b, VGPIO_A node gpio_a
   RLOAD dac_b 0 1k

To record a whole run without the shell, start the application with
``--eval_rec=dac_b,gpio_a:run1``; the files are written when it exits.
``--eval_wave=a.op=sensor.pwl`` plays a waveform from boot.

Live SPICE co-simulation
========================

Waveform files only go one way. To let the circuit react to what the
application drives, ngspice can simulate a netlist on the terminals while the
application runs. ngspice runs a transient analysis in step with the emulated
time: whenever the AD74416H converts or changes a channel's drive or a GPIO_x
output, the analysis advances to that time. While it computes, the emulated
time stands still, so runs are repeatable. A capacitor, a sensor model or an
electrochemical cell can then be charged by channel B and measured by
channel A, with the application deciding what to do next from the results.

It needs the ngspice shared library, for example the ``libngspice`` package
on Fedora or ``libngspice0`` on Debian and Ubuntu. The emulator loads it when a
netlist is loaded, so the build does not need it. Without it, loading returns
``-ENOTSUP``.

The netlist connects to these nodes, with I/ON at ground (``0``):

.. list-table::
   :header-rows: 1

   * - Node
     - Terminal
   * - ``hf_a`` to ``hf_d``
     - SENSEHF, the AD74416H side of RSENSE
   * - ``iop_a`` to ``iop_d``
     - I/OP_x, SENSELF
   * - ``isp_a`` to ``isp_d``, ``isn_a`` to ``isn_d``
     - ISP_x and ISN_x, VSENSEP and VSENSEN
   * - ``gpio_a`` to ``gpio_f``
     - The GPIO_x lines

The emulator adds the board around the netlist, from the same values as its
network solver: RSENSE, the sense inputs, the leakage, the closed ISP_x links,
and each channel's output stage. The output stage regulates the sense node to
the DAC voltage within the 16 mA or 8 mA current limit, sources the DAC
current, or loads the terminal as the channel function does, and keeps
SENSEHF within its compliance, 1 V inside AVDD_HI and AVSS. Names starting
with ``ev`` are the emulator's own: do not use them in the netlist.

The netlist is included in the deck, so it has no title line, ``.tran`` or
``.end``. Models, subcircuits, parameters and ``.options`` work. For example,
a 10 kohm and 100 uF RC filter on the loopback from I/OP_B to I/OP_A:

.. code-block:: spice

   * rc.cir
   R1 iop_b iop_a 10k
   C1 iop_a 0 100u

The AD74416H sample drives 5 V on channel B and reads channel A once a second.
Started with ``--eval_spice``, which loads a netlist from boot, it follows the
capacitor charging towards 4.944 V, the 10 kohm divided against channel A's
1 Mohm input and the 10 Mohm VSENSEP input linked by P46:

.. code-block:: console

   $ ./build/zephyr/zephyr.exe --eval_spice=rc.cir
   [00:00:00.254,340] <inf> main: Channel A: 1106763 uV
   [00:00:01.504,860] <inf> main: Channel A: 3860740 uV
   [00:00:02.755,380] <inf> main: Channel A: 4638292 uV
   [00:00:04.005,900] <inf> main: Channel A: 4857824 uV

With the shell, ``emul eval spice`` loads and unloads netlists and reads any
node, or the current through a voltage source as ``i(<source>)``:

.. code-block:: console

   uart:~$ emul eval spice probe v(iop_a)
   v(iop_a)=4.770278
   uart:~$ emul eval spice status
   loaded=1 failed=0 points=3556
   time_s=3.513770
   uart:~$ emul eval spice unload
   uart:~$ emul eval spice load other.cir

While a netlist is loaded, loads, wires, terminal waveforms and the ISP_x link
jumpers cannot change, and ``emul eval node`` and ``emul eval current`` read
ngspice's nodes. Unloading it, or resetting the board, returns to the network
solver.

Without an IBIS model, a GPIO_x output drives DVCC or ground through 40 ohm
on GPIO_A to GPIO_D and 460 ohm on GPIO_E and GPIO_F. These are the slopes of
the typical pull-up and pull-down tables near the rails in the AD74416H IBIS
model. To use the IBIS model's own I/V tables, download it from the
`AD74416H product page`_ and give it after the netlist, or with
``--eval_spice_ibis``:

.. code-block:: console

   uart:~$ emul eval spice load leds.cir ad74416h.ibs

Each GPIO_x pin uses the model its ``[Pin]`` entry names, or the first model
of that ``[Model Selector]``. Its typical ``[Pullup]``, ``[Pulldown]``,
``[POWER Clamp]`` and ``[GND Clamp]`` tables become behavioural sources.

The co-simulation does not model:

- The output stage's own dynamics: the DAC output follows the DAC code, slewed
  in steps when slewing is enabled, and the regulation is instantaneous.
  HART is not modelled.
- GPIO_x edge rates and pin capacitance (the IBIS ``[Ramp]`` and ``C_comp``),
  and the LEDs DS1 to DS6. The AD74416H reads GPIO_x inputs from the
  emulator, not from the netlist.
- More than 10\ :sup:`6` s of simulated time, or more than one board at a
  time.

ngspice takes steps of at most
:kconfig:option:`CONFIG_EVAL_AD74416H_ARDZ_EMUL_NGSPICE_TMAX_US` (1 ms), and
1 us after the drive changes. Values are passed to the emulator as each
step is accepted, so memory does not grow with the simulated time. For
debugging, ``EVAL_EMUL_NGSPICE_VERBOSE=1`` prints ngspice's output,
``EVAL_EMUL_NGSPICE_DECK=<file>`` writes the generated deck, and
``EVAL_EMUL_NGSPICE_LIB=<path>`` loads another library.

References
**********

- `AD74416H product page`_
- `EVAL-AD74416H-ARDZ user guide UG-2153`_
- `EVAL-AD74416H-ARDZ schematic`_

.. _AD74416H product page:
   https://www.analog.com/en/products/ad74416h.html

.. _EVAL-AD74416H-ARDZ user guide UG-2153:
   https://www.analog.com/media/en/technical-documentation/user-guides/eval-ad74416h-ug-2153.pdf

.. _EVAL-AD74416H-ARDZ schematic:
   https://www.analog.com/media/en/technical-documentation/eval-board-schematic/eval-ad74416h-ardz-schematic.pdf
