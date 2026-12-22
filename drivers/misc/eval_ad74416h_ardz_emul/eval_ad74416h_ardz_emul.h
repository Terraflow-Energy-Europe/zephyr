/*
 * Copyright (c) 2026 Terraflow Energy Europe
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Backdoor API of the EVAL-AD74416H-ARDZ board emulator, for tests and the
 * emulator shell.
 */

#ifndef ZEPHYR_DRIVERS_MISC_EVAL_AD74416H_ARDZ_EMUL_H_
#define ZEPHYR_DRIVERS_MISC_EVAL_AD74416H_ARDZ_EMUL_H_

#include <stdbool.h>
#include <stdint.h>

#include <zephyr/device.h>
#include <zephyr/sys/util.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Screw terminals of a channel that loads and wires connect to */
enum eval_emul_term {
	/** I/OP_x, the SENSELF side of RSENSE */
	EVAL_EMUL_TERM_OP,
	/** ISP_x, sense positive (VSENSEP) */
	EVAL_EMUL_TERM_ISP,
	/** ISN_x, sense negative (VSENSEN) */
	EVAL_EMUL_TERM_ISN,
	EVAL_EMUL_TERM_COUNT,
};

/** Circuit nodes of a channel */
enum eval_emul_node {
	/** SENSEHF_x, driven by VIOUT_x */
	EVAL_EMUL_NODE_HF,
	/** SENSELF_x, the I/OP_x terminal */
	EVAL_EMUL_NODE_LF,
	/** VSENSEP_x, the ISP_x terminal */
	EVAL_EMUL_NODE_ISP,
	/** VSENSEN_x, the ISN_x terminal */
	EVAL_EMUL_NODE_ISN,
	EVAL_EMUL_NODE_COUNT,
};

/** Load between a terminal and the field ground (I/ON_x) */
enum eval_emul_load_type {
	EVAL_EMUL_LOAD_OPEN,
	/** 1 mohm */
	EVAL_EMUL_LOAD_SHORT,
	/** Resistor, value in ohms */
	EVAL_EMUL_LOAD_RES,
	/** Voltage source, value in volts, with a series resistance */
	EVAL_EMUL_LOAD_VSRC,
	/** Current source into the terminal, value in amps */
	EVAL_EMUL_LOAD_ISRC,
};

struct eval_emul_load {
	enum eval_emul_load_type type;
	double value;
	/** Series resistance of a voltage source in ohms, 0 for 1 mohm */
	double rser;
};

/** Board jumpers. Two-position links are 0 open and 1 closed. */
enum eval_emul_jumper {
	/** Digital I/O supply: 0 3.3 V (pins 1-2), 1 5 V (pins 2-3) */
	EVAL_EMUL_P7,
	/** SYNC routing, EVAL_EMUL_P8_* */
	EVAL_EMUL_P8,
	/** Device address 0 to 3, set by the two links */
	EVAL_EMUL_P11,
	EVAL_EMUL_P34,
	EVAL_EMUL_P35,
	EVAL_EMUL_P36,
	EVAL_EMUL_P37,
	EVAL_EMUL_P38,
	EVAL_EMUL_P39,
	EVAL_EMUL_P40,
	EVAL_EMUL_P41,
	EVAL_EMUL_P42,
	EVAL_EMUL_P43,
	EVAL_EMUL_P44,
	EVAL_EMUL_P45,
	EVAL_EMUL_P46,
	EVAL_EMUL_P47,
	EVAL_EMUL_P48,
	EVAL_EMUL_P49,
	EVAL_EMUL_P50,
	EVAL_EMUL_P51,
	EVAL_EMUL_P52,
	EVAL_EMUL_JUMPER_COUNT,
};

#define EVAL_EMUL_OPEN   0
#define EVAL_EMUL_CLOSED 1

/** P8 positions: the Arduino pin SYNC comes from */
#define EVAL_EMUL_P8_D10 0
#define EVAL_EMUL_P8_A0  1
#define EVAL_EMUL_P8_A1  2
#define EVAL_EMUL_P8_A2  3

/** LED bits returned by eval_emul_leds_get(), DS1 to DS9 */
#define EVAL_EMUL_LED_DS(n) BIT((n) - 1)

/** State of a GPIO_x line */
struct eval_emul_gpio_state {
	/** The AD74416H drives the pin */
	bool driven;
	/** Level the AD74416H drives */
	bool drive_level;
	/** Level injected by a test, or -1 for none */
	int8_t injected;
	/** Level A5 drives through P41 (GPIO_F only), or -1 for none */
	int8_t header;
	/** Resolved level on the line */
	bool level;
};

struct eval_emul_stats {
	/** Network solutions */
	uint32_t solves;
	/** Times a channel output hit its current limit or compliance */
	uint32_t limit_hits;
	/** Times a GPIO line was driven to different levels at once */
	uint32_t gpio_conflicts;
	/** Resets through the RESET pin or power-on */
	uint32_t resets;
};

/** Jumper name, such as "p36" */
const char *eval_emul_jumper_name(enum eval_emul_jumper jumper);

/** Jumper with a name, or -EINVAL */
int eval_emul_jumper_find(const char *name);

/** Largest value of a jumper */
int eval_emul_jumper_max(enum eval_emul_jumper jumper);

/** Set a jumper. Returns -EINVAL for an unknown jumper or value. */
int eval_emul_jumper_set(const struct device *dev, enum eval_emul_jumper jumper, int value);

/** Get a jumper, or -EINVAL for an unknown jumper */
int eval_emul_jumper_get(const struct device *dev, enum eval_emul_jumper jumper);

/** Connect a load from a terminal to the field ground. */
int eval_emul_load_set(const struct device *dev, uint8_t ch, enum eval_emul_term term,
		       const struct eval_emul_load *load);

/** Get the load on a terminal. */
int eval_emul_load_get(const struct device *dev, uint8_t ch, enum eval_emul_term term,
		       struct eval_emul_load *load);

/**
 * @brief Connect two terminals through a resistance.
 *
 * @param ohm Resistance, 0 for a 1 mohm wire.
 *
 * @retval -ENOMEM when CONFIG_EVAL_AD74416H_ARDZ_EMUL_MAX_WIRES are in use
 */
int eval_emul_wire(const struct device *dev, uint8_t ch_a, enum eval_emul_term term_a,
		   uint8_t ch_b, enum eval_emul_term term_b, double ohm);

/** Remove the connection between two terminals, or -ENOENT. */
int eval_emul_unwire(const struct device *dev, uint8_t ch_a, enum eval_emul_term term_a,
		     uint8_t ch_b, enum eval_emul_term term_b);

/** Drive a GPIO_x line from outside the board: 0, 1, or -1 to stop. */
int eval_emul_gpio_inject(const struct device *dev, uint8_t pin, int level);

/** Get the state of a GPIO_x line. */
int eval_emul_gpio_get(const struct device *dev, uint8_t pin, struct eval_emul_gpio_state *state);

/** LEDs that are lit, EVAL_EMUL_LED_DS() bits */
uint16_t eval_emul_leds_get(const struct device *dev);

/**
 * @brief Set the supply on P54 in microvolts, 0 to remove it.
 *
 * Removing the supply powers the AD74416H down and floats its SPI output.
 * Restoring it resets the AD74416H.
 */
void eval_emul_supply_set(const struct device *dev, int32_t uv);

/** Supply on P54 in microvolts */
int32_t eval_emul_supply_get(const struct device *dev);

/** Set the die temperature in milli-degrees Celsius. */
void eval_emul_temp_set(const struct device *dev, int32_t mdegc);

/** Solve the network and get a node voltage in volts. */
int eval_emul_node_get(const struct device *dev, uint8_t ch, enum eval_emul_node node,
		       double *volts);

/** Solve the network and get the current out of a channel through RSENSE, in amps. */
int eval_emul_current_get(const struct device *dev, uint8_t ch, double *amps);

/** Get the statistics. */
const struct eval_emul_stats *eval_emul_stats_get(const struct device *dev);

/**
 * @brief Return the board to its devicetree state.
 *
 * Removes loads, wires, injected levels and waveforms, stops and clears
 * recording, and restores the jumpers, supply and temperature. Clears the
 * statistics.
 */
void eval_emul_reset(const struct device *dev);

/**
 * @name SPICE waveforms
 *
 * Waveform files, for example exported from a SPICE simulation, drive a
 * terminal source or a GPIO_x line over time. Each line of a file is a time in
 * seconds and values, separated by spaces, tabs or commas: an LTspice PWL
 * file, ngspice wrdata output or a CSV file. Numbers may have SPICE scale
 * suffixes (f, p, n, u, m, k, meg, g). Lines that do not start with a number,
 * such as headers, and lines starting with '*', ';' or '#' are skipped.
 * Values are linearly interpolated, and hold their last value at the end
 * unless looped. Time starts when the waveform starts.
 * @{
 */

/** What a waveform drives */
enum eval_emul_wave_kind {
	/** Voltage source on a terminal, in volts */
	EVAL_EMUL_WAVE_VSRC,
	/** Current source into a terminal, in amps */
	EVAL_EMUL_WAVE_ISRC,
	/** GPIO_x line, high above EVAL_EMUL_GPIO_THRESHOLD_V */
	EVAL_EMUL_WAVE_GPIO,
};

/** Threshold of a GPIO_x line driven by a waveform, in volts */
#define EVAL_EMUL_GPIO_THRESHOLD_V 1.65

struct eval_emul_wave_target {
	enum eval_emul_wave_kind kind;
	/** Channel, or GPIO pin 0 to 5 for EVAL_EMUL_WAVE_GPIO */
	uint8_t index;
	/** Terminal of a source */
	enum eval_emul_term term;
};

/**
 * @brief Parse a waveform target.
 *
 * "a.op" to "d.isn" for a voltage source on a terminal, with ":i" appended
 * for a current source, or "gpio_a" to "gpio_f" for a GPIO_x line.
 */
int eval_emul_wave_target_parse(const char *str, struct eval_emul_wave_target *target);

/**
 * @brief Load a waveform for a target, replacing any it had.
 *
 * A source target replaces the load on its terminal with a voltage source
 * (1 mohm series resistance) or a current source.
 *
 * @param path   Host file
 * @param column Field with the values, 1 for the second; the first is time.
 *               For ngspice wrdata with several vectors, vector n is at 2n + 1.
 *
 * @retval -ENOENT if the file cannot be read
 * @retval -EINVAL if it has no points or times decrease
 * @retval -E2BIG if it has more than CONFIG_EVAL_AD74416H_ARDZ_EMUL_WAVE_POINTS
 * @retval -ENOMEM if all CONFIG_EVAL_AD74416H_ARDZ_EMUL_WAVES slots are in use
 */
int eval_emul_wave_load(const struct device *dev, const struct eval_emul_wave_target *target,
			const char *path, int column);

/** Start a loaded waveform from its first point. */
int eval_emul_wave_start(const struct device *dev, const struct eval_emul_wave_target *target,
			 bool loop);

/** Stop and remove a waveform. The target keeps its last value. */
int eval_emul_wave_stop(const struct device *dev, const struct eval_emul_wave_target *target);

/** @} */

/**
 * @name SPICE source export
 *
 * Records DAC outputs and GPIO_x levels as the application drives them, and
 * writes them as SPICE sources, so the application's outputs can drive a
 * circuit simulation. Points are stored when a value changes, including each
 * linear slew step, with the time since recording started.
 * @{
 */

/** Recordable signals */
enum eval_emul_signal {
	/* DAC output of channel A to D: volts in VOUT, amps in IOUT, else 0 */
	EVAL_EMUL_SIGNAL_DAC_A,
	EVAL_EMUL_SIGNAL_DAC_B,
	EVAL_EMUL_SIGNAL_DAC_C,
	EVAL_EMUL_SIGNAL_DAC_D,
	/* GPIO_A to GPIO_F as driven by the AD74416H, 0 V when not driven */
	EVAL_EMUL_SIGNAL_GPIO_A,
	EVAL_EMUL_SIGNAL_GPIO_B,
	EVAL_EMUL_SIGNAL_GPIO_C,
	EVAL_EMUL_SIGNAL_GPIO_D,
	EVAL_EMUL_SIGNAL_GPIO_E,
	EVAL_EMUL_SIGNAL_GPIO_F,
	EVAL_EMUL_SIGNAL_COUNT,
};

/** Signal name, such as "dac_b" */
const char *eval_emul_signal_name(enum eval_emul_signal signal);

/** Signal with a name, or -EINVAL */
int eval_emul_signal_find(const char *name);

/** Select whether a signal is recorded. */
int eval_emul_rec_select(const struct device *dev, enum eval_emul_signal signal, bool on);

/** Start recording the selected signals, clearing earlier points. */
void eval_emul_rec_start(const struct device *dev);

/** Stop recording. The points stay until the next start or clear. */
void eval_emul_rec_stop(const struct device *dev);

/** Drop the recorded points. */
void eval_emul_rec_clear(const struct device *dev);

/**
 * @brief Set how GPIO_x levels are written.
 *
 * @param vhigh_uv High level in microvolts, 3.3 V by default
 * @param trise_ns Edge time in nanoseconds, 10 ns by default
 */
void eval_emul_rec_gpio_opts(const struct device *dev, int32_t vhigh_uv, uint32_t trise_ns);

/** Recording state of a signal */
struct eval_emul_rec_info {
	bool selected;
	/** Points held */
	uint32_t points;
	/** Points lost because the buffer was full */
	uint32_t dropped;
};

int eval_emul_rec_info(const struct device *dev, enum eval_emul_signal signal,
		       struct eval_emul_rec_info *info);

/** Files to write */
#define EVAL_EMUL_REC_PWL BIT(0)
#define EVAL_EMUL_REC_INC BIT(1)

/**
 * @brief Write the recorded signals to host files.
 *
 * EVAL_EMUL_REC_PWL writes one PWL file per signal, <prefix>_<signal>.pwl,
 * with "time value" lines for an LTspice PWL file= source or an ngspice
 * filesource. EVAL_EMUL_REC_INC writes <prefix>.inc, a netlist fragment with
 * an independent PWL source per signal, from node <signal> to ground: a
 * current source for a DAC that last drove a current, otherwise a voltage
 * source.
 *
 * @retval -ENODATA if no signal is selected
 * @retval -EIO if a file cannot be written
 */
int eval_emul_rec_write(const struct device *dev, const char *prefix, uint8_t what);

/** @} */

/**
 * @name Live SPICE co-simulation
 *
 * ngspice simulates a netlist on the terminals in step with the emulated
 * time, so a circuit with capacitors, inductors or non-linear parts reacts to
 * what the application drives, and the application measures the result.
 * libngspice is loaded from the host when a netlist is loaded.
 *
 * The netlist connects to the nodes hf_a to hf_d (SENSEHF), iop_a to iop_d
 * (I/OP, SENSELF), isp_a to isp_d, isn_a to isn_d and gpio_a to gpio_f, with
 * I/ON at ground (0). The board's RSENSE, sense inputs, ISP_x links, the
 * output stages and the GPIO_x drivers are added around it. While it is
 * loaded, loads, wires, the ISP_x link jumpers and terminal waveforms cannot
 * be changed.
 * @{
 */

/**
 * @brief Simulate a netlist from now on.
 *
 * Replaces a netlist already loaded, starting again at its operating point.
 *
 * @param netlist Host file with the netlist, without a title line
 * @param ibis    Host IBIS file with the AD74416H GPIO_x models, or NULL for
 *                a Thevenin driver
 *
 * @retval -ENOTSUP if libngspice cannot be loaded
 * @retval -ENOENT if the netlist cannot be read
 * @retval -EINVAL if the IBIS file has no GPIO_x output models
 * @retval -EBUSY if loads, wires or terminal waveforms are set, or another
 *         board has a netlist loaded
 * @retval -EIO if ngspice rejects the circuit or finds no operating point
 */
int eval_emul_spice_load(const struct device *dev, const char *netlist, const char *ibis);

/** Stop simulating the netlist and return to the network solver. */
void eval_emul_spice_unload(const struct device *dev);

/**
 * @brief Value of an ngspice vector now.
 *
 * @param name Node, such as "iop_a" or "v(iop_a)", or the current through a
 *             voltage source, such as "i(v1)" or "v1#branch"
 *
 * @retval -ENODEV if no netlist is loaded
 * @retval -ENOENT if there is no such vector
 * @retval -EIO if the analysis stopped
 */
int eval_emul_spice_vec(const struct device *dev, const char *name, double *value);

struct eval_emul_spice_status {
	bool loaded;
	/** The analysis stopped with an error */
	bool failed;
	/** Simulated time, seconds since the load */
	double time_s;
	/** Time points ngspice accepted */
	long points;
	/** Last error from ngspice or the load, or "" */
	const char *error;
};

/** Advance the analysis to now and get its state. */
void eval_emul_spice_status(const struct device *dev, struct eval_emul_spice_status *status);

/** @} */

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_DRIVERS_MISC_EVAL_AD74416H_ARDZ_EMUL_H_ */
