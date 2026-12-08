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
 * Removes loads, wires and injected levels, and restores the jumpers, supply
 * and temperature. Clears the statistics.
 */
void eval_emul_reset(const struct device *dev);

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_DRIVERS_MISC_EVAL_AD74416H_ARDZ_EMUL_H_ */
