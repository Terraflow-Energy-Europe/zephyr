/*
 * Copyright (c) 2026 Terraflow Energy Europe
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Internal state of the EVAL-AD74416H-ARDZ board emulator, shared by its
 * source files.
 */

#ifndef ZEPHYR_DRIVERS_MISC_EVAL_AD74416H_ARDZ_EMUL_PRIV_H_
#define ZEPHYR_DRIVERS_MISC_EVAL_AD74416H_ARDZ_EMUL_PRIV_H_

#include <errno.h>
#include <stdbool.h>
#include <stdint.h>

#include <zephyr/device.h>
#include <zephyr/drivers/emul.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>

#include <zephyr/drivers/mfd/ad74416h.h>
#include "mfd_ad74416h_emul.h"
#include "eval_ad74416h_ardz_emul.h"

#define NUM_CH   AD74416H_NUM_CHANNELS
#define NUM_GPIO AD74416H_NUM_GPIOS
/* Circuit nodes, then one unknown per channel for the VIOUT output voltage */
#define NUM_NODES (NUM_CH * EVAL_EMUL_NODE_COUNT)
#define NUM_VARS  (NUM_NODES + NUM_CH)

/* Board and device constants */
#define RSENSE_OHM       12.0
#define R_WIRE_OHM       0.001
#define R_LEAK_OHM       100e6
#define R_SENSE_IN_OHM   10e6
#define R_VIN_OHM        1e6
#define R_DIN_OHM        1e6
/* Output stage resistance from VIOUT to SENSEHF */
#define R_OUT_OHM        0.1
/* Externally powered current input: 80 ohm including RSENSE */
#define R_IIN_EXT_OHM    68.0
/* Loop powered current input: 120 ohm including RSENSE */
#define R_IIN_LOOP_OHM   108.0
#define VOUT_HEADROOM_V  1.0
#define AVSS_V           (-15.0)
#define AVCC_UV          5000000
#define DVCC_UV          3300000
#define LDO1V8_UV        1800000
#define LVIN_UV          1000000
/* Conversions without a reference read full scale */
#define NO_REF_V         100.0
#define SOLVE_ITERATIONS 4

struct eval_wire {
	bool used;
	uint8_t a;
	uint8_t b;
	double ohm;
};

#ifdef CONFIG_EVAL_AD74416H_ARDZ_EMUL_SPICE
struct eval_wave {
	bool used;
	bool running;
	bool loop;
	struct eval_emul_wave_target target;
	uint32_t n;
	/* Start time in nanoseconds */
	int64_t start_ns;
	/* Seconds and values */
	double t[CONFIG_EVAL_AD74416H_ARDZ_EMUL_WAVE_POINTS];
	double v[CONFIG_EVAL_AD74416H_ARDZ_EMUL_WAVE_POINTS];
};

struct eval_rec_point {
	/* Nanoseconds since recording started */
	int64_t t_ns;
	/* Nanovolts or nanoamps for a DAC, the level for a GPIO_x line */
	int64_t value;
};

struct eval_rec {
	bool selected;
	/* The DAC last drove a current */
	bool current;
	uint32_t head;
	uint32_t count;
	uint32_t dropped;
	struct eval_rec_point points[CONFIG_EVAL_AD74416H_ARDZ_EMUL_REC_POINTS];
};
#endif

struct eval_emul_cfg {
	const struct emul *chip;
	struct gpio_dt_spec reset_gpio;
	struct gpio_dt_spec gpio_f_gpio;
	int8_t jumpers[EVAL_EMUL_JUMPER_COUNT];
	int32_t supply_uv;
	int32_t temp_mdegc;
};

struct eval_emul_data {
	const struct device *dev;
	struct k_mutex lock;
	struct ad74416h_emul_drive drive[NUM_CH];
	struct eval_emul_load loads[NUM_CH][EVAL_EMUL_TERM_COUNT];
	struct eval_wire wires[CONFIG_EVAL_AD74416H_ARDZ_EMUL_MAX_WIRES];
	int8_t jumpers[EVAL_EMUL_JUMPER_COUNT];
	int32_t supply_uv;
	int32_t temp_mdegc;
	/* Supply state last given to the AD74416H */
	bool powered;
	bool gpio_driven[NUM_GPIO];
	bool gpio_level[NUM_GPIO];
	int8_t gpio_injected[NUM_GPIO];
	/* Level a waveform drives on a GPIO_x line, or -1 */
	int8_t gpio_wave[NUM_GPIO];
	/* Header outputs: RESET (D4) active, GPIO_F level from A5 or -1 */
	bool reset_active;
	int8_t a5_level;
	struct gpio_callback header_cb;
	/* What the AD74416H emulator was last told, to only tell it changes */
	struct {
		bool bus_in_off;
		bool bus_out_off;
		bool alert_off;
		bool adc_rdy_off;
		uint8_t addr;
	} applied;
	/* Last solution, volts */
	double v[NUM_VARS];
	struct eval_emul_stats stats;
#ifdef CONFIG_EVAL_AD74416H_ARDZ_EMUL_SPICE
	struct eval_wave waves[CONFIG_EVAL_AD74416H_ARDZ_EMUL_WAVES];
	struct k_work_delayable wave_work;
	struct eval_rec rec[EVAL_EMUL_SIGNAL_COUNT];
	bool rec_running;
	int64_t rec_start_ns;
	int32_t rec_vhigh_uv;
	uint32_t rec_trise_ns;
#endif
#ifdef CONFIG_EVAL_AD74416H_ARDZ_EMUL_NGSPICE
	struct {
		bool loaded;
		/* The analysis stopped with an error */
		bool failed;
		/* Emulated time of the analysis' time 0 */
		int64_t t0_ns;
		/* ngspice vectors of the channel nodes */
		int vec[NUM_CH][EVAL_EMUL_NODE_COUNT];
	} spice;
#endif
};

/* Give the AD74416H the level on each GPIO_x line. Call without the lock. */
void eval_emul_gpio_apply(const struct device *dev);

/* ISP_x to I/OP_x link of each channel */
extern const enum eval_emul_jumper eval_emul_isp_links[NUM_CH];

/* Emulated time in nanoseconds */
static inline int64_t eval_emul_now_ns(void)
{
	return k_ticks_to_ns_floor64(k_uptime_ticks());
}

#ifdef CONFIG_EVAL_AD74416H_ARDZ_EMUL_SPICE
void eval_wave_init(const struct device *dev);
/* Remove all waveforms. Call without the lock. */
void eval_wave_reset(const struct device *dev);
/* Value a waveform gives a terminal source now. Call with the lock held. */
bool eval_wave_source(struct eval_emul_data *data, uint8_t ch, enum eval_emul_term term,
		      double *value);
void eval_rec_init(const struct device *dev);
/* Stop recording and drop all points. Call without the lock. */
void eval_rec_reset(const struct device *dev);
/* Record a channel's drive or a GPIO_x output. Call with the lock held. */
void eval_rec_drive(struct eval_emul_data *data, uint8_t ch,
		    const struct ad74416h_emul_drive *drive);
void eval_rec_gpio(struct eval_emul_data *data, uint8_t pin, bool level, bool driven);
#else
static inline void eval_rec_init(const struct device *dev)
{
	ARG_UNUSED(dev);
}

static inline void eval_rec_reset(const struct device *dev)
{
	ARG_UNUSED(dev);
}

static inline void eval_rec_drive(struct eval_emul_data *data, uint8_t ch,
				  const struct ad74416h_emul_drive *drive)
{
	ARG_UNUSED(data);
	ARG_UNUSED(ch);
	ARG_UNUSED(drive);
}

static inline void eval_rec_gpio(struct eval_emul_data *data, uint8_t pin, bool level,
				 bool driven)
{
	ARG_UNUSED(data);
	ARG_UNUSED(pin);
	ARG_UNUSED(level);
	ARG_UNUSED(driven);
}

static inline void eval_wave_init(const struct device *dev)
{
	ARG_UNUSED(dev);
}

static inline void eval_wave_reset(const struct device *dev)
{
	ARG_UNUSED(dev);
}

static inline bool eval_wave_source(struct eval_emul_data *data, uint8_t ch,
				    enum eval_emul_term term, double *value)
{
	ARG_UNUSED(data);
	ARG_UNUSED(ch);
	ARG_UNUSED(term);
	ARG_UNUSED(value);
	return false;
}
#endif
#ifdef CONFIG_EVAL_AD74416H_ARDZ_EMUL_NGSPICE
/*
 * Live co-simulation. Call these with the lock held. While a netlist is
 * loaded, ngspice gives the node voltages instead of the network solver.
 */
void eval_spice_init(const struct device *dev);
static inline bool eval_spice_active(const struct eval_emul_data *data)
{
	return data->spice.loaded;
}
/*
 * Advance to now with the drive ngspice has, then give it the board's drive.
 * Call after changing the drive.
 */
int eval_spice_update(const struct device *dev);
/* Advance to now and get a node voltage in volts */
int eval_spice_node(const struct device *dev, uint8_t ch, enum eval_emul_node node, double *v);
/* Stop the co-simulation */
void eval_spice_stop(const struct device *dev);
#else
static inline void eval_spice_init(const struct device *dev)
{
	ARG_UNUSED(dev);
}

static inline bool eval_spice_active(const struct eval_emul_data *data)
{
	ARG_UNUSED(data);
	return false;
}

static inline int eval_spice_update(const struct device *dev)
{
	ARG_UNUSED(dev);
	return 0;
}

static inline int eval_spice_node(const struct device *dev, uint8_t ch, enum eval_emul_node node,
				  double *v)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(ch);
	ARG_UNUSED(node);
	ARG_UNUSED(v);
	return -ENOTSUP;
}

static inline void eval_spice_stop(const struct device *dev)
{
	ARG_UNUSED(dev);
}
#endif

#endif /* ZEPHYR_DRIVERS_MISC_EVAL_AD74416H_ARDZ_EMUL_PRIV_H_ */
