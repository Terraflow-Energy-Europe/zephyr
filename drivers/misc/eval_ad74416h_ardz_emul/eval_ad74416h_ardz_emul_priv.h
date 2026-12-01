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
#endif
};

/* Give the AD74416H the level on each GPIO_x line. Call without the lock. */
void eval_emul_gpio_apply(const struct device *dev);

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
#else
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

#endif /* ZEPHYR_DRIVERS_MISC_EVAL_AD74416H_ARDZ_EMUL_PRIV_H_ */
