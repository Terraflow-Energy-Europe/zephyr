/*
 * Copyright (c) 2026 Terraflow Energy Europe
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * EVAL-AD74416H-ARDZ board emulator.
 *
 * Acts as the analog front end of the emulated AD74416H. Each channel has the
 * nodes SENSEHF, SENSELF (the I/OP screw terminal), VSENSEP (ISP) and VSENSEN
 * (ISN), with the 12 ohm RSENSE between SENSEHF and SENSELF and I/ON at the
 * field ground. The AD74416H drives SENSEHF according to the channel function.
 * Loads from terminals to ground and wires between terminals complete the
 * network, which is solved by nodal analysis at each conversion.
 *
 * The board also models its jumpers (user guide UG-2153, Table 1), the GPIO_x
 * lines and the LEDs on them, the 24 V supply and the reference.
 */

#define DT_DRV_COMPAT adi_eval_ad74416h_ardz_emul

#include <errno.h>
#include <math.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/emul.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/gpio/gpio_emul.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

#include <zephyr/drivers/mfd/ad74416h.h>
#include "mfd_ad74416h_emul.h"
#include "eval_ad74416h_ardz_emul.h"

LOG_MODULE_REGISTER(eval_ad74416h_ardz_emul, CONFIG_EVAL_AD74416H_ARDZ_EMUL_LOG_LEVEL);

/*
 * The board is set up in two steps. A SYS_INIT hook attaches it to the
 * AD74416H emulator before the AD74416H driver starts, so the driver sees the
 * board's supply and jumpers. The board device itself, which tests and the
 * shell look up, refers to the AD74416H and so starts after it.
 */
BUILD_ASSERT(CONFIG_EVAL_AD74416H_ARDZ_EMUL_INIT_PRIORITY > CONFIG_SPI_INIT_PRIORITY,
	     "The board emulator needs the AD74416H emulator registered");
BUILD_ASSERT(CONFIG_EVAL_AD74416H_ARDZ_EMUL_INIT_PRIORITY < CONFIG_MFD_INIT_PRIORITY,
	     "The board emulator must be attached before the AD74416H driver starts");
BUILD_ASSERT(CONFIG_EVAL_AD74416H_ARDZ_EMUL_DEVICE_INIT_PRIORITY > CONFIG_MFD_INIT_PRIORITY,
	     "The board emulator device refers to the AD74416H");

#define NUM_CH   AD74416H_NUM_CHANNELS
#define NUM_GPIO AD74416H_NUM_GPIOS
/* Circuit nodes, then one unknown per channel for the VIOUT output voltage */
#define NUM_NODES (NUM_CH * EVAL_EMUL_NODE_COUNT)
#define NUM_VARS  (NUM_NODES + NUM_CH)

#define NODE(ch, n) ((ch) * EVAL_EMUL_NODE_COUNT + (n))
#define VIOUT(ch)   (NUM_NODES + (ch))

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

enum out_mode {
	/* VOUT: VIOUT regulates the sense node to the set point */
	OUT_REGULATE,
	/* VIOUT sources a fixed current */
	OUT_CURRENT,
	/* VIOUT is at a fixed voltage */
	OUT_CLAMP,
};

struct out_state {
	enum out_mode mode;
	double value;
};

struct eval_wire {
	bool used;
	uint8_t a;
	uint8_t b;
	double ohm;
};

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
};

static const char *const jumper_names[EVAL_EMUL_JUMPER_COUNT] = {
	[EVAL_EMUL_P7] = "p7",   [EVAL_EMUL_P8] = "p8",   [EVAL_EMUL_P11] = "p11",
	[EVAL_EMUL_P34] = "p34", [EVAL_EMUL_P35] = "p35", [EVAL_EMUL_P36] = "p36",
	[EVAL_EMUL_P37] = "p37", [EVAL_EMUL_P38] = "p38", [EVAL_EMUL_P39] = "p39",
	[EVAL_EMUL_P40] = "p40", [EVAL_EMUL_P41] = "p41", [EVAL_EMUL_P42] = "p42",
	[EVAL_EMUL_P43] = "p43", [EVAL_EMUL_P44] = "p44", [EVAL_EMUL_P45] = "p45",
	[EVAL_EMUL_P46] = "p46", [EVAL_EMUL_P47] = "p47", [EVAL_EMUL_P48] = "p48",
	[EVAL_EMUL_P49] = "p49", [EVAL_EMUL_P50] = "p50", [EVAL_EMUL_P51] = "p51",
	[EVAL_EMUL_P52] = "p52",
};

/* ISP_x to I/OP_x links */
static const enum eval_emul_jumper isp_links[NUM_CH] = {
	EVAL_EMUL_P46, EVAL_EMUL_P48, EVAL_EMUL_P50, EVAL_EMUL_P52,
};

const char *eval_emul_jumper_name(enum eval_emul_jumper jumper)
{
	return (unsigned int)jumper < EVAL_EMUL_JUMPER_COUNT ? jumper_names[jumper] : NULL;
}

int eval_emul_jumper_find(const char *name)
{
	for (int i = 0; i < EVAL_EMUL_JUMPER_COUNT; i++) {
		if (strcmp(name, jumper_names[i]) == 0) {
			return i;
		}
	}

	return -EINVAL;
}

int eval_emul_jumper_max(enum eval_emul_jumper jumper)
{
	switch (jumper) {
	case EVAL_EMUL_P8:
	case EVAL_EMUL_P11:
		return 3;
	default:
		return 1;
	}
}

static bool closed(const struct eval_emul_data *data, enum eval_emul_jumper jumper)
{
	return data->jumpers[jumper] == EVAL_EMUL_CLOSED;
}

static uint8_t term_node(uint8_t ch, enum eval_emul_term term)
{
	static const uint8_t nodes[EVAL_EMUL_TERM_COUNT] = {
		[EVAL_EMUL_TERM_OP] = EVAL_EMUL_NODE_LF,
		[EVAL_EMUL_TERM_ISP] = EVAL_EMUL_NODE_ISP,
		[EVAL_EMUL_TERM_ISN] = EVAL_EMUL_NODE_ISN,
	};

	return NODE(ch, nodes[term]);
}

/* Nodal analysis */

struct mna {
	double a[NUM_VARS][NUM_VARS + 1];
};

/* Conductance between two nodes, or to ground when b < 0 */
static void stamp_g(struct mna *m, int a, int b, double g)
{
	m->a[a][a] += g;
	if (b >= 0) {
		m->a[b][b] += g;
		m->a[a][b] -= g;
		m->a[b][a] -= g;
	}
}

/* Current into a node */
static void stamp_i(struct mna *m, int a, double i)
{
	m->a[a][NUM_VARS] += i;
}

/* Voltage source with series resistance from ground to a node */
static void stamp_v(struct mna *m, int a, double v, double r)
{
	stamp_g(m, a, -1, 1.0 / r);
	stamp_i(m, a, v / r);
}

/* Gaussian elimination with partial pivoting */
static int mna_solve(struct mna *m, double *x)
{
	for (int col = 0; col < NUM_VARS; col++) {
		int pivot = col;

		for (int row = col + 1; row < NUM_VARS; row++) {
			if (fabs(m->a[row][col]) > fabs(m->a[pivot][col])) {
				pivot = row;
			}
		}
		if (fabs(m->a[pivot][col]) < 1e-15) {
			return -EDOM;
		}
		if (pivot != col) {
			for (int k = 0; k <= NUM_VARS; k++) {
				double t = m->a[col][k];

				m->a[col][k] = m->a[pivot][k];
				m->a[pivot][k] = t;
			}
		}
		for (int row = col + 1; row < NUM_VARS; row++) {
			double f = m->a[row][col] / m->a[col][col];

			if (f == 0.0) {
				continue;
			}
			for (int k = col; k <= NUM_VARS; k++) {
				m->a[row][k] -= f * m->a[col][k];
			}
		}
	}

	for (int row = NUM_VARS - 1; row >= 0; row--) {
		double sum = m->a[row][NUM_VARS];

		for (int k = row + 1; k < NUM_VARS; k++) {
			sum -= m->a[row][k] * x[k];
		}
		x[row] = sum / m->a[row][row];
	}

	return 0;
}

static double avdd_hi_v(const struct eval_emul_data *data)
{
	return data->supply_uv / 1e6;
}

static bool is_output(uint8_t func)
{
	return func == AD74416H_CH_FUNC_VOUT || func == AD74416H_CH_FUNC_IOUT ||
	       func == AD74416H_CH_FUNC_IOUT_HART;
}

/* Node VOUT regulates: VSENSEP in 4-wire mode, otherwise SENSELF */
static int vout_sense_node(const struct eval_emul_cfg *cfg, uint8_t ch)
{
	uint16_t out = ad74416h_emul_reg_get(cfg->chip, AD74416H_REG_OUTPUT_CONFIG(ch));

	return NODE(ch, (out & AD74416H_OUT_VOUT_4W_EN) != 0 ? EVAL_EMUL_NODE_ISP
							       : EVAL_EMUL_NODE_LF);
}

static void stamp_channel(const struct eval_emul_cfg *cfg, const struct eval_emul_data *data,
			  struct mna *m, uint8_t ch, const struct out_state *out)
{
	const struct ad74416h_emul_drive *drive = &data->drive[ch];
	int hf = NODE(ch, EVAL_EMUL_NODE_HF);
	int lf = NODE(ch, EVAL_EMUL_NODE_LF);
	int x = VIOUT(ch);
	uint8_t func = data->powered ? drive->func : AD74416H_CH_FUNC_HIGH_IMP;

	if (!is_output(func)) {
		/* No output stage: VIOUT is unused */
		m->a[x][x] = 1.0;
	}

	switch (func) {
	case AD74416H_CH_FUNC_VOUT:
	case AD74416H_CH_FUNC_IOUT:
	case AD74416H_CH_FUNC_IOUT_HART:
		/* VIOUT drives SENSEHF through the output stage resistance */
		m->a[hf][hf] += 1.0 / R_OUT_OHM;
		m->a[hf][x] -= 1.0 / R_OUT_OHM;
		switch (out->mode) {
		case OUT_REGULATE:
			m->a[x][vout_sense_node(cfg, ch)] = 1.0;
			m->a[x][NUM_VARS] = out->value;
			break;
		case OUT_CURRENT:
			/* (VIOUT - SENSEHF) / R_OUT = I */
			m->a[x][x] = 1.0 / R_OUT_OHM;
			m->a[x][hf] = -1.0 / R_OUT_OHM;
			m->a[x][NUM_VARS] = out->value;
			break;
		case OUT_CLAMP:
			m->a[x][x] = 1.0;
			m->a[x][NUM_VARS] = out->value;
			break;
		}
		break;
	case AD74416H_CH_FUNC_VIN:
		stamp_g(m, lf, -1, 1.0 / R_VIN_OHM);
		break;
	case AD74416H_CH_FUNC_IIN_EXT_PWR:
	case AD74416H_CH_FUNC_IIN_EXT_PWR_HART:
		stamp_g(m, hf, -1, 1.0 / R_IIN_EXT_OHM);
		break;
	case AD74416H_CH_FUNC_IIN_LOOP_PWR:
	case AD74416H_CH_FUNC_IIN_LOOP_PWR_HART:
		stamp_v(m, hf, avdd_hi_v(data), R_IIN_LOOP_OHM);
		break;
	case AD74416H_CH_FUNC_RES_MEAS: {
		uint16_t rtd = ad74416h_emul_reg_get(cfg->chip, AD74416H_REG_RTD_CONFIG(ch));

		stamp_i(m, hf, (rtd & AD74416H_RTD_CURRENT) != 0 ? 1e-3 : 500e-6);
		break;
	}
	case AD74416H_CH_FUNC_DIN_LOGIC:
	case AD74416H_CH_FUNC_DIN_LOOP:
		stamp_g(m, lf, -1, 1.0 / R_DIN_OHM);
		break;
	default:
		break;
	}
}

static void stamp_load(struct mna *m, int node, const struct eval_emul_load *load)
{
	switch (load->type) {
	case EVAL_EMUL_LOAD_SHORT:
		stamp_g(m, node, -1, 1.0 / R_WIRE_OHM);
		break;
	case EVAL_EMUL_LOAD_RES:
		stamp_g(m, node, -1, 1.0 / MAX(load->value, R_WIRE_OHM));
		break;
	case EVAL_EMUL_LOAD_VSRC:
		stamp_v(m, node, load->value, load->rser > 0 ? load->rser : R_WIRE_OHM);
		break;
	case EVAL_EMUL_LOAD_ISRC:
		stamp_i(m, node, load->value);
		break;
	default:
		break;
	}
}

static int solve_once(const struct eval_emul_cfg *cfg, struct eval_emul_data *data,
		      const struct out_state *out, double *v)
{
	struct mna m;

	memset(&m, 0, sizeof(m));

	for (int n = 0; n < NUM_NODES; n++) {
		stamp_g(&m, n, -1, 1.0 / R_LEAK_OHM);
	}

	for (uint8_t ch = 0; ch < NUM_CH; ch++) {
		int lf = NODE(ch, EVAL_EMUL_NODE_LF);
		int isp = NODE(ch, EVAL_EMUL_NODE_ISP);
		int isn = NODE(ch, EVAL_EMUL_NODE_ISN);

		stamp_g(&m, NODE(ch, EVAL_EMUL_NODE_HF), lf, 1.0 / RSENSE_OHM);
		stamp_g(&m, isp, -1, 1.0 / R_SENSE_IN_OHM);
		stamp_g(&m, isn, -1, 1.0 / R_SENSE_IN_OHM);
		if (closed(data, isp_links[ch])) {
			stamp_g(&m, isp, lf, 1.0 / R_WIRE_OHM);
		}
		for (int t = 0; t < EVAL_EMUL_TERM_COUNT; t++) {
			stamp_load(&m, term_node(ch, t), &data->loads[ch][t]);
		}
		stamp_channel(cfg, data, &m, ch, &out[ch]);
	}

	ARRAY_FOR_EACH_PTR(data->wires, w) {
		if (w->used) {
			stamp_g(&m, w->a, w->b, 1.0 / MAX(w->ohm, R_WIRE_OHM));
		}
	}

	data->stats.solves++;
	return mna_solve(&m, v);
}

/*
 * Switch an output that exceeds its current limit to a constant current, and
 * one outside its compliance range to a fixed voltage. Returns true when the
 * output changed mode.
 */
static bool out_limit(const struct ad74416h_emul_drive *drive, struct out_state *out,
		      const double *v, uint8_t ch, double vmin, double vmax)
{
	double viout = v[VIOUT(ch)];
	double i = (viout - v[NODE(ch, EVAL_EMUL_NODE_HF)]) / R_OUT_OHM;
	double ilim = drive->i_limit_8ma ? 8e-3 : 16e-3;

	if (out->mode == OUT_CLAMP) {
		return false;
	}

	if (out->mode == OUT_REGULATE && fabs(i) > ilim) {
		*out = (struct out_state){OUT_CURRENT, copysign(ilim, i)};
		return true;
	}

	if (viout > vmax || viout < vmin) {
		*out = (struct out_state){OUT_CLAMP, CLAMP(viout, vmin, vmax)};
		return true;
	}

	return false;
}

/*
 * Solve the network, then apply the output current limits and compliance and
 * solve again until no output changes mode.
 */
static int solve(const struct eval_emul_cfg *cfg, struct eval_emul_data *data)
{
	struct out_state out[NUM_CH];
	double v[NUM_VARS];
	double vmax = avdd_hi_v(data) - VOUT_HEADROOM_V;
	double vmin = AVSS_V + VOUT_HEADROOM_V;
	int ret;

	for (uint8_t ch = 0; ch < NUM_CH; ch++) {
		const struct ad74416h_emul_drive *drive = &data->drive[ch];

		if (drive->func == AD74416H_CH_FUNC_VOUT) {
			out[ch] = (struct out_state){OUT_REGULATE, drive->vout_uv / 1e6};
		} else {
			out[ch] = (struct out_state){OUT_CURRENT, drive->iout_ua / 1e6};
		}
	}

	for (int iter = 0; iter < SOLVE_ITERATIONS; iter++) {
		bool changed = false;

		ret = solve_once(cfg, data, out, v);
		if (ret < 0) {
			return ret;
		}

		for (uint8_t ch = 0; ch < NUM_CH; ch++) {
			if (data->powered && is_output(data->drive[ch].func) &&
			    out_limit(&data->drive[ch], &out[ch], v, ch, vmin, vmax)) {
				data->stats.limit_hits++;
				changed = true;
			}
		}

		if (!changed) {
			break;
		}
	}

	memcpy(data->v, v, sizeof(v));
	return 0;
}

static bool reference_ok(const struct eval_emul_cfg *cfg, const struct eval_emul_data *data)
{
	return closed(data, EVAL_EMUL_P44) ||
	       (ad74416h_emul_reg_get(cfg->chip, AD74416H_REG_PWR_OPTIM_CONFIG) &
		AD74416H_PWR_REF_EN) != 0;
}

/* Analog front end callbacks, called by the AD74416H emulator */

static int afe_pins_get(void *ctx, uint8_t ch, const struct ad74416h_emul_drive *drive,
			struct ad74416h_emul_pins *pins)
{
	const struct device *dev = ctx;
	const struct eval_emul_cfg *cfg = dev->config;
	struct eval_emul_data *data = dev->data;
	int ret = 0;

	k_mutex_lock(&data->lock, K_FOREVER);

	data->drive[ch] = *drive;

	if (!reference_ok(cfg, data)) {
		int64_t nv = (int64_t)(NO_REF_V * 1e9);

		*pins = (struct ad74416h_emul_pins){nv, nv, nv, nv};
		goto out;
	}

	ret = solve(cfg, data);
	if (ret == 0) {
		pins->sensehf_nv = llround(data->v[NODE(ch, EVAL_EMUL_NODE_HF)] * 1e9);
		pins->senself_nv = llround(data->v[NODE(ch, EVAL_EMUL_NODE_LF)] * 1e9);
		pins->vsensep_nv = llround(data->v[NODE(ch, EVAL_EMUL_NODE_ISP)] * 1e9);
		pins->vsensen_nv = llround(data->v[NODE(ch, EVAL_EMUL_NODE_ISN)] * 1e9);
	}

out:
	k_mutex_unlock(&data->lock);
	return ret;
}

static int afe_diag_get(void *ctx, uint8_t diag, uint8_t ch, int64_t *value)
{
	const struct device *dev = ctx;
	const struct eval_emul_cfg *cfg = dev->config;
	struct eval_emul_data *data = dev->data;
	int ret = 0;

	k_mutex_lock(&data->lock, K_FOREVER);

	if (!reference_ok(cfg, data)) {
		*value = INT32_MAX;
		goto out;
	}

	switch (diag) {
	case AD74416H_DIAG_AGND:
	case AD74416H_DIAG_I_DO_SRC:
		*value = 0;
		break;
	case AD74416H_DIAG_TEMP:
		*value = data->temp_mdegc;
		break;
	case AD74416H_DIAG_DVCC:
		*value = DVCC_UV;
		break;
	case AD74416H_DIAG_AVCC:
		*value = AVCC_UV;
		break;
	case AD74416H_DIAG_LDO1V8:
		*value = LDO1V8_UV;
		break;
	case AD74416H_DIAG_AVDD_HI:
	case AD74416H_DIAG_AVDD_LO:
	case AD74416H_DIAG_AVDD_CH:
	case AD74416H_DIAG_DO_VDD:
		*value = data->supply_uv;
		break;
	case AD74416H_DIAG_AVSS:
		*value = (int64_t)(AVSS_V * 1e6);
		break;
	case AD74416H_DIAG_LVIN:
		*value = LVIN_UV;
		break;
	case AD74416H_DIAG_VSENSEP:
	case AD74416H_DIAG_VSENSEN:
		ret = solve(cfg, data);
		if (ret == 0) {
			int node = NODE(ch, diag == AD74416H_DIAG_VSENSEP ? EVAL_EMUL_NODE_ISP
									  : EVAL_EMUL_NODE_ISN);

			*value = llround(data->v[node] * 1e6);
		}
		break;
	default:
		ret = -ENOTSUP;
		break;
	}

out:
	k_mutex_unlock(&data->lock);
	return ret;
}

static void afe_drive_changed(void *ctx, uint8_t ch, const struct ad74416h_emul_drive *drive)
{
	const struct device *dev = ctx;
	struct eval_emul_data *data = dev->data;

	k_mutex_lock(&data->lock, K_FOREVER);
	data->drive[ch] = *drive;
	k_mutex_unlock(&data->lock);
}

/* Level on a GPIO_x line, and whether two sources disagree */
static bool gpio_line(const struct eval_emul_data *data, uint8_t pin, bool *conflict)
{
	int8_t ext = data->gpio_injected[pin];

	if (pin == 5 && ext < 0 && data->a5_level >= 0) {
		ext = data->a5_level;
	}

	*conflict = data->gpio_driven[pin] && ext >= 0 && ext != data->gpio_level[pin];

	if (data->gpio_driven[pin]) {
		return data->gpio_level[pin];
	}

	/* Undriven lines are pulled low through their LED */
	return ext > 0;
}

/* Give the AD74416H the level on each GPIO_x line. Call without the lock. */
static void gpio_apply(const struct device *dev)
{
	const struct eval_emul_cfg *cfg = dev->config;
	struct eval_emul_data *data = dev->data;
	bool levels[NUM_GPIO];

	k_mutex_lock(&data->lock, K_FOREVER);
	for (uint8_t pin = 0; pin < NUM_GPIO; pin++) {
		bool conflict;

		levels[pin] = gpio_line(data, pin, &conflict);
		if (conflict) {
			data->stats.gpio_conflicts++;
			LOG_WRN("GPIO_%c driven both ways", 'A' + pin);
		}
	}
	k_mutex_unlock(&data->lock);

	for (uint8_t pin = 0; pin < NUM_GPIO; pin++) {
		ad74416h_emul_gpi_set(cfg->chip, pin, levels[pin]);
	}
}

static void afe_gpio_changed(void *ctx, uint8_t pin, bool level, bool driven)
{
	const struct device *dev = ctx;
	struct eval_emul_data *data = dev->data;

	k_mutex_lock(&data->lock, K_FOREVER);
	data->gpio_driven[pin] = driven;
	data->gpio_level[pin] = level;
	k_mutex_unlock(&data->lock);

	gpio_apply(dev);
}

static const struct ad74416h_emul_afe_api afe_api = {
	.pins_get = afe_pins_get,
	.diag_get = afe_diag_get,
	.drive_changed = afe_drive_changed,
	.gpio_changed = afe_gpio_changed,
};

/*
 * Give the AD74416H the effect of the supply and jumpers on its bus, address
 * and interrupt pins. Call without the lock.
 */
static void jumpers_apply(const struct device *dev)
{
	const struct eval_emul_cfg *cfg = dev->config;
	struct eval_emul_data *data = dev->data;
	bool powered;
	bool power_on;
	bool selected;
	bool bus_in_off;
	bool bus_out_off;
	bool alert_off;
	bool adc_rdy_off;
	uint8_t addr;

	k_mutex_lock(&data->lock, K_FOREVER);

	powered = data->supply_uv > 0;
	power_on = powered && !data->powered;
	data->powered = powered;

	/* Only SYNC on D10 selects the device */
	selected = data->jumpers[EVAL_EMUL_P8] == EVAL_EMUL_P8_D10 && closed(data, EVAL_EMUL_P38);
	bus_in_off = !powered || !selected;
	bus_out_off = !powered || !selected || !closed(data, EVAL_EMUL_P36);
	alert_off = !powered || !closed(data, EVAL_EMUL_P37) || !closed(data, EVAL_EMUL_P42);
	adc_rdy_off = !powered || !closed(data, EVAL_EMUL_P37) || !closed(data, EVAL_EMUL_P43);
	addr = data->jumpers[EVAL_EMUL_P11];

	if (power_on) {
		data->stats.resets++;
	}

	bool bus_changed = bus_in_off != data->applied.bus_in_off ||
			   bus_out_off != data->applied.bus_out_off;
	bool addr_changed = addr != data->applied.addr;
	bool irq_changed = alert_off != data->applied.alert_off ||
			   adc_rdy_off != data->applied.adc_rdy_off;

	data->applied.bus_in_off = bus_in_off;
	data->applied.bus_out_off = bus_out_off;
	data->applied.addr = addr;
	data->applied.alert_off = alert_off;
	data->applied.adc_rdy_off = adc_rdy_off;

	k_mutex_unlock(&data->lock);

	if (bus_changed) {
		ad74416h_emul_bus_disconnect(cfg->chip, bus_in_off, bus_out_off);
	}
	if (addr_changed) {
		ad74416h_emul_dev_addr_set(cfg->chip, addr);
	}
	if (irq_changed) {
		ad74416h_emul_irq_pins_disconnect(cfg->chip, alert_off, adc_rdy_off);
	}
	if (power_on) {
		/* Power-on reset */
		ad74416h_emul_hw_reset(cfg->chip);
	}
}

/* Read the host outputs on the Arduino header: RESET on D4 and GPIO_F from A5 */
static void header_update(const struct device *dev)
{
	const struct eval_emul_cfg *cfg = dev->config;
	struct eval_emul_data *data = dev->data;
	bool reset = false;

	k_mutex_lock(&data->lock, K_FOREVER);

	if (cfg->reset_gpio.port != NULL) {
		const struct device *port = cfg->reset_gpio.port;
		int raw = gpio_emul_output_get(port, cfg->reset_gpio.pin);
		bool active = raw >= 0 &&
			      (raw != 0) != ((cfg->reset_gpio.dt_flags & GPIO_ACTIVE_LOW) != 0);
		bool connected = closed(data, EVAL_EMUL_P39) && closed(data, EVAL_EMUL_P40);

		reset = connected && data->powered && active && !data->reset_active;
		data->reset_active = connected && active;
		if (reset) {
			data->stats.resets++;
		}
	}

	if (cfg->gpio_f_gpio.port != NULL) {
		const struct device *port = cfg->gpio_f_gpio.port;
		gpio_flags_t flags = 0;
		int raw = gpio_emul_output_get(port, cfg->gpio_f_gpio.pin);

		(void)gpio_emul_flags_get(port, cfg->gpio_f_gpio.pin, &flags);
		if (closed(data, EVAL_EMUL_P39) && closed(data, EVAL_EMUL_P41) &&
		    (flags & GPIO_OUTPUT) != 0 && raw >= 0) {
			data->a5_level = raw != 0;
		} else {
			data->a5_level = -1;
		}
	}

	k_mutex_unlock(&data->lock);

	if (reset) {
		ad74416h_emul_hw_reset(cfg->chip);
	}
	gpio_apply(dev);
}

static void header_changed(const struct device *port, struct gpio_callback *cb, uint32_t pins)
{
	struct eval_emul_data *data = CONTAINER_OF(cb, struct eval_emul_data, header_cb);

	ARG_UNUSED(port);
	ARG_UNUSED(pins);

	header_update(data->dev);
}

/* Backdoor API */

int eval_emul_jumper_set(const struct device *dev, enum eval_emul_jumper jumper, int value)
{
	struct eval_emul_data *data = dev->data;

	if ((unsigned int)jumper >= EVAL_EMUL_JUMPER_COUNT || value < 0 ||
	    value > eval_emul_jumper_max(jumper)) {
		return -EINVAL;
	}

	k_mutex_lock(&data->lock, K_FOREVER);
	data->jumpers[jumper] = value;
	k_mutex_unlock(&data->lock);

	jumpers_apply(dev);
	/* P39, P40 and P41 decide what the header pins reach */
	header_update(dev);
	return 0;
}

int eval_emul_jumper_get(const struct device *dev, enum eval_emul_jumper jumper)
{
	struct eval_emul_data *data = dev->data;

	if ((unsigned int)jumper >= EVAL_EMUL_JUMPER_COUNT) {
		return -EINVAL;
	}

	return data->jumpers[jumper];
}

int eval_emul_load_set(const struct device *dev, uint8_t ch, enum eval_emul_term term,
		       const struct eval_emul_load *load)
{
	struct eval_emul_data *data = dev->data;

	if (ch >= NUM_CH || (unsigned int)term >= EVAL_EMUL_TERM_COUNT) {
		return -EINVAL;
	}

	k_mutex_lock(&data->lock, K_FOREVER);
	data->loads[ch][term] = *load;
	k_mutex_unlock(&data->lock);

	return 0;
}

int eval_emul_load_get(const struct device *dev, uint8_t ch, enum eval_emul_term term,
		       struct eval_emul_load *load)
{
	struct eval_emul_data *data = dev->data;

	if (ch >= NUM_CH || (unsigned int)term >= EVAL_EMUL_TERM_COUNT) {
		return -EINVAL;
	}

	k_mutex_lock(&data->lock, K_FOREVER);
	*load = data->loads[ch][term];
	k_mutex_unlock(&data->lock);

	return 0;
}

static struct eval_wire *wire_find(struct eval_emul_data *data, uint8_t a, uint8_t b)
{
	ARRAY_FOR_EACH_PTR(data->wires, w) {
		if (w->used && ((w->a == a && w->b == b) || (w->a == b && w->b == a))) {
			return w;
		}
	}

	return NULL;
}

int eval_emul_wire(const struct device *dev, uint8_t ch_a, enum eval_emul_term term_a,
		   uint8_t ch_b, enum eval_emul_term term_b, double ohm)
{
	struct eval_emul_data *data = dev->data;
	struct eval_wire *w;
	uint8_t a;
	uint8_t b;
	int ret = 0;

	if (ch_a >= NUM_CH || ch_b >= NUM_CH || (unsigned int)term_a >= EVAL_EMUL_TERM_COUNT ||
	    (unsigned int)term_b >= EVAL_EMUL_TERM_COUNT || ohm < 0) {
		return -EINVAL;
	}

	a = term_node(ch_a, term_a);
	b = term_node(ch_b, term_b);
	if (a == b) {
		return -EINVAL;
	}

	k_mutex_lock(&data->lock, K_FOREVER);

	w = wire_find(data, a, b);
	if (w == NULL) {
		ARRAY_FOR_EACH_PTR(data->wires, free_w) {
			if (!free_w->used) {
				w = free_w;
				break;
			}
		}
	}
	if (w == NULL) {
		ret = -ENOMEM;
	} else {
		*w = (struct eval_wire){true, a, b, ohm > 0 ? ohm : R_WIRE_OHM};
	}

	k_mutex_unlock(&data->lock);
	return ret;
}

int eval_emul_unwire(const struct device *dev, uint8_t ch_a, enum eval_emul_term term_a,
		     uint8_t ch_b, enum eval_emul_term term_b)
{
	struct eval_emul_data *data = dev->data;
	struct eval_wire *w;

	if (ch_a >= NUM_CH || ch_b >= NUM_CH || (unsigned int)term_a >= EVAL_EMUL_TERM_COUNT ||
	    (unsigned int)term_b >= EVAL_EMUL_TERM_COUNT) {
		return -EINVAL;
	}

	k_mutex_lock(&data->lock, K_FOREVER);
	w = wire_find(data, term_node(ch_a, term_a), term_node(ch_b, term_b));
	if (w != NULL) {
		w->used = false;
	}
	k_mutex_unlock(&data->lock);

	return w != NULL ? 0 : -ENOENT;
}

int eval_emul_gpio_inject(const struct device *dev, uint8_t pin, int level)
{
	struct eval_emul_data *data = dev->data;

	if (pin >= NUM_GPIO || level < -1 || level > 1) {
		return -EINVAL;
	}

	k_mutex_lock(&data->lock, K_FOREVER);
	data->gpio_injected[pin] = level;
	k_mutex_unlock(&data->lock);

	gpio_apply(dev);
	return 0;
}

int eval_emul_gpio_get(const struct device *dev, uint8_t pin, struct eval_emul_gpio_state *state)
{
	struct eval_emul_data *data = dev->data;
	bool conflict;

	if (pin >= NUM_GPIO) {
		return -EINVAL;
	}

	k_mutex_lock(&data->lock, K_FOREVER);
	state->driven = data->gpio_driven[pin];
	state->drive_level = data->gpio_level[pin];
	state->injected = data->gpio_injected[pin];
	state->header = pin == 5 ? data->a5_level : -1;
	state->level = gpio_line(data, pin, &conflict);
	k_mutex_unlock(&data->lock);

	return 0;
}

uint16_t eval_emul_leds_get(const struct device *dev)
{
	const struct eval_emul_cfg *cfg = dev->config;
	struct eval_emul_data *data = dev->data;
	uint16_t alert = ad74416h_emul_reg_get(cfg->chip, AD74416H_REG_ALERT_STATUS);
	uint16_t mask = ad74416h_emul_reg_get(cfg->chip, AD74416H_REG_ALERT_MASK);
	uint16_t live = ad74416h_emul_reg_get(cfg->chip, AD74416H_REG_LIVE_STATUS);
	uint16_t leds = 0;
	bool conflict;

	k_mutex_lock(&data->lock, K_FOREVER);

	for (uint8_t pin = 0; pin < NUM_GPIO; pin++) {
		if (data->powered && gpio_line(data, pin, &conflict)) {
			leds |= EVAL_EMUL_LED_DS(1 + pin);
		}
	}
	if (data->powered) {
		leds |= EVAL_EMUL_LED_DS(7);
	}
	/* DS8 and DS9 show ALERT and ADC_RDY unless their bypass link is fitted */
	if (data->powered && !closed(data, EVAL_EMUL_P34) &&
	    ((alert & ~mask) != 0 || (alert & AD74416H_ALERT_RESET_OCCURRED) != 0)) {
		leds |= EVAL_EMUL_LED_DS(8);
	}
	if (data->powered && !closed(data, EVAL_EMUL_P35) &&
	    (live & AD74416H_LIVE_ADC_DATA_RDY) != 0) {
		leds |= EVAL_EMUL_LED_DS(9);
	}

	k_mutex_unlock(&data->lock);
	return leds;
}

void eval_emul_supply_set(const struct device *dev, int32_t uv)
{
	struct eval_emul_data *data = dev->data;

	k_mutex_lock(&data->lock, K_FOREVER);
	data->supply_uv = MAX(uv, 0);
	k_mutex_unlock(&data->lock);

	jumpers_apply(dev);
	gpio_apply(dev);
}

int32_t eval_emul_supply_get(const struct device *dev)
{
	struct eval_emul_data *data = dev->data;

	return data->supply_uv;
}

void eval_emul_temp_set(const struct device *dev, int32_t mdegc)
{
	struct eval_emul_data *data = dev->data;

	k_mutex_lock(&data->lock, K_FOREVER);
	data->temp_mdegc = mdegc;
	k_mutex_unlock(&data->lock);
}

int eval_emul_node_get(const struct device *dev, uint8_t ch, enum eval_emul_node node,
		       double *volts)
{
	const struct eval_emul_cfg *cfg = dev->config;
	struct eval_emul_data *data = dev->data;
	int ret;

	if (ch >= NUM_CH || (unsigned int)node >= EVAL_EMUL_NODE_COUNT) {
		return -EINVAL;
	}

	k_mutex_lock(&data->lock, K_FOREVER);
	for (uint8_t c = 0; c < NUM_CH; c++) {
		ad74416h_emul_drive_get(cfg->chip, c, &data->drive[c]);
	}
	ret = solve(cfg, data);
	if (ret == 0) {
		*volts = data->v[NODE(ch, node)];
	}
	k_mutex_unlock(&data->lock);

	return ret;
}

int eval_emul_current_get(const struct device *dev, uint8_t ch, double *amps)
{
	double hf;
	double lf;
	int ret;

	ret = eval_emul_node_get(dev, ch, EVAL_EMUL_NODE_HF, &hf);
	if (ret == 0) {
		ret = eval_emul_node_get(dev, ch, EVAL_EMUL_NODE_LF, &lf);
	}
	if (ret == 0) {
		*amps = (hf - lf) / RSENSE_OHM;
	}

	return ret;
}

const struct eval_emul_stats *eval_emul_stats_get(const struct device *dev)
{
	struct eval_emul_data *data = dev->data;

	return &data->stats;
}

static void state_defaults(const struct device *dev)
{
	const struct eval_emul_cfg *cfg = dev->config;
	struct eval_emul_data *data = dev->data;

	k_mutex_lock(&data->lock, K_FOREVER);
	memset(data->loads, 0, sizeof(data->loads));
	memset(data->wires, 0, sizeof(data->wires));
	memcpy(data->jumpers, cfg->jumpers, sizeof(data->jumpers));
	memset(data->gpio_injected, -1, sizeof(data->gpio_injected));
	data->supply_uv = cfg->supply_uv;
	data->temp_mdegc = cfg->temp_mdegc;
	k_mutex_unlock(&data->lock);
}

void eval_emul_reset(const struct device *dev)
{
	struct eval_emul_data *data = dev->data;

	state_defaults(dev);
	jumpers_apply(dev);
	header_update(dev);

	k_mutex_lock(&data->lock, K_FOREVER);
	memset(&data->stats, 0, sizeof(data->stats));
	k_mutex_unlock(&data->lock);
}

static int header_cb_add(const struct device *dev, const struct gpio_dt_spec *spec)
{
	struct eval_emul_data *data = dev->data;
	int ret;

	if (spec->port == NULL) {
		return 0;
	}
	if (!gpio_is_ready_dt(spec)) {
		return -ENODEV;
	}

	/* One callback per port covers both pins */
	data->header_cb.pin_mask |= BIT(spec->pin);
	ret = gpio_add_callback(spec->port, &data->header_cb);

	return ret == -EALREADY ? 0 : ret;
}

/* Attach to the AD74416H emulator, before the AD74416H driver starts */
static int eval_emul_attach(const struct device *dev)
{
	const struct eval_emul_cfg *cfg = dev->config;
	struct eval_emul_data *data = dev->data;
	int ret;

	data->dev = dev;
	data->a5_level = -1;
	k_mutex_init(&data->lock);
	state_defaults(dev);

	/* The AD74416H emulator starts powered, connected and at its devicetree address */
	data->powered = data->supply_uv > 0;
	data->applied.addr = cfg->jumpers[EVAL_EMUL_P11];

	gpio_init_callback(&data->header_cb, header_changed, 0);
	ret = header_cb_add(dev, &cfg->reset_gpio);
	if (ret == 0 && cfg->gpio_f_gpio.port != cfg->reset_gpio.port) {
		ret = header_cb_add(dev, &cfg->gpio_f_gpio);
	} else if (ret == 0 && cfg->gpio_f_gpio.port != NULL) {
		data->header_cb.pin_mask |= BIT(cfg->gpio_f_gpio.pin);
	}
	if (ret < 0) {
		LOG_ERR("Header GPIO callback failed: %d", ret);
		return ret;
	}

	ad74416h_emul_afe_attach(cfg->chip, &afe_api, (void *)dev);
	ad74416h_emul_timing_set(cfg->chip, IS_ENABLED(CONFIG_EVAL_AD74416H_ARDZ_EMUL_TIMING));
	jumpers_apply(dev);
	gpio_apply(dev);

	return 0;
}

#define JUMPER_OPEN_DEFAULT(n, prop)   (DT_INST_PROP(n, prop) ? EVAL_EMUL_CLOSED : EVAL_EMUL_OPEN)
#define JUMPER_CLOSED_DEFAULT(n, prop) (DT_INST_PROP(n, prop) ? EVAL_EMUL_OPEN : EVAL_EMUL_CLOSED)

/* The device has nothing left to do: eval_emul_attach() set the board up */
static int eval_emul_init(const struct device *dev)
{
	ARG_UNUSED(dev);

	return 0;
}

#define EVAL_EMUL_DEFINE(n)                                                                        \
	static const struct eval_emul_cfg eval_emul_cfg_##n = {                                    \
		.chip = EMUL_DT_GET(DT_INST_PHANDLE(n, adi_ad74416h)),                             \
		.reset_gpio = GPIO_DT_SPEC_INST_GET_OR(n, reset_gpios, {0}),                       \
		.gpio_f_gpio = GPIO_DT_SPEC_INST_GET_OR(n, gpio_f_gpios, {0}),                     \
		.jumpers =                                                                         \
			{                                                                          \
				[EVAL_EMUL_P7] = DT_INST_PROP(n, adi_p7_io_5v),                    \
				[EVAL_EMUL_P8] = DT_INST_ENUM_IDX(n, adi_p8_sync),                 \
				[EVAL_EMUL_P11] =                                                  \
					DT_PROP(DT_INST_PHANDLE(n, adi_ad74416h), adi_dev_addr),   \
				[EVAL_EMUL_P34] = JUMPER_OPEN_DEFAULT(n, adi_p34_closed),          \
				[EVAL_EMUL_P35] = JUMPER_OPEN_DEFAULT(n, adi_p35_closed),          \
				[EVAL_EMUL_P36] = JUMPER_CLOSED_DEFAULT(n, adi_p36_open),          \
				[EVAL_EMUL_P37] = JUMPER_CLOSED_DEFAULT(n, adi_p37_open),          \
				[EVAL_EMUL_P38] = JUMPER_CLOSED_DEFAULT(n, adi_p38_open),          \
				[EVAL_EMUL_P39] = JUMPER_CLOSED_DEFAULT(n, adi_p39_open),          \
				[EVAL_EMUL_P40] = JUMPER_OPEN_DEFAULT(n, adi_p40_closed),          \
				[EVAL_EMUL_P41] = JUMPER_OPEN_DEFAULT(n, adi_p41_closed),          \
				[EVAL_EMUL_P42] = JUMPER_CLOSED_DEFAULT(n, adi_p42_open),          \
				[EVAL_EMUL_P43] = JUMPER_CLOSED_DEFAULT(n, adi_p43_open),          \
				[EVAL_EMUL_P44] = JUMPER_CLOSED_DEFAULT(n, adi_p44_open),          \
				[EVAL_EMUL_P45] = JUMPER_OPEN_DEFAULT(n, adi_p45_closed),          \
				[EVAL_EMUL_P46] = JUMPER_CLOSED_DEFAULT(n, adi_p46_open),          \
				[EVAL_EMUL_P47] = JUMPER_OPEN_DEFAULT(n, adi_p47_closed),          \
				[EVAL_EMUL_P48] = JUMPER_CLOSED_DEFAULT(n, adi_p48_open),          \
				[EVAL_EMUL_P49] = JUMPER_OPEN_DEFAULT(n, adi_p49_closed),          \
				[EVAL_EMUL_P50] = JUMPER_CLOSED_DEFAULT(n, adi_p50_open),          \
				[EVAL_EMUL_P51] = JUMPER_OPEN_DEFAULT(n, adi_p51_closed),          \
				[EVAL_EMUL_P52] = JUMPER_CLOSED_DEFAULT(n, adi_p52_open),          \
			},                                                                         \
		.supply_uv = DT_INST_PROP(n, adi_supply_microvolt),                                \
		.temp_mdegc = DT_INST_PROP(n, adi_ambient_millicelsius),                           \
	};                                                                                         \
	static struct eval_emul_data eval_emul_data_##n;                                           \
	DEVICE_DT_INST_DEFINE(n, eval_emul_init, NULL, &eval_emul_data_##n, &eval_emul_cfg_##n,    \
			      POST_KERNEL, CONFIG_EVAL_AD74416H_ARDZ_EMUL_DEVICE_INIT_PRIORITY,    \
			      NULL);                                                               \
	static int eval_emul_attach_##n(void)                                                      \
	{                                                                                          \
		return eval_emul_attach(DEVICE_DT_INST_GET(n));                                    \
	}                                                                                          \
	SYS_INIT(eval_emul_attach_##n, POST_KERNEL, CONFIG_EVAL_AD74416H_ARDZ_EMUL_INIT_PRIORITY);

DT_INST_FOREACH_STATUS_OKAY(EVAL_EMUL_DEFINE)
