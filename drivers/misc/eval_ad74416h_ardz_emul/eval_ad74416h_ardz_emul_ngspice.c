/*
 * Copyright (c) 2026 Terraflow Energy Europe
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Live ngspice co-simulation for the EVAL-AD74416H-ARDZ board emulator.
 *
 * A netlist describes what is connected to the terminals. ngspice simulates it
 * with the board around it, in step with the emulated time: each time the
 * AD74416H converts, changes a channel's drive or a GPIO_x output, ngspice is
 * advanced to now. The drive is piecewise constant between those times. The
 * channel's output stage is a behavioural source with the same functions as
 * the network solver in eval_ad74416h_ardz_emul.c: a regulated voltage with a
 * current limit, a fixed current, an input load or a Thevenin source, set
 * through external voltage sources. The host side is in
 * eval_ad74416h_ardz_emul_ngspice_native.c.
 */

#include <ctype.h>
#include <errno.h>
#include <string.h>

#include <zephyr/logging/log.h>

#include "eval_ad74416h_ardz_emul_priv.h"
#include "eval_ad74416h_ardz_emul_ngspice_native.h"

#include "cmdline.h"
#include "soc.h"

LOG_MODULE_DECLARE(eval_ad74416h_ardz_emul, CONFIG_EVAL_AD74416H_ARDZ_EMUL_LOG_LEVEL);

BUILD_ASSERT(NUM_CH == EVAL_NGS_CH && NUM_GPIO == EVAL_NGS_GPIO);

/* Output stage transconductance: 16 uV regulation error at 16 mA */
#define G_REG_S       1000.0
/* Time step after the drive changes */
#define T_RESTART_S   1e-6
/* Step to read just after the drive changed at the same time */
#define T_AFTER_S     1e-8
/*
 * GPIO_x output without an IBIS model: DVCC through the resistance of the
 * typical [Pullup] and [Pulldown] tables near their rail in the AD74416H IBIS
 * model (ad74416h.ibs rev 1.0): about 57 and 27 ohm for GPIO_A to GPIO_D
 * (iobuffer1), 440 and 490 ohm for GPIO_E and GPIO_F (iobuffer2).
 */
#define GPIO_R_AD_OHM 40.0
#define GPIO_R_EF_OHM 460.0

/* Command line: --eval_spice=<netlist> [--eval_spice_ibis=<file>] */
static char *boot_netlist;
static char *boot_ibis;

/* libngspice holds one circuit: the board that loaded it */
static const struct device *owner;

static int status_errno(int status)
{
	switch (status) {
	case EVAL_NGS_OK:
		return 0;
	case EVAL_NGS_NO_LIB:
		return -ENOTSUP;
	case EVAL_NGS_NO_FILE:
		return -ENOENT;
	case EVAL_NGS_BAD_IBIS:
		return -EINVAL;
	case EVAL_NGS_NO_MEM:
		return -ENOMEM;
	default:
		return -EIO;
	}
}

/* Control values for the board's drive, as stamp_channel() stamps them */
static void controls(const struct device *dev, double *ctl)
{
	const struct eval_emul_cfg *cfg = dev->config;
	struct eval_emul_data *data = dev->data;
	double avdd_hi = data->supply_uv / 1e6;

	memset(ctl, 0, EVAL_NGS_CTL_COUNT * sizeof(double));
	ctl[EVAL_NGS_CTL_VMAX] = avdd_hi - VOUT_HEADROOM_V;

	for (uint8_t ch = 0; ch < NUM_CH; ch++) {
		const struct ad74416h_emul_drive *drive = &data->drive[ch];
		double *c = &ctl[EVAL_NGS_CTL_CH(ch, 0)];
		uint8_t func = data->powered ? drive->func : AD74416H_CH_FUNC_HIGH_IMP;

		switch (func) {
		case AD74416H_CH_FUNC_VOUT: {
			uint16_t out =
				ad74416h_emul_reg_get(cfg->chip, AD74416H_REG_OUTPUT_CONFIG(ch));

			c[EVAL_NGS_SET] = drive->vout_uv / 1e6;
			c[EVAL_NGS_ILIM] = drive->i_limit_8ma ? 8e-3 : 16e-3;
			c[EVAL_NGS_SEL4W] = (out & AD74416H_OUT_VOUT_4W_EN) != 0 ? 1.0 : 0.0;
			c[EVAL_NGS_CLAMP] = 1.0;
			break;
		}
		case AD74416H_CH_FUNC_IOUT:
		case AD74416H_CH_FUNC_IOUT_HART:
			c[EVAL_NGS_ISET] = drive->iout_ua / 1e6;
			c[EVAL_NGS_CLAMP] = 1.0;
			break;
		case AD74416H_CH_FUNC_VIN:
			c[EVAL_NGS_GLF] = 1.0 / R_VIN_OHM;
			break;
		case AD74416H_CH_FUNC_DIN_LOGIC:
		case AD74416H_CH_FUNC_DIN_LOOP:
			c[EVAL_NGS_GLF] = 1.0 / R_DIN_OHM;
			break;
		case AD74416H_CH_FUNC_IIN_EXT_PWR:
		case AD74416H_CH_FUNC_IIN_EXT_PWR_HART:
			c[EVAL_NGS_GHF] = 1.0 / R_IIN_EXT_OHM;
			break;
		case AD74416H_CH_FUNC_IIN_LOOP_PWR:
		case AD74416H_CH_FUNC_IIN_LOOP_PWR_HART:
			c[EVAL_NGS_GHF] = 1.0 / R_IIN_LOOP_OHM;
			c[EVAL_NGS_VHF] = avdd_hi;
			break;
		case AD74416H_CH_FUNC_RES_MEAS: {
			uint16_t rtd =
				ad74416h_emul_reg_get(cfg->chip, AD74416H_REG_RTD_CONFIG(ch));

			c[EVAL_NGS_ISET] = (rtd & AD74416H_RTD_CURRENT) != 0 ? 1e-3 : 500e-6;
			break;
		}
		default:
			break;
		}
	}

	for (uint8_t pin = 0; pin < NUM_GPIO; pin++) {
		if (data->powered && data->gpio_driven[pin]) {
			ctl[EVAL_NGS_CTL_GPIO(pin)] = data->gpio_level[pin] ? 1.0 : -1.0;
		}
	}
}

/* Seconds since the netlist was loaded */
static double spice_now(const struct eval_emul_data *data)
{
	return (eval_emul_now_ns() - data->spice.t0_ns) / 1e9;
}

static int advance(const struct device *dev, double t)
{
	struct eval_emul_data *data = dev->data;
	int ret = eval_ngs_advance(t);

	if (ret < 0) {
		data->spice.failed = true;
		LOG_ERR("ngspice stopped: %s", eval_ngs_error());
	}

	return status_errno(ret);
}

int eval_spice_update(const struct device *dev)
{
	struct eval_emul_data *data = dev->data;
	double ctl[EVAL_NGS_CTL_COUNT];
	int ret;

	if (!data->spice.loaded) {
		return 0;
	}
	if (data->spice.failed) {
		return -EIO;
	}

	ret = advance(dev, spice_now(data));
	if (ret == 0) {
		controls(dev, ctl);
		(void)eval_ngs_controls(ctl);
	}

	return ret;
}

/*
 * Advance to now and, when the drive changed now, just past it so the change
 * shows. After several changes at the same time, the analysis is already past
 * now: step on from there.
 */
static int settle(const struct device *dev)
{
	struct eval_emul_data *data = dev->data;
	int ret = eval_spice_update(dev);

	if (ret == 0 && eval_ngs_pending()) {
		ret = advance(dev, MAX(spice_now(data), eval_ngs_time()) + T_AFTER_S);
	}

	return ret;
}

int eval_spice_node(const struct device *dev, uint8_t ch, enum eval_emul_node node, double *v)
{
	struct eval_emul_data *data = dev->data;
	int ret = settle(dev);

	if (ret == 0) {
		*v = eval_ngs_vec_value(data->spice.vec[ch][node]);
	}

	return ret;
}

void eval_spice_stop(const struct device *dev)
{
	struct eval_emul_data *data = dev->data;

	if (!data->spice.loaded) {
		return;
	}

	eval_ngs_unload();
	data->spice.loaded = false;
	data->spice.failed = false;
	owner = NULL;
}

/* Loads, wires and terminal waveforms are what the netlist replaces */
static bool terminals_used(const struct eval_emul_data *data)
{
	for (uint8_t ch = 0; ch < NUM_CH; ch++) {
		for (int t = 0; t < EVAL_EMUL_TERM_COUNT; t++) {
			if (data->loads[ch][t].type != EVAL_EMUL_LOAD_OPEN) {
				return true;
			}
		}
	}
	ARRAY_FOR_EACH_PTR(data->wires, w) {
		if (w->used) {
			return true;
		}
	}
	ARRAY_FOR_EACH_PTR(data->waves, w) {
		if (w->used && w->target.kind != EVAL_EMUL_WAVE_GPIO) {
			return true;
		}
	}

	return false;
}

static int load_locked(const struct device *dev, const char *netlist, const char *ibis)
{
	static const char *const node_names[EVAL_EMUL_NODE_COUNT] = {
		[EVAL_EMUL_NODE_HF] = "hf",
		[EVAL_EMUL_NODE_LF] = "iop",
		[EVAL_EMUL_NODE_ISP] = "isp",
		[EVAL_EMUL_NODE_ISN] = "isn",
	};
	const struct eval_emul_cfg *cfg = dev->config;
	struct eval_emul_data *data = dev->data;
	struct eval_ngs_board board = {
		.rsense = RSENSE_OHM,
		.r_leak = R_LEAK_OHM,
		.r_sense_in = R_SENSE_IN_OHM,
		.r_wire = R_WIRE_OHM,
		.g_reg = G_REG_S,
		.vmin = AVSS_V + VOUT_HEADROOM_V,
		.gpio_vhigh = DVCC_UV / 1e6,
		.gpio_r = {GPIO_R_AD_OHM, GPIO_R_AD_OHM, GPIO_R_AD_OHM, GPIO_R_AD_OHM,
			   GPIO_R_EF_OHM, GPIO_R_EF_OHM},
		.tmax = CONFIG_EVAL_AD74416H_ARDZ_EMUL_NGSPICE_TMAX_US / 1e6,
		.trestart = T_RESTART_S,
	};
	double ctl[EVAL_NGS_CTL_COUNT];
	int ret;

	if (owner != NULL && owner != dev) {
		return -EBUSY;
	}
	eval_spice_stop(dev);
	if (terminals_used(data)) {
		LOG_ERR("Remove loads, wires and terminal waveforms first");
		return -EBUSY;
	}

	for (uint8_t ch = 0; ch < NUM_CH; ch++) {
		ad74416h_emul_drive_get(cfg->chip, ch, &data->drive[ch]);
		board.isp_link[ch] = data->jumpers[eval_emul_isp_links[ch]] == EVAL_EMUL_CLOSED;
	}
	controls(dev, ctl);

	ret = status_errno(eval_ngs_load(&board, netlist, ibis, ctl));
	if (ret < 0) {
		LOG_ERR("ngspice: %s", eval_ngs_error());
		return ret;
	}

	for (uint8_t ch = 0; ch < NUM_CH; ch++) {
		for (int n = 0; n < EVAL_EMUL_NODE_COUNT; n++) {
			char name[8];

			snprintk(name, sizeof(name), "%s_%c", node_names[n], 'a' + ch);
			data->spice.vec[ch][n] = eval_ngs_vec_index(name);
			if (data->spice.vec[ch][n] < 0) {
				LOG_ERR("ngspice has no vector %s", name);
				eval_ngs_unload();
				return -EIO;
			}
		}
	}

	data->spice.t0_ns = eval_emul_now_ns();
	data->spice.loaded = true;
	data->spice.failed = false;
	owner = dev;

	return 0;
}

int eval_emul_spice_load(const struct device *dev, const char *netlist, const char *ibis)
{
	struct eval_emul_data *data = dev->data;
	int ret;

	if (netlist == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&data->lock, K_FOREVER);
	ret = load_locked(dev, netlist, ibis);
	k_mutex_unlock(&data->lock);

	return ret;
}

void eval_emul_spice_unload(const struct device *dev)
{
	struct eval_emul_data *data = dev->data;

	k_mutex_lock(&data->lock, K_FOREVER);
	eval_spice_stop(dev);
	k_mutex_unlock(&data->lock);
}

/* ngspice's name for a vector: "v(iop_a)" is "iop_a", "i(v1)" is "v1#branch" */
static int vec_name(const char *name, char *buf, size_t len)
{
	size_t n = strlen(name);
	bool current = false;

	if (n > 3 && name[1] == '(' && name[n - 1] == ')' &&
	    (tolower((unsigned char)name[0]) == 'v' || tolower((unsigned char)name[0]) == 'i')) {
		current = tolower((unsigned char)name[0]) == 'i';
		name += 2;
		n -= 3;
	}
	if (n + (current ? 7 : 0) >= len) {
		return -EINVAL;
	}

	memcpy(buf, name, n);
	strcpy(&buf[n], current ? "#branch" : "");

	return 0;
}

int eval_emul_spice_vec(const struct device *dev, const char *name, double *value)
{
	struct eval_emul_data *data = dev->data;
	char vec[64];
	int idx;
	int ret;

	ret = vec_name(name, vec, sizeof(vec));
	if (ret < 0) {
		return ret;
	}

	k_mutex_lock(&data->lock, K_FOREVER);
	if (!data->spice.loaded) {
		ret = -ENODEV;
	} else {
		idx = eval_ngs_vec_index(vec);
		ret = idx < 0 ? -ENOENT : settle(dev);
		if (ret == 0) {
			*value = eval_ngs_vec_value(idx);
		}
	}
	k_mutex_unlock(&data->lock);

	return ret;
}

void eval_emul_spice_status(const struct device *dev, struct eval_emul_spice_status *status)
{
	struct eval_emul_data *data = dev->data;

	k_mutex_lock(&data->lock, K_FOREVER);
	if (data->spice.loaded && !data->spice.failed) {
		(void)settle(dev);
	}
	*status = (struct eval_emul_spice_status){
		.loaded = data->spice.loaded,
		.failed = data->spice.failed,
		.time_s = data->spice.loaded ? eval_ngs_time() : 0.0,
		.points = data->spice.loaded ? eval_ngs_points() : 0,
		.error = eval_ngs_error(),
	};
	k_mutex_unlock(&data->lock);
}

void eval_spice_init(const struct device *dev)
{
	int ret;

	if (boot_netlist == NULL) {
		return;
	}

	ret = eval_emul_spice_load(dev, boot_netlist, boot_ibis);
	if (ret < 0) {
		LOG_ERR("--eval_spice=%s: %d", boot_netlist, ret);
	}
}

static void spice_native_options(void)
{
	static struct args_struct_t options[] = {
		{.option = "eval_spice",
		 .name = "netlist",
		 .type = 's',
		 .dest = (void *)&boot_netlist,
		 .descript = "EVAL-AD74416H-ARDZ emulator: simulate this netlist on the terminals "
			     "with ngspice from boot"},
		{.option = "eval_spice_ibis",
		 .name = "file",
		 .type = 's',
		 .dest = (void *)&boot_ibis,
		 .descript = "IBIS model for the --eval_spice GPIO_x drivers"},
		ARG_TABLE_ENDMARKER,
	};

	native_add_command_line_opts(options);
}

NATIVE_TASK(spice_native_options, PRE_BOOT_1, 1);
