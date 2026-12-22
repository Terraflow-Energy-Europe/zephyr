/*
 * Copyright (c) 2026 Terraflow Energy Europe
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Live ngspice co-simulation of the EVAL-AD74416H-ARDZ board emulator: the
 * application drives and measures circuits with capacitors through the
 * AD74416H driver, and the results follow the analytic solutions.
 */

#include <errno.h>
#include <math.h>

#include <zephyr/device.h>
#include <zephyr/drivers/emul.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/ztest.h>

#include <zephyr/drivers/mfd/ad74416h.h>
#include "eval_ad74416h_ardz_emul.h"

#define AD_NODE    DT_NODELABEL(ad74416h)
#define BOARD_NODE DT_NODELABEL(eval_ad74416h_ardz_emul)

#define CH_A 0
#define CH_B 1

#define NETLIST(name) NETLIST_DIR "/" name

/*
 * rc.cir: 10 kohm from I/OP_B to I/OP_A and 100 uF from I/OP_A to ground.
 * Channel B regulates I/OP_B. I/OP_A also has channel A's 1 Mohm voltage
 * input, the 10 Mohm VSENSEP input through the closed P46 link, and 100 Mohm
 * leakage on I/OP_A, VSENSEP_A and SENSEHF_A (the board emulator's
 * constants).
 */
#define RC_G_SERIES (1.0 / 10e3)
#define RC_G_SHUNT  (1.0 / 1e6 + 1.0 / 10e6 + 3.0 / 100e6)
#define RC_C        100e-6
#define RC_TAU      (RC_C / (RC_G_SERIES + RC_G_SHUNT))
#define RC_GAIN     (RC_G_SERIES / (RC_G_SERIES + RC_G_SHUNT))
/* I/OP_B: the VSENSEP input through P48, and leakage on I/OP_B and VSENSEP_B */
#define B_G_SHUNT   (1.0 / 10e6 + 2.0 / 100e6)

static const struct device *const dev = DEVICE_DT_GET(AD_NODE);
static const struct device *const gpio = DEVICE_DT_GET(DT_NODELABEL(ad74416h_gpio));
static const struct device *const board = DEVICE_DT_GET(BOARD_NODE);

static bool have_ngspice;

/* Emulated time in seconds */
static double now_s(void)
{
	return k_ticks_to_ns_floor64(k_uptime_ticks()) / 1e9;
}

static void vout_set(uint8_t ch, int32_t uv)
{
	uint16_t code;

	zassert_ok(ad74416h_dac_uv_to_code(false, uv, &code));
	zassert_ok(ad74416h_dac_set(dev, ch, code));
}

/* Voltage on channel A in volts */
static double vin(void)
{
	uint32_t results[8];
	uint8_t range;

	zassert_ok(ad74416h_adc_convert(dev, BIT(CH_A), 0, results, K_MSEC(200)));
	zassert_ok(ad74416h_adc_range_get(dev, CH_A, &range));

	return ad74416h_adc_code_to_nv(range, results[CH_A]) / 1e9;
}

/* Current out of channel B through RSENSE in amps, as the ADC sees it */
static double vout_current(void)
{
	uint32_t results[8];
	uint8_t range;

	zassert_ok(ad74416h_adc_convert(dev, BIT(CH_B), 0, results, K_MSEC(200)));
	zassert_ok(ad74416h_adc_range_get(dev, CH_B, &range));

	return ad74416h_adc_code_to_na(range, results[CH_B], AD74416H_RSENSE_MOHM) / 1e9;
}

static double vec(const char *name)
{
	double v = NAN;

	zassert_ok(eval_emul_spice_vec(board, name, &v), "%s", name);
	return v;
}

/* I/OP_A t seconds after channel B stepped from 0 V to vb */
static double rc_charge(double vb, double t)
{
	return vb * RC_GAIN * (1.0 - exp(-t / RC_TAU));
}

static void *suite_setup(void)
{
	int ret = eval_emul_spice_load(board, NETLIST("rc.cir"), NULL);

	have_ngspice = ret != -ENOTSUP;
	if (!have_ngspice) {
		TC_PRINT("libngspice is not installed: skipping\n");
	} else {
		zassert_ok(ret);
	}
	eval_emul_spice_unload(board);

	return NULL;
}

static void before_each(void *fixture)
{
	ARG_UNUSED(fixture);

	eval_emul_reset(board);
	(void)ad74416h_adc_stop(dev, false);
	zassert_ok(ad74416h_reset(dev));

	if (!have_ngspice) {
		ztest_test_skip();
	}
}

static void after_each(void *fixture)
{
	ARG_UNUSED(fixture);

	eval_emul_reset(board);
	zassert_ok(ad74416h_reset(dev));
}

ZTEST_SUITE(eval_ad74416h_ardz_emul_ngspice_live, NULL, suite_setup, before_each, after_each, NULL);

ZTEST(eval_ad74416h_ardz_emul_ngspice_live, test_load_errors)
{
	struct eval_emul_spice_status status;
	double v;

	zassert_equal(eval_emul_spice_load(board, NETLIST("missing.cir"), NULL), -ENOENT);
	zassert_equal(eval_emul_spice_vec(board, "iop_a", &v), -ENODEV);
	zassert_equal(eval_emul_spice_load(board, NETLIST("syntax.cir"), NULL), -EIO);
	zassert_equal(eval_emul_spice_load(board, NETLIST("conflict.cir"), NULL), -EIO);
	zassert_equal(eval_emul_spice_load(board, NETLIST("rc.cir"), NETLIST("rc.cir")), -EINVAL);
	eval_emul_spice_status(board, &status);
	zassert_false(status.loaded);

	zassert_ok(eval_emul_spice_load(board, NETLIST("rc.cir"), NULL));
	zassert_equal(eval_emul_spice_vec(board, "nonexistent", &v), -ENOENT);
	eval_emul_spice_status(board, &status);
	zassert_true(status.loaded);
	zassert_false(status.failed);

	eval_emul_spice_unload(board);
	eval_emul_spice_status(board, &status);
	zassert_false(status.loaded);
}

/* Channel B steps to 5 V and channel A follows the RC charge */
ZTEST(eval_ad74416h_ardz_emul_ngspice_live, test_rc_step)
{
	double t0;

	zassert_ok(eval_emul_spice_load(board, NETLIST("rc.cir"), NULL));
	zassert_within(vec("iop_a"), 0.0, 1e-6);

	t0 = now_s();
	vout_set(CH_B, 5000000);

	/* ngspice's nodes, at known times */
	for (int i = 1; i <= 30; i++) {
		double t;
		double v;

		k_sleep(K_MSEC(100));
		v = vec("v(iop_a)");
		t = now_s() - t0;
		zassert_within(v, rc_charge(5.0, t), 1e-3, "t %.3f s: %.6f V, expected %.6f V", t,
			       v, rc_charge(5.0, t));
	}

	/*
	 * The application's conversions sample somewhere in their call: the
	 * result lies between the curve at the start and at the end
	 */
	for (int i = 0; i < 20; i++) {
		double ta = now_s() - t0;
		double v = vin();
		double tb = now_s() - t0;

		zassert_true(v > rc_charge(5.0, ta) - 1e-3 && v < rc_charge(5.0, tb) + 1e-3,
			     "%.6f V not between %.6f V and %.6f V", v, rc_charge(5.0, ta),
			     rc_charge(5.0, tb));
		k_sleep(K_MSEC(50));
	}
}

/* The current through channel B's RSENSE is the current into the RC */
ZTEST(eval_ad74416h_ardz_emul_ngspice_live, test_rc_current)
{
	double amps;
	double v_a;
	double i_adc;

	zassert_ok(eval_emul_spice_load(board, NETLIST("rc.cir"), NULL));
	vout_set(CH_B, 5000000);
	k_sleep(K_MSEC(500));

	v_a = vec("iop_a");
	zassert_ok(eval_emul_current_get(board, CH_B, &amps));
	zassert_within(amps, (5.0 - v_a) * RC_G_SERIES + 5.0 * B_G_SHUNT, 1e-8, "%.9f A", amps);

	/* The ADC current, within its 1 ms conversion of the curve */
	i_adc = vout_current();
	zassert_within(i_adc, (5.0 - vec("iop_a")) * RC_G_SERIES + 5.0 * B_G_SHUNT, 10e-6, "%.9f A",
		       i_adc);
}

/*
 * A control loop no file replay can drive: channel B charges the capacitor
 * to 2.5 V, then discharges it to 2 V, deciding on channel A's conversions.
 */
ZTEST(eval_ad74416h_ardz_emul_ngspice_live, test_closed_loop)
{
	double t0;
	double t_up;
	double t_down;
	double v_up;
	double expect;
	double v;

	zassert_ok(eval_emul_spice_load(board, NETLIST("rc.cir"), NULL));

	t0 = now_s();
	vout_set(CH_B, 5000000);
	do {
		v = vin();
		zassert_true(now_s() - t0 < 5.0, "never reached 2.5 V");
	} while (v < 2.5);
	t_up = now_s() - t0;
	vout_set(CH_B, 0);

	/* Charging from 0 V crosses 2.5 V at tau ln(vf / (vf - 2.5 V)) */
	expect = RC_TAU * log(5.0 * RC_GAIN / (5.0 * RC_GAIN - 2.5));
	zassert_within(t_up, expect, 2e-3, "up at %.4f s, expected %.4f s", t_up, expect);

	/* Discharging from where it was when B switched, to 2 V */
	v_up = rc_charge(5.0, t_up);
	do {
		v = vin();
		zassert_true(now_s() - t0 < 10.0, "never fell to 2 V");
	} while (v > 2.0);
	t_down = now_s() - t0 - t_up;
	expect = RC_TAU * log(v_up / 2.0);
	zassert_within(t_down, expect, 2e-3, "down after %.4f s, expected %.4f s", t_down, expect);
}

/* The output stage holds its current limit into a short */
ZTEST(eval_ad74416h_ardz_emul_ngspice_live, test_current_limit)
{
	struct ad74416h_channel_config cfg;
	double amps;

	zassert_ok(eval_emul_spice_load(board, NETLIST("short.cir"), NULL));
	vout_set(CH_B, 10000000);
	zassert_ok(eval_emul_current_get(board, CH_B, &amps));
	zassert_within(amps, 16e-3, 1e-6, "%.9f A", amps);

	zassert_ok(ad74416h_channel_config_get(dev, CH_B, &cfg));
	cfg.i_limit_8ma = true;
	zassert_ok(ad74416h_channel_configure(dev, CH_B, &cfg));
	vout_set(CH_B, 10000000);
	zassert_ok(eval_emul_current_get(board, CH_B, &amps));
	zassert_within(amps, 8e-3, 1e-6, "%.9f A", amps);
}

/* SENSEHF stays 1 V below a 10 V supply */
ZTEST(eval_ad74416h_ardz_emul_ngspice_live, test_compliance)
{
	double volts;

	eval_emul_supply_set(board, 10000000);
	zassert_ok(ad74416h_reset(dev));
	zassert_ok(eval_emul_spice_load(board, NETLIST("r10k.cir"), NULL));
	vout_set(CH_B, 12000000);

	zassert_ok(eval_emul_node_get(board, CH_B, EVAL_EMUL_NODE_HF, &volts));
	zassert_within(volts, 9.0, 2e-3, "%.6f V", volts);
	zassert_ok(eval_emul_node_get(board, CH_B, EVAL_EMUL_NODE_LF, &volts));
	zassert_within(volts, 9.0 * 10e3 / (10e3 + 12.0), 2e-3, "%.6f V", volts);
}

/* The netlist describes the terminals: they cannot change under it */
ZTEST(eval_ad74416h_ardz_emul_ngspice_live, test_busy)
{
	struct eval_emul_load r = {EVAL_EMUL_LOAD_RES, 1000.0, 0};
	struct eval_emul_wave_target src = {EVAL_EMUL_WAVE_VSRC, CH_A, EVAL_EMUL_TERM_OP};

	zassert_ok(eval_emul_spice_load(board, NETLIST("rc.cir"), NULL));
	zassert_equal(eval_emul_load_set(board, CH_A, EVAL_EMUL_TERM_OP, &r), -EBUSY);
	zassert_equal(eval_emul_wire(board, CH_B, EVAL_EMUL_TERM_OP, CH_A, EVAL_EMUL_TERM_OP, 0),
		      -EBUSY);
	zassert_equal(eval_emul_unwire(board, CH_B, EVAL_EMUL_TERM_OP, CH_A, EVAL_EMUL_TERM_OP),
		      -EBUSY);
	zassert_equal(eval_emul_jumper_set(board, EVAL_EMUL_P46, EVAL_EMUL_OPEN), -EBUSY);
	zassert_equal(eval_emul_wave_load(board, &src, NETLIST("rc.cir"), 1), -EBUSY);
	/* Jumpers away from the terminals still change */
	zassert_ok(eval_emul_jumper_set(board, EVAL_EMUL_P34, EVAL_EMUL_CLOSED));

	/* Unloaded, the network solver takes over */
	eval_emul_spice_unload(board);
	zassert_ok(eval_emul_load_set(board, CH_A, EVAL_EMUL_TERM_OP, &r));

	/* A netlist does not load over loads it would hide */
	zassert_equal(eval_emul_spice_load(board, NETLIST("rc.cir"), NULL), -EBUSY);
}

static void gpio_check(const char *ibis, double r_a, double r_e)
{
	/* 1 kohm load with the 100 Mohm leakage */
	double load = 1.0 / (1.0 / 1e3 + 1.0 / 100e6);

	zassert_ok(eval_emul_spice_load(board, NETLIST("gpio.cir"), ibis));
	zassert_within(vec("gpio_a"), 0.0, 1e-6);

	zassert_ok(gpio_pin_configure(gpio, 0, GPIO_OUTPUT_ACTIVE));
	zassert_ok(gpio_pin_configure(gpio, 4, GPIO_OUTPUT_ACTIVE));
	zassert_within(vec("gpio_a"), 3.3 * load / (load + r_a), 1e-3, "%.6f V", vec("gpio_a"));
	zassert_within(vec("gpio_e"), 3.3 * load / (load + r_e), 1e-3, "%.6f V", vec("gpio_e"));

	zassert_ok(gpio_pin_set(gpio, 0, 0));
	zassert_within(vec("gpio_a"), 0.0, 1e-3, "%.6f V", vec("gpio_a"));

	/* Not driven */
	zassert_ok(gpio_pin_configure(gpio, 4, GPIO_INPUT));
	zassert_within(vec("gpio_e"), 0.0, 1e-3, "%.6f V", vec("gpio_e"));
}

/* Without an IBIS model, GPIO_x drives DVCC through a fixed resistance */
ZTEST(eval_ad74416h_ardz_emul_ngspice_live, test_gpio_default)
{
	gpio_check(NULL, 40.0, 460.0);
}

/* The synthetic IBIS model: 50 ohm by the selector's default, 500 ohm by name */
ZTEST(eval_ad74416h_ardz_emul_ngspice_live, test_gpio_ibis)
{
	gpio_check(NETLIST("linear.ibs"), 50.0, 500.0);
}

/* ADI's model, when the build names it: a plausible high level into 1 kohm */
ZTEST(eval_ad74416h_ardz_emul_ngspice_live, test_gpio_vendor_ibis)
{
#ifdef IBIS_VENDOR
	double v;

	zassert_ok(eval_emul_spice_load(board, NETLIST("gpio.cir"), IBIS_VENDOR));
	zassert_ok(gpio_pin_configure(gpio, 0, GPIO_OUTPUT_ACTIVE));
	v = vec("gpio_a");
	zassert_true(v > 2.9 && v < 3.3, "%.6f V", v);
	zassert_ok(gpio_pin_set(gpio, 0, 0));
	v = vec("gpio_a");
	zassert_true(v >= 0.0 && v < 0.1, "%.6f V", v);
#else
	ztest_test_skip();
#endif
}
