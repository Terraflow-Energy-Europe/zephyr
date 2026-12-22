/*
 * Copyright (c) 2026 Terraflow Energy Europe
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * EVAL-AD74416H-ARDZ board emulator, tested through the AD74416H driver as an
 * application on the board would use it.
 */

#include <math.h>

#include <zephyr/device.h>
#include <zephyr/drivers/eeprom.h>
#include <zephyr/drivers/emul.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/ztest.h>

#include <zephyr/drivers/mfd/ad74416h.h>
#include "mfd_ad74416h_emul.h"
#include "eval_ad74416h_ardz_emul.h"

#define AD_NODE    DT_NODELABEL(ad74416h)
#define BOARD_NODE DT_NODELABEL(eval_ad74416h_ardz_emul)

#define CH_A 0
#define CH_B 1

static const struct device *const dev = DEVICE_DT_GET(AD_NODE);
static const struct device *const gpio = DEVICE_DT_GET(DT_NODELABEL(ad74416h_gpio));
static const struct device *const board = DEVICE_DT_GET(BOARD_NODE);
static const struct device *const eeprom = DEVICE_DT_GET(DT_NODELABEL(eeprom_eval_ad74416h_ardz));
static const struct emul *const chip = EMUL_DT_GET(AD_NODE);
static const struct gpio_dt_spec reset_pin = GPIO_DT_SPEC_GET(BOARD_NODE, reset_gpios);
static const struct gpio_dt_spec gpio_f_pin = GPIO_DT_SPEC_GET(BOARD_NODE, gpio_f_gpios);

static void vout_set(uint8_t ch, int32_t uv)
{
	uint16_t code;

	zassert_ok(ad74416h_dac_uv_to_code(false, uv, &code));
	zassert_ok(ad74416h_dac_set(dev, ch, code));
}

/* Voltage on channel A in microvolts */
static int64_t vin_uv(void)
{
	uint32_t results[8];
	uint8_t range;

	zassert_ok(ad74416h_adc_convert(dev, BIT(CH_A), 0, results, K_MSEC(200)));
	zassert_ok(ad74416h_adc_range_get(dev, CH_A, &range));

	return ad74416h_adc_code_to_nv(range, results[CH_A]) / 1000;
}

/* Current out of channel B through RSENSE in microamps, as the ADC sees it */
static int64_t vout_current_ua(void)
{
	uint32_t results[8];
	uint8_t range;

	zassert_ok(ad74416h_adc_convert(dev, BIT(CH_B), 0, results, K_MSEC(200)));
	zassert_ok(ad74416h_adc_range_get(dev, CH_B, &range));

	return ad74416h_adc_code_to_na(range, results[CH_B], AD74416H_RSENSE_MOHM) / 1000;
}

static bool bus_works(void)
{
	uint16_t val;

	return ad74416h_reg_read(dev, AD74416H_REG_SCRATCH(0), &val) == 0;
}

static void before_each(void *fixture)
{
	ARG_UNUSED(fixture);

	eval_emul_reset(board);
	(void)ad74416h_adc_stop(dev, false);
	zassert_ok(ad74416h_reset(dev));
	ad74416h_emul_stats_clear(chip);
}

static void after_each(void *fixture)
{
	ARG_UNUSED(fixture);

	(void)gpio_pin_configure_dt(&reset_pin, GPIO_DISCONNECTED);
	(void)gpio_pin_configure_dt(&gpio_f_pin, GPIO_DISCONNECTED);
	eval_emul_reset(board);
	/* Put the AD74416H back in its devicetree configuration */
	zassert_ok(ad74416h_reset(dev));
}

ZTEST_SUITE(eval_ad74416h_ardz_emul, NULL, NULL, before_each, after_each, NULL);

ZTEST(eval_ad74416h_ardz_emul, test_ready)
{
	zassert_true(device_is_ready(dev));
	zassert_true(device_is_ready(gpio));
	zassert_true(device_is_ready(board));
	zassert_true(device_is_ready(eeprom));
}

ZTEST(eval_ad74416h_ardz_emul, test_diagnostics)
{
	uint32_t results[8];

	zassert_ok(ad74416h_adc_convert(dev, 0, 0xF, results, K_MSEC(500)));
	zassert_within(ad74416h_diag_code_to_value(AD74416H_DIAG_TEMP, results[4], 0), 25000, 150);
	zassert_within(ad74416h_diag_code_to_value(AD74416H_DIAG_AVDD_HI, results[5], 0), 24000000,
		       1000);
	zassert_within(ad74416h_diag_code_to_value(AD74416H_DIAG_AVCC, results[6], 0), 5000000,
		       1000);
	zassert_within(ad74416h_diag_code_to_value(AD74416H_DIAG_DVCC, results[7], 0), 3300000,
		       1000);

	eval_emul_temp_set(board, 60000);
	zassert_ok(ad74416h_adc_convert(dev, 0, BIT(0), results, K_MSEC(500)));
	zassert_within(ad74416h_diag_code_to_value(AD74416H_DIAG_TEMP, results[4], 0), 60000, 150);
}

ZTEST(eval_ad74416h_ardz_emul, test_open_input)
{
	zassert_within(vin_uv(), 0, 1000);
}

ZTEST(eval_ad74416h_ardz_emul, test_loopback)
{
	static const int32_t levels_uv[] = {1000000, 5000000, 10000000};

	/* I/OP_B to I/OP_A, as the loopback fixture wires them */
	zassert_ok(eval_emul_wire(board, CH_B, EVAL_EMUL_TERM_OP, CH_A, EVAL_EMUL_TERM_OP, 0));

	ARRAY_FOR_EACH(levels_uv, i) {
		int64_t uv;

		vout_set(CH_B, levels_uv[i]);
		uv = vin_uv();
		zassert_within(uv, levels_uv[i], 20000, "set %d uV, read %lld uV", levels_uv[i],
			       uv);
	}

	zassert_ok(eval_emul_unwire(board, CH_B, EVAL_EMUL_TERM_OP, CH_A, EVAL_EMUL_TERM_OP));
	zassert_within(vin_uv(), 0, 1000);
}

ZTEST(eval_ad74416h_ardz_emul, test_voltage_source)
{
	struct eval_emul_load src = {EVAL_EMUL_LOAD_VSRC, 3.3, 0};

	zassert_ok(eval_emul_load_set(board, CH_A, EVAL_EMUL_TERM_OP, &src));
	zassert_within(vin_uv(), 3300000, 1000);
}

ZTEST(eval_ad74416h_ardz_emul, test_resistive_load)
{
	struct eval_emul_load r = {EVAL_EMUL_LOAD_RES, 1000.0, 0};
	double amps;

	/* 5 V into 1 kohm is 5 mA through RSENSE */
	zassert_ok(eval_emul_load_set(board, CH_B, EVAL_EMUL_TERM_OP, &r));
	vout_set(CH_B, 5000000);

	zassert_ok(eval_emul_current_get(board, CH_B, &amps));
	zassert_within((int)(amps * 1e6), 5000, 10);
	zassert_within(vout_current_ua(), 5000, 10);
}

ZTEST(eval_ad74416h_ardz_emul, test_current_limit)
{
	struct eval_emul_load shorted = {EVAL_EMUL_LOAD_SHORT};
	struct ad74416h_channel_config cfg;
	double amps;

	zassert_ok(eval_emul_load_set(board, CH_B, EVAL_EMUL_TERM_OP, &shorted));
	vout_set(CH_B, 10000000);

	zassert_ok(eval_emul_current_get(board, CH_B, &amps));
	zassert_within((int)(amps * 1e6), 16000, 10);
	zassert_true(eval_emul_stats_get(board)->limit_hits > 0);

	/* The 8 mA limit */
	zassert_ok(ad74416h_channel_config_get(dev, CH_B, &cfg));
	cfg.i_limit_8ma = true;
	zassert_ok(ad74416h_channel_configure(dev, CH_B, &cfg));
	vout_set(CH_B, 10000000);
	zassert_ok(eval_emul_current_get(board, CH_B, &amps));
	zassert_within((int)(amps * 1e6), 8000, 10);
}

ZTEST(eval_ad74416h_ardz_emul, test_compliance)
{
	struct eval_emul_load r = {EVAL_EMUL_LOAD_RES, 10000.0, 0};
	double volts;

	/* 12 V needs 1 V of headroom, so a 10 V supply limits it to 9 V */
	eval_emul_supply_set(board, 10000000);
	zassert_ok(ad74416h_reset(dev));
	zassert_ok(eval_emul_load_set(board, CH_B, EVAL_EMUL_TERM_OP, &r));
	vout_set(CH_B, 12000000);

	zassert_ok(eval_emul_node_get(board, CH_B, EVAL_EMUL_NODE_LF, &volts));
	zassert_true(volts < 9.0 && volts > 8.9, "I/OP_B at %d mV", (int)(volts * 1000));
}

ZTEST(eval_ad74416h_ardz_emul, test_supply)
{
	uint32_t resets = eval_emul_stats_get(board)->resets;

	zassert_true((eval_emul_leds_get(board) & EVAL_EMUL_LED_DS(7)) != 0);

	eval_emul_supply_set(board, 0);
	zassert_false(bus_works());
	zassert_equal(eval_emul_leds_get(board), 0);

	/* Power-on reset when the supply returns */
	eval_emul_supply_set(board, 24000000);
	zassert_equal(eval_emul_stats_get(board)->resets, resets + 1);
	zassert_true(bus_works());
	zassert_equal(ad74416h_emul_reg_get(chip, AD74416H_REG_CH_FUNC_SETUP(CH_B)),
		      AD74416H_CH_FUNC_HIGH_IMP);
}

ZTEST(eval_ad74416h_ardz_emul, test_isolator_jumpers)
{
	/* P36: SDO not driven, MISO floats */
	zassert_ok(eval_emul_jumper_set(board, EVAL_EMUL_P36, EVAL_EMUL_OPEN));
	zassert_false(bus_works());
	zassert_ok(eval_emul_jumper_set(board, EVAL_EMUL_P36, EVAL_EMUL_CLOSED));
	zassert_true(bus_works());

	/* P38: SYNC, SDI and SCLK not passed */
	zassert_ok(eval_emul_jumper_set(board, EVAL_EMUL_P38, EVAL_EMUL_OPEN));
	zassert_false(bus_works());
	zassert_ok(eval_emul_jumper_set(board, EVAL_EMUL_P38, EVAL_EMUL_CLOSED));
	zassert_true(bus_works());
}

ZTEST(eval_ad74416h_ardz_emul, test_sync_and_address)
{
	/* SYNC on A0: the device never sees chip select on D10 */
	zassert_ok(eval_emul_jumper_set(board, EVAL_EMUL_P8, EVAL_EMUL_P8_A0));
	zassert_false(bus_works());
	zassert_ok(eval_emul_jumper_set(board, EVAL_EMUL_P8, EVAL_EMUL_P8_D10));
	zassert_true(bus_works());

	/* Another address than the driver's adi,dev-addr */
	zassert_ok(eval_emul_jumper_set(board, EVAL_EMUL_P11, 1));
	zassert_false(bus_works());
	zassert_ok(eval_emul_jumper_set(board, EVAL_EMUL_P11, 0));
	zassert_true(bus_works());

	zassert_equal(eval_emul_jumper_set(board, EVAL_EMUL_P11, 4), -EINVAL);
}

ZTEST(eval_ad74416h_ardz_emul, test_adc_rdy_jumper)
{
	uint32_t results[8];

	/* The driver waits for ADC_RDY, which P43 disconnects */
	zassert_ok(eval_emul_jumper_set(board, EVAL_EMUL_P43, EVAL_EMUL_OPEN));
	zassert_equal(ad74416h_adc_convert(dev, BIT(CH_A), 0, results, K_MSEC(100)),
		      -ETIMEDOUT);

	zassert_ok(eval_emul_jumper_set(board, EVAL_EMUL_P43, EVAL_EMUL_CLOSED));
	zassert_ok(ad74416h_adc_convert(dev, BIT(CH_A), 0, results, K_MSEC(100)));
}

ZTEST(eval_ad74416h_ardz_emul, test_reference)
{
	uint32_t results[8];

	/* No ADR4525 and no internal reference: conversions read full scale */
	zassert_ok(eval_emul_jumper_set(board, EVAL_EMUL_P44, EVAL_EMUL_OPEN));
	zassert_ok(ad74416h_adc_convert(dev, BIT(CH_A), 0, results, K_MSEC(200)));
	zassert_equal(results[CH_A], 0xFFFFFF);

	/* The internal reference is enough */
	zassert_ok(ad74416h_reg_update(dev, AD74416H_REG_PWR_OPTIM_CONFIG, AD74416H_PWR_REF_EN,
				       AD74416H_PWR_REF_EN));
	zassert_within(vin_uv(), 0, 1000);
}

ZTEST(eval_ad74416h_ardz_emul, test_four_wire_sense)
{
	struct eval_emul_load src = {EVAL_EMUL_LOAD_VSRC, 2.0, 0};
	double isp;

	/* With P46 fitted, ISP_A follows I/OP_A */
	zassert_ok(eval_emul_load_set(board, CH_A, EVAL_EMUL_TERM_OP, &src));
	zassert_ok(eval_emul_node_get(board, CH_A, EVAL_EMUL_NODE_ISP, &isp));
	zassert_within((int)(isp * 1000), 2000, 1);

	zassert_ok(eval_emul_jumper_set(board, EVAL_EMUL_P46, EVAL_EMUL_OPEN));
	zassert_ok(eval_emul_node_get(board, CH_A, EVAL_EMUL_NODE_ISP, &isp));
	zassert_within((int)(isp * 1000), 0, 1);
}

ZTEST(eval_ad74416h_ardz_emul, test_leds_follow_gpio)
{
	for (uint8_t pin = 0; pin < AD74416H_NUM_GPIOS; pin++) {
		zassert_ok(gpio_pin_configure(gpio, pin, GPIO_OUTPUT_ACTIVE));
		zassert_true((eval_emul_leds_get(board) & EVAL_EMUL_LED_DS(1 + pin)) != 0);
		zassert_equal(gpio_pin_get(gpio, pin), 1);

		zassert_ok(gpio_pin_set(gpio, pin, 0));
		zassert_false((eval_emul_leds_get(board) & EVAL_EMUL_LED_DS(1 + pin)) != 0);
		zassert_equal(gpio_pin_get(gpio, pin), 0);
	}
}

ZTEST(eval_ad74416h_ardz_emul, test_gpio_inject)
{
	struct eval_emul_gpio_state state;

	zassert_ok(gpio_pin_configure(gpio, 4, GPIO_INPUT));
	zassert_ok(eval_emul_gpio_inject(board, 4, 1));
	zassert_equal(gpio_pin_get(gpio, 4), 1);
	zassert_true((eval_emul_leds_get(board) & EVAL_EMUL_LED_DS(5)) != 0);

	zassert_ok(eval_emul_gpio_get(board, 4, &state));
	zassert_false(state.driven);
	zassert_equal(state.injected, 1);
	zassert_true(state.level);

	zassert_ok(eval_emul_gpio_inject(board, 4, -1));
	zassert_equal(gpio_pin_get(gpio, 4), 0);
}

ZTEST(eval_ad74416h_ardz_emul, test_gpio_conflict)
{
	uint32_t conflicts = eval_emul_stats_get(board)->gpio_conflicts;

	zassert_ok(gpio_pin_configure(gpio, 3, GPIO_OUTPUT_INACTIVE));
	zassert_ok(eval_emul_gpio_inject(board, 3, 1));
	zassert_true(eval_emul_stats_get(board)->gpio_conflicts > conflicts);
	/* The AD74416H output wins */
	zassert_equal(gpio_pin_get(gpio, 3), 0);
}

ZTEST(eval_ad74416h_ardz_emul, test_gpio_f_from_a5)
{
	zassert_ok(gpio_pin_configure(gpio, 5, GPIO_INPUT));
	zassert_ok(gpio_pin_configure_dt(&gpio_f_pin, GPIO_OUTPUT_ACTIVE));

	/* P41 open: A5 does not reach GPIO_F */
	zassert_equal(gpio_pin_get(gpio, 5), 0);

	zassert_ok(eval_emul_jumper_set(board, EVAL_EMUL_P41, EVAL_EMUL_CLOSED));
	zassert_equal(gpio_pin_get(gpio, 5), 1);

	zassert_ok(gpio_pin_set_dt(&gpio_f_pin, 0));
	zassert_equal(gpio_pin_get(gpio, 5), 0);
}

ZTEST(eval_ad74416h_ardz_emul, test_reset_from_d4)
{
	uint32_t resets = ad74416h_emul_stats_get(chip)->resets;

	zassert_ok(gpio_pin_configure_dt(&reset_pin, GPIO_OUTPUT_INACTIVE));

	/* P40 open: D4 does not reach RESET */
	zassert_ok(gpio_pin_set_dt(&reset_pin, 1));
	zassert_ok(gpio_pin_set_dt(&reset_pin, 0));
	zassert_equal(ad74416h_emul_stats_get(chip)->resets, resets);

	zassert_ok(eval_emul_jumper_set(board, EVAL_EMUL_P40, EVAL_EMUL_CLOSED));
	zassert_ok(gpio_pin_set_dt(&reset_pin, 1));
	zassert_equal(ad74416h_emul_stats_get(chip)->resets, resets + 1);
	zassert_ok(gpio_pin_set_dt(&reset_pin, 0));
	zassert_equal(ad74416h_emul_stats_get(chip)->resets, resets + 1);
}

ZTEST(eval_ad74416h_ardz_emul, test_eeprom)
{
	uint8_t buf[16];

	zassert_equal(eeprom_get_size(eeprom), 4096);
	zassert_ok(eeprom_read(eeprom, 4080, buf, sizeof(buf)));
	for (size_t i = 0; i < sizeof(buf); i++) {
		zassert_equal(buf[i], 0xFF);
	}
}

ZTEST(eval_ad74416h_ardz_emul, test_jumper_names)
{
	zassert_equal(eval_emul_jumper_find("p44"), EVAL_EMUL_P44);
	zassert_equal(eval_emul_jumper_find("p99"), -EINVAL);
	zassert_mem_equal(eval_emul_jumper_name(EVAL_EMUL_P8), "p8", 3);

	/* Devicetree defaults (user guide UG-2153, Table 1) */
	zassert_equal(eval_emul_jumper_get(board, EVAL_EMUL_P36), EVAL_EMUL_CLOSED);
	zassert_equal(eval_emul_jumper_get(board, EVAL_EMUL_P40), EVAL_EMUL_OPEN);
	zassert_equal(eval_emul_jumper_get(board, EVAL_EMUL_P44), EVAL_EMUL_CLOSED);
	zassert_equal(eval_emul_jumper_get(board, EVAL_EMUL_P8), EVAL_EMUL_P8_D10);
}
