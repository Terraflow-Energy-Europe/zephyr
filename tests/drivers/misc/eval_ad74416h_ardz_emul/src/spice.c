/*
 * Copyright (c) 2026 Terraflow Energy Europe
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * SPICE waveforms on the board emulator.
 */

#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/ztest.h>

#include <zephyr/drivers/mfd/ad74416h.h>
#include "eval_ad74416h_ardz_emul.h"
#include "eval_ad74416h_ardz_emul_native.h"

static const struct device *const dev = DEVICE_DT_GET(DT_NODELABEL(ad74416h));
static const struct device *const gpio = DEVICE_DT_GET(DT_NODELABEL(ad74416h_gpio));
static const struct device *const board = DEVICE_DT_GET(DT_NODELABEL(eval_ad74416h_ardz_emul));

static void file_write(const char *path, const char *text)
{
	int fd = eval_emul_native_create(path);

	zassert_true(fd >= 0, "cannot create %s", path);
	zassert_ok(eval_emul_native_write(fd, text, strlen(text)));
	eval_emul_native_close(fd);
}

static struct eval_emul_wave_target target(const char *str)
{
	struct eval_emul_wave_target t;

	zassert_ok(eval_emul_wave_target_parse(str, &t), "%s", str);
	return t;
}

/* Channel A voltage in microvolts, converted fast so the time is close */
static int64_t vin_uv(void)
{
	uint32_t results[8];

	zassert_ok(ad74416h_adc_convert(dev, BIT(0), 0, results, K_MSEC(200)));
	return ad74416h_adc_code_to_nv(AD74416H_ADC_RANGE_0_12V, results[0]) / 1000;
}

static void before_each(void *fixture)
{
	ARG_UNUSED(fixture);

	eval_emul_reset(board);
	zassert_ok(ad74416h_reset(dev));
	zassert_ok(ad74416h_adc_channel_set(dev, 0, AD74416H_ADC_RANGE_0_12V,
					    AD74416H_ADC_RATE_9K6SPS, AD74416H_ADC_MUX_LF_TO_AGND));
}

static void after_each(void *fixture)
{
	ARG_UNUSED(fixture);

	eval_emul_reset(board);
	zassert_ok(ad74416h_reset(dev));
}

ZTEST_SUITE(eval_ad74416h_ardz_emul_spice, NULL, NULL, before_each, after_each, NULL);

ZTEST(eval_ad74416h_ardz_emul_spice, test_target_parse)
{
	struct eval_emul_wave_target t;

	t = target("b.isp");
	zassert_equal(t.kind, EVAL_EMUL_WAVE_VSRC);
	zassert_equal(t.index, 1);
	zassert_equal(t.term, EVAL_EMUL_TERM_ISP);

	t = target("d.op:i");
	zassert_equal(t.kind, EVAL_EMUL_WAVE_ISRC);
	zassert_equal(t.index, 3);

	t = target("gpio_f");
	zassert_equal(t.kind, EVAL_EMUL_WAVE_GPIO);
	zassert_equal(t.index, 5);

	zassert_not_ok(eval_emul_wave_target_parse("e.op", &t));
	zassert_not_ok(eval_emul_wave_target_parse("a.xx", &t));
	zassert_not_ok(eval_emul_wave_target_parse("gpio_g", &t));
}

ZTEST(eval_ad74416h_ardz_emul_spice, test_pwl_steps)
{
	struct eval_emul_wave_target a = target("a.op");

	/* LTspice PWL file style, with SPICE suffixes and units */
	file_write("wave_steps.pwl", "* steps\n"
				     "0 1V\n"
				     "200m 1V\n"
				     "200.001ms 3V\n"
				     "400m 3\n");

	zassert_ok(eval_emul_wave_load(board, &a, "wave_steps.pwl", 1));
	/* Loaded but not started: the first value */
	zassert_within(vin_uv(), 1000000, 1000);

	zassert_ok(eval_emul_wave_start(board, &a, false));
	k_msleep(100);
	zassert_within(vin_uv(), 1000000, 1000);
	k_msleep(200);
	zassert_within(vin_uv(), 3000000, 1000);
	/* Holds the last value */
	k_msleep(200);
	zassert_within(vin_uv(), 3000000, 1000);
}

ZTEST(eval_ad74416h_ardz_emul_spice, test_ramp)
{
	struct eval_emul_wave_target a = target("a.op");
	int64_t start;
	int64_t uv;
	double expected;

	file_write("wave_ramp.pwl", "0 0\n1 10\n");
	zassert_ok(eval_emul_wave_load(board, &a, "wave_ramp.pwl", 1));
	zassert_ok(eval_emul_wave_start(board, &a, false));
	start = k_uptime_get();

	k_msleep(250);
	uv = vin_uv();
	/* 10 V/s, sampled at the end of the conversion */
	expected = (k_uptime_get() - start) * 10000.0;
	zassert_within(uv, (int64_t)expected, 5000, "%lld uV, expected %d", uv, (int)expected);
}

ZTEST(eval_ad74416h_ardz_emul_spice, test_loop)
{
	struct eval_emul_wave_target a = target("a.op");

	file_write("wave_loop.pwl", "0 1\n100m 1\n100.001m 4\n200m 4\n");
	zassert_ok(eval_emul_wave_load(board, &a, "wave_loop.pwl", 1));
	zassert_ok(eval_emul_wave_start(board, &a, true));

	k_msleep(150);
	zassert_within(vin_uv(), 4000000, 1000);
	k_msleep(100);
	zassert_within(vin_uv(), 1000000, 1000, "did not loop");
}

ZTEST(eval_ad74416h_ardz_emul_spice, test_csv_column)
{
	struct eval_emul_wave_target a = target("a.op");

	/* CSV with a header, values in the third field */
	file_write("wave.csv", "time,v(out),v(in)\n0,0.5,2.25\n1,0.5,2.25\n");
	zassert_ok(eval_emul_wave_load(board, &a, "wave.csv", 2));
	zassert_ok(eval_emul_wave_start(board, &a, false));
	zassert_within(vin_uv(), 2250000, 1000);

	zassert_equal(eval_emul_wave_load(board, &a, "wave.csv", 3), -EINVAL);
}

ZTEST(eval_ad74416h_ardz_emul_spice, test_current_source)
{
	struct eval_emul_wave_target isp = target("a.isp:i");
	struct eval_emul_load r = {EVAL_EMUL_LOAD_RES, 1000.0, 0};

	/* 2 mA into ISP_A, which P46 joins to I/OP_A with 1 kohm to ground */
	zassert_ok(eval_emul_load_set(board, 0, EVAL_EMUL_TERM_OP, &r));
	file_write("wave_i.pwl", "0 2m\n");
	zassert_ok(eval_emul_wave_load(board, &isp, "wave_i.pwl", 1));
	zassert_ok(eval_emul_wave_start(board, &isp, false));
	zassert_within(vin_uv(), 2000000, 3000);
}

ZTEST(eval_ad74416h_ardz_emul_spice, test_gpio)
{
	struct eval_emul_wave_target c = target("gpio_c");

	zassert_ok(gpio_pin_configure(gpio, 2, GPIO_INPUT));
	file_write("wave_gpio.pwl", "0 0\n10m 0\n10.001m 3.3\n20m 3.3\n20.001m 0\n");
	zassert_ok(eval_emul_wave_load(board, &c, "wave_gpio.pwl", 1));
	zassert_ok(eval_emul_wave_start(board, &c, false));

	k_msleep(5);
	zassert_equal(gpio_pin_get(gpio, 2), 0);
	k_msleep(10);
	zassert_equal(gpio_pin_get(gpio, 2), 1);
	zassert_true((eval_emul_leds_get(board) & EVAL_EMUL_LED_DS(3)) != 0);
	k_msleep(10);
	zassert_equal(gpio_pin_get(gpio, 2), 0);
}

ZTEST(eval_ad74416h_ardz_emul_spice, test_stop_keeps_value)
{
	struct eval_emul_wave_target a = target("a.op");

	file_write("wave_hold.pwl", "0 2\n1 2\n");
	zassert_ok(eval_emul_wave_load(board, &a, "wave_hold.pwl", 1));
	zassert_ok(eval_emul_wave_start(board, &a, false));
	zassert_ok(eval_emul_wave_stop(board, &a));
	zassert_within(vin_uv(), 2000000, 1000);
	zassert_equal(eval_emul_wave_stop(board, &a), -ENOENT);
}

ZTEST(eval_ad74416h_ardz_emul_spice, test_errors)
{
	static const char *const targets[] = {"a.op", "b.op", "c.op", "d.op", "a.isp"};
	struct eval_emul_wave_target a = target("a.op");

	zassert_equal(eval_emul_wave_load(board, &a, "no_such_file.pwl", 1), -ENOENT);

	file_write("wave_back.pwl", "0 1\n2 1\n1 1\n");
	zassert_equal(eval_emul_wave_load(board, &a, "wave_back.pwl", 1), -EINVAL);

	file_write("wave_empty.pwl", "* nothing\n");
	zassert_equal(eval_emul_wave_load(board, &a, "wave_empty.pwl", 1), -EINVAL);

	/* More waveforms than slots */
	file_write("wave_one.pwl", "0 1\n");
	ARRAY_FOR_EACH(targets, i) {
		struct eval_emul_wave_target t = target(targets[i]);
		int ret = eval_emul_wave_load(board, &t, "wave_one.pwl", 1);

		zassert_equal(ret, i < CONFIG_EVAL_AD74416H_ARDZ_EMUL_WAVES ? 0 : -ENOMEM);
	}
}

static char *file_read(const char *path)
{
	char *text;

	zassert_true(eval_emul_native_read(path, &text) >= 0, "cannot read %s", path);
	return text;
}

static int count_lines(const char *text)
{
	int n = 0;

	for (; *text != '\0'; text++) {
		n += *text == '\n';
	}

	return n;
}

static void vout_set(uint8_t ch, int32_t uv)
{
	uint16_t code;

	zassert_ok(ad74416h_dac_uv_to_code(false, uv, &code));
	zassert_ok(ad74416h_dac_set(dev, ch, code));
}

ZTEST(eval_ad74416h_ardz_emul_spice, test_rec_files)
{
	struct eval_emul_rec_info info;
	char *text;

	zassert_ok(eval_emul_rec_select(board, EVAL_EMUL_SIGNAL_DAC_B, true));
	zassert_ok(eval_emul_rec_select(board, EVAL_EMUL_SIGNAL_GPIO_A, true));
	zassert_ok(gpio_pin_configure(gpio, 0, GPIO_OUTPUT_INACTIVE));
	eval_emul_rec_start(board);

	k_msleep(10);
	vout_set(1, 2000000);
	k_msleep(10);
	zassert_ok(gpio_pin_set(gpio, 0, 1));
	k_msleep(10);
	zassert_ok(gpio_pin_set(gpio, 0, 0));
	eval_emul_rec_stop(board);

	/* Changes after stopping are not recorded */
	vout_set(1, 3000000);

	zassert_ok(eval_emul_rec_info(board, EVAL_EMUL_SIGNAL_DAC_B, &info));
	zassert_equal(info.points, 2);
	zassert_ok(eval_emul_rec_info(board, EVAL_EMUL_SIGNAL_GPIO_A, &info));
	zassert_equal(info.points, 3);

	zassert_ok(eval_emul_rec_write(board, "rec_files", EVAL_EMUL_REC_PWL | EVAL_EMUL_REC_INC));

	/* 0 V, then a 1 ns step to 2 V at about 10 ms */
	text = file_read("rec_files_dac_b.pwl");
	zassert_equal(count_lines(text), 3, "%s", text);
	zassert_true(strncmp(text, "0.000000000 0.000000000\n0.01", 28) == 0, "%s", text);
	zassert_not_null(strstr(text, " 2.0000"), "%s", text);
	eval_emul_native_free(text);

	/* Two edges of 10 ns at 3.3 V */
	text = file_read("rec_files_gpio_a.pwl");
	zassert_equal(count_lines(text), 5, "%s", text);
	zassert_not_null(strstr(text, " 3.300000000\n"), "%s", text);
	eval_emul_native_free(text);

	text = file_read("rec_files.inc");
	zassert_not_null(strstr(text, "\nVDAC_B dac_b 0 PWL(\n+ 0.000000000 0.000000000 "), "%s",
			 text);
	zassert_not_null(strstr(text, "\nVGPIO_A gpio_a 0 PWL(\n+ "), "%s", text);
	zassert_is_null(strstr(text, "DAC_A"));
	zassert_not_null(strstr(text, " )\n"));
	eval_emul_native_free(text);
}

ZTEST(eval_ad74416h_ardz_emul_spice, test_rec_gpio_opts)
{
	char *text;

	zassert_ok(eval_emul_rec_select(board, EVAL_EMUL_SIGNAL_GPIO_B, true));
	zassert_ok(gpio_pin_configure(gpio, 1, GPIO_OUTPUT_INACTIVE));
	eval_emul_rec_gpio_opts(board, 5000000, 1000);
	eval_emul_rec_start(board);
	k_msleep(5);
	zassert_ok(gpio_pin_set(gpio, 1, 1));
	eval_emul_rec_stop(board);

	zassert_ok(eval_emul_rec_write(board, "rec_opts", EVAL_EMUL_REC_PWL));
	text = file_read("rec_opts_gpio_b.pwl");
	/* Held at 0 V until 1 us before the edge, then 5 V */
	zassert_not_null(strstr(text, " 0.000000000\n0.00"), "%s", text);
	zassert_not_null(strstr(text, " 5.000000000\n"), "%s", text);
	eval_emul_native_free(text);
}

ZTEST(eval_ad74416h_ardz_emul_spice, test_rec_current)
{
	struct ad74416h_channel_config cfg;
	char *text;

	/* Channel B as a 4 mA current output */
	zassert_ok(ad74416h_channel_config_get(dev, 1, &cfg));
	cfg.func = AD74416H_CH_FUNC_IOUT;
	zassert_ok(ad74416h_channel_configure(dev, 1, &cfg));

	zassert_ok(eval_emul_rec_select(board, EVAL_EMUL_SIGNAL_DAC_B, true));
	eval_emul_rec_start(board);
	zassert_ok(ad74416h_dac_set(dev, 1, 10486));
	eval_emul_rec_stop(board);

	zassert_ok(eval_emul_rec_write(board, "rec_i", EVAL_EMUL_REC_INC));
	text = file_read("rec_i.inc");
	zassert_not_null(strstr(text, "\nIDAC_B 0 dac_b PWL("), "%s", text);
	zassert_not_null(strstr(text, " 0.0040"), "%s", text);
	eval_emul_native_free(text);
}

ZTEST(eval_ad74416h_ardz_emul_spice, test_rec_slew)
{
	struct eval_emul_rec_info info;

	/* Linear slew: 0 to full scale in 128 steps of 208 us */
	zassert_ok(ad74416h_dac_slew_set(dev, 1, AD74416H_SLEW_LINEAR, AD74416H_SLEW_STEP_0P8,
					 AD74416H_SLEW_RATE_4K8HZ));
	zassert_ok(eval_emul_rec_select(board, EVAL_EMUL_SIGNAL_DAC_B, true));
	eval_emul_rec_start(board);
	zassert_ok(ad74416h_dac_set(dev, 1, 0xFFFF));
	k_msleep(40);
	eval_emul_rec_stop(board);

	zassert_ok(eval_emul_rec_info(board, EVAL_EMUL_SIGNAL_DAC_B, &info));
	/* The buffer holds 64 points, so the earlier steps were dropped */
	zassert_equal(info.points, CONFIG_EVAL_AD74416H_ARDZ_EMUL_REC_POINTS);
	zassert_true(info.dropped > 0 && info.points + info.dropped > 100, "%u + %u points",
		     info.points, info.dropped);
}

ZTEST(eval_ad74416h_ardz_emul_spice, test_rec_round_trip)
{
	struct eval_emul_wave_target a = target("a.op");

	/* Record channel B stepping, then play it back into channel A */
	zassert_ok(eval_emul_rec_select(board, EVAL_EMUL_SIGNAL_DAC_B, true));
	eval_emul_rec_start(board);
	vout_set(1, 1000000);
	k_msleep(100);
	vout_set(1, 6000000);
	k_msleep(100);
	eval_emul_rec_stop(board);
	zassert_ok(eval_emul_rec_write(board, "rec_trip", EVAL_EMUL_REC_PWL));

	zassert_ok(eval_emul_wave_load(board, &a, "rec_trip_dac_b.pwl", 1));
	zassert_ok(eval_emul_wave_start(board, &a, false));
	k_msleep(50);
	zassert_within(vin_uv(), 1000000, 2000);
	k_msleep(100);
	zassert_within(vin_uv(), 6000000, 2000);
}

ZTEST(eval_ad74416h_ardz_emul_spice, test_rec_errors)
{
	zassert_equal(eval_emul_rec_write(board, "rec_none", EVAL_EMUL_REC_INC), -ENODATA);
	zassert_equal(eval_emul_rec_select(board, EVAL_EMUL_SIGNAL_COUNT, true), -EINVAL);
	zassert_equal(eval_emul_signal_find("dac_e"), -EINVAL);
	zassert_equal(eval_emul_signal_find("gpio_f"), EVAL_EMUL_SIGNAL_GPIO_F);

	zassert_ok(eval_emul_rec_select(board, EVAL_EMUL_SIGNAL_DAC_A, true));
	zassert_equal(eval_emul_rec_write(board, "no_such_dir/rec", EVAL_EMUL_REC_INC), -EIO);
}
