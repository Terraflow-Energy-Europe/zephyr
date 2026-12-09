/*
 * Copyright (c) 2026 Terraflow Energy Europe
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * AD74416H emulator analog front end, conversion timing and linear slew,
 * tested through the driver with a mock front end.
 */

#include <zephyr/device.h>
#include <zephyr/drivers/emul.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/ztest.h>

#include <zephyr/drivers/mfd/ad74416h.h>
#include "mfd_ad74416h_emul.h"

#define AD_NODE DT_NODELABEL(ad74416h)

static const struct device *const dev = DEVICE_DT_GET(AD_NODE);
static const struct device *const gpio = DEVICE_DT_GET(DT_NODELABEL(ad74416h_gpio));
static const struct emul *const emul = EMUL_DT_GET(AD_NODE);

/* Mock front end: fixed pin voltages and diagnostic values, records callbacks */
static struct {
	struct ad74416h_emul_pins pins[AD74416H_NUM_CHANNELS];
	int pins_ret;
	int64_t diag[16];
	struct ad74416h_emul_drive drive[AD74416H_NUM_CHANNELS];
	uint32_t drive_calls[AD74416H_NUM_CHANNELS];
	bool gpio_level[AD74416H_NUM_GPIOS];
	bool gpio_driven[AD74416H_NUM_GPIOS];
} mock;

static int mock_pins_get(void *ctx, uint8_t ch, const struct ad74416h_emul_drive *drive,
			 struct ad74416h_emul_pins *pins)
{
	ARG_UNUSED(ctx);
	ARG_UNUSED(drive);

	*pins = mock.pins[ch];
	return mock.pins_ret;
}

static int mock_diag_get(void *ctx, uint8_t diag, uint8_t ch, int64_t *value)
{
	ARG_UNUSED(ctx);
	ARG_UNUSED(ch);

	*value = mock.diag[diag];
	return 0;
}

static void mock_drive_changed(void *ctx, uint8_t ch, const struct ad74416h_emul_drive *drive)
{
	ARG_UNUSED(ctx);

	mock.drive[ch] = *drive;
	mock.drive_calls[ch]++;
}

static void mock_gpio_changed(void *ctx, uint8_t pin, bool level, bool driven)
{
	ARG_UNUSED(ctx);

	mock.gpio_level[pin] = level;
	mock.gpio_driven[pin] = driven;
}

static const struct ad74416h_emul_afe_api mock_api = {
	.pins_get = mock_pins_get,
	.diag_get = mock_diag_get,
	.drive_changed = mock_drive_changed,
	.gpio_changed = mock_gpio_changed,
};

/* Convert one channel and return its voltage in microvolts */
static int64_t convert_uv(uint8_t ch)
{
	uint32_t results[8];
	uint8_t range;

	zassert_ok(ad74416h_adc_convert(dev, BIT(ch), 0, results, K_MSEC(500)));
	zassert_ok(ad74416h_adc_range_get(dev, ch, &range));

	return ad74416h_adc_code_to_nv(range, results[ch]) / 1000;
}

static uint32_t convert_code(uint8_t ch)
{
	uint32_t results[8];

	zassert_ok(ad74416h_adc_convert(dev, BIT(ch), 0, results, K_MSEC(500)));

	return results[ch];
}

static void before_each(void *fixture)
{
	ARG_UNUSED(fixture);

	ad74416h_emul_afe_attach(emul, NULL, NULL);
	ad74416h_emul_timing_set(emul, false);
	ad74416h_emul_bus_disconnect(emul, false, false);
	ad74416h_emul_dev_addr_set(emul, 0);
	ad74416h_emul_irq_pins_disconnect(emul, false, false);
	for (int i = 0; i < 8; i++) {
		ad74416h_emul_adc_code_clear(emul, i);
	}
	(void)ad74416h_adc_stop(dev, false);
	zassert_ok(ad74416h_reset(dev));

	memset(&mock, 0, sizeof(mock));
	mock.diag[AD74416H_DIAG_TEMP] = 25000;
	mock.diag[AD74416H_DIAG_AVDD_HI] = 24000000;
	mock.diag[AD74416H_DIAG_DVCC] = 3300000;
	mock.diag[AD74416H_DIAG_VSENSEP] = 5000000;
	ad74416h_emul_afe_attach(emul, &mock_api, NULL);
	ad74416h_emul_stats_clear(emul);
}

static void after_each(void *fixture)
{
	const struct ad74416h_emul_stats *s = ad74416h_emul_stats_get(emul);

	ARG_UNUSED(fixture);

	(void)ad74416h_adc_stop(dev, false);
	ad74416h_emul_timing_set(emul, false);
	ad74416h_emul_afe_attach(emul, NULL, NULL);
	zassert_equal(s->bad_frames, 0, "driver sent %u bad frames", s->bad_frames);
	zassert_equal(s->violations, 0, "%u data sheet sequence violations", s->violations);
}

ZTEST_SUITE(ad74416h_afe, NULL, NULL, before_each, after_each, NULL);

ZTEST(ad74416h_afe, test_attach_reports_state)
{
	/* Attaching reports every channel and pin */
	for (int ch = 0; ch < AD74416H_NUM_CHANNELS; ch++) {
		zassert_equal(mock.drive_calls[ch], 1);
	}
	zassert_equal(mock.drive[0].func, AD74416H_CH_FUNC_VOUT);
	zassert_equal(mock.drive[1].func, AD74416H_CH_FUNC_VIN);
	zassert_equal(mock.drive[2].func, AD74416H_CH_FUNC_IIN_EXT_PWR);
}

ZTEST(ad74416h_afe, test_vin_voltage)
{
	/* VIN measures SENSELF to AGND on 0 V to 12 V */
	mock.pins[1].senself_nv = 5000000000LL;
	zassert_within(convert_uv(1), 5000000, 1);

	mock.pins[1].senself_nv = 11999000000LL;
	zassert_within(convert_uv(1), 11999000, 1);
}

ZTEST(ad74416h_afe, test_range_clipping)
{
	mock.pins[1].senself_nv = 13000000000LL;
	zassert_equal(convert_code(1), 0xFFFFFF);

	mock.pins[1].senself_nv = -1000000000LL;
	zassert_equal(convert_code(1), 0);
}

ZTEST(ad74416h_afe, test_current_through_rsense)
{
	uint8_t range;
	int64_t na;

	/* 10 mA into an externally powered current input */
	mock.pins[2].sensehf_nv = 0;
	mock.pins[2].senself_nv = 120000000;
	zassert_ok(ad74416h_adc_range_get(dev, 2, &range));
	na = ad74416h_adc_code_to_na(range, convert_code(2), AD74416H_RSENSE_MOHM);
	zassert_within(na, -10000000, 100);
}

ZTEST(ad74416h_afe, test_mux_selects_pins)
{
	mock.pins[1].sensehf_nv = 3000000000LL;
	mock.pins[1].senself_nv = 2000000000LL;
	mock.pins[1].vsensen_nv = 500000000LL;

	zassert_ok(ad74416h_adc_channel_set(dev, 1, AD74416H_ADC_RANGE_PM_12V,
					    AD74416H_ADC_RATE_20SPS, AD74416H_ADC_MUX_HF_TO_LF));
	zassert_within(convert_uv(1), 1000000, 2);

	zassert_ok(ad74416h_adc_channel_set(dev, 1, AD74416H_ADC_RANGE_PM_12V,
					    AD74416H_ADC_RATE_20SPS,
					    AD74416H_ADC_MUX_VSENSEN_TO_AGND));
	zassert_within(convert_uv(1), 500000, 2);

	zassert_ok(ad74416h_adc_channel_set(dev, 1, AD74416H_ADC_RANGE_PM_12V,
					    AD74416H_ADC_RATE_20SPS,
					    AD74416H_ADC_MUX_LF_TO_VSENSEN));
	zassert_within(convert_uv(1), 1500000, 2);

	zassert_ok(ad74416h_adc_channel_set(dev, 1, AD74416H_ADC_RANGE_PM_12V,
					    AD74416H_ADC_RATE_20SPS,
					    AD74416H_ADC_MUX_AGND_TO_AGND));
	zassert_within(convert_uv(1), 0, 2);
}

ZTEST(ad74416h_afe, test_override)
{
	mock.pins[1].senself_nv = 5000000000LL;

	ad74416h_emul_adc_code_set(emul, 1, 0x123456);
	zassert_equal(convert_code(1), 0x123456);

	ad74416h_emul_adc_code_clear(emul, 1);
	zassert_within(convert_uv(1), 5000000, 1);
}

ZTEST(ad74416h_afe, test_pins_error_falls_back)
{
	mock.pins_ret = -ENOTSUP;
	ad74416h_emul_adc_code_set(emul, 1, 0x00ABCD);
	ad74416h_emul_adc_code_clear(emul, 1);

	/* The stored code is used without overriding a working front end */
	zassert_equal(convert_code(1), 0x00ABCD);
}

ZTEST(ad74416h_afe, test_diagnostics)
{
	uint32_t results[8];

	zassert_ok(ad74416h_adc_convert(dev, 0, 0xF, results, K_MSEC(500)));

	zassert_within(ad74416h_diag_code_to_value(AD74416H_DIAG_TEMP, results[4], 0), 25000, 120);
	zassert_within(ad74416h_diag_code_to_value(AD74416H_DIAG_AVDD_HI, results[5], 0), 24000000,
		       1000);
	/* DIN_THRESH_MODE is 0 on channel 2, so VSENSEP scales with AVDD_HI */
	zassert_within(ad74416h_diag_code_to_value(AD74416H_DIAG_VSENSEP, results[6], 24000000),
		       5000000, 1000);
	zassert_within(ad74416h_diag_code_to_value(AD74416H_DIAG_DVCC, results[7], 0), 3300000,
		       200);
}

ZTEST(ad74416h_afe, test_drive_changed)
{
	uint16_t code;

	zassert_ok(ad74416h_dac_uv_to_code(false, 5000000, &code));
	zassert_ok(ad74416h_dac_set(dev, 0, code));

	zassert_equal(mock.drive[0].func, AD74416H_CH_FUNC_VOUT);
	zassert_false(mock.drive[0].bipolar);
	zassert_equal(mock.drive[0].dac_active, code);
	zassert_within(mock.drive[0].vout_uv, 5000000, 200);
}

ZTEST(ad74416h_afe, test_gpio_changed)
{
	zassert_ok(gpio_pin_configure(gpio, 2, GPIO_OUTPUT_INACTIVE));
	zassert_true(mock.gpio_driven[2]);
	zassert_false(mock.gpio_level[2]);

	zassert_ok(gpio_pin_set(gpio, 2, 1));
	zassert_true(mock.gpio_level[2]);

	zassert_ok(gpio_pin_configure(gpio, 2, GPIO_INPUT));
	zassert_false(mock.gpio_driven[2]);
}

ZTEST(ad74416h_afe, test_bus_disconnect)
{
	uint16_t val;

	zassert_ok(ad74416h_reg_write(dev, AD74416H_REG_SCRATCH(0), 0x1234));

	/* Floating MISO: reads fail */
	ad74416h_emul_bus_disconnect(emul, false, true);
	zassert_not_ok(ad74416h_reg_read(dev, AD74416H_REG_SCRATCH(0), &val));

	/* No input: writes are lost */
	ad74416h_emul_bus_disconnect(emul, true, false);
	(void)ad74416h_reg_write(dev, AD74416H_REG_SCRATCH(0), 0x5678);

	ad74416h_emul_bus_disconnect(emul, false, false);
	zassert_ok(ad74416h_reg_read(dev, AD74416H_REG_SCRATCH(0), &val));
	zassert_equal(val, 0x1234);
}

ZTEST(ad74416h_afe, test_dev_addr)
{
	uint16_t val;

	/* The device no longer answers to the address the driver uses */
	ad74416h_emul_dev_addr_set(emul, 2);
	zassert_not_ok(ad74416h_reg_read(dev, AD74416H_REG_SCRATCH(0), &val));

	ad74416h_emul_dev_addr_set(emul, 0);
	zassert_ok(ad74416h_reg_read(dev, AD74416H_REG_SCRATCH(0), &val));
}

ZTEST(ad74416h_afe, test_irq_pins_disconnect)
{
	uint32_t results[8];

	/* Without ADC_RDY the driver never hears that the sequence finished */
	ad74416h_emul_irq_pins_disconnect(emul, false, true);
	zassert_equal(ad74416h_adc_convert(dev, BIT(1), 0, results, K_MSEC(20)), -ETIMEDOUT);

	ad74416h_emul_irq_pins_disconnect(emul, false, false);
	zassert_ok(ad74416h_adc_convert(dev, BIT(1), 0, results, K_MSEC(20)));
}

ZTEST(ad74416h_afe, test_hw_reset)
{
	uint32_t resets = ad74416h_emul_stats_get(emul)->resets;
	uint32_t calls = mock.drive_calls[0];

	ad74416h_emul_reg_set(emul, AD74416H_REG_SCRATCH(1), 0xBEEF);
	ad74416h_emul_hw_reset(emul);

	zassert_equal(ad74416h_emul_stats_get(emul)->resets, resets + 1);
	zassert_equal(ad74416h_emul_reg_get(emul, AD74416H_REG_SCRATCH(1)), 0);
	zassert_equal(ad74416h_emul_reg_get(emul, AD74416H_REG_CH_FUNC_SETUP(0)),
		      AD74416H_CH_FUNC_HIGH_IMP);
	zassert_true(mock.drive_calls[0] > calls);
	zassert_equal(mock.drive[0].func, AD74416H_CH_FUNC_HIGH_IMP);

	/* Put the configuration back for the next test */
	zassert_ok(ad74416h_reset(dev));
}

ZTEST(ad74416h_afe, test_timing_single)
{
	int64_t start;
	int64_t elapsed;
	int64_t uv;

	ad74416h_emul_timing_set(emul, true);
	mock.pins[1].senself_nv = 1000000000LL;

	/* 20 SPS: about 50 ms */
	zassert_ok(ad74416h_adc_channel_set(dev, 1, AD74416H_ADC_RANGE_0_12V,
					    AD74416H_ADC_RATE_20SPS, AD74416H_ADC_MUX_LF_TO_AGND));
	start = k_uptime_get();
	uv = convert_uv(1);
	elapsed = k_uptime_get() - start;
	zassert_within(uv, 1000000, 1);
	zassert_true(elapsed >= 50 && elapsed < 60, "20 SPS took %lld ms", elapsed);

	/* 4.8 kSPS: well under a millisecond per conversion */
	zassert_ok(ad74416h_adc_channel_set(dev, 1, AD74416H_ADC_RANGE_0_12V,
					    AD74416H_ADC_RATE_4K8SPS, AD74416H_ADC_MUX_LF_TO_AGND));
	start = k_uptime_get();
	(void)convert_uv(1);
	elapsed = k_uptime_get() - start;
	zassert_true(elapsed <= 2, "4.8 kSPS took %lld ms", elapsed);
}

ZTEST(ad74416h_afe, test_timing_busy)
{
	uint16_t status;

	ad74416h_emul_timing_set(emul, true);

	zassert_ok(ad74416h_reg_write(dev, AD74416H_REG_ADC_CONV_CTRL,
				      AD74416H_CONV_CH_EN(1) |
					      FIELD_PREP(AD74416H_CONV_SEQ,
							 AD74416H_CONV_SEQ_SINGLE)));
	zassert_ok(ad74416h_live_status_get(dev, &status));
	zassert_true((status & AD74416H_LIVE_ADC_BUSY) != 0);
	zassert_true((status & AD74416H_LIVE_ADC_DATA_RDY) == 0);

	k_msleep(60);
	zassert_ok(ad74416h_live_status_get(dev, &status));
	zassert_true((status & AD74416H_LIVE_ADC_BUSY) == 0);
	zassert_true((status & AD74416H_LIVE_ADC_DATA_RDY) != 0);
}

ZTEST(ad74416h_afe, test_timing_continuous)
{
	uint32_t results[8];
	uint8_t seq_a;
	uint8_t seq_b;
	uint8_t range;

	ad74416h_emul_timing_set(emul, true);
	zassert_ok(ad74416h_adc_channel_set(dev, 1, AD74416H_ADC_RANGE_0_12V,
					    AD74416H_ADC_RATE_1K2SPS, AD74416H_ADC_MUX_LF_TO_AGND));
	zassert_ok(ad74416h_adc_range_get(dev, 1, &range));

	mock.pins[1].senself_nv = 2000000000LL;
	zassert_ok(ad74416h_adc_start_continuous(dev, BIT(1), 0));
	k_msleep(5);
	zassert_ok(ad74416h_adc_results_read(dev, BIT(1), 0, results, &seq_a));
	zassert_within(ad74416h_adc_code_to_nv(range, results[1]) / 1000, 2000000, 1);

	/* Later sequences see the new input */
	mock.pins[1].senself_nv = 7000000000LL;
	k_msleep(5);
	zassert_ok(ad74416h_adc_results_read(dev, BIT(1), 0, results, &seq_b));
	zassert_within(ad74416h_adc_code_to_nv(range, results[1]) / 1000, 7000000, 1);
	zassert_not_equal(seq_a, seq_b);

	zassert_ok(ad74416h_adc_stop(dev, false));
	k_msleep(5);
	mock.pins[1].senself_nv = 3000000000LL;
	k_msleep(5);
	zassert_ok(ad74416h_adc_results_read(dev, BIT(1), 0, results, NULL));
	zassert_within(ad74416h_adc_code_to_nv(range, results[1]) / 1000, 7000000, 1,
		       "conversions continued after stop");
}

ZTEST(ad74416h_afe, test_linear_slew)
{
	uint16_t active;
	uint32_t calls;

	ad74416h_emul_timing_set(emul, true);

	/* 512 codes every 208.33 us: 0 to full scale in 26.7 ms */
	zassert_ok(ad74416h_dac_slew_set(dev, 0, AD74416H_SLEW_LINEAR, AD74416H_SLEW_STEP_0P8,
					 AD74416H_SLEW_RATE_4K8HZ));
	calls = mock.drive_calls[0];
	zassert_ok(ad74416h_dac_set(dev, 0, 0xFFFF));

	k_msleep(10);
	zassert_ok(ad74416h_dac_active_get(dev, 0, &active));
	zassert_true(active > 0x4000 && active < 0xA000, "DAC_ACTIVE 0x%04x after 10 ms", active);

	k_msleep(25);
	zassert_ok(ad74416h_dac_active_get(dev, 0, &active));
	zassert_equal(active, 0xFFFF);
	zassert_equal(mock.drive[0].dac_active, 0xFFFF);
	zassert_true(mock.drive_calls[0] - calls > 10, "only %u drive updates",
		     mock.drive_calls[0] - calls);
}
