/*
 * Copyright (c) 2026 Terraflow Energy Europe
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Register-level AD74416H emulator on an emulated SPI bus.
 *
 * Models the 40-bit CRC framing, two-stage readback, reset values (data sheet
 * Table 39 and Table 40), the defaults loaded by CH_FUNC_SETUP (Table 22),
 * software reset and DAC update keys, write-1-to-clear alerts, ADC
 * sequences, digital I/O, HART alert registers, and the ALERT and ADC_RDY pins. It also
 * counts violations of the channel function switching rules.
 *
 * Conversion results come from codes set by a test, or from an analog front
 * end that gives the voltages on the sense pins and the diagnostic sources.
 * A board emulator attaches one with ad74416h_emul_afe_attach().
 *
 * With timing enabled, conversion sequences take the time given in data sheet
 * Table 26 and Table 27, continuous mode repeats until stopped, and linear
 * DAC slew steps DAC_ACTIVE at the configured rate (Table 32). Without it,
 * sequences complete within the SPI frame that starts them and linear slew
 * waits for ad74416h_emul_dac_settle().
 */

#define DT_DRV_COMPAT adi_ad74416h

#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/emul.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/gpio/gpio_emul.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/drivers/spi_emul.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/crc.h>
#include <zephyr/sys/util.h>

#include <zephyr/drivers/mfd/ad74416h.h>
#include "mfd_ad74416h_emul.h"

LOG_MODULE_REGISTER(mfd_ad74416h_emul, CONFIG_MFD_LOG_LEVEL);

#define FRAME_LEN 5
#define CRC_POLY  0x07
#define NUM_CH    AD74416H_NUM_CHANNELS

/*
 * The device's own timing (conversions, slew, watchdog) runs on a work queue
 * of its own. On the system work queue it would wait behind driver work that
 * blocks on the driver lock, such as alert handling, while the driver holds
 * that lock waiting for the emulated device.
 */
K_THREAD_STACK_DEFINE(ad74416h_emul_wq_stack, CONFIG_EMUL_AD74416H_WORKQ_STACK_SIZE);
static struct k_work_q ad74416h_emul_wq;

struct ad74416h_emul_cfg {
	uint8_t dev_addr;
	struct gpio_dt_spec alert_gpio;
	struct gpio_dt_spec adc_rdy_gpio;
};

struct ad74416h_emul_slew {
	struct k_work_delayable work;
	const struct emul *target;
	uint8_t ch;
	/* Time of the last step, in nanoseconds */
	int64_t last_ns;
};

struct ad74416h_emul_data {
	uint16_t regs[256];
	uint16_t readback;
	uint32_t adc_codes[8];
	/* Bit n: adc_codes[n] overrides the analog front end */
	uint8_t adc_override;
	const struct ad74416h_emul_afe_api *afe;
	void *afe_ctx;
	bool bus_in_off;
	bool bus_out_off;
	/* Device address set by the AD0 and AD1 pins */
	uint8_t dev_addr;
	/* ALERT and ADC_RDY not connected: the pins idle inactive */
	bool alert_pin_off;
	bool adc_rdy_pin_off;
	bool timing;
	/* The ADC ran a sequence since it was last idle or powered down */
	bool adc_running;
	struct k_mutex lock;
	struct k_work_delayable adc_work;
	/* SPI watchdog, restarted by every valid frame (data sheet Table 37) */
	struct k_work_delayable wdt_work;
	const struct emul *target;
	struct ad74416h_emul_slew slew[NUM_CH];
	bool adc_hang;
	bool cal_mem_fault;
	uint16_t last_key;
	uint16_t last_bcast_key;
	uint8_t gpi;
	uint32_t din_counter[NUM_CH];
	uint8_t seq_count;
	int64_t func_time[NUM_CH];
	struct ad74416h_emul_stats stats;
};

/* Channel register: returns the channel, or -1, and the base register */
static int ch_reg(uint8_t reg, uint8_t *base)
{
	if (reg < AD74416H_REG_CH_FUNC_SETUP(0) || reg > AD74416H_REG_DAC_ACTIVE(NUM_CH - 1)) {
		return -1;
	}

	*base = AD74416H_REG_CH_FUNC_SETUP(0) + (reg - 1) % 12;
	return (reg - 1) / 12;
}

static int hart_reg(uint8_t reg, uint8_t *base)
{
	if (reg < AD74416H_REG_HART_ALERT_STATUS(0) ||
	    reg > AD74416H_REG_HART_CH_RESET(NUM_CH - 1)) {
		return -1;
	}

	*base = AD74416H_REG_HART_ALERT_STATUS(0) + (reg & 0xF);
	return (reg - AD74416H_REG_HART_ALERT_STATUS(0)) / 16;
}

static void hart_defaults(struct ad74416h_emul_data *data, int ch)
{
	uint16_t *r = data->regs;

	for (int i = 0; i < 16; i++) {
		r[AD74416H_REG_HART_ALERT_STATUS(ch) + i] = 0;
	}
	r[AD74416H_REG_HART_ALERT_STATUS(ch)] = 0x0020;
	r[AD74416H_REG_HART_FCR(ch)] = 0x08C1;
	r[AD74416H_REG_HART_ALERT_MASK(ch)] = 0x1EFF;
	r[AD74416H_REG_HART_CONFIG(ch)] = 0x0C30;
	r[AD74416H_REG_HART_TX_PREM(ch)] = 0x0005;
}

static void reset_defaults(struct ad74416h_emul_data *data)
{
	uint16_t *r = data->regs;

	memset(r, 0, sizeof(data->regs));
	for (int ch = 0; ch < NUM_CH; ch++) {
		r[AD74416H_REG_ADC_CONFIG(ch)] = 0x0100;
		r[AD74416H_REG_DIN_CONFIG0(ch)] = 0x000B;
		r[AD74416H_REG_DIN_CONFIG1(ch)] = 0x0049;
		r[AD74416H_REG_OUTPUT_CONFIG(ch)] = 0x0100;
		r[AD74416H_REG_RTD_CONFIG(ch)] = 0x0001;
		r[AD74416H_REG_DO_EXT_CONFIG(ch)] = 0x1700;
		hart_defaults(data, ch);
		data->din_counter[ch] = 0;
		data->func_time[ch] = INT64_MIN / 2;
	}
	for (int i = 0; i < AD74416H_NUM_GPIOS; i++) {
		r[AD74416H_REG_GPIO_CONFIG(i)] = 0x0008;
	}
	r[AD74416H_REG_WDT_CONFIG] = 0x0009;
	r[AD74416H_REG_ALERT_STATUS] = AD74416H_ALERT_RESET_OCCURRED;
	r[AD74416H_REG_BURST_READ_SEL] = 0xFFFF;
	r[AD74416H_REG_GENERIC_ID] = AD74416H_GENERIC_ID_VALUE;
	r[AD74416H_REG_SILICON_REV] = 0x0002;
	r[AD74416H_REG_SILICON_ID0] = 0x0055;
	r[AD74416H_REG_SILICON_ID1] = 0x0ABC;
	if (data->cal_mem_fault) {
		r[AD74416H_REG_SUPPLY_ALERT_STATUS] = AD74416H_SUPPLY_CAL_MEM_ERR;
	}
	data->readback = 0;
	data->seq_count = 0;
}

/* Recompute the summary bits of ALERT_STATUS and drive the pins */
static void alerts_update(const struct emul *target)
{
	const struct ad74416h_emul_cfg *cfg = target->cfg;
	struct ad74416h_emul_data *data = target->data;
	uint16_t *r = data->regs;
	uint16_t alert = r[AD74416H_REG_ALERT_STATUS] &
			 (AD74416H_ALERT_ADC_ERR | AD74416H_ALERT_TEMP | AD74416H_ALERT_SPI_ERR |
			  AD74416H_ALERT_RESET_OCCURRED);
	uint16_t hart_relevant =
		AD74416H_HART_ALERT_W1C | AD74416H_HART_TX_FIFO_ALERT | AD74416H_HART_RX_FIFO_ALERT;

	for (int ch = 0; ch < NUM_CH; ch++) {
		if ((r[AD74416H_REG_CHANNEL_ALERT_STATUS(ch)] &
		     ~r[AD74416H_REG_CHANNEL_ALERT_MASK(ch)] & AD74416H_CH_ALERT_ALL) != 0) {
			alert |= AD74416H_ALERT_CHANNEL(ch);
		}
		if ((r[AD74416H_REG_HART_ALERT_STATUS(ch)] & ~r[AD74416H_REG_HART_ALERT_MASK(ch)] &
		     hart_relevant) != 0) {
			alert |= AD74416H_ALERT_HART(ch);
		}
	}
	if ((r[AD74416H_REG_SUPPLY_ALERT_STATUS] & ~r[AD74416H_REG_SUPPLY_ALERT_MASK] &
	     AD74416H_SUPPLY_ALL) != 0) {
		alert |= AD74416H_ALERT_SUPPLY_ERR;
	}

	r[AD74416H_REG_ALERT_STATUS] = alert;

	if (cfg->alert_gpio.port != NULL) {
		/* RESET_OCCURRED has no mask bit */
		bool active = !data->alert_pin_off &&
			      ((alert & ~r[AD74416H_REG_ALERT_MASK]) != 0 ||
			       (alert & AD74416H_ALERT_RESET_OCCURRED) != 0);
		bool active_low = (cfg->alert_gpio.dt_flags & GPIO_ACTIVE_LOW) != 0;

		(void)gpio_emul_input_set(cfg->alert_gpio.port, cfg->alert_gpio.pin,
					  active != active_low);
	}
}

static void adc_rdy_set(const struct emul *target, bool active)
{
	const struct ad74416h_emul_cfg *cfg = target->cfg;
	const struct ad74416h_emul_data *data = target->data;

	active = active && !data->adc_rdy_pin_off;

	if (cfg->adc_rdy_gpio.port != NULL) {
		bool active_low = (cfg->adc_rdy_gpio.dt_flags & GPIO_ACTIVE_LOW) != 0;

		(void)gpio_emul_input_set(cfg->adc_rdy_gpio.port, cfg->adc_rdy_gpio.pin,
					  active != active_low);
	}
}

static void drive_fill(const struct ad74416h_emul_data *data, int ch,
		       struct ad74416h_emul_drive *drive)
{
	const uint16_t *r = data->regs;
	uint16_t out = r[AD74416H_REG_OUTPUT_CONFIG(ch)];

	drive->func = FIELD_GET(AD74416H_CH_FUNC, r[AD74416H_REG_CH_FUNC_SETUP(ch)]);
	drive->bipolar = (out & AD74416H_OUT_VOUT_RANGE) != 0;
	drive->i_limit_8ma = (out & AD74416H_OUT_I_LIMIT) != 0;
	drive->dac_active = r[AD74416H_REG_DAC_ACTIVE(ch)];
	drive->vout_uv = 0;
	drive->iout_ua = 0;

	switch (drive->func) {
	case AD74416H_CH_FUNC_VOUT:
		drive->vout_uv = ad74416h_dac_code_to_uv(drive->bipolar, drive->dac_active);
		break;
	case AD74416H_CH_FUNC_IOUT:
	case AD74416H_CH_FUNC_IOUT_HART:
		drive->iout_ua = ad74416h_dac_code_to_ua(drive->dac_active);
		break;
	default:
		break;
	}
}

/* Tell the front end that a channel's drive may have changed */
static void drive_notify(struct ad74416h_emul_data *data, int ch)
{
	struct ad74416h_emul_drive drive;

	if (data->afe == NULL || data->afe->drive_changed == NULL) {
		return;
	}

	drive_fill(data, ch, &drive);
	data->afe->drive_changed(data->afe_ctx, ch, &drive);
}

static void drive_notify_all(struct ad74416h_emul_data *data)
{
	for (int ch = 0; ch < NUM_CH; ch++) {
		drive_notify(data, ch);
	}
}

/* Tell the front end about a GPIO pin's output */
static void gpio_notify(struct ad74416h_emul_data *data, int pin)
{
	uint16_t g = data->regs[AD74416H_REG_GPIO_CONFIG(pin)];
	bool driven = FIELD_GET(AD74416H_GPIO_SELECT, g) == AD74416H_GPIO_SEL_GPO;

	if (data->afe == NULL || data->afe->gpio_changed == NULL) {
		return;
	}

	data->afe->gpio_changed(data->afe_ctx, pin, driven && (g & AD74416H_GPIO_GPO_DATA) != 0,
				driven);
}

static void gpio_notify_all(struct ad74416h_emul_data *data)
{
	for (int pin = 0; pin < AD74416H_NUM_GPIOS; pin++) {
		gpio_notify(data, pin);
	}
}

/* Software, broadcast, hardware or power-on reset */
static void device_reset(struct ad74416h_emul_data *data)
{
	(void)k_work_cancel_delayable(&data->adc_work);
	(void)k_work_cancel_delayable(&data->wdt_work);
	for (int ch = 0; ch < NUM_CH; ch++) {
		(void)k_work_cancel_delayable(&data->slew[ch].work);
	}
	data->adc_running = false;
	reset_defaults(data);
	data->stats.resets++;
	drive_notify_all(data);
	gpio_notify_all(data);
}

/* SPI watchdog timeout for WDT_TIMEOUT, data sheet Table 37 */
static uint32_t wdt_timeout_ms(uint16_t wdt_config)
{
	static const uint16_t ms[] = {1, 5, 10, 25, 50, 100, 250, 500, 750, 1000, 2000};
	uint8_t code = FIELD_GET(AD74416H_WDT_TIMEOUT, wdt_config);

	/* Other codes select 1000 ms */
	return code < ARRAY_SIZE(ms) ? ms[code] : 1000;
}

/* A valid frame restarts the watchdog; a disabled watchdog stops */
static void wdt_kick(struct ad74416h_emul_data *data)
{
	uint16_t wdt_config = data->regs[AD74416H_REG_WDT_CONFIG];

	if ((wdt_config & AD74416H_WDT_EN) != 0) {
		(void)k_work_reschedule_for_queue(&ad74416h_emul_wq, &data->wdt_work,
						  K_MSEC(wdt_timeout_ms(wdt_config)));
	} else {
		(void)k_work_cancel_delayable(&data->wdt_work);
	}
}

/* No valid frame within the timeout: the device resets and flags RESET_OCCURRED */
static void wdt_work_handler(struct k_work *work)
{
	struct k_work_delayable *dwork = k_work_delayable_from_work(work);
	struct ad74416h_emul_data *data = CONTAINER_OF(dwork, struct ad74416h_emul_data, wdt_work);

	k_mutex_lock(&data->lock, K_FOREVER);
	device_reset(data);
	data->stats.wdt_resets++;
	alerts_update(data->target);
	k_mutex_unlock(&data->lock);
}

/* Voltage the ADC mux selects, in nanovolts (data sheet Table 23) */
static int64_t mux_nv(const struct ad74416h_emul_pins *pins, uint8_t mux)
{
	switch (mux) {
	case AD74416H_ADC_MUX_LF_TO_AGND:
		return pins->senself_nv;
	case AD74416H_ADC_MUX_HF_TO_LF:
		return pins->sensehf_nv - pins->senself_nv;
	case AD74416H_ADC_MUX_VSENSEN_TO_AGND:
		return pins->vsensen_nv;
	case AD74416H_ADC_MUX_LF_TO_VSENSEN:
		return pins->senself_nv - pins->vsensen_nv;
	default:
		/* AGND to AGND */
		return 0;
	}
}

/* Code for a channel conversion */
static uint32_t adc_channel_code(struct ad74416h_emul_data *data, int ch)
{
	uint16_t cfg = data->regs[AD74416H_REG_ADC_CONFIG(ch)];
	struct ad74416h_emul_drive drive;
	struct ad74416h_emul_pins pins;

	if ((data->adc_override & BIT(ch)) != 0 || data->afe == NULL ||
	    data->afe->pins_get == NULL) {
		return data->adc_codes[ch];
	}

	drive_fill(data, ch, &drive);
	if (data->afe->pins_get(data->afe_ctx, ch, &drive, &pins) < 0) {
		return data->adc_codes[ch];
	}

	return ad74416h_adc_nv_to_code(FIELD_GET(AD74416H_ADC_CONV_RANGE, cfg),
				       mux_nv(&pins, FIELD_GET(AD74416H_ADC_CONV_MUX, cfg)));
}

/* Code for a diagnostic slot */
static uint16_t adc_diag_code(struct ad74416h_emul_data *data, int slot)
{
	const uint16_t *r = data->regs;
	uint8_t diag = (r[AD74416H_REG_DIAG_ASSIGN] >> (4 * slot)) & 0xF;
	int32_t aux = 0;
	int64_t value;

	if ((data->adc_override & BIT(4 + slot)) != 0 || data->afe == NULL ||
	    data->afe->diag_get == NULL) {
		return data->adc_codes[4 + slot] & 0xFFFF;
	}

	if (data->afe->diag_get(data->afe_ctx, diag, slot, &value) < 0) {
		return data->adc_codes[4 + slot] & 0xFFFF;
	}

	if (diag == AD74416H_DIAG_VSENSEP) {
		int64_t avdd_hi;

		/* The VSENSEP scale depends on DIN_THRESH_MODE (Table 30) */
		if ((r[AD74416H_REG_DIN_CONFIG1(slot)] & AD74416H_DIN_THRESH_MODE) != 0) {
			aux = INT32_MIN;
		} else if (data->afe->diag_get(data->afe_ctx, AD74416H_DIAG_AVDD_HI, slot,
					       &avdd_hi) == 0) {
			aux = CLAMP(avdd_hi, 0, INT32_MAX);
		}
	}

	return ad74416h_diag_value_to_code(diag, value, aux);
}

static void func_defaults(struct ad74416h_emul_data *data, int ch, uint8_t func)
{
	uint16_t *r = data->regs;
	uint8_t mux = AD74416H_ADC_MUX_LF_TO_AGND;
	uint8_t range = AD74416H_ADC_RANGE_0_12V;
	bool comparator = false;
	bool invert = false;
	uint8_t avdd = AD74416H_AVDD_HI;

	switch (func) {
	case AD74416H_CH_FUNC_VOUT:
		mux = AD74416H_ADC_MUX_HF_TO_LF;
		range = AD74416H_ADC_RANGE_PM_312MV;
		break;
	case AD74416H_CH_FUNC_IOUT:
	case AD74416H_CH_FUNC_IOUT_HART:
		avdd = AD74416H_AVDD_TRACK;
		break;
	case AD74416H_CH_FUNC_IIN_EXT_PWR:
	case AD74416H_CH_FUNC_IIN_EXT_PWR_HART:
		mux = AD74416H_ADC_MUX_HF_TO_LF;
		range = AD74416H_ADC_RANGE_NEG_312MV_0;
		comparator = true;
		break;
	case AD74416H_CH_FUNC_IIN_LOOP_PWR:
	case AD74416H_CH_FUNC_IIN_LOOP_PWR_HART:
		mux = AD74416H_ADC_MUX_HF_TO_LF;
		range = AD74416H_ADC_RANGE_0_312MV;
		comparator = true;
		invert = true;
		break;
	case AD74416H_CH_FUNC_RES_MEAS:
		mux = AD74416H_ADC_MUX_LF_TO_VSENSEN;
		range = AD74416H_ADC_RANGE_0_625MV;
		break;
	case AD74416H_CH_FUNC_DIN_LOGIC:
	case AD74416H_CH_FUNC_DIN_LOOP:
		comparator = true;
		break;
	default:
		break;
	}

	r[AD74416H_REG_ADC_CONFIG(ch)] = (r[AD74416H_REG_ADC_CONFIG(ch)] & AD74416H_ADC_CONV_RATE) |
					 FIELD_PREP(AD74416H_ADC_CONV_RANGE, range) |
					 FIELD_PREP(AD74416H_ADC_CONV_MUX, mux);
	r[AD74416H_REG_DIN_CONFIG0(ch)] =
		(r[AD74416H_REG_DIN_CONFIG0(ch)] &
		 ~(AD74416H_DIN_COMPARATOR_EN | AD74416H_DIN_INV_COMP_OUT | AD74416H_DIN_SINK)) |
		FIELD_PREP(AD74416H_DIN_COMPARATOR_EN, comparator) |
		FIELD_PREP(AD74416H_DIN_INV_COMP_OUT, invert);
	r[AD74416H_REG_DIN_CONFIG1(ch)] =
		(r[AD74416H_REG_DIN_CONFIG1(ch)] &
		 ~(AD74416H_DIN_COMP_THRESH | AD74416H_DIN_THRESH_MODE)) |
		FIELD_PREP(AD74416H_DIN_COMP_THRESH, comparator ? 0x49 : 0);
	r[AD74416H_REG_OUTPUT_CONFIG(ch)] =
		(r[AD74416H_REG_OUTPUT_CONFIG(ch)] & ~AD74416H_OUT_AVDD_SELECT) |
		FIELD_PREP(AD74416H_OUT_AVDD_SELECT, avdd);
	r[AD74416H_REG_RTD_CONFIG(ch)] = AD74416H_RTD_CURRENT;
}

static void ch_func_write(struct ad74416h_emul_data *data, int ch, uint16_t val)
{
	uint16_t *r = data->regs;
	uint8_t old = FIELD_GET(AD74416H_CH_FUNC, r[AD74416H_REG_CH_FUNC_SETUP(ch)]);
	uint8_t func = FIELD_GET(AD74416H_CH_FUNC, val);
	int64_t now = k_ticks_to_us_floor64(k_uptime_ticks());
	uint32_t min_us = old == AD74416H_CH_FUNC_IOUT_HART ? AD74416H_CH_INIT_TIME_HART_US
							    : AD74416H_CH_INIT_TIME_US;
	struct ad74416h_emul_stats *s = &data->stats;

	if (func == 0x6 || func > AD74416H_CH_FUNC_IIN_LOOP_PWR_HART) {
		func = AD74416H_CH_FUNC_HIGH_IMP;
	}

	if (old != AD74416H_CH_FUNC_HIGH_IMP && func != AD74416H_CH_FUNC_HIGH_IMP && old != func) {
		LOG_WRN("Ch %d: function %u -> %u without high impedance", ch, old, func);
		s->violations++;
	}
	if (old != func && now - data->func_time[ch] < min_us) {
		LOG_WRN("Ch %d: function %u held %lld us", ch, old, now - data->func_time[ch]);
		s->violations++;
	}

	if (s->func_history_len[ch] < AD74416H_EMUL_FUNC_HISTORY) {
		s->func_history[ch][s->func_history_len[ch]++] = func;
	}

	data->func_time[ch] = now;
	r[AD74416H_REG_CH_FUNC_SETUP(ch)] = func;
	func_defaults(data, ch, func);
}

/* Conversion time components in microseconds (data sheet Table 26 and Table 27) */
struct conv_time {
	uint32_t pipeline_us;
	uint32_t conv_us;
	uint32_t switch_us;
};

#define ADC_POWER_UP_US 100
#define SPI_TRANSFER_US 3

static const struct conv_time ch_conv_times[16] = {
	[0x0] = {5000, 100000, 5024}, [0x1] = {67, 50000, 100},  [0x3] = {2574, 50000, 2519},
	[0x4] = {1000, 5000, 950},    [0x6] = {386, 4583, 331},  [0x8] = {67, 833, 13},
	[0x9] = {124, 833, 69},       [0xC] = {68, 208, 13},     [0xD] = {40, 104, 13},
};

static const struct conv_time diag_conv_times[8] = {
	[0x0] = {67, 50000, 100}, [0x1] = {1740, 48330, 1685}, [0x2] = {124, 833, 69},
	[0x3] = {68, 208, 13},    [0x4] = {40, 104, 13},       [0x5] = {40, 52, 13},
};

/* Reserved channel rates are treated as 20 SPS, reserved diagnostic rates are 20 SPS */
static const struct conv_time *ch_conv_time(const struct ad74416h_emul_data *data, int ch)
{
	uint8_t rate = FIELD_GET(AD74416H_ADC_CONV_RATE, data->regs[AD74416H_REG_ADC_CONFIG(ch)]);

	return ch_conv_times[rate].conv_us != 0 ? &ch_conv_times[rate] : &ch_conv_times[0x1];
}

static const struct conv_time *diag_conv_time(uint16_t ctrl)
{
	uint8_t rate = FIELD_GET(AD74416H_CONV_RATE_DIAG, ctrl);

	return diag_conv_times[rate].conv_us != 0 ? &diag_conv_times[rate] : &diag_conv_times[0];
}

/* Time from the start of a sequence to its results, in microseconds */
static uint32_t sequence_us(const struct ad74416h_emul_data *data, uint16_t ctrl, bool first)
{
	uint32_t us = 0;
	bool any = false;

	for (int i = 0; i < NUM_CH + AD74416H_NUM_DIAGS; i++) {
		const struct conv_time *t;

		if (i < NUM_CH) {
			if ((ctrl & AD74416H_CONV_CH_EN(i)) == 0) {
				continue;
			}
			t = ch_conv_time(data, i);
		} else {
			if ((ctrl & AD74416H_CONV_DIAG_EN(i - NUM_CH)) == 0) {
				continue;
			}
			t = diag_conv_time(ctrl);
		}

		if (!any && first) {
			us += ADC_POWER_UP_US + SPI_TRANSFER_US + t->pipeline_us;
		} else {
			us += t->switch_us;
		}
		us += t->conv_us;
		any = true;
	}

	return us;
}

/* Fill the result registers of the enabled channels and diagnostics */
static void adc_results_fill(struct ad74416h_emul_data *data, uint16_t ctrl)
{
	uint16_t *r = data->regs;

	data->seq_count = (data->seq_count + 1) & 0x3;

	for (int ch = 0; ch < NUM_CH; ch++) {
		uint16_t cfg = r[AD74416H_REG_ADC_CONFIG(ch)];
		uint32_t code;

		if ((ctrl & AD74416H_CONV_CH_EN(ch)) == 0) {
			continue;
		}
		code = adc_channel_code(data, ch);
		r[AD74416H_REG_ADC_RESULT_UPR(ch)] =
			FIELD_PREP(AD74416H_RES_CONV_RES_MUX,
				   FIELD_GET(AD74416H_ADC_CONV_MUX, cfg)) |
			FIELD_PREP(AD74416H_RES_CONV_RES_RANGE,
				   FIELD_GET(AD74416H_ADC_CONV_RANGE, cfg)) |
			FIELD_PREP(AD74416H_RES_CONV_SEQ_COUNT, data->seq_count) |
			FIELD_PREP(AD74416H_RES_CONV_RES_UPR, code >> 16);
		r[AD74416H_REG_ADC_RESULT(ch)] = code & 0xFFFF;
	}
	for (int d = 0; d < AD74416H_NUM_DIAGS; d++) {
		if ((ctrl & AD74416H_CONV_DIAG_EN(d)) != 0) {
			r[AD74416H_REG_ADC_DIAG_RESULT(d)] = adc_diag_code(data, d);
		}
	}
}

/* End of a timed sequence */
static void adc_work_handler(struct k_work *work)
{
	struct k_work_delayable *dwork = k_work_delayable_from_work(work);
	struct ad74416h_emul_data *data = CONTAINER_OF(dwork, struct ad74416h_emul_data, adc_work);
	const struct emul *target = data->target;
	uint16_t *r = data->regs;
	uint16_t ctrl;

	k_mutex_lock(&data->lock, K_FOREVER);

	ctrl = r[AD74416H_REG_ADC_CONV_CTRL];
	adc_results_fill(data, ctrl);
	r[AD74416H_REG_LIVE_STATUS] |= AD74416H_LIVE_ADC_DATA_RDY;

	/* ADC_RDY makes an active edge for each sequence */
	adc_rdy_set(target, false);
	adc_rdy_set(target, true);

	if (FIELD_GET(AD74416H_CONV_SEQ, ctrl) == AD74416H_CONV_SEQ_CONTINUOUS) {
		k_work_schedule_for_queue(&ad74416h_emul_wq, &data->adc_work,
					  K_USEC(sequence_us(data, ctrl, false)));
	} else {
		r[AD74416H_REG_LIVE_STATUS] &= ~AD74416H_LIVE_ADC_BUSY;
	}

	k_mutex_unlock(&data->lock);
}

static void adc_sequence(const struct emul *target, uint16_t ctrl)
{
	struct ad74416h_emul_data *data = target->data;
	uint16_t *r = data->regs;
	uint8_t seq = FIELD_GET(AD74416H_CONV_SEQ, ctrl);

	adc_rdy_set(target, false);
	r[AD74416H_REG_LIVE_STATUS] &= ~(AD74416H_LIVE_ADC_DATA_RDY | AD74416H_LIVE_ADC_BUSY);
	(void)k_work_cancel_delayable(&data->adc_work);

	if (seq != AD74416H_CONV_SEQ_SINGLE && seq != AD74416H_CONV_SEQ_CONTINUOUS) {
		data->adc_running = false;
		return;
	}

	if (data->adc_hang) {
		r[AD74416H_REG_LIVE_STATUS] |= AD74416H_LIVE_ADC_BUSY;
		return;
	}

	if (data->timing) {
		r[AD74416H_REG_LIVE_STATUS] |= AD74416H_LIVE_ADC_BUSY;
		k_work_reschedule_for_queue(&ad74416h_emul_wq, &data->adc_work,
					    K_USEC(sequence_us(data, ctrl, !data->adc_running)));
		data->adc_running = true;
		return;
	}

	adc_results_fill(data, ctrl);
	r[AD74416H_REG_LIVE_STATUS] |= AD74416H_LIVE_ADC_DATA_RDY;
	adc_rdy_set(target, true);
}

/* Linear slew step sizes in codes and update periods in ns (data sheet Table 32) */
static const uint16_t slew_step_codes[] = {512, 960, 4000, 14560};
static const uint32_t slew_period_ns[] = {208333, 13021, 6510, 4340};

static int64_t now_ns(void)
{
	return k_ticks_to_ns_floor64(k_uptime_ticks());
}

/* Step DAC_ACTIVE toward DAC_CODE for the time since the last step */
static void slew_work_handler(struct k_work *work)
{
	struct k_work_delayable *dwork = k_work_delayable_from_work(work);
	struct ad74416h_emul_slew *slew = CONTAINER_OF(dwork, struct ad74416h_emul_slew, work);
	struct ad74416h_emul_data *data = slew->target->data;
	uint16_t *r = data->regs;
	uint8_t ch = slew->ch;
	uint16_t out;
	int64_t now;
	int64_t steps;
	int32_t active;
	int32_t target_code;
	int32_t step;

	k_mutex_lock(&data->lock, K_FOREVER);

	out = r[AD74416H_REG_OUTPUT_CONFIG(ch)];
	if (FIELD_GET(AD74416H_OUT_SLEW_EN, out) != AD74416H_SLEW_LINEAR) {
		/* Slew disabled while slewing: DAC_ACTIVE stays where it is */
		goto out;
	}

	now = now_ns();
	steps = (now - slew->last_ns) / slew_period_ns[FIELD_GET(AD74416H_OUT_SLEW_LIN_RATE, out)];
	if (steps > 0) {
		active = r[AD74416H_REG_DAC_ACTIVE(ch)];
		target_code = r[AD74416H_REG_DAC_CODE(ch)];
		step = MIN(steps * slew_step_codes[FIELD_GET(AD74416H_OUT_SLEW_LIN_STEP, out)],
			   UINT16_MAX);
		active = target_code > active ? MIN(active + step, target_code)
					      : MAX(active - step, target_code);
		r[AD74416H_REG_DAC_ACTIVE(ch)] = active;
		slew->last_ns += steps * slew_period_ns[FIELD_GET(AD74416H_OUT_SLEW_LIN_RATE, out)];
		drive_notify(data, ch);
	}

	if (r[AD74416H_REG_DAC_ACTIVE(ch)] != r[AD74416H_REG_DAC_CODE(ch)]) {
		k_work_schedule_for_queue(
			&ad74416h_emul_wq, &slew->work,
			K_NSEC(slew_period_ns[FIELD_GET(AD74416H_OUT_SLEW_LIN_RATE, out)]));
	}

out:
	k_mutex_unlock(&data->lock);
}

static void slew_start(struct ad74416h_emul_data *data, int ch)
{
	struct ad74416h_emul_slew *slew = &data->slew[ch];
	uint16_t out = data->regs[AD74416H_REG_OUTPUT_CONFIG(ch)];

	slew->last_ns = now_ns();
	k_work_reschedule_for_queue(
		&ad74416h_emul_wq, &slew->work,
		K_NSEC(slew_period_ns[FIELD_GET(AD74416H_OUT_SLEW_LIN_RATE, out)]));
}

static void hart_write(struct ad74416h_emul_data *data, int ch, uint8_t base, uint16_t val)
{
	uint16_t *r = data->regs;
	uint8_t reg = base + 16 * ch;

	switch (base) {
	case AD74416H_REG_HART_ALERT_STATUS(0):
		r[reg] &= ~(val & AD74416H_HART_ALERT_W1C);
		break;
	case AD74416H_REG_HART_FCR(0):
		r[reg] = val & (AD74416H_HART_TFTRIG | AD74416H_HART_RFTRIG | AD74416H_HART_FIFOEN);
		break;
	case AD74416H_REG_HART_MCR(0):
		r[reg] = val & AD74416H_HART_RTS;
		break;
	case AD74416H_REG_HART_CH_RESET(0):
		if ((val & AD74416H_HART_HRST) != 0) {
			hart_defaults(data, ch);
		}
		r[reg] = val & AD74416H_HART_HRST;
		break;
	case AD74416H_REG_HART_ALERT_MASK(0):
	case AD74416H_REG_HART_CONFIG(0):
	case AD74416H_REG_HART_TX_PREM(0):
		r[reg] = val;
		break;
	default:
		/* HART_RX, HART_RFC, HART_TFC, HART_EVDET are read only */
		break;
	}
}

static void reg_write(const struct emul *target, uint8_t reg, uint16_t val)
{
	struct ad74416h_emul_data *data = target->data;
	uint16_t *r = data->regs;
	uint8_t base;
	int ch;

	if (reg != AD74416H_REG_CMD_KEY) {
		data->last_key = 0;
	}
	if (reg != AD74416H_REG_BROADCAST_CMD_KEY) {
		data->last_bcast_key = 0;
	}

	ch = ch_reg(reg, &base);
	if (ch >= 0) {
		switch (base) {
		case AD74416H_REG_CH_FUNC_SETUP(0):
			ch_func_write(data, ch, val);
			drive_notify(data, ch);
			break;
		case AD74416H_REG_OUTPUT_CONFIG(0): {
			uint16_t keep_hiz = AD74416H_OUT_VOUT_RANGE | AD74416H_OUT_VIOUT_DRV_EN_DLY;

			if (FIELD_GET(AD74416H_CH_FUNC, r[AD74416H_REG_CH_FUNC_SETUP(ch)]) !=
				    AD74416H_CH_FUNC_HIGH_IMP &&
			    ((r[reg] ^ val) & keep_hiz) != 0) {
				data->stats.violations++;
				r[AD74416H_REG_CHANNEL_ALERT_STATUS(ch)] |=
					AD74416H_CH_ALERT_VIOUT_SHUTDOWN;
			}
			r[reg] = (val & ~AD74416H_OUT_HART_COMPL_SETTLED) |
				 (r[reg] & AD74416H_OUT_HART_COMPL_SETTLED);
			drive_notify(data, ch);
			break;
		}
		case AD74416H_REG_DAC_CODE(0): {
			uint16_t out = r[AD74416H_REG_OUTPUT_CONFIG(ch)];

			r[reg] = val;
			if ((out & AD74416H_OUT_WAIT_LDAC_CMD) != 0) {
				break;
			}
			if (FIELD_GET(AD74416H_OUT_SLEW_EN, out) != AD74416H_SLEW_LINEAR) {
				r[AD74416H_REG_DAC_ACTIVE(ch)] = val;
				drive_notify(data, ch);
			} else if (data->timing) {
				slew_start(data, ch);
			}
			/* Otherwise ad74416h_emul_dac_settle() completes linear slewing */
			break;
		}
		case AD74416H_REG_DAC_ACTIVE(0):
			break;
		case AD74416H_REG_DO_EXT_CONFIG(0):
			r[reg] = val & GENMASK(12, 0);
			break;
		default:
			r[reg] = val;
			break;
		}
		return;
	}

	ch = hart_reg(reg, &base);
	if (ch >= 0) {
		hart_write(data, ch, base, val);
		return;
	}

	switch (reg) {
	case AD74416H_REG_GPIO_CONFIG(0)... AD74416H_REG_GPIO_CONFIG(5):
		r[reg] = (val & ~AD74416H_GPIO_GPI_DATA) | (r[reg] & AD74416H_GPIO_GPI_DATA);
		gpio_notify(data, reg - AD74416H_REG_GPIO_CONFIG(0));
		break;
	case AD74416H_REG_ADC_CONV_CTRL:
		r[reg] = val & GENMASK(13, 0);
		adc_sequence(target, val);
		break;
	case AD74416H_REG_PWR_OPTIM_CONFIG:
	case AD74416H_REG_DIAG_ASSIGN:
	case AD74416H_REG_WDT_CONFIG:
	case AD74416H_REG_ALERT_MASK:
	case AD74416H_REG_SUPPLY_ALERT_MASK:
	case AD74416H_REG_CHANNEL_ALERT_MASK(0)... AD74416H_REG_CHANNEL_ALERT_MASK(3):
	case AD74416H_REG_BURST_READ_SEL:
	case AD74416H_REG_THERM_RST:
	case AD74416H_REG_SCRATCH(0)... AD74416H_REG_SCRATCH(3):
	case AD74416H_REG_HART_GPIO_IF_CONFIG:
	case AD74416H_REG_HART_GPIO_MON_CONFIG(0)... AD74416H_REG_HART_GPIO_MON_CONFIG(3):
		r[reg] = val;
		break;
	case AD74416H_REG_ALERT_STATUS:
		r[reg] &=
			~(val & (AD74416H_ALERT_ADC_ERR | AD74416H_ALERT_TEMP |
				 AD74416H_ALERT_SPI_ERR | BIT(1) | AD74416H_ALERT_RESET_OCCURRED));
		break;
	case AD74416H_REG_SUPPLY_ALERT_STATUS:
		r[reg] &= ~(val & AD74416H_SUPPLY_ALL);
		if (data->cal_mem_fault) {
			r[reg] |= AD74416H_SUPPLY_CAL_MEM_ERR;
		}
		break;
	case AD74416H_REG_CHANNEL_ALERT_STATUS(0)... AD74416H_REG_CHANNEL_ALERT_STATUS(3):
		r[reg] &= ~(val & AD74416H_CH_ALERT_ALL);
		break;
	case AD74416H_REG_READ_SELECT:
		data->readback = val & AD74416H_READBACK_ADDR;
		r[reg] = data->readback;
		break;
	case AD74416H_REG_CMD_KEY:
		if (data->last_key == AD74416H_CMD_SW_RESET_KEY1 &&
		    val == AD74416H_CMD_SW_RESET_KEY2) {
			device_reset(data);
		} else if (val == AD74416H_CMD_DAC_UPDATE) {
			for (int c = 0; c < NUM_CH; c++) {
				r[AD74416H_REG_DAC_ACTIVE(c)] = r[AD74416H_REG_DAC_CODE(c)];
			}
			drive_notify_all(data);
		}
		data->last_key = val;
		break;
	case AD74416H_REG_BROADCAST_CMD_KEY:
		if (data->last_bcast_key == AD74416H_BCAST_SW_RESET_KEY1 &&
		    val == AD74416H_BCAST_SW_RESET_KEY2) {
			device_reset(data);
		}
		data->last_bcast_key = val;
		break;
	default:
		/* Read only or unused */
		break;
	}
}

/* Value of the read-back register, with read side effects */
static uint16_t reg_read(struct ad74416h_emul_data *data, uint16_t addr)
{
	uint16_t *r = data->regs;

	if (addr > UINT8_MAX) {
		return 0;
	}

	if (addr >= AD74416H_REG_DIN_COUNTER_UPR(0) &&
	    addr <= AD74416H_REG_DIN_COUNTER(NUM_CH - 1)) {
		uint32_t count = data->din_counter[(addr - AD74416H_REG_DIN_COUNTER_UPR(0)) / 2];

		return (addr & 1) != 0 ? count >> 16 : count & 0xFFFF;
	}

	/* Reading results clears ADC_DATA_RDY */
	if (addr >= AD74416H_REG_ADC_RESULT_UPR(0) &&
	    addr <= AD74416H_REG_ADC_DIAG_RESULT(AD74416H_NUM_DIAGS - 1)) {
		r[AD74416H_REG_LIVE_STATUS] &= ~AD74416H_LIVE_ADC_DATA_RDY;
	}

	return r[addr];
}

static int ad74416h_emul_io(const struct emul *target, const struct spi_config *config,
			    const struct spi_buf_set *tx_bufs, const struct spi_buf_set *rx_bufs)
{
	struct ad74416h_emul_data *data = target->data;
	uint8_t tx[FRAME_LEN];
	uint8_t rx[FRAME_LEN];
	size_t len = 0;
	uint16_t rb_val;

	ARG_UNUSED(config);

	if (tx_bufs == NULL) {
		return -EINVAL;
	}

	if (data->bus_out_off && rx_bufs != NULL) {
		/* MISO floats: the host reads zeros */
		for (size_t i = 0; i < rx_bufs->count; i++) {
			if (rx_bufs->buffers[i].buf != NULL) {
				memset(rx_bufs->buffers[i].buf, 0, rx_bufs->buffers[i].len);
			}
		}
	}

	if (data->bus_in_off) {
		/* The device sees no clocks */
		return 0;
	}

	for (size_t i = 0; i < tx_bufs->count; i++) {
		const struct spi_buf *b = &tx_bufs->buffers[i];

		if (len + b->len > FRAME_LEN) {
			len = SIZE_MAX;
			break;
		}
		memcpy(&tx[len], b->buf, b->len);
		len += b->len;
	}

	if (len != FRAME_LEN) {
		/* Not 40 clocks: ignored and flagged */
		data->stats.bad_frames++;
		data->regs[AD74416H_REG_ALERT_STATUS] |= AD74416H_ALERT_SPI_ERR;
		alerts_update(target);
		return 0;
	}

	k_mutex_lock(&data->lock, K_FOREVER);

	/* The read stage shifts out the register selected by READ_SELECT */
	alerts_update(target);
	rb_val = reg_read(data, data->readback);
	rx[0] = BIT(7) | FIELD_PREP(GENMASK(5, 4), data->dev_addr) |
		FIELD_PREP(BIT(3), data->regs[AD74416H_REG_ALERT_STATUS] != 0) |
		FIELD_PREP(BIT(2), (data->regs[AD74416H_REG_ALERT_STATUS] & GENMASK(15, 12)) != 0) |
		FIELD_PREP(BIT(1), (data->regs[AD74416H_REG_ALERT_STATUS] & GENMASK(11, 8)) != 0) |
		FIELD_PREP(BIT(0), (data->regs[AD74416H_REG_LIVE_STATUS] &
				    AD74416H_LIVE_ADC_DATA_RDY) != 0);
	rx[1] = data->readback & 0xFF;
	sys_put_be16(rb_val, &rx[2]);
	rx[4] = crc8(rx, 4, CRC_POLY, 0, false);

	if (rx_bufs != NULL && !data->bus_out_off) {
		size_t off = 0;

		for (size_t i = 0; i < rx_bufs->count && off < FRAME_LEN; i++) {
			const struct spi_buf *b = &rx_bufs->buffers[i];
			size_t n = MIN(b->len, FRAME_LEN - off);

			if (b->buf != NULL) {
				memcpy(b->buf, &rx[off], n);
			}
			off += n;
		}
	}

	if (crc8(tx, 4, CRC_POLY, 0, false) != tx[4] || (tx[0] & GENMASK(7, 6)) != 0) {
		data->stats.bad_frames++;
		data->regs[AD74416H_REG_ALERT_STATUS] |= AD74416H_ALERT_SPI_ERR;
		alerts_update(target);
		k_mutex_unlock(&data->lock);
		return 0;
	}

	data->stats.frames++;

	if (FIELD_GET(GENMASK(5, 4), tx[0]) == data->dev_addr) {
		reg_write(target, tx[1], sys_get_be16(&tx[2]));
		wdt_kick(data);
	}

	/* GPI_DATA follows the pin, or the output in GPO mode */
	for (int i = 0; i < AD74416H_NUM_GPIOS; i++) {
		uint16_t *g = &data->regs[AD74416H_REG_GPIO_CONFIG(i)];
		bool level = FIELD_GET(AD74416H_GPIO_SELECT, *g) == AD74416H_GPIO_SEL_GPO
				     ? (*g & AD74416H_GPIO_GPO_DATA) != 0
				     : (data->gpi & BIT(i)) != 0;

		WRITE_BIT(*g, 5, level);
	}

	alerts_update(target);
	k_mutex_unlock(&data->lock);
	return 0;
}

/* Backdoor API */

uint16_t ad74416h_emul_reg_get(const struct emul *target, uint8_t reg)
{
	struct ad74416h_emul_data *data = target->data;

	return data->regs[reg];
}

void ad74416h_emul_reg_set(const struct emul *target, uint8_t reg, uint16_t val)
{
	struct ad74416h_emul_data *data = target->data;

	data->regs[reg] = val;
}

void ad74416h_emul_adc_code_set(const struct emul *target, uint8_t index, uint32_t code)
{
	struct ad74416h_emul_data *data = target->data;

	if (index < ARRAY_SIZE(data->adc_codes)) {
		data->adc_codes[index] = code;
		data->adc_override |= BIT(index);
	}
}

void ad74416h_emul_adc_code_clear(const struct emul *target, uint8_t index)
{
	struct ad74416h_emul_data *data = target->data;

	if (index < ARRAY_SIZE(data->adc_codes)) {
		data->adc_override &= ~BIT(index);
	}
}

void ad74416h_emul_afe_attach(const struct emul *target, const struct ad74416h_emul_afe_api *api,
			      void *ctx)
{
	struct ad74416h_emul_data *data = target->data;

	data->afe = api;
	data->afe_ctx = ctx;
	drive_notify_all(data);
	gpio_notify_all(data);
}

void ad74416h_emul_drive_get(const struct emul *target, uint8_t ch,
			     struct ad74416h_emul_drive *drive)
{
	struct ad74416h_emul_data *data = target->data;

	if (ch < NUM_CH) {
		drive_fill(data, ch, drive);
	}
}

void ad74416h_emul_bus_disconnect(const struct emul *target, bool input, bool output)
{
	struct ad74416h_emul_data *data = target->data;

	data->bus_in_off = input;
	data->bus_out_off = output;
}

void ad74416h_emul_hw_reset(const struct emul *target)
{
	struct ad74416h_emul_data *data = target->data;

	k_mutex_lock(&data->lock, K_FOREVER);
	device_reset(data);
	alerts_update(target);
	k_mutex_unlock(&data->lock);
}

void ad74416h_emul_dev_addr_set(const struct emul *target, uint8_t addr)
{
	struct ad74416h_emul_data *data = target->data;

	k_mutex_lock(&data->lock, K_FOREVER);
	data->dev_addr = addr & 0x3;
	k_mutex_unlock(&data->lock);
}

void ad74416h_emul_irq_pins_disconnect(const struct emul *target, bool alert, bool adc_rdy)
{
	struct ad74416h_emul_data *data = target->data;
	bool rdy;

	k_mutex_lock(&data->lock, K_FOREVER);
	data->alert_pin_off = alert;
	data->adc_rdy_pin_off = adc_rdy;
	rdy = (data->regs[AD74416H_REG_LIVE_STATUS] & AD74416H_LIVE_ADC_DATA_RDY) != 0;
	alerts_update(target);
	adc_rdy_set(target, rdy);
	k_mutex_unlock(&data->lock);
}

void ad74416h_emul_timing_set(const struct emul *target, bool enable)
{
	struct ad74416h_emul_data *data = target->data;

	k_mutex_lock(&data->lock, K_FOREVER);
	data->timing = enable;
	k_mutex_unlock(&data->lock);
}

void ad74416h_emul_adc_hang(const struct emul *target, bool hang)
{
	struct ad74416h_emul_data *data = target->data;

	data->adc_hang = hang;
	if (!hang) {
		data->regs[AD74416H_REG_LIVE_STATUS] &= ~AD74416H_LIVE_ADC_BUSY;
	}
}

void ad74416h_emul_gpi_set(const struct emul *target, uint8_t pin, bool level)
{
	struct ad74416h_emul_data *data = target->data;

	WRITE_BIT(data->gpi, pin, level);
	if (FIELD_GET(AD74416H_GPIO_SELECT, data->regs[AD74416H_REG_GPIO_CONFIG(pin)]) !=
	    AD74416H_GPIO_SEL_GPO) {
		WRITE_BIT(data->regs[AD74416H_REG_GPIO_CONFIG(pin)], 5, level);
	}
}

void ad74416h_emul_din_set(const struct emul *target, uint8_t state)
{
	struct ad74416h_emul_data *data = target->data;

	data->regs[AD74416H_REG_DIN_COMP_OUT] = state & 0xF;
}

void ad74416h_emul_din_counter_set(const struct emul *target, uint8_t ch, uint32_t count)
{
	struct ad74416h_emul_data *data = target->data;

	data->din_counter[ch] = count;
}

void ad74416h_emul_dac_settle(const struct emul *target, uint8_t ch)
{
	struct ad74416h_emul_data *data = target->data;

	k_mutex_lock(&data->lock, K_FOREVER);
	(void)k_work_cancel_delayable(&data->slew[ch].work);
	data->regs[AD74416H_REG_DAC_ACTIVE(ch)] = data->regs[AD74416H_REG_DAC_CODE(ch)];
	drive_notify(data, ch);
	k_mutex_unlock(&data->lock);
}

void ad74416h_emul_channel_alert_set(const struct emul *target, uint8_t ch, uint16_t bits)
{
	struct ad74416h_emul_data *data = target->data;

	data->regs[AD74416H_REG_CHANNEL_ALERT_STATUS(ch)] |= bits & AD74416H_CH_ALERT_ALL;
	alerts_update(target);
}

void ad74416h_emul_supply_alert_set(const struct emul *target, uint16_t bits)
{
	struct ad74416h_emul_data *data = target->data;

	data->regs[AD74416H_REG_SUPPLY_ALERT_STATUS] |= bits & AD74416H_SUPPLY_ALL;
	alerts_update(target);
}

void ad74416h_emul_cal_mem_fault(const struct emul *target, bool fault)
{
	struct ad74416h_emul_data *data = target->data;

	data->cal_mem_fault = fault;
}

const struct ad74416h_emul_stats *ad74416h_emul_stats_get(const struct emul *target)
{
	struct ad74416h_emul_data *data = target->data;

	return &data->stats;
}

void ad74416h_emul_stats_clear(const struct emul *target)
{
	struct ad74416h_emul_data *data = target->data;

	memset(&data->stats, 0, sizeof(data->stats));
}

static int ad74416h_emul_init(const struct emul *target, const struct device *parent)
{
	const struct ad74416h_emul_cfg *cfg = target->cfg;
	struct ad74416h_emul_data *data = target->data;
	static bool wq_started;

	ARG_UNUSED(parent);

	if (!wq_started) {
		const struct k_work_queue_config wq_cfg = {.name = "ad74416h_emul"};

		k_work_queue_start(&ad74416h_emul_wq, ad74416h_emul_wq_stack,
				   K_THREAD_STACK_SIZEOF(ad74416h_emul_wq_stack),
				   K_HIGHEST_APPLICATION_THREAD_PRIO, &wq_cfg);
		wq_started = true;
	}

	data->target = target;
	data->dev_addr = cfg->dev_addr;
	k_mutex_init(&data->lock);
	k_work_init_delayable(&data->adc_work, adc_work_handler);
	k_work_init_delayable(&data->wdt_work, wdt_work_handler);
	for (int ch = 0; ch < NUM_CH; ch++) {
		data->slew[ch].target = target;
		data->slew[ch].ch = ch;
		k_work_init_delayable(&data->slew[ch].work, slew_work_handler);
	}

	reset_defaults(data);
	return 0;
}

static struct spi_emul_api ad74416h_emul_spi_api = {
	.io = ad74416h_emul_io,
};

#define AD74416H_EMUL(n)                                                                           \
	static const struct ad74416h_emul_cfg ad74416h_emul_cfg_##n = {                            \
		.dev_addr = DT_INST_PROP(n, adi_dev_addr),                                         \
		.alert_gpio = GPIO_DT_SPEC_INST_GET_OR(n, alert_gpios, {0}),                       \
		.adc_rdy_gpio = GPIO_DT_SPEC_INST_GET_OR(n, adc_rdy_gpios, {0}),                   \
	};                                                                                         \
	static struct ad74416h_emul_data ad74416h_emul_data_##n;                                   \
	EMUL_DT_INST_DEFINE(n, ad74416h_emul_init, &ad74416h_emul_data_##n,                        \
			    &ad74416h_emul_cfg_##n, &ad74416h_emul_spi_api, NULL);

DT_INST_FOREACH_STATUS_OKAY(AD74416H_EMUL)
