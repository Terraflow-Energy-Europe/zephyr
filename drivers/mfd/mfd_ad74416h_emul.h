/*
 * Copyright (c) 2026 Terraflow Energy Europe
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Backdoor API of the AD74416H emulator, for tests and board emulators.
 */

#ifndef ZEPHYR_DRIVERS_MFD_MFD_AD74416H_EMUL_H_
#define ZEPHYR_DRIVERS_MFD_MFD_AD74416H_EMUL_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <zephyr/drivers/emul.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Number of channel function writes kept per channel */
#define AD74416H_EMUL_FUNC_HISTORY 16

/** What the emulator observed on the SPI bus */
struct ad74416h_emul_stats {
	/** Valid frames received */
	uint32_t frames;
	/** Frames with a bad CRC or length */
	uint32_t bad_frames;
	/** Device resets (software keys or watchdog) */
	uint32_t resets;
	/** Resets caused by the SPI watchdog */
	uint32_t wdt_resets;
	/**
	 * Data sheet sequence violations: a function change without high
	 * impedance in between, a function held for less than the channel
	 * initialization time, or VOUT_RANGE/VIOUT_DRV_EN_DLY changed outside
	 * high impedance.
	 */
	uint32_t violations;
	/** CH_FUNC values written per channel, oldest first */
	uint8_t func_history[4][AD74416H_EMUL_FUNC_HISTORY];
	uint8_t func_history_len[4];
};

/**
 * @brief What a channel drives, as seen by an analog front end.
 *
 * The values follow from CH_FUNC_SETUP, OUTPUT_CONFIG and DAC_ACTIVE.
 */
struct ad74416h_emul_drive {
	/** AD74416H_CH_FUNC_* */
	uint8_t func;
	/** VOUT_RANGE: -12 V to +12 V instead of 0 V to 12 V */
	bool bipolar;
	/** I_LIMIT: 8 mA instead of 16 mA voltage output current limit */
	bool i_limit_8ma;
	/** DAC_ACTIVE code */
	uint16_t dac_active;
	/** Voltage output set point in microvolts, for AD74416H_CH_FUNC_VOUT */
	int32_t vout_uv;
	/** Current output set point in microamps, for the IOUT functions */
	int32_t iout_ua;
};

/**
 * @brief Voltages on a channel's sense pins, relative to AGND.
 *
 * The ADC mux measures between these (data sheet Table 23). SENSEHF and
 * SENSELF are either side of the internal RSENSE.
 */
struct ad74416h_emul_pins {
	int64_t sensehf_nv;
	int64_t senself_nv;
	int64_t vsensep_nv;
	int64_t vsensen_nv;
};

/**
 * @brief Analog front end: the circuit around the emulated device.
 *
 * A board emulator implements this to model what is connected to the
 * channels and supplies. Without one, conversions return the codes set with
 * ad74416h_emul_adc_code_set(). All callbacks are optional.
 */
struct ad74416h_emul_afe_api {
	/**
	 * Voltages on the sense pins of a channel that drives @p drive.
	 * Called for each channel conversion.
	 *
	 * @retval 0 on success, @p pins filled in
	 * @retval -errno to fall back to the code set with
	 *         ad74416h_emul_adc_code_set()
	 */
	int (*pins_get)(void *ctx, uint8_t ch, const struct ad74416h_emul_drive *drive,
			struct ad74416h_emul_pins *pins);
	/**
	 * Value of a diagnostic source, in the units of
	 * ad74416h_diag_code_to_value(). @p ch is the diagnostic slot, which is
	 * also the channel for the per-channel sources.
	 *
	 * @retval 0 on success
	 * @retval -errno to fall back to the code set with
	 *         ad74416h_emul_adc_code_set()
	 */
	int (*diag_get)(void *ctx, uint8_t diag, uint8_t ch, int64_t *value);
	/** A channel's drive changed: function, range, limit or DAC_ACTIVE. */
	void (*drive_changed)(void *ctx, uint8_t ch, const struct ad74416h_emul_drive *drive);
	/**
	 * A GPIO pin's output changed. @p driven is false when the pin is not
	 * an output, and @p level is then meaningless.
	 */
	void (*gpio_changed)(void *ctx, uint8_t pin, bool level, bool driven);
};

/**
 * @brief Attach an analog front end, or detach it with a NULL @p api.
 *
 * Calls drive_changed() and gpio_changed() once for every channel and pin, so
 * the front end starts with the current state.
 */
void ad74416h_emul_afe_attach(const struct emul *target, const struct ad74416h_emul_afe_api *api,
			      void *ctx);

/** Get the drive state of a channel. */
void ad74416h_emul_drive_get(const struct emul *target, uint8_t ch,
			     struct ad74416h_emul_drive *drive);

/**
 * @brief Disconnect the SPI lines, as an open isolator or missing supply does.
 *
 * @param input  When true, the device does not see frames from the host.
 * @param output When true, MISO floats and the host reads all-zero frames.
 */
void ad74416h_emul_bus_disconnect(const struct emul *target, bool input, bool output);

/** Change the device address, as the AD0 and AD1 pins set it. */
void ad74416h_emul_dev_addr_set(const struct emul *target, uint8_t addr);

/**
 * @brief Disconnect the ALERT or ADC_RDY pins.
 *
 * A disconnected pin stays at its inactive level, as a pull-up holds it.
 */
void ad74416h_emul_irq_pins_disconnect(const struct emul *target, bool alert, bool adc_rdy);

/** Reset the device as the RESET pin does. */
void ad74416h_emul_hw_reset(const struct emul *target);

/**
 * @brief Model conversion and linear slew timing.
 *
 * When enabled, conversion sequences take the data sheet conversion times and
 * finish from the system work queue, continuous mode repeats until stopped,
 * and linear DAC slew steps DAC_ACTIVE at the configured rate. Disabled by
 * default: sequences complete at once and linear slew waits for
 * ad74416h_emul_dac_settle().
 */
void ad74416h_emul_timing_set(const struct emul *target, bool enable);

/** Read a register without side effects. */
uint16_t ad74416h_emul_reg_get(const struct emul *target, uint8_t reg);

/** Write a register without side effects. */
void ad74416h_emul_reg_set(const struct emul *target, uint8_t reg, uint16_t val);

/**
 * @brief Code the next conversions return. Index 0..3 channels, 4..7 diagnostics.
 *
 * The code overrides any value an analog front end gives, until
 * ad74416h_emul_adc_code_clear().
 */
void ad74416h_emul_adc_code_set(const struct emul *target, uint8_t index, uint32_t code);

/** Return conversions on an index to values from the analog front end. */
void ad74416h_emul_adc_code_clear(const struct emul *target, uint8_t index);

/** When set, conversions never complete. */
void ad74416h_emul_adc_hang(const struct emul *target, bool hang);

/** Level on a GPIO pin (0..5) configured as input. */
void ad74416h_emul_gpi_set(const struct emul *target, uint8_t pin, bool level);

/** Debounced digital input states, bit n is channel n. */
void ad74416h_emul_din_set(const struct emul *target, uint8_t state);

/** Value of a digital input counter. */
void ad74416h_emul_din_counter_set(const struct emul *target, uint8_t ch, uint32_t count);

/** Finish linear DAC slewing on a channel (DAC_ACTIVE = DAC_CODE). */
void ad74416h_emul_dac_settle(const struct emul *target, uint8_t ch);

/** Set channel alert bits (CHANNEL_ALERT_STATUSn) and update ALERT. */
void ad74416h_emul_channel_alert_set(const struct emul *target, uint8_t ch, uint16_t bits);

/** Set supply alert bits (SUPPLY_ALERT_STATUS) and update ALERT. */
void ad74416h_emul_supply_alert_set(const struct emul *target, uint16_t bits);

/** Make CAL_MEM_ERR stick, as with a faulty calibration memory. */
void ad74416h_emul_cal_mem_fault(const struct emul *target, bool fault);

/** Get the bus statistics. */
const struct ad74416h_emul_stats *ad74416h_emul_stats_get(const struct emul *target);

/** Clear the bus statistics. */
void ad74416h_emul_stats_clear(const struct emul *target);

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_DRIVERS_MFD_MFD_AD74416H_EMUL_H_ */
