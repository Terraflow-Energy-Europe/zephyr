/*
 * Copyright (c) 2026 Terraflow Energy Europe
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Shell commands to drive and read AD74416H channels through the driver, for
 * the ngspice checks of the board emulator.
 */

#include <stdlib.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/shell/shell.h>

#include <zephyr/drivers/mfd/ad74416h.h>

static const struct device *const dev = DEVICE_DT_GET(DT_NODELABEL(ad74416h));
static const struct device *const gpio = DEVICE_DT_GET(DT_NODELABEL(ad74416h_gpio));

static int parse_ch(const struct shell *sh, const char *s)
{
	if (s[0] >= 'a' && s[0] <= 'd' && s[1] == '\0') {
		return s[0] - 'a';
	}

	shell_error(sh, "Channel must be a to d");
	return -EINVAL;
}

/* spice vout <a-d> <microvolts> */
static int cmd_vout(const struct shell *sh, size_t argc, char **argv)
{
	int ch = parse_ch(sh, argv[1]);
	uint16_t code;
	int ret;

	ARG_UNUSED(argc);

	if (ch < 0) {
		return ch;
	}

	ret = ad74416h_dac_uv_to_code(false, strtol(argv[2], NULL, 10), &code);
	if (ret == 0) {
		ret = ad74416h_dac_set(dev, ch, code);
	}
	if (ret < 0) {
		shell_error(sh, "Failed: %d", ret);
	}

	return ret;
}

/* spice vin <a-d>: a fast conversion, printed as uv=<microvolts> */
static int cmd_vin(const struct shell *sh, size_t argc, char **argv)
{
	int ch = parse_ch(sh, argv[1]);
	uint32_t results[8];
	uint8_t range;
	int ret;

	ARG_UNUSED(argc);

	if (ch < 0) {
		return ch;
	}

	ret = ad74416h_adc_channel_set(dev, ch, AD74416H_ADC_RANGE_0_12V, AD74416H_ADC_RATE_9K6SPS,
				       AD74416H_ADC_MUX_LF_TO_AGND);
	if (ret == 0) {
		ret = ad74416h_adc_convert(dev, BIT(ch), 0, results, K_MSEC(100));
	}
	if (ret == 0) {
		ret = ad74416h_adc_range_get(dev, ch, &range);
	}
	if (ret < 0) {
		shell_error(sh, "Failed: %d", ret);
		return ret;
	}

	shell_print(sh, "uv=%lld", (long long)(ad74416h_adc_code_to_nv(range, results[ch]) / 1000));
	return 0;
}

/* spice gpio <a-f> <0|1>: drive GPIO_x as an output */
static int cmd_gpio(const struct shell *sh, size_t argc, char **argv)
{
	int pin = argv[1][0] - 'a';
	int ret;

	ARG_UNUSED(argc);

	if (pin < 0 || pin > 5 || argv[1][1] != '\0') {
		shell_error(sh, "GPIO must be a to f");
		return -EINVAL;
	}

	ret = gpio_pin_configure(gpio, pin, strcmp(argv[2], "1") == 0 ? GPIO_OUTPUT_ACTIVE
									: GPIO_OUTPUT_INACTIVE);
	if (ret < 0) {
		shell_error(sh, "Failed: %d", ret);
	}

	return ret;
}

SHELL_STATIC_SUBCMD_SET_CREATE(spice_cmds,
			       SHELL_CMD_ARG(vout, NULL, "Drive a voltage: vout <a-d> <uV>",
					     cmd_vout, 3, 0),
			       SHELL_CMD_ARG(vin, NULL, "Read a voltage: vin <a-d>", cmd_vin, 2,
					     0),
			       SHELL_CMD_ARG(gpio, NULL, "Drive GPIO_x: gpio <a-f> <0|1>", cmd_gpio,
					     3, 0),
			       SHELL_SUBCMD_SET_END);
SHELL_CMD_REGISTER(spice, &spice_cmds, "AD74416H channels for the ngspice checks", NULL);

int main(void)
{
	return 0;
}
