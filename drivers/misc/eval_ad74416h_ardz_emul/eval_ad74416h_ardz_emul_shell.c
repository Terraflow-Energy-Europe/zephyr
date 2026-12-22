/*
 * Copyright (c) 2026 Terraflow Energy Europe
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Shell commands to change the emulated EVAL-AD74416H-ARDZ while an
 * application runs, as a test rig changes the real board: "emul eval ...".
 *
 * Values print as key=value lines, in microvolts and microamps, so scripts
 * can parse them.
 */

#include <errno.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/shell/shell.h>
#include <zephyr/sys/util.h>

#include "eval_ad74416h_ardz_emul.h"

#define DT_DRV_COMPAT adi_eval_ad74416h_ardz_emul

static const struct device *const board = DEVICE_DT_INST_GET(0);

static const char *const term_names[EVAL_EMUL_TERM_COUNT] = {"op", "isp", "isn"};
static const char *const node_names[EVAL_EMUL_NODE_COUNT] = {"hf", "lf", "isp", "isn"};
static const char *const p8_names[] = {"d10", "a0", "a1", "a2"};

/* Channel "a" to "d" or "0" to "3" */
static int parse_ch(const struct shell *sh, const char *s)
{
	if (strlen(s) == 1 && s[0] >= 'a' && s[0] <= 'd') {
		return s[0] - 'a';
	}
	if (strlen(s) == 1 && s[0] >= '0' && s[0] <= '3') {
		return s[0] - '0';
	}

	shell_error(sh, "Channel must be a to d: %s", s);
	return -EINVAL;
}

static int parse_name(const struct shell *sh, const char *s, const char *const *names,
		      size_t count, const char *what)
{
	for (size_t i = 0; i < count; i++) {
		if (strcmp(s, names[i]) == 0) {
			return i;
		}
	}

	shell_error(sh, "Unknown %s: %s", what, s);
	return -EINVAL;
}

static int parse_double(const struct shell *sh, const char *s, double *val)
{
	char *end;

	*val = strtod(s, &end);
	if (end == s || *end != '\0') {
		shell_error(sh, "Not a number: %s", s);
		return -EINVAL;
	}

	return 0;
}

/* "b.op" */
static int parse_terminal(const struct shell *sh, const char *s, int *ch, int *term)
{
	char buf[8];
	char *dot;

	if (strlen(s) >= sizeof(buf)) {
		shell_error(sh, "Terminal must be <channel>.<op|isp|isn>: %s", s);
		return -EINVAL;
	}
	strcpy(buf, s);
	dot = strchr(buf, '.');
	if (dot == NULL) {
		shell_error(sh, "Terminal must be <channel>.<op|isp|isn>: %s", s);
		return -EINVAL;
	}
	*dot = '\0';

	*ch = parse_ch(sh, buf);
	*term = parse_name(sh, dot + 1, term_names, ARRAY_SIZE(term_names), "terminal");

	return *ch < 0 || *term < 0 ? -EINVAL : 0;
}

static int cmd_load(const struct shell *sh, size_t argc, char **argv)
{
	struct eval_emul_load load = {0};
	int ch = parse_ch(sh, argv[1]);
	int term = parse_name(sh, argv[2], term_names, ARRAY_SIZE(term_names), "terminal");
	const char *type = argv[3];
	int ret;

	if (ch < 0 || term < 0) {
		return -EINVAL;
	}

	if (strcmp(type, "open") == 0 && argc == 4) {
		load.type = EVAL_EMUL_LOAD_OPEN;
	} else if (strcmp(type, "short") == 0 && argc == 4) {
		load.type = EVAL_EMUL_LOAD_SHORT;
	} else if (strcmp(type, "r") == 0 && argc == 5) {
		load.type = EVAL_EMUL_LOAD_RES;
		ret = parse_double(sh, argv[4], &load.value);
		if (ret < 0 || load.value <= 0) {
			return -EINVAL;
		}
	} else if (strcmp(type, "v") == 0 && (argc == 5 || argc == 6)) {
		load.type = EVAL_EMUL_LOAD_VSRC;
		ret = parse_double(sh, argv[4], &load.value);
		if (ret == 0 && argc == 6) {
			ret = parse_double(sh, argv[5], &load.rser);
		}
		if (ret < 0 || load.rser < 0) {
			return -EINVAL;
		}
	} else if (strcmp(type, "i") == 0 && argc == 5) {
		load.type = EVAL_EMUL_LOAD_ISRC;
		ret = parse_double(sh, argv[4], &load.value);
		if (ret < 0) {
			return ret;
		}
	} else {
		shell_error(sh, "Load must be open, short, r <ohm>, v <volt> [rser] or i <amp>");
		return -EINVAL;
	}

	return eval_emul_load_set(board, ch, term, &load);
}

static int cmd_wire(const struct shell *sh, size_t argc, char **argv)
{
	int ch_a, term_a, ch_b, term_b;
	double ohm = 0;
	int ret;

	if (parse_terminal(sh, argv[1], &ch_a, &term_a) < 0 ||
	    parse_terminal(sh, argv[2], &ch_b, &term_b) < 0) {
		return -EINVAL;
	}
	if (argc == 4 && (parse_double(sh, argv[3], &ohm) < 0 || ohm < 0)) {
		return -EINVAL;
	}

	ret = eval_emul_wire(board, ch_a, term_a, ch_b, term_b, ohm);
	if (ret == -ENOMEM) {
		shell_error(sh, "No free wires");
	}

	return ret;
}

static int cmd_unwire(const struct shell *sh, size_t argc, char **argv)
{
	int ch_a, term_a, ch_b, term_b;
	int ret;

	ARG_UNUSED(argc);

	if (parse_terminal(sh, argv[1], &ch_a, &term_a) < 0 ||
	    parse_terminal(sh, argv[2], &ch_b, &term_b) < 0) {
		return -EINVAL;
	}

	ret = eval_emul_unwire(board, ch_a, term_a, ch_b, term_b);
	if (ret == -ENOENT) {
		shell_error(sh, "No such wire");
	}

	return ret;
}

static int parse_gpio(const struct shell *sh, const char *s)
{
	if (strlen(s) == 1 && s[0] >= 'a' && s[0] <= 'f') {
		return s[0] - 'a';
	}

	shell_error(sh, "GPIO must be a to f: %s", s);
	return -EINVAL;
}

static int cmd_gpio_set(const struct shell *sh, size_t argc, char **argv)
{
	int pin = parse_gpio(sh, argv[1]);
	int level;

	ARG_UNUSED(argc);

	if (pin < 0) {
		return -EINVAL;
	}

	if (strcmp(argv[2], "0") == 0) {
		level = 0;
	} else if (strcmp(argv[2], "1") == 0) {
		level = 1;
	} else if (strcmp(argv[2], "z") == 0) {
		level = -1;
	} else {
		shell_error(sh, "Level must be 0, 1 or z");
		return -EINVAL;
	}

	return eval_emul_gpio_inject(board, pin, level);
}

static int cmd_gpio_get(const struct shell *sh, size_t argc, char **argv)
{
	struct eval_emul_gpio_state state;
	int first = 0;
	int last = 5;

	if (argc == 2) {
		first = parse_gpio(sh, argv[1]);
		if (first < 0) {
			return -EINVAL;
		}
		last = first;
	}

	for (int pin = first; pin <= last; pin++) {
		(void)eval_emul_gpio_get(board, pin, &state);
		shell_print(sh, "gpio_%c=%d driven=%d injected=%s header=%s", 'a' + pin,
			    state.level, state.driven,
			    state.injected < 0 ? "z" : (state.injected ? "1" : "0"),
			    state.header < 0 ? "z" : (state.header ? "1" : "0"));
	}

	return 0;
}

static int cmd_led(const struct shell *sh, size_t argc, char **argv)
{
	uint16_t leds = eval_emul_leds_get(board);

	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	for (int n = 1; n <= 9; n++) {
		shell_print(sh, "ds%d=%d", n, (leds & EVAL_EMUL_LED_DS(n)) != 0);
	}

	return 0;
}

static void jumper_print(const struct shell *sh, enum eval_emul_jumper j)
{
	int val = eval_emul_jumper_get(board, j);

	if (j == EVAL_EMUL_P8) {
		shell_print(sh, "%s=%s", eval_emul_jumper_name(j), p8_names[val]);
	} else {
		shell_print(sh, "%s=%d", eval_emul_jumper_name(j), val);
	}
}

static int cmd_jumper_get(const struct shell *sh, size_t argc, char **argv)
{
	int j;

	if (argc == 1) {
		for (j = 0; j < EVAL_EMUL_JUMPER_COUNT; j++) {
			jumper_print(sh, j);
		}
		return 0;
	}

	j = eval_emul_jumper_find(argv[1]);
	if (j < 0) {
		shell_error(sh, "Unknown jumper: %s", argv[1]);
		return -EINVAL;
	}
	jumper_print(sh, j);

	return 0;
}

static int cmd_jumper_set(const struct shell *sh, size_t argc, char **argv)
{
	int j = eval_emul_jumper_find(argv[1]);
	int val;

	ARG_UNUSED(argc);

	if (j < 0) {
		shell_error(sh, "Unknown jumper: %s", argv[1]);
		return -EINVAL;
	}

	if (j == EVAL_EMUL_P8) {
		val = parse_name(sh, argv[2], p8_names, ARRAY_SIZE(p8_names), "P8 position");
	} else if (strcmp(argv[2], "open") == 0) {
		val = EVAL_EMUL_OPEN;
	} else if (strcmp(argv[2], "closed") == 0) {
		val = EVAL_EMUL_CLOSED;
	} else {
		char *end;

		val = strtol(argv[2], &end, 10);
		if (*end != '\0') {
			val = -1;
		}
	}

	if (val < 0 || eval_emul_jumper_set(board, j, val) < 0) {
		shell_error(sh, "Invalid value for %s: %s", argv[1], argv[2]);
		return -EINVAL;
	}

	return 0;
}

static int cmd_supply(const struct shell *sh, size_t argc, char **argv)
{
	double volts = 24.0;

	if (argc == 1) {
		shell_print(sh, "supply_uv=%d", eval_emul_supply_get(board));
		return 0;
	}

	if (strcmp(argv[1], "off") == 0 && argc == 2) {
		eval_emul_supply_set(board, 0);
		return 0;
	}
	if (strcmp(argv[1], "on") != 0 ||
	    (argc == 3 && (parse_double(sh, argv[2], &volts) < 0 || volts <= 0))) {
		shell_error(sh, "Usage: supply [on [volt] | off]");
		return -EINVAL;
	}

	eval_emul_supply_set(board, (int32_t)(volts * 1e6));
	return 0;
}

static int cmd_temp(const struct shell *sh, size_t argc, char **argv)
{
	char *end;
	long mdegc;

	ARG_UNUSED(argc);

	mdegc = strtol(argv[1], &end, 10);
	if (*end != '\0') {
		shell_error(sh, "Temperature in milli-degrees Celsius: %s", argv[1]);
		return -EINVAL;
	}

	eval_emul_temp_set(board, mdegc);
	return 0;
}

static int cmd_node(const struct shell *sh, size_t argc, char **argv)
{
	int ch = parse_ch(sh, argv[1]);
	int node = parse_name(sh, argv[2], node_names, ARRAY_SIZE(node_names), "node");
	double volts;
	int ret;

	ARG_UNUSED(argc);

	if (ch < 0 || node < 0) {
		return -EINVAL;
	}

	ret = eval_emul_node_get(board, ch, node, &volts);
	if (ret == 0) {
		shell_print(sh, "%s_%c_uv=%lld", node_names[node], 'a' + ch,
			    (long long)(volts * 1e6));
	}

	return ret;
}

static int cmd_current(const struct shell *sh, size_t argc, char **argv)
{
	int ch = parse_ch(sh, argv[1]);
	double amps;
	int ret;

	ARG_UNUSED(argc);

	if (ch < 0) {
		return -EINVAL;
	}

	ret = eval_emul_current_get(board, ch, &amps);
	if (ret == 0) {
		shell_print(sh, "i_%c_ua=%lld", 'a' + ch, (long long)(amps * 1e6));
	}

	return ret;
}

#ifdef CONFIG_EVAL_AD74416H_ARDZ_EMUL_SPICE
static int parse_wave_target(const struct shell *sh, const char *s,
			     struct eval_emul_wave_target *target)
{
	if (eval_emul_wave_target_parse(s, target) < 0) {
		shell_error(sh, "Target must be <a-d>.<op|isp|isn>[:i] or gpio_<a-f>: %s", s);
		return -EINVAL;
	}

	return 0;
}

static int cmd_wave_load(const struct shell *sh, size_t argc, char **argv)
{
	struct eval_emul_wave_target target;
	long column = 1;
	int ret;

	if (parse_wave_target(sh, argv[1], &target) < 0) {
		return -EINVAL;
	}
	if (argc == 4) {
		char *end;

		column = strtol(argv[3], &end, 10);
		if (*end != '\0' || column < 1) {
			shell_error(sh, "Column must be 1 or more: %s", argv[3]);
			return -EINVAL;
		}
	}

	ret = eval_emul_wave_load(board, &target, argv[2], column);
	if (ret < 0) {
		shell_error(sh, "Cannot load %s: %d", argv[2], ret);
	}

	return ret;
}

static int cmd_wave_start(const struct shell *sh, size_t argc, char **argv)
{
	struct eval_emul_wave_target target;
	bool loop = argc == 3 && strcmp(argv[2], "loop") == 0;

	if (parse_wave_target(sh, argv[1], &target) < 0 || (argc == 3 && !loop)) {
		return -EINVAL;
	}

	return eval_emul_wave_start(board, &target, loop);
}

static int cmd_wave_stop(const struct shell *sh, size_t argc, char **argv)
{
	struct eval_emul_wave_target target;

	ARG_UNUSED(argc);

	if (parse_wave_target(sh, argv[1], &target) < 0) {
		return -EINVAL;
	}

	return eval_emul_wave_stop(board, &target);
}

static int rec_select(const struct shell *sh, size_t argc, char **argv, bool on)
{
	for (size_t i = 1; i < argc; i++) {
		int sig = eval_emul_signal_find(argv[i]);

		if (sig < 0) {
			shell_error(sh, "Signal must be dac_<a-d> or gpio_<a-f>: %s", argv[i]);
			return -EINVAL;
		}
		(void)eval_emul_rec_select(board, sig, on);
	}

	return 0;
}

static int cmd_rec_add(const struct shell *sh, size_t argc, char **argv)
{
	return rec_select(sh, argc, argv, true);
}

static int cmd_rec_remove(const struct shell *sh, size_t argc, char **argv)
{
	return rec_select(sh, argc, argv, false);
}

static int cmd_rec_list(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	for (int s = 0; s < EVAL_EMUL_SIGNAL_COUNT; s++) {
		struct eval_emul_rec_info info;

		(void)eval_emul_rec_info(board, s, &info);
		if (info.selected) {
			shell_print(sh, "%s points=%u dropped=%u", eval_emul_signal_name(s),
				    info.points, info.dropped);
		}
	}

	return 0;
}

static int cmd_rec_start(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(sh);
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	eval_emul_rec_start(board);
	return 0;
}

static int cmd_rec_stop(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(sh);
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	eval_emul_rec_stop(board);
	return 0;
}

static int cmd_rec_clear(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(sh);
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	eval_emul_rec_clear(board);
	return 0;
}

static int cmd_rec_write(const struct shell *sh, size_t argc, char **argv)
{
	uint8_t what = EVAL_EMUL_REC_PWL | EVAL_EMUL_REC_INC;
	int ret;

	if (argc == 3) {
		if (strcmp(argv[2], "pwl") == 0) {
			what = EVAL_EMUL_REC_PWL;
		} else if (strcmp(argv[2], "inc") == 0) {
			what = EVAL_EMUL_REC_INC;
		} else if (strcmp(argv[2], "both") != 0) {
			shell_error(sh, "Format must be pwl, inc or both");
			return -EINVAL;
		}
	}

	ret = eval_emul_rec_write(board, argv[1], what);
	if (ret == -ENODATA) {
		shell_error(sh, "No signals selected");
	} else if (ret < 0) {
		shell_error(sh, "Cannot write %s: %d", argv[1], ret);
	}

	return ret;
}

static int cmd_rec_opts(const struct shell *sh, size_t argc, char **argv)
{
	double vhigh;
	char *end;
	long trise;

	ARG_UNUSED(argc);

	if (parse_double(sh, argv[1], &vhigh) < 0 || vhigh <= 0) {
		return -EINVAL;
	}
	trise = strtol(argv[2], &end, 10);
	if (*end != '\0' || trise < 1) {
		shell_error(sh, "Edge time in ns, 1 or more: %s", argv[2]);
		return -EINVAL;
	}

	eval_emul_rec_gpio_opts(board, (int32_t)(vhigh * 1e6), trise);
	return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(
	eval_rec_cmds,
	SHELL_CMD_ARG(add, NULL, "Record signals: add <dac_a..dac_d|gpio_a..gpio_f>...",
		      cmd_rec_add, 2, 9),
	SHELL_CMD_ARG(remove, NULL, "Stop recording signals: remove <signal>...", cmd_rec_remove,
		      2, 9),
	SHELL_CMD_ARG(list, NULL, "Recorded signals and points", cmd_rec_list, 1, 0),
	SHELL_CMD_ARG(start, NULL, "Start recording, clearing earlier points", cmd_rec_start, 1,
		      0),
	SHELL_CMD_ARG(stop, NULL, "Stop recording", cmd_rec_stop, 1, 0),
	SHELL_CMD_ARG(clear, NULL, "Drop recorded points", cmd_rec_clear, 1, 0),
	SHELL_CMD_ARG(write, NULL,
		      "Write SPICE sources: write <prefix> [pwl|inc|both], "
		      "<prefix>_<signal>.pwl and <prefix>.inc",
		      cmd_rec_write, 2, 1),
	SHELL_CMD_ARG(opts, NULL, "GPIO_x level and edge: opts <vhigh volt> <trise ns>",
		      cmd_rec_opts, 3, 0),
	SHELL_SUBCMD_SET_END);

SHELL_STATIC_SUBCMD_SET_CREATE(
	eval_wave_cmds,
	SHELL_CMD_ARG(load, NULL,
		      "Load a waveform file: load <a.op|a.op:i|gpio_a|...> <path> [column]",
		      cmd_wave_load, 3, 1),
	SHELL_CMD_ARG(start, NULL, "Play a loaded waveform: start <target> [loop]",
		      cmd_wave_start, 2, 1),
	SHELL_CMD_ARG(stop, NULL, "Stop and remove a waveform: stop <target>", cmd_wave_stop, 2,
		      0),
	SHELL_SUBCMD_SET_END);
#ifdef CONFIG_EVAL_AD74416H_ARDZ_EMUL_NGSPICE
/* A value with six decimals, without floating point printf support */
static void print_value(const struct shell *sh, const char *name, double value)
{
	long long u = llround(value * 1e6);
	unsigned long long mag = u < 0 ? -u : u;

	shell_print(sh, "%s=%s%llu.%06llu", name, u < 0 ? "-" : "", mag / 1000000, mag % 1000000);
}

static int cmd_spice_load(const struct shell *sh, size_t argc, char **argv)
{
	int ret = eval_emul_spice_load(board, argv[1], argc > 2 ? argv[2] : NULL);

	if (ret == -ENOTSUP) {
		shell_error(sh, "libngspice is not installed");
	} else if (ret < 0) {
		struct eval_emul_spice_status status;

		eval_emul_spice_status(board, &status);
		shell_error(sh, "Load failed: %d %s", ret, status.error);
	}

	return ret;
}

static int cmd_spice_unload(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(sh);
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	eval_emul_spice_unload(board);
	return 0;
}

static int cmd_spice_status(const struct shell *sh, size_t argc, char **argv)
{
	struct eval_emul_spice_status status;

	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	eval_emul_spice_status(board, &status);
	shell_print(sh, "loaded=%d failed=%d points=%ld", status.loaded, status.failed,
		    status.points);
	print_value(sh, "time_s", status.time_s);
	if (status.error[0] != '\0') {
		shell_print(sh, "error=%s", status.error);
	}

	return 0;
}

static int cmd_spice_probe(const struct shell *sh, size_t argc, char **argv)
{
	for (size_t i = 1; i < argc; i++) {
		double value;
		int ret = eval_emul_spice_vec(board, argv[i], &value);

		if (ret < 0) {
			shell_error(sh, "%s: %d", argv[i], ret);
			return ret;
		}
		print_value(sh, argv[i], value);
	}

	return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(
	eval_spice_cmds,
	SHELL_CMD_ARG(load, NULL,
		      "Simulate a netlist on the terminals with ngspice: load <netlist> [ibis]",
		      cmd_spice_load, 2, 1),
	SHELL_CMD_ARG(unload, NULL, "Stop simulating the netlist", cmd_spice_unload, 1, 0),
	SHELL_CMD_ARG(status, NULL, "Simulation state", cmd_spice_status, 1, 0),
	SHELL_CMD_ARG(probe, NULL, "Vector values now: probe <iop_a|v(n)|i(vsrc)>...",
		      cmd_spice_probe, 2, 8),
	SHELL_SUBCMD_SET_END);
#endif /* CONFIG_EVAL_AD74416H_ARDZ_EMUL_NGSPICE */

#endif /* CONFIG_EVAL_AD74416H_ARDZ_EMUL_SPICE */

static int cmd_stats(const struct shell *sh, size_t argc, char **argv)
{
	const struct eval_emul_stats *s = eval_emul_stats_get(board);

	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	shell_print(sh, "solves=%u", s->solves);
	shell_print(sh, "limit_hits=%u", s->limit_hits);
	shell_print(sh, "gpio_conflicts=%u", s->gpio_conflicts);
	shell_print(sh, "resets=%u", s->resets);

	return 0;
}

static int cmd_reset(const struct shell *sh, size_t argc, char **argv)
{
	ARG_UNUSED(sh);
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	eval_emul_reset(board);
	return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(
	eval_gpio_cmds,
	SHELL_CMD_ARG(set, NULL, "Drive a line: set <a-f> <0|1|z>", cmd_gpio_set, 3, 0),
	SHELL_CMD_ARG(get, NULL, "Line levels: get [a-f]", cmd_gpio_get, 1, 1),
	SHELL_SUBCMD_SET_END);

SHELL_STATIC_SUBCMD_SET_CREATE(
	eval_jumper_cmds,
	SHELL_CMD_ARG(get, NULL, "Jumper positions: get [pNN]", cmd_jumper_get, 1, 1),
	SHELL_CMD_ARG(set, NULL,
		      "Move a jumper: set <pNN> <open|closed|value>, P8 d10, a0, a1 or a2",
		      cmd_jumper_set, 3, 0),
	SHELL_SUBCMD_SET_END);

SHELL_STATIC_SUBCMD_SET_CREATE(
	eval_cmds,
	SHELL_CMD_ARG(load, NULL,
		      "Load from a terminal to ground: load <a-d> <op|isp|isn> "
		      "<open | short | r <ohm> | v <volt> [rser] | i <amp>>",
		      cmd_load, 4, 2),
	SHELL_CMD_ARG(wire, NULL, "Connect terminals: wire <ch>.<term> <ch>.<term> [ohm]", cmd_wire,
		      3, 1),
	SHELL_CMD_ARG(unwire, NULL, "Disconnect terminals: unwire <ch>.<term> <ch>.<term>",
		      cmd_unwire, 3, 0),
	SHELL_CMD(gpio, &eval_gpio_cmds, "GPIO_A to GPIO_F lines", NULL),
	SHELL_CMD_ARG(led, NULL, "LEDs DS1 to DS9", cmd_led, 1, 0),
	SHELL_CMD(jumper, &eval_jumper_cmds, "Jumpers", NULL),
	SHELL_CMD_ARG(supply, NULL, "Supply on P54: supply [on [volt] | off]", cmd_supply, 1, 2),
	SHELL_CMD_ARG(temp, NULL, "Die temperature: temp <mdegC>", cmd_temp, 2, 0),
	SHELL_CMD_ARG(node, NULL, "Node voltage: node <a-d> <hf|lf|isp|isn>", cmd_node, 3, 0),
	SHELL_CMD_ARG(current, NULL, "Current out through RSENSE: current <a-d>", cmd_current, 2,
		      0),
	IF_ENABLED(CONFIG_EVAL_AD74416H_ARDZ_EMUL_SPICE,
		   (SHELL_CMD(wave, &eval_wave_cmds, "SPICE waveforms", NULL),
		    SHELL_CMD(rec, &eval_rec_cmds, "Record outputs as SPICE sources", NULL),))
			    IF_ENABLED(CONFIG_EVAL_AD74416H_ARDZ_EMUL_NGSPICE,
		   (SHELL_CMD(spice, &eval_spice_cmds, "Live ngspice co-simulation", NULL),))
					       SHELL_CMD_ARG(stats, NULL, "Statistics", cmd_stats,
							     1, 0),
				       SHELL_CMD_ARG(reset, NULL, "Back to the devicetree state",
						     cmd_reset, 1, 0),
				       SHELL_SUBCMD_SET_END);

SHELL_SUBCMD_SET_CREATE(emul_cmds, (emul));
SHELL_SUBCMD_ADD((emul), eval, &eval_cmds, "EVAL-AD74416H-ARDZ board emulator", NULL, 1, 0);
SHELL_CMD_REGISTER(emul, &emul_cmds, "Emulators", NULL);
