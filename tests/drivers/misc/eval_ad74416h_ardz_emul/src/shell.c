/*
 * Copyright (c) 2026 Terraflow Energy Europe
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * "emul eval" shell commands.
 */

#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/emul.h>
#include <zephyr/shell/shell.h>
#include <zephyr/shell/shell_dummy.h>
#include <zephyr/ztest.h>

#include <zephyr/drivers/mfd/ad74416h.h>
#include "eval_ad74416h_ardz_emul.h"
#include "eval_ad74416h_ardz_emul_native.h"

static const struct device *const board = DEVICE_DT_GET(DT_NODELABEL(eval_ad74416h_ardz_emul));

/* Run a command and return its output */
static const char *run(const char *cmd)
{
	const struct shell *sh = shell_backend_dummy_get_ptr();
	size_t size;

	shell_backend_dummy_clear_output(sh);
	zassert_ok(shell_execute_cmd(sh, cmd), "%s failed", cmd);

	return shell_backend_dummy_get_output(sh, &size);
}

static void run_fails(const char *cmd)
{
	zassert_not_ok(shell_execute_cmd(shell_backend_dummy_get_ptr(), cmd), "%s passed", cmd);
}

static void *setup(void)
{
	/* Let the dummy backend start */
	k_msleep(10);
	return NULL;
}

static void before_each(void *fixture)
{
	ARG_UNUSED(fixture);

	eval_emul_reset(board);
}

ZTEST_SUITE(eval_ad74416h_ardz_emul_shell, NULL, setup, before_each, before_each, NULL);

ZTEST(eval_ad74416h_ardz_emul_shell, test_load_and_node)
{
	struct eval_emul_load load;

	run("emul eval load a op v 2.5");
	zassert_ok(eval_emul_load_get(board, 0, EVAL_EMUL_TERM_OP, &load));
	zassert_equal(load.type, EVAL_EMUL_LOAD_VSRC);
	zassert_not_null(strstr(run("emul eval node a lf"), "lf_a_uv=2499"));

	run("emul eval load a op r 1000");
	zassert_ok(eval_emul_load_get(board, 0, EVAL_EMUL_TERM_OP, &load));
	zassert_equal(load.type, EVAL_EMUL_LOAD_RES);

	run("emul eval load 0 op open");
	zassert_ok(eval_emul_load_get(board, 0, EVAL_EMUL_TERM_OP, &load));
	zassert_equal(load.type, EVAL_EMUL_LOAD_OPEN);

	run_fails("emul eval load e op open");
	run_fails("emul eval load a xx open");
	run_fails("emul eval load a op r abc");
}

ZTEST(eval_ad74416h_ardz_emul_shell, test_wire)
{
	run("emul eval load b op v 4");
	run("emul eval wire b.op a.op");
	zassert_not_null(strstr(run("emul eval node a lf"), "lf_a_uv=399"));

	run("emul eval unwire a.op b.op");
	run_fails("emul eval unwire a.op b.op");
	run_fails("emul eval wire a.op a");
}

ZTEST(eval_ad74416h_ardz_emul_shell, test_gpio_and_led)
{
	struct eval_emul_gpio_state state;

	run("emul eval gpio set c 1");
	zassert_ok(eval_emul_gpio_get(board, 2, &state));
	zassert_equal(state.injected, 1);
	zassert_not_null(strstr(run("emul eval gpio get c"), "gpio_c=1 driven=0 injected=1"));
	zassert_not_null(strstr(run("emul eval led"), "ds3=1"));

	run("emul eval gpio set c z");
	zassert_ok(eval_emul_gpio_get(board, 2, &state));
	zassert_equal(state.injected, -1);

	run_fails("emul eval gpio set g 1");
	run_fails("emul eval gpio set a 2");
}

ZTEST(eval_ad74416h_ardz_emul_shell, test_jumpers)
{
	zassert_not_null(strstr(run("emul eval jumper get p8"), "p8=d10"));

	run("emul eval jumper set p8 a1");
	zassert_equal(eval_emul_jumper_get(board, EVAL_EMUL_P8), EVAL_EMUL_P8_A1);
	run("emul eval jumper set p8 d10");

	run("emul eval jumper set p46 open");
	zassert_equal(eval_emul_jumper_get(board, EVAL_EMUL_P46), EVAL_EMUL_OPEN);
	zassert_not_null(strstr(run("emul eval jumper get"), "p46=0"));
	run("emul eval jumper set p46 1");
	zassert_equal(eval_emul_jumper_get(board, EVAL_EMUL_P46), EVAL_EMUL_CLOSED);

	run_fails("emul eval jumper set p99 open");
	run_fails("emul eval jumper set p36 2");
}

ZTEST(eval_ad74416h_ardz_emul_shell, test_supply_and_temp)
{
	run("emul eval supply off");
	zassert_equal(eval_emul_supply_get(board), 0);
	zassert_not_null(strstr(run("emul eval led"), "ds7=0"));

	run("emul eval supply on 19.2");
	zassert_equal(eval_emul_supply_get(board), 19200000);
	zassert_not_null(strstr(run("emul eval supply"), "supply_uv=19200000"));

	run("emul eval temp 40000");
	zassert_not_null(strstr(run("emul eval stats"), "resets=1"));
	run_fails("emul eval temp hot");
}

ZTEST(eval_ad74416h_ardz_emul_shell, test_wave)
{
	struct eval_emul_load load;
	int fd = eval_emul_native_create("shell_wave.pwl");

	zassert_true(fd >= 0);
	zassert_ok(eval_emul_native_write(fd, "0 1.5\n", 6));
	eval_emul_native_close(fd);

	run("emul eval wave load b.op shell_wave.pwl");
	run("emul eval wave start b.op loop");
	zassert_ok(eval_emul_load_get(board, 1, EVAL_EMUL_TERM_OP, &load));
	zassert_equal(load.type, EVAL_EMUL_LOAD_VSRC);
	zassert_not_null(strstr(run("emul eval node b lf"), "lf_b_uv=149"));
	run("emul eval wave stop b.op");

	run_fails("emul eval wave load x.op shell_wave.pwl");
	run_fails("emul eval wave load b.op missing.pwl");
	run_fails("emul eval wave start b.op");
}

ZTEST(eval_ad74416h_ardz_emul_shell, test_rec)
{
	struct eval_emul_rec_info info;

	run("emul eval rec add dac_c gpio_d");
	zassert_ok(eval_emul_rec_info(board, EVAL_EMUL_SIGNAL_GPIO_D, &info));
	zassert_true(info.selected);
	run("emul eval rec opts 5 20");
	run("emul eval rec start");
	run("emul eval gpio set d 1");
	run("emul eval rec stop");
	zassert_not_null(strstr(run("emul eval rec list"), "dac_c points=1 dropped=0"));
	run("emul eval rec write shell_rec");
	run("emul eval rec write shell_rec pwl");
	run("emul eval rec remove dac_c");
	run("emul eval rec clear");

	run_fails("emul eval rec add dac_x");
	run_fails("emul eval rec write shell_rec xyz");
	run_fails("emul eval rec opts -1 10");
}
