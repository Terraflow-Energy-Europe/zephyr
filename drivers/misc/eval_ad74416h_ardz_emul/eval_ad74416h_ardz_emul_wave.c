/*
 * Copyright (c) 2026 Terraflow Energy Europe
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Waveform replay for the EVAL-AD74416H-ARDZ board emulator: terminal sources
 * and GPIO_x lines follow waveform files read from the host, for example
 * exported from a SPICE simulation.
 *
 * A source waveform is evaluated when the network is solved, that is at each
 * conversion. A GPIO_x waveform is evaluated by a work item scheduled at each
 * threshold crossing, so the line changes when the waveform crosses.
 */

#include <ctype.h>
#include <errno.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include <zephyr/logging/log.h>

#include "eval_ad74416h_ardz_emul_priv.h"
#include "eval_ad74416h_ardz_emul_native.h"

#include "cmdline.h"
#include "soc.h"

LOG_MODULE_DECLARE(eval_ad74416h_ardz_emul, CONFIG_EVAL_AD74416H_ARDZ_EMUL_LOG_LEVEL);

/* Command line: --eval_wave=<target>=<path> [--eval_wave_loop] */
static char *boot_wave;
static bool boot_wave_loop;

static bool is_source(enum eval_emul_wave_kind kind)
{
	return kind == EVAL_EMUL_WAVE_VSRC || kind == EVAL_EMUL_WAVE_ISRC;
}

static bool target_valid(const struct eval_emul_wave_target *target)
{
	if (is_source(target->kind)) {
		return target->index < NUM_CH && (unsigned int)target->term < EVAL_EMUL_TERM_COUNT;
	}

	return target->kind == EVAL_EMUL_WAVE_GPIO && target->index < NUM_GPIO;
}

/* Sources match by terminal, whether voltage or current */
static bool target_match(const struct eval_emul_wave_target *a,
			 const struct eval_emul_wave_target *b)
{
	if (is_source(a->kind) != is_source(b->kind) || a->index != b->index) {
		return false;
	}

	return !is_source(a->kind) || a->term == b->term;
}

static struct eval_wave *wave_find(struct eval_emul_data *data,
				   const struct eval_emul_wave_target *target)
{
	ARRAY_FOR_EACH_PTR(data->waves, w) {
		if (w->used && target_match(&w->target, target)) {
			return w;
		}
	}

	return NULL;
}

int eval_emul_wave_target_parse(const char *str, struct eval_emul_wave_target *target)
{
	static const char *const terms[EVAL_EMUL_TERM_COUNT] = {"op", "isp", "isn"};
	size_t len = strlen(str);

	/* gpio_a to gpio_f */
	if (len == 6 && strncmp(str, "gpio_", 5) == 0 && str[5] >= 'a' && str[5] <= 'f') {
		*target = (struct eval_emul_wave_target){EVAL_EMUL_WAVE_GPIO, str[5] - 'a'};
		return 0;
	}

	/* <a-d>.<op|isp|isn>[:i] */
	if (len < 4 || str[0] < 'a' || str[0] > 'd' || str[1] != '.') {
		return -EINVAL;
	}

	target->index = str[0] - 'a';
	target->kind = EVAL_EMUL_WAVE_VSRC;
	if (len > 2 && strcmp(&str[len - 2], ":i") == 0) {
		target->kind = EVAL_EMUL_WAVE_ISRC;
		len -= 2;
	}

	for (int t = 0; t < EVAL_EMUL_TERM_COUNT; t++) {
		if (len - 2 == strlen(terms[t]) && strncmp(&str[2], terms[t], len - 2) == 0) {
			target->term = t;
			return 0;
		}
	}

	return -EINVAL;
}

/* A number with an optional SPICE scale suffix and unit, such as 10m or 2.5us */
static bool parse_number(const char **p, double *out)
{
	static const struct {
		const char *suffix;
		double scale;
	} scales[] = {
		{"meg", 1e6}, {"f", 1e-15}, {"p", 1e-12}, {"n", 1e-9}, {"u", 1e-6},
		{"m", 1e-3},  {"k", 1e3},   {"g", 1e9},
	};
	char *end;
	double v = strtod(*p, &end);

	if (end == *p) {
		return false;
	}

	ARRAY_FOR_EACH(scales, i) {
		size_t n = strlen(scales[i].suffix);
		size_t k;

		for (k = 0; k < n; k++) {
			if (tolower((unsigned char)end[k]) != scales[i].suffix[k]) {
				break;
			}
		}
		if (k == n) {
			v *= scales[i].scale;
			end += n;
			break;
		}
	}

	/* Units such as s, V or A */
	while (isalpha((unsigned char)*end)) {
		end++;
	}

	*p = end;
	*out = v;
	return true;
}

static bool is_separator(char c)
{
	return c == ' ' || c == '\t' || c == ',' || c == '\r';
}

/* Parse a waveform file into a slot. Returns the number of points or -errno. */
static int wave_parse(struct eval_wave *w, const char *text, int column)
{
	const char *p = text;
	uint32_t n = 0;

	while (*p != '\0') {
		const char *eol = strchr(p, '\n');
		const char *line_end = eol != NULL ? eol : p + strlen(p);
		double fields[2] = {0};
		int field = 0;
		bool numeric = true;

		while (p < line_end && is_separator(*p)) {
			p++;
		}

		if (p < line_end && *p != '*' && *p != ';' && *p != '#') {
			for (int f = 0; f <= column && p < line_end; f++) {
				double val;

				if (!parse_number(&p, &val)) {
					numeric = false;
					break;
				}
				if (f == 0) {
					fields[0] = val;
				} else if (f == column) {
					fields[1] = val;
				}
				field = f + 1;
				while (p < line_end && is_separator(*p)) {
					p++;
				}
			}

			/* Headers and other text are skipped */
			if (numeric && field > 0) {
				if (field <= column) {
					LOG_ERR("Line without column %d", column);
					return -EINVAL;
				}
				if (n == ARRAY_SIZE(w->t)) {
					return -E2BIG;
				}
				if (n > 0 && fields[0] < w->t[n - 1]) {
					LOG_ERR("Time goes back at point %u", n);
					return -EINVAL;
				}
				w->t[n] = fields[0];
				w->v[n] = fields[1];
				n++;
			}
		}

		p = eol != NULL ? eol + 1 : line_end;
	}

	return n > 0 ? (int)n : -EINVAL;
}

/* Waveform time in seconds for a time since the start, wrapped when looping */
static double wave_time(const struct eval_wave *w, double t)
{
	double period = w->t[w->n - 1];

	if (w->loop && period > 0 && t >= period) {
		t = fmod(t, period);
	}

	return t;
}

static double wave_at(const struct eval_wave *w, double t)
{
	uint32_t lo = 0;
	uint32_t hi = w->n - 1;

	t = wave_time(w, t);
	if (t <= w->t[0]) {
		return w->v[0];
	}
	if (t >= w->t[hi]) {
		return w->v[hi];
	}

	/* t[lo] <= t < t[hi] */
	while (hi - lo > 1) {
		uint32_t mid = (lo + hi) / 2;

		if (w->t[mid] <= t) {
			lo = mid;
		} else {
			hi = mid;
		}
	}

	if (w->t[hi] == w->t[lo]) {
		return w->v[hi];
	}

	return w->v[lo] + (w->v[hi] - w->v[lo]) * (t - w->t[lo]) / (w->t[hi] - w->t[lo]);
}

static double wave_elapsed(const struct eval_wave *w)
{
	return w->running ? (eval_emul_now_ns() - w->start_ns) / 1e9 : 0.0;
}

static bool gpio_level(double v)
{
	return v > EVAL_EMUL_GPIO_THRESHOLD_V;
}

/*
 * Seconds from t until a GPIO waveform's level differs from level, or a
 * negative value if it never does.
 */
static double next_change(const struct eval_wave *w, double t, bool level)
{
	double period = w->t[w->n - 1];
	double base = 0;
	double tl = t;

	if (w->loop && period > 0) {
		base = floor(t / period) * period;
		tl = t - base;
	}

	for (int pass = 0; pass < 2; pass++) {
		for (uint32_t i = 0; i + 1 < w->n; i++) {
			double t0 = w->t[i];
			double t1 = w->t[i + 1];
			double v0 = w->v[i];
			double v1 = w->v[i + 1];
			double tc;

			if (t1 <= tl || gpio_level(v1) == level) {
				continue;
			}

			/* The level changes in this segment: find where it crosses */
			if (t1 == t0 || v1 == v0) {
				tc = t1;
			} else {
				tc = t0 + (EVAL_EMUL_GPIO_THRESHOLD_V - v0) * (t1 - t0) / (v1 - v0);
			}
			return base + MAX(tc, tl) - t;
		}

		if (!w->loop || period <= 0) {
			break;
		}

		/* From the last point back to the first at the end of the period */
		base += period;
		tl = 0;
		if (gpio_level(w->v[0]) != level) {
			return base - t;
		}
	}

	return -1;
}

/* Update the GPIO_x lines that waveforms drive, then wait for the next change */
static void wave_work_handler(struct k_work *work)
{
	struct k_work_delayable *dwork = k_work_delayable_from_work(work);
	struct eval_emul_data *data = CONTAINER_OF(dwork, struct eval_emul_data, wave_work);
	double next = -1;

	k_mutex_lock(&data->lock, K_FOREVER);

	ARRAY_FOR_EACH_PTR(data->waves, w) {
		double t;
		bool level;
		double dt;

		if (!w->used || !w->running || w->target.kind != EVAL_EMUL_WAVE_GPIO) {
			continue;
		}

		t = wave_elapsed(w);
		level = gpio_level(wave_at(w, t));
		data->gpio_wave[w->target.index] = level;

		dt = next_change(w, t, level);
		if (dt >= 0 && (next < 0 || dt < next)) {
			next = dt;
		}
	}

	k_mutex_unlock(&data->lock);

	eval_emul_gpio_apply(data->dev);

	if (next >= 0) {
		/* Just past the crossing, so the level has changed */
		k_work_reschedule(dwork, K_NSEC((int64_t)(next * 1e9) + 1));
	}
}

bool eval_wave_source(struct eval_emul_data *data, uint8_t ch, enum eval_emul_term term,
		      double *value)
{
	ARRAY_FOR_EACH_PTR(data->waves, w) {
		if (w->used && is_source(w->target.kind) && w->target.index == ch &&
		    w->target.term == term) {
			*value = wave_at(w, wave_elapsed(w));
			return true;
		}
	}

	return false;
}

int eval_emul_wave_load(const struct device *dev, const struct eval_emul_wave_target *target,
			const char *path, int column)
{
	struct eval_emul_data *data = dev->data;
	struct eval_wave *w;
	char *text;
	int n;

	if (!target_valid(target) || column < 1) {
		return -EINVAL;
	}

	/* Take the target's slot, or a free one */
	k_mutex_lock(&data->lock, K_FOREVER);
	if (is_source(target->kind) && eval_spice_active(data)) {
		/* The netlist describes what is on the terminals */
		k_mutex_unlock(&data->lock);
		return -EBUSY;
	}
	w = wave_find(data, target);
	if (w == NULL) {
		ARRAY_FOR_EACH_PTR(data->waves, free_w) {
			if (!free_w->used) {
				w = free_w;
				break;
			}
		}
	}
	if (w != NULL) {
		w->used = false;
		w->running = false;
	}
	if (target->kind == EVAL_EMUL_WAVE_GPIO) {
		data->gpio_wave[target->index] = -1;
	}
	k_mutex_unlock(&data->lock);

	if (w == NULL) {
		return -ENOMEM;
	}

	if (eval_emul_native_read(path, &text) < 0) {
		LOG_ERR("Cannot read %s", path);
		return -ENOENT;
	}
	n = wave_parse(w, text, column);
	eval_emul_native_free(text);
	if (n < 0) {
		LOG_ERR("%s: no waveform (%d)", path, n);
		return n;
	}

	k_mutex_lock(&data->lock, K_FOREVER);
	w->target = *target;
	w->n = n;
	w->used = true;
	if (is_source(target->kind)) {
		struct eval_emul_load *load = &data->loads[target->index][target->term];
		enum eval_emul_load_type type = target->kind == EVAL_EMUL_WAVE_VSRC
							? EVAL_EMUL_LOAD_VSRC
							: EVAL_EMUL_LOAD_ISRC;

		if (load->type != type) {
			*load = (struct eval_emul_load){type, w->v[0], 0};
		}
	}
	k_mutex_unlock(&data->lock);

	LOG_DBG("%s: %d points over %d ms", path, n, (int)(w->t[n - 1] * 1000));
	return 0;
}

int eval_emul_wave_start(const struct device *dev, const struct eval_emul_wave_target *target,
			 bool loop)
{
	struct eval_emul_data *data = dev->data;
	struct eval_wave *w;

	k_mutex_lock(&data->lock, K_FOREVER);
	w = wave_find(data, target);
	if (w != NULL) {
		w->loop = loop;
		w->running = true;
		w->start_ns = eval_emul_now_ns();
	}
	k_mutex_unlock(&data->lock);

	if (w == NULL) {
		return -ENOENT;
	}

	if (target->kind == EVAL_EMUL_WAVE_GPIO) {
		k_work_reschedule(&data->wave_work, K_NO_WAIT);
	}

	return 0;
}

int eval_emul_wave_stop(const struct device *dev, const struct eval_emul_wave_target *target)
{
	struct eval_emul_data *data = dev->data;
	struct eval_wave *w;

	k_mutex_lock(&data->lock, K_FOREVER);
	w = wave_find(data, target);
	if (w != NULL) {
		double v = wave_at(w, wave_elapsed(w));

		/* The target keeps its last value */
		if (is_source(w->target.kind)) {
			data->loads[w->target.index][w->target.term].value = v;
		} else {
			data->gpio_injected[w->target.index] = gpio_level(v);
			data->gpio_wave[w->target.index] = -1;
		}
		w->used = false;
		w->running = false;
	}
	k_mutex_unlock(&data->lock);

	if (w == NULL) {
		return -ENOENT;
	}

	eval_emul_gpio_apply(dev);
	return 0;
}

void eval_wave_reset(const struct device *dev)
{
	struct eval_emul_data *data = dev->data;

	(void)k_work_cancel_delayable(&data->wave_work);

	k_mutex_lock(&data->lock, K_FOREVER);
	ARRAY_FOR_EACH_PTR(data->waves, w) {
		w->used = false;
		w->running = false;
	}
	memset(data->gpio_wave, -1, sizeof(data->gpio_wave));
	k_mutex_unlock(&data->lock);
}

void eval_wave_init(const struct device *dev)
{
	struct eval_emul_data *data = dev->data;
	struct eval_emul_wave_target target;
	char *sep;

	k_work_init_delayable(&data->wave_work, wave_work_handler);

	if (boot_wave == NULL) {
		return;
	}

	sep = strchr(boot_wave, '=');
	if (sep == NULL) {
		LOG_ERR("--eval_wave must be <target>=<path>");
		return;
	}
	*sep = '\0';
	if (eval_emul_wave_target_parse(boot_wave, &target) < 0) {
		LOG_ERR("--eval_wave: unknown target %s", boot_wave);
		return;
	}
	if (eval_emul_wave_load(dev, &target, sep + 1, 1) == 0) {
		(void)eval_emul_wave_start(dev, &target, boot_wave_loop);
	}
}

static void wave_native_options(void)
{
	static struct args_struct_t options[] = {
		{.option = "eval_wave",
		 .name = "target=path",
		 .type = 's',
		 .dest = (void *)&boot_wave,
		 .descript = "EVAL-AD74416H-ARDZ emulator: waveform file to play from boot on a "
			     "terminal source (a.op, b.isp:i, ...) or a GPIO_x line (gpio_a, ...)"},
		{.is_switch = true,
		 .option = "eval_wave_loop",
		 .type = 'b',
		 .dest = (void *)&boot_wave_loop,
		 .descript = "Loop the --eval_wave waveform"},
		ARG_TABLE_ENDMARKER,
	};

	native_add_command_line_opts(options);
}

NATIVE_TASK(wave_native_options, PRE_BOOT_1, 1);
