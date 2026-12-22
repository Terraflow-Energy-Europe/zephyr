/*
 * Copyright (c) 2026 Terraflow Energy Europe
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * SPICE source export for the EVAL-AD74416H-ARDZ board emulator: records the
 * DAC outputs and GPIO_x levels the application drives, and writes them as
 * PWL files and a netlist fragment.
 *
 * Points are stored when a value changes. A change is written as a step: the
 * old value just before the change and the new value at it, so a simulator
 * does not see a ramp between points. Values are kept as integers and
 * formatted without floating point printf support.
 */

#include <errno.h>
#include <stdio.h>
#include <string.h>

#include <zephyr/logging/log.h>

#include "eval_ad74416h_ardz_emul_priv.h"
#include "eval_ad74416h_ardz_emul_native.h"

#include "cmdline.h"
#include "soc.h"

LOG_MODULE_DECLARE(eval_ad74416h_ardz_emul, CONFIG_EVAL_AD74416H_ARDZ_EMUL_LOG_LEVEL);

#define DEFAULT_VHIGH_UV 3300000
#define DEFAULT_TRISE_NS 10
/* A DAC change is a step this long */
#define DAC_STEP_NS      1
/* Point pairs per netlist line */
#define INC_PAIRS_PER_LINE 4

static const char *const signal_names[EVAL_EMUL_SIGNAL_COUNT] = {
	"dac_a",  "dac_b",  "dac_c",  "dac_d",  "gpio_a",
	"gpio_b", "gpio_c", "gpio_d", "gpio_e", "gpio_f",
};

/* Command line: --eval_rec=<signal>[,<signal>...]:<prefix> */
static char *boot_rec;
static char *boot_rec_prefix;
static const struct device *boot_rec_dev;

const char *eval_emul_signal_name(enum eval_emul_signal signal)
{
	return (unsigned int)signal < EVAL_EMUL_SIGNAL_COUNT ? signal_names[signal] : NULL;
}

int eval_emul_signal_find(const char *name)
{
	for (int i = 0; i < EVAL_EMUL_SIGNAL_COUNT; i++) {
		if (strcmp(name, signal_names[i]) == 0) {
			return i;
		}
	}

	return -EINVAL;
}

static bool is_gpio(int signal)
{
	return signal >= EVAL_EMUL_SIGNAL_GPIO_A;
}

static const struct eval_rec_point *rec_point(const struct eval_rec *r, uint32_t i)
{
	return &r->points[(r->head + i) % ARRAY_SIZE(r->points)];
}

/* Store a value when it differs from the last one */
static void rec_add(struct eval_emul_data *data, int signal, int64_t value)
{
	struct eval_rec *r = &data->rec[signal];
	struct eval_rec_point *p;

	if (!data->rec_running || !r->selected) {
		return;
	}
	if (r->count > 0 && rec_point(r, r->count - 1)->value == value) {
		return;
	}

	if (r->count == ARRAY_SIZE(r->points)) {
		/* Full: drop the oldest */
		r->head = (r->head + 1) % ARRAY_SIZE(r->points);
		r->count--;
		r->dropped++;
	}

	p = &r->points[(r->head + r->count) % ARRAY_SIZE(r->points)];
	p->t_ns = eval_emul_now_ns() - data->rec_start_ns;
	p->value = value;
	r->count++;
}

static void rec_drive_value(struct eval_emul_data *data, uint8_t ch,
			    const struct ad74416h_emul_drive *drive)
{
	struct eval_rec *r = &data->rec[EVAL_EMUL_SIGNAL_DAC_A + ch];
	int64_t value = 0;

	switch (drive->func) {
	case AD74416H_CH_FUNC_VOUT:
		value = (int64_t)drive->vout_uv * 1000;
		r->current = false;
		break;
	case AD74416H_CH_FUNC_IOUT:
	case AD74416H_CH_FUNC_IOUT_HART:
		value = (int64_t)drive->iout_ua * 1000;
		r->current = true;
		break;
	default:
		break;
	}

	rec_add(data, EVAL_EMUL_SIGNAL_DAC_A + ch, value);
}

void eval_rec_drive(struct eval_emul_data *data, uint8_t ch,
		    const struct ad74416h_emul_drive *drive)
{
	rec_drive_value(data, ch, drive);
}

void eval_rec_gpio(struct eval_emul_data *data, uint8_t pin, bool level, bool driven)
{
	rec_add(data, EVAL_EMUL_SIGNAL_GPIO_A + pin, driven && level);
}

int eval_emul_rec_select(const struct device *dev, enum eval_emul_signal signal, bool on)
{
	struct eval_emul_data *data = dev->data;

	if ((unsigned int)signal >= EVAL_EMUL_SIGNAL_COUNT) {
		return -EINVAL;
	}

	k_mutex_lock(&data->lock, K_FOREVER);
	data->rec[signal].selected = on;
	k_mutex_unlock(&data->lock);

	return 0;
}

static void rec_clear_locked(struct eval_emul_data *data)
{
	ARRAY_FOR_EACH_PTR(data->rec, r) {
		r->head = 0;
		r->count = 0;
		r->dropped = 0;
	}
}

void eval_emul_rec_start(const struct device *dev)
{
	struct eval_emul_data *data = dev->data;

	k_mutex_lock(&data->lock, K_FOREVER);
	rec_clear_locked(data);
	data->rec_start_ns = eval_emul_now_ns();
	data->rec_running = true;

	/* Start each signal at its present value */
	for (uint8_t ch = 0; ch < NUM_CH; ch++) {
		rec_drive_value(data, ch, &data->drive[ch]);
	}
	for (uint8_t pin = 0; pin < NUM_GPIO; pin++) {
		eval_rec_gpio(data, pin, data->gpio_level[pin], data->gpio_driven[pin]);
	}
	k_mutex_unlock(&data->lock);
}

void eval_emul_rec_stop(const struct device *dev)
{
	struct eval_emul_data *data = dev->data;

	k_mutex_lock(&data->lock, K_FOREVER);
	data->rec_running = false;
	k_mutex_unlock(&data->lock);
}

void eval_emul_rec_clear(const struct device *dev)
{
	struct eval_emul_data *data = dev->data;

	k_mutex_lock(&data->lock, K_FOREVER);
	rec_clear_locked(data);
	k_mutex_unlock(&data->lock);
}

void eval_emul_rec_gpio_opts(const struct device *dev, int32_t vhigh_uv, uint32_t trise_ns)
{
	struct eval_emul_data *data = dev->data;

	k_mutex_lock(&data->lock, K_FOREVER);
	data->rec_vhigh_uv = vhigh_uv;
	data->rec_trise_ns = MAX(trise_ns, 1);
	k_mutex_unlock(&data->lock);
}

int eval_emul_rec_info(const struct device *dev, enum eval_emul_signal signal,
		       struct eval_emul_rec_info *info)
{
	struct eval_emul_data *data = dev->data;
	const struct eval_rec *r;

	if ((unsigned int)signal >= EVAL_EMUL_SIGNAL_COUNT) {
		return -EINVAL;
	}

	k_mutex_lock(&data->lock, K_FOREVER);
	r = &data->rec[signal];
	info->selected = r->selected;
	info->points = r->count;
	info->dropped = r->dropped;
	k_mutex_unlock(&data->lock);

	return 0;
}

/* Buffered output to a host file */
struct writer {
	int fd;
	int err;
	size_t len;
	char buf[256];
};

static void w_flush(struct writer *w)
{
	if (w->len > 0 && w->err == 0 && eval_emul_native_write(w->fd, w->buf, w->len) < 0) {
		w->err = -EIO;
	}
	w->len = 0;
}

static void w_str(struct writer *w, const char *s)
{
	while (*s != '\0') {
		if (w->len == sizeof(w->buf)) {
			w_flush(w);
		}
		w->buf[w->len++] = *s++;
	}
}

/* A value in units of 1e-9 as a decimal with nine places: 1500000000 is "1.500000000" */
static void w_nano(struct writer *w, int64_t v)
{
	char tmp[32];
	char *p = &tmp[sizeof(tmp) - 1];
	uint64_t u = v < 0 ? -(uint64_t)v : (uint64_t)v;

	*p = '\0';
	for (int digit = 0; digit < 10 || u > 0; digit++) {
		if (digit == 9) {
			*--p = '.';
		}
		*--p = '0' + (u % 10);
		u /= 10;
	}
	if (v < 0) {
		*--p = '-';
	}

	w_str(w, p);
}

/* Value of a point in units of 1e-9 V or A */
static int64_t point_value(const struct eval_emul_data *data, int signal,
			   const struct eval_rec_point *p)
{
	return is_gpio(signal) ? p->value * data->rec_vhigh_uv * 1000LL : p->value;
}

/*
 * Write the points of a signal as time-value pairs, each change as a step.
 * In a netlist (inc), pairs go on continuation lines.
 */
static void w_points(struct writer *w, const struct eval_emul_data *data, int signal, bool inc)
{
	const struct eval_rec *r = &data->rec[signal];
	int64_t step = is_gpio(signal) ? data->rec_trise_ns : DAC_STEP_NS;
	int pairs = 0;

	for (uint32_t i = 0; i < r->count; i++) {
		const struct eval_rec_point *p = rec_point(r, i);
		int64_t pt[2][2];
		int n = 0;

		if (i > 0) {
			const struct eval_rec_point *prev = rec_point(r, i - 1);

			/* Hold the old value until just before the change */
			if (p->t_ns - step > prev->t_ns) {
				pt[n][0] = p->t_ns - step;
				pt[n][1] = point_value(data, signal, prev);
				n++;
			}
		}
		pt[n][0] = p->t_ns;
		pt[n][1] = point_value(data, signal, p);
		n++;

		for (int k = 0; k < n; k++) {
			if (inc) {
				w_str(w, pairs % INC_PAIRS_PER_LINE == 0 ? "\n+ " : " ");
			}
			w_nano(w, pt[k][0]);
			w_str(w, " ");
			w_nano(w, pt[k][1]);
			if (!inc) {
				w_str(w, "\n");
			}
			pairs++;
		}
	}
}

static int w_open(struct writer *w, const char *path)
{
	w->len = 0;
	w->err = 0;
	w->fd = eval_emul_native_create(path);
	if (w->fd < 0) {
		LOG_ERR("Cannot write %s", path);
		return -EIO;
	}

	return 0;
}

static int w_close(struct writer *w)
{
	w_flush(w);
	eval_emul_native_close(w->fd);
	return w->err;
}

static void upper(char *dst, const char *src)
{
	while (*src != '\0') {
		*dst++ = (*src >= 'a' && *src <= 'z') ? *src - 'a' + 'A' : *src;
		src++;
	}
	*dst = '\0';
}

static int write_inc(const struct eval_emul_data *data, const char *prefix)
{
	struct writer w;
	char path[256];
	int ret;

	snprintf(path, sizeof(path), "%s.inc", prefix);
	ret = w_open(&w, path);
	if (ret < 0) {
		return ret;
	}

	w_str(&w, "* EVAL-AD74416H-ARDZ emulator: outputs recorded from the application\n"
		  "* DAC: volts in VOUT, amps in IOUT, 0 otherwise. GPIO_x: 0 V when not\n"
		  "* driven by the AD74416H. Times in seconds from the start of recording.\n");

	for (int s = 0; s < EVAL_EMUL_SIGNAL_COUNT; s++) {
		const struct eval_rec *r = &data->rec[s];
		char name[8];

		if (!r->selected || r->count == 0) {
			continue;
		}

		upper(name, signal_names[s]);
		if (!is_gpio(s) && r->current) {
			/* Current flows out of the source into the node */
			w_str(&w, "I");
			w_str(&w, name);
			w_str(&w, " 0 ");
			w_str(&w, signal_names[s]);
		} else {
			w_str(&w, "V");
			w_str(&w, name);
			w_str(&w, " ");
			w_str(&w, signal_names[s]);
			w_str(&w, " 0");
		}
		w_str(&w, " PWL(");
		w_points(&w, data, s, true);
		w_str(&w, " )\n");
	}

	return w_close(&w);
}

static int write_pwl(const struct eval_emul_data *data, const char *prefix, int signal)
{
	struct writer w;
	char path[256];
	int ret;

	snprintf(path, sizeof(path), "%s_%s.pwl", prefix, signal_names[signal]);
	ret = w_open(&w, path);
	if (ret < 0) {
		return ret;
	}

	w_points(&w, data, signal, false);
	return w_close(&w);
}

/* Write without locking, for the exit hook when the kernel no longer runs */
static int rec_write(const struct eval_emul_data *data, const char *prefix, uint8_t what)
{
	bool any = false;
	int ret = 0;

	for (int s = 0; s < EVAL_EMUL_SIGNAL_COUNT; s++) {
		if (!data->rec[s].selected) {
			continue;
		}
		any = true;
		if ((what & EVAL_EMUL_REC_PWL) != 0 && data->rec[s].count > 0) {
			ret = write_pwl(data, prefix, s);
			if (ret < 0) {
				return ret;
			}
		}
	}

	if (!any) {
		return -ENODATA;
	}

	if ((what & EVAL_EMUL_REC_INC) != 0) {
		ret = write_inc(data, prefix);
	}

	return ret;
}

int eval_emul_rec_write(const struct device *dev, const char *prefix, uint8_t what)
{
	struct eval_emul_data *data = dev->data;
	int ret;

	k_mutex_lock(&data->lock, K_FOREVER);
	ret = rec_write(data, prefix, what);
	k_mutex_unlock(&data->lock);

	return ret;
}

void eval_rec_reset(const struct device *dev)
{
	struct eval_emul_data *data = dev->data;

	k_mutex_lock(&data->lock, K_FOREVER);
	data->rec_running = false;
	rec_clear_locked(data);
	ARRAY_FOR_EACH_PTR(data->rec, r) {
		r->selected = false;
		r->current = false;
	}
	data->rec_vhigh_uv = DEFAULT_VHIGH_UV;
	data->rec_trise_ns = DEFAULT_TRISE_NS;
	k_mutex_unlock(&data->lock);
}

void eval_rec_init(const struct device *dev)
{
	char *sep;
	char *name;

	eval_rec_reset(dev);

	if (boot_rec == NULL) {
		return;
	}

	sep = strrchr(boot_rec, ':');
	if (sep == NULL || sep[1] == '\0') {
		LOG_ERR("--eval_rec must be <signal>[,<signal>...]:<prefix>");
		return;
	}
	*sep = '\0';
	boot_rec_prefix = sep + 1;

	for (name = boot_rec; name != NULL; name = sep) {
		int s;

		sep = strchr(name, ',');
		if (sep != NULL) {
			*sep++ = '\0';
		}
		s = eval_emul_signal_find(name);
		if (s < 0) {
			LOG_ERR("--eval_rec: unknown signal %s", name);
			return;
		}
		(void)eval_emul_rec_select(dev, s, true);
	}

	boot_rec_dev = dev;
	eval_emul_rec_start(dev);
}

static void rec_native_exit(void)
{
	if (boot_rec_dev != NULL) {
		(void)rec_write(boot_rec_dev->data, boot_rec_prefix,
				EVAL_EMUL_REC_PWL | EVAL_EMUL_REC_INC);
	}
}

static void rec_native_options(void)
{
	static struct args_struct_t options[] = {
		{.option = "eval_rec",
		 .name = "signals:prefix",
		 .type = 's',
		 .dest = (void *)&boot_rec,
		 .descript = "EVAL-AD74416H-ARDZ emulator: record signals (dac_a ... dac_d, "
			     "gpio_a ... gpio_f, comma separated) from boot, and write them as "
			     "SPICE sources to <prefix>_<signal>.pwl and <prefix>.inc at exit"},
		ARG_TABLE_ENDMARKER,
	};

	native_add_command_line_opts(options);
}

NATIVE_TASK(rec_native_options, PRE_BOOT_1, 1);
NATIVE_TASK(rec_native_exit, ON_EXIT, 1);
