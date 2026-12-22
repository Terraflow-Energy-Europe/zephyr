/*
 * Copyright (c) 2026 Terraflow Energy Europe
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Live ngspice co-simulation for the EVAL-AD74416H-ARDZ board emulator. Built
 * into the native simulator runner, so it uses the host C library, POSIX
 * threads and libngspice, loaded with dlopen() so the build does not need it.
 *
 * ngspice runs a transient analysis of a generated deck: the board around the
 * channel terminals, the AD74416H output stages as behavioural sources that
 * external voltage sources control, and the user's netlist. In its own
 * thread, ngspice calls GetSyncData before and after each time step. There the
 * step is shortened so the analysis lands on the time the emulator asked for,
 * and the thread waits until the emulator asks for a later time. SendData
 * gives the values at each accepted point, which are kept for the emulator to
 * read.
 */

#include <ctype.h>
#include <dlfcn.h>
#include <limits.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <time.h>
#include <unistd.h>

#include "eval_ad74416h_ardz_emul_ngspice_native.h"

/* Shared ngspice API (ngspice manual, chapter 15), declared here so the build
 * does not need its header
 */
struct ngs_vecvalues {
	char *name;
	double creal;
	double cimag;
	bool is_scale;
	bool is_complex;
};

struct ngs_vecvaluesall {
	int veccount;
	int vecindex;
	struct ngs_vecvalues **vecsa;
};

typedef int(ngs_send_char)(char *str, int id, void *user);
typedef int(ngs_send_stat)(char *str, int id, void *user);
typedef int(ngs_controlled_exit)(int status, bool unload, bool quit, int id, void *user);
typedef int(ngs_send_data)(struct ngs_vecvaluesall *all, int count, int id, void *user);
typedef int(ngs_send_init_data)(void *info, int id, void *user);
typedef int(ngs_bg_thread_running)(bool not_running, int id, void *user);
typedef int(ngs_get_vsrc_data)(double *value, double t, char *name, int id, void *user);
typedef int(ngs_get_isrc_data)(double *value, double t, char *name, int id, void *user);
typedef int(ngs_get_sync_data)(double t, double *delta, double olddelta, int redo, int id, int loc,
			       void *user);

static struct {
	void *handle;
	int (*init)(ngs_send_char *send_char, ngs_send_stat *send_stat,
		    ngs_controlled_exit *controlled_exit, ngs_send_data *send_data,
		    ngs_send_init_data *send_init_data, ngs_bg_thread_running *bg_thread_running,
		    void *user);
	int (*init_sync)(ngs_get_vsrc_data *get_vsrc, ngs_get_isrc_data *get_isrc,
			 ngs_get_sync_data *get_sync, int *ident, void *user);
	int (*command)(char *command);
	int (*circ)(char **lines);
	bool (*running)(void);
} ng;

/* Times closer than this are the same; native_sim counts in nanoseconds */
#define T_EPS        1e-9
/* The analysis stops after this much simulated time */
#define T_STOP       1e6
#define ERR_LEN      256
/* Pointers ngspice passes for the external sources, to find them quickly */
#define SRC_CACHE_SZ (EVAL_NGS_CTL_COUNT * 2)

static pthread_mutex_t mu = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t cv = PTHREAD_COND_INITIALIZER;

static struct {
	bool loaded;
	/* ngspice asked to be unloaded: open it again before the next load */
	bool dead;
	/* Stop waiting: the analysis is being halted */
	bool halting;
	/* The background thread ended */
	bool ended;
	/* ngspice may advance up to here */
	double target;
	/* Last accepted time */
	double reached;
	double trestart;
	double ctl[EVAL_NGS_CTL_COUNT];
	bool ctl_changed;
	/* Last accepted values */
	int nvec;
	char **vec_name;
	double *vec_value;
	long points;
	const char *src_ptr[SRC_CACHE_SZ];
	int src_idx[SRC_CACHE_SZ];
	int src_cached;
	char err[ERR_LEN];
	/* ngspice dropped a netlist line */
	bool ignored;
	bool verbose;
} s;

static const char *const ch_ctl_name[EVAL_NGS_PER_CH] = {
	[EVAL_NGS_SET] = "set",   [EVAL_NGS_ILIM] = "ilim",   [EVAL_NGS_SEL4W] = "sel4w",
	[EVAL_NGS_ISET] = "iset", [EVAL_NGS_GHF] = "ghf",     [EVAL_NGS_VHF] = "vhf",
	[EVAL_NGS_GLF] = "glf",   [EVAL_NGS_CLAMP] = "clamp",
};

/* Name of the node an external source sets, "ev_set_a" */
static void ctl_node(int k, char *buf, size_t len)
{
	if (k < EVAL_NGS_CTL_GPIO(0)) {
		snprintf(buf, len, "ev_%s_%c", ch_ctl_name[k % EVAL_NGS_PER_CH],
			 'a' + k / EVAL_NGS_PER_CH);
	} else if (k < EVAL_NGS_CTL_VMAX) {
		snprintf(buf, len, "ev_gl_%c", 'a' + k - EVAL_NGS_CTL_GPIO(0));
	} else {
		snprintf(buf, len, "ev_vmax");
	}
}

/* Callbacks, from ngspice's threads */

static int cb_char(char *str, int id, void *user)
{
	(void)id;
	(void)user;

	if (s.verbose) {
		fprintf(stderr, "ngspice: %s\n", str);
	}
	/* ngspice warns, and goes on, when it cannot use a netlist line */
	if (strncmp(str, "stderr ", 7) == 0 &&
	    (strstr(str, "rror") != NULL || strstr(str, "ignored") != NULL)) {
		pthread_mutex_lock(&mu);
		snprintf(s.err, sizeof(s.err), "%s", str + 7);
		s.ignored = s.ignored || strstr(str, "ignored") != NULL;
		pthread_mutex_unlock(&mu);
	}

	return 0;
}

static int cb_stat(char *str, int id, void *user)
{
	(void)str;
	(void)id;
	(void)user;

	return 0;
}

static int cb_exit(int status, bool unload, bool quit, int id, void *user)
{
	(void)unload;
	(void)quit;
	(void)id;
	(void)user;

	pthread_mutex_lock(&mu);
	s.dead = true;
	s.ended = true;
	if (s.err[0] == '\0') {
		snprintf(s.err, sizeof(s.err), "ngspice exited with status %d", status);
	}
	pthread_cond_broadcast(&cv);
	pthread_mutex_unlock(&mu);

	return 0;
}

static void vec_free(void)
{
	for (int i = 0; i < s.nvec; i++) {
		free(s.vec_name[i]);
	}
	free(s.vec_name);
	free(s.vec_value);
	s.vec_name = NULL;
	s.vec_value = NULL;
	s.nvec = 0;
}

static int cb_data(struct ngs_vecvaluesall *all, int count, int id, void *user)
{
	(void)count;
	(void)id;
	(void)user;

	pthread_mutex_lock(&mu);

	if (s.vec_name == NULL && all->veccount > 0) {
		s.vec_name = calloc(all->veccount, sizeof(char *));
		s.vec_value = calloc(all->veccount, sizeof(double));
		if (s.vec_name != NULL && s.vec_value != NULL) {
			s.nvec = all->veccount;
			for (int i = 0; i < s.nvec; i++) {
				s.vec_name[i] = strdup(all->vecsa[i]->name);
			}
		}
	}

	for (int i = 0; i < s.nvec && i < all->veccount; i++) {
		s.vec_value[i] = all->vecsa[i]->creal;
	}
	s.points++;

	pthread_mutex_unlock(&mu);
	return 0;
}

static int cb_init_data(void *info, int id, void *user)
{
	(void)info;
	(void)id;
	(void)user;

	return 0;
}

static int cb_bg_running(bool not_running, int id, void *user)
{
	(void)id;
	(void)user;

	if (not_running) {
		pthread_mutex_lock(&mu);
		s.ended = true;
		pthread_cond_broadcast(&cv);
		pthread_mutex_unlock(&mu);
	}

	return 0;
}

static int src_index(const char *name)
{
	char node[32];

	for (int i = 0; i < s.src_cached; i++) {
		if (s.src_ptr[i] == name) {
			return s.src_idx[i];
		}
	}

	/* Source "vev_set_a" sets node "ev_set_a" */
	for (int k = 0; k < EVAL_NGS_CTL_COUNT; k++) {
		ctl_node(k, node, sizeof(node));
		if (strcasecmp(name + 1, node) == 0 && tolower((unsigned char)name[0]) == 'v') {
			if (s.src_cached < SRC_CACHE_SZ) {
				s.src_ptr[s.src_cached] = name;
				s.src_idx[s.src_cached] = k;
				s.src_cached++;
			}
			return k;
		}
	}

	return -1;
}

static int cb_vsrc(double *value, double t, char *name, int id, void *user)
{
	int k;

	(void)t;
	(void)id;
	(void)user;

	pthread_mutex_lock(&mu);
	k = src_index(name);
	*value = k >= 0 ? s.ctl[k] : 0.0;
	pthread_mutex_unlock(&mu);

	return 0;
}

static int cb_isrc(double *value, double t, char *name, int id, void *user)
{
	(void)t;
	(void)name;
	(void)id;
	(void)user;

	*value = 0.0;
	return 0;
}

/*
 * loc 0: t is an accepted point and delta the next step. Wait here until the
 * emulator asks for a later time, then shorten the step to land on it.
 * loc 1: a trial step reached t. Redo it shorter if it went past the target.
 */
static int cb_sync(double t, double *delta, double olddelta, int redo, int id, int loc, void *user)
{
	(void)redo;
	(void)id;
	(void)user;

	pthread_mutex_lock(&mu);

	if (loc == 0) {
		s.reached = t;
		pthread_cond_broadcast(&cv);
		while (!s.halting && t >= s.target - T_EPS) {
			pthread_cond_wait(&cv, &mu);
		}
		if (s.ctl_changed) {
			/* A control stepped: restart small, as after a breakpoint */
			if (*delta > s.trestart) {
				*delta = s.trestart;
			}
			s.ctl_changed = false;
		}
		if (!s.halting && t + *delta > s.target) {
			*delta = s.target - t;
		}
		pthread_mutex_unlock(&mu);
		return 0;
	}

	if (!s.halting && t > s.target + T_EPS) {
		*delta = s.target - (t - olddelta);
		pthread_mutex_unlock(&mu);
		return 1;
	}

	pthread_mutex_unlock(&mu);
	return 0;
}

/* Library */

static void lib_close(void)
{
	if (ng.handle != NULL) {
		dlclose(ng.handle);
	}
	memset(&ng, 0, sizeof(ng));
}

static int lib_open(void)
{
	const char *path = getenv("EVAL_EMUL_NGSPICE_LIB");
	int ident = 0;

	if (s.dead) {
		lib_close();
		s.dead = false;
	}
	if (ng.handle != NULL) {
		return EVAL_NGS_OK;
	}

	s.verbose = getenv("EVAL_EMUL_NGSPICE_VERBOSE") != NULL;

	if (path != NULL) {
		ng.handle = dlopen(path, RTLD_NOW | RTLD_LOCAL);
	} else {
		ng.handle = dlopen("libngspice.so.0", RTLD_NOW | RTLD_LOCAL);
		if (ng.handle == NULL) {
			ng.handle = dlopen("libngspice.so", RTLD_NOW | RTLD_LOCAL);
		}
	}
	if (ng.handle == NULL) {
		snprintf(s.err, sizeof(s.err), "%s", dlerror());
		return EVAL_NGS_NO_LIB;
	}

	*(void **)&ng.init = dlsym(ng.handle, "ngSpice_Init");
	*(void **)&ng.init_sync = dlsym(ng.handle, "ngSpice_Init_Sync");
	*(void **)&ng.command = dlsym(ng.handle, "ngSpice_Command");
	*(void **)&ng.circ = dlsym(ng.handle, "ngSpice_Circ");
	*(void **)&ng.running = dlsym(ng.handle, "ngSpice_running");
	if (ng.init == NULL || ng.init_sync == NULL || ng.command == NULL || ng.circ == NULL ||
	    ng.running == NULL) {
		snprintf(s.err, sizeof(s.err), "libngspice lacks the shared API");
		lib_close();
		return EVAL_NGS_NO_LIB;
	}

	ng.init(cb_char, cb_stat, cb_exit, cb_data, cb_init_data, cb_bg_running, NULL);
	ng.init_sync(cb_vsrc, cb_isrc, cb_sync, &ident, NULL);

	return EVAL_NGS_OK;
}

static void command(const char *cmd)
{
	char buf[64];

	snprintf(buf, sizeof(buf), "%s", cmd);
	ng.command(buf);
}

/* Deck */

struct deck {
	char **lines;
	int n;
	int cap;
	bool oom;
};

static void deck_add(struct deck *d, const char *fmt, ...)
{
	va_list ap;
	char *line;
	int len;

	if (d->oom) {
		return;
	}
	if (d->n + 2 > d->cap) {
		int cap = d->cap > 0 ? d->cap * 2 : 128;
		char **lines = realloc(d->lines, cap * sizeof(char *));

		if (lines == NULL) {
			d->oom = true;
			return;
		}
		d->lines = lines;
		d->cap = cap;
	}

	va_start(ap, fmt);
	len = vsnprintf(NULL, 0, fmt, ap);
	va_end(ap);
	line = len >= 0 ? malloc(len + 1) : NULL;
	if (line == NULL) {
		d->oom = true;
		return;
	}
	va_start(ap, fmt);
	vsnprintf(line, len + 1, fmt, ap);
	va_end(ap);

	d->lines[d->n++] = line;
	d->lines[d->n] = NULL;
}

static void deck_free(struct deck *d)
{
	for (int i = 0; i < d->n; i++) {
		free(d->lines[i]);
	}
	free(d->lines);
	memset(d, 0, sizeof(*d));
}

/* IBIS I/V tables: volts and amps into the pin, ascending voltage */
struct iv {
	int n;
	double *v;
	double *i;
};

struct ibis_model {
	bool found;
	/* Reference voltages of the tables */
	double pullup_ref;
	double pulldown_ref;
	double power_clamp_ref;
	double gnd_clamp_ref;
	struct iv pullup;
	struct iv pulldown;
	struct iv power_clamp;
	struct iv gnd_clamp;
};

static void iv_free(struct iv *t)
{
	free(t->v);
	free(t->i);
	memset(t, 0, sizeof(*t));
}

static void model_free(struct ibis_model *m)
{
	iv_free(&m->pullup);
	iv_free(&m->pulldown);
	iv_free(&m->power_clamp);
	iv_free(&m->gnd_clamp);
	memset(m, 0, sizeof(*m));
}

/* IBIS number: scale factors are case-sensitive, M is mega and m milli */
static bool ibis_number(const char *str, double *out)
{
	char *end;
	double v = strtod(str, &end);

	if (end == str) {
		return false;
	}

	switch (*end) {
	case 'T':
		v *= 1e12;
		break;
	case 'G':
		v *= 1e9;
		break;
	case 'M':
		v *= 1e6;
		break;
	case 'k':
		v *= 1e3;
		break;
	case 'm':
		v *= 1e-3;
		break;
	case 'u':
		v *= 1e-6;
		break;
	case 'n':
		v *= 1e-9;
		break;
	case 'p':
		v *= 1e-12;
		break;
	case 'f':
		v *= 1e-15;
		break;
	default:
		break;
	}

	*out = v;
	return true;
}

/*
 * Keyword of a line, "[Power Clamp]" as "power clamp": lower case, with
 * underscores as spaces. Returns the text after the bracket, or NULL.
 */
static const char *ibis_keyword(const char *line, char *kw, size_t len)
{
	const char *end;
	size_t n;

	if (line[0] != '[') {
		return NULL;
	}
	end = strchr(line, ']');
	if (end == NULL) {
		return NULL;
	}
	n = end - line - 1;
	if (n >= len) {
		n = len - 1;
	}
	for (size_t i = 0; i < n; i++) {
		char c = line[1 + i];

		kw[i] = c == '_' ? ' ' : tolower((unsigned char)c);
	}
	kw[n] = '\0';

	return end + 1;
}

/* First word after a keyword, into buf */
static void ibis_word(const char *rest, char *buf, size_t len)
{
	size_t n = 0;

	while (isspace((unsigned char)*rest)) {
		rest++;
	}
	while (*rest != '\0' && !isspace((unsigned char)*rest) && n + 1 < len) {
		buf[n++] = *rest++;
	}
	buf[n] = '\0';
}

/* Typical value after a keyword */
static void ibis_typ(const char *rest, double *out)
{
	char word[64];

	if (sscanf(rest, " %63s", word) == 1) {
		(void)ibis_number(word, out);
	}
}

static int iv_add(struct iv *t, double v, double i)
{
	double *nv = realloc(t->v, (t->n + 1) * sizeof(double));
	double *ni;

	if (nv == NULL) {
		return -1;
	}
	t->v = nv;
	ni = realloc(t->i, (t->n + 1) * sizeof(double));
	if (ni == NULL) {
		return -1;
	}
	t->i = ni;

	/* Keep the voltages ascending and distinct, as pwl() requires */
	int k = t->n;

	while (k > 0 && t->v[k - 1] > v) {
		t->v[k] = t->v[k - 1];
		t->i[k] = t->i[k - 1];
		k--;
	}
	if (k > 0 && t->v[k - 1] == v) {
		t->i[k - 1] = i;
		memmove(&t->v[k], &t->v[k + 1], (t->n - k) * sizeof(double));
		memmove(&t->i[k], &t->i[k + 1], (t->n - k) * sizeof(double));
		return 0;
	}
	t->v[k] = v;
	t->i[k] = i;
	t->n++;

	return 0;
}

/* Strip a comment and trailing white space. IBIS comments start with '|'. */
static void ibis_strip(char *line)
{
	char *bar = strchr(line, '|');
	size_t n;

	if (bar != NULL) {
		*bar = '\0';
	}
	n = strlen(line);
	while (n > 0 && isspace((unsigned char)line[n - 1])) {
		line[--n] = '\0';
	}
}

#define IBIS_NAME_LEN 64

/* IBIS reader state */
struct ibis_parse {
	/* Model of each GPIO_x pin, the default of its selector if it names one */
	char pin_model[EVAL_NGS_GPIO][IBIS_NAME_LEN];
	enum {
		SEC_NONE,
		SEC_PIN,
		SEC_SELECTOR,
		SEC_MODEL,
	} sec;
	/* Selector being read, until its first entry */
	char selector[IBIS_NAME_LEN];
	/* Model and table being read, or NULL */
	struct ibis_model *model;
	struct iv *table;
};

/* A [Pin] line: "<pin> <signal> <model> ..." */
static void ibis_pin_line(struct ibis_parse *ps, const char *line)
{
	char name[IBIS_NAME_LEN];
	char model[IBIS_NAME_LEN];
	int p;

	if (sscanf(line, "%*s %63s %63s", name, model) != 2 || strncasecmp(name, "GPIO_", 5) != 0 ||
	    name[6] != '\0') {
		return;
	}

	p = tolower((unsigned char)name[5]) - 'a';
	if (p >= 0 && p < EVAL_NGS_GPIO) {
		memcpy(ps->pin_model[p], model, sizeof(model));
	}
}

/* The first entry of a [Model Selector] is its default model */
static void ibis_selector_line(struct ibis_parse *ps, const char *line)
{
	char model[IBIS_NAME_LEN];

	if (ps->selector[0] == '\0' || sscanf(line, "%63s", model) != 1) {
		return;
	}

	for (int p = 0; p < EVAL_NGS_GPIO; p++) {
		if (strcasecmp(ps->pin_model[p], ps->selector) == 0) {
			memcpy(ps->pin_model[p], model, sizeof(model));
		}
	}
	ps->selector[0] = '\0';
}

/* The model of the first pin that uses it, to read it into */
static struct ibis_model *
ibis_model_start(struct ibis_parse *ps, struct ibis_model models[EVAL_NGS_GPIO], const char *name)
{
	for (int p = 0; p < EVAL_NGS_GPIO; p++) {
		if (strcasecmp(name, ps->pin_model[p]) == 0) {
			model_free(&models[p]);
			models[p].found = true;
			return &models[p];
		}
	}

	return NULL;
}

/* A keyword inside a [Model] */
static void ibis_model_keyword(struct ibis_parse *ps, const char *kw, const char *rest)
{
	struct ibis_model *m = ps->model;

	if (strcmp(kw, "voltage range") == 0) {
		ibis_typ(rest, &m->pullup_ref);
		ibis_typ(rest, &m->power_clamp_ref);
	} else if (strcmp(kw, "pullup reference") == 0) {
		ibis_typ(rest, &m->pullup_ref);
	} else if (strcmp(kw, "pulldown reference") == 0) {
		ibis_typ(rest, &m->pulldown_ref);
	} else if (strcmp(kw, "power clamp reference") == 0) {
		ibis_typ(rest, &m->power_clamp_ref);
	} else if (strcmp(kw, "gnd clamp reference") == 0) {
		ibis_typ(rest, &m->gnd_clamp_ref);
	} else if (strcmp(kw, "pullup") == 0) {
		ps->table = &m->pullup;
	} else if (strcmp(kw, "pulldown") == 0) {
		ps->table = &m->pulldown;
	} else if (strcmp(kw, "power clamp") == 0) {
		ps->table = &m->power_clamp;
	} else if (strcmp(kw, "gnd clamp") == 0) {
		ps->table = &m->gnd_clamp;
	}
}

static void ibis_keyword_line(struct ibis_parse *ps, struct ibis_model models[EVAL_NGS_GPIO],
			      int pass, const char *kw, const char *rest)
{
	char name[IBIS_NAME_LEN];

	ps->table = NULL;

	if (strcmp(kw, "pin") == 0) {
		ps->sec = SEC_PIN;
	} else if (strcmp(kw, "model selector") == 0) {
		ps->sec = SEC_SELECTOR;
		ibis_word(rest, ps->selector, sizeof(ps->selector));
	} else if (strcmp(kw, "model") == 0) {
		ps->sec = SEC_MODEL;
		ibis_word(rest, name, sizeof(name));
		ps->model = pass == 1 ? ibis_model_start(ps, models, name) : NULL;
	} else if (ps->sec == SEC_MODEL && ps->model != NULL) {
		ibis_model_keyword(ps, kw, rest);
	} else if (ps->sec != SEC_MODEL) {
		ps->sec = SEC_NONE;
	}
}

/* A table row: voltage and typical current. "NA" rows are skipped. */
static int ibis_table_line(struct ibis_parse *ps, const char *line)
{
	char vs[IBIS_NAME_LEN];
	char is[IBIS_NAME_LEN];
	double v;
	double i;

	if (sscanf(line, "%63s %63s", vs, is) != 2 || !ibis_number(vs, &v) ||
	    !ibis_number(is, &i)) {
		return EVAL_NGS_OK;
	}

	return iv_add(ps->table, v, i) < 0 ? EVAL_NGS_NO_MEM : EVAL_NGS_OK;
}

static int iv_copy(struct iv *dst, const struct iv *src)
{
	for (int k = 0; k < src->n; k++) {
		if (iv_add(dst, src->v[k], src->i[k]) < 0) {
			return EVAL_NGS_NO_MEM;
		}
	}

	return EVAL_NGS_OK;
}

/* Pins that use a model read for an earlier pin get a copy of it */
static int ibis_share(struct ibis_parse *ps, struct ibis_model models[EVAL_NGS_GPIO])
{
	int ret = EVAL_NGS_OK;

	for (int p = 0; p < EVAL_NGS_GPIO; p++) {
		const struct ibis_model *src = NULL;
		struct ibis_model *dst = &models[p];

		for (int q = 0; q < p && !dst->found; q++) {
			if (models[q].found &&
			    strcasecmp(ps->pin_model[p], ps->pin_model[q]) == 0) {
				src = &models[q];
				break;
			}
		}
		if (src == NULL) {
			continue;
		}

		*dst = (struct ibis_model){
			.found = true,
			.pullup_ref = src->pullup_ref,
			.pulldown_ref = src->pulldown_ref,
			.power_clamp_ref = src->power_clamp_ref,
			.gnd_clamp_ref = src->gnd_clamp_ref,
		};
		ret = iv_copy(&dst->pullup, &src->pullup);
		if (ret == EVAL_NGS_OK) {
			ret = iv_copy(&dst->pulldown, &src->pulldown);
		}
		if (ret == EVAL_NGS_OK) {
			ret = iv_copy(&dst->power_clamp, &src->power_clamp);
		}
		if (ret == EVAL_NGS_OK) {
			ret = iv_copy(&dst->gnd_clamp, &src->gnd_clamp);
		}
		if (ret != EVAL_NGS_OK) {
			break;
		}
	}

	return ret;
}

/*
 * Read the GPIO_x models of an IBIS file. The first pass finds the model each
 * GPIO_x pin uses, by its [Pin] table and through the first entry of a
 * [Model Selector] of that name. The second reads those models.
 */
static int ibis_read(const char *path, struct ibis_model models[EVAL_NGS_GPIO])
{
	struct ibis_parse ps;
	char line[512];
	char kw[IBIS_NAME_LEN];
	int ret = EVAL_NGS_OK;

	memset(&ps, 0, sizeof(ps));

	for (int pass = 0; pass < 2 && ret == EVAL_NGS_OK; pass++) {
		FILE *f = fopen(path, "r");

		if (f == NULL) {
			return EVAL_NGS_BAD_IBIS;
		}
		ps.sec = SEC_NONE;
		ps.model = NULL;
		ps.table = NULL;

		while (ret == EVAL_NGS_OK && fgets(line, sizeof(line), f) != NULL) {
			const char *rest;

			ibis_strip(line);
			rest = ibis_keyword(line, kw, sizeof(kw));
			if (rest != NULL) {
				ibis_keyword_line(&ps, models, pass, kw, rest);
			} else if (line[0] == '\0') {
				continue;
			} else if (pass == 0 && ps.sec == SEC_PIN) {
				ibis_pin_line(&ps, line);
			} else if (pass == 0 && ps.sec == SEC_SELECTOR) {
				ibis_selector_line(&ps, line);
			} else if (pass == 1 && ps.table != NULL) {
				ret = ibis_table_line(&ps, line);
			}
		}

		fclose(f);
	}

	if (ret == EVAL_NGS_OK) {
		ret = ibis_share(&ps, models);
	}

	for (int p = 0; p < EVAL_NGS_GPIO && ret == EVAL_NGS_OK; p++) {
		if (!models[p].found || models[p].pullup.n < 2 || models[p].pulldown.n < 2) {
			snprintf(s.err, sizeof(s.err), "%s: no output model for GPIO_%c", path,
				 'A' + p);
			ret = EVAL_NGS_BAD_IBIS;
		}
	}

	return ret;
}

/*
 * "pwl(<x>, v0,i0, v1,i1, ...)" over continuation lines. The table gives the
 * current into the pin; ngspice extrapolates past its ends.
 */
static void deck_pwl(struct deck *d, const char *prefix, const char *x, const struct iv *t,
		     const char *suffix)
{
	char *buf = NULL;
	size_t len = 0;
	FILE *f = open_memstream(&buf, &len);

	if (f == NULL) {
		d->oom = true;
		return;
	}

	fprintf(f, "%spwl(%s", prefix, x);
	for (int k = 0; k < t->n; k++) {
		fprintf(f, ", %.9g,%.9g", t->v[k], t->i[k]);
		if (k % 6 == 5 && k + 1 < t->n) {
			fclose(f);
			deck_add(d, "%s", buf);
			free(buf);
			buf = NULL;
			f = open_memstream(&buf, &len);
			if (f == NULL) {
				d->oom = true;
				return;
			}
			fprintf(f, "+");
		}
	}
	fprintf(f, ")%s", suffix);
	fclose(f);
	deck_add(d, "%s", buf);
	free(buf);
}

static void deck_gpio_ibis(struct deck *d, int p, const struct ibis_model *m)
{
	char node[16];
	char pre[64];
	char x[64];
	char c = 'a' + p;

	ctl_node(EVAL_NGS_CTL_GPIO(p), node, sizeof(node));

	/*
	 * Current into the node is minus the current into the pin. The
	 * [Pullup] and [POWER Clamp] voltages are from their reference down
	 * to the pin, the others from their reference up to the pin.
	 */
	deck_add(d, "bevgpio_%c 0 gpio_%c i = 0", c, c);
	snprintf(pre, sizeof(pre), "+ - ((v(%s) > 0.5) ? ", node);
	snprintf(x, sizeof(x), "%.9g - v(gpio_%c)", m->pullup_ref, c);
	deck_pwl(d, pre, x, &m->pullup, " : 0)");
	snprintf(pre, sizeof(pre), "+ - ((v(%s) < -0.5) ? ", node);
	snprintf(x, sizeof(x), "v(gpio_%c) - %.9g", c, m->pulldown_ref);
	deck_pwl(d, pre, x, &m->pulldown, " : 0)");
	if (m->power_clamp.n >= 2) {
		snprintf(x, sizeof(x), "%.9g - v(gpio_%c)", m->power_clamp_ref, c);
		deck_pwl(d, "+ - ", x, &m->power_clamp, "");
	}
	if (m->gnd_clamp.n >= 2) {
		snprintf(x, sizeof(x), "v(gpio_%c) - %.9g", c, m->gnd_clamp_ref);
		deck_pwl(d, "+ - ", x, &m->gnd_clamp, "");
	}
}

static int deck_build(struct deck *d, const struct eval_ngs_board *b, const char *netlist,
		      const struct ibis_model *ibis)
{
	char node[EVAL_NGS_CTL_COUNT][16];

	for (int k = 0; k < EVAL_NGS_CTL_COUNT; k++) {
		ctl_node(k, node[k], sizeof(node[k]));
	}

	deck_add(d, "* EVAL-AD74416H-ARDZ board emulator: live co-simulation");
	deck_add(d, "* Terminals: hf_x (SENSEHF), iop_x (I/OP, SENSELF), isp_x, isn_x for x in "
		    "a..d, I/ON at 0; gpio_a..gpio_f");

	deck_add(d, "v%s %s 0 dc 0 external", node[EVAL_NGS_CTL_VMAX], node[EVAL_NGS_CTL_VMAX]);

	for (int ch = 0; ch < EVAL_NGS_CH; ch++) {
		char c = 'a' + ch;
#define N(k) node[EVAL_NGS_CTL_CH(ch, k)]

		deck_add(d, "* Channel %c", c - 'a' + 'A');
		deck_add(d, "revsense_%c hf_%c iop_%c %.17g", c, c, c, b->rsense);
		deck_add(d, "revlk_hf_%c hf_%c 0 %.17g", c, c, b->r_leak);
		deck_add(d, "revlk_op_%c iop_%c 0 %.17g", c, c, b->r_leak);
		deck_add(d, "revlk_isp_%c isp_%c 0 %.17g", c, c, b->r_leak);
		deck_add(d, "revlk_isn_%c isn_%c 0 %.17g", c, c, b->r_leak);
		deck_add(d, "revin_isp_%c isp_%c 0 %.17g", c, c, b->r_sense_in);
		deck_add(d, "revin_isn_%c isn_%c 0 %.17g", c, c, b->r_sense_in);
		if (b->isp_link[ch]) {
			deck_add(d, "revlink_%c isp_%c iop_%c %.17g", c, c, c, b->r_wire);
		}
		for (int k = 0; k < EVAL_NGS_PER_CH; k++) {
			deck_add(d, "v%s %s 0 dc 0 external", N(k), N(k));
		}
		/*
		 * Output stage and current sources into SENSEHF. The current
		 * the regulator asks for is a node of its own: ngspice does not
		 * converge with min() and max() nested around a node voltage.
		 */
		deck_add(d,
			 "bevreg_%c ev_reg_%c 0 v = %.17g*(v(%s) - v(iop_%c) - v(%s)*(v(isp_%c) - "
			 "v(iop_%c)))",
			 c, c, b->g_reg, N(EVAL_NGS_SET), c, N(EVAL_NGS_SEL4W), c, c);
		deck_add(d,
			 "bevout_%c 0 hf_%c i = ((v(ev_reg_%c) > v(%s)) ? v(%s) : ((v(ev_reg_%c) < "
			 "-v(%s)) ? -v(%s) : v(ev_reg_%c)))",
			 c, c, c, N(EVAL_NGS_ILIM), N(EVAL_NGS_ILIM), c, N(EVAL_NGS_ILIM),
			 N(EVAL_NGS_ILIM), c);
		deck_add(d, "+ + v(%s) + v(%s)*(v(%s) - v(hf_%c))", N(EVAL_NGS_ISET),
			 N(EVAL_NGS_GHF), N(EVAL_NGS_VHF), c);
		deck_add(d,
			 "+ - v(%s)*%.17g*(max(v(hf_%c) - v(%s), 0) + min(v(hf_%c) - (%.17g), "
			 "0))",
			 N(EVAL_NGS_CLAMP), b->g_reg, c, node[EVAL_NGS_CTL_VMAX], c, b->vmin);
		/* Input load on SENSELF */
		deck_add(d, "bevlf_%c iop_%c 0 i = v(%s)*v(iop_%c)", c, c, N(EVAL_NGS_GLF), c);
#undef N
	}

	deck_add(d, "* GPIO_x drivers");
	for (int p = 0; p < EVAL_NGS_GPIO; p++) {
		const char *n = node[EVAL_NGS_CTL_GPIO(p)];
		char c = 'a' + p;

		deck_add(d, "v%s %s 0 dc 0 external", n, n);
		deck_add(d, "revlk_gpio_%c gpio_%c 0 %.17g", c, c, b->r_leak);
		if (ibis != NULL) {
			deck_gpio_ibis(d, p, &ibis[p]);
		} else {
			deck_add(d,
				 "bevgpio_%c 0 gpio_%c i = ((v(%s) > 0.5) ? (%.17g - v(gpio_%c)) "
				 ": 0)/%.17g",
				 c, c, n, b->gpio_vhigh, c, b->gpio_r[p]);
			deck_add(d, "+ - ((v(%s) < -0.5) ? v(gpio_%c) : 0)/%.17g", n, c,
				 b->gpio_r[p]);
		}
	}

	deck_add(d, "* Netlist");
	deck_add(d, ".include \"%s\"", netlist);
	/* Values reach the emulator through SendData: keep nothing in memory */
	deck_add(d, ".save none");
	deck_add(d, ".tran %.17g %.17g 0 %.17g", b->tmax, T_STOP, b->tmax);
	deck_add(d, ".end");

	return d->oom ? EVAL_NGS_NO_MEM : EVAL_NGS_OK;
}

static void deck_dump(const struct deck *d)
{
	const char *path = getenv("EVAL_EMUL_NGSPICE_DECK");
	FILE *f;

	if (path == NULL) {
		return;
	}
	f = fopen(path, "w");
	if (f == NULL) {
		return;
	}
	for (int i = 0; i < d->n; i++) {
		fprintf(f, "%s\n", d->lines[i]);
	}
	fclose(f);
}

/* Analysis */

static void halt(void)
{
	pthread_mutex_lock(&mu);
	s.halting = true;
	pthread_cond_broadcast(&cv);
	pthread_mutex_unlock(&mu);

	if (ng.running != NULL && !s.dead) {
		if (ng.running()) {
			command("bg_halt");
		}
		for (int i = 0; i < 1000 && ng.running(); i++) {
			nanosleep(&(struct timespec){.tv_nsec = 1000000}, NULL);
		}
	}
}

void eval_ngs_unload(void)
{
	if (!s.loaded) {
		return;
	}

	halt();
	if (!s.dead) {
		command("remcirc");
		command("destroy all");
	}

	pthread_mutex_lock(&mu);
	s.loaded = false;
	vec_free();
	pthread_mutex_unlock(&mu);
}

int eval_ngs_load(const struct eval_ngs_board *board, const char *netlist, const char *ibis,
		  const double *ctl)
{
	struct ibis_model models[EVAL_NGS_GPIO];
	struct deck d = {0};
	char *abs = NULL;
	int ret;

	eval_ngs_unload();
	s.err[0] = '\0';

	ret = lib_open();
	if (ret < 0) {
		return ret;
	}

	if (access(netlist, R_OK) != 0) {
		snprintf(s.err, sizeof(s.err), "%s: cannot read", netlist);
		return EVAL_NGS_NO_FILE;
	}
	abs = realpath(netlist, NULL);

	memset(models, 0, sizeof(models));
	if (ibis != NULL) {
		ret = ibis_read(ibis, models);
		if (ret == EVAL_NGS_BAD_IBIS && s.err[0] == '\0') {
			snprintf(s.err, sizeof(s.err), "%s: cannot read", ibis);
		}
	}
	if (ret == EVAL_NGS_OK) {
		ret = deck_build(&d, board, abs != NULL ? abs : netlist,
				 ibis != NULL ? models : NULL);
	}
	for (int p = 0; p < EVAL_NGS_GPIO; p++) {
		model_free(&models[p]);
	}
	free(abs);
	if (ret < 0) {
		deck_free(&d);
		return ret;
	}
	deck_dump(&d);

	pthread_mutex_lock(&mu);
	s.halting = false;
	s.ended = false;
	s.target = 0.0;
	s.reached = -1.0;
	s.trestart = board->trestart;
	memcpy(s.ctl, ctl, sizeof(s.ctl));
	s.ctl_changed = false;
	s.points = 0;
	s.src_cached = 0;
	s.ignored = false;
	vec_free();
	pthread_mutex_unlock(&mu);

	if (ng.circ(d.lines) != 0 || s.dead || s.ignored) {
		deck_free(&d);
		if (!s.dead) {
			command("remcirc");
		}
		return EVAL_NGS_FAILED;
	}
	deck_free(&d);

	s.loaded = true;
	command("bg_run");

	/* The operating point, which ngspice gives as its first point */
	ret = eval_ngs_advance(0.0);
	if (ret == EVAL_NGS_OK && eval_ngs_points() == 0) {
		ret = EVAL_NGS_FAILED;
	}
	if (ret < 0) {
		eval_ngs_unload();
	}

	return ret;
}

int eval_ngs_advance(double t)
{
	int ret = EVAL_NGS_OK;

	pthread_mutex_lock(&mu);

	if (!s.loaded) {
		ret = EVAL_NGS_FAILED;
	} else {
		if (t > s.target) {
			s.target = t;
			pthread_cond_broadcast(&cv);
		}
		while (s.reached < t - T_EPS && !s.ended) {
			pthread_cond_wait(&cv, &mu);
		}
		if (s.reached < t - T_EPS) {
			if (s.err[0] == '\0') {
				snprintf(s.err, sizeof(s.err), "analysis stopped at %g s",
					 s.reached);
			}
			ret = EVAL_NGS_FAILED;
		}
	}

	pthread_mutex_unlock(&mu);
	return ret;
}

bool eval_ngs_controls(const double *ctl)
{
	bool changed;

	pthread_mutex_lock(&mu);
	changed = memcmp(s.ctl, ctl, sizeof(s.ctl)) != 0;
	if (changed) {
		memcpy(s.ctl, ctl, sizeof(s.ctl));
		s.ctl_changed = true;
	}
	pthread_mutex_unlock(&mu);

	return changed;
}

bool eval_ngs_pending(void)
{
	bool pending;

	pthread_mutex_lock(&mu);
	pending = s.ctl_changed;
	pthread_mutex_unlock(&mu);

	return pending;
}

int eval_ngs_vec_index(const char *name)
{
	int idx = -1;

	pthread_mutex_lock(&mu);
	for (int i = 0; i < s.nvec; i++) {
		if (s.vec_name[i] != NULL && strcasecmp(s.vec_name[i], name) == 0) {
			idx = i;
			break;
		}
	}
	pthread_mutex_unlock(&mu);

	return idx;
}

double eval_ngs_vec_value(int index)
{
	double v = 0.0;

	pthread_mutex_lock(&mu);
	if (index >= 0 && index < s.nvec) {
		v = s.vec_value[index];
	}
	pthread_mutex_unlock(&mu);

	return v;
}

double eval_ngs_time(void)
{
	double t;

	pthread_mutex_lock(&mu);
	t = s.loaded ? s.reached : 0.0;
	pthread_mutex_unlock(&mu);

	return t;
}

long eval_ngs_points(void)
{
	long n;

	pthread_mutex_lock(&mu);
	n = s.points;
	pthread_mutex_unlock(&mu);

	return n;
}

const char *eval_ngs_error(void)
{
	return s.err;
}
