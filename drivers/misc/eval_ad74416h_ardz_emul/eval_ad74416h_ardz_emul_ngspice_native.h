/*
 * Copyright (c) 2026 Terraflow Energy Europe
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Live ngspice co-simulation for the EVAL-AD74416H-ARDZ board emulator on
 * native_sim. These run in the native simulator runner, against the host C
 * library and libngspice, which is loaded with dlopen() when first needed.
 *
 * ngspice runs one transient analysis in its own host thread. It advances only
 * as far as the emulator asks, so it stays in step with the emulated time.
 * While the emulator waits for it, emulated time does not move.
 */

#ifndef ZEPHYR_DRIVERS_MISC_EVAL_AD74416H_ARDZ_EMUL_NGSPICE_NATIVE_H_
#define ZEPHYR_DRIVERS_MISC_EVAL_AD74416H_ARDZ_EMUL_NGSPICE_NATIVE_H_

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define EVAL_NGS_CH   4
#define EVAL_NGS_GPIO 6

/* Values the emulator controls, per channel */
enum eval_ngs_ch_ctl {
	/* Voltage output set point, volts */
	EVAL_NGS_SET,
	/* Voltage output current limit, amps; 0 when not regulating */
	EVAL_NGS_ILIM,
	/* 1 to regulate VSENSEP (4-wire), 0 for SENSELF */
	EVAL_NGS_SEL4W,
	/* Fixed current into SENSEHF, amps */
	EVAL_NGS_ISET,
	/* Thevenin source at SENSEHF: conductance (siemens) and voltage */
	EVAL_NGS_GHF,
	EVAL_NGS_VHF,
	/* Conductance from SENSELF to ground, siemens */
	EVAL_NGS_GLF,
	/* 1 when the output stage is on, to clamp SENSEHF to its compliance */
	EVAL_NGS_CLAMP,
	EVAL_NGS_PER_CH,
};

#define EVAL_NGS_CTL_CH(ch, k) ((ch) * EVAL_NGS_PER_CH + (k))
/* GPIO_x output: 1 high, -1 low, 0 not driven */
#define EVAL_NGS_CTL_GPIO(pin) (EVAL_NGS_CH * EVAL_NGS_PER_CH + (pin))
/* Upper compliance limit of the output stages, volts */
#define EVAL_NGS_CTL_VMAX      EVAL_NGS_CTL_GPIO(EVAL_NGS_GPIO)
#define EVAL_NGS_CTL_COUNT     (EVAL_NGS_CTL_VMAX + 1)

/* Board around the netlist, from the emulator's constants */
struct eval_ngs_board {
	double rsense;
	double r_leak;
	double r_sense_in;
	double r_wire;
	/* Output stage transconductance, siemens */
	double g_reg;
	/* Lower compliance limit of the output stages, volts */
	double vmin;
	bool isp_link[EVAL_NGS_CH];
	/* GPIO_x high level and Thevenin resistance without an IBIS model */
	double gpio_vhigh;
	double gpio_r[EVAL_NGS_GPIO];
	/* Largest time step, seconds */
	double tmax;
	/* Time step after a control changes, seconds */
	double trestart;
};

/* Results */
enum eval_ngs_status {
	EVAL_NGS_OK = 0,
	/* libngspice cannot be loaded */
	EVAL_NGS_NO_LIB = -1,
	/* The netlist file cannot be read */
	EVAL_NGS_NO_FILE = -2,
	/* The IBIS file cannot be read or lacks a GPIO model */
	EVAL_NGS_BAD_IBIS = -3,
	/* ngspice rejected the circuit or stopped */
	EVAL_NGS_FAILED = -4,
	/* Out of memory */
	EVAL_NGS_NO_MEM = -5,
};

/**
 * Start a transient analysis of the board and the netlist at time 0, with the
 * given control values, and wait for its operating point.
 *
 * @param ibis IBIS file for the GPIO_x drivers, or NULL
 */
int eval_ngs_load(const struct eval_ngs_board *board, const char *netlist, const char *ibis,
		  const double *ctl);

/** Stop the analysis and remove the circuit. */
void eval_ngs_unload(void);

/** Advance the analysis to time t in seconds, and wait for it. */
int eval_ngs_advance(double t);

/**
 * Set the control values from the current time on. Returns true when one
 * changed, so the analysis restarts with a small step.
 */
bool eval_ngs_controls(const double *ctl);

/** A control changed and the analysis has not stepped since. */
bool eval_ngs_pending(void);

/** Index of a vector, such as "hf_a" or "vsrc#branch", or -1. */
int eval_ngs_vec_index(const char *name);

/** Value of a vector at the last time reached. */
double eval_ngs_vec_value(int index);

/** Time reached in seconds, and the points accepted since the load */
double eval_ngs_time(void);
long eval_ngs_points(void);

/** Last error message from ngspice, or "" */
const char *eval_ngs_error(void);

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_DRIVERS_MISC_EVAL_AD74416H_ARDZ_EMUL_NGSPICE_NATIVE_H_ */
