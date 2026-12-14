/*
 * Copyright (c) 2026 Terraflow Energy Europe
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Host file access for the EVAL-AD74416H-ARDZ board emulator on native_sim.
 * These run in the native simulator runner, against the host C library.
 */

#ifndef ZEPHYR_DRIVERS_MISC_EVAL_AD74416H_ARDZ_EMUL_NATIVE_H_
#define ZEPHYR_DRIVERS_MISC_EVAL_AD74416H_ARDZ_EMUL_NATIVE_H_

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Read a whole host file into a buffer from eval_emul_native_alloc(),
 * terminated by a NUL. Free it with eval_emul_native_free().
 *
 * @return File length, or -1 on failure
 */
long eval_emul_native_read(const char *path, char **buf);

/** Free a buffer from eval_emul_native_read(). */
void eval_emul_native_free(void *buf);

/** Create or truncate a host file for writing. Returns a descriptor, or -1. */
int eval_emul_native_create(const char *path);

/** Write to a descriptor from eval_emul_native_create(). Returns 0, or -1. */
int eval_emul_native_write(int fd, const char *buf, long len);

/** Close a descriptor from eval_emul_native_create(). */
void eval_emul_native_close(int fd);

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_DRIVERS_MISC_EVAL_AD74416H_ARDZ_EMUL_NATIVE_H_ */
