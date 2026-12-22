/*
 * Copyright (c) 2026 Terraflow Energy Europe
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Host file access for the EVAL-AD74416H-ARDZ board emulator. Built into the
 * native simulator runner, so it uses the host C library.
 */

#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>

#include "eval_ad74416h_ardz_emul_native.h"

long eval_emul_native_read(const char *path, char **buf)
{
	FILE *f = fopen(path, "rb");
	long len;

	*buf = NULL;
	if (f == NULL) {
		return -1;
	}

	if (fseek(f, 0, SEEK_END) != 0) {
		fclose(f);
		return -1;
	}
	len = ftell(f);
	if (len < 0 || fseek(f, 0, SEEK_SET) != 0) {
		fclose(f);
		return -1;
	}

	*buf = malloc(len + 1);
	if (*buf == NULL || fread(*buf, 1, len, f) != (size_t)len) {
		free(*buf);
		*buf = NULL;
		fclose(f);
		return -1;
	}
	(*buf)[len] = '\0';

	fclose(f);
	return len;
}

void eval_emul_native_free(void *buf)
{
	free(buf);
}

int eval_emul_native_create(const char *path)
{
	return open(path, O_WRONLY | O_CREAT | O_TRUNC, 0644);
}

int eval_emul_native_write(int fd, const char *buf, long len)
{
	while (len > 0) {
		ssize_t n = write(fd, buf, len);

		if (n <= 0) {
			return -1;
		}
		buf += n;
		len -= n;
	}

	return 0;
}

void eval_emul_native_close(int fd)
{
	close(fd);
}
