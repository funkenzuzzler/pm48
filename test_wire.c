// SPDX-License-Identifier: GPL-2.0-only
/*
 * Hardware-free tests: Intel HEX round-trip and error detection.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ihex.h"

static int failures;

static void check(int cond, const char *what)
{
	if (cond) {
		printf("ok   %s\n", what);
	} else {
		printf("FAIL %s\n", what);
		failures++;
	}
}

static void test_ihex_roundtrip(uint32_t base, size_t size)
{
	uint8_t src[0x11000], dst[0x11000];
	char err[128];
	FILE *f;
	long n;
	size_t i;

	for (i = 0; i < size; i++)
		src[i] = (uint8_t)(i * 7 + (i >> 8));
	memset(dst, 0, sizeof(dst));

	f = tmpfile();
	ihex_write(f, src, size, base);
	rewind(f);
	n = ihex_read(f, dst, size, base, err, sizeof(err));
	fclose(f);

	check(n == (long)size, "ihex: byte count");
	check(memcmp(src, dst, size) == 0, "ihex: content matches");
}

static void test_ihex_bad_cksum(void)
{
	char err[128];
	uint8_t buf[16];
	FILE *f = tmpfile();
	long n;

	fputs(":100000000102030405060708090A0B0C0D0E0F10EE\n"
	      ":00000001FF\n", f);
	rewind(f);
	n = ihex_read(f, buf, sizeof(buf), 0, err, sizeof(err));
	fclose(f);
	check(n < 0 && strstr(err, "checksum"), "ihex: checksum error detected");
}

static void test_ihex_outside_window(void)
{
	char err[128];
	uint8_t buf[8];
	FILE *f = tmpfile();
	long n;

	/* data at 0x100, window is [0,8): all records ignored -> error */
	fputs(":02010000DEAD72\n:00000001FF\n", f);
	rewind(f);
	n = ihex_read(f, buf, sizeof(buf), 0, err, sizeof(err));
	fclose(f);
	check(n < 0 && strstr(err, "no data"), "ihex: empty window rejected");
}

int main(void)
{
	test_ihex_roundtrip(0, 0x100);
	test_ihex_roundtrip(0, 0x10000);		/* spans a 64 KiB boundary */
	test_ihex_roundtrip(0x12345, 0x4321);	/* needs type-04 records */
	test_ihex_bad_cksum();
	test_ihex_outside_window();
	if (failures) {
		printf("%d failures\n", failures);
		return 1;
	}
	printf("all wire tests passed\n");
	return 0;
}
