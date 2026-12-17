// SPDX-License-Identifier: GPL-2.0-only
/*
 * JEDEC (.jed) fuse-map files, see jed.h.
 *
 * Format (JESD3-C): the payload sits between STX (0x02) and ETX
 * (0x03); it is a sequence of fields, each terminated by '*'.  Fields
 * used here: QF<fuse count>, F0/F1 (default fuse value), L<addr> (run
 * of fuse bits, '0'/'1', whitespace ignored), G0/G1 (security fuse),
 * C<4 hex> (checksum).  Everything else (QP, QV, DEVICE, NOTE, D ...)
 * is skipped.
 */
#include <ctype.h>
#include <stdlib.h>
#include <string.h>

#include "jed.h"

#define STX	0x02
#define ETX	0x03

static int fuse_get(const uint8_t *fuses, size_t n)
{
	return (fuses[n / 8] >> (7 - n % 8)) & 1;
}

static void fuse_set(uint8_t *fuses, size_t n, int v)
{
	if (v)
		fuses[n / 8] |= (uint8_t)(0x80 >> n % 8);
	else
		fuses[n / 8] &= (uint8_t)~(0x80 >> n % 8);
}

size_t jed_read(FILE *f, uint8_t *fuses, size_t nbits, int *security,
		char *err, size_t errsz)
{
	long qf = 0;
	int c;
	size_t n = 0;
	char field[64];
	size_t flen = 0;
	char *buf, *p, *etx;
	size_t buflen = 0, cap = 65536, i;
	unsigned file_csum = 0;
	int have_csum = 0;

	*security = -1;

	/* read the whole file */
	buf = malloc(cap);
	if (!buf) {
		snprintf(err, errsz, "out of memory");
		return 0;
	}
	while ((c = fgetc(f)) != EOF) {
		if (buflen + 1 >= cap) {
			cap *= 2;
			buf = realloc(buf, cap);
			if (!buf) {
				snprintf(err, errsz, "out of memory");
				return 0;
			}
		}
		buf[buflen++] = (char)c;
	}

	/* find STX and ETX */
	p = memchr(buf, STX, buflen);
	if (!p) {
		snprintf(err, errsz, "no STX - not a JEDEC file");
		free(buf);
		return 0;
	}
	etx = memchr(p + 1, ETX, buflen - (size_t)(p + 1 - buf));
	if (!etx) {
		snprintf(err, errsz, "no ETX");
		free(buf);
		return 0;
	}

	/* find the C field and verify the checksum: the 16-bit sum of
	 * all characters from STX through ETX inclusive (the C field's
	 * digits are included as written, which our writer makes
	 * self-consistent by iteration; PromWare uses the same rule) */
	for (i = 0; i < (size_t)(etx - p); i++) {
		if (p[i] == 'C' && (i == 0 || p[i - 1] == '\n')) {
			unsigned v = 0;
			size_t j;
			int digits = 0;

			for (j = i + 1; j < (size_t)(etx - p) &&
			     digits < 4; j++) {
				if (isxdigit((unsigned char)p[j])) {
					v = v * 16 +
					    (isdigit((unsigned char)p[j]) ?
					     p[j] - '0' :
					     tolower(p[j]) - 'a' + 10);
					digits++;
				} else {
					break;
				}
			}
			if (digits == 4) {
				file_csum = v;
				have_csum = 1;
			}
		}
	}
	if (have_csum) {
		unsigned sum = 0;
		size_t c_start = 0, c_end = 0;

		/* find the C field position to exclude its digits */
		for (i = 0; i < (size_t)(etx - p); i++) {
			if (p[i] == 'C' && (i == 0 || p[i - 1] == '\n')) {
				c_start = i + 1;
				c_end = c_start + 4;
				break;
			}
		}
		for (i = 0; i < (size_t)(etx - p) + 1; i++) {
			if (i < c_start || i >= c_end)
				sum = (sum + (unsigned char)p[i]) & 0xffff;
		}
		if (sum != file_csum) {
			snprintf(err, errsz,
				 "JEDEC checksum mismatch: file says %04X, "
				 "computed %04X", file_csum, sum);
			free(buf);
			return 0;
		}
	}

	/* parse fields between STX and ETX */
	p++;						/* skip STX */
	for (; p < etx; p++) {
		c = *p;
		if (c == '*') {
			field[flen] = '\0';
			n = 0;				/* new bit run */
			if (field[0] == 'Q' && field[1] == 'F')
				qf = strtol(field + 2, NULL, 10);
			else if (field[0] == 'F' &&
				 (field[1] == '0' || field[1] == '1'))
				memset(fuses, field[1] == '1' ? 0xff : 0,
				       (nbits + 7) / 8);
			else if (field[0] == 'G' && flen >= 2)
				*security = field[1] == '1';
			flen = 0;
			continue;
		}
		if (isspace(c) || c == '\r' || c == '\n') {
			/* whitespace separates words inside a field */
			if (flen && field[flen - 1] != ' ' &&
			    flen + 1 < sizeof(field))
				field[flen++] = ' ';
			continue;
		}
		if (c == 'L' && flen == 0) {
			field[flen++] = 'L';
			continue;
		}
		if (c == 'L' && flen && field[0] == 'L') {
			/* unterminated previous field - close it */
			n = 0;
			flen = 0;
			field[flen++] = 'L';
			continue;
		}
		if (flen && field[0] == 'L' && field[flen - 1] == ' ') {
			if (c == '0' || c == '1') {
				char *end;
				long addr = strtol(field + 1, &end, 10);

				if (*end != ' ') {
					snprintf(err, errsz,
						 "bad L address");
					free(buf);
					return 0;
				}
				if (addr < 0 ||
				    addr + (long)n >= (long)nbits)
					continue;	/* beyond device */
				fuse_set(fuses, addr + n, c == '1');
				n++;
			}
			continue;
		}
		if (flen + 1 < sizeof(field))
			field[flen++] = (char)c;
	}
	free(buf);
	return (size_t)qf;
}

/*
 * Write the complete fuse map as L fields with every bit spelled
 * out (PromWare-style: fixed 32-bit lines, 0s included), a new L
 * field every 512 fuses.
 */
static void write_all(FILE *f, const uint8_t *fuses, size_t nbits)
{
	size_t n = 0;
	int col = 0;

	while (n < nbits) {
		if (n % 512 == 0) {
			if (n)
				fprintf(f, "*\n");	/* close the field */
			fprintf(f, "L%06zu\n", n);
			col = 0;
		}
		fputc('0' + fuse_get(fuses, n), f);
		n++;
		if (++col == 32) {
			fprintf(f, "\n");
			col = 0;
		}
	}
	fprintf(f, "*\n");
}

void jed_write(FILE *f, const uint8_t *fuses, size_t nbits, int security)
{
	size_t i, body_len = 0, sum;
	char *buf = NULL;
	size_t cap = 0;
	char cval[8] = "C0000";
	int iter;

	for (iter = 0; iter < 4; iter++) {
		FILE *mem = open_memstream(&buf, &cap);
		size_t cpos;

		fprintf(mem, "\x02");
		fprintf(mem, "JEDEC file generated by pm48*\n");
		fprintf(mem, "QF%zu*G%d*\n", nbits,
			security > 0 ? 1 : 0);
		write_all(mem, fuses, nbits);
		cpos = (size_t)ftell(mem);
		fprintf(mem, "%s*\x03", cval);
		body_len = (size_t)ftell(mem);
		fclose(mem);
		/* sum everything except the 4 C-field digits */
		sum = 0;
		for (i = 0; i < body_len; i++) {
			if (i < cpos + 1 || i >= cpos + 5)
				sum = (sum + (unsigned char)buf[i]) & 0xffff;
		}
		{
			char nc[8];

			snprintf(nc, sizeof(nc), "C%04lX",
				 (unsigned long)sum);
			if (!strcmp(nc, cval))
				break;		/* converged */
			strcpy(cval, nc);
		}
	}
	fwrite(buf, 1, body_len, f);
	free(buf);
}
