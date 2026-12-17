// SPDX-License-Identifier: GPL-2.0-only
/*
 * Intel HEX reader/writer, see ihex.h.
 */
#include <stdio.h>
#include <string.h>

#include "ihex.h"

static int hexval(int c)
{
	if (c >= '0' && c <= '9')
		return c - '0';
	if (c >= 'A' && c <= 'F')
		return c - 'A' + 10;
	if (c >= 'a' && c <= 'f')
		return c - 'a' + 10;
	return -1;
}

/* read exactly n hex digits from the line at *pp */
static int gethex(const char **pp, int n, int *out)
{
	int v = 0, d;

	while (n--) {
		d = hexval(*(*pp)++);
		if (d < 0)
			return -1;
		v = (v << 4) | d;
	}
	*out = v;
	return 0;
}

long ihex_read(FILE *f, uint8_t *buf, size_t size, uint32_t base,
	       char *err, size_t errsz)
{
	char line[1024];
	uint8_t d[255];
	uint32_t hi = 0;			/* upper address bits */
	long placed = 0;
	int lineno = 0;
	int done = 0;

	while (fgets(line, sizeof(line), f)) {
		const char *p = line;
		int cnt, addr, type, sum, csum;
		int i, v;

		lineno++;
		while (*p == ' ' || *p == '\t')
			p++;
		if (*p == '\n' || *p == '\0')
			continue;
		if (*p++ != ':') {
			snprintf(err, errsz, "line %d: missing ':'", lineno);
			return -1;
		}
		if (gethex(&p, 2, &cnt) || gethex(&p, 4, &addr) ||
		    gethex(&p, 2, &type)) {
			snprintf(err, errsz, "line %d: bad header", lineno);
			return -1;
		}
		csum = cnt + (addr >> 8) + (addr & 0xff) + type;
		for (i = 0; i < cnt; i++) {
			if (gethex(&p, 2, &v)) {
				snprintf(err, errsz, "line %d: bad data",
					 lineno);
				return -1;
			}
			d[i] = (uint8_t)v;
			csum += v;
		}
		if (gethex(&p, 2, &sum)) {
			snprintf(err, errsz, "line %d: bad checksum", lineno);
			return -1;
		}
		if (((csum + sum) & 0xff) != 0) {
			snprintf(err, errsz, "line %d: checksum mismatch",
				 lineno);
			return -1;
		}

		switch (type) {
		case 0:				/* data */
			for (i = 0; i < cnt; i++) {
				uint64_t a = (uint64_t)hi + addr + i;

				if (a < base || a - base >= size)
					continue;	/* outside the window */
				buf[a - base] = d[i];
				placed++;
			}
			break;
		case 1:				/* end of file */
			done = 1;
			break;
		case 2:				/* extended segment address */
			hi = (uint32_t)(((d[0] << 8) | d[1]) * 16);
			break;
		case 4:				/* extended linear address */
			hi = ((uint32_t)d[0] << 8) | d[1];
			hi <<= 16;
			break;
		default:
			break;
		}
		if (done)
			break;
	}
	if (!done && ferror(f)) {
		snprintf(err, errsz, "read error");
		return -1;
	}
	if (placed == 0) {
		snprintf(err, errsz, "no data records");
		return -1;
	}
	return placed;
}

static void putrec(FILE *f, int cnt, int addr, int type,
		   const uint8_t *data)
{
	int sum = cnt + (addr >> 8) + (addr & 0xff) + type;
	int i;

	fprintf(f, ":%02X%04X%02X", cnt, addr, type);
	for (i = 0; i < cnt; i++) {
		fprintf(f, "%02X", data[i]);
		sum += data[i];
	}
	fprintf(f, "%02X\n", (-sum) & 0xff);
}

int ihex_write(FILE *f, const uint8_t *buf, size_t size, uint32_t base)
{
	uint32_t hi = 0xffffffff;		/* force an initial record */
	size_t off = 0;

	while (off < size) {
		uint32_t cur = base + off;
		uint32_t want = cur >> 16;
		uint8_t d[16];
		int n, i;

		if (want != hi) {
			uint8_t ext[2] = { want >> 8, want & 0xff };

			putrec(f, 2, 0, 4, ext);
			hi = want;
		}
		n = 16;
		if ((cur & 0xffff) + n > 0x10000)
			n = 0x10000 - (cur & 0xffff);
		if (off + (size_t)n > size)
			n = (int)(size - off);
		for (i = 0; i < n; i++)
			d[i] = buf[off + i];
		putrec(f, n, cur & 0xffff, 0, d);
		off += n;
	}
	putrec(f, 0, 0, 1, NULL);
	return 0;
}
