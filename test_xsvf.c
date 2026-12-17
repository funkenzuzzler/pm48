// SPDX-License-Identifier: GPL-2.0-only
/*
 * Offline XSVF player test: a TAP-aware mock JTAG checks the bit
 * sequence and serves programmed TDO values.
 */
#include <stdio.h>
#include <string.h>

#include "xsvf.h"

/* the same TAP table as xsvf.c */
static const uint8_t tap_next[16][2] = {
	[0x00] = { 0x01, 0x00 }, [0x01] = { 0x01, 0x02 },
	[0x02] = { 0x03, 0x09 }, [0x03] = { 0x04, 0x05 },
	[0x04] = { 0x04, 0x05 }, [0x05] = { 0x06, 0x08 },
	[0x06] = { 0x06, 0x07 }, [0x07] = { 0x04, 0x08 },
	[0x08] = { 0x01, 0x02 }, [0x09] = { 0x0a, 0x00 },
	[0x0a] = { 0x0b, 0x0c }, [0x0b] = { 0x0b, 0x0c },
	[0x0c] = { 0x0d, 0x0f }, [0x0d] = { 0x0d, 0x0e },
	[0x0e] = { 0x0b, 0x0f }, [0x0f] = { 0x01, 0x02 },
};

struct mock {
	int tap;			/* mock's own TAP state */
	unsigned dr_tdo;		/* TDO value served in DRSHIFT */
	unsigned dr_served;		/* bits served so far */
	unsigned ir_seen;		/* IR bits received (LSB first) */
	unsigned ir_count;
	unsigned dr_seen;
	unsigned dr_count;
	int fails;
};

static int mock_bit(void *ctx, int tms, int tdi)
{
	struct mock *m = ctx;
	int was_dr = (m->tap == 0x04);		/* bit clocked in DRSHIFT */
	int was_ir = (m->tap == 0x0b);		/* bit clocked in IRSHIFT */
	int tdo = 0;

	/* the last shift bit is clocked with TMS = 1 (exit), so the
	 * state must be sampled BEFORE the transition */
	m->tap = tap_next[m->tap][tms ? 1 : 0];
	if (was_dr) {
		tdo = (m->dr_tdo >> m->dr_served) & 1;
		m->dr_served++;
		m->dr_seen = (m->dr_seen << 1) | tdi;
		m->dr_count++;
	} else if (was_ir) {
		m->ir_seen = (m->ir_seen << 1) | tdi;
		m->ir_count++;
	}
	return tdo;
}

static void mock_delay(void *ctx, unsigned usec)
{
	(void)ctx;
	(void)usec;
}

static int fails;

#define CHECK(cond, name) do { \
	if (cond) { printf("ok   %s\n", name); } \
	else { printf("FAIL %s\n", name); fails++; } \
} while (0)

int main(void)
{
	/*
	 * XSDRSIZE 8, XTDOMASK FF, XREPEAT 0, XRUNTEST 100,
	 * XSIR 8 bits TDI A5, XSDRTDO 8 bits TDI 5A TDO 3C, XCOMPLETE.
	 */
	static const uint8_t xsvf[] = {
		0x08, 0x00, 0x00, 0x00, 0x08,		/* XSDRSIZE 8 */
		0x01, 0xff,				/* XTDOMASK FF */
		0x07, 0x00,				/* XREPEAT 0 */
		0x04, 0x00, 0x00, 0x00, 0x64,		/* XRUNTEST 100 */
		0x02, 0x08, 0xa5,			/* XSIR 8, A5 */
		0x09, 0x5a, 0x3c,			/* XSDRTDO 5A, exp 3C */
		0x00,					/* XCOMPLETE */
	};
	static const uint8_t bad[] = {
		0x08, 0x00, 0x00, 0x00, 0x08,
		0x01, 0xff,
		0x09, 0x5a, 0x3c,			/* expects 3C ... */
		0x00,
	};
	static const uint8_t unsup[] = { 0x16, 0x00 };	/* XCOMMENT */
	struct mock m;
	struct xsvf_jtag io = { mock_bit, mock_delay, &m };
	char err[128];

	memset(&m, 0, sizeof(m));
	m.tap = 0x00;				/* RESET */
	m.dr_tdo = 0x3c;
	CHECK(xsvf_play(xsvf, sizeof(xsvf), &io, err, sizeof(err)) == 0,
	      "xsvf: plays to XCOMPLETE");
	CHECK(m.ir_count == 8 && m.ir_seen == 0xa5,
	      "xsvf: IR shift carries 0xA5 (bit0 first)");
	CHECK(m.dr_count == 8 && m.dr_seen == 0x5a,
	      "xsvf: DR shift carries 0x5A");
	CHECK(m.tap == 0x01, "xsvf: ends in IDLE");

	memset(&m, 0, sizeof(m));
	m.tap = 0x00;
	m.dr_tdo = 0x99;			/* wrong TDO -> mismatch */
	CHECK(xsvf_play(bad, sizeof(bad), &io, err, sizeof(err)) != 0 &&
	      strstr(err, "mismatch"),
	      "xsvf: TDO mismatch detected");

	CHECK(xsvf_play(unsup, sizeof(unsup), &io, err, sizeof(err)) != 0 &&
	      strstr(err, "unsupported"),
	      "xsvf: unsupported opcode rejected");

	/* partial shifts: XSDRSIZE 8, XSDRB 8, XSDRC 8, XSDRE 8 */
	{
		static const uint8_t part[] = {
			0x08, 0x00, 0x00, 0x00, 0x08,
			0x0c, 0x11,			/* XSDRB TDI 11 */
			0x0d, 0x22,			/* XSDRC TDI 22 */
			0x0e, 0x44,			/* XSDRE TDI 44 */
			0x00,
		};

		memset(&m, 0, sizeof(m));
		m.tap = 0x00;
		CHECK(xsvf_play(part, sizeof(part), &io, err, sizeof(err)) == 0,
		      "xsvf: partial shifts play");
		/* the mock left-shifts every bit, so the first bit of the
		 * stream ends up in bit 23: bytes 11,22,44 bit-reversed
		 * individually = 88,44,22 */
		CHECK(m.dr_count == 24 &&
		      (m.dr_seen & 0xffffff) == 0x884422U,
		      "xsvf: partial shift bytes concatenated");
	}

	if (fails) {
		printf("%d xsvf tests FAILED\n", fails);
		return 1;
	}
	printf("all xsvf tests passed\n");
	return 0;
}
