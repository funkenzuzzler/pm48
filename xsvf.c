// SPDX-License-Identifier: GPL-2.0-only
/*
 * XSVF player for the PM48 programmer.
 *
 * The command set is the Xilinx XSVF format (XAPP503) restricted to
 * exactly the subset PromWare's player supports (Pdw.exe dispatch
 * 0x469894: opcodes 0x00-0x14, with 0x05/0x06 rejected as
 * unsupported).  Semantics cross-checked against Pdw's handlers:
 *
 *   0x00 XCOMPLETE   end of vector
 *   0x01 XTDOMASK    dr_bytes mask (compare mask for XSDRTDO)
 *   0x02 XSIR        1-byte bit count + TDI bytes
 *   0x03 XSDR        TDI bytes (no compare)
 *   0x04 XRUNTEST    4-byte usec, applied after every shift
 *   0x07 XREPEAT     1-byte retry count for TDO mismatches
 *   0x08 XSDRSIZE    4-byte DR bit count (<= 56000 bits / 7000 bytes)
 *   0x09 XSDRTDO     TDI + TDO bytes, compare with mask + retry
 *   0x0A XSETSDRMASKS data + increment mask for XSDRINC
 *   0x0B XSDRINC     TDI + 1-byte count, increments masked fields
 *   0x0C/0D/0E XSDRB/XSDRC/XSDRE      partial DR shift (no compare)
 *   0x0F/10/11 XSDRTDOB/XSDRTDOC/XSDRTDOE  partial DR shift + compare
 *   0x12 XSTATE      1-byte TAP state
 *   0x13 XENDIR      1 byte: 0 = IDLE, 1 = IRPAUSE
 *   0x14 XENDDR      1 byte: 0 = IDLE, 1 = DRPAUSE
 *
 * Data buffers are read one byte at a time into the buffer from the
 * HIGHEST index down (the first byte in the file is the last byte of
 * the scan); bits are scanned LSB first.  Multi-byte integers are
 * big-endian.  (XAPP503.)
 */
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "xsvf.h"

enum {
	XCOMPLETE = 0x00, XTDOMASK, XSIR, XSDR, XRUNTEST,
	XBAD05 = 0x05, XBAD06,
	XREPEAT = 0x07, XSDRSIZE, XSDRTDO, XSETSDRMASKS, XSDRINC,
	XSDRB, XSDRC, XSDRE, XSDRTDOB, XSDRTDOC, XSDRTDOE,
	XSTATE, XENDIR, XENDDR
};

/* TAP states = the XSVF XSTATE byte values (XAPP503 table 5) */
enum {
	ST_RESET = 0x00, ST_IDLE, ST_DRSELECT, ST_DRCAPTURE, ST_DRSHIFT,
	ST_DREXIT1, ST_DRPAUSE, ST_DREXIT2, ST_DRUPDATE, ST_IRSELECT,
	ST_IRCAPTURE, ST_IRSHIFT, ST_IREXIT1, ST_IRPAUSE, ST_IREXIT2,
	ST_IRUPDATE
};

/* Pdw's player sizes its shift buffers at 7004 bytes -> max 7000 */
#define MAX_BYTES	7000

struct xs {
	const uint8_t *d;
	size_t len;
	size_t pos;
	const struct xsvf_jtag *io;
	char *err;
	size_t errsz;
	int tap;
	unsigned dr_bits;		/* XSDRSIZE, bits */
	unsigned dr_bytes;		/* (dr_bits + 7) / 8 */
	unsigned runtest_us;		/* XRUNTEST */
	int endir;			/* XENDIR: 0 = IDLE, 1 = IRPAUSE */
	int enddr;			/* XENDDR: 0 = IDLE, 1 = DRPAUSE */
	unsigned xrepeats;		/* XREPEAT */
	uint8_t *tdi, *tdo, *mask, *cap;
	uint8_t *inc_val, *inc_mask;	/* XSETSDRMASKS pair */
};

static void fail(struct xs *s, const char *fmt, ...)
{
	va_list ap;

	if (s->err && s->errsz) {
		va_start(ap, fmt);
		vsnprintf(s->err, s->errsz, fmt, ap);
		va_end(ap);
	}
}

static int rd8(struct xs *s)
{
	if (s->pos >= s->len) {
		fail(s, "truncated XSVF file");
		return -1;
	}
	return s->d[s->pos++];
}

static unsigned rd32(struct xs *s)
{
	unsigned v = 0;
	int i, b;

	for (i = 0; i < 4; i++) {
		b = rd8(s);
		if (b < 0)
			return 0;
		v = (v << 8) | (unsigned)b;
	}
	return v;
}

/* read dr_bytes bytes; first file byte -> highest buffer index */
static int rd_buf(struct xs *s, uint8_t *buf)
{
	unsigned i;
	int b;

	for (i = s->dr_bytes; i > 0; i--) {
		b = rd8(s);
		if (b < 0)
			return -1;
		buf[i - 1] = (uint8_t)b;
	}
	return 0;
}

static unsigned bits_to_bytes(unsigned bits)
{
	return (bits + 7) / 8;
}

/* ------------------------------------------------------------------ */
/* TAP controller */

static const uint8_t tap_next[16][2] = {
	/* [state][tms] -> next state, XSVF state codes */
	[ST_RESET]     = { ST_IDLE,     ST_RESET     },
	[ST_IDLE]      = { ST_IDLE,     ST_DRSELECT  },
	[ST_DRSELECT]  = { ST_DRCAPTURE, ST_IRSELECT },
	[ST_DRCAPTURE] = { ST_DRSHIFT,  ST_DREXIT1   },
	[ST_DRSHIFT]   = { ST_DRSHIFT,  ST_DREXIT1   },
	[ST_DREXIT1]   = { ST_DRPAUSE,  ST_DRUPDATE  },
	[ST_DRPAUSE]   = { ST_DRPAUSE,  ST_DREXIT2   },
	[ST_DREXIT2]   = { ST_DRSHIFT,  ST_DRUPDATE  },
	[ST_DRUPDATE]  = { ST_IDLE,     ST_DRSELECT  },
	[ST_IRSELECT]  = { ST_IRCAPTURE, ST_RESET    },
	[ST_IRCAPTURE] = { ST_IRSHIFT,  ST_IREXIT1   },
	[ST_IRSHIFT]   = { ST_IRSHIFT,  ST_IREXIT1   },
	[ST_IREXIT1]   = { ST_IRPAUSE,  ST_IRUPDATE  },
	[ST_IRPAUSE]   = { ST_IRPAUSE,  ST_IREXIT2   },
	[ST_IREXIT2]   = { ST_IRSHIFT,  ST_IRUPDATE  },
	[ST_IRUPDATE]  = { ST_IDLE,     ST_DRSELECT  },
};

static int tap_step(struct xs *s, int tms)
{
	int r = s->io->bit(s->io->ctx, tms, 0);

	if (r < 0) {
		fail(s, "JTAG link error");
		return -1;
	}
	s->tap = tap_next[s->tap][tms ? 1 : 0];
	return 0;
}

static int tap_goto(struct xs *s, int target)
{
	int guard = 0;

	if (target == ST_RESET) {
		int i;

		for (i = 0; i < 5; i++)
			if (tap_step(s, 1))
				return -1;
		s->tap = ST_RESET;
		return 0;
	}
	while (s->tap != target) {
		int tms;

		if (guard++ > 32) {
			fail(s, "TAP state machine stuck");
			return -1;
		}
		switch (s->tap) {
		case ST_RESET:
			tms = 0;
			break;
		case ST_IDLE:
			tms = 1;
			break;
		case ST_DRSELECT:
			tms = target >= ST_IRSELECT;
			break;
		case ST_IRSELECT:
			/* 0 -> IRCAPTURE, 1 -> RESET (via RESET to DR) */
			tms = (target >= ST_IRSELECT) ? 0 : 1;
			break;
		case ST_DRCAPTURE:
			tms = target != ST_DRSHIFT;
			break;
		case ST_IRCAPTURE:
			tms = target != ST_IRSHIFT;
			break;
		case ST_DRSHIFT:
		case ST_IRSHIFT:
			tms = 1;
			break;
		case ST_DREXIT1:
			tms = target != ST_DRPAUSE;
			break;
		case ST_IREXIT1:
			tms = target != ST_IRPAUSE;
			break;
		case ST_DRPAUSE:
		case ST_IRPAUSE:
			tms = 1;			/* -> EXIT2 */
			break;
		case ST_DREXIT2:
			tms = target != ST_DRSHIFT;
			break;
		case ST_IREXIT2:
			tms = target != ST_IRSHIFT;
			break;
		case ST_DRUPDATE:
		case ST_IRUPDATE:
			tms = target != ST_IDLE;
			break;
		default:
			tms = 1;
			break;
		}
		if (tap_step(s, tms))
			return -1;
	}
	return 0;
}

/* ------------------------------------------------------------------ */
/* shifts */

static int get_bit(const uint8_t *buf, unsigned i)
{
	return (buf[i >> 3] >> (i & 7)) & 1;
}

static void put_bit(uint8_t *buf, unsigned i, int v)
{
	if (v)
		buf[i >> 3] |= (uint8_t)(1 << (i & 7));
	else
		buf[i >> 3] &= (uint8_t)~(1 << (i & 7));
}

static int tdo_matches(struct xs *s)
{
	unsigned i;

	for (i = 0; i < s->dr_bits; i++) {
		if (!get_bit(s->mask, i))
			continue;
		if (get_bit(s->cap, i) != get_bit(s->tdo, i)) {
			fail(s, "TDO mismatch at bit %u", i);
			return 0;
		}
	}
	return 1;
}

/*
 * Scan `bits` bits through IR or DR.  exit_shift: the last bit is
 * clocked with TMS = 1 (to EXIT1) and the TAP walks to the end state;
 * otherwise all bits stay in SHIFT (XSDRB/C/E).  When exp is set the
 * captured TDO is compared (retried up to xrepeats times).
 */
static int do_shift(struct xs *s, int ir, unsigned bits, const uint8_t *tdi,
		    const uint8_t *exp, int exit_shift, int end_pause)
{
	unsigned try;
	unsigned i;

	if (bits_to_bytes(bits) > MAX_BYTES) {
		fail(s, "shift of %u bits exceeds the %d-byte limit", bits,
		     MAX_BYTES);
		return -1;
	}
	for (try = 0; try <= s->xrepeats; try++) {
		if (!exit_shift || try == 0) {
			/* (re)enter SHIFT only when we left it */
			if (s->tap != (ir ? ST_IRSHIFT : ST_DRSHIFT)) {
				if (tap_goto(s, ir ? ST_IRSHIFT : ST_DRSHIFT))
					return -1;
			}
		}
		for (i = 0; i < bits; i++) {
			int tms = exit_shift && (i == bits - 1);
			int r = s->io->bit(s->io->ctx, tms,
					   get_bit(tdi, i));

			if (r < 0) {
				fail(s, "JTAG link error");
				return -1;
			}
			put_bit(s->cap, i, r & 1);
		}
		if (exit_shift) {
			s->tap = ir ? ST_IREXIT1 : ST_DREXIT1;
			if (tap_goto(s, end_pause ?
				     (ir ? ST_IRPAUSE : ST_DRPAUSE) : ST_IDLE))
				return -1;
		}
		if (!exp)
			break;			/* no compare */
		if (tdo_matches(s))
			break;
		if (try == s->xrepeats) {
			fail(s, "TDO mismatch (retried %u times)", s->xrepeats);
			return -1;
		}
		/* retry: leave and re-enter the shift state */
		if (exit_shift) {
			if (tap_goto(s, ir ? ST_IRSHIFT : ST_DRSHIFT))
				return -1;
		} else {
			fail(s, "TDO mismatch in a partial shift");
			return -1;
		}
	}
	if (s->runtest_us)
		s->io->delay(s->io->ctx, s->runtest_us);
	return 0;
}

/* XSDRINC: scan tdi, then increment the masked fields and repeat */
static int do_sdrinc(struct xs *s, unsigned num)
{
	unsigned n, i;

	for (n = 0; n <= num; n++) {
		if (do_shift(s, 0, s->dr_bits, s->tdi, NULL, 1,
			     s->enddr))
			return -1;
		if (n == num)
			break;
		/* increment every field selected by inc_mask */
		for (i = 0; i < s->dr_bits; i++) {
			if (!get_bit(s->inc_mask, i))
				continue;
			if (!get_bit(s->tdi, i)) {
				put_bit(s->tdi, i, 1);
				break;		/* no carry */
			}
			put_bit(s->tdi, i, 0);	/* carry to the next bit */
		}
	}
	return 0;
}

/* ------------------------------------------------------------------ */

int xsvf_play(const uint8_t *data, size_t len, const struct xsvf_jtag *io,
	      char *err, size_t errsz)
{
	struct xs s;
	int cmd, rc = -1;

	memset(&s, 0, sizeof(s));
	s.d = data;
	s.len = len;
	s.io = io;
	s.err = err;
	s.errsz = errsz;
	s.tap = ST_RESET;
	s.endir = s.enddr = 0;
	if (err && errsz)
		err[0] = '\0';

	s.tdi = malloc(MAX_BYTES);
	s.tdo = malloc(MAX_BYTES);
	s.mask = malloc(MAX_BYTES);
	s.cap = malloc(MAX_BYTES);
	s.inc_val = malloc(MAX_BYTES);
	s.inc_mask = malloc(MAX_BYTES);
	if (!s.tdi || !s.tdo || !s.mask || !s.cap || !s.inc_val || !s.inc_mask) {
		fail(&s, "out of memory");
		goto out;
	}

	for (;;) {
		cmd = rd8(&s);
		if (cmd < 0)
			goto out;
		switch (cmd) {
		case XCOMPLETE:
			rc = 0;
			goto out;
		case XTDOMASK:
			if (rd_buf(&s, s.mask))
				goto out;
			break;
		case XSIR: {
			int bits = rd8(&s);
			unsigned bytes, i;

			if (bits < 0)
				goto out;
			bytes = bits_to_bytes(bits);
			if (bytes > MAX_BYTES) {
				fail(&s, "XSIR of %d bits too long", bits);
				goto out;
			}
			for (i = bytes; i > 0; i--) {
				int b = rd8(&s);

				if (b < 0)
					goto out;
				s.tdi[i - 1] = (uint8_t)b;
			}
			if (do_shift(&s, 1, bits, s.tdi, NULL, 1,
				     s.endir))
				goto out;
			break;
		}
		case XSDR:
			if (rd_buf(&s, s.tdi))
				goto out;
			if (do_shift(&s, 0, s.dr_bits, s.tdi, NULL, 1,
				     s.enddr))
				goto out;
			break;
		case XRUNTEST:
			s.runtest_us = rd32(&s);
			break;
		case XREPEAT: {
			int n = rd8(&s);

			if (n < 0)
				goto out;
			s.xrepeats = (unsigned)n;
			break;
		}
		case XSDRSIZE: {
			unsigned bits = rd32(&s);

			if (!bits || bits_to_bytes(bits) > MAX_BYTES) {
				fail(&s, "XSDRSIZE %u out of range", bits);
				goto out;
			}
			s.dr_bits = bits;
			s.dr_bytes = bits_to_bytes(bits);
			break;
		}
		case XSDRTDO:
			if (rd_buf(&s, s.tdi) || rd_buf(&s, s.tdo))
				goto out;
			if (do_shift(&s, 0, s.dr_bits, s.tdi, s.tdo, 
				     1, s.enddr))
				goto out;
			break;
		case XSETSDRMASKS:
			if (rd_buf(&s, s.inc_val) || rd_buf(&s, s.inc_mask))
				goto out;
			break;
		case XSDRINC: {
			int n = rd8(&s);

			if (n < 0)
				goto out;
			if (rd_buf(&s, s.tdi))
				goto out;
			if (do_sdrinc(&s, (unsigned)n))
				goto out;
			break;
		}
		case XSDRB:
			if (rd_buf(&s, s.tdi))
				goto out;
			if (do_shift(&s, 0, s.dr_bits, s.tdi, NULL, 0,
				     0))
				goto out;
			break;
		case XSDRC:
			if (rd_buf(&s, s.tdi))
				goto out;
			if (do_shift(&s, 0, s.dr_bits, s.tdi, NULL, 0,
				     0))
				goto out;
			break;
		case XSDRE:
			if (rd_buf(&s, s.tdi))
				goto out;
			if (do_shift(&s, 0, s.dr_bits, s.tdi, NULL, 1,
				     s.enddr))
				goto out;
			break;
		case XSDRTDOB:
			if (rd_buf(&s, s.tdi) || rd_buf(&s, s.tdo))
				goto out;
			if (do_shift(&s, 0, s.dr_bits, s.tdi, s.tdo, 
				     0, 0))
				goto out;
			break;
		case XSDRTDOC:
			if (rd_buf(&s, s.tdi) || rd_buf(&s, s.tdo))
				goto out;
			if (do_shift(&s, 0, s.dr_bits, s.tdi, s.tdo, 
				     0, 0))
				goto out;
			break;
		case XSDRTDOE:
			if (rd_buf(&s, s.tdi) || rd_buf(&s, s.tdo))
				goto out;
			if (do_shift(&s, 0, s.dr_bits, s.tdi, s.tdo, 
				     1, s.enddr))
				goto out;
			break;
		case XSTATE: {
			int st = rd8(&s);

			if (st < 0)
				goto out;
			if (st > ST_IRUPDATE) {
				fail(&s, "XSTATE with bad state 0x%02x", st);
				goto out;
			}
			if (tap_goto(&s, st))
				goto out;
			break;
		}
		case XENDIR:
		case XENDDR: {
			int v = rd8(&s);

			if (v < 0)
				goto out;
			if (v > 1) {
				fail(&s, "XEND%s with bad value %d",
				     cmd == XENDIR ? "IR" : "DR", v);
				goto out;
			}
			if (cmd == XENDIR)
				s.endir = v;
			else
				s.enddr = v;
			break;
		}
		default:
			fail(&s, "unsupported XSVF command 0x%02x "
			     "(PromWare supports 0x00-0x14 only - regenerate "
			     "the file with svf2xsvf's default options)",
			     (unsigned)cmd);
			goto out;
		}
	}
out:
	free(s.tdi);
	free(s.tdo);
	free(s.mask);
	free(s.cap);
	free(s.inc_val);
	free(s.inc_mask);
	return rc;
}
