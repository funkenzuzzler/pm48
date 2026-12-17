// SPDX-License-Identifier: GPL-2.0-only
/*
 * PLD fuse-map translation, see pld.h.
 *
 * The PD4T machinery (REF: PD_FORMATS.md §2, algo_analysis README
 * "PD4T scripts"): the device record names a transform record (pdd
 * byte 17).  Some of those are dispatch records carrying a script
 * (section id 4) that switches to the real map record per operation -
 * for GAL16V8 (T 4): Program -> T 10, Verify -> T 8.  The map records
 * carry two bit-map sections whose sizes match the pdd stream lengths
 * exactly (GAL16V8: program 276 = section 1 n, read 283 = section 2 n):
 * section 1 translates fuses -> program stream, section 2 translates
 * the read stream -> fuses.  Each map entry is one u16 per source bit:
 * 0xFFFE/0xFFFF skip, else dest bit = e & 0x1FFF with mode e & 0x6000
 * (copy / invert / force 0 / force 1).
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "pld.h"

/* from proto.c */
int pm48__cmd_ok(struct pm48 *p, const char *cmd, char *reply, size_t sz);
int pm48__pld_post_op(struct pm48 *p, const pd_device_t *dev);

/* Pdw operation codes (script "IF operation == arg") */
#define OP_PROGRAM	1
#define OP_VERIFY	2
#define OP_READ		7

struct pld_map {
	pd_section_t	sec;
	unsigned	n_src_bytes;
};

/* find section `id` in a transform record */
static int find_section(pd_blob_t rec, int id, pd_section_t *out)
{
	pd_section_t secs[8];
	int nsec = pd_sections(rec.data, rec.len, secs, 8);
	int s;

	for (s = 0; s < nsec; s++)
		if (secs[s].id == (unsigned)id) {
			*out = secs[s];
			return 0;
		}
	return -1;
}

/*
 * Run a transform record's script for `op`.  Returns the selected
 * record id (the input id when there is no script), or -1 on error.
 * file_qf = the fuse count of the JEDEC file (0 = none loaded yet).
 */
static int run_script(const pd_ctx *db, unsigned rec_id, int op,
		      const uint8_t *fuses, size_t file_qf,
		      char *err, size_t errsz)
{
	pd_blob_t rec = pd_get_transform(db, rec_id);
	pd_section_t script;
	pd_script_tok_t toks[64];
	int actual = (int)rec_id;
	int stack[5], conds[5], sp = 0, i, n;

	if (!rec.len) {
		snprintf(err, errsz, "no PD4T record %u", rec_id);
		return -1;
	}
	if (find_section(rec, 4, &script))
		return actual;			/* no script */
	n = pd_script_tokens(&script, toks, 64);
	for (i = 0; i < n; i++) {
		int take = sp == 0 || stack[sp - 1];

		switch (toks[i].op) {
		case 0xffff:			/* END */
			return actual;
		case 0:			/* NOP */
			break;
		case 1:			/* IF operation == arg */
			if (sp >= 5)
				goto overflow;
			conds[sp] = toks[i].arg == (uint32_t)op;
			stack[sp] = take && conds[sp];
			sp++;
			break;
		case 2:			/* IF fuse[arg] == 1 */
			if (sp >= 5)
				goto overflow;
			conds[sp] = file_qf > toks[i].arg &&
				((fuses[toks[i].arg / 8] >>
				  (7 - toks[i].arg % 8)) & 1);
			stack[sp] = take && conds[sp];
			sp++;
			break;
		case 3:			/* ELSE */
			if (!sp)
				goto bad;
			/* the else-branch is active only when the
			 * enclosing levels are - the condition alone
			 * must not re-activate a dead block */
			stack[sp - 1] = (sp < 2 || stack[sp - 2]) &&
				!conds[sp - 1];
			break;
		case 4:			/* ENDIF */
			if (!sp)
				goto bad;
			sp--;
			break;
		case 5:			/* SET_T arg */
			if (take)
				actual = (int)toks[i].arg;
			break;
		case 6:			/* ERROR arg */
			if (take) {
				snprintf(err, errsz, "transform rejects "
					 "this file (error %lu)",
					 (unsigned long)toks[i].arg);
				return -1;
			}
			break;
		case 9:			/* IF file QF == arg */
		case 10:
			if (sp >= 5)
				goto overflow;
			conds[sp] = file_qf == toks[i].arg;
			stack[sp] = take && conds[sp];
			sp++;
			break;
		case 13:			/* IF op in {Program, Verify} */
			if (sp >= 5)
				goto overflow;
			conds[sp] = op == OP_PROGRAM || op == OP_VERIFY;
			stack[sp] = take && conds[sp];
			sp++;
			break;
		default:			/* 7 MISC / 8 class: ignored */
			break;
		}
	}
	return actual;
overflow:
	snprintf(err, errsz, "transform script: IF overflow");
	return -1;
bad:
	snprintf(err, errsz, "transform script: bad ELSE/ENDIF");
	return -1;
}

/* load bit-map section `want_id` of record `rec_id` */
static int load_map(const pd_ctx *db, unsigned rec_id, int want_id,
		    struct pld_map *m, char *err, size_t errsz)
{
	pd_blob_t rec = pd_get_transform(db, rec_id);
	uint16_t type;
	uint32_t count;

	if (!rec.len) {
		snprintf(err, errsz, "no PD4T record %u", rec_id);
		return -1;
	}
	if (find_section(rec, want_id, &m->sec)) {
		snprintf(err, errsz, "PD4T record %u has no section %d",
			 rec_id, want_id);
		return -1;
	}
	if (pd_body_info(&m->sec, &type, &count) || type != 2) {
		snprintf(err, errsz, "PD4T %u section %d: not a bit map",
			 rec_id, want_id);
		return -1;
	}
	m->n_src_bytes = (unsigned)count;
	return 0;
}

/* fuse-buffer bit accessors: fuse n = byte n/8, bit 7-(n%8) */
static int gbit(const uint8_t *buf, size_t n)
{
	return (buf[n / 8] >> (7 - n % 8)) & 1;
}

static size_t first_diff(const uint8_t *a, const uint8_t *b, size_t nbits)
{
	size_t i;

	for (i = 0; i < nbits; i++)
		if (gbit(a, i) != gbit(b, i))
			return i;
	return nbits;
}

static void sbit(uint8_t *buf, size_t n, int v)
{
	if (v)
		buf[n / 8] |= (uint8_t)(0x80 >> n % 8);
	else
		buf[n / 8] &= (uint8_t)~(0x80 >> n % 8);
}

/* stream-bit accessors for map entry (byte b, bit number B): the
 * entry for bit B pairs with physical bit 1<<B of stream byte b */
static int sget(const uint8_t *stream, unsigned b, unsigned bit)
{
	return (stream[b] >> bit) & 1;
}

static void sput(uint8_t *stream, unsigned b, unsigned bit, int v)
{
	if (v)
		stream[b] |= (uint8_t)(1 << bit);
	else
		stream[b] &= (uint8_t)~(1 << bit);
}

/*
 * Fuses -> program stream through the program map (section 1), in the
 * INVERSE direction: the map's source index is a bit in the STREAM
 * and its dest bit the fuse it corresponds to (the section's n equals
 * the program stream length, its dest range the fuse count), so
 * programming writes stream[src] = fuses[dest].
 */
static void apply_prog_map(const struct pld_map *m, const uint8_t *fuses,
			   size_t nfuse_bytes, uint8_t *stream,
			   size_t stream_len)
{
	unsigned b, bit;

	memset(stream, 0, stream_len);
	for (b = 0; b < m->n_src_bytes && b < stream_len; b++) {
		for (bit = 0; bit < 8; bit++) {
			uint16_t e;
			size_t fuse = e & 0x1fff;
			int v;

			if (pd_map2_entry(&m->sec, b, bit, &e) ||
			    e == 0xfffe || e == 0xffff)
				continue;
			fuse = e & 0x1fff;
			switch (e & 0x6000) {
			case 0x0000:
				v = fuse / 8 < nfuse_bytes ?
					gbit(fuses, fuse) : 0;
				break;
			case 0x4000:
				v = !(fuse / 8 < nfuse_bytes ?
					gbit(fuses, fuse) : 0);
				break;
			case 0x2000:
				v = 0;
				break;
			default:
				v = 1;
				break;
			}
			sput(stream, b, bit, v);
		}
	}
}

/*
 * Read stream -> fuses through the read map (section 2), FORWARD: the
 * map's source index is a bit in the read stream (the section's n
 * equals the read stream length) and its dest bit the fuse position.
 * Stream bit order (verified against a PromWare USB trace): the entry
 * for bit number B of source byte b pairs with physical bit 1<<B of
 * stream byte b (bit 7 = MSB).
 */
static void apply_read_map(const struct pld_map *m, const uint8_t *stream,
			   size_t stream_len, uint8_t *fuses,
			   size_t nfuse_bytes)
{
	unsigned b, bit;

	for (b = 0; b < m->n_src_bytes && b < stream_len; b++) {
		for (bit = 0; bit < 8; bit++) {
			uint16_t e;
			size_t fuse;
			int v;

			if (pd_map2_entry(&m->sec, b, bit, &e) ||
			    e == 0xfffe || e == 0xffff)
				continue;
			fuse = e & 0x1fff;
			if (fuse / 8 >= nfuse_bytes)
				continue;
			switch (e & 0x6000) {
			case 0x0000:
				v = sget(stream, b, bit);
				break;
			case 0x4000:
				v = !sget(stream, b, bit);
				break;
			case 0x2000:
				v = 0;
				break;
			default:
				v = 1;
				break;
			}
			sbit(fuses, fuse, v);
		}
	}
}

/*
 * Pick record + map for an operation.  For OP_READ the dispatch
 * script usually selects nothing (the loaded record has no read map),
 * so fall back to the record selected for OP_VERIFY - the one whose
 * section 2 describes the actual read stream.
 */
static int select_map(struct pm48 *p, const pd_device_t *dev, int op,
		      int section_id, const uint8_t *fuses, size_t file_qf,
		      struct pld_map *m)
{
	char err[128];
	int rec = run_script(p->db, dev->pd4t_id, op, fuses, file_qf,
			     err, sizeof(err));

	if (rec < 0) {
		pm48_set_err(p, "%s", err);
		return -1;
	}
	if (!load_map(p->db, (unsigned)rec, section_id, m, err, sizeof(err)))
		return 0;			/* got the map */
	/* for reads the dispatch script often selects nothing useful -
	 * the record selected for Verify carries the read map */
	if (op == OP_READ) {
		rec = run_script(p->db, dev->pd4t_id, OP_VERIFY, fuses,
				 file_qf, err, sizeof(err));
		if (rec >= 0 &&
		    !load_map(p->db, (unsigned)rec, section_id, m,
			      err, sizeof(err)))
			return 0;
	}
	pm48_set_err(p, "%s", err);
	return -1;
}

int pld_program(struct pm48 *p, const pd_device_t *dev,
		const uint8_t *fuses, size_t nbits, size_t file_qf)
{
	size_t stream_len = dev->wr_stream_len;
	uint8_t *stream;
	int ret;

	if (!dev->pd4t_id) {
		/* no transform: the fuse buffer is the stream */
		stream_len = (nbits + 7) / 8;
		stream = malloc(stream_len);
		if (!stream)
			return -1;
		memcpy(stream, fuses, stream_len);
		ret = pm48_program(p, dev, stream, stream_len, 0);
		free(stream);
		return ret;
	}
	{
		struct pld_map m;

		if (select_map(p, dev, OP_PROGRAM, 1, fuses, file_qf, &m))
			return -1;
		if (!stream_len)
			stream_len = m.n_src_bytes;
		stream = malloc(stream_len);
		if (!stream)
			return -1;
		apply_prog_map(&m, fuses, (nbits + 7) / 8, stream,
			       stream_len);
		ret = pm48_program(p, dev, stream, stream_len, 0);
		free(stream);
		if (ret)
			return ret;
		/*
		 * Verify by reading back — the device reports "Y"
		 * even when the part is broken.  PromWare's sequence
		 * (from the write-fail USB trace): HN (status check,
		 * NOT HU — the status set comes only after
		 * verification), then the read-back, then HU+HL+HI.
		 */
		{
			uint8_t *rbuf = malloc((nbits + 7) / 8);
			uint8_t *rstream = malloc(dev->rd_stream_len);
			struct pld_map rm;
			char srep[256];
			int bad = 0;

			if (!rbuf || !rstream) {
				free(rbuf);
				free(rstream);
				return -1;
			}
			/* HN: status check after write (PromWare sends
			 * this instead of HU+HL+HI) */
			if (pm48__cmd_ok(p, "HN", srep, sizeof(srep))) {
				free(rbuf);
				free(rstream);
				return -1;
			}
			memset(rbuf, 0, (nbits + 7) / 8);
			ret = pm48_read(p, dev, rstream,
					dev->rd_stream_len, 0);
			if (!ret && !select_map(p, dev, OP_READ, 2,
						NULL, 0, &rm)) {
				apply_read_map(&rm, rstream,
					       dev->rd_stream_len, rbuf,
					       (nbits + 7) / 8);
				if (memcmp(rbuf, fuses, (nbits + 7) / 8)) {
					size_t d = first_diff(rbuf, fuses,
							     nbits);

					pm48_set_err(p,
						     "program verify failed "
						     "at fuse %zu", d);
					bad = 1;
				}
			}
			free(rbuf);
			free(rstream);
			/* pm48_read already sent the HU+HL+HI teardown
			 * (and HL via op_led_off) — do NOT send it again */
			if (bad || ret)
				return -1;
		}
		return 0;
	}
}

int pld_read(struct pm48 *p, const pd_device_t *dev,
	     uint8_t *fuses, size_t nbits)
{
	size_t stream_len = dev->rd_stream_len;
	uint8_t *stream;
	int ret;

	if (!dev->pd4t_id) {
		stream_len = (nbits + 7) / 8;
		stream = malloc(stream_len);
		if (!stream)
			return -1;
		ret = pm48_read(p, dev, stream, stream_len, 0);
		if (!ret)
			memcpy(fuses, stream, stream_len);
		free(stream);
		return ret;
	}
	{
		struct pld_map m;

		if (select_map(p, dev, OP_READ, 2, NULL, 0, &m))
			return -1;
		if (!stream_len)
			stream_len = m.n_src_bytes;
		stream = malloc(stream_len);
		if (!stream)
			return -1;
		ret = pm48_read(p, dev, stream, stream_len, 0);
		if (!ret)
			apply_read_map(&m, stream, stream_len, fuses,
				       (nbits + 7) / 8);
		free(stream);
		return ret;
	}
}

int pld_verify(struct pm48 *p, const pd_device_t *dev,
	       const uint8_t *fuses, size_t nbits, size_t file_qf)
{
	size_t n = (nbits + 7) / 8;
	uint8_t *rbuf = malloc(n);

	if (!rbuf)
		return -1;
	/* pre-fill with the expected image so that fuses the read map
	 * does not cover compare as equal */
	memcpy(rbuf, fuses, n);
	(void)file_qf;
	if (pld_read(p, dev, rbuf, nbits)) {
		free(rbuf);
		return -1;
	}
	if (memcmp(rbuf, fuses, n)) {
		pm48_set_err(p, "verify: fuse map differs");
		free(rbuf);
		return -1;
	}
	free(rbuf);
	return 0;
}
