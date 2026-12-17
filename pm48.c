// SPDX-License-Identifier: GPL-2.0-only
/*
 * pm48 - command-line EPROMmer for the MQP Pin-Master 48.
 *
 * Device types come from the PromWare databases via libpd; the programmer
 * is driven over USB (see link.h / proto.h).
 *
 */
#include <getopt.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "../libpd/pd.h"
#include "ihex.h"
#include "jed.h"
#include "pld.h"
#include "proto.h"

static const char *const usage =
	"Usage: pm48 [OPTION]... OPERATION [FILE]...\n"
	"\n"
	"Device operations (combine freely, executed in the order given):\n"
	"	--identify		identify the part in the socket (must be\n"
	"				first; the found type is used for the rest)\n"
	"	--blank			blank check\n"
	"	--checksum		device checksum\n"
	"	--erase			erase\n"
	"	--read [FILE]		read the device into FILE\n"
	"	--write [FILE]		program FILE into the device\n"
	"	--verify [FILE]		read the device back and compare with FILE\n"
	"\n"
	"Standalone operations (cannot be combined):\n"
	"	--probe			connect to the programmer, show its identity\n"
	"	--list [PATTERN]	list device types (optional name substring)\n"
	"	--info			show the database record for --device\n"
	"\n"
	"FILE for --read/--write/--verify may be given as --write=FILE, as a\n"
	"positional argument, or via -o/-i.  --verify compares only; it does not\n"
	"program (use --write --verify for that).\n"
	"\n"
	"Options (may appear in any order):\n"
	"	--device NAME		device type (required for device operations)\n"
	"	-o, --output FILE	output file for --read ('-' = stdout)\n"
	"	-i, --input FILE	input file for --write/--verify\n"
	"	-f, --format FORMAT	bin (default), ihex or jed (PLD fuse\n"
	"				map; jed is the default for devices with\n"
	"				a PD4T transform) or raw (PLD: the\n"
	"				untranslated device data stream)\n"
	"--special-func NAME[=HEX]  run a named special-function\n"
	"				flow (list shows the table); HEX supplies\n"
	"				the payload, --special-mode N the mode\n"
	"	--special HEX		raw special-function exchange (HXS):\n"
	"				send these hex bytes, print the reply\n"
	"	--play-xsvf FILE	play an XSVF file over JTAG (XAPP503\n"
	"				subset); --device must select the JTAG/ISP\n"
	"				variant record of the chip\n"
	"	--start N		start address (default: device base)\n"
	"	--bytes X/Y		byte-lane select for --read/--write/--verify\n"
	"				on 16/32-bit devices: X = first byte of\n"
	"				the group, Y = bytes skipped after it\n"
	"				(0/1 = even bytes, 1/1 = odd bytes, 0/3 =\n"
	"				byte 0 of each 32-bit word).  The file\n"
	"				stays a full-size image: on read the\n"
	"				other lanes in the file are kept, on\n"
	"				write they are skipped (programmed as\n"
	"				0xFF, which the programmer does not\n"
	"				pulse).\n"
	"	--size N		number of bytes (default: device size)\n"
	"	-d, --db DIR		database directory (default $PM48_DB or\n"
	"				/usr/share/mqp/"
	"	-v, --verbose		trace the protocol on stderr\n"
	"	-h, --help		this help\n"
	"\n"
	"Example: pm48 --erase --blank --write x.bin --verify --device 28F020\n";

struct opts {
	const char *db;
	int verbose;
	uint32_t start;
	uint32_t size;
	int have_start;
	int have_size;
	int format_ihex;
	int format_jed;
	int format_raw;
	unsigned byte_sel;		/* --bytes X/Y: first byte of the group */
	unsigned byte_skip;		/* ... and bytes skipped after it */
	int have_bytes;
	unsigned special_mode;		/* --special-mode N */
};


/* ------------------------------------------------------------------ */
/* helpers */

static int lc(int c)
{
	return c >= 'A' && c <= 'Z' ? c - 'A' + 'a' : c;
}

/* case-insensitive substring match; 0xFA in database names is a space */
static int name_contains(const char *name, const char *pat)
{
	const char *n = name;

	while (*n) {
		const char *a = n;
		const char *b = pat;
		int ok = 1;

		while (*b && ok) {
			int ca = (unsigned char)*a++;
			int cb = (unsigned char)*b++;

			if (ca == 0xfa)
				ca = ' ';
			if (ca == '\0' || lc(ca) != lc(cb))
				ok = 0;
		}
		if (ok && *b == '\0')
			return 1;
		n++;
	}
	return 0;
}

/* find a device by name; prefer the "preferred" record among the matches */
static int pick_device(const pd_ctx *db, const char *name, pd_device_t *dev)
{
	pd_device_t hits[32];
	int n = pd_find_devices(db, name, hits, 32);
	int i;

	if (n <= 0)
		return -1;
	*dev = hits[0];
	for (i = 0; i < n && i < 32; i++) {
		if (hits[i].preferred) {
			*dev = hits[i];
			break;
		}
	}
	return n;
}

/* find a device by HT key (what --identify returns); prefer a
 * preferred record that also has an algorithm plug-in */
static int pick_by_ht(const pd_ctx *db, unsigned ht_key, pd_device_t *dev)
{
	pd_device_t hits[16];
	int n = pd_find_by_ht(db, ht_key, hits, 16);
	int i, best = -1;

	if (n <= 0)
		return 0;
	for (i = 0; i < n && i < 16; i++) {
		if (!hits[i].pd4r_id)
			continue;
		if (best < 0 || (hits[i].preferred && !hits[best].preferred))
			best = i;
	}
	*dev = hits[best < 0 ? 0 : best];
	return n;
}

/* JEDEC manufacturer codes seen in the pdd signature fields */
static const char *jedec_name(unsigned code)
{
	switch (code) {
	case 0x01: return "AMD";
	case 0x04: return "Fujitsu";
	case 0x07: return "Hitachi";
	case 0x15: return "Philips";
	case 0x1c: return "Mitsubishi";
	case 0x1e:
	case 0x1f: return "Atmel";
	case 0x20: return "ST";
	case 0x29: return "Microchip";
	case 0x31: return "Catalyst";
	case 0x89: return "Intel";
	case 0x8f: return "National";
	case 0x97: return "TI";
	case 0x98: return "Toshiba";
	case 0xbf: return "SST";
	case 0xc2: return "Macronix";
	default:   return "unknown";
	}
}

/* ------------------------------------------------------------------ */
/* commands that only need the database */

/* device names carry 0xFA where MQP means a space - render it as one */
static void clean_name(char *dst, size_t dstsz, const char *name)
{
	size_t i;

	for (i = 0; i + 1 < dstsz && name[i]; i++)
		dst[i] = (unsigned char)name[i] == 0xfa ? ' ' : name[i];
	dst[i] = '\0';
}

/* "PLCC-44"-style package + pin count (pdd bytes 98 / 90-91);
 * "-" when the record has no package code.  The pin field is a full
 * u16, but 0x00FF is a stale placeholder on 24 records (big-BGA
 * CPLDs whose real count is in the name: EPM9xxx-356, XC95xxx-BG352
 * ...) - Pdw's device info prints the raw value too (0x4B7733,
 * format "%d"), so we show it as-is rather than hiding it. */
static void pkg_str(char *dst, size_t dstsz, const pd_device_t *d)
{
	const char *pkg = pd_package_name(d->package);

	if (!pkg)
		pkg = "?";
	if (pkg[0] != '-' && d->pins)
		snprintf(dst, dstsz, "%s-%u", pkg, d->pins);
	else
		snprintf(dst, dstsz, "%s", pkg);
}

static int cmd_list(const pd_ctx *db, const char *pattern, int verbose)
{
	pd_device_t d;
	int i, n = pd_device_count(db);

	for (i = 1; i <= n; i++) {
		char name[32];
		char pkg[32];
		const char *vendor;

		if (pd_device_at(db, i, &d))
			continue;
		if (pattern && !name_contains(d.name, pattern))
			continue;
		clean_name(name, sizeof(name), d.name);
		pkg_str(pkg, sizeof(pkg), &d);
		/* vendor REF: Pdw string resource 2000 + pdd byte 64;
		 * package name REF: 5000 + pdd byte 98;
		 * the database ids/algorithm number only with -v */
		vendor = pd_vendor_name(d.vendor);
		if (!vendor)
			vendor = "?";
		if (verbose)
			printf("%-23s %-24s %-13s pd4r %-3u pd4x %-3u "
			       "pd4t %-3u pd4e %-3u algo %u key %04x\n",
			       vendor, name, pkg,
			       d.pd4r_id, d.pd4x_id, d.pd4t_id, d.pd4e_id,
			       d.algo, d.ht_key);
		else
			printf("%-23s %-24s %-13s\n", vendor, name, pkg);
	}
	return 0;
}

static void print_volts(const char *what, unsigned bcd)
{
	long c = pd_bcd_cents(bcd);

	if (c > 0)
		printf("%s %ld.%02ld V", what, c / 100, c % 100);
	else
		printf("%s -", what);
}

static int cmd_info(const pd_ctx *db, const char *name)
{
	pd_device_t d;

	if (pick_device(db, name, &d) < 0) {
		fprintf(stderr, "pm48: no device '%s' in the database\n", name);
		return 1;
	}
	{
		char name[32];

		clean_name(name, sizeof(name), d.name);
		printf("record %u: %s%s\n", d.recno, name,
	       d.preferred ? "  [preferred]" : "");
	}
	printf("algorithm %u, ids: pd4r %u, pd4x %u, pd4t %u, pd4e %u\n",
	       d.algo, d.pd4r_id, d.pd4x_id, d.pd4t_id, d.pd4e_id);
	printf("size %u bytes, width %u bit, base 0x%x\n", d.size, d.width,
	       d.base);
	print_volts("Vpp", d.vpp);
	printf(", ");
	print_volts("Vcc", d.vcc);
	printf("\npulses: %u x %u us (over-program %u us)\n", d.max_pulses,
	       d.pulse_us, d.overpulse_us);
	printf("HT key 0x%04x, adapter 0x%04x, pins %u\n",
	       d.ht_key, d.adapter, d.pins);
	{
		char pkg[32];

		pkg_str(pkg, sizeof(pkg), &d);
		printf("vendor %s (0x%02x), package %s (0x%02x)\n",
		       pd_vendor_name(d.vendor) ? : "?", d.vendor,
		       pkg, d.package);
	}
	if (pd_category_name(d.category))
		printf("category %s (0x%02x)\n", pd_category_name(d.category),
		       d.category);
	return 0;
}

/* ------------------------------------------------------------------ */
/* commands that need the programmer */

static int open_link_and_db(const struct opts *o, struct pm48 **out)
{
	const char *banner = NULL;
	pd_ctx *db;

	db = pd_open(o->db);
	if (!db) {
		fprintf(stderr, "pm48: database: %s\n", pd_error(NULL));
		return -1;
	}
	*out = pm48_open(o->verbose, &banner);
	if (!*out) {
		fprintf(stderr, "pm48: %s\n", pm48_err(*out));
		pd_close(db);
		return -1;
	}
	(*out)->db = db;
	if (banner) {
		printf("%s\n", banner);
		free((void *)banner);
	}
	printf("PM48, host protocol V%s\n", (*out)->version);
	return 0;
}

static int select_rec(struct pm48 *p, const pd_device_t *dev)
{
	if (dev->pd4r_id == 0) {
		fprintf(stderr, "pm48: %s has no algorithm plug-in\n",
			dev->name);
		return -1;
	}
	return pm48_select_device(p, dev);
}

/*
 * Find and select a device by name.  When several records share the
 * name, try each in turn — the programmer rejects records whose HT
 * key it doesn't know (stale registration-level entries) with NT,
 * so fall through to the next sibling.
 */
static int need_device(struct pm48 *p, const char *name, pd_device_t *dev)
{
	pd_device_t hits[16];
	int n = pd_find_devices(p->db, name, hits, 16);
	int i;

	if (n <= 0) {
		fprintf(stderr, "pm48: no device '%s' in the database\n", name);
		return -1;
	}
	if (n > 16)
		n = 16;
	if (n > 1)
		fprintf(stderr, "pm48: %d records named '%s', using record %u\n",
			n, name, hits[0].recno);
	for (i = 0; i < n; i++) {
		*dev = hits[i];
		if (!select_rec(p, dev))
			return 0;
		/* NT (unknown HT key) — try the next sibling */
		if (i + 1 < n)
			fprintf(stderr, "pm48: record %u rejected, "
				"trying record %u\n",
				hits[i].recno, hits[i + 1].recno);
	}
	return -1;
}

static int cmd_probe(const struct opts *o)
{
	struct pm48 *p;

	if (open_link_and_db(o, &p))
		return 1;
	pm48_info(p);			/* V/D/OH/U/L queries */
	pm48_close(p);
	return 0;
}

static uint8_t *load_file(const char *path, int ihex, uint32_t base,
			  size_t size, size_t *outlen)
{
	FILE *f = fopen(path, "rb");
	uint8_t *buf;
	char err[128];

	if (!f) {
		fprintf(stderr, "pm48: %s: %m\n", path);
		return NULL;
	}
	buf = malloc(size);
	if (!buf) {
		fclose(f);
		return NULL;
	}
	memset(buf, 0xff, size);
	if (ihex) {
		long n = ihex_read(f, buf, size, base, err, sizeof(err));

		if (n < 0) {
			fprintf(stderr, "pm48: %s: %s\n", path, err);
			free(buf);
			fclose(f);
			return NULL;
		}
		*outlen = (size_t)n;
	} else {
		size_t got = fread(buf, 1, size, f);

		if (ferror(f)) {
			fprintf(stderr, "pm48: %s: read error\n", path);
			free(buf);
			fclose(f);
			return NULL;
		}
		if (got == 0 && size) {
			fprintf(stderr, "pm48: %s: empty file\n", path);
			free(buf);
			fclose(f);
			return NULL;
		}
		*outlen = got;
	}
	fclose(f);
	return buf;
}

static int save_file(const char *path, int ihex, const uint8_t *buf,
		     size_t len, uint32_t base)
{
	FILE *f = strcmp(path, "-") ? fopen(path, "wb") : stdout;

	if (!f) {
		fprintf(stderr, "pm48: %s: %m\n", path);
		return -1;
	}
	if (ihex)
		ihex_write(f, buf, len, base);
	else if (fwrite(buf, 1, len, f) != len)
		fprintf(stderr, "pm48: %s: write error\n", path);
	if (f != stdout)
		fclose(f);
	return 0;
}

/* fill start/size from the device record and the command line */
static void get_range(const struct opts *o, const pd_device_t *d,
		      uint32_t *start, size_t *size)
{
	*start = o->have_start ? o->start : d->base;
	if (o->have_size)
		*size = o->size;
	else if (d->size)
		*size = d->size;
	else
		*size = 1U << 20;
}

/* is buffer offset i part of the selected byte lane? */
static int lane_has(const struct opts *o, size_t i)
{
	return i >= o->byte_sel && !((i - o->byte_sel) % (o->byte_skip + 1));
}

/* blank everything outside the selected lane to 0xFF - the programmer's
 * program routines skip 0xFF bytes without pulsing, so only the lane
 * is written (REF: r09 0x4524, r27 program path) */
static void mask_lane(const struct opts *o, uint8_t *buf, size_t len)
{
	size_t i;

	if (!o->have_bytes)
		return;
	for (i = 0; i < len; i++)
		if (!lane_has(o, i))
			buf[i] = 0xff;
}

/* compare only the selected lane */
static int lane_differs(const struct opts *o, const uint8_t *a,
			const uint8_t *b, size_t len)
{
	size_t i;

	if (!o->have_bytes)
		return memcmp(a, b, len) != 0;
	for (i = o->byte_sel; i < len; i += o->byte_skip + 1)
		if (a[i] != b[i])
			return 1;
	return 0;
}

/* load an existing image for a lane read: a missing or empty file is
 * fine (all 0xFF); the other lanes' content is preserved */
static uint8_t *load_image(const char *path, int ihex, uint32_t base,
			   size_t size)
{
	FILE *f = fopen(path, "rb");
	uint8_t *buf = malloc(size);
	char err[128];

	if (!buf)
		return NULL;
	memset(buf, 0xff, size);
	if (!f)
		return buf;
	if (ihex)
		ihex_read(f, buf, size, base, err, sizeof(err));
	else
		fread(buf, 1, size, f);
	fclose(f);
	return buf;
}

/* ------------------------------------------------------------------ */
/* operations as long-only options (values above any short option char) */
enum {
	OPT_PROBE = 1000,
	OPT_LIST,
	OPT_INFO,
	OPT_IDENTIFY,
	OPT_BLANK,
	OPT_CHECKSUM,
	OPT_ERASE,
	OPT_READ,
	OPT_WRITE,
	OPT_VERIFY,
	OPT_SPECIAL,
	OPT_SPECIAL_FUNC,
	OPT_SPECIAL_MODE,
	OPT_PLAY_XSVF,
	OPT_DEVICE,
	OPT_START,
	OPT_SIZE,
	OPT_BYTES,
};

/* ------------------------------------------------------------------ */
/* PLD (fuse map) operations */

static int is_pld(const struct opts *o, const pd_device_t *d)
{
	return o->format_jed || d->pd4t_id;
}

static int load_fuses(const char *path, uint8_t *fuses, size_t nbits,
		      size_t *qf, int *security)
{
	FILE *f = fopen(path, "r");
	char err[128];

	if (!f) {
		fprintf(stderr, "pm48: %s: %m\n", path);
		return -1;
	}
	*qf = jed_read(f, fuses, nbits, security, err, sizeof(err));
	fclose(f);
	if (!*qf) {
		fprintf(stderr, "pm48: %s: %s\n", path, err);
		return -1;
	}
	if (*qf > nbits) {
		fprintf(stderr, "pm48: %s: QF %zu exceeds device fuse count "
			"%zu\n", path, *qf, nbits);
		return -1;
	}
	return 0;
}

static int save_fuses(const char *path, const uint8_t *fuses,
		      size_t nbits)
{
	FILE *f = strcmp(path, "-") ? fopen(path, "w") : stdout;

	if (!f) {
		fprintf(stderr, "pm48: %s: %m\n", path);
		return -1;
	}
	jed_write(f, fuses, nbits, -1);
	if (f != stdout)
		fclose(f);
	return 0;
}

/* ------------------------------------------------------------------ */
/* operation chains */

#define MAX_OPS		32

struct op_ent {
	int		kind;		/* OPT_* operation */
	const char	*file;		/* --read=x / --write=x / --verify=x */
};

/*
 * Run the device operations in the order they were given on the command
 * line, stopping at the first failure.  The link and the device type are
 * set up once; --verify reads the device and compares, it does not program.
 */
static int run_chain(const struct opts *o, const char *name,
		     const struct op_ent *ops, int nops,
		     const char *infile, const char *outfile)
{
	struct pm48 *p;
	pd_device_t dev;
	const char *cur_in = infile;
	int i, first = 0;

	if (open_link_and_db(o, &p))
		return 1;

	if (ops[0].kind == OPT_IDENTIFY) {
		unsigned ht_key;
		uint32_t sig;

		printf("identifying...\n");
		if (pm48_identify(p, &ht_key, &sig))
			goto fail;
		printf("signature: manufacturer 0x%02X (%s), device code "
		       "0x%02X, MQP code %04X\n",
		       sig & 0xff, jedec_name(sig & 0xff),
		       (sig >> 8) & 0xff, ht_key);
		if (!pick_by_ht(p->db, ht_key, &dev)) {
			fprintf(stderr, "pm48: no database record for MQP "
				"code %04X\n", ht_key);
			goto fail;
		}
		printf("socket: %s (record %u)\n", dev.name, dev.recno);
		first = 1;
		if (nops == 1) {
			pm48_close(p);
			return 0;
		}
		name = dev.name;
	}

	/*
	 * Pre-load PLD fuse files before touching the hardware: a bad
	 * file (checksum, parse error, wrong fuse count) must not leave
	 * the box with VCC applied by the socket check and no operation
	 * to power it down.  Look up the device record from the
	 * database (no hardware access) to get the fuse count.
	 */
	if (!first || dev.pd4t_id) {
		pd_device_t rec;

		if (!first)
			pick_device(p->db, name, &rec);
		else
			rec = dev;	/* identify already filled it */
		if (rec.pd4t_id) {
			for (i = first; i < nops; i++) {
				const char *file;
				uint8_t *buf;
				size_t qf;
				int sec;

				if (ops[i].kind != OPT_WRITE &&
				    ops[i].kind != OPT_VERIFY)
					continue;
				file = ops[i].file ? ops[i].file :
					(ops[i].kind == OPT_WRITE ?
					 infile : NULL);
				if (!file)
					continue;
				buf = malloc((rec.size + 7) / 8);
				if (!buf)
					continue;
				if (load_fuses(file, buf, rec.size,
					       &qf, &sec)) {
					free(buf);
					goto fail;	/* bad file */
				}
				free(buf);
			}
		}
	}

	if (first ? select_rec(p, &dev) : need_device(p, name, &dev))
		goto fail;

	for (i = first; i < nops; i++) {
		const struct op_ent *op = &ops[i];
		const char *file;
		uint8_t *buf, *rbuf;
		uint32_t start;
		size_t size, len;
		int ret = -1;

		switch (op->kind) {
		case OPT_BLANK:
			printf("blank check...\n");
			ret = pm48_blank(p, &dev);
			break;
		case OPT_CHECKSUM:
			ret = pm48_checksum(p, &dev);
			break;
		case OPT_ERASE:
			printf("erasing...\n");
			ret = pm48_erase(p, &dev);
			break;
		case OPT_READ:
			file = op->file ? op->file : outfile;
			if (!file) {
				fprintf(stderr,
					"pm48: --read needs a file name\n");
				goto fail;
			}
			if (is_pld(o, &dev)) {
				size_t len = dev.rd_stream_len ?
					dev.rd_stream_len :
					(dev.size + 7) / 8;

				if (o->have_bytes || o->have_start ||
				    o->have_size) {
					fprintf(stderr, "pm48: --bytes/"
						"--start/--size do not apply "
						"to fuse maps\n");
					goto fail;
				}
				if (o->format_raw) {
					/* untranslated data stream */
					buf = malloc(len);
					if (!buf)
						goto fail;
					printf("reading %zu byte raw stream "
					       "into %s...\n", len, file);
					if (pm48_read(p, &dev, buf, len,
						      0)) {
						free(buf);
						goto fail;
					}
					ret = save_file(file, 0, buf, len,
							0);
					free(buf);
					break;
				}
				buf = malloc((dev.size + 7) / 8);
				if (!buf)
					goto fail;
				memset(buf, 0, (dev.size + 7) / 8);
				printf("reading %u fuses into %s...\n",
				       dev.size, file);
				if (pld_read(p, &dev, buf, dev.size)) {
					free(buf);
					goto fail;
				}
				ret = save_fuses(file, buf, dev.size);
				free(buf);
				break;
			}
			get_range(o, &dev, &start, &size);
			buf = malloc(size);
			if (!buf)
				goto fail;
			printf("reading %zu bytes from 0x%x into %s...\n",
			       size, start, file);
			if (pm48_read(p, &dev, buf, size, start)) {
				free(buf);
				goto fail;
			}
			if (o->have_bytes) {
				/* scatter the selected lane into the
				 * existing image; the other lanes in
				 * the file are kept */
				uint8_t *img = load_image(file,
						o->format_ihex, start, size);

				if (!img) {
					free(buf);
					goto fail;
				}
				{
					size_t j;

					for (j = o->byte_sel; j < size;
					     j += o->byte_skip + 1)
						img[j] = buf[j];
				}
				ret = save_file(file, o->format_ihex, img,
						size, start);
				free(img);
			} else {
				ret = save_file(file, o->format_ihex, buf,
						size, start);
			}
			free(buf);
			break;
		case OPT_WRITE:
			file = op->file ? op->file : cur_in;
			if (!file) {
				fprintf(stderr,
					"pm48: --write needs a file name\n");
				goto fail;
			}
			cur_in = file;
			if (is_pld(o, &dev) && o->format_raw) {
				buf = load_file(file, 0, 0, 1 << 20, &len);
				if (!buf)
					goto fail;
				printf("writing %zu byte raw stream from "
				       "%s...\n", len, file);
				ret = pm48_program(p, &dev, buf, len, 0);
				free(buf);
				break;
			}
			if (is_pld(o, &dev)) {
				size_t qf;
				int security;

				if (o->have_bytes || o->have_start ||
				    o->have_size) {
					fprintf(stderr, "pm48: --bytes/"
						"--start/--size do not apply "
						"to fuse maps\n");
					goto fail;
				}
				buf = malloc((dev.size + 7) / 8);
				if (!buf)
					goto fail;
				if (load_fuses(file, buf, dev.size, &qf,
					       &security)) {
					free(buf);
					goto fail;
				}
				if (security > 0)
					fprintf(stderr, "pm48: warning: "
						"security fuse ignored\n");
				printf("programming %u fuses from %s...\n",
				       dev.size, file);
				ret = pld_program(p, &dev, buf, dev.size, qf);
				free(buf);
				break;
			}
			get_range(o, &dev, &start, &size);
			buf = load_file(file, o->format_ihex, start, size,
					&len);
			if (!buf)
				goto fail;
			mask_lane(o, buf, len);
			printf("writing %zu bytes at 0x%x from %s...\n",
			       len, start, file);
			ret = pm48_program(p, &dev, buf, len, start);
			free(buf);
			break;
		case OPT_VERIFY:
			file = op->file ? op->file : cur_in;
			if (!file) {
				fprintf(stderr,
					"pm48: --verify needs a file name\n");
				goto fail;
			}
			if (is_pld(o, &dev)) {
				size_t qf;
				int security;

				buf = malloc((dev.size + 7) / 8);
				if (!buf)
					goto fail;
				if (load_fuses(file, buf, dev.size, &qf,
					       &security)) {
					free(buf);
					goto fail;
				}
				printf("verifying %u fuses against %s...\n",
				       dev.size, file);
				if (pld_verify(p, &dev, buf, dev.size, qf)) {
					free(buf);
					goto fail;
				}
				free(buf);
				printf("OK\n");
				ret = 0;
				break;
			}
			get_range(o, &dev, &start, &size);
			buf = load_file(file, o->format_ihex, start, size,
					&len);
			if (!buf)
				goto fail;
			rbuf = malloc(len);
			if (!rbuf) {
				free(buf);
				goto fail;
			}
			printf("verifying %zu bytes against %s...\n", len,
			       file);
			if (pm48_read(p, &dev, rbuf, len, start)) {
				free(buf);
				free(rbuf);
				goto fail;
			}
			if (lane_differs(o, rbuf, buf, len)) {
				fprintf(stderr, "pm48: verify: data differs\n");
				free(buf);
				free(rbuf);
				goto fail;
			}
			free(buf);
			free(rbuf);
			printf("OK\n");
			ret = 0;
			break;
		case OPT_SPECIAL: {
			uint8_t sdata[128];
			unsigned slen = 0;
			const char *hex = op->file;

			if (!hex || !*hex) {
				fprintf(stderr, "pm48: --special needs hex "
					"bytes\n");
				goto fail;
			}
			while (slen < sizeof(sdata) && hex[2 * slen]) {
				unsigned b;

				if (sscanf(hex + 2 * slen, "%2x", &b) != 1) {
					fprintf(stderr, "pm48: --special: "
						"bad hex\n");
					goto fail;
				}
				sdata[slen++] = b;
			}
			ret = pm48_special(p, sdata, slen);
			break;
		}
		case OPT_SPECIAL_FUNC: {
			char fname[32];
			uint8_t fdata[64];
			unsigned fdlen = 0;
			unsigned smode = o->special_mode;
			const char *eq = strchr(op->file, '=');

			if (!smode)
				smode = 1;
			if (eq) {
				size_t n = eq - op->file;

				if (n >= sizeof(fname))
					n = sizeof(fname) - 1;
				memcpy(fname, op->file, n);
				fname[n] = '\0';
				eq++;
				while (fdlen < sizeof(fdata) && eq[2 * fdlen]) {
					unsigned b;

					if (sscanf(eq + 2 * fdlen, "%2x",
						   &b) != 1) {
						fprintf(stderr, "pm48: "
							"--special-func: "
							"bad hex\n");
						goto fail;
					}
					fdata[fdlen++] = b;
				}
			} else {
				snprintf(fname, sizeof(fname), "%s",
					 op->file);
			}
			if (!strcmp(fname, "list")) {
				pm48_special_list();
				ret = 0;
				break;
			}
			ret = pm48_special_func(p, &dev, fname,
						smode, fdata, fdlen);
			break;
		}
		case OPT_PLAY_XSVF: {
			uint8_t *xbuf;
			size_t xlen;

			if (!op->file) {
				fprintf(stderr, "pm48: --play-xsvf needs a "
					"file name\n");
				goto fail;
			}
			xbuf = load_file(op->file, 0, 0, 1 << 24, &xlen);
			if (!xbuf)
				goto fail;
			printf("playing %s (%zu bytes) via JTAG...\n",
			       op->file, xlen);
			ret = pm48_play_xsvf(p, &dev, xbuf, xlen);
			free(xbuf);
			if (!ret)
				printf("XSVF completed\n");
			break;
		}
		default:
			goto fail;
		}
		if (ret)
			goto fail;
	}
	pm48_close(p);
	return 0;
fail:
	if (p->err[0])
		fprintf(stderr, "pm48: %s\n", pm48_err(p));
	pm48_close(p);
	return 1;
}

int main(int argc, char **argv)
{
	static const struct option longopts[] = {
		{"probe",       no_argument,            NULL, OPT_PROBE},
		{"list",        no_argument,            NULL, OPT_LIST},
		{"info",        no_argument,            NULL, OPT_INFO},
		{"identify",    no_argument,            NULL, OPT_IDENTIFY},
		{"blank",       no_argument,            NULL, OPT_BLANK},
		{"checksum",    no_argument,            NULL, OPT_CHECKSUM},
		{"erase",       no_argument,            NULL, OPT_ERASE},
		{"read",        optional_argument,      NULL, OPT_READ},
		{"write",       optional_argument,      NULL, OPT_WRITE},
		{"verify",      optional_argument,      NULL, OPT_VERIFY},
		{"special",     required_argument,      NULL, OPT_SPECIAL},
		{"special-func", required_argument,     NULL, OPT_SPECIAL_FUNC},
		{"special-mode", required_argument,     NULL, OPT_SPECIAL_MODE},
		{"play-xsvf",   required_argument,      NULL, OPT_PLAY_XSVF},
		{"device",      required_argument,      NULL, OPT_DEVICE},
		{"start",       required_argument,      NULL, OPT_START},
		{"size",                required_argument,      NULL, OPT_SIZE},
		{"bytes",               required_argument,      NULL, OPT_BYTES},
		{"db",          required_argument,      NULL, 'd'},
		{"output",      required_argument,      NULL, 'o'},
		{"input",       required_argument,      NULL, 'i'},
		{"format",      required_argument,      NULL, 'f'},
		{"verbose",     no_argument,            NULL, 'v'},
		{"help",                no_argument,            NULL, 'h'},
		{NULL, 0, NULL, 0}
	};
	struct opts o = { 0 };
	struct op_ent ops[MAX_OPS];
	const char *device = NULL;
	const char *outfile = NULL;
	const char *infile = NULL;
	char *positional = NULL;
	int nops = 0;
	int c, i;

	while ((c = getopt_long(argc, argv, "d:o:i:f:vh", longopts, NULL)) != -1) {
		switch (c) {
		case OPT_PROBE:
		case OPT_LIST:
		case OPT_INFO:
		case OPT_IDENTIFY:
		case OPT_BLANK:
		case OPT_CHECKSUM:
		case OPT_ERASE:
		case OPT_READ:
		case OPT_WRITE:
		case OPT_VERIFY:
		case OPT_SPECIAL:
		case OPT_SPECIAL_FUNC:
		case OPT_PLAY_XSVF:
			if (nops >= MAX_OPS) {
				fprintf(stderr, "pm48: too many operations\n");
				return 2;
			}
			/* collected in command-line order */
			ops[nops].kind = c;
			ops[nops].file = optarg;	/* --read=x, else NULL */
			nops++;
			break;
		case OPT_SPECIAL_MODE:
			o.special_mode = strtoul(optarg, NULL, 0);
			break;
		case OPT_DEVICE:
			device = optarg;
			break;
		case OPT_START:
			o.start = strtoul(optarg, NULL, 0);
			o.have_start = 1;
			break;
		case OPT_SIZE:
			o.size = strtoul(optarg, NULL, 0);
			o.have_size = 1;
			break;
		case OPT_BYTES:
			if (sscanf(optarg, "%u/%u", &o.byte_sel,
				   &o.byte_skip) != 2 ||
			    o.byte_sel > o.byte_skip) {
				fprintf(stderr, "pm48: --bytes expects X/Y "
					"(X = first byte, Y = bytes skipped, "
					"X <= Y)\n");
				return 2;
			}
			o.have_bytes = 1;
			break;
		case 'd':
			o.db = optarg;
			break;
		case 'o':
			outfile = optarg;
			break;
		case 'i':
			infile = optarg;
			break;
		case 'f':
			if (!strcmp(optarg, "ihex"))
				o.format_ihex = 1;
			else if (!strcmp(optarg, "jed"))
				o.format_jed = 1;
			else if (!strcmp(optarg, "raw"))
				o.format_raw = 1;
			else if (strcmp(optarg, "bin"))
				goto usage_err;
			break;
		case 'v':
			o.verbose++;
			break;
		case 'h':
			fputs(usage, stdout);
			return 0;
		default:
			goto usage_err;
		}
	}
	if (!nops)
		goto usage_err;
	if (argc - optind > 1)
		goto usage_err;
	if (optind < argc)
		positional = argv[optind];

	/* default database: $PM48_DB, else relative to this executable */
	if (!o.db) {
		static char path[1200];
		char self[1152];
		ssize_t n = readlink("/proc/self/exe", self, sizeof(self) - 1);
		char *slash;

		if (n > 0) {
			self[n] = '\0';
			slash = strrchr(self, '/');
			if (slash)
				*slash = '\0';
			snprintf(path, sizeof(path), "%s/pdd", self);
			o.db = path;
		} else {
			o.db = ".";
		}
	}

	/* --probe/--list/--info are standalone */
	if (nops > 1)
		for (i = 0; i < nops; i++)
			if (ops[i].kind == OPT_PROBE || ops[i].kind == OPT_LIST ||
			    ops[i].kind == OPT_INFO) {
				fprintf(stderr, "pm48: --probe/--list/--info "
					"cannot be combined with other "
					"operations\n");
				return 2;
			}
	if (ops[0].kind == OPT_PROBE)
		return cmd_probe(&o);
	if (ops[0].kind == OPT_LIST) {
		pd_ctx *db = pd_open(o.db);

		if (!db) {
			fprintf(stderr, "pm48: database: %s\n", pd_error(NULL));
			return 1;
		}
		return cmd_list(db, positional, o.verbose);
	}
	if (ops[0].kind == OPT_INFO) {
		pd_ctx *db = pd_open(o.db);

		if (!db) {
			fprintf(stderr, "pm48: database: %s\n", pd_error(NULL));
			return 1;
		}
		if (!device)
			goto usage_err;
		return cmd_info(db, device);
	}
	if (ops[0].kind == OPT_SPECIAL_FUNC &&
	    ops[0].file && !strncmp(ops[0].file, "list", 4) &&
	    (ops[0].file[4] == '\0' || ops[0].file[4] == '=')) {
		pm48_special_list();
		return 0;
	}

	/* device operations: need a device type (unless --identify comes
	 * first and determines it), and a file where given as a positional
	 * argument feeds --write/--verify or --read */
	{
		int has_identify = ops[0].kind == OPT_IDENTIFY;

		for (i = 1; i < nops; i++)
			if (ops[i].kind == OPT_IDENTIFY) {
				fprintf(stderr, "pm48: --identify must be "
					"the first operation\n");
				return 2;
			}
		if (has_identify && device) {
			fprintf(stderr, "pm48: --identify and --device are "
				"mutually exclusive\n");
			return 2;
		}
		if (!device && !has_identify)
			goto usage_err;
	}
	if (positional) {
		int has_in = 0, has_out = 0;

		for (i = 0; i < nops; i++) {
			if (ops[i].kind == OPT_WRITE || ops[i].kind == OPT_VERIFY)
				has_in = 1;
			if (ops[i].kind == OPT_READ)
				has_out = 1;
		}
		if (!infile && has_in)
			infile = positional;
		else if (!outfile && has_out)
			outfile = positional;
		else
			goto usage_err;
	}

	/* every --read needs somewhere to write, and every --write/--verify
	 * needs a source file (directly, via -i, or inherited from a
	 * preceding --write=FILE) - check before touching the hardware */
	{
		const char *cur = infile;

		for (i = 0; i < nops; i++) {
			switch (ops[i].kind) {
			case OPT_READ:
				if (!outfile && !ops[i].file)
					goto usage_err;
				break;
			case OPT_WRITE:
				if (!ops[i].file && !cur)
					goto usage_err;
				if (ops[i].file)
					cur = ops[i].file;
				break;
			case OPT_VERIFY:
				if (!ops[i].file && !cur)
					goto usage_err;
				break;
			}
		}
	}
	return run_chain(&o, device, ops, nops, infile, outfile);

usage_err:
	fputs(usage, stderr);
	return 2;
}
