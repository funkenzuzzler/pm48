// SPDX-License-Identifier: GPL-2.0-only
/*
 * pm48 protocol layer, see proto.h.
 *
 */
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "link.h"
#include "proto.h"
#include "xsvf.h"

/* reply line size: plug-in replies are short ASCII lines */
#define REPLY_MAX	256

static void set_err(struct pm48 *p, const char *fmt, ...)
{
	va_list ap;

	va_start(ap, fmt);
	vsnprintf(p->err, sizeof(p->err), fmt, ap);
	va_end(ap);
}

static char open_err[256];

void pm48_set_err(struct pm48 *p, const char *fmt, ...)
{
	va_list ap;

	if (!p)
		return;
	va_start(ap, fmt);
	vsnprintf(p->err, sizeof(p->err), fmt, ap);
	va_end(ap);
}

static int hl_query(struct pm48 *p, const char *cmd, unsigned *status,
		    uint32_t *result, unsigned *handle, unsigned *opcode);
static int op_precheck(struct pm48 *p);

const char *pm48_err(struct pm48 *p)
{
	return p ? p->err : open_err;
}

/*
 * Send an ASCII command (terminated by control 0x01, which the device
 * reads as CR) and read the '\n'-terminated reply.
 */
static int do_cmd(struct pm48 *p, const char *cmd, char *reply, size_t replysz)
{
	const char *c;

	for (c = cmd; *c; c++)
		if (pm48_putc(p->link, (uint8_t)*c))
			return -1;
	if (pm48_put_control(p->link, 0x01))
		return -1;
	if (!reply)
		return 0;
	if (pm48_gets(p->link, reply, replysz) < 0) {
		set_err(p, "no reply to '%s'", cmd);
		return -1;
	}
	return 0;
}

/* like cmd(), but the reply must start with 'Y' */
static int cmd_ok(struct pm48 *p, const char *cmd, char *reply, size_t replysz)
{
	char buf[REPLY_MAX];

	if (!reply) {
		reply = buf;
		replysz = sizeof(buf);
	}
	if (do_cmd(p, cmd, reply, replysz))
		return -1;
	if (reply[0] != 'Y') {
		set_err(p, "command '%s' failed: %s", cmd, reply);
		return -1;
	}
	return 0;
}

/*
 * 8-bit checksum coverage of an FXP transfer: the header field values
 * (00, 04, count, address) and the data bytes.
 * REF: algo_analysis "Download protocol" ("header dwords + 4, plus data
 * bytes"), to be confirmed against the ROM handler.
 */
static unsigned fxp_sum(size_t len, uint32_t addr, const uint8_t *data)
{
	unsigned sum = 0;
	size_t i;

	sum += 0 + 4;
	sum += (len >> 24) & 0xff;
	sum += (len >> 16) & 0xff;
	sum += (len >> 8) & 0xff;
	sum += len & 0xff;
	sum += (addr >> 24) & 0xff;
	sum += (addr >> 16) & 0xff;
	sum += (addr >> 8) & 0xff;
	sum += addr & 0xff;
	for (i = 0; i < len; i++)
		sum += data[i];
	return sum;
}

/*
 * FXP download: "FXP" + <00> + <04> + <count:08X> + <addr:08X> as ASCII,
 * then the raw bytes (0x9B-escaped by the link layer), then the 8-bit
 * checksum as two ASCII hex digits, then CR (control 0x01).  The device
 * replies "Y..." on success.
 *
 * REF: PM48_ANALYSIS §8 (ROM FXP handler), Pdw 0x41E5DE format string
 * per algo_analysis "Download protocol".  Plug-in side header parse:
 * r27c.asm sub_3419 (byte 0, byte 4, four big-endian hex words).
 */
static int fxp_download(struct pm48 *p, uint32_t addr,
			const uint8_t *data, size_t len)
{
	char head[32];
	char reply[REPLY_MAX];
	unsigned sum = fxp_sum(len, addr, data);
	size_t i;

	snprintf(head, sizeof(head), "FXP%02X%02X%08X%08X",
		 0, 4, (unsigned)len, addr);
	for (i = 0; head[i]; i++)
		if (pm48_putc(p->link, (uint8_t)head[i]))
			return -1;
	for (i = 0; i < len; i++)
		if (pm48_putc(p->link, data[i]))
			return -1;
	if (pm48_putc(p->link, (uint8_t)"0123456789ABCDEF"[(sum >> 4) & 0xf]) ||
	    pm48_putc(p->link, (uint8_t)"0123456789ABCDEF"[sum & 0xf]))
		return -1;
	if (pm48_put_control(p->link, 0x01))
		return -1;
	if (pm48_gets(p->link, reply, sizeof(reply)) < 0) {
		set_err(p, "FXP: no reply");
		return -1;
	}
	if (reply[0] != 'Y') {
		set_err(p, "FXP failed: %s", reply);
		return -1;
	}
	return 0;
}

struct pm48 *pm48_open(int verbose, const char **banner)
{
	struct pm48 *p = calloc(1, sizeof(*p));
	char reply[REPLY_MAX];

	if (!p)
		return NULL;
	p->link = pm48_link_open(verbose, banner);
	if (!p->link) {
		snprintf(open_err, sizeof(open_err), "%s", pm48_link_err());
		free(p);
		return NULL;
	}
	/* identify: V -> "Y0105", D -> "YPM48" */
	if (cmd_ok(p, "V", reply, sizeof(reply))) {
		snprintf(open_err, sizeof(open_err), "%.200s", p->err);
		goto err;
	}
	snprintf(p->version, sizeof(p->version), "%.15s", reply + 1);
	if (cmd_ok(p, "D", reply, sizeof(reply))) {
		snprintf(open_err, sizeof(open_err), "%.200s", p->err);
		goto err;
	}
	if (strcmp(reply, "YPM48")) {
		snprintf(open_err, sizeof(open_err), "not a PM48: %.200s", reply);
		goto err;
	}
	return p;
err:
	pm48_link_close(p->link);
	free(p);
	return NULL;
}

void pm48_close(struct pm48 *p)
{
	if (!p)
		return;
	/*
	 * Session teardown: HXR 0001 00 (plug-in remove hook) for EVERY
	 * device, then close the USB link.  REF: the PromWare USB traces
	 * and the decompiled Pdw/usb.dll - PromWare never reboots the
	 * box at session end (USB close with no reset command; its next
	 * session's device select does the HXR 0001 00 instead).
	 *
	 * The remove hook is what actually matters: it powers down the
	 * socket (the HK socket check leaves VCC applied), stops the
	 * algorithm timer and zeroes the plug-in area - and it leaves
	 * the box QUIET in the ROM command loop.
	 *
	 * The old memory-device close (HXR FFFF 00, full firmware
	 * restart) was the one thing PromWare never does that pushes
	 * data at an unattended host: the reboot banner (71 bytes)
	 * floods the FX2 bridge buffer while the USB link is already
	 * closing, and the parked box was the prime suspect for the
	 * "no banner after link reset" hang on the next open.  With no
	 * reboot there is no unattended banner at all - the next
	 * session's link reset prints it while a host is reading.
	 *
	 * Hardware note (round 5, Dec 2026): close=remove verified
	 * working repeatedly for 28F020 reads; erase-then-close with
	 * remove is the one untested combination (the earlier
	 * "insufficient after erase" observation came from a test that
	 * still sent HU).  If erase leaves the box in a bad state, the
	 * revert is to send "HXRFFFF00" here for memory devices again.
	 *
	 * The reply ("Y00") doubles as a liveness check.  The command
	 * is sent even when this session loaded no plug-in: the ROM's
	 * default remove hook just zeroes the plug-in RAM area, which
	 * also cleans up anything a previous crashed session left.
	 */
	{
		char reply[REPLY_MAX];
		const char *cmd = "HXR000100";
		const char *c;

		for (c = cmd; *c; c++)
			pm48_putc(p->link, (uint8_t)*c);
		if (!pm48_put_control(p->link, 0x01) &&
		    pm48_gets(p->link, reply, sizeof(reply)) < 0)
			fprintf(stderr, "pm48: warning: no reply to the "
				"close command - the programmer may be "
				"wedged\n");
	}
	pm48_link_close(p->link);
	if (p->db)
		pd_close(p->db);
	free(p);
}

/*
 * Download a PD4R plug-in (loaded at 0x1000) and its PD4X FPGA image.
 * REF: algo_analysis "Download protocol for PD4R / PD4X" (Pdw 0x46E4BC)
 */
static int load_plugin(struct pm48 *p, unsigned pd4r_id, unsigned pd4x_id,
		       int is_pld)
{
	char reply[REPLY_MAX];
	pd_blob_t blob;

	/* plug-in code, loaded at 0x1000 */
	blob = pd_get_plugin(p->db, pd4r_id);
	if (!blob.len) {
		set_err(p, "no PD4R plug-in %u in the database", pd4r_id);
		return -1;
	}
	if (cmd_ok(p, "HD80", reply, sizeof(reply)))
		return -1;
	/* remove any resident plug-in first (Pdw sends HXR 0001 00) */
	if (cmd_ok(p, "HXR000100", reply, sizeof(reply)))
		return -1;
	if (fxp_download(p, 0x1000, blob.data, blob.len))
		return -1;
	if (cmd_ok(p, "HXR000000", reply, sizeof(reply)))
		return -1;
	p->plugin_loaded = 1;
	p->is_pld = is_pld;

	/* FPGA image, streamed by the plug-in's own loader */
	if (pd4x_id) {
		blob = pd_get_fpga(p->db, pd4x_id);
		if (!blob.len) {
			set_err(p, "no PD4X image %u in the database",
				pd4x_id);
			return -1;
		}
		if (cmd_ok(p, "HDA0", reply, sizeof(reply)))
			return -1;
		if (fxp_download(p, 0, blob.data, blob.len))
			return -1;
	}
	return 0;
}

/*
 * The plug-in rejects an HT key it does not know with NT - common for
 * old registration-level records whose key predates the plug-in (the
 * plain "GAL22V10" record is one).  Suggest sibling records (same
 * algorithm, same plug-in, different key) that may be accepted.
 */
static void suggest_siblings(struct pm48 *p, const pd_device_t *dev)
{
	char names[256] = "";
	int i, n = 0, cnt = pd_device_count(p->db);

	for (i = 1; i <= cnt && n < 3; i++) {
		pd_device_t d;

		if (pd_device_at(p->db, i, &d))
			continue;
		if (d.algo != dev->algo || d.ht_key == dev->ht_key ||
		    d.pd4r_id != dev->pd4r_id)
			continue;
		if (!strstr(names, d.name)) {
			snprintf(names + strlen(names),
				 sizeof(names) - strlen(names), "%s%s",
				 n ? ", " : "", d.name);
			n++;
		}
	}
	if (n)
		set_err(p, "programmer does not accept this device type "
			"(unknown HT key %04X) - try %s", dev->ht_key, names);
	else
		set_err(p, "programmer does not accept this device type "
			"(unknown HT key %04X)", dev->ht_key);
}

int pm48_select_device(struct pm48 *p, const pd_device_t *dev)
{
	char cmdbuf[64];
	char reply[REPLY_MAX];

	if (load_plugin(p, dev->pd4r_id, dev->pd4x_id, !!dev->pd4t_id))
		return -1;

	/* device type: HT key + adapter number */
	snprintf(cmdbuf, sizeof(cmdbuf), "HT%04X", dev->ht_key);
	if (cmd_ok(p, cmdbuf, reply, sizeof(reply))) {
		suggest_siblings(p, dev);
		return -1;
	}
	snprintf(cmdbuf, sizeof(cmdbuf), "HMK%04X", dev->adapter);
	if (cmd_ok(p, cmdbuf, reply, sizeof(reply)))
		return -1;

	/*
	 * Five HML parameters for EVERY device (REF: Pdw 0x46B8DE ->
	 * 0x4F68C4, which pushes five words through the HML sender
	 * 0x41AD7C right after HMK).  The words come from the pdd
	 * family/variant bytes 4/5; for families 0 (EPROM/flash) and
	 * 1 (PLD/GAL) they are all zero - the values below.  (Pdw sets
	 * non-zero words for the PIC-style families 8/9/10 and a few
	 * others; not relevant to the device classes pm48 supports.)
	 */
	{
		static const char *const hml[] = {
			"HML00000000", "HML00010000", "HML00020000",
			"HML00030000", "HML00040000",
		};
		int i;

		for (i = 0; i < 5; i++)
			if (cmd_ok(p, hml[i], reply, sizeof(reply)))
				return -1;
	}

	/*
	 * Session option bits.  REF: Pdw's settings pusher sends these
	 * for every device; the Am27C040 session in the PromWare USB
	 * trace showed HMB/HMI/HMM/HMR = 00 for memory devices (01 for
	 * PLDs).  Sent here for non-PLD devices (the PLD block below
	 * includes them with 01).
	 */
	if (!dev->pd4t_id) {
		static const char *const hm0[] = {
			"HMB00", "HMI00", "HMM00", "HMR00",
			NULL,
		};
		int i;

		for (i = 0; hm0[i]; i++)
			if (cmd_ok(p, hm0[i], reply, sizeof(reply)))
				return -1;
	}

	/*
	 * PLD session setup (REF: PromWare USB trace of a GAL20V8B
	 * read, 2026-12): without these the plug-in returns the fuse
	 * data in a different raw format.  Values exactly as PromWare
	 * sends them for family-1 (PLD) devices: the HMB/HMI/HMM/HMR
	 * option bits (01 for PLDs, 00 for memory devices), the
	 * HMA/HMP/HMH/HMN parameters and the HMW word size.
	 */
	if (dev->pd4t_id) {
		static const char *const hm[] = {
			"HMB01", "HMI01", "HMM01", "HMR01",
			"HMA0000", "HMP0000", "HMH00000000",
			"HMV0001D60208", "HMU01F4",
			"HMN0000000000", "HMW0008",
			NULL,
		};
		int i;
		const char *env = getenv("PM48_PLD_SETUP");

		/* debug: PM48_PLD_SETUP=skip omits the HM block;
		 * PM48_PLD_SETUP=N sends only the first N HM commands */
		if (!env || strcmp(env, "skip")) {
			for (i = 0; hm[i]; i++) {
				if (env && i >= atoi(env))
					break;
				if (cmd_ok(p, hm[i], reply, sizeof(reply)))
					return -1;
			}
		}
	}

	/* QHMV - PromWare sends this query before HMW (harmless readback) */
	if (dev->pd4t_id && !(getenv("PM48_PLD_SETUP") &&
			     !strcmp(getenv("PM48_PLD_SETUP"), "skip"))) {
		char tmp[REPLY_MAX];

		cmd_ok(p, "QHMV", tmp, sizeof(tmp));	/* best effort */
	}

	/*
	 * No socket check / HW / HG here: Pdw runs those before every
	 * OPERATION (0x46B68A), not at device selection - op_precheck()
	 * does it at the start of each pm48 operation.
	 */
	return 0;
}

/* ------------------------------------------------------------------ */
/*
 * Operations (plug-in command set).
 *
 * Wire formats (REF: extraction of r27c.asm / pm48.asm, cross-checked
 * against algo_analysis README):
 *
 *   - every ASCII reply line ends with CRLF; success lines start with 'Y',
 *     error lines are NS (generic), NT (no/bad HT key), ND (mode/status
 *     unsupported), NX (status 0x96/0x8D) or NP + 8 hex (program/verify
 *     failure address).
 *   - HXB/HXA/HXE reply "Y" + a status line like "BB05000010" + progress
 *     stars, CRLF.  The RESULT is not in the reply; poll it with the HU
 *     query "HU0001" + C(00) + B(00) + word + word, whose reply is
 *     Y + 00 00 + status(2 hex) + word(0x7902) + word(0x7900).
 *   - FXR read (mode 0): header "FXR0004<count><addr>" + CR (the CR is
 *     part of the header), then '=' + N raw bytes + 2 ASCII hex chars
 *     (8-bit sum of the DATA ONLY) + CRLF.  No 'Y' prefix.
 *   - FXP program (mode 0): "FXP0004<count><addr>" + N raw bytes +
 *     2 ASCII hex checksum chars + CR, NO CR after the header.  The
 *     checksum covers 00 + 04 + the 8 header bytes + the data.  Reply
 *     "Y" or "YA" on success.
 *   - HD<hh> sets the mode byte (0x80 = plug-in download, 0xA0 = FPGA
 *     image, 0x00 = device data); it defaults to 0x80 after boot.
 */

static const char *explain_n(const char *reply)
{
	switch (reply[1]) {
	case 'S': return "rejected";
	case 'T': return "no device type selected (bad HT key?)";
	case 'D': return "operation not supported for this device";
	case 'X': return "device operation failed";
	case 'P': return "program/verify failure";
	default:  return "error";
	}
}

/* the mode byte selects the device-data path of FXP/FXR */
static int set_mode00(struct pm48 *p)
{
	char reply[REPLY_MAX];

	return cmd_ok(p, "HD00", reply, sizeof(reply));
}

/*
 * Operation precondition - REF: Pdw 0x46B68A, run before EVERY PM48
 * operation (read, program, verify, blank, checksum, erase):
 *
 *   1. "HK" socket check (r09 handler 0x16B9): insertion/continuity/
 *      ID test that also CLEARS the result code (0x78FF/0x7900, via
 *      0x3C43 -> 0x2AFC).  The reply is the same long status dump as
 *      HL's; Pdw parses it directly (0x41BF00 -> 0x41C097), no extra
 *      poll follows.  The clear matters because the status variable
 *      lives above the downloaded plug-in image (not reset by
 *      download/init/HT) and the flash erase routines refuse to run
 *      with a non-zero status (r09 0x45D2 -> 0x8D "erase verify
 *      failed" without erasing).
 *   2. "HW0000" - returns the plug-in's per-device capability word
 *      (0x7904); Pdw stores it and its bit 0 selects the FXP program
 *      path (modes 10/11/13) vs the FXR host-compare verify path.
 *      r27 gates those modes on exactly this bit (loc_358B).
 *   3. "HG" - one-byte query, reply "Y%2x".
 *
 * (Pdw then runs the PD4T transform script - host-side, not needed
 * here since pm48 does its own PLD translation.)
 *
 * NOTE: the "HU" set-command could also clear the status, but every
 * pm48 session that sent HU wedged the box at the next link reset
 * (mechanism unknown; Pdw sends HU but never reboots the box).  HK is
 * used instead - which is exactly what Pdw does here.
 */
static int op_precheck(struct pm48 *p)
{
	unsigned status;
	uint32_t result;

	if (hl_query(p, "HK", &status, &result, NULL, NULL))
		return -1;
	if (status == 2)
		fprintf(stderr, "pm48: warning: socket is empty\n");
	else if (status == 0x84 || status == 0x85 || status == 0x93)
		fprintf(stderr, "pm48: warning: insertion/ID check failed "
			"(status 0x%02x, pin %lu)\n", status,
			(unsigned long)result);
	if (cmd_ok(p, "HW0000", NULL, 0))
		return -1;
	if (cmd_ok(p, "HG", NULL, 0))
		return -1;
	return 0;
}

/*
 * Parse exactly n hex digits.  The HL reply fields are fixed-width but
 * followed directly by more hex digits (the "02" run, the result, the
 * zero padding), so an unbounded strtoul() swallows the whole reply,
 * overflows and saturates at ULONG_MAX (seen as status 0xffffffff).
 */
static unsigned hexn(const char *s, int n)
{
	unsigned v = 0;

	while (n--) {
		int c = *s++;

		if (c >= '0' && c <= '9')
			c -= '0';
		else if (c >= 'A' && c <= 'F')
			c -= 'A' - 10;
		else if (c >= 'a' && c <= 'f')
			c -= 'a' - 10;
		else
			return 0;
		v = (v << 4) | (unsigned)c;
	}
	return v;
}

/*
 * Result query: "HL" triggers the long status dump (r27c.asm loc_171F ->
 * loc_173B).  Reply layout, all put-byte/put-word hex fields:
 *
 *   'Y' "00" "00" "01" <handle:4> "00" "00" <op:2> <status:2>
 *   "02" x 15 <result b3 b2 b1 b0:8> "00" x 60 "00" x 32 CRLF
 *
 * (0x78FF) is the operation status (0 = OK, 0x86 = not blank, 0x87 =
 * program verify failure, 0x8D = erase verify failure, 0x96 = timeout);
 * (0x7900..0x7903) hold the 32-bit result, printed big-endian: the
 * checksum sum for HXA, or the failing 24-bit address (low byte stored
 * pre-decremented) for HXB/programming.
 *
 * The HU command is NOT a query: loc_1818 of its handler shows that
 * B=0 (or a status of 0/3) makes it overwrite (0x78FF)/(0x7900)/(0x7902)
 * instead of reading them.
 */
/*
 * Long status dump query.  "HL" also turns the active LED off (its
 * handler does sub_1097(0) + the blink pattern setup - that is the
 * "operation finished" action); "HN" prints the same dump WITHOUT
 * touching the LED, so it is the one to use while an operation is
 * still going to run (Pdw polls with HN too).
 */
static int hl_query(struct pm48 *p, const char *cmd, unsigned *status,
		    uint32_t *result, unsigned *handle, unsigned *opcode)
{
	char reply[REPLY_MAX];

	if (do_cmd(p, cmd, reply, sizeof(reply)))
		return -1;
	if (reply[0] != 'Y' || strlen(reply) < 57 ||
	    strstr(reply, "0202") != reply + 19) {
		 set_err(p, "HL: bad reply '%.40s'", reply);
		 return -1;
	}
	*status = hexn(reply + 17, 2);
	*result = hexn(reply + 49, 8);
	if (handle)
		*handle = hexn(reply + 7, 4);	/* (0x7837) */
	if (opcode)
		*opcode = hexn(reply + 15, 2);	/* (0x78FE) */
	return 0;
}

static void op_led_off(struct pm48 *p)
{
	char reply[REPLY_MAX];

	do_cmd(p, "HL", reply, sizeof(reply));
}

static void op_abort_read(struct pm48 *p)
{
	char reply[REPLY_MAX];

	pm48_putc(p->link, 'X');
	pm48_put_control(p->link, 0x01);
	pm48_gets(p->link, reply, sizeof(reply));       /* eat the abort CRLF */
}

static int cmd_op(struct pm48 *p, const char *op)
{
	char reply[REPLY_MAX];

	if (set_mode00(p))
		return -1;
	if (do_cmd(p, op, reply, sizeof(reply)))
		return -1;
	if (reply[0] != 'Y') {
		set_err(p, "%s: %s (%s)", op, explain_n(reply), reply);
		return -1;
	}
	return 0;
}

/*
 * Identify the part in the socket (Pdw's "Auto Type Select").
 *
 * Uses the dedicated identify firmware - PD4R id 2 + PD4X id 9 (fixed
 * ids, not from a device record).  "HF <word> <word>" runs the whole
 * identify synchronously (insertion test for the package size, then
 * the signature-read routines of that size: high voltage on the ID
 * pin, read the manufacturer code, then the device code with address
 * bit 0 set - and a table lookup of the 4 signature bytes); the words
 * are parsed and ignored, so zeros are sent.  The result is polled
 * with HL: the HT key ("MQP code") of the found chip sits in the
 * handle field (0x7837) and the four signature bytes in the result
 * field, LSB first: (0x7900) = manufacturer, (0x7901) = device code
 * (read with address bit 0 set), (0x7902)/(0x7903) = extension bytes.
 * No HT/HMK setup - the routine is self-contained.
 *
 * REF: algo_analysis README "Auto type select (PD4R id 2 + PD4X id 9)",
 * r01.asm loc_12C2 (HF), sub_1E3B (identify), loc_1237 (HL dump).
 */
int pm48_identify(struct pm48 *p, unsigned *ht_key, uint32_t *sig)
{
	unsigned status, opcode, handle;
	uint32_t result;

	if (load_plugin(p, 2, 9, 0))
		return -1;
	if (cmd_op(p, "HF00000000"))
		return -1;
	if (hl_query(p, "HL", &status, &result, &handle, &opcode))
		return -1;
	if ((status == 0 || status == 3) && handle) {
		*ht_key = handle;
		*sig = result;
		return 0;
	}
	if (opcode == 0x91) {
		set_err(p, "no device to identify");
	} else if (status == 0x84 && opcode == 0x92) {
		set_err(p, "type not recognised (signature %02X %02X)",
			result & 0xff, (result >> 8) & 0xff);
	} else if (status == 0x85 || opcode == 0x8f) {
		set_err(p, "socket contact error");
	} else if (opcode == 0x93) {
		set_err(p, "mixture of types to identify");
	} else {
		set_err(p, "identify failed, status 0x%02x code 0x%02x",
			status, opcode);
	}
	return -1;
}

/* PromWare's post-operation cleanup for PLDs (from the USB trace):
 * HU0001 00 03 00000000 (set status OK), HL (poll), HI (LED off) */
int pm48__pld_post_op(struct pm48 *p, const pd_device_t *dev);
static int pld_post_op(struct pm48 *p, const pd_device_t *dev)
{
	char reply[REPLY_MAX];

	if (!dev->pd4t_id)
		return 0;			/* memory device: no extra */
	if (cmd_ok(p, "HU0001000300000000", reply, sizeof(reply)))
		return -1;
	if (cmd_ok(p, "HL", reply, sizeof(reply)))
		return -1;
	if (cmd_ok(p, "HI", reply, sizeof(reply)))
		return -1;
	return 0;
}

int pm48_blank(struct pm48 *p, const pd_device_t *dev)
{
	unsigned status;
	uint32_t result;

	if (op_precheck(p))
		return -1;
	if (cmd_op(p, "HXB"))
		return -1;
	if (hl_query(p, "HL", &status, &result, NULL, NULL))
		return -1;
	switch (status) {
	case 0:
	case 3:
		printf("%s: blank\n", dev->name);
		return 0;
	case 0x86:
		printf("%s: NOT blank (first difference near 0x%06x)\n",
		       dev->name, (unsigned)((result + 1) & 0xffffff));
		return 1;
	default:
		set_err(p, "blank check failed, status 0x%02x", status);
		return -1;
	}
}

int pm48_checksum(struct pm48 *p, const pd_device_t *dev)
{
	unsigned status;
	uint32_t result;

	if (op_precheck(p))
		return -1;
	if (cmd_op(p, "HXA"))
		return -1;
	if (hl_query(p, "HL", &status, &result, NULL, NULL))
		return -1;
	if (status && status != 3) {
		set_err(p, "checksum failed, status 0x%02x", status);
		return -1;
	}
	printf("%s: checksum %08X\n", dev->name, (unsigned)result);
	return 0;
}

int pm48_erase(struct pm48 *p, const pd_device_t *dev)
{
	unsigned status;
	uint32_t result;

	/* PLDs: erase is not supported (PromWare greys out the button) */
	if (dev->pd4t_id) {
		set_err(p, "erase is not supported for PLD devices");
		return -1;
	}
	/*
	 * REF: Pdw erase op 0x46D9C1 - precondition (HK/HW0000/HG),
	 * HD00 + HXE, then an HN poll BEFORE the final HL.  The
	 * precondition's HK also clears the result code the flash
	 * erase routines check on entry (r09 0x45D2 -> 0x8D without
	 * erasing).
	 */
	if (op_precheck(p))
		return -1;
	if (cmd_op(p, "HXE"))
		return -1;
	/* HN poll (LED stays on; HL below turns it off) */
	if (hl_query(p, "HN", &status, &result, NULL, NULL))
		return -1;
	if (hl_query(p, "HL", &status, &result, NULL, NULL))
		return -1;
	switch (status) {
	case 0:
	case 3:
		printf("%s: erased\n", dev->name);
		return 0;
	case 0x8d:
		set_err(p, "erase verify failed");
		break;
	default:
		set_err(p, "erase failed, status 0x%02x", status);
	}
	return -1;
}

static int get_hex2(struct pm48 *p)
{
	int hi = pm48_getc(p->link);
	int lo = pm48_getc(p->link);
	int v;

	if (hi < 0 || lo < 0)
		return -1;
	hi = hi <= '9' ? hi - '0' : (hi & ~0x20) - 'A' + 10;
	lo = lo <= '9' ? lo - '0' : (lo & ~0x20) - 'A' + 10;
	v = (hi << 4) | lo;
	return (hi < 0 || hi > 15 || lo < 0 || lo > 15) ? -1 : (v & 0xff);
}

int pm48_read(struct pm48 *p, const pd_device_t *dev,
	      uint8_t *buf, size_t len, uint32_t start)
{
	char cmdbuf[64];
	char reply[REPLY_MAX];
	unsigned sum = 0;
	size_t i;
	int c;

	if (dev->size && len > dev->size) {
		set_err(p, "read of %zu bytes exceeds device size %u",
			len, dev->size);
		return -1;
	}
	/* REF: Pdw read op 0x46FE71 - precondition, then HD00 + FXR */
	if (op_precheck(p))
		return -1;
	if (set_mode00(p))
		return -1;
	/* FXR header, terminated by CR (part of the header) */
	snprintf(cmdbuf, sizeof(cmdbuf), "FXR%02X%02X%08X%08X",
		 0, 4, (unsigned)len, start);
	for (i = 0; cmdbuf[i]; i++)
		if (pm48_putc(p->link, (uint8_t)cmdbuf[i]))
			return -1;
	if (pm48_put_control(p->link, 0x01))
		return -1;

	/* '=' introduces the data stream; anything else is an error line */
	c = pm48_getc(p->link);
	if (c != '=') {
		size_t n = 0;

		while (c >= 0 && c != '\n' && n + 1 < sizeof(reply)) {
			reply[n++] = (char)c;
			c = pm48_getc(p->link);
		}
		reply[n] = '\0';
		set_err(p, "FXR: %s (%s)", explain_n(reply), reply);
		return -1;
	}
	for (i = 0; i < len; i++) {
		c = pm48_getc(p->link);
		if (c < 0) {
			set_err(p, "FXR: short read at %zu", i);
			op_abort_read(p);
			op_led_off(p);
			return -1;
		}
		buf[i] = (uint8_t)c;
		sum += (unsigned)c;
	}
	/* 2 ASCII hex chars: 8-bit sum of the data only, then CRLF */
	c = get_hex2(p);
	if (c < 0 || (unsigned)c != (sum & 0xff)) {
		set_err(p, "FXR: checksum mismatch (got %02x want %02x)",
			c < 0 ? 0 : c, sum & 0xff);
		return -1;
	}
	if (pm48_gets(p->link, reply, sizeof(reply)) < 0)
		set_err(p, "FXR: no trailing CRLF (ignored)");
	if (pld_post_op(p, dev))
		return -1;
	op_led_off(p);
	return 0;
}

int pm48_program(struct pm48 *p, const pd_device_t *dev,
		 const uint8_t *buf, size_t len, uint32_t start)
{
	char cmdbuf[64];
	char reply[REPLY_MAX];
	unsigned sum;
	size_t i;

	if (dev->size && len > dev->size) {
		set_err(p, "write of %zu bytes exceeds device size %u",
			len, dev->size);
		return -1;
	}
	/*
	 * REF: Pdw program op (0x46F566 FXP path / 0x4712E4): the
	 * precondition runs first, then HD00 + FXP.  Pdw uses mode
	 * 13 (or 10/11 for two byte-lane passes) for devices whose
	 * capability word (0x7904, from HW0000) has bit 0 set - r27
	 * accepts those modes only then (loc_358B) but always accepts
	 * mode 00 (loc_3586), so HD00 is the universal choice.
	 */
	if (op_precheck(p))
		return -1;
	if (set_mode00(p))
		return -1;
	/* header WITHOUT a trailing CR - the raw data follows immediately */
	snprintf(cmdbuf, sizeof(cmdbuf), "FXP%02X%02X%08X%08X",
		 0, 4, (unsigned)len, start);
	for (i = 0; cmdbuf[i]; i++)
		if (pm48_putc(p->link, (uint8_t)cmdbuf[i]))
			return -1;
	for (i = 0; i < len; i++)
		if (pm48_putc(p->link, buf[i]))
			return -1;
	sum = fxp_sum(len, start, buf);
	if (pm48_putc(p->link, (uint8_t)"0123456789ABCDEF"[(sum >> 4) & 0xf]) ||
	    pm48_putc(p->link, (uint8_t)"0123456789ABCDEF"[sum & 0xf]))
		return -1;
	if (pm48_put_control(p->link, 0x01))
		return -1;

	if (pm48_gets(p->link, reply, sizeof(reply)) < 0) {
		set_err(p, "FXP: no completion reply");
		pm48_put_control(p->link, 0x01);
		return -1;
	}
	if (reply[0] == 'Y') {			/* "Y" or "YA" */
		/*
		 * REF: Pdw polls HN once after every program pass
		 * (0x46F566: FXP finish -> HN -> teardown) before the
		 * final HL.  HN failure is fatal there; here it just
		 * reports, the data has already been accepted.
		 */
		unsigned status;
		uint32_t result;

		if (hl_query(p, "HN", &status, &result, NULL, NULL)) {
			fprintf(stderr, "pm48: warning: no HN status "
				"after write\n");
			return 0;
		}
		op_led_off(p);
		return 0;
	}
	if (reply[0] == 'N' && reply[1] == 'P') {
		unsigned w2, w1, b0, b1;

		sscanf(reply + 2, "%2x%2x%2x%2x", &b1, &w2, &b0, &w1);
		/* NP + [hi][00][lo][mid]: the failing 24-bit address */
		set_err(p, "program/verify failed at ~0x%02x%02x%02x",
			b1, w2, b0);
		return -1;
	}
	set_err(p, "FXP: %s (%s)", explain_n(reply), reply);
	op_led_off(p);
	return -1;
}

/* wrappers for pld.c (static in this file) */
int pm48__cmd_ok(struct pm48 *p, const char *cmd, char *reply, size_t sz)
{
	return cmd_ok(p, cmd, reply, sz);
}

int pm48__pld_post_op(struct pm48 *p, const pd_device_t *dev)
{
	return pld_post_op(p, dev);
}

/* ------------------------------------------------------------------ */
/* Programmer information (REF: Pdw connect 0x46AD52 + wrappers) */

/* "OH" -> "Y%4x": hardware release */
static int query_oh(struct pm48 *p, unsigned *val)
{
	char reply[REPLY_MAX];
	unsigned v = 0;
	int i;

	if (cmd_ok(p, "OH", reply, sizeof(reply)))
		return -1;
	for (i = 1; reply[i] && i < 6; i++) {
		int c = reply[i];

		if (c >= '0' && c <= '9')
			v = (v << 4) | (c - '0');
		else if (c >= 'A' && c <= 'F')
			v = (v << 4) | (c - 'A' + 10);
		else
			break;
	}
	*val = v;
	return 0;
}

/*
 * "U0000" -> "Y" + five hex fields.  Decode (REF: Pdw 0x41FE60):
 * XOR the fields with B2 69 47 1A 3C58, run the bit-permutation
 * 0x41FFED over the first four bytes, then (b<<8|a) must equal the
 * fifth field and the registration level is (d<<8|c).
 */
static int query_registration(struct pm48 *p, unsigned *level)
{
	char reply[REPLY_MAX];
	unsigned a, b, c, d, e;
	uint32_t w[4], o[4] = { 0, 0, 0, 0 };
	int i;

	if (do_cmd(p, "U0000", reply, sizeof(reply)))
		return -1;
	if (reply[0] != 'Y' ||
	    sscanf(reply + 1, "%2x%2x%2x%2x%4x", &a, &b, &c, &d, &e) != 5) {
		set_err(p, "U: bad reply '%.20s'", reply);
		return -1;
	}
	w[0] = a ^ 0xb2;
	w[1] = b ^ 0x69;
	w[2] = c ^ 0x47;
	w[3] = d ^ 0x1a;
	e ^= 0x3c58;
	/*
	 * Bit permutation over the four XORed bytes, transcribed from
	 * Pdw 0x41FFED: every input bit maps to one output bit
	 * (possibly into a different byte), then each output byte is
	 * XORed with 44 69 61 6E.  Afterwards (out1<<8 | out0) must
	 * equal the fifth field and the level is (out3<<8 | out2).
	 */
	{
		static const struct { int src, inbit, dst, outbit; } perm[] = {
			{ 0, 0x01, 0, 0x80 }, { 0, 0x10, 0, 0x20 },
			{ 0, 0x20, 0, 0x01 }, { 1, 0x10, 0, 0x04 },
			{ 1, 0x80, 0, 0x02 }, { 3, 0x01, 0, 0x40 },
			{ 3, 0x04, 0, 0x08 }, { 3, 0x20, 0, 0x10 },
			{ 0, 0x04, 1, 0x40 }, { 0, 0x40, 1, 0x01 },
			{ 1, 0x08, 1, 0x02 }, { 2, 0x01, 1, 0x10 },
			{ 2, 0x02, 1, 0x04 }, { 2, 0x04, 1, 0x80 },
			{ 2, 0x20, 1, 0x20 }, { 3, 0x80, 1, 0x08 },
			{ 0, 0x02, 2, 0x04 }, { 1, 0x01, 2, 0x20 },
			{ 1, 0x02, 2, 0x10 }, { 1, 0x20, 2, 0x80 },
			{ 2, 0x80, 2, 0x01 }, { 3, 0x08, 2, 0x40 },
			{ 3, 0x10, 2, 0x02 }, { 3, 0x40, 2, 0x08 },
			{ 0, 0x08, 3, 0x04 }, { 0, 0x80, 3, 0x02 },
			{ 1, 0x04, 3, 0x01 }, { 1, 0x40, 3, 0x08 },
			{ 2, 0x08, 3, 0x40 }, { 2, 0x10, 3, 0x80 },
			{ 2, 0x40, 3, 0x10 }, { 3, 0x02, 3, 0x20 },
		};

		for (i = 0; i < (int)(sizeof(perm) / sizeof(perm[0])); i++)
			if (w[perm[i].src] & perm[i].inbit)
				o[perm[i].dst] |= perm[i].outbit;
	}
	o[0] ^= 0x44;
	o[1] ^= 0x69;
	o[2] ^= 0x61;
	o[3] ^= 0x6e;
	if (((o[1] << 8) | o[0]) != e) {
		set_err(p, "U: checksum mismatch (not registered?)");
		return -1;
	}
	*level = (o[3] << 8) | o[2];
	return 0;
}

/* "L" -> "Y%8x": serial number, XOR 0x56A4C31E + shuffle
 * (REF: Pdw 0x4202C4) */
static int query_serial(struct pm48 *p, uint32_t *val)
{
	char reply[REPLY_MAX];
	uint32_t v;

	if (do_cmd(p, "L", reply, sizeof(reply)))
		return -1;
	if (reply[0] != 'Y' || sscanf(reply + 1, "%8x", &v) != 1) {
		set_err(p, "L: bad reply '%.20s'", reply);
		return -1;
	}
	v ^= 0x56a4c31e;
	*val = ((v & 0xff) << 8) | ((v >> 8 & 0xff) << 16) |
	       (v >> 16 & 0xff) | (v & 0xff000000);
	return 0;
}

int pm48_info(struct pm48 *p)
{
	unsigned oh = 0, level = 0;
	uint32_t serial = 0;

	printf("driver version : %s\n", p->version);
	printf("model          : PM48\n");
	if (!query_oh(p, &oh))
		printf("hardware rel.  : %04X\n", oh);
	else
		printf("hardware rel.  : %s\n", p->err);
	if (!query_registration(p, &level))
		printf("registration   : level %u\n", level);
	else
		printf("registration   : %s\n", p->err);
	if (!query_serial(p, &serial))
		printf("serial number  : %08X\n", (unsigned)serial);
	else
		printf("serial number  : %s\n", p->err);
	return 0;
}

/* ------------------------------------------------------------------ */
/* Special function (HXS) - REF: Pdw 0x41A659 */

int pm48_special(struct pm48 *p, const uint8_t *data, unsigned len)
{
	char head[4 + 2 + 2 * 255 + 8];
	char reply[REPLY_MAX];
	unsigned sum = 0, rsum = 0;
	unsigned rlen, i;
	int n;

	if (!len || len > 255) {
		set_err(p, "special: 1-255 data bytes required");
		return -1;
	}
	sum += len;
	n = snprintf(head, sizeof(head), "HXS%02X", len);
	for (i = 0; i < len; i++) {
		sum += data[i];
		n += snprintf(head + n, sizeof(head) - n, "%02X", data[i]);
	}
	snprintf(head + n, sizeof(head) - n, "%04X", sum & 0xffff);
	if (cmd_ok(p, head, reply, sizeof(reply))) {
		if (strstr(reply, "NS"))
			set_err(p, "special: rejected (key not supported "
				"for this device)");
		return -1;
	}
	/* reply: "Y" + count(2x) + count x data(2x) + sum(4x) */
	if (sscanf(reply + 1, "%2x", &rlen) != 1) {
		set_err(p, "special: bad reply '%.20s'", reply);
		return -1;
	}
	rsum += rlen;
	printf("reply          :");
	for (i = 0; i < rlen && 2 + 2 * (i + 1) < strlen(reply); i++) {
		unsigned b;

		if (sscanf(reply + 3 + 2 * i, "%2x", &b) != 1)
			break;
		rsum += b;
		printf(" %02X", b);
	}
	printf("\n");
	{
		unsigned rchk = 0;

		if (sscanf(reply + 3 + 2 * rlen, "%4x", &rchk) == 1 &&
		    rchk != (rsum & 0xffff))
			fprintf(stderr, "pm48: warning: special reply "
				"checksum mismatch\n");
	}
	return 0;
}

/* ------------------------------------------------------------------ */
/* JTAG byte mode (HJ) - REF: Pdw XSVF player 0x469356/0x46957B */

static int hj_enter(struct pm48 *p)
{
	static const char cmd[] = "HJ000000";
	size_t i;

	for (i = 0; i < sizeof(cmd) - 1; i++)
		if (pm48_putc(p->link, (uint8_t)cmd[i]))
			return -1;
	/* no CR: the plug-in's HJ handler consumes the fixed-length
	 * argument and switches the link to raw byte mode */
	return pm48_flush(p->link);
}

static int hj_exit(struct pm48 *p)
{
	char reply[REPLY_MAX];

	if (pm48_put_control(p->link, 0x01))
		return -1;
	if (pm48_gets(p->link, reply, sizeof(reply)) < 0)
		return -1;
	if (reply[0] != 'Y') {
		set_err(p, "HJ exit failed: %s", reply);
		return -1;
	}
	return 0;
}

/* one TCK: HJ byte = TMS | TDI<<1 | 0x0C (read TDO after the strobe),
 * reply bit 0 = TDO - REF: Pdw 0x46957B, r21 HJ handler 0x1996 */
static int hj_bit(void *ctx, int tms, int tdi)
{
	struct pm48 *p = ctx;
	uint8_t b = 0x0c | (tdi ? 0x02 : 0) | (tms ? 0x01 : 0);
	int r;

	if (pm48_putc(p->link, b))
		return -1;
	r = pm48_getc(p->link);
	if (r < 0)
		return -1;
	return r & 1;
}

static void hj_delay(void *ctx, unsigned usec)
{
	(void)ctx;
	if (usec >= 50)
		usleep(usec);
	else
		usleep(50);		/* one HJ exchange is slower anyway */
}

int pm48_play_xsvf(struct pm48 *p, const pd_device_t *dev,
		   const uint8_t *data, size_t len)
{
	struct xsvf_jtag io = { hj_bit, hj_delay, p };
	char err[256];

	(void)dev;
	if (hj_enter(p)) {
		set_err(p, "cannot enter JTAG byte mode");
		return -1;
	}
	if (xsvf_play(data, len, &io, err, sizeof(err))) {
		set_err(p, "XSVF: %s", err);
		hj_exit(p);				/* best effort */
		return -1;
	}
	return hj_exit(p);
}

/* ------------------------------------------------------------------ */
/*
 * Special-function flows - REF: Pdw dispatcher 0x46BE0D indices 13-29
 * (flows 0x4F7D63-0x4FFD82) and the dialog handlers around them.
 *
 * Every flow uses the same skeleton:
 *
 *   HMR00                       (reset the option bits)
 *   op_precheck                 (HK + HW0000 + HG)
 *   HD00
 *   <mode-dependent body>:      HXS [op, sub, args...] + HN poll,
 *                               optionally repeated, sometimes with
 *                               an FXR read-back for verification
 *   HMR01                       (restore the option bits)
 *   HU0001 03 0 + HL            (skipped here like in the other ops)
 *
 * The HXS payloads seen in the flows (first byte = op/length, second
 * = sub-op):
 *   [1, n]        query, reply carries n bytes
 *   [2, 0, b]     write one byte
 *   [3, 1, b0, b1] / [3, 2, b0, b1]  write a (packed) word
 *   [3, 3, a, b]  write two option bytes
 *   [len+1, 1, data...]  write a data block
 * The flows themselves are per-device-family dialogs (PIC osc-cal
 * words, option bytes, serial-number areas at size-2, flash sector
 * locks); the ones below are the sequences read from the code.
 */

struct pm48_sfunc {
	const char *name;
	const char *desc;
	unsigned nmodes;
	/* build tx[txcap] from data/datalen and mode; returns txlen */
	unsigned (*build)(uint8_t *tx, unsigned txcap, unsigned mode,
			  const uint8_t *data, unsigned datalen);
	unsigned rxlen;			/* expected reply bytes, 0 = none */
};

static unsigned sf_word_hi_lo(uint8_t *tx, unsigned cap, unsigned mode,
			      const uint8_t *data, unsigned n)
{
	(void)cap; (void)mode;
	if (n < 2)
		n = 2;
	tx[0] = 3;
	tx[1] = 1;
	tx[2] = n > 0 ? data[0] : 0;
	tx[3] = n > 1 ? data[1] : 0;
	return 4;
}

static unsigned sf_packed2(uint8_t *tx, unsigned cap, unsigned mode,
			   const uint8_t *data, unsigned n)
{
	(void)cap; (void)mode;
	tx[0] = 3;
	tx[1] = 2;
	tx[2] = (n > 0 ? data[0] : 0) | 0xf0;
	tx[3] = (n > 1 ? data[1] : 0) | 0xf0;
	return 4;
}

static unsigned sf_snv(uint8_t *tx, unsigned cap, unsigned mode,
		       const uint8_t *data, unsigned n)
{
	(void)cap; (void)mode;
	tx[0] = 3;
	tx[1] = 2;
	tx[2] = n > 0 ? data[0] : 0;
	tx[3] = n > 1 ? data[1] : 0;
	return 4;
}

static unsigned sf_optbyte(uint8_t *tx, unsigned cap, unsigned mode,
			   const uint8_t *data, unsigned n)
{
	(void)cap; (void)mode;
	tx[0] = 2;
	tx[1] = 0;
	tx[2] = n > 0 ? data[0] : 0;
	return 3;
}

static unsigned sf_query(uint8_t *tx, unsigned cap, unsigned mode,
			 const uint8_t *data, unsigned n)
{
	(void)cap; (void)mode; (void)data; (void)n;
	tx[0] = 1;
	tx[1] = 0;
	return 2;
}

static unsigned sf_query2(uint8_t *tx, unsigned cap, unsigned mode,
			  const uint8_t *data, unsigned n)
{
	(void)cap; (void)mode; (void)data; (void)n;
	tx[0] = 1;
	tx[1] = 2;
	return 2;
}

static unsigned sf_block(uint8_t *tx, unsigned cap, unsigned mode,
			 const uint8_t *data, unsigned n)
{
	unsigned i;

	(void)mode;
	if (n > cap - 2)
		n = cap - 2;
	tx[0] = (uint8_t)(n + 1);
	tx[1] = 1;
	for (i = 0; i < n; i++)
		tx[2 + i] = data[i];
	return n + 2;
}

static unsigned sf_multi(uint8_t *tx, unsigned cap, unsigned mode,
			 const uint8_t *data, unsigned n)
{
	(void)cap;
	switch (mode) {
	case 1:
		tx[0] = 3; tx[1] = 3;
		tx[2] = n > 0 ? data[0] : 0;
		tx[3] = n > 1 ? data[1] : 0;
		return 4;
	case 2: tx[0] = 1; tx[1] = 0; return 2;
	case 3: tx[0] = 1; tx[1] = 1; return 2;
	case 4: tx[0] = 1; tx[1] = 2; return 2;
	case 5: tx[0] = 1; tx[1] = 4; return 2;
	}
	tx[0] = 1; tx[1] = 0;
	return 2;
}

static const struct pm48_sfunc sfuncs[] = {
	{ "snv",	"serial-number area: write 2 bytes (Pdw 0x4F7D63/0x4F830C mode 2)",
	  1, sf_snv, 0 },
	{ "word",	"write 16-bit word [3,1,hi,lo] (Pdw 0x4FA6FD mode 1)",
	  1, sf_word_hi_lo, 0 },
	{ "packed2",	"write 2 nibble-packed bytes [3,2,b|F0,b|F0] - osc cal (Pdw 0x4F8DBB mode 2)",
	  1, sf_packed2, 0 },
	{ "optbyte",	"write one option byte [2,0,b] (Pdw 0x4F9A3E/0x4FBFBD mode 1)",
	  1, sf_optbyte, 0 },
	{ "query",	"query 2 bytes [1,0] (Pdw 0x4F9496/0x4FB451)",
	  1, sf_query, 2 },
	{ "query5",	"query 5 bytes [1,2] (Pdw 0x4FA6FD)",
	  1, sf_query2, 5 },
	{ "block",	"write data block [n+1,1,data...] (Pdw 0x4FA14E mode 1)",
	  1, sf_block, 0 },
	{ "multi",	"multi-option: mode 1 write [3,3,a,b], modes 2-5 query [1,0/1/2/4] (Pdw 0x4FB451)",
	  5, sf_multi, 0 },
};

int pm48_special_func(struct pm48 *p, const pd_device_t *dev,
		      const char *name, unsigned mode,
		      const uint8_t *data, unsigned datalen)
{
	char reply[REPLY_MAX];
	unsigned i;
	uint8_t tx[128];
	unsigned txlen;
	int r;
	unsigned status;
	uint32_t result;

	(void)dev;
	for (i = 0; i < sizeof(sfuncs) / sizeof(sfuncs[0]); i++)
		if (!strcmp(sfuncs[i].name, name))
			break;
	if (i == sizeof(sfuncs) / sizeof(sfuncs[0])) {
		set_err(p, "unknown special function '%s' (see "
			"--special-func list)", name);
		return -1;
	}
	if (!mode || mode > sfuncs[i].nmodes) {
		set_err(p, "special function '%s': mode 1-%u (got %u)",
			name, sfuncs[i].nmodes, mode);
		return -1;
	}

	/* HMR00 + precondition */
	if (cmd_ok(p, "HMR00", reply, sizeof(reply)))
		return -1;
	if (op_precheck(p))
		return -1;
	if (cmd_ok(p, "HD00", reply, sizeof(reply)))
		return -1;

	txlen = sfuncs[i].build(tx, sizeof(tx), mode, data, datalen);
	r = pm48_special(p, tx, txlen);
	if (r)
		goto out;

	/* HN poll after every HXS exchange (Pdw does one per body step) */
	if (hl_query(p, "HN", &status, &result, NULL, NULL)) {
		set_err(p, "no HN status after special function");
		r = -1;
		goto out;
	}

out:
	/* HMR01 + final HL (Pdw adds HU0001 03 0 here - skipped, see
	 * the HU note in PROTOCOL.md) */
	if (cmd_ok(p, "HMR01", reply, sizeof(reply)) && r == 0) {
		set_err(p, "HMR01 failed");
		r = -1;
	}
	if (hl_query(p, "HL", &status, &result, NULL, NULL) && r == 0) {
		set_err(p, "no HL status after special function");
		r = -1;
	}
	return r;
}

void pm48_special_list(void)
{
	unsigned i;

	for (i = 0; i < sizeof(sfuncs) / sizeof(sfuncs[0]); i++)
		printf("%-10s modes 1-%u  %s\n", sfuncs[i].name,
		       sfuncs[i].nmodes, sfuncs[i].desc);
}
