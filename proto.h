/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * pm48 protocol layer - the PM48 host command set on top of link.h.
 *
 * Life cycle: pm48_open() connects and identifies the programmer,
 * pm48_select_device() downloads the plug-in / FPGA image named by
 * the database record and selects the device type (HT key), then the
 * operation functions talk to the plug-in.  pm48_close() cleans up.
 */
#ifndef PM48_PROTO_H
#define PM48_PROTO_H

#include <stddef.h>
#include <stdint.h>

#include "../libpd/pd.h"

struct pm48 {
	struct pm48_link	*link;
	pd_ctx			*db;
	char			err[256];
	char			version[16];	/* reply to 'V', e.g. "0105" */
	int			plugin_loaded;	/* PD4R plug-in is resident */
	int			is_pld;		/* device uses a PD4T transform */
};

struct pm48 *pm48_open(int verbose, const char **banner);
void pm48_close(struct pm48 *p);
const char *pm48_err(struct pm48 *p);
void pm48_set_err(struct pm48 *p, const char *fmt, ...);

/* Download PD4R plug-in + PD4X FPGA image for `dev` and select its type
 * (HD 80 / FXP / HXR init, HD A0 / FXP, HT, HMK). */
int pm48_select_device(struct pm48 *p, const pd_device_t *dev);

/* Identify the part in the socket (Auto Type Select: PD4R id 2 +
 * PD4X id 9).  On success *ht_key is the "MQP code" to look up in the
 * database (pd_find_by_ht) and *sig the silicon signature, LSB first
 * (manufacturer in the low byte, device code in bit 8-15). */
int pm48_identify(struct pm48 *p, unsigned *ht_key, uint32_t *sig);

int pm48_blank(struct pm48 *p, const pd_device_t *dev);
int pm48_checksum(struct pm48 *p, const pd_device_t *dev);
int pm48_erase(struct pm48 *p, const pd_device_t *dev);

/* Read `len` bytes from the device into buf, starting at device
 * address `start`. */
int pm48_read(struct pm48 *p, const pd_device_t *dev,
	      uint8_t *buf, size_t len, uint32_t start);

/* Program `len` bytes from buf into the device at address `start`. */
int pm48_program(struct pm48 *p, const pd_device_t *dev,
		 const uint8_t *buf, size_t len, uint32_t start);

/* Programmer information (V/D/OH/U/L queries): prints driver version,
 * model, hardware release, registration level and serial number. */
int pm48_info(struct pm48 *p);

/* Generic "special function" exchange (HXS): sends the hex bytes and
 * prints the reply bytes.  REF: Pdw 0x41A659 - "HXS" + count + data +
 * 16-bit sum, reply "Y" + count + data + 16-bit sum. */
int pm48_special(struct pm48 *p, const uint8_t *data, unsigned len);

/* Run a named special-function flow (Pdw 0x4F7D63-0x4FFD82
 * skeleton: HMR00 + precheck + HD00 + HXS + HN + HMR01 + HL).
 * mode is 1-based; data/datalen feed the flow's payload. */
int pm48_special_func(struct pm48 *p, const pd_device_t *dev,
		      const char *name, unsigned mode,
		      const uint8_t *data, unsigned datalen);

/* Print the available special-function names. */
void pm48_special_list(void);

/* Play an XSVF file (XAPP503 subset, Pdw-compatible) over the HJ
 * JTAG byte mode.  `dev` must be a JTAG/ISP device record. */
int pm48_play_xsvf(struct pm48 *p, const pd_device_t *dev,
		   const uint8_t *data, size_t len);

#endif /* PM48_PROTO_H */
