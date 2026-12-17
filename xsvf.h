/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * XSVF player - plays Xilinx XSVF (XAPP503) files over the PM48's
 * HJ JTAG byte mode.  Command set and limits match PromWare's player
 * (Pdw.exe 0x469356-0x46A350, decompiled): opcodes 0x00-0x14 only.
 */
#ifndef PM48_XSVF_H
#define PM48_XSVF_H

#include <stddef.h>
#include <stdint.h>

/*
 * JTAG callbacks, one TCK each.  bit() sends one HJ byte
 * (bit0 = TMS, bit1 = TDI, bits 2+3 set = read TDO back after the
 * strobe, exactly the XSVF player's | 0x0C) and returns the reply's
 * bit 0 (TDO) or -1 on error.  delay() waits for RUNTEST time.
 */
struct xsvf_jtag {
	int (*bit)(void *ctx, int tms, int tdi);
	void (*delay)(void *ctx, unsigned usec);
	void *ctx;
};

/*
 * Play the XSVF image.  Returns 0 on success (XCOMPLETE reached),
 * -1 on error with a message in err.
 */
int xsvf_play(const uint8_t *data, size_t len, const struct xsvf_jtag *io,
	      char *err, size_t errsz);

#endif
