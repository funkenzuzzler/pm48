/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Intel HEX (I8HEX/I32HEX) reader/writer for the pm48 tool.
 */
#ifndef PM48_IHEX_H
#define PM48_IHEX_H

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

/*
 * Read an Intel HEX file into buf[size], mapped so that file address
 * `base` lands at buf[0].  Returns the number of bytes placed, or -1 on
 * parse error (with a message in err, size errsz).  Bytes outside
 * [base, base+size) are ignored with a warning.
 */
long ihex_read(FILE *f, uint8_t *buf, size_t size, uint32_t base,
	       char *err, size_t errsz);

/*
 * Write buf[size] as Intel HEX records (16 data bytes per record,
 * extended-linear-address records when base + size > 0x10000).
 */
int ihex_write(FILE *f, const uint8_t *buf, size_t size, uint32_t base);

#endif /* PM48_IHEX_H */
