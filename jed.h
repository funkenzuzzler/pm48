/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * JEDEC (.jed) fuse-map files - the PLD counterpart to raw/ihex images.
 *
 * The fuse buffer is a bit array, fuse n living in byte n/8 at bit
 * 7-(n%8) - the same order the PD4T bit maps address their source
 * bytes.
 */
#ifndef PM48_JED_H
#define PM48_JED_H

#include <stdio.h>
#include <stddef.h>
#include <stdint.h>

/* Parse a JEDEC file into fuses (nbits capacity, bits beyond the
 * file's QF keep their current value).  Returns the QF (fuse count),
 * or 0 and fills err on a parse error.  *security is set to 0/1 when
 * the file has a G field. */
size_t jed_read(FILE *f, uint8_t *fuses, size_t nbits, int *security,
		char *err, size_t errsz);

/* Write a JEDEC file: QF, F default, one L field per run of bits that
 * differ from the default, G, C checksum (16-bit sum of everything
 * between STX and ETX inclusive, made self-consistent by iteration). */
void jed_write(FILE *f, const uint8_t *fuses, size_t nbits, int security);

#endif /* PM48_JED_H */
