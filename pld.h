/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * PLD (GAL/PAL) support: fuse maps in JEDEC files, translated to and
 * from the programmer's raw data stream through the per-device PD4T
 * bit map (see PD_FORMATS.md §2 and the "PD4T scripts" section of
 * firmware-pm48/algo_analysis/README.md).
 */
#ifndef PM48_PLD_H
#define PM48_PLD_H

#include <stddef.h>
#include <stdint.h>

#include "../libpd/pd.h"
#include "proto.h"

/* Program `nbits` fuses (fuse n in byte n/8, bit 7-(n%8)) into the
 * device: run the PD4T script for "Program", translate the fuses
 * through the selected record's program map (section 1) and send the
 * stream with FXP. */
int pld_program(struct pm48 *p, const pd_device_t *dev,
		const uint8_t *fuses, size_t nbits, size_t file_qf);

/* Read the device and translate the stream back into fuses through
 * the read map (section 2 of the record the script selects for
 * "Verify" - the read-side map; for read the script of the dispatch
 * record usually selects nothing, and the verify-selected record is
 * the one carrying the read map). */
int pld_read(struct pm48 *p, const pd_device_t *dev,
	     uint8_t *fuses, size_t nbits);

/* pld_read + compare (only mapped fuse bits). */
int pld_verify(struct pm48 *p, const pd_device_t *dev,
	       const uint8_t *fuses, size_t nbits, size_t file_qf);

#endif /* PM48_PLD_H */
