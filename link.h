/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * pm48 link layer - USB transport for the MQP Pin-Master 48.
 *
 * The programmer is an OSR-USB-FX2 based device (VID 0x1748, PID 0x0001)
 * with one bulk-out (0x01) and one bulk-in (0x82) endpoint.  The host
 * protocol runs over it as a byte stream:
 *
 *   - ASCII commands are sent as plain bytes, terminated by the CONTROL
 *     byte 0x01 (the programmer's input routine sees it as CR),
 *   - a data byte 0x9B on the host->device direction is escaped by
 *     doubling it (0x9B 0x9B); control bytes are sent as 0x9B <byte>,
 *   - CONTROL byte 0x00 resets the link (the device re-prints its
 *     banner, which ends in '\n'),
 *   - device->host replies are raw bytes, ASCII lines end in '\n'.
 *
 * Mirrors the semantics of the proven usb.dll replacement in this repo
 * (usb.dll/usb.c, usb-wine.dll/usbserver/usbserver.c).
 */
#ifndef PM48_LINK_H
#define PM48_LINK_H

#include <stddef.h>
#include <stdint.h>

struct pm48_link;

/* Open the first attached programmer.  Returns NULL on failure; the
 * caller can read the static error string, like strerror(3). */
struct pm48_link *pm48_link_open(int verbose, const char **banner);

void pm48_link_close(struct pm48_link *l);

/* Send one data byte (0x9B-escaped). */
int pm48_putc(struct pm48_link *l, uint8_t c);

/* Send one control byte (0x9B-escaped prefix). */
int pm48_put_control(struct pm48_link *l, uint8_t c);

/* Flush pending output. */
int pm48_flush(struct pm48_link *l);

/* Read one raw byte from the device; -1 on error or timeout. */
int pm48_getc(struct pm48_link *l);

/* Read a '\n'-terminated reply line (the '\n' is consumed).  Returns the
 * line length, or -1 on error/timeout.  The buffer is NUL-terminated
 * without the trailing newline. */
int pm48_gets(struct pm48_link *l, char *buf, size_t size);

/* The transport error string (static storage). */
const char *pm48_link_err(void);

#endif /* PM48_LINK_H */
