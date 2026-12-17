// SPDX-License-Identifier: GPL-2.0-only
/*
 * pm48 link layer - libusb transport, see link.h for the wire format.
 *
 * The I/O model reproduces the original MQP usb.dll + mqpusb.sys
 * driver pair (decompiled from firmware-pm48/pdwin_extract/usb.dll,
 * see ../../PDW_ANALYSIS.md):
 *
 *   - one bulk IN read is kept PERMANENTLY ARMED (submitted) for the
 *     whole session and is never cancelled on a read timeout - the
 *     Windows driver services ReadFile from a pending kernel request
 *     the same way.  Cancelling timed-out bulk reads (libusb's sync
 *     API) is the one thing the FX2 bridge firmware does not cope
 *     with across close/reopen cycles on Linux.
 *   - the TX buffer holds 128 bytes (usb.dll's 0x80) and is flushed
 *     with one bulk write when full.
 *   - connection setup: claim, drain the IN pipe for >= 1 s, send
 *     the link reset [9B 00], read the banner until LF within 3 s.
 */
#include <errno.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include <libusb.h>

#include "link.h"

#define PM48_VID		0x1748
#define PM48_PID		0x0001
#define PM48_EP_OUT		0x01
#define PM48_EP_IN		0x82
#define PM48_TX_SIZE		128		/* usb.dll buffers 0x80 bytes */
#define PM48_RX_SIZE		512
#define PM48_TIMEOUT_MS		10000

/* control bytes (sent with the escape prefix) */
#define CTRL_RESET		0x00
#define CTRL_CR			0x01

struct pm48_link {
	libusb_context		*ctx;
	libusb_device_handle	*dev;
	struct libusb_transfer	*rx_urb;
	int			rx_pending;	/* IN URB in flight */
	int			rx_failed;	/* IN URB completed with error */
	uint8_t			txbuf[PM48_TX_SIZE];
	int			txlen;
	uint8_t			rxbuf[PM48_RX_SIZE];
	int			rxlen;		/* bytes in rxbuf */
	int			rxpos;		/* read position */
	int			verbose;
};

static char errbuf[256];

static void set_err(const char *fmt, ...)
{
	va_list ap;

	va_start(ap, fmt);
	vsnprintf(errbuf, sizeof(errbuf), fmt, ap);
	va_end(ap);
}

const char *pm48_link_err(void)
{
	return errbuf;
}

static void trace(struct pm48_link *l, const char *dir,
		  const uint8_t *p, int len)
{
	int i, j;

	if (!l->verbose)
		return;
	for (i = 0; i < len; i += 16) {
		fprintf(stderr, "%s %04x: ", dir, i);
		for (j = 0; j < 16; j++) {
			if (j && (j % 4) == 0)
				fprintf(stderr, " ");
			if (i + j >= len) {
				fprintf(stderr, "   ");
				continue;
			}
			fprintf(stderr, "%02x ", p[i + j]);
		}
		for (j = 0; j < 16 && i + j < len; j++) {
			char c = p[i + j];

			fprintf(stderr, "%c", c < 0x20 ? '.' : c);
		}
		fprintf(stderr, "\n");
	}
}

static long long now_ms(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	return (long long)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

static int tx_flush(struct pm48_link *l)
{
	int sent = 0;
	int ret;

	if (!l->txlen)
		return 0;
	trace(l, "TX", l->txbuf, l->txlen);
	ret = libusb_bulk_transfer(l->dev, PM48_EP_OUT, l->txbuf, l->txlen,
				   &sent, PM48_TIMEOUT_MS);
	if (ret) {
		set_err("bulk write: %s", libusb_strerror(ret));
		return -1;
	}
	if (sent != l->txlen) {
		set_err("bulk write: short transfer %d/%d", sent, l->txlen);
		return -1;
	}
	l->txlen = 0;
	return 0;
}

static int tx_byte(struct pm48_link *l, uint8_t c)
{
	if (l->txlen == PM48_TX_SIZE && tx_flush(l))
		return -1;
	l->txbuf[l->txlen++] = c;
	return 0;
}

int pm48_putc(struct pm48_link *l, uint8_t c)
{
	if (c == 0x9b && tx_byte(l, 0x9b))	/* escape */
		return -1;
	return tx_byte(l, c);
}

int pm48_put_control(struct pm48_link *l, uint8_t c)
{
	/*
	 * Flush any pending data as its own USB transfer first —
	 * PromWare sends the command data (USB_PutS) and the control
	 * byte (USB_PutCtrlAndFlush) as SEPARATE USB transfers.  The
	 * FX2 bridge processes each transfer as an atomic unit; a
	 * combined data+control transfer can leave its endpoint state
	 * machine in a state that doesn't survive a reconnect.
	 */
	if (tx_flush(l))
		return -1;
	if (tx_byte(l, 0x9b))
		return -1;
	if (tx_byte(l, c))
		return -1;
	return tx_flush(l);
}

int pm48_flush(struct pm48_link *l)
{
	return tx_flush(l);
}

/* ------------------------------------------------------------------ */
/* receive path: one permanently armed bulk IN transfer */

static void rx_complete(struct libusb_transfer *t)
{
	struct pm48_link *l = t->user_data;

	l->rx_pending = 0;
	if (t->status == LIBUSB_TRANSFER_COMPLETED && t->actual_length > 0) {
		l->rxlen = t->actual_length;
		l->rxpos = 0;
		trace(l, "RX", l->rxbuf, t->actual_length);
	} else if (t->status != LIBUSB_TRANSFER_CANCELLED) {
		l->rx_failed = 1;
	}
	/* zero-length completions are re-armed by rx_wait() */
}

static int rx_submit(struct pm48_link *l)
{
	libusb_fill_bulk_transfer(l->rx_urb, l->dev, PM48_EP_IN,
				  l->rxbuf, sizeof(l->rxbuf),
				  rx_complete, l, 0);
	l->rx_pending = 1;
	return libusb_submit_transfer(l->rx_urb);
}

/*
 * Wait until at least one byte is buffered.  Returns 0 when data is
 * available, -1 on timeout or error.  On TIMEOUT THE URB STAYS
 * ARMED - it is never cancelled, exactly like the pending read the
 * Windows driver keeps in the kernel; the next call reuses it.
 */
static int rx_wait(struct pm48_link *l, int timeout_ms)
{
	struct timeval tv;
	long long deadline = now_ms() + timeout_ms;

	for (;;) {
		int t, ret;

		if (l->rxpos < l->rxlen)
			return 0;		/* data buffered */
		if (l->rx_failed) {
			set_err("link read failed (device detached?)");
			return -1;
		}
		if (!l->rx_pending) {		/* idle: (re)arm */
			l->rxlen = l->rxpos = 0;
			ret = rx_submit(l);
			if (ret) {
				set_err("submit read: %s",
					libusb_strerror(ret));
				return -1;
			}
			continue;
		}
		/* armed: pump the event loop until it completes */
		t = (int)(deadline - now_ms());
		if (t <= 0)
			return -1;		/* timeout, URB stays armed */
		tv.tv_sec = t / 1000;
		tv.tv_usec = (t % 1000) * 1000;
		ret = libusb_handle_events_timeout(l->ctx, &tv);
		if (ret) {
			set_err("handle_events: %s", libusb_strerror(ret));
			return -1;
		}
		/* the callback may have completed the transfer */
	}
}

static int getc_wait(struct pm48_link *l, int timeout_ms)
{
	if (rx_wait(l, timeout_ms))
		return -1;
	return l->rxbuf[l->rxpos++];
}

int pm48_getc(struct pm48_link *l)
{
	return getc_wait(l, PM48_TIMEOUT_MS);
}

int pm48_gets(struct pm48_link *l, char *buf, size_t size)
{
	size_t n = 0;
	int c;

	while ((c = pm48_getc(l)) >= 0) {
		if (c == '\n') {
			/* replies end with CRLF - drop the CR */
			if (n && n < size && buf[n - 1] == '\r')
				n--;
			if (n < size)
				buf[n] = '\0';
			else if (size)
				buf[size - 1] = '\0';
			return (int)n;
		}
		if (n + 1 < size)
			buf[n] = (char)c;
		n++;
	}
	return -1;
}

/*
 * Read one line (until LF) but with an overall deadline in ms since
 * boot (CLOCK_MONOTONIC); the original usb.dll's banner read uses the
 * same 3 s budget.  Returns the line length or -1.
 */
static int gets_deadline(struct pm48_link *l, char *buf, size_t size,
			 long long deadline)
{
	size_t n = 0;
	int c;

	while (n + 1 < size) {
		int timeout = (int)(deadline - now_ms());

		if (timeout <= 0)
			return -1;
		if (timeout > 100)
			timeout = 100;
		c = getc_wait(l, timeout);
		if (c < 0)
			continue;
		if (c == '\n') {
			if (n && buf[n - 1] == '\r')
				n--;
			buf[n] = '\0';
			return (int)n;
		}
		buf[n++] = (char)c;
	}
	buf[size - 1] = '\0';
	return (int)n;
}

struct pm48_link *pm48_link_open(int verbose, const char **banner)
{
	struct pm48_link *l;
	char line[256];
	long long t0, deadline;
	int ret;

	l = calloc(1, sizeof(*l));
	if (!l) {
		set_err("out of memory");
		return NULL;
	}
	l->verbose = verbose;

	ret = libusb_init(&l->ctx);
	if (ret) {
		set_err("libusb_init: %s", libusb_strerror(ret));
		goto err_free;
	}

	l->dev = libusb_open_device_with_vid_pid(l->ctx, PM48_VID, PM48_PID);
	if (!l->dev) {
		set_err("no programmer found (VID %04x PID %04x)",
			PM48_VID, PM48_PID);
		goto err_exit;
	}
	libusb_set_auto_detach_kernel_driver(l->dev, 1);

	/*
	 * Claim the interface directly — the kernel has the device
	 * configured from enumeration, and PromWare's usb.dll never
	 * issues SET_CONFIGURATION.  Fall back to it only if the claim
	 * is refused (e.g. a previous crash left odd state).
	 */
	ret = libusb_claim_interface(l->dev, 0);
	if (ret) {
		ret = libusb_set_configuration(l->dev, 1);
		if (ret && ret != LIBUSB_ERROR_BUSY) {
			set_err("set_configuration: %s", libusb_strerror(ret));
			goto err_close;
		}
		ret = libusb_claim_interface(l->dev, 0);
		if (ret) {
			set_err("claim_interface: %s", libusb_strerror(ret));
			goto err_close;
		}
	}

	l->rx_urb = libusb_alloc_transfer(0);
	if (!l->rx_urb) {
		set_err("out of memory (transfer)");
		goto err_close;
	}

	/*
	 * Connection setup reproduced from the original MQP usb.dll
	 * (USB_Open -> FUN_10001940, decompiled from
	 * pdwin_extract/usb.dll; see ../../PDW_ANALYSIS.md):
	 *
	 *   1. drain the IN endpoint for at least one second, polling
	 *      and discarding — clears whatever the box pushed while
	 *      no host was attached (e.g. the tail of a reboot banner
	 *      parked in the FX2 bridge buffer);
	 *   2. send the link reset control byte [9B 00];
	 *   3. read the reboot banner until LF with a 3 s budget.
	 *
	 * No USB port reset and no SET_CONFIGURATION on the happy
	 * path: PromWare does neither, and the armed-URB receive path
	 * never cancels a read, so nothing here can wedge the FX2's IN
	 * endpoint state.
	 */
	t0 = now_ms();
	do {
		(void)getc_wait(l, 50);
	} while (now_ms() - t0 < 1000);

	if (pm48_put_control(l, CTRL_RESET))
		goto err_urb;

	deadline = now_ms() + 3000;
	{
		int i;

		for (i = 0; i < 10; i++) {
			if (gets_deadline(l, line, sizeof(line), deadline) < 0) {
				set_err("no banner after link reset");
				goto err_urb;
			}
			if (!strncmp(line, "Pin-Master", 10))
				break;
		}
	}
	if (banner)
		*banner = strdup(line);
	return l;

err_urb:
	libusb_free_transfer(l->rx_urb);
err_close:
	libusb_close(l->dev);
err_exit:
	libusb_exit(l->ctx);
err_free:
	free(l);
	return NULL;
}

void pm48_link_close(struct pm48_link *l)
{
	struct timeval tv;
	long long deadline;

	if (!l)
		return;
	tx_flush(l);
	/*
	 * The one legitimate cancellation: the armed IN read is
	 * cancelled at close (bounded wait for its completion), then
	 * the handle is released.  USB_Close in the original usb.dll
	 * merely closes the handles.
	 */
	if (l->rx_pending) {
		libusb_cancel_transfer(l->rx_urb);
		tv.tv_sec = 1;
		tv.tv_usec = 0;
		deadline = now_ms() + 1000;
		while (l->rx_pending && now_ms() < deadline)
			libusb_handle_events_timeout(l->ctx, &tv);
	}
	libusb_free_transfer(l->rx_urb);
	libusb_release_interface(l->dev, 0);
	libusb_close(l->dev);
	libusb_exit(l->ctx);
	free(l);
}
