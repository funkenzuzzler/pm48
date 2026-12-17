/* pd.h -- MQP Pinmaster device-database lookup library.
 *
 * Loads the PromWare/PromDriver databases (pdd.bin + PD4R.BIN + PD4X.BIN +
 * PD4T1..5.BIN + PD4E.BIN, or the DOS pair PD4DEVS.DAT + PD4TYPES.DAT with
 * PD4R/PD4X/PD4T1..4.BIN) and answers "which algorithm/FPGA image/transform
 * does device <name> use?".
 *
 * Format reference: ../PD_FORMATS.md.  All integers in the files are
 * little-endian unless documented otherwise there; this library hides that.
 *
 * Memory model: the pd_ctx owns every buffer.  Blobs and device records
 * returned by the getters point into the context and stay valid until
 * pd_close().  Nothing needs to be freed individually.
 *
 * Usage sketch:
 *     pd_ctx *pd = pd_open("path/to/pdwin_extract");
 *     pd_device_t dev[8];
 *     int n = pd_find_devices(pd, "AT24C01A-S", dev, 8);
 *     for (int i = 0; i < n; i++) {
 *         pd_blob_t code = pd_get_plugin(pd, dev[i].pd4r_id);
 *         pd_blob_t fpga = pd_get_fpga(pd, dev[i].pd4x_id);
 *         ...
 *     }
 *     pd_close(pd);
 */
#ifndef PD_H
#define PD_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct pd_ctx pd_ctx;

/* A view into context-owned memory.  data == NULL / len == 0 means "none". */
typedef struct {
    const uint8_t *data;
    size_t len;
} pd_blob_t;

/* One device record (pdd.bin, or PD4DEVS.DAT joined with PD4TYPES.DAT). */
typedef struct {
    unsigned recno;                /* 1-based record number in its file */
    const char *name;              /* NUL-terminated, context-owned */
    unsigned algo;                 /* algorithm number (BCD-decoded) */
    unsigned pd4r_id;              /* Z180 plug-in id (0 = none) */
    unsigned pd4x_id;              /* FPGA bitstream id (0 = none) */
    unsigned pd4t_id;              /* fuse-map transform id (0 = none) */
    unsigned pd4e_id;              /* enlarge/reduce map id (0 = none) */
    int preferred;                 /* preferred record among same-name ones */
    unsigned family, variant, dev_class;
    uint32_t base;                 /* device base address */
    uint32_t size;                 /* device size in bytes (PLDs: fuse count) */
    unsigned width;                /* data width in bits (8/16/32) */
    unsigned vpp, vcc, v3;         /* packed BCD volts.hundredths, see
                                      pd_bcd_cents(); 0 = plug-in default */
    unsigned max_pulses;
    unsigned pulse_us, overpulse_us;
    unsigned type_no;              /* legacy T%04X type number */
    unsigned vendor;               /* JEDEC manufacturer code */
    unsigned pins, package;
    unsigned ht_key;               /* key into the plug-in's device table */
    unsigned rd_stream_len;        /* PLD: read stream length in bytes (pdd 20-23) */
    unsigned wr_stream_len;        /* PLD: program stream length in bytes (pdd 24-27) */
    unsigned category;
    uint32_t signature;            /* silicon signature (JEDEC mfr/device) */
    unsigned reg_level;            /* library release level */
    unsigned adapter;              /* HMK adapter number (0x270B = JTAG/ISP) */
    const uint8_t *record;         /* raw record (128 B pdd / 64 B DOS DEVS) */
} pd_device_t;

/* One section of a PD4T/PD4E record. */
typedef struct {
    unsigned id;                   /* section id (4 = script) */
    const uint8_t *body;           /* section body, record-relative */
    size_t body_len;               /* declared length */
} pd_section_t;

/* One (op, arg) token of a PD4T script (section id 4). */
typedef struct {
    uint16_t op;
    uint32_t arg;
} pd_script_tok_t;

/* ------------------------------------------------------------------ */
/* context */

/* Load a database directory.  Requires pdd.bin (Windows) or
 * PD4DEVS.DAT + PD4TYPES.DAT (DOS); PD4R/PD4X/PD4T/PD4E.BIN are optional
 * (the corresponding getters return empty blobs when absent).
 * Returns NULL on failure; pd_error(NULL or ctx) describes why. */
pd_ctx *pd_open(const char *dir);
void pd_close(pd_ctx *ctx);
const char *pd_error(const pd_ctx *ctx);

/* ------------------------------------------------------------------ */
/* device lookup */

int pd_device_count(const pd_ctx *ctx);

/* 1 if the context was opened from the DOS PD4DEVS.DAT + PD4TYPES.DAT
 * pair, 0 for a pdd.bin database. */
int pd_is_dos(const pd_ctx *ctx);

/* Fill *out from record number recno (1-based, as in pd_device_t.recno).
 * Returns 0 on success, -1 if out of range. */
int pd_device_at(const pd_ctx *ctx, unsigned recno, pd_device_t *out);

/* Find devices by name.  Matching is case-insensitive; byte 0xFA (MQP's
 * space look-alike in names like "PAL10H8\xfa(MMI)") matches a space.
 * Returns the total number of matches; at most max_out are written. */
int pd_find_devices(const pd_ctx *ctx, const char *name,
                    pd_device_t *out, int max_out);

/* Find devices by HT key (the "MQP code" the programmer's identify
 * operation returns).  Several records can share a key (they differ in
 * adapter/package); prefer ones with the preferred flag set.
 * Returns the total number of matches; at most max_out are written. */
int pd_find_by_ht(const pd_ctx *ctx, unsigned ht_key,
                  pd_device_t *out, int max_out);

/* ------------------------------------------------------------------ */
/* blob access (ids are the 1-based ids from pd_device_t; 0 = none) */

pd_blob_t pd_get_plugin(const pd_ctx *ctx, unsigned id);   /* Z180 code, load @0x1000 */
pd_blob_t pd_get_fpga(const pd_ctx *ctx, unsigned id);     /* XC3130A bitstream */
pd_blob_t pd_get_transform(const pd_ctx *ctx, unsigned id);/* PD4T record */
pd_blob_t pd_get_enlarge(const pd_ctx *ctx, unsigned id);  /* PD4E record */

/* ------------------------------------------------------------------ */
/* PD4T / PD4E record internals */

/* Iterate the sections of a PD4T/PD4E record blob (as returned by
 * pd_get_transform/pd_get_enlarge).  Returns the section count; at most
 * max_out entries are written. */
int pd_sections(const uint8_t *record, size_t rec_len,
                pd_section_t *out, int max_out);

/* Decode a section body header { u16 type, u32 n }.  Returns 0, or -1 if
 * the body is too short.  type 2/3 = fuse maps (n = source bytes),
 * section id 4 bodies are scripts (no header -- use pd_script_tokens). */
int pd_body_info(const pd_section_t *sec, uint16_t *type, uint32_t *count);

/* Decode the (op, arg) token stream of a script section (id 4), stopping
 * at the 0xFFFF terminator (included in the output).  Returns the token
 * count; at most max_out tokens are written. */
int pd_script_tokens(const pd_section_t *sec,
                     pd_script_tok_t *out, int max_out);

/* Type-2 fuse-map entry for (src_byte, bit) with bit = 7..0 of that byte.
 * Returns 0 and *entry, or -1 if out of range / not a type-2 body.
 * Entry semantics: 0xFFFE/0xFFFF = skip; else dest bit = e & 0x1FFF and
 * mode = e & 0x6000 (0 copy, 0x4000 invert, 0x2000 force 0, 0x6000 force 1).*/
int pd_map2_entry(const pd_section_t *sec, unsigned src_byte, unsigned bit,
                  uint16_t *entry);

/* Decode packed BCD volts.hundredths to an integer count of hundredths:
 * 0x1275 -> 1275 (i.e. 12.75 V).  Returns -1 if not valid BCD. */
long pd_bcd_cents(unsigned bcd);

/* Display names for the record's vendor (byte 64), category (byte
 * 104) and package (byte 98) codes, extracted from Pdw.exe's string
 * resources (ids 2000+/3000+/5000+code).  Group headers ("DIP types",
 * "All Manufacturers", "-") are returned as-is; code 0 = none/any.
 * Returns NULL for a code Pdw has no string for. */
const char *pd_vendor_name(unsigned code);
const char *pd_category_name(unsigned code);
const char *pd_package_name(unsigned code);

#ifdef __cplusplus
}
#endif

#endif /* PD_H */
