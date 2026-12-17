/* pd.c -- MQP Pinmaster device-database lookup library.
 * See pd.h for the API and ../PD_FORMATS.md for the formats. */
#include <ctype.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "pd.h"

/* ------------------------------------------------------------------ */
/* small helpers */

static unsigned rd16le(const uint8_t *p) { return p[0] | (p[1] << 8); }
static uint32_t rd32le(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static unsigned rd16be(const uint8_t *p) { return (p[0] << 8) | p[1]; }
static uint32_t rd32be(const uint8_t *p)
{
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8) | (uint32_t)p[3];
}

static const pd_blob_t NO_BLOB = { NULL, 0 };

static char g_err[256];

static void set_err(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(g_err, sizeof g_err, fmt, ap);
    va_end(ap);
}

static uint8_t *read_file(const char *path, size_t *len)
{
    FILE *f = fopen(path, "rb");
    long n;
    uint8_t *buf;
    if (!f)
        return NULL;
    if (fseek(f, 0, SEEK_END) != 0 || (n = ftell(f)) < 0 ||
        fseek(f, 0, SEEK_SET) != 0) {
        fclose(f);
        return NULL;
    }
    buf = malloc(n ? (size_t)n : 1);
    if (!buf) {
        fclose(f);
        return NULL;
    }
    if (fread(buf, 1, (size_t)n, f) != (size_t)n) {
        free(buf);
        fclose(f);
        return NULL;
    }
    fclose(f);
    *len = (size_t)n;
    return buf;
}

/* try "<dir>/<name>" and a case-flipped fallback */
static uint8_t *load(const char *dir, const char *name, size_t *len)
{
    char path[512];
    snprintf(path, sizeof path, "%s/%s", dir, name);
    uint8_t *d = read_file(path, len);
    if (!d) {
        char alt[64];
        size_t i;
        snprintf(alt, sizeof alt, "%s", name);
        for (i = 0; alt[i]; i++)
            alt[i] = (char)(isupper((unsigned char)alt[i]) ? tolower((unsigned char)alt[i])
                                                           : toupper((unsigned char)alt[i]));
        snprintf(path, sizeof path, "%s/%s", dir, alt);
        d = read_file(path, len);
    }
    return d;
}

/* ------------------------------------------------------------------ */
/* context */

typedef struct {
    uint8_t *data;
    size_t len;
} pdbuf_t;

struct pd_ctx {
    pdbuf_t pdd, r, x, e, t[5];
    int dos;                    /* 1 = PD4DEVS.DAT + PD4TYPES.DAT database */
    pdbuf_t devs, types;
    pd_device_t *devs_arr;
    char *names;                /* ndevs * 25 NUL-terminated name slots */
    int ndevs;
};

const char *pd_error(const pd_ctx *ctx)
{
    (void)ctx;
    return g_err;
}

void pd_close(pd_ctx *ctx)
{
    if (!ctx)
        return;
    free(ctx->pdd.data);
    free(ctx->r.data);
    free(ctx->x.data);
    free(ctx->e.data);
    for (int i = 0; i < 5; i++)
        free(ctx->t[i].data);
    free(ctx->devs.data);
    free(ctx->types.data);
    free(ctx->devs_arr);
    free(ctx->names);
    free(ctx);
}

/* ------------------------------------------------------------------ */
/* device parsing */

static long bcd_decode(unsigned v)
{
    unsigned m = 0, i;
    for (i = 0; i < 4; i++) {
        unsigned d = (v >> (4 * (3 - i))) & 0xf;   /* high nibble first */
        if (d > 9)
            return -1;
        m = m * 10 + d;
    }
    return (long)m;
}

static void parse_windows_device(pd_ctx *ctx, int i)
{
    const uint8_t *r = ctx->pdd.data + 0x80 + 128u * i;
    pd_device_t *d = &ctx->devs_arr[i];
    long a;

    d->recno = (unsigned)i + 1;
    d->record = r;
    d->pd4x_id = rd16be(r + 0);
    d->pd4r_id = rd16be(r + 2);
    d->family = r[4];
    d->variant = r[5];
    d->dev_class = r[6];
    d->base = rd32be(r + 7);
    d->pd4t_id = r[17];
    d->pd4e_id = r[18];
    a = bcd_decode(rd16be(r + 32));
    d->algo = a < 0 ? rd16be(r + 32) : (unsigned)a;
    d->type_no = rd16be(r + 34);
    d->size = rd32be(r + 36);
    d->width = r[40];
    d->vpp = rd16be(r + 50);
    d->vcc = rd16be(r + 52);
    d->v3 = rd16be(r + 54);
    d->max_pulses = r[56];
    d->pulse_us = rd16be(r + 57);
    d->overpulse_us = rd16be(r + 59);
    d->vendor = r[64];
    d->pins = rd16le(r + 90);
    d->package = r[98];
    d->ht_key = rd16le(r + 100);
    d->rd_stream_len = rd32be(r + 20);
    d->wr_stream_len = rd32be(r + 24);
    d->preferred = r[102] & 1;
    d->category = r[104];
    d->signature = rd32le(r + 108);
    d->reg_level = rd16le(r + 112);
    d->adapter = rd16le(r + 114);
}

/* PD4DEVS record i (1-based, record 0 is the changelog) joined with the
 * PD4TYPES record selected by the BCD algorithm number. */
static const uint8_t *find_type_rec(const pd_ctx *ctx, unsigned algo_pattern)
{
    int j, n = (int)(ctx->types.len / 64);
    for (j = 1; j < n; j++)
        if (rd16be(ctx->types.data + 64u * j + 0x20) == algo_pattern)
            return ctx->types.data + 64u * j;
    return NULL;
}

static void parse_dos_device(pd_ctx *ctx, int i)
{
    const uint8_t *d = ctx->devs.data + 64u * i;
    const uint8_t *t = find_type_rec(ctx, rd16le(d + 0x20));
    pd_device_t *dv = &ctx->devs_arr[i - 1];
    long a;

    dv->recno = (unsigned)i;
    dv->record = d;
    if (t) {
        dv->pd4x_id = rd16be(t + 0x00);
        dv->pd4r_id = rd16be(t + 0x02);
        dv->pd4t_id = t[0x11];
        dv->pd4e_id = t[0x12];
        dv->base = rd32be(t + 0x07);
        dv->type_no = rd16be(t + 0x22);
        dv->size = rd32be(t + 0x24);
        dv->width = t[0x28];
        dv->vpp = rd16be(t + 0x32);
        dv->vcc = rd16be(t + 0x34);
        dv->v3 = rd16be(t + 0x36);
        dv->max_pulses = t[0x38];
        dv->pulse_us = rd16be(t + 0x39);
        dv->overpulse_us = rd16be(t + 0x3b);
    }
    a = bcd_decode(rd16le(d + 0x20));
    dv->algo = a < 0 ? rd16le(d + 0x20) : (unsigned)a;
    dv->vendor = d[0x00];
    dv->pins = rd16le(d + 0x1a);
    dv->package = d[0x22];
    dv->ht_key = rd16le(d + 0x24);
    dv->preferred = rd16le(d + 0x26) & 1;
    dv->category = d[0x28];
    dv->signature = rd32le(d + 0x2c);
    dv->reg_level = rd16le(d + 0x30);
    dv->adapter = rd16le(d + 0x32);
}

/* copy the (possibly unterminated / separator-using) name field */
static void copy_name(char *dst, const uint8_t *field)
{
    int i;
    for (i = 0; i < 24 && field[i]; i++)
        dst[i] = (char)field[i];
    dst[i] = '\0';
}

/* ------------------------------------------------------------------ */
/* open */

pd_ctx *pd_open(const char *dir)
{
    pd_ctx *ctx = calloc(1, sizeof *ctx);
    int i, n;

    if (!ctx) {
        set_err("out of memory");
        return NULL;
    }

    ctx->pdd.data = load(dir, "pdd.bin", &ctx->pdd.len);
    if (ctx->pdd.data) {
        if (ctx->pdd.len < 0x80 || (ctx->pdd.len - 0x80) % 128) {
            set_err("%s/pdd.bin: bad size (%zu)", dir, ctx->pdd.len);
            pd_close(ctx);
            return NULL;
        }
        n = (int)((ctx->pdd.len - 0x80) / 128);
        ctx->ndevs = n;
    } else {
        ctx->devs.data = load(dir, "PD4DEVS.DAT", &ctx->devs.len);
        ctx->types.data = load(dir, "PD4TYPES.DAT", &ctx->types.len);
        if (!ctx->devs.data || !ctx->types.data ||
            ctx->devs.len % 64 || ctx->types.len % 64) {
            set_err("%s: no usable database (need pdd.bin, or PD4DEVS.DAT "
                    "and PD4TYPES.DAT)", dir);
            pd_close(ctx);
            return NULL;
        }
        ctx->dos = 1;
        n = (int)(ctx->devs.len / 64) - 1;      /* record 0 = changelog */
        ctx->ndevs = n;
    }

    ctx->devs_arr = calloc((size_t)n, sizeof *ctx->devs_arr);
    ctx->names = calloc((size_t)n, 25);
    if (!ctx->devs_arr || !ctx->names) {
        set_err("out of memory");
        pd_close(ctx);
        return NULL;
    }

    for (i = 0; i < n; i++) {
        if (ctx->dos)
            parse_dos_device(ctx, i + 1);
        else
            parse_windows_device(ctx, i);
        ctx->devs_arr[i].name = ctx->names + 25u * i;
        copy_name((char *)ctx->devs_arr[i].name,
                  ctx->devs_arr[i].record + (ctx->dos ? 2 : 66));
    }

    /* optional containers */
    ctx->r.data = load(dir, "PD4R.BIN", &ctx->r.len);
    ctx->x.data = load(dir, "PD4X.BIN", &ctx->x.len);
    ctx->e.data = load(dir, "PD4E.BIN", &ctx->e.len);
    for (i = 0; i < 5; i++) {
        char nm[16];
        snprintf(nm, sizeof nm, "PD4T%d.BIN", i + 1);
        ctx->t[i].data = load(dir, nm, &ctx->t[i].len);
    }
    return ctx;
}

/* ------------------------------------------------------------------ */
/* lookup */

int pd_device_count(const pd_ctx *ctx)
{
    return ctx ? ctx->ndevs : 0;
}

int pd_is_dos(const pd_ctx *ctx)
{
    return ctx ? ctx->dos : 0;
}

int pd_device_at(const pd_ctx *ctx, unsigned recno, pd_device_t *out)
{
    if (!ctx || !out || recno == 0 || (int)recno > ctx->ndevs)
        return -1;
    *out = ctx->devs_arr[recno - 1];
    return 0;
}

static int lc(unsigned c)
{
    return c >= 'A' && c <= 'Z' ? c - 'A' + 'a' : c;
}

static int name_match(const char *a, const char *b)
{
    while (*a && *b) {
        unsigned ca = (unsigned char)*a++, cb = (unsigned char)*b++;
        if (ca == 0xfa) ca = ' ';     /* MQP's space look-alike */
        if (cb == 0xfa) cb = ' ';
        if (lc(ca) != lc(cb))
            return 0;
    }
    return *a == *b;
}

int pd_find_devices(const pd_ctx *ctx, const char *name,
                    pd_device_t *out, int max_out)
{
    int i, hits = 0;
    if (!ctx || !name)
        return -1;
    for (i = 0; i < ctx->ndevs; i++) {
        if (name_match(ctx->devs_arr[i].name, name)) {
            if (out && hits < max_out)
                out[hits] = ctx->devs_arr[i];
            hits++;
        }
    }
    return hits;
}

int pd_find_by_ht(const pd_ctx *ctx, unsigned ht_key,
                  pd_device_t *out, int max_out)
{
    int i, hits = 0;
    if (!ctx)
        return -1;
    for (i = 0; i < ctx->ndevs; i++) {
        if (ctx->devs_arr[i].ht_key == ht_key) {
            if (out && hits < max_out)
                out[hits] = ctx->devs_arr[i];
            hits++;
        }
    }
    return hits;
}

/* ------------------------------------------------------------------ */
/* containers */

/* (start,size) pair container (PD4R / PD4X): entry id at 8*id */
static pd_blob_t pair_get(const pdbuf_t *f, unsigned id)
{
    uint32_t start, size;
    if (!f->data || id == 0 || id > f->data[2])
        return NO_BLOB;
    start = rd32le(f->data + 8u * id);
    size = rd32le(f->data + 8u * id + 4);
    if (start == 0xffffffffu || size == 0 || size == 0xffffffffu ||
        (size_t)start + size > f->len)
        return NO_BLOB;
    return (pd_blob_t){ f->data + start, size };
}

pd_blob_t pd_get_plugin(const pd_ctx *ctx, unsigned id)
{
    return ctx ? pair_get(&ctx->r, id) : NO_BLOB;
}

pd_blob_t pd_get_fpga(const pd_ctx *ctx, unsigned id)
{
    return ctx ? pair_get(&ctx->x, id) : NO_BLOB;
}

/* offset-table container: record spans [offset, next distinct offset) */
static pd_blob_t offset_get(const pdbuf_t *f, unsigned id)
{
    unsigned cnt, i;
    uint32_t off, best;
    if (!f->data || id == 0)
        return NO_BLOB;
    cnt = f->data[2];
    if (id > cnt)
        return NO_BLOB;
    off = rd32le(f->data + 4u + 4u * (id - 1));
    if (off == 0xffffffffu || off < 4u + 4u * cnt || (size_t)off >= f->len)
        return NO_BLOB;
    best = (uint32_t)f->len;
    for (i = 0; i < cnt; i++) {
        uint32_t o = rd32le(f->data + 4u + 4u * i);
        if (o != 0xffffffffu && o > off && o < best)
            best = o;
    }
    return (pd_blob_t){ f->data + off, best - off };
}

pd_blob_t pd_get_transform(const pd_ctx *ctx, unsigned id)
{
    int i;
    if (!ctx || id == 0)
        return NO_BLOB;
    /* global id space: first PD4T file whose count covers the id */
    for (i = 0; i < 5; i++) {
        if (ctx->t[i].data && id <= ctx->t[i].data[2])
            return offset_get(&ctx->t[i], id);
    }
    return NO_BLOB;
}

pd_blob_t pd_get_enlarge(const pd_ctx *ctx, unsigned id)
{
    return ctx ? offset_get(&ctx->e, id) : NO_BLOB;
}

/* ------------------------------------------------------------------ */
/* PD4T / PD4E record internals */

int pd_sections(const uint8_t *record, size_t rec_len,
                pd_section_t *out, int max_out)
{
    unsigned n, i;
    if (!record || rec_len < 2)
        return 0;
    n = rd16le(record);
    if ((size_t)2 + 10u * n > rec_len)
        return -1;
    for (i = 0; i < n; i++) {
        const uint8_t *p = record + 2 + 10u * i;
        uint32_t off = rd32le(p + 2), len = rd32le(p + 6);
        if (out && (int)i < max_out && (size_t)off + len <= rec_len) {
            out[i].id = rd16le(p);
            out[i].body = record + off;
            out[i].body_len = len;
        }
    }
    return (int)n;
}

int pd_body_info(const pd_section_t *sec, uint16_t *type, uint32_t *count)
{
    if (!sec || sec->body_len < 6)
        return -1;
    if (type)
        *type = (uint16_t)rd16le(sec->body);
    if (count)
        *count = rd32le(sec->body + 2);
    return 0;
}

int pd_script_tokens(const pd_section_t *sec,
                     pd_script_tok_t *out, int max_out)
{
    size_t p = 0;
    int n = 0;
    if (!sec || !out || max_out <= 0)
        return 0;
    while (p + 6 <= sec->body_len && n < max_out) {
        out[n].op = (uint16_t)rd16le(sec->body + p);
        out[n].arg = rd32le(sec->body + p + 2);
        n++;
        if (out[n - 1].op == 0xffff)
            return n;
        p += 6;
    }
    return n;
}

int pd_map2_entry(const pd_section_t *sec, unsigned src_byte, unsigned bit,
                  uint16_t *entry)
{
    uint32_t n, idx, pos;
    if (!sec || sec->body_len < 6 || rd16le(sec->body) != 2 || bit > 7)
        return -1;
    n = rd32le(sec->body + 2);
    if (src_byte >= n)
        return -1;
    idx = src_byte * 8u + (7u - bit);
    pos = 6u + 2u * idx;
    if ((size_t)pos + 2 > sec->body_len)
        return -1;
    *entry = (uint16_t)rd16le(sec->body + pos);
    return 0;
}

long pd_bcd_cents(unsigned bcd)
{
    return bcd_decode(bcd);
}
/* ------------------------------------------------------------------ */
/* display names, extracted from Pdw.exe's string resources:
 * id 2000+vendor (pdd byte 64), 3000+category (byte 104),
 * 5000+package (byte 98).  The "x types"/"All ..."/"-" entries are
 * the combo-box group headers; code 0 means none/any. */

#include <stddef.h>

struct pd_name { unsigned code; const char *name; };

static const struct pd_name vendor_names[] = {
	{ 0x00, "All Manufacturers" },
	{ 0x01, "AMD" },
	{ 0x02, "Atmel" },
	{ 0x03, "Catalyst" },
	{ 0x04, "EL Arrays" },
	{ 0x05, "Eurotech" },
	{ 0x06, "Exel" },
	{ 0x07, "Fujitsu" },
	{ 0x08, "General Instruments" },
	{ 0x09, "Greenwich Instruments" },
	{ 0x0A, "Hitachi" },
	{ 0x0B, "Intel" },
	{ 0x0C, "Matsushita" },
	{ 0x0D, "Mitsubishi" },
	{ 0x0E, "Mostek" },
	{ 0x0F, "Motorola" },
	{ 0x10, "MQP" },
	{ 0x11, "NEC" },
	{ 0x12, "National Semiconductor" },
	{ 0x13, "OKI Semiconductors" },
	{ 0x14, "Philips" },
	{ 0x15, "Ricoh" },
	{ 0x16, "Rockwell" },
	{ 0x17, "S-MOS" },
	{ 0x18, "Samsung" },
	{ 0x19, "SEEQ Technology" },
	{ 0x1A, "SGS-ATES" },
	{ 0x1B, "Sharp" },
	{ 0x1C, "Siemens" },
	{ 0x1D, "Signetics" },
	{ 0x1E, "SGS Thomson" },
	{ 0x1F, "Thomson" },
	{ 0x20, "TI" },
	{ 0x21, "Toshiba" },
	{ 0x22, "Microchip" },
	{ 0x23, "VLSI" },
	{ 0x24, "Xicor" },
	{ 0x25, "Zilog" },
	{ 0x26, "Hyundai" },
	{ 0x27, "Fujisoku" },
	{ 0x28, "ITT" },
	{ 0x29, "Wafer Scale Integration" },
	{ 0x2A, "Generic" },
	{ 0x2B, "Lattice" },
	{ 0x2C, "Sony" },
	{ 0x2D, "MMI" },
	{ 0x2E, "Miscellaneous Manufacturers" },
	{ 0x2F, "Xilinx, Inc." },
	{ 0x30, "Macronix" },
	{ 0x31, "Cypress" },
	{ 0x32, "PNY" },
	{ 0x33, "SST" },
	{ 0x34, "ISS" },
	{ 0x35, "Altera" },
	{ 0x36, "Panasonic" },
	{ 0x37, "Winbond" },
	{ 0x38, "ICT" },
	{ 0x39, "Temic" },
	{ 0x3A, "BMI" },
	{ 0x3B, "Novomatic" },
	{ 0x3C, "Dallas Semiconductor" },
	{ 0x3D, "Lucent Technologies" },
	{ 0x3E, "Fairchild" },
	{ 0x3F, "Rohm Co Ltd" },
	{ 0x40, "Holtek" },
	{ 0x41, "Mosel Vitelic" },
	{ 0x42, "Eon" },
	{ 0x43, "Ramtron" },
	{ 0x44, "PMC Flash" },
	{ 0x45, "Integrated Circuit Solution Incorporation" },
	{ 0x46, "SyncMOS Technologies Inc" },
	{ 0x47, "Hynix" },
	{ 0x48, "Renesas" },
	{ 0x49, "NexflashTechnologies Inc" },
	{ 0x4A, "Sino Wealth" },
	{ 0x4B, "AMIC Technology Inc" },
	{ 0x4C, "Spansion" },
};

static const struct pd_name category_names[] = {
	{ 0x00, "Any Category" },
	{ 0x10, "EEPROM" },
	{ 0x11, "EEPROM - Parallel" },
	{ 0x12, "EEPROM - Serial" },
	{ 0x20, "Micro" },
	{ 0x21, "Micro - EPROM" },
	{ 0x22, "Micro - ROM" },
	{ 0x23, "Micro - EEPROM" },
	{ 0x24, "Micro - Flash" },
	{ 0x25, "Micro - OTP" },
	{ 0x30, "Emulator" },
	{ 0x40, "Bipolar" },
	{ 0x50, "Flash" },
	{ 0x51, "Flash - SIMM" },
	{ 0x52, "Flash - PCMCIA" },
	{ 0x60, "Logic" },
	{ 0x61, "Logic - PAL" },
	{ 0x62, "Logic - GAL" },
	{ 0x63, "Logic - PLD" },
	{ 0x64, "Logic - EPLD" },
	{ 0x65, "Logic - CMOS PAL" },
	{ 0x66, "Logic - PEEL" },
	{ 0x67, "Logic - EEPLD" },
	{ 0x68, "Logic - Non-Jedec" },
	{ 0x69, "Logic - PLD (OTP)" },
	{ 0x70, "RAM" },
	{ 0x71, "RAM - PCMCIA" },
	{ 0x72, "FRAM - Parallel" },
	{ 0x73, "FRAM - Serial" },
	{ 0x80, "ROM" },
	{ 0x81, "ROM - Special" },
	{ 0x90, "EPROM" },
	{ 0x91, "EPROM - Parallel" },
	{ 0x92, "EPROM - Serial" },
	{ 0x93, "EPROM - OTP" },
	{ 0x94, "EPROM - Latched Address" },
	{ 0x95, "EPROM - Special" },
	{ 0x96, "EPROM - High Speed" },
	{ 0xB0, "Switch" },
	{ 0xF0, "Special" },
};

static const struct pd_name package_names[] = {
	{ 0x00, "-" },
	{ 0x10, "DIP types" },
	{ 0x11, "DIP" },
	{ 0x12, "CERDIP" },
	{ 0x13, "PDIP" },
	{ 0x20, "PLCC, LCC, JLCC" },
	{ 0x21, "PLCC" },
	{ 0x22, "LCC" },
	{ 0x23, "JLCC" },
	{ 0x24, "LAP" },
	{ 0x25, "WSON" },
	{ 0x26, "DFN-S" },
	{ 0x27, "QFN" },
	{ 0x28, "MLP" },
	{ 0x29, "MLF" },
	{ 0x30, "SOIC, SOP, QSOP" },
	{ 0x31, "SOIC" },
	{ 0x32, "SOP" },
	{ 0x33, "QSOP" },
	{ 0x34, "PSOP" },
	{ 0x35, "CSOP" },
	{ 0x36, "MSOP" },
	{ 0x37, "SOJ" },
	{ 0x40, "SSOP, TSSOP" },
	{ 0x41, "SSOP" },
	{ 0x42, "TSSOP" },
	{ 0x50, "SDIP types" },
	{ 0x51, "SDIP" },
	{ 0x60, "TSOP types" },
	{ 0x61, "TSOP" },
	{ 0x62, "VSOP" },
	{ 0x63, "TSOP (rev)" },
	{ 0x70, "QFP types" },
	{ 0x71, "QFP" },
	{ 0x72, "PQFP" },
	{ 0x73, "TQFP" },
	{ 0x74, "MQFP" },
	{ 0x75, "VQFP" },
	{ 0x76, "RQFP" },
	{ 0x77, "HQFP" },
	{ 0x78, "LQFP" },
	{ 0x80, "PGA types" },
	{ 0x81, "PGA" },
	{ 0x90, "BGA types" },
	{ 0x91, "BGA" },
	{ 0x92, "MBGA" },
	{ 0x93, "CSP" },
	{ 0x94, "FBGA" },
	{ 0x95, "TFBGA" },
	{ 0x96, "LGA" },
	{ 0x97, "dBGA" },
	{ 0x98, "LFBGA" },
	{ 0xA0, "JTAG" },
	{ 0xA1, "JTAG/ISP" },
	{ 0xB0, "Modular Types" },
	{ 0xB1, "SIMM" },
	{ 0xB2, "PCMCIA" },
	{ 0xB3, "SPECIAL" },
	{ 0xB4, "CARTRIDGE" },
	{ 0xC0, "MISC types" },
	{ 0xC1, "SOT" },
};

static const char *pd_lookup_name(const struct pd_name *t, size_t n,
				  unsigned code)
{
	size_t i;

	for (i = 0; i < n; i++)
		if (t[i].code == code)
			return t[i].name;
	return NULL;
}

const char *pd_vendor_name(unsigned code)
{
	return pd_lookup_name(vendor_names,
			      sizeof(vendor_names) / sizeof(vendor_names[0]),
			      code);
}

const char *pd_category_name(unsigned code)
{
	return pd_lookup_name(category_names,
			      sizeof(category_names) / sizeof(category_names[0]),
			      code);
}

const char *pd_package_name(unsigned code)
{
	return pd_lookup_name(package_names,
			      sizeof(package_names) / sizeof(package_names[0]),
			      code);
}
