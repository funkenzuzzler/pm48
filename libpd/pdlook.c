/* pdlook.c -- demo CLI for libpd: look up devices by name and dump their
 * algorithm / FPGA / transform / enlarge data.
 *
 * Usage:  pdlook <database-dir> <device-name> [<name> ...]
 *         pdlook <database-dir> --rec <recno>
 *
 * Example:
 *         ./pdlook ../../firmware-pm48/pdwin_extract AT24C01A-S
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "pd.h"

static uint32_t fnv1a(const uint8_t *d, size_t n)
{
    uint32_t h = 2166136261u;
    size_t i;
    for (i = 0; i < n; i++) {
        h ^= d[i];
        h *= 16777619u;
    }
    return h;
}

static void print_volts(const char *what, unsigned bcd)
{
    long c = pd_bcd_cents(bcd);
    if (c > 0)
        printf("%s %ld.%02ld V", what, c / 100, c % 100);
    else
        printf("%s -", what);
}

static const char *script_op_name(unsigned op)
{
    switch (op) {
    case 0x0000: return "NOP";
    case 0x0001: return "IF_OPERATION";
    case 0x0002: return "IF_FUSE";
    case 0x0003: return "ELSE";
    case 0x0004: return "ENDIF";
    case 0x0005: return "SET_T";
    case 0x0006: return "ERROR";
    case 0x0007: return "SET_MISC";
    case 0x0008: return "IF_CLASS";
    case 0x0009: return "IF_FILE_FUSES";
    case 0x000a: return "IF_FILE_FUSES_B";
    case 0x000b: return "SET_PROG_LEN";
    case 0x000c: return "SET_READ_LEN";
    case 0x000d: return "IF_OP_PROG_VERIFY";
    case 0xffff: return "END";
    default:     return "?";
    }
}

static void print_transform(unsigned id, pd_blob_t rec)
{
    pd_section_t secs[8];
    int n, i;
    if (!rec.len) {
        printf("    pd4t transform: -\n");
        return;
    }
    printf("    pd4t transform: id %u, %zu bytes, fnv1a %08x\n",
           id, rec.len, fnv1a(rec.data, rec.len));
    n = pd_sections(rec.data, rec.len, secs, 8);
    for (i = 0; i < n && i < 8; i++) {
        uint16_t type;
        uint32_t cnt;
        printf("      section %u: %zu bytes", secs[i].id, secs[i].body_len);
        if (pd_body_info(&secs[i], &type, &cnt) == 0)
            printf(" (type %u, n %u)", type, cnt);
        printf("\n");
        if (secs[i].id == 4) {
            pd_script_tok_t toks[64];
            int m = pd_script_tokens(&secs[i], toks, 64), j;
            for (j = 0; j < m; j++)
                printf("        %-18s %u\n",
                       script_op_name(toks[j].op), toks[j].arg);
        }
    }
}

static void print_device(const pd_ctx *pd, const pd_device_t *d)
{
    pd_blob_t b;

    printf("  record %u: %s%s  algo %u\n", d->recno, d->name,
           d->preferred ? "  [preferred]" : "", d->algo);
    printf("    ids: pd4r %u, pd4x %u, pd4t %u, pd4e %u\n",
           d->pd4r_id, d->pd4x_id, d->pd4t_id, d->pd4e_id);
    printf("    size %u bytes, width %u bit, ", d->size, d->width);
    print_volts("Vpp", d->vpp);
    printf(", ");
    print_volts("Vcc", d->vcc);
    printf("\n    pulses: %u x %u us (over-program %u us)\n",
           d->max_pulses, d->pulse_us, d->overpulse_us);
    printf("    HT key 0x%04x, adapter 0x%04x%s, vendor 0x%02x, pins %u, "
           "package 0x%02x, signature 0x%08x\n",
           d->ht_key, d->adapter,
           d->adapter == 0x270b ? " (JTAG/ISP)" : "",
           d->vendor, d->pins, d->package, d->signature);

    b = pd_get_plugin(pd, d->pd4r_id);
    if (b.len)
        printf("    pd4r plug-in : id %u, %zu bytes (Z180 code, load 0x1000), "
               "fnv1a %08x\n", d->pd4r_id, b.len, fnv1a(b.data, b.len));
    else
        printf("    pd4r plug-in : -\n");
    b = pd_get_fpga(pd, d->pd4x_id);
    if (b.len)
        printf("    pd4x fpga    : id %u, %zu bytes (XC3130A bitstream), "
               "fnv1a %08x\n", d->pd4x_id, b.len, fnv1a(b.data, b.len));
    else
        printf("    pd4x fpga    : -\n");
    print_transform(d->pd4t_id, pd_get_transform(pd, d->pd4t_id));
    b = pd_get_enlarge(pd, d->pd4e_id);
    if (b.len)
        printf("    pd4e enlarge : id %u, %zu bytes, fnv1a %08x\n",
               d->pd4e_id, b.len, fnv1a(b.data, b.len));
    else
        printf("    pd4e enlarge : -\n");
}

int main(int argc, char **argv)
{
    pd_ctx *pd;
    int argi;

    if (argc < 3) {
        fprintf(stderr, "usage: %s <database-dir> <device-name|--rec N> [...]\n",
                argv[0]);
        return 2;
    }
    pd = pd_open(argv[1]);
    if (!pd) {
        fprintf(stderr, "pd_open: %s\n", pd_error(NULL));
        return 1;
    }
    printf("%s: %d devices (%s database)\n", argv[1], pd_device_count(pd),
           pd_is_dos(pd) ? "DOS PD4DEVS+PD4TYPES" : "pdd.bin");

    for (argi = 2; argi < argc; argi++) {
        pd_device_t dev[16];
        int n, i;
        if (!strcmp(argv[argi], "--rec")) {
            if (++argi >= argc)
                break;
            if (pd_device_at(pd, (unsigned)strtoul(argv[argi], NULL, 0), dev) == 0) {
                printf("-- record %s:\n", argv[argi]);
                print_device(pd, dev);
            } else {
                printf("-- record %s: out of range\n", argv[argi]);
            }
            continue;
        }
        n = pd_find_devices(pd, argv[argi], dev, 16);
        printf("%s: %d record(s)\n", argv[argi], n);
        for (i = 0; i < n && i < 16; i++)
            print_device(pd, &dev[i]);
        if (n == 0)
            printf("  (no match; names are case-insensitive, 0xFA counts "
                   "as a space)\n");
    }
    pd_close(pd);
    return 0;
}
