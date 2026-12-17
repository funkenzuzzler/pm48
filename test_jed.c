#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "jed.h"
static int gbit(const uint8_t *b, size_t n) { return (b[n/8] >> (7-n%8)) & 1; }
static void sbit(uint8_t *b, size_t n, int v)
{ if (v) b[n/8] |= 0x80 >> n%8; else b[n/8] &= ~(0x80 >> n%8); }
int main(int argc, char **argv)
{
	uint8_t buf[275], back[275];
	size_t qf, n = argc > 1 ? atoi(argv[1]) : 2194;
	int sec, i, bad = 0;
	char err[128];
	FILE *f;
	/* pattern: 150 ones, 50 zeros, 100 alternating, rest ones */
	memset(buf, 0, sizeof(buf));
	for (i = 0; i < 150; i++) sbit(buf, i, 1);
	for (i = 200; i < 300; i++) sbit(buf, i, (i - 200) & 1);
	for (i = 300; i < (int)n; i++) sbit(buf, i, 1);
	f = fopen("/tmp/pat.jed", "w");
	jed_write(f, buf, n, 0);
	fclose(f);
	memset(back, 0, sizeof(back));
	f = fopen("/tmp/pat.jed", "r");
	qf = jed_read(f, back, n, &sec, err, sizeof(err));
	fclose(f);
	printf("qf=%zu\n", qf);
	for (i = 0; i < (int)n; i++)
		if (gbit(buf, i) != gbit(back, i)) {
			if (bad < 10) printf("bit %d: wrote %d read %d\n",
					     i, gbit(buf, i), gbit(back, i));
			bad++;
		}
	printf("%d differ of %zu\n", bad, n);
	return bad != 0;
}
