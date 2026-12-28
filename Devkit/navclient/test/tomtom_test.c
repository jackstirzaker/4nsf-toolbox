/* Host test: which incidents of a saved TomTom answer lie on a saved route.
 *   tomtom_test route.json incidents.json */
#include <stdio.h>
#include <stdlib.h>
#include "../tomtom.h"

static char *slurp(const char *path)
{
    FILE *f = fopen(path, "rb");
    long n;
    char *b;
    if (!f) { perror(path); exit(2); }
    fseek(f, 0, SEEK_END); n = ftell(f); fseek(f, 0, SEEK_SET);
    b = calloc(n + 1, 1);
    if (fread(b, 1, n, f) != (size_t) n) exit(2);
    fclose(f);
    return b;
}

int main(int argc, char **argv)
{
    static tt_t t[500];
    jam_t j[8];
    char err[128];
    if (argc < 3) { fprintf(stderr, "usage: %s route.json incidents.json\n", argv[0]); return 2; }
    route_t *r = route_parse(slurp(argv[1]), 6, err, sizeof err);
    if (!r) { printf("%s\n", err); return 1; }
    int nt = tt_parse(slurp(argv[2]), t, 500), n = tt_on_route(r, t, nt, j, 8);
    printf("%d incidents, %d on the %.1f km route\n", nt, n, r->dist / 1000);
    for (int i = 0; i < n; i++)
        printf("  %5.1f to %5.1f km  %s %s +%d min  %s\n", j[i].from / 1000, j[i].progress / 1000, j[i].road, j[i].what, j[i].delay_min, j[i].where);
    return 0;
}
