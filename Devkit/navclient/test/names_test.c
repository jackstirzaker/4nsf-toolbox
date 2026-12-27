/* Host test of the street names: list those of the zoom 13 tile at a place.
 *   names_test map.vmap lat lon */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#define STB_IMAGE_IMPLEMENTATION
#define STBI_NO_STDIO
#define STBI_ONLY_PNG
#include "stb_image.h"
#include "../vmap.h"

int main(int argc, char **argv)
{
    const vlabel_t *v;
    double lat, lon;
    int n;
    if (argc < 4 || !vmap_open(argv[1])) { fprintf(stderr, "usage: %s map.vmap lat lon\n", argv[0]); return 2; }
    lat = atof(argv[2]); lon = atof(argv[3]);
    n = vmap_names((uint32_t) ((lon + 180) / 360 * 8192),
                   (uint32_t) ((1 - asinh(tan(lat * M_PI / 180)) / M_PI) / 2 * 8192), &v);
    printf("%d label positions\n", n);
    for (int i = 0; i < n; i++)
        printf("%d %.5f %.5f %s\n", v[i].kind, atan(sinh(M_PI * (1 - 2 * (v[i].wy / 4294967296.0)))) * 180 / M_PI,
               v[i].wx / 4294967296.0 * 360 - 180, v[i].name);
    return 0;
}
