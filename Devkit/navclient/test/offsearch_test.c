/* Host test of the offline search.
 *   offsearch_test index.vfind lat lon "query" ... */
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#define STB_IMAGE_IMPLEMENTATION
#define STBI_NO_STDIO
#define STBI_ONLY_PNG
#include "stb_image.h"
#include "../offsearch.h"

int main(int argc, char **argv)
{
    if (argc < 5) { fprintf(stderr, "usage: %s file lat lon query...\n", argv[0]); return 2; }
    for (int a = 4; a < argc; a++) {
        found_t f[5];
        clock_t t = clock();
        int n = offsearch(argv[1], argv[a], atof(argv[2]), atof(argv[3]), f, 5);
        printf("\"%s\": %d (%.0f ms)\n", argv[a], n, (clock() - t) * 1000.0 / CLOCKS_PER_SEC);
        for (int i = 0; i < n; i++) printf("    %.4f %.4f  %s\n", f[i].lat, f[i].lon, f[i].name);
    }
    return 0;
}
