/* Host test of the offline router: print the answer for one trip.
 *   offroute_test roads.vrt lat1 lon1 lat2 lon2 [heading] > route.json */
#include <stdio.h>
#include <stdlib.h>
#include "../offroute.h"

int main(int argc, char **argv)
{
    char err[128] = "", *json;
    if (argc < 6) { fprintf(stderr, "usage: %s file lat lon lat lon [heading]\n", argv[0]); return 2; }
    json = offroute_json(argv[1], atof(argv[2]), atof(argv[3]), argc > 6 ? atof(argv[6]) : -1,
                         atof(argv[4]), atof(argv[5]), err, sizeof err);
    if (!json) { fprintf(stderr, "%s\n", err); return 1; }
    fprintf(stderr, "%s\n", err);                   /* the time each stage took */
    puts(json);
    free(json);
    return 0;
}
