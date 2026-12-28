/* tomtom: TomTom's traffic incidents (Incident Details, version 5), and which
 * of them lie on a route. Portable: the host test runs the same code. */
#ifndef TOMTOM_H
#define TOMTOM_H
#include "navcore.h"

#define TT_PTS 32
typedef struct {
    int type;                       /* as jam_t: 4 jam, 5 incident, 7 closure */
    char road[12], what[48], where[120];
    int delay_s, length_m, n;
    float lat[TT_PTS], lon[TT_PTS]; /* the stretch, in the direction concerned */
} tt_t;

/* text is modified; returns the count, -1 when the answer is not understood */
int tt_parse(char *text, tt_t *out, int max);
/* those on the route, sorted by distance along it */
int tt_on_route(const route_t *r, const tt_t *t, int nt, jam_t *out, int max);

#endif
