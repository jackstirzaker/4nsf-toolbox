/* tomtom.c: see tomtom.h. An incident is a line in the direction it applies
 * to: it is on the route where its points lie on the route and run the same
 * way, which leaves out crossing roads and the other carriageway. */
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "tomtom.h"

#define PI 3.14159265358979323846
#define CELL 0.002                  /* degrees: the grid that rules out far incidents cheaply */
#define BITS 65536

static void copy(char *dst, int n, const char *src)
{
    snprintf(dst, n, "%s", src ? src : "");
}

int tt_parse(char *text, tt_t *out, int max)
{
    jarena *arena;
    jv *root = json_parse(text, &arena), *list;
    int n = 0;
    if (!root) return -1;
    list = j_get(root, "incidents");
    if (!list) { json_free(arena); return -1; }
    for (jv *e = list->u.child; e && n < max; e = e->next) {
        jv *pr = j_get(e, "properties"), *geo = j_get(e, "geometry"), *co = j_get(geo, "coordinates");
        int cat = (int) j_num(j_get(pr, "iconCategory"), 0), len = j_len(co), k = 0, i = 0;
        tt_t *t = &out[n];
        const char *what;
        switch (cat) {                          /* lane closures and road works are left out */
        case 1: what = "accident"; break;
        case 3: what = "hazard"; break;
        case 6: what = "traffic jam"; break;
        case 8: what = "road closed"; break;
        case 11: what = "flooding"; break;
        case 14: what = "broken-down vehicle"; break;
        default: continue;
        }
        if (len < 1) continue;
        memset(t, 0, sizeof *t);
        t->type = cat == 8 ? 7 : cat == 6 ? 4 : 5;
        copy(t->what, sizeof t->what, what);
        copy(t->road, sizeof t->road, j_str(j_idx(j_get(pr, "roadNumbers"), 0), ""));
        snprintf(t->where, sizeof t->where, "%s to %s", j_str(j_get(pr, "from"), "?"), j_str(j_get(pr, "to"), "?"));
        t->delay_s = (int) j_num(j_get(pr, "delay"), 0);
        t->length_m = (int) j_num(j_get(pr, "length"), 0);
        /* a point geometry is one pair, a line a list of pairs; long lines are thinned */
        if (j_str(j_get(geo, "type"), "")[0] == 'P') {
            t->lon[0] = (float) j_num(j_idx(co, 0), 0); t->lat[0] = (float) j_num(j_idx(co, 1), 0);
            k = 1;
        } else {
            int want = len < TT_PTS ? len : TT_PTS;
            for (jv *c = co->u.child; c && k < want; c = c->next, i++) {
                if (i != (want > 1 ? (int) ((long long) k * (len - 1) / (want - 1)) : 0)) continue;
                t->lon[k] = (float) j_num(j_idx(c, 0), 0); t->lat[k] = (float) j_num(j_idx(c, 1), 0);
                k++;
            }
        }
        t->n = k;
        if (k) n++;
    }
    json_free(arena);
    return n;
}

static unsigned cell(int x, int y) { return ((unsigned) x * 73856093u ^ (unsigned) y * 19349663u) % BITS; }

static void mark(unsigned char *map, double lat, double lon)
{
    unsigned h = cell((int) floor(lon / CELL), (int) floor(lat / CELL));
    map[h >> 3] |= (unsigned char) (1 << (h & 7));
}

static int near_route(const unsigned char *map, double lat, double lon)
{
    int x = (int) floor(lon / CELL), y = (int) floor(lat / CELL);
    for (int dy = -1; dy <= 1; dy++)
        for (int dx = -1; dx <= 1; dx++) {
            unsigned h = cell(x + dx, y + dy);
            if (map[h >> 3] & (1 << (h & 7))) return 1;
        }
    return 0;
}

int tt_on_route(const route_t *r, const tt_t *t, int nt, jam_t *out, int max)
{
    static unsigned char map[BITS / 8];         /* one caller: the window thread */
    int n = 0;
    if (!r || r->npts < 2) return 0;
    memset(map, 0, sizeof map);
    for (int i = 0; i + 1 < r->npts; i++) {
        int steps = 1 + (int) ((r->cum[i + 1] - r->cum[i]) / 100);
        for (int s = 0; s <= steps; s++)
            mark(map, r->lat[i] + (r->lat[i + 1] - r->lat[i]) * s / steps, r->lon[i] + (r->lon[i + 1] - r->lon[i]) * s / steps);
    }
    for (int i = 0; i < nt; i++) {
        const tt_t *e = &t[i];
        float lo = 1e30f, hi = -1e30f;
        int hits = 0;
        for (int k = 0; k + 1 < e->n; k++) {
            double dy = e->lat[k + 1] - e->lat[k], dx = (e->lon[k + 1] - e->lon[k]) * cos(e->lat[k] * PI / 180);
            double len = sqrt(dx * dx + dy * dy) * 111320, way = atan2(dx, dy) * 180 / PI;
            int steps = 1 + (int) (len / 40);
            if (len < 1) continue;
            if (steps > 25) steps = 25;
            for (int s = 0; s <= steps; s++) {
                double lat = e->lat[k] + dy * s / steps, lon = e->lon[k] + (e->lon[k + 1] - e->lon[k]) * s / steps;
                snap_t at;
                double diff;
                if (!near_route(map, lat, lon)) continue;
                memset(&at, 0, sizeof at);
                at.seg = -1;
                route_snap(r, lat, lon, &at);
                if (at.seg < 0 || at.lateral > 20.0f) continue;
                diff = fabs(fmod(at.bearing - way + 900.0, 360.0) - 180.0);
                if (diff > 40) continue;
                hits++;
                if (at.progress < lo) lo = at.progress;
                if (at.progress > hi) hi = at.progress;
            }
        }
        /* a stretch of the route, not a touch at a junction */
        if (hits < 2 || hi - lo < (e->length_m > 0 && e->length_m < 60 ? e->length_m / 2 : 30)) continue;
        {
            jam_t j;
            int at;
            memset(&j, 0, sizeof j);
            j.type = e->type;
            copy(j.road, sizeof j.road, e->road);
            copy(j.what, sizeof j.what, e->what);
            copy(j.where, sizeof j.where, e->where);
            j.lat = e->lat[0]; j.lon = e->lon[0];
            j.from = lo; j.progress = hi;
            j.length_m = e->length_m;
            /* the delay is the whole queue's: count the share the route goes through */
            if (e->delay_s > 0) {
                double share = e->length_m > 0 && hi - lo < e->length_m ? (hi - lo) / e->length_m : 1;
                j.delay_min = (int) (e->delay_s * share / 60 + 0.5);
            }
            for (at = n; at > 0 && out[at - 1].progress > j.progress; at--)
                if (at < max) out[at] = out[at - 1];
            if (at < max) out[at] = j;
            if (n < max) n++;
        }
    }
    return n;
}
