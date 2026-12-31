/*
 * offroute.c: A* over the road network of a .vrt file (format in mkroute.py),
 * written out as an OSRM v5 answer with polyline6 geometry and steps.
 *
 * The search runs over directed road pieces rather than junctions, so that
 * turning round in the road can be ruled out. Only the squares of the file
 * that are needed are read; away from the two ends only major roads are
 * looked at. Banned turns are kept to (see mkroute.py for which); lanes, ferries and
 * traffic are not known.
 */
#include <math.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "offroute.h"
#ifdef _WIN32
#include <windows.h>
#define NOW() ((unsigned) GetTickCount())
#else
#include <time.h>
#define NOW() ((unsigned) (clock() / (CLOCKS_PER_SEC / 1000)))
#endif

#define PI 3.14159265358979323846
#define SNAP_MAX_M 1000.0
#define TOP_KMH 105.0
enum { FWD = 1, BACK = 2, ROUNDABOUT = 4, LINK = 8 };

typedef struct { int32_t lat, lon; } pt_t;
typedef struct { uint32_t from, to, shape, name, ref, len_dm; uint16_t nshape; uint8_t kmh, flags; } edge_t;

typedef struct {
    char *data;
    uint32_t nnodes, nedges, nshape, nstr;
    const pt_t *node, *shape;
    const edge_t *edge;
    const char *str;
    double coslat;                  /* one for the region: cos() is a library call, and slow */
    uint32_t *first, *out;          /* out[first[n] .. first[n+1]]: directed pieces leaving node n */
} graph_t;

/* a directed piece: edge * 2 + (1 when driven to -> from) */
#define EDGE(d) (&g->edge[(d) >> 1])
#define TAIL(d) (((d) & 1) ? EDGE(d)->to : EDGE(d)->from)
#define HEAD(d) (((d) & 1) ? EDGE(d)->from : EDGE(d)->to)
#define ALLOWED(d) (EDGE(d)->flags & (((d) & 1) ? BACK : FWD))
#define NPTS(d) (EDGE(d)->nshape + 2)

static pt_t point(const graph_t *g, uint32_t d, int i)
{
    const edge_t *e = EDGE(d);
    int k = (d & 1) ? e->nshape + 1 - i : i;
    if (k == 0) return g->node[e->from];
    if (k == e->nshape + 1) return g->node[e->to];
    return g->shape[e->shape + k - 1];
}

typedef struct { uint32_t edge; int seg; pt_t at; } snap_pt;    /* edge * 2 + direction of the record */

static double metres(const graph_t *g, pt_t a, pt_t b)
{
    double dy = (a.lat - b.lat) * 0.11132;
    double dx = (a.lon - b.lon) * 0.11132 * g->coslat;
    return sqrt(dx * dx + dy * dy);
}

static double bearing(pt_t a, pt_t b)
{
    double dy = b.lat - a.lat;
    double dx = (b.lon - a.lon) * cos(a.lat * PI / 180e6);
    double r = atan2(dx, dy) * 180.0 / PI;
    return r < 0 ? r + 360.0 : r;
}

/* -180..180, positive to the right */
static double turn(double before, double after)
{
    double d = fmod(after - before + 540.0, 360.0) - 180.0;
    return d < -180.0 ? d + 360.0 : d;
}

/* direction of travel over the first (or last) 15 m of a piece */
static double leave_bearing(const graph_t *g, uint32_t d)
{
    pt_t a = point(g, d, 0), b = a;
    for (int i = 1; i < NPTS(d); i++) {
        b = point(g, d, i);
        if (metres(g, a, b) > 15.0) break;
    }
    return bearing(a, b);
}

static double arrive_bearing(const graph_t *g, uint32_t d)
{
    pt_t b = point(g, d, NPTS(d) - 1), a = b;
    for (int i = NPTS(d) - 2; i >= 0; i--) {
        a = point(g, d, i);
        if (metres(g, a, b) > 15.0) break;
    }
    return bearing(a, b);
}

/* ---- the road file ---------------------------------------------------------
 * VRT3 (mkroute.py): squares of a grid, loaded as needed and kept while there
 * is room. Layer 0 has all roads, layer 1 the ways between major junctions. */
#define CACHE_BYTES (24u << 20)
#define CACHE_SLOTS 256
#define MAX_STATES 450000u
#define GREED 1.15f                 /* A* leans towards the destination: much less searching */
enum { TWOWAY = 1, REVERSED = 2, ROUND_R = 4, LINK_R = 8, MAJOR = 16, THROUGH = 32 };

typedef struct {
    uint32_t to;
    int32_t tlat, tlon;
    uint32_t shape, name, ref, len_dm;
    uint16_t nshape;
    uint8_t kmh, flags, bout, bin;
    uint16_t pad;
} rec_t;

typedef struct { uint32_t node; uint8_t bin, bout; uint16_t pad; } ban_t;    /* a turn not allowed */

typedef struct {
    int used, layer;
    uint32_t cell, size, nnodes, nrec, nshape, nstr, nban;
    unsigned stamp;
    char *data;
    const uint32_t *id, *first;
    const pt_t *node, *shape;
    const rec_t *rec;
    const ban_t *ban;
    const char *str;
} tile_t;

typedef struct {
    FILE *f;
    struct { uint32_t x0, y0, w, h, cw, ch, index; uint32_t *table; uint16_t *slot; } layer[2];   /* slot: 1 + where a square is cached */
    tile_t tile[CACHE_SLOTS];
    uint32_t bytes, loads;
    unsigned read_ms;
    unsigned stamp;
} road_t;

static void roads_close(road_t *r)
{
    for (int i = 0; i < CACHE_SLOTS; i++) free(r->tile[i].data);
    for (int i = 0; i < 2; i++) { free(r->layer[i].table); free(r->layer[i].slot); }
    if (r->f) fclose(r->f);
    free(r);
}

static road_t *roads_open(const char *file)
{
    road_t *r = calloc(1, sizeof *r);
    unsigned char h[4 + 2 * 28];
    if (!r) return NULL;
    r->f = fopen(file, "rb");
    if (!r->f || fread(h, 1, sizeof h, r->f) != sizeof h || memcmp(h, "VRT3", 4)) goto bad;
    for (int i = 0; i < 2; i++) {
        uint32_t v[7], n;
        memcpy(v, h + 4 + i * 28, sizeof v);
        r->layer[i].x0 = v[0]; r->layer[i].y0 = v[1]; r->layer[i].w = v[2]; r->layer[i].h = v[3];
        r->layer[i].cw = v[4]; r->layer[i].ch = v[5]; r->layer[i].index = v[6];
        n = v[2] * v[3];
        if (!n || n > 4000000 || !v[4] || !v[5] || !(r->layer[i].table = malloc(n * 8)) || !(r->layer[i].slot = calloc(n, 2)) ||
            fseek(r->f, (long) v[6], SEEK_SET) || fread(r->layer[i].table, 8, n, r->f) != n) goto bad;
    }
    return r;
bad:
    roads_close(r);
    return NULL;
}

/* the square of a layer that holds this position; -1 outside the file */
static int64_t cell_at(const road_t *r, int layer, int32_t lat, int32_t lon)
{
    int64_t x = ((int64_t) lon + 180000000) / r->layer[layer].cw - r->layer[layer].x0;
    int64_t y = ((int64_t) lat + 90000000) / r->layer[layer].ch - r->layer[layer].y0;
    if (x < 0 || y < 0 || x >= r->layer[layer].w || y >= r->layer[layer].h) return -1;
    return y * r->layer[layer].w + x;
}

/* The square, from the cache or the file. The pointer holds until the next call. */
static const tile_t *tile_get_road(road_t *r, int layer, int64_t cell)
{
    tile_t *t = NULL, *old;
    uint32_t off, len, h[5];
    if (cell < 0) return NULL;
    off = r->layer[layer].table[cell * 2];
    len = r->layer[layer].table[cell * 2 + 1];
    if (!off || len < 20 || len > 32u << 20) return NULL;
    if (r->layer[layer].slot[cell]) {
        tile_t *c = &r->tile[r->layer[layer].slot[cell] - 1];
        c->stamp = ++r->stamp;
        return c;
    }
    for (;;) {                          /* make room: the longest unused go first */
        old = NULL;
        t = NULL;
        for (int i = 0; i < CACHE_SLOTS; i++) {
            tile_t *c = &r->tile[i];
            if (!c->used) t = c;
            else if (!old || c->stamp < old->stamp) old = c;
        }
        if (old && (!t || r->bytes + len > CACHE_BYTES)) {
            r->bytes -= old->size;
            free(old->data);
            r->layer[old->layer].slot[old->cell] = 0;
            memset(old, 0, sizeof *old);
            continue;
        }
        break;
    }
    t->data = malloc(len);
    {
        unsigned before = NOW();
        if (!t->data || fseek(r->f, (long) off, SEEK_SET) || fread(t->data, 1, len, r->f) != len) goto bad;
        r->read_ms += NOW() - before;
    }
    memcpy(h, t->data, sizeof h);
    t->nnodes = h[0]; t->nrec = h[1]; t->nshape = h[2]; t->nstr = h[3]; t->nban = h[4];
    if (20 + 16.0 * t->nnodes + 4 + 36.0 * t->nrec + 8.0 * t->nshape + 8.0 * t->nban + t->nstr != (double) len) goto bad;
    t->id = (const uint32_t *) (t->data + 20);
    t->node = (const pt_t *) (t->id + t->nnodes);
    t->first = (const uint32_t *) (t->node + t->nnodes);
    t->rec = (const rec_t *) (t->first + t->nnodes + 1);
    t->shape = (const pt_t *) (t->rec + t->nrec);
    t->ban = (const ban_t *) (t->shape + t->nshape);
    t->str = (const char *) (t->ban + t->nban);
    t->used = 1; t->layer = layer; t->cell = (uint32_t) cell; t->size = len; t->stamp = ++r->stamp;
    r->bytes += len;
    r->loads++;
    r->layer[layer].slot[cell] = (uint16_t) (t - r->tile + 1);
    return t;
bad:
    free(t->data);
    memset(t, 0, sizeof *t);
    return NULL;
}

static int find_node(const tile_t *t, uint32_t id)
{
    uint32_t lo = 0, hi = t->nnodes;
    while (lo < hi) {
        uint32_t mid = (lo + hi) / 2;
        if (t->id[mid] < id) lo = mid + 1; else hi = mid;
    }
    return lo < t->nnodes && t->id[lo] == id ? (int) lo : -1;
}

/* may one arriving at this node on bearing bin leave on bearing bout? */
static int banned(const tile_t *t, uint32_t node, uint8_t bin, uint8_t bout)
{
    uint32_t lo = 0, hi = t->nban;
    while (lo < hi) {
        uint32_t mid = (lo + hi) / 2;
        if (t->ban[mid].node < node) lo = mid + 1; else hi = mid;
    }
    for (; lo < t->nban && t->ban[lo].node == node; lo++)
        if (t->ban[lo].bin == bin && t->ban[lo].bout == bout) return 1;
    return 0;
}

static uint32_t node_of_rec(const tile_t *t, uint32_t rec)
{
    uint32_t lo = 0, hi = t->nnodes;                /* the last node whose records start at or before rec */
    while (hi - lo > 1) {
        uint32_t mid = (lo + hi) / 2;
        if (t->first[mid] <= rec) lo = mid; else hi = mid;
    }
    return lo;
}

/* point i (0 .. nshape + 1) of a record, in the direction it is driven */
static pt_t rec_point(const tile_t *t, const rec_t *e, pt_t tail, int i)
{
    pt_t head = { e->tlat, e->tlon };
    if (i == 0) return tail;
    if (i == e->nshape + 1) return head;
    return t->shape[e->shape + ((e->flags & REVERSED) ? e->nshape - i : i - 1)];
}

/* ---- the nearest road ------------------------------------------------------- */
typedef struct {
    int64_t cell;                   /* layer 0 */
    uint32_t rec, from, to, len_dm;
    pt_t from_at, to_at, at;
    int seg, two;
    double along_m, off_m;          /* along: metres from the record's start */
} spot_t;

static int snap(road_t *r, pt_t p, double heading, spot_t *s)
{
    double best = 1e30, coslat = cos(p.lat * PI / 180e6);
    graph_t scale;
    int64_t done[9];
    int32_t reach_lat, reach_lon;                   /* nothing farther off than this can beat the best */
    scale.coslat = coslat;
    reach_lat = (int32_t) (SNAP_MAX_M / 0.11132) + 1;
    reach_lon = (int32_t) (reach_lat / coslat) + 1;
    for (int k = 0; k < 9; k++) {
        int dy = k / 3 - 1, dx = k % 3 - 1;
        int64_t cell = cell_at(r, 0, p.lat + dy * (int32_t) r->layer[0].ch / 8, p.lon + dx * (int32_t) r->layer[0].cw / 8);
        const tile_t *t;
        int seen = 0;
        done[k] = cell;
        for (int i = 0; i < k; i++) if (done[i] == cell) seen = 1;
        if (seen || !(t = tile_get_road(r, 0, cell))) continue;
        for (uint32_t v = 0; v < t->nnodes; v++)
            for (uint32_t i = t->first[v]; i < t->first[v + 1]; i++) {
                const rec_t *e = &t->rec[i];
                pt_t a = t->node[v];
                /* a two-way road is stored from both ends: once is enough */
                if ((e->flags & TWOWAY) && (e->flags & REVERSED)) {
                    int64_t other = cell_at(r, 0, e->tlat, e->tlon);
                    int held = 0;
                    for (int i2 = 0; i2 <= k; i2++) if (done[i2] == other) held = 1;
                    if (held) continue;
                }
                for (int k2 = 0; k2 <= e->nshape; k2++) {
                    pt_t b = rec_point(t, e, t->node[v], k2 + 1), from = a;
                    if ((a.lat - p.lat > reach_lat && b.lat - p.lat > reach_lat) ||
                        (p.lat - a.lat > reach_lat && p.lat - b.lat > reach_lat) ||
                        (a.lon - p.lon > reach_lon && b.lon - p.lon > reach_lon) ||
                        (p.lon - a.lon > reach_lon && p.lon - b.lon > reach_lon)) { a = b; continue; }
                    double ax = (a.lon - p.lon) * coslat, ay = a.lat - p.lat, bx = (b.lon - p.lon) * coslat, by = b.lat - p.lat;
                    double ex = bx - ax, ey = by - ay, l2 = ex * ex + ey * ey, u = 0, off, score;
                    a = b;
                    if (l2 > 1e-9) u = -(ax * ex + ay * ey) / l2;
                    u = u < 0 ? 0 : u > 1 ? 1 : u;
                    off = (ax + u * ex) * (ax + u * ex) + (ay + u * ey) * (ay + u * ey);
                    if (off * 0.11132 * 0.11132 >= best * best) continue;
                    off = sqrt(off) * 0.11132;
                    score = off;
                    if (heading >= 0) {
                        double diff = fabs(turn(heading, bearing(from, b)));
                        if ((e->flags & TWOWAY) && diff > 90) diff = 180 - diff;
                        if (diff > 45) score += 30;
                    }
                    if (score < best) {
                        best = score;
                        reach_lat = (int32_t) (best / 0.11132) + 1;
                        reach_lon = (int32_t) (reach_lat / coslat) + 1;
                        s->cell = cell; s->rec = i; s->from = t->id[v]; s->to = e->to; s->len_dm = e->len_dm;
                        s->from_at = t->node[v]; s->to_at.lat = e->tlat; s->to_at.lon = e->tlon;
                        s->two = e->flags & TWOWAY;
                        s->seg = k2; s->off_m = off; s->along_m = u;
                        s->at.lat = (int32_t) (from.lat + u * (b.lat - from.lat));
                        s->at.lon = (int32_t) (from.lon + u * (b.lon - from.lon));
                    }
                }
            }
    }
    if (best >= 1e30 || s->off_m > SNAP_MAX_M) return 0;
    {
        const tile_t *t = tile_get_road(r, 0, s->cell);
        const rec_t *e;
        double along = 0;
        if (!t) return 0;
        e = &t->rec[s->rec];
        for (int i = 0; i < s->seg; i++) along += metres(&scale, rec_point(t, e, s->from_at, i), rec_point(t, e, s->from_at, i + 1));
        s->along_m = along + s->along_m * metres(&scale, rec_point(t, e, s->from_at, s->seg), rec_point(t, e, s->from_at, s->seg + 1));
    }
    return 1;
}

/* ---- search ---------------------------------------------------------------- */
typedef struct {
    uint32_t cell, rec, from, to, prev, len_dm;
    pt_t from_at, to_at;
    float cost;
    uint8_t layer, done, bin;
} state_t;

typedef struct {
    state_t *s;
    uint32_t n, cap, *hash, mask;
} states_t;

typedef struct { float key; uint32_t d; } item_t;
typedef struct { item_t *v; size_t n, cap; } heap_t;

static int push(heap_t *h, float key, uint32_t d)
{
    size_t i;
    if (h->n == h->cap) {
        size_t cap = h->cap ? h->cap * 2 : 1024;
        item_t *v = realloc(h->v, cap * sizeof *v);
        if (!v) return 0;
        h->v = v; h->cap = cap;
    }
    for (i = h->n++; i && h->v[(i - 1) / 2].key > key; i = (i - 1) / 2) h->v[i] = h->v[(i - 1) / 2];
    h->v[i].key = key; h->v[i].d = d;
    return 1;
}

static item_t pop(heap_t *h)
{
    item_t top = h->v[0], last = h->v[--h->n];
    size_t i = 0, c;
    while ((c = 2 * i + 1) < h->n) {
        if (c + 1 < h->n && h->v[c + 1].key < h->v[c].key) c++;
        if (h->v[c].key >= last.key) break;
        h->v[i] = h->v[c];
        i = c;
    }
    h->v[i] = last;
    return top;
}

/* the state of (layer, square, record), made if new; NULL when full */
static state_t *state_of(states_t *st, int layer, uint32_t cell, uint32_t rec)
{
    uint32_t h = (cell * 2654435761u) ^ (rec * 2246822519u) ^ (uint32_t) layer;
    state_t *s;
    if (st->n * 2 >= st->mask) {
        uint32_t size = st->mask ? (st->mask + 1) * 2 : 1u << 14;
        uint32_t *hash = calloc(size, 4);
        state_t *v = realloc(st->s, (size_t) size / 2 * sizeof *v);
        if (v) st->s = v;
        if (!hash || !v) { free(hash); return NULL; }
        free(st->hash);
        st->hash = hash; st->mask = size - 1; st->cap = size / 2;
        for (uint32_t i = 0; i < st->n; i++) {
            uint32_t k = (st->s[i].cell * 2654435761u) ^ (st->s[i].rec * 2246822519u) ^ st->s[i].layer;
            for (k ^= k >> 15; st->hash[k & st->mask]; k++) ;
            st->hash[k & st->mask] = i + 1;
        }
    }
    for (h ^= h >> 15; st->hash[h & st->mask]; h++) {
        s = &st->s[st->hash[h & st->mask] - 1];
        if (s->cell == cell && s->rec == rec && s->layer == layer) return s;
    }
    if (st->n >= MAX_STATES || st->n >= st->cap) return NULL;
    s = &st->s[st->n];
    memset(s, 0, sizeof *s);
    s->cell = cell; s->rec = rec; s->layer = (uint8_t) layer; s->cost = 1e30f; s->prev = UINT32_MAX;
    st->hash[h & st->mask] = ++st->n;
    return s;
}

static void state_set(state_t *s, const tile_t *t, uint32_t node, float cost, uint32_t prev)
{
    const rec_t *e = &t->rec[s->rec];
    s->from = t->id[node]; s->from_at = t->node[node];
    s->to = e->to; s->to_at.lat = e->tlat; s->to_at.lon = e->tlon;
    s->len_dm = e->len_dm; s->bin = e->bin;
    s->cost = cost; s->prev = prev;
}

static int is_spot(const state_t *s, const spot_t *p)
{
    if (s->layer || s->len_dm != p->len_dm) return 0;
    if (s->from == p->from && s->to == p->to) return 1;
    return p->two && s->from == p->to && s->to == p->from;
}

static float seconds(int kmh, double m) { return (float) (m * 3.6 / (kmh ? kmh : 5)); }

/* The states of a route from a to b, in order. All roads are used within
 * all_m of either end, through roads within near_m, only major ones farther
 * out: without that a city is searched street by street. Returns the count. */
static int search(road_t *r, const spot_t *a, const spot_t *b, double heading, double all_m, double near_m,
                  states_t *st, uint32_t **path)
{
    heap_t h = { 0 };
    uint32_t goal = UINT32_MAX, goal_prev = UINT32_MAX;
    state_t goal_state, *s;
    float best_goal = 1e30f;
    graph_t scale;
    const tile_t *t;
    int n = 0;
    scale.coslat = cos((a->at.lat + (double) b->at.lat) * PI / 360e6);
    st->n = 0;
    if (st->hash) memset(st->hash, 0, ((size_t) st->mask + 1) * 4);
    *path = NULL;
    memset(&goal_state, 0, sizeof goal_state);

    /* leave the starting road in either direction it allows */
    for (int dir = 0; dir < 2; dir++) {
        uint32_t cell = (uint32_t) a->cell, rec = a->rec, v = 0;
        double len = a->len_dm / 10.0, left = dir ? a->along_m : len - a->along_m;
        float c;
        if (dir) {                  /* the record the other way, leaving the other end */
            int found = 0, k;
            int64_t tc = cell_at(r, 0, a->to_at.lat, a->to_at.lon);
            if (!a->two || !(t = tile_get_road(r, 0, tc)) || (k = find_node(t, a->to)) < 0) continue;
            for (uint32_t i = t->first[k]; i < t->first[k + 1] && !found; i++)
                if (t->rec[i].to == a->from && t->rec[i].len_dm == a->len_dm) { rec = i; found = 1; }
            if (!found) continue;
            cell = (uint32_t) tc; v = (uint32_t) k;
        } else {
            if (!(t = tile_get_road(r, 0, cell))) continue;
            v = node_of_rec(t, rec);
        }
        c = seconds(t->rec[rec].kmh, left);
        if (heading >= 0) {
            int seg = dir ? t->rec[rec].nshape - a->seg : a->seg;
            pt_t p = rec_point(t, &t->rec[rec], t->node[v], seg), q = rec_point(t, &t->rec[rec], t->node[v], seg + 1);
            if (fabs(turn(heading, bearing(p, q))) > 100) c += 60;          /* would mean turning round */
        }
        if (!(s = state_of(st, 0, cell, rec))) goto out;
        state_set(s, t, v, c, UINT32_MAX);
        if (is_spot(s, b)) {                                                /* destination just ahead */
            double at = s->from == b->from ? b->along_m : len - b->along_m;
            double from = dir ? len - a->along_m : a->along_m;
            float direct = seconds(t->rec[rec].kmh, at - from) + (c - seconds(t->rec[rec].kmh, left));
            if (at >= from && direct < best_goal) { best_goal = direct; goal_state = *s; goal = 0; goal_prev = UINT32_MAX; }
        }
        if (!push(&h, c, (uint32_t) (s - st->s))) goto out;
    }

    while (h.n) {
        item_t it = pop(&h);
        uint32_t here = it.d, id, v_from, dbg_first, dbg_last;
        int layer, far_out, k = -1;
        pt_t vat;
        float cost;
        uint8_t bin, need;
        if (st->s[here].done) continue;
        if (it.key >= best_goal) break;
        st->s[here].done = 1;
        id = st->s[here].to; vat = st->s[here].to_at; v_from = st->s[here].from; cost = st->s[here].cost; bin = st->s[here].bin;
        {
            double da = metres(&scale, vat, a->at), db = metres(&scale, vat, b->at), d = da < db ? da : db;
            far_out = d > near_m;
            need = far_out ? MAJOR : d > all_m ? THROUGH : 0;
        }
        t = NULL;
        layer = 0;
        if (far_out) {
            t = tile_get_road(r, 1, cell_at(r, 1, vat.lat, vat.lon));
            if (t && (k = find_node(t, id)) >= 0) layer = 1;
        }
        if (!layer) {
            t = tile_get_road(r, 0, cell_at(r, 0, vat.lat, vat.lon));
            if (!t || (k = find_node(t, id)) < 0) continue;
        }
        dbg_first = t->first[k]; dbg_last = t->first[k + 1];
        for (uint32_t i = dbg_first; i < dbg_last; i++) {
            const rec_t *e = &t->rec[i];
            float c = cost, est;
            state_t probe;
            if (e->to == v_from && dbg_last - dbg_first > 1) continue;       /* turn round only at a dead end */
            if (need && !layer && !(e->flags & need)) continue;
            if (t->nban && banned(t, id, bin, e->bout)) continue;
            if (dbg_last - dbg_first > 2) {
                int d = abs((int8_t) (e->bout - bin));                       /* 128 = back the way we came */
                c += d > 99 ? 40.0f : d > 32 ? 6.0f : 1.0f;
            }
            probe.layer = (uint8_t) layer; probe.len_dm = e->len_dm; probe.from = id; probe.to = e->to;
            if (is_spot(&probe, b)) {
                double len = e->len_dm / 10.0, at = id == b->from ? b->along_m : len - b->along_m;
                float total = c + seconds(e->kmh, at);
                if (total < best_goal) {
                    best_goal = total;
                    goal_state = probe; goal_state.cell = t->cell; goal_state.rec = i;
                    goal_state.from_at = t->node[k]; goal_state.to_at.lat = e->tlat; goal_state.to_at.lon = e->tlon;
                    goal_prev = here; goal = 0;
                }
            }
            c += seconds(e->kmh, e->len_dm / 10.0);
            if (!(s = state_of(st, layer, t->cell, i))) goto out;
            if (s->done || c >= s->cost) continue;
            state_set(s, t, (uint32_t) k, c, here);
            est = (float) (metres(&scale, s->to_at, b->at) * 3.6 / TOP_KMH) * GREED;
            if (!push(&h, c + est, (uint32_t) (s - st->s))) goto out;
        }
    }
    if (goal == UINT32_MAX) goto out;
    n = 1;
    for (uint32_t i = goal_prev; i != UINT32_MAX; i = st->s[i].prev) n++;
    *path = malloc(n * sizeof **path);
    if (!*path || st->n >= st->cap || !(s = &st->s[st->n])) { free(*path); *path = NULL; n = 0; goto out; }
    *s = goal_state;                /* one past the last state: the final road, up to the destination */
    s->prev = goal_prev;
    {
        int k = n;
        (*path)[--k] = st->n;
        for (uint32_t i = goal_prev; i != UINT32_MAX && k; i = st->s[i].prev) (*path)[--k] = i;
    }
out:
    free(h.v);
    return n;
}

/* ---- the roads along the way ------------------------------------------------
 * The route's records and every road leaving its junctions, as a small graph
 * in memory: what the turn instructions are worked out from. */
typedef struct {
    graph_t g;
    pt_t *node, *shape;
    edge_t *edge;
    char *str;
    uint32_t *id, *path, *id_hash, *edge_hash;
    uint32_t nnodes, nedges, nshape, nstr, npath, cap_n, cap_e, cap_s, cap_t, cap_p;
    int failed;
} near_t;

#define HASHED (1u << 17)

static void *grow(void *p, uint32_t *cap, uint32_t need, size_t size, int *failed)
{
    if (need <= *cap) return p;
    uint32_t c = need * 2 + 256;
    void *v = realloc(p, (size_t) c * size);
    if (!v) { *failed = 1; return p; }
    *cap = c;
    return v;
}

static uint32_t local_node(near_t *m, uint32_t id, pt_t at)
{
    uint32_t h = id * 2654435761u;
    for (;; h++) {
        uint32_t k = m->id_hash[h & (HASHED - 1)];
        if (!k) break;
        if (m->id[k - 1] == id) return k - 1;
    }
    if (m->nnodes >= HASHED / 2) { m->failed = 1; return 0; }
    {
        uint32_t cap = m->cap_n;
        m->node = grow(m->node, &cap, m->nnodes + 1, sizeof *m->node, &m->failed);
        m->id = grow(m->id, &m->cap_n, m->nnodes + 1, sizeof *m->id, &m->failed);
    }
    if (m->failed) return 0;
    m->id[m->nnodes] = id;
    m->node[m->nnodes] = at;
    m->id_hash[h & (HASHED - 1)] = m->nnodes + 1;
    return m->nnodes++;
}

static uint32_t local_string(near_t *m, const tile_t *t, uint32_t off)
{
    const char *s = off < t->nstr ? t->str + off : "";
    uint32_t len = (uint32_t) strlen(s);
    if (!len) return 0;
    for (uint32_t i = 1; i < m->nstr; i += (uint32_t) strlen(m->str + i) + 1)   /* a route has few names */
        if (!strcmp(m->str + i, s)) return i;
    m->str = grow(m->str, &m->cap_t, m->nstr + len + 1, 1, &m->failed);
    if (m->failed) return 0;
    memcpy(m->str + m->nstr, s, len + 1);
    m->nstr += len + 1;
    return m->nstr - len - 1;
}

/* the record as a directed piece of the small graph (added once for both directions) */
static uint32_t local_edge(near_t *m, const tile_t *t, const rec_t *e, uint32_t from, uint32_t to)
{
    uint32_t lo = from < to ? from : to, hi = from < to ? to : from;
    uint32_t h = (lo * 2654435761u) ^ (hi * 2246822519u) ^ e->len_dm;
    edge_t *x;
    pt_t tail;
    for (;; h++) {
        uint32_t k = m->edge_hash[h & (HASHED - 1)];
        if (!k) break;
        x = &m->edge[k - 1];
        if (x->len_dm != e->len_dm) continue;
        if (x->from == from && x->to == to) return (k - 1) * 2;
        if ((e->flags & TWOWAY) && x->from == to && x->to == from) return (k - 1) * 2 + 1;
    }
    if (m->nedges >= HASHED / 2) { m->failed = 1; return 0; }
    m->edge = grow(m->edge, &m->cap_e, m->nedges + 1, sizeof *m->edge, &m->failed);
    m->shape = grow(m->shape, &m->cap_s, m->nshape + e->nshape, sizeof *m->shape, &m->failed);
    if (m->failed) return 0;
    tail = m->node[from];
    x = &m->edge[m->nedges];
    x->from = from; x->to = to; x->shape = m->nshape; x->len_dm = e->len_dm; x->nshape = e->nshape; x->kmh = e->kmh;
    x->name = local_string(m, t, e->name);
    x->ref = local_string(m, t, e->ref);
    x->flags = (uint8_t) (FWD | ((e->flags & TWOWAY) ? BACK : 0) | ((e->flags & ROUND_R) ? ROUNDABOUT : 0) |
                          ((e->flags & LINK_R) ? LINK : 0));
    for (int i = 0; i < e->nshape; i++) m->shape[m->nshape++] = rec_point(t, e, tail, i + 1);
    m->edge_hash[h & (HASHED - 1)] = m->nedges + 1;
    return m->nedges++ * 2;
}

/* Add the node with all the roads leaving it, and the record that goes on
 * along the route (rec, or -1: the only major one not leading back to back_id). */
static int visit(road_t *r, near_t *m, uint32_t id, pt_t at, int rec, uint32_t back_id, uint32_t *next_id, pt_t *next_at)
{
    const tile_t *t = tile_get_road(r, 0, cell_at(r, 0, at.lat, at.lon));
    int k, chosen = -1, others = 0;
    uint32_t from;
    if (!t || (k = find_node(t, id)) < 0) return 0;
    from = local_node(m, id, at);
    for (uint32_t i = t->first[k]; i < t->first[k + 1] && !m->failed; i++) {
        const rec_t *e = &t->rec[i];
        pt_t head = { e->tlat, e->tlon };
        uint32_t d = local_edge(m, t, e, from, local_node(m, e->to, head));
        int take = rec >= 0 ? (int) i == rec : (e->flags & MAJOR) && e->to != back_id;
        if (!take) continue;
        chosen = (int) d;
        others++;
        *next_id = e->to;
        *next_at = head;
    }
    if (chosen < 0 || others != 1 || m->failed) return 0;
    m->path = grow(m->path, &m->cap_p, m->npath + 1, 4, &m->failed);
    if (m->failed) return 0;
    m->path[m->npath++] = (uint32_t) chosen;
    return 1;
}

static void near_free(near_t *m)
{
    free(m->node); free(m->shape); free(m->edge); free(m->str); free(m->id); free(m->path);
    free(m->id_hash); free(m->edge_hash); free(m->g.first); free(m->g.out);
}

static int gather(road_t *r, const states_t *st, const uint32_t *path, int n, near_t *m)
{
    memset(m, 0, sizeof *m);
    m->id_hash = calloc(HASHED, 4);
    m->edge_hash = calloc(HASHED, 4);
    m->str = grow(NULL, &m->cap_t, 1, 1, &m->failed);
    if (!m->id_hash || !m->edge_hash || m->failed) return 0;
    m->str[0] = 0;
    m->nstr = 1;
    for (int i = 0; i < n; i++) {
        const state_t *s = &st->s[path[i]];
        uint32_t id = s->from, prev = UINT32_MAX, next_id = 0;
        pt_t at = s->from_at, next_at = at;
        if (!s->layer) {
            if (!visit(r, m, id, at, (int) s->rec, 0, &next_id, &next_at)) return 0;
            continue;
        }
        {   /* a way of layer 1: follow it through layer 0 */
            const tile_t *t = tile_get_road(r, 1, s->cell);
            int rec, guard = 0;
            if (!t) return 0;
            rec = (int) t->rec[s->rec].shape;
            do {
                if (!visit(r, m, id, at, rec, prev, &next_id, &next_at) || ++guard > 20000) return 0;
                rec = -1;
                prev = id; id = next_id; at = next_at;
            } while (id != s->to);
        }
    }
    {
        graph_t *g = &m->g;
        g->nnodes = m->nnodes; g->nedges = m->nedges; g->nshape = m->nshape; g->nstr = m->nstr;
        g->node = m->node; g->edge = m->edge; g->shape = m->shape; g->str = m->str;
        g->coslat = m->nnodes ? cos(m->node[0].lat * PI / 180e6) : 1;
        g->first = calloc(g->nnodes + 2, 4);
        g->out = malloc(2 * (size_t) g->nedges * 4 + 4);
        if (!g->first || !g->out) return 0;
        for (uint32_t d = 0; d < 2 * g->nedges; d++)
            if (ALLOWED(d)) g->first[TAIL(d) + 2]++;
        for (uint32_t i = 2; i < g->nnodes + 2; i++) g->first[i] += g->first[i - 1];
        for (uint32_t d = 0; d < 2 * g->nedges; d++)
            if (ALLOWED(d)) g->out[g->first[TAIL(d) + 1]++] = d;
    }
    return 1;
}

/* ---- the answer ------------------------------------------------------------ */
typedef struct { char *s; size_t n, cap; int failed; } str_t;

static void add(str_t *s, const char *fmt, ...)
{
    va_list ap;
    int k;
    if (s->failed) return;
    va_start(ap, fmt);
    k = vsnprintf(NULL, 0, fmt, ap);
    va_end(ap);
    if (s->n + k + 1 > s->cap) {
        size_t cap = (s->n + k + 1) * 2 + 1024;
        char *v = realloc(s->s, cap);
        if (!v) { s->failed = 1; return; }
        s->s = v; s->cap = cap;
    }
    va_start(ap, fmt);
    vsnprintf(s->s + s->n, s->cap - s->n, fmt, ap);
    va_end(ap);
    s->n += k;
}

static void add_quoted(str_t *s, const char *t)
{
    add(s, "\"");
    for (; *t; t++) {
        if (*t == '"' || *t == '\\') add(s, "\\%c", *t);
        else if ((unsigned char) *t >= 32) add(s, "%c", *t);
    }
    add(s, "\"");
}

static void poly_value(str_t *s, long v)
{
    unsigned long u = v < 0 ? ~((unsigned long) v << 1) : (unsigned long) v << 1;
    do {
        int c = (int) (u & 0x1f);
        u >>= 5;
        if (u) c |= 0x20;
        c += 63;
        add(s, c == '\\' ? "\\\\" : "%c", c);
    } while (u);
}

typedef struct {
    const char *type, *mod;
    int exit;
    double before, after, at_m, at_s;
    pt_t loc;
    uint32_t road;                  /* directed piece whose name the step carries */
} man_t;

static const char *modifier(double a)
{
    double m = fabs(a);
    if (m < 20) return "straight";
    if (m < 50) return a < 0 ? "slight left" : "slight right";
    if (m < 125) return a < 0 ? "left" : "right";
    if (m < 170) return a < 0 ? "sharp left" : "sharp right";
    return "uturn";
}

static int same_road(const graph_t *g, uint32_t a, uint32_t b)
{
    const edge_t *x = EDGE(a), *y = EDGE(b);
    return (x->name && x->name == y->name) || (x->ref && x->ref == y->ref) ||
           (!x->name && !y->name && !x->ref && !y->ref);
}

/* does the junction between piece d and the next piece e need an instruction? */
static int instruction(const graph_t *g, uint32_t d, uint32_t e, man_t *m)
{
    uint32_t v = HEAD(d);
    double in = arrive_bearing(g, d), out = turn(in, leave_bearing(g, e));
    int others = 0, straighter = 0, fork = 0, minor = 1;
    double other = 0;
    for (uint32_t k = g->first[v]; k < g->first[v + 1]; k++) {
        uint32_t o = g->out[k];
        double a;
        if (o == e || o == (d ^ 1)) continue;
        a = turn(in, leave_bearing(g, o));
        others++;
        if (fabs(a) < fabs(out) - 10) straighter = 1;
        if (fabs(a) < 45) { fork = 1; other = a; }
        if (EDGE(o)->kmh > 15) minor = 0;           /* drives and car parks do not count */
    }
    m->before = in; m->after = leave_bearing(g, e); m->exit = 0;
    m->loc = g->node[v]; m->road = e;
    m->mod = modifier(out);
    if ((EDGE(e)->flags & LINK) && !(EDGE(d)->flags & LINK) && others) {
        m->type = EDGE(d)->kmh >= 80 ? "off ramp" : "on ramp";
        return EDGE(d)->kmh >= 80;
    }
    if (!others) {                                  /* no choice: only a change of name is worth showing */
        m->type = "new name";
        return !same_road(g, d, e) && EDGE(e)->name;
    }
    if (fabs(out) < 45 && fork && !minor && !same_road(g, d, e)) {
        m->type = "fork";
        m->mod = out < other ? "slight left" : "slight right";
        return 1;
    }
    if (fabs(out) < 25 || (fabs(out) < 60 && !straighter && same_road(g, d, e))) {
        m->type = "new name";
        return !same_road(g, d, e) && EDGE(e)->name;
    }
    m->type = !straighter && !fork && others == 1 && fabs(out) > 60 ? "end of road" : "turn";
    return !(minor && same_road(g, d, e) && !straighter);
}

static char *answer(const graph_t *g, const snap_pt *a, const snap_pt *b, const uint32_t *path, int n)
{
    man_t *man = malloc((2 * (size_t) n + 4) * sizeof *man);
    str_t poly = { 0 }, out = { 0 };
    int nman = 0, round_exits = 0, in_round = -1;
    double m = 0, s = 0, lastm = 0;
    pt_t last = a->at;
    long plat = 0, plon = 0;
    if (!man) return NULL;
#define PUT(p) do { pt_t q_ = (p); m += metres(g, last, q_); last = q_; \
                    poly_value(&poly, q_.lat - plat); poly_value(&poly, q_.lon - plon); \
                    plat = q_.lat; plon = q_.lon; } while (0)
    PUT(a->at);
    man[nman++] = (man_t) { "depart", "straight", 0, 0, 0, 0, 0, a->at, path[0] };

    for (int i = 0; i < n; i++) {
        uint32_t d = path[i];
        int count = NPTS(d), from = 1, to = count - 1;          /* vertices to add, inclusive */
        if (i == 0) from = (d & 1) ? count - 1 - a->seg : a->seg + 1;
        if (i == n - 1) to = (d & 1) ? count - 2 - b->seg : b->seg;
        for (int k = from; k <= to; k++) PUT(point(g, d, k));
        if (i == n - 1) PUT(b->at);
        s += seconds(EDGE(d)->kmh, m - lastm);
        lastm = m;
        if (i == n - 1) break;

        uint32_t e = path[i + 1], v = HEAD(d);
        int was = EDGE(d)->flags & ROUNDABOUT, is = EDGE(e)->flags & ROUNDABOUT;
        man_t j;
        if (is) {
            if (!was) {
                man[nman] = (man_t) { "roundabout", "straight", 0, arrive_bearing(g, d), leave_bearing(g, e),
                                      m, s, g->node[v], e };
                in_round = nman++;
                round_exits = 0;
            } else {                                /* a way out that is passed by */
                for (uint32_t k = g->first[v]; k < g->first[v + 1]; k++)
                    if (!(g->edge[g->out[k] >> 1].flags & ROUNDABOUT)) { round_exits++; break; }
            }
        } else if (was) {
            if (in_round >= 0) {
                man[in_round].exit = round_exits + 1;
                man[in_round].road = e;
                man[in_round].mod = modifier(turn(man[in_round].before, leave_bearing(g, e)));
            }
            man[nman++] = (man_t) { "exit roundabout", "right", round_exits + 1, arrive_bearing(g, d),
                                    leave_bearing(g, e), m, s, g->node[v], e };
            in_round = -1;
        } else if (instruction(g, d, e, &j)) {
            j.at_m = m; j.at_s = s;
            man[nman++] = j;
        }
    }
    man[nman++] = (man_t) { "arrive", "straight", 0, 0, 0, m, s, b->at, path[n - 1] };

    add(&out, "{\"code\":\"Ok\",\"routes\":[{\"distance\":%.1f,\"duration\":%.1f,\"geometry\":\"%s\",\"legs\":[{\"steps\":[",
        m, s, poly.s ? poly.s : "");
    for (int i = 0; i < nman; i++) {
        const man_t *x = &man[i];
        const edge_t *road = &g->edge[x->road >> 1];
        add(&out, "%s{\"distance\":%.1f,\"duration\":%.1f,\"name\":", i ? "," : "",
            i + 1 < nman ? man[i + 1].at_m - x->at_m : 0.0, i + 1 < nman ? man[i + 1].at_s - x->at_s : 0.0);
        add_quoted(&out, road->name < g->nstr ? g->str + road->name : "");
        add(&out, ",\"ref\":");
        add_quoted(&out, road->ref < g->nstr ? g->str + road->ref : "");
        add(&out, ",\"maneuver\":{\"type\":\"%s\",\"modifier\":\"%s\",\"exit\":%d,\"bearing_before\":%.0f,"
                  "\"bearing_after\":%.0f,\"location\":[%.6f,%.6f]}}",
            x->type, x->mod, x->exit, x->before, x->after, x->loc.lon / 1e6, x->loc.lat / 1e6);
    }
    add(&out, "]}]}]}");
    free(man);
    if (poly.failed || out.failed) { free(out.s); out.s = NULL; }
    free(poly.s);
    return out.s;
#undef PUT
}

char *offroute_json(const char *file, double flat, double flon, double heading, double tlat, double tlon,
                    char *err, int errlen)
{
    road_t *r;
    spot_t a, b;
    states_t st = { 0 };
    near_t m;
    uint32_t *path = NULL;
    char *json = NULL;
    pt_t from = { (int32_t) (flat * 1e6), (int32_t) (flon * 1e6) }, to = { (int32_t) (tlat * 1e6), (int32_t) (tlon * 1e6) };
    int n = 0;
    unsigned t0 = NOW(), t1, t2, t3;
    memset(&m, 0, sizeof m);
    if (!(r = roads_open(file))) { snprintf(err, errlen, "cannot read the road file"); return NULL; }
    if (!snap(r, from, heading, &a)) { snprintf(err, errlen, "start is outside the offline roads"); goto out; }
    if (!snap(r, to, -1, &b)) { snprintf(err, errlen, "destination is outside the offline roads"); goto out; }
    t1 = NOW();
    /* wider surroundings of the two ends if the first try finds no way */
    n = search(r, &a, &b, heading, 2000, 7000, &st, &path);
    if (!n) n = search(r, &a, &b, heading, 12000, 40000, &st, &path);
    t2 = NOW();
    if (!n) { snprintf(err, errlen, "no offline route"); goto out; }
    if (!gather(r, &st, path, n, &m)) { snprintf(err, errlen, "cannot follow the route found"); goto out; }
    {
        /* where the ends lie, as pieces of the small graph */
        uint32_t d0 = m.path[0], d1 = m.path[m.npath - 1];
        snap_pt sa = { d0 >> 1, 0, a.at }, sb = { d1 >> 1, 0, b.at };
        const graph_t *g = &m.g;
        for (int end = 0; end < 2; end++) {
            const spot_t *spot = end ? &b : &a;
            uint32_t d = end ? d1 : d0;
            int seg = (m.id[TAIL(d)] == spot->from) ? spot->seg : NPTS(d) - 2 - spot->seg;
            if (seg < 0) seg = 0;
            if (seg > NPTS(d) - 2) seg = NPTS(d) - 2;
            seg = (d & 1) ? NPTS(d) - 2 - seg : seg;            /* in the piece's own from -> to order */
            if (end) sb.seg = seg; else sa.seg = seg;
        }
        t3 = NOW();
        if (!(json = answer(g, &sa, &sb, m.path, (int) m.npath))) snprintf(err, errlen, "out of memory");
        else snprintf(err, errlen, "snap %u, search %u (%u places), follow %u, write %u ms, %u squares read in %u ms",
                      t1 - t0, t2 - t1, st.n, t3 - t2, NOW() - t3, r->loads, r->read_ms);
    }
out:
    free(path);
    free(st.s);
    free(st.hash);
    near_free(&m);
    roads_close(r);
    return json;
}
