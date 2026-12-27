/*
 * offroute.c: A* over the road network of a .vrt file (format in mkroute.py),
 * written out as an OSRM v5 answer with polyline6 geometry and steps.
 *
 * The search runs over directed road pieces rather than junctions, so that
 * turning round in the road can be ruled out. The whole file is loaded for
 * each request: right for a region of a few MB, not for a whole country.
 * Turn restrictions, lanes and traffic are not known.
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

static void graph_free(graph_t *g)
{
    free(g->data);
    free(g->first);
    free(g->out);
}

static int graph_load(graph_t *g, const char *file)
{
    FILE *f = fopen(file, "rb");
    long n;
    uint32_t h[5];
    memset(g, 0, sizeof *g);
    if (!f) return 0;
    fseek(f, 0, SEEK_END);
    n = ftell(f);
    fseek(f, 0, SEEK_SET);
    g->data = n > 20 ? malloc(n) : NULL;
    if (!g->data || fread(g->data, 1, n, f) != (size_t) n) { fclose(f); goto bad; }
    fclose(f);
    memcpy(h, g->data, sizeof h);
    if (memcmp(g->data, "VRT1", 4)) goto bad;
    g->nnodes = h[1]; g->nedges = h[2]; g->nshape = h[3]; g->nstr = h[4];
    if (20 + 8.0 * g->nnodes + 28.0 * g->nedges + 8.0 * g->nshape + g->nstr != (double) n) goto bad;
    g->node = (const pt_t *) (g->data + 20);
    g->edge = (const edge_t *) (g->node + g->nnodes);
    g->shape = (const pt_t *) (g->edge + g->nedges);
    g->str = (const char *) (g->shape + g->nshape);
    g->coslat = g->nnodes ? cos(g->node[0].lat * PI / 180e6) : 1;
    g->first = calloc(g->nnodes + 2, 4);
    g->out = malloc(2 * (size_t) g->nedges * 4 + 4);
    if (!g->first || !g->out) goto bad;
    for (uint32_t d = 0; d < 2 * g->nedges; d++)
        if (ALLOWED(d)) g->first[TAIL(d) + 2]++;
    for (uint32_t i = 2; i < g->nnodes + 2; i++) g->first[i] += g->first[i - 1];
    for (uint32_t d = 0; d < 2 * g->nedges; d++)
        if (ALLOWED(d)) g->out[g->first[TAIL(d) + 1]++] = d;
    return 1;
bad:
    graph_free(g);
    return 0;
}

/* the point of the network nearest to p: piece, segment (from -> to), position */
typedef struct { uint32_t edge; int seg; double along_m, off_m; pt_t at; } snap_pt;

static int snap(const graph_t *g, pt_t p, double heading, snap_pt *s)
{
    double best = 1e30, coslat = cos(p.lat * PI / 180e6);
    for (uint32_t e = 0; e < g->nedges; e++) {
        uint32_t d = e * 2;
        for (int i = 0; i + 1 < NPTS(d); i++) {
            pt_t a = point(g, d, i), b = point(g, d, i + 1);
            double ax = (a.lon - p.lon) * coslat, ay = a.lat - p.lat, bx = (b.lon - p.lon) * coslat, by = b.lat - p.lat;
            double dx = bx - ax, dy = by - ay, l2 = dx * dx + dy * dy, u = 0, off, score;
            if (l2 > 1e-9) u = -(ax * dx + ay * dy) / l2;
            u = u < 0 ? 0 : u > 1 ? 1 : u;
            off = (ax + u * dx) * (ax + u * dx) + (ay + u * dy) * (ay + u * dy);
            if (off * 0.11132 * 0.11132 >= best * best) continue;       /* cannot win: skip the root */
            off = sqrt(off) * 0.11132;
            score = off;
            if (heading >= 0) {             /* moving: prefer a road that runs our way */
                double diff = fabs(turn(heading, bearing(a, b)));
                if (!(g->edge[e].flags & BACK)) ; else if (!(g->edge[e].flags & FWD) || diff > 90) diff = 180 - diff;
                if (diff > 45) score += 30;
            }
            if (score < best) {
                best = score;
                s->edge = e; s->seg = i; s->off_m = off; s->along_m = u;
                s->at.lat = (int32_t) (a.lat + u * (b.lat - a.lat));
                s->at.lon = (int32_t) (a.lon + u * (b.lon - a.lon));
            }
        }
    }
    if (best >= 1e30 || s->off_m > SNAP_MAX_M) return 0;
    {
        uint32_t d = s->edge * 2;
        double along = 0;
        for (int i = 0; i < s->seg; i++) along += metres(g, point(g, d, i), point(g, d, i + 1));
        s->along_m = along + s->along_m * metres(g, point(g, d, s->seg), point(g, d, s->seg + 1));
    }
    return 1;
}

/* ---- search ---------------------------------------------------------------- */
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

static float seconds(const graph_t *g, uint32_t d, double m)
{
    return (float) (m * 3.6 / (EDGE(d)->kmh ? EDGE(d)->kmh : 5));
}

/* The route as directed pieces, the first starting at a and the last ending
 * at b. Returns the count, 0 when there is none. */
static int find_path(const graph_t *g, const snap_pt *a, const snap_pt *b, double heading, uint32_t **path)
{
    uint32_t nd = 2 * g->nedges, goal = UINT32_MAX;
    float *cost = malloc(nd * sizeof *cost), best_goal = 1e30f;
    uint32_t *prev = malloc(nd * sizeof *prev);
    uint8_t *done = calloc(nd, 1);
    heap_t h = { 0 };
    int n = 0;
    double a_len = g->edge[a->edge].len_dm / 10.0, b_len = g->edge[b->edge].len_dm / 10.0;
    *path = NULL;
    if (!cost || !prev || !done) goto out;
    for (uint32_t d = 0; d < nd; d++) { cost[d] = 1e30f; prev[d] = UINT32_MAX; }

    /* leave the starting piece in either direction it allows */
    for (uint32_t d = a->edge * 2; d <= a->edge * 2 + 1; d++) {
        double left = (d & 1) ? a->along_m : a_len - a->along_m;
        double at = (d & 1) ? b_len - b->along_m : b->along_m, from = (d & 1) ? a_len - a->along_m : a->along_m;
        float c;
        if (!ALLOWED(d)) continue;
        c = seconds(g, d, left);
        if (heading >= 0 && a->edge * 2 + 1 >= d) {
            pt_t p = point(g, d, (d & 1) ? NPTS(d) - 2 - a->seg : a->seg);
            pt_t q = point(g, d, (d & 1) ? NPTS(d) - 1 - a->seg : a->seg + 1);
            if (fabs(turn(heading, bearing(p, q))) > 100) c += 60;        /* would mean turning round */
        }
        if (b->edge == a->edge && at >= from) {                            /* destination just ahead */
            float direct = seconds(g, d, at - from) + (c - seconds(g, d, left));
            if (direct < best_goal) { best_goal = direct; goal = d; }
        }
        cost[d] = c;
        if (!push(&h, c, d)) goto out;
    }
    while (h.n) {
        item_t it = pop(&h);
        uint32_t d = it.d, v;
        if (done[d]) continue;
        if (it.key >= best_goal) break;
        done[d] = 1;
        v = HEAD(d);
        for (uint32_t k = g->first[v]; k < g->first[v + 1]; k++) {
            uint32_t e = g->out[k];
            float c = cost[d], est;
            double ang;
            if (e == (d ^ 1) && g->first[v + 1] - g->first[v] > 1) continue;    /* turn round only at a dead end */
            if (g->first[v + 1] - g->first[v] > 2) {
                ang = fabs(turn(arrive_bearing(g, d), leave_bearing(g, e)));
                c += ang > 140 ? 40.0f : ang > 45 ? 6.0f : 1.0f;
            }
            if (e >> 1 == b->edge) {
                float total = c + seconds(g, e, (e & 1) ? b_len - b->along_m : b->along_m);
                if (total < best_goal) { best_goal = total; goal = e; prev[e] = d; }
            }
            c += seconds(g, e, EDGE(e)->len_dm / 10.0);
            if (c >= cost[e] || done[e]) continue;
            cost[e] = c;
            if (goal != e) prev[e] = d;
            est = (float) (metres(g, g->node[HEAD(e)], b->at) * 3.6 / TOP_KMH);
            if (!push(&h, c + est, e)) goto out;
        }
    }
    if (goal == UINT32_MAX) goto out;
    for (uint32_t d = goal; d != UINT32_MAX && n < 100000; d = prev[d]) n++;
    *path = malloc(n * sizeof **path);
    if (!*path) { n = 0; goto out; }
    {
        int i = n;
        for (uint32_t d = goal; d != UINT32_MAX && i; d = prev[d]) (*path)[--i] = d;
    }
out:
    free(cost); free(prev); free(done); free(h.v);
    return n;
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
        s += seconds(g, d, m - lastm);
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
    graph_t g;
    snap_pt a, b;
    uint32_t *path = NULL;
    char *json = NULL;
    pt_t from = { (int32_t) (flat * 1e6), (int32_t) (flon * 1e6) }, to = { (int32_t) (tlat * 1e6), (int32_t) (tlon * 1e6) };
    int n;
    unsigned t0 = NOW(), t1, t2, t3;
    if (!graph_load(&g, file)) { snprintf(err, errlen, "cannot read the road file"); return NULL; }
    t1 = NOW();
    if (!snap(&g, from, heading, &a)) snprintf(err, errlen, "start is outside the offline roads");
    else if (!snap(&g, to, -1, &b)) snprintf(err, errlen, "destination is outside the offline roads");
    else {
        t2 = NOW();
        n = find_path(&g, &a, &b, heading, &path);
        t3 = NOW();
        if (!n) snprintf(err, errlen, "no offline route");
        else if (!(json = answer(&g, &a, &b, path, n))) snprintf(err, errlen, "out of memory");
        else snprintf(err, errlen, "load %u, snap %u, search %u, write %u ms", t1 - t0, t2 - t1, t3 - t2, NOW() - t3);
    }
    free(path);
    graph_free(&g);
    return json;
}
