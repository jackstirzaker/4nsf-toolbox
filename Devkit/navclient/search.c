/* search.c: turn an address or place name into coordinates through the
 * configured geocoding service. Understands Nominatim's JSON list and
 * GeoJSON feature collections (Mapbox, Photon). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "nav.h"
#include "offsearch.h"


static void expand(char *out, int n, const char *tmpl, const char *q, double lat, double lon)
{
    int o = 0;
    while (*tmpl && o < n - 40) {
        if (!strncmp(tmpl, "{q}", 3)) { url_encode(q, out + o, n - o); o += (int) strlen(out + o); tmpl += 3; }
        else if (!strncmp(tmpl, "{lat}", 5)) { o += sprintf(out + o, "%.5f", lat); tmpl += 5; }
        else if (!strncmp(tmpl, "{lon}", 5)) { o += sprintf(out + o, "%.5f", lon); tmpl += 5; }
        else out[o++] = *tmpl++;
    }
    out[o] = 0;
}

/* Photon has no ready-made line, only parts: "Unter den Linden 77, 10117 Berlin, DE" */
static const char *photon_name(jv *props, char *buf, int n)
{
    const char *name = j_str(j_get(props, "name"), ""), *street = j_str(j_get(props, "street"), "");
    const char *num = j_str(j_get(props, "housenumber"), ""), *pc = j_str(j_get(props, "postcode"), "");
    const char *city = j_str(j_get(props, "city"), ""), *cc = j_str(j_get(props, "countrycode"), "");
    int o = 0;
    if (!j_get(props, "osm_key")) return NULL;          /* not a Photon feature */
    if (!city[0]) city = j_str(j_get(props, "county"), "");
    if (!city[0]) city = j_str(j_get(props, "state"), "");
    if (name[0]) o += snprintf(buf + o, n - o, "%s", name);
    if (street[0] && strcmp(street, name)) o += snprintf(buf + o, n - o, "%s%s", o ? ", " : "", street);
    if (num[0] && o < n) o += snprintf(buf + o, n - o, " %s", num);
    if ((pc[0] || city[0]) && strcmp(city, name) && o < n)
        o += snprintf(buf + o, n - o, "%s%s%s%s", o ? ", " : "", pc, pc[0] && city[0] ? " " : "", city);
    if (cc[0] && o < n) o += snprintf(buf + o, n - o, "%s%s", o ? ", " : "", cc);
    return o ? buf : NULL;
}

static int find_offline(const char *query, double lat, double lon, place_t *out, int max)
{
    found_t f[8];
    DWORD t0 = GetTickCount();
    int n;
    if (!cfg.find_file[0]) return 0;
    n = offsearch(cfg.find_file, query, lat, lon, f, max < 8 ? max : 8);
    for (int i = 0; i < n; i++) {
        out[i].lat = f[i].lat; out[i].lon = f[i].lon;
        snprintf(out[i].name, sizeof out[i].name, "%s", f[i].name);
    }
    nlog("offline search: %d found in %lu ms", n, GetTickCount() - t0);
    return n;
}

/* the service when there is a link, the index on the unit without one or when the service has nothing */
static int either(const char *tmpl, const char *query, double lat, double lon, place_t *out, int max, char *err, int errlen)
{
    int n;
    if (cfg.find_file[0] && (!tmpl[0] || !have_address())) {
        n = find_offline(query, lat, lon, out, max);
        if (n) err[0] = 0;
        else snprintf(err, errlen, "Nothing found offline for \"%.60s\"", query);
        return n;
    }
    n = geocode_at(tmpl, query, lat, lon, out, max, err, errlen);
    if (n < 1) {
        int k = find_offline(query, lat, lon, out, max);
        if (k) { err[0] = 0; return k; }
    }
    return n;
}

int geocode(const char *query, double near_lat, double near_lon, place_t *out, int max, char *err, int errlen)
{
    return either(cfg.geocode_url, query, near_lat, near_lon, out, max, err, errlen);
}

int suggest(const char *query, double near_lat, double near_lon, place_t *out, int max, char *err, int errlen)
{
    return either(cfg.suggest_url, query, near_lat, near_lon, out, max, err, errlen);
}

int geocode_at(const char *tmpl, const char *query, double near_lat, double near_lon, place_t *out, int max, char *err, int errlen)
{
    char composed[200];
    char url[900];
    http_resp_t r;
    jarena *arena;
    jv *root, *list;
    int n = 0;
    err[0] = 0;
    expand(url, sizeof url, tmpl, query, near_lat, near_lon);
    if (http_get(url, &r) != 0) { snprintf(err, errlen, "No data connection"); return -1; }
    if (r.status != 200) { snprintf(err, errlen, "Search service answered %d", r.status); free(r.body); return -1; }
    root = json_parse(r.body, &arena);
    if (!root) { snprintf(err, errlen, "Unreadable search answer"); free(r.body); return -1; }
    list = root->type == J_ARR ? root : j_get(root, "features");
    for (jv *e = list ? list->u.child : NULL; e && n < max; e = e->next) {
        place_t *p = &out[n];
        jv *geom = j_get(e, "geometry"), *props = j_get(e, "properties");
        const char *name = NULL;
        if (geom) {                                     /* GeoJSON */
            jv *co = j_get(geom, "coordinates");
            if (j_len(co) < 2) continue;
            p->lon = j_num(j_idx(co, 0), 0); p->lat = j_num(j_idx(co, 1), 0);
            name = j_str(j_get(props, "full_address"), NULL);
            if (!name) name = j_str(j_get(e, "place_name"), NULL);
            if (!name) name = photon_name(props, composed, sizeof composed);
            if (!name) name = j_str(j_get(props, "name"), NULL);
        } else {                                        /* Nominatim */
            if (!j_get(e, "lat") || !j_get(e, "lon")) continue;
            p->lat = j_num(j_get(e, "lat"), 0); p->lon = j_num(j_get(e, "lon"), 0);
            name = j_str(j_get(e, "display_name"), NULL);
        }
        strncpy(p->name, name ? name : query, sizeof p->name - 1);
        p->name[sizeof p->name - 1] = 0;
        n++;
    }
    json_free(arena);
    free(r.body);
    if (!n) snprintf(err, errlen, "Nothing found for \"%.60s\"", query);
    return n;
}
