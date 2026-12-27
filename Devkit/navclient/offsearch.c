/* offsearch.c: see offsearch.h; the file format is described in mkvfind.py. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include "offsearch.h"

/* the inflate of stb_image, compiled in tiles.c (or in the host test) */
char *stbi_zlib_decode_malloc(const char *buffer, int len, int *outlen);

#define MAXW 8
#define MAXFOUND 8
typedef struct { char w[MAXW][24]; int n; } words_t;

static uint32_t rd32(const unsigned char *p) { return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t) p[3] << 24); }

/* lower case, no accents or apostrophes, split at anything else */
static void split(const char *s, int len, words_t *out)
{
    static const char latin1[] = "aaaaaa ceeeeiiii nooooo  uuuuy  aaaaaa ceeeeiiii nooooo  uuuuy y";
    const unsigned char *p = (const unsigned char *) s, *end = p + len;
    int k = 0;
    out->n = 0;
    while (p < end && out->n < MAXW) {
        int c = *p++;
        if (c >= 'A' && c <= 'Z') c += 32;
        else if (c == '\'') continue;
        else if (c == 0xE2 && p + 1 < end && p[0] == 0x80 && p[1] == 0x99) { p += 2; continue; }
        else if (c == 0xC3 && p < end) c = latin1[*p++ & 0x3f];
        else if (c == 0xC5 && p < end) { int d = *p++; c = d >= 0xB4 && d <= 0xB5 ? 'w' : d >= 0xB6 && d <= 0xB8 ? 'y' : ' '; }
        if ((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9')) {
            if (k < 23) out->w[out->n][k++] = (char) c;
        } else if (k) {
            out->w[out->n++][k] = 0;
            k = 0;
        }
    }
    if (k && out->n < MAXW) out->w[out->n++][k] = 0;
}

/* -1 no match; higher is better */
static int score(const words_t *q, const char *text, int len)
{
    words_t part[3];
    int start = 0, np = 0, total = 0, in_name = 0;
    unsigned used = 0;
    for (int i = 0; i <= len && np < 3; i++)
        if (i == len || text[i] == '|') { split(text + start, i - start, &part[np++]); start = i + 1; }
    while (np < 3) part[np++].n = 0;
    for (int i = 0; i < q->n; i++) {
        size_t n = strlen(q->w[i]);
        int best = -1, at = -1;
        for (int p = 0; p < 3; p++)
            for (int k = 0; k < part[p].n; k++) {
                int s;
                if ((used >> (p * MAXW + k)) & 1 || strncmp(part[p].w[k], q->w[i], n)) continue;
                s = (p == 0 ? 20 : 0) + (part[p].w[k][n] ? 0 : 10);       /* in the name; the whole word */
                if (s > best) { best = s; at = p * MAXW + k; }
            }
        if (best < 0) {
            /* a house number, or a number typed for one, is not held: pass over it */
            if (q->w[i][0] >= '0' && q->w[i][0] <= '9') continue;
            return -1;
        }
        used |= 1u << at;
        total += best;
        if (at < MAXW) in_name++;
    }
    if (!in_name) return -1;
    if (in_name == part[0].n) total += 15;                                  /* nothing of the name is missing */
    return total;
}

typedef struct { double key; found_t f; } hit_t;

static void keep(hit_t *hit, int *n, int max, double key, double lat, double lon, const char *text, int len)
{
    hit_t h;
    int i, o = 0;
    if (*n == max && key <= hit[max - 1].key) return;
    h.key = key;
    h.f.lat = lat; h.f.lon = lon;
    for (i = 0; i < len && o < (int) sizeof h.f.name - 3; i++) {        /* "name|village|town" -> "name, village, town" */
        if (text[i] != '|') h.f.name[o++] = text[i];
        else if (i + 1 < len && text[i + 1] != '|') { h.f.name[o++] = ','; h.f.name[o++] = ' '; }
    }
    h.f.name[o] = 0;
    for (i = 0; i < *n; i++)                                                /* one entry can be in two buckets */
        if (!strcmp(hit[i].f.name, h.f.name) && fabs(hit[i].f.lat - lat) < 1e-5) return;
    if (*n < max) (*n)++;
    for (i = *n - 1; i > 0 && hit[i - 1].key < key; i--) hit[i] = hit[i - 1];
    hit[i] = h;
}

int offsearch(const char *file, const char *query, double near_lat, double near_lon, found_t *out, int max)
{
    words_t q;
    unsigned char h[8], *table = NULL;
    uint32_t nb;
    hit_t *hit;
    int n = 0, done[MAXW] = { 0 };
    FILE *f;
    if (max > MAXFOUND) max = MAXFOUND;
    split(query, (int) strlen(query), &q);
    for (int i = 0; i < q.n; i++) {
        if (!strcmp(q.w[i], "rd")) strcpy(q.w[i], "road");
        if (!strcmp(q.w[i], "ln")) strcpy(q.w[i], "lane");
    }
    if (!q.n || max < 1 || !(f = fopen(file, "rb"))) return 0;
    hit = malloc(max * sizeof *hit);
    if (!hit || fread(h, 1, 8, f) != 8 || memcmp(h, "VFD1", 4)) goto out;
    nb = rd32(h + 4);
    if (!nb || nb > 60000 || !(table = malloc(nb * 16)) || fread(table, 16, nb, f) != nb) goto out;

    /* each word of the query may be the one that names the street: read its
     * bucket, smallest first, and stop once one has given enough */
    while (n < max) {
        int pick = -1;
        const unsigned char *e = NULL;
        for (int i = 0; i < q.n; i++) {
            char key[4] = { 0 };
            uint32_t lo = 0, hi = nb;
            if (done[i] || strlen(q.w[i]) < 2) continue;
            strncpy(key, q.w[i], 3);
            while (lo < hi) {
                uint32_t mid = (lo + hi) / 2;
                if (memcmp(table + mid * 16, key, 4) < 0) lo = mid + 1; else hi = mid;
            }
            if (lo == nb || memcmp(table + lo * 16, key, 4)) { done[i] = 1; continue; }
            if (!e || rd32(table + lo * 16 + 12) < rd32(e + 12)) { e = table + lo * 16; pick = i; }
        }
        if (pick < 0) break;
        done[pick] = 1;
        {
            uint32_t off = rd32(e + 4), clen = rd32(e + 8);
            unsigned char *z, *raw = NULL;
            int len = 0;
            if (clen > 16u << 20 || !(z = malloc(clen))) continue;
            if (fseek(f, (long) off, SEEK_SET) == 0 && fread(z, 1, clen, f) == clen)
                raw = (unsigned char *) stbi_zlib_decode_malloc((const char *) z, (int) clen, &len);
            free(z);
            if (!raw) continue;
            for (int p = 0; p + 10 <= len && p + 10 + raw[p + 9] <= len; p += 10 + raw[p + 9]) {
                const char *text = (const char *) raw + p + 10;
                int s = score(&q, text, raw[p + 9]), rank = raw[p + 8];
                double lat, lon, dx, dy, km, key;
                if (s < 0) continue;
                lat = (int32_t) rd32(raw + p) / 1e6; lon = (int32_t) rd32(raw + p + 4) / 1e6;
                dy = (lat - near_lat) * 111.32;
                dx = (lon - near_lon) * 111.32 * cos(near_lat * 3.14159265 / 180);
                km = sqrt(dx * dx + dy * dy);
                /* match first; then towns ahead of streets of the same name; then distance */
                key = s * 10.0 + (rank >= 1 && rank <= 3 ? 40 - rank * 5 : 0) - 8.0 * log(1.0 + km);
                keep(hit, &n, max, key, lat, lon, text, raw[p + 9]);
            }
            free(raw);
        }
    }
    for (int i = 0; i < n; i++) out[i] = hit[i].f;
out:
    free(table);
    free(hit);
    fclose(f);
    return n;
}
