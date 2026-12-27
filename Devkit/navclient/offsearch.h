/* offsearch: find streets and places without a data link, in an index made by
 * mkvfind.py. Portable. Safe to call from several threads. */
#ifndef OFFSEARCH_H
#define OFFSEARCH_H

typedef struct { double lat, lon; char name[160]; } found_t;

/* Words in any order, each the start of a word of the street, its village or
 * its town. Best matches first, nearer before farther. Returns the count. */
int offsearch(const char *file, const char *query, double near_lat, double near_lon, found_t *out, int max);

#endif
