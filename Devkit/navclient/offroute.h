/* offroute: routes from a road network file (mkroute.py) without a data link.
 * The answer is OSRM v5 JSON, so route_parse() reads it like a server's.
 * Portable: no Windows headers. */
#ifndef OFFROUTE_H
#define OFFROUTE_H

/* heading in degrees, or negative when the car is not moving. Returns a
 * malloc'd string (with the time each stage took in err), or NULL with the reason in
 * err. */
char *offroute_json(const char *file, double flat, double flon, double heading, double tlat, double tlon,
                    char *err, int errlen);

#endif
