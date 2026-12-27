#!/usr/bin/env python3
"""mkroute.py: build the offline road network (a .vrt file) for navclient from
an OpenStreetMap extract. Needs the osmium command line tool, nothing else.

  mkroute.py isle-of-man-latest.osm.pbf iom.vrt

The file is little endian and every record is 4-byte aligned:

  "VRT1", u32 nodes, u32 edges, u32 shape points, u32 string bytes
  nodes:   i32 lat, i32 lon                                (degrees * 1e6)
  edges:   u32 from, u32 to, u32 first shape point, u32 name, u32 ref,
           u32 length in decimetres, u16 shape points, u8 km/h, u8 flags
  shape:   i32 lat, i32 lon       (between the two end nodes, from -> to)
  strings: UTF-8, zero terminated; offset 0 is the empty string

flags: 1 may be driven from -> to, 2 to -> from, 4 roundabout, 8 slip road.
Only the largest connected network is kept. Turn restrictions are not read.

Map data (c) OpenStreetMap contributors, ODbL.
"""
import math
import os
import re
import struct
import subprocess
import sys
import tempfile

# typical speed, km/h
SPEED = {"motorway": 105, "trunk": 80, "primary": 65, "secondary": 55, "tertiary": 45, "unclassified": 38,
         "residential": 28, "living_street": 10, "service": 12, "motorway_link": 60, "trunk_link": 50,
         "primary_link": 45, "secondary_link": 40, "tertiary_link": 35}
FWD, BACK, ROUNDABOUT, LINK = 1, 2, 4, 8


def unescape(s):
    """OPL writes special characters as %hex%"""
    return re.sub(r"%([0-9a-fA-F]+)%", lambda m: chr(int(m.group(1), 16)), s)


def drivable(t):
    if t.get("highway") not in SPEED or t.get("area") == "yes":
        return False
    for key in ("motorcar", "motor_vehicle", "vehicle", "access"):     # the most specific tag decides
        v = t.get(key)
        if v:
            return v not in ("no", "private", "agricultural", "forestry", "military", "emergency")
    return True


def speed_of(t):
    v = SPEED[t["highway"]]
    m = re.match(r"(\d+)\s*(mph)?", t.get("maxspeed", ""))
    if m:
        limit = int(m.group(1)) * (1.609 if m.group(2) else 1.0)
        v = min(v, max(5, int(limit * 0.9)))
    return v


def direction(t):
    one = t.get("oneway")
    if one in ("yes", "true", "1"):
        return FWD
    if one == "-1":
        return BACK
    if one != "no" and (t["highway"] == "motorway" or t.get("junction") in ("roundabout", "circular")):
        return FWD
    return FWD | BACK


def metres(a, b):
    lat = math.radians((a[0] + b[0]) / 2e6)
    return math.hypot(a[0] - b[0], (a[1] - b[1]) * math.cos(lat)) * 0.11132


def read(path):
    nodes, ways = {}, []
    with open(path, encoding="utf-8") as f:
        for line in f:
            parts = line.split()
            if not parts:
                continue
            if line[0] == "n":
                x = y = None
                for p in parts[1:]:
                    if p[0] == "x" and len(p) > 1:
                        x = float(p[1:])
                    elif p[0] == "y" and len(p) > 1:
                        y = float(p[1:])
                if x is not None and y is not None:
                    nodes[int(parts[0][1:])] = (round(y * 1e6), round(x * 1e6))
            elif line[0] == "w":
                tags, refs = {}, []
                for p in parts[1:]:
                    if p[0] == "T" and len(p) > 1:
                        tags = dict((unescape(k), unescape(v)) for k, _, v in
                                    (kv.partition("=") for kv in p[1:].split(",")))
                    elif p[0] == "N" and len(p) > 1:
                        refs = [int(r[1:].split("x")[0]) for r in p[1:].split(",")]
                if drivable(tags):
                    ways.append((tags, refs))
    return nodes, ways


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    extract, output = sys.argv[1:]
    with tempfile.TemporaryDirectory(dir=os.path.dirname(os.path.abspath(output))) as tmp:
        filtered = os.path.join(tmp, "roads.osm.pbf")
        opl = os.path.join(tmp, "roads.opl")
        subprocess.run(["osmium", "tags-filter", "-o", filtered, extract, "w/highway=" + ",".join(SPEED)], check=True)
        subprocess.run(["osmium", "cat", "-f", "opl", "-o", opl, filtered], check=True)
        nodes, ways = read(opl)

    # a node where ways meet, or where one ends, is a junction
    uses = {}
    for _, refs in ways:
        for i, r in enumerate(refs):
            uses[r] = uses.get(r, 0) + (2 if i in (0, len(refs) - 1) else 1)

    edges = []                              # (from id, to id, shape, tags)
    for tags, refs in ways:
        refs = [r for r in refs if r in nodes]
        start = 0
        for i in range(1, len(refs)):
            if uses[refs[i]] > 1 or i == len(refs) - 1:
                piece = refs[start:i + 1]
                for k in range(0, len(piece) - 1, 60000):
                    part = piece[k:k + 60001]
                    edges.append((part[0], part[-1], [nodes[r] for r in part[1:-1]], tags))
                start = i

    # keep the largest connected network
    parent = {}

    def find(x):
        parent.setdefault(x, x)
        while parent[x] != x:
            parent[x] = parent[parent[x]]
            x = parent[x]
        return x

    for a, b, _, _ in edges:
        parent[find(a)] = find(b)
    size = {}
    for a, _, _, _ in edges:
        size[find(a)] = size.get(find(a), 0) + 1
    main_root = max(size, key=size.get)
    edges = [e for e in edges if find(e[0]) == main_root]

    index, coords = {}, []
    strings, blob = {"": 0}, bytearray(b"\0")

    def node(r):
        if r not in index:
            index[r] = len(coords)
            coords.append(nodes[r])
        return index[r]

    def string(s):
        s = s.encode("utf-8")[:90].decode("utf-8", "ignore")
        if s not in strings:
            strings[s] = len(blob)
            blob.extend(s.encode("utf-8") + b"\0")
        return strings[s]

    erec, shape = bytearray(), []
    for a, b, mid, tags in edges:
        line = [nodes[a]] + mid + [nodes[b]]
        length = sum(metres(p, q) for p, q in zip(line, line[1:]))
        flags = direction(tags)
        if tags.get("junction") in ("roundabout", "circular"):
            flags |= ROUNDABOUT
        if tags["highway"].endswith("_link"):
            flags |= LINK
        erec += struct.pack("<IIIIIIHBB", node(a), node(b), len(shape), string(tags.get("name", "")),
                            string(tags.get("ref", "")), int(length * 10), len(mid), speed_of(tags), flags)
        shape += mid

    while len(blob) % 4:
        blob.append(0)
    with open(output, "wb") as f:
        f.write(b"VRT1" + struct.pack("<IIII", len(coords), len(edges), len(shape), len(blob)))
        for p in coords:
            f.write(struct.pack("<ii", *p))
        f.write(erec)
        for p in shape:
            f.write(struct.pack("<ii", *p))
        f.write(blob)
    print("%d junctions, %d road pieces, %d shape points; %s is %.2f MB"
          % (len(coords), len(edges), len(shape), output, os.path.getsize(output) / 1e6))


if __name__ == "__main__":
    main()
