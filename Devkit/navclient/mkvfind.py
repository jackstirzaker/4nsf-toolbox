#!/usr/bin/env python3
"""mkvfind.py: build the offline search index (a .vfind file) for navclient
from a map made by mkvmap.py (with street names). Needs no other packages.

  mkvfind.py gb.vmap gb.vfind

Little endian: "VFD1", u32 buckets, then per bucket, sorted by key: char key[4]
(1 to 3 letters, zero filled), u32 offset, u32 length, u32 unpacked length.
A bucket is a zlib stream of records: i32 lat, i32 lon (degrees * 1e6),
u8 rank (0 street, else the place rank), u8 length, "name|village|town" in
UTF-8. An entry is in the bucket of each word of its name.

Map data (c) OpenStreetMap contributors, ODbL.
"""
import math
import re
import struct
import sys
import unicodedata
import zlib

# words that begin too many names to be worth a bucket of their own
COMMON = {"road", "street", "lane", "close", "avenue", "drive", "way", "court", "place", "the", "of", "and"}
SAME_STREET_M = 700                 # label positions closer than this are one street


def words(s):
    """as offsearch.c does it: lower case, no accents or apostrophes"""
    s = unicodedata.normalize("NFKD", s.lower().replace("'", "").replace("\u2019", ""))
    s = "".join(c for c in s if not unicodedata.combining(c))
    return re.findall(r"[a-z0-9]+", s)


def lonlat(x, y):
    return x / 2 ** 32 * 360 - 180, math.degrees(math.atan(math.sinh(math.pi * (1 - 2 * y / 2 ** 32))))


def read(path):
    places, names = [], {}
    with open(path, "rb") as f:
        if f.read(4) != b"VMP1":
            sys.exit(path + " is not a .vmap file")
        f.seek(12 + 3 * 24)
        at, count = struct.unpack("<II", f.read(8))
        f.seek(at)
        for _ in range(count):
            x, y, rank, n = struct.unpack("<IIBB", f.read(10))
            lon, lat = lonlat(x, y)
            places.append((lat, lon, rank, f.read(n).decode("utf-8", "ignore")))
        f.seek(-28, 2)
        tail = f.read(28)
        if tail[24:] != b"NAM1":
            sys.exit(path + " has no street names: run mkvmap.py --names-only first")
        _, x0, y0, w, h, index = struct.unpack("<6I", tail[:24])
        f.seek(index)
        table = f.read(w * h * 8)
        for i in range(w * h):
            off, length = struct.unpack_from("<II", table, i * 8)
            if not off:
                continue
            tx, ty = x0 + i % w, y0 + i // w
            f.seek(off)
            raw = zlib.decompress(f.read(length))
            p = 0
            while p + 6 <= len(raw):
                x, y, _, n = struct.unpack_from("<HHBB", raw, p)
                name = raw[p + 6:p + 6 + n].decode("utf-8", "ignore")
                p += 6 + n
                if not re.match(r"^[ABM]\d+[A-Z()]*(;.*)?$", name):     # a road number is no address
                    names.setdefault(name, []).append(lonlat((tx << 19) + (x << 7), (ty << 19) + (y << 7)))
    return places, names


class Nearest:
    """nearest place, looked up through a grid of 0.1 degrees"""
    def __init__(self, places):
        self.cells = {}
        for p in places:
            self.cells.setdefault((int(p[0] * 10), int(p[1] * 10)), []).append(p)

    def __call__(self, lat, lon):
        best, bd = "", 1e9
        cy, cx = int(lat * 10), int(lon * 10)
        for r in range(1, 6):
            for y in range(cy - r, cy + r + 1):
                for x in range(cx - r, cx + r + 1):
                    for p in self.cells.get((y, x), ()):
                        d = math.hypot(p[0] - lat, (p[1] - lon) * math.cos(math.radians(lat)))
                        if p[2] == 1:               # a city reaches farther than a town
                            d *= 0.5
                        if d < bd:
                            best, bd = p[3], d
            if best and bd < r * 0.05:
                break
        return best


def clusters(points):
    """one representative point per group of nearby points"""
    cy = SAME_STREET_M / 111320.0
    cx = cy / math.cos(math.radians(points[0][1]))
    cells = {}
    for p in points:
        cells.setdefault((int(p[0] // cx), int(p[1] // cy)), []).append(p)
    while cells:
        key, group = cells.popitem()
        stack = [key]
        while stack:
            x, y = stack.pop()
            for nx in (x - 1, x, x + 1):
                for ny in (y - 1, y, y + 1):
                    if (nx, ny) in cells:
                        group += cells.pop((nx, ny))
                        stack.append((nx, ny))
        mx, my = sum(p[0] for p in group) / len(group), sum(p[1] for p in group) / len(group)
        yield min(group, key=lambda p: (p[0] - mx) ** 2 + (p[1] - my) ** 2)


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    places, names = read(sys.argv[1])
    village = Nearest([p for p in places if p[2] <= 4])
    town = Nearest([p for p in places if p[2] <= 2])
    buckets, total = {}, 0

    def add(name, a, b, lat, lon, rank):
        text = [name.replace("|", " "), a if a != name else "", b if b not in (name, a) else ""]
        s = "|".join(text).encode("utf-8")
        while len(s) > 150:
            text[0] = text[0][:-1]
            s = "|".join(text).encode("utf-8")
        rec = struct.pack("<iiBB", round(lat * 1e6), round(lon * 1e6), rank, len(s)) + s
        w = words(name)
        keys = {x[:3] for x in w if x not in COMMON} or {x[:3] for x in w}
        for k in keys:
            buckets.setdefault(k, bytearray()).extend(rec)

    for lat, lon, rank, name in places:
        add(name, "", town(lat, lon) if rank > 2 else "", lat, lon, rank)
        total += 1
    for name, points in names.items():
        for lon, lat in clusters(points):
            add(name, village(lat, lon), town(lat, lon), lat, lon, 0)
            total += 1

    keys = sorted(buckets)
    with open(sys.argv[2], "wb") as f:
        pos = 8 + 16 * len(keys)
        table = bytearray()
        f.seek(pos)
        for k in keys:
            z = zlib.compress(bytes(buckets[k]), 6)
            table += struct.pack("<4sIII", k.encode("ascii"), pos, len(z), len(buckets[k]))
            f.write(z)
            pos += len(z)
        f.seek(0)
        f.write(b"VFD1" + struct.pack("<I", len(keys)) + table)
    big = max(keys, key=lambda k: len(buckets[k]))
    print("%d entries in %d buckets, %.1f MB; the largest is '%s' with %.1f MB unpacked"
          % (total, len(keys), pos / 1e6, big, len(buckets[big]) / 1e6))


if __name__ == "__main__":
    main()
