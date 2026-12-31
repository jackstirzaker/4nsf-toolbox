#!/usr/bin/env python3
"""mkroute.py: build the offline road network (a .vrt file) for navclient from
an OpenStreetMap extract. Needs numpy and the osmium command line tool.

  mkroute.py great-britain-latest.osm.pbf gb.vrt

The file is cut into squares of a grid in degrees, read only as needed, in two
layers: 0 has every road, squares of 0.1 x 0.06 degrees; 1 has the way between
the junctions of the major roads (secondary and up), squares four times as
wide and eight times as high, for the middle of long trips.

Little endian. Header: "VRT3", then per layer u32 x0, y0, width, height, cell
width, cell height (degrees * 1e6), index offset; an index is width * height
pairs of u32 offset, u32 length. x = (lon + 180) / cell, y = (lat + 90) / cell.

A square: u32 nodes, records, shape points, string bytes, banned turns; u32 id[nodes]
(ascending); i32 lat, lon [nodes]; u32 first[nodes + 1]; the records leaving
those nodes; i32 lat, lon [shape points]; the banned turns, by node: u32 node id, u8
arriving bearing, u8 leaving bearing, u16 0; strings (offset 0 is empty).

A record (36 bytes), one for each direction a road may be driven:
u32 to (node id), i32 to_lat, to_lon, u32 shape (layer 1: the number, within
the layer 0 square of the start node, of the record the way begins with),
u32 name, u32 ref, u32 length in decimetres, u16 shape points, u8 km/h,
u8 flags, u8 leaving bearing, u8 arriving bearing (256 = a full turn), u16 0.
flags: 1 two-way, 2 shape stored backwards, 4 roundabout, 8 slip road,
16 major road, 32 through road (not residential or service).

Parts of the network with fewer than 200 roads are dropped. Turn restrictions
by way of a node are read; those by way of a road, or with conditions, and
ferries are not.

Map data (c) OpenStreetMap contributors, ODbL.
"""
import array
import os
import re
import struct
import subprocess
import sys
import tempfile
import time

import numpy as np

SPEED = {"motorway": 105, "trunk": 80, "primary": 65, "secondary": 55, "tertiary": 45, "unclassified": 38,
         "residential": 28, "living_street": 10, "service": 12, "motorway_link": 60, "trunk_link": 50,
         "primary_link": 45, "secondary_link": 40, "tertiary_link": 35}
MAJOR_ROADS = {"motorway", "trunk", "primary", "secondary", "motorway_link", "trunk_link", "primary_link",
               "secondary_link"}
TWOWAY, REVERSED, ROUNDABOUT, LINK, MAJOR, THROUGH = 1, 2, 4, 8, 16, 32
SIDE_ROADS = {"residential", "living_street", "service"}
FWD, BACK = 1, 2
CELL = ((100000, 60000), (800000, 480000))
SPLIT_M = 3000.0                    # a layer 1 way is cut about this often

REC = np.dtype([("to", "<u4"), ("tlat", "<i4"), ("tlon", "<i4"), ("shape", "<u4"), ("name", "<u4"), ("ref", "<u4"),
                ("len", "<u4"), ("nshape", "<u2"), ("kmh", "u1"), ("flags", "u1"), ("bout", "u1"), ("bin", "u1"),
                ("pad", "<u2")])

start_time = time.time()


def say(msg):
    print("%5.0f s  %s" % (time.time() - start_time, msg), flush=True)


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


def read(path):
    """the extract as flat arrays: nodes, and the drivable ways"""
    nid, nlat, nlon = array.array("q"), array.array("i"), array.array("i")
    refs, wstart = array.array("q"), array.array("q", [0])
    wname, wref, wspeed, wdir, wflag = (array.array("i") for _ in range(5))
    strings, names = {"": 0}, [""]
    wid, turns, skipped = array.array("q"), [], {"by way": 0, "conditional": 0}

    def string(s):
        if s not in strings:
            strings[s] = len(names)
            names.append(s)
        return strings[s]

    with open(path, encoding="utf-8") as f:
        for line in f:
            if line[0] == "n":
                parts = line.split()
                x = y = None
                for p in parts[1:]:
                    if p[0] == "x" and len(p) > 1:
                        x = float(p[1:])
                    elif p[0] == "y" and len(p) > 1:
                        y = float(p[1:])
                if x is not None and y is not None:
                    nid.append(int(parts[0][1:]))
                    nlat.append(round(y * 1e6))
                    nlon.append(round(x * 1e6))
            elif line[0] == "w":
                tags, way = {}, []
                for p in line.split()[1:]:
                    if p[0] == "T" and len(p) > 1:
                        tags = dict((unescape(k), unescape(v)) for k, _, v in
                                    (kv.partition("=") for kv in p[1:].split(",")))
                    elif p[0] == "N" and len(p) > 1:
                        way = [int(r[1:].split("x")[0]) for r in p[1:].split(",")]
                if not drivable(tags) or len(way) < 2:
                    continue
                wid.append(int(line.split(" ", 1)[0][1:]))
                refs.extend(way)
                wstart.append(len(refs))
                wname.append(string(tags.get("name", "")))
                wref.append(string(tags.get("ref", "")))
                wspeed.append(speed_of(tags))
                wdir.append(direction(tags))
                wflag.append((ROUNDABOUT if tags.get("junction") in ("roundabout", "circular") else 0) |
                             (LINK if tags["highway"].endswith("_link") else 0) |
                             (MAJOR if tags["highway"] in MAJOR_ROADS else 0) |
                             (0 if tags["highway"] in SIDE_ROADS else THROUGH))
            elif line[0] == "r":
                tags, members = {}, []
                for p in line.split()[1:]:
                    if p[0] == "T" and len(p) > 1:
                        tags = dict((unescape(k), unescape(v)) for k, _, v in
                                    (kv.partition("=") for kv in p[1:].split(",")))
                    elif p[0] == "M" and len(p) > 1:
                        members = [(m.partition("@")[0], m.partition("@")[2]) for m in p[1:].split(",")]
                if tags.get("type") != "restriction":
                    continue
                rule = tags.get("restriction:motorcar") or tags.get("restriction:motor_vehicle") or tags.get("restriction")
                if not rule:
                    skipped["conditional"] += any(k.endswith(":conditional") for k in tags)
                    continue
                excepted = tags.get("except", "").split(";")
                if not rule.startswith(("no_", "only_")) or {"motorcar", "motor_vehicle"} & set(excepted):
                    continue
                part = lambda role, kind: [int(m[1:]) for m, r in members if r == role and m[0] == kind]
                via = part("via", "n")
                if len(via) != 1:
                    skipped["by way"] += 1
                    continue
                for f_way in part("from", "w"):
                    for t_way in part("to", "w"):
                        turns.append((rule, f_way, via[0], t_way))
    npa = lambda a, t: np.frombuffer(a, dtype=t) if len(a) else np.zeros(0, t)
    return (npa(nid, np.int64), npa(nlat, np.int32), npa(nlon, np.int32), npa(refs, np.int64),
            npa(wstart, np.int64), tuple(npa(a, np.int32) for a in (wname, wref, wspeed, wdir, wflag)), names,
            npa(wid, np.int64), turns, skipped)


def turn_bans(turns, find_node, recs, tail, head, rec_way):
    """the turn restrictions as (junction, arriving bearing, leaving bearing) that may not be taken"""
    nodes = {}
    for rule, f_way, via, t_way in turns:
        v = find_node(via)
        if v is not None:
            nodes.setdefault(v, []).append((rule, f_way, t_way))
    into, out_of = {}, {}
    for table, end in ((into, head), (out_of, tail)):
        for i in np.flatnonzero(np.isin(end, np.fromiter(nodes, np.int64, len(nodes)))).tolist():
            table.setdefault(int(end[i]), []).append(i)
    bin_, bout, way = recs["bin"], recs["bout"], rec_way
    bans = set()
    for v, rules in nodes.items():
        for rule, f_way, t_way in rules:
            arriving = [i for i in into.get(v, ()) if way[i] == f_way]
            leaving = [i for i in out_of.get(v, ()) if way[i] == t_way]
            pairs = [(i, o) for i in arriving for o in leaving]
            if len(pairs) > 1:          # a way that goes on through the junction: the rule's name says which
                want = {"left": -64, "right": 64, "straight": 0, "u": 128}[rule.split("_")[1]] \
                    if rule.split("_")[1] in ("left", "right", "straight", "u") else None
                if want is None:
                    continue
                off = lambda p: abs((int(bout[p[1]]) - int(bin_[p[0]]) - want + 128) % 256 - 128)
                best = min(pairs, key=off)
                if off(best) > 48:
                    continue
                pairs = [best]
            for i, o in pairs:
                if rule.startswith("no_"):
                    bans.add((v, int(bin_[i]), int(bout[o])))
                else:
                    bans.update((v, int(bin_[i]), int(bout[x])) for x in out_of.get(v, ()) if bout[x] != bout[o])
    return np.array(sorted(bans), np.int64).reshape(-1, 3)


def bearing(lat1, lon1, lat2, lon2):
    dx = (lon2 - lon1) * np.cos(np.radians(lat1 / 1e6))
    return np.mod(np.round(np.arctan2(dx, (lat2 - lat1).astype(float)) * 128 / np.pi), 256).astype(np.uint8)


def ranges(starts, counts):
    """the numbers starts[i] .. starts[i] + counts[i] - 1, one after the other"""
    total = int(counts.sum())
    if not total:
        return np.zeros(0, np.int64)
    out = np.ones(total, np.int64)
    keep = counts > 0
    starts, counts = starts[keep], counts[keep]
    at = np.cumsum(counts) - counts
    out[at] = starts
    out[at[1:]] -= starts[:-1] + counts[:-1] - 1
    return np.cumsum(out)


def write_layer(f, layer, nodes, nlat, nlon, tail, recs, shape_start, shlat, shlon, names, bans):
    """nodes: ids present in this layer; tail: start node of each record, records sorted by it
    within a square. Returns the header entry and, for each record, its number in its square."""
    cw, ch = CELL[layer]
    tx = (nlon[nodes].astype(np.int64) + 180000000) // cw
    ty = (nlat[nodes].astype(np.int64) + 90000000) // ch
    x0, y0 = int(tx.min()), int(ty.min())
    w, h = int(tx.max()) - x0 + 1, int(ty.max()) - y0 + 1
    cell = (ty - y0) * w + (tx - x0)
    order = np.lexsort((nodes, cell))
    nodes, cell = nodes[order], cell[order]
    index_at = f.tell()
    f.write(bytes(w * h * 8))
    index = bytearray(w * h * 8)
    number = np.zeros(len(recs), np.int64)

    cell_of_node = np.full(len(nlat), -1, np.int64)
    cell_of_node[nodes] = cell
    rank = np.zeros(len(nlat), np.int64)
    rank[nodes] = np.arange(len(nodes))
    rec_order = np.lexsort((np.arange(len(recs)), rank[tail]))       # by square, then node
    rec_cell = cell_of_node[tail][rec_order]
    bans = bans[cell_of_node[bans[:, 0]] >= 0]
    bans = bans[np.lexsort((bans[:, 2], bans[:, 1], bans[:, 0], cell_of_node[bans[:, 0]]))]
    ban_cell = cell_of_node[bans[:, 0]]
    packed = np.zeros(len(bans), np.dtype([("node", "<u4"), ("bin", "u1"), ("bout", "u1"), ("pad", "<u2")]))
    packed["node"], packed["bin"], packed["bout"] = bans[:, 0], bans[:, 1], bans[:, 2]
    cuts = np.concatenate([[0], np.flatnonzero(np.diff(cell)) + 1, [len(nodes)]])
    for a, b in zip(cuts[:-1], cuts[1:]):
        c = int(cell[a])
        here = nodes[a:b]
        lo, hi = np.searchsorted(rec_cell, c), np.searchsorted(rec_cell, c, side="right")
        which = rec_order[lo:hi]
        out = recs[which].copy()
        number[which] = np.arange(len(which))
        first = np.searchsorted(rank[tail[which]], np.arange(a, b + 1))
        blob = bytearray(1)
        shape = np.zeros(0, np.int64)
        if layer == 0:
            # both directions of a road share one run of shape points
            count = out["nshape"].astype(np.int64)
            begin = shape_start[which]
            uniq, where = np.unique(begin, return_index=True)
            has = count[where] > 0
            uniq, ucount = uniq[has], count[where][has]
            shape = ranges(uniq, ucount)
            local = np.cumsum(ucount) - ucount
            out["shape"] = 0
            out["shape"][count > 0] = local[np.searchsorted(uniq, begin[count > 0])]
            offset = {0: 0}
            for field in ("name", "ref"):
                ids, inverse = np.unique(out[field], return_inverse=True)
                pos = np.zeros(len(ids), np.uint32)
                for i, sid in enumerate(ids.tolist()):
                    if sid not in offset:
                        offset[sid] = len(blob)
                        blob += names[sid].encode("utf-8")[:90].decode("utf-8", "ignore").encode("utf-8") + b"\0"
                    pos[i] = offset[sid]
                out[field] = pos[inverse]
        while len(blob) % 4:
            blob.append(0)
        at = f.tell()
        mine = packed[np.searchsorted(ban_cell, c):np.searchsorted(ban_cell, c, side="right")]
        f.write(struct.pack("<IIIII", len(here), len(out), len(shape), len(blob), len(mine)))
        f.write(here.astype("<u4").tobytes())
        f.write(np.column_stack([nlat[here], nlon[here]]).astype("<i4").tobytes())
        f.write(first.astype("<u4").tobytes())
        f.write(out.tobytes())
        f.write(np.column_stack([shlat[shape], shlon[shape]]).astype("<i4").tobytes())
        f.write(mine.tobytes())
        f.write(blob)
        struct.pack_into("<II", index, c * 8, at, f.tell() - at)
    end = f.tell()
    f.seek(index_at)
    f.write(index)
    f.seek(end)
    return (x0, y0, w, h, cw, ch, index_at), number


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    extract, output = sys.argv[1:]
    with tempfile.TemporaryDirectory(dir=os.path.dirname(os.path.abspath(output))) as tmp:
        filtered = os.path.join(tmp, "roads.osm.pbf")
        opl = os.path.join(tmp, "roads.opl")
        say("filtering the extract")
        subprocess.run(["osmium", "tags-filter", "-o", filtered, extract, "w/highway=" + ",".join(SPEED), "r/type=restriction"], check=True)
        subprocess.run(["osmium", "cat", "-f", "opl", "-o", opl, filtered], check=True)
        say("reading")
        nid, nlat, nlon, refs, wstart, (wname, wref, wspeed, wdir, wflag), names, wid, turns, skipped = read(opl)

    say("cutting %d ways at the junctions" % (len(wstart) - 1))
    order = np.argsort(nid, kind="stable")
    nid, nlat, nlon = nid[order], nlat[order], nlon[order]
    at = np.searchsorted(nid, refs)
    at[at >= len(nid)] = 0
    known = nid[at] == refs
    way = np.repeat(np.arange(len(wstart) - 1), np.diff(wstart))
    at, way = at[known], way[known]
    first = np.concatenate([[True], way[1:] != way[:-1]])
    last = np.concatenate([way[1:] != way[:-1], [True]])
    uses = np.bincount(at, minlength=len(nid)) + np.bincount(at[first | last], minlength=len(nid))
    cut = first | last | (uses[at] > 1)
    pos = np.flatnonzero(cut)
    same = way[pos[1:]] == way[pos[:-1]]
    ea, eb = pos[:-1][same], pos[1:][same]                  # a road piece: points ea .. eb of the list
    keep = (eb - ea) < 60000
    ea, eb = ea[keep], eb[keep]
    plat, plon = nlat[at], nlon[at]
    dy = np.diff(plat.astype(np.int64))
    dx = np.diff(plon.astype(np.int64)) * np.cos(np.radians((plat[1:] + plat[:-1].astype(float)) / 2e6))
    cum = np.concatenate([[0.0], np.cumsum(np.hypot(dy, dx) * 0.11132)])
    length = cum[eb] - cum[ea]

    say("%d road pieces; dropping small separate parts" % len(ea))
    ends = np.unique(np.concatenate([at[ea], at[eb]]))
    ja = np.searchsorted(ends, at[ea])
    jb = np.searchsorted(ends, at[eb])
    parent = list(range(len(ends)))

    def find(x):
        while parent[x] != x:
            parent[x] = parent[parent[x]]
            x = parent[x]
        return x

    for a, b in zip(ja.tolist(), jb.tolist()):
        parent[find(a)] = find(b)
    root = np.array([find(x) for x in range(len(ends))])
    size = np.bincount(root[ja], minlength=len(ends))
    limit = min(200, int(size.max()))
    keep = size[root[ja]] >= limit
    ea, eb, ja, jb, length = ea[keep], eb[keep], ja[keep], jb[keep], length[keep]

    used = np.unique(np.concatenate([ja, jb]))
    lat, lon = nlat[ends[used]], nlon[ends[used]]
    a = np.searchsorted(used, ja)
    b = np.searchsorted(used, jb)
    # number the junctions square by square, so that neighbours have numbers close together
    order = np.lexsort(((lon.astype(np.int64) + 180000000) // CELL[0][0], (lat.astype(np.int64) + 90000000) // CELL[0][1]))
    renum = np.empty_like(order)
    renum[order] = np.arange(len(order))
    lat, lon, a, b = lat[order], lon[order], renum[a], renum[b]

    say("%d junctions; laying out the directions" % len(lat))
    w = way[ea]
    d, flags = wdir[w], wflag[w]
    two = d == (FWD | BACK)
    nshape = eb - ea - 1
    sel_f, sel_b = np.flatnonzero(d & FWD), np.flatnonzero(d & BACK)
    edge = np.concatenate([sel_f, sel_b])
    back = np.concatenate([np.zeros(len(sel_f), bool), np.ones(len(sel_b), bool)])
    tail = np.where(back, b[edge], a[edge])
    head = np.where(back, a[edge], b[edge])
    recs = np.zeros(len(edge), REC)
    recs["to"], recs["tlat"], recs["tlon"] = head, lat[head], lon[head]
    recs["name"], recs["ref"] = wname[w[edge]], wref[w[edge]]
    recs["len"] = np.maximum(1, (length[edge] * 10).astype(np.int64))
    recs["nshape"] = nshape[edge]
    recs["kmh"] = wspeed[w[edge]]
    recs["flags"] = flags[edge] | np.where(two[edge], TWOWAY, 0) | np.where(back, REVERSED, 0)
    for field, offset in (("bout", 0), ("bin", 1)):
        # over the first (or last) piece of the shape, as driven
        if not offset:
            p = np.where(back, eb[edge], ea[edge])
            q = np.where(back, eb[edge] - 1, ea[edge] + 1)
        else:
            p = np.where(back, ea[edge] + 1, eb[edge] - 1)
            q = np.where(back, ea[edge], eb[edge])
        recs[field] = bearing(plat[p], plon[p], plat[q], plon[q])
    shape_start = ea[edge] + 1
    by_tail = np.argsort(tail, kind="stable")
    recs, tail, head, shape_start = recs[by_tail], tail[by_tail], head[by_tail], shape_start[by_tail]

    def find_node(osm_id):
        """the junction number of an OSM node, or None when it is not one"""
        k = np.searchsorted(nid, osm_id)
        if k >= len(nid) or nid[k] != osm_id:
            return None
        j = np.searchsorted(ends, k)
        if j >= len(ends) or ends[j] != k:
            return None
        u = np.searchsorted(used, j)
        return int(renum[u]) if u < len(used) and used[u] == j else None

    bans = turn_bans(turns, find_node, recs, tail, head, wid[w[edge]][by_tail])
    say("%d turn restrictions, %d banned turns; left out: %d by way of another road, %d with conditions" %
        (len(turns), len(bans), skipped["by way"], skipped["conditional"]))

    say("joining the major roads")
    n = len(lat)
    major = np.flatnonzero(recs["flags"] & MAJOR)
    out_of, neighbours = {}, {}
    mt, mh = tail[major].tolist(), head[major].tolist()
    for i, t, h in zip(major.tolist(), mt, mh):
        out_of.setdefault(t, []).append((i, h))
        neighbours.setdefault(t, set()).add(h)
        neighbours.setdefault(h, set()).add(t)
    into = set(zip(mt, mh))
    junction = set()
    for v, near in neighbours.items():
        leaving = [h for _, h in out_of.get(v, ())]
        if len(near) != 2 or v in near or len(set(leaving)) != len(leaving):
            junction.add(v)
            continue
        x, y = near
        if ((x, v) in into and y not in leaving) or ((y, v) in into and x not in leaving):
            junction.add(v)
    junction.update(v for v in np.unique(bans[:, 0]).tolist() if v in neighbours)
    length_m = (recs["len"] / 10.0).tolist()
    seconds = (recs["len"] * 0.36 / recs["kmh"]).tolist()
    bout, bin_, head_l = recs["bout"].tolist(), recs["bin"].tolist(), head.tolist()

    def walk(start, rec):
        """follow a major road until the next junction; returns (end, metres, seconds, last record)"""
        prev, v, m, s, steps = start, head_l[rec], length_m[rec], seconds[rec], []
        while v not in junction and v != start:
            onward = [(i, h) for i, h in out_of.get(v, ()) if h != prev]
            if len(onward) != 1:
                break
            steps.append((v, m))
            rec, h = onward[0]
            prev, v = v, h
            m += length_m[rec]
            s += seconds[rec]
        return v, m, s, rec, steps

    # cut long ways, so that the search can change layer close to where it should
    for start in list(junction):
        for rec, _ in out_of.get(start, ()):
            last_cut = 0.0
            for v, m in walk(start, rec)[4]:
                if m - last_cut >= SPLIT_M:
                    junction.add(v)
                    last_cut = m
    up_tail, up, begin = [], [], []
    for start in sorted(junction):
        for rec, _ in out_of.get(start, ()):
            v, m, s, last, _ = walk(start, rec)
            if v == start:
                continue
            up_tail.append(start)
            begin.append(rec)
            up.append((v, int(lat[v]), int(lon[v]), 0, 0, 0, max(1, int(m * 10)), 0,
                       max(1, min(255, int(round(m * 3.6 / max(s, 0.1))))), int(recs["flags"][rec]) & (MAJOR | LINK),
                       bout[rec], bin_[last], 0))
    up = np.array(up, REC)
    up_tail = np.array(up_tail, np.int64)
    up_nodes = np.unique(np.concatenate([up_tail, up["to"].astype(np.int64)]))

    say("writing")
    header = 4 + 2 * 28
    with open(output, "wb") as f:
        f.seek(header)
        h0, number = write_layer(f, 0, np.arange(n), lat, lon, tail, recs, shape_start, plat, plon, names, bans)
        up["shape"] = number[np.array(begin, np.int64)]
        h1, _ = write_layer(f, 1, up_nodes, lat, lon, up_tail, up, None, plat[:0], plon[:0], names, bans)
        size = f.tell()
        f.seek(0)
        f.write(b"VRT3" + struct.pack("<7I", *h0) + struct.pack("<7I", *h1))
    say("%d junctions, %d records, %d major ways; %s is %.1f MB" % (n, len(recs), len(up), output, size / 1e6))
    if size >= 2 ** 31:
        sys.exit("too large for the reader")


if __name__ == "__main__":
    main()
