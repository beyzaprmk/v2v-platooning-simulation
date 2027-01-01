#!/usr/bin/env python3
"""Print bumper-to-bumper gaps between platoon cars from a SUMO fcd-output file.

Usage: python3 tools/fcd_gaps.py <output_dir>/Platoon3-fcd.xml [--every 5]
Vehicles are ordered by x on each lane at each sampled time step, so this
works on the straight Plexe freeway (and on any road where x grows forward).
"""
import argparse
import xml.etree.ElementTree as ET
from collections import defaultdict

ap = argparse.ArgumentParser()
ap.add_argument("fcd")
ap.add_argument("--every", type=float, default=5.0, help="print every N seconds")
ap.add_argument("--length", type=float, default=4.0, help="vehicle length in m")
args = ap.parse_args()

min_gap = defaultdict(lambda: float("inf"))
next_print = 0.0
for _, el in ET.iterparse(args.fcd, events=("end",)):
    if el.tag != "timestep":
        continue
    t = float(el.get("time"))
    cars = [(float(v.get("x")), v.get("id").split(".")[-1], v.get("lane"), float(v.get("speed")))
            for v in el.findall("vehicle")]
    el.clear()
    by_lane = defaultdict(list)
    for x, vid, lane, spd in cars:
        by_lane[lane].append((x, vid, spd))
    rows = []
    for lane, vs in sorted(by_lane.items()):
        vs.sort(reverse=True)  # front first
        for (xf, idf, _), (xb, idb, _) in zip(vs, vs[1:]):
            gap = xf - xb - args.length
            min_gap[(idf, idb)] = min(min_gap[(idf, idb)], gap)
            rows.append(f"{idf}->{idb}:{gap:6.2f}m")
        rows.append(f"[lane {lane.split('_')[-1]}: " + " ".join(v[1] for v in vs) + "]")
    if t + 1e-9 >= next_print and cars:
        speeds = " ".join(f"{vid}={spd*3.6:5.1f}" for _, vid, _, spd in sorted(cars, reverse=True))
        print(f"t={t:6.1f}s  " + "  ".join(rows) + f"   km/h: {speeds}")
        next_print = t + args.every
print("\nSmallest gap seen per pair (front->back):")
for (f, b), g in sorted(min_gap.items()):
    print(f"  {f}->{b}: {g:.2f} m")
