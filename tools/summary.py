#!/usr/bin/env python3
"""One-screen summary of a platoon_maneuvers run: V2V counters and crashes.

Usage : python3 tools/summary.py <output_dir>/Platoon3-0.sca
       python3 tools/summary.py <output_dir>/*.sca

For every car it prints how many platooning beacons it received in total,
from its platoon leader and from the car right in front, how many it sent,
how many frames were lost, and any collision SUMO saw. A follower that got
~10 beacons/s from its leader and front car is driving its CACC on V2V data.
"""
import os
import re
import sys
from collections import defaultdict

WANTED = {
    "beaconsTotal": "rx total",
    "beaconsFromLeader": "rx leader",
    "beaconsFromFront": "rx front",
    "SentPackets": "tx",
    "TotalLostPackets": "lost",
}

for path in sys.argv[1:]:
    cars = defaultdict(dict)
    for line in open(path):
        m = re.match(r"scalar\s+\S*node\[(\d+)\]\.\S+\s+(\S+)\s+(\S+)", line)
        if m and m.group(2) in WANTED:
            cars[int(m.group(1))][m.group(2)] = float(m.group(3))
    print(f"== {path}")
    print("car " + "".join(f"{v:>10}" for v in WANTED.values()))
    for car in sorted(cars):
        row = cars[car]
        print(f"{car:>3} " + "".join(f"{row.get(k, float('nan')):>10.0f}" for k in WANTED))
    # SUMO's own collision log (written because omnetpp.ini passes
    # --collision-output <output_dir>/<config>-collisions.xml to SUMO)
    coll = os.path.join(os.path.dirname(path), re.sub(r"-\d+\.sca$", "", os.path.basename(path)) + "-collisions.xml")
    if os.path.exists(coll):
        hits = re.findall(r'<collision time="([\d.]+)"[^>]*collider="([^"]+)"[^>]*victim="([^"]+)"', open(coll).read())
        if hits:
            first = {}
            for t, a, b in hits:
                first.setdefault((a.split(".")[-1], b.split(".")[-1]), t)
            print("collisions: " + ", ".join(f"car {a} hit car {b} at t={float(t):.1f}s" for (a, b), t in first.items()))
        else:
            print("collisions: none")
    else:
        print("collisions: (no collision file)")
    print()
