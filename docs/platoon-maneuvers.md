# Platoon maneuvers (GRAD-* scenarios)

A platoon of three or more cars on a 3-lane highway with an on-ramp and an off-ramp: CACC fed by
V2V beacons, joining, leaving, merging, and a braking comparison with and without V2V data.
Migrated from the team's earlier Plexe example `examples/grad`.

Plexe is not modified. The C++ in `src/grad/` is compiled into its own library, `libv2vgrad`, which
is loaded next to the Veins and Plexe libraries.

## Run

Set up the toolchain first ([setup.md](setup.md) for the `v2v` container). Then, from the repository root:

```sh
scripts/build.sh --request scenarios/requests/GRAD-JOIN-MIDDLE.json   # compiles src/grad, checks the config
scripts/run.sh   --request scenarios/requests/GRAD-JOIN-MIDDLE.json   # headless; output_dir is set in the request
python3 tools/summary.py  /tmp/v2v-runs/GRAD-JOIN-MIDDLE-seed0/JoinMiddle-0.sca     # beacons, lost frames, collisions
python3 tools/fcd_gaps.py /tmp/v2v-runs/GRAD-JOIN-MIDDLE-seed0/JoinMiddle-fcd.xml   # gaps and speeds
scripts/run_gui.sh JoinMiddle                                         # Qtenv + sumo-gui, for watching only
tests/integration/test_platoon_maneuvers.sh                           # runs all 11 and checks the outcome
```

`run.sh` refuses a non-empty output directory. If Qtenv reports "Authorization required" in Docker,
run `xhost +local:` on the host.

## Scenarios

Setup: 100 km/h, 5 m gaps, beacons at 10 Hz over 802.11p, frame error rate 0, 0.01 s step.

| Scenario | Config | What happens | Result (seed 0) |
|---|---|---|---|
| GRAD-PLATOON3 | `Platoon3` | leader speed oscillates by 10 km/h | gaps stay close to 5 m |
| GRAD-PLATOON3-NO-V2V | `Platoon3NoV2V` | same, CACC ignores the beacons | front gap grows from 5 to about 8 m |
| GRAD-BRAKING | `Braking` | leader brakes at 6 m/s² at t = 20 s | no collision, smallest gap 4.38 m |
| GRAD-BRAKING-NO-V2V | `BrakingNoV2V` | same, CACC ignores the beacons | car 1 hits the leader at 21.7 s, car 2 collides at 25.6 s |
| GRAD-BRAKING-ACC | `BrakingACC` | same, radar-only ACC, 1.2 s time gap | no collision, gaps of about 35 m |
| GRAD-JOIN-BACK | `JoinBack` | car 3 joins at the back (Plexe `JoinAtBack`) | order 0 1 2 3 |
| GRAD-JOIN-MIDDLE | `JoinMiddle` | car 3 joins behind the leader (`JoinInMiddle`) | order 0 3 1 2, no gap below 4.99 m |
| GRAD-LEAVE-MIDDLE | `LeaveMiddle` | car 1 of 4 leaves, the gap closes | order 0 2 3 |
| GRAD-LEAVE-EXIT | `LeaveExit` | the last car leaves and takes the off-ramp | completed |
| GRAD-PLATOON-EXIT | `PlatoonExit` | the platoon changes lane and takes the off-ramp | completed |
| GRAD-MERGE | `Merge` | a second 3-car platoon merges (Plexe `MergeAtBack`) | completed |

How to read these results:

- They are single runs without packet loss, not statistical evidence.
- The `NO-V2V` scenarios ignore V2V data completely. They are **not** packet-loss tests; the fair
  comparison for CACC is ACC.
- Join, leave and merge are negotiated by message. The platoon lane change and exit in
  `PlatoonExit` are commands at fixed times.
- `JoinMiddle` uses SUMO `tau` = 0.5 and lowers the joiner's ACC time gap to 0.3 s during the lane
  change. This relaxes SUMO's own gap check, so judge safety from the recorded gaps.

## Message sequences

Join in the middle: `JoinPlatoonRequest` → `JoinPlatoonResponse` → `OpenGap` (the car behind the gap
opens it to 30 m, at 2 m/s) → `MoveToPosition` → `MoveToPositionAck` → `JoinFormation` → lane change →
`JoinFormationAck` → `UpdatePlatoonFormation`. Set the position with `appl.joinPosition`.

Leave: `LeavePlatoonRequest` → `LeavePlatoonResponse` → switch to ACC and change lane →
`LeavePlatoonDone` → `UpdatePlatoonFormation`. Without an answer within 1 s the car stays in the platoon.

## CARLA replay

`tools/carla/replay_fcd.py` replays the recorded positions of a run in CARLA 0.9.11 (Python 3.7). It has
been tested only against a stand-in for CARLA's API, not in CARLA itself.

```sh
python tools/carla/replay_fcd.py <output_dir>/JoinMiddle-fcd.xml --view side --video videos/JoinMiddle
```

## Differences from `examples/grad`

Vehicle movement, beacon counts and collisions are identical for all 11 configurations (seed 0). Changed:

- `JoinInMiddle` is selected with `appl.joinPosition >= 1`; `appl.joinManeuver` stays `"JoinAtBack"`.
- Per-car vectors (`speed`, `distance`, ...) are now recorded, so `telemetry_*.csv` files are written.

## Not built yet

Packet-loss runs, automatic fallback to ACC, leader handover, negotiated platoon lane change,
a car joining from the on-ramp, and an outside car cutting in.
