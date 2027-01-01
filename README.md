# v2v-platooning-simulation

V2V platooning simulation based on SUMO 1.22.0, OMNeT++ 6.2.0, Veins 5.3.1
and Plexe 3.2.

## Status

| Scenario | Status |
|---|---|
| SCN-001 Baseline CACC | **implemented and executed** (see [implementation status](docs/architecture/implementation-status.md)) |
| WP3-SYNC-ACC synchronized acceleration (Plexe Sinusoidal example) | **implemented and executed**; partial (no speed-step / time-to-target metric) |
| WP3-LEADER-BRAKING leader hard braking (Plexe Braking example) | **implemented and executed**; partial (no DENM, no local emergency logic) |
| LPF-CACC | filter equation implemented and unit tested (`src/cacc/FirstOrderLowPassFilter.h`); **not integrated**, blocked on `tau_f` and policies |
| CAM, CACC-to-ACC fallback | **designed** ([decisions](docs/architecture/decisions.md)); implementation blocked on open decisions ([design §10](docs/architecture/wp3-control-and-messaging-design.md#10-open-decisions-blocking-items)) |
| DENM, emergency logic | **blocked** on open decisions |
| SCN-002 … SCN-007 | not started |
| GRAD-* platoon maneuvers (11 scenarios: join, leave, merge, exit, braking comparison) | **implemented and executed**, one seed, no packet loss (see [platoon maneuvers](docs/platoon-maneuvers.md)) |

SCN-001 is the Plexe 3.2 `examples/platooning` scenario (`SimpleScenario`,
8 vehicles, leader at constant 100 km/h), restricted to its CACC iteration.
It uses the ACC/CACC controllers, beaconing protocol and application
already in Plexe; this repository adds no controller code. The two WP3
leader-maneuver scenarios use the same setup with Plexe's Sinusoidal and
Braking leader behaviour. The control and messaging architecture, including
the verified actuator lag and the blocked items, is described in
[docs/architecture/wp3-control-and-messaging-design.md](docs/architecture/wp3-control-and-messaging-design.md).
Approved architectural decisions: [docs/architecture/decisions.md](docs/architecture/decisions.md).
Experiment designs (not yet executable): [docs/experiments/](docs/experiments/).
Apart from the header-only LPF (`src/cacc/FirstOrderLowPassFilter.h`, covered
by a unit test, not used by any scenario) and the platoon maneuvers in
`src/grad/`, the C++ files under `src/` are still empty placeholders and are
not compiled.

## Requirements

Run everything **inside the `sumo-project` container** (or another machine
with the same toolchain). Default locations, overridable by environment
variables:

| Component | Version | Variable | Default |
|---|---|---|---|
| SUMO | 1.22.0 | `SUMO_HOME` | `/opt/sumo-1.22.0` |
| OMNeT++ | 6.2.0 | `OMNETPP_ROOT` | `/opt/omnetpp-6.2.0` |
| Veins | 5.3.1 | `VEINS_HOME` | `/opt/veins-5.3.1` |
| Plexe | 3.2 | `PLEXE_HOME` | `/opt/plexe-3.2` |
| Python | 3 | — | `python3` on `PATH` (writes the run manifest) |

The scripts put SUMO and OMNeT++ on `PATH` themselves; the container's
default `PATH` includes neither.

**This repository is not mounted in the container.** The container mounts
`~/V2V-Project` at `/workspace`. Until that changes (a Docker change, outside
this repository), copy the repository in, for example:

```sh
# on the host, from the repository root
docker cp . sumo-project:/tmp/v2v-platooning-simulation
docker exec -it sumo-project bash
cd /tmp/v2v-platooning-simulation
```

## Build and run

From the repository root, inside the container:

```sh
scripts/environment_check.sh          # read-only toolchain check
scripts/build.sh                      # check toolchain, load libraries/NED/ini
scripts/run.sh --seed 0               # run SCN-001, repetition/seed 0
```

or `make check`, `make build`, `make run SEED=0 [OUTPUT_DIR=/path]`.

### `scripts/run.sh` options

| Option | Default | Meaning |
|---|---|---|
| `--scenario ID` | `SCN-001` | `SCN-001`, `WP3-SYNC-ACC` or `WP3-LEADER-BRAKING` |
| `--seed N` | `0` | OMNeT++ repetition N. The scenario ini (from Plexe) sets `seed-set = ${repetition}` and the SUMO seed `**.seed = ${repetition}`, so N is both |
| `--output-dir DIR` | `results/<ID>/<UTC time>_seed<N>` | must not exist or must be empty; must not contain spaces |

### Exit status

| Script | 0 | non-zero |
|---|---|---|
| `environment_check.sh` | all checks passed | 1: a component is missing, a library is not built or a version differs |
| `build.sh` | toolchain ok, and libraries, NED and ini load with exactly 1 run | 1 on any failure |
| `run.sh` | simulation finished and `.sca` written | `opp_run`'s own status if it failed (e.g. 133 for a runtime error with `debug-on-errors`); 3 if it exited 0 without writing results; 1 for usage/environment errors |
| `clean.sh` | done | 1: bad argument |

A version mismatch stops `build.sh` unless `V2V_ALLOW_VERSION_MISMATCH=1`.

## Outputs of one run

| File | Producer | Content |
|---|---|---|
| `<Config>_1_0.1_<seed>.vec` / `.vci` (e.g. `BaselineCACC_1_0.1_0.vec`) | Plexe/Veins modules (OMNeT++ vectors) | per vehicle (`node[i].appl`): `distance`, `relativeSpeed`, `speed`, `acceleration`, `controllerAcceleration`, `posx`, `posy`, `nodeId`; per vehicle (`node[i].prot`): `busyTime`, `collisions`, `leaderDelay`, `frontDelay` (+ id vectors); PHY `RadioState`, `RadioChannel` |
| `<Config>_1_0.1_<seed>.sca` | OMNeT++ scalars | `crashed` per vehicle, run attributes and iteration variables |
| `omnetpp.log` | Cmdenv | standard output and error |
| `sumo.log`, `sumo-error.log` | SUMO | SUMO message and error logs |
| `run_manifest.json` | `run.sh` | scenario, seed, command line, Git commit and dirty flag, toolchain versions, SHA-256 of input files, UTC start/end, exit status |

Measurement semantics are those of Plexe, not of this repository (see
[implementation status §6](docs/architecture/implementation-status.md)).
Export vectors with OMNeT++'s tool, e.g.
`opp_scavetool export -F CSV-R -o out.csv <run>/*.vec`.

## Layout

| Path | Content |
|---|---|
| `omnetpp/simulations/baseline_cacc/omnetpp.ini` | SCN-001 configuration (`[Config BaselineCACC]`) |
| `omnetpp/simulations/cacc_leader_maneuvers/omnetpp.ini` | `[Config SinusoidalCACC]`, `[Config BrakingCACC]`; includes and extends SCN-001 |
| `omnetpp/ned/Platooning.ned` | network `Platooning extends PlexeScenario` (from Plexe) |
| `sumo/networks/`, `sumo/routes/`, `sumo/configurations/` | freeway network, platoon vehicle type and route, SUMO config (from Plexe) |
| `veins/configurations/config.xml` | 802.11p PHY decider and path-loss model (from Plexe) |
| `scripts/` | `environment_check.sh`, `build.sh`, `run.sh`, `clean.sh`, `lib/common.sh` (shared setup, scenario registry) |
| `src/grad/` | platoon maneuvers and V2V-fed CACC app; built as `libv2vgrad` by `scripts/build_library.sh` |
| `omnetpp/simulations/platoon_maneuvers/omnetpp.ini` | the 11 GRAD-* configurations |
| `tools/` | `summary.py`, `fcd_gaps.py` (read one run), `carla/replay_fcd.py` (replay a run in CARLA 0.9.11) |
| `docker/v2v/` | Dockerfile of the `v2v` container, see [docs/setup.md](docs/setup.md) |
| `src/` | `cacc/FirstOrderLowPassFilter.h` (LPF equation, not integrated); otherwise empty placeholders for planned messaging, safety and FSM modules (not built) |
| `tests/integration/test_actuator_lag.sh` | checks that the SUMO first-order actuator lag is active (exit 0 = pass) |
| `tests/unit/run_unit_tests.sh` | builds and runs the C++ unit tests (LPF equation); needs only a C++17 compiler (exit 0 = pass) |
| `interfaces/` | JSON schemas: still empty, contract with `v2v-experiment-management` not defined |
| `docker/` | managed separately |

Files taken from Plexe carry their upstream licence headers (GPL-2.0-or-later
and, for the XML files, alternatively CC-BY-SA-4.0).
