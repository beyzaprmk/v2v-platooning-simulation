# Implementation Status

Last updated: 2026-12-20 (WP3-001 Baseline CACC; WP3-ARCH-001 Plexe-based control and messaging;
WP3-ARCH-002 approved decisions WP3-ADR v1, see [decisions.md](decisions.md)).
Base commit: `c975431` ("chore: establish arc"). Changes of WP3-001 are
uncommitted at the time of writing.

## 1. Summary

| Item | Status |
|---|---|
| SCN-001 Baseline CACC | implemented; built, executed and outputs inspected (§5) |
| WP3-SYNC-ACC, WP3-LEADER-BRAKING | implemented and executed (WP3-ARCH-001); partial, see [design doc §9](wp3-control-and-messaging-design.md) |
| First-order actuator lag | verified: existing SUMO `FirstOrderLagModel` (`tests/integration/test_actuator_lag.sh`) |
| LPF-CACC (ADR-WP3-003) | filter equation implemented, compiled (g++ 13.3), unit tested; beacon-path integration designed, **not implemented** (blocked: D1, D14–D17, D22) |
| CAM (ADR-WP3-002) | parallel path designed; **not implemented** (blocked: D3, D4, D13, D20) |
| CACC-to-ACC fallback (ADR-WP3-005/006) | designed; **not implemented** (blocked: D8–D10, D15, D18, D19) |
| DENM, emergency logic | blocked on open decisions ([design doc §10](wp3-control-and-messaging-design.md)) |
| EXP-WP3-LPF-TUNING, EXP-WP3-FALLBACK | designed ([../experiments/](../experiments/)); not executable |
| SCN-002 … SCN-007 | not started |
| Own C++ code | `src/cacc/FirstOrderLowPassFilter.h` (header-only, used only by `tests/unit`); `src/messaging`, `src/safety`, `src/fsm`: empty placeholders, not compiled; `src/cacc/ACCController.*` and `CACCController.*` removed in WP3-ARCH-001 (empty; would duplicate the Plexe controllers) |
| `interfaces/*.schema.json` | empty (not valid JSON); contract undefined |
| Build / run / environment / clean scripts | implemented, tested (§5) |

Before WP3-001 every tracked file of the repository was empty (0 bytes).

## 2. SCN-001 source and parameters

Reference: Plexe 3.2, `examples/platooning`, commit
`c2d70affff2aaf44bb66f980469d0c67fb2c0620` (tag `plexe-3.2`), read from
`/opt/plexe-3.2` in the `sumo-project` container. Files were taken from the
**committed** version (`git show HEAD:`), because the working copy in the
container has a local edit (`*.manager.command` in `[Config Platooning]`).

| Repository file | Upstream file | Change |
|---|---|---|
| `sumo/networks/freeway.net.xml` | `sumocfg/freeway.net.xml` | none (SHA-256 identical) |
| `sumo/routes/freeway.rou.xml` | `sumocfg/freeway.rou.xml` | none |
| `sumo/configurations/freeway.gui.xml` | `sumocfg/freeway.gui.xml` | none |
| `sumo/configurations/freeway.sumo.cfg` | `sumocfg/freeway.sumo.cfg` | `net-file`, `route-files` paths only |
| `veins/configurations/config.xml` | `config.xml` | none |
| `omnetpp/ned/Platooning.ned` | `Platooning.ned` | none |
| `omnetpp/simulations/baseline_cacc/omnetpp.ini` | `omnetpp.ini` | see below |

`omnetpp.ini`: the `[General]` section is upstream's, verbatim, except
the `config.xml` and SUMO config paths and the removal of
`*.manager.launchConfig` (a parameter of `TraCIScenarioManagerLaunchd` only;
`PlexeScenario` uses `PlexeScenarioManagerForker`, so it has no effect
upstream either). `[Config BaselineCACC]` reproduces upstream
`[Config Platooning]` + `[Config PlatooningNoGui]` (SimpleScenario,
`sumo` without GUI, `ignoreGuiCommands`) and adds
`constraint = $sController == "CACC"` to keep the single CACC iteration.
No parameter value was added or changed.

Effective parameters of the run (from `opp_run -q runs` and the `.sca` file):

| Parameter | Value | Defined in |
|---|---|---|
| vehicles / platoon size / lanes | 8 / 8 / 1 | ini `nCars`, `platoonSize`, `nLanes` |
| follower controller | CACC (`controller=1`) | ini `traffic.controller` |
| leader controller | ACC, headway `leaderHeadway` = 1.2 s | Plexe `PlatoonsTrafficManager` assigns ACC to position 0 |
| CACC C1, ξ, ωn, spacing | 0.5, 1, 0.2 Hz, 5 m | ini `scenario.cacc*` |
| engine lag τ | 0.5 s, `useRealisticEngine = false` | ini |
| transmitted acceleration | controller acceleration (`useControllerAcceleration = true`) | ini |
| leader speed / insertion speed | 100 km/h | ini `leaderSpeed` |
| insertion distance / headway | 5 m / 0 s (steady state) | ini, CACC iteration |
| beacon interval / AC / size | 0.1 s / 4 / 200 B | ini `prot.*` |
| 802.11p | 6 Mbps, 100 mW, ACKs on, frame error rate 0, noise floor −95 dBm, min power −94 dBm | ini `nic.*` |
| path loss | SimplePathlossModel α = 2.0, 5.89 GHz | `config.xml` |
| SUMO step / TraCI update | 0.01 s / 0.01 s | `freeway.sumo.cfg`, ini `manager.updateInterval` |
| simulated time | 60 s | ini `sim-time-limit` |
| seeds | `seed-set = ${repetition}`, SUMO `--seed ${repetition}` | ini |

## 3. Architecture of a run

```
scripts/run.sh
  └─ opp_run -l libveins -l libplexe -n veins;plexe;omnetpp/ned  (Cmdenv)
       └─ network Platooning (extends org.car2x.plexe.PlexeScenario)
            ├─ manager: PlexeScenarioManagerForker ── forks `sumo --remote-port … --seed … -c freeway.sumo.cfg`, TraCI
            ├─ traffic: PlatoonsTrafficManager ── inserts 8 vehicles at t = 1 s
            └─ node[i]: PlatoonCar
                 ├─ scenario: SimpleScenario (controller parameters → SUMO CC model)
                 ├─ prot: SimplePlatooningBeaconing (802.11p beacons every 0.1 s)
                 └─ appl: SimplePlatooningApp (passes received data to the CC model, records vectors)
```

The ACC/CACC control laws run inside SUMO's `CC` car-following model
(`carFollowModel="CC"` in `freeway.rou.xml`), configured and fed by Plexe
over TraCI. The CACC uses data received over V2V: on each beacon from the
leader or the front vehicle, `SimplePlatooningApp` (Plexe
`src/plexe/apps/SimplePlatooningApp.cc`, lines 62 and 66) passes its
controller acceleration, acceleration, speed, position and time stamp to SUMO
with `setLeaderVehicleData` / `setFrontVehicleData`.

## 4. Scripts

See README.md for usage. Behaviour verified in §5:

- `environment_check.sh`: read-only; checks SUMO, OMNeT++, Veins and Plexe
  versions against 1.22.0 / 6.2.0 / 5.3.1 / 3.2, checks that `libveins.so`
  and `libplexe.so` exist, and checks `python3`.
- `build.sh`: runs the environment check, then `opp_run -q numruns` and
  `-q runs` to load the libraries, NED and ini and to require exactly
  1 run. Nothing is compiled: there is no own C++ in this milestone.
- `run.sh`: runs one repetition, writes all outputs to one directory,
  writes `run_manifest.json` even if the run fails, and propagates the
  exit status.
- `clean.sh`: removes stray outputs in scenario directories; `--results`
  also removes `<repo>/results/`.

## 5. Verification evidence (2026-12-20, `sumo-project` container, aarch64)

The repository was copied to `/tmp/v2v-platooning-simulation` in the
container with `docker cp` (it is not mounted there).

| Test | Command | Result |
|---|---|---|
| Toolchain | `scripts/environment_check.sh` | exit 0; SUMO 1.22.0, OMNeT++ 6.2.0, Veins 5.3.1, Plexe 3.2, both libraries found |
| Build | `scripts/build.sh` / `make build` | exit 0; `Number of runs: 1`; run 0 = `$controller=1, $headway=0.1, $sController="CACC", $0=5, $1=0, …` |
| Run | `scripts/run.sh --seed 0`, `make run SEED=0` | exit 0, ≈ 5 s wall time |
| SUMO executed | `sumo.log` | `Starting server on port …`, `Simulation version 1.22.0 started`, `Simulation ended at time: 60.00`, `Reason: TraCI requested termination`, `Inserted: 8`; `sumo-error.log` empty |
| OMNeT++ completed | `omnetpp.log` | `Simulation time limit reached -- at t=60s, event #322114`, `Calling finish()`, `End.` |
| Vehicles created | `.vec` | vectors from `node[0]` … `node[7]`; `.sca`: `crashed = 0` for all 8 |
| Plausibility | `opp_scavetool export` of `distance`, `speed`, `controllerAcceleration` | followers: distance 4.9996–5.0001 m (CACC spacing 5 m); all: speed 27.7777–27.7800 m/s (100 km/h); \|u\| ≤ 0.0022 m/s²; leader distance −1 (no front vehicle); 589 samples, t = 1.11–59.91 s |
| Determinism | seed 0 run twice, `.vec` compared without date/process attributes | identical |
| Seed effect | seed 0 vs seed 1 | data differ; `.sca` `seedset 1`, `repetition 1` |
| Failure propagation | earlier defect (unquoted string on the command line) | opp_run runtime error → `run.sh` exit 133, log and manifest written |
| Usage errors | non-empty output dir, `--seed x`, unknown scenario, unknown option, `SUMO_HOME=/nonexistent` | exit 1 each |
| Build failures | `SUMO_HOME=/nonexistent build.sh`, `build.sh SCN-009` | exit 1 |
| Env failure | `PLEXE_HOME=/nonexistent environment_check.sh` | exit 1 |
| Clean | `clean.sh`, `clean.sh --bad` | exit 0 (removed stray `results/` and `*.log`), exit 1 |

Evidence of one verified run is on the host in `results/SCN-001/`
(Git-ignored): `.vec`, `.vci`, `.sca`, `omnetpp.log`, `sumo.log`,
`sumo-error.log`, `run_manifest.json`.

Not tested: `shellcheck` (not installed); runs on a machine other than this
container.

## 6. Measurement availability for SCN-001

Only what Plexe records is produced; no measurement was defined here.

| Required (WP3 §6) | Available | Source / note |
|---|---|---|
| simulation time | yes | vector time stamps |
| vehicle id | yes | module index `node[i]` and `nodeId` vector (Plexe position id) |
| speed, acceleration, position | yes | `speed`, `acceleration`, `posx`, `posy` (`BaseApp::logVehicleData`, every 0.1 s) |
| inter-vehicle distance, relative speed | yes | `distance`, `relativeSpeed` from the SUMO CC radar (`getRadarMeasurements`); −1 when there is no front vehicle |
| control output | yes | `controllerAcceleration` (`VEHICLE_DATA.u`) |
| desired spacing | no | not recorded; by configuration 5 m for CACC (headway 0) |
| controller mode, fallback status | no | not recorded; there is no fallback logic in this scenario |
| per-message sender/receiver/sequence/timestamps | no | not recorded by Plexe |
| `leaderDelay`, `frontDelay` | yes | **time between consecutive beacons received** from the leader / front vehicle (`BaseProtocol`), **not** one-way latency |
| channel busy time, collisions | yes | `busyTime`, `collisions` per second (`BaseProtocol`) |
| TTC, emergency status | no | — |
| crash flag | yes | `crashed` scalar |

## 7. Known limitations and open issues

1. **Steady-state baseline.** Vehicles are inserted already at the CACC
   equilibrium and the leader holds a constant speed, so SCN-001 shows that
   the pipeline works; it does not excite CACC dynamics or string stability.
   Upstream's `Sinusoidal` and `Braking` configurations do, and are candidates
   for later tasks.
2. **Container mount.** The container does not mount this repository;
   verification used `docker cp` into `/tmp`. Outputs inside the container
   are lost when it is removed; copy them out (`docker cp`).
3. **Container PATH.** The container's environment has neither SUMO nor
   OMNeT++ on `PATH` (unlike the image recipe in `~/V2V-Project/Dockerfile`);
   the scripts set it themselves.
4. **Outputs are OMNeT++ `.vec`/`.sca`**, not CSV/JSONL as the experiment
   manager's architecture document prefers. They can be exported with
   `opp_scavetool`; no converter was added because that would need a
   measurement contract.
5. **`debug-on-errors = true`** (from upstream) turns runtime errors into
   SIGTRAP (exit 133) with a stack trace instead of a plain error message.
   Kept to stay with the upstream configuration.
6. **Empty placeholders remain:** `src/**` C++ files, `interfaces/*.json`,
   `docs/*` sub-folders, `docker/*` (out of scope).
7. **Platoon size** is fixed at 8 by upstream (`nCars`, `platoonSize`);
   SCN-007 (4/7/10) needs these to become run parameters.

## 8. WP3-ARCH-001 changes (2026-12-20)

The control and messaging architecture, the verified Plexe/SUMO
capabilities, the measurement definitions and the open decisions are in
[wp3-control-and-messaging-design.md](wp3-control-and-messaging-design.md).
Summary of repository changes:

| File | Change |
|---|---|
| `omnetpp/simulations/cacc_leader_maneuvers/omnetpp.ini` | new: `SinusoidalCACC`, `BrakingCACC` (upstream Plexe values; includes and extends SCN-001) |
| `scripts/lib/common.sh` | scenario registry: `WP3-SYNC-ACC`, `WP3-LEADER-BRAKING` |
| `scripts/run.sh` | manifest also hashes the included SCN-001 ini |
| `tests/integration/test_actuator_lag.sh` | new: per-step actuator-lag check |
| `src/cacc/ACCController.{h,cc}`, `src/cacc/CACCController.{h,cc}` | removed: empty, unreferenced, and contrary to the approved decision to reuse the Plexe controllers |
| `README.md`, this file | status updated |

SCN-001 is unchanged: its ini file and inputs are untouched, and a rerun gives
`.vec` data identical to the stored evidence.

## 9. WP3-ARCH-002 changes (2026-12-20)

Records the approved decision set **WP3-ADR v1** and applies the parts that
can be implemented without unresolved parameters.

| File | Change |
|---|---|
| `docs/architecture/decisions.md` | new: ADR-WP3-001 … 006 with status |
| `docs/architecture/wp3-control-and-messaging-design.md` | §4 CAM parallel design, §5 verified LPF data path and policies, §6 configuration check, §8 fallback design, §10 open decisions (D2, D5, D6 closed; D13–D23 added), §11 WP3-ARCH-002 tests |
| `docs/experiments/wp3-lpf-tuning.md`, `docs/experiments/wp3-fallback.md` | new: experiment designs (not executable) |
| `src/cacc/FirstOrderLowPassFilter.h` | new: approved LPF equation; no default `tau_f`; not integrated |
| `tests/unit/test_first_order_lpf.cc`, `tests/unit/run_unit_tests.sh` | new: unit tests (20 checks) |
| `README.md`, this file | status updated |

No scenario, ini, NED, SUMO, Veins or script file was changed. SCN-001 rerun
(seed 0): `.vec` data and `.sca` values identical to
`results/SCN-001/20261220T124218Z_seed0`. New evidence is in
`results/WP3-ARCH-002/SCN-001/` (Git-ignored). Existing evidence in
`results/SCN-001/` and `results/WP3-ARCH-001/` was not modified. Test record:
design doc §11, "WP3-ARCH-002".
