# EXP-WP3-LPF-TUNING — LPF time constant

Experiment design version: **v0 (draft)**, 2026-12-20, task WP3-ARCH-002.
Decision set: **WP3-ADR v1** ([../architecture/decisions.md](../architecture/decisions.md)), ADR-WP3-001/003/004.

**Status: Designed. Not executable.** The LPF is not integrated into the beacon
path, and `tau_f` has no candidate values (see "Prerequisites"). Campaign
scheduling and statistical analysis belong to `v2v-experiment-management`.
This document defines only the simulation side.

## Purpose

Evaluate how the LPF time constant `tau_f` affects cooperative control
behaviour. The filter acts on the front vehicle's cooperative acceleration
(`PlatooningBeacon.controllerAcceleration` → `setFrontVehicleData`) and on
nothing else. The Plexe CACC is unchanged.

## Variables

**Independent:** `tau_f` [s]. Candidate values are **pending** (D1). None are
specified in the repository.

**Reference condition:** no LPF, i.e. `appl_type = "SimplePlatooningApp"`.
This is the existing behaviour, verified by SCN-001 and WP3-SYNC-ACC.

**Controlled:** identical in every run of the experiment. The current values
are given for traceability. Their **selection for this experiment is pending
(D21)**.

| Variable | Current value in the registered scenarios | Source |
|---|---|---|
| Leader speed profile | WP3-SYNC-ACC: sinusoid 100 km/h ± 10 km/h, 0.2 Hz, from 5 s; or WP3-LEADER-BRAKING: −8 m/s² from 5 s | `cacc_leader_maneuvers/omnetpp.ini` (Plexe example). **Which profile(s): D21** |
| Platoon size | 8 | `nCars`, `platoonSize` (fixed by upstream; see implementation-status §7.7) |
| Initial spacing | 5 m, inserted at CACC steady state | `traffic.platoonInsertDistance` |
| Random seed(s) | `seed-set = repetition`, SUMO `--seed = repetition` | `run.sh --seed`; **number of repetitions: D21** |
| Network conditions | 802.11p, 6 Mbps, 100 mW, frame error rate 0, beacon 0.1 s, AC 4, 200 B, SimplePathloss α = 2 | SCN-001 ini, `config.xml` |
| Simulation step | SUMO 0.01 s, TraCI 0.01 s | `freeway.sumo.cfg`, `manager.updateInterval` |
| Controller | Plexe CACC: C1 = 0.5, ξ = 1, ωn = 0.2, spacing 5 m; leader ACC/CC | SCN-001 ini |
| Actuator | SUMO FirstOrderLagModel, `engineTau` = 0.5 s, `useRealisticEngine = false` | SCN-001 ini (ADR-WP3-004) |
| Run length | 60 s | `sim-time-limit` |

## Measurements

Signals come from the Plexe vectors recorded every 0.1 s (`BaseApp::logVehicleData`).
Symbols are as in design doc §2.

| Metric | Definition | Status |
|---|---|---|
| Spacing error | `e_i(t) = d_i(t) − d_des`, `d_des = 5 m` (design doc §2) | defined, available |
| Follower acceleration | `a_i(t)`, vector `acceleration` | defined, available |
| Leader/follower acceleration ratio | peak `|a_i|/|a_0|` over the run (as used in design doc §9.1) | defined for peaks; **other forms (RMS, frequency-domain): D21** |
| Settling time | **not defined**: needs a reference event, a tolerance band and the signal | D21 |
| String stability | PROJECT_SCOPE criterion `‖H(jω)‖∞ ≤ 1`; **estimator not defined** (e.g. ratio of spectra at the excitation frequency, or of peaks) | D21 |
| Control oscillation | **not defined**: needs a signal (`u_i` or `a_i`) and a measure | D21 |
| Filter input/output | `a_rx`, `a_f` per front beacon | **not recorded yet**; to be added together with the LPF integration |

The 0.1 s sampling cannot resolve per-step (0.01 s) behaviour. Recording at a
finer interval would need a different mechanism (for example the SUMO FCD
trace, as in `tests/integration/test_actuator_lag.sh`).

## Scenario template (NOT executable, not registered)

The template is kept here rather than in `omnetpp/simulations/`, because the
app type it names does not exist yet and an unloadable ini would break
`scripts/build.sh`. `<…>` marks values that are pending.

```ini
include ../cacc_leader_maneuvers/omnetpp.ini

[Config LpfTuning]
extends = <SinusoidalCACC | BrakingCACC>          # D21
description = "EXP-WP3-LPF-TUNING"
*.node[*].appl_type = "<LPF app, design doc §5.2>"  # not implemented
*.node[*].appl.lpfTauF = ${tauF = <candidate values>}s   # D1; no default in NED
# All other parameters are inherited unchanged (controlled variables).
```

## Run manifest requirements

Every run records, in `run_manifest.json`:

- `scenario_id`, `experiment_id = "EXP-WP3-LPF-TUNING"`, the experiment design
  version, and `decision_set = "WP3-ADR v1"`.
- The values of `tau_f` and of every controlled variable above, each with its
  provenance (the ini file and its SHA-256, the iteration variable, or the
  command line).
- The seed or repetition, the simulation step, the network, controller and
  actuator configuration, and an execution identifier.

`scripts/run.sh` already records the scenario id, repetition, command, git
commit and dirty flag, toolchain versions, input file hashes, timestamps and
exit status. The experiment id, design version, decision set and resolved
parameter values are **not** recorded yet. Add them together with the first
executable experiment configuration.

## Prerequisites for execution

1. D1: `tau_f` candidate values and their source.
2. D14–D17, D22: the LPF policies (design doc §5.3), then the LPF integration
   (design doc §5.2), with integration tests: only the front slot changes; the
   leader slot, `frontAcceleration`, `frontSpeed` and `VEHICLE_DATA` stay
   unchanged; with the LPF app absent, the output is bit-identical to the
   reference.
3. D21: the controlled conditions and metric definitions.
