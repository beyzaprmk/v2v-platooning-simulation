# Architectural Decisions

Current decision set: **WP3-ADR v2** (2026-12-20, task WP3-ARCH-003).

| Version | Date | Task | Change |
|---|---|---|---|
| WP3-ADR v1 | 2026-12-20 | WP3-ARCH-002 | ADR-WP3-001 … 006 approved and recorded |
| WP3-ADR v2 | 2026-12-20 | WP3-ARCH-003 | ADR-WP3-003 amended (the first follower's front input is filtered; closes D22). ADR-WP3-007 (five repetitions) and ADR-WP3-008 (unresolved parameters) added. Proposals P-WP3-001 … 007 added from the tool capability audit. No v1 decision was withdrawn |

These decisions are authoritative for WP3. A change needs a new version of
this file, and earlier versions stay listed above. Background and source
locations: [wp3-control-and-messaging-design.md](wp3-control-and-messaging-design.md)
(the capability matrix is in §12). Status:
[implementation-status.md](implementation-status.md).

**Decision status:** Approved, Proposed, Pending, Implemented, Verified,
Blocked. Implementation levels (Inspected, Designed, Implemented, Compiled,
Unit tested, Integration tested, Simulation executed, Verified) are stated
separately and never imply each other.

---

## Approved decisions

### ADR-WP3-001 — Reuse existing Plexe CACC (v1)

- **Description:** Use the Plexe 3.2 PATH CACC (`MSCFModel_CC::_cacc`, SUMO 1.22.0) unchanged. No second CACC, no duplicated logic, no change to the algorithm.
- **Status:** Approved; Verified.
- **Evidence:** No controller source exists in the repository. SCN-001 reruns reproduce the stored `.vec` data exactly (WP3-ARCH-002 T2'; WP3-ARCH-003 T9, T12).
- **Rationale:** PROJECT_SCOPE §2.2 (reuse Plexe where it satisfies the requirement).
- **Affected component:** SUMO `MSCFModel_CC`; Plexe `SimplePlatooningApp`.
- **Experimental impact:** Every WP3 experiment uses the same controller. Differences between runs come only from the experiment variable.
- **Verification method:** SCN-001 `.vec`/`.sca` comparison against `results/SCN-001/20261220T124218Z_seed0`.

### ADR-WP3-002 — CAM in parallel with the Plexe beacon (v1)

- **Description:** CAM is a separate, parallel message path. The Plexe `PlatooningBeacon` keeps its payload, schedule and role as the only CACC input. CAM must not become a CACC input. The two message types stay distinguishable in logs. The effect of the extra CAM traffic on beacon delivery and CACC behaviour must be measured.
- **Status:** Approved; Designed; implementation Blocked (D3, D4, D13).
- **Evidence:** Plexe delivers frames to apps by frame kind (`BaseProtocol::handleLowerMsg`). `SimplePlatooningApp` is registered only for kind 12345. CAM and the beacon share one 802.11p MAC (design doc §4, §12).
- **Rationale:** Keeps the verified baseline CACC input. Separating the paths prevents CAM from changing the controller input.
- **Affected component:** a new CAM app in a `PlatoonCar.plexeApp[]` slot; logging.
- **Experimental impact:** Requires EXP-WP3-CAM-IMPACT ([../experiments/wp3-cam-impact.md](../experiments/wp3-cam-impact.md)): beacon only vs. beacon + CAM.
- **Verification method:** A test showing that `setFront/LeaderVehicleData` receive only beacon values when CAM is active, plus the impact experiment.

### ADR-WP3-003 — LPF on the immediate front vehicle's cooperative acceleration (v1, amended v2)

- **Description:** A low-pass filter acts only on the cooperative acceleration received from the immediate front vehicle, before the Plexe CACC input: `α = exp(−Δt/τ_f)`, `a_f[k] = α·a_f[k−1] + (1−α)·a_rx[k]`. No filtering of the global leader input, unrelated fields or CAM data. **v2 amendment:** for the first follower, the front vehicle is the leader. Its front input (`frontControllerAcceleration`) is filtered, and its separate leader input (`leaderControllerAcceleration`) is not.
- **Status:** Approved. Filter equation Implemented, Compiled, Unit tested (`src/cacc/FirstOrderLowPassFilter.h`). Beacon-path integration Designed; Blocked by ADR-WP3-008 (`τ_f`, initialization/reset).
- **Evidence:** In the CC model the front and leader inputs are separate variables, written by separate TraCI keys (`PAR_PRECEDING_…` / `PAR_LEADER_SPEED_AND_ACCELERATION`) from separate calls in `onPlatoonBeacon` (design doc §5.1). Probe run (T10): vehicle 1 received 589 leader beacons, each flagged as both front and leader, and each was passed to both setters as separate calls. Filtering the front call therefore leaves the leader input unchanged, with no change to shared storage.
- **Rationale:** The front input enters `_cacc` with weight `α1 = 1 − C1` and the leader input with `α2 = C1`. They are separate inputs of the control law.
- **Affected component:** a project app derived from `SimplePlatooningApp` (design doc §5.2).
- **Experimental impact:** EXP-WP3-LPF-TUNING.
- **Verification method:** Unit tests (T8). Integration tests once integrated: only `frontControllerAcceleration` changes; with the LPF app absent, output is bit-identical to the reference.

### ADR-WP3-004 — Reuse SUMO FirstOrderLagModel (v1)

- **Description:** SUMO `FirstOrderLagModel` is the only actuator lag. It is applied once, unchanged, with backward-Euler `α = Δt/(τ_a+Δt)`, `a[k+1] = a[k] + α(u[k] − a[k])`, clamped to `[−decel, accel]`.
- **Status:** Approved; Verified.
- **Evidence:** Single call of `getRealAcceleration` in `MSCFModel_CC::finalizeSpeed`. `engineTau` is set for every vehicle in `BaseScenario::initializeControllers`, and `useRealisticEngine = false`. `test_actuator_lag.sh` measures a ratio of 0.980392 over 61 steps (T6', re-run T11).
- **Rationale:** PROJECT_SCOPE §2.2, and no duplicated functionality.
- **Affected component:** SUMO CC model (unchanged).
- **Experimental impact:** `engineTau = 0.5 s` is a controlled variable in every experiment.
- **Verification method:** `tests/integration/test_actuator_lag.sh`.

### ADR-WP3-005 — Vehicle-level CACC-to-ACC fallback with Plexe ACC (v1)

- **Description:** Fallback is per vehicle, through `setActiveController` and `setACCHeadwayTime`, using the existing Plexe/SUMO ACC. States: `CACC_ACTIVE → FALLBACK_TRANSITION → ACC_ACTIVE → CACC_RECOVERY → CACC_ACTIVE`. Vehicles that are not affected do not switch. No new ACC; no CACC change.
- **Status:** Approved; Designed (design doc §8.2); Blocked by ADR-WP3-008.
- **Evidence:** `CommandInterface::Vehicle::setActiveController` writes `PAR_ACTIVE_CONTROLLER` of one SUMO vehicle (`MSCFModel_CC.cpp:999`: plain assignment, no reset). Plexe's own `JoinAtBack` maneuver switches controllers the same way.
- **Rationale:** The existing APIs give per-vehicle switching without touching controller internals.
- **Affected component:** a supervisor in the project app.
- **Experimental impact:** EXP-WP3-FALLBACK.
- **Verification method:** Transition event log. Unaffected vehicles show zero transitions.

### ADR-WP3-006 — `N_recovery` is an experimental parameter (v1)

- **Description:** `N_recovery` is the number of consecutive valid cooperative messages required before ACC → CACC. It comes from configuration, is recorded in every manifest, and has no universal value. One valid message is not assumed to be enough.
- **Status:** Approved; candidate values Pending (ADR-WP3-008).
- **Evidence:** —
- **Rationale:** Recovery robustness is an object of study, not a design constant.
- **Affected component:** fallback supervisor; experiment configuration.
- **Experimental impact:** Independent variable of EXP-WP3-FALLBACK.
- **Verification method:** Manifest contains the value. Test: the counter reads its threshold from configuration.

### ADR-WP3-007 — Exactly five repetitions per experiment configuration (v2)

- **Description:** Every approved experiment configuration runs exactly five repetitions, using the existing OMNeT++ repetition and seed mechanism. The seed of each repetition is recorded.
- **Status:** Approved; mechanism Verified (T12).
- **Evidence:** `repeat = 5` expands to runs 0–4 (`opp_run -q runs`). The existing `seed-set = ${repetition}` gives OMNeT++ RNG `k` the seed `6·r + k` (`cMersenneTwister::initialize`, `num-rngs = 6`). The existing `**.seed = ${repetition}` gives SUMO `--seed r` (Veins `TraCIScenarioManagerForker`). Each `.sca` records `attr repetition`, `attr seedset` and `config **.seed`. Repetition 1 gives identical data with `repeat = 2` and `repeat = 5`, so `run.sh`'s `--repeat=N+1` selection is equivalent (T12).
- **Rationale:** Uses the tool's mechanism; no second repetition system.
- **Affected component:** experiment ini configurations; `run.sh` (unchanged).
- **Experimental impact:** Five runs per configuration point; repetitions r = 0…4.
- **Verification method:** Each run's `.sca` (`seedset`, `**.seed`) and `run_manifest.json` (`repetition`).

### ADR-WP3-008 — Unresolved parameters stay unresolved (v2)

- **Description:** These have no approved value or behaviour and must not be invented: `τ_f`; `T_v2x_timeout`; `h_ACC`; `N_recovery` candidate values; LPF initialization and reset policy; message freshness policy; fallback transition behaviour; recovery transition behaviour.
- **Status:** Approved (as a constraint). The items themselves are Pending.
- **Evidence:** None of these has a source in the repository or the toolchain. Tool defaults that exist (for example the follower `accHeadway = 0.1 s` from the Plexe example) are not approved values for these parameters (design doc §8.1).
- **Rationale:** PROJECT_SCOPE §5.3.
- **Affected component:** LPF integration, fallback supervisor, experiment configurations.
- **Experimental impact:** LPF tuning and fallback experiments are not executable until resolved.
- **Verification method:** Each value, once approved, is recorded with its source in decisions.md and in every manifest.

---

## Proposed decisions (WP3-ARCH-003, awaiting approval)

### P-WP3-001 — LPF sampling interval from the beacon `time` field

- **Description:** `Δt[k] = pb.time[k] − pb.time[k−1]`, taken over consecutive beacons from the front vehicle that Plexe accepted. `pb.time` is the existing `PlatooningBeacon.time` field. No new timestamp field.
- **Status:** Proposed.
- **Evidence:** `pb.time` is the SUMO simulation time of the vehicle state that holds the transmitted `controllerAcceleration` (`MSCFModel_CC::getParameter(PAR_SPEED_AND_ACCELERATION)` returns `STEPS2TIME(currentTimeStep)`). It is therefore the **sampling instant** of the transmitted value. The OMNeT++ creation time (preserved by `cMessage::copy`) is the instant the value was read, 3.2–9.3 ms later. The beacon's MAC transmission start is not available at the receiver. Probe T10: over all 32 970 receptions, intervals between consecutive beacons of a sender are exactly 0.100 s by both `pb.time` and creation time. The CC model already uses `pb.time` as `frontDataReadTime` for prediction.
- **Rationale:** Uses the timestamp of the sample itself, which Plexe already uses in the same way. Simulation time only. Creation time gives the same Δt in SCN-001; it would differ only if the beacon interval were not a multiple of the SUMO step.
- **Affected component:** LPF integration (design doc §5.2).
- **Experimental impact:** Under message loss, Δt grows in multiples of the beacon interval. The filter then weights the new sample more heavily (`α` falls).
- **Verification method:** Integration test comparing logged Δt with `pb.time` differences.

### P-WP3-002 — Communication timeout monitors both the front vehicle and the leader

- **Description:** `T_v2x_timeout` applies to the age of the last accepted beacon from the front vehicle **and** from the leader. Either one exceeding it triggers fallback.
- **Status:** Proposed. The value of `T_v2x_timeout` is Pending.
- **Evidence:** `_cacc` uses front speed and acceleration (`α1`, `α3`) and leader speed and acceleration (`α2 = 0.5`, `α4 = −0.1` with the configured parameters). Only the gap term `α5` uses the radar. With `usePrediction = true`, both are extrapolated from the last beacon with no time limit (`MSCFModel_CC.cpp:480–482`). For vehicle 1 both are the same sender.
- **Rationale:** A stale value in either input enters the control law.
- **Affected component:** fallback supervisor.
- **Experimental impact:** Leader-link loss alone triggers fallback for every follower that loses the leader.
- **Verification method:** Fallback test with front-only and leader-only outages (needs WP5 injection).

### P-WP3-003 — Freshness check from existing metadata

- **Description:** Message age = `simTime() − pb.time`, computed at reception, and from the last accepted beacon at a timeout self-message scheduled at `pb.time_last + T_v2x_timeout`. No new timestamp, no polling period. Duplicates and out-of-order beacons stay with Plexe's `BaseProtocol::isDuplicated`. A gap in sequence numbers (`seq ≠ last + 1`) counts as message loss.
- **Status:** Proposed. The freshness limit value is Pending (ADR-WP3-008).
- **Evidence:** There is **no** freshness check. A search for `stale|fresh|timeout|maxAge|getTime()` in Plexe `apps/`, `protocols/`, `mobility/` and in `MSCFModel_CC.cpp` finds `pb.time` only passed through to the setters, and `front/leaderDataReadTime` only in the prediction extrapolation (`MSCFModel_CC.cpp:481–482, 556–557`). Sequence numbers are per sender and contiguous from 0 (`createBeacon: seq_n++`). Probe T10: 0 gaps and 0 non-increasing sequence numbers in SCN-001. Measured age at reception 3.5–10.0 ms (`rx − pb.time`).
- **Rationale:** The smallest extension: a comparison against existing data.
- **Affected component:** fallback supervisor.
- **Experimental impact:** Defines the "stale" condition in EXP-WP3-FALLBACK.
- **Verification method:** Unit test of the age and gap rule. Integration test with injected delay (WP5).

### P-WP3-004 — "Consecutive" for `N_recovery` means consecutive sequence numbers

- **Description:** A recovery counter increments on each accepted beacon whose `seq = last + 1` and whose age satisfies P-WP3-003, and resets to 0 on a gap or a stale beacon.
- **Status:** Proposed. Depends on P-WP3-003 and the D19 behaviour.
- **Evidence:** Plexe already enforces strictly increasing sequence numbers per sender, so only the gap needs testing.
- **Rationale:** Uses existing sequence numbers; no second validation system.
- **Affected component:** fallback supervisor.
- **Experimental impact:** Makes `N_recovery` well defined under intermittent loss.
- **Verification method:** Unit test of the counter.

### P-WP3-005 — Beacon PDR and latency from existing sequence numbers and creation time

- **Description:** One reception record per accepted beacon (`t_rx`, receiver, sender, `seq`, `pb.time`, `creationTime`), recorded with OMNeT++ vectors in the project app. PDR(s→r) = unique `seq` received from s by r ÷ `seq` values created by s while r was present. Latency = `t_rx − creationTime` (simulation time; creation to app delivery).
- **Status:** Proposed. The method was demonstrated by a throwaway probe (T10), not implemented in the repository. The jitter estimator stays Pending (D7).
- **Evidence:** `creationTime` is preserved through `dup()` (`cmessage.cc:206`). Probe T10: latency 0.313–0.735 ms, mean 0.365 ms. PDR 100 % (0 gaps over 56 sender→receiver pairs) in SCN-001 seed 0.
- **Rationale:** No new message fields are needed.
- **Affected component:** project app (same module as the LPF and the supervisor).
- **Experimental impact:** Enables beacon PDR and latency in EXP-WP3-CAM-IMPACT and the fallback experiment.
- **Verification method:** Compare against the probe CSV in `results/WP3-ARCH-003/probe/`.

### P-WP3-006 — Channel load from the existing Veins MAC statistics

- **Description:** In experiment configurations only (never in SCN-001), enable `*.node[*].nic.mac1609_4.*.scalar-recording = true`. This gives `channelBusy:timeavg`, `collisions:count`, `TotalLostPackets`, `SentPackets` and `ReceivedBroadcasts`, alongside Plexe's existing `busyTime` and `collisions` vectors.
- **Status:** Proposed.
- **Evidence:** T13: enabling it on the command line produced the scalars (vehicle 1 over 20 s: `channelBusy:timeavg = 0.0248`, 0 collisions) with `.vec` data identical to the run without it.
- **Rationale:** Uses existing tool statistics; recording does not change behaviour.
- **Affected component:** experiment ini configurations.
- **Experimental impact:** Channel-load metric for EXP-WP3-CAM-IMPACT.
- **Verification method:** T13 comparison.

### P-WP3-007 — CAM app placement

- **Description:** CAM runs as `plexeApp[1]` (`numPlexeApps = 2`) in CAM-enabled configurations, with its own message class and a frame kind distinct from 12345, 12347, 12349 and 9876. `plexeApp[0] = HelloPlexeApp` stays, because it is part of the baseline: vehicle 0 sends one hello message at 3 s.
- **Status:** Proposed; implementation Blocked (D3, D4, D13).
- **Evidence:** `PlatoonCar.ned` (`plexeApp[numPlexeApps]: <> like BaseApp`); kind constants in Plexe (design doc §4.1).
- **Rationale:** Uses the existing app-slot mechanism; the baseline is unchanged.
- **Affected component:** CAM-enabled experiment configurations.
- **Experimental impact:** Beacon only vs. beacon + CAM differ only in `numPlexeApps` and `plexeApp[1]`.
- **Verification method:** `opp_run -q runs`, and a test that `SimplePlatooningApp` receives no CAM frames.
