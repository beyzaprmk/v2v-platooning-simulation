# WP3 Control and Messaging Design (Plexe-based)

Date: 2026-12-20, revised in WP3-ARCH-002 for the approved decision set
**WP3-ADR v1** ([decisions.md](decisions.md)). Governing documents:
`docs/PROJECT_SCOPE.md`, `docs/CLAUDE.md`, [decisions.md](decisions.md).
Where this document and decisions.md differ, decisions.md applies.

This document describes the **actual** control and messaging architecture,
established by reading the installed sources and running the simulation. Each
item carries one of these labels: **Verified** (implemented and checked by
execution), **Implemented**, **Partially implemented**, **Planned**,
**Blocked** (cannot proceed without a decision or parameter source, see §10).

Sources inspected (in the `sumo-project` container):

| Component | Path | Version |
|---|---|---|
| CC car-following model (ACC/CACC/actuator) | `/opt/sumo-1.22.0/src/microsim/cfmodels/MSCFModel_CC.cpp`, `CC_VehicleVariables.*` | SUMO 1.22.0 |
| Actuator models | `/opt/sumo-1.22.0/src/microsim/engine/FirstOrderLagModel.cpp`, `RealisticEngineModel.cpp` | SUMO 1.22.0 |
| Plexe OMNeT++ side | `/opt/plexe-3.2/src/plexe/{apps,protocols,scenarios,messages,mobility,traffic}` | Plexe 3.2, `c2d70af` |
| Veins messages and apps | `/opt/veins-5.3.1/src/veins/modules/{messages,application}` | Veins 5.3.1 |

---

## 1. Capability inventory

| Capability | Where (file / class) | Interface | Actual behaviour | Reuse | Extension needed |
|---|---|---|---|---|---|
| PATH CACC | `MSCFModel_CC::_cacc` | `setPathCACCParameters(ωn, ξ, C1, spacing)`; ini `scenario.cacc*` | Rajamani Eq. 7.39, constant spacing (§3) | **yes, unchanged** | none |
| ACC | `MSCFModel_CC::_acc` (+ `_cc` cruise control) | `setActiveController(ACC)`, `setACCHeadwayTime(h)` | Rajamani Eq. 6.18, radar gap only, no V2V (§3.3) | yes (fallback target) | fallback logic (§8) |
| Controller switching | `MSCFModel_CC::setParameter(PAR_ACTIVE_CONTROLLER)` | `CommandInterface::Vehicle::setActiveController/getActiveController` | immediate assignment, no transition logic | yes | supervision (§8) |
| Cooperative data input | `MSCFModel_CC::setParameter(PAR_LEADER_/PAR_PRECEDING_SPEED_AND_ACCELERATION)` | `setLeaderVehicleData`, `setFrontVehicleData` | stores last value; sets `caccInitialized` once, never reset | yes | staleness tracking (§8) |
| Prediction between beacons | `MSCFModel_CC::_v`, case CACC | `usePrediction` (default **true**, `BBaseScenario.ned:54`) | `v̂ = v_rx + (t − t_rx)·a_rx` for front and leader speed, unbounded in time | yes | — |
| Low-pass filter on cooperative acceleration | not in CC model or Plexe apps; project filter `src/cacc/FirstOrderLowPassFilter.h` | `FirstOrderLowPassFilter(tau_f)` | equation implemented and unit tested; **not integrated** | — | app integration (§5.2), Blocked |
| First-order actuator lag | `FirstOrderLagModel` | vType `tauEngine`; ini `scenario.engineTau` → `CC_PAR_ENGINE_TAU` | **active by default**, discretization `α = Δt/(τ+Δt)` (§6) | **yes, unchanged** | none |
| Realistic engine | `RealisticEngineModel` | ini `useRealisticEngine` | only if `useRealisticEngine = true` (false in all configs here) | not used | — |
| Beaconing | `SimplePlatooningBeaconing` / `BaseProtocol` | ini `prot.beaconingInterval`, `priority`, `packetSize` | periodic broadcast, interval 0.1 s, first send at `0.1 s + U(0.001, 0.1) s` | yes | measurement (§7) |
| Beacon message | `messages/PlatooningBeacon.msg` | — | Plexe-specific; **not an ETSI CAM** (§4) | yes (CACC input) | — |
| Duplicate / order handling | `BaseProtocol::isDuplicated` | — | per sender, drops `seq ≤ last accepted seq` (out-of-order and duplicates alike) | yes | classification (§8) |
| Beacon → controller | `SimplePlatooningApp::onPlatoonBeacon` (lines 62, 66) | — | leader beacon → `setLeaderVehicleData`, front beacon → `setFrontVehicleData` | yes | — |
| Leader maneuvers | `SinusoidalScenario`, `BrakingScenario` | ini | leader CC set-point sinusoid / leader `setFixedAcceleration(1, −b)` | **yes** (§9) | — |
| ETSI CAM / DENM | none in Veins 5.3.1 or Plexe 3.2 (only `DemoSafetyMessage`, `TraCIDemo11pMessage`) | — | — | — | CAM: parallel app (§4.1), **Blocked**; DENM **Blocked** |
| Emergency / hazard logic | none in Plexe or the CC model | — | only `crashed` flag; leader braking is a scripted fixed deceleration | — | new, **Blocked** (§9.2) |
| Radar measurements | `MSCFModel_CC::getRadarMeasurements` | `getRadarMeasurements(d, Δv)` | `d` = gap to vehicle ahead within 250 m (−1 if none), `Δv = v_front − v_ego` | yes | — |
| Vehicle recording | `BaseApp::logVehicleData` | always on in these configs | vectors every 0.1 s (hard-coded 100 ms) | yes | — |

---

## 2. Control signal definitions

Longitudinal, 1-D along the lane; positive = direction of travel.
Index `i` = platoon position (0 = leader), `i−1` = vehicle in front.

| Symbol | Meaning | Unit | Source | Sampling |
|---|---|---|---|---|
| `v_i` | speed | m/s | SUMO vehicle state; recorded `speed` | control: every SUMO step Δt = 0.01 s; recorded every 0.1 s |
| `a_i` | actual acceleration (after actuator) | m/s² | SUMO `veh->getAcceleration()`; recorded `acceleration` | as above |
| `u_i` | commanded acceleration (controller output, after `[uMin, uMax]` clamp) | m/s² | `vars->controllerAcceleration`; recorded `controllerAcceleration` | as above |
| `d_i` | inter-vehicle gap (rear bumper of `i−1` to front bumper of `i`; vType `minGap = 0`) | m | SUMO; recorded `distance` (−1 when no vehicle within 250 m) | as above |
| `Δv_i` | relative speed `v_{i−1} − v_i` (positive = gap opening) | m/s | radar; recorded `relativeSpeed` | as above |
| `d_des` | desired gap | m | CACC: `caccSpacing` (§3) | constant |
| `e_i` | spacing error (project convention) `e_i = d_i − d_des` (positive = gap larger than desired) | m | derived | derived |
| `a^c_{i−1}`, `a^c_0` | cooperative acceleration of front vehicle / leader as used by CACC | m/s² | received beacons: field `controllerAcceleration` (because `useControllerAcceleration = true`) | event-driven, one beacon per sender every 0.1 s, held between beacons |
| `v^c_{i−1}`, `v^c_0` | cooperative speed of front vehicle / leader as used by CACC | m/s | received beacon `speed`, extrapolated (`usePrediction`) | every SUMO step |

Synchronization: SUMO step 0.01 s (`freeway.sumo.cfg`) and TraCI update
0.01 s (`manager.updateInterval`). The per-step FCD trace of §6 has a record
every 0.01 s. That supports the 0.01 s target of PROJECT_SCOPE §2.1 for
SUMO stepping only; OMNeT++/SUMO time alignment is not analysed further.

## 3. Controllers (Plexe, unchanged)

### 3.1 CACC (`MSCFModel_CC::_cacc`): **Verified active**

```
ε_i     = d_des − d_i                       (Plexe sign: ε_i = −e_i)
u_i     = α1·a^c_{i−1} + α2·a^c_0 + α3·(v_i − v^c_{i−1}) + α4·(v_i − v^c_0) + α5·ε_i
α1 = 1 − C1        α2 = C1
α3 = −(2ξ − C1(ξ + √(ξ²−1)))·ωn
α4 = −(ξ + √(ξ²−1))·ωn·C1
α5 = −ωn²
```

With the configured `C1 = 0.5, ξ = 1, ωn = 0.2` (ini `caccC1`, `caccXi`,
`caccOmegaN`; NED unit "Hz", used numerically as ωn = 0.2 in the formula):
α1 = 0.5, α2 = 0.5, α3 = −0.3, α4 = −0.1, α5 = −0.04.

**Spacing policy: constant spacing**, `d_des = caccSpacing = 5 m`,
time headway `h = 0` (`BaseScenario::getHeadway(CACC) = 0`). The general
constant-time-headway form `d_des = d_0 + h·v` therefore reduces to
`d_des = d_0 = 5 m` for this controller. It is not CTH.

CACC outputs `u = 0` until at least one leader **and** one front beacon have
been received (`caccInitialized`).

Active-controller evidence: in SCN-001 the followers hold
`d = 4.9996 … 5.0001 m`, which matches `d_des` of CACC. ACC with the configured
follower headway would target `2 + 0.1·v ≈ 4.78 m` at 27.78 m/s.

### 3.2 Leader

`PlatoonsTrafficManager` (line 93) assigns **ACC** to position 0. With no
vehicle within 250 m, ACC uses the cruise-control branch
`u = clamp(−Kp(v − v_des), −ccDecel, ccAccel)`, with `Kp = 1.0` (CC default),
`ccAccel = 1.5 m/s²` (vType) and `ccDecel = 1.5 m/s²` (CC default).

### 3.3 ACC (`MSCFModel_CC::_acc`, fallback target)

```
u_i = −(1/h)·( (v_i − v_{i−1}) + λ·(−d_i + h·v_i + 2) )
```

`h` = `accHeadwayTime`, `λ = 0.1` (CC default `lambda`), standstill gap 2 m
(hard-coded). It uses only the radar gap and speed, no V2V. In the CACC
configuration the followers' `accHeadway` is set to `${headway} = 0.1 s`
(the CACC iteration value), and the leader's to `leaderHeadway = 1.2 s`.

## 4. CAM and DENM: CAM **Designed** (ADR-WP3-002), implementation **Blocked**

Neither Veins 5.3.1 nor Plexe 3.2 contains a CAM or DENM implementation.
Plexe's `PlatooningBeacon` (`vehicleId, controllerAcceleration, acceleration,
speed, positionX/Y, time, sequenceNumber, length, speedX/Y, angle`, 200 B) is
a Plexe-specific beacon. **It is not an ETSI CAM**, and this repository does
not call it one.

**Approved (ADR-WP3-002):** CAM runs **in parallel** with the Plexe beacon.
It does not replace it. This closes D5. The beacon, with its
`controllerAcceleration` field, stays the only CACC input, so the earlier
concern about commanded versus measured acceleration does not affect the
controller.

### 4.1 Integration points (inspected, Plexe 3.2)

| Concern | Mechanism | Source |
|---|---|---|
| Separate app module | `PlatoonCar.plexeApp[numPlexeApps]: <> like BaseApp`. The CAM app goes into one slot (today `numPlexeApps = 1`, `plexeApp[0] = HelloPlexeApp`) | `PlatoonCar.ned` |
| Separate message path | `BaseProtocol::registerApplication(kind, …)`. Received frames are delivered **by frame kind** only to the apps registered for that kind | `BaseProtocol.cc:358`, dispatch at the end of `handleLowerMsg` |
| Kinds in use | 12345 beacon, 12347 maneuver, 12349 interference, 9876 hello. A CAM kind must differ from these | `BaseProtocol.cc:37`, `ManeuverScenario.h:38`, `HumanInterferingProtocol.h:73`, `HelloPlexeApp.cc:33` |
| Transmission | `BaseApp::sendFrame(pkt, dst, kind, interface)` → `BaseProtocol::handleUpperMsg` → `sendTo` (same 802.11p radio) | `BaseApp.cc:106`, `BaseProtocol.cc:332` |
| Beacon-only processing | `isDuplicated`, `knownBeacons`, `leaderDelay`/`frontDelay` apply only to frames whose payload `dynamic_cast`s to `PlatooningBeacon`, so a CAM payload class does not reach them | `BaseProtocol.cc:270–310` |
| CACC input | Only `SimplePlatooningApp::onPlatoonBeacon` calls `setFront/LeaderVehicleData`. It is registered only for `BEACON_TYPE`, so it never receives CAM frames | `SimplePlatooningApp.cc:36,62,66` |

Proposed structure (not implemented): a `CamApp` (subclass of Plexe
`BaseApp`) in `plexeApp[k]` with its own message class and frame kind. It
publishes on its own timer and logs CAM transmission and reception in its own
vectors, under names distinct from the beacon's. It does not call any
`CommandInterface` control setter. Because of that, CAM cannot modify the CACC
input. This holds by construction, and a test will check it once CAM exists
(§11).

### 4.2 Information missing for implementation (Blocked)

- D3: the ETSI CAM specification version (EN 302 637-2 release). It defines
  the mandatory containers and fields.
- D4: the encoding: ASN.1 UPER, or a field-level OMNeT++ representation with
  the standard's semantics. The second option must not be called
  standard-compliant.
- D13: CAM generation rules (fixed period or the standard's dynamic triggering),
  the field set to populate and its data sources, packet size, and the 802.11p
  access category / user priority. PROJECT_SCOPE §7 states a 10 Hz **target**
  frequency. That is an evaluation target, not a generation rule.
- DENM (EN 302 637-3) remains Blocked as before (D3, D4, D12).

The ETSI text was not available in the environment. No field or timing was
taken from memory.

### 4.3 Shared channel: consequence to decide (D20)

CAM and the beacon use the same 802.11p control channel and MAC. The message
paths are independent, but CAM frames compete for the channel. They can raise
`busyTime` and collisions, so they can change **which beacons are received**,
and through that the CACC behaviour, even though the beacon's payload and
transmission schedule are unchanged. A CAM-enabled run is therefore not
expected to reproduce SCN-001 bit for bit. A decision is needed on whether
this is acceptable, and on which access category CAM uses relative to the
beacon (`prot.priority = 4`).

### 4.4 Logging separation (designed)

Beacon and CAM records carry a `message_type` (`PLEXE_BEACON` / `CAM`). Per
message: sender id, receiver id, sequence number, send time and receive time,
all in OMNeT++ simulation time, plus the payload fields the interface carries.
For the beacon these quantities exist (§7). For CAM they depend on D3/D4.
Neither is recorded today. PDR, latency and jitter are **not** implemented
(§7).

## 5. Low-pass filtering (LPF-CACC): filter **Implemented + Unit tested**, integration **Designed**, **Blocked** (ADR-WP3-008)

Approved by ADR-WP3-003: filter **only** the cooperative acceleration
received from the immediate front vehicle. D2 is closed.

### 5.1 Verified CACC data path (source inspection)

```
BaseProtocol::handleLowerMsg            drops seq <= last seq of that sender (isDuplicated)
  └─ SimplePlatooningApp::onPlatoonBeacon(pb)        (only frames of kind BEACON_TYPE)
       ├─ sender == leaderId → setLeaderVehicleData(pb.controllerAcceleration, pb.acceleration, pb.speed, x, y, pb.time)
       ├─ sender == frontId  → setFrontVehicleData (pb.controllerAcceleration, pb.acceleration, pb.speed, x, y, pb.time)
       └─ every member       → setVehicleData(VEHICLE_DATA{…, u = pb.controllerAcceleration, …})
SUMO MSCFModel_CC::setParameter
  PAR_PRECEDING_SPEED_AND_ACCELERATION → frontSpeed, frontAcceleration, frontDataReadTime, frontControllerAcceleration, …
  CC_PAR_VEHICLE_DATA                  → vehicles[index]   (read by CONSENSUS / FLATBED, not by CACC)
MSCFModel_CC::_v, case CACC (MSCFModel_CC.cpp:463–492)
  predAcceleration = useControllerAcceleration ? frontControllerAcceleration : frontAcceleration
  predSpeed        = frontSpeed + (t − frontDataReadTime)·frontAcceleration      (usePrediction = true)
  u = _cacc(…, predSpeed, predAcceleration, gap, leaderSpeed, leaderAcceleration, caccSpacing)
```

The front vehicle's cooperative acceleration consumed by CACC is
`frontControllerAcceleration`. It enters `_cacc` with weight `α1 = 1 − C1`.
It comes from `PlatooningBeacon.controllerAcceleration`, because
`useControllerAcceleration = true`. Auto-feed, which would bypass the beacon,
is off in every scenario here; only `AutoLaneChangeScenario` enables it.

The other front fields stay unfiltered. They are unrelated fields under
ADR-WP3-003:
- `frontAcceleration` (measured) is used only for speed prediction.
- `frontSpeed`, position and `time`.
- `VEHICLE_DATA.u`, which CACC does not read.

The leader call stays unchanged. If `useControllerAcceleration` were set to
`false`, CACC would consume `frontAcceleration` instead. The filtered field
must be the one CACC consumes, so that setting needs its own decision and is
not supported by this design.

### 5.2 Integration point (designed, not implemented)

The narrowest point is the `setFrontVehicleData` call in `onPlatoonBeacon`.
Proposed: a project app derived from `SimplePlatooningApp` that overrides
only `onPlatoonBeacon`:

1. If `pb.vehicleId == positionHelper->getFrontId()` (same condition as
   Plexe), copy the arguments of the front call and set
   `a_rx = pb.controllerAcceleration`.
2. Call `SimplePlatooningApp::onPlatoonBeacon(pb)` unchanged. It deletes `pb`.
3. Call `setFrontVehicleData` again, with the copied arguments and `a_f`
   in place of `controllerAcceleration`. This happens in the same OMNeT++
   event, before SUMO's next step, so the CC model consumes only `a_f`.

This reuses the Plexe method instead of copying it. The cost is one extra
TraCI command per front beacon. Runs without LPF keep
`appl_type = "SimplePlatooningApp"`, so SCN-001 and the existing scenarios
are unaffected by construction. Configuration: one NED parameter `lpfTauF`
(unit s) **with no default**, so a run that selects the LPF app without
setting `tau_f` fails at load time instead of using an invented value.

**Vehicle 1 (ADR-WP3-003 as amended in v2, D22 closed):** its front vehicle
is the leader. Its `frontControllerAcceleration` (weight α1) is filtered. Its
`leaderControllerAcceleration` (weight α2), from the same beacon, is not. The
two are independent in the existing implementation:

- separate CC-model variables, written by separate TraCI keys
  (`PAR_PRECEDING_SPEED_AND_ACCELERATION`, `PAR_LEADER_SPEED_AND_ACCELERATION`);
- separate calls in `onPlatoonBeacon`, so no shared storage has to be split.

Probe T10: vehicle 1 received 589 leader beacons, each with both the
"is front" and "is leader" conditions true.

**Subclass feasibility (T10):** a `SimplePlatooningApp` subclass that only
observes `onPlatoonBeacon` and then calls the base method reproduces SCN-001's
`.vec` data exactly. Overriding at this point therefore does not by itself
change behaviour.

### 5.3 Timestamps, validation and unresolved policies

**Timestamps available for one beacon (no new field needed):**

| Timestamp | Where | Meaning | Measured in SCN-001 seed 0 (probe T10, 32 970 receptions) |
|---|---|---|---|
| `pb.time` (payload field) | `createBeacon` ← `getVehicleData` ← CC model `STEPS2TIME(currentTimeStep)` | SUMO time of the vehicle state that holds the transmitted `controllerAcceleration`: the **sampling instant** | consecutive beacons of a sender: exactly 0.100 s apart |
| creation time (`cMessage::getCreationTime`) | set in `createBeacon`, preserved by `dup()` (`cmessage.cc:206`) | OMNeT++ time at which Plexe read the state and built the beacon | 3.2–9.3 ms after `pb.time`; consecutive beacons exactly 0.100 s apart |
| MAC transmission start | Veins `Mac1609_4` (eventlog `BS` of the frame) | channel access after EDCA backoff | not carried in the message; not available at the receiver |
| receive time | `simTime()` in the app | delivery to the app | 0.313–0.735 ms after creation |
| `cMessage::getSendingTime()` at the app | last hop, protocol → app | the dispatch event inside the receiver | not a sender-side time |

The "send time" that exists at the receiver is the creation time. The
timestamp of the sampled value is `pb.time`. In SCN-001 the two give the same
Δt (0.100 s). They would differ only if the beacon interval were not a
multiple of the SUMO step. **Proposed (P-WP3-001):** `Δt = pb.time[k] − pb.time[k−1]`.

**Validation that already exists (reused, not duplicated):**
- `BaseProtocol::isDuplicated` drops every beacon with `seq ≤ last accepted
  seq` of its sender. That covers duplicates and out-of-order beacons, before
  any app.
- The hook `duplicatedMessageReceived` lets them be counted.
- `knownBeacons` tracks the last sequence number per sender.
- Frame-kind dispatch is in `BaseProtocol::handleLowerMsg`.

Probe T10: no gaps and no non-increasing sequence numbers in SCN-001.
Because accepted beacons of a sender have strictly increasing `seq` and
non-decreasing `pb.time` (0.1 s period > 0.01 s step), Δt > 0 always holds
for P-WP3-001. The filter's rejection of `Δt ≤ 0` can only trigger if the
beacon interval falls below the SUMO step.

**Gap: no freshness check.** Nothing in Plexe or the CC model limits the age
of cooperative data (§8.1). The smallest extension uses existing data:
age = `simTime() − pb.time` (P-WP3-003). The limit value is Pending
(ADR-WP3-008).

| # | Question | Status |
|---|---|---|
| D1 | `tau_f` candidate values and source | Pending (ADR-WP3-008) |
| D14 | Δt source | **Proposed:** P-WP3-001 |
| D15 | Message-validity policy (freshness limit) | **Proposed** rule P-WP3-003; limit Pending |
| D16 | Filter initialization and reset (front vehicle change, outage, fallback/recovery) | Pending (ADR-WP3-008). Fact: `frontId` is constant in WP3 scenarios; CACC outputs 0 until both a leader and a front beacon arrive (`caccInitialized`, never reset) |
| D17 | Missing and stale messages | Missing: no call, and the CC model holds the last value (ZOH) — existing behaviour. Stale: P-WP3-003. Duplicate/out-of-order: handled by Plexe |

### 5.4 Filter lifecycle review (`src/cacc/FirstOrderLowPassFilter.h`)

| Aspect | Current behaviour | Assessment |
|---|---|---|
| Initialization | not initialized after construction. `initialize(a0)` sets the state; `update()` before that throws `std::logic_error` | correct. The value of `a0` is the caller's policy (D16) |
| Reset | `reset()` clears the state; `initialize()` is required again | correct. When to reset is D16 |
| Variable Δt | `α = exp(−Δt/τ_f)` per call; exact for any Δt > 0 (unit test: 100-step closed form) | correct for P-WP3-001 |
| Invalid input | throws `std::invalid_argument` for `τ_f ≤ 0`, non-finite `τ_f`, `Δt ≤ 0`, non-finite `a_rx` or `a0`; the state stays unchanged | correct. Inside OMNeT++ an uncaught exception ends the run with a runtime error (fail loudly). The caller must not catch and ignore it |
| Duplicate timestamp (Δt = 0) | rejected | cannot occur after Plexe's duplicate check under P-WP3-001 (see §5.3) |
| Fallback interaction | none; the filter has no notion of controller mode | by design. Whether it keeps updating in ACC_ACTIVE is D16/D19. ACC does not read `frontControllerAcceleration`, so updating does not affect ACC |
| Recovery interaction | none | re-initialization on recovery is D16/D19 |

**Finding:** no defect. Minor test gap: `initialize(NaN)` is rejected in the
code, but no unit test covers it. Smallest correction: one check in
`test_first_order_lpf.cc`. Not added, because this task changes no code.

Status: Implemented, Compiled, Unit tested (T8, re-run T11). **Not**
integrated, and no scenario uses it.

## 6. Actuator dynamics: **Verified (existing SUMO model)**

The component is SUMO `FirstOrderLagModel`, created by default for every CC
vehicle (`MSCFModel_CC::createVehicleVariables`; `engineModel = FOLM`) and
applied once per step in `MSCFModel_CC::finalizeSpeed`:

```
continuous:   τ_a · da/dt + a = u
SUMO:         a[k+1] = clamp( α·u[k] + (1 − α)·a[k],  −decel, accel ),   α = Δt / (τ_a + Δt)
```

This is the backward-Euler discretization. At Δt = 0.01 s, τ_a = 0.5 s:
`1 − α = 0.980392`, versus `exp(−Δt/τ) = 0.980199` for the exponential form.
ADR-WP3-004 accepts the SUMO discretization unchanged (D6 closed). It is not
replaced, and no second lag is added.

Configuration check (WP3-ARCH-002): `*.node[*].scenario.engineTau = 0.5 s`
applies to every vehicle. `BaseScenario::initializeControllers` sends it to
each vehicle as `CC_PAR_ENGINE_TAU`. `useRealisticEngine = false` for all.
All three registered scenarios inherit these lines from SCN-001 unchanged.
The per-step test (T6) checks the leader only. The followers' commanded `u`
is not in the FCD output, so their lag is verified by configuration and
source, not by a trace.

- `τ_a`: ini `scenario.engineTau = 0.5 s` → `CC_PAR_ENGINE_TAU` (also vType
  `tauEngine = 0.5`). `Δt` = SUMO step (`TS` = 0.01 s).
- Limits: vType `accel = 2.5`, `decel = 9.0` m/s². `uMin/uMax = ±1e6 m/s²`
  (`BBaseScenario.ned` defaults) leave `u` effectively unclamped.
- `useRealisticEngine = false` in all configurations, so `RealisticEngineModel`
  is not instantiated.
- Duplicate lag: none. The only lag is in `finalizeSpeed`, and the controllers
  compute `u` from the state without their own lag.

**Verification** (§11, test T6): leader of `BrakingCACC`, per-step SUMO FCD at
6-digit precision, step command `u = −8 m/s²`:
`(a[k+1] − u)/(a[k] − u) = 0.980392` for all 61 steps
(max deviation 2.4·10⁻⁷ from `τ/(τ+Δt)`, 1.9·10⁻⁴ from `exp(−Δt/τ)`).
The first step gives `a = −0.15686 = α·(−8)`.

## 7. Communication measurements: **Planned** (method demonstrated, not implemented)

Recorded today: Plexe `BaseProtocol` vectors `busyTime` and `collisions`
(per second), and `leaderDelay` / `frontDelay`. The last two are the **time
between consecutive received beacons** (beacon reception interval). They are
not latency and must not be used as latency. The Veins `Mac1609_4` scalars
exist but are disabled by `**.scalar-recording = false`. They can be enabled
without changing behaviour (T13, P-WP3-006).

Identifiers and timestamps in the beacon path (details in §5.3):

| Quantity | Source |
|---|---|
| sender id | `PlatooningBeacon.vehicleId` |
| sequence number | `PlatooningBeacon.sequenceNumber`, per sender, +1 per beacon, from 0 |
| creation time (OMNeT++) | `cMessage::getCreationTime()`, preserved through `dup()` to the receiver |
| state time stamp | `PlatooningBeacon.time` = SUMO time of the sampled state |
| receive time | `simTime()` at the app |
| receiver id | receiving module's `positionHelper->getId()` |

Definitions (P-WP3-005), demonstrated with the throwaway probe (T10):

```
match key:  (sender_id, sequence_number) per receiver
PDR(s→r)  = N_received(s→r, unique keys) / N_created(s, while r present)
latency   = t_receive(app) − creationTime          (OMNeT++ simulation time)
```

SCN-001 seed 0: PDR 100 % on all 56 pairs; latency 0.313–0.735 ms (mean
0.365 ms). Under loss, duplicates and out-of-order beacons are dropped by
`isDuplicated` before the app. A record of them needs the
`duplicatedMessageReceived` hook (protocol subclass), and is not needed for
PDR. Jitter: estimator **Pending** (D7).

## 8. CACC-to-ACC fallback: **Designed** (ADR-WP3-005/006), implementation **Blocked**

### 8.1 Existing support (inspected)

- Per-vehicle switching: `CommandInterface::Vehicle::setActiveController(ACC|CACC)`
  writes `PAR_ACTIVE_CONTROLLER` of **one** SUMO vehicle. It takes effect
  immediately, with no ramp or bumpless transfer. The actuator state `a` is
  kept across the switch (§6), so the actual acceleration is continuous; the
  command `u` can jump. Because the call addresses one vehicle, vehicle-level
  fallback (ADR-WP3-005) needs no change to Plexe or SUMO, and unaffected
  vehicles are untouched unless the supervisor calls them.
- The ACC (`_acc`) uses only the SUMO radar gap and relative speed. It needs no
  V2V, so it is a valid fallback target.
- ACC headway: `setACCHeadwayTime(h)`. `BaseScenario` sets it once at
  initialization: `accHeadway` for followers (0.1 s in the CACC configuration,
  inherited from the Plexe example) and `leaderHeadway` for the leader. A
  fallback `h_ACC` would be applied either through `scenario.accHeadway` or
  by `setACCHeadwayTime` at the switch. The current 0.1 s is **not** an
  approved `h_ACC` (D10).
- Staleness: **none**. `caccInitialized` is set once and never cleared. With
  `usePrediction = true`, the last received speed is extrapolated with no time
  limit.
- Sequence handling: `BaseProtocol::isDuplicated` drops `seq ≤ last` for each
  sender before any app sees the beacon. The virtual hook
  `BaseProtocol::duplicatedMessageReceived(pkt, frame)` is called for every
  dropped beacon. A protocol subclass can use it to count duplicates and
  out-of-order beacons without changing the dropping behaviour.

### 8.2 State design (designed, not implemented)

One supervisor per follower, in the same project app as §5.2. It acts only
on its own vehicle (`setActiveController`, `setACCHeadwayTime`).

**Which senders to monitor (P-WP3-002, Proposed):** both the front vehicle
and the leader. Evidence: `_cacc` reads the front speed and acceleration
(α1, α3) and the leader speed and acceleration (α2 = 0.5, α4 = −0.1). Only the
gap term uses the radar. With `usePrediction`, both are extrapolated with no
time limit (`MSCFModel_CC.cpp:480–482`). For vehicle 1 they are the same
sender.

**ACC in fallback (existing behaviour, inspected):** `_acc`:
`u = −(1/h)·(v − v_pred + λ(−d + h·v + 2))`, with radar `d` and `v_pred`,
`λ = 0.1` and a 2 m standstill gap. In ACC mode the CC model applies
`min(u_cc, u_acc)`. The followers' cruise set-point is `leaderSpeed + 10 m/s`
(`SimpleScenario.cc:49`, `BrakingScenario.cc:64`), so ACC governs while a
vehicle is ahead. A switch is a plain assignment
(`MSCFModel_CC.cpp:999`): no reset, no bumpless transfer. `caccInitialized`
stays true, so CACC resumes immediately from the latest data. The gap
targets differ: CACC 5 m, ACC `2 + h_ACC·v`.

| | `CACC_ACTIVE` | `FALLBACK_TRANSITION` | `ACC_ACTIVE` | `CACC_RECOVERY` |
|---|---|---|---|---|
| Entry | initial state (Plexe CACC after `caccInitialized`); from `CACC_RECOVERY` when the counter reaches `N_recovery` | from `CACC_ACTIVE` on timeout or validity failure | exit of `FALLBACK_TRANSITION`; from `CACC_RECOVERY` on invalid message (Pending, D19) | from `ACC_ACTIVE` on the first valid message from every monitored sender |
| Exit | age of last accepted front **or** leader beacon > `T_v2x_timeout` (P-WP3-002/003) | **Pending (D18)** | first valid message (P-WP3-003) | counter ≥ `N_recovery` → `CACC_ACTIVE`; gap or stale → reset counter / `ACC_ACTIVE` (Pending, D19) |
| Active controller | Plexe CACC | **Pending (D18)** | Plexe ACC, headway `h_ACC` | **Pending (D19)**; ACC is the only one not depending on the data being validated |
| Message information | per monitored sender: `seq`, `pb.time` of the last accepted beacon (existing fields) | same | same | same + consecutive-`seq` counter (P-WP3-004) |
| State variables | `state`, `t_last[front]`, `t_last[leader]`, `seq_last[…]`, the timeout self-message | + entry time | + entry time | + `n_valid` |
| Command behaviour | none (Plexe drives) | **Pending (D18)**; the existing APIs allow an immediate switch only | `setACCHeadwayTime(h_ACC)` + `setActiveController(ACC)` on entry | **Pending (D19)**; on exit `setActiveController(CACC)` |
| Failure handling | timeout self-message at `pb.time_last + T_v2x_timeout`, rescheduled on every accepted beacon: deterministic, no polling period | — | an outage persists → stay | gap or stale → see Exit |
| Logging | one event per transition: `t`, vehicle id, from, to, cause, the triggering sender, `seq`, age; plus the existing Plexe vectors | same | same | same + `n_valid` |

Parameters (configuration only, no defaults, recorded in every manifest):
`T_v2x_timeout` [s], `h_ACC` [s], `N_recovery` [count] (ADR-WP3-006/008).

### 8.3 Why it is not implemented

The state machine cannot be implemented without inventing behaviour:

- D8: `T_v2x_timeout`, and whether it applies to the front vehicle, the
  leader or both. CACC needs both.
- D10: `h_ACC`.
- D15: the message-validity policy: freshness limit, sequence-gap rule,
  field plausibility, and what "consecutive" means for `N_recovery` (sequence
  numbers, or the arrival order of accepted messages).
- D18: what `FALLBACK_TRANSITION` does (controller, duration, exit
  condition). CACC holds 5 m and ACC targets `2 + h_ACC·v`, so a direct
  switch produces a gap transient.
- D19: what `CACC_RECOVERY` does (controller held, gap condition, LPF reset).
- `N_recovery` candidate values: pending experimental design (ADR-WP3-006).

A configurable implementation would still need D15, D18 and D19, because
those define the logic itself, not only its thresholds.

## 9. Leader maneuvers

### 9.1 Synchronized acceleration (`WP3-SYNC-ACC`, `SinusoidalCACC`): **Verified (execution), partially meets §2.6**

Upstream Plexe Sinusoidal example: leader CC set-point
`v_des(t) = 100 km/h + 10 km/h · sin(2π·0.2 Hz·(t − 5 s))`, updated every 0.1 s.
Followers respond only through Plexe CACC with beaconed leader and front data.

Observed (seed 0, 0.1 s samples): leader `v ∈ [26.49, 29.74] m/s`. The
commanded ±2.78 m/s amplitude is not reached because the leader's CC
acceleration saturates at `ccAccel = 1.5 m/s²` (`u_min = −1.500`).
Followers: `|e_i| ≤ 0.115 m`, peak `|a_i|/|a_0|` = 1.02–1.04, peak time
one sample (0.1 s) after the leader.

The following metrics are available from recorded vectors: leader and
follower accelerations, their differences, spacing error, and propagation (at
0.1 s resolution). **"Time to reach the target speed" is not defined for a
sinusoid**. It would need a speed-step scenario, whose target speed and
timing have no source (§10, D11).

Peak follower/leader acceleration ratios > 1 here mean this run provides
**no** evidence of string stability. The `‖H(jω)‖∞ ≤ 1` criterion has not
been evaluated.

### 9.2 Leader hard braking (`WP3-LEADER-BRAKING`, `BrakingCACC`): **Verified (execution), partially meets §2.7**

Upstream Plexe Braking example: the leader applies
`setFixedAcceleration(1, −8 m/s²)` from t = 5 s until standstill; the
actuator lag (§6) applies. Followers respond only through CACC.

Observed (seed 0): no crashes (`crashed = 0`, all 8). All vehicles stop.
Followers' peak deceleration is 8.11–8.21 m/s². The minimum gap is
4.177 m (vehicle 1, `e = −0.823 m`). Minimum TTC is 13.2 s (vehicle 1,
t = 6.11 s; §9.3).

What this scenario does **not** contain: hazard detection, DENM, or local
emergency logic. Braking is scripted for the leader only. Separating hazard
notification (DENM) from the local braking decision requires a hazard
trigger definition and local safety thresholds that have no source (§10, D3, D4, D12).

### 9.3 TTC definition (used for §9.2)

```
closing speed  c_i = −Δv_i = v_i − v_{i−1}
TTC_i          = d_i / c_i        evaluated only if d_i ≥ 0 and c_i > 0
```

No value is produced for `c_i ≤ 0` (not closing) or `d_i = −1` (no vehicle in
front). Minimum TTC is taken over the evaluated samples per vehicle. With
0.1 s samples, the true minimum can be missed between samples. TTC alone
does not prove collision avoidance; the `crashed` flag and the minimum gap
are reported alongside it.

## 10. Open decisions (blocking items)

Closed by WP3-ADR v1 ([decisions.md](decisions.md)): **D2** (filter the
front vehicle's cooperative acceleration only, ADR-WP3-003), **D5** (CAM in
parallel; the beacon stays the CACC input, ADR-WP3-002), **D6** (SUMO
backward-Euler lag accepted, ADR-WP3-004). **D9** is partly closed: recovery
needs `N_recovery` consecutive valid messages (ADR-WP3-006); the values are
pending, and "valid" depends on D15.

| # | Decision | Blocks |
|---|---|---|
| D1 | LPF time constant `tau_f`: candidate values and source | §5, EXP-WP3-LPF-TUNING |
| D3 | ETSI CAM/DENM specification versions | §4 |
| D4 | CAM/DENM encoding: ASN.1 UPER or field-level representation | §4 |
| D7 | Jitter estimator | §7 |
| D8 | `T_v2x_timeout`, and which senders it applies to (front, leader, both) | §8, EXP-WP3-FALLBACK |
| D9 | `N_recovery` candidate values (pending experimental design) | §8, EXP-WP3-FALLBACK |
| D10 | ACC fallback headway `h_ACC` | §8, EXP-WP3-FALLBACK |
| D11 | Speed-step scenario parameters, for "time to reach target speed" | §9.1 |
| D12 | Hazard trigger and local emergency-braking criteria | §9.2 |
| D13 | CAM generation rules, field set and data sources, packet size, access category | §4 |
| D14 | LPF `Δt` source: beacon `time` difference, receive-time difference, or nominal interval | §5.3 |
| D15 | Message-validity policy: freshness limit, sequence-gap rule, plausibility, meaning of "consecutive" | §5.3, §8 |
| D16 | LPF initialization and reset policy | §5.3 |
| D17 | LPF handling of missing and stale messages (duplicates and out-of-order are dropped by Plexe before the app) | §5.3 |
| D18 | Behaviour of `FALLBACK_TRANSITION` (controller, duration, exit condition) | §8 |
| D19 | Behaviour of `CACC_RECOVERY` (held controller, gap condition, LPF reset) | §8 |
| D20 | Whether CAM channel load affecting beacon reception is acceptable; CAM access category | §4.3 |
| D21 | Experiment conditions: leader profile, platoon size, run length, seeds, metric definitions (settling time, oscillation, string-stability estimator) | [../experiments/](../experiments/) |
| D22 | Confirm: for vehicle 1 (front = leader), the front slot is filtered and the leader slot is not | §5.2 |
| D23 | Mechanism for stale and out-of-order injection (WP5 perturbation, out of WP3 scope) | EXP-WP3-FALLBACK |

## 11. Verification record (2026-12-20, `sumo-project`, aarch64)

| ID | Test | Command | Result |
|---|---|---|---|
| T1 | Build/validate all scenarios | `scripts/build.sh` | exit 0. Each config resolves to 1 run with `$sController="CACC"`, `$controller=1`, `$headway=0.1` |
| T2 | SCN-001 rerun vs stored evidence | `scripts/run.sh --seed 0`; `cmp` of `.vec` without run metadata | `.vec` identical. `.sca` differs only in run id, date, process id, result dir and log paths |
| T3 | Synchronized acceleration | `scripts/run.sh --scenario WP3-SYNC-ACC --seed 0` | exit 0. SUMO: 8 inserted, ended at 60 s. OMNeT++: time limit reached; values in §9.1 |
| T4 | Leader braking | `scripts/run.sh --scenario WP3-LEADER-BRAKING --seed 0` | exit 0. SUMO: 8 inserted, ended at 60 s. No crash; values in §9.2 |
| T5 | TTC | analysis of T4 `distance`, `relativeSpeed` | min TTC 13.2 s (vehicle 1) |
| T6 | Actuator lag | `tests/integration/test_actuator_lag.sh` (BrakingCACC, 12 s, per-step SUMO FCD at 6 digits) | ratio 0.980392 on 61 steps (§6) |
| T7 | No duplicate controller | repository search | no controller source in the repository; the empty `src/cacc/*Controller.*` placeholders were removed |

T6 is repeatable with `tests/integration/test_actuator_lag.sh` (exit 0 =
pass). The trajectory and TTC analyses of T3–T5 were one-off verification
scripts and are not part of the repository; their method is given in §9.
Campaign analysis belongs to `v2v-experiment-management`.

### WP3-ARCH-002 (2026-12-20, `sumo-project`, aarch64, g++ 13.3.0)

The repository was copied to `/tmp/v2v-platooning-simulation` in the container
(without `results/`).

| ID | Test | Command | Result |
|---|---|---|---|
| T8 | LPF equation (unit) | `tests/unit/run_unit_tests.sh` | exit 0; 20/20 checks pass: single step, 100-step closed form (err < 1e-12), configured `tau_f`, determinism, initialize/reset, constant input, rejection of `tau_f ≤ 0`/NaN/inf, `Δt ≤ 0` and NaN input |
| T1' | Build/validate all scenarios | `scripts/build.sh` | exit 0; 1 run each (SCN-001, WP3-SYNC-ACC, WP3-LEADER-BRAKING) |
| T6' | Actuator lag (re-run) | `tests/integration/test_actuator_lag.sh` | exit 0; ratio 0.980392 on 61 steps, max deviation 2.43·10⁻⁷ from `τ/(τ+Δt)` |
| T2' | SCN-001 regression | `scripts/run.sh --scenario SCN-001 --seed 0`, compared with `results/SCN-001/20261220T124218Z_seed0` | exit 0; all 55 572 `.vec` data lines and the `.vec` declarations identical; `.sca` identical apart from run metadata and output paths. Expected, because no simulation input changed |

Not tested, because not implemented: the LPF in the beacon path, CAM,
fallback/recovery, and per-message logging.
