# Architectural Decisions

Decision set version: **WP3-ADR v1** (approved and recorded 2026-12-20, task WP3-ARCH-002).

These decisions are authoritative for WP3. A change to any of them needs a
new approved version of this file. The technical background and the source
locations are in
[wp3-control-and-messaging-design.md](wp3-control-and-messaging-design.md),
and the implementation status is in [implementation-status.md](implementation-status.md).

Status keys used below: **Inspected**, **Designed**, **Implemented**,
**Compiled**, **Unit tested**, **Integration tested**, **Simulation executed**,
**Verified**. They are separate levels; one never implies another.

---

## ADR-WP3-001 — Reuse existing Plexe CACC

**Decision.** Use the Plexe 3.2 CACC (PATH CACC, `MSCFModel_CC::_cacc` in
SUMO 1.22.0). Do not write a new CACC, do not duplicate its logic, and do not
change the algorithm unless a later decision authorizes it. Preserve the
baseline behaviour.

**Consequences.**
- No controller source in this repository. The empty `src/cacc/*Controller.*`
  placeholders were removed in WP3-ARCH-001.
- Any preprocessing (ADR-WP3-003) happens before the CC model's input and
  leaves `_cacc` unchanged.

**Status.** Inspected; baseline Simulation executed and Verified (SCN-001
`.vec` reproduces the stored evidence, see implementation-status §9).

## ADR-WP3-002 — CAM in parallel with the Plexe beacon

**Decision.** ETSI CAM is a separate, parallel communication channel. The
Plexe `PlatooningBeacon` is kept with its current payload, transmission
behaviour and role as the CACC input. CAM gets its own publish and receive
path and its own logging. CAM does not replace the beacon, and the CACC input
does not change from commanded to measured acceleration.

**Constraints.** No invented ETSI fields, encodings, generation intervals or
standard versions. Standard-specific behaviour must come from approved
requirements and the applicable ETSI specification.

**Consequences.** CAM is a separate application module with its own frame
kind, registered with Plexe `BaseProtocol` (design doc §4). CAM shares the
802.11p channel with the beacon, so adding CAM traffic can change beacon
reception through channel load and collisions, even though the message
paths are separate (design doc §4.3).

**Status.** Designed (interface only). Implementation Blocked on
specification inputs (design doc §10, D3, D4, D13).

## ADR-WP3-003 — LPF on the front vehicle's cooperative acceleration

**Decision.** Low-pass filter only the cooperative acceleration received
from the immediate front vehicle, between beacon validation and the existing
Plexe CACC input:

```
front beacon reception -> validation -> extract front cooperative acceleration
  -> LPF -> setFrontVehicleData(...) -> Plexe CACC (unchanged)
```

Do not filter the leader signal, any unrelated field, or CAM data. Do not
change the CACC algorithm or add a second controller.

**Filter (approved formulation).**

```
alpha       = exp(-Delta_t / tau_f)
a_f[k]      = alpha * a_f[k-1] + (1 - alpha) * a_rx[k]
```

`tau_f` is configuration-driven. No final value has been approved, so the
filter must not be enabled with an invented default.

**Verified integration point.** With `useControllerAcceleration = true`,
`_cacc` uses `vars->frontControllerAcceleration`. Only
`PAR_PRECEDING_SPEED_AND_ACCELERATION` writes that variable, and that is
`CommandInterface::Vehicle::setFrontVehicleData`, called with the field
`PlatooningBeacon.controllerAcceleration` in
`SimplePlatooningApp::onPlatoonBeacon` (design doc §5.1).

**Status.** The filter equation is Implemented, Compiled and Unit tested as a
standalone component (`src/cacc/FirstOrderLowPassFilter.h`). The beacon-path
integration is Designed. It is Blocked on `tau_f` and on the policies listed
in design doc §5.3 (D1, D14–D17).

## ADR-WP3-004 — Reuse SUMO FirstOrderLagModel

**Decision.** Use SUMO's `FirstOrderLagModel` as the only actuator lag. Do
not add another one, do not apply the lag twice, and do not change SUMO or
its numerical behaviour. Its discretization is backward Euler:

```
alpha       = Delta_t / (tau_a + Delta_t)
a[k+1]      = a[k] + alpha * (u[k] - a[k])        (then clamped to [-decel, accel])
```

It is not replaced by an exponential discretization. This closes the earlier
open decision D6.

**Status.** Inspected and Verified (`tests/integration/test_actuator_lag.sh`,
re-executed in WP3-ARCH-002; design doc §6).

## ADR-WP3-005 — Vehicle-level CACC-to-ACC fallback

**Decision.** Fallback works per vehicle. Conceptual states:

```
CACC_ACTIVE -> FALLBACK_TRANSITION -> ACC_ACTIVE -> CACC_RECOVERY -> CACC_ACTIVE
```

Use the Plexe/SUMO ACC (`setActiveController(ACC)`). Do not write a new ACC.
Vehicles that are not affected do not switch automatically.

**Unresolved.** `T_v2x_timeout`, `h_ACC`, and any message validity thresholds.
They must not be invented.

**Status.** Designed (design doc §8). Implementation Blocked (D8, D10, D15,
D18, D19).

## ADR-WP3-006 — `N_recovery` is an experimental parameter

**Decision.** `N_recovery` is the number of consecutive valid cooperative
messages required before switching back from ACC to CACC. It comes from
configuration and is recorded in every applicable run configuration and
manifest. There is no single universal value, and a single valid message
is not assumed to be enough. Its candidate values are pending experimental
design. Recovery validation must account for message freshness and sequence
consistency, under the approved message-validity policy.

**Status.** Designed ([../experiments/wp3-fallback.md](../experiments/wp3-fallback.md)).
Candidate values: pending experimental design (none specified in the
repository). Message-validity policy: not yet approved (D15).
