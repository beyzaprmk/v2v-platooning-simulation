# EXP-WP3-FALLBACK — CACC-to-ACC fallback and recovery

Experiment design version: **v0 (draft)**, 2026-12-20, task WP3-ARCH-002.
Decision set: **WP3-ADR v1** ([../architecture/decisions.md](../architecture/decisions.md)), ADR-WP3-005/006.

**Status: Designed. Not executable.** The fallback supervisor is not
implemented (design doc §8.3), and none of its parameters have values.
Campaign management belongs to `v2v-experiment-management`.

## Purpose

Evaluate safe, deterministic, vehicle-level controller transitions
(`CACC_ACTIVE → FALLBACK_TRANSITION → ACC_ACTIVE → CACC_RECOVERY → CACC_ACTIVE`)
while communication degrades and recovers, using the existing Plexe ACC and
CACC.

## Parameters

All parameters come from configuration, have no default, and are recorded
in every run manifest.

| Parameter | Unit | Meaning | Value / range |
|---|---|---|---|
| `T_v2x_timeout` | s | maximum time without a valid cooperative message before fallback | **pending (D8)**; also pending: which senders it applies to |
| `N_recovery` | count | consecutive valid cooperative messages required for ACC → CACC (ADR-WP3-006) | **pending experimental design (D9)**; one valid message is not assumed to be enough |
| `h_ACC` | s | ACC time headway in fallback | **pending (D10)**; the configured follower `accHeadway = 0.1 s` comes from the Plexe CACC example and is not an `h_ACC` |
| validity thresholds | — | freshness, sequence-gap and plausibility rules | **pending (D15)** |

Controlled variables are the same list as in
[wp3-lpf-tuning.md](wp3-lpf-tuning.md#variables). Their selection for this
experiment is pending (D21). The LPF is not part of this experiment unless a
later decision combines the two.

## Test conditions

None of the degradation conditions can be produced today without
perturbation tooling. Controlled packet loss, outage, delay and reordering are
WP5 work (PROJECT_SCOPE §2.5) and are out of scope for WP3 (D23). This
experiment therefore depends on that capability, or on a minimal injection
mechanism that has to be approved separately.

| Condition | What must be injected | Available mechanism today |
|---|---|---|
| Normal communication | nothing | yes: SCN-001 network (frame error rate 0) |
| Isolated message loss | drop of single beacons of one sender at defined times | **none deterministic**. Veins `mac1609_4.frameErrorRate` gives random, non-targeted loss |
| Consecutive message loss | drop of k consecutive beacons | none |
| Extended outage | no reception for a defined interval > `T_v2x_timeout` | none |
| Stale message reception | delivery with age above the freshness limit | none (the only delay is propagation; also needs D15) |
| Out-of-order reception | delivery with a lower sequence number than one already accepted | none. Plexe also **drops** such beacons in `BaseProtocol::isDuplicated` before the app; they can be counted through `duplicatedMessageReceived` |
| Communication recovery / CACC reactivation | end of the injected condition | follows from the above |

For each condition the expected transitions must be written down before
execution. For example: isolated loss shorter than `T_v2x_timeout` → no
transition. Those expectations depend on D8, D15, D18 and D19.

## Measurements

| Metric | Definition | Status |
|---|---|---|
| Controller state per vehicle | transition events (t, vehicle id, from, to, cause) from the supervisor | **not recorded yet** (supervisor not implemented) |
| Controller transition count | number of transition events per vehicle and run | defined from the event log |
| Time in each state | sum of intervals between transition events, per vehicle and state | defined from the event log |
| Fallback detection time | **reference event not defined**: onset of the injected condition, or reception of the last valid message | D21 |
| Recovery time | **reference event not defined**: end of the injected condition, or first valid message → `CACC_ACTIVE` | D21 |
| Spacing error | `e_i = d_i − d_des`. `d_des` changes with the active controller (CACC: 5 m; ACC: `2 + h_ACC·v_i`); which `d_des` the metric uses: D21 | partly defined |
| Minimum TTC | design doc §9.3 (0.1 s samples) | defined |
| Vehicle acceleration | vector `acceleration` | available |
| Unaffected vehicles | for every vehicle without an injected condition: zero transitions | defined (acceptance check) |

## Scenario template (NOT executable, not registered)

```ini
include ../cacc_leader_maneuvers/omnetpp.ini

[Config CaccFallback]
extends = <base scenario>                                   # D21
description = "EXP-WP3-FALLBACK"
*.node[*].appl_type = "<supervisor app, design doc §8.2>"   # not implemented
*.node[*].appl.vtxTimeout = ${tV2x = <values>}s              # D8
*.node[*].appl.nRecovery  = ${nRecovery = <values>}          # D9, ADR-WP3-006
*.node[*].appl.accFallbackHeadway = ${hAcc = <values>}s      # D10
# communication condition: <injection mechanism>             # D23 (WP5)
```

## Run manifest requirements

Same as [wp3-lpf-tuning.md](wp3-lpf-tuning.md#run-manifest-requirements), with
`experiment_id = "EXP-WP3-FALLBACK"`. In addition, record the values and
provenance of `T_v2x_timeout`, `N_recovery`, `h_ACC` and the validity
thresholds, the injected communication condition with its parameters, and
the affected vehicle ids.

## Prerequisites for execution

1. D8, D9, D10, D15, D18, D19: parameters and supervisor behaviour.
2. The supervisor implementation, with tests: per-vehicle transitions,
   `N_recovery` read from configuration, the invalid / stale / duplicate /
   out-of-order handling of the approved policy, and no transitions for
   unaffected vehicles.
3. D23: an approved mechanism for injecting communication conditions.
4. D21: the controlled conditions and metric reference events.
