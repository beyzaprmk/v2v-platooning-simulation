# V2V Platooning Simulation — Project Scope and Engineering Rules

**Repository:** `v2v-platooning-simulation`  
**Project:** Simulation and Performance Evaluation of V2V Communication for Autonomous Platooning  
**Primary scope:** WP3 and the simulation capabilities required to implement and evaluate it.

## 1. Project Purpose

This repository contains the executable V2V platooning co-simulation system.

Its purpose is to model and evaluate cooperative vehicle control, V2V communication, coordinated platoon maneuvers, and safety under dynamic mobility and network conditions.

The simulation stack is:

- SUMO: traffic and vehicle mobility simulation.
- OMNeT++: discrete-event network simulation.
- Veins: communication between SUMO and OMNeT++ through TraCI.
- Plexe: platooning models and existing ACC/CACC capabilities.
- Custom project modules: application messaging, control extensions, maneuver state machines, safety logic, and simulation-side measurements.

The repository is responsible for simulation behavior, not experiment campaign management.

## 2. Functional Scope

### 2.1 Co-simulation

The system must support:

- SUMO and OMNeT++ coupled execution through Veins.
- Consistent simulation-time progression.
- Vehicle and platoon creation.
- Single-lane and multi-lane scenarios where required by the project.
- Reproducible scenario configurations.

The project proposal specifies a target synchronization step of 0.01 seconds. This must be verified through actual execution traces.

### 2.2 Cooperative longitudinal control

Implement and evaluate:

- ACC and CACC behavior.
- Low-pass-filtered CACC (LPF-CACC).
- First-order actuator lag.
- Cooperative acceleration.
- Emergency braking.
- Communication-loss behavior.
- Deterministic fallback from CACC to ACC.

Use existing Plexe implementations when they satisfy the project requirements. Extend or replace them only where a documented requirement cannot be fulfilled.

Do not duplicate existing Plexe functionality without technical justification.

### 2.3 V2V messaging

Implement the project communication behavior:

- ETSI CAM broadcasting.
- ETSI DENM generation and dispatch.
- Required application-level message handling.
- Message reception and validation.
- Communication-triggered control behavior.
- Relevant message timing and state information.

Message payloads and timing must be based on the applicable project requirements and standards. Do not invent standards-compliance claims.

### 2.4 Dynamic platoon maneuvers

The system must support the project-defined maneuver types:

- Cooperative joint lane changing.
- Leader handover.
- Platoon split.
- Platoon join.

Maneuver coordination must use explicit finite-state machines and communication handshakes.

Implement and verify:

- Valid state transitions.
- Required message exchanges.
- Acknowledgement and timeout handling.
- State consistency between participating vehicles.
- Deterministic abort behavior.
- Safe behavior when messages are delayed or lost.

Do not implement a generic FSM framework unless the actual maneuver logic requires it.

### 2.5 Communication and safety perturbations

The simulation must support controlled evaluation of:

- Packet loss.
- Communication delay.
- Jitter.
- V2V link blackout.
- Burst packet loss.
- Emergency braking during communication degradation.
- Communication failure during a maneuver.

Perturbations must be configurable and reproducible.

### 2.6 Simulation-side measurements

The simulation must expose the data needed to evaluate:

**Communication metrics**
- Packet Delivery Ratio (PDR).
- End-to-end latency.
- Jitter.
- Message transmission and reception events.

**Control and vehicle metrics**
- Vehicle speed.
- Acceleration.
- Inter-vehicle spacing.
- Spacing error.
- Platoon speed variance.
- Time-to-Collision (TTC).
- Controller mode and fallback transitions.
- Maneuver and FSM state transitions.

Measurements must have clear definitions, units, timestamps and vehicle identifiers.

Do not silently substitute one metric definition for another.

## 3. Architecture Boundaries

The simulation repository owns:

- SUMO scenario files.
- OMNeT++ network configurations.
- Veins integration.
- Plexe integration and extensions.
- C++ simulation modules.
- Application-level V2V message definitions.
- Controller and maneuver logic.
- Simulation event and measurement generation.
- Simulation build and execution scripts.

The simulation repository does NOT own:

- Experiment campaign databases.
- Experiment scheduling and orchestration policies.
- Experiment result dashboards.
- Statistical campaign analysis.
- Long-term experiment artifact management.
- Experiment report generation.

These responsibilities belong to `v2v-experiment-management`.

## 4. Technology and Version Constraints

The validated target environment is:

- Ubuntu 24.04 ARM64.
- SUMO 1.22.0.
- OMNeT++ 6.2.0.
- Veins 5.3.1.
- Plexe 3.2.
- Python 3.12 for supporting scripts.

Do not upgrade or replace these components without an explicit technical requirement and compatibility assessment.

Existing installed software and working configurations must be inspected before creating replacement implementations.

Dockerfile development is not a prerequisite for WP3 implementation. Do not modify Docker configuration unless explicitly assigned.

## 5. Development Rules

1. Inspect existing source code and the installed Plexe/Veins examples before implementation.
2. Reuse existing capabilities when technically appropriate.
3. Never invent physical, control, network or simulation parameters.
4. Every new parameter must have a documented source and unit.
5. Keep configuration separate from implementation.
6. Do not silently change existing simulation behavior.
7. Do not create placeholder implementations presented as completed functionality.
8. Build and execute the actual simulation before reporting it as working.
9. Build and run scripts must propagate errors through non-zero exit codes.
10. Do not report tests that were not executed.
11. Do not introduce unrelated frameworks, dependencies or abstractions.
12. Preserve original third-party copyright and license notices.
13. Keep generated simulation outputs out of source directories unless explicitly required.
14. Do not modify the Experiment Management repository.

## 6. Verification Requirements

Every implemented capability must have evidence.

Minimum verification levels:

- Static/code-level checks.
- Compilation.
- Unit or module-level tests where applicable.
- Integration tests.
- Actual simulation execution.
- Output and log inspection.
- Scenario-specific functional verification.

For CACC, verify vehicle behavior against the selected Plexe reference configuration.

For messaging, verify actual transmission, reception, payload and timing.

For maneuvers, verify state transitions, completion, timeout and abort behavior.

For communication degradation, verify the injected network condition and resulting control behavior.

Never treat compilation success as proof of simulation correctness.

## 7. Project Success Criteria

The project proposal includes the following target criteria. They are evaluation targets, not results that may be assumed:

- TraCI synchronization at Δt = 0.01 s.
- No simulation crashes or socket desynchronization in the evaluated baseline.
- Baseline steady-state spacing and velocity deviation within 5% of the selected Plexe reference.
- CAM target frequency of 10 Hz.
- DENM dispatch within one simulation step of hazard onset.
- Platoon stability criterion: ||H(jω)||∞ ≤ 1.
- TTC > 1.5 s and zero collisions in the specified safety evaluations.
- Deterministic CACC-to-ACC fallback under the specified communication timeout.
- Nominal maneuver completion without deadlocks.
- Deterministic maneuver abort under the specified communication-loss conditions.
- Nominal communication targets: PDR ≥ 90%, latency ≤ 50 ms, jitter ≤ 10 ms.
- Baseline speed variance target: ≤ 0.25 m²/s².

Each criterion must be linked to an explicit test scenario, measurement definition and verification method. Do not claim compliance without evidence.

## 8. Out of Scope

Unless a formal project change is approved, do not:

- Replace SUMO, OMNeT++, Veins or Plexe with another simulation stack.
- Develop a real vehicle deployment or hardware controller.
- Add unrelated machine-learning models.
- Implement unrelated traffic management features.
- Build a generic simulation platform beyond the project requirements.
- Create speculative protocol features.
- Develop experiment-management functionality inside this repository.

## 9. Definition of Done

A task is complete only when:

1. Its requirements are traceable to the project scope.
2. The implementation is present and integrated.
3. Relevant tests have been executed.
4. The actual results and failures are documented.
5. Configuration and parameter sources are documented.
6. No unrelated repository changes were introduced.
7. The implementation status is accurately reported.

Every agent task must identify its requirement, affected components, expected behavior, tests and deliverables before implementation.