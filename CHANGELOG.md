# Changelog

All notable changes to `radoxv/simulation` are documented in this file.

## [Unreleased]

- No unreleased changes since `0.1.0`.

## 0.1.0

- Root module `simulation` (`240000..240999`): monotonic `VirtualClock` backed
  by `base.clock.ManualClock` and `bctx.MonotonicClockRef`, declared-point-only
  `FaultInjector`, CRC32C-framed binary `Trace` with zero-allocation SHA-256
  (`Hasher256`) digests and generation-guarded `TraceReplayCursor`, bounded
  in-memory `SimNet` (partition/heal, latency/jitter, drop/delay/duplicate,
  per-link FIFO across delivery delays) and `SimDisk` (sector write coalescing,
  buffered writes vs `fsync`, deterministic crash tearing), and the `Sim`
  deterministic systems harness with safety invariants and liveness predicates.
- Submodule `simulation.engine` (`241000..241999`): bounded discrete-event
  `Simulation` backed by `simulation.VirtualClock`, `collections.tree.Heap`,
  and `collections.slots.SlotMap` (`.retire_slot`) with stable
  `(time_ns, priority, seq)` tie-break ordering, generational cancellation with
  automatic tombstone compaction, SI-unit scheduling via `kernels.units`,
  `state.Revision` tracking, `advance_traced`, and zero-allocation workspace
  `Integrator` (`.euler`, `.rk4`, `.symplectic_euler`, `.velocity_verlet`)
  with scaled RK4 increment and explicit stability ceilings.
- Submodule `simulation.robotics_sim` (`242000..242999`): provider-agnostic
  `Scenario`, `ProviderRef`, `SimulationRun`, and CRC32C/SHA-256 `Receipt`
  with private owned storage, dual `scenario_gap` + `provider_gap` disclosures,
  structural `.no_safety_claim` boundary, replay verification, and two
  heap-pinned deterministic reference providers (`PointMassProvider` and
  `DiffDriveProvider`).
- Verified locally with `make check`: `check-imports`, `check-docs`,
  `ext-probe` (GC + `-no-skip-unused` + `-gc none` ASan/LSan/UBSan), `fmt`,
  `vet`, 6 native unit/law suites + `examples/basic`, `lsan` (0 leaks),
  `vlint` schema v2 (72 rules, 0 diagnostics), `bridge-provenance`,
  `v -os windows -check`, and 4 owner-approved DRIFT 0.3 contracts / 36 cases
  (`gate green`, 210 killed contract mutants).
