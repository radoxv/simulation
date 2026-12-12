# Changelog

All notable changes to `radoxv/simulation` are documented in this file.

## [Unreleased]

- Initial `0.1.0` design, documentation, DRIFT contracts, and implementation in progress.

## 0.1.0

- Root module `simulation` (`240000..240999`): monotonic `VirtualClock` backed
  by `base.clock.ManualClock` and `bctx.MonotonicClockRef`, declared-point-only
  `FaultInjector`, CRC32C-framed binary `Trace` with zero-allocation SHA-256
  digests and `TraceReplayCursor` for nondeterministic-input replay, bounded
  in-memory `SimNet` (partition/heal, latency/jitter, drop/delay/duplicate) and
  `SimDisk` (buffered writes vs `fsync`, deterministic crash tearing), and the
  `Sim` deterministic systems harness with safety invariants and liveness
  predicates.
- Submodule `simulation.engine` (`241000..241999`): bounded discrete-event
  `Simulation` backed by `collections.tree.Heap` and
  `collections.slots.SlotMap` with stable `(time_ns, priority, seq)` tie-break
  ordering, generational cancellation with automatic tombstone compaction,
  SI-unit scheduling via `kernels.units`, `state.Revision` tracking, and
  zero-allocation workspace `Integrator` (`.euler`, `.rk4`,
  `.symplectic_euler`, `.velocity_verlet`) with explicit stability ceilings.
- Submodule `simulation.robotics_sim` (`242000..242999`): provider-agnostic
  `Scenario`, `ProviderRef`, `SimulationRun`, and CRC32C/SHA-256 `Receipt`
  with mandatory explicit `SimToRealGap` declarations, structural
  `.no_safety_claim` boundary, replay verification, and two deterministic
  reference providers (`PointMassProvider` and `DiffDriveProvider`).
