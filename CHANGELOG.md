# Changelog

All notable changes to `radoxv/simulation` are documented in this file.

## [Unreleased]

- Add a fail-closed Linux CI gate requiring 65% line coverage in each executable library source file.

## 0.2.2

- Adopt vlint 0.5.4 and DRIFT 0.19.0, and remove temporary heap buffers from trace encoding, receipt encoding, and disk-read fault metadata.



- **Tooling (`vlint.toml`):** enable `vlint 0.3.6` rules `mem-spawn-stack-addr-leak = "error"` (`vlang/v#35004`) and `mem-uninit-voidptr-hazard = "warn"` (76/76 rules).
- **CI & Concurrency (`simulation_test.v`, `Makefile`, `.github/workflows/ci.yml`, `docs/testing.md`, `README.md`):** add multi-threaded `spawn` ThreadSanitizer tests under `-gc none`, add `make tsan` and `make check-ci`, and enable `run_tsan: true` in CI.
- **CI (`v_deps`):** sync pinned dependency refs to v0.2.2 (storage).
- Bump `tools/drift/cli-version` to `0.16.2` and enable `vlint 0.3.5` (74 rules: `build-prod-lto-perf`, `mem-unsafe-mut-alias-hazard`).

## 0.2.1
- `simulation` (`fault.v`, `trace.v`, `trace_v2.v`, `adapters.v`, `sim.v`):
  - Enforced `memory.check_array_metadata_cap` in `FaultInjectorConfig.validate`, `TraceConfig.validate`, `TraceDecodeLimits.validate`, `NetConfig.validate`, and `DiskConfig.validate` to fail closed with `err_invalid_config` (`240001`) before oversized slice allocations.
  - Replaced pointer-derived `Trace` IDs with a thread-safe, atomically allocated non-repeating `trace_id` (via `base.clock`'s lock-free `sync.stdatomic` CAS counter) across `new_trace` and v1/v2 `decode_trace`, preventing stale `TraceReplayCursor` collisions under allocator address reuse or concurrent trace construction; validated UTF-8 `build_tag` in `TraceConfig.validate`, v1 `decode_trace`, and v2 `open_trace_v2_index`/`decode_trace`.
  - Wrapped `SimNet.send` and `SimNet.try_deliver` timestamp overflow errors into `simulation.err_overflow` (`240005`) with full RNG/fault rollback.
  - Hardened `Sim.run` and `Sim.advance_clock*` to preflight same-domain context deadlines (`next_t >= deadline`) and `max_virtual_time_ns` atomically (both for `step_advance_ns > 0` and callback-driven clock advances) and halt immediately when `destroy()` is called from inside `step_fn`.
- `simulation.engine` (`engine/engine.v`, `engine/integrator.v`):
  - Enforced `memory.check_array_metadata_cap` in `EngineConfig.validate`, wrapped SI unit conversion overflow errors in `schedule_after_quantity` (`err_overflow`, `241008`) and `step_quantity_into` (`err_nan_or_inf`, `241009`), and rejected negative subnormal non-affine SI delays before conversion underflow.
  - Checked `ctx.check()` after the dispatch loop in `Simulation.advance` / `advance_traced` before advancing virtual time to `until_ns`, and checked `max_dispatch` exhaustion before testing the next un-dispatched event's prospective deadline.
  - Preserved bit-exact normal-range `Integrator` results while guarding Velocity Verlet (`half_dt2 * a0`, `half_dt * (a0 + a1)`) and subnormal RK4 increments against avoidable intermediate overflow/underflow.
- `simulation.robotics_sim` (`robotics_sim/robotics_sim.v`, `robotics_sim/providers.v`):
  - Validated UTF-8 metadata in `SimToRealGap.validate`, `ScenarioConfig.validate`, `ProviderInfo.validate`, and `Receipt.verify`, enforced finite total scenario duration (`f64(step_count) * dt_s`), and enforced `rng_algorithm != .unset` and `dt_s <= max_dt_s` (both scenario and provider gaps) in `Receipt.verify`.
  - Hardened `PointMassProvider` and `DiffDriveProvider` to fail closed with `err_nan_or_inf` on non-finite controls/initial states/perturbed wheel speeds (never silently clamping `±Inf`), roll back `DiffDriveProvider` RNG atomically on step failure, and guard extreme-magnitude/subnormal arithmetic without altering normal-range bit parity.

## 0.2.0

- `simulation` (`trace_v2.v`, `trace.v`): added canonical version-2 delta-encoded
  `SIMT` binary trace serialization (`trace_format_version_v2`,
  `trace_max_checkpoint_interval`, `TraceV2Options`, `Trace.encoded_v2_size_bytes`,
  `Trace.encode_v2_into`) with periodic fixed-size 16-byte seek checkpoints,
  backward-compatible v1 and v2 `decode_trace`, bit-identical canonical SHA-256
  `digest()` / `entries_digest()`, zero-allocation random seek (`TraceV2Index`,
  `open_trace_v2_index`, `verify_all`, `entry_at`, `seek_time_ns`,
  `TraceSeekResult`), sequential cross-chunk streaming (`TraceV2Cursor`,
  `cursor_at_index`, `cursor_at_time_ns`), and fail-closed validation against
  outer CRC32C tamper, forged checkpoint offsets/timestamps (full O(N) on
  `decode_trace`/`verify_all`, lazy per-chunk on `TraceV2Index`/`TraceV2Cursor`),
  non-canonical varints, integer overflow, and trailing bytes.
- `simulation.engine` (`engine/event_heap.v`, `engine/engine.v`): replaced the
  generic binary heap in `Simulation` with a tuned 4-ary Structure-of-Arrays
  (SoA) min-heap (`EventHeap`) separating hot 8-byte `time_ns` keys from cold
  metadata with unrolled 4-child move-hole sifting and Floyd O(N) bottom-up
  `heapify()` during tombstone compaction, preserving 100% identical
  `(time_ns, priority, seq)` and `(time_ns, seq)` dispatch order and the O(1)
  top-of-heap-always-live `next_event_ns()` invariant.
- Release workflow (`.github/workflows/release.yml`): enabled
  `attach_drift_evidence: true` for verified release DRIFT gate evidence.
- DRIFT contracts (`simulation-core.toml`, `simulation-engine.toml`): expanded
  from 36 to 40 cases (+3 v2 trace delta/seek/corruption cases, +1 d-ary heap
  tie-break & rebuild case) with 240 killed contract mutants and 100k-event
  differential oracles verified leak-free under `-gc none` ASan/LSan/UBSan.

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
