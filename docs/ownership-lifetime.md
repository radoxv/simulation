# Ownership, Lifetime (`-gc none`), and Error Atomicity — `radoxv/simulation`

`radoxv/simulation` supports both V's default GC and `-gc none` manual memory
management with **0 leaks** under GCC ASan/LSan/UBSan (`make lsan`) and **0
diagnostics** under `vlint` (`make lint`).

## 1. Single Ownership and Idempotent `destroy()`

Every heap-owning type in `radoxv/simulation` has a single logical owner and an
idempotent `destroy()` method safe to call repeatedly or on a zero-initialized
value:

| Module | Owning types requiring `destroy()` | Borrowed views (NEVER freed by caller) |
| --- | --- | --- |
| `simulation` | `VirtualClock`, `FaultInjector`, `Trace`, `NetPacket`, `SimNet`, `SimDisk`, `Sim` | `TraceHeaderView`, `TraceEntryView`, `TraceReplayCursor`, `TraceV2Index`, `TraceV2Cursor` |
| `simulation.engine` | `Simulation`, `Integrator` | `EventView`, `ModelRef` |
| `simulation.robotics_sim` | `Scenario`, `SimulationRun`, `Receipt`, `PointMassProvider`, `DiffDriveProvider` | `ProviderRef`, `StepSampleView`, `ReceiptView` |

- **Value types (zero heap ownership):** `FaultRule` (borrowed `point_tag` when
  passed to `inject`, cloned internally), `FaultDecision`, `ReplayReport`,
  `NetSendOutcome`, `NetStats`, `DiskCrashReport`, `SimRunReport`,
  `EventHandle`, `AdvanceReport`, `EngineStats`, `StepDiagnostics`, `Hasher256`,
  `SimToRealGap` (cloned into `Scenario` and `Receipt`).
- **Never shallow-copy owning structs:** do not copy an initialized
  `VirtualClock`, `Trace`, `Sim`, `Simulation`, `Integrator`, `Scenario`,
  `SimulationRun`, or `Receipt` by value and call `destroy()` on both copies.
  Use explicit `.clone_receipt()` where independent ownership is required.

## 2. Borrowed Reference Lifetime Contracts

1. **`VirtualClock.monotonic_source() !bctx.MonotonicClockRef`:**
   - The returned `MonotonicClockRef` holds a borrowed pointer to the
     heap-pinned `base.clock.ManualClock` state.
   - **Invariant:** `VirtualClock` MUST remain alive until every `bctx.Context`,
     `bctx.Cancel`, or `tasks.schedule.WheelScheduler` referencing that
     `MonotonicClockRef` has been closed/destroyed.
2. **`TraceReplayCursor` & `*View` structs (`TraceEntryView`, `EventView`, `StepSampleView`, `ReceiptView`):**
   - `TraceReplayCursor` stores `(trace_id, expected_gen, expected_len, pos)` with
     zero raw `&Trace` pointers, where `trace_id` is assigned atomically via
     `base.clock`'s lock-free `sync.stdatomic` domain-ID counter (process-global,
     thread-safe across concurrent `new_trace`/`decode_trace` calls, and immune to
     allocator address reuse after `destroy()`). Callers pass `&trace` on each
     `next` / `next_nondet_input_into` call, catching cross-trace or
     mutation-during-replay mismatches cleanly.
   - `*View` structs borrow slices/strings from their owning container and are
     invalidated on any subsequent mutation or `destroy()` of the owner.
   - **Exception for DES `EventView` during `ModelRef` dispatch:** before
     invoking `model.step_fn`, `engine.Simulation.step` detaches the current
     event into a local owned frame and frees its payload only after `step_fn`
     returns. Therefore `ev.payload` remains valid throughout the callback even
     if the callback calls `schedule()` or `cancel()`.
3. **`ModelRef`, `ProviderRef`, and `ProviderInfoFn`:**
   - `PointMassProvider` and `DiffDriveProvider` heap-pin their internal state
     (`&PointMassState` / `&DiffDriveState`), so moving the wrapper value does
     not invalidate `ProviderRef.self`. Callers still must keep the provider
     alive until `run_scenario` returns, then call `destroy()`.
   - `ProviderInfoFn` MUST return borrowed/static string fields (never freshly
     allocated per call), because callers inspect `ProviderInfo` without freeing it.
4. **Re-entrancy guards (`Sim.run` and `engine.Simulation.step`/`advance`):**
   - Re-entrant `Sim.run` or `Simulation.step`/`advance`/`advance_traced` from
     inside a callback fails closed with `err_reentrant_call` (`240025` /
     `241020`). If `destroy()` is called from inside a callback, teardown is
     deferred until the active dispatch frame unwinds so outer frames never
     experience UAF.
5. **`IError` cleanup under `-gc none`:**
   - All library errors are created with `base.errors.new_literal(...)`.
   - Catching callers under `-gc none` MUST release handled errors with
     `errors.destroy_error(err)`.

## 3. Error Atomicity Matrix

Rejected requests / capacity errors are strictly distinguished from committed
intentional injected faults:

| Operation | Guaranteed state on error |
| --- | --- |
| `VirtualClock.advance` / `advance_ns` / `advance_to_ns` / `apply_wall_skew` | **Unchanged** (monotonic and wall clocks validated before mutating either) |
| `FaultInjector.declare_point` / `inject` / `remove` | **Unchanged** (duplicate ID, undeclared point, incompatible kind, or capacity overflow leaves rule table unchanged) |
| `Trace.record` / `encode_into` / `encode_v2_into` / `decode_trace` / `TraceV2Cursor.next` | **Unchanged** (`record` checks monotonic time, payload size, and capacity before appending; `encode_into`/`encode_v2_into` validate `dst.len` before writing; `decode_trace` frees partial entries on error; `TraceV2Cursor.next` validates chunk boundaries before advancing cursor state) |
| `SimNet.send` / `try_deliver` / `partition` / `heal` | **Rejected request / capacity / full-trace error:** **unchanged** (queue, trace, counters, AND next RNG output rolled back via preflight snapshot). **Committed partition reject:** returns `err_network_partitioned`, increments `partition_rejected`, draws 0 RNG. **Committed `.fail_error` fault:** returns `err_fault_injected` and records trace/activation |
| `SimDisk.write_sector` / `read_sector_into` / `fsync` | **Rejected request / capacity / full-trace error:** **unchanged** (including RNG). **Committed `.fail_error` fault:** returns `err_disk_io_fault`, increments `io_faults`, records trace, leaves disk bytes & pending sectors unchanged. **Committed `.partial_write` fault:** intentionally overlays prefix bytes onto latest pending (or durable) sector bytes |
| `engine.Simulation.schedule` / `schedule_after` / `cancel` | **Unchanged** on past timestamp, capacity overflow, or invalid/cross-engine handle |
| `engine.Simulation.step` / `advance` / `advance_traced` | Pre-dispatch checks (`ctx.check()`, `until_ns < now_ns`, `max_dispatch == 0`, invalid model, re-entrancy, trace capacity) leave clock and queue **unchanged**. If `model.step` returns an error mid-dispatch, clock sits at that event's timestamp, revision reflects the dispatch, and remaining future events stay intact |
| `engine.Integrator.step_into` / `step_hamiltonian_into` | **Unchanged `dst`**: all stages are computed in internal scratch buffers and checked for finiteness, `t + dt > t`, and `max_state_norm` BEFORE copying into `dst` |
| `robotics_sim.run_scenario` | On validation, unit/dim mismatch, provider error, NaN/Inf, stability blow-up, or cancellation, all temporary run buffers are freed cleanly (0 leaks) and an explicit error is returned |

## 4. V 0.5.3 `-gc none` Engineering Discipline

- Pre-size every `[]T` with exact `cap` to prevent superseded backing-array
  leaks on append (`mem-append-uncapped-alloc`).
- Isolate narrow-scalar Result unwraps from stack-struct owners when needed to
  avoid `memdup` leaks (`vlang/v#33658`).
- Avoid fixed-size array fields inside generic structs; concrete non-generic
  structs (such as `Hasher256`) stay stack-only with zero heap allocations.
- Verify every test binary, example, and external consumer probe under
  `make lsan` and `make ext-probe`.
