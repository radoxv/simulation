# Module `simulation.engine` — Discrete-Event Simulation & ODE Integrators

- **Import:** `import simulation.engine`
- **V6 Surface:** `simulation.engine` (P2)
- **Error Code Range:** `241000..241999`
- **Source Files:** `engine/engine.v`, `engine/event_heap.v`, `engine/integrator.v`

## Responsibilities

Separates domain discrete-event simulation (DES) and continuous/hybrid
digital-twin numerical integration from distributed fault injection.

## Core Types & Contracts

### 1. Discrete-Event `Simulation` (`engine/engine.v`)

- `TieBreakPolicy`: `.unset`, `.priority_then_fifo` (`(time_ns, priority, seq)`
  ascending), `.fifo_only` (`(time_ns, seq)` ascending).
- `EngineConfig` (with `.validate() !`): `seed`, `rng_algorithm`
  (`kernels.random.Algorithm`), `initial_time_ns`, `max_events > 0`,
  `max_payload_bytes >= 0`, `tie_break_policy`.
- Backed directly by `simulation.VirtualClock` (exporting
  `clock_monotonic_source() !bctx.MonotonicClockRef`), an internal tuned 4-ary
  Structure-of-Arrays min-heap (`EventHeap` in `engine/event_heap.v`, storing
  contiguous 8-byte `time_ns` keys separately from metadata with unrolled
  move-hole sifting and Floyd O(N) bottom-up `heapify()`), and
  `collections.slots.SlotMap` (`.retire_slot` wrap policy paired with
  non-repeating monotonic `seq` in `EventHandle`). Repeated `schedule` +
  `cancel` cycles automatically compact dead heap tombstones in O(N) time, and
  stripping dead top entries on `cancel`/`step` maintains the invariant that
  `next_event_ns()` is an O(1) pure read-only `&Simulation` lookup.
- `EventSpec` -> `schedule(spec) !EventHandle` /
  `schedule_after(delay_ns, priority, kind, target_id, payload) !EventHandle` /
  `schedule_after_quantity(dt units.Quantity, priority, kind, target_id, payload) !EventHandle`
  (converts SI time quantities via `kernels.units` with deterministic
  nearest-nanosecond `math.round` after verifying finite seconds in
  `[0, 2^64 - 1024)` ns; rejects non-time dimensions with `err_unit_mismatch`
  `241013`).
- `cancel(h EventHandle) !bool`: rejects uninitialized or cross-engine handles
  with `err_invalid_event` (`241006`); returns `true` if live and canceled,
  `false` if already dispatched (including the currently running event) or
  already canceled.
- `ModelRef` vtable: `new_model_ref(self voidptr, step_fn ModelVTableStepFn) !ModelRef`
  where `ModelVTableStepFn = fn (self voidptr, mut sim Simulation, ev EventView) !`.
  Models may schedule future events on `sim`, read `sim.now_ns()`, draw via
  `sim.next_random_u64()` / `sim.next_random_f64_unit()`, and inspect monotonic
  `sim.revision()` (`state.Revision`). Re-entrant `step`/`advance`/`advance_traced`
  calls fail closed with `err_reentrant_call` (`241020`).
- `step(mut ctx, model) !StepOutcome`,
  `advance(mut ctx, until_ns, max_dispatch, model) !AdvanceReport`, and
  `advance_traced(mut ctx, until_ns, max_dispatch, model, mut trace simulation.Trace) !AdvanceReport`:
  reject `until_ns < now_ns` with `err_past_time` (`241003`) and
  `max_dispatch == 0` with `err_invalid_config` (`241001`) atomically, honor
  `bctx.Context` before each dispatch and before the final virtual-clock advance
  to `until_ns` (`err_canceled` / `err_deadline_exceeded`), check `max_dispatch`
  exhaustion before testing the next un-dispatched event's prospective deadline,
  record `.event_dispatch` entries into `trace` under `advance_traced`, and set
  `hit_event_limit: true` when `max_dispatch` stops advancement before `until_ns`.

### 2. Numerical ODE & Symplectic `Integrator` (`engine/integrator.v`)

- `IntegratorMethod`: `.unset`, `.euler`, `.rk4`, `.symplectic_euler`,
  `.velocity_verlet`.
- `IntegratorConfig` (with `.validate() !`): `method`, `dim > 0` (representable
  workspace bounds; even `>= 2` for `.symplectic_euler` and `.velocity_verlet`,
  laid out as `[q_0..q_{m-1}, v_0..v_{m-1}]`), `nan_policy` (must be `.reject`),
  `alias_policy` (`memory.AliasPolicy`), `max_dt > 0`, `max_state_norm > 0`.
- Pre-allocates all scratch buffers (`k1`, `k2`, `k3`, `k4`, `tmp`, `q_tmp`,
  `a0`, `a1`) once in `new_integrator(cfg)` so stepping performs zero heap
  allocations per call.
- `step_into(state, t, dt, mut dst, deriv, user_data) !StepDiagnostics`:
  strictly for `.euler` and `.rk4` (other methods fail with `err_invalid_config`).
- `step_hamiltonian_into(state, t, dt, mut dst, accel, user_data) !StepDiagnostics`:
  strictly for `.symplectic_euler` and `.velocity_verlet` (other methods fail
  with `err_invalid_config`).
- `step_quantity_into(state, t units.Quantity, dt units.Quantity, mut dst, deriv, user_data) !StepDiagnostics`
- **Error atomicity:** validates `state`/`dst` lengths, alias policy, finite
  `t`/`dt`/inputs/derivatives, `t + dt > t` (`err_invalid_step_size`, `241012`),
  and `kernels.numeric.norm_l2(next, .reject) <= max_state_norm`
  (`err_stability_exceeded`, `241014`) BEFORE writing to `dst`.

## Error Codes & Categories (`241001..241020`)

| Code | Constant | `base.errors.Code` category |
| --- | --- | --- |
| `241001` | `err_invalid_config` | `invalid_input` |
| `241002` | `err_uninitialized` | `invalid_input` |
| `241003` | `err_past_time` | `invalid_input` |
| `241004` | `err_limit_exceeded` | `limit_exceeded` |
| `241005` | `err_not_found` | `not_found` |
| `241006` | `err_invalid_event` | `invalid_input` |
| `241007` | `err_invalid_model` | `invalid_input` |
| `241008` | `err_overflow` | `invalid_input` |
| `241009` | `err_nan_or_inf` | `invalid_input` |
| `241010` | `err_length_mismatch` | `invalid_input` |
| `241011` | `err_overlap_denied` | `invalid_input` |
| `241012` | `err_invalid_step_size` | `invalid_input` |
| `241013` | `err_unit_mismatch` | `invalid_input` |
| `241014` | `err_stability_exceeded` | `conflict` |
| `241015` | `err_canceled` | `canceled` |
| `241016` | `err_deadline_exceeded` | `timeout` |
| `241017` | `err_invalid_context` | `invalid_input` |
| `241018` | `err_closed` | `closed` |
| `241019` | `err_model_failed` | `conflict` |
| `241020` | `err_reentrant_call` | `conflict` |
