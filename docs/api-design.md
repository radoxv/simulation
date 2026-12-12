# API Design Guidelines — `radoxv/simulation`

Design rules and review checklist for public APIs in `radoxv/simulation`,
aligned with **V Design Standard 0.2**. Approved behavioural guarantees live in
`.drift/contracts/simulation-*.toml`; this document governs naming, error
contracts, policies, ownership, and evolution.

## 1. Core Principles

1. **Native first & progressive dogfooding.** Reuse V's native `[]u8`, `[]f64`,
   `string`, `?T`, `!T`, `IError` and published upstream primitives
   (`base.clock`, `base.context`, `base.errors`, `memory`, `kernels.bits`,
   `kernels.bytes`, `kernels.numeric`, `kernels.random`, `kernels.units`,
   `codec`, `collections.slots`, `collections.tree`, `state`) rather than
   duplicating parallel clocks, PRNGs, heaps, units, or framing codecs.
2. **Concrete types before interfaces.** Prefer concrete types (`VirtualClock`,
   `FaultInjector`, `Trace`, `SimNet`, `SimDisk`, `Sim`, `Simulation`,
   `Integrator`, `Scenario`, `SimulationRun`, `Receipt`), explicit callbacks
   with `user_data voidptr` last, and narrow non-owning `*Ref` vtables
   (`ModelRef`, `ProviderRef`, with `self voidptr` first) backed by multiple
   real implementations (`PointMassProvider`, `DiffDriveProvider`).
3. **Mechanism over policy.** Zero hidden defaults. Every `*Config` exposes a
   public `.validate() !` method and every policy/mode/status enum places
   `.unset` at index 0 (fail-closed). Never expose `pub: valid bool` or
   `pub: initialized bool` fields on input structs.
4. **Canonical `_into` signatures.** Functions writing into caller-provided
   buffers always place `(inputs..., mut dst, policy/limits...)` with canonical
   parameter name `dst` (e.g., `Trace.encode_into`, `SimDisk.read_sector_into`,
   `Integrator.step_into`, `Integrator.step_hamiltonian_into`,
   `Receipt.encode_into`).
5. **One wrapper per signature.** Use `?T` only for pure local lookups
   (`next_delivery_ns`, `next_event_ns`). Use `!T` or `!(T, bool)` for fallible
   attempts/cursors (`try_deliver`, `TraceReplayCursor.next`) and explicit
   enums (`StepOutcome`, `StepControl`, `NetSendOutcome`) for multi-outcome
   results.
6. **Honest guarantees.** Simulation never replaces real stress/HIL testing;
   `robotics_sim.Receipt` enforces `safety_claim == .no_safety_claim` and
   mandatory `SimToRealGap` disclosures.
7. **Strictly acyclic Phase-07 DAG.** Enforced by `python3 tools/check_imports.py`
   with qualified submodule imports (`import simulation.engine`,
   `import simulation.robotics_sim`, `import base.context as bctx`).

## 2. Public Naming Dictionary

| Verb / Name | Meaning in `radoxv/simulation` | Avoid using for |
| --- | --- | --- |
| `new_*` | Construct an explicit local instance (`new_virtual_clock`, `new_fault_injector`, `new_trace`, `new_sim`, `new_simulation`, `new_integrator`, `new_scenario`, `new_point_mass_provider`, `new_diff_drive_provider`) | Starting background threads or real OS I/O |
| `validate` | Public `.validate() !` on every `*Config` / `FaultRule` / `SimToRealGap` | Silently clamping invalid inputs |
| `advance` / `advance_ns` / `advance_to_ns` | Advance monotonic virtual time or DES horizon forward | Moving virtual time backwards |
| `declare_point` / `inject` / `evaluate` | Register custom fault point, attach `FaultRule`, evaluate deterministically | Injecting faults at undeclared sites |
| `record` / `encode_into` / `decode_*` | Append trace event or serialize/deserialize CRC32C-framed binary payload | Ignoring checksum or trailing bytes |
| `verify` / `verify_replay` / `verify_replay_match` | Check digest integrity or compare replayed execution deterministically | Weakening mismatch diagnostics |
| `schedule` / `schedule_after` / `schedule_after_quantity` / `cancel` | Insert or cancel a discrete event in `engine.Simulation` | Executing callbacks synchronously during schedule |
| `step` / `step_into` / `step_hamiltonian_into` | Execute one discrete event or one numerical ODE integration step | Hidden adaptive multi-stepping without policy |
| `run` / `run_scenario` | Execute bounded harness or robotics scenario with `bctx.Context` checks | Unbounded execution without ceilings |
| `partition` / `heal` / `try_deliver` | Manage simulated network partitions and non-blocking packet delivery | Blocking on real sockets |
| `write_sector` / `read_sector_into` / `fsync` / `simulate_crash` | Operate on simulated buffered vs durable sectors | Touching host filesystem |
| `destroy` | Idempotent teardown under `-gc none` | Releasing borrowed `*View` / `*Ref` targets |

## 3. Disjoint Error Code Ranges (`240000..244999`)

- `simulation`: `240000..240999` (`240001..240022`)
- `simulation.engine`: `241000..241999` (`241001..241019`)
- `simulation.robotics_sim`: `242000..242999` (`242001..242017`)
- Reserved headroom: `243000..244999`

All errors are constructed via `base.errors.new_literal(code, category, msg)`
so callers and DRIFT contracts discriminate strictly on `errors.code_of(err)`
and `errors.category_of(err)`.

## 4. API Review Checklist

- [ ] Every `pub struct`, `pub enum`, and `pub fn` is documented; every `*Config` has `.validate() !`.
- [ ] All policy/mode/status enums have `.unset` first and fail closed; no `pub: valid`/`pub: initialized` input fields.
- [ ] All `*_into` functions use `(inputs..., mut dst, ...)` with canonical `dst`.
- [ ] Vtable callbacks put `self voidptr` first; user callbacks put `user_data voidptr` last.
- [ ] Only allow-listed Phase-07 dependencies are imported (`make check-imports`).
- [ ] Idempotent `destroy()`, error atomicity, `make lsan` (0 leaks), `make lint` (0 diagnostics), and DRIFT contracts agree.
