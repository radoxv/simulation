# AGENTS.md — radoxv/simulation

Explicit-lifetime V 0.5.3 deterministic simulation library (pin:
`tools/v-commit`). Support default GC and `-gc none`. Root files
(`simulation.v`, `fault.v`, `trace.v`, `adapters.v`, `sim.v`, `sha256.v`) form
the root module (`import simulation`); `engine/` is the discrete-event and
integrator submodule (`import simulation.engine`); `robotics_sim/` is the
robotics simulator adapter and receipt submodule (`import simulation.robotics_sim`).

## Read only what the change needs

1. Start with `README.md`, the target module, and its nearby tests. When DRIFT
   is active, query `drift recall query` to locate the relevant seam. Do not
   bulk-read `docs/` or all contracts.
2. Public API → `docs/api-design.md` and `docs/modules/<module>.md`
   (`simulation.md`, `engine.md`, or `robotics_sim.md`).
3. Manual memory (`-gc none`), lifetimes, and error atomicity →
   `docs/ownership-lifetime.md`.
4. Covered behaviour → only the affected `.drift/contracts/simulation-*.toml`
   (`simulation-core.toml`, `simulation-harness.toml`,
   `simulation-engine.toml`, `simulation-robotics.toml`) and `docs/contract.md`.
5. V compiler or `vlib` bugs → follow the
   [upstream V guide](https://github.com/radoxv/.github/blob/main/docs/upstream-v.md).

## Hard invariants

- Keep imports strictly acyclic and within the Phase-07 allow-list:
  `simulation` (Layer 0) -> `simulation.engine` (Layer 1) ->
  `simulation.robotics_sim` (Layer 2). Allowed external runtime dependencies
  are exclusively `radoxv/base`, `radoxv/memory`, `radoxv/kernels`,
  `radoxv/codec`, `radoxv/collections`, `radoxv/tasks`, `radoxv/storage`, and
  `radoxv/state` (+ V `vlib` `math`/`time`). Zero real OS disk/network I/O in
  production modules. Downstream/peer/dev modules (`drift_v`, `robotics`,
  `flow`, `query`, `check`, `bench`, `wire`, `security`, `syncdata`, `search`,
  `ai`, `ui`, `iot`, `embedded`, `geometry`, `linalg`, `observations`,
  `quantum`, `science`, `energy`, `tensor`, `compute`, `inspect`, `observe`,
  `spec`, `agents`, `sandbox`, `inference`) are forbidden in production. Always
  use qualified imports (`import simulation.engine`,
  `import simulation.robotics_sim`, and `import base.context as bctx`). Run
  `make check-imports`.
- Fail closed on `.unset` policies, zero values, negative or backward virtual
  time advances, undeclared fault points, incompatible `(point, kind)` fault
  rules, corrupt or truncated traces/receipts, replay divergences, NaN/Inf
  floating-point inputs or derivatives, SI dimension mismatches, missing
  `SimToRealGap` declarations, and out-of-bounds limits; never partially mutate
  observable state on rejection.
- Keep claims honest: deterministic simulation does not replace real stress,
  race, or hardware-in-the-loop testing; `robotics_sim.Receipt` always fixes
  `safety_claim = .no_safety_claim` and never acts as a safety certification or
  competing DRIFT gate.
- Keep unsafe code confined and document lifetimes. Under `-gc none`, make
  `destroy()` strictly idempotent on all owning types, release caught `IError`
  with `errors.destroy_error(err)`, isolate narrow-scalar Result unwraps from
  functions owning stack structs, never pass anonymous slice literals without
  freeing them, and avoid fixed-size array fields in generic structs. Set
  `V_C_ERROR_BUG_REPORT_DISABLED=1` for V checks.
- Never weaken checks or oracles. Preserve negative, corruption, crash-tearing,
  numerical convergence, symplectic energy, and failing-seed tests; report
  missing or blocked evidence. Never fabricate observations, edit trust
  roots/workflows without explicit owner approval, or run `drift approve` on
  the owner's behalf.
- Update `CHANGELOG.md` under `## [Unreleased]` or use the `skip-changelog`
  label. On green code PRs, consider a
  [Countergreen](https://github.com/rad-ox/countergreen) test-adequacy review
  before merge and an [Assertide](https://github.com/rad-ox/assertide)
  evidence-bound check on completion/release handoffs.

## Verify

- Targeted: `make check-imports`, `make check-docs`, `make ext-probe`,
  `make fmt`, `make vet`, `make test`, `make lsan`, `make lint`.
- Full: `make check` runs all checks plus `drift-check`, `drift-gate`, and
  `bridge-provenance`. Report exactly what passed, failed, or was not run.
