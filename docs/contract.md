# Behaviour Contracts — `radoxv/simulation`

DRIFT schema `0.3` is the sole authoritative behaviour contract for
`radoxv/simulation`. Approved contracts live under `.drift/contracts/` using
the local profile `.drift/profiles/simulation-api@1.toml`. README and module
docs explain the API; they never override approved contracts.

## Contract Inventory (4 contracts / 40 cases)

| Contract | Scope surface | Bound code | Indirect dependencies | Cases |
| --- | --- | --- | --- | --- |
| `.drift/contracts/simulation-core.toml` | `simulation.core` | `simulation.v`, `fault.v`, `trace.v`, `trace_v2.v`, `sha256.v` | `"none"` | 12 |
| `.drift/contracts/simulation-harness.toml` | `simulation.harness` | `adapters.v`, `sim.v` | `simulation.v`, `fault.v`, `trace.v`, `sha256.v` | 9 |
| `.drift/contracts/simulation-engine.toml` | `simulation.engine` | `engine/engine.v`, `engine/event_heap.v`, `engine/integrator.v` | `simulation.v`, `trace.v`, `sha256.v` | 10 |
| `.drift/contracts/simulation-robotics.toml` | `simulation.robotics_sim` | `robotics_sim/robotics_sim.v`, `robotics_sim/providers.v` | `sha256.v`, `engine/integrator.v` | 9 |

## Assurance Rules

- Every contract declares explicit `scope.indirect` (`"none"` or explicit file
  array, never `"unknown"`) and binds its complete owning production source
  files (verified by `drift sweep .drift/contracts --root . --json`).
- Error cases record `writes = []` and assert decimal error codes (`240000..244999`)
  plus canonical `base.errors.Code` category names, never brittle error prose.
- Agents NEVER run `drift approve` on the owner's behalf; only the repository
  owner seals `.drift/config.toml` and `.drift/contracts/simulation-*.toml`.
- `verified` means every case expectation passed against fresh bridge
  observations; `killed` measures sensitivity to DRIFT contract mutants, not an
  implementation mutation score.

## Case Definitions

Individual case scenarios, inputs, and expected observations live exclusively in
`.drift/contracts/*.toml` and are verified via `make drift-check` and
`make drift-gate`. They are intentionally not duplicated in Markdown to avoid drift.
