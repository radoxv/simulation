# Testing & Verification Strategy — `radoxv/simulation`

`radoxv/simulation` separates fast deterministic unit/law suites from
sanitized `-gc none` memory verification, external consumer compilation probes,
static analysis, and DRIFT contract verification.

## Test Layers

| Layer | Command | What it verifies | Claim boundary |
| --- | --- | --- | --- |
| Import DAG & allow-list | `make check-imports` | Phase-07 acyclic DAG, zero bare submodule imports, zero forbidden/dev imports in production | Static source scan; complemented by V compiler & `ext-probe` |
| Docs & Quick Start | `make check-docs` | `v.mod` / `simulation.v` / `.v-version` / `vlint.toml` parity, DRIFT counts, module docs, links, and `-W -gc none -check` on README Quick Start | Compiles snippet; full runtime checked in `examples/basic` |
| External consumer probe | `make ext-probe` | External `module main` importing `simulation`, `simulation.engine`, `simulation.robotics_sim` compiles and runs under GC and `-gc none` ASan/LSan/UBSan | Guards against `-skip-unused` and public API visibility regressions |
| Formatting & vet | `make fmt && make vet` | `v fmt -verify` and `v vet` across ALL `.v` files including `*_test.v` | Toolchain static hygiene |
| Native unit, negative & law tests | `make test` | All `*_test.v` (unit, boundary, corruption, crash-tearing, numerical convergence, symplectic energy, replay) plus `examples/basic` | Fixed pinned seeds are reproducible, not exhaustive proofs |
| Manual-memory sanitizers | `make lsan` | Every `*_test.v` and `examples/*/main.v` built with `-gc none -cc gcc` under ASan/LSan/UBSan (`exitcode=23`, 0 leaks, 0 UB) | Linux GCC sanitizer coverage |
| Static analysis | `make lint` | `vlint` schema v2 (`vlint.toml`, `gc_none = true`, 0 warnings/errors) | Static rule coverage |
| Windows cross-check | `v -os windows -check` & CI Windows job | Cross-platform type/ABI check and native Windows CI test run | Full Windows runtime verified in GitHub Actions |
| DRIFT contracts & mutants | `make drift-check && make drift-gate` | 4 contracts / 36 cases via `tools/drift/bridges/drift_v` under `-W -gc none` with contract-mutant verification | Requires owner-approved contracts; local gate != protected CI acceptance |

## Honest Boundaries

- Deterministic simulation tests (`Sim`, `SimNet`, `SimDisk`, `engine.Simulation`,
  `robotics_sim`) verify logic, ordering, fault recovery, and numerical laws
  reproducibly; real multi-machine stress tests, kernel fault injection, and
  hardware-in-the-loop (HIL) validation remain separate operational layers.
- Never weaken assertions, drop failing seeds, or compute expected values with
  the same internal helper as the SUT (see `docs/laws.md` for independent
  oracles).

## ThreadSanitizer (`make tsan` / `make check-ci`)

- `make tsan` compiles and executes `simulation_test.v engine/engine_test.v robotics_sim/robotics_sim_test.v` under `-gc none -cc gcc -fsanitize=thread` (with `setarch "$(uname -m)" -R` and `TSAN_OPTIONS=halt_on_error=1:second_deadlock_stack=1`) exercising concurrent `spawn` workers with `0` data races.
- `make check-ci` runs `make check` followed by `make tsan` (matching Linux CI `run_tsan: true`).
