# Architecture — `radoxv/simulation`

`radoxv/simulation` is a Phase-07 V6 repository providing deterministic virtual
time, fault injection, binary trace replay, simulated network/disk adapters, a
discrete-event and numerical-integrator engine, and a robotics simulator
adapter/receipt surface.

## 1. Layered Acyclic DAG

```text
simulation.robotics_sim  (Layer 2 — V6 surface: robotics.sim, P2)
        │
        ▼
simulation.engine        (Layer 1 — V6 surface: simulation.engine, P2)
        │
        ▼
simulation               (Layer 0 — V6 surface: simulation, P1)
        │
        ▼
Phase 01..07 lower layers ONLY:
  base.{clock,context,errors}, memory, kernels.{bits,bytes,numeric,random,units},
  codec, collections.{slots,tree}, state (+ tasks.schedule in examples/tests)
```

- **Strict import separation:** `python3 tools/check_imports.py` verifies both
  the internal module hierarchy (`simulation` <- `simulation.engine` <-
  `simulation.robotics_sim`) and the strict per-module runtime allow-list.
- **Zero OS disk/network I/O in production:** all network packets (`SimNet`)
  and disk sectors (`SimDisk`) live inside explicit, bounded in-memory buffers.
  No hidden background threads, global mutable simulator state, or wall-clock
  reads exist in production code.
- **Submodule naming without collisions:** V6 surface `robotics.sim` maps to
  submodule `robotics_sim/` (`import simulation.robotics_sim`), avoiding both
  `vlib` collisions (`build-submodule-vlib-conflict`) and short-name shadowing
  with the sibling `radoxv/robotics` repository (`import robotics`).

## 2. Progressive Dogfooding of Lower Layers

| Concern | Reused upstream primitive | Module(s) |
| --- | --- | --- |
| Monotonic & civil virtual time | `base.clock.ManualClock`, `base.clock.Timestamp`, `base.clock.Instant`, `bctx.MonotonicClockRef` | `simulation`, `simulation.engine` |
| Cooperative cancellation & deadlines | `base.context` (`bctx.Context`) | `simulation`, `simulation.engine`, `simulation.robotics_sim` |
| Structured semantic error codes | `base.errors` (`errors.new_literal`, `errors.destroy_error`) | all |
| Checked arithmetic & aliasing policy | `memory.checked_add_u64`, `memory.checked_mul_u64`, `memory.AliasPolicy` | all |
| Deterministic seeded PRNG & stream splitting | `kernels.random` (`Seed`, `Algorithm`, `Rng`, `rng.split()`) | all |
| Hardware/scalar CRC32C & byte compare | `kernels.bits.crc32c*`, `kernels.bytes.equal_bytes` | `simulation`, `simulation.robotics_sim` |
| Numerical norms & NaN policy | `kernels.NanPolicy`, `kernels.numeric.norm_l2` | `simulation.engine`, `simulation.robotics_sim` |
| Dimensional SI physical quantities | `kernels.units` (`Unit`, `Quantity`, `Dimension`) | `simulation.engine`, `simulation.robotics_sim` |
| Bounded binary framing, varints & endianness | `codec` (`Writer`, `Reader`, `ChecksumPolicy`, `encode_frame_into`, `decode_frame`, `decode_uvarint`, `decode_svarint`) | `simulation`, `simulation.robotics_sim` |
| Bounded priority queue & generational handles | `collections.tree.Heap[T]` (`SimNet`), internal 4-ary SoA `EventHeap` (`simulation.engine`), `collections.slots.SlotMap[T]` | `simulation`, `simulation.engine` |
| Monotonic revisions & receipt statuses | `state.Revision`, `state.ReceiptStatus` | `simulation.engine`, `simulation.robotics_sim` |
| Virtual-clock timer wheel interop | `tasks.schedule.WheelScheduler` driven by `VirtualClock.monotonic_source()` | examples & tests |

## 3. Separation of Concerns Across the Three Surfaces

1. **`simulation` (distributed/systems simulation harness):** replaces clock,
   randomness, network, and disk adapters under the same domain code, records
   nondeterministic inputs into a binary CRC32C/SHA-256 `Trace`, injects faults
   strictly at declared fault points, and evaluates safety invariants and
   liveness predicates.
2. **`simulation.engine` (domain DES & digital twin):** separates domain
   discrete-event simulation and continuous ODE/symplectic integration from
   distributed fault-injection verification. Uses `VirtualClock`, stable
   `(time_ns, priority, seq)` priority-queue dispatch, SI time quantities, and
   pre-allocated integrator workspaces.
3. **`simulation.robotics_sim` (specialized physical simulator adapter):**
   standardizes `Scenario`, `ProviderRef` (vtable with two real reference
   implementations: `PointMassProvider` and `DiffDriveProvider`),
   `SimulationRun`, and verifiable `Receipt` with mandatory `SimToRealGap`
   disclosures and structural `.no_safety_claim` boundaries.

## 4. Explicit Non-Goals & Boundaries

- No competing assurance gate: DRIFT (`.drift/contracts/*.toml`) remains the
  sole authoritative behaviour contract.
- No implicit safety certification, real-time WCET claim, or replacement for
  real hardware/stress/TSan testing.
- No mandatory framework or global runtime; every structure is constructed
  explicitly with `new_*` and torn down idempotently with `destroy()`.
