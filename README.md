# simulation

[![CI](https://github.com/radoxv/simulation/actions/workflows/ci.yml/badge.svg)](https://github.com/radoxv/simulation/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)
[![GitHub Sponsors](https://img.shields.io/badge/Sponsor-rad--ox-ea4aaa?logo=githubsponsors)](https://github.com/sponsors/rad-ox)

Explicit-lifetime deterministic virtual clock, fault injection, binary trace
replay, simulated bounded network/disk adapters, discrete-event simulation with
ODE and symplectic integrators, and robotics simulator receipts for **V**.

- **Deterministic systems simulation (`import simulation`):** monotonic
  `VirtualClock` wrapping `base.clock.ManualClock` and exporting
  `bctx.MonotonicClockRef`, declared-point-only `FaultInjector`, CRC32C-framed
  `Trace` with SHA-256 digests and nondeterministic-input `TraceReplayCursor`,
  in-memory bounded `SimNet` (partitions, latency/jitter, drops, duplicates)
  and `SimDisk` (buffered writes vs `fsync`, deterministic crash tearing), and
  the `Sim` harness with safety invariants and liveness checks.
- **Discrete-event simulation & digital twin (`import simulation.engine`):**
  bounded `Simulation` backed by `collections.tree.Heap` and
  `collections.slots.SlotMap` with stable `(time_ns, priority, seq)` tie-break
  ordering, generational event cancellation with automatic tombstone
  compaction, SI-unit scheduling via `kernels.units`, `state.Revision`
  tracking, and zero-allocation workspace `Integrator` (`.euler`, `.rk4`,
  `.symplectic_euler`, `.velocity_verlet`).
- **Robotics simulator adapter & receipts (`import simulation.robotics_sim`):**
  provider-agnostic `Scenario`, `ProviderRef`, `SimulationRun`, and
  CRC32C/SHA-256 `Receipt` with mandatory explicit `SimToRealGap` declarations,
  deterministic replay verification, and two built-in deterministic reference
  providers (`PointMassProvider` and `DiffDriveProvider`).
- **Mechanism separated from policy:** zero values and `.unset` enums fail
  closed across every policy (`WallSkewPolicy`, `FaultPoint`, `FaultKind`,
  `FaultSchedule`, `ReplayMatchPolicy`, `DeliveryOrder`, `DiskCrashPolicy`,
  `AdapterMode`, `SafetyPolicy`, `LivenessPolicy`, `TieBreakPolicy`,
  `IntegratorMethod`, `ContactModelKind`, `ActuationModelKind`,
  `SensorNoiseKind`, `InputMode`, `TraceCaptureMode`).
- **Dual memory mode (GC default & `-gc none`):** verified locally with
  **0 leaks** under GCC ASan/LSan/UBSan (`make lsan`) and **0 static
  diagnostics** under `vlint` (`make lint`).
- **Strictly acyclic Phase-07 DAG:** depends exclusively on the allow-listed
  upstream stack:
  [`radoxv/base`](https://github.com/radoxv/base),
  [`radoxv/memory`](https://github.com/radoxv/memory),
  [`radoxv/kernels`](https://github.com/radoxv/kernels),
  [`radoxv/codec`](https://github.com/radoxv/codec),
  [`radoxv/collections`](https://github.com/radoxv/collections),
  [`radoxv/tasks`](https://github.com/radoxv/tasks),
  [`radoxv/storage`](https://github.com/radoxv/storage), and
  [`radoxv/state`](https://github.com/radoxv/state), audited by
  `python3 tools/check_imports.py`.

## Installation

Add `simulation` and its pinned runtime dependencies (see exact tags in
[`.github/workflows/ci.yml`](.github/workflows/ci.yml)) to your `v.mod`:

```v
Module {
	name: 'my_app'
	version: '0.1.0'
	dependencies: [
		'https://github.com/radoxv/simulation',
		'https://github.com/radoxv/state',
		'https://github.com/radoxv/storage',
		'https://github.com/radoxv/tasks',
		'https://github.com/radoxv/collections',
		'https://github.com/radoxv/codec',
		'https://github.com/radoxv/kernels',
		'https://github.com/radoxv/memory',
		'https://github.com/radoxv/base',
	]
}
```

## Quick Start

Advance a deterministic `VirtualClock`, dispatch events in stable tie-break
order through `simulation.engine.Simulation`, integrate a harmonic oscillator
with `.velocity_verlet`, and run a deterministic `simulation.robotics_sim`
scenario producing a verified SHA-256 `Receipt` under `-gc none`.

```v
module main

import base.clock
import base.context as bctx
import base.errors
import kernels.units
import simulation
import simulation.engine
import simulation.robotics_sim

fn des_step(self voidptr, mut sim engine.Simulation, ev engine.EventView) ! {
	unsafe {
		mut count := &int(self)
		*count = *count + 1
	}
	assert ev.time_ns == sim.now_ns()
}

fn run() ! {
	mut vclk := simulation.new_virtual_clock(simulation.VirtualClockConfig{
		initial_wall:     clock.new_timestamp(1_700_000_000, 0, 0, .utc_z, 0, .manual)!
		initial_mono_ns:  1_000
		max_advance_ns:   1_000_000_000
		wall_skew_policy: .forbid_wall_jumps
	})!
	defer {
		vclk.destroy()
	}
	assert vclk.advance_ns(500)! == 1_500

	mut des := engine.new_simulation(engine.EngineConfig{
		seed:              42
		rng_algorithm:     .pcg32_v1
		initial_time_ns:   0
		max_events:        16
		max_payload_bytes: 64
		tie_break_policy:  .priority_then_fifo
	})!
	defer {
		des.destroy()
	}
	empty_p := []u8{}
	_ = des.schedule(engine.EventSpec{
		time_ns:   100
		priority:  1
		kind:      1
		target_id: 1
		payload:   empty_p
	})!
	mut dispatched := 0
	model := engine.new_model_ref(voidptr(&dispatched), des_step)!
	mut ctx := bctx.background()
	rep := des.advance(mut ctx, 200, 16, model)!
	assert rep.events_dispatched == 1 && dispatched == 1 && des.now_ns() == 200

	mut prov := robotics_sim.new_point_mass_provider(robotics_sim.PointMassConfig{
		mass_kg:   units.new_quantity(1.0, units.unit_kilogram())!
		stiffness: 4.0
		damping:   0.0
		max_dt_s:  0.05
		method:    .velocity_verlet
	})!
	defer {
		prov.destroy()
	}
	init_state := [1.0, 0.0]
	defer {
		unsafe { init_state.free() }
	}
	ctrl := [0.0]
	defer {
		unsafe { ctrl.free() }
	}
	mut sc := robotics_sim.new_scenario(robotics_sim.ScenarioConfig{
		scenario_id:     'osc-1'
		model_name:      'point_mass_1d'
		model_version:   '1.0.0'
		seed:            7
		rng_algorithm:   .pcg32_v1
		dt:              units.new_quantity(0.01, units.unit_second())!
		step_count:      50
		initial_state:   init_state
		control_dim:     1
		input_mode:      .constant_per_step
		control_inputs:  ctrl
		sim_to_real_gap: robotics_sim.SimToRealGap{
			contact_model:           .none_kinematic
			actuation_model:         .ideal_instant
			sensor_noise_model:      .noiseless
			max_dt_s:                0.05
			known_unmodeled_effects: 'friction, backlash, actuator latency'
		}
	})!
	defer {
		sc.destroy()
	}
	pref := prov.as_provider_ref()!
	mut sim_run := robotics_sim.run_scenario(mut ctx, pref, &sc, robotics_sim.RunOptions{
		max_steps:      100
		max_state_dim:  8
		max_state_norm: 1000.0
		trace_mode:     .final_only
	})!
	defer {
		sim_run.destroy()
	}
	mut rcpt := sim_run.clone_receipt()!
	defer {
		rcpt.destroy()
	}
	rcpt.verify()!
	assert rcpt.steps_completed() == 50 && rcpt.safety_claim() == .no_safety_claim
}

fn main() {
	run() or {
		errors.destroy_error(err)
		eprintln('simulation quick start failed')
		exit(1)
	}
}
```

See the [runnable example](examples/basic/main.v) covering `VirtualClock`
interoperability with `tasks.schedule.WheelScheduler`, declared-point fault
injection, `SimNet` partition/heal, `SimDisk` fsync vs crash tearing, binary
`Trace` replay verification, `simulation.engine` DES + symplectic integration,
and `simulation.robotics_sim` receipts across both reference providers.

## Modules

| Module | Import | V6 Surface | Use it for |
| --- | --- | --- | --- |
| [Simulation](docs/modules/simulation.md) | `import simulation` | `simulation` (P1) | `VirtualClock`, declared-point `FaultInjector`, binary-framed `Trace` & `TraceReplayCursor`, `SimNet`, `SimDisk`, and `Sim` deterministic systems harness |
| [Engine](docs/modules/engine.md) | `import simulation.engine` | `simulation.engine` (P2) | Bounded discrete-event `Simulation` with stable tie-break ordering and generational cancel, SI-unit scheduling, and `Integrator` (Euler, RK4, symplectic Euler, Velocity Verlet) |
| [Robotics Sim](docs/modules/robotics_sim.md) | `import simulation.robotics_sim` | `robotics.sim` (P2) | Provider-agnostic `Scenario`, `ProviderRef`, `SimulationRun`, and SHA-256 `Receipt` with mandatory `SimToRealGap` and reference providers (`PointMassProvider`, `DiffDriveProvider`) |

## Honest Guarantees & Claim Boundaries

- **Simulation is not production stress or hardware validation:** deterministic
  single-process simulation catches logic, fault-handling, and ordering bugs
  reproducibly; real network/disk stress, concurrency race testing, and
  hardware-in-the-loop (HIL) validation remain separate, mandatory layers.
- **No safety certification claim:** `simulation.robotics_sim.Receipt`
  structurally fixes `safety_claim = .no_safety_claim` and mandates explicit
  `SimToRealGap` documentation. Simulation receipts are reproducible
  observations, never functional-safety certifications or competing DRIFT gates.
- **Callback purity and determinism:** V does not statically prevent callbacks
  (`SimStepFn`, `ModelVTableStepFn`, `DerivativeFn`, external `ProviderRef`)
  from reading wall clocks, OS entropy, or unseeded state. Reproducibility
  holds strictly when callers route time through `VirtualClock` and randomness
  through the provided `kernels.random.Rng` (or record external nondeterminism
  as `.nondet_input` trace entries).
- **Floating-point reproducibility across targets:** exact bit-for-bit IEEE 754
  reproducibility holds for identical compiler/flags/target architecture;
  cross-ISA FMA contraction or libm transcendental differences may introduce
  ULP-level divergence in continuous integrators (`docs/laws.md`).

## Documentation

- [Architecture and acyclic DAG](docs/architecture.md) · [API design](docs/api-design.md)
- [Ownership, lifetime (`-gc none`), and error atomicity](docs/ownership-lifetime.md) · [Mathematical laws](docs/laws.md)
- [DRIFT contracts](docs/contract.md) · [Testing](docs/testing.md) · [Governance](docs/governance.md) · [Evidence](docs/evidence.md)
- [Release checklist](docs/release.md)

## Verification & Development

Pinned toolchain baselines live in machine-readable files: compiler version in
[`.v-version`](.v-version) and [`tools/v-commit`](tools/v-commit), static
analysis policy in [`vlint.toml`](vlint.toml), pinned runtime dependencies in
[`.github/workflows/ci.yml`](.github/workflows/ci.yml), and DRIFT pins in
[`tools/drift/cli-version`](tools/drift/cli-version) and
[`tools/drift/revision`](tools/drift/revision) (4 contracts / 36 cases).

Install the pinned runtime dependencies into `~/.vmodules/` or check them out
as sibling directories (`base`, `memory`, `kernels`, `codec`, `collections`,
`tasks`, `storage`, `state`).

```sh
export V_C_ERROR_BUG_REPORT_DISABLED=1
make check   # imports, docs and Quick Start, external probe, fmt, vet, tests,
             # ASan/LSan/UBSan, lint, DRIFT with mutants, bridge provenance
make package # reproducible source archive and SHA256SUMS in .build/dist
```

[Organization CI](https://github.com/radoxv/.github) runs documentation checks,
native Linux and Windows tests, and Linux sanitizer, external-probe, and
`vlint` checks under a single `ci-gate`. The local DRIFT gate is separate from
ordinary CI; see [docs/governance.md](docs/governance.md) and
[docs/evidence.md](docs/evidence.md).

## Community & Support

- [Contributing](https://github.com/radoxv/.github/blob/main/CONTRIBUTING.md) · [Code of Conduct](https://github.com/radoxv/.github/blob/main/CODE_OF_CONDUCT.md)
- [Support](https://github.com/radoxv/.github/blob/main/SUPPORT.md) · [Security reporting](.github/SECURITY.md) · [Changelog](CHANGELOG.md)
- Sponsor development on GitHub Sponsors: [rad-ox](https://github.com/sponsors/rad-ox)

## License

MIT License ([`LICENSE`](LICENSE)).
