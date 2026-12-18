# simulation

[![CI](https://img.shields.io/github/actions/workflow/status/radoxv/simulation/ci.yml?branch=main&label=CI&style=flat-square)](https://github.com/radoxv/simulation/actions/workflows/ci.yml)
![V 0.5.3](https://img.shields.io/badge/V-0.5.3-5D87BF?style=flat-square)
[![License: MIT](https://img.shields.io/badge/license-MIT-455A64?style=flat-square)](LICENSE)
[![Sponsor](https://img.shields.io/badge/sponsor-rad--ox-EA4AAA?style=flat-square&logo=githubsponsors)](https://github.com/sponsors/rad-ox)

Deterministic systems and discrete-event simulation for V: virtual clocks,
fault injection, binary trace replay, simulated network and disk adapters,
ODE/symplectic integrators, and robotics simulation receipts.

- **Repeatable single-process runs:** routes time through `VirtualClock`, randomness through seeded `kernels.random.Rng`, and logs nondeterministic inputs into CRC32C/SHA-256 `Trace` files (v1 fixed-header and v2 delta-encoded with seek checkpoints).
- **Discrete events & continuous physics:** `simulation.engine` combines a tuned 4-ary SoA `(time_ns, priority, seq)` event queue with Euler, RK4, symplectic Euler, and Velocity Verlet integrators.
- **GC and `-gc none`:** zero real OS disk or network I/O in production modules; Linux CI checks 0 leaks under ASan/LSan/UBSan.

## Installation

Add `simulation` and its direct dependencies to your `v.mod` (exact tested refs live in [`.github/workflows/ci.yml`](.github/workflows/ci.yml)):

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

For verified multi-module installation from pinned release tarballs, see the
[organization distribution guide](https://github.com/radoxv/.github/blob/main/README.md#ecosystem-bill-of-materials-bom-and-clean-room-smoke-test)
([`ecosystem/versions.json`](https://github.com/radoxv/.github/blob/main/ecosystem/versions.json)
and [`tools/bootstrap_vmodules.py`](https://github.com/radoxv/.github/blob/main/tools/bootstrap_vmodules.py)).

## Quick Start

Advance a `VirtualClock` and dispatch a scheduled event through the discrete-event
`Simulation` engine:

```v
module main

import base.clock
import base.context as bctx
import base.errors
import simulation
import simulation.engine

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
	_ = des.schedule(engine.EventSpec{
		time_ns:   100
		priority:  1
		kind:      1
		target_id: 1
		payload:   []u8{}
	})!

	mut dispatched := 0
	model := engine.new_model_ref(voidptr(&dispatched), des_step)!
	mut ctx := bctx.background()
	rep := des.advance(mut ctx, 200, 16, model)!
	assert rep.events_dispatched == 1 && dispatched == 1 && des.now_ns() == 200
}

fn main() {
	run() or {
		errors.destroy_error(err)
		eprintln('simulation quick start failed')
		exit(1)
	}
}
```

See [`examples/basic/main.v`](examples/basic/main.v) for `SimNet` partitions,
`SimDisk` crash tearing, binary trace replay, symplectic integration, and
`simulation.robotics_sim` receipts (verified leak-free with `make lsan`).

## Modules

| Module | Import | Summary |
| :--- | :--- | :--- |
| [Simulation](docs/modules/simulation.md) | `import simulation` | `VirtualClock`, `FaultInjector`, binary v1/v2 delta-seekable `Trace`/`TraceV2Index`/`TraceReplayCursor`, `SimNet`, `SimDisk`, `Sim` harness |
| [Engine](docs/modules/engine.md) | `import simulation.engine` | Discrete-event `Simulation` (tuned 4-ary SoA event queue, generational cancel, SI-unit scheduling), `Integrator` (Euler, RK4, Symplectic Euler, Velocity Verlet) |
| [Robotics Sim](docs/modules/robotics_sim.md) | `import simulation.robotics_sim` | `Scenario`, `ProviderRef`, `SimulationRun`, SHA-256 `Receipt` with `SimToRealGap`, `PointMassProvider`, `DiffDriveProvider` |

## Scope & Limits

- **Not a substitute for real stress or hardware testing:** single-process simulation reproduces logic and fault bugs; real network/disk load, race testing, and hardware-in-the-loop validation remain separate.
- **No safety certification:** `robotics_sim.Receipt` always sets `safety_claim = .no_safety_claim` and requires an explicit `SimToRealGap` description.
- **Callback determinism & cross-ISA floats:** callers must route time and entropy through `VirtualClock` and the provided `Rng`; exact bit-for-bit float replay assumes matching compiler, flags, and CPU architecture.

## Documentation

- [Architecture & Import DAG](docs/architecture.md) · [API Design](docs/api-design.md)
- [Ownership & Lifetime (`-gc none`)](docs/ownership-lifetime.md) · [Mathematical Laws](docs/laws.md)
- [Behaviour Contracts (DRIFT)](docs/contract.md) · [Testing](docs/testing.md) · [Governance](docs/governance.md) · [Evidence](docs/evidence.md) · [Release Checklist](docs/release.md)

## Verification & Development

Pins live in [`.v-version`](.v-version), [`tools/v-commit`](tools/v-commit),
[`vlint.toml`](vlint.toml), [`tools/drift/cli-version`](tools/drift/cli-version),
and [`.github/workflows/ci.yml`](.github/workflows/ci.yml) (4 contracts / 40
cases). Install dependencies in `~/.vmodules` or as sibling
checkouts.

```sh
V_C_ERROR_BUG_REPORT_DISABLED=1 make check   # full local verification gate
make package                                  # reproducible source archive and SHA256SUMS in .build/dist
```

<details>
<summary>Individual verification targets</summary>

`make check-imports`, `make check-docs`, `make ext-probe`, `make fmt`, `make vet`, `make test`, `make lsan`, `make tsan`, `make check-ci`, `make lint`, `make drift-check`, `make drift-gate`, and `make bridge-provenance`.

</details>

Shared CI in [`radoxv/.github`](https://github.com/radoxv/.github) runs docs
checks, native Linux/Windows tests, Linux ASan/LSan/UBSan checks, `vlint`, and
DRIFT schema validation. The mutation-backed DRIFT gate runs locally and on
protected releases.

## Community & Support

- [Contributing](https://github.com/radoxv/.github/blob/main/CONTRIBUTING.md) · [Code of Conduct](https://github.com/radoxv/.github/blob/main/CODE_OF_CONDUCT.md)
- [Support](https://github.com/radoxv/.github/blob/main/SUPPORT.md) · [Security reporting](.github/SECURITY.md) · [Changelog](CHANGELOG.md)
- Sponsor development on GitHub Sponsors: [rad-ox](https://github.com/sponsors/rad-ox)

## License

MIT — see [`LICENSE`](LICENSE).
