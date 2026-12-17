# Module `simulation.robotics_sim` — Robotics Simulator Adapter & Receipts

- **Import:** `import simulation.robotics_sim`
- **V6 Surface:** `robotics.sim` (P2)
- **Error Code Range:** `242000..242999`
- **Source Files:** `robotics_sim/robotics_sim.v`, `robotics_sim/providers.v`

## Responsibilities

Provides a provider-agnostic adapter (`ProviderRef`) for specialized physical
and robotics simulators with canonical `Scenario` definitions, bounded
`SimulationRun` execution, verifiable SHA-256 / CRC32C `Receipt` artifacts,
mandatory `SimToRealGap` disclosures, and two built-in deterministic reference
providers.

## Honest Safety Boundary

- `SafetyBoundary` only allows `.no_safety_claim` for valid receipts (`.unset`
  fails closed). Simulation receipts record reproducible observations and model
  limits; they NEVER certify functional safety or real-world deployment.
- Every `Scenario` and `ProviderInfo` MUST supply a valid `SimToRealGap` with
  non-unset `ContactModelKind`, `ActuationModelKind`, `SensorNoiseKind`,
  positive finite `max_dt_s`, and non-empty `known_unmodeled_effects`.

## Core Types & Contracts

### 1. `Scenario` & `SimToRealGap` (`robotics_sim/robotics_sim.v`)

- `ScenarioConfig` (with `.validate() !`): valid UTF-8 `scenario_id`, `model_name`,
  `model_version`, `seed`, `rng_algorithm`, `dt` (`kernels.units.Quantity` with
  time dimension, `> 0` seconds, `<= sim_to_real_gap.max_dt_s`, and finite total
  duration `f64(step_count) * dt_s`), `step_count > 0`, `initial_state` (finite `[]f64`),
  `control_dim >= 0`, `input_mode` (`InputMode`: `.unset`, `.constant_per_step`,
  `.per_step_trajectory`; empty `control_inputs` valid when `control_dim == 0`
  under both modes), `control_inputs` (finite `[]f64`), and `sim_to_real_gap`.
- `Scenario` owns cloned strings/slices, keeps state/control immutable via
  `initial_state_at`, `copy_initial_state_into(mut dst)`, and
  `copy_control_for_step_into(step_index, mut dst)` so its cached `digest()`
  cannot be invalidated, and releases memory idempotently via `destroy()`.

### 2. `ProviderRef` & Reference Providers (`robotics_sim/providers.v`)

- `ProviderRef`: non-owning vtable (`self voidptr` first param on `info_fn`,
  `reset_fn`, `step_fn`) validated via `new_provider_ref(...) !ProviderRef`.
  `ProviderInfo` exposes `provider_config_digest [32]u8` and borrowed/static
  string metadata (never freshly allocated per `info_fn` call).
- **`PointMassProvider`:** heap-pinned 1D spring-mass-actuator (`state = [pos_m, vel_mps]`,
  `control = [force_n]`), configured via `PointMassConfig` (`mass_kg` in mass
  dimension strictly `> 0` kg, `stiffness >= 0`, `damping >= 0` — rejecting
  `damping > 0` with `.symplectic_euler`/`.velocity_verlet`, `max_dt_s > 0`,
  `engine.IntegratorMethod`).
- **`DiffDriveProvider`:** heap-pinned planar 2-wheel differential-drive robot
  (`state = [x_m, y_m, theta_rad]`, `control = [v_left_mps, v_right_mps]`),
  configured via `DiffDriveConfig` (`wheel_base_m` in length dimension strictly
  `> 0` m, `max_wheel_speed_mps > 0`, `max_dt_s > 0`, `noise_sigma >= 0` —
  re-seeded cleanly from `(seed, algo)` on every `reset_fn`, drawing at most
  once per physical step when `noise_sigma > 0` and bypassing `normal` when
  `noise_sigma == 0`).

### 3. `SimulationRun` & `Receipt` (`robotics_sim/robotics_sim.v`)

- `run_scenario(mut ctx bctx.Context, provider ProviderRef, scenario &Scenario, opts RunOptions) !SimulationRun`:
  checks provider/scenario dimensions, `step_count <= opts.max_steps`
  (`err_limit_exceeded`, `242006`), `dt_s <= max_dt_s` on both provider and
  scenario gaps, `bctx.Context` cancellation/deadline, finite state outputs
  (`err_nan_or_inf`, `242007`), and `kernels.numeric.norm_l2(state, .reject) <= opts.max_state_norm`
  (`err_stability_exceeded`, `242018`) at every step. Sample 0 is the first
  post-step state (`t = dt_s`); `.final_only` affects only sample retention,
  never `trajectory_digest`.
- `Receipt`: private owned storage with zero-allocation `view() ReceiptView`,
  capturing BOTH `scenario_gap` and `provider_gap` plus `provider_config_digest`.
  `verify() !` enforces `status == .succeeded`, `safety_claim == .no_safety_claim`,
  `rng_algorithm != .unset`, `steps_completed > 0`, finite `dt_s > 0`,
  `dt_s <= max_dt_s` on both gaps, finite `f64(steps_completed) * dt_s`, valid
  UTF-8 metadata, valid gaps, and canonical SHA-256 `receipt_digest`
  (tag `"RSMT-RECEIPT-V1"` over all fields excluding `receipt_digest` itself).
- `encoded_size_bytes(checksum)`, `encode_into(mut dst, checksum)`, and
  `decode_receipt(src, checksum, max_bytes)` require `checksum == .crc32c` for
  v1 `RSMT` framing and reject trailing bytes or tampered fields with
  `err_invalid_receipt` (`242011`).
- `verify_replay_match(a &Receipt, b &Receipt) !` fails closed with
  `err_replay_mismatch` (`242010`) on any divergence.

## Error Codes & Categories (`242001..242018`)

| Code | Constant | `base.errors.Code` category |
| --- | --- | --- |
| `242001` | `err_invalid_config` | `invalid_input` |
| `242002` | `err_uninitialized` | `invalid_input` |
| `242003` | `err_invalid_scenario` | `invalid_input` |
| `242004` | `err_invalid_provider` | `invalid_input` |
| `242005` | `err_invalid_gap` | `invalid_input` |
| `242006` | `err_limit_exceeded` | `limit_exceeded` |
| `242007` | `err_nan_or_inf` | `invalid_input` |
| `242008` | `err_unit_mismatch` | `invalid_input` |
| `242009` | `err_provider_failed` | `unavailable` |
| `242010` | `err_replay_mismatch` | `conflict` |
| `242011` | `err_invalid_receipt` | `corrupt` |
| `242012` | `err_canceled` | `canceled` |
| `242013` | `err_deadline_exceeded` | `timeout` |
| `242014` | `err_invalid_context` | `invalid_input` |
| `242015` | `err_overflow` | `invalid_input` |
| `242016` | `err_buffer_too_small` | `invalid_input` |
| `242017` | `err_closed` | `closed` |
| `242018` | `err_stability_exceeded` | `conflict` |
