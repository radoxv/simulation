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

## Per-Operation Slot Semantics (for Owner Review)

- **`simulation-core.toml`:**
  - `vclock_monotonic_bounds`: `int_output`=final `now_ns` after advances, `error_code`=past-timestamp `240004`, `int_secondary`=negative-advance `240003`, `int_tertiary`=over-max `240006`, `bool_output`=all rejected steps left clock unchanged.
  - `vclock_wall_skew`: `int_output`=unchanged monotonic `now_ns`, `int_secondary`=`240024` (`category_secondary=conflict`) on `.forbid_wall_jumps`, `bool_output`=wall jumped under `.allow_wall_jumps`, `bool_secondary`=mono invariant.
  - `fault_declared_points`: `error_code`=`240008` on undeclared custom tag, `int_output`=`240009` on incompatible `(point, kind)`, `bool_output`=`has_point` true for declared custom tag, `bool_secondary`=false for undeclared tag.
  - `fault_schedules`: `int_output`=max_activations cap respected (`3`), `int_secondary`=`.nth_hit` firing count (`1`), `bool_output`=`.window_ns` half-open `[start,end)` match, `bool_secondary`=same-seed probabilistic decisions identical, `bool_tertiary`=first-firing-rule winner deterministic.
  - `trace_roundtrip_tamper`: `int_output`=decoded entry count (`3`), `bool_output`=exact SHA-256 digest match after roundtrip, `bool_secondary`=header & payloads identical, `bool_tertiary`=one-byte-short `encode_into` rejected atomically, `error_code`=`240010` (`corrupt`) on single-bit tamper.
  - `trace_monotonic_and_divergence`: `error_code`=`240004` on backward trace timestamp, `int_output`=first diverging entry index (`1`), `bool_output`=`.exact_strict` mismatch on different `build_tag`, `bool_secondary`=`.cross_build_deterministic` matched identical entries across `build-a`/`build-b`.
  - `trace_nondet_cursor`: `int_output`=replayed `.nondet_input` count (`2`), `bool_output`=exact payload bytes copied via `next_nondet_input_into`, `error_code`=`240011` (`conflict`) on mismatched actor/code leaving cursor position unchanged.
  - `core_zero_and_unset`: `int_output`=`240001` (unset config), `error_code`/`int_secondary`=`240002` (zero-value objects).
  - `sha256_nist_vectors`: `text_output`=64-char hex digest of `"abc"`, `bool_output`=empty-input NIST vector also matched.
  - `trace_v2_roundtrip_parity`: `int_output`=decoded entry count (`16`), `int_secondary`=checkpoint count (`4`), `bool_output`=canonical `digest()`/`entries_digest()` bit-identical to v1 & replay matched, `bool_secondary`=v2 frame strictly smaller than v1, `bool_tertiary`=one-byte-short `encode_v2_into` rejected atomically (`240020`), `error_code`=`240001` (`invalid_input`) on zero `TraceV2Options{}`.
  - `trace_v2_seek_and_cursor`: `int_output`=first duplicate-timestamp match index (`10`) across checkpoint boundaries, `int_secondary`=post-duplicate match index (`26`), `int_tertiary`=streamed entries (`22`) via `TraceV2Cursor`, `bool_output`=all streamed entries matched `Trace.at`, `bool_secondary`=past-end `seek_time_ns` returned `found=false`, `error_code`=`240016` (`invalid_input`) on out-of-bounds `entry_at`.
  - `trace_v2_corruption`: `error_code`=`240010` (`corrupt`), `int_output`/`int_secondary`/`int_tertiary`=`240010` on forged checkpoint timestamp (with valid recomputed CRC32C), non-canonical overlong varint, and v1 frame passed to `open_trace_v2_index`; `bool_output`/`bool_secondary`=trailing chunk byte and outer CRC32C single-bit flip rejected with `240010`.
- **`simulation-harness.toml`:**
  - `net_order_and_partition`: `int_output`=delivered packets in `(deliver_at_ns, seq)` order (`2`), `bool_output`=symmetric partition blocks both directions, `bool_secondary`=post-heal delivery succeeds, `error_code`=`240014` (`unavailable`).
  - `net_faults`: `int_output`=duplicated deliveries (`2`), `int_secondary`=dropped packets (`1`), `int_tertiary`=delayed delivery timestamp (`350`), `bool_output`=stats conserved.
  - `disk_fsync_crash_drop`: `int_output`=dirty sectors before fsync (`1`), `int_secondary`=dirty sectors after fsync (`0`), `bool_output`=fsynced sector survives `.drop_all_unflushed` crash, `bool_secondary`=unflushed sector reverted to pre-write durable bytes.
  - `disk_partial_crash_faults`: `int_output`=partial bytes written (`16`), `bool_output`=`.seeded_partial_unflushed` crash identical across same seed, `bool_secondary`=durable bytes unchanged after `.disk_fsync` fault, `error_code`=`240015` (`unavailable`).
  - `sim_run_and_replay`: `int_output`=steps (`10`), `int_secondary`=final `now_ns` (`1000`), `bool_output`=two same-seed runs produce identical trace digests, `bool_secondary`=`replay_verify` matched.
  - `sim_safety_violation`: `error_code`=`240012` (`conflict`), `int_output`=failing step (`5`), `bool_output`=run did not complete past violation.
  - `sim_liveness`: `int_output`=steps (`6`), `bool_output`=liveness pass when met at step `4`, `bool_secondary`=liveness false when unmet, `error_code`=`240013` (`timeout`).
  - `sim_context_cancel`: `error_code`=`240017` (`canceled`), `int_output`=0 steps executed after cancel, `int_secondary`=`240018` (`category_secondary=timeout`) on expired virtual deadline.
  - `harness_zero_and_disabled`: `error_code`=`240023` (`unavailable`) on disabled net/disk adapter, `int_output`=`240001` (unset config), `int_secondary`=`240002` (zero-value `Sim`).
- **`simulation-engine.toml`:**
  - `des_tie_break`: `int_output`=3 dispatched events, `items`=`["p1-s2", "p2-s1", "p2-s3"]` under `.priority_then_fifo`, `bool_output`=`.fifo_only` dispatched strictly by insertion sequence.
  - `des_cancel_compaction`: `int_output`=4 live events after 20 schedule+cancel cycles at `max_events=4`, `bool_output`=canceled event skipped & second cancel returned `false`, `bool_secondary`=false on repeat cancel, `error_code`=`241006` on cross-engine handle.
  - `des_monotonic_advance`: `int_output`=2 events dispatched under `max_dispatch=2`, `int_secondary`=500 final `now_ns` after full advance, `bool_output`=`hit_event_limit` true on capped pass, `error_code`=`241003` on past `advance`/`schedule`.
  - `des_self_schedule_units`: `int_output`=4 self-scheduled events dispatched, `int_secondary`=revision `4`, `bool_output`=SI millisecond scheduling exact, `error_code`=`241013` on non-time meter quantity.
  - `des_context_cancel`: `error_code`=`241015` (`canceled`), `int_output`=0 clock advance, `int_secondary`=1 pending event preserved atomically.
  - `integrator_rk4_convergence`: `when.int_input=10` (steps for `h=0.1` on `T=1.0`, halved to `20` and `40`), `int_output`=rounded floor ratio `16`, `bool_output`=both ratios in `(15.5, 17.0)`, `bool_secondary`=error matches analytical $e^{-1}$.
  - `integrator_verlet_symplectic`: `when.int_input=2000` steps (`dt=0.01`), `int_output`=2000 steps run, `bool_output`=relative energy excursion `< 1e-3`, `bool_secondary`=time-reversal residual `< 1e-11`.
  - `integrator_nan_stability_atomic`: `error_code`=`241009` (NaN), `int_output`=`241014` (`category_secondary=conflict`, stability norm), `int_secondary`=`241011` (forbid_overlap), `bool_output`/`bool_secondary`/`bool_tertiary`=sentinel `dst` untouched on each of the 3 errors individually.
  - `engine_zero_and_unset`: `int_output`=`241001` (unset/odd symplectic dim), `error_code`/`int_secondary`=`241002` (zero-value `Simulation`/`Integrator`).
  - `des_dary_ties_rebuild`: `int_output`=`32` events dispatched across both `.priority_then_fifo` and `.fifo_only` after forced tombstone compaction (`compactions > 0`), `bool_output`/`.fifo_only` `bool_secondary`=strict deterministic tie-break order verified, `bool_tertiary`=`next_event_ns()` matched live min on every step and `none` when empty.
- **`simulation-robotics.toml`:**
  - `point_mass_run_receipt`: `int_output`=50 steps, `bool_output`=receipt `verify()` passed with both gaps & `.no_safety_claim`, `bool_secondary`=final position matches analytical $\cos(2 \cdot 0.5)$.
  - `diff_drive_replay`: `int_output`=40 steps, `bool_output`=same-seed A/B/A provider reuse satisfies `verify_replay_match`, `bool_secondary`=straight-line kinematics match analytical oracle, `error_code`=`242010` (`conflict`) on different seed with noise.
  - `receipt_roundtrip_tamper`: `bool_output`=CRC32C encode/decode roundtrip preserves all fields & digests, `bool_secondary`=one-byte-short encode rejected atomically, `error_code`=`242011` (`corrupt`) on tampered frame byte.
  - `gap_mandatory_fail_closed`: `error_code`=`242005` on empty/unset `SimToRealGap`, `int_output`=`242003` when `dt > gap.max_dt_s`, `bool_output`=provider zero mass/wheelbase rejected, `bool_secondary`=damped Verlet rejected.
  - `scenario_units_and_dims`: `error_code`=`242008` on non-time `dt`, `int_output`=`242003` on state/control dim mismatch, `bool_output`=non-mass `PointMassConfig` rejected with `242008`, `bool_secondary`=non-length `DiffDriveConfig` rejected with `242008`.
  - `provider_failure_and_nan`: `error_code`=`242007` on NaN state from provider, `int_output`=`242009` (`category_secondary=unavailable`) on provider step failure, `bool_output`=clean teardown.
  - `stability_and_step_limit`: `error_code`=`242018` (`conflict`, norm > `max_state_norm`), `int_output`=`242006` (`category_secondary=limit_exceeded`, `step_count > max_steps`), `bool_output`=distinct codes verified.
  - `robosim_context_cancel`: `error_code`=`242012` (`canceled`), `int_output`=`242013` (`category_secondary=timeout`) on expired virtual deadline.
  - `robosim_zero_and_unset`: `error_code`=`242004` (invalid `ProviderRef`), `int_output`=`242001` (unset `RunOptions`), `int_secondary`=`242002` (zero-value `Scenario`/`Receipt`).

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
