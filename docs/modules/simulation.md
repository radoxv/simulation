# Module `simulation` — Deterministic Systems Simulation Harness

- **Import:** `import simulation`
- **V6 Surface:** `simulation` (P1)
- **Error Code Range:** `240000..240999`
- **Source Files:** `simulation.v`, `fault.v`, `trace.v`, `trace_v2.v`, `adapters.v`, `sim.v`, `sha256.v`

## Responsibilities

Provides deterministic virtual time, declared-point fault injection, binary
CRC32C/SHA-256 trace recording and replay, bounded in-memory network and disk
adapters, and the `Sim` execution harness so domain code can be verified under
repeatable schedules and injected failures without real OS I/O.

## Core Types & Contracts

### 1. `VirtualClock` (`simulation.v`)

Wraps `base.clock.ManualClock` with explicit `VirtualClockConfig`:

- `VirtualClockConfig`: `initial_wall` (valid `base.clock.Timestamp`),
  `initial_mono_ns`, `max_advance_ns > 0`, `wall_skew_policy`
  (`WallSkewPolicy`: `.unset`, `.forbid_wall_jumps`, `.allow_wall_jumps`).
- `.validate() !` fails closed on invalid timestamp, `max_advance_ns == 0`, or
  `.unset` policy.
- `advance(delta time.Duration) !u64`, `advance_ns(delta_ns u64) !u64`,
  `advance_to_ns(target_ns u64) !u64`: strictly monotonic; reject negative,
  past, over-limit, or overflowing steps atomically.
- `apply_wall_skew(delta_ns i64) !`: shifts civil wall time only when
  `wall_skew_policy == .allow_wall_jumps`; NEVER mutates monotonic `now_ns()`.
- `monotonic_source() !bctx.MonotonicClockRef`: bridges directly to
  `base.context` deadlines and `tasks.schedule.WheelScheduler`.
- `destroy()`: idempotent under `-gc none`.

### 2. `FaultInjector` (`fault.v`)

Enforces **declared fault points only** with deterministic first-firing-rule
selection in rule insertion order:

- Built-in `FaultPoint` variants are implicitly declared and require
  `point_tag == ''`. `.custom` requires a non-empty `point_tag` registered via
  `declare_point(tag)` before `inject(rule)` or `evaluate(...)` (otherwise
  `err_unknown_fault_point`, `240008`).
- Allowed `(FaultPoint, FaultKind)` compatibility matrix (all other pairs fail
  closed with `err_invalid_fault`, `240009`):

| `FaultPoint` | Allowed `FaultKind` values |
| --- | --- |
| `.network_send` | `.fail_error`, `.drop`, `.delay`, `.duplicate`, `.corrupt_byte` |
| `.network_deliver` | `.fail_error`, `.drop`, `.delay`, `.corrupt_byte` |
| `.disk_read` | `.fail_error`, `.corrupt_byte` |
| `.disk_write` | `.fail_error`, `.partial_write`, `.corrupt_byte` |
| `.disk_fsync` | `.fail_error` |
| `.scheduler_step` | `.fail_error`, `.delay` |
| `.clock_wall_skew` | `.wall_skew` |
| `.custom` | `.fail_error`, `.drop`, `.delay`, `.duplicate`, `.partial_write`, `.corrupt_byte`, `.wall_skew` |

- **Selection semantics:** `evaluate(point, tag, now_ns, mut rng)` scans rules
  in insertion order, skipping non-matching or exhausted
  (`activations >= max_activations`) rules. For each matching live rule, it
  saturating-increments `hits` (stopping at `max_u64`) and evaluates the
  schedule (`.always`, `.nth_hit` 1-based, `.window_ns` half-open
  `[start_ns, end_ns)`, `.probabilistic` with `probability in (0, 1]`). The
  first rule that fires increments `activations`/`total_acts` and immediately
  returns; subsequent rules are not evaluated and draw 0 RNG.

### 3. `Trace`, `TraceReplayCursor`, `TraceV2Index`, & `TraceV2Cursor` (`trace.v`, `trace_v2.v`, `sha256.v`)

- `TraceConfig` requires `checksum == .crc32c` for `SIMT` binary framing.
- **Canonical `SIMT` v1 binary layout** (`trace_format_version = 1`, wrapped in
  a `codec` `.crc32c` frame):
  `magic("SIMT", 4B) || version(u16 LE) || seed(u64 LE) || rng_algo(u8) ||
  build_tag_len(u32 LE) || build_tag(UTF-8) || entry_count(u32 LE) ||
  [seq(u64 LE) || time_ns(u64 LE) || kind(u8) || actor_id(u32 LE) ||
  code(u32 LE) || payload_len(u32 LE) || payload]*`.
- **Canonical `SIMT` v2 delta-encoded seekable binary layout**
  (`trace_format_version_v2 = 2`, wrapped in a `codec` `.crc32c` frame):
  - Configured via `TraceV2Options{ checkpoint_interval }` (fails closed on
    `<= 0` or `> trace_max_checkpoint_interval` with `err_invalid_config`).
  - `Trace.encoded_v2_size_bytes(opts) !int` and
    `Trace.encode_v2_into(mut dst, opts) !int` (error-atomic on
    `err_buffer_too_small`).
  - Layout: `magic("SIMT", 4B) || version(2, u16 LE) || seed(u64 LE) ||
    rng_algo(u8) || build_tag_len(u32 LE) || build_tag || entry_count(u32 LE) ||
    checkpoint_interval(u32 LE) || checkpoint_count(u32 LE) ||
    stream_byte_len(u32 LE) || [byte_offset(u64 LE) || time_ns(u64 LE)]* ||
    delta_entry_stream`.
  - Each delta entry starts with a 1-byte tag (`kind` in bits `0..3`, supporting
    up to 15 non-unset kinds, currently `1..12`; delta presence flags in bits
    `4..7`) followed only by non-zero canonical LEB128 `uvarint` (`time_ns`
    delta, `payload_len`) and ZigZag `svarint` (`actor_id` and `code` signed
    deltas). At every checkpoint boundary (`idx % checkpoint_interval == 0`),
    decode state resets to `(cp.time_ns, actor=0, code=0)` so chunks decode
    independently.
  - Note: a v2 seek checkpoint is a **trace decode restart anchor**, not a full
    application state snapshot.
  - `decode_trace(src, .crc32c, limits) !Trace` decodes both v1 and v2 frames
    transparently and performs exhaustive O(N) validation of every checkpoint
    offset, timestamp monotonicity across chunks, payload limits, canonical
    varints, checked arithmetic, and zero trailing bytes.
  - `open_trace_v2_index(src, .crc32c, limits) !TraceV2Index` verifies the outer
    CRC32C frame, header limits (`max_frame_bytes`, `max_entries`,
    `max_tag_bytes`), and checkpoint directory in O(C) with zero heap
    allocations; accessed chunks are validated fail-closed on demand by
    `O(1 + interval)` `entry_at(index)`, `O(log C + interval)` `seek_time_ns(t)`
    (returning the exact first entry `>= t` even across duplicate-timestamp runs
    spanning checkpoints), and `TraceV2Cursor` (`cursor_at_index` /
    `cursor_at_time_ns`), while `verify_all()` provides optional zero-allocation
    O(N) whole-frame verification. Backing `src` bytes must remain alive,
    unmodified, and unreallocated for the lifetime of `TraceV2Index` and any
    derived views or cursors.
- **Canonical SHA-256 digests (`Hasher256`):**
  - `digest()`: `"SIMT-DIGEST-V1" || version(u16) || seed(u64) || rng_algo(u8) || write_str(build_tag) || entry_count(u32) || entries...` (bit-identical across v1 and v2 wire encodings).
  - `entries_digest()`: `"SIMT-ENTRIES-V1" || version(u16) || seed(u64) || rng_algo(u8) || entry_count(u32) || entries...` (used by `.cross_build_deterministic`; bit-identical across v1 and v2).
- `verify_replay(other, policy) !ReplayReport`: returns a `ReplayReport`
  (`matched = false` and `first_divergence_index` on divergence, `-1` on match,
  `-2` on header mismatch); returns error only on uninitialized trace or `.unset`
  policy.
- `TraceReplayCursor`: stores a thread-safe, process-unique non-repeating
  `(trace_id, expected_gen, expected_len, pos)` (allocated atomically via
  `base.clock`'s `sync.stdatomic` CAS domain-ID sequence) without raw pointers
  (immune to heap-address reuse after `destroy()` and safe under concurrent
  `Trace` construction/decoding); `next(&trace)` and
  `next_nondet_input_into(&trace, actor, code, mut dst)` fail closed with
  `err_replay_divergence` (`240011`) on mismatch without advancing `pos`.
  `build_tag` is validated as non-empty UTF-8 on construction and v1/v2 decode.

### 4. `SimNet` & `SimDisk` (`adapters.v`)

- `SimNet`: bounded `node_count` (`1..1024`) and `max_in_flight`, symmetric
  `partition(a, b)` / `heal(a, b)` (`a != b`), loopback `src == dst` allowed,
  strict per-link FIFO preserved under `.fifo_per_link` even across
  delivery-time `.delay` faults. `send` and `try_deliver` take explicit
  `(mut rng, mut fault_rng, mut faults, mut trace)` and return
  `(NetPacket, NetDeliverStatus)` so drain loops continue across delivery drops
  and delays. `.fail_error` on network returns `err_fault_injected` (`240007`).
- `SimDisk`: bounded `sector_size` (power of two, `64..65536`) and representable
  `sector_size * sector_count <= max_int`; coalesces pending writes per sector;
  `read_sector_into(sector, now_ns, mut dst, ...)` places inputs before `dst`;
  `.fail_error` returns `err_disk_io_fault` (`240015`); `.partial_write`
  rejects `partial_bytes >= sector_size` with `err_invalid_fault`.
- **Adapter trace payloads:** adapters emit fixed compact metadata payloads
  (`<= 16` bytes: node/sector/byte-count LE integers) rather than raw packet or
  sector contents, keeping trace sizing independent of large adapter payloads.

### 5. `Sim` Harness (`sim.v`)

- Owns `VirtualClock`, independently split `kernels.random.Rng` streams
  (domain, faults, net, disk), `FaultInjector`, `Trace`, and optional
  `SimNet`/`SimDisk` (`AdapterMode`: `.unset`, `.disabled`, `.enabled`; calling
  a disabled adapter returns `err_adapter_disabled`, `240023`).
- Exposes complete read-only accessors (`wall_now`, `fault_rule_count`,
  `fault_activations`, `net_stats`, `net_in_flight`, `net_next_delivery_ns`,
  `net_is_partitioned`, `disk_stats`, `disk_dirty_count`, `disk_durable_digest`,
  `encoded_trace_size_bytes`, `trace_at`, `trace_view`, `trace_replay_cursor`).
- `run(mut ctx, opts SimRunOptions, step_fn, safety_fn, liveness_fn, user_data) !SimRunReport`:
  rejects nil `step_fn`, nil active predicates, `step_advance_ns > clock.max_advance_ns`,
  or re-entrant calls (`err_reentrant_call`, `240025`). Preflights same-domain context
  deadlines (`next_t >= deadline` -> `err_deadline_exceeded`) and `max_virtual_time_ns`
  atomically before advancing the clock (both for `step_advance_ns > 0` and callback-driven
  `advance_clock*` calls), halts immediately if `destroy()` is requested inside `step_fn`,
  checks safety after every step (including `.stop_reached`), wrapping violations as
  `err_invariant_violated` (`240012`); under `.require_before_end`, unmet
  liveness at horizon or `.stop_reached` fails with `err_liveness_timeout` (`240013`).

## Error Codes & Categories (`240001..240025`)

| Code | Constant | `base.errors.Code` category |
| --- | --- | --- |
| `240001` | `err_invalid_config` | `invalid_input` |
| `240002` | `err_uninitialized` | `invalid_input` |
| `240003` | `err_negative_advance` | `invalid_input` |
| `240004` | `err_past_timestamp` | `invalid_input` |
| `240005` | `err_overflow` | `invalid_input` |
| `240006` | `err_limit_exceeded` | `limit_exceeded` |
| `240007` | `err_fault_injected` | `unavailable` |
| `240008` | `err_unknown_fault_point` | `invalid_input` |
| `240009` | `err_invalid_fault` | `invalid_input` |
| `240010` | `err_invalid_trace` | `corrupt` |
| `240011` | `err_replay_divergence` | `conflict` |
| `240012` | `err_invariant_violated` | `conflict` |
| `240013` | `err_liveness_timeout` | `timeout` |
| `240014` | `err_network_partitioned` | `unavailable` |
| `240015` | `err_disk_io_fault` | `unavailable` |
| `240016` | `err_out_of_bounds` | `invalid_input` |
| `240017` | `err_canceled` | `canceled` |
| `240018` | `err_deadline_exceeded` | `timeout` |
| `240019` | `err_invalid_context` | `invalid_input` |
| `240020` | `err_buffer_too_small` | `invalid_input` |
| `240021` | `err_not_found` | `not_found` |
| `240022` | `err_closed` | `closed` |
| `240023` | `err_adapter_disabled` | `unavailable` |
| `240024` | `err_wall_skew_forbidden` | `conflict` |
| `240025` | `err_reentrant_call` | `conflict` |
