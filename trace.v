// Deterministic simulation trace recording, CRC32C-framed binary codec,
// SHA-256 digesting, and nondeterministic-input schedule replay.
module simulation

import base.errors
import codec
import kernels.bits as _
import kernels.bytes as _
import kernels.random

// trace_magic identifies canonical SIMT binary trace payloads inside codec frames.
pub const trace_magic = [u8(`S`), `I`, `M`, `T`]!

// trace_format_version is the current binary trace schema version.
pub const trace_format_version = u16(1)

// TraceEntryKind classifies a recorded simulation schedule or input event.
// Zero value .unset fails closed with err_invalid_trace.
pub enum TraceEntryKind {
	unset
	clock_advance
	event_dispatch
	fault_triggered
	net_send
	net_deliver
	net_drop
	disk_write
	disk_fsync
	disk_crash
	nondet_input
	invariant_check
	state_digest
}

// ReplayMatchPolicy controls how Trace.verify_replay compares build metadata.
// Zero value .unset fails closed with err_invalid_config.
pub enum ReplayMatchPolicy {
	unset
	exact_strict
	cross_build_deterministic
}

// TraceConfig configures metadata, checksum policy, and bounded capacity for Trace.
pub struct TraceConfig {
pub:
	build_tag         string
	seed              u64
	rng_algorithm     random.Algorithm
	checksum          codec.ChecksumPolicy
	max_entries       int
	max_payload_bytes int
	max_tag_bytes     int
}

// validate verifies non-empty bounded build_tag, non-unset rng_algorithm, .crc32c checksum
// policy (required for v1 SIMT framing), and positive ceilings.
pub fn (c TraceConfig) validate() ! {
	if c.rng_algorithm == .unset || c.checksum != .crc32c || c.max_entries <= 0
		|| c.max_payload_bytes <= 0 || c.max_tag_bytes <= 0 || c.build_tag == ''
		|| c.build_tag.len > c.max_tag_bytes {
		return errors.new_literal(err_invalid_config, .invalid_input, 'invalid trace config')
	}
}

// TraceDecodeLimits bounds untrusted binary trace decoding.
pub struct TraceDecodeLimits {
pub:
	max_frame_bytes   u64
	max_entries       int
	max_payload_bytes int
	max_tag_bytes     int
}

// validate verifies all TraceDecodeLimits bounds are positive and within wire/array limits.
pub fn (l TraceDecodeLimits) validate() ! {
	if l.max_frame_bytes == 0 || l.max_frame_bytes > u64(max_int) || l.max_entries <= 0
		|| l.max_payload_bytes <= 0 || l.max_tag_bytes <= 0 {
		return errors.new_literal(err_invalid_config, .invalid_input, 'invalid trace decode limits')
	}
}

// TraceHeaderView is a zero-allocation borrowed view of a Trace header.
pub struct TraceHeaderView {
pub:
	format_version u16
	build_tag      string
	seed           u64
	rng_algorithm  random.Algorithm
}

// TraceEntryView is a zero-allocation borrowed read-only view of one recorded trace entry.
pub struct TraceEntryView {
pub:
	seq      u64
	time_ns  u64
	kind     TraceEntryKind
	actor_id u32
	code     u32
	payload  []u8
}

// ReplayReport summarizes the comparison of two Traces under a ReplayMatchPolicy.
// first_divergence_index is -1 when matched == true, or the 0-based diverging entry index
// (or -2 when header seed/algorithm/build_tag diverges before entry comparison).
pub struct ReplayReport {
pub:
	matched                bool
	build_tag_matched      bool
	entries_compared       int
	first_divergence_index int
	expected_digest        [32]u8
	actual_digest          [32]u8
}

struct StoredTraceEntry {
mut:
	seq      u64
	time_ns  u64
	kind     TraceEntryKind
	actor_id u32
	code     u32
	payload  []u8
}

// Trace is a bounded, strictly monotonic deterministic schedule and input log.
// Single owner; call destroy() idempotently under -gc none.
pub struct Trace {
	trace_id          u64
	seed_val          u64
	rng_algo          random.Algorithm
	checksum_pol      codec.ChecksumPolicy
	max_entries       int
	max_payload_bytes int
	max_tag_bytes     int
	initialized       bool
mut:
	build_tag_owned string
	entries         []StoredTraceEntry
	last_ts_ns      u64
}

// TraceReplayCursor tracks replay position by (trace_id, expected_len) without storing a raw
// pointer to a movable Trace wrapper; callers pass `&trace` on each step.
pub struct TraceReplayCursor {
	trace_id     u64
	expected_len int
	initialized  bool
mut:
	pos int
}

// new_trace constructs a bounded Trace after validating cfg.
pub fn new_trace(cfg TraceConfig) !Trace {
	cfg.validate()!
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// is_initialized reports whether t was constructed by new_trace/decode_trace and not destroyed.
pub fn (t &Trace) is_initialized() bool {
	return t.initialized
}

// len returns the number of recorded entries in t.
pub fn (t &Trace) len() int {
	return t.entries.len
}

// cap returns the maximum configured entry capacity of t.
pub fn (t &Trace) cap() int {
	return t.max_entries
}

// last_time_ns returns the timestamp of the latest recorded entry (0 when empty).
pub fn (t &Trace) last_time_ns() u64 {
	return t.last_ts_ns
}

// header returns a zero-allocation borrowed TraceHeaderView of t.
pub fn (t &Trace) header() TraceHeaderView {
	return TraceHeaderView{
		format_version: trace_format_version
		build_tag:      t.build_tag_owned
		seed:           t.seed_val
		rng_algorithm:  t.rng_algo
	}
}

// record appends a new monotonic entry to t and returns its 1-based sequence number.
// Rejects backward time_ns (err_past_timestamp), unset kind (err_invalid_trace),
// oversized payload or full trace (err_limit_exceeded) atomically.
pub fn (mut t Trace) record(time_ns u64, kind TraceEntryKind, actor_id u32, code u32, payload []u8) !u64 {
	_ = time_ns
	_ = kind
	_ = actor_id
	_ = code
	_ = payload
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// at returns a borrowed TraceEntryView at index, or fails with err_out_of_bounds.
pub fn (t &Trace) at(index int) !TraceEntryView {
	_ = index
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// digest computes the canonical 32-byte SHA-256 digest over t's header (including build_tag)
// and all recorded entries.
pub fn (t &Trace) digest() ![32]u8 {
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// entries_digest computes the canonical 32-byte SHA-256 digest over seed, rng_algorithm,
// and all recorded entries (excluding build_tag) for cross-build deterministic replay comparison.
pub fn (t &Trace) entries_digest() ![32]u8 {
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// crc32c computes the CRC32C checksum over t's canonical inner SIMT binary payload
// (distinct from the outer codec frame CRC32C which covers header + payload).
pub fn (t &Trace) crc32c() !u32 {
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// encoded_size_bytes returns the exact CRC32C-framed byte length required by encode_into.
pub fn (t &Trace) encoded_size_bytes() !int {
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// encode_into serializes t into caller-provided dst using codec CRC32C framing.
// Fails atomically with err_buffer_too_small if dst.len < encoded_size_bytes() without mutating dst.
pub fn (t &Trace) encode_into(mut dst []u8) !int {
	_ = dst
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// decode_trace decodes and validates a CRC32C-framed binary trace from src.
// Requires checksum == .crc32c; rejects bad magic, unknown version, checksum mismatch,
// trailing bytes, non-monotonic timestamps, non-contiguous sequences, or exceeded limits.
pub fn decode_trace(src []u8, checksum codec.ChecksumPolicy, limits TraceDecodeLimits) !Trace {
	_ = src
	if checksum != .crc32c {
		return errors.new_literal(err_invalid_config, .invalid_input, 'trace v1 requires crc32c checksum policy')
	}
	limits.validate()!
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// verify_replay compares t (expected) against other (actual) under policy, returning a
// ReplayReport (divergence sets matched = false; errors only on uninitialized trace or .unset policy).
// Under .exact_strict, compares full digest() including build_tag; under .cross_build_deterministic,
// compares entries_digest() (seed, rng_algorithm, and all entries) while reporting build_tag_matched.
pub fn (t &Trace) verify_replay(other &Trace, policy ReplayMatchPolicy) !ReplayReport {
	_ = other
	_ = policy
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// replay_cursor creates a TraceReplayCursor bound to t's identity and current length.
pub fn (t &Trace) replay_cursor() !TraceReplayCursor {
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// next advances the cursor over t and returns (entry_view, true), or (zero, false) at EOF.
// Fails with err_replay_divergence if t does not match the cursor's trace_id or length changed.
pub fn (mut c TraceReplayCursor) next(t &Trace) !(TraceEntryView, bool) {
	_ = t
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// next_nondet_input_into advances to the next .nondet_input entry in t, validates expected_actor
// and expected_code, copies the recorded payload bytes into dst, and returns bytes written.
// Error-atomic: on mismatch, exhaustion, or dst too small, leaves cursor position and dst unchanged.
pub fn (mut c TraceReplayCursor) next_nondet_input_into(t &Trace, expected_actor u32, expected_code u32, mut dst []u8) !int {
	_ = t
	_ = expected_actor
	_ = expected_code
	_ = dst
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// position returns the current 0-based cursor index.
pub fn (c &TraceReplayCursor) position() int {
	return c.pos
}

// remaining returns the number of unread trace entries.
pub fn (c &TraceReplayCursor) remaining() int {
	if !c.initialized {
		return 0
	}
	n := c.expected_len - c.pos
	return if n > 0 { n } else { 0 }
}

// clear removes all recorded entries and resets last_time_ns to 0 while keeping header/capacity.
pub fn (mut t Trace) clear() {
}

// destroy frees owned build_tag and entry payloads idempotently under -gc none.
pub fn (mut t Trace) destroy() {
	t = Trace{}
}
