// Deterministic simulation trace recording, CRC32C-framed binary codec,
// SHA-256 digesting, and nondeterministic-input schedule replay.
module simulation

import base.clock
import base.errors
import codec
import kernels.bits
import kernels.bytes
import kernels.random
import memory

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

fn is_valid_utf8_bytes(buf []u8) bool {
	if buf.len == 0 {
		return true
	}
	bytes.validate_utf8(buf) or {
		errors.destroy_error(err)
		return false
	}
	return true
}

fn is_valid_utf8_str(s string) bool {
	if s == '' {
		return true
	}
	s_bytes := unsafe { s.str.vbytes(s.len) }
	return is_valid_utf8_bytes(s_bytes)
}

// validate verifies non-empty bounded UTF-8 build_tag, non-unset rng_algorithm, .crc32c checksum
// policy (required for v1 SIMT framing), positive ceilings, and representable entry capacity.
pub fn (c TraceConfig) validate() ! {
	if c.rng_algorithm == .unset || c.checksum != .crc32c || c.max_entries <= 0
		|| c.max_payload_bytes <= 0 || c.max_tag_bytes <= 0 || c.build_tag == ''
		|| c.build_tag.len > c.max_tag_bytes || !is_valid_utf8_str(c.build_tag) {
		return errors.new_literal(err_invalid_config, .invalid_input, 'invalid trace config')
	}
	if !memory.check_array_metadata_cap(c.max_entries, u64(sizeof(StoredTraceEntry))) {
		return errors.new_literal(err_invalid_config, .invalid_input, 'trace max_entries exceeds array bounds')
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
	if !memory.check_array_metadata_cap(l.max_entries, u64(sizeof(StoredTraceEntry))) {
		return errors.new_literal(err_invalid_config, .invalid_input, 'trace decode max_entries exceeds array bounds')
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
	generation      u64
}

// TraceReplayCursor tracks replay position by (trace_id, expected_gen, expected_len)
// without storing a raw pointer to a movable Trace wrapper; callers pass `&trace` on each step.
pub struct TraceReplayCursor {
	trace_id     u64
	expected_gen u64
	expected_len int
	initialized  bool
mut:
	pos int
}

fn next_trace_id() !u64 {
	ts := clock.new_timestamp(0, 0, 0, .utc_z, 0, .manual) or {
		errors.destroy_error(err)
		return errors.new_literal(err_overflow, .invalid_input, 'trace id timestamp failed')
	}
	mut mc := clock.new_manual_clock(ts, 0) or {
		errors.destroy_error(err)
		return errors.new_literal(err_overflow, .invalid_input, 'trace id overflow')
	}
	tid := mc.domain_id()
	mc.destroy()
	return tid
}

// new_trace constructs a bounded Trace after validating cfg.
pub fn new_trace(cfg TraceConfig) !Trace {
	cfg.validate()!
	tid := next_trace_id()!
	entries := []StoredTraceEntry{cap: cfg.max_entries}
	return Trace{
		trace_id:          tid
		seed_val:          cfg.seed
		rng_algo:          cfg.rng_algorithm
		checksum_pol:      cfg.checksum
		max_entries:       cfg.max_entries
		max_payload_bytes: cfg.max_payload_bytes
		max_tag_bytes:     cfg.max_tag_bytes
		initialized:       true
		build_tag_owned:   cfg.build_tag.clone()
		entries:           entries
		last_ts_ns:        0
		generation:        1
	}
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

fn clone_exact_bytes(src []u8) []u8 {
	if src.len == 0 {
		return []u8{}
	}
	mut dst := []u8{len: src.len}
	unsafe {
		vmemcpy(dst.data, src.data, src.len)
	}
	return dst
}

// record appends a new monotonic entry to t and returns its 1-based sequence number.
// Rejects backward time_ns (err_past_timestamp), unset kind (err_invalid_trace),
// oversized payload or full trace (err_limit_exceeded) atomically.
pub fn (mut t Trace) record(time_ns u64, kind TraceEntryKind, actor_id u32, code u32, payload []u8) !u64 {
	if !t.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized trace')
	}
	if kind == .unset {
		return errors.new_literal(err_invalid_trace, .corrupt, 'unset trace entry kind')
	}
	if t.entries.len > 0 && time_ns < t.last_ts_ns {
		return errors.new_literal(err_past_timestamp, .invalid_input, 'trace timestamp moves backwards')
	}
	if payload.len > t.max_payload_bytes {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'trace payload exceeds max_payload_bytes')
	}
	if t.entries.len >= t.max_entries {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'trace entries capacity exceeded')
	}
	seq := u64(t.entries.len + 1)
	cloned := clone_exact_bytes(payload)
	t.entries << StoredTraceEntry{
		seq:      seq
		time_ns:  time_ns
		kind:     kind
		actor_id: actor_id
		code:     code
		payload:  cloned
	}
	t.last_ts_ns = time_ns
	return seq
}

// at returns a borrowed TraceEntryView at index, or fails with err_out_of_bounds.
pub fn (t &Trace) at(index int) !TraceEntryView {
	if !t.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized trace')
	}
	if index < 0 || index >= t.entries.len {
		return errors.new_literal(err_out_of_bounds, .invalid_input, 'trace index out of bounds')
	}
	e := t.entries[index]
	return TraceEntryView{
		seq:      e.seq
		time_ns:  e.time_ns
		kind:     e.kind
		actor_id: e.actor_id
		code:     e.code
		payload:  e.payload
	}
}

fn (t &Trace) compute_digest(include_build_tag bool) ![32]u8 {
	if !t.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized trace')
	}
	mut h := new_hasher256()
	if include_build_tag {
		h.write_raw_str('SIMT-DIGEST-V1')
	} else {
		h.write_raw_str('SIMT-ENTRIES-V1')
	}
	h.write_u16_le(trace_format_version)
	h.write_u64_le(t.seed_val)
	h.write_u8(u8(t.rng_algo))
	if include_build_tag {
		h.write_str(t.build_tag_owned)
	}
	h.write_u32_le(u32(t.entries.len))
	for e in t.entries {
		h.write_u64_le(e.seq)
		h.write_u64_le(e.time_ns)
		h.write_u8(u8(e.kind))
		h.write_u32_le(e.actor_id)
		h.write_u32_le(e.code)
		h.write_u32_le(u32(e.payload.len))
		h.write(e.payload)
	}
	return hasher256_sum_val(h)
}

// digest computes the canonical 32-byte SHA-256 digest over t's header (including build_tag)
// and all recorded entries.
pub fn (t &Trace) digest() ![32]u8 {
	return t.compute_digest(true)
}

// entries_digest computes the canonical 32-byte SHA-256 digest over seed, rng_algorithm,
// and all recorded entries (excluding build_tag) for cross-build deterministic replay comparison.
pub fn (t &Trace) entries_digest() ![32]u8 {
	return t.compute_digest(false)
}

fn (t &Trace) inner_size_bytes() !int {
	if !t.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized trace')
	}
	mut total := u64(23) + u64(t.build_tag_owned.len)
	for e in t.entries {
		entry_sz := u64(29) + u64(e.payload.len)
		total = memory.checked_add_u64(total, entry_sz) or {
			errors.destroy_error(err)
			return errors.new_literal(err_overflow, .invalid_input, 'trace encoded size overflow')
		}
	}
	if total > u64(max_int - codec.frame_header_bytes - codec.frame_checksum_bytes) {
		return errors.new_literal(err_overflow, .invalid_input, 'trace encoded size exceeds max_int')
	}
	if total > u64(max_u32) {
		return errors.new_literal(err_overflow, .invalid_input, 'trace frame payload exceeds u32')
	}
	return int(total)
}

fn (t &Trace) write_inner_into(mut inner []u8, limits codec.Limits) ! {
	mut w := codec.new_writer_into(mut inner, .little, limits)!
	w.write_u8(trace_magic[0])!
	w.write_u8(trace_magic[1])!
	w.write_u8(trace_magic[2])!
	w.write_u8(trace_magic[3])!
	w.write_u16_le(trace_format_version)!
	w.write_u64_le(t.seed_val)!
	w.write_u8(u8(t.rng_algo))!
	w.write_u32_le(u32(t.build_tag_owned.len))!
	for i in 0 .. t.build_tag_owned.len {
		w.write_u8(t.build_tag_owned[i])!
	}
	w.write_u32_le(u32(t.entries.len))!
	for e in t.entries {
		w.write_u64_le(e.seq)!
		w.write_u64_le(e.time_ns)!
		w.write_u8(u8(e.kind))!
		w.write_u32_le(e.actor_id)!
		w.write_u32_le(e.code)!
		w.write_u32_le(u32(e.payload.len))!
		if e.payload.len > 0 {
			w.write_bytes(e.payload)!
		}
	}
}

// crc32c computes the CRC32C checksum over t's canonical inner SIMT binary payload
// (distinct from the outer codec frame CRC32C which covers header + payload).
pub fn (t &Trace) crc32c() !u32 {
	inner_len := t.inner_size_bytes()!
	limits := codec.Limits{
		max_frame_bytes:   u64(inner_len + codec.frame_header_bytes + codec.frame_checksum_bytes)
		max_nesting_depth: 1
		max_elements:      t.entries.len + 1
		max_string_bytes:  u64(t.build_tag_owned.len + 1)
	}
	mut inner := []u8{len: inner_len}
	defer {
		unsafe {
			inner.free()
		}
	}
	t.write_inner_into(mut inner, limits)!
	return bits.crc32c(inner)
}

// encoded_size_bytes returns the exact CRC32C-framed byte length required by encode_into.
pub fn (t &Trace) encoded_size_bytes() !int {
	inner_len := t.inner_size_bytes()!
	return codec.frame_header_bytes + inner_len + codec.frame_checksum_bytes
}

// encode_into serializes t into caller-provided dst using codec CRC32C framing.
// Fails atomically with err_buffer_too_small if dst.len < encoded_size_bytes() without mutating dst.
pub fn (t &Trace) encode_into(mut dst []u8) !int {
	inner_len := t.inner_size_bytes()!
	needed := codec.frame_header_bytes + inner_len + codec.frame_checksum_bytes
	if dst.len < needed {
		return errors.new_literal(err_buffer_too_small, .invalid_input, 'destination buffer too small for encoded trace')
	}
	limits := codec.Limits{
		max_frame_bytes:   u64(needed)
		max_nesting_depth: 1
		max_elements:      t.entries.len + 1
		max_string_bytes:  u64(t.build_tag_owned.len + 1)
	}
	// Trace owns exact-sized copies of entry payloads, so a destination large
	// enough for the whole frame cannot be backed by a borrowed entry payload.
	mut inner := unsafe { dst[codec.frame_header_bytes..codec.frame_header_bytes + inner_len] }
	t.write_inner_into(mut inner, limits)!
	return finish_trace_frame(mut dst, inner_len)
}

// codec.encode_frame_into rejects overlap; our payload is already in place.
fn finish_trace_frame(mut dst []u8, inner_len int) int {
	for i, b in codec.frame_magic {
		dst[i] = b
	}
	dst[4] = 1
	dst[5] = 1
	dst[6] = 0
	dst[7] = 0
	for i in 0 .. 4 {
		dst[8 + i] = u8(u32(inner_len) >> (8 * i))
	}
	end := codec.frame_header_bytes + inner_len
	crc := bits.crc32c(unsafe { dst[..end] })
	for i in 0 .. 4 {
		dst[end + i] = u8(crc >> (8 * i))
	}
	return end + codec.frame_checksum_bytes
}

fn decode_trace_entries(mut out Trace, mut r codec.Reader, entry_count u32, limits TraceDecodeLimits) ! {
	for i in 0 .. int(entry_count) {
		if r.remaining() < 29 {
			return errors.new_literal(err_invalid_trace, .corrupt, 'truncated trace entry header')
		}
		seq := r.read_u64_le() or {
			errors.destroy_error(err)
			return errors.new_literal(err_invalid_trace, .corrupt, 'truncated trace entry seq')
		}
		if seq != u64(i + 1) {
			return errors.new_literal(err_invalid_trace, .corrupt, 'non-contiguous trace entry seq')
		}
		time_ns := r.read_u64_le() or {
			errors.destroy_error(err)
			return errors.new_literal(err_invalid_trace, .corrupt, 'truncated trace entry time_ns')
		}
		if i > 0 && time_ns < out.last_ts_ns {
			return errors.new_literal(err_invalid_trace, .corrupt, 'non-monotonic trace entry timestamp')
		}
		kind_u8 := r.read_u8() or {
			errors.destroy_error(err)
			return errors.new_literal(err_invalid_trace, .corrupt, 'truncated trace entry kind')
		}
		if kind_u8 < u8(TraceEntryKind.clock_advance) || kind_u8 > u8(TraceEntryKind.state_digest) {
			return errors.new_literal(err_invalid_trace, .corrupt, 'invalid trace entry kind')
		}
		kind := unsafe { TraceEntryKind(kind_u8) }
		actor_id := r.read_u32_le() or {
			errors.destroy_error(err)
			return errors.new_literal(err_invalid_trace, .corrupt, 'truncated trace entry actor_id')
		}
		code := r.read_u32_le() or {
			errors.destroy_error(err)
			return errors.new_literal(err_invalid_trace, .corrupt, 'truncated trace entry code')
		}
		plen := r.read_u32_le() or {
			errors.destroy_error(err)
			return errors.new_literal(err_invalid_trace, .corrupt, 'truncated trace entry payload_len')
		}
		if u64(plen) > u64(limits.max_payload_bytes) {
			return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'trace entry payload exceeds max_payload_bytes')
		}
		if r.remaining() < int(plen) {
			return errors.new_literal(err_invalid_trace, .corrupt, 'truncated trace entry payload')
		}
		mut p := []u8{}
		if plen > 0 {
			p = []u8{len: int(plen)}
			for j in 0 .. int(plen) {
				p[j] = r.read_u8() or {
					unsafe { p.free() }
					errors.destroy_error(err)
					return errors.new_literal(err_invalid_trace, .corrupt, 'truncated trace entry payload')
				}
			}
		}
		out.entries << StoredTraceEntry{
			seq:      seq
			time_ns:  time_ns
			kind:     kind
			actor_id: actor_id
			code:     code
			payload:  p
		}
		out.last_ts_ns = time_ns
	}
	if !r.is_eof() {
		return errors.new_literal(err_invalid_trace, .corrupt, 'trailing bytes inside trace payload')
	}
}

// decode_trace decodes and validates a CRC32C-framed binary trace (v1 or v2) from src.
// Requires checksum == .crc32c; rejects bad magic, unknown version, checksum mismatch,
// trailing bytes, non-monotonic timestamps, non-contiguous sequences, or exceeded limits.
pub fn decode_trace(src []u8, checksum codec.ChecksumPolicy, limits TraceDecodeLimits) !Trace {
	if checksum != .crc32c {
		return errors.new_literal(err_invalid_config, .invalid_input, 'trace decode requires crc32c checksum policy')
	}
	limits.validate()!
	if u64(src.len) > limits.max_frame_bytes {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'trace frame exceeds max_frame_bytes')
	}
	climits := codec.Limits{
		max_frame_bytes:   limits.max_frame_bytes
		max_nesting_depth: 1
		max_elements:      limits.max_entries
		max_string_bytes:  u64(limits.max_tag_bytes)
	}
	frame, consumed := codec.decode_frame(src, .crc32c, climits) or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_trace, .corrupt, 'corrupt or invalid trace frame')
	}
	if consumed != src.len {
		return errors.new_literal(err_invalid_trace, .corrupt, 'trailing bytes after trace frame')
	}
	if frame.payload.len >= 6 && frame.payload[0] == trace_magic[0]
		&& frame.payload[1] == trace_magic[1] && frame.payload[2] == trace_magic[2]
		&& frame.payload[3] == trace_magic[3] {
		ver_peek := trace_read_u16_le(frame.payload, 4)
		if ver_peek == trace_format_version_v2 {
			return decode_trace_v2_payload(frame.payload, limits)
		}
	}
	mut r := unsafe { &codec.Reader(vcalloc(int(sizeof(codec.Reader)))) }
	if r == unsafe { nil } {
		return errors.new_literal(err_overflow, .invalid_input, 'allocation failed for trace reader')
	}
	defer {
		unsafe {
			free(r)
		}
	}
	unsafe {
		*r = codec.new_reader(frame.payload, .little, climits) or {
			errors.destroy_error(err)
			return errors.new_literal(err_invalid_trace, .corrupt, 'invalid trace reader')
		}
	}
	if r.remaining() < 23 {
		return errors.new_literal(err_invalid_trace, .corrupt, 'truncated trace header')
	}
	m0 := r.read_u8() or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_trace, .corrupt, 'truncated trace magic')
	}
	m1 := r.read_u8() or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_trace, .corrupt, 'truncated trace magic')
	}
	m2 := r.read_u8() or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_trace, .corrupt, 'truncated trace magic')
	}
	m3 := r.read_u8() or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_trace, .corrupt, 'truncated trace magic')
	}
	if m0 != trace_magic[0] || m1 != trace_magic[1] || m2 != trace_magic[2] || m3 != trace_magic[3] {
		return errors.new_literal(err_invalid_trace, .corrupt, 'invalid trace magic')
	}
	ver := r.read_u16_le() or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_trace, .corrupt, 'truncated trace version')
	}
	if ver != trace_format_version {
		return errors.new_literal(err_invalid_trace, .corrupt, 'unsupported trace version')
	}
	seed := r.read_u64_le() or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_trace, .corrupt, 'truncated trace seed')
	}
	algo_u8 := r.read_u8() or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_trace, .corrupt, 'truncated trace rng_algo')
	}
	if algo_u8 != u8(random.Algorithm.pcg32_v1) && algo_u8 != u8(random.Algorithm.xoshiro256ss_v1) {
		return errors.new_literal(err_invalid_trace, .corrupt, 'invalid trace rng algorithm')
	}
	rng_algo := unsafe { random.Algorithm(algo_u8) }
	tag_len := r.read_u32_le() or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_trace, .corrupt, 'truncated trace build_tag_len')
	}
	if tag_len == 0 {
		return errors.new_literal(err_invalid_trace, .corrupt, 'empty trace build_tag')
	}
	if u64(tag_len) > u64(limits.max_tag_bytes) {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'trace build_tag exceeds max_tag_bytes')
	}
	if r.remaining() < int(tag_len) {
		return errors.new_literal(err_invalid_trace, .corrupt, 'truncated trace build_tag')
	}
	mut tag_buf := unsafe { malloc_noscan(int(tag_len) + 1) }
	if tag_buf == unsafe { nil } {
		return errors.new_literal(err_overflow, .invalid_input, 'allocation failed for trace build_tag')
	}
	for i in 0 .. int(tag_len) {
		b := r.read_u8() or {
			unsafe { free(tag_buf) }
			errors.destroy_error(err)
			return errors.new_literal(err_invalid_trace, .corrupt, 'truncated trace build_tag')
		}
		unsafe {
			tag_buf[i] = b
		}
	}
	unsafe {
		tag_buf[int(tag_len)] = 0
	}
	tag_view := unsafe { tag_buf.vbytes(int(tag_len)) }
	if !is_valid_utf8_bytes(tag_view) {
		unsafe { free(tag_buf) }
		return errors.new_literal(err_invalid_trace, .corrupt, 'invalid UTF-8 trace build_tag')
	}
	entry_count := r.read_u32_le() or {
		unsafe { free(tag_buf) }
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_trace, .corrupt, 'truncated trace entry_count')
	}
	if u64(entry_count) > u64(limits.max_entries) {
		unsafe { free(tag_buf) }
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'trace entry_count exceeds max_entries')
	}
	min_entry_bytes := memory.checked_mul_u64(u64(entry_count), 29) or {
		unsafe { free(tag_buf) }
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_trace, .corrupt, 'trace entry_count byte overflow')
	}
	if min_entry_bytes > u64(r.remaining()) {
		unsafe { free(tag_buf) }
		return errors.new_literal(err_invalid_trace, .corrupt, 'truncated trace entries')
	}
	tid := next_trace_id() or {
		unsafe { free(tag_buf) }
		return err
	}
	entries := []StoredTraceEntry{cap: limits.max_entries}
	mut out := unsafe { &Trace(vcalloc(int(sizeof(Trace)))) }
	if out == unsafe { nil } {
		unsafe {
			free(tag_buf)
			entries.free()
		}
		return errors.new_literal(err_overflow, .invalid_input, 'allocation failed for trace')
	}
	defer {
		unsafe {
			free(out)
		}
	}
	unsafe {
		*out = Trace{
			trace_id:          tid
			seed_val:          seed
			rng_algo:          rng_algo
			checksum_pol:      .crc32c
			max_entries:       limits.max_entries
			max_payload_bytes: limits.max_payload_bytes
			max_tag_bytes:     limits.max_tag_bytes
			initialized:       true
			build_tag_owned:   tos(tag_buf, int(tag_len))
			entries:           entries
			last_ts_ns:        0
			generation:        1
		}
	}
	decode_trace_entries(mut out, mut r, entry_count, limits) or {
		out.destroy()
		return err
	}
	return *out
}

// verify_replay compares t (expected) against other (actual) under policy, returning a
// ReplayReport (divergence sets matched = false; errors only on uninitialized trace or .unset policy).
// Under .exact_strict, compares full digest() including build_tag; under .cross_build_deterministic,
// compares entries_digest() (seed, rng_algorithm, and all entries) while reporting build_tag_matched.
pub fn (t &Trace) verify_replay(other &Trace, policy ReplayMatchPolicy) !ReplayReport {
	if !t.initialized || !other.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized trace in verify_replay')
	}
	if policy == .unset {
		return errors.new_literal(err_invalid_config, .invalid_input, 'unset replay match policy')
	}
	build_tag_matched := t.build_tag_owned == other.build_tag_owned
	expected_digest := if policy == .exact_strict { t.digest()! } else { t.entries_digest()! }
	actual_digest := if policy == .exact_strict { other.digest()! } else { other.entries_digest()! }
	if t.seed_val != other.seed_val || t.rng_algo != other.rng_algo
		|| (policy == .exact_strict && !build_tag_matched) {
		return ReplayReport{
			matched:                false
			build_tag_matched:      build_tag_matched
			entries_compared:       0
			first_divergence_index: -2
			expected_digest:        expected_digest
			actual_digest:          actual_digest
		}
	}
	min_len := if t.entries.len < other.entries.len { t.entries.len } else { other.entries.len }
	for i in 0 .. min_len {
		a := t.entries[i]
		b := other.entries[i]
		mut same := a.seq == b.seq && a.time_ns == b.time_ns && a.kind == b.kind
			&& a.actor_id == b.actor_id && a.code == b.code && a.payload.len == b.payload.len
		if same {
			for j in 0 .. a.payload.len {
				if a.payload[j] != b.payload[j] {
					same = false
					break
				}
			}
		}
		if !same {
			return ReplayReport{
				matched:                false
				build_tag_matched:      build_tag_matched
				entries_compared:       i + 1
				first_divergence_index: i
				expected_digest:        expected_digest
				actual_digest:          actual_digest
			}
		}
	}
	if t.entries.len != other.entries.len {
		return ReplayReport{
			matched:                false
			build_tag_matched:      build_tag_matched
			entries_compared:       min_len
			first_divergence_index: min_len
			expected_digest:        expected_digest
			actual_digest:          actual_digest
		}
	}
	return ReplayReport{
		matched:                true
		build_tag_matched:      build_tag_matched
		entries_compared:       t.entries.len
		first_divergence_index: -1
		expected_digest:        expected_digest
		actual_digest:          actual_digest
	}
}

// replay_cursor creates a TraceReplayCursor bound to t's identity, generation, and current length.
pub fn (t &Trace) replay_cursor() !TraceReplayCursor {
	if !t.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized trace')
	}
	return TraceReplayCursor{
		trace_id:     t.trace_id
		expected_gen: t.generation
		expected_len: t.entries.len
		initialized:  true
		pos:          0
	}
}

// next advances the cursor over t and returns (entry_view, true), or (zero, false) at EOF.
// Fails with err_replay_divergence if t's identity, generation, or length changed.
pub fn (mut c TraceReplayCursor) next(t &Trace) !(TraceEntryView, bool) {
	if !c.initialized || !t.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized trace or replay cursor')
	}
	if t.trace_id != c.trace_id || t.generation != c.expected_gen || t.entries.len != c.expected_len {
		return errors.new_literal(err_replay_divergence, .conflict, 'trace identity, generation, or length changed during replay')
	}
	if c.pos >= c.expected_len {
		return TraceEntryView{}, false
	}
	e := t.entries[c.pos]
	c.pos++
	return TraceEntryView{
		seq:      e.seq
		time_ns:  e.time_ns
		kind:     e.kind
		actor_id: e.actor_id
		code:     e.code
		payload:  e.payload
	}, true
}

// next_nondet_input_into advances to the next .nondet_input entry in t, validates expected_actor
// and expected_code, copies the recorded payload bytes into dst, and returns bytes written.
// Error-atomic: on mismatch, exhaustion, or dst too small, leaves cursor position and dst unchanged.
pub fn (mut c TraceReplayCursor) next_nondet_input_into(t &Trace, expected_actor u32, expected_code u32, mut dst []u8) !int {
	if !c.initialized || !t.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized trace or replay cursor')
	}
	if t.trace_id != c.trace_id || t.generation != c.expected_gen || t.entries.len != c.expected_len {
		return errors.new_literal(err_replay_divergence, .conflict, 'trace identity, generation, or length changed during replay')
	}
	mut scan := c.pos
	for scan < c.expected_len {
		if t.entries[scan].kind == .nondet_input {
			break
		}
		scan++
	}
	if scan >= c.expected_len {
		return errors.new_literal(err_replay_divergence, .conflict, 'no remaining nondet_input entry in trace')
	}
	e := t.entries[scan]
	if e.actor_id != expected_actor || e.code != expected_code {
		return errors.new_literal(err_replay_divergence, .conflict, 'nondet_input actor or code mismatch')
	}
	if dst.len < e.payload.len {
		return errors.new_literal(err_buffer_too_small, .invalid_input, 'destination buffer too small for nondet_input')
	}
	if e.payload.len > 0 {
		unsafe {
			vmemcpy(dst.data, e.payload.data, e.payload.len)
		}
	}
	c.pos = scan + 1
	return e.payload.len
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
	if !t.initialized {
		return
	}
	for i in 0 .. t.entries.len {
		unsafe {
			if t.entries[i].payload.cap > 0 {
				t.entries[i].payload.free()
			}
		}
	}
	t.entries.clear()
	t.last_ts_ns = 0
	t.generation++
}

// destroy frees owned build_tag and entry payloads idempotently under -gc none.
pub fn (mut t Trace) destroy() {
	if t.initialized {
		unsafe {
			if t.build_tag_owned.len > 0 {
				t.build_tag_owned.free()
			}
		}
		for i in 0 .. t.entries.len {
			unsafe {
				if t.entries[i].payload.cap > 0 {
					t.entries[i].payload.free()
				}
			}
		}
		unsafe {
			if t.entries.cap > 0 {
				t.entries.free()
			}
		}
	}
	t = Trace{}
}
