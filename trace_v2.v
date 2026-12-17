// Version-2 delta-encoded SIMT binary trace codec with fixed-size seek checkpoints,
// O(log C + checkpoint_interval) zero-allocation random seek (TraceV2Index), and
// sequential streaming cursor (TraceV2Cursor).
// Preserves 100% backward-compatible v1 decode and bit-identical canonical SHA-256
// digest() / entries_digest().
module simulation

import base.errors
import codec
import kernels.random
import memory

// trace_format_version_v2 identifies the delta-encoded seekable SIMT binary trace schema.
pub const trace_format_version_v2 = u16(2)

// trace_max_checkpoint_interval bounds checkpoint_interval to reject hostile decode headers.
pub const trace_max_checkpoint_interval = 1_048_576

const trace_v2_header_fixed_bytes = 35
const trace_v2_checkpoint_record_bytes = 16

const trace_v2_kind_mask = u8(0x0f)
const trace_v2_flag_time_delta = u8(0x10)
const trace_v2_flag_actor_delta = u8(0x20)
const trace_v2_flag_code_delta = u8(0x40)
const trace_v2_flag_payload = u8(0x80)

// TraceV2Options configures version-2 delta-encoded binary trace serialization.
// Zero value fails closed with err_invalid_config.
pub struct TraceV2Options {
pub:
	checkpoint_interval int
}

// validate verifies that checkpoint_interval is in 1..trace_max_checkpoint_interval.
pub fn (o TraceV2Options) validate() ! {
	if o.checkpoint_interval <= 0 || o.checkpoint_interval > trace_max_checkpoint_interval {
		return errors.new_literal(err_invalid_config, .invalid_input, 'invalid trace v2 checkpoint_interval')
	}
}

// TraceSeekResult is returned by TraceV2Index seek operations and TraceV2Cursor.next().
// When found == true, entry.payload is a zero-copy borrowed view into the backing v2 frame buffer.
pub struct TraceSeekResult {
pub:
	found bool
	index int
	entry TraceEntryView
}

// TraceV2Index is a zero-allocation borrowed seek index over a CRC32C-verified SIMT v2 frame.
// Opening validates the outer CRC32C frame, header limits, and checkpoint directory in O(C);
// individual chunk entries (payload limits, canonical varints, cross-chunk monotonicity) are
// validated fail-closed on access, or exhaustively across all chunks via verify_all() / decode_trace().
// Lifetime contract: the backing []u8 slice passed to open_trace_v2_index MUST remain alive,
// unmodified, and unreallocated for the entire lifetime of TraceV2Index and every TraceEntryView
// or TraceV2Cursor derived from it.
pub struct TraceV2Index {
	frame_payload []u8
	seed_val      u64
	rng_algo      random.Algorithm
	tag_off       int
	tag_len       int
	entry_cnt     int
	cp_interval   int
	cp_count      int
	dir_off       int
	stream_off    int
	stream_len    int
	max_payload   int
	initialized   bool
}

// TraceV2Cursor streams entries sequentially forward from a random-seek starting point
// across checkpoint boundaries with zero heap allocations.
// Lifetime contract: the backing []u8 slice of the originating TraceV2Index MUST remain alive,
// unmodified, and unreallocated while c and any yielded TraceEntryView are in use.
pub struct TraceV2Cursor {
	idx         TraceV2Index
	initialized bool
mut:
	cur_index  int
	stream_pos int
	chunk_idx  int
	chunk_end  int
	cur_time   u64
	cur_actor  u32
	cur_code   u32
	at_chunk_0 bool
}

struct TraceV2Layout {
	cp_count   int
	stream_len int
	inner_len  int
}

struct TraceV2DecodedStep {
	entry     TraceEntryView
	next_pos  int
	next_time u64
	next_act  u32
	next_code u32
}

@[inline]
fn trace_uvarint_len(v u64) int {
	mut tmp := v
	mut n := 1
	for tmp >= 0x80 {
		tmp >>= 7
		n++
	}
	return n
}

@[inline]
fn trace_svarint_len(v i64) int {
	sign_mask := u64(0) - u64(if v < 0 { 1 } else { 0 })
	u := (u64(v) << 1) ^ sign_mask
	return trace_uvarint_len(u)
}

@[inline]
fn trace_read_u16_le(buf []u8, off int) u16 {
	return u16(buf[off]) | (u16(buf[off + 1]) << 8)
}

@[inline]
fn trace_read_u32_le(buf []u8, off int) u32 {
	return u32(buf[off]) | (u32(buf[off + 1]) << 8) | (u32(buf[off + 2]) << 16) | (u32(buf[off + 3]) << 24)
}

@[inline]
fn trace_read_u64_le(buf []u8, off int) u64 {
	return u64(buf[off]) | (u64(buf[off + 1]) << 8) | (u64(buf[off + 2]) << 16) | (u64(buf[off + 3]) << 24) | (u64(buf[off + 4]) << 32) | (u64(buf[off + 5]) << 40) | (u64(buf[off + 6]) << 48) | (u64(buf[off + 7]) << 56)
}

fn (t &Trace) compute_v2_layout(opts TraceV2Options) !TraceV2Layout {
	if !t.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized trace')
	}
	opts.validate()!
	n := t.entries.len
	if u64(n) > u64(max_u32) {
		return errors.new_literal(err_overflow, .invalid_input, 'trace entry count exceeds u32')
	}
	cp_count := if n == 0 { 0 } else { (n - 1) / opts.checkpoint_interval + 1 }
	mut stream_u64 := u64(0)
	mut prev_time := u64(0)
	mut prev_actor := u32(0)
	mut prev_code := u32(0)
	for i in 0 .. n {
		e := t.entries[i]
		kind_u8 := u8(e.kind)
		if kind_u8 < u8(TraceEntryKind.clock_advance) || kind_u8 > u8(TraceEntryKind.state_digest)
			|| (kind_u8 & ~trace_v2_kind_mask) != 0 {
			return errors.new_literal(err_invalid_trace, .corrupt, 'trace entry kind exceeds v2 4-bit tag mask')
		}
		is_cp := (i % opts.checkpoint_interval) == 0
		if is_cp {
			prev_time = e.time_ns
			prev_actor = 0
			prev_code = 0
		}
		mut esz := u64(1)
		dt := e.time_ns - prev_time
		if !is_cp && dt > 0 {
			esz += u64(trace_uvarint_len(dt))
		}
		da := i64(e.actor_id) - i64(prev_actor)
		if da != 0 {
			esz += u64(trace_svarint_len(da))
		}
		dc := i64(e.code) - i64(prev_code)
		if dc != 0 {
			esz += u64(trace_svarint_len(dc))
		}
		if e.payload.len > 0 {
			plen_sz := u64(trace_uvarint_len(u64(e.payload.len)))
			esz = memory.checked_add_u64(esz, plen_sz) or {
				errors.destroy_error(err)
				return errors.new_literal(err_overflow, .invalid_input, 'trace v2 entry size overflow')
			}
			esz = memory.checked_add_u64(esz, u64(e.payload.len)) or {
				errors.destroy_error(err)
				return errors.new_literal(err_overflow, .invalid_input, 'trace v2 payload size overflow')
			}
		}
		stream_u64 = memory.checked_add_u64(stream_u64, esz) or {
			errors.destroy_error(err)
			return errors.new_literal(err_overflow, .invalid_input, 'trace v2 stream size overflow')
		}
		prev_time = e.time_ns
		prev_actor = e.actor_id
		prev_code = e.code
	}
	if stream_u64 > u64(max_u32) {
		return errors.new_literal(err_overflow, .invalid_input, 'trace v2 stream exceeds u32')
	}
	dir_u64 := memory.checked_mul_u64(u64(cp_count), u64(trace_v2_checkpoint_record_bytes)) or {
		errors.destroy_error(err)
		return errors.new_literal(err_overflow, .invalid_input, 'trace v2 directory size overflow')
	}
	mut inner_u64 := memory.checked_add_u64(u64(trace_v2_header_fixed_bytes), u64(t.build_tag_owned.len)) or {
		errors.destroy_error(err)
		return errors.new_literal(err_overflow, .invalid_input, 'trace v2 header size overflow')
	}
	inner_u64 = memory.checked_add_u64(inner_u64, dir_u64) or {
		errors.destroy_error(err)
		return errors.new_literal(err_overflow, .invalid_input, 'trace v2 directory total overflow')
	}
	inner_u64 = memory.checked_add_u64(inner_u64, stream_u64) or {
		errors.destroy_error(err)
		return errors.new_literal(err_overflow, .invalid_input, 'trace v2 inner size overflow')
	}
	if inner_u64 > u64(max_int - codec.frame_header_bytes - codec.frame_checksum_bytes) {
		return errors.new_literal(err_overflow, .invalid_input, 'trace v2 encoded size exceeds max_int')
	}
	return TraceV2Layout{
		cp_count:   cp_count
		stream_len: int(stream_u64)
		inner_len:  int(inner_u64)
	}
}

// encoded_v2_size_bytes returns the exact CRC32C-framed byte length required by encode_v2_into.
pub fn (t &Trace) encoded_v2_size_bytes(opts TraceV2Options) !int {
	layout := t.compute_v2_layout(opts)!
	return codec.frame_header_bytes + layout.inner_len + codec.frame_checksum_bytes
}

fn (t &Trace) write_inner_v2_into(mut inner []u8, opts TraceV2Options, layout TraceV2Layout, limits codec.Limits) ! {
	mut cp_offsets := if layout.cp_count > 0 { []u64{len: layout.cp_count} } else { []u64{} }
	mut cp_times := if layout.cp_count > 0 { []u64{len: layout.cp_count} } else { []u64{} }
	defer {
		unsafe {
			if cp_offsets.cap > 0 {
				cp_offsets.free()
			}
			if cp_times.cap > 0 {
				cp_times.free()
			}
		}
	}
	mut w := codec.new_writer_into(mut inner, .little, limits)!
	w.write_u8(trace_magic[0])!
	w.write_u8(trace_magic[1])!
	w.write_u8(trace_magic[2])!
	w.write_u8(trace_magic[3])!
	w.write_u16_le(trace_format_version_v2)!
	w.write_u64_le(t.seed_val)!
	w.write_u8(u8(t.rng_algo))!
	w.write_u32_le(u32(t.build_tag_owned.len))!
	for i in 0 .. t.build_tag_owned.len {
		w.write_u8(t.build_tag_owned[i])!
	}
	w.write_u32_le(u32(t.entries.len))!
	w.write_u32_le(u32(opts.checkpoint_interval))!
	w.write_u32_le(u32(layout.cp_count))!
	w.write_u32_le(u32(layout.stream_len))!
	dir_start := w.written_len()
	// Reserve checkpoint directory bytes; filled once stream offsets are written.
	for _ in 0 .. layout.cp_count {
		w.write_u64_le(0)!
		w.write_u64_le(0)!
	}
	stream_start := w.written_len()
	mut prev_time := u64(0)
	mut prev_actor := u32(0)
	mut prev_code := u32(0)
	for i in 0 .. t.entries.len {
		e := t.entries[i]
		is_cp := (i % opts.checkpoint_interval) == 0
		if is_cp {
			k := i / opts.checkpoint_interval
			cp_offsets[k] = u64(w.written_len() - stream_start)
			cp_times[k] = e.time_ns
			prev_time = e.time_ns
			prev_actor = 0
			prev_code = 0
		}
		dt := e.time_ns - prev_time
		da := i64(e.actor_id) - i64(prev_actor)
		dc := i64(e.code) - i64(prev_code)
		mut tag := u8(e.kind)
		if !is_cp && dt > 0 {
			tag |= trace_v2_flag_time_delta
		}
		if da != 0 {
			tag |= trace_v2_flag_actor_delta
		}
		if dc != 0 {
			tag |= trace_v2_flag_code_delta
		}
		if e.payload.len > 0 {
			tag |= trace_v2_flag_payload
		}
		w.write_u8(tag)!
		if (tag & trace_v2_flag_time_delta) != 0 {
			w.write_uvarint(dt)!
		}
		if (tag & trace_v2_flag_actor_delta) != 0 {
			w.write_svarint(da)!
		}
		if (tag & trace_v2_flag_code_delta) != 0 {
			w.write_svarint(dc)!
		}
		if (tag & trace_v2_flag_payload) != 0 {
			w.write_uvarint(u64(e.payload.len))!
			w.write_bytes(e.payload)!
		}
		prev_time = e.time_ns
		prev_actor = e.actor_id
		prev_code = e.code
	}
	if w.written_len() - stream_start != layout.stream_len || w.written_len() != layout.inner_len {
		return errors.new_literal(err_invalid_trace, .corrupt, 'trace v2 encoded layout mismatch')
	}
	for k in 0 .. layout.cp_count {
		off := dir_start + k * trace_v2_checkpoint_record_bytes
		bo := cp_offsets[k]
		ct := cp_times[k]
		inner[off] = u8(bo & 0xff)
		inner[off + 1] = u8((bo >> 8) & 0xff)
		inner[off + 2] = u8((bo >> 16) & 0xff)
		inner[off + 3] = u8((bo >> 24) & 0xff)
		inner[off + 4] = u8((bo >> 32) & 0xff)
		inner[off + 5] = u8((bo >> 40) & 0xff)
		inner[off + 6] = u8((bo >> 48) & 0xff)
		inner[off + 7] = u8((bo >> 56) & 0xff)
		inner[off + 8] = u8(ct & 0xff)
		inner[off + 9] = u8((ct >> 8) & 0xff)
		inner[off + 10] = u8((ct >> 16) & 0xff)
		inner[off + 11] = u8((ct >> 24) & 0xff)
		inner[off + 12] = u8((ct >> 32) & 0xff)
		inner[off + 13] = u8((ct >> 40) & 0xff)
		inner[off + 14] = u8((ct >> 48) & 0xff)
		inner[off + 15] = u8((ct >> 56) & 0xff)
	}
}

// encode_v2_into serializes t into caller-provided dst using version-2 delta encoding with
// periodic seek checkpoints inside a codec CRC32C frame.
// Error-atomic: fails with err_buffer_too_small without mutating dst if dst.len is insufficient.
pub fn (t &Trace) encode_v2_into(mut dst []u8, opts TraceV2Options) !int {
	layout := t.compute_v2_layout(opts)!
	needed := codec.frame_header_bytes + layout.inner_len + codec.frame_checksum_bytes
	if dst.len < needed {
		return errors.new_literal(err_buffer_too_small, .invalid_input, 'destination buffer too small for encoded v2 trace')
	}
	limits := codec.Limits{
		max_frame_bytes:   u64(needed)
		max_nesting_depth: 1
		max_elements:      t.entries.len + 1
		max_string_bytes:  u64(t.build_tag_owned.len + 1)
	}
	mut inner := []u8{len: layout.inner_len}
	defer {
		unsafe {
			inner.free()
		}
	}
	t.write_inner_v2_into(mut inner, opts, layout, limits)!
	return codec.encode_frame_into(mut dst, inner, .crc32c, limits)
}

fn parse_v2_index_from_payload(payload []u8, limits TraceDecodeLimits) !TraceV2Index {
	if payload.len < trace_v2_header_fixed_bytes {
		return errors.new_literal(err_invalid_trace, .corrupt, 'truncated trace v2 header')
	}
	if payload[0] != trace_magic[0] || payload[1] != trace_magic[1] || payload[2] != trace_magic[2]
		|| payload[3] != trace_magic[3] {
		return errors.new_literal(err_invalid_trace, .corrupt, 'invalid trace magic')
	}
	ver := trace_read_u16_le(payload, 4)
	if ver != trace_format_version_v2 {
		return errors.new_literal(err_invalid_trace, .corrupt, 'expected trace format version 2')
	}
	seed := trace_read_u64_le(payload, 6)
	algo_u8 := payload[14]
	if algo_u8 != u8(random.Algorithm.pcg32_v1) && algo_u8 != u8(random.Algorithm.xoshiro256ss_v1) {
		return errors.new_literal(err_invalid_trace, .corrupt, 'invalid trace rng algorithm')
	}
	rng_algo := unsafe { random.Algorithm(algo_u8) }
	tag_len_u32 := trace_read_u32_le(payload, 15)
	if tag_len_u32 == 0 {
		return errors.new_literal(err_invalid_trace, .corrupt, 'empty trace build_tag')
	}
	if u64(tag_len_u32) > u64(limits.max_tag_bytes) {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'trace build_tag exceeds max_tag_bytes')
	}
	tag_off := 19
	tag_len := int(tag_len_u32)
	meta_off_u64 := memory.checked_add_u64(u64(tag_off), u64(tag_len)) or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_trace, .corrupt, 'trace v2 tag offset overflow')
	}
	dir_off_u64 := memory.checked_add_u64(meta_off_u64, 16) or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_trace, .corrupt, 'trace v2 directory offset overflow')
	}
	if dir_off_u64 > u64(payload.len) {
		return errors.new_literal(err_invalid_trace, .corrupt, 'truncated trace v2 metadata')
	}
	if !is_valid_utf8_bytes(payload[tag_off..tag_off + tag_len]) {
		return errors.new_literal(err_invalid_trace, .corrupt, 'invalid UTF-8 trace v2 build_tag')
	}
	meta_off := int(meta_off_u64)
	dir_off := int(dir_off_u64)
	entry_cnt_u32 := trace_read_u32_le(payload, meta_off)
	cp_interval_u32 := trace_read_u32_le(payload, meta_off + 4)
	cp_count_u32 := trace_read_u32_le(payload, meta_off + 8)
	stream_len_u32 := trace_read_u32_le(payload, meta_off + 12)
	if u64(entry_cnt_u32) > u64(limits.max_entries) {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'trace entry_count exceeds max_entries')
	}
	if cp_interval_u32 == 0 || cp_interval_u32 > u32(trace_max_checkpoint_interval) {
		return errors.new_literal(err_invalid_trace, .corrupt, 'invalid trace v2 checkpoint_interval')
	}
	expected_cp_count := if entry_cnt_u32 == 0 {
		u32(0)
	} else {
		(entry_cnt_u32 - 1) / cp_interval_u32 + 1
	}
	if cp_count_u32 != expected_cp_count {
		return errors.new_literal(err_invalid_trace, .corrupt, 'inconsistent trace v2 checkpoint_count')
	}
	if entry_cnt_u32 == 0 && stream_len_u32 != 0 {
		return errors.new_literal(err_invalid_trace, .corrupt, 'non-empty stream for empty v2 trace')
	}
	if u64(stream_len_u32) < u64(entry_cnt_u32) {
		return errors.new_literal(err_invalid_trace, .corrupt, 'truncated trace v2 entry stream')
	}
	dir_bytes_u64 := memory.checked_mul_u64(u64(cp_count_u32), u64(trace_v2_checkpoint_record_bytes)) or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_trace, .corrupt, 'trace v2 directory size overflow')
	}
	stream_off_u64 := memory.checked_add_u64(dir_off_u64, dir_bytes_u64) or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_trace, .corrupt, 'trace v2 stream offset overflow')
	}
	expected_end_u64 := memory.checked_add_u64(stream_off_u64, u64(stream_len_u32)) or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_trace, .corrupt, 'trace v2 end offset overflow')
	}
	if expected_end_u64 != u64(payload.len) {
		return errors.new_literal(err_invalid_trace, .corrupt, 'trace v2 payload length mismatch or trailing bytes')
	}
	stream_off := int(stream_off_u64)
	stream_len := int(stream_len_u32)
	cp_count := int(cp_count_u32)
	mut prev_off := u64(0)
	mut prev_ts := u64(0)
	for k in 0 .. cp_count {
		rec_off := dir_off + k * trace_v2_checkpoint_record_bytes
		bo := trace_read_u64_le(payload, rec_off)
		ts := trace_read_u64_le(payload, rec_off + 8)
		if bo >= u64(stream_len) {
			return errors.new_literal(err_invalid_trace, .corrupt, 'trace v2 checkpoint offset out of bounds')
		}
		if k == 0 {
			if bo != 0 {
				return errors.new_literal(err_invalid_trace, .corrupt, 'trace v2 first checkpoint offset must be zero')
			}
		} else {
			if bo <= prev_off {
				return errors.new_literal(err_invalid_trace, .corrupt, 'trace v2 checkpoint offsets must be strictly increasing')
			}
			if ts < prev_ts {
				return errors.new_literal(err_invalid_trace, .corrupt, 'trace v2 checkpoint timestamps must be monotonic')
			}
		}
		// Verify anchor entry tag byte has valid kind and zero time-delta flag.
		first_tag := payload[stream_off + int(bo)]
		kind_u8 := first_tag & trace_v2_kind_mask
		if kind_u8 < u8(TraceEntryKind.clock_advance) || kind_u8 > u8(TraceEntryKind.state_digest) {
			return errors.new_literal(err_invalid_trace, .corrupt, 'invalid trace v2 checkpoint entry kind')
		}
		if (first_tag & trace_v2_flag_time_delta) != 0 {
			return errors.new_literal(err_invalid_trace, .corrupt, 'trace v2 checkpoint entry must not carry time delta')
		}
		prev_off = bo
		prev_ts = ts
	}
	return TraceV2Index{
		frame_payload: payload
		seed_val:      seed
		rng_algo:      rng_algo
		tag_off:       tag_off
		tag_len:       tag_len
		entry_cnt:     int(entry_cnt_u32)
		cp_interval:   int(cp_interval_u32)
		cp_count:      cp_count
		dir_off:       dir_off
		stream_off:    stream_off
		stream_len:    stream_len
		max_payload:   limits.max_payload_bytes
		initialized:   true
	}
}

@[inline]
fn (idx TraceV2Index) cp_byte_offset(k int) int {
	return int(trace_read_u64_le(idx.frame_payload, idx.dir_off + k * trace_v2_checkpoint_record_bytes))
}

@[inline]
fn (idx TraceV2Index) cp_time_ns_raw(k int) u64 {
	return trace_read_u64_le(idx.frame_payload, idx.dir_off + k * trace_v2_checkpoint_record_bytes +
		8)
}

@[inline]
fn (idx TraceV2Index) chunk_end_pos(k int) int {
	if k + 1 < idx.cp_count {
		return idx.stream_off + idx.cp_byte_offset(k + 1)
	}
	return idx.stream_off + idx.stream_len
}

fn decode_v2_step(payload []u8, pos int, chunk_end int, entry_index int, is_cp_anchor bool, cur_time u64, cur_actor u32, cur_code u32, max_payload int, has_next_cp bool, next_cp_time u64) !TraceV2DecodedStep {
	if pos >= chunk_end {
		return errors.new_literal(err_invalid_trace, .corrupt, 'truncated trace v2 entry')
	}
	tag := payload[pos]
	mut p := pos + 1
	kind_u8 := tag & trace_v2_kind_mask
	if kind_u8 < u8(TraceEntryKind.clock_advance) || kind_u8 > u8(TraceEntryKind.state_digest) {
		return errors.new_literal(err_invalid_trace, .corrupt, 'invalid trace v2 entry kind')
	}
	kind := unsafe { TraceEntryKind(kind_u8) }
	mut next_time := cur_time
	if (tag & trace_v2_flag_time_delta) != 0 {
		if is_cp_anchor {
			return errors.new_literal(err_invalid_trace, .corrupt, 'trace v2 checkpoint anchor must not carry time delta')
		}
		dt, n := codec.decode_uvarint(payload[p..chunk_end]) or {
			errors.destroy_error(err)
			return errors.new_literal(err_invalid_trace, .corrupt, 'corrupt or truncated trace v2 time delta')
		}
		if dt == 0 {
			return errors.new_literal(err_invalid_trace, .corrupt, 'non-canonical zero trace v2 time delta')
		}
		p += n
		next_time = memory.checked_add_u64(cur_time, dt) or {
			errors.destroy_error(err)
			return errors.new_literal(err_invalid_trace, .corrupt, 'trace v2 timestamp overflow')
		}
	}
	if has_next_cp && next_time > next_cp_time {
		return errors.new_literal(err_invalid_trace, .corrupt, 'trace v2 entry timestamp exceeds next checkpoint')
	}
	mut next_actor := cur_actor
	if (tag & trace_v2_flag_actor_delta) != 0 {
		da, n := codec.decode_svarint(payload[p..chunk_end]) or {
			errors.destroy_error(err)
			return errors.new_literal(err_invalid_trace, .corrupt, 'corrupt or truncated trace v2 actor delta')
		}
		if da == 0 || da < -i64(max_u32) || da > i64(max_u32) {
			return errors.new_literal(err_invalid_trace, .corrupt, 'invalid trace v2 actor delta')
		}
		next_a_i64 := i64(cur_actor) + da
		if next_a_i64 < 0 || next_a_i64 > i64(max_u32) {
			return errors.new_literal(err_invalid_trace, .corrupt, 'trace v2 actor_id out of u32 range')
		}
		p += n
		next_actor = u32(next_a_i64)
	}
	mut next_code := cur_code
	if (tag & trace_v2_flag_code_delta) != 0 {
		dc, n := codec.decode_svarint(payload[p..chunk_end]) or {
			errors.destroy_error(err)
			return errors.new_literal(err_invalid_trace, .corrupt, 'corrupt or truncated trace v2 code delta')
		}
		if dc == 0 || dc < -i64(max_u32) || dc > i64(max_u32) {
			return errors.new_literal(err_invalid_trace, .corrupt, 'invalid trace v2 code delta')
		}
		next_c_i64 := i64(cur_code) + dc
		if next_c_i64 < 0 || next_c_i64 > i64(max_u32) {
			return errors.new_literal(err_invalid_trace, .corrupt, 'trace v2 code out of u32 range')
		}
		p += n
		next_code = u32(next_c_i64)
	}
	mut ev_payload := []u8{}
	if (tag & trace_v2_flag_payload) != 0 {
		plen_u64, n := codec.decode_uvarint(payload[p..chunk_end]) or {
			errors.destroy_error(err)
			return errors.new_literal(err_invalid_trace, .corrupt, 'corrupt or truncated trace v2 payload length')
		}
		if plen_u64 == 0 {
			return errors.new_literal(err_invalid_trace, .corrupt, 'non-canonical zero trace v2 payload length')
		}
		if plen_u64 > u64(max_payload) {
			return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'trace entry payload exceeds max_payload_bytes')
		}
		p += n
		if plen_u64 > u64(chunk_end - p) {
			return errors.new_literal(err_invalid_trace, .corrupt, 'truncated trace v2 entry payload')
		}
		plen := int(plen_u64)
		ev_payload = payload[p..p + plen]
		p += plen
	}
	return TraceV2DecodedStep{
		entry:     TraceEntryView{
			seq:      u64(entry_index + 1)
			time_ns:  next_time
			kind:     kind
			actor_id: next_actor
			code:     next_code
			payload:  ev_payload
		}
		next_pos:  p
		next_time: next_time
		next_act:  next_actor
		next_code: next_code
	}
}

fn decode_trace_v2_payload(payload []u8, limits TraceDecodeLimits) !Trace {
	idx := parse_v2_index_from_payload(payload, limits)!
	entries_bytes := memory.checked_mul_u64(u64(limits.max_entries), u64(sizeof(StoredTraceEntry))) or {
		errors.destroy_error(err)
		return errors.new_literal(err_overflow, .invalid_input, 'trace v2 entries allocation overflow')
	}
	if entries_bytes > u64(max_int) {
		return errors.new_literal(err_overflow, .invalid_input, 'trace v2 entries allocation exceeds max_int')
	}
	mut tag_buf := unsafe { malloc_noscan(idx.tag_len + 1) }
	if tag_buf == unsafe { nil } {
		return errors.new_literal(err_overflow, .invalid_input, 'allocation failed for trace v2 build_tag')
	}
	for i in 0 .. idx.tag_len {
		unsafe {
			tag_buf[i] = payload[idx.tag_off + i]
		}
	}
	unsafe {
		tag_buf[idx.tag_len] = 0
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
		return errors.new_literal(err_overflow, .invalid_input, 'allocation failed for trace v2')
	}
	defer {
		unsafe {
			free(out)
		}
	}
	unsafe {
		*out = Trace{
			trace_id:          tid
			seed_val:          idx.seed_val
			rng_algo:          idx.rng_algo
			checksum_pol:      .crc32c
			max_entries:       limits.max_entries
			max_payload_bytes: limits.max_payload_bytes
			max_tag_bytes:     limits.max_tag_bytes
			initialized:       true
			build_tag_owned:   tos(tag_buf, idx.tag_len)
			entries:           entries
			last_ts_ns:        0
			generation:        1
		}
	}
	decode_trace_v2_entries(mut out, idx) or {
		out.destroy()
		return err
	}
	return *out
}

fn decode_trace_v2_entries(mut out Trace, idx TraceV2Index) ! {
	for k in 0 .. idx.cp_count {
		mut pos := idx.stream_off + idx.cp_byte_offset(k)
		chunk_end := idx.chunk_end_pos(k)
		has_next_cp := k + 1 < idx.cp_count
		next_cp_time := if has_next_cp { idx.cp_time_ns_raw(k + 1) } else { u64(0) }
		start_idx := k * idx.cp_interval
		rem := idx.entry_cnt - start_idx
		chunk_entries := if rem < idx.cp_interval { rem } else { idx.cp_interval }
		mut cur_time := idx.cp_time_ns_raw(k)
		if k > 0 && cur_time < out.last_ts_ns {
			return errors.new_literal(err_invalid_trace, .corrupt, 'non-monotonic trace v2 chunk timestamp')
		}
		mut cur_actor := u32(0)
		mut cur_code := u32(0)
		for rel in 0 .. chunk_entries {
			step := decode_v2_step(idx.frame_payload, pos, chunk_end, start_idx + rel,
				rel == 0, cur_time, cur_actor, cur_code, idx.max_payload, has_next_cp,
				next_cp_time)!
			cloned := clone_exact_bytes(step.entry.payload)
			out.entries << StoredTraceEntry{
				seq:      step.entry.seq
				time_ns:  step.entry.time_ns
				kind:     step.entry.kind
				actor_id: step.entry.actor_id
				code:     step.entry.code
				payload:  cloned
			}
			out.last_ts_ns = step.next_time
			pos = step.next_pos
			cur_time = step.next_time
			cur_actor = step.next_act
			cur_code = step.next_code
		}
		if pos != chunk_end {
			return errors.new_literal(err_invalid_trace, .corrupt, 'trace v2 chunk byte boundary mismatch')
		}
	}
}

// open_trace_v2_index validates a CRC32C-framed SIMT v2 buffer and returns a zero-allocation
// borrowed seek index over its verified checkpoint directory and delta entry stream.
// Opening validates the outer CRC32C frame, header limits (max_frame_bytes, max_entries,
// max_tag_bytes), and checkpoint directory invariants in O(checkpoint_count); entry-level
// checks (payload limits, canonical varints, chunk byte boundaries, cross-chunk monotonicity)
// are enforced lazily on every accessed chunk or exhaustively via verify_all() / decode_trace().
pub fn open_trace_v2_index(src []u8, checksum codec.ChecksumPolicy, limits TraceDecodeLimits) !TraceV2Index {
	if checksum != .crc32c {
		return errors.new_literal(err_invalid_config, .invalid_input, 'trace v2 requires crc32c checksum policy')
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
	return parse_v2_index_from_payload(frame.payload, limits)
}

// is_initialized reports whether idx was constructed by open_trace_v2_index.
pub fn (idx &TraceV2Index) is_initialized() bool {
	return idx.initialized
}

// entry_count returns the total number of entries recorded in the indexed v2 trace.
pub fn (idx &TraceV2Index) entry_count() int {
	return idx.entry_cnt
}

// checkpoint_interval returns the number of entries per seek checkpoint chunk.
pub fn (idx &TraceV2Index) checkpoint_interval() int {
	return idx.cp_interval
}

// checkpoint_count returns the number of checkpoint directory entries in the v2 trace.
pub fn (idx &TraceV2Index) checkpoint_count() int {
	return idx.cp_count
}

// seed returns the PRNG seed from the v2 trace header.
pub fn (idx &TraceV2Index) seed() u64 {
	return idx.seed_val
}

// rng_algorithm returns the PRNG algorithm from the v2 trace header.
pub fn (idx &TraceV2Index) rng_algorithm() random.Algorithm {
	return idx.rng_algo
}

// build_tag_bytes returns a zero-copy borrowed byte slice of the header build_tag.
pub fn (idx &TraceV2Index) build_tag_bytes() []u8 {
	if !idx.initialized {
		return []u8{}
	}
	return idx.frame_payload[idx.tag_off..idx.tag_off + idx.tag_len]
}

// checkpoint_time_ns returns the anchor timestamp of checkpoint cp_index, or err_out_of_bounds.
pub fn (idx &TraceV2Index) checkpoint_time_ns(cp_index int) !u64 {
	if !idx.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized trace v2 index')
	}
	if cp_index < 0 || cp_index >= idx.cp_count {
		return errors.new_literal(err_out_of_bounds, .invalid_input, 'checkpoint index out of bounds')
	}
	return idx.cp_time_ns_raw(cp_index)
}

// verify_all performs an exhaustive zero-allocation O(N) validation of every chunk, entry,
// canonical varint, payload limit, chunk byte boundary, and cross-chunk timestamp monotonicity
// across the entire indexed v2 trace.
pub fn (idx &TraceV2Index) verify_all() ! {
	if !idx.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized trace v2 index')
	}
	mut last_ts := u64(0)
	for k in 0 .. idx.cp_count {
		mut pos := idx.stream_off + idx.cp_byte_offset(k)
		chunk_end := idx.chunk_end_pos(k)
		has_next_cp := k + 1 < idx.cp_count
		next_cp_time := if has_next_cp { idx.cp_time_ns_raw(k + 1) } else { u64(0) }
		start_idx := k * idx.cp_interval
		rem := idx.entry_cnt - start_idx
		chunk_entries := if rem < idx.cp_interval { rem } else { idx.cp_interval }
		mut cur_time := idx.cp_time_ns_raw(k)
		if k > 0 && cur_time < last_ts {
			return errors.new_literal(err_invalid_trace, .corrupt, 'non-monotonic trace v2 chunk timestamp')
		}
		mut cur_actor := u32(0)
		mut cur_code := u32(0)
		for rel in 0 .. chunk_entries {
			step := decode_v2_step(idx.frame_payload, pos, chunk_end, start_idx + rel,
				rel == 0, cur_time, cur_actor, cur_code, idx.max_payload, has_next_cp,
				next_cp_time)!
			pos = step.next_pos
			cur_time = step.next_time
			cur_actor = step.next_act
			cur_code = step.next_code
			last_ts = cur_time
		}
		if pos != chunk_end {
			return errors.new_literal(err_invalid_trace, .corrupt, 'trace v2 chunk byte boundary mismatch')
		}
	}
}

// entry_at seeks directly to target_index in O(1) checkpoint lookup + O(checkpoint_interval)
// delta decode, returning a zero-copy TraceEntryView borrowed from the backing frame buffer.
pub fn (idx &TraceV2Index) entry_at(target_index int) !TraceEntryView {
	if !idx.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized trace v2 index')
	}
	if target_index < 0 || target_index >= idx.entry_cnt {
		return errors.new_literal(err_out_of_bounds, .invalid_input, 'trace index out of bounds')
	}
	k := target_index / idx.cp_interval
	start_idx := k * idx.cp_interval
	rel_target := target_index - start_idx
	rem := idx.entry_cnt - start_idx
	chunk_entries := if rem < idx.cp_interval { rem } else { idx.cp_interval }
	mut pos := idx.stream_off + idx.cp_byte_offset(k)
	chunk_end := idx.chunk_end_pos(k)
	has_next_cp := k + 1 < idx.cp_count
	next_cp_time := if has_next_cp { idx.cp_time_ns_raw(k + 1) } else { u64(0) }
	mut cur_time := idx.cp_time_ns_raw(k)
	mut cur_actor := u32(0)
	mut cur_code := u32(0)
	for rel in 0 .. rel_target + 1 {
		step := decode_v2_step(idx.frame_payload, pos, chunk_end, start_idx + rel, rel == 0,
			cur_time, cur_actor, cur_code, idx.max_payload, has_next_cp, next_cp_time)!
		pos = step.next_pos
		cur_time = step.next_time
		cur_actor = step.next_act
		cur_code = step.next_code
		if rel == rel_target {
			if rel == chunk_entries - 1 && pos != chunk_end {
				return errors.new_literal(err_invalid_trace, .corrupt, 'trace v2 chunk byte boundary mismatch')
			}
			return step.entry
		}
	}
	return errors.new_literal(err_invalid_trace, .corrupt, 'trace v2 target entry unreachable')
}

fn (idx &TraceV2Index) lower_bound_checkpoint(target_time_ns u64) int {
	mut lo := 0
	mut hi := idx.cp_count
	for lo < hi {
		mid := lo + ((hi - lo) >> 1)
		if idx.cp_time_ns_raw(mid) < target_time_ns {
			lo = mid + 1
		} else {
			hi = mid
		}
	}
	return lo
}

// seek_time_ns locates the first entry with time_ns >= target_time_ns in
// O(log checkpoint_count + checkpoint_interval) time without decoding the entire trace.
// Correctly handles duplicate timestamps spanning checkpoint boundaries.
// Returns TraceSeekResult{ found: false, index: -1 } when empty or all entries precede target_time_ns.
pub fn (idx &TraceV2Index) seek_time_ns(target_time_ns u64) !TraceSeekResult {
	if !idx.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized trace v2 index')
	}
	if idx.entry_cnt == 0 {
		return TraceSeekResult{
			found: false
			index: -1
		}
	}
	lo := idx.lower_bound_checkpoint(target_time_ns)
	if lo == 0 {
		ev := idx.entry_at(0)!
		return TraceSeekResult{
			found: true
			index: 0
			entry: ev
		}
	}
	// Because cp[lo - 1].time_ns < target_time_ns, the first entry >= target_time_ns
	// MUST lie inside chunk (lo - 1) or at entry 0 of chunk lo.
	k := lo - 1
	start_idx := k * idx.cp_interval
	rem := idx.entry_cnt - start_idx
	chunk_entries := if rem < idx.cp_interval { rem } else { idx.cp_interval }
	mut pos := idx.stream_off + idx.cp_byte_offset(k)
	chunk_end := idx.chunk_end_pos(k)
	has_next_cp := k + 1 < idx.cp_count
	next_cp_time := if has_next_cp { idx.cp_time_ns_raw(k + 1) } else { u64(0) }
	mut cur_time := idx.cp_time_ns_raw(k)
	mut cur_actor := u32(0)
	mut cur_code := u32(0)
	for rel in 0 .. chunk_entries {
		step := decode_v2_step(idx.frame_payload, pos, chunk_end, start_idx + rel, rel == 0,
			cur_time, cur_actor, cur_code, idx.max_payload, has_next_cp, next_cp_time)!
		pos = step.next_pos
		cur_time = step.next_time
		cur_actor = step.next_act
		cur_code = step.next_code
		if cur_time >= target_time_ns {
			if rel == chunk_entries - 1 && pos != chunk_end {
				return errors.new_literal(err_invalid_trace, .corrupt, 'trace v2 chunk byte boundary mismatch')
			}
			return TraceSeekResult{
				found: true
				index: start_idx + rel
				entry: step.entry
			}
		}
	}
	if pos != chunk_end {
		return errors.new_literal(err_invalid_trace, .corrupt, 'trace v2 chunk byte boundary mismatch')
	}
	if lo < idx.cp_count {
		entry_idx := lo * idx.cp_interval
		ev := idx.entry_at(entry_idx)!
		return TraceSeekResult{
			found: true
			index: entry_idx
			entry: ev
		}
	}
	return TraceSeekResult{
		found: false
		index: -1
	}
}

fn (idx &TraceV2Index) make_cursor_at(start_index int) !TraceV2Cursor {
	if start_index == idx.entry_cnt {
		return TraceV2Cursor{
			idx:         *idx
			initialized: true
			cur_index:   idx.entry_cnt
			stream_pos:  idx.stream_off + idx.stream_len
			chunk_idx:   idx.cp_count
			chunk_end:   idx.stream_off + idx.stream_len
		}
	}
	k := start_index / idx.cp_interval
	chunk_start_idx := k * idx.cp_interval
	rel_skip := start_index - chunk_start_idx
	mut pos := idx.stream_off + idx.cp_byte_offset(k)
	chunk_end := idx.chunk_end_pos(k)
	has_next_cp := k + 1 < idx.cp_count
	next_cp_time := if has_next_cp { idx.cp_time_ns_raw(k + 1) } else { u64(0) }
	mut cur_time := idx.cp_time_ns_raw(k)
	mut cur_actor := u32(0)
	mut cur_code := u32(0)
	for rel in 0 .. rel_skip {
		step := decode_v2_step(idx.frame_payload, pos, chunk_end, chunk_start_idx + rel,
			rel == 0, cur_time, cur_actor, cur_code, idx.max_payload, has_next_cp,
			next_cp_time)!
		pos = step.next_pos
		cur_time = step.next_time
		cur_actor = step.next_act
		cur_code = step.next_code
	}
	return TraceV2Cursor{
		idx:         *idx
		initialized: true
		cur_index:   start_index
		stream_pos:  pos
		chunk_idx:   k
		chunk_end:   chunk_end
		cur_time:    cur_time
		cur_actor:   cur_actor
		cur_code:    cur_code
		at_chunk_0:  rel_skip == 0
	}
}

// cursor_at_index constructs a TraceV2Cursor positioned at start_index.
// Rejects start_index < 0 or start_index >= entry_count() with err_out_of_bounds.
pub fn (idx &TraceV2Index) cursor_at_index(start_index int) !TraceV2Cursor {
	if !idx.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized trace v2 index')
	}
	if start_index < 0 || start_index >= idx.entry_cnt {
		return errors.new_literal(err_out_of_bounds, .invalid_input, 'trace cursor start_index out of bounds')
	}
	return idx.make_cursor_at(start_index)
}

// cursor_at_time_ns constructs a TraceV2Cursor positioned at the first entry with
// time_ns >= target_time_ns (or at EOF if no such entry exists).
pub fn (idx &TraceV2Index) cursor_at_time_ns(target_time_ns u64) !TraceV2Cursor {
	if !idx.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized trace v2 index')
	}
	res := idx.seek_time_ns(target_time_ns)!
	if !res.found {
		return idx.make_cursor_at(idx.entry_cnt)
	}
	return idx.make_cursor_at(res.index)
}

// next decodes and returns the next entry from c, advancing seamlessly across checkpoint
// boundaries. Returns TraceSeekResult{ found: false, index: -1 } at EOF.
pub fn (mut c TraceV2Cursor) next() !TraceSeekResult {
	if !c.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized trace v2 cursor')
	}
	if c.cur_index >= c.idx.entry_cnt {
		return TraceSeekResult{
			found: false
			index: -1
		}
	}
	k := c.chunk_idx
	has_next_cp := k + 1 < c.idx.cp_count
	next_cp_time := if has_next_cp { c.idx.cp_time_ns_raw(k + 1) } else { u64(0) }
	step := decode_v2_step(c.idx.frame_payload, c.stream_pos, c.chunk_end, c.cur_index,
		c.at_chunk_0, c.cur_time, c.cur_actor, c.cur_code, c.idx.max_payload, has_next_cp,
		next_cp_time)!
	out_idx := c.cur_index
	next_idx := c.cur_index + 1
	is_last_in_chunk := next_idx == c.idx.entry_cnt || (next_idx % c.idx.cp_interval) == 0
	if is_last_in_chunk && step.next_pos != c.chunk_end {
		return errors.new_literal(err_invalid_trace, .corrupt, 'trace v2 chunk byte boundary mismatch')
	}
	c.cur_index = next_idx
	if next_idx < c.idx.entry_cnt && is_last_in_chunk {
		next_k := k + 1
		c.chunk_idx = next_k
		c.stream_pos = c.idx.stream_off + c.idx.cp_byte_offset(next_k)
		c.chunk_end = c.idx.chunk_end_pos(next_k)
		c.cur_time = c.idx.cp_time_ns_raw(next_k)
		c.cur_actor = 0
		c.cur_code = 0
		c.at_chunk_0 = true
	} else {
		c.stream_pos = step.next_pos
		c.cur_time = step.next_time
		c.cur_actor = step.next_act
		c.cur_code = step.next_code
		c.at_chunk_0 = false
	}
	return TraceSeekResult{
		found: true
		index: out_idx
		entry: step.entry
	}
}

// position returns the current 0-based entry index of c.
pub fn (c &TraceV2Cursor) position() int {
	return c.cur_index
}

// remaining returns the number of unread entries remaining in c.
pub fn (c &TraceV2Cursor) remaining() int {
	if !c.initialized {
		return 0
	}
	n := c.idx.entry_cnt - c.cur_index
	return if n > 0 { n } else { 0 }
}
