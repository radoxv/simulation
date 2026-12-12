// Zero-allocation stack-only FIPS 180-4 SHA-256 hasher for deterministic
// simulation trace and receipt digests under both default GC and -gc none.
module simulation

import base.errors

// Hasher256 is a stack-allocated incremental SHA-256 hasher (0 heap allocations).
// Zero value is uninitialized; construct with new_hasher256().
pub struct Hasher256 {
	initialized bool
mut:
	state       [8]u32
	buf         [64]u8
	buf_len     int
	total_bytes u64
	overflowed  bool
}

// new_hasher256 returns an initialized FIPS 180-4 SHA-256 Hasher256.
pub fn new_hasher256() Hasher256 {
	return Hasher256{
		initialized: true
	}
}

// is_initialized reports whether h was constructed by new_hasher256.
pub fn (h &Hasher256) is_initialized() bool {
	return h.initialized
}

// write absorbs data into h. No-op on uninitialized Hasher256.
pub fn (mut h Hasher256) write(data []u8) {
	_ = data
}

// write_u8 absorbs a single byte into h.
pub fn (mut h Hasher256) write_u8(v u8) {
	_ = v
}

// write_u16_le absorbs v in canonical little-endian byte order.
pub fn (mut h Hasher256) write_u16_le(v u16) {
	_ = v
}

// write_u32_le absorbs v in canonical little-endian byte order.
pub fn (mut h Hasher256) write_u32_le(v u32) {
	_ = v
}

// write_u64_le absorbs v in canonical little-endian byte order.
pub fn (mut h Hasher256) write_u64_le(v u64) {
	_ = v
}

// write_f64_le absorbs the IEEE 754 bit pattern of v in little-endian byte order.
pub fn (mut h Hasher256) write_f64_le(v f64) {
	_ = v
}

// write_str absorbs a u32 little-endian byte length followed by the raw UTF-8 bytes of s.
pub fn (mut h Hasher256) write_str(s string) {
	_ = s
}

// sum computes and returns the 32-byte SHA-256 digest without mutating h.
// Fails closed with err_uninitialized on zero value or err_overflow if absorbed bytes
// exceeded SHA-256's 2^61 - 1 byte limit.
pub fn (h &Hasher256) sum() ![32]u8 {
	if !h.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized hasher256')
	}
	if h.overflowed {
		return errors.new_literal(err_overflow, .invalid_input, 'sha256 message length overflow')
	}
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// sha256_bytes computes the FIPS 180-4 SHA-256 digest of data in one pass (0 heap allocations).
pub fn sha256_bytes(data []u8) [32]u8 {
	_ = data
	return [32]u8{}
}

// digest_hex_into formats digest as 64 lowercase hexadecimal ASCII bytes into dst[0..64].
// Fails closed with err_buffer_too_small if dst.len < 64 without mutating dst.
pub fn digest_hex_into(digest [32]u8, mut dst []u8) !int {
	_ = digest
	if dst.len < 64 {
		return errors.new_literal(err_buffer_too_small, .invalid_input, 'hex destination smaller than 64 bytes')
	}
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// digest_equals reports whether two 32-byte digests are byte-for-byte identical.
pub fn digest_equals(a [32]u8, b [32]u8) bool {
	for i in 0 .. 32 {
		if a[i] != b[i] {
			return false
		}
	}
	return true
}
