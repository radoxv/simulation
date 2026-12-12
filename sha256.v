// Zero-allocation stack-only FIPS 180-4 SHA-256 hasher for deterministic
// simulation trace and receipt digests under both default GC and -gc none.
module simulation

import base.errors
import math

const sha256_k = [
	u32(0x428a2f98),
	0x71374491,
	0xb5c0fbcf,
	0xe9b5dba5,
	0x3956c25b,
	0x59f111f1,
	0x923f82a4,
	0xab1c5ed5,
	0xd807aa98,
	0x12835b01,
	0x243185be,
	0x550c7dc3,
	0x72be5d74,
	0x80deb1fe,
	0x9bdc06a7,
	0xc19bf174,
	0xe49b69c1,
	0xefbe4786,
	0x0fc19dc6,
	0x240ca1cc,
	0x2de92c6f,
	0x4a7484aa,
	0x5cb0a9dc,
	0x76f988da,
	0x983e5152,
	0xa831c66d,
	0xb00327c8,
	0xbf597fc7,
	0xc6e00bf3,
	0xd5a79147,
	0x06ca6351,
	0x14292967,
	0x27b70a85,
	0x2e1b2138,
	0x4d2c6dfc,
	0x53380d13,
	0x650a7354,
	0x766a0abb,
	0x81c2c92e,
	0x92722c85,
	0xa2bfe8a1,
	0xa81a664b,
	0xc24b8b70,
	0xc76c51a3,
	0xd192e819,
	0xd6990624,
	0xf40e3585,
	0x106aa070,
	0x19a4c116,
	0x1e376c08,
	0x2748774c,
	0x34b0bcb5,
	0x391c0cb3,
	0x4ed8aa4a,
	0x5b9cca4f,
	0x682e6ff3,
	0x748f82ee,
	0x78a5636f,
	0x84c87814,
	0x8cc70208,
	0x90befffa,
	0xa4506ceb,
	0xbef9a3f7,
	0xc67178f2,
]!

const sha256_max_bytes = (u64(1) << 61) - 1

@[inline]
fn rotr32(x u32, n u32) u32 {
	return (x >> n) | (x << (u32(32) - n))
}

fn sha256_compress(mut state [8]u32, block [64]u8) {
	mut w := [64]u32{}
	for i in 0 .. 16 {
		j := i * 4
		w[i] = (u32(block[j]) << 24) | (u32(block[j + 1]) << 16) | (u32(block[j + 2]) << 8) | u32(block[j + 3])
	}
	for i in 16 .. 64 {
		s0 := rotr32(w[i - 15], 7) ^ rotr32(w[i - 15], 18) ^ (w[i - 15] >> 3)
		s1 := rotr32(w[i - 2], 17) ^ rotr32(w[i - 2], 19) ^ (w[i - 2] >> 10)
		w[i] = w[i - 16] + s0 + w[i - 7] + s1
	}
	mut a := state[0]
	mut b := state[1]
	mut c := state[2]
	mut d := state[3]
	mut e := state[4]
	mut f := state[5]
	mut g := state[6]
	mut h := state[7]
	for i in 0 .. 64 {
		s1 := rotr32(e, 6) ^ rotr32(e, 11) ^ rotr32(e, 25)
		ch := (e & f) ^ ((~e) & g)
		temp1 := h + s1 + ch + sha256_k[i] + w[i]
		s0 := rotr32(a, 2) ^ rotr32(a, 13) ^ rotr32(a, 22)
		maj := (a & b) ^ (a & c) ^ (b & c)
		temp2 := s0 + maj
		h = g
		g = f
		f = e
		e = d + temp1
		d = c
		c = b
		b = a
		a = temp1 + temp2
	}
	state[0] += a
	state[1] += b
	state[2] += c
	state[3] += d
	state[4] += e
	state[5] += f
	state[6] += g
	state[7] += h
}

// Hasher256 is a stack-allocated incremental SHA-256 hasher (0 heap allocations).
// Internal state uses scalar words (no inline fixed-array fields) so cross-module
// callers under -gc none never trigger V 0.5.3 fixed-array escape promotion.
// Zero value is uninitialized; construct with new_hasher256().
pub struct Hasher256 {
	initialized bool
mut:
	s0          u32
	s1          u32
	s2          u32
	s3          u32
	s4          u32
	s5          u32
	s6          u32
	s7          u32
	b0          u64
	b1          u64
	b2          u64
	b3          u64
	b4          u64
	b5          u64
	b6          u64
	b7          u64
	buf_len     int
	total_bytes u64
	overflowed  bool
}

// new_hasher256 returns an initialized FIPS 180-4 SHA-256 Hasher256.
pub fn new_hasher256() Hasher256 {
	return Hasher256{
		initialized: true
		s0:          u32(0x6a09e667)
		s1:          u32(0xbb67ae85)
		s2:          u32(0x3c6ef372)
		s3:          u32(0xa54ff53a)
		s4:          u32(0x510e527f)
		s5:          u32(0x9b05688c)
		s6:          u32(0x1f83d9ab)
		s7:          u32(0x5be0cd19)
	}
}

// is_initialized reports whether h was constructed by new_hasher256.
pub fn (h &Hasher256) is_initialized() bool {
	return h.initialized
}

@[inline]
fn (mut h Hasher256) set_buf_byte(idx int, v u8) {
	shift := u64((idx & 7) * 8)
	mask := ~(u64(0xff) << shift)
	val := u64(v) << shift
	match idx >> 3 {
		0 { h.b0 = (h.b0 & mask) | val }
		1 { h.b1 = (h.b1 & mask) | val }
		2 { h.b2 = (h.b2 & mask) | val }
		3 { h.b3 = (h.b3 & mask) | val }
		4 { h.b4 = (h.b4 & mask) | val }
		5 { h.b5 = (h.b5 & mask) | val }
		6 { h.b6 = (h.b6 & mask) | val }
		else { h.b7 = (h.b7 & mask) | val }
	}
}

fn (h Hasher256) load_buf_block() [64]u8 {
	mut blk := [64]u8{}
	words := [h.b0, h.b1, h.b2, h.b3, h.b4, h.b5, h.b6, h.b7]!
	for w in 0 .. 8 {
		v := words[w]
		base := w * 8
		blk[base + 0] = u8(v & 0xff)
		blk[base + 1] = u8((v >> 8) & 0xff)
		blk[base + 2] = u8((v >> 16) & 0xff)
		blk[base + 3] = u8((v >> 24) & 0xff)
		blk[base + 4] = u8((v >> 32) & 0xff)
		blk[base + 5] = u8((v >> 40) & 0xff)
		blk[base + 6] = u8((v >> 48) & 0xff)
		blk[base + 7] = u8((v >> 56) & 0xff)
	}
	return blk
}

fn (mut h Hasher256) compress_block(blk [64]u8) {
	mut st := [h.s0, h.s1, h.s2, h.s3, h.s4, h.s5, h.s6, h.s7]!
	sha256_compress(mut st, blk)
	h.s0 = st[0]
	h.s1 = st[1]
	h.s2 = st[2]
	h.s3 = st[3]
	h.s4 = st[4]
	h.s5 = st[5]
	h.s6 = st[6]
	h.s7 = st[7]
}

@[inline]
fn (mut h Hasher256) write_byte(v u8) {
	if !h.initialized || h.overflowed {
		return
	}
	if h.total_bytes >= sha256_max_bytes {
		h.overflowed = true
		return
	}
	h.total_bytes++
	h.set_buf_byte(h.buf_len, v)
	h.buf_len++
	if h.buf_len == 64 {
		h.compress_block(h.load_buf_block())
		h.buf_len = 0
	}
}

// write absorbs data into h. No-op on uninitialized Hasher256.
pub fn (mut h Hasher256) write(data []u8) {
	if !h.initialized || h.overflowed || data.len == 0 {
		return
	}
	if u64(data.len) > sha256_max_bytes - h.total_bytes {
		h.overflowed = true
		return
	}
	h.total_bytes += u64(data.len)
	mut pos := 0
	if h.buf_len > 0 {
		need := 64 - h.buf_len
		take := if data.len < need { data.len } else { need }
		for i in 0 .. take {
			h.set_buf_byte(h.buf_len + i, data[i])
		}
		h.buf_len += take
		pos += take
		if h.buf_len == 64 {
			h.compress_block(h.load_buf_block())
			h.buf_len = 0
		}
	}
	mut blk := [64]u8{}
	for data.len - pos >= 64 {
		for i in 0 .. 64 {
			blk[i] = data[pos + i]
		}
		h.compress_block(blk)
		pos += 64
	}
	for pos < data.len {
		h.set_buf_byte(h.buf_len, data[pos])
		h.buf_len++
		pos++
	}
}

// write_u8 absorbs a single byte into h.
pub fn (mut h Hasher256) write_u8(v u8) {
	h.write_byte(v)
}

// write_u16_le absorbs v in canonical little-endian byte order.
pub fn (mut h Hasher256) write_u16_le(v u16) {
	h.write_byte(u8(v & 0xff))
	h.write_byte(u8((v >> 8) & 0xff))
}

// write_u32_le absorbs v in canonical little-endian byte order.
pub fn (mut h Hasher256) write_u32_le(v u32) {
	h.write_byte(u8(v & 0xff))
	h.write_byte(u8((v >> 8) & 0xff))
	h.write_byte(u8((v >> 16) & 0xff))
	h.write_byte(u8((v >> 24) & 0xff))
}

// write_u64_le absorbs v in canonical little-endian byte order.
pub fn (mut h Hasher256) write_u64_le(v u64) {
	h.write_byte(u8(v & 0xff))
	h.write_byte(u8((v >> 8) & 0xff))
	h.write_byte(u8((v >> 16) & 0xff))
	h.write_byte(u8((v >> 24) & 0xff))
	h.write_byte(u8((v >> 32) & 0xff))
	h.write_byte(u8((v >> 40) & 0xff))
	h.write_byte(u8((v >> 48) & 0xff))
	h.write_byte(u8((v >> 56) & 0xff))
}

// write_f64_le absorbs the IEEE 754 bit pattern of v in little-endian byte order.
pub fn (mut h Hasher256) write_f64_le(v f64) {
	h.write_u64_le(math.f64_bits(v))
}

fn (mut h Hasher256) write_raw_str(s string) {
	for i in 0 .. s.len {
		h.write_byte(s[i])
	}
}

// write_str absorbs a u32 little-endian byte length followed by the raw UTF-8 bytes of s.
pub fn (mut h Hasher256) write_str(s string) {
	h.write_u32_le(u32(s.len))
	h.write_raw_str(s)
}

fn hasher256_sum_val(h Hasher256) ![32]u8 {
	if !h.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized hasher256')
	}
	if h.overflowed || h.total_bytes > sha256_max_bytes {
		return errors.new_literal(err_overflow, .invalid_input, 'sha256 message length overflow')
	}
	mut st := [h.s0, h.s1, h.s2, h.s3, h.s4, h.s5, h.s6, h.s7]!
	mut blk := h.load_buf_block()
	mut blen := h.buf_len
	blk[blen] = 0x80
	blen++
	for i in blen .. 64 {
		blk[i] = 0
	}
	if blen > 56 {
		sha256_compress(mut st, blk)
		for i in 0 .. 64 {
			blk[i] = 0
		}
	}
	bit_len := h.total_bytes * 8
	blk[56] = u8((bit_len >> 56) & 0xff)
	blk[57] = u8((bit_len >> 48) & 0xff)
	blk[58] = u8((bit_len >> 40) & 0xff)
	blk[59] = u8((bit_len >> 32) & 0xff)
	blk[60] = u8((bit_len >> 24) & 0xff)
	blk[61] = u8((bit_len >> 16) & 0xff)
	blk[62] = u8((bit_len >> 8) & 0xff)
	blk[63] = u8(bit_len & 0xff)
	sha256_compress(mut st, blk)
	mut out := [32]u8{}
	for i in 0 .. 8 {
		w := st[i]
		j := i * 4
		out[j] = u8((w >> 24) & 0xff)
		out[j + 1] = u8((w >> 16) & 0xff)
		out[j + 2] = u8((w >> 8) & 0xff)
		out[j + 3] = u8(w & 0xff)
	}
	return out
}

// sum computes and returns the 32-byte SHA-256 digest without mutating h.
// Fails closed with err_uninitialized on zero value or err_overflow if absorbed bytes
// exceeded SHA-256's 2^61 - 1 byte limit.
pub fn (h Hasher256) sum() ![32]u8 {
	return hasher256_sum_val(h)
}

// sha256_bytes computes the FIPS 180-4 SHA-256 digest of data in one pass (0 heap allocations).
pub fn sha256_bytes(data []u8) [32]u8 {
	mut h := new_hasher256()
	h.write(data)
	return hasher256_sum_val(h) or {
		errors.destroy_error(err)
		return [32]u8{}
	}
}

// digest_hex_into formats digest as 64 lowercase hexadecimal ASCII bytes into dst[0..64].
// Fails closed with err_buffer_too_small if dst.len < 64 without mutating dst.
pub fn digest_hex_into(digest [32]u8, mut dst []u8) !int {
	if dst.len < 64 {
		return errors.new_literal(err_buffer_too_small, .invalid_input, 'hex destination smaller than 64 bytes')
	}
	hex_chars := '0123456789abcdef'
	for i in 0 .. 32 {
		b := digest[i]
		dst[i * 2] = hex_chars[b >> 4]
		dst[i * 2 + 1] = hex_chars[b & 0x0f]
	}
	return 64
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
