// Module simulation provides deterministic virtual time (VirtualClock),
// declared-point fault injection (FaultInjector), CRC32C/SHA-256 binary trace
// recording and replay (Trace), bounded in-memory network and disk adapters
// (SimNet, SimDisk), and the Sim systems simulation harness.
// Layer 0: zero real OS disk/network I/O and zero hidden threads.
module simulation

import base.clock
import base.context as bctx
import base.errors
import memory
import time

// version matches v.mod.
pub const version = '0.2.0'

// Local stable error codes for module simulation (240000..240999).
pub const err_invalid_config = 240001
pub const err_uninitialized = 240002
pub const err_negative_advance = 240003
pub const err_past_timestamp = 240004
pub const err_overflow = 240005
pub const err_limit_exceeded = 240006
pub const err_fault_injected = 240007
pub const err_unknown_fault_point = 240008
pub const err_invalid_fault = 240009
pub const err_invalid_trace = 240010
pub const err_replay_divergence = 240011
pub const err_invariant_violated = 240012
pub const err_liveness_timeout = 240013
pub const err_network_partitioned = 240014
pub const err_disk_io_fault = 240015
pub const err_out_of_bounds = 240016
pub const err_canceled = 240017
pub const err_deadline_exceeded = 240018
pub const err_invalid_context = 240019
pub const err_buffer_too_small = 240020
pub const err_not_found = 240021
pub const err_closed = 240022
pub const err_adapter_disabled = 240023
pub const err_wall_skew_forbidden = 240024
pub const err_reentrant_call = 240025

// WallSkewPolicy controls whether simulated civil wall-clock jumps are allowed.
// Monotonic virtual time NEVER moves backwards under any policy.
// Zero value .unset fails closed with err_invalid_config.
pub enum WallSkewPolicy {
	unset
	forbid_wall_jumps
	allow_wall_jumps
}

// VirtualClockConfig configures initial civil/monotonic readings, per-step ceiling,
// and wall-clock skew policy for VirtualClock.
pub struct VirtualClockConfig {
pub:
	initial_wall     clock.Timestamp
	initial_mono_ns  u64
	max_advance_ns   u64
	wall_skew_policy WallSkewPolicy
}

fn is_civil_year_in_bounds(utc_sec i64, offset_minutes int) bool {
	off_s := i64(offset_minutes) * 60
	if (off_s > 0 && utc_sec > max_i64 - off_s) || (off_s < 0 && utc_sec < min_i64 - off_s) {
		return false
	}
	local_sec := utc_sec + off_s
	return local_sec >= -62167219200 && local_sec <= 253402300799
}

// validate verifies that c has a valid civil initial_wall (local year 0000..9999),
// 0 < max_advance_ns <= max_i64, and an explicit non-unset wall_skew_policy.
pub fn (c VirtualClockConfig) validate() ! {
	if !c.initial_wall.is_valid() || c.max_advance_ns == 0 || c.max_advance_ns > u64(max_i64)
		|| c.wall_skew_policy == .unset {
		return errors.new_literal(err_invalid_config, .invalid_input, 'invalid virtual clock config')
	}
	if !is_civil_year_in_bounds(c.initial_wall.unix_seconds(), c.initial_wall.offset_minutes()) {
		return errors.new_literal(err_invalid_config, .invalid_input, 'initial_wall civil year out of 0000..9999')
	}
}

// VirtualClock is a deterministic virtual clock wrapping base.clock.ManualClock.
// Monotonic time never moves backwards; exports bctx.MonotonicClockRef for
// base.context deadlines and tasks.schedule.WheelScheduler.
// Single owner; call destroy() idempotently under -gc none AFTER all derived
// contexts and schedulers referencing monotonic_source() have been destroyed.
pub struct VirtualClock {
	cfg         VirtualClockConfig
	initialized bool
mut:
	inner     clock.ManualClock
	adv_count u64
}

// new_virtual_clock constructs a validated VirtualClock backed by base.clock.ManualClock.
pub fn new_virtual_clock(cfg VirtualClockConfig) !VirtualClock {
	cfg.validate()!
	inner := clock.new_manual_clock(cfg.initial_wall, cfg.initial_mono_ns)!
	return VirtualClock{
		cfg:         cfg
		initialized: true
		inner:       inner
		adv_count:   0
	}
}

// is_initialized reports whether c was constructed by new_virtual_clock and not destroyed.
pub fn (c &VirtualClock) is_initialized() bool {
	return c.initialized
}

// now_ns returns the current monotonic virtual time in nanoseconds (0 if uninitialized).
pub fn (c &VirtualClock) now_ns() u64 {
	if !c.initialized {
		return 0
	}
	return c.inner.monotonic_now_ns()
}

// wall_now returns the current virtual civil Timestamp, failing with err_uninitialized if uninitialized.
pub fn (c &VirtualClock) wall_now() !clock.Timestamp {
	if !c.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized virtual clock')
	}
	return c.inner.now()
}

// monotonic_now returns the current virtual monotonic Instant bound to c.domain_id().
pub fn (c &VirtualClock) monotonic_now() !clock.Instant {
	if !c.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized virtual clock')
	}
	return c.inner.monotonic_now()
}

// monotonic_source returns a borrowed zero-allocation bctx.MonotonicClockRef bound to c.
// Lifetime contract: c MUST outlive every Context/WheelScheduler referencing this source.
pub fn (c &VirtualClock) monotonic_source() !bctx.MonotonicClockRef {
	if !c.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized virtual clock')
	}
	return c.inner.monotonic_source()
}

// domain_id returns the unique clock domain identifier (0 if uninitialized).
pub fn (c &VirtualClock) domain_id() u64 {
	if !c.initialized {
		return 0
	}
	return c.inner.domain_id()
}

// advances returns the total number of successful forward advances performed on c.
pub fn (c &VirtualClock) advances() u64 {
	return c.adv_count
}

// advance moves both monotonic and wall time forward by delta and returns the new now_ns().
// Rejects negative delta (err_negative_advance), delta > max_advance_ns (err_limit_exceeded),
// and overflow (err_overflow) atomically without mutating either clock.
pub fn (mut c VirtualClock) advance(delta time.Duration) !u64 {
	if !c.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized virtual clock')
	}
	if i64(delta) < 0 {
		return errors.new_literal(err_negative_advance, .invalid_input, 'negative virtual clock advance')
	}
	d_ns := u64(delta)
	if d_ns > c.cfg.max_advance_ns {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'virtual clock advance exceeds max_advance_ns')
	}
	now := c.inner.monotonic_now_ns()
	_ = memory.checked_add_u64(now, d_ns) or {
		errors.destroy_error(err)
		return errors.new_literal(err_overflow, .invalid_input, 'monotonic clock overflow')
	}
	w := c.inner.now()!
	add_sec := i64(delta) / 1_000_000_000
	add_nsec := int(i64(delta) % 1_000_000_000)
	mut new_nsec := w.nanoseconds() + add_nsec
	mut carry := i64(0)
	if new_nsec >= 1_000_000_000 {
		new_nsec -= 1_000_000_000
		carry = 1
	}
	if add_sec > max_i64 - carry {
		return errors.new_literal(err_overflow, .invalid_input, 'wall clock overflow')
	}
	total_add_sec := add_sec + carry
	w_sec := w.unix_seconds()
	if w_sec > max_i64 - total_add_sec {
		return errors.new_literal(err_overflow, .invalid_input, 'wall clock overflow')
	}
	new_sec := w_sec + total_add_sec
	if !is_civil_year_in_bounds(new_sec, w.offset_minutes()) {
		return errors.new_literal(err_overflow, .invalid_input, 'wall clock civil year out of 0000..9999')
	}
	c.inner.advance(delta)!
	c.adv_count++
	return c.inner.monotonic_now_ns()
}

// advance_ns moves both monotonic and wall time forward by delta_ns nanoseconds and returns now_ns().
// Rejects delta_ns > max_advance_ns (err_limit_exceeded) and overflow (err_overflow) atomically.
pub fn (mut c VirtualClock) advance_ns(delta_ns u64) !u64 {
	if !c.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized virtual clock')
	}
	if delta_ns > c.cfg.max_advance_ns {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'virtual clock advance_ns exceeds max_advance_ns')
	}
	return c.advance(time.Duration(i64(delta_ns)))
}

// advance_to_ns moves virtual time forward to target_ns and returns target_ns.
// When target_ns == now_ns(), performs a valid no-op without incrementing advances().
// Rejects target_ns < now_ns() with err_past_timestamp and jumps > max_advance_ns
// with err_limit_exceeded atomically.
pub fn (mut c VirtualClock) advance_to_ns(target_ns u64) !u64 {
	if !c.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized virtual clock')
	}
	now := c.inner.monotonic_now_ns()
	if target_ns < now {
		return errors.new_literal(err_past_timestamp, .invalid_input, 'target_ns is in the past')
	}
	if target_ns == now {
		return now
	}
	return c.advance_ns(target_ns - now)
}

// apply_wall_skew shifts civil wall time by delta_ns (positive or negative, excluding min_i64)
// without altering monotonic now_ns(). Fails closed with err_wall_skew_forbidden (.conflict)
// when wall_skew_policy != .allow_wall_jumps, and err_overflow on civil year/range overflow.
pub fn (mut c VirtualClock) apply_wall_skew(delta_ns i64) ! {
	if !c.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized virtual clock')
	}
	if c.cfg.wall_skew_policy != .allow_wall_jumps {
		return errors.new_literal(err_wall_skew_forbidden, .conflict, 'wall skew forbidden by policy')
	}
	if delta_ns == min_i64 {
		return errors.new_literal(err_overflow, .invalid_input, 'wall skew min_i64 overflow')
	}
	w := c.inner.now()!
	mut d_sec := delta_ns / 1_000_000_000
	d_nsec := int(delta_ns % 1_000_000_000)
	mut new_nsec := w.nanoseconds() + d_nsec
	if new_nsec >= 1_000_000_000 {
		new_nsec -= 1_000_000_000
		d_sec++
	} else if new_nsec < 0 {
		new_nsec += 1_000_000_000
		d_sec--
	}
	w_sec := w.unix_seconds()
	if (d_sec > 0 && w_sec > max_i64 - d_sec) || (d_sec < 0 && w_sec < min_i64 - d_sec) {
		return errors.new_literal(err_overflow, .invalid_input, 'wall skew overflow')
	}
	new_sec := w_sec + d_sec
	if !is_civil_year_in_bounds(new_sec, w.offset_minutes()) {
		return errors.new_literal(err_overflow, .invalid_input, 'wall skew civil year out of 0000..9999')
	}
	new_ts := clock.new_timestamp(new_sec, new_nsec, w.offset_minutes(), w.offset_kind(),
		w.frac_digits(), .manual)!
	c.inner.set_wall(new_ts)!
}

// destroy releases the underlying ManualClock idempotently under -gc none.
pub fn (mut c VirtualClock) destroy() {
	if c.initialized {
		c.inner.destroy()
	}
	c = VirtualClock{}
}
