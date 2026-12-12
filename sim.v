// Top-level deterministic systems simulation harness coordinating VirtualClock,
// split seeded RNG streams, declared-point FaultInjector, Trace, SimNet, and SimDisk.
module simulation

import base.clock
import base.context as bctx
import base.errors
import codec
import kernels.random
import time

// AdapterMode explicitly enables or disables an optional simulated adapter in Sim.
// Zero value .unset fails closed with err_invalid_config.
pub enum AdapterMode {
	unset
	disabled
	enabled
}

// SafetyPolicy controls safety invariant evaluation during Sim.run.
// Zero value .unset fails closed with err_invalid_config.
pub enum SafetyPolicy {
	unset
	none
	check_every_step
}

// LivenessPolicy controls liveness predicate enforcement during Sim.run.
// Zero value .unset fails closed with err_invalid_config.
pub enum LivenessPolicy {
	unset
	none
	require_before_end
}

// StepControl is returned by SimStepFn to continue or gracefully halt Sim.run.
// Zero value .unset fails closed with err_invalid_config.
pub enum StepControl {
	unset
	continue_sim
	stop_reached
}

// SimConfig configures the deterministic Sim harness as a single source of truth for
// build_tag, seed, rng_algorithm, clock, fault injector, trace bounds, and adapters.
pub struct SimConfig {
pub:
	build_tag               string
	seed                    u64
	rng_algorithm           random.Algorithm
	clock                   VirtualClockConfig
	faults                  FaultInjectorConfig
	trace_checksum          codec.ChecksumPolicy
	max_trace_entries       int
	max_trace_payload_bytes int
	max_tag_bytes           int
	net_mode                AdapterMode
	net                     NetConfig
	disk_mode               AdapterMode
	disk                    DiskConfig
}

// validate checks every policy, bound, sub-config, and enabled adapter config without mutating c.
pub fn (c SimConfig) validate() ! {
	if c.rng_algorithm == .unset || c.trace_checksum == .unset || c.net_mode == .unset
		|| c.disk_mode == .unset {
		return errors.new_literal(err_invalid_config, .invalid_input, 'unset policy in sim config')
	}
	c.clock.validate()!
	c.faults.validate()!
	trace_cfg := TraceConfig{
		build_tag:         c.build_tag
		seed:              c.seed
		rng_algorithm:     c.rng_algorithm
		checksum:          c.trace_checksum
		max_entries:       c.max_trace_entries
		max_payload_bytes: c.max_trace_payload_bytes
		max_tag_bytes:     c.max_tag_bytes
	}
	trace_cfg.validate()!
	if c.net_mode == .enabled {
		c.net.validate()!
	}
	if c.disk_mode == .enabled {
		c.disk.validate()!
	}
}

// SimRunOptions configures per-run bounded execution limits and safety/liveness policies for Sim.run.
// step_advance_ns == 0 leaves clock advancement to step_fn; step_advance_ns > 0 advances
// VirtualClock by step_advance_ns before each step (must be <= clock.max_advance_ns).
// max_virtual_time_ns is an absolute monotonic ceiling; reaching it halts cleanly when
// liveness_policy == .none or liveness is already satisfied.
pub struct SimRunOptions {
pub:
	max_steps           u64
	max_virtual_time_ns u64
	step_advance_ns     u64
	safety_policy       SafetyPolicy
	liveness_policy     LivenessPolicy
}

// validate verifies positive step/time bounds and explicit safety/liveness policies.
pub fn (o SimRunOptions) validate() ! {
	if o.max_steps == 0 || o.max_virtual_time_ns == 0 || o.safety_policy == .unset
		|| o.liveness_policy == .unset {
		return errors.new_literal(err_invalid_config, .invalid_input, 'invalid sim run options')
	}
}

// SimRunReport summarizes the deterministic outcome of Sim.run.
pub struct SimRunReport {
pub:
	steps_executed     u64
	final_time_ns      u64
	faults_triggered   u64
	trace_entries      int
	liveness_satisfied bool
	stopped_early      bool
	trace_digest       [32]u8
}

// SimStepFn executes one scenario step against sim. user_data is always last.
pub type SimStepFn = fn (mut Sim, u64, voidptr) !StepControl

// SafetyInvariantFn checks a safety invariant after each step. Return an error on violation.
pub type SafetyInvariantFn = fn (&Sim, voidptr) !

// LivenessPredicateFn reports whether the desired liveness goal has been reached.
pub type LivenessPredicateFn = fn (&Sim, voidptr) bool

// Sim is a single-owner deterministic systems simulation harness owning VirtualClock,
// split RNG streams, FaultInjector, Trace, and optional SimNet/SimDisk adapters.
// Call destroy() idempotently under -gc none.
pub struct Sim {
	seed_val       u64
	rng_algo       random.Algorithm
	max_advance_ns u64
	initialized    bool
mut:
	vclock          VirtualClock
	domain_rng      random.Rng
	fault_rng       random.Rng
	net_rng         random.Rng
	disk_rng        random.Rng
	faults          FaultInjector
	trace           Trace
	net             SimNet
	disk            SimDisk
	has_net_v       bool
	has_dsk_v       bool
	running         bool
	destroy_pending bool
}

// new_sim constructs a deterministic Sim harness with independently split RNG streams.
pub fn new_sim(cfg SimConfig) !Sim {
	cfg.validate()!
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// is_initialized reports whether s was constructed by new_sim and not destroyed.
pub fn (s &Sim) is_initialized() bool {
	return s.initialized
}

// now_ns returns the current virtual monotonic timestamp in nanoseconds.
pub fn (s &Sim) now_ns() u64 {
	return s.vclock.now_ns()
}

// wall_now returns the current virtual civil Timestamp from s's VirtualClock.
pub fn (s &Sim) wall_now() !clock.Timestamp {
	return s.vclock.wall_now()
}

// has_net reports whether SimNet is enabled in s.
pub fn (s &Sim) has_net() bool {
	return s.initialized && s.has_net_v
}

// has_disk reports whether SimDisk is enabled in s.
pub fn (s &Sim) has_disk() bool {
	return s.initialized && s.has_dsk_v
}

// clock_monotonic_source returns a borrowed bctx.MonotonicClockRef bound to s's VirtualClock.
// Lifetime contract: s MUST outlive every Context/WheelScheduler referencing this source.
pub fn (s &Sim) clock_monotonic_source() !bctx.MonotonicClockRef {
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// advance_clock advances s's VirtualClock by delta and records a .clock_advance trace entry.
// Transactionally preflights trace capacity before mutating the clock.
pub fn (mut s Sim) advance_clock(delta time.Duration) !u64 {
	_ = delta
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// advance_clock_ns advances s's VirtualClock by delta_ns and records a .clock_advance trace entry.
pub fn (mut s Sim) advance_clock_ns(delta_ns u64) !u64 {
	_ = delta_ns
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// advance_clock_to_ns advances s's VirtualClock to target_ns and records a .clock_advance entry.
pub fn (mut s Sim) advance_clock_to_ns(target_ns u64) !u64 {
	_ = target_ns
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// apply_wall_skew shifts civil wall time by delta_ns without affecting monotonic now_ns().
// Fails closed with err_wall_skew_forbidden under .forbid_wall_jumps.
pub fn (mut s Sim) apply_wall_skew(delta_ns i64) ! {
	_ = delta_ns
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// declare_fault_point registers a custom fault point tag in s's FaultInjector.
pub fn (mut s Sim) declare_fault_point(tag string) ! {
	_ = tag
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// inject_fault installs a validated FaultRule in s's FaultInjector.
pub fn (mut s Sim) inject_fault(rule FaultRule) ! {
	_ = rule
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// remove_fault removes a FaultRule by rule_id from s's FaultInjector.
pub fn (mut s Sim) remove_fault(rule_id u32) ! {
	_ = rule_id
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// clear_faults removes all active FaultRules from s's FaultInjector.
pub fn (mut s Sim) clear_faults() {
}

// fault_rule_count returns the number of installed FaultRules in s.
pub fn (s &Sim) fault_rule_count() int {
	return s.faults.rule_count()
}

// fault_activations returns the cumulative number of triggered fault activations in s.
pub fn (s &Sim) fault_activations() u64 {
	return s.faults.total_activations()
}

// evaluate_fault evaluates a declared fault point using s's fault RNG stream and records
// a .fault_triggered trace entry when triggered. For .clock_wall_skew/.wall_skew, applies
// the wall skew to s's VirtualClock when policy allows.
pub fn (mut s Sim) evaluate_fault(point FaultPoint, tag string) !FaultDecision {
	_ = point
	_ = tag
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// record_nondet_input records external nondeterministic input bytes in s's Trace for replay.
pub fn (mut s Sim) record_nondet_input(actor_id u32, code u32, payload []u8) !u64 {
	_ = actor_id
	_ = code
	_ = payload
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// next_random_u64 draws a deterministic u64 from s's domain RNG stream.
pub fn (mut s Sim) next_random_u64() !u64 {
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// next_random_f64_unit draws a deterministic f64 in [0, 1) from s's domain RNG stream.
pub fn (mut s Sim) next_random_f64_unit() !f64 {
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// net_partition symmetrically partitions distinct nodes a and b on s's SimNet.
// Fails with err_adapter_disabled if SimNet is disabled, or err_uninitialized if s is zero.
pub fn (mut s Sim) net_partition(a u32, b u32) ! {
	_ = a
	_ = b
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// net_heal symmetrically heals distinct nodes a and b on s's SimNet.
pub fn (mut s Sim) net_heal(a u32, b u32) ! {
	_ = a
	_ = b
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// net_heal_all clears all active network partitions on s's SimNet (no-op if disabled).
pub fn (mut s Sim) net_heal_all() {
}

// net_is_partitioned reports whether nodes a and b are partitioned (false if disabled).
pub fn (s &Sim) net_is_partitioned(a u32, b u32) bool {
	if !s.has_net() {
		return false
	}
	return s.net.is_partitioned(a, b)
}

// net_send enqueues a packet from src to dst through s's SimNet.
pub fn (mut s Sim) net_send(src u32, dst u32, payload []u8) !NetSendOutcome {
	_ = src
	_ = dst
	_ = payload
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// net_try_deliver delivers the next due packet from s's SimNet at s.now_ns().
pub fn (mut s Sim) net_try_deliver() !(NetPacket, NetDeliverStatus) {
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// net_in_flight returns the current queued packet count on s's SimNet (0 if disabled).
pub fn (s &Sim) net_in_flight() int {
	if !s.has_net() {
		return 0
	}
	return s.net.in_flight()
}

// net_next_delivery_ns returns the earliest scheduled delivery time on s's SimNet, or none.
pub fn (s &Sim) net_next_delivery_ns() ?u64 {
	if !s.has_net() {
		return none
	}
	return s.net.next_delivery_ns()
}

// net_stats returns cumulative SimNet counters (zero if disabled).
pub fn (s &Sim) net_stats() NetStats {
	if !s.has_net() {
		return NetStats{}
	}
	return s.net.stats()
}

// disk_write_sector stages a sector write on s's SimDisk.
// Fails with err_adapter_disabled if SimDisk is disabled, or err_uninitialized if s is zero.
pub fn (mut s Sim) disk_write_sector(sector u32, data []u8) !int {
	_ = sector
	_ = data
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// disk_read_sector_into reads sector bytes into dst from s's SimDisk.
pub fn (mut s Sim) disk_read_sector_into(sector u32, mut dst []u8) !int {
	_ = sector
	_ = dst
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// disk_fsync commits pending dirty sectors on s's SimDisk.
pub fn (mut s Sim) disk_fsync() !u64 {
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// disk_simulate_crash simulates power loss on s's SimDisk using s's disk RNG stream.
pub fn (mut s Sim) disk_simulate_crash() !DiskCrashReport {
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// disk_dirty_count returns the count of dirty sectors on s's SimDisk (0 if disabled).
pub fn (s &Sim) disk_dirty_count() int {
	if !s.has_disk() {
		return 0
	}
	return s.disk.dirty_count()
}

// disk_durable_digest returns the SHA-256 digest of s's SimDisk durable image.
pub fn (s &Sim) disk_durable_digest() ![32]u8 {
	if !s.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized sim')
	}
	if !s.has_dsk_v {
		return errors.new_literal(err_adapter_disabled, .unavailable, 'sim disk adapter is disabled')
	}
	return s.disk.durable_digest()
}

// disk_stats returns cumulative SimDisk counters (zero if disabled).
pub fn (s &Sim) disk_stats() DiskStats {
	if !s.has_disk() {
		return DiskStats{}
	}
	return s.disk.stats()
}

// trace_len returns the number of entries recorded in s's Trace.
pub fn (s &Sim) trace_len() int {
	return s.trace.len()
}

// trace_at returns a borrowed TraceEntryView at index from s's Trace.
pub fn (s &Sim) trace_at(index int) !TraceEntryView {
	return s.trace.at(index)
}

// trace_view returns a read-only borrowed reference to s's Trace for replay comparison.
// Lifetime contract: valid only while s is alive and unmutated.
pub fn (s &Sim) trace_view() &Trace {
	return &s.trace
}

// trace_replay_cursor creates a TraceReplayCursor bound to s's recorded Trace.
pub fn (s &Sim) trace_replay_cursor() !TraceReplayCursor {
	return s.trace.replay_cursor()
}

// trace_digest returns the canonical 32-byte SHA-256 digest of s's Trace.
pub fn (s &Sim) trace_digest() ![32]u8 {
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// encoded_trace_size_bytes returns the exact framed byte length required by encode_trace_into.
pub fn (s &Sim) encoded_trace_size_bytes() !int {
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// encode_trace_into serializes s's Trace into caller-provided dst.
pub fn (s &Sim) encode_trace_into(mut dst []u8) !int {
	_ = dst
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// replay_verify compares expected against s's recorded Trace under policy.
pub fn (s &Sim) replay_verify(expected &Trace, policy ReplayMatchPolicy) !ReplayReport {
	_ = expected
	_ = policy
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// run executes bounded simulation steps while checking ctx before each step, optional
// safety_fn after every step (including a .stop_reached step, wrapping violations as
// err_invariant_violated), and optional liveness_fn before max_steps / max_virtual_time_ns
// (returning err_liveness_timeout if unmet under .require_before_end, including after .stop_reached).
// Rejects nil step_fn, nil safety_fn/liveness_fn when active, or re-entrant run() calls (err_reentrant_call).
pub fn (mut s Sim) run(mut ctx bctx.Context, opts SimRunOptions, step_fn SimStepFn, safety_fn SafetyInvariantFn, liveness_fn LivenessPredicateFn, user_data voidptr) !SimRunReport {
	_ = ctx
	opts.validate()!
	_ = step_fn
	_ = safety_fn
	_ = liveness_fn
	_ = user_data
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// destroy releases all owned adapters, trace, faults, and clock idempotently under -gc none.
pub fn (mut s Sim) destroy() {
	s = Sim{}
}
