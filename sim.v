// Top-level deterministic systems simulation harness coordinating VirtualClock,
// split seeded RNG streams, declared-point FaultInjector, Trace, SimNet, and SimDisk.
module simulation

import base.clock
import base.context as bctx
import base.errors
import codec
import kernels.random
import memory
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
		if c.max_trace_payload_bytes < 16 {
			return errors.new_literal(err_invalid_config, .invalid_input, 'enabled SimNet requires max_trace_payload_bytes >= 16')
		}
		c.net.validate()!
	}
	if c.disk_mode == .enabled {
		if c.max_trace_payload_bytes < 8 {
			return errors.new_literal(err_invalid_config, .invalid_input, 'enabled SimDisk requires max_trace_payload_bytes >= 8')
		}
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

struct SimRngs {
mut:
	domain random.Rng
	fault  random.Rng
	net    random.Rng
	disk   random.Rng
}

// Sim is a single-owner deterministic systems simulation harness owning VirtualClock,
// split RNG streams, FaultInjector, Trace, and optional SimNet/SimDisk adapters.
// Call destroy() idempotently under -gc none.
pub struct Sim {
	seed_val       u64
	rng_algo       random.Algorithm
	max_advance_ns u64
	initialized    bool
mut:
	vclock           VirtualClock
	rngs             &SimRngs = unsafe { nil }
	faults           FaultInjector
	trace            Trace
	net              SimNet
	disk             SimDisk
	has_net_v        bool
	has_dsk_v        bool
	running          bool
	destroy_pending  bool
	run_max_time_ns  u64
	run_has_deadline bool
	run_deadline_ns  u64
}

// new_sim constructs a deterministic Sim harness with independently split RNG streams.
pub fn new_sim(cfg SimConfig) !Sim {
	cfg.validate()!
	mut base_rng := random.seeded(random.seed_from_u64(cfg.seed), cfg.rng_algorithm)!
	domain_rng := base_rng.split()!
	fault_rng := base_rng.split()!
	net_rng := base_rng.split()!
	disk_rng := base_rng.split()!
	mut ok := false
	mut vclock := VirtualClock{}
	mut faults := FaultInjector{}
	mut trace := Trace{}
	mut net := SimNet{}
	mut disk := SimDisk{}
	mut rngs := &SimRngs{
		domain: domain_rng
		fault:  fault_rng
		net:    net_rng
		disk:   disk_rng
	}
	defer {
		if !ok {
			disk.destroy()
			net.destroy()
			trace.destroy()
			faults.destroy()
			vclock.destroy()
			unsafe {
				free(rngs)
			}
		}
	}
	vclock = new_virtual_clock(cfg.clock)!
	faults = new_fault_injector(cfg.faults)!
	trace = new_trace(TraceConfig{
		build_tag:         cfg.build_tag
		seed:              cfg.seed
		rng_algorithm:     cfg.rng_algorithm
		checksum:          cfg.trace_checksum
		max_entries:       cfg.max_trace_entries
		max_payload_bytes: cfg.max_trace_payload_bytes
		max_tag_bytes:     cfg.max_tag_bytes
	})!
	has_net_v := cfg.net_mode == .enabled
	if has_net_v {
		net = new_sim_net(cfg.net)!
	}
	has_dsk_v := cfg.disk_mode == .enabled
	if has_dsk_v {
		disk = new_sim_disk(cfg.disk)!
	}
	ok = true
	return Sim{
		seed_val:       cfg.seed
		rng_algo:       cfg.rng_algorithm
		max_advance_ns: cfg.clock.max_advance_ns
		initialized:    true
		vclock:         vclock
		rngs:           rngs
		faults:         faults
		trace:          trace
		net:            net
		disk:           disk
		has_net_v:      has_net_v
		has_dsk_v:      has_dsk_v
	}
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
	if !s.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized sim')
	}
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
	if !s.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized sim')
	}
	return s.vclock.monotonic_source()
}

fn (s &Sim) preflight_clock_trace(target_ns u64) ! {
	if !s.trace.is_initialized() {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized sim trace')
	}
	if s.trace.len() > 0 && target_ns < s.trace.last_time_ns() {
		return errors.new_literal(err_past_timestamp, .invalid_input, 'trace timestamp moves backwards')
	}
	if s.trace.len() >= s.trace.cap() {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'sim trace entries capacity exceeded')
	}
}

fn (s &Sim) check_run_clock_bounds(target_ns u64) ! {
	if !s.running {
		return
	}
	if s.run_has_deadline && target_ns >= s.run_deadline_ns {
		return errors.new_literal(err_deadline_exceeded, .timeout, 'simulation context deadline exceeded')
	}
	if target_ns > s.run_max_time_ns {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'clock advance exceeds max_virtual_time_ns')
	}
}

// advance_clock advances s's VirtualClock by delta and records a .clock_advance trace entry.
// Transactionally preflights active Sim.run bounds and trace capacity before mutating the clock.
pub fn (mut s Sim) advance_clock(delta time.Duration) !u64 {
	if !s.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized sim')
	}
	if i64(delta) < 0 {
		return errors.new_literal(err_negative_advance, .invalid_input, 'negative clock advance')
	}
	d_ns := u64(delta)
	if d_ns > s.max_advance_ns {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'advance_clock exceeds max_advance_ns')
	}
	target := memory.checked_add_u64(s.vclock.now_ns(), d_ns) or {
		errors.destroy_error(err)
		return errors.new_literal(err_overflow, .invalid_input, 'monotonic clock overflow')
	}
	s.check_run_clock_bounds(target)!
	s.preflight_clock_trace(target)!
	now := s.vclock.advance(delta)!
	empty_p := []u8{}
	_ = s.trace.record(now, .clock_advance, 0, 0, empty_p)!
	return now
}

// advance_clock_ns advances s's VirtualClock by delta_ns and records a .clock_advance trace entry.
pub fn (mut s Sim) advance_clock_ns(delta_ns u64) !u64 {
	if !s.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized sim')
	}
	if delta_ns > s.max_advance_ns {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'advance_clock_ns exceeds max_advance_ns')
	}
	return s.advance_clock(time.Duration(i64(delta_ns)))
}

// advance_clock_to_ns advances s's VirtualClock to target_ns and records a .clock_advance entry.
pub fn (mut s Sim) advance_clock_to_ns(target_ns u64) !u64 {
	if !s.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized sim')
	}
	cur := s.vclock.now_ns()
	if target_ns < cur {
		return errors.new_literal(err_past_timestamp, .invalid_input, 'target_ns is in the past')
	}
	if target_ns == cur {
		return cur
	}
	s.check_run_clock_bounds(target_ns)!
	s.preflight_clock_trace(target_ns)!
	now := s.vclock.advance_to_ns(target_ns)!
	empty_p := []u8{}
	_ = s.trace.record(now, .clock_advance, 0, 0, empty_p)!
	return now
}

// apply_wall_skew shifts civil wall time by delta_ns without affecting monotonic now_ns().
// Fails closed with err_wall_skew_forbidden under .forbid_wall_jumps.
pub fn (mut s Sim) apply_wall_skew(delta_ns i64) ! {
	if !s.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized sim')
	}
	s.vclock.apply_wall_skew(delta_ns)!
}

// declare_fault_point registers a custom fault point tag in s's FaultInjector.
pub fn (mut s Sim) declare_fault_point(tag string) ! {
	if !s.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized sim')
	}
	s.faults.declare_point(tag)!
}

// inject_fault installs a validated FaultRule in s's FaultInjector.
pub fn (mut s Sim) inject_fault(rule FaultRule) ! {
	if !s.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized sim')
	}
	s.faults.inject(rule)!
}

// remove_fault removes a FaultRule by rule_id from s's FaultInjector.
pub fn (mut s Sim) remove_fault(rule_id u32) ! {
	if !s.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized sim')
	}
	s.faults.remove(rule_id)!
}

// clear_faults removes all active FaultRules from s's FaultInjector.
pub fn (mut s Sim) clear_faults() {
	if !s.initialized {
		return
	}
	s.faults.clear()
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
	if !s.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized sim')
	}
	now := s.vclock.now_ns()
	saved_frng := s.rngs.fault
	s.faults.begin_tx()
	decision := s.faults.evaluate(point, tag, now, mut s.rngs.fault) or {
		s.rngs.fault = saved_frng
		s.faults.rollback_tx()
		return err
	}
	if decision.triggered {
		// Preflight trace capacity BEFORE applying wall skew so a full trace never leaves wall time skewed.
		s.preflight_clock_trace(now) or {
			s.rngs.fault = saved_frng
			s.faults.rollback_tx()
			return err
		}
		if point == .clock_wall_skew && decision.kind == .wall_skew {
			s.vclock.apply_wall_skew(decision.skew_ns) or {
				s.rngs.fault = saved_frng
				s.faults.rollback_tx()
				return err
			}
		}
		empty_p := []u8{}
		_ = s.trace.record(now, .fault_triggered, decision.rule_id, u32(decision.kind),
			empty_p) or {
			s.rngs.fault = saved_frng
			s.faults.rollback_tx()
			return err
		}
	}
	return decision
}

// record_nondet_input records external nondeterministic input bytes in s's Trace for replay.
pub fn (mut s Sim) record_nondet_input(actor_id u32, code u32, payload []u8) !u64 {
	if !s.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized sim')
	}
	return s.trace.record(s.vclock.now_ns(), .nondet_input, actor_id, code, payload)
}

// next_random_u64 draws a deterministic u64 from s's domain RNG stream.
pub fn (mut s Sim) next_random_u64() !u64 {
	if !s.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized sim')
	}
	return s.rngs.domain.next_u64()
}

// next_random_f64_unit draws a deterministic f64 in [0, 1) from s's domain RNG stream.
pub fn (mut s Sim) next_random_f64_unit() !f64 {
	if !s.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized sim')
	}
	return s.rngs.domain.next_f64_unit()
}

// net_partition symmetrically partitions distinct nodes a and b on s's SimNet.
// Fails with err_adapter_disabled if SimNet is disabled, or err_uninitialized if s is zero.
pub fn (mut s Sim) net_partition(a u32, b u32) ! {
	if !s.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized sim')
	}
	if !s.has_net_v {
		return errors.new_literal(err_adapter_disabled, .unavailable, 'sim net adapter is disabled')
	}
	s.net.partition(a, b)!
}

// net_heal symmetrically heals distinct nodes a and b on s's SimNet.
pub fn (mut s Sim) net_heal(a u32, b u32) ! {
	if !s.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized sim')
	}
	if !s.has_net_v {
		return errors.new_literal(err_adapter_disabled, .unavailable, 'sim net adapter is disabled')
	}
	s.net.heal(a, b)!
}

// net_heal_all clears all active network partitions on s's SimNet (no-op if disabled).
pub fn (mut s Sim) net_heal_all() {
	if !s.has_net() {
		return
	}
	s.net.heal_all()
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
	if !s.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized sim')
	}
	if !s.has_net_v {
		return errors.new_literal(err_adapter_disabled, .unavailable, 'sim net adapter is disabled')
	}
	return s.net.send(src, dst, s.vclock.now_ns(), payload, mut s.rngs.net, mut s.rngs.fault,
		mut s.faults, mut s.trace)
}

// net_try_deliver delivers the next due packet from s's SimNet at s.now_ns().
pub fn (mut s Sim) net_try_deliver() !(NetPacket, NetDeliverStatus) {
	if !s.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized sim')
	}
	if !s.has_net_v {
		return errors.new_literal(err_adapter_disabled, .unavailable, 'sim net adapter is disabled')
	}
	return s.net.try_deliver(s.vclock.now_ns(), mut s.rngs.net, mut s.rngs.fault, mut s.faults,
		mut s.trace)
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
	if !s.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized sim')
	}
	if !s.has_dsk_v {
		return errors.new_literal(err_adapter_disabled, .unavailable, 'sim disk adapter is disabled')
	}
	return s.disk.write_sector(sector, data, s.vclock.now_ns(), mut s.rngs.fault, mut s.faults,
		mut s.trace)
}

// disk_read_sector_into reads sector bytes into dst from s's SimDisk.
pub fn (mut s Sim) disk_read_sector_into(sector u32, mut dst []u8) !int {
	if !s.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized sim')
	}
	if !s.has_dsk_v {
		return errors.new_literal(err_adapter_disabled, .unavailable, 'sim disk adapter is disabled')
	}
	return s.disk.read_sector_into(sector, s.vclock.now_ns(), mut dst, mut s.rngs.fault,
		mut s.faults, mut s.trace)
}

// disk_fsync commits pending dirty sectors on s's SimDisk.
pub fn (mut s Sim) disk_fsync() !u64 {
	if !s.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized sim')
	}
	if !s.has_dsk_v {
		return errors.new_literal(err_adapter_disabled, .unavailable, 'sim disk adapter is disabled')
	}
	return s.disk.fsync(s.vclock.now_ns(), mut s.rngs.fault, mut s.faults, mut s.trace)
}

// disk_simulate_crash simulates power loss on s's SimDisk using s's disk RNG stream.
pub fn (mut s Sim) disk_simulate_crash() !DiskCrashReport {
	if !s.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized sim')
	}
	if !s.has_dsk_v {
		return errors.new_literal(err_adapter_disabled, .unavailable, 'sim disk adapter is disabled')
	}
	return s.disk.simulate_crash(s.vclock.now_ns(), mut s.rngs.disk, mut s.trace)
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
	if !s.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized sim')
	}
	return s.trace.digest()
}

// encoded_trace_size_bytes returns the exact framed byte length required by encode_trace_into.
pub fn (s &Sim) encoded_trace_size_bytes() !int {
	if !s.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized sim')
	}
	return s.trace.encoded_size_bytes()
}

// encode_trace_into serializes s's Trace into caller-provided dst.
pub fn (s &Sim) encode_trace_into(mut dst []u8) !int {
	if !s.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized sim')
	}
	return s.trace.encode_into(mut dst)
}

// replay_verify compares expected against s's recorded Trace under policy.
pub fn (s &Sim) replay_verify(expected &Trace, policy ReplayMatchPolicy) !ReplayReport {
	if !s.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized sim')
	}
	return expected.verify_replay(&s.trace, policy)
}

// run executes bounded simulation steps while checking ctx before each step, optional
// safety_fn after every step (including a .stop_reached step, wrapping violations as
// err_invariant_violated), and optional liveness_fn before max_steps / max_virtual_time_ns
// (returning err_liveness_timeout if unmet under .require_before_end, including after .stop_reached).
// Rejects nil step_fn, nil safety_fn/liveness_fn when active, or re-entrant run() calls (err_reentrant_call).
pub fn (mut s Sim) run(mut ctx bctx.Context, opts SimRunOptions, step_fn SimStepFn, safety_fn SafetyInvariantFn, liveness_fn LivenessPredicateFn, user_data voidptr) !SimRunReport {
	if !s.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized sim')
	}
	if s.running || s.destroy_pending {
		return errors.new_literal(err_reentrant_call, .conflict, 're-entrant Sim.run call')
	}
	opts.validate()!
	if opts.step_advance_ns > s.max_advance_ns {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'step_advance_ns exceeds clock.max_advance_ns')
	}
	if step_fn == unsafe { nil } {
		return errors.new_literal(err_invalid_config, .invalid_input, 'step_fn must not be nil')
	}
	if opts.safety_policy == .check_every_step && safety_fn == unsafe { nil } {
		return errors.new_literal(err_invalid_config, .invalid_input, 'safety_fn must not be nil under check_every_step')
	}
	if opts.liveness_policy == .require_before_end && liveness_fn == unsafe { nil } {
		return errors.new_literal(err_invalid_config, .invalid_input, 'liveness_fn must not be nil under require_before_end')
	}
	if !ctx.is_initialized() {
		return errors.new_literal(err_invalid_context, .invalid_input, 'uninitialized simulation context')
	}
	same_clock_domain := ctx.clock_source().domain_id() == s.vclock.domain_id()
	s.running = true
	s.run_max_time_ns = opts.max_virtual_time_ns
	if same_clock_domain {
		if dl := ctx.deadline_ns() {
			s.run_has_deadline = true
			s.run_deadline_ns = dl
		}
	}
	defer {
		s.running = false
		s.run_max_time_ns = 0
		s.run_has_deadline = false
		s.run_deadline_ns = 0
		if s.destroy_pending {
			s.destroy()
		}
	}
	mut steps := u64(0)
	mut stopped_early := false
	for steps < opts.max_steps {
		ctx.check() or {
			code := errors.code_of(err)
			errors.destroy_error(err)
			if code == bctx.err_canceled {
				return errors.new_literal(err_canceled, .canceled, 'simulation context canceled')
			}
			if code == bctx.err_deadline_exceeded {
				return errors.new_literal(err_deadline_exceeded, .timeout, 'simulation context deadline exceeded')
			}
			return errors.new_literal(err_invalid_context, .invalid_input, 'invalid simulation context')
		}
		if s.now_ns() >= opts.max_virtual_time_ns {
			break
		}
		if opts.step_advance_ns > 0 {
			next_t := memory.checked_add_u64(s.now_ns(), opts.step_advance_ns) or {
				errors.destroy_error(err)
				return errors.new_literal(err_overflow, .invalid_input, 'step_advance_ns overflows virtual time')
			}
			if next_t > opts.max_virtual_time_ns {
				break
			}
			if same_clock_domain {
				if dl := ctx.deadline_ns() {
					if next_t >= dl {
						return errors.new_literal(err_deadline_exceeded, .timeout, 'simulation context deadline exceeded')
					}
				}
			}
			s.advance_clock_ns(opts.step_advance_ns)!
		}
		ctrl := step_fn(mut s, steps, user_data)!
		steps++
		if ctrl == .unset {
			return errors.new_literal(err_invalid_config, .invalid_input, 'step_fn returned unset StepControl')
		}
		if opts.safety_policy == .check_every_step {
			safety_fn(&s, user_data) or {
				errors.destroy_error(err)
				return errors.new_literal(err_invariant_violated, .conflict, 'simulation safety invariant violated')
			}
		}
		if ctrl == .stop_reached || s.destroy_pending {
			stopped_early = true
			break
		}
	}
	mut liveness_sat := true
	if opts.liveness_policy == .require_before_end {
		liveness_sat = liveness_fn(&s, user_data)
		if !liveness_sat {
			return errors.new_literal(err_liveness_timeout, .timeout, 'simulation liveness predicate not satisfied before end')
		}
	} else if liveness_fn != unsafe { nil } {
		liveness_sat = liveness_fn(&s, user_data)
	}
	tdigest := s.trace.digest()!
	return SimRunReport{
		steps_executed:     steps
		final_time_ns:      s.now_ns()
		faults_triggered:   s.faults.total_activations()
		trace_entries:      s.trace.len()
		liveness_satisfied: liveness_sat
		stopped_early:      stopped_early
		trace_digest:       tdigest
	}
}

// destroy releases all owned adapters, trace, faults, and clock idempotently under -gc none.
pub fn (mut s Sim) destroy() {
	if s.running {
		s.destroy_pending = true
		return
	}
	if s.initialized {
		if s.has_dsk_v {
			s.disk.destroy()
		}
		if s.has_net_v {
			s.net.destroy()
		}
		s.trace.destroy()
		s.faults.destroy()
		s.vclock.destroy()
		if s.rngs != unsafe { nil } {
			unsafe {
				free(s.rngs)
			}
		}
	}
	s = Sim{}
}
