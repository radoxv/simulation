// Deterministic fault injection strictly confined to explicitly declared fault points.
module simulation

import base.errors
import kernels.random
import math
import memory

// FaultPoint identifies a declared fault injection site.
// Zero value .unset fails closed with err_invalid_fault.
pub enum FaultPoint {
	unset
	network_send
	network_deliver
	disk_read
	disk_write
	disk_fsync
	scheduler_step
	clock_wall_skew
	custom
}

// FaultKind classifies the injected failure mode at a declared FaultPoint.
// Zero value .unset fails closed with err_invalid_fault.
pub enum FaultKind {
	unset
	fail_error
	drop
	delay
	duplicate
	partial_write
	corrupt_byte
	wall_skew
}

// FaultSchedule determines when an active FaultRule fires during evaluate().
// Zero value .unset fails closed with err_invalid_fault.
pub enum FaultSchedule {
	unset
	always
	probabilistic
	nth_hit
	window_ns
}

// FaultRule specifies a single bounded, deterministic fault rule attached to a declared point.
pub struct FaultRule {
pub:
	rule_id         u32
	point           FaultPoint
	point_tag       string
	kind            FaultKind
	schedule        FaultSchedule
	probability     f64
	trigger_hit     u64
	start_ns        u64
	end_ns          u64
	delay_ns        u64
	partial_bytes   int
	skew_ns         i64
	max_activations u64
}

// validate checks rule_id, built-in vs custom point_tag discipline, declared (point, kind)
// compatibility, schedule parameters, finite probability in (0, 1], and positive max_activations.
pub fn (r FaultRule) validate() ! {
	if r.rule_id == 0 || r.point == .unset || r.kind == .unset || r.schedule == .unset
		|| r.max_activations == 0 {
		return errors.new_literal(err_invalid_fault, .invalid_input, 'invalid fault rule')
	}
	if r.point == .custom {
		if r.point_tag == '' {
			return errors.new_literal(err_invalid_fault, .invalid_input, 'custom fault rule requires non-empty point_tag')
		}
	} else if r.point_tag != '' {
		return errors.new_literal(err_invalid_fault, .invalid_input, 'built-in fault point requires empty point_tag')
	}
	compatible := match r.point {
		.network_send { r.kind in [.fail_error, .drop, .delay, .duplicate, .corrupt_byte] }
		.network_deliver { r.kind in [.fail_error, .drop, .delay, .corrupt_byte] }
		.disk_read { r.kind in [.fail_error, .corrupt_byte] }
		.disk_write { r.kind in [.fail_error, .partial_write, .corrupt_byte] }
		.disk_fsync { r.kind == .fail_error }
		.scheduler_step { r.kind in [.fail_error, .delay] }
		.clock_wall_skew { r.kind == .wall_skew }
		.custom { true }
		.unset { false }
	}
	if !compatible {
		return errors.new_literal(err_invalid_fault, .invalid_input, 'incompatible fault point and kind')
	}
	if math.is_nan(r.probability) || math.is_inf(r.probability, 0) {
		return errors.new_literal(err_invalid_fault, .invalid_input, 'non-finite fault probability')
	}
	match r.schedule {
		.always {
			if r.probability != 0.0 {
				return errors.new_literal(err_invalid_fault, .invalid_input, 'probability must be 0 for .always schedule')
			}
		}
		.probabilistic {
			if r.probability <= 0.0 || r.probability > 1.0 {
				return errors.new_literal(err_invalid_fault, .invalid_input, 'probabilistic fault requires probability in (0, 1]')
			}
		}
		.nth_hit {
			if r.trigger_hit == 0 {
				return errors.new_literal(err_invalid_fault, .invalid_input, 'nth_hit requires trigger_hit >= 1')
			}
		}
		.window_ns {
			if r.start_ns >= r.end_ns {
				return errors.new_literal(err_invalid_fault, .invalid_input, 'window_ns requires start_ns < end_ns')
			}
		}
		.unset {
			return errors.new_literal(err_invalid_fault, .invalid_input, 'unset fault schedule')
		}
	}
	if r.kind == .delay && r.delay_ns == 0 {
		return errors.new_literal(err_invalid_fault, .invalid_input, 'delay fault requires delay_ns > 0')
	}
	if r.kind == .partial_write && r.partial_bytes <= 0 {
		return errors.new_literal(err_invalid_fault, .invalid_input, 'partial_write fault requires partial_bytes > 0')
	}
	if r.kind == .wall_skew && (r.skew_ns == 0 || r.skew_ns == min_i64) {
		return errors.new_literal(err_invalid_fault, .invalid_input, 'wall_skew fault requires non-zero skew_ns != min_i64')
	}
}

// FaultInjectorConfig configures capacity bounds for FaultInjector.
pub struct FaultInjectorConfig {
pub:
	max_rules         int
	max_custom_points int
	max_tag_bytes     int
}

// validate verifies positive max_rules, non-negative max_custom_points, positive max_tag_bytes,
// and representable pre-allocated array bounds.
pub fn (c FaultInjectorConfig) validate() ! {
	if c.max_rules <= 0 || c.max_custom_points < 0 || c.max_tag_bytes <= 0 {
		return errors.new_literal(err_invalid_config, .invalid_input, 'invalid fault injector config')
	}
	if !memory.check_array_metadata_cap(c.max_rules, u64(sizeof(StoredFaultRule)))
		|| !memory.check_array_metadata_cap(c.max_custom_points, u64(sizeof(string))) {
		return errors.new_literal(err_invalid_config, .invalid_input, 'fault injector capacity exceeds array bounds')
	}
}

// FaultDecision reports the outcome of evaluating a declared FaultPoint.
pub struct FaultDecision {
pub:
	triggered     bool
	rule_id       u32
	point         FaultPoint
	kind          FaultKind
	delay_ns      u64
	partial_bytes int
	skew_ns       i64
}

struct StoredFaultRule {
mut:
	rule_id         u32
	point           FaultPoint
	tag             string
	kind            FaultKind
	schedule        FaultSchedule
	probability     f64
	trigger_hit     u64
	start_ns        u64
	end_ns          u64
	delay_ns        u64
	partial_bytes   int
	skew_ns         i64
	max_activations u64
	hits            u64
	activations     u64
}

// FaultInjector manages declared fault points and bounded deterministic FaultRules.
// Single owner; call destroy() idempotently under -gc none.
pub struct FaultInjector {
	cfg         FaultInjectorConfig
	initialized bool
mut:
	custom_points []string
	rules         []StoredFaultRule
	total_acts    u64
	tx_total_acts u64
	tx_count      int
	tx_hits       []u64
	tx_acts       []u64
}

// new_fault_injector constructs a bounded FaultInjector after validating cfg.
pub fn new_fault_injector(cfg FaultInjectorConfig) !FaultInjector {
	cfg.validate()!
	return FaultInjector{
		cfg:           cfg
		initialized:   true
		custom_points: []string{cap: cfg.max_custom_points}
		rules:         []StoredFaultRule{cap: cfg.max_rules}
		total_acts:    0
		tx_hits:       []u64{len: cfg.max_rules}
		tx_acts:       []u64{len: cfg.max_rules}
	}
}

// is_initialized reports whether f was constructed by new_fault_injector and not destroyed.
pub fn (f &FaultInjector) is_initialized() bool {
	return f.initialized
}

// declare_point registers a custom fault point tag (non-empty, <= max_tag_bytes).
// Duplicate declarations are idempotent; exceeding max_custom_points fails atomically.
pub fn (mut f FaultInjector) declare_point(tag string) ! {
	if !f.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized fault injector')
	}
	if tag == '' {
		return errors.new_literal(err_invalid_fault, .invalid_input, 'custom fault point tag must not be empty')
	}
	if tag.len > f.cfg.max_tag_bytes {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'custom fault point tag exceeds max_tag_bytes')
	}
	for p in f.custom_points {
		if p == tag {
			return
		}
	}
	if f.custom_points.len >= f.cfg.max_custom_points {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'custom fault points capacity exceeded')
	}
	f.custom_points << tag.clone()
}

// has_point reports whether (point, tag) is a valid declared fault point in f.
pub fn (f &FaultInjector) has_point(point FaultPoint, tag string) bool {
	if !f.initialized || point == .unset {
		return false
	}
	if point != .custom {
		return tag == ''
	}
	if tag == '' {
		return false
	}
	for p in f.custom_points {
		if p == tag {
			return true
		}
	}
	return false
}

// inject validates and installs rule into f.
// Rejects undeclared .custom tags (err_unknown_fault_point), incompatible point/kind
// (err_invalid_fault), duplicate rule_id, or full table (err_limit_exceeded) atomically.
pub fn (mut f FaultInjector) inject(rule FaultRule) ! {
	if !f.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized fault injector')
	}
	rule.validate()!
	if rule.point == .custom && rule.point_tag.len > f.cfg.max_tag_bytes {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'fault rule point_tag exceeds max_tag_bytes')
	}
	if !f.has_point(rule.point, rule.point_tag) {
		return errors.new_literal(err_unknown_fault_point, .invalid_input, 'unknown fault point')
	}
	for r in f.rules {
		if r.rule_id == rule.rule_id {
			return errors.new_literal(err_invalid_fault, .invalid_input, 'duplicate fault rule_id')
		}
	}
	if f.rules.len >= f.cfg.max_rules {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'fault rules capacity exceeded')
	}
	owned_tag := if rule.point_tag.len > 0 { rule.point_tag.clone() } else { '' }
	f.rules << StoredFaultRule{
		rule_id:         rule.rule_id
		point:           rule.point
		tag:             owned_tag
		kind:            rule.kind
		schedule:        rule.schedule
		probability:     rule.probability
		trigger_hit:     rule.trigger_hit
		start_ns:        rule.start_ns
		end_ns:          rule.end_ns
		delay_ns:        rule.delay_ns
		partial_bytes:   rule.partial_bytes
		skew_ns:         rule.skew_ns
		max_activations: rule.max_activations
		hits:            0
		activations:     0
	}
}

// remove deletes the rule matching rule_id, or fails with err_not_found atomically.
pub fn (mut f FaultInjector) remove(rule_id u32) ! {
	if !f.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized fault injector')
	}
	mut idx := -1
	for i in 0 .. f.rules.len {
		if f.rules[i].rule_id == rule_id {
			idx = i
			break
		}
	}
	if idx < 0 {
		return errors.new_literal(err_not_found, .not_found, 'fault rule not found')
	}
	unsafe {
		if f.rules[idx].tag.len > 0 {
			f.rules[idx].tag.free()
		}
	}
	for i := idx; i + 1 < f.rules.len; i++ {
		f.rules[i] = f.rules[i + 1]
	}
	f.rules.trim(f.rules.len - 1)
}

// clear removes all installed rules while retaining declared custom points and capacity.
pub fn (mut f FaultInjector) clear() {
	if !f.initialized {
		return
	}
	for i in 0 .. f.rules.len {
		unsafe {
			if f.rules[i].tag.len > 0 {
				f.rules[i].tag.free()
			}
		}
	}
	f.rules.clear()
}

// evaluate checks rules matching (point, tag) at virtual timestamp now_ns using seeded rng.
// Fails closed with err_unknown_fault_point if (point, tag) is not declared.
pub fn (mut f FaultInjector) evaluate(point FaultPoint, tag string, now_ns u64, mut rng random.Rng) !FaultDecision {
	if !f.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized fault injector')
	}
	if !f.has_point(point, tag) {
		return errors.new_literal(err_unknown_fault_point, .invalid_input, 'unknown fault point')
	}
	if !rng.is_valid() {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized rng for fault evaluation')
	}
	for i in 0 .. f.rules.len {
		if f.rules[i].point != point || f.rules[i].tag != tag {
			continue
		}
		if f.rules[i].activations >= f.rules[i].max_activations {
			continue
		}
		if f.rules[i].hits == max_u64 {
			continue
		}
		next_hits := f.rules[i].hits + 1
		mut fired := false
		match f.rules[i].schedule {
			.always {
				fired = true
			}
			.nth_hit {
				fired = next_hits == f.rules[i].trigger_hit
			}
			.window_ns {
				fired = f.rules[i].start_ns <= now_ns && now_ns < f.rules[i].end_ns
			}
			.probabilistic {
				fired = rng.bernoulli(f.rules[i].probability)!
			}
			.unset {
				return errors.new_literal(err_invalid_fault, .invalid_input, 'unset fault schedule')
			}
		}
		f.rules[i].hits = next_hits
		if fired {
			f.rules[i].activations++
			f.total_acts++
			return FaultDecision{
				triggered:     true
				rule_id:       f.rules[i].rule_id
				point:         point
				kind:          f.rules[i].kind
				delay_ns:      f.rules[i].delay_ns
				partial_bytes: f.rules[i].partial_bytes
				skew_ns:       f.rules[i].skew_ns
			}
		}
	}
	return FaultDecision{
		point: point
	}
}

// rule_count returns the number of currently installed rules.
pub fn (f &FaultInjector) rule_count() int {
	return f.rules.len
}

// total_activations returns the cumulative count of triggered fault activations.
pub fn (f &FaultInjector) total_activations() u64 {
	return f.total_acts
}

fn (mut f FaultInjector) begin_tx() {
	if !f.initialized {
		return
	}
	f.tx_total_acts = f.total_acts
	f.tx_count = f.rules.len
	for i in 0 .. f.rules.len {
		f.tx_hits[i] = f.rules[i].hits
		f.tx_acts[i] = f.rules[i].activations
	}
}

fn (mut f FaultInjector) rollback_tx() {
	if !f.initialized || f.rules.len != f.tx_count {
		return
	}
	f.total_acts = f.tx_total_acts
	for i in 0 .. f.rules.len {
		f.rules[i].hits = f.tx_hits[i]
		f.rules[i].activations = f.tx_acts[i]
	}
}

// destroy frees all owned tags and rule storage idempotently under -gc none.
pub fn (mut f FaultInjector) destroy() {
	if f.initialized {
		unsafe {
			if f.custom_points.cap > 0 {
				f.custom_points.free()
			}
		}
		for i in 0 .. f.rules.len {
			unsafe {
				if f.rules[i].tag.len > 0 {
					f.rules[i].tag.free()
				}
			}
		}
		unsafe {
			if f.rules.cap > 0 {
				f.rules.free()
			}
			if f.tx_hits.cap > 0 {
				f.tx_hits.free()
			}
			if f.tx_acts.cap > 0 {
				f.tx_acts.free()
			}
		}
	}
	f = FaultInjector{}
}
