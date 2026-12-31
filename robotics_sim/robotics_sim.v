// Module robotics_sim provides provider-agnostic robotics simulation Scenarios,
// non-owning ProviderRef adapters, bounded SimulationRun execution, mandatory
// SimToRealGap disclosures, and verifiable SHA-256 / CRC32C Receipts with an
// explicit .no_safety_claim boundary.
// Layer 2: depends on simulation, simulation.engine, and allowed lower layers only.
module robotics_sim

import base.context as bctx
import base.errors
import codec
import kernels
import kernels.bytes
import kernels.numeric
import kernels.random
import kernels.units
import math
import memory
import simulation
import state

// receipt_magic identifies canonical RSMT binary receipt payloads inside codec frames.
pub const receipt_magic = [u8(`R`), `S`, `M`, `T`]!

// receipt_format_version is the current binary receipt schema version.
pub const receipt_format_version = u16(1)

// Local stable error codes for module simulation.robotics_sim (242000..242999).
pub const err_invalid_config = 242001
pub const err_uninitialized = 242002
pub const err_invalid_scenario = 242003
pub const err_invalid_provider = 242004
pub const err_invalid_gap = 242005
pub const err_limit_exceeded = 242006
pub const err_nan_or_inf = 242007
pub const err_unit_mismatch = 242008
pub const err_provider_failed = 242009
pub const err_replay_mismatch = 242010
pub const err_invalid_receipt = 242011
pub const err_canceled = 242012
pub const err_deadline_exceeded = 242013
pub const err_invalid_context = 242014
pub const err_overflow = 242015
pub const err_buffer_too_small = 242016
pub const err_closed = 242017
pub const err_stability_exceeded = 242018

// ContactModelKind explicitly declares how physical contacts are approximated.
// Zero value .unset fails closed with err_invalid_gap.
pub enum ContactModelKind {
	unset
	none_kinematic
	penalty_spring
	rigid_impulse
	external_solver
}

// ActuationModelKind explicitly declares how actuator dynamics are approximated.
// Zero value .unset fails closed with err_invalid_gap.
pub enum ActuationModelKind {
	unset
	ideal_instant
	first_order_lag
	saturated_torque
}

// SensorNoiseKind explicitly declares the simulated sensor noise model.
// Zero value .unset fails closed with err_invalid_gap.
pub enum SensorNoiseKind {
	unset
	noiseless
	gaussian_iid
	recorded_replay
}

// InputMode declares how control_inputs maps across simulation steps in ScenarioConfig.
// Zero value .unset fails closed with err_invalid_scenario.
pub enum InputMode {
	unset
	constant_per_step
	per_step_trajectory
}

// TraceCaptureMode selects whether SimulationRun retains only the final state or all step samples.
// Zero value .unset fails closed with err_invalid_config.
pub enum TraceCaptureMode {
	unset
	final_only
	full_trajectory
}

// SafetyBoundary structurally enforces that simulation receipts make no safety certification claim.
// Zero value .unset fails closed; every valid Receipt fixes .no_safety_claim.
pub enum SafetyBoundary {
	unset
	no_safety_claim
}

// SimToRealGap records mandatory explicit model approximations and unmodeled physical effects.
pub struct SimToRealGap {
pub:
	contact_model           ContactModelKind
	actuation_model         ActuationModelKind
	sensor_noise_model      SensorNoiseKind
	max_dt_s                f64
	known_unmodeled_effects string
}

fn is_valid_utf8_str(s string) bool {
	if s == '' {
		return true
	}
	s_bytes := unsafe { s.str.vbytes(s.len) }
	bytes.validate_utf8(s_bytes) or {
		errors.destroy_error(err)
		return false
	}
	return true
}

// validate verifies that all gap enums are non-unset, max_dt_s is positive finite, and
// known_unmodeled_effects is non-empty valid UTF-8 (max 512 bytes).
pub fn (g SimToRealGap) validate() ! {
	if g.contact_model == .unset || g.actuation_model == .unset || g.sensor_noise_model == .unset
		|| math.is_nan(g.max_dt_s) || math.is_inf(g.max_dt_s, 0) || g.max_dt_s <= 0.0
		|| g.known_unmodeled_effects == '' || g.known_unmodeled_effects.len > 512
		|| !is_valid_utf8_str(g.known_unmodeled_effects) {
		return errors.new_literal(err_invalid_gap, .invalid_input, 'invalid sim-to-real gap disclosure')
	}
}

// ScenarioConfig specifies a reproducible robotics simulation scenario, SI timestep,
// initial state, control trajectory, and mandatory SimToRealGap disclosure.
pub struct ScenarioConfig {
pub:
	scenario_id     string
	model_name      string
	model_version   string
	seed            u64
	rng_algorithm   random.Algorithm
	dt              units.Quantity
	step_count      u32
	initial_state   []f64
	control_dim     int
	input_mode      InputMode
	control_inputs  []f64
	sim_to_real_gap SimToRealGap
}

// validate checks UTF-8 metadata, SI time dimension on dt, finite state/control vectors,
// matching control_inputs length for input_mode, and valid sim_to_real_gap.
pub fn (c ScenarioConfig) validate() ! {
	if c.scenario_id == '' || c.scenario_id.len > 256 || !is_valid_utf8_str(c.scenario_id)
		|| c.model_name == '' || c.model_name.len > 256 || !is_valid_utf8_str(c.model_name)
		|| c.model_version == '' || c.model_version.len > 256
		|| !is_valid_utf8_str(c.model_version) || c.rng_algorithm == .unset || c.step_count == 0
		|| c.initial_state.len == 0 || c.control_dim < 0 || c.input_mode == .unset {
		return errors.new_literal(err_invalid_scenario, .invalid_input, 'invalid scenario config')
	}
	c.sim_to_real_gap.validate()!
	if !c.dt.is_valid() || !c.dt.unit().dimension().equals(units.unit_second().dimension()) {
		return errors.new_literal(err_unit_mismatch, .invalid_input, 'scenario dt must have time dimension')
	}
	dt_q := c.dt.convert(units.unit_second()) or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_scenario, .invalid_input, 'scenario dt conversion failed')
	}
	dt_s := dt_q.value()
	if math.is_nan(dt_s) || math.is_inf(dt_s, 0) || dt_s <= 0.0 || dt_s > c.sim_to_real_gap.max_dt_s {
		return errors.new_literal(err_invalid_scenario, .invalid_input, 'scenario dt must be positive finite and <= gap.max_dt_s')
	}
	if !math.is_finite(f64(c.step_count) * dt_s) {
		return errors.new_literal(err_invalid_scenario, .invalid_input, 'scenario total duration overflows f64')
	}
	for v in c.initial_state {
		if math.is_nan(v) || math.is_inf(v, 0) {
			return errors.new_literal(err_nan_or_inf, .invalid_input, 'initial_state contains NaN or Inf')
		}
	}
	for v in c.control_inputs {
		if math.is_nan(v) || math.is_inf(v, 0) {
			return errors.new_literal(err_nan_or_inf, .invalid_input, 'control_inputs contains NaN or Inf')
		}
	}
	if c.control_dim == 0 {
		if c.control_inputs.len != 0 {
			return errors.new_literal(err_invalid_scenario, .invalid_input, 'control_inputs must be empty when control_dim is 0')
		}
	} else {
		match c.input_mode {
			.constant_per_step {
				if c.control_inputs.len != c.control_dim {
					return errors.new_literal(err_invalid_scenario, .invalid_input, 'control_inputs length must equal control_dim')
				}
			}
			.per_step_trajectory {
				expected := memory.checked_mul_u64(u64(c.step_count), u64(c.control_dim)) or {
					errors.destroy_error(err)
					return errors.new_literal(err_overflow, .invalid_input, 'control trajectory size overflow')
				}
				if u64(c.control_inputs.len) != expected {
					return errors.new_literal(err_invalid_scenario, .invalid_input, 'control_inputs length mismatch for per_step_trajectory')
				}
			}
			.unset {
				return errors.new_literal(err_invalid_scenario, .invalid_input, 'unset input_mode')
			}
		}
	}
}

fn hash_gap(mut h simulation.Hasher256, g SimToRealGap) {
	h.write_u8(u8(g.contact_model))
	h.write_u8(u8(g.actuation_model))
	h.write_u8(u8(g.sensor_noise_model))
	h.write_f64_le(g.max_dt_s)
	h.write_str(g.known_unmodeled_effects)
}

struct DigestWords {
	w0 u64
	w1 u64
	w2 u64
	w3 u64
}

fn digest_to_words(d [32]u8) DigestWords {
	mut w := [4]u64{}
	for k in 0 .. 4 {
		b := k * 8
		w[k] = u64(d[b]) | (u64(d[b + 1]) << 8) | (u64(d[b + 2]) << 16) | (u64(d[b + 3]) << 24) | (u64(d[b + 4]) << 32) | (u64(d[b + 5]) << 40) | (u64(d[b + 6]) << 48) | (u64(d[b + 7]) << 56)
	}
	return DigestWords{
		w0: w[0]
		w1: w[1]
		w2: w[2]
		w3: w[3]
	}
}

fn words_to_digest(dw DigestWords) [32]u8 {
	mut out := [32]u8{}
	ws := [dw.w0, dw.w1, dw.w2, dw.w3]!
	for k in 0 .. 4 {
		v := ws[k]
		b := k * 8
		out[b + 0] = u8(v & 0xff)
		out[b + 1] = u8((v >> 8) & 0xff)
		out[b + 2] = u8((v >> 16) & 0xff)
		out[b + 3] = u8((v >> 24) & 0xff)
		out[b + 4] = u8((v >> 32) & 0xff)
		out[b + 5] = u8((v >> 40) & 0xff)
		out[b + 6] = u8((v >> 48) & 0xff)
		out[b + 7] = u8((v >> 56) & 0xff)
	}
	return out
}

fn digest_words_equal(a DigestWords, b DigestWords) bool {
	return a.w0 == b.w0 && a.w1 == b.w1 && a.w2 == b.w2 && a.w3 == b.w3
}

// Scenario is an owned, immutable-after-creation validated robotics simulation scenario.
// Single owner; call destroy() idempotently under -gc none.
pub struct Scenario {
	seed_val    u64
	rng_algo    random.Algorithm
	dt_sec      f64
	steps       u32
	ctrl_dim    int
	mode        InputMode
	digest_val  DigestWords
	initialized bool
mut:
	id_str      string
	model_str   string
	ver_str     string
	init_state  []f64
	ctrl_inputs []f64
	gap_val     SimToRealGap
}

// new_scenario validates cfg, clones owned metadata and state/control slices, and
// precomputes the canonical SHA-256 scenario digest.
pub fn new_scenario(cfg ScenarioConfig) !Scenario {
	cfg.validate()!
	dt_q := cfg.dt.convert(units.unit_second()) or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_scenario, .invalid_input, 'scenario dt conversion failed')
	}
	dt_s := dt_q.value()
	mut id_owned := cfg.scenario_id.clone()
	mut model_owned := cfg.model_name.clone()
	mut ver_owned := cfg.model_version.clone()
	mut gap_eff_owned := cfg.sim_to_real_gap.known_unmodeled_effects.clone()
	mut init_owned := []f64{len: cfg.initial_state.len, cap: cfg.initial_state.len}
	for i in 0 .. cfg.initial_state.len {
		init_owned[i] = cfg.initial_state[i]
	}
	mut ctrl_owned := []f64{len: cfg.control_inputs.len, cap: cfg.control_inputs.len}
	for i in 0 .. cfg.control_inputs.len {
		ctrl_owned[i] = cfg.control_inputs[i]
	}
	mut ok := false
	defer {
		if !ok {
			unsafe {
				if id_owned != '' {
					id_owned.free()
				}
				if model_owned != '' {
					model_owned.free()
				}
				if ver_owned != '' {
					ver_owned.free()
				}
				if gap_eff_owned != '' {
					gap_eff_owned.free()
				}
				if init_owned.cap > 0 {
					init_owned.free()
				}
				if ctrl_owned.cap > 0 {
					ctrl_owned.free()
				}
			}
		}
	}
	gap_owned := SimToRealGap{
		contact_model:           cfg.sim_to_real_gap.contact_model
		actuation_model:         cfg.sim_to_real_gap.actuation_model
		sensor_noise_model:      cfg.sim_to_real_gap.sensor_noise_model
		max_dt_s:                cfg.sim_to_real_gap.max_dt_s
		known_unmodeled_effects: gap_eff_owned
	}
	mut h := simulation.new_hasher256()
	h.write_str('RSMT-SCENARIO-V1')
	h.write_str(id_owned)
	h.write_str(model_owned)
	h.write_str(ver_owned)
	h.write_u64_le(cfg.seed)
	h.write_u8(u8(cfg.rng_algorithm))
	h.write_f64_le(dt_s)
	h.write_u32_le(cfg.step_count)
	h.write_u32_le(u32(init_owned.len))
	for v in init_owned {
		h.write_f64_le(v)
	}
	h.write_u32_le(u32(cfg.control_dim))
	h.write_u8(u8(cfg.input_mode))
	h.write_u32_le(u32(ctrl_owned.len))
	for v in ctrl_owned {
		h.write_f64_le(v)
	}
	hash_gap(mut h, gap_owned)
	digest_val := h.sum()!
	ok = true
	return Scenario{
		seed_val:    cfg.seed
		rng_algo:    cfg.rng_algorithm
		dt_sec:      dt_s
		steps:       cfg.step_count
		ctrl_dim:    cfg.control_dim
		mode:        cfg.input_mode
		digest_val:  digest_to_words(digest_val)
		initialized: true
		id_str:      id_owned
		model_str:   model_owned
		ver_str:     ver_owned
		init_state:  init_owned
		ctrl_inputs: ctrl_owned
		gap_val:     gap_owned
	}
}

// is_initialized reports whether s was constructed by new_scenario and not destroyed.
pub fn (s &Scenario) is_initialized() bool {
	return s.initialized
}

// scenario_id returns a borrowed view of the scenario identifier.
pub fn (s &Scenario) scenario_id() string {
	return s.id_str
}

// model_name returns a borrowed view of the target model name.
pub fn (s &Scenario) model_name() string {
	return s.model_str
}

// model_version returns a borrowed view of the target model version string.
pub fn (s &Scenario) model_version() string {
	return s.ver_str
}

// seed returns the scenario PRNG seed.
pub fn (s &Scenario) seed() u64 {
	return s.seed_val
}

// rng_algorithm returns the configured deterministic PRNG algorithm.
pub fn (s &Scenario) rng_algorithm() random.Algorithm {
	return s.rng_algo
}

// dt_s returns the timestep converted to SI seconds.
pub fn (s &Scenario) dt_s() f64 {
	return s.dt_sec
}

// step_count returns the configured number of simulation steps.
pub fn (s &Scenario) step_count() u32 {
	return s.steps
}

// state_dim returns the initial state vector dimension.
pub fn (s &Scenario) state_dim() int {
	return s.init_state.len
}

// control_dim returns the per-step control vector dimension.
pub fn (s &Scenario) control_dim() int {
	return s.ctrl_dim
}

// initial_state_at returns the initial state component at index, or fails with err_invalid_scenario.
pub fn (s &Scenario) initial_state_at(index int) !f64 {
	if !s.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized scenario')
	}
	if index < 0 || index >= s.init_state.len {
		return errors.new_literal(err_invalid_scenario, .invalid_input, 'initial state index out of bounds')
	}
	return s.init_state[index]
}

// copy_initial_state_into copies s's initial state vector into caller-provided dst,
// preserving immutability of s's cached SHA-256 digest.
pub fn (s &Scenario) copy_initial_state_into(mut dst []f64) !int {
	if !s.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized scenario')
	}
	if dst.len < s.init_state.len {
		return errors.new_literal(err_buffer_too_small, .invalid_input, 'destination slice too small for initial_state')
	}
	for i in 0 .. s.init_state.len {
		dst[i] = s.init_state[i]
	}
	return s.init_state.len
}

// copy_control_for_step_into copies the control vector for 0-based step_index into dst.
// Rejects step_index >= step_count() even when control_dim == 0; fails atomically if dst.len < control_dim.
pub fn (s &Scenario) copy_control_for_step_into(step_index u32, mut dst []f64) !int {
	if !s.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized scenario')
	}
	if step_index >= s.steps {
		return errors.new_literal(err_invalid_scenario, .invalid_input, 'step_index out of bounds')
	}
	if s.ctrl_dim == 0 {
		return 0
	}
	if dst.len < s.ctrl_dim {
		return errors.new_literal(err_buffer_too_small, .invalid_input, 'destination slice too small for control vector')
	}
	match s.mode {
		.constant_per_step {
			for i in 0 .. s.ctrl_dim {
				dst[i] = s.ctrl_inputs[i]
			}
		}
		.per_step_trajectory {
			base := int(step_index) * s.ctrl_dim
			for i in 0 .. s.ctrl_dim {
				dst[i] = s.ctrl_inputs[base + i]
			}
		}
		.unset {
			return errors.new_literal(err_invalid_scenario, .invalid_input, 'unset input_mode')
		}
	}
	return s.ctrl_dim
}

// gap returns a borrowed SimToRealGap disclosure from s.
pub fn (s &Scenario) gap() SimToRealGap {
	return s.gap_val
}

// digest returns the precomputed 32-byte canonical SHA-256 digest of s.
pub fn (s &Scenario) digest() ![32]u8 {
	if !s.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized scenario')
	}
	return words_to_digest(s.digest_val)
}

// destroy frees all owned strings and state/control buffers idempotently under -gc none.
pub fn (mut s Scenario) destroy() {
	if s.initialized {
		unsafe {
			if s.id_str != '' {
				s.id_str.free()
			}
			if s.model_str != '' {
				s.model_str.free()
			}
			if s.ver_str != '' {
				s.ver_str.free()
			}
			if s.gap_val.known_unmodeled_effects != '' {
				s.gap_val.known_unmodeled_effects.free()
			}
			if s.init_state.cap > 0 {
				s.init_state.free()
			}
			if s.ctrl_inputs.cap > 0 {
				s.ctrl_inputs.free()
			}
		}
	}
	s = Scenario{}
}

// ProviderInfo describes a physical/robotics simulator provider's identity, parameter
// digest, dimensions, determinism declaration, and mandatory SimToRealGap disclosure.
// Lifetime contract under -gc none: all string fields returned by ProviderInfoFn MUST be
// borrowed/static (never freshly allocated per call), because callers inspect ProviderInfo
// without freeing it.
pub struct ProviderInfo {
pub:
	provider_name          string
	provider_version       string
	provider_config_digest [32]u8
	state_dim              int
	control_dim            int
	deterministic          bool
	sim_to_real_gap        SimToRealGap
}

// validate checks UTF-8 provider metadata, positive state_dim, non-negative control_dim, and gap.
pub fn (p ProviderInfo) validate() ! {
	if p.provider_name == '' || p.provider_name.len > 256 || !is_valid_utf8_str(p.provider_name)
		|| p.provider_version == '' || p.provider_version.len > 256
		|| !is_valid_utf8_str(p.provider_version) || p.state_dim <= 0 || p.control_dim < 0 {
		return errors.new_literal(err_invalid_provider, .invalid_input, 'invalid provider info')
	}
	p.sim_to_real_gap.validate()!
}

// ProviderInfoFn returns static metadata for a simulator provider (self voidptr first).
pub type ProviderInfoFn = fn (voidptr) ProviderInfo

// ProviderResetFn resets a simulator provider to (seed, algo, initial_state) (self voidptr first).
pub type ProviderResetFn = fn (voidptr, u64, random.Algorithm, []f64) !

// ProviderStepFn advances a simulator provider one step into out_state (self voidptr first).
pub type ProviderStepFn = fn (voidptr, u32, f64, []f64, mut []f64) !

// ProviderRef is a non-owning vtable adapter for built-in or external robotics simulators.
// Lifetime contract: the backing provider pointed to by self MUST outlive run_scenario.
pub struct ProviderRef {
	self     voidptr         = unsafe { nil }
	info_fn  ProviderInfoFn  = unsafe { nil }
	reset_fn ProviderResetFn = unsafe { nil }
	step_fn  ProviderStepFn  = unsafe { nil }
}

// new_provider_ref validates callbacks and ProviderInfo before returning a ProviderRef.
pub fn new_provider_ref(self voidptr, info_fn ProviderInfoFn, reset_fn ProviderResetFn, step_fn ProviderStepFn) !ProviderRef {
	if info_fn == unsafe { nil } || reset_fn == unsafe { nil } || step_fn == unsafe { nil } {
		return errors.new_literal(err_invalid_provider, .invalid_input, 'provider callbacks must not be nil')
	}
	info := info_fn(self)
	info.validate()!
	return ProviderRef{
		self:     self
		info_fn:  info_fn
		reset_fn: reset_fn
		step_fn:  step_fn
	}
}

// is_valid reports whether p carries non-nil vtable callbacks.
pub fn (p ProviderRef) is_valid() bool {
	return p.info_fn != unsafe { nil } && p.reset_fn != unsafe { nil }
		&& p.step_fn != unsafe { nil }
}

// info queries the provider's ProviderInfo metadata.
pub fn (p ProviderRef) info() !ProviderInfo {
	if !p.is_valid() {
		return errors.new_literal(err_invalid_provider, .invalid_input, 'invalid provider ref')
	}
	return p.info_fn(p.self)
}

// RunOptions configures per-run bounds, stability ceiling, and trace retention for run_scenario.
pub struct RunOptions {
pub:
	max_steps      u32
	max_state_dim  int
	max_state_norm f64
	trace_mode     TraceCaptureMode
}

// validate verifies positive bounds, finite positive max_state_norm, and non-unset trace_mode.
pub fn (o RunOptions) validate() ! {
	if o.max_steps == 0 || o.max_state_dim <= 0 || o.trace_mode == .unset
		|| math.is_nan(o.max_state_norm) || math.is_inf(o.max_state_norm, 0)
		|| o.max_state_norm <= 0.0 {
		return errors.new_literal(err_invalid_config, .invalid_input, 'invalid robotics run options')
	}
}

// StepSampleView is a zero-allocation borrowed view of one recorded post-step trajectory sample.
// Sample 0 is the state after step 1 (at time_s = dt_s); sample k is after step k + 1.
pub struct StepSampleView {
pub:
	step_index u32
	time_s     f64
	state      []f64
}

// ReceiptView is a zero-allocation borrowed read-only view of a simulation Receipt.
// Carries BOTH scenario_gap and provider_gap disclosures plus provider_config_digest.
pub struct ReceiptView {
pub:
	scenario_id            string
	model_name             string
	model_version          string
	provider_name          string
	provider_version       string
	provider_config_digest [32]u8
	seed                   u64
	rng_algorithm          random.Algorithm
	dt_s                   f64
	steps_completed        u32
	scenario_digest        [32]u8
	trajectory_digest      [32]u8
	final_state_digest     [32]u8
	receipt_digest         [32]u8
	status                 state.ReceiptStatus
	scenario_gap           SimToRealGap
	provider_gap           SimToRealGap
	safety_claim           SafetyBoundary
}

// Receipt is an owned verifiable robotics simulation receipt with private owned storage,
// canonical SHA-256 digests, BOTH scenario and provider SimToRealGap disclosures, and
// structural .no_safety_claim boundary. Single owner; call destroy() idempotently under -gc none.
pub struct Receipt {
	seed_val        u64
	rng_algo        random.Algorithm
	dt_sec          f64
	steps_done      u32
	prov_cfg_digest DigestWords
	scen_digest     DigestWords
	traj_digest     DigestWords
	final_digest    DigestWords
	rcpt_digest     DigestWords
	status_val      state.ReceiptStatus
	safety_val      SafetyBoundary
	initialized     bool
mut:
	scen_id   string
	mdl_name  string
	mdl_ver   string
	prov_name string
	prov_ver  string
	scen_gap  SimToRealGap
	prov_gap  SimToRealGap
}

// is_initialized reports whether r is a validly constructed Receipt.
pub fn (r &Receipt) is_initialized() bool {
	return r.initialized
}

// view returns a zero-allocation borrowed ReceiptView of r.
pub fn (r &Receipt) view() ReceiptView {
	return ReceiptView{
		scenario_id:            r.scen_id
		model_name:             r.mdl_name
		model_version:          r.mdl_ver
		provider_name:          r.prov_name
		provider_version:       r.prov_ver
		provider_config_digest: words_to_digest(r.prov_cfg_digest)
		seed:                   r.seed_val
		rng_algorithm:          r.rng_algo
		dt_s:                   r.dt_sec
		steps_completed:        r.steps_done
		scenario_digest:        words_to_digest(r.scen_digest)
		trajectory_digest:      words_to_digest(r.traj_digest)
		final_state_digest:     words_to_digest(r.final_digest)
		receipt_digest:         words_to_digest(r.rcpt_digest)
		status:                 r.status_val
		scenario_gap:           r.scen_gap
		provider_gap:           r.prov_gap
		safety_claim:           r.safety_val
	}
}

// steps_completed returns the completed step count recorded in r.
pub fn (r &Receipt) steps_completed() u32 {
	return r.steps_done
}

// safety_claim returns r's SafetyBoundary (always .no_safety_claim on verified receipts).
pub fn (r &Receipt) safety_claim() SafetyBoundary {
	return r.safety_val
}

// status returns r's state.ReceiptStatus (always .succeeded on verified v1 receipts).
pub fn (r &Receipt) status() state.ReceiptStatus {
	return r.status_val
}

fn compute_receipt_digest(scen_id string, mdl_name string, mdl_ver string, prov_name string, prov_ver string, prov_cfg_digest [32]u8, seed_val u64, rng_algo random.Algorithm, dt_sec f64, steps_done u32, scen_digest [32]u8, traj_digest [32]u8, final_digest [32]u8, status_val state.ReceiptStatus, scen_gap SimToRealGap, prov_gap SimToRealGap, safety_val SafetyBoundary) ![32]u8 {
	mut h := simulation.new_hasher256()
	h.write_str('RSMT-RECEIPT-V1')
	h.write_str(scen_id)
	h.write_str(mdl_name)
	h.write_str(mdl_ver)
	h.write_str(prov_name)
	h.write_str(prov_ver)
	for b in prov_cfg_digest {
		h.write_u8(b)
	}
	h.write_u64_le(seed_val)
	h.write_u8(u8(rng_algo))
	h.write_f64_le(dt_sec)
	h.write_u32_le(steps_done)
	for b in scen_digest {
		h.write_u8(b)
	}
	for b in traj_digest {
		h.write_u8(b)
	}
	for b in final_digest {
		h.write_u8(b)
	}
	h.write_u8(u8(status_val))
	hash_gap(mut h, scen_gap)
	hash_gap(mut h, prov_gap)
	h.write_u8(u8(safety_val))
	return h.sum()!
}

fn receipt_codec_limits(max_frame u64) codec.Limits {
	return codec.Limits{
		max_frame_bytes:   max_frame
		max_nesting_depth: 4
		max_elements:      64
		max_string_bytes:  512
	}
}

fn write_len_str(mut w codec.Writer, s string) ! {
	w.write_u32(u32(s.len))!
	w.write_utf8(s)!
}

fn write_digest32(mut w codec.Writer, d [32]u8) ! {
	for b in d {
		w.write_u8(b)!
	}
}

fn write_gap(mut w codec.Writer, g SimToRealGap) ! {
	w.write_u8(u8(g.contact_model))!
	w.write_u8(u8(g.actuation_model))!
	w.write_u8(u8(g.sensor_noise_model))!
	w.write_f64(g.max_dt_s)!
	write_len_str(mut w, g.known_unmodeled_effects)!
}

fn read_digest32(mut rd codec.Reader) ![32]u8 {
	view := rd.read_bytes_view(32)!
	mut out := [32]u8{}
	for i in 0 .. 32 {
		out[i] = view[i]
	}
	return out
}

fn read_owned_str(mut rd codec.Reader, max_len int) !string {
	n_u32 := rd.read_u32()!
	if n_u32 == 0 || n_u32 > u32(max_len) {
		return errors.new_literal(err_invalid_receipt, .corrupt, 'invalid receipt string length')
	}
	sv := rd.read_utf8_view(int(n_u32))!
	return sv.clone()
}

fn decode_rng_algorithm(v u8) !random.Algorithm {
	return match v {
		u8(random.Algorithm.pcg32_v1) {
			random.Algorithm.pcg32_v1
		}
		u8(random.Algorithm.xoshiro256ss_v1) {
			random.Algorithm.xoshiro256ss_v1
		}
		else {
			errors.new_literal(err_invalid_receipt, .corrupt, 'invalid rng algorithm tag in receipt')
		}
	}
}

fn decode_receipt_status(v u8) !state.ReceiptStatus {
	return match v {
		u8(state.ReceiptStatus.pending) { state.ReceiptStatus.pending }
		u8(state.ReceiptStatus.succeeded) { state.ReceiptStatus.succeeded }
		u8(state.ReceiptStatus.failed_retryable) { state.ReceiptStatus.failed_retryable }
		u8(state.ReceiptStatus.failed_permanent) { state.ReceiptStatus.failed_permanent }
		u8(state.ReceiptStatus.uncertain) { state.ReceiptStatus.uncertain }
		else {
			errors.new_literal(err_invalid_receipt, .corrupt, 'invalid receipt status tag in receipt')
		}
	}
}

fn decode_safety_boundary(v u8) !SafetyBoundary {
	return match v {
		u8(SafetyBoundary.no_safety_claim) { SafetyBoundary.no_safety_claim }
		else {
			errors.new_literal(err_invalid_receipt, .corrupt, 'invalid safety boundary tag in receipt')
		}
	}
}

fn decode_contact_model(v u8) !ContactModelKind {
	return match v {
		u8(ContactModelKind.none_kinematic) { ContactModelKind.none_kinematic }
		u8(ContactModelKind.penalty_spring) { ContactModelKind.penalty_spring }
		u8(ContactModelKind.rigid_impulse) { ContactModelKind.rigid_impulse }
		u8(ContactModelKind.external_solver) { ContactModelKind.external_solver }
		else {
			errors.new_literal(err_invalid_receipt, .corrupt, 'invalid contact model tag in receipt')
		}
	}
}

fn decode_actuation_model(v u8) !ActuationModelKind {
	return match v {
		u8(ActuationModelKind.ideal_instant) { ActuationModelKind.ideal_instant }
		u8(ActuationModelKind.first_order_lag) { ActuationModelKind.first_order_lag }
		u8(ActuationModelKind.saturated_torque) { ActuationModelKind.saturated_torque }
		else {
			errors.new_literal(err_invalid_receipt, .corrupt, 'invalid actuation model tag in receipt')
		}
	}
}

fn decode_sensor_noise(v u8) !SensorNoiseKind {
	return match v {
		u8(SensorNoiseKind.noiseless) { SensorNoiseKind.noiseless }
		u8(SensorNoiseKind.gaussian_iid) { SensorNoiseKind.gaussian_iid }
		u8(SensorNoiseKind.recorded_replay) { SensorNoiseKind.recorded_replay }
		else {
			errors.new_literal(err_invalid_receipt, .corrupt, 'invalid sensor noise tag in receipt')
		}
	}
}

// Magic, version, string lengths, digests, seed, RNG, dt, steps, status, safety and gap fields.
const receipt_fixed_payload_bytes = 4 + 2 + 5 * 4 + 5 * 32 + 8 + 1 + 8 + 4 + 1 + 1 + 2 * (3 + 8 + 4)
const receipt_max_payload_bytes = receipt_fixed_payload_bytes + 5 * 256 + 2 * 512

fn (r &Receipt) payload_size() !int {
	if !r.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized receipt')
	}
	return receipt_fixed_payload_bytes + r.scen_id.len + r.mdl_name.len + r.mdl_ver.len +
		r.prov_name.len + r.prov_ver.len + r.scen_gap.known_unmodeled_effects.len +
		r.prov_gap.known_unmodeled_effects.len
}

// verify recomputes r's canonical SHA-256 receipt_digest and verifies status == .succeeded,
// safety_claim == .no_safety_claim, positive steps_completed, finite positive dt_s <= both
// gap max_dt_s bounds, valid UTF-8 metadata, valid scenario_gap and provider_gap disclosures,
// and exact receipt_digest match.
pub fn (r &Receipt) verify() ! {
	if !r.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized receipt')
	}
	if r.status_val != .succeeded || r.safety_val != .no_safety_claim || r.rng_algo == .unset
		|| r.steps_done == 0 || math.is_nan(r.dt_sec) || math.is_inf(r.dt_sec, 0) || r.dt_sec <= 0.0
		|| r.scen_id == '' || r.scen_id.len > 256 || !is_valid_utf8_str(r.scen_id)
		|| r.mdl_name == '' || r.mdl_name.len > 256 || !is_valid_utf8_str(r.mdl_name)
		|| r.mdl_ver == '' || r.mdl_ver.len > 256 || !is_valid_utf8_str(r.mdl_ver)
		|| r.prov_name == '' || r.prov_name.len > 256 || !is_valid_utf8_str(r.prov_name)
		|| r.prov_ver == '' || r.prov_ver.len > 256 || !is_valid_utf8_str(r.prov_ver) {
		return errors.new_literal(err_invalid_receipt, .corrupt, 'invalid receipt metadata or status')
	}
	r.scen_gap.validate() or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_receipt, .corrupt, 'invalid scenario gap in receipt')
	}
	r.prov_gap.validate() or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_receipt, .corrupt, 'invalid provider gap in receipt')
	}
	if r.dt_sec > r.scen_gap.max_dt_s || r.dt_sec > r.prov_gap.max_dt_s {
		return errors.new_literal(err_invalid_receipt, .corrupt, 'receipt dt_s exceeds declared gap max_dt_s')
	}
	if !math.is_finite(f64(r.steps_done) * r.dt_sec) {
		return errors.new_literal(err_invalid_receipt, .corrupt, 'receipt total duration overflows f64')
	}
	expected := compute_receipt_digest(r.scen_id, r.mdl_name, r.mdl_ver, r.prov_name, r.prov_ver,
		words_to_digest(r.prov_cfg_digest), r.seed_val, r.rng_algo, r.dt_sec, r.steps_done,
		words_to_digest(r.scen_digest), words_to_digest(r.traj_digest),
		words_to_digest(r.final_digest), r.status_val, r.scen_gap, r.prov_gap, r.safety_val) or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_receipt, .corrupt, 'failed to compute receipt digest')
	}
	if !digest_words_equal(digest_to_words(expected), r.rcpt_digest) {
		return errors.new_literal(err_invalid_receipt, .corrupt, 'receipt digest mismatch')
	}
}

// encoded_size_bytes returns the exact framed byte length required by encode_into under checksum.
// Requires checksum == .crc32c for v1 RSMT receipts.
pub fn (r &Receipt) encoded_size_bytes(checksum codec.ChecksumPolicy) !int {
	if checksum != .crc32c {
		return errors.new_literal(err_invalid_config, .invalid_input, 'receipt v1 requires crc32c checksum policy')
	}
	r.verify()!
	inner_len := r.payload_size()!
	return codec.frame_header_bytes + inner_len + codec.frame_checksum_bytes
}

fn (r &Receipt) write_inner_into(mut payload []u8, limits codec.Limits) ! {
	mut w := codec.new_writer_into(mut payload, .little, limits)!
	w.write_u8(receipt_magic[0])!
	w.write_u8(receipt_magic[1])!
	w.write_u8(receipt_magic[2])!
	w.write_u8(receipt_magic[3])!
	w.write_u16(receipt_format_version)!
	write_len_str(mut w, r.scen_id)!
	write_len_str(mut w, r.mdl_name)!
	write_len_str(mut w, r.mdl_ver)!
	write_len_str(mut w, r.prov_name)!
	write_len_str(mut w, r.prov_ver)!
	write_digest32(mut w, words_to_digest(r.prov_cfg_digest))!
	w.write_u64(r.seed_val)!
	w.write_u8(u8(r.rng_algo))!
	w.write_f64(r.dt_sec)!
	w.write_u32(r.steps_done)!
	write_digest32(mut w, words_to_digest(r.scen_digest))!
	write_digest32(mut w, words_to_digest(r.traj_digest))!
	write_digest32(mut w, words_to_digest(r.final_digest))!
	write_digest32(mut w, words_to_digest(r.rcpt_digest))!
	w.write_u8(u8(r.status_val))!
	w.write_u8(u8(r.safety_val))!
	write_gap(mut w, r.scen_gap)!
	write_gap(mut w, r.prov_gap)!
}

// encode_into serializes r into caller-provided dst using codec framing and checksum (.crc32c).
// Fails atomically with err_buffer_too_small if dst.len < encoded_size_bytes(checksum).
pub fn (r &Receipt) encode_into(mut dst []u8, checksum codec.ChecksumPolicy) !int {
	if checksum != .crc32c {
		return errors.new_literal(err_invalid_config, .invalid_input, 'receipt v1 requires crc32c checksum policy')
	}
	r.verify()!
	inner_len := r.payload_size()!
	total := codec.frame_header_bytes + inner_len + codec.frame_checksum_bytes
	if dst.len < total {
		return errors.new_literal(err_buffer_too_small, .invalid_input, 'destination buffer too small for encoded receipt')
	}
	// verify bounds all seven strings; the writer only borrows this stack buffer.
	mut scratch := [receipt_max_payload_bytes]u8{}
	mut payload := unsafe { voidptr(scratch).vbytes(inner_len) }
	r.write_inner_into(mut payload, receipt_codec_limits(u64(inner_len)))!
	return codec.encode_frame_into(mut dst, payload, checksum, receipt_codec_limits(u64(total)))!
}

// clone creates an independent deep-cloned Receipt owning copies of all seven strings.
pub fn (r &Receipt) clone() !Receipt {
	if !r.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized receipt')
	}
	mut scen_id := r.scen_id.clone()
	mut mdl_name := r.mdl_name.clone()
	mut mdl_ver := r.mdl_ver.clone()
	mut prov_name := r.prov_name.clone()
	mut prov_ver := r.prov_ver.clone()
	mut scen_eff := r.scen_gap.known_unmodeled_effects.clone()
	mut prov_eff := r.prov_gap.known_unmodeled_effects.clone()
	return Receipt{
		seed_val:        r.seed_val
		rng_algo:        r.rng_algo
		dt_sec:          r.dt_sec
		steps_done:      r.steps_done
		prov_cfg_digest: r.prov_cfg_digest
		scen_digest:     r.scen_digest
		traj_digest:     r.traj_digest
		final_digest:    r.final_digest
		rcpt_digest:     r.rcpt_digest
		status_val:      r.status_val
		safety_val:      r.safety_val
		initialized:     true
		scen_id:         scen_id
		mdl_name:        mdl_name
		mdl_ver:         mdl_ver
		prov_name:       prov_name
		prov_ver:        prov_ver
		scen_gap:        SimToRealGap{
			contact_model:           r.scen_gap.contact_model
			actuation_model:         r.scen_gap.actuation_model
			sensor_noise_model:      r.scen_gap.sensor_noise_model
			max_dt_s:                r.scen_gap.max_dt_s
			known_unmodeled_effects: scen_eff
		}
		prov_gap:        SimToRealGap{
			contact_model:           r.prov_gap.contact_model
			actuation_model:         r.prov_gap.actuation_model
			sensor_noise_model:      r.prov_gap.sensor_noise_model
			max_dt_s:                r.prov_gap.max_dt_s
			known_unmodeled_effects: prov_eff
		}
	}
}

// destroy frees all seven owned Receipt strings idempotently under -gc none.
pub fn (mut r Receipt) destroy() {
	unsafe {
		if r.scen_id != '' {
			r.scen_id.free()
		}
		if r.mdl_name != '' {
			r.mdl_name.free()
		}
		if r.mdl_ver != '' {
			r.mdl_ver.free()
		}
		if r.prov_name != '' {
			r.prov_name.free()
		}
		if r.prov_ver != '' {
			r.prov_ver.free()
		}
		if r.scen_gap.known_unmodeled_effects != '' {
			r.scen_gap.known_unmodeled_effects.free()
		}
		if r.prov_gap.known_unmodeled_effects != '' {
			r.prov_gap.known_unmodeled_effects.free()
		}
	}
	r = Receipt{}
}

fn decode_receipt_fields_into(mut rd codec.Reader, mut out Receipt) ! {
	m0 := rd.read_u8() or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_receipt, .corrupt, 'truncated receipt magic')
	}
	m1 := rd.read_u8() or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_receipt, .corrupt, 'truncated receipt magic')
	}
	m2 := rd.read_u8() or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_receipt, .corrupt, 'truncated receipt magic')
	}
	m3 := rd.read_u8() or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_receipt, .corrupt, 'truncated receipt magic')
	}
	if m0 != receipt_magic[0] || m1 != receipt_magic[1] || m2 != receipt_magic[2]
		|| m3 != receipt_magic[3] {
		return errors.new_literal(err_invalid_receipt, .corrupt, 'invalid receipt magic')
	}
	ver := rd.read_u16() or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_receipt, .corrupt, 'truncated receipt version')
	}
	if ver != receipt_format_version {
		return errors.new_literal(err_invalid_receipt, .corrupt, 'unsupported receipt format version')
	}
	scen_id := read_owned_str(mut rd, 256) or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_receipt, .corrupt, 'invalid scenario_id in receipt')
	}
	out.scen_id = scen_id
	mdl_name := read_owned_str(mut rd, 256) or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_receipt, .corrupt, 'invalid model_name in receipt')
	}
	out.mdl_name = mdl_name
	mdl_ver := read_owned_str(mut rd, 256) or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_receipt, .corrupt, 'invalid model_version in receipt')
	}
	out.mdl_ver = mdl_ver
	prov_name := read_owned_str(mut rd, 256) or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_receipt, .corrupt, 'invalid provider_name in receipt')
	}
	out.prov_name = prov_name
	prov_ver := read_owned_str(mut rd, 256) or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_receipt, .corrupt, 'invalid provider_version in receipt')
	}
	out.prov_ver = prov_ver
	prov_cfg_digest := read_digest32(mut rd) or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_receipt, .corrupt, 'truncated provider_config_digest')
	}
	seed_val := rd.read_u64() or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_receipt, .corrupt, 'truncated seed')
	}
	rng_u8 := rd.read_u8() or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_receipt, .corrupt, 'truncated rng_algorithm')
	}
	rng_algo := decode_rng_algorithm(rng_u8)!
	dt_sec := rd.read_f64() or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_receipt, .corrupt, 'truncated dt_s')
	}
	steps_done := rd.read_u32() or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_receipt, .corrupt, 'truncated steps_completed')
	}
	scen_digest := read_digest32(mut rd) or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_receipt, .corrupt, 'truncated scenario_digest')
	}
	traj_digest := read_digest32(mut rd) or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_receipt, .corrupt, 'truncated trajectory_digest')
	}
	final_digest := read_digest32(mut rd) or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_receipt, .corrupt, 'truncated final_state_digest')
	}
	rcpt_digest := read_digest32(mut rd) or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_receipt, .corrupt, 'truncated receipt_digest')
	}
	status_u8 := rd.read_u8() or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_receipt, .corrupt, 'truncated status')
	}
	status_val := decode_receipt_status(status_u8)!
	safety_u8 := rd.read_u8() or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_receipt, .corrupt, 'truncated safety_claim')
	}
	safety_val := decode_safety_boundary(safety_u8)!

	sc_c := decode_contact_model(rd.read_u8() or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_receipt, .corrupt, 'truncated scenario gap')
	})!
	sc_a := decode_actuation_model(rd.read_u8() or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_receipt, .corrupt, 'truncated scenario gap')
	})!
	sc_n := decode_sensor_noise(rd.read_u8() or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_receipt, .corrupt, 'truncated scenario gap')
	})!
	sc_dt := rd.read_f64() or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_receipt, .corrupt, 'truncated scenario gap')
	}
	scen_eff := read_owned_str(mut rd, 512) or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_receipt, .corrupt, 'invalid scenario gap effects')
	}
	out.scen_gap = SimToRealGap{
		contact_model:           sc_c
		actuation_model:         sc_a
		sensor_noise_model:      sc_n
		max_dt_s:                sc_dt
		known_unmodeled_effects: scen_eff
	}

	pr_c := decode_contact_model(rd.read_u8() or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_receipt, .corrupt, 'truncated provider gap')
	})!
	pr_a := decode_actuation_model(rd.read_u8() or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_receipt, .corrupt, 'truncated provider gap')
	})!
	pr_n := decode_sensor_noise(rd.read_u8() or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_receipt, .corrupt, 'truncated provider gap')
	})!
	pr_dt := rd.read_f64() or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_receipt, .corrupt, 'truncated provider gap')
	}
	prov_eff := read_owned_str(mut rd, 512) or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_receipt, .corrupt, 'invalid provider gap effects')
	}
	out.prov_gap = SimToRealGap{
		contact_model:           pr_c
		actuation_model:         pr_a
		sensor_noise_model:      pr_n
		max_dt_s:                pr_dt
		known_unmodeled_effects: prov_eff
	}
	if !rd.is_eof() {
		return errors.new_literal(err_invalid_receipt, .corrupt, 'trailing bytes in receipt payload')
	}
	out = Receipt{
		seed_val:        seed_val
		rng_algo:        rng_algo
		dt_sec:          dt_sec
		steps_done:      steps_done
		prov_cfg_digest: digest_to_words(prov_cfg_digest)
		scen_digest:     digest_to_words(scen_digest)
		traj_digest:     digest_to_words(traj_digest)
		final_digest:    digest_to_words(final_digest)
		rcpt_digest:     digest_to_words(rcpt_digest)
		status_val:      status_val
		safety_val:      safety_val
		initialized:     true
		scen_id:         out.scen_id
		mdl_name:        out.mdl_name
		mdl_ver:         out.mdl_ver
		prov_name:       out.prov_name
		prov_ver:        out.prov_ver
		scen_gap:        out.scen_gap
		prov_gap:        out.prov_gap
	}
}

// decode_receipt decodes, CRC32C-verifies, and SHA-256-verifies a binary RSMT Receipt frame.
// Requires checksum == .crc32c; rejects trailing bytes, bad magic/version, or tampered fields.
pub fn decode_receipt(src []u8, checksum codec.ChecksumPolicy, max_bytes u64) !Receipt {
	if checksum != .crc32c {
		return errors.new_literal(err_invalid_config, .invalid_input, 'receipt v1 requires crc32c checksum policy')
	}
	if max_bytes == 0 || max_bytes > u64(max_int) || src.len == 0 || u64(src.len) > max_bytes {
		return errors.new_literal(err_invalid_receipt, .corrupt, 'invalid receipt frame size')
	}
	limits := receipt_codec_limits(max_bytes)
	frame, consumed := codec.decode_frame(src, checksum, limits) or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_receipt, .corrupt, 'corrupt receipt frame')
	}
	if consumed != src.len || !frame.checksum_verified {
		return errors.new_literal(err_invalid_receipt, .corrupt, 'receipt frame trailing bytes or unverified checksum')
	}
	mut rd := codec.new_reader(frame.payload, .little, limits) or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_receipt, .corrupt, 'invalid receipt reader')
	}
	mut rcpt := unsafe { &Receipt(vcalloc(int(sizeof(Receipt)))) }
	if rcpt == unsafe { nil } {
		return errors.new_literal(err_overflow, .invalid_input, 'receipt allocation failed')
	}
	mut ok := false
	defer {
		if !ok {
			rcpt.destroy()
		}
		unsafe {
			free(rcpt)
		}
	}
	decode_receipt_fields_into(mut rd, mut rcpt)!
	rcpt.verify()!
	ok = true
	return *rcpt
}

// verify_replay_match verifies both receipts individually and asserts identical scenario,
// provider identity & config digest, seed, step count, trajectory_digest, and final_state_digest.
// Fails closed with err_replay_mismatch on any divergence.
pub fn verify_replay_match(a &Receipt, b &Receipt) ! {
	a.verify()!
	b.verify()!
	if !digest_words_equal(a.scen_digest, b.scen_digest) || a.prov_name != b.prov_name
		|| a.prov_ver != b.prov_ver || !digest_words_equal(a.prov_cfg_digest, b.prov_cfg_digest)
		|| a.seed_val != b.seed_val || a.rng_algo != b.rng_algo || a.steps_done != b.steps_done
		|| !digest_words_equal(a.traj_digest, b.traj_digest)
		|| !digest_words_equal(a.final_digest, b.final_digest)
		|| !digest_words_equal(a.rcpt_digest, b.rcpt_digest) {
		return errors.new_literal(err_replay_mismatch, .conflict, 'robotics simulation replay mismatch')
	}
}

// SimulationRun owns the trajectory samples (when enabled), final state, and verified
// Receipt produced by run_scenario. Single owner; call destroy() idempotently under -gc none.
pub struct SimulationRun {
	state_dim_v int
	steps_done  u32
	dt_sec      f64
	initialized bool
mut:
	final_state  []f64
	sample_flat  []f64
	sample_steps u32
	rcpt         Receipt
}

// is_initialized reports whether r was produced by run_scenario and not destroyed.
pub fn (r &SimulationRun) is_initialized() bool {
	return r.initialized
}

// steps_completed returns the number of simulation steps completed.
pub fn (r &SimulationRun) steps_completed() u32 {
	return r.steps_done
}

// sample_count returns the number of retained trajectory samples (0 under .final_only).
pub fn (r &SimulationRun) sample_count() int {
	return int(r.sample_steps)
}

// sample_at returns a borrowed StepSampleView at 0-based sample index.
pub fn (r &SimulationRun) sample_at(index int) !StepSampleView {
	if !r.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized simulation run')
	}
	if index < 0 || u32(index) >= r.sample_steps {
		return errors.new_literal(err_invalid_scenario, .invalid_input, 'sample index out of bounds')
	}
	start := index * r.state_dim_v
	return StepSampleView{
		step_index: u32(index)
		time_s:     f64(index + 1) * r.dt_sec
		state:      unsafe { r.sample_flat[start..start + r.state_dim_v] }
	}
}

// final_state_view returns a zero-allocation borrowed view of the final state vector.
pub fn (r &SimulationRun) final_state_view() []f64 {
	return r.final_state
}

// receipt_view returns a zero-allocation borrowed ReceiptView of r's verified Receipt.
pub fn (r &SimulationRun) receipt_view() ReceiptView {
	return r.rcpt.view()
}

// clone_receipt returns an independent owned Receipt that outlives r (caller calls destroy()).
pub fn (r &SimulationRun) clone_receipt() !Receipt {
	if !r.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized simulation run')
	}
	return r.rcpt.clone()
}

// destroy frees final_state, trajectory samples, and owned Receipt idempotently under -gc none.
pub fn (mut r SimulationRun) destroy() {
	if r.initialized {
		unsafe {
			if r.final_state.cap > 0 {
				r.final_state.free()
			}
			if r.sample_flat.cap > 0 {
				r.sample_flat.free()
			}
		}
		r.rcpt.destroy()
	}
	r = SimulationRun{}
}

fn check_context_status(mut ctx bctx.Context) ! {
	if !ctx.is_initialized() {
		return errors.new_literal(err_invalid_context, .invalid_input, 'uninitialized context')
	}
	ctx.check() or {
		cat := errors.category_of(err)
		errors.destroy_error(err)
		return match cat {
			.canceled {
				errors.new_literal(err_canceled, .canceled, 'robotics simulation canceled')
			}
			.timeout {
				errors.new_literal(err_deadline_exceeded, .timeout, 'robotics simulation deadline exceeded')
			}
			else { errors.new_literal(err_invalid_context, .invalid_input, 'context check failed') }
		}
	}
}

// run_scenario executes scenario on provider under explicit RunOptions bounds and ctx
// cancellation checks, verifying finite states and max_state_norm at every step (failing
// with err_stability_exceeded 242018 on norm blow-up and err_limit_exceeded 242006 on
// step_count > max_steps) and returning an owned SimulationRun with a verified Receipt.
pub fn run_scenario(mut ctx bctx.Context, provider ProviderRef, scenario &Scenario, opts RunOptions) !SimulationRun {
	check_context_status(mut ctx)!
	if !provider.is_valid() {
		return errors.new_literal(err_invalid_provider, .invalid_input, 'invalid provider ref')
	}
	if !scenario.is_initialized() {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized scenario')
	}
	opts.validate()!
	pinfo := provider.info()!
	pinfo.validate()!
	steps := scenario.step_count()
	dim := scenario.state_dim()
	ctrl_dim := scenario.control_dim()
	if steps > opts.max_steps || dim > opts.max_state_dim {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'scenario exceeds max_steps or max_state_dim')
	}
	if pinfo.state_dim != dim || pinfo.control_dim != ctrl_dim {
		return errors.new_literal(err_invalid_scenario, .invalid_input, 'provider and scenario dimensions mismatch')
	}
	dt_s := scenario.dt_s()
	if dt_s > pinfo.sim_to_real_gap.max_dt_s {
		return errors.new_literal(err_invalid_scenario, .invalid_input, 'scenario dt exceeds provider max_dt_s')
	}
	mut sample_len := 0
	mut sample_steps := u32(0)
	if opts.trace_mode == .full_trajectory {
		total_u64 := memory.checked_mul_u64(u64(steps), u64(dim)) or {
			errors.destroy_error(err)
			return errors.new_literal(err_overflow, .invalid_input, 'trajectory sample count overflow')
		}
		if total_u64 > u64(max_int) || !memory.check_array_metadata_cap(int(total_u64), u64(sizeof(f64))) {
			return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'trajectory buffer exceeds array bounds')
		}
		sample_len = int(total_u64)
		sample_steps = steps
	}

	mut cur_state := []f64{len: dim, cap: dim}
	mut next_state := []f64{len: dim, cap: dim}
	mut ctrl_buf := []f64{len: ctrl_dim, cap: ctrl_dim}
	mut final_state := []f64{len: dim, cap: dim}
	mut sample_flat := []f64{len: sample_len, cap: sample_len}
	mut ok := false
	defer {
		unsafe {
			if cur_state.cap > 0 {
				cur_state.free()
			}
			if next_state.cap > 0 {
				next_state.free()
			}
			if ctrl_buf.cap > 0 {
				ctrl_buf.free()
			}
			if !ok {
				if final_state.cap > 0 {
					final_state.free()
				}
				if sample_flat.cap > 0 {
					sample_flat.free()
				}
			}
		}
	}

	_ = scenario.copy_initial_state_into(mut cur_state)!
	provider.reset_fn(provider.self, scenario.seed(), scenario.rng_algorithm(), cur_state) or {
		errors.destroy_error(err)
		return errors.new_literal(err_provider_failed, .unavailable, 'provider reset failed')
	}

	mut traj_hash := simulation.new_hasher256()
	traj_hash.write_str('RSMT-TRAJ-V1')
	traj_hash.write_u32_le(u32(dim))
	traj_hash.write_u32_le(steps)

	for step_idx in u32(0) .. steps {
		check_context_status(mut ctx)!
		_ = scenario.copy_control_for_step_into(step_idx, mut ctrl_buf)!
		provider.step_fn(provider.self, step_idx, dt_s, ctrl_buf, mut next_state) or {
			code := errors.code_of(err)
			errors.destroy_error(err)
			if code == err_stability_exceeded {
				return errors.new_literal(err_stability_exceeded, .conflict, 'provider stability bound exceeded')
			}
			if code == err_nan_or_inf {
				return errors.new_literal(err_nan_or_inf, .invalid_input, 'provider encountered NaN or Inf')
			}
			return errors.new_literal(err_provider_failed, .unavailable, 'provider step failed')
		}
		for v in next_state {
			if math.is_nan(v) || math.is_inf(v, 0) {
				return errors.new_literal(err_nan_or_inf, .invalid_input, 'provider returned NaN or Inf state')
			}
		}
		norm := numeric.norm_l2(next_state, kernels.NanPolicy.reject) or {
			errors.destroy_error(err)
			return errors.new_literal(err_nan_or_inf, .invalid_input, 'non-finite state norm')
		}
		if norm > opts.max_state_norm {
			return errors.new_literal(err_stability_exceeded, .conflict, 'state norm exceeded max_state_norm')
		}
		traj_hash.write_u32_le(step_idx)
		for v in next_state {
			traj_hash.write_f64_le(v)
		}
		if opts.trace_mode == .full_trajectory {
			base := int(step_idx) * dim
			for i in 0 .. dim {
				sample_flat[base + i] = next_state[i]
			}
		}
		for i in 0 .. dim {
			cur_state[i] = next_state[i]
		}
	}

	for i in 0 .. dim {
		final_state[i] = cur_state[i]
	}
	traj_digest := traj_hash.sum()!
	mut final_hash := simulation.new_hasher256()
	final_hash.write_str('RSMT-FINAL-V1')
	final_hash.write_u32_le(u32(dim))
	for v in final_state {
		final_hash.write_f64_le(v)
	}
	final_digest := final_hash.sum()!

	mut scen_id := scenario.id_str.clone()
	mut mdl_name := scenario.model_str.clone()
	mut mdl_ver := scenario.ver_str.clone()
	mut prov_name := pinfo.provider_name.clone()
	mut prov_ver := pinfo.provider_version.clone()
	mut scen_eff := scenario.gap_val.known_unmodeled_effects.clone()
	mut prov_eff := pinfo.sim_to_real_gap.known_unmodeled_effects.clone()
	scen_gap := SimToRealGap{
		contact_model:           scenario.gap_val.contact_model
		actuation_model:         scenario.gap_val.actuation_model
		sensor_noise_model:      scenario.gap_val.sensor_noise_model
		max_dt_s:                scenario.gap_val.max_dt_s
		known_unmodeled_effects: scen_eff
	}
	prov_gap := SimToRealGap{
		contact_model:           pinfo.sim_to_real_gap.contact_model
		actuation_model:         pinfo.sim_to_real_gap.actuation_model
		sensor_noise_model:      pinfo.sim_to_real_gap.sensor_noise_model
		max_dt_s:                pinfo.sim_to_real_gap.max_dt_s
		known_unmodeled_effects: prov_eff
	}
	rcpt_digest := compute_receipt_digest(scen_id, mdl_name, mdl_ver, prov_name, prov_ver,
		pinfo.provider_config_digest, scenario.seed_val, scenario.rng_algo, dt_s, steps,
		words_to_digest(scenario.digest_val), traj_digest, final_digest, .succeeded, scen_gap,
		prov_gap, .no_safety_claim) or {
		unsafe {
			if scen_id != '' {
				scen_id.free()
			}
			if mdl_name != '' {
				mdl_name.free()
			}
			if mdl_ver != '' {
				mdl_ver.free()
			}
			if prov_name != '' {
				prov_name.free()
			}
			if prov_ver != '' {
				prov_ver.free()
			}
			if scen_eff != '' {
				scen_eff.free()
			}
			if prov_eff != '' {
				prov_eff.free()
			}
		}
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_receipt, .corrupt, 'failed to compute receipt digest')
	}
	mut rcpt := Receipt{
		seed_val:        scenario.seed_val
		rng_algo:        scenario.rng_algo
		dt_sec:          dt_s
		steps_done:      steps
		prov_cfg_digest: digest_to_words(pinfo.provider_config_digest)
		scen_digest:     scenario.digest_val
		traj_digest:     digest_to_words(traj_digest)
		final_digest:    digest_to_words(final_digest)
		rcpt_digest:     digest_to_words(rcpt_digest)
		status_val:      .succeeded
		safety_val:      .no_safety_claim
		initialized:     true
		scen_id:         scen_id
		mdl_name:        mdl_name
		mdl_ver:         mdl_ver
		prov_name:       prov_name
		prov_ver:        prov_ver
		scen_gap:        scen_gap
		prov_gap:        prov_gap
	}
	rcpt.verify() or {
		rcpt.destroy()
		return err
	}
	ok = true
	return SimulationRun{
		state_dim_v:  dim
		steps_done:   steps
		dt_sec:       dt_s
		initialized:  true
		final_state:  final_state
		sample_flat:  sample_flat
		sample_steps: sample_steps
		rcpt:         rcpt
	}
}
