// Module robotics_sim provides provider-agnostic robotics simulation Scenarios,
// non-owning ProviderRef adapters, bounded SimulationRun execution, mandatory
// SimToRealGap disclosures, and verifiable SHA-256 / CRC32C Receipts with an
// explicit .no_safety_claim boundary.
// Layer 2: depends on simulation, simulation.engine, and allowed lower layers only.
module robotics_sim

import base.context as bctx
import base.errors
import codec
import kernels as _
import kernels.bits as _
import kernels.bytes as _
import kernels.numeric as _
import kernels.random
import kernels.units
import math
import memory as _
import simulation as _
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

// validate verifies that all gap enums are non-unset, max_dt_s is positive finite, and
// known_unmodeled_effects is non-empty (max 512 bytes).
pub fn (g SimToRealGap) validate() ! {
	if g.contact_model == .unset || g.actuation_model == .unset || g.sensor_noise_model == .unset
		|| math.is_nan(g.max_dt_s) || math.is_inf(g.max_dt_s, 0) || g.max_dt_s <= 0.0
		|| g.known_unmodeled_effects == '' || g.known_unmodeled_effects.len > 512 {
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

// validate checks metadata, SI time dimension on dt, finite state/control vectors,
// matching control_inputs length for input_mode, and valid sim_to_real_gap.
pub fn (c ScenarioConfig) validate() ! {
	if c.scenario_id == '' || c.model_name == '' || c.model_version == ''
		|| c.rng_algorithm == .unset || c.step_count == 0 || c.initial_state.len == 0
		|| c.control_dim < 0 || c.input_mode == .unset {
		return errors.new_literal(err_invalid_scenario, .invalid_input, 'invalid scenario config')
	}
	c.sim_to_real_gap.validate()!
	if !c.dt.is_valid() || !c.dt.unit().dimension().equals(units.unit_second().dimension()) {
		return errors.new_literal(err_unit_mismatch, .invalid_input, 'scenario dt must have time dimension')
	}
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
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
	digest_val  [32]u8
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
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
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
	_ = dst
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// copy_control_for_step_into copies the control vector for 0-based step_index into dst.
// Rejects step_index >= step_count() even when control_dim == 0; fails atomically if dst.len < control_dim.
pub fn (s &Scenario) copy_control_for_step_into(step_index u32, mut dst []f64) !int {
	_ = step_index
	_ = dst
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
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
	return s.digest_val
}

// destroy frees all owned strings and state/control buffers idempotently under -gc none.
pub fn (mut s Scenario) destroy() {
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

// validate checks provider metadata, positive state_dim, non-negative control_dim, and gap.
pub fn (p ProviderInfo) validate() ! {
	if p.provider_name == '' || p.provider_version == '' || p.state_dim <= 0 || p.control_dim < 0 {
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
	prov_cfg_digest [32]u8
	scen_digest     [32]u8
	traj_digest     [32]u8
	final_digest    [32]u8
	rcpt_digest     [32]u8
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
		provider_config_digest: r.prov_cfg_digest
		seed:                   r.seed_val
		rng_algorithm:          r.rng_algo
		dt_s:                   r.dt_sec
		steps_completed:        r.steps_done
		scenario_digest:        r.scen_digest
		trajectory_digest:      r.traj_digest
		final_state_digest:     r.final_digest
		receipt_digest:         r.rcpt_digest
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

// verify recomputes r's canonical SHA-256 receipt_digest and verifies status == .succeeded,
// safety_claim == .no_safety_claim, positive steps_completed, finite positive dt_s, valid
// scenario_gap and provider_gap disclosures, and exact receipt_digest match.
pub fn (r &Receipt) verify() ! {
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// encoded_size_bytes returns the exact framed byte length required by encode_into under checksum.
// Requires checksum == .crc32c for v1 RSMT receipts.
pub fn (r &Receipt) encoded_size_bytes(checksum codec.ChecksumPolicy) !int {
	if checksum != .crc32c {
		return errors.new_literal(err_invalid_config, .invalid_input, 'receipt v1 requires crc32c checksum policy')
	}
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// encode_into serializes r into caller-provided dst using codec framing and checksum (.crc32c).
// Fails atomically with err_buffer_too_small if dst.len < encoded_size_bytes(checksum).
pub fn (r &Receipt) encode_into(mut dst []u8, checksum codec.ChecksumPolicy) !int {
	_ = dst
	if checksum != .crc32c {
		return errors.new_literal(err_invalid_config, .invalid_input, 'receipt v1 requires crc32c checksum policy')
	}
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// clone creates an independent deep-cloned Receipt owning copies of all seven strings.
pub fn (r &Receipt) clone() !Receipt {
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// destroy frees all seven owned Receipt strings idempotently under -gc none.
pub fn (mut r Receipt) destroy() {
	r = Receipt{}
}

// decode_receipt decodes, CRC32C-verifies, and SHA-256-verifies a binary RSMT Receipt frame.
// Requires checksum == .crc32c; rejects trailing bytes, bad magic/version, or tampered fields.
pub fn decode_receipt(src []u8, checksum codec.ChecksumPolicy, max_bytes u64) !Receipt {
	_ = src
	if checksum != .crc32c {
		return errors.new_literal(err_invalid_config, .invalid_input, 'receipt v1 requires crc32c checksum policy')
	}
	_ = max_bytes
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// verify_replay_match verifies both receipts individually and asserts identical scenario,
// provider identity & config digest, seed, step count, trajectory_digest, and final_state_digest.
// Fails closed with err_replay_mismatch on any divergence.
pub fn verify_replay_match(a &Receipt, b &Receipt) ! {
	_ = a
	_ = b
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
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
	_ = index
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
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
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// destroy frees final_state, trajectory samples, and owned Receipt idempotently under -gc none.
pub fn (mut r SimulationRun) destroy() {
	r = SimulationRun{}
}

// run_scenario executes scenario on provider under explicit RunOptions bounds and ctx
// cancellation checks, verifying finite states and max_state_norm at every step (failing
// with err_stability_exceeded 242018 on norm blow-up and err_limit_exceeded 242006 on
// step_count > max_steps) and returning an owned SimulationRun with a verified Receipt.
pub fn run_scenario(mut ctx bctx.Context, provider ProviderRef, scenario &Scenario, opts RunOptions) !SimulationRun {
	_ = ctx
	_ = provider
	_ = scenario
	opts.validate()!
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}
