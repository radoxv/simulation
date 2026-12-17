// Two deterministic reference ProviderRef implementations built on simulation.engine.Integrator
// and kernels.units: PointMassProvider (1D damped spring-mass) and DiffDriveProvider
// (planar differential-drive mobile robot with optional seeded actuation noise).
module robotics_sim

import base.errors
import kernels
import kernels.random
import kernels.units
import math
import memory
import simulation
import simulation.engine

// PointMassConfig configures the 1D damped spring-mass-actuator reference provider.
pub struct PointMassConfig {
pub:
	mass_kg   units.Quantity
	stiffness f64
	damping   f64
	max_dt_s  f64
	method    engine.IntegratorMethod
}

// validate checks mass SI dimension (kilogram) & strictly positive finite value (> 0),
// non-negative finite stiffness and damping (rejecting damping > 0 under position-only
// Hamiltonian methods .symplectic_euler / .velocity_verlet), positive finite max_dt_s,
// and non-unset IntegratorMethod.
pub fn (c PointMassConfig) validate() ! {
	if !c.mass_kg.is_valid() || !c.mass_kg.unit().dimension().equals(units.unit_kilogram().dimension()) {
		return errors.new_literal(err_unit_mismatch, .invalid_input, 'mass_kg must have mass dimension')
	}
	mass_q := c.mass_kg.convert(units.unit_kilogram()) or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_config, .invalid_input, 'mass_kg conversion failed')
	}
	m_val := mass_q.value()
	if math.is_nan(m_val) || math.is_inf(m_val, 0) || m_val <= 0.0 {
		return errors.new_literal(err_invalid_config, .invalid_input, 'mass_kg must be strictly positive and finite')
	}
	if c.method == .unset || math.is_nan(c.stiffness) || math.is_inf(c.stiffness, 0)
		|| c.stiffness < 0.0 || math.is_nan(c.damping) || math.is_inf(c.damping, 0)
		|| c.damping < 0.0 || math.is_nan(c.max_dt_s) || math.is_inf(c.max_dt_s, 0)
		|| c.max_dt_s <= 0.0 {
		return errors.new_literal(err_invalid_config, .invalid_input, 'invalid point mass config')
	}
	if (c.method == .symplectic_euler || c.method == .velocity_verlet) && c.damping > 0.0 {
		return errors.new_literal(err_invalid_config, .invalid_input, 'symplectic methods require zero velocity damping')
	}
}

struct PointMassState {
	mass_kg_val   f64
	stiffness     f64
	damping       f64
	max_dt_s      f64
	method        engine.IntegratorMethod
	config_digest DigestWords
mut:
	ig        engine.Integrator
	cur_state []f64
	cur_t     f64
	cur_force f64
}

// PointMassProvider is a deterministic 1D spring-mass-actuator simulator implementing ProviderRef.
// Internal state is heap-pinned so moving PointMassProvider never invalidates ProviderRef.self.
// State: [pos_m, vel_mps]; Control: [force_n]. Single owner; call destroy() under -gc none.
pub struct PointMassProvider {
mut:
	state &PointMassState = unsafe { nil }
}

fn point_mass_info(self voidptr) ProviderInfo {
	st := unsafe { &PointMassState(self) }
	return ProviderInfo{
		provider_name:          'point_mass_1d'
		provider_version:       '0.1.0'
		provider_config_digest: words_to_digest(st.config_digest)
		state_dim:              2
		control_dim:            1
		deterministic:          true
		sim_to_real_gap:        SimToRealGap{
			contact_model:           .none_kinematic
			actuation_model:         .ideal_instant
			sensor_noise_model:      .noiseless
			max_dt_s:                st.max_dt_s
			known_unmodeled_effects: 'dry friction, backlash, actuator saturation, structural flex'
		}
	}
}

fn point_mass_reset(self voidptr, seed u64, algo random.Algorithm, initial_state []f64) ! {
	_ = seed
	if self == unsafe { nil } {
		return errors.new_literal(err_invalid_provider, .invalid_input, 'nil point mass provider state')
	}
	if algo == .unset {
		return errors.new_literal(err_invalid_scenario, .invalid_input, 'unset rng algorithm')
	}
	if initial_state.len != 2 {
		return errors.new_literal(err_invalid_scenario, .invalid_input, 'point mass expects 2D initial state')
	}
	if !math.is_finite(initial_state[0]) || !math.is_finite(initial_state[1]) {
		return errors.new_literal(err_nan_or_inf, .invalid_input, 'non-finite point mass initial state')
	}
	mut st := unsafe { &PointMassState(self) }
	st.cur_state[0] = initial_state[0]
	st.cur_state[1] = initial_state[1]
	st.cur_t = 0.0
	st.cur_force = 0.0
}

const f64_min_normal = 2.2250738585072014e-308
const exp_sentinel = -10000

struct ScaledTerm {
	mant f64
	exp  int
}

@[inline]
fn scaled_val(x f64) ScaledTerm {
	if x == 0.0 {
		return ScaledTerm{
			mant: 0.0
			exp:  exp_sentinel
		}
	}
	m, e := math.frexp(x)
	return ScaledTerm{
		mant: m
		exp:  e
	}
}

@[inline]
fn scaled_neg_prod(a f64, b f64) ScaledTerm {
	if a == 0.0 || b == 0.0 {
		return ScaledTerm{
			mant: 0.0
			exp:  exp_sentinel
		}
	}
	am, ae := math.frexp(a)
	bm, be := math.frexp(b)
	pm, pe := math.frexp(-(am * bm))
	return ScaledTerm{
		mant: pm
		exp:  ae + be + pe
	}
}

@[inline]
fn point_mass_eval_accel(force f64, stiffness f64, damping f64, mass f64, q f64, v f64) f64 {
	kq := stiffness * q
	cv := damping * v
	kq_ok := (stiffness == 0.0 || q == 0.0) || (math.is_finite(kq) && math.abs(kq) >= f64_min_normal)
	cv_ok := (damping == 0.0 || v == 0.0) || (math.is_finite(cv) && math.abs(cv) >= f64_min_normal)
	if kq_ok && cv_ok {
		num := force - kq - cv
		if math.is_finite(num) {
			res := num / mass
			if math.is_finite(res) {
				return res
			}
		}
	}
	// Exact exponent-separated 3-term sum sorted by descending magnitude so any
	// pairwise cancellation re-normalizes before combining the remaining term,
	// followed by a single normalized division and ldexp by mass.
	mut t0 := scaled_val(force)
	mut t1 := scaled_neg_prod(stiffness, q)
	mut t2 := scaled_neg_prod(damping, v)
	if t0.exp < t1.exp {
		t0, t1 = t1, t0
	}
	if t1.exp < t2.exp {
		t1, t2 = t2, t1
	}
	if t0.exp < t1.exp {
		t0, t1 = t1, t0
	}
	if t0.mant == 0.0 {
		return 0.0
	}
	m_mant, m_exp := math.frexp(mass)
	if t1.mant == 0.0 {
		return math.ldexp(t0.mant / m_mant, t0.exp - m_exp)
	}
	ab_m := t0.mant + math.ldexp(t1.mant, t1.exp - t0.exp)
	if ab_m == 0.0 {
		if t2.mant == 0.0 {
			return 0.0
		}
		return math.ldexp(t2.mant / m_mant, t2.exp - m_exp)
	}
	rm, re := math.frexp(ab_m)
	ab_exp := t0.exp + re
	if t2.mant == 0.0 {
		return math.ldexp(rm / m_mant, ab_exp - m_exp)
	}
	top := if ab_exp >= t2.exp { ab_exp } else { t2.exp }
	sum_m := math.ldexp(rm, ab_exp - top) + math.ldexp(t2.mant, t2.exp - top)
	if sum_m == 0.0 {
		return 0.0
	}
	sm, se := math.frexp(sum_m)
	return math.ldexp(sm / m_mant, top + se - m_exp)
}

fn point_mass_deriv(t f64, y []f64, mut dy []f64, user_data voidptr) ! {
	_ = t
	st := unsafe { &PointMassState(user_data) }
	dy[0] = y[1]
	dy[1] = point_mass_eval_accel(st.cur_force, st.stiffness, st.damping, st.mass_kg_val, y[0],
		y[1])
}

fn point_mass_accel(t f64, q []f64, mut a []f64, user_data voidptr) ! {
	_ = t
	st := unsafe { &PointMassState(user_data) }
	a[0] = point_mass_eval_accel(st.cur_force, st.stiffness, 0.0, st.mass_kg_val, q[0], 0.0)
}

fn point_mass_step(self voidptr, step_index u32, dt_s f64, control []f64, mut out_state []f64) ! {
	_ = step_index
	if self == unsafe { nil } {
		return errors.new_literal(err_invalid_provider, .invalid_input, 'nil point mass provider state')
	}
	if control.len != 1 || out_state.len != 2 {
		return errors.new_literal(err_invalid_scenario, .invalid_input, 'point mass step dimension mismatch')
	}
	if !math.is_finite(control[0]) {
		return errors.new_literal(err_nan_or_inf, .invalid_input, 'non-finite point mass control force')
	}
	mut st := unsafe { &PointMassState(self) }
	st.cur_force = control[0]
	if st.method == .euler || st.method == .rk4 {
		_ = st.ig.step_into(st.cur_state, st.cur_t, dt_s, mut out_state, point_mass_deriv,
			self) or {
			code := errors.code_of(err)
			errors.destroy_error(err)
			if code == engine.err_stability_exceeded {
				return errors.new_literal(err_stability_exceeded, .conflict, 'point mass stability exceeded')
			}
			if code == engine.err_nan_or_inf {
				return errors.new_literal(err_nan_or_inf, .invalid_input, 'point mass non-finite state')
			}
			return errors.new_literal(err_provider_failed, .unavailable, 'point mass integrator step failed')
		}
	} else {
		_ = st.ig.step_hamiltonian_into(st.cur_state, st.cur_t, dt_s, mut out_state,
			point_mass_accel, self) or {
			code := errors.code_of(err)
			errors.destroy_error(err)
			if code == engine.err_stability_exceeded {
				return errors.new_literal(err_stability_exceeded, .conflict, 'point mass stability exceeded')
			}
			if code == engine.err_nan_or_inf {
				return errors.new_literal(err_nan_or_inf, .invalid_input, 'point mass non-finite state')
			}
			return errors.new_literal(err_provider_failed, .unavailable, 'point mass hamiltonian step failed')
		}
	}
	st.cur_state[0] = out_state[0]
	st.cur_state[1] = out_state[1]
	st.cur_t += dt_s
}

// new_point_mass_provider constructs a validated PointMassProvider with heap-pinned state.
pub fn new_point_mass_provider(cfg PointMassConfig) !PointMassProvider {
	cfg.validate()!
	mass_q := cfg.mass_kg.convert(units.unit_kilogram()) or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_config, .invalid_input, 'mass_kg conversion failed')
	}
	mass_val := mass_q.value()
	mut h := simulation.new_hasher256()
	h.write_str('RSMT-PM-CFG-V1')
	h.write_f64_le(mass_val)
	h.write_f64_le(cfg.stiffness)
	h.write_f64_le(cfg.damping)
	h.write_f64_le(cfg.max_dt_s)
	h.write_u8(u8(cfg.method))
	cfg_digest := h.sum()!
	mut ig := engine.new_integrator(engine.IntegratorConfig{
		method:         cfg.method
		dim:            2
		nan_policy:     kernels.NanPolicy.reject
		alias_policy:   memory.AliasPolicy.forbid_overlap
		max_dt:         cfg.max_dt_s
		max_state_norm: 1e12
	})!
	mut ok := false
	defer {
		if !ok {
			ig.destroy()
		}
	}
	cur_state := []f64{len: 2, cap: 2}
	st := &PointMassState{
		mass_kg_val:   mass_val
		stiffness:     cfg.stiffness
		damping:       cfg.damping
		max_dt_s:      cfg.max_dt_s
		method:        cfg.method
		config_digest: digest_to_words(cfg_digest)
		ig:            ig
		cur_state:     cur_state
		cur_t:         0.0
		cur_force:     0.0
	}
	ok = true
	return PointMassProvider{
		state: st
	}
}

// is_initialized reports whether p was constructed by new_point_mass_provider and not destroyed.
pub fn (p &PointMassProvider) is_initialized() bool {
	return p.state != unsafe { nil }
}

// as_provider_ref returns a borrowed ProviderRef pointing to p's heap-pinned state.
// Lifetime contract: p MUST outlive all run_scenario calls using the returned ProviderRef.
pub fn (p PointMassProvider) as_provider_ref() !ProviderRef {
	if p.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized point mass provider')
	}
	return new_provider_ref(voidptr(p.state), point_mass_info, point_mass_reset, point_mass_step)
}

// destroy frees the heap-pinned Integrator and state buffer idempotently under -gc none.
pub fn (mut p PointMassProvider) destroy() {
	if p.state != unsafe { nil } {
		unsafe {
			p.state.ig.destroy()
			if p.state.cur_state.cap > 0 {
				p.state.cur_state.free()
			}
			free(p.state)
		}
	}
	p = PointMassProvider{}
}

// DiffDriveConfig configures the planar 2-wheel differential-drive reference provider.
pub struct DiffDriveConfig {
pub:
	wheel_base_m        units.Quantity
	max_wheel_speed_mps f64
	max_dt_s            f64
	noise_sigma         f64
}

// validate checks length SI dimension on wheel_base_m & strictly positive finite meters (> 0),
// positive speed/dt bounds, and non-negative finite noise_sigma.
pub fn (c DiffDriveConfig) validate() ! {
	if !c.wheel_base_m.is_valid()
		|| !c.wheel_base_m.unit().dimension().equals(units.unit_meter().dimension()) {
		return errors.new_literal(err_unit_mismatch, .invalid_input, 'wheel_base_m must have length dimension')
	}
	wb_q := c.wheel_base_m.convert(units.unit_meter()) or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_config, .invalid_input, 'wheel_base_m conversion failed')
	}
	wb_val := wb_q.value()
	if math.is_nan(wb_val) || math.is_inf(wb_val, 0) || wb_val <= 0.0 {
		return errors.new_literal(err_invalid_config, .invalid_input, 'wheel_base_m must be strictly positive and finite')
	}
	if math.is_nan(c.max_wheel_speed_mps) || math.is_inf(c.max_wheel_speed_mps, 0)
		|| c.max_wheel_speed_mps <= 0.0 || math.is_nan(c.max_dt_s) || math.is_inf(c.max_dt_s, 0)
		|| c.max_dt_s <= 0.0 || math.is_nan(c.noise_sigma) || math.is_inf(c.noise_sigma, 0)
		|| c.noise_sigma < 0.0 {
		return errors.new_literal(err_invalid_config, .invalid_input, 'invalid diff drive config')
	}
}

struct DiffDriveState {
	wheel_base_m        f64
	max_wheel_speed_mps f64
	max_dt_s            f64
	noise_sigma         f64
	config_digest       DigestWords
mut:
	ig        engine.Integrator
	rng       &random.Rng = unsafe { nil }
	cur_state []f64
	cur_t     f64
	cur_vl    f64
	cur_vr    f64
}

// DiffDriveProvider is a deterministic planar differential-drive simulator implementing ProviderRef.
// Internal state is heap-pinned so moving DiffDriveProvider never invalidates ProviderRef.self.
// State: [x_m, y_m, theta_rad]; Control: [v_left_mps, v_right_mps].
// Single owner; call destroy() idempotently under -gc none.
pub struct DiffDriveProvider {
mut:
	state &DiffDriveState = unsafe { nil }
}

fn diff_drive_info(self voidptr) ProviderInfo {
	st := unsafe { &DiffDriveState(self) }
	unmodeled := if st.noise_sigma > 0.0 {
		'wheel slip, tire compliance, motor lag, terrain slope; seeded gaussian wheel-command actuation perturbation enabled'
	} else {
		'wheel slip, tire compliance, motor lag, terrain slope'
	}
	return ProviderInfo{
		provider_name:          'diff_drive_2d'
		provider_version:       '0.1.0'
		provider_config_digest: words_to_digest(st.config_digest)
		state_dim:              3
		control_dim:            2
		deterministic:          true
		sim_to_real_gap:        SimToRealGap{
			contact_model:           .none_kinematic
			actuation_model:         .saturated_torque
			sensor_noise_model:      .noiseless
			max_dt_s:                st.max_dt_s
			known_unmodeled_effects: unmodeled
		}
	}
}

fn diff_drive_reset(self voidptr, seed u64, algo random.Algorithm, initial_state []f64) ! {
	if self == unsafe { nil } {
		return errors.new_literal(err_invalid_provider, .invalid_input, 'nil diff drive provider state')
	}
	if initial_state.len != 3 {
		return errors.new_literal(err_invalid_scenario, .invalid_input, 'diff drive expects 3D initial state')
	}
	if !math.is_finite(initial_state[0]) || !math.is_finite(initial_state[1])
		|| !math.is_finite(initial_state[2]) {
		return errors.new_literal(err_nan_or_inf, .invalid_input, 'non-finite diff drive initial state')
	}
	mut st := unsafe { &DiffDriveState(self) }
	new_rng := random.seeded(random.seed_from_u64(seed), algo)!
	unsafe {
		*st.rng = new_rng
	}
	st.cur_state[0] = initial_state[0]
	st.cur_state[1] = initial_state[1]
	st.cur_state[2] = initial_state[2]
	st.cur_t = 0.0
	st.cur_vl = 0.0
	st.cur_vr = 0.0
}

fn diff_drive_deriv(t f64, y []f64, mut dy []f64, user_data voidptr) ! {
	_ = t
	st := unsafe { &DiffDriveState(user_data) }
	sum_v := st.cur_vl + st.cur_vr
	v := if math.is_inf(sum_v, 0) {
		0.5 * st.cur_vl + 0.5 * st.cur_vr
	} else {
		0.5 * sum_v
	}
	diff_v := st.cur_vr - st.cur_vl
	omega := if math.is_inf(diff_v, 0) {
		st.cur_vr / st.wheel_base_m - st.cur_vl / st.wheel_base_m
	} else {
		diff_v / st.wheel_base_m
	}
	dy[0] = v * math.cos(y[2])
	dy[1] = v * math.sin(y[2])
	dy[2] = omega
}

fn clamp_wheel_speed(v f64, limit f64) f64 {
	if v > limit {
		return limit
	}
	if v < -limit {
		return -limit
	}
	return v
}

fn diff_drive_step(self voidptr, step_index u32, dt_s f64, control []f64, mut out_state []f64) ! {
	_ = step_index
	if self == unsafe { nil } {
		return errors.new_literal(err_invalid_provider, .invalid_input, 'nil diff drive provider state')
	}
	if control.len != 2 || out_state.len != 3 {
		return errors.new_literal(err_invalid_scenario, .invalid_input, 'diff drive step dimension mismatch')
	}
	if !math.is_finite(control[0]) || !math.is_finite(control[1]) {
		return errors.new_literal(err_nan_or_inf, .invalid_input, 'non-finite wheel control speed')
	}
	if !math.is_finite(dt_s) {
		return errors.new_literal(err_nan_or_inf, .invalid_input, 'non-finite diff drive dt_s')
	}
	mut st := unsafe { &DiffDriveState(self) }
	if dt_s <= 0.0 || dt_s > st.max_dt_s {
		return errors.new_literal(err_provider_failed, .unavailable, 'diff drive invalid step size dt_s')
	}
	saved_rng := unsafe { *st.rng }
	mut vl := control[0]
	mut vr := control[1]
	if st.noise_sigma > 0.0 {
		n_l := st.rng.normal(0.0, st.noise_sigma) or {
			unsafe { *st.rng = saved_rng }
			errors.destroy_error(err)
			return errors.new_literal(err_provider_failed, .unavailable, 'diff drive noise draw failed')
		}
		n_r := st.rng.normal(0.0, st.noise_sigma) or {
			unsafe { *st.rng = saved_rng }
			errors.destroy_error(err)
			return errors.new_literal(err_provider_failed, .unavailable, 'diff drive noise draw failed')
		}
		vl += n_l
		vr += n_r
	}
	if !math.is_finite(vl) || !math.is_finite(vr) {
		unsafe { *st.rng = saved_rng }
		return errors.new_literal(err_nan_or_inf, .invalid_input, 'non-finite perturbed wheel speed')
	}
	st.cur_vl = clamp_wheel_speed(vl, st.max_wheel_speed_mps)
	st.cur_vr = clamp_wheel_speed(vr, st.max_wheel_speed_mps)
	_ = st.ig.step_into(st.cur_state, st.cur_t, dt_s, mut out_state, diff_drive_deriv, self) or {
		unsafe { *st.rng = saved_rng }
		code := errors.code_of(err)
		errors.destroy_error(err)
		if code == engine.err_stability_exceeded {
			return errors.new_literal(err_stability_exceeded, .conflict, 'diff drive stability exceeded')
		}
		if code == engine.err_nan_or_inf {
			return errors.new_literal(err_nan_or_inf, .invalid_input, 'diff drive non-finite state')
		}
		return errors.new_literal(err_provider_failed, .unavailable, 'diff drive integrator step failed')
	}
	st.cur_state[0] = out_state[0]
	st.cur_state[1] = out_state[1]
	st.cur_state[2] = out_state[2]
	st.cur_t += dt_s
}

// new_diff_drive_provider constructs a validated DiffDriveProvider with heap-pinned state.
pub fn new_diff_drive_provider(cfg DiffDriveConfig) !DiffDriveProvider {
	cfg.validate()!
	wb_q := cfg.wheel_base_m.convert(units.unit_meter()) or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_config, .invalid_input, 'wheel_base_m conversion failed')
	}
	wb_val := wb_q.value()
	mut h := simulation.new_hasher256()
	h.write_str('RSMT-DD-CFG-V1')
	h.write_f64_le(wb_val)
	h.write_f64_le(cfg.max_wheel_speed_mps)
	h.write_f64_le(cfg.max_dt_s)
	h.write_f64_le(cfg.noise_sigma)
	cfg_digest := h.sum()!
	mut ig := engine.new_integrator(engine.IntegratorConfig{
		method:         .rk4
		dim:            3
		nan_policy:     kernels.NanPolicy.reject
		alias_policy:   memory.AliasPolicy.forbid_overlap
		max_dt:         cfg.max_dt_s
		max_state_norm: 1e12
	})!
	mut ok := false
	defer {
		if !ok {
			ig.destroy()
		}
	}
	rng_val := random.seeded(random.seed_from_u64(0), .pcg32_v1)!
	mut rng := unsafe { &random.Rng(vcalloc(int(sizeof(random.Rng)))) }
	if rng == unsafe { nil } {
		return errors.new_literal(err_overflow, .invalid_input, 'diff drive rng allocation failed')
	}
	unsafe {
		*rng = rng_val
	}
	defer {
		if !ok {
			unsafe {
				free(rng)
			}
		}
	}
	cur_state := []f64{len: 3, cap: 3}
	st := &DiffDriveState{
		wheel_base_m:        wb_val
		max_wheel_speed_mps: cfg.max_wheel_speed_mps
		max_dt_s:            cfg.max_dt_s
		noise_sigma:         cfg.noise_sigma
		config_digest:       digest_to_words(cfg_digest)
		ig:                  ig
		rng:                 rng
		cur_state:           cur_state
		cur_t:               0.0
		cur_vl:              0.0
		cur_vr:              0.0
	}
	ok = true
	return DiffDriveProvider{
		state: st
	}
}

// is_initialized reports whether p was constructed by new_diff_drive_provider and not destroyed.
pub fn (p &DiffDriveProvider) is_initialized() bool {
	return p.state != unsafe { nil }
}

// as_provider_ref returns a borrowed ProviderRef pointing to p's heap-pinned state.
// Lifetime contract: p MUST outlive all run_scenario calls using the returned ProviderRef.
pub fn (p DiffDriveProvider) as_provider_ref() !ProviderRef {
	if p.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized diff drive provider')
	}
	return new_provider_ref(voidptr(p.state), diff_drive_info, diff_drive_reset, diff_drive_step)
}

// destroy frees the heap-pinned Integrator and state buffer idempotently under -gc none.
pub fn (mut p DiffDriveProvider) destroy() {
	if p.state != unsafe { nil } {
		unsafe {
			p.state.ig.destroy()
			if p.state.rng != unsafe { nil } {
				free(p.state.rng)
			}
			if p.state.cur_state.cap > 0 {
				p.state.cur_state.free()
			}
			free(p.state)
		}
	}
	p = DiffDriveProvider{}
}
