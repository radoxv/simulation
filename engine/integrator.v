// Deterministic numerical ODE and symplectic integrators with pre-allocated
// zero-allocation step workspaces and error-atomic NaN/stability enforcement.
module engine

import base.errors
import kernels
import kernels.numeric
import kernels.units
import math
import memory

// IntegratorMethod selects the numerical integration scheme.
// Zero value .unset fails closed with err_invalid_config.
pub enum IntegratorMethod {
	unset
	euler
	rk4
	symplectic_euler
	velocity_verlet
}

// IntegratorConfig configures integration method, state dimension, NaN/alias policies,
// maximum step size, and explicit stability norm ceiling.
pub struct IntegratorConfig {
pub:
	method         IntegratorMethod
	dim            int
	nan_policy     kernels.NanPolicy
	alias_policy   memory.AliasPolicy
	max_dt         f64
	max_state_norm f64
}

// validate checks method, dim (even >= 2 for symplectic schemes, bounded workspace bytes),
// .reject nan_policy, explicit alias_policy, and positive finite max_dt / max_state_norm.
pub fn (c IntegratorConfig) validate() ! {
	if c.method == .unset || c.dim <= 0 || c.nan_policy != .reject || c.alias_policy == .unset {
		return errors.new_literal(err_invalid_config, .invalid_input, 'invalid integrator config')
	}
	if !memory.check_array_metadata_cap(c.dim, u64(sizeof(f64))) {
		return errors.new_literal(err_invalid_config, .invalid_input, 'integrator dim exceeds representable array bounds')
	}
	if (c.method == .symplectic_euler || c.method == .velocity_verlet) && (c.dim < 2 || c.dim % 2 != 0) {
		return errors.new_literal(err_invalid_config, .invalid_input, 'symplectic integrator requires even dim >= 2')
	}
	if math.is_nan(c.max_dt) || math.is_inf(c.max_dt, 0) || c.max_dt <= 0.0
		|| math.is_nan(c.max_state_norm) || math.is_inf(c.max_state_norm, 0)
		|| c.max_state_norm <= 0.0 {
		return errors.new_literal(err_invalid_config, .invalid_input, 'invalid integrator limits')
	}
}

// StepDiagnostics reports numerical diagnostics for a completed integration step.
pub struct StepDiagnostics {
pub:
	next_t        f64
	state_norm_l2 f64
	delta_norm_l2 f64
	evals_count   int
}

// DerivativeFn computes dy/dt = f(t, y) into out_dy. user_data is always last.
pub type DerivativeFn = fn (f64, []f64, mut []f64, voidptr) !

// HamiltonianAccelFn computes acceleration a = d^2q/dt^2 = f(t, q) into out_accel (len == dim/2).
pub type HamiltonianAccelFn = fn (f64, []f64, mut []f64, voidptr) !

// Integrator holds pre-allocated scratch workspaces for zero-allocation ODE stepping.
// Single owner; call destroy() idempotently under -gc none.
pub struct Integrator {
	cfg         IntegratorConfig
	initialized bool
mut:
	k1    []f64
	k2    []f64
	k3    []f64
	k4    []f64
	tmp   []f64
	q_tmp []f64
	a0    []f64
	a1    []f64
}

// new_integrator constructs an Integrator with pre-allocated scratch buffers after validating cfg.
pub fn new_integrator(cfg IntegratorConfig) !Integrator {
	cfg.validate()!
	k1 := []f64{len: cfg.dim, cap: cfg.dim}
	k2 := []f64{len: cfg.dim, cap: cfg.dim}
	k3 := []f64{len: cfg.dim, cap: cfg.dim}
	k4 := []f64{len: cfg.dim, cap: cfg.dim}
	tmp := []f64{len: cfg.dim, cap: cfg.dim}
	is_symp := cfg.method == .symplectic_euler || cfg.method == .velocity_verlet
	half := if is_symp { cfg.dim / 2 } else { 0 }
	q_tmp := if is_symp { []f64{len: half, cap: half} } else { []f64{} }
	a0 := if is_symp { []f64{len: half, cap: half} } else { []f64{} }
	a1 := if is_symp { []f64{len: half, cap: half} } else { []f64{} }
	return Integrator{
		cfg:         cfg
		initialized: true
		k1:          k1
		k2:          k2
		k3:          k3
		k4:          k4
		tmp:         tmp
		q_tmp:       q_tmp
		a0:          a0
		a1:          a1
	}
}

// is_initialized reports whether ig was constructed by new_integrator and not destroyed.
pub fn (ig &Integrator) is_initialized() bool {
	return ig.initialized
}

// method returns the configured IntegratorMethod.
pub fn (ig &Integrator) method() IntegratorMethod {
	return ig.cfg.method
}

// dim returns the configured state vector dimension.
pub fn (ig &Integrator) dim() int {
	return ig.cfg.dim
}

fn slices_overlap(a []f64, b []f64) bool {
	if a.len == 0 || b.len == 0 {
		return false
	}
	a_start := u64(a.data)
	a_end := a_start + u64(a.len) * u64(sizeof(f64))
	b_start := u64(b.data)
	b_end := b_start + u64(b.len) * u64(sizeof(f64))
	return a_start < b_end && b_start < a_end
}

fn check_all_finite(xs []f64) ! {
	for x in xs {
		if !math.is_finite(x) {
			return errors.new_literal(err_nan_or_inf, .invalid_input, 'non-finite float in state or derivative')
		}
	}
}

fn (ig &Integrator) validate_step_common(state []f64, t f64, dt f64, dst []f64) !f64 {
	if !ig.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized integrator')
	}
	if state.len != ig.cfg.dim || dst.len != ig.cfg.dim {
		return errors.new_literal(err_length_mismatch, .invalid_input, 'state or dst length mismatch')
	}
	if !math.is_finite(t) || !math.is_finite(dt) {
		return errors.new_literal(err_nan_or_inf, .invalid_input, 'non-finite t or dt')
	}
	if dt <= 0.0 || dt > ig.cfg.max_dt {
		return errors.new_literal(err_invalid_step_size, .invalid_input, 'invalid step size dt')
	}
	next_t := t + dt
	if !math.is_finite(next_t) {
		return errors.new_literal(err_nan_or_inf, .invalid_input, 'non-finite t + dt')
	}
	if next_t <= t {
		return errors.new_literal(err_invalid_step_size, .invalid_input, 'underflowing step size dt')
	}
	if ig.cfg.alias_policy == .forbid_overlap && slices_overlap(state, dst) {
		return errors.new_literal(err_overlap_denied, .invalid_input, 'state and dst slices overlap')
	}
	check_all_finite(state)!
	return next_t
}

fn (mut ig Integrator) finalize_step(state []f64, next_t f64, mut dst []f64, evals int) !StepDiagnostics {
	check_all_finite(ig.tmp)!
	state_norm := numeric.norm_l2(ig.tmp, .reject) or {
		errors.destroy_error(err)
		return errors.new_literal(err_nan_or_inf, .invalid_input, 'non-finite post-step state norm')
	}
	if state_norm > ig.cfg.max_state_norm {
		return errors.new_literal(err_stability_exceeded, .conflict, 'post-step state norm exceeds max_state_norm')
	}
	for i in 0 .. ig.cfg.dim {
		ig.k1[i] = ig.tmp[i] - state[i]
	}
	delta_norm := numeric.norm_l2(ig.k1, .reject) or {
		errors.destroy_error(err)
		return errors.new_literal(err_nan_or_inf, .invalid_input, 'non-finite delta norm')
	}
	for i in 0 .. ig.cfg.dim {
		dst[i] = ig.tmp[i]
	}
	return StepDiagnostics{
		next_t:        next_t
		state_norm_l2: state_norm
		delta_norm_l2: delta_norm
		evals_count:   evals
	}
}

// step_into advances state at time t by step dt into caller-provided dst using deriv.
// Reserved strictly for .euler and .rk4 (calling on .symplectic_euler/.velocity_verlet fails
// with err_invalid_config; use step_hamiltonian_into for separable Hamiltonian systems).
// Rejects t + dt <= t (underflowing dt) with err_invalid_step_size (241012).
// Error-atomic: validates inputs, aliasing, derivatives, finiteness, and max_state_norm
// in scratch buffers BEFORE writing into dst.
pub fn (mut ig Integrator) step_into(state []f64, t f64, dt f64, mut dst []f64, deriv DerivativeFn, user_data voidptr) !StepDiagnostics {
	if !ig.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized integrator')
	}
	if ig.cfg.method != .euler && ig.cfg.method != .rk4 {
		return errors.new_literal(err_invalid_config, .invalid_input, 'step_into requires .euler or .rk4')
	}
	if deriv == unsafe { nil } {
		return errors.new_literal(err_invalid_config, .invalid_input, 'derivative callback must not be nil')
	}
	next_t := ig.validate_step_common(state, t, dt, dst)!
	dim := ig.cfg.dim
	if ig.cfg.method == .euler {
		deriv(t, state, mut ig.k1, user_data)!
		check_all_finite(ig.k1)!
		for i in 0 .. dim {
			ig.tmp[i] = state[i] + dt * ig.k1[i]
		}
		return ig.finalize_step(state, next_t, mut dst, 1)
	}
	deriv(t, state, mut ig.k1, user_data)!
	check_all_finite(ig.k1)!
	half_dt := 0.5 * dt
	t_mid := t + half_dt
	for i in 0 .. dim {
		ig.tmp[i] = state[i] + half_dt * ig.k1[i]
	}
	check_all_finite(ig.tmp)!
	deriv(t_mid, ig.tmp, mut ig.k2, user_data)!
	check_all_finite(ig.k2)!
	for i in 0 .. dim {
		ig.tmp[i] = state[i] + half_dt * ig.k2[i]
	}
	check_all_finite(ig.tmp)!
	deriv(t_mid, ig.tmp, mut ig.k3, user_data)!
	check_all_finite(ig.k3)!
	for i in 0 .. dim {
		ig.tmp[i] = state[i] + dt * ig.k3[i]
	}
	check_all_finite(ig.tmp)!
	deriv(next_t, ig.tmp, mut ig.k4, user_data)!
	check_all_finite(ig.k4)!
	for i in 0 .. dim {
		ig.tmp[i] = state[i] + rk4_weighted_inc(dt, ig.k1[i], ig.k2[i], ig.k3[i], ig.k4[i])
	}
	return ig.finalize_step(state, next_t, mut dst, 4)
}

const f64_min_normal = 2.2250738585072014e-308

@[inline]
fn rk4_weighted_inc(dt f64, k1 f64, k2 f64, k3 f64, k4 f64) f64 {
	p1 := dt * k1
	p2 := dt * k2
	p3 := dt * k3
	p4 := dt * k4
	sub_thresh := 6.0 * f64_min_normal
	// Fast path: every non-zero dt*k stays normal after dividing by 6 -> bit-exact legacy result.
	if (p1 == 0.0 || math.abs(p1) >= sub_thresh) && (p2 == 0.0 || math.abs(p2) >= sub_thresh)
		&& (p3 == 0.0 || math.abs(p3) >= sub_thresh) && (p4 == 0.0 || math.abs(p4) >= sub_thresh)
		&& math.is_finite(p1) && math.is_finite(p2) && math.is_finite(p3) && math.is_finite(p4) {
		return p1 / 6.0 + p2 / 3.0 + p3 / 3.0 + p4 / 6.0
	}
	// Prefer summing derivatives first so tiny dt does not discard mixed subnormal dt*k_i terms.
	k_sum := k1 + 2.0 * k2 + 2.0 * k3 + k4
	if math.is_finite(k_sum) {
		if k_sum == 0.0 {
			return 0.0
		}
		if math.abs(k_sum) >= sub_thresh {
			res := dt * (k_sum / 6.0)
			if math.is_finite(res) {
				return res
			}
		} else {
			// Subnormal k_sum: shift exponent up by 54 bits before /6 and *dt to avoid rounding loss.
			scaled := dt * (math.ldexp(k_sum, 54) / 6.0)
			if math.is_finite(scaled) {
				return math.ldexp(scaled, -54)
			}
		}
	}
	p_sum := p1 + 2.0 * p2 + 2.0 * p3 + p4
	if math.is_finite(p_sum) {
		return p_sum / 6.0
	}
	return p1 / 6.0 + p2 / 3.0 + p3 / 3.0 + p4 / 6.0
}

@[inline]
fn verlet_pos_accel_term(dt f64, half_dt2 f64, a0 f64) f64 {
	// Fast path: normal finite half_dt2 -> bit-exact legacy expression (including -0.0 sign).
	if math.is_finite(half_dt2) && half_dt2 >= f64_min_normal {
		term := half_dt2 * a0
		if math.is_finite(term) {
			return term
		}
	}
	if a0 == 0.0 {
		return a0
	}
	dt_a0 := dt * a0
	if math.is_finite(dt_a0) && math.abs(dt_a0) >= f64_min_normal {
		half_dt := 0.5 * dt
		if half_dt >= f64_min_normal {
			return half_dt * dt_a0
		}
		return (0.5 * dt_a0) * dt
	}
	return half_dt2 * a0
}

@[inline]
fn verlet_vel_accel_term(dt f64, half_dt f64, a0 f64, a1 f64) f64 {
	a_sum := a0 + a1
	// Fast path: finite a_sum and normal half_dt -> bit-exact legacy expression.
	if math.is_finite(a_sum) && half_dt >= f64_min_normal {
		term := half_dt * a_sum
		if math.is_finite(term) {
			return term
		}
	}
	if half_dt >= f64_min_normal {
		t0 := half_dt * a0
		t1 := half_dt * a1
		if math.is_finite(t0) && math.is_finite(t1) {
			return t0 + t1
		}
	}
	// Subnormal half_dt (< f64_min_normal): avoid rounding 0.5*dt before multiplying.
	if math.is_finite(a_sum) {
		if math.abs(a_sum) >= 2.0 * f64_min_normal {
			return dt * (0.5 * a_sum)
		}
		return 0.5 * (dt * a_sum)
	}
	return dt * (0.5 * a0 + 0.5 * a1)
}

// step_hamiltonian_into advances a separable Hamiltonian state [q..., v...] at time t by dt
// into caller-provided dst using accel(t, q, mut out_a, user_data).
// Reserved strictly for .symplectic_euler and .velocity_verlet (calling on .euler/.rk4 fails
// with err_invalid_config). Rejects t + dt <= t with err_invalid_step_size. Error-atomic on dst.
pub fn (mut ig Integrator) step_hamiltonian_into(state []f64, t f64, dt f64, mut dst []f64, accel HamiltonianAccelFn, user_data voidptr) !StepDiagnostics {
	if !ig.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized integrator')
	}
	if ig.cfg.method != .symplectic_euler && ig.cfg.method != .velocity_verlet {
		return errors.new_literal(err_invalid_config, .invalid_input, 'step_hamiltonian_into requires .symplectic_euler or .velocity_verlet')
	}
	if accel == unsafe { nil } {
		return errors.new_literal(err_invalid_config, .invalid_input, 'acceleration callback must not be nil')
	}
	next_t := ig.validate_step_common(state, t, dt, dst)!
	dim := ig.cfg.dim
	half := dim / 2
	q := state[..half]
	v := state[half..dim]
	if ig.cfg.method == .symplectic_euler {
		accel(t, q, mut ig.a0, user_data)!
		check_all_finite(ig.a0)!
		for i in 0 .. half {
			v_next := v[i] + dt * ig.a0[i]
			ig.tmp[half + i] = v_next
			ig.tmp[i] = q[i] + dt * v_next
		}
		return ig.finalize_step(state, next_t, mut dst, 1)
	}
	accel(t, q, mut ig.a0, user_data)!
	check_all_finite(ig.a0)!
	half_dt2 := 0.5 * dt * dt
	for i in 0 .. half {
		ig.q_tmp[i] = q[i] + dt * v[i] + verlet_pos_accel_term(dt, half_dt2, ig.a0[i])
	}
	check_all_finite(ig.q_tmp)!
	accel(next_t, ig.q_tmp, mut ig.a1, user_data)!
	check_all_finite(ig.a1)!
	half_dt := 0.5 * dt
	for i in 0 .. half {
		ig.tmp[i] = ig.q_tmp[i]
		ig.tmp[half + i] = v[i] + verlet_vel_accel_term(dt, half_dt, ig.a0[i], ig.a1[i])
	}
	return ig.finalize_step(state, next_t, mut dst, 2)
}

// step_quantity_into converts SI time Quantities t and dt to seconds and delegates to step_into.
// Rejects non-time dimensions with err_unit_mismatch.
pub fn (mut ig Integrator) step_quantity_into(state []f64, t units.Quantity, dt units.Quantity, mut dst []f64, deriv DerivativeFn, user_data voidptr) !StepDiagnostics {
	if !ig.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized integrator')
	}
	sec_unit := units.unit_second()
	if !t.is_valid() || !dt.is_valid() || !t.unit().dimension().equals(sec_unit.dimension())
		|| !dt.unit().dimension().equals(sec_unit.dimension()) {
		return errors.new_literal(err_unit_mismatch, .invalid_input, 't and dt must have SI time dimension')
	}
	t_s := t.convert(sec_unit) or {
		errors.destroy_error(err)
		return errors.new_literal(err_nan_or_inf, .invalid_input, 't quantity conversion overflow')
	}
	dt_s := dt.convert(sec_unit) or {
		errors.destroy_error(err)
		return errors.new_literal(err_nan_or_inf, .invalid_input, 'dt quantity conversion overflow')
	}
	return ig.step_into(state, t_s.value(), dt_s.value(), mut dst, deriv, user_data)
}

// destroy frees all pre-allocated scratch buffers idempotently under -gc none.
pub fn (mut ig Integrator) destroy() {
	unsafe {
		if ig.k1.cap > 0 {
			ig.k1.free()
		}
		if ig.k2.cap > 0 {
			ig.k2.free()
		}
		if ig.k3.cap > 0 {
			ig.k3.free()
		}
		if ig.k4.cap > 0 {
			ig.k4.free()
		}
		if ig.tmp.cap > 0 {
			ig.tmp.free()
		}
		if ig.q_tmp.cap > 0 {
			ig.q_tmp.free()
		}
		if ig.a0.cap > 0 {
			ig.a0.free()
		}
		if ig.a1.cap > 0 {
			ig.a1.free()
		}
	}
	ig = Integrator{}
}
