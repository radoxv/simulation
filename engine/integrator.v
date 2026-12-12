// Deterministic numerical ODE and symplectic integrators with pre-allocated
// zero-allocation step workspaces and error-atomic NaN/stability enforcement.
module engine

import base.errors
import kernels
import kernels.numeric as _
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
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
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

// step_into advances state at time t by step dt into caller-provided dst using deriv.
// Reserved strictly for .euler and .rk4 (calling on .symplectic_euler/.velocity_verlet fails
// with err_invalid_config; use step_hamiltonian_into for separable Hamiltonian systems).
// Rejects t + dt <= t (underflowing dt) with err_invalid_step_size (241012).
// Error-atomic: validates inputs, aliasing, derivatives, finiteness, and max_state_norm
// in scratch buffers BEFORE writing into dst.
pub fn (mut ig Integrator) step_into(state []f64, t f64, dt f64, mut dst []f64, deriv DerivativeFn, user_data voidptr) !StepDiagnostics {
	_ = state
	_ = t
	_ = dt
	_ = dst
	_ = deriv
	_ = user_data
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// step_hamiltonian_into advances a separable Hamiltonian state [q..., v...] at time t by dt
// into caller-provided dst using accel(t, q, mut out_a, user_data).
// Reserved strictly for .symplectic_euler and .velocity_verlet (calling on .euler/.rk4 fails
// with err_invalid_config). Rejects t + dt <= t with err_invalid_step_size. Error-atomic on dst.
pub fn (mut ig Integrator) step_hamiltonian_into(state []f64, t f64, dt f64, mut dst []f64, accel HamiltonianAccelFn, user_data voidptr) !StepDiagnostics {
	_ = state
	_ = t
	_ = dt
	_ = dst
	_ = accel
	_ = user_data
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// step_quantity_into converts SI time Quantities t and dt to seconds and delegates to step_into.
// Rejects non-time dimensions with err_unit_mismatch.
pub fn (mut ig Integrator) step_quantity_into(state []f64, t units.Quantity, dt units.Quantity, mut dst []f64, deriv DerivativeFn, user_data voidptr) !StepDiagnostics {
	_ = state
	_ = t
	_ = dt
	_ = dst
	_ = deriv
	_ = user_data
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// destroy frees all pre-allocated scratch buffers idempotently under -gc none.
pub fn (mut ig Integrator) destroy() {
	ig = Integrator{}
}
