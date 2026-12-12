// Two deterministic reference ProviderRef implementations built on simulation.engine.Integrator
// and kernels.units: PointMassProvider (1D damped spring-mass) and DiffDriveProvider
// (planar differential-drive mobile robot with optional seeded actuation noise).
module robotics_sim

import base.errors
import kernels as _
import kernels.random
import kernels.units
import math
import memory as _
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
	config_digest [32]u8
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

// new_point_mass_provider constructs a validated PointMassProvider with heap-pinned state.
pub fn new_point_mass_provider(cfg PointMassConfig) !PointMassProvider {
	cfg.validate()!
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// is_initialized reports whether p was constructed by new_point_mass_provider and not destroyed.
pub fn (p &PointMassProvider) is_initialized() bool {
	return p.state != unsafe { nil }
}

// as_provider_ref returns a borrowed ProviderRef pointing to p's heap-pinned state.
// Lifetime contract: p MUST outlive all run_scenario calls using the returned ProviderRef.
pub fn (p &PointMassProvider) as_provider_ref() !ProviderRef {
	if p.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized point mass provider')
	}
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// destroy frees the heap-pinned Integrator and state buffer idempotently under -gc none.
pub fn (mut p PointMassProvider) destroy() {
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
	config_digest       [32]u8
mut:
	ig        engine.Integrator
	rng       random.Rng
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

// new_diff_drive_provider constructs a validated DiffDriveProvider with heap-pinned state.
pub fn new_diff_drive_provider(cfg DiffDriveConfig) !DiffDriveProvider {
	cfg.validate()!
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// is_initialized reports whether p was constructed by new_diff_drive_provider and not destroyed.
pub fn (p &DiffDriveProvider) is_initialized() bool {
	return p.state != unsafe { nil }
}

// as_provider_ref returns a borrowed ProviderRef pointing to p's heap-pinned state.
// Lifetime contract: p MUST outlive all run_scenario calls using the returned ProviderRef.
pub fn (p &DiffDriveProvider) as_provider_ref() !ProviderRef {
	if p.state == unsafe { nil } {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized diff drive provider')
	}
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// destroy frees the heap-pinned Integrator and state buffer idempotently under -gc none.
pub fn (mut p DiffDriveProvider) destroy() {
	p = DiffDriveProvider{}
}
