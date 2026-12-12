// Module engine provides a bounded deterministic discrete-event simulation (DES)
// engine with stable tie-break ordering, generational event cancellation, SI-unit
// scheduling, state.Revision tracking, and numerical ODE/symplectic integrators.
// Layer 1: depends on simulation + allowed lower layers only.
module engine

import base.clock as _
import base.context as bctx
import base.errors
import collections as _
import collections.slots
import collections.tree
import kernels.random
import kernels.units
import math as _
import memory as _
import simulation
import state

// Local stable error codes for module simulation.engine (241000..241999).
pub const err_invalid_config = 241001
pub const err_uninitialized = 241002
pub const err_past_time = 241003
pub const err_limit_exceeded = 241004
pub const err_not_found = 241005
pub const err_invalid_event = 241006
pub const err_invalid_model = 241007
pub const err_overflow = 241008
pub const err_nan_or_inf = 241009
pub const err_length_mismatch = 241010
pub const err_overlap_denied = 241011
pub const err_invalid_step_size = 241012
pub const err_unit_mismatch = 241013
pub const err_stability_exceeded = 241014
pub const err_canceled = 241015
pub const err_deadline_exceeded = 241016
pub const err_invalid_context = 241017
pub const err_closed = 241018
pub const err_model_failed = 241019
pub const err_reentrant_call = 241020

// TieBreakPolicy controls deterministic ordering of discrete events sharing the same timestamp.
// Zero value .unset fails closed with err_invalid_config.
pub enum TieBreakPolicy {
	unset
	priority_then_fifo
	fifo_only
}

// StepOutcome reports whether Simulation.step dispatched an event or found the queue empty.
// Zero value .unset is never returned on success.
pub enum StepOutcome {
	unset
	idle
	dispatched
}

// EngineConfig configures seed, PRNG algorithm, initial time, queue bounds, and tie-break policy.
pub struct EngineConfig {
pub:
	seed              u64
	rng_algorithm     random.Algorithm
	initial_time_ns   u64
	max_events        int
	max_payload_bytes int
	tie_break_policy  TieBreakPolicy
}

// validate verifies non-unset policies, positive max_events, and non-negative max_payload_bytes.
pub fn (c EngineConfig) validate() ! {
	if c.rng_algorithm == .unset || c.tie_break_policy == .unset || c.max_events <= 0
		|| c.max_payload_bytes < 0 {
		return errors.new_literal(err_invalid_config, .invalid_input, 'invalid engine config')
	}
}

// EventSpec is the borrowed input passed to Simulation.schedule.
pub struct EventSpec {
pub:
	time_ns   u64
	priority  i32
	kind      u32
	target_id u32
	payload   []u8
}

// EventView is a zero-allocation borrowed read-only view delivered to ModelRef during dispatch.
pub struct EventView {
pub:
	seq       u64
	time_ns   u64
	priority  i32
	kind      u32
	target_id u32
	payload   []u8
}

// EventHandle is an opaque generational handle paired with a non-repeating engine seq.
pub struct EventHandle {
	inner slots.Handle
	seq   u64
}

// is_valid reports whether h refers to a validly issued handle.
pub fn (h EventHandle) is_valid() bool {
	return h.inner.is_valid() && h.seq != 0
}

// equals reports whether h and other reference the exact same slot, generation, and seq.
pub fn (h EventHandle) equals(other EventHandle) bool {
	return h.inner.equals(other.inner) && h.seq == other.seq
}

// AdvanceReport summarizes the events dispatched and virtual horizon reached by Simulation.advance.
pub struct AdvanceReport {
pub:
	events_dispatched u64
	final_time_ns     u64
	hit_event_limit   bool
}

// EngineStats reports cumulative discrete-event engine counters.
pub struct EngineStats {
pub:
	scheduled   u64
	dispatched  u64
	canceled    u64
	compactions u64
	pending     int
}

// ModelVTableStepFn is the vtable step callback for ModelRef (self voidptr first).
pub type ModelVTableStepFn = fn (voidptr, mut Simulation, EventView) !

// ModelRef is a non-owning vtable handle to a deterministic discrete-event domain model.
// Lifetime contract: the backing model pointed to by self MUST outlive all step/advance calls.
pub struct ModelRef {
	self    voidptr           = unsafe { nil }
	step_fn ModelVTableStepFn = unsafe { nil }
}

// new_model_ref validates and constructs a non-owning ModelRef.
// Rejects nil step_fn with err_invalid_model.
pub fn new_model_ref(self voidptr, step_fn ModelVTableStepFn) !ModelRef {
	if step_fn == unsafe { nil } {
		return errors.new_literal(err_invalid_model, .invalid_input, 'model step_fn must not be nil')
	}
	return ModelRef{
		self:    self
		step_fn: step_fn
	}
}

// is_valid reports whether m carries a non-nil step_fn.
pub fn (m ModelRef) is_valid() bool {
	return m.step_fn != unsafe { nil }
}

struct HeapEventKey {
	time_ns  u64
	priority i32
	seq      u64
	handle   slots.Handle
}

struct ScheduledEvent {
mut:
	seq       u64
	time_ns   u64
	priority  i32
	kind      u32
	target_id u32
	payload   []u8
}

// Simulation is a bounded deterministic discrete-event simulation engine backed by
// simulation.VirtualClock, collections.tree.Heap, and collections.slots.SlotMap
// (.retire_slot wrap policy) with monotonic virtual time and state.Revision tracking.
// Invariant: whenever heap.len() > 0, heap.peek() is a LIVE event.
// Single owner; call destroy() idempotently under -gc none.
pub struct Simulation {
	cfg         EngineConfig
	initialized bool
mut:
	vclock          simulation.VirtualClock
	rev             state.Revision
	rng             random.Rng
	heap            tree.Heap[HeapEventKey]
	store           slots.SlotMap[ScheduledEvent]
	next_seq        u64
	scheduled_cnt   u64
	dispatched_cnt  u64
	canceled_cnt    u64
	compact_cnt     u64
	dispatching     bool
	destroy_pending bool
}

// new_simulation constructs a bounded discrete-event Simulation after validating cfg.
pub fn new_simulation(cfg EngineConfig) !Simulation {
	cfg.validate()!
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// is_initialized reports whether s was constructed by new_simulation and not destroyed.
pub fn (s &Simulation) is_initialized() bool {
	return s.initialized
}

// now_ns returns the current monotonic virtual simulation time in nanoseconds.
pub fn (s &Simulation) now_ns() u64 {
	return s.vclock.now_ns()
}

// clock_monotonic_source returns a borrowed bctx.MonotonicClockRef bound to s's VirtualClock.
// Lifetime contract: s MUST outlive every Context/WheelScheduler referencing this source.
pub fn (s &Simulation) clock_monotonic_source() !bctx.MonotonicClockRef {
	if !s.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized simulation')
	}
	return s.vclock.monotonic_source()
}

// revision returns the monotonic state.Revision incremented on each dispatched event.
pub fn (s &Simulation) revision() state.Revision {
	return s.rev
}

// pending_count returns the number of live (non-canceled) events currently scheduled in s.
pub fn (s &Simulation) pending_count() int {
	if !s.initialized {
		return 0
	}
	return s.store.len()
}

// next_event_ns returns the earliest live event timestamp, or none if no live events exist.
// Pure O(1) read-only lookup guaranteed by the top-of-heap-always-live invariant.
pub fn (s &Simulation) next_event_ns() ?u64 {
	return none
}

// next_random_u64 draws a deterministic u64 from s's seeded PRNG.
pub fn (mut s Simulation) next_random_u64() !u64 {
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// next_random_f64_unit draws a deterministic f64 in [0, 1) from s's seeded PRNG.
pub fn (mut s Simulation) next_random_f64_unit() !f64 {
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// schedule inserts spec into s's bounded priority queue and returns its EventHandle.
// Rejects past timestamps (spec.time_ns < now_ns()) with err_past_time, oversized payloads,
// or full live capacity with err_limit_exceeded atomically. Automatically compacts dead
// canceled tombstones before failing capacity checks.
pub fn (mut s Simulation) schedule(spec EventSpec) !EventHandle {
	_ = spec
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// schedule_after schedules an event at now_ns() + delay_ns (checked u64 addition).
pub fn (mut s Simulation) schedule_after(delay_ns u64, priority i32, kind u32, target_id u32, payload []u8) !EventHandle {
	_ = delay_ns
	_ = priority
	_ = kind
	_ = target_id
	_ = payload
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// schedule_after_quantity converts a non-negative SI time Quantity into nanoseconds using
// deterministic nearest-nanosecond rounding (math.round) after validating finite seconds in
// [0, 2^64 - 1024) nanoseconds, then schedules an event at now_ns() + dt_ns.
// Rejects non-time dimensions with err_unit_mismatch and negative/overflow values with
// err_invalid_event / err_overflow.
pub fn (mut s Simulation) schedule_after_quantity(dt units.Quantity, priority i32, kind u32, target_id u32, payload []u8) !EventHandle {
	_ = dt
	_ = priority
	_ = kind
	_ = target_id
	_ = payload
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// cancel removes a live scheduled event identified by h and strips any newly-dead top heap items.
// Fails with err_invalid_event on uninitialized or cross-engine handles; returns true if
// canceled and false if already dispatched (including the currently executing event) or already canceled.
pub fn (mut s Simulation) cancel(h EventHandle) !bool {
	_ = h
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// step checks ctx, detaches the next live event in deterministic tie-break order (so its
// payload stays valid even if model schedules/cancels and slot capacity is immediately freed),
// advances VirtualClock monotonically to ev.time_ns, increments revision(), and invokes model.
// Rejects re-entrant calls from inside a model callback with err_reentrant_call (241020).
// Returns .idle when no live events remain.
pub fn (mut s Simulation) step(mut ctx bctx.Context, model ModelRef) !StepOutcome {
	_ = ctx
	_ = model
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// advance dispatches all live events with time_ns <= until_ns (up to max_dispatch) while
// checking ctx before each event. Advances VirtualClock to until_ns if all due events complete
// within max_dispatch; otherwise stops cleanly and sets AdvanceReport.hit_event_limit = true.
// Rejects until_ns < now_ns() with err_past_time, max_dispatch == 0 with err_invalid_config,
// and re-entrant calls with err_reentrant_call atomically.
pub fn (mut s Simulation) advance(mut ctx bctx.Context, until_ns u64, max_dispatch u64, model ModelRef) !AdvanceReport {
	_ = ctx
	_ = until_ns
	_ = max_dispatch
	_ = model
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// advance_traced behaves identically to advance while recording each dispatched event as a
// simulation.TraceEntryKind.event_dispatch entry into trace (preflighting trace capacity
// before each event dispatch).
pub fn (mut s Simulation) advance_traced(mut ctx bctx.Context, until_ns u64, max_dispatch u64, model ModelRef, mut trace simulation.Trace) !AdvanceReport {
	_ = ctx
	_ = until_ns
	_ = max_dispatch
	_ = model
	_ = trace
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// stats returns cumulative discrete-event counters for s.
pub fn (s &Simulation) stats() EngineStats {
	return EngineStats{
		scheduled:   s.scheduled_cnt
		dispatched:  s.dispatched_cnt
		canceled:    s.canceled_cnt
		compactions: s.compact_cnt
		pending:     s.pending_count()
	}
}

// destroy frees all queued event payloads, heap, and slot map idempotently under -gc none.
pub fn (mut s Simulation) destroy() {
	s = Simulation{}
}
