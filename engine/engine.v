// Module engine provides a bounded deterministic discrete-event simulation (DES)
// engine with stable tie-break ordering, generational event cancellation, SI-unit
// scheduling, state.Revision tracking, and numerical ODE/symplectic integrators.
// Layer 1: depends on simulation + allowed lower layers only.
module engine

import base.clock
import base.context as bctx
import base.errors
import collections
import collections.slots
import collections.tree
import kernels.random
import kernels.units
import math
import memory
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
	rng             &random.Rng = unsafe { nil }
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

fn cmp_priority_then_fifo(a HeapEventKey, b HeapEventKey) int {
	if a.time_ns < b.time_ns {
		return -1
	}
	if a.time_ns > b.time_ns {
		return 1
	}
	if a.priority < b.priority {
		return -1
	}
	if a.priority > b.priority {
		return 1
	}
	if a.seq < b.seq {
		return -1
	}
	if a.seq > b.seq {
		return 1
	}
	return 0
}

fn cmp_fifo_only(a HeapEventKey, b HeapEventKey) int {
	if a.time_ns < b.time_ns {
		return -1
	}
	if a.time_ns > b.time_ns {
		return 1
	}
	if a.seq < b.seq {
		return -1
	}
	if a.seq > b.seq {
		return 1
	}
	return 0
}

// new_simulation constructs a bounded discrete-event Simulation after validating cfg.
pub fn new_simulation(cfg EngineConfig) !Simulation {
	cfg.validate()!
	init_ts := clock.new_timestamp(1_700_000_000, 0, 0, .utc_z, 0, .manual)!
	mut vclock := simulation.new_virtual_clock(simulation.VirtualClockConfig{
		initial_wall:     init_ts
		initial_mono_ns:  cfg.initial_time_ns
		max_advance_ns:   u64(max_i64)
		wall_skew_policy: .forbid_wall_jumps
	})!
	mut ok := false
	defer {
		if !ok {
			vclock.destroy()
		}
	}
	rng_val := random.seeded(random.seed_from_u64(cfg.seed), cfg.rng_algorithm)!
	mut rng := unsafe { &random.Rng(vcalloc(int(sizeof(random.Rng)))) }
	if rng == unsafe { nil } {
		return errors.new_literal(err_overflow, .invalid_input, 'rng allocation failed')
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
	mut store := slots.new_slot_map[ScheduledEvent](slots.SlotMapConfig{
		capacity:       cfg.max_events
		max_generation: max_u32
		wrap_policy:    .retire_slot
	})!
	defer {
		if !ok {
			store.destroy()
		}
	}
	heap_max := if cfg.max_events <= max_int / 2 { cfg.max_events * 2 } else { cfg.max_events }
	cmp_fn := if cfg.tie_break_policy == .priority_then_fifo {
		collections.CompareFn[HeapEventKey](cmp_priority_then_fifo)
	} else {
		collections.CompareFn[HeapEventKey](cmp_fifo_only)
	}
	mut heap := tree.new_heap[HeapEventKey](tree.HeapConfig{
		initial_cap: cfg.max_events
		max_cap:     heap_max
	}, cmp_fn)!
	defer {
		if !ok {
			heap.destroy()
		}
	}
	ok = true
	return Simulation{
		cfg:         cfg
		initialized: true
		vclock:      vclock
		rev:         state.new_revision(0)
		rng:         rng
		heap:        heap
		store:       store
		next_seq:    1
	}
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

fn (mut s Simulation) strip_dead_top() {
	for {
		if top := s.heap.peek() {
			if ev := s.store.get(top.handle) {
				if ev.seq == top.seq {
					return
				}
			}
			_ = s.heap.pop()
		} else {
			return
		}
	}
}

fn (mut s Simulation) advance_vclock_to(target_ns u64) ! {
	for s.vclock.now_ns() < target_ns {
		cur := s.vclock.now_ns()
		diff := target_ns - cur
		if diff <= u64(max_i64) {
			_ = s.vclock.advance_to_ns(target_ns)!
		} else {
			_ = s.vclock.advance_ns(u64(max_i64))!
		}
	}
}

fn (mut s Simulation) compact_heap() ! {
	cmp_fn := if s.cfg.tie_break_policy == .priority_then_fifo {
		collections.CompareFn[HeapEventKey](cmp_priority_then_fifo)
	} else {
		collections.CompareFn[HeapEventKey](cmp_fifo_only)
	}
	heap_max := if s.cfg.max_events <= max_int / 2 {
		s.cfg.max_events * 2
	} else {
		s.cfg.max_events
	}
	mut new_heap := tree.new_heap[HeapEventKey](tree.HeapConfig{
		initial_cap: s.cfg.max_events
		max_cap:     heap_max
	}, cmp_fn)!
	mut ok := false
	defer {
		if !ok {
			new_heap.destroy()
		}
	}
	mut it := s.store.iter()
	for {
		if entry := it.next() {
			new_heap.push(HeapEventKey{
				time_ns:  entry.value.time_ns
				priority: entry.value.priority
				seq:      entry.value.seq
				handle:   entry.handle
			})!
		} else {
			break
		}
	}
	ok = true
	s.heap.destroy()
	s.heap = new_heap
	s.compact_cnt++
}

fn map_ctx_err(err IError) IError {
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

// next_event_ns returns the earliest live event timestamp, or none if no live events exist.
// Pure O(1) read-only lookup guaranteed by the top-of-heap-always-live invariant.
pub fn (s &Simulation) next_event_ns() ?u64 {
	if !s.initialized {
		return none
	}
	if top := s.heap.peek() {
		return top.time_ns
	}
	return none
}

// next_random_u64 draws a deterministic u64 from s's seeded PRNG.
pub fn (mut s Simulation) next_random_u64() !u64 {
	if !s.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized simulation')
	}
	return s.rng.next_u64()!
}

// next_random_f64_unit draws a deterministic f64 in [0, 1) from s's seeded PRNG.
pub fn (mut s Simulation) next_random_f64_unit() !f64 {
	if !s.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized simulation')
	}
	return s.rng.next_f64_unit()!
}

// schedule inserts spec into s's bounded priority queue and returns its EventHandle.
// Rejects past timestamps (spec.time_ns < now_ns()) with err_past_time, oversized payloads,
// or full live capacity with err_limit_exceeded atomically. Automatically compacts dead
// canceled tombstones before failing capacity checks.
pub fn (mut s Simulation) schedule(spec EventSpec) !EventHandle {
	if !s.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized simulation')
	}
	if spec.time_ns < s.now_ns() {
		return errors.new_literal(err_past_time, .invalid_input, 'cannot schedule event in the past')
	}
	if spec.payload.len > s.cfg.max_payload_bytes {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'event payload exceeds max_payload_bytes')
	}
	if s.next_seq == max_u64 {
		return errors.new_literal(err_overflow, .invalid_input, 'event sequence overflow')
	}
	if s.store.len() >= s.cfg.max_events || s.store.free_count() == 0 {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'simulation event queue is full')
	}
	if s.heap.len() >= s.heap.max_cap() {
		s.compact_heap()!
	}
	mut payload_copy := []u8{len: spec.payload.len, cap: spec.payload.len}
	if spec.payload.len > 0 {
		copy(mut payload_copy, spec.payload)
	}
	seq := s.next_seq
	ev := ScheduledEvent{
		seq:       seq
		time_ns:   spec.time_ns
		priority:  spec.priority
		kind:      spec.kind
		target_id: spec.target_id
		payload:   payload_copy
	}
	handle := s.store.insert(ev) or {
		unsafe {
			if payload_copy.cap > 0 {
				payload_copy.free()
			}
		}
		code := errors.code_of(err)
		errors.destroy_error(err)
		if code == slots.err_exhausted {
			return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'simulation event queue is full')
		}
		return errors.new_literal(err_invalid_event, .invalid_input, 'failed to insert event')
	}
	s.heap.push(HeapEventKey{
		time_ns:  spec.time_ns
		priority: spec.priority
		seq:      seq
		handle:   handle
	}) or {
		if mut rem := s.store.remove(handle) {
			unsafe {
				if rem.payload.cap > 0 {
					rem.payload.free()
				}
			}
		} else {
			errors.destroy_error(err)
		}
		return err
	}
	s.next_seq++
	s.scheduled_cnt++
	return EventHandle{
		inner: handle
		seq:   seq
	}
}

// schedule_after schedules an event at now_ns() + delay_ns (checked u64 addition).
pub fn (mut s Simulation) schedule_after(delay_ns u64, priority i32, kind u32, target_id u32, payload []u8) !EventHandle {
	if !s.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized simulation')
	}
	target_ns := memory.checked_add_u64(s.now_ns(), delay_ns) or {
		errors.destroy_error(err)
		return errors.new_literal(err_overflow, .invalid_input, 'schedule_after timestamp overflow')
	}
	return s.schedule(EventSpec{
		time_ns:   target_ns
		priority:  priority
		kind:      kind
		target_id: target_id
		payload:   payload
	})
}

// schedule_after_quantity converts a non-negative SI time Quantity into nanoseconds using
// deterministic nearest-nanosecond rounding (math.round) after validating finite seconds in
// [0, 2^64 - 1024) nanoseconds, then schedules an event at now_ns() + dt_ns.
// Rejects non-time dimensions with err_unit_mismatch and negative/overflow values with
// err_invalid_event / err_overflow.
pub fn (mut s Simulation) schedule_after_quantity(dt units.Quantity, priority i32, kind u32, target_id u32, payload []u8) !EventHandle {
	if !s.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized simulation')
	}
	sec_unit := units.unit_second()
	if !dt.is_valid() || !dt.unit().dimension().equals(sec_unit.dimension()) {
		return errors.new_literal(err_unit_mismatch, .invalid_input, 'expected SI time quantity')
	}
	dt_s := dt.convert(sec_unit)!
	sec := dt_s.value()
	if !math.is_finite(sec) || sec < 0.0 {
		return errors.new_literal(err_invalid_event, .invalid_input, 'negative or non-finite delay quantity')
	}
	ns_f := sec * 1_000_000_000.0
	if !math.is_finite(ns_f) || ns_f < 0.0 || ns_f >= 18446744073709550592.0 {
		return errors.new_literal(err_overflow, .invalid_input, 'delay quantity overflows nanosecond range')
	}
	dt_ns := u64(math.round(ns_f))
	return s.schedule_after(dt_ns, priority, kind, target_id, payload)
}

// cancel removes a live scheduled event identified by h and strips any newly-dead top heap items.
// Fails with err_invalid_event on uninitialized or cross-engine handles; returns true if
// canceled and false if already dispatched (including the currently executing event) or already canceled.
pub fn (mut s Simulation) cancel(h EventHandle) !bool {
	if !s.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized simulation')
	}
	if !h.is_valid() || h.inner.store_id() != s.store.store_id() {
		return errors.new_literal(err_invalid_event, .invalid_input, 'invalid or cross-engine event handle')
	}
	if ev := s.store.get(h.inner) {
		if ev.seq != h.seq {
			return false
		}
		mut removed := s.store.remove(h.inner)!
		unsafe {
			if removed.payload.cap > 0 {
				removed.payload.free()
			}
		}
		s.canceled_cnt++
		s.strip_dead_top()
		return true
	}
	return false
}

fn (mut s Simulation) dispatch_next(model ModelRef, trace_enabled bool, mut trace simulation.Trace) ! {
	key := s.heap.pop() or { return }
	mut owned_ev := s.store.remove(key.handle)!
	defer {
		unsafe {
			if owned_ev.payload.cap > 0 {
				owned_ev.payload.free()
			}
		}
	}
	s.strip_dead_top()
	s.advance_vclock_to(owned_ev.time_ns)!
	next_rev := s.rev.next() or {
		errors.destroy_error(err)
		return errors.new_literal(err_overflow, .invalid_input, 'revision overflow')
	}
	s.rev = next_rev
	s.dispatched_cnt++
	if trace_enabled {
		empty_p := []u8{}
		_ = trace.record(owned_ev.time_ns, .event_dispatch, owned_ev.target_id, owned_ev.kind,
			empty_p)!
	}
	view := EventView{
		seq:       owned_ev.seq
		time_ns:   owned_ev.time_ns
		priority:  owned_ev.priority
		kind:      owned_ev.kind
		target_id: owned_ev.target_id
		payload:   owned_ev.payload
	}
	s.dispatching = true
	defer {
		s.dispatching = false
		if s.destroy_pending {
			s.force_destroy()
		}
	}
	model.step_fn(model.self, mut s, view)!
}

// step checks ctx, detaches the next live event in deterministic tie-break order (so its
// payload stays valid even if model schedules/cancels and slot capacity is immediately freed),
// advances VirtualClock monotonically to ev.time_ns, increments revision(), and invokes model.
// Rejects re-entrant calls from inside a model callback with err_reentrant_call (241020).
// Returns .idle when no live events remain.
pub fn (mut s Simulation) step(mut ctx bctx.Context, model ModelRef) !StepOutcome {
	if !s.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized simulation')
	}
	if s.dispatching {
		return errors.new_literal(err_reentrant_call, .conflict, 're-entrant simulation step')
	}
	if !model.is_valid() {
		return errors.new_literal(err_invalid_model, .invalid_input, 'invalid model reference')
	}
	if !ctx.is_initialized() {
		return errors.new_literal(err_invalid_context, .invalid_input, 'uninitialized context')
	}
	ctx.check() or { return map_ctx_err(err) }
	s.strip_dead_top()
	top_t := s.next_event_ns() or { return .idle }
	if ctx.clock_source().domain_id() == s.vclock.domain_id() {
		if dl := ctx.deadline_ns() {
			if top_t >= dl {
				return errors.new_literal(err_deadline_exceeded, .timeout, 'simulation context deadline exceeded')
			}
		}
	}
	mut dummy_trace := simulation.Trace{}
	s.dispatch_next(model, false, mut dummy_trace)!
	return .dispatched
}

fn (mut s Simulation) advance_impl(mut ctx bctx.Context, until_ns u64, max_dispatch u64, model ModelRef, trace_enabled bool, mut trace simulation.Trace) !AdvanceReport {
	if !s.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized simulation')
	}
	if s.dispatching {
		return errors.new_literal(err_reentrant_call, .conflict, 're-entrant simulation advance')
	}
	if max_dispatch == 0 {
		return errors.new_literal(err_invalid_config, .invalid_input, 'max_dispatch must be positive')
	}
	if until_ns < s.now_ns() {
		return errors.new_literal(err_past_time, .invalid_input, 'until_ns is in the past')
	}
	if !model.is_valid() {
		return errors.new_literal(err_invalid_model, .invalid_input, 'invalid model reference')
	}
	if !ctx.is_initialized() {
		return errors.new_literal(err_invalid_context, .invalid_input, 'uninitialized context')
	}
	if trace_enabled && !trace.is_initialized() {
		return errors.new_literal(err_invalid_config, .invalid_input, 'uninitialized trace')
	}
	ctx.check() or { return map_ctx_err(err) }

	mut dispatched := u64(0)
	mut last_time := s.now_ns()
	same_clock_domain := ctx.clock_source().domain_id() == s.vclock.domain_id()
	for {
		s.strip_dead_top()
		next_t := s.next_event_ns() or { break }
		if next_t > until_ns {
			break
		}
		ctx.check() or { return map_ctx_err(err) }
		if same_clock_domain {
			if dl := ctx.deadline_ns() {
				if next_t >= dl {
					return errors.new_literal(err_deadline_exceeded, .timeout, 'simulation context deadline exceeded')
				}
			}
		}
		if dispatched >= max_dispatch {
			return AdvanceReport{
				events_dispatched: dispatched
				final_time_ns:     s.now_ns()
				hit_event_limit:   true
			}
		}
		if trace_enabled {
			if trace.len() > 0 && next_t < trace.last_time_ns() {
				return errors.new_literal(err_past_time, .invalid_input, 'event timestamp precedes trace last_time_ns')
			}
			if trace.len() >= trace.cap() {
				return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'trace capacity exceeded')
			}
		}
		s.dispatch_next(model, trace_enabled, mut trace)!
		dispatched++
		last_time = next_t
		if !s.initialized {
			// Deferred destroy() completed inside callback; return cleanly without touching zeroed state.
			return AdvanceReport{
				events_dispatched: dispatched
				final_time_ns:     last_time
				hit_event_limit:   false
			}
		}
	}
	if same_clock_domain {
		if dl := ctx.deadline_ns() {
			if until_ns >= dl {
				return errors.new_literal(err_deadline_exceeded, .timeout, 'simulation context deadline exceeded')
			}
		}
	}
	s.advance_vclock_to(until_ns)!
	return AdvanceReport{
		events_dispatched: dispatched
		final_time_ns:     s.now_ns()
		hit_event_limit:   false
	}
}

// advance dispatches all live events with time_ns <= until_ns (up to max_dispatch) while
// checking ctx before each event. Advances VirtualClock to until_ns if all due events complete
// within max_dispatch; otherwise stops cleanly and sets AdvanceReport.hit_event_limit = true.
// Rejects until_ns < now_ns() with err_past_time, max_dispatch == 0 with err_invalid_config,
// and re-entrant calls with err_reentrant_call atomically.
pub fn (mut s Simulation) advance(mut ctx bctx.Context, until_ns u64, max_dispatch u64, model ModelRef) !AdvanceReport {
	mut dummy_trace := simulation.Trace{}
	return s.advance_impl(mut ctx, until_ns, max_dispatch, model, false, mut dummy_trace)
}

// advance_traced behaves identically to advance while recording each dispatched event as a
// simulation.TraceEntryKind.event_dispatch entry into trace (preflighting trace capacity
// before each event dispatch).
pub fn (mut s Simulation) advance_traced(mut ctx bctx.Context, until_ns u64, max_dispatch u64, model ModelRef, mut trace simulation.Trace) !AdvanceReport {
	return s.advance_impl(mut ctx, until_ns, max_dispatch, model, true, mut trace)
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

fn (mut s Simulation) force_destroy() {
	if !s.initialized {
		s = Simulation{}
		return
	}
	mut it := s.store.iter()
	for {
		if entry := it.next() {
			unsafe {
				if entry.value.payload.cap > 0 {
					entry.value.payload.free()
				}
			}
		} else {
			break
		}
	}
	s.store.destroy()
	s.heap.destroy()
	s.vclock.destroy()
	if s.rng != unsafe { nil } {
		unsafe {
			free(s.rng)
		}
	}
	s = Simulation{}
}

// destroy frees all queued event payloads, heap, and slot map idempotently under -gc none.
pub fn (mut s Simulation) destroy() {
	if !s.initialized {
		s = Simulation{}
		return
	}
	if s.dispatching {
		s.destroy_pending = true
		return
	}
	s.force_destroy()
}
