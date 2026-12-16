// Tuned 4-ary Structure-of-Arrays (SoA) min-heap event queue for simulation.engine.
// Separates hot 8-byte timestamps (`times`) from cold metadata (`meta`) so all 4
// sibling timestamps reside in half a 64-byte cache line while halving tree depth
// relative to a binary heap and preserving strict total order on
// `(time_ns, priority, seq)` or `(time_ns, seq)`.
module engine

import base.errors
import collections.slots
import memory

const event_heap_arity_shift = u64(2)

struct EventHeapMeta {
	seq      u64
	handle   slots.Handle
	priority i32
}

struct EventHeap {
mut:
	times       &u64           = unsafe { nil }
	meta        &EventHeapMeta = unsafe { nil }
	count       int
	cap_val     int
	max_cap_val int
	use_prio    bool
	initialized bool
}

fn new_event_heap(initial_cap int, max_cap int, policy TieBreakPolicy) !EventHeap {
	if initial_cap < 1 || max_cap < initial_cap || policy == .unset {
		return errors.new_literal(err_invalid_config, .invalid_input, 'invalid event heap config')
	}
	times_bytes_u64 := memory.checked_mul_u64(u64(initial_cap), u64(sizeof(u64))) or {
		errors.destroy_error(err)
		return errors.new_literal(err_overflow, .invalid_input, 'event heap times size overflow')
	}
	meta_bytes_u64 := memory.checked_mul_u64(u64(initial_cap), u64(sizeof(EventHeapMeta))) or {
		errors.destroy_error(err)
		return errors.new_literal(err_overflow, .invalid_input, 'event heap meta size overflow')
	}
	if times_bytes_u64 > u64(max_int) || meta_bytes_u64 > u64(max_int) {
		return errors.new_literal(err_overflow, .invalid_input, 'event heap allocation exceeds max_int')
	}
	times := unsafe { &u64(vcalloc(int(times_bytes_u64))) }
	if times == unsafe { nil } {
		return errors.new_literal(err_overflow, .invalid_input, 'event heap times allocation failed')
	}
	meta := unsafe { &EventHeapMeta(vcalloc(int(meta_bytes_u64))) }
	if meta == unsafe { nil } {
		unsafe {
			free(times)
		}
		return errors.new_literal(err_overflow, .invalid_input, 'event heap meta allocation failed')
	}
	return EventHeap{
		times:       times
		meta:        meta
		count:       0
		cap_val:     initial_cap
		max_cap_val: max_cap
		use_prio:    policy == .priority_then_fifo
		initialized: true
	}
}

@[inline]
fn heap_tie_less_prio(a &EventHeapMeta, b &EventHeapMeta) bool {
	if a.priority != b.priority {
		return a.priority < b.priority
	}
	return a.seq < b.seq
}

@[inline]
fn heap_tie_less_fifo(a &EventHeapMeta, b &EventHeapMeta) bool {
	return a.seq < b.seq
}

fn (h &EventHeap) len() int {
	if !h.initialized {
		return 0
	}
	return h.count
}

fn (h &EventHeap) max_cap() int {
	if !h.initialized {
		return 0
	}
	return h.max_cap_val
}

fn (h &EventHeap) peek() ?HeapEventKey {
	if !h.initialized || h.count == 0 {
		return none
	}
	unsafe {
		m := h.meta[0]
		return HeapEventKey{
			time_ns:  h.times[0]
			priority: m.priority
			seq:      m.seq
			handle:   m.handle
		}
	}
}

fn (h &EventHeap) peek_time_ns() ?u64 {
	if !h.initialized || h.count == 0 {
		return none
	}
	return unsafe { h.times[0] }
}

fn (mut h EventHeap) grow() ! {
	if h.cap_val >= h.max_cap_val {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'event heap is full')
	}
	new_cap := if h.cap_val > h.max_cap_val / 2 { h.max_cap_val } else { h.cap_val * 2 }
	if new_cap <= h.cap_val {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'event heap is full')
	}
	times_bytes_u64 := memory.checked_mul_u64(u64(new_cap), u64(sizeof(u64))) or {
		errors.destroy_error(err)
		return errors.new_literal(err_overflow, .invalid_input, 'event heap times growth overflow')
	}
	meta_bytes_u64 := memory.checked_mul_u64(u64(new_cap), u64(sizeof(EventHeapMeta))) or {
		errors.destroy_error(err)
		return errors.new_literal(err_overflow, .invalid_input, 'event heap meta growth overflow')
	}
	if times_bytes_u64 > u64(max_int) || meta_bytes_u64 > u64(max_int) {
		return errors.new_literal(err_overflow, .invalid_input, 'event heap growth exceeds max_int')
	}
	new_times := unsafe { &u64(vcalloc(int(times_bytes_u64))) }
	if new_times == unsafe { nil } {
		return errors.new_literal(err_overflow, .invalid_input, 'event heap times growth allocation failed')
	}
	new_meta := unsafe { &EventHeapMeta(vcalloc(int(meta_bytes_u64))) }
	if new_meta == unsafe { nil } {
		unsafe {
			free(new_times)
		}
		return errors.new_literal(err_overflow, .invalid_input, 'event heap meta growth allocation failed')
	}
	if h.count > 0 {
		copy_times_bytes := u64(h.count) * u64(sizeof(u64))
		copy_meta_bytes := u64(h.count) * u64(sizeof(EventHeapMeta))
		unsafe {
			vmemcpy(new_times, h.times, int(copy_times_bytes))
			vmemcpy(new_meta, h.meta, int(copy_meta_bytes))
		}
	}
	unsafe {
		free(h.times)
		free(h.meta)
	}
	h.times = new_times
	h.meta = new_meta
	h.cap_val = new_cap
}

fn (mut h EventHeap) sift_up_prio(start_idx u64, t u64, m EventHeapMeta) {
	mut idx := start_idx
	unsafe {
		ts := h.times
		ms := h.meta
		for idx > 0 {
			parent := (idx - 1) >> event_heap_arity_shift
			pt := ts[parent]
			if t < pt || (t == pt && heap_tie_less_prio(&m, &ms[parent])) {
				ts[idx] = pt
				ms[idx] = ms[parent]
				idx = parent
			} else {
				break
			}
		}
		ts[idx] = t
		ms[idx] = m
	}
}

fn (mut h EventHeap) sift_up_fifo(start_idx u64, t u64, m EventHeapMeta) {
	mut idx := start_idx
	unsafe {
		ts := h.times
		ms := h.meta
		for idx > 0 {
			parent := (idx - 1) >> event_heap_arity_shift
			pt := ts[parent]
			if t < pt || (t == pt && heap_tie_less_fifo(&m, &ms[parent])) {
				ts[idx] = pt
				ms[idx] = ms[parent]
				idx = parent
			} else {
				break
			}
		}
		ts[idx] = t
		ms[idx] = m
	}
}

fn (mut h EventHeap) sift_down_prio(start_idx u64, n u64, t u64, m EventHeapMeta) {
	mut idx := start_idx
	unsafe {
		ts := h.times
		ms := h.meta
		for {
			first := (idx << event_heap_arity_shift) + 1
			if first >= n {
				break
			}
			mut best := first
			mut best_t := ts[first]
			if first + 3 < n {
				t1 := ts[first + 1]
				if t1 < best_t || (t1 == best_t && heap_tie_less_prio(&ms[first + 1], &ms[best])) {
					best = first + 1
					best_t = t1
				}
				t2 := ts[first + 2]
				if t2 < best_t || (t2 == best_t && heap_tie_less_prio(&ms[first + 2], &ms[best])) {
					best = first + 2
					best_t = t2
				}
				t3 := ts[first + 3]
				if t3 < best_t || (t3 == best_t && heap_tie_less_prio(&ms[first + 3], &ms[best])) {
					best = first + 3
					best_t = t3
				}
			} else {
				for c := first + 1; c < n; c++ {
					tc := ts[c]
					if tc < best_t || (tc == best_t && heap_tie_less_prio(&ms[c], &ms[best])) {
						best = c
						best_t = tc
					}
				}
			}
			if best_t < t || (best_t == t && heap_tie_less_prio(&ms[best], &m)) {
				ts[idx] = best_t
				ms[idx] = ms[best]
				idx = best
			} else {
				break
			}
		}
		ts[idx] = t
		ms[idx] = m
	}
}

fn (mut h EventHeap) sift_down_fifo(start_idx u64, n u64, t u64, m EventHeapMeta) {
	mut idx := start_idx
	unsafe {
		ts := h.times
		ms := h.meta
		for {
			first := (idx << event_heap_arity_shift) + 1
			if first >= n {
				break
			}
			mut best := first
			mut best_t := ts[first]
			if first + 3 < n {
				t1 := ts[first + 1]
				if t1 < best_t || (t1 == best_t && heap_tie_less_fifo(&ms[first + 1], &ms[best])) {
					best = first + 1
					best_t = t1
				}
				t2 := ts[first + 2]
				if t2 < best_t || (t2 == best_t && heap_tie_less_fifo(&ms[first + 2], &ms[best])) {
					best = first + 2
					best_t = t2
				}
				t3 := ts[first + 3]
				if t3 < best_t || (t3 == best_t && heap_tie_less_fifo(&ms[first + 3], &ms[best])) {
					best = first + 3
					best_t = t3
				}
			} else {
				for c := first + 1; c < n; c++ {
					tc := ts[c]
					if tc < best_t || (tc == best_t && heap_tie_less_fifo(&ms[c], &ms[best])) {
						best = c
						best_t = tc
					}
				}
			}
			if best_t < t || (best_t == t && heap_tie_less_fifo(&ms[best], &m)) {
				ts[idx] = best_t
				ms[idx] = ms[best]
				idx = best
			} else {
				break
			}
		}
		ts[idx] = t
		ms[idx] = m
	}
}

fn (mut h EventHeap) push(key HeapEventKey) ! {
	if !h.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized event heap')
	}
	if h.count >= h.max_cap_val {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'event heap is full')
	}
	if h.count >= h.cap_val {
		h.grow()!
	}
	idx := u64(h.count)
	h.count++
	m := EventHeapMeta{
		seq:      key.seq
		handle:   key.handle
		priority: key.priority
	}
	if h.use_prio {
		h.sift_up_prio(idx, key.time_ns, m)
	} else {
		h.sift_up_fifo(idx, key.time_ns, m)
	}
}

fn (mut h EventHeap) pop() ?HeapEventKey {
	if !h.initialized || h.count == 0 {
		return none
	}
	unsafe {
		top_t := h.times[0]
		top_m := h.meta[0]
		h.count--
		n := u64(h.count)
		if n > 0 {
			last_t := h.times[n]
			last_m := h.meta[n]
			if h.use_prio {
				h.sift_down_prio(0, n, last_t, last_m)
			} else {
				h.sift_down_fifo(0, n, last_t, last_m)
			}
		}
		return HeapEventKey{
			time_ns:  top_t
			priority: top_m.priority
			seq:      top_m.seq
			handle:   top_m.handle
		}
	}
}

fn (mut h EventHeap) append_for_rebuild(key HeapEventKey) ! {
	if !h.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized event heap')
	}
	if h.count >= h.max_cap_val {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'event heap is full')
	}
	if h.count >= h.cap_val {
		h.grow()!
	}
	idx := h.count
	h.count++
	unsafe {
		h.times[idx] = key.time_ns
		h.meta[idx] = EventHeapMeta{
			seq:      key.seq
			handle:   key.handle
			priority: key.priority
		}
	}
}

// heapify restores the 4-ary min-heap invariant in O(N) time via bottom-up Floyd sifting.
fn (mut h EventHeap) heapify() {
	if !h.initialized || h.count <= 1 {
		return
	}
	n := u64(h.count)
	mut i := (n - 2) >> event_heap_arity_shift
	for {
		unsafe {
			t := h.times[i]
			m := h.meta[i]
			if h.use_prio {
				h.sift_down_prio(i, n, t, m)
			} else {
				h.sift_down_fifo(i, n, t, m)
			}
		}
		if i == 0 {
			break
		}
		i--
	}
}

fn (mut h EventHeap) destroy() {
	if h.times != unsafe { nil } {
		unsafe {
			free(h.times)
		}
	}
	if h.meta != unsafe { nil } {
		unsafe {
			free(h.meta)
		}
	}
	h = EventHeap{}
}
