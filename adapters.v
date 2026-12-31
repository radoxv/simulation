// Deterministic in-memory simulated network (SimNet) and simulated disk (SimDisk)
// adapters driven by VirtualClock, seeded kernels.random.Rng, FaultInjector, and Trace.
module simulation

import base.errors
import collections.tree
import kernels.random
import memory

// DeliveryOrder selects packet delivery ordering in SimNet.
// Zero value .unset fails closed with err_invalid_config.
pub enum DeliveryOrder {
	unset
	fifo_per_link
	timestamp_stable
}

// NetSendOutcome classifies the result of SimNet.send.
// Zero value .unset is never returned on success.
pub enum NetSendOutcome {
	unset
	queued
	dropped_by_fault
	duplicated
}

// NetDeliverStatus classifies the non-blocking outcome of SimNet.try_deliver.
// Distinguishes empty queue from delivery-time fault drops/delays so caller drain
// loops do not terminate prematurely while additional packets are due.
pub enum NetDeliverStatus {
	unset
	empty
	delivered
	dropped_by_fault
	delayed_by_fault
}

// NetConfig configures node count, queue bounds, latency, jitter, and ordering for SimNet.
pub struct NetConfig {
pub:
	node_count        int
	max_in_flight     int
	max_payload_bytes int
	base_latency_ns   u64
	max_jitter_ns     u64
	delivery_order    DeliveryOrder
}

// validate verifies positive bounds (node_count in 1..1024), representable queue capacity,
// and non-unset delivery_order.
pub fn (c NetConfig) validate() ! {
	if c.node_count <= 0 || c.node_count > 1024 || c.max_in_flight <= 0 || c.max_payload_bytes <= 0
		|| c.delivery_order == .unset {
		return errors.new_literal(err_invalid_config, .invalid_input, 'invalid sim net config')
	}
	if !memory.check_array_metadata_cap(c.max_in_flight, u64(sizeof(NetSlot)))
		|| !memory.check_array_metadata_cap(c.max_in_flight, u64(sizeof(NetHeapItem))) {
		return errors.new_literal(err_invalid_config, .invalid_input, 'sim net max_in_flight exceeds array bounds')
	}
	_ = memory.checked_add_u64(c.base_latency_ns, c.max_jitter_ns) or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_config, .invalid_input, 'net latency + jitter overflow')
	}
}

// NetStats reports cumulative SimNet accounting counters.
pub struct NetStats {
pub:
	sent               u64
	delivered          u64
	dropped            u64
	duplicated         u64
	partition_rejected u64
	in_flight          int
}

// NetPacket is an owned packet returned by SimNet.try_deliver.
// Single owner; call destroy() idempotently under -gc none.
pub struct NetPacket {
	seq_val     u64
	src_val     u32
	dst_val     u32
	sent_ns     u64
	deliver_ns  u64
	corrupted   bool
	initialized bool
mut:
	data []u8
}

// is_valid reports whether p is a valid delivered NetPacket.
pub fn (p &NetPacket) is_valid() bool {
	return p.initialized
}

// seq returns the monotonic packet sequence number.
pub fn (p &NetPacket) seq() u64 {
	return p.seq_val
}

// src_node returns the sender node identifier.
pub fn (p &NetPacket) src_node() u32 {
	return p.src_val
}

// dst_node returns the recipient node identifier.
pub fn (p &NetPacket) dst_node() u32 {
	return p.dst_val
}

// sent_at_ns returns the virtual timestamp when the packet was enqueued.
pub fn (p &NetPacket) sent_at_ns() u64 {
	return p.sent_ns
}

// deliver_at_ns returns the scheduled virtual delivery timestamp.
pub fn (p &NetPacket) deliver_at_ns() u64 {
	return p.deliver_ns
}

// is_corrupted reports whether a declared .corrupt_byte fault flipped a payload byte.
pub fn (p &NetPacket) is_corrupted() bool {
	return p.corrupted
}

// payload_view returns a zero-allocation borrowed read-only view of the packet bytes.
pub fn (p &NetPacket) payload_view() []u8 {
	return p.data
}

// destroy frees the packet payload idempotently under -gc none.
pub fn (mut p NetPacket) destroy() {
	unsafe {
		if p.data.cap > 0 {
			p.data.free()
		}
	}
	p = NetPacket{}
}

struct NetHeapItem {
	deliver_ns u64
	seq        u64
	slot_idx   int
}

struct NetSlot {
mut:
	occupied   bool
	seq        u64
	src        u32
	dst        u32
	sent_ns    u64
	deliver_ns u64
	corrupted  bool
	data       []u8
}

// SimNet is a bounded in-memory deterministic network fabric supporting symmetric
// partitions, seeded latency/jitter, and declared-point fault injection.
// Single owner; call destroy() idempotently under -gc none.
pub struct SimNet {
	cfg         NetConfig
	initialized bool
mut:
	heap          tree.Heap[NetHeapItem]
	slots         []NetSlot
	free_slots    []int
	partitions    []u8
	link_last_ns  []u64
	next_seq      u64
	live_count    int
	sent_cnt      u64
	delivered_cnt u64
	dropped_cnt   u64
	dup_cnt       u64
	part_rej_cnt  u64
}

fn cmp_net_item(a NetHeapItem, b NetHeapItem) int {
	if a.deliver_ns < b.deliver_ns {
		return -1
	}
	if a.deliver_ns > b.deliver_ns {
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

fn encode_u64_le_buf(mut dst []u8, off int, v u64) {
	dst[off] = u8(v & 0xff)
	dst[off + 1] = u8((v >> 8) & 0xff)
	dst[off + 2] = u8((v >> 16) & 0xff)
	dst[off + 3] = u8((v >> 24) & 0xff)
	dst[off + 4] = u8((v >> 32) & 0xff)
	dst[off + 5] = u8((v >> 40) & 0xff)
	dst[off + 6] = u8((v >> 48) & 0xff)
	dst[off + 7] = u8((v >> 56) & 0xff)
}

fn encode_u32_le_buf(mut dst []u8, off int, v u32) {
	dst[off] = u8(v & 0xff)
	dst[off + 1] = u8((v >> 8) & 0xff)
	dst[off + 2] = u8((v >> 16) & 0xff)
	dst[off + 3] = u8((v >> 24) & 0xff)
}

// new_sim_net constructs a bounded SimNet after validating cfg.
pub fn new_sim_net(cfg NetConfig) !SimNet {
	cfg.validate()!
	mut heap := tree.new_heap[NetHeapItem](tree.HeapConfig{
		initial_cap: cfg.max_in_flight
		max_cap:     cfg.max_in_flight
	}, cmp_net_item)!
	mut ok := false
	defer {
		if !ok {
			heap.destroy()
		}
	}
	slots := []NetSlot{len: cfg.max_in_flight}
	mut free_slots := []int{cap: cfg.max_in_flight}
	for i := cfg.max_in_flight - 1; i >= 0; i-- {
		free_slots << i
	}
	nn := cfg.node_count * cfg.node_count
	partitions := []u8{len: nn}
	link_last_ns := []u64{len: nn}
	ok = true
	return SimNet{
		cfg:          cfg
		initialized:  true
		heap:         heap
		slots:        slots
		free_slots:   free_slots
		partitions:   partitions
		link_last_ns: link_last_ns
	}
}

// is_initialized reports whether n was constructed by new_sim_net and not destroyed.
pub fn (n &SimNet) is_initialized() bool {
	return n.initialized
}

// partition symmetrically blocks traffic between distinct nodes a and b (both a->b and b->a).
// Rejects a == b or out-of-range node IDs with err_out_of_bounds.
pub fn (mut n SimNet) partition(a u32, b u32) ! {
	if !n.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized sim net')
	}
	if a == b || a >= u32(n.cfg.node_count) || b >= u32(n.cfg.node_count) {
		return errors.new_literal(err_out_of_bounds, .invalid_input, 'invalid node pair for partition')
	}
	nc := n.cfg.node_count
	n.partitions[int(a) * nc + int(b)] = 1
	n.partitions[int(b) * nc + int(a)] = 1
}

// heal symmetrically restores traffic between distinct nodes a and b.
pub fn (mut n SimNet) heal(a u32, b u32) ! {
	if !n.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized sim net')
	}
	if a == b || a >= u32(n.cfg.node_count) || b >= u32(n.cfg.node_count) {
		return errors.new_literal(err_out_of_bounds, .invalid_input, 'invalid node pair for heal')
	}
	nc := n.cfg.node_count
	n.partitions[int(a) * nc + int(b)] = 0
	n.partitions[int(b) * nc + int(a)] = 0
}

// heal_all clears all active link partitions.
pub fn (mut n SimNet) heal_all() {
	if !n.initialized {
		return
	}
	for i in 0 .. n.partitions.len {
		n.partitions[i] = 0
	}
}

// is_partitioned reports whether traffic between a and b is currently partitioned.
pub fn (n &SimNet) is_partitioned(a u32, b u32) bool {
	if !n.initialized || a >= u32(n.cfg.node_count) || b >= u32(n.cfg.node_count) {
		return false
	}
	return n.partitions[int(a) * n.cfg.node_count + int(b)] != 0
}

fn (n &SimNet) preflight_trace(now_ns u64, needed_entries int, needed_payload int, trace &Trace) ! {
	if !trace.is_initialized() {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized trace')
	}
	if trace.len() > 0 && now_ns < trace.last_time_ns() {
		return errors.new_literal(err_past_timestamp, .invalid_input, 'trace timestamp moves backwards')
	}
	if needed_payload > trace.max_payload_bytes {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'adapter trace payload exceeds max_payload_bytes')
	}
	if trace.len() + needed_entries > trace.cap() {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'trace entries capacity exceeded')
	}
}

// send enqueues payload from src to dst at virtual time now_ns (src == dst allowed as loopback),
// evaluating declared .network_send faults with fault_rng and latency jitter with rng.
// Transactionally preflights queue and trace capacity (rolling back RNG/fault state on capacity
// rejection). Fails with err_network_partitioned when src and dst are partitioned (incrementing
// partition_rejected without drawing RNG), or err_fault_injected on .fail_error.
pub fn (mut n SimNet) send(src u32, dst u32, now_ns u64, payload []u8, mut rng random.Rng, mut fault_rng random.Rng, mut faults FaultInjector, mut trace Trace) !NetSendOutcome {
	if !n.initialized || !rng.is_valid() || !fault_rng.is_valid() || !faults.is_initialized()
		|| !trace.is_initialized() {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized sim net or dependency')
	}
	if src >= u32(n.cfg.node_count) || dst >= u32(n.cfg.node_count) {
		return errors.new_literal(err_out_of_bounds, .invalid_input, 'node id out of bounds')
	}
	if payload.len > n.cfg.max_payload_bytes {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'packet payload exceeds max_payload_bytes')
	}
	if n.is_partitioned(src, dst) {
		n.part_rej_cnt++
		return errors.new_literal(err_network_partitioned, .unavailable, 'network link is partitioned')
	}
	if n.free_slots.len < 1 {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'sim net max_in_flight exceeded')
	}
	n.preflight_trace(now_ns, 1, 16, &trace)!

	saved_rng := rng
	saved_frng := fault_rng
	faults.begin_tx()

	decision := faults.evaluate(.network_send, '', now_ns, mut fault_rng) or {
		fault_rng = saved_frng
		faults.rollback_tx()
		return err
	}

	if decision.triggered && decision.kind == .fail_error {
		mut fmeta := []u8{len: 8}
		defer {
			unsafe {
				fmeta.free()
			}
		}
		encode_u64_le_buf(mut fmeta, 0, u64(FaultPoint.network_send))
		_ = trace.record(now_ns, .fault_triggered, decision.rule_id, u32(decision.kind),
			fmeta) or {
			rng = saved_rng
			fault_rng = saved_frng
			faults.rollback_tx()
			return err
		}
		return errors.new_literal(err_fault_injected, .unavailable, 'network_send fault injected')
	}

	if decision.triggered && decision.kind == .drop {
		mut dmeta := []u8{len: 12}
		defer {
			unsafe {
				dmeta.free()
			}
		}
		encode_u64_le_buf(mut dmeta, 0, n.next_seq + 1)
		encode_u32_le_buf(mut dmeta, 8, u32(payload.len))
		_ = trace.record(now_ns, .net_drop, src, dst, dmeta) or {
			rng = saved_rng
			fault_rng = saved_frng
			faults.rollback_tx()
			return err
		}
		n.sent_cnt++
		n.dropped_cnt++
		return .dropped_by_fault
	}

	is_dup := decision.triggered && decision.kind == .duplicate
	if is_dup {
		if n.free_slots.len < 2 {
			rng = saved_rng
			fault_rng = saved_frng
			faults.rollback_tx()
			return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'sim net max_in_flight exceeded for duplicate')
		}
		n.preflight_trace(now_ns, 2, 16, &trace) or {
			rng = saved_rng
			fault_rng = saved_frng
			faults.rollback_tx()
			return err
		}
	}

	jitter := if n.cfg.max_jitter_ns == max_u64 {
		rng.next_u64() or {
			rng = saved_rng
			fault_rng = saved_frng
			faults.rollback_tx()
			return err
		}
	} else if n.cfg.max_jitter_ns > 0 {
		rng.next_u64_bounded(n.cfg.max_jitter_ns + 1) or {
			rng = saved_rng
			fault_rng = saved_frng
			faults.rollback_tx()
			return err
		}
	} else {
		u64(0)
	}
	extra_delay := if decision.triggered && decision.kind == .delay {
		decision.delay_ns
	} else {
		u64(0)
	}
	lat_jit := memory.checked_add_u64(n.cfg.base_latency_ns, jitter) or {
		rng = saved_rng
		fault_rng = saved_frng
		faults.rollback_tx()
		errors.destroy_error(err)
		return errors.new_literal(err_overflow, .invalid_input, 'net latency + jitter overflow')
	}
	total_delay := memory.checked_add_u64(lat_jit, extra_delay) or {
		rng = saved_rng
		fault_rng = saved_frng
		faults.rollback_tx()
		errors.destroy_error(err)
		return errors.new_literal(err_overflow, .invalid_input, 'net total delay overflow')
	}
	mut deliver_ns := memory.checked_add_u64(now_ns, total_delay) or {
		rng = saved_rng
		fault_rng = saved_frng
		faults.rollback_tx()
		errors.destroy_error(err)
		return errors.new_literal(err_overflow, .invalid_input, 'net delivery timestamp overflow')
	}
	link_idx := int(src) * n.cfg.node_count + int(dst)
	if n.cfg.delivery_order == .fifo_per_link && deliver_ns < n.link_last_ns[link_idx] {
		deliver_ns = n.link_last_ns[link_idx]
	}

	copies := if is_dup { 2 } else { 1 }
	mut smeta := []u8{len: 16}
	defer {
		unsafe {
			smeta.free()
		}
	}
	for c := 0; c < copies; c++ {
		seq := n.next_seq + u64(c) + 1
		encode_u64_le_buf(mut smeta, 0, deliver_ns)
		encode_u32_le_buf(mut smeta, 8, u32(payload.len))
		encode_u32_le_buf(mut smeta, 12, if is_dup { u32(1) } else { u32(0) })
		_ = trace.record(now_ns, .net_send, src, dst, smeta) or {
			rng = saved_rng
			fault_rng = saved_frng
			faults.rollback_tx()
			return err
		}
	}

	for _ in 0 .. copies {
		n.next_seq++
		seq := n.next_seq
		slot_idx := n.free_slots[n.free_slots.len - 1]
		n.free_slots.trim(n.free_slots.len - 1)
		mut buf := clone_exact_bytes(payload)
		mut corrupted := false
		if decision.triggered && decision.kind == .corrupt_byte && buf.len > 0 {
			buf[int(seq % u64(buf.len))] ^= 1
			corrupted = true
		}
		n.slots[slot_idx] = NetSlot{
			occupied:   true
			seq:        seq
			src:        src
			dst:        dst
			sent_ns:    now_ns
			deliver_ns: deliver_ns
			corrupted:  corrupted
			data:       buf
		}
		n.heap.push(NetHeapItem{
			deliver_ns: deliver_ns
			seq:        seq
			slot_idx:   slot_idx
		})!
		n.live_count++
	}
	if n.cfg.delivery_order == .fifo_per_link {
		n.link_last_ns[link_idx] = deliver_ns
	}
	n.sent_cnt++
	if is_dup {
		n.dup_cnt++
		return .duplicated
	}
	return .queued
}

// try_deliver inspects the earliest due packet with deliver_at_ns <= now_ns, preserving
// strict per-link FIFO under .fifo_per_link even across delivery-time .delay faults,
// evaluates declared .network_deliver faults with fault_rng, and returns (packet, status).
// Caller owns the returned NetPacket when status == .delivered and must call destroy().
pub fn (mut n SimNet) try_deliver(now_ns u64, mut rng random.Rng, mut fault_rng random.Rng, mut faults FaultInjector, mut trace Trace) !(NetPacket, NetDeliverStatus) {
	_ = rng
	if !n.initialized || !fault_rng.is_valid() || !faults.is_initialized() || !trace.is_initialized() {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized sim net or dependency')
	}
	top := n.heap.peek() or { return NetPacket{}, .empty }
	if top.deliver_ns > now_ns {
		return NetPacket{}, .empty
	}
	n.preflight_trace(now_ns, 1, 12, &trace)!

	saved_frng := fault_rng
	faults.begin_tx()

	decision := faults.evaluate(.network_deliver, '', now_ns, mut fault_rng) or {
		fault_rng = saved_frng
		faults.rollback_tx()
		return err
	}

	if decision.triggered && decision.kind == .fail_error {
		mut fmeta := []u8{len: 8}
		defer {
			unsafe {
				fmeta.free()
			}
		}
		encode_u64_le_buf(mut fmeta, 0, u64(FaultPoint.network_deliver))
		_ = trace.record(now_ns, .fault_triggered, decision.rule_id, u32(decision.kind),
			fmeta) or {
			fault_rng = saved_frng
			faults.rollback_tx()
			return err
		}
		item := n.heap.pop() or { return NetPacket{}, .empty }
		unsafe {
			if n.slots[item.slot_idx].data.cap > 0 {
				n.slots[item.slot_idx].data.free()
			}
		}
		n.slots[item.slot_idx] = NetSlot{}
		n.free_slots << item.slot_idx
		n.live_count--
		n.dropped_cnt++
		return errors.new_literal(err_fault_injected, .unavailable, 'network_deliver fault injected')
	}

	if decision.triggered && decision.kind == .drop {
		slot := n.slots[top.slot_idx]
		mut dmeta := []u8{len: 12}
		defer {
			unsafe {
				dmeta.free()
			}
		}
		encode_u64_le_buf(mut dmeta, 0, slot.seq)
		encode_u32_le_buf(mut dmeta, 8, u32(slot.data.len))
		_ = trace.record(now_ns, .net_drop, slot.src, slot.dst, dmeta) or {
			fault_rng = saved_frng
			faults.rollback_tx()
			return err
		}
		item := n.heap.pop() or { return NetPacket{}, .empty }
		unsafe {
			if n.slots[item.slot_idx].data.cap > 0 {
				n.slots[item.slot_idx].data.free()
			}
		}
		n.slots[item.slot_idx] = NetSlot{}
		n.free_slots << item.slot_idx
		n.live_count--
		n.dropped_cnt++
		return NetPacket{}, .dropped_by_fault
	}

	if decision.triggered && decision.kind == .delay {
		new_deliver_ns := memory.checked_add_u64(top.deliver_ns, decision.delay_ns) or {
			fault_rng = saved_frng
			faults.rollback_tx()
			errors.destroy_error(err)
			return errors.new_literal(err_overflow, .invalid_input, 'net delivery delay overflow')
		}
		mut fmeta := []u8{len: 8}
		defer {
			unsafe {
				fmeta.free()
			}
		}
		encode_u64_le_buf(mut fmeta, 0, new_deliver_ns)
		_ = trace.record(now_ns, .fault_triggered, decision.rule_id, u32(decision.kind),
			fmeta) or {
			fault_rng = saved_frng
			faults.rollback_tx()
			return err
		}
		popped := n.heap.pop() or { return NetPacket{}, .empty }
		src := n.slots[popped.slot_idx].src
		dst := n.slots[popped.slot_idx].dst
		n.slots[popped.slot_idx].deliver_ns = new_deliver_ns
		if n.cfg.delivery_order == .fifo_per_link {
			link_idx := int(src) * n.cfg.node_count + int(dst)
			if new_deliver_ns > n.link_last_ns[link_idx] {
				n.link_last_ns[link_idx] = new_deliver_ns
			}
			// Preserve strict per-link FIFO: bump any queued same-link packet scheduled earlier.
			mut tmp := []NetHeapItem{cap: n.heap.len() + 1}
			defer {
				unsafe {
					if tmp.cap > 0 {
						tmp.free()
					}
				}
			}
			for !n.heap.is_empty() {
				mut it := n.heap.pop() or { break }
				if n.slots[it.slot_idx].src == src && n.slots[it.slot_idx].dst == dst
					&& it.deliver_ns < new_deliver_ns {
					n.slots[it.slot_idx].deliver_ns = new_deliver_ns
					it = NetHeapItem{
						deliver_ns: new_deliver_ns
						seq:        it.seq
						slot_idx:   it.slot_idx
					}
				}
				tmp << it
			}
			for it in tmp {
				n.heap.push(it)!
			}
		}
		n.heap.push(NetHeapItem{
			deliver_ns: new_deliver_ns
			seq:        popped.seq
			slot_idx:   popped.slot_idx
		})!
		return NetPacket{}, .delayed_by_fault
	}

	slot := n.slots[top.slot_idx]
	mut rmeta := []u8{len: 12}
	defer {
		unsafe {
			rmeta.free()
		}
	}
	encode_u64_le_buf(mut rmeta, 0, slot.seq)
	encode_u32_le_buf(mut rmeta, 8, u32(slot.data.len))
	_ = trace.record(now_ns, .net_deliver, slot.dst, slot.src, rmeta) or {
		fault_rng = saved_frng
		faults.rollback_tx()
		return err
	}
	item := n.heap.pop() or { return NetPacket{}, .empty }
	mut moved_data := unsafe { n.slots[item.slot_idx].data }
	mut corrupted := n.slots[item.slot_idx].corrupted
	if decision.triggered && decision.kind == .corrupt_byte && moved_data.len > 0 {
		// Use bit 1 (0x02) at delivery so send-time (0x01) + deliver-time corruption never cancel.
		moved_data[int(slot.seq % u64(moved_data.len))] ^= u8(0x02)
		corrupted = true
	}
	pkt := NetPacket{
		seq_val:     slot.seq
		src_val:     slot.src
		dst_val:     slot.dst
		sent_ns:     slot.sent_ns
		deliver_ns:  slot.deliver_ns
		corrupted:   corrupted
		initialized: true
		data:        moved_data
	}
	n.slots[item.slot_idx] = NetSlot{}
	n.free_slots << item.slot_idx
	n.live_count--
	n.delivered_cnt++
	return pkt, .delivered
}

// in_flight returns the number of packets currently queued in n.
pub fn (n &SimNet) in_flight() int {
	return n.live_count
}

// next_delivery_ns returns the earliest scheduled delivery timestamp, or none if empty.
pub fn (n &SimNet) next_delivery_ns() ?u64 {
	if !n.initialized {
		return none
	}
	top := n.heap.peek() or { return none }
	return top.deliver_ns
}

// stats returns cumulative SimNet counters.
pub fn (n &SimNet) stats() NetStats {
	return NetStats{
		sent:               n.sent_cnt
		delivered:          n.delivered_cnt
		dropped:            n.dropped_cnt
		duplicated:         n.dup_cnt
		partition_rejected: n.part_rej_cnt
		in_flight:          n.live_count
	}
}

// destroy frees all queued packet buffers and internal tables idempotently under -gc none.
pub fn (mut n SimNet) destroy() {
	if n.initialized {
		for i in 0 .. n.slots.len {
			if n.slots[i].occupied {
				unsafe {
					if n.slots[i].data.cap > 0 {
						n.slots[i].data.free()
					}
				}
			}
		}
		unsafe {
			if n.slots.cap > 0 {
				n.slots.free()
			}
			if n.free_slots.cap > 0 {
				n.free_slots.free()
			}
			if n.partitions.cap > 0 {
				n.partitions.free()
			}
			if n.link_last_ns.cap > 0 {
				n.link_last_ns.free()
			}
		}
		n.heap.destroy()
	}
	n = SimNet{}
}

// DiskCrashPolicy determines how un-fsynced dirty sector writes behave on simulate_crash.
// Zero value .unset fails closed with err_invalid_config.
pub enum DiskCrashPolicy {
	unset
	drop_all_unflushed
	seeded_partial_unflushed
}

// DiskConfig configures sector geometry, dirty-write queue cap, and crash model for SimDisk.
pub struct DiskConfig {
pub:
	sector_size        int
	sector_count       int
	max_pending_writes int
	crash_policy       DiskCrashPolicy
}

// validate verifies power-of-two sector_size in 64..65536, positive sector_count,
// total image size <= max_int and representable as []u8, positive max_pending_writes,
// and non-unset crash_policy.
pub fn (c DiskConfig) validate() ! {
	if c.sector_size < 64 || c.sector_size > 65536 || !memory.is_power_of_two(u64(c.sector_size))
		|| c.sector_count <= 0 || c.max_pending_writes <= 0 || c.crash_policy == .unset {
		return errors.new_literal(err_invalid_config, .invalid_input, 'invalid sim disk config')
	}
	total := memory.checked_mul_u64(u64(c.sector_size), u64(c.sector_count)) or {
		errors.destroy_error(err)
		return errors.new_literal(err_invalid_config, .invalid_input, 'sim disk size overflow')
	}
	if total > u64(max_int) || !memory.check_array_metadata_cap(int(total), 1) {
		return errors.new_literal(err_invalid_config, .invalid_input, 'sim disk image exceeds representable array bounds')
	}
	if !memory.check_array_metadata_cap(c.max_pending_writes, u64(sizeof(PendingSectorWrite))) {
		return errors.new_literal(err_invalid_config, .invalid_input, 'sim disk max_pending_writes exceeds array bounds')
	}
}

// DiskCrashReport summarizes sector outcomes during SimDisk.simulate_crash.
pub struct DiskCrashReport {
pub:
	persisted_dirty_sectors int
	dropped_dirty_sectors   int
	durable_digest          [32]u8
}

// DiskStats reports cumulative SimDisk operation counters.
pub struct DiskStats {
pub:
	writes       u64
	reads        u64
	fsyncs       u64
	crashes      u64
	io_faults    u64
	dirty_queued int
}

struct PendingSectorWrite {
mut:
	sector u32
	data   []u8
}

// SimDisk is a bounded in-memory sector disk separating buffered dirty writes from
// fsync-committed durable state, with declared-point fault injection and power-loss simulation.
// Single owner; call destroy() idempotently under -gc none.
pub struct SimDisk {
	cfg         DiskConfig
	initialized bool
mut:
	durable_bytes []u8
	pending       []PendingSectorWrite
	writes_cnt    u64
	reads_cnt     u64
	fsyncs_cnt    u64
	crashes_cnt   u64
	faults_cnt    u64
}

// new_sim_disk constructs a zero-filled bounded SimDisk after validating cfg.
pub fn new_sim_disk(cfg DiskConfig) !SimDisk {
	cfg.validate()!
	total := cfg.sector_size * cfg.sector_count
	durable := []u8{len: total}
	pending := []PendingSectorWrite{cap: cfg.max_pending_writes}
	return SimDisk{
		cfg:           cfg
		initialized:   true
		durable_bytes: durable
		pending:       pending
	}
}

// is_initialized reports whether d was constructed by new_sim_disk and not destroyed.
pub fn (d &SimDisk) is_initialized() bool {
	return d.initialized
}

// sector_size returns the configured sector size in bytes.
pub fn (d &SimDisk) sector_size() int {
	return d.cfg.sector_size
}

// sector_count returns the configured number of sectors.
pub fn (d &SimDisk) sector_count() int {
	return d.cfg.sector_count
}

// dirty_count returns the number of sectors with un-fsynced pending writes.
pub fn (d &SimDisk) dirty_count() int {
	return d.pending.len
}

fn (d &SimDisk) find_pending(sector u32) int {
	for i in 0 .. d.pending.len {
		if d.pending[i].sector == sector {
			return i
		}
	}
	return -1
}

fn (d &SimDisk) preflight_trace(now_ns u64, trace &Trace) ! {
	if !trace.is_initialized() {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized trace')
	}
	if trace.len() > 0 && now_ns < trace.last_time_ns() {
		return errors.new_literal(err_past_timestamp, .invalid_input, 'trace timestamp moves backwards')
	}
	if 8 > trace.max_payload_bytes {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'adapter trace payload exceeds max_payload_bytes')
	}
	if trace.len() >= trace.cap() {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'trace entries capacity exceeded')
	}
}

// write_sector stages data (len == sector_size) into the un-fsynced write-back cache
// for sector (coalescing repeated writes to the same dirty sector without consuming an
// extra pending slot), evaluating declared .disk_write faults with fault_rng.
// A .fail_error fault returns err_disk_io_fault (240015) leaving disk bytes unchanged;
// .partial_write overlays partial_bytes (< sector_size) onto the sector's latest pending
// (or durable) image. Rejects partial_bytes >= sector_size with err_invalid_fault atomically.
pub fn (mut d SimDisk) write_sector(sector u32, data []u8, now_ns u64, mut fault_rng random.Rng, mut faults FaultInjector, mut trace Trace) !int {
	if !d.initialized || !fault_rng.is_valid() || !faults.is_initialized() || !trace.is_initialized() {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized sim disk or dependency')
	}
	if sector >= u32(d.cfg.sector_count) {
		return errors.new_literal(err_out_of_bounds, .invalid_input, 'sector out of bounds')
	}
	if data.len != d.cfg.sector_size {
		return errors.new_literal(err_out_of_bounds, .invalid_input, 'write_sector buffer length != sector_size')
	}
	p_idx := d.find_pending(sector)
	if p_idx < 0 && d.pending.len >= d.cfg.max_pending_writes {
		return errors.new_literal(err_limit_exceeded, .limit_exceeded, 'sim disk max_pending_writes exceeded')
	}
	d.preflight_trace(now_ns, &trace)!

	saved_frng := fault_rng
	faults.begin_tx()

	decision := faults.evaluate(.disk_write, '', now_ns, mut fault_rng) or {
		fault_rng = saved_frng
		faults.rollback_tx()
		return err
	}

	if decision.triggered && decision.kind == .fail_error {
		mut fmeta := []u8{len: 8}
		defer {
			unsafe {
				fmeta.free()
			}
		}
		encode_u64_le_buf(mut fmeta, 0, u64(sector))
		_ = trace.record(now_ns, .fault_triggered, decision.rule_id, u32(decision.kind),
			fmeta) or {
			fault_rng = saved_frng
			faults.rollback_tx()
			return err
		}
		d.faults_cnt++
		return errors.new_literal(err_disk_io_fault, .unavailable, 'simulated disk write fault')
	}

	is_partial := decision.triggered && decision.kind == .partial_write
	if is_partial && (decision.partial_bytes <= 0 || decision.partial_bytes >= d.cfg.sector_size) {
		fault_rng = saved_frng
		faults.rollback_tx()
		return errors.new_literal(err_invalid_fault, .invalid_input, 'partial_bytes must be < sector_size')
	}

	written := if is_partial { decision.partial_bytes } else { d.cfg.sector_size }
	mut wmeta := []u8{len: 8}
	defer {
		unsafe {
			wmeta.free()
		}
	}
	encode_u64_le_buf(mut wmeta, 0, u64(written))
	_ = trace.record(now_ns, .disk_write, sector, u32(written), wmeta) or {
		fault_rng = saved_frng
		faults.rollback_tx()
		return err
	}

	if p_idx >= 0 {
		for i in 0 .. written {
			d.pending[p_idx].data[i] = data[i]
		}
		if decision.triggered && decision.kind == .corrupt_byte {
			d.pending[p_idx].data[0] ^= 1
		}
	} else {
		mut buf := []u8{len: d.cfg.sector_size}
		if is_partial {
			off := int(sector) * d.cfg.sector_size
			for i in 0 .. d.cfg.sector_size {
				buf[i] = d.durable_bytes[off + i]
			}
		}
		for i in 0 .. written {
			buf[i] = data[i]
		}
		if decision.triggered && decision.kind == .corrupt_byte {
			buf[0] ^= 1
		}
		d.pending << PendingSectorWrite{
			sector: sector
			data:   buf
		}
	}
	d.writes_cnt++
	return written
}

// read_sector_into copies sector bytes (latest pending write if dirty, else durable image)
// into caller-provided dst[0..sector_size], evaluating declared .disk_read faults with fault_rng.
// Canonical _into order: inputs (sector, now_ns) precede mut dst.
pub fn (mut d SimDisk) read_sector_into(sector u32, now_ns u64, mut dst []u8, mut fault_rng random.Rng, mut faults FaultInjector, mut trace Trace) !int {
	if !d.initialized || !fault_rng.is_valid() || !faults.is_initialized() || !trace.is_initialized() {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized sim disk or dependency')
	}
	if sector >= u32(d.cfg.sector_count) {
		return errors.new_literal(err_out_of_bounds, .invalid_input, 'sector out of bounds')
	}
	if dst.len < d.cfg.sector_size {
		return errors.new_literal(err_buffer_too_small, .invalid_input, 'read_sector_into dst smaller than sector_size')
	}

	saved_frng := fault_rng
	faults.begin_tx()

	decision := faults.evaluate(.disk_read, '', now_ns, mut fault_rng) or {
		fault_rng = saved_frng
		faults.rollback_tx()
		return err
	}

	if decision.triggered && decision.kind == .fail_error {
		d.preflight_trace(now_ns, &trace) or {
			fault_rng = saved_frng
			faults.rollback_tx()
			return err
		}
		mut sector_bytes := [8]u8{}
		// Trace.record copies the borrowed metadata before returning.
		mut fmeta := unsafe { (&sector_bytes[0]).vbytes(sector_bytes.len) }
		encode_u64_le_buf(mut fmeta, 0, u64(sector))
		_ = trace.record(now_ns, .fault_triggered, decision.rule_id, u32(decision.kind),
			fmeta) or {
			fault_rng = saved_frng
			faults.rollback_tx()
			return err
		}
		d.faults_cnt++
		return errors.new_literal(err_disk_io_fault, .unavailable, 'simulated disk read fault')
	}

	p_idx := d.find_pending(sector)
	if p_idx >= 0 {
		for i in 0 .. d.cfg.sector_size {
			dst[i] = d.pending[p_idx].data[i]
		}
	} else {
		off := int(sector) * d.cfg.sector_size
		for i in 0 .. d.cfg.sector_size {
			dst[i] = d.durable_bytes[off + i]
		}
	}
	if decision.triggered && decision.kind == .corrupt_byte {
		dst[0] ^= 1
	}
	d.reads_cnt++
	return d.cfg.sector_size
}

// fsync flushes all pending dirty writes to durable_bytes, evaluating declared .disk_fsync
// faults with fault_rng. A .fail_error fault returns err_disk_io_fault leaving durable_bytes
// and pending writes unchanged. Returns the number of sectors committed.
pub fn (mut d SimDisk) fsync(now_ns u64, mut fault_rng random.Rng, mut faults FaultInjector, mut trace Trace) !u64 {
	if !d.initialized || !fault_rng.is_valid() || !faults.is_initialized() || !trace.is_initialized() {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized sim disk or dependency')
	}
	d.preflight_trace(now_ns, &trace)!

	saved_frng := fault_rng
	faults.begin_tx()

	decision := faults.evaluate(.disk_fsync, '', now_ns, mut fault_rng) or {
		fault_rng = saved_frng
		faults.rollback_tx()
		return err
	}

	if decision.triggered && decision.kind == .fail_error {
		mut fmeta := []u8{len: 8}
		defer {
			unsafe {
				fmeta.free()
			}
		}
		encode_u64_le_buf(mut fmeta, 0, u64(d.pending.len))
		_ = trace.record(now_ns, .fault_triggered, decision.rule_id, u32(decision.kind),
			fmeta) or {
			fault_rng = saved_frng
			faults.rollback_tx()
			return err
		}
		d.faults_cnt++
		return errors.new_literal(err_disk_io_fault, .unavailable, 'simulated disk fsync fault')
	}

	committed := u64(d.pending.len)
	mut smeta := []u8{len: 8}
	defer {
		unsafe {
			smeta.free()
		}
	}
	encode_u64_le_buf(mut smeta, 0, committed)
	_ = trace.record(now_ns, .disk_fsync, 0, u32(committed), smeta) or {
		fault_rng = saved_frng
		faults.rollback_tx()
		return err
	}

	for i in 0 .. d.pending.len {
		off := int(d.pending[i].sector) * d.cfg.sector_size
		for j in 0 .. d.cfg.sector_size {
			d.durable_bytes[off + j] = d.pending[i].data[j]
		}
		unsafe {
			if d.pending[i].data.cap > 0 {
				d.pending[i].data.free()
			}
		}
	}
	d.pending.clear()
	d.fsyncs_cnt++
	return committed
}

// simulate_crash models power loss according to d's DiskCrashPolicy, discarding all
// un-fsynced writes under .drop_all_unflushed or persisting a seeded subset under
// .seeded_partial_unflushed, and records a .disk_crash trace entry.
pub fn (mut d SimDisk) simulate_crash(now_ns u64, mut rng random.Rng, mut trace Trace) !DiskCrashReport {
	if !d.initialized || !rng.is_valid() || !trace.is_initialized() {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized sim disk or dependency')
	}
	d.preflight_trace(now_ns, &trace)!

	mut persisted := 0
	mut dropped := 0
	if d.cfg.crash_policy == .seeded_partial_unflushed {
		saved_rng := rng
		mut keep := []bool{len: d.pending.len}
		defer {
			unsafe {
				if keep.cap > 0 {
					keep.free()
				}
			}
		}
		for i in 0 .. d.pending.len {
			b := rng.next_bool() or {
				rng = saved_rng
				return err
			}
			keep[i] = b
			if b {
				persisted++
			} else {
				dropped++
			}
		}
		mut cmeta := []u8{len: 8}
		defer {
			unsafe {
				cmeta.free()
			}
		}
		encode_u32_le_buf(mut cmeta, 0, u32(persisted))
		encode_u32_le_buf(mut cmeta, 4, u32(dropped))
		_ = trace.record(now_ns, .disk_crash, u32(persisted), u32(dropped), cmeta) or {
			rng = saved_rng
			return err
		}
		for i in 0 .. d.pending.len {
			if keep[i] {
				off := int(d.pending[i].sector) * d.cfg.sector_size
				for j in 0 .. d.cfg.sector_size {
					d.durable_bytes[off + j] = d.pending[i].data[j]
				}
			}
			unsafe {
				if d.pending[i].data.cap > 0 {
					d.pending[i].data.free()
				}
			}
		}
	} else {
		dropped = d.pending.len
		mut cmeta := []u8{len: 8}
		defer {
			unsafe {
				cmeta.free()
			}
		}
		encode_u32_le_buf(mut cmeta, 0, u32(0))
		encode_u32_le_buf(mut cmeta, 4, u32(dropped))
		_ = trace.record(now_ns, .disk_crash, 0, u32(dropped), cmeta)!
		for i in 0 .. d.pending.len {
			unsafe {
				if d.pending[i].data.cap > 0 {
					d.pending[i].data.free()
				}
			}
		}
	}
	d.pending.clear()
	d.crashes_cnt++
	return DiskCrashReport{
		persisted_dirty_sectors: persisted
		dropped_dirty_sectors:   dropped
		durable_digest:          sha256_bytes(d.durable_bytes)
	}
}

// durable_digest returns the canonical 32-byte SHA-256 digest of durable_bytes.
pub fn (d &SimDisk) durable_digest() ![32]u8 {
	if !d.initialized {
		return errors.new_literal(err_uninitialized, .invalid_input, 'uninitialized sim disk')
	}
	return sha256_bytes(d.durable_bytes)
}

// stats returns cumulative SimDisk counters.
pub fn (d &SimDisk) stats() DiskStats {
	return DiskStats{
		writes:       d.writes_cnt
		reads:        d.reads_cnt
		fsyncs:       d.fsyncs_cnt
		crashes:      d.crashes_cnt
		io_faults:    d.faults_cnt
		dirty_queued: d.pending.len
	}
}

// destroy frees durable_bytes and pending sector buffers idempotently under -gc none.
pub fn (mut d SimDisk) destroy() {
	if d.initialized {
		for i in 0 .. d.pending.len {
			unsafe {
				if d.pending[i].data.cap > 0 {
					d.pending[i].data.free()
				}
			}
		}
		unsafe {
			if d.pending.cap > 0 {
				d.pending.free()
			}
			if d.durable_bytes.cap > 0 {
				d.durable_bytes.free()
			}
		}
	}
	d = SimDisk{}
}
