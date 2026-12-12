// Deterministic in-memory simulated network (SimNet) and simulated disk (SimDisk)
// adapters driven by VirtualClock, seeded kernels.random.Rng, FaultInjector, and Trace.
module simulation

import base.errors
import collections as _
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

// validate verifies positive bounds (node_count in 1..1024) and non-unset delivery_order.
pub fn (c NetConfig) validate() ! {
	if c.node_count <= 0 || c.node_count > 1024 || c.max_in_flight <= 0 || c.max_payload_bytes <= 0
		|| c.delivery_order == .unset {
		return errors.new_literal(err_invalid_config, .invalid_input, 'invalid sim net config')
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

// new_sim_net constructs a bounded SimNet after validating cfg.
pub fn new_sim_net(cfg NetConfig) !SimNet {
	cfg.validate()!
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// is_initialized reports whether n was constructed by new_sim_net and not destroyed.
pub fn (n &SimNet) is_initialized() bool {
	return n.initialized
}

// partition symmetrically blocks traffic between distinct nodes a and b (both a->b and b->a).
// Rejects a == b or out-of-range node IDs with err_out_of_bounds.
pub fn (mut n SimNet) partition(a u32, b u32) ! {
	_ = a
	_ = b
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// heal symmetrically restores traffic between distinct nodes a and b.
pub fn (mut n SimNet) heal(a u32, b u32) ! {
	_ = a
	_ = b
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// heal_all clears all active link partitions.
pub fn (mut n SimNet) heal_all() {
}

// is_partitioned reports whether traffic between a and b is currently partitioned.
pub fn (n &SimNet) is_partitioned(a u32, b u32) bool {
	_ = a
	_ = b
	return false
}

// send enqueues payload from src to dst at virtual time now_ns (src == dst allowed as loopback),
// evaluating declared .network_send faults with fault_rng and latency jitter with rng.
// Transactionally preflights queue and trace capacity (rolling back RNG/fault state on capacity
// rejection). Fails with err_network_partitioned when src and dst are partitioned (incrementing
// partition_rejected without drawing RNG), or err_fault_injected on .fail_error.
pub fn (mut n SimNet) send(src u32, dst u32, now_ns u64, payload []u8, mut rng random.Rng, mut fault_rng random.Rng, mut faults FaultInjector, mut trace Trace) !NetSendOutcome {
	_ = src
	_ = dst
	_ = now_ns
	_ = payload
	_ = rng
	_ = fault_rng
	_ = faults
	_ = trace
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// try_deliver inspects the earliest due packet with deliver_at_ns <= now_ns, preserving
// strict per-link FIFO under .fifo_per_link even across delivery-time .delay faults,
// evaluates declared .network_deliver faults with fault_rng, and returns (packet, status).
// Caller owns the returned NetPacket when status == .delivered and must call destroy().
pub fn (mut n SimNet) try_deliver(now_ns u64, mut rng random.Rng, mut fault_rng random.Rng, mut faults FaultInjector, mut trace Trace) !(NetPacket, NetDeliverStatus) {
	_ = now_ns
	_ = rng
	_ = fault_rng
	_ = faults
	_ = trace
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// in_flight returns the number of packets currently queued in n.
pub fn (n &SimNet) in_flight() int {
	return n.live_count
}

// next_delivery_ns returns the earliest scheduled delivery timestamp, or none if empty.
pub fn (n &SimNet) next_delivery_ns() ?u64 {
	return none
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
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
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

// write_sector stages data (len == sector_size) into the un-fsynced write-back cache
// for sector (coalescing repeated writes to the same dirty sector without consuming an
// extra pending slot), evaluating declared .disk_write faults with fault_rng.
// A .fail_error fault returns err_disk_io_fault (240015) leaving disk bytes unchanged;
// .partial_write overlays partial_bytes (< sector_size) onto the sector's latest pending
// (or durable) image. Rejects partial_bytes >= sector_size with err_invalid_fault atomically.
pub fn (mut d SimDisk) write_sector(sector u32, data []u8, now_ns u64, mut fault_rng random.Rng, mut faults FaultInjector, mut trace Trace) !int {
	_ = sector
	_ = data
	_ = now_ns
	_ = fault_rng
	_ = faults
	_ = trace
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// read_sector_into copies sector bytes (latest pending write if dirty, else durable image)
// into caller-provided dst[0..sector_size], evaluating declared .disk_read faults with fault_rng.
// Canonical _into order: inputs (sector, now_ns) precede mut dst.
pub fn (mut d SimDisk) read_sector_into(sector u32, now_ns u64, mut dst []u8, mut fault_rng random.Rng, mut faults FaultInjector, mut trace Trace) !int {
	_ = sector
	_ = now_ns
	_ = dst
	_ = fault_rng
	_ = faults
	_ = trace
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// fsync flushes all pending dirty writes to durable_bytes, evaluating declared .disk_fsync
// faults with fault_rng. A .fail_error fault returns err_disk_io_fault leaving durable_bytes
// and pending writes unchanged. Returns the number of sectors committed.
pub fn (mut d SimDisk) fsync(now_ns u64, mut fault_rng random.Rng, mut faults FaultInjector, mut trace Trace) !u64 {
	_ = now_ns
	_ = fault_rng
	_ = faults
	_ = trace
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// simulate_crash models power loss according to d's DiskCrashPolicy, discarding all
// un-fsynced writes under .drop_all_unflushed or persisting a seeded subset under
// .seeded_partial_unflushed, and records a .disk_crash trace entry.
pub fn (mut d SimDisk) simulate_crash(now_ns u64, mut rng random.Rng, mut trace Trace) !DiskCrashReport {
	_ = now_ns
	_ = rng
	_ = trace
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
}

// durable_digest returns the canonical 32-byte SHA-256 digest of durable_bytes.
pub fn (d &SimDisk) durable_digest() ![32]u8 {
	return errors.new_literal(err_uninitialized, .invalid_input, 'interface stub')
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
	d = SimDisk{}
}
