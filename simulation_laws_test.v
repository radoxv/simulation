module main

import base.clock
import base.context as bctx
import base.errors
import kernels.random
import simulation

fn law_wall() clock.Timestamp {
	return clock.new_timestamp(1_700_000_000, 0, 0, .utc_z, 0, .manual) or {
		errors.destroy_error(err)
		panic('unexpected timestamp error')
	}
}

fn test_law_virtual_clock_monotonicity_vs_reference_oracle() {
	mut rng := random.seeded(random.seed_from_u64(101), .pcg32_v1) or {
		errors.destroy_error(err)
		assert false
		return
	}
	mut vc := simulation.new_virtual_clock(simulation.VirtualClockConfig{
		initial_wall:     law_wall()
		initial_mono_ns:  1_000
		max_advance_ns:   10_000
		wall_skew_policy: .allow_wall_jumps
	}) or {
		errors.destroy_error(err)
		assert false
		return
	}
	defer {
		vc.destroy()
	}

	mut ref_ns := u64(1_000)
	for i in 0 .. 100 {
		delta := rng.next_u64_bounded(10_001) or {
			errors.destroy_error(err)
			assert false
			return
		}
		prev := vc.now_ns()
		got := vc.advance_ns(delta) or {
			errors.destroy_error(err)
			assert false
			return
		}
		ref_ns += delta
		assert got == ref_ns
		assert got >= prev
		if i % 10 == 0 {
			skew := (i64(i) - 50) * 1_000_000
			vc.apply_wall_skew(skew) or {
				errors.destroy_error(err)
				assert false
				return
			}
			assert vc.now_ns() == ref_ns
		}
	}
}

fn run_law_sha256_boundary_padding_and_split_writes() ! {
	// Test boundary lengths: 0, 55, 56, 63, 64, 65, 128
	lens := [0, 55, 56, 63, 64, 65, 128]
	defer {
		unsafe {
			lens.free()
		}
	}
	mut h := unsafe { &simulation.Hasher256(vcalloc(int(sizeof(simulation.Hasher256)))) }
	if h == unsafe { nil } {
		return error('oom')
	}
	defer {
		unsafe {
			free(h)
		}
	}
	mut buf := []u8{len: 128}
	defer {
		unsafe {
			buf.free()
		}
	}
	for n in lens {
		for i in 0 .. n {
			buf[i] = u8((i * 31 + 7) & 0xff)
		}
		data := unsafe { buf[..n] }
		one_shot := simulation.sha256_bytes(data)
		unsafe {
			*h = simulation.new_hasher256()
		}
		mut pos := 0
		for pos < n {
			step := if n - pos >= 13 { 13 } else { n - pos }
			h.write(data[pos..pos + step])
			pos += step
		}
		split_sum := h.sum()!
		assert simulation.digest_equals(one_shot, split_sum)
		if n == 64 {
			mut hex_buf := []u8{len: 64}
			defer {
				unsafe { hex_buf.free() }
			}
			_ = simulation.digest_hex_into(one_shot, mut hex_buf)!
			expected_64 := 'c6ab9724ade5b6a7a1edfffb12f3aa9181351355af8fd08c919952ad211339dd'
			for k in 0 .. 64 {
				assert hex_buf[k] == expected_64[k]
			}
		}
	}
}

fn test_law_sha256_boundary_padding_and_split_writes() {
	run_law_sha256_boundary_padding_and_split_writes() or {
		errors.destroy_error(err)
		assert false
	}
}

fn test_law_trace_roundtrip_and_single_bit_tamper() {
	mut tr := unsafe { &simulation.Trace(vcalloc(int(sizeof(simulation.Trace)))) }
	if tr == unsafe { nil } {
		assert false
		return
	}
	defer {
		tr.destroy()
		unsafe {
			free(tr)
		}
	}
	unsafe {
		*tr = simulation.new_trace(simulation.TraceConfig{
			build_tag:         'law-trace-v1'
			seed:              777
			rng_algorithm:     .xoshiro256ss_v1
			checksum:          .crc32c
			max_entries:       16
			max_payload_bytes: 64
			max_tag_bytes:     32
		}) or {
			errors.destroy_error(err)
			assert false
			return
		}
	}
	p := [u8(10), 20, 30, 40]
	defer {
		unsafe {
			p.free()
		}
	}
	for i in 0 .. 5 {
		_ = tr.record(u64(i * 100), .event_dispatch, u32(i + 1), u32(i + 10), p) or {
			errors.destroy_error(err)
			assert false
			return
		}
	}
	orig_digest := tr.digest() or {
		errors.destroy_error(err)
		assert false
		return
	}
	orig_crc := tr.crc32c() or {
		errors.destroy_error(err)
		assert false
		return
	}
	sz := tr.encoded_size_bytes() or {
		errors.destroy_error(err)
		assert false
		return
	}
	mut frame := []u8{len: sz}
	defer {
		unsafe {
			frame.free()
		}
	}
	_ = tr.encode_into(mut frame) or {
		errors.destroy_error(err)
		assert false
		return
	}
	limits := simulation.TraceDecodeLimits{
		max_frame_bytes:   4096
		max_entries:       16
		max_payload_bytes: 64
		max_tag_bytes:     32
	}
	mut dec := unsafe { &simulation.Trace(vcalloc(int(sizeof(simulation.Trace)))) }
	if dec == unsafe { nil } {
		assert false
		return
	}
	defer {
		dec.destroy()
		unsafe {
			free(dec)
		}
	}
	unsafe {
		*dec = simulation.decode_trace(frame, .crc32c, limits) or {
			errors.destroy_error(err)
			assert false
			return
		}
	}
	dec_digest := dec.digest() or {
		errors.destroy_error(err)
		assert false
		return
	}
	dec_crc := dec.crc32c() or {
		errors.destroy_error(err)
		assert false
		return
	}
	assert simulation.digest_equals(orig_digest, dec_digest)
	assert orig_crc == dec_crc

	// Exhaustive single-bit tamper at EVERY byte must fail closed with err_invalid_trace.
	for idx in 0 .. frame.len {
		frame[idx] ^= 0x01
		if mut bad := simulation.decode_trace(frame, .crc32c, limits) {
			bad.destroy()
			assert false
		} else {
			assert errors.code_of(err) == simulation.err_invalid_trace
			errors.destroy_error(err)
		}
		frame[idx] ^= 0x01
	}
}

fn test_law_sim_net_conservation_and_symmetry() {
	mut net := simulation.new_sim_net(simulation.NetConfig{
		node_count:        4
		max_in_flight:     32
		max_payload_bytes: 64
		base_latency_ns:   10
		max_jitter_ns:     20
		delivery_order:    .fifo_per_link
	}) or {
		errors.destroy_error(err)
		assert false
		return
	}
	defer {
		net.destroy()
	}
	mut rng := unsafe { &random.Rng(vcalloc(int(sizeof(random.Rng)))) }
	mut frng := unsafe { &random.Rng(vcalloc(int(sizeof(random.Rng)))) }
	if rng == unsafe { nil } || frng == unsafe { nil } {
		unsafe {
			if rng != nil {
				free(rng)
			}
			if frng != nil {
				free(frng)
			}
		}
		assert false
		return
	}
	defer {
		unsafe {
			free(rng)
			free(frng)
		}
	}
	unsafe {
		*rng = random.seeded(random.seed_from_u64(303), .pcg32_v1) or {
			errors.destroy_error(err)
			assert false
			return
		}
		*frng = random.seeded(random.seed_from_u64(404), .pcg32_v1) or {
			errors.destroy_error(err)
			assert false
			return
		}
	}
	mut fi := simulation.new_fault_injector(simulation.FaultInjectorConfig{
		max_rules:         4
		max_custom_points: 0
		max_tag_bytes:     16
	}) or {
		errors.destroy_error(err)
		assert false
		return
	}
	defer {
		fi.destroy()
	}
	fi.inject(simulation.FaultRule{
		rule_id:         1
		point:           .network_send
		kind:            .drop
		schedule:        .probabilistic
		probability:     0.25
		max_activations: 100
	}) or {
		errors.destroy_error(err)
		assert false
		return
	}
	mut tr := simulation.new_trace(simulation.TraceConfig{
		build_tag:         'net-law'
		seed:              303
		rng_algorithm:     .pcg32_v1
		checksum:          .crc32c
		max_entries:       128
		max_payload_bytes: 64
		max_tag_bytes:     32
	}) or {
		errors.destroy_error(err)
		assert false
		return
	}
	defer {
		tr.destroy()
	}
	// Symmetric partition check
	net.partition(1, 2) or {
		errors.destroy_error(err)
		assert false
		return
	}
	assert net.is_partitioned(1, 2) && net.is_partitioned(2, 1)
	net.heal(1, 2) or {
		errors.destroy_error(err)
		assert false
		return
	}
	assert !net.is_partitioned(1, 2) && !net.is_partitioned(2, 1)

	msg := [u8(1), 2, 3]
	defer {
		unsafe {
			msg.free()
		}
	}
	for i in 0 .. 20 {
		_ = net.send(0, u32((i % 3) + 1), u64(i * 5), msg, mut rng, mut frng, mut fi,
			mut tr) or {
			errors.destroy_error(err)
			assert false
			return
		}
	}
	for {
		mut pkt, status := net.try_deliver(500, mut rng, mut frng, mut fi, mut tr) or {
			errors.destroy_error(err)
			assert false
			return
		}
		if status == .delivered {
			pkt.destroy()
		} else if status == .empty {
			break
		}
	}
	st := net.stats()
	assert st.sent == st.delivered + st.dropped + u64(st.in_flight)
	assert st.in_flight == 0
}

fn test_law_sim_disk_shadow_oracle_and_seeded_crash() {
	// Independent shadow image oracle under .drop_all_unflushed
	mut disk := simulation.new_sim_disk(simulation.DiskConfig{
		sector_size:        64
		sector_count:       4
		max_pending_writes: 4
		crash_policy:       .drop_all_unflushed
	}) or {
		errors.destroy_error(err)
		assert false
		return
	}
	defer {
		disk.destroy()
	}
	mut frng := unsafe { &random.Rng(vcalloc(int(sizeof(random.Rng)))) }
	mut crng := unsafe { &random.Rng(vcalloc(int(sizeof(random.Rng)))) }
	if frng == unsafe { nil } || crng == unsafe { nil } {
		unsafe {
			if frng != nil {
				free(frng)
			}
			if crng != nil {
				free(crng)
			}
		}
		assert false
		return
	}
	defer {
		unsafe {
			free(frng)
			free(crng)
		}
	}
	unsafe {
		*frng = random.seeded(random.seed_from_u64(1), .pcg32_v1) or {
			errors.destroy_error(err)
			assert false
			return
		}
		*crng = random.seeded(random.seed_from_u64(2), .pcg32_v1) or {
			errors.destroy_error(err)
			assert false
			return
		}
	}
	mut fi := simulation.new_fault_injector(simulation.FaultInjectorConfig{
		max_rules:         4
		max_custom_points: 0
		max_tag_bytes:     16
	}) or {
		errors.destroy_error(err)
		assert false
		return
	}
	defer {
		fi.destroy()
	}
	mut tr := simulation.new_trace(simulation.TraceConfig{
		build_tag:         'disk-law'
		seed:              1
		rng_algorithm:     .pcg32_v1
		checksum:          .crc32c
		max_entries:       32
		max_payload_bytes: 64
		max_tag_bytes:     32
	}) or {
		errors.destroy_error(err)
		assert false
		return
	}
	defer {
		tr.destroy()
	}
	s_durable := []u8{len: 64, init: u8(0x3c)}
	s_dirty := []u8{len: 64, init: u8(0x7e)}
	defer {
		unsafe {
			s_durable.free()
			s_dirty.free()
		}
	}
	_ = disk.write_sector(1, s_durable, 10, mut frng, mut fi, mut tr) or {
		errors.destroy_error(err)
		assert false
		return
	}
	_ = disk.fsync(20, mut frng, mut fi, mut tr) or {
		errors.destroy_error(err)
		assert false
		return
	}
	mut shadow := []u8{len: 256}
	defer {
		unsafe {
			shadow.free()
		}
	}
	for i in 0 .. 64 {
		shadow[64 + i] = 0x3c
	}
	expected_digest := simulation.sha256_bytes(shadow)

	_ = disk.write_sector(1, s_dirty, 30, mut frng, mut fi, mut tr) or {
		errors.destroy_error(err)
		assert false
		return
	}
	_ = disk.write_sector(2, s_dirty, 40, mut frng, mut fi, mut tr) or {
		errors.destroy_error(err)
		assert false
		return
	}
	crep := disk.simulate_crash(50, mut crng, mut tr) or {
		errors.destroy_error(err)
		assert false
		return
	}
	assert crep.persisted_dirty_sectors == 0 && crep.dropped_dirty_sectors == 2
	assert simulation.digest_equals(crep.durable_digest, expected_digest)

	// .seeded_partial_unflushed exact sector-by-sector determinism across identical seeds.
	mut pd1 := simulation.new_sim_disk(simulation.DiskConfig{
		sector_size:        64
		sector_count:       4
		max_pending_writes: 4
		crash_policy:       .seeded_partial_unflushed
	}) or {
		errors.destroy_error(err)
		assert false
		return
	}
	mut pd2 := simulation.new_sim_disk(simulation.DiskConfig{
		sector_size:        64
		sector_count:       4
		max_pending_writes: 4
		crash_policy:       .seeded_partial_unflushed
	}) or {
		errors.destroy_error(err)
		assert false
		return
	}
	defer {
		pd1.destroy()
		pd2.destroy()
	}
	mut tr_p1 := simulation.new_trace(simulation.TraceConfig{
		build_tag:         'p1'
		seed:              77
		rng_algorithm:     .pcg32_v1
		checksum:          .crc32c
		max_entries:       16
		max_payload_bytes: 32
		max_tag_bytes:     16
	}) or {
		errors.destroy_error(err)
		assert false
		return
	}
	mut tr_p2 := simulation.new_trace(simulation.TraceConfig{
		build_tag:         'p2'
		seed:              77
		rng_algorithm:     .pcg32_v1
		checksum:          .crc32c
		max_entries:       16
		max_payload_bytes: 32
		max_tag_bytes:     16
	}) or {
		errors.destroy_error(err)
		assert false
		return
	}
	defer {
		tr_p1.destroy()
		tr_p2.destroy()
	}
	mut pr1 := unsafe { &random.Rng(vcalloc(int(sizeof(random.Rng)))) }
	mut pr2 := unsafe { &random.Rng(vcalloc(int(sizeof(random.Rng)))) }
	if pr1 == unsafe { nil } || pr2 == unsafe { nil } {
		unsafe {
			if pr1 != nil {
				free(pr1)
			}
			if pr2 != nil {
				free(pr2)
			}
		}
		assert false
		return
	}
	defer {
		unsafe {
			free(pr1)
			free(pr2)
		}
	}
	unsafe {
		*pr1 = random.seeded(random.seed_from_u64(77), .pcg32_v1) or {
			errors.destroy_error(err)
			assert false
			return
		}
		*pr2 = random.seeded(random.seed_from_u64(77), .pcg32_v1) or {
			errors.destroy_error(err)
			assert false
			return
		}
	}
	mut sec_buf := []u8{len: 64}
	defer {
		unsafe { sec_buf.free() }
	}
	for s := u32(0); s < 4; s++ {
		for k in 0 .. 64 {
			sec_buf[k] = u8(0x10 + s)
		}
		_ = pd1.write_sector(s, sec_buf, 10 + u64(s), mut frng, mut fi, mut tr_p1) or {
			errors.destroy_error(err)
			assert false
			return
		}
		_ = pd2.write_sector(s, sec_buf, 10 + u64(s), mut frng, mut fi, mut tr_p2) or {
			errors.destroy_error(err)
			assert false
			return
		}
	}
	pcr1 := pd1.simulate_crash(50, mut pr1, mut tr_p1) or {
		errors.destroy_error(err)
		assert false
		return
	}
	pcr2 := pd2.simulate_crash(50, mut pr2, mut tr_p2) or {
		errors.destroy_error(err)
		assert false
		return
	}
	assert simulation.digest_equals(pcr1.durable_digest, pcr2.durable_digest)
	assert pcr1.persisted_dirty_sectors == pcr2.persisted_dirty_sectors
	assert pcr1.persisted_dirty_sectors + pcr1.dropped_dirty_sectors == 4
}

fn law_sim_step(mut sim simulation.Sim, step u64, _ voidptr) !simulation.StepControl {
	r := sim.next_random_u64()!
	payload := [u8(r & 0xff), u8(step & 0xff)]
	defer {
		unsafe {
			payload.free()
		}
	}
	_ = sim.record_nondet_input(u32(step), 1, payload)!
	return .continue_sim
}

fn run_law_sim_same_seed_replay_determinism() ! {
	cfg := simulation.SimConfig{
		build_tag:               'law-sim'
		seed:                    2026
		rng_algorithm:           .pcg32_v1
		clock:                   simulation.VirtualClockConfig{
			initial_wall:     law_wall()
			initial_mono_ns:  0
			max_advance_ns:   1_000
			wall_skew_policy: .forbid_wall_jumps
		}
		faults:                  simulation.FaultInjectorConfig{
			max_rules:         4
			max_custom_points: 0
			max_tag_bytes:     16
		}
		trace_checksum:          .crc32c
		max_trace_entries:       64
		max_trace_payload_bytes: 32
		max_tag_bytes:           16
		net_mode:                .disabled
		disk_mode:               .disabled
	}
	mut s1 := unsafe { &simulation.Sim(vcalloc(int(sizeof(simulation.Sim)))) }
	mut s2 := unsafe { &simulation.Sim(vcalloc(int(sizeof(simulation.Sim)))) }
	if s1 == unsafe { nil } || s2 == unsafe { nil } {
		unsafe {
			if s1 != nil {
				free(s1)
			}
			if s2 != nil {
				free(s2)
			}
		}
		return error('oom')
	}
	defer {
		s1.destroy()
		s2.destroy()
		unsafe {
			free(s1)
			free(s2)
		}
	}
	unsafe {
		*s1 = simulation.new_sim(cfg)!
		*s2 = simulation.new_sim(cfg)!
	}
	opts := simulation.SimRunOptions{
		max_steps:           10
		max_virtual_time_ns: 2000
		step_advance_ns:     100
		safety_policy:       .none
		liveness_policy:     .none
	}
	mut ctx := bctx.background()
	r1 := s1.run(mut ctx, opts, law_sim_step, unsafe { nil }, unsafe { nil }, unsafe { nil })!
	r2 := s2.run(mut ctx, opts, law_sim_step, unsafe { nil }, unsafe { nil }, unsafe { nil })!
	assert simulation.digest_equals(r1.trace_digest, r2.trace_digest)
	vrep := s2.replay_verify(s1.trace_view(), .exact_strict)!
	assert vrep.matched && vrep.first_divergence_index == -1
}

fn test_law_sim_same_seed_replay_determinism() {
	run_law_sim_same_seed_replay_determinism() or {
		errors.destroy_error(err)
		assert false
	}
}

fn assert_trace_crc32c_eq(a &simulation.Trace, b &simulation.Trace) ! {
	ca := a.crc32c()!
	cb := b.crc32c()!
	assert ca == cb
}

fn run_law_trace_v2_roundtrip_and_seek_oracle() ! {
	n := 512
	mut tr := simulation.new_trace(simulation.TraceConfig{
		build_tag:         'law-v2-oracle'
		seed:              202609
		rng_algorithm:     .xoshiro256ss_v1
		checksum:          .crc32c
		max_entries:       n
		max_payload_bytes: 32
		max_tag_bytes:     32
	})!
	defer { tr.destroy() }

	mut rng := random.seeded(random.seed_from_u64(0x50_5050), .pcg32_v1)!
	mut t := u64(10_000)
	mut actor := u32(1)
	mut code := u32(10)
	mut pbuf := []u8{len: 16}
	defer { unsafe { pbuf.free() } }
	for i in 0 .. 16 {
		pbuf[i] = u8(i * 13 + 7)
	}
	empty_p := []u8{}
	for i in 0 .. n {
		r := rng.next_u64()!
		// Frequent duplicate timestamps (37.5%) and non-monotonic actor/code jumps.
		if (r & 7) >= 3 {
			t += (r >> 3) & 0x3ff
		}
		if (r & 3) == 0 {
			actor = u32((r >> 16) % 50)
		}
		if (r & 3) == 1 {
			code = u32((r >> 24) % 100)
		}
		k_u8 := u8(1 + ((r >> 32) % 12))
		kind := unsafe { simulation.TraceEntryKind(k_u8) }
		plen := if (i & 3) == 0 { int((r >> 40) % 17) } else { 0 }
		payload := if plen > 0 { pbuf[..plen] } else { empty_p }
		_ = tr.record(t, kind, actor, code, payload)!
	}

	v1_sz := tr.encoded_size_bytes()!
	mut v1_buf := []u8{len: v1_sz}
	defer { unsafe { v1_buf.free() } }
	_ = tr.encode_into(mut v1_buf)!

	// Non-power-of-two checkpoint interval (17) exercises partial trailing chunk.
	opts := simulation.TraceV2Options{
		checkpoint_interval: 17
	}
	v2_sz := tr.encoded_v2_size_bytes(opts)!
	assert v2_sz < v1_sz
	mut v2_buf := []u8{len: v2_sz}
	defer { unsafe { v2_buf.free() } }
	_ = tr.encode_v2_into(mut v2_buf, opts)!

	lim := simulation.TraceDecodeLimits{
		max_frame_bytes:   u64(v1_sz) + 64
		max_entries:       n
		max_payload_bytes: 32
		max_tag_bytes:     32
	}
	mut dec_v1 := simulation.decode_trace(v1_buf, .crc32c, lim)!
	defer { dec_v1.destroy() }
	mut dec_v2 := simulation.decode_trace(v2_buf, .crc32c, lim)!
	defer { dec_v2.destroy() }

	// Bit-identical canonical digest(), entries_digest(), crc32c(), and exact entry-by-entry parity.
	assert simulation.digest_equals(tr.digest()!, dec_v2.digest()!)
	assert simulation.digest_equals(dec_v1.digest()!, dec_v2.digest()!)
	assert simulation.digest_equals(tr.entries_digest()!, dec_v2.entries_digest()!)
	assert_trace_crc32c_eq(&tr, &dec_v2)!
	rep := tr.verify_replay(&dec_v2, .exact_strict)!
	assert rep.matched && rep.entries_compared == n

	// Exhaustive index seek parity for every single entry 0..n-1.
	idx := simulation.open_trace_v2_index(v2_buf, .crc32c, lim)!
	for i in 0 .. n {
		got := idx.entry_at(i)!
		exp := tr.at(i)!
		assert got.seq == exp.seq && got.time_ns == exp.time_ns && got.kind == exp.kind
			&& got.actor_id == exp.actor_id && got.code == exp.code
			&& got.payload.len == exp.payload.len
		for j in 0 .. exp.payload.len {
			assert got.payload[j] == exp.payload[j]
		}
	}

	// Differential time-seek oracle across 200 boundary and random queries vs linear scan.
	first_t := (tr.at(0)!).time_ns
	last_t := tr.last_time_ns()
	span := last_t - first_t + 20
	for q in 0 .. 200 {
		target := if q == 0 {
			u64(0)
		} else if q == 1 {
			first_t
		} else if q == 2 {
			last_t
		} else if q == 3 {
			last_t + 1
		} else {
			first_t + (rng.next_u64()! % span)
		}
		mut exp_idx := -1
		for i in 0 .. n {
			if (tr.at(i)!).time_ns >= target {
				exp_idx = i
				break
			}
		}
		res := idx.seek_time_ns(target)!
		if exp_idx < 0 {
			assert !res.found && res.index == -1
		} else {
			exp := tr.at(exp_idx)!
			assert res.found && res.index == exp_idx && res.entry.time_ns == exp.time_ns
				&& res.entry.seq == exp.seq && res.entry.actor_id == exp.actor_id
				&& res.entry.code == exp.code
		}
	}
}

fn test_law_trace_v2_roundtrip_and_seek_oracle() {
	run_law_trace_v2_roundtrip_and_seek_oracle() or {
		errors.destroy_error(err)
		assert false
	}
}
