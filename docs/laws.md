# Mathematical Laws & Independent Oracles — `radoxv/simulation`

Every law below is an acceptance target verified by native law tests
(`*_laws_test.v`) using pinned PRNG seeds and independent reference oracles
(never reusing SUT internals to compute expected outputs).

## 1. Root Module `simulation`

1. **VirtualClock Monotonicity & Wall/Mono Separation:**
   - For any sequence of valid non-negative advances $\Delta_1, \dots, \Delta_k$:
     $t_{\text{mono}}(k) = t_{\text{mono}}(0) + \sum_{i=1}^k \Delta_i$ (checked
     against an independent widened `u128`/checked-`u64` reference sum) and
     $t_{\text{mono}}(i) \le t_{\text{mono}}(i+1)$.
   - Under `.allow_wall_jumps`, positive or negative `apply_wall_skew` shifts
     wall time while leaving `now_ns()` strictly invariant.
   - Any negative delta, past `target_ns`, step $> \text{max\_advance\_ns}$, or
     overflow leaves both clocks byte-identical (error atomicity).
2. **FaultInjector Declared-Point & Determinism Laws:**
   - Undeclared custom points and incompatible `(point, kind)` pairs are
     unconditionally rejected (`err_unknown_fault_point` / `err_invalid_fault`).
   - Activation count never exceeds `rule.max_activations`.
   - Two injectors fed identical seeds, rules, and query sequences yield
     identical `FaultDecision` sequences.
3. **Trace Round-Trip & Replay Determinism:**
   - For any valid trace $T$:
     $\text{decode}(\text{encode}(T)) \equiv T$ (identical header, identical
     entries, identical 256-bit SHA-256 digest, identical CRC32C).
   - Single-bit mutation of any encoded frame byte fails closed with
     `err_invalid_trace`.
   - Two `Sim` runs with identical `SimConfig` (including `seed` and
     `rng_algorithm`), identical fault rules, and identical scenario callback
     produce identical `Trace` SHA-256 digests (`ReplayReport.matched == true`).
4. **SimNet & SimDisk Conservation and Crash-Durability Laws:**
   - **Network partition symmetry:** `partition(a, b)` blocks both `a -> b` and
     `b -> a`; `heal(a, b)` restores both.
   - **Packet accounting:** with no `.duplicate` faults,
     $\text{sent} = \text{delivered} + \text{dropped} + \text{in\_flight}$.
   - **Disk durability separation:** under `.drop_all_unflushed`, `simulate_crash`
     restores every sector byte-for-byte to the exact state after the last
     successful `fsync` (independent shadow-image oracle). Under
     `.seeded_partial_unflushed`, identical seeds reproduce the exact same
     surviving sector subset.
5. **SHA-256 Conformance:**
   - `Hasher256` matches official NIST FIPS 180-4 test vectors (`""`, `"abc"`,
     448-bit multi-block message).

## 2. Submodule `simulation.engine`

1. **DES Stable Total-Order Refinement:**
   - Against an independent sorted-list reference oracle of `(time_ns, priority,
     seq, payload)`, `Simulation` dispatches live non-canceled events in exact
     lexicographic order (`(time_ns, priority, seq)` under `.priority_then_fifo`,
     `(time_ns, seq)` under `.fifo_only`), never dispatching any canceled event.
   - Clock monotonicity: every dispatched event satisfies
     $t_{\text{prev}} \le t_{\text{ev}} \le t_{\text{until}}$.
   - Tombstone compaction boundedness: interleaved schedule/cancel sequences
     whose live count never exceeds `max_events` compact dead heap tombstones
     automatically without spurious `err_limit_exceeded`, subject to the
     underlying `SlotMap` `.retire_slot` per-slot generation ceiling
     ($2^{32} - 1$ reuse cycles per slot).
2. **RK4 4th-Order Convergence Law:**
   - On the analytical ODE $\dot{y} = -y$, $y(0) = 1$, exact solution
     $y(T) = e^{-T}$ at $T = 1.0$:
     comparing step sizes $h = 0.1 \to 0.05 \to 0.025$ yields global error
     ratios $E(0.1)/E(0.05) \approx 16.6820$ and
     $E(0.05)/E(0.025) \approx 16.3371$, both strictly inside $(15.5, 17.0)$.
   - Contrast oracle: Forward Euler on the same ODE yields error ratio
     $\approx 2^1 = 2$.
3. **Symplectic Energy Conservation & Time-Reversibility Law:**
   - On the undamped harmonic oscillator $\ddot{q} = -\omega^2 q$ with
     Hamiltonian $H(q, v) = \frac{1}{2}(v^2 + \omega^2 q^2)$ ($\omega = 2.0$,
     $q_0 = 1.0$, $v_0 = 0.0$, $dt = 0.01$, $N = 10{,}000$ steps = $100\text{ s}$):
     - `.velocity_verlet` maintains bounded relative energy oscillation
       $|H_n - H_0| / H_0 < 10^{-3}$ with zero secular growth (whereas
       `.euler` exhibits secular energy blow-up!).
     - **Time-reversibility:** stepping forward $N$ steps from $(q_0, v_0)$ to
       $(q_N, v_N)$, negating velocity to $(q_N, -v_N)$, and stepping forward
       $N$ steps returns to $(q_0, -v_0)$ within $10^{-11}$!
4. **Integrator Error Atomicity & Stability Bounds:**
   - Any NaN/Inf state, NaN/Inf derivative, or post-step L2 norm exceeding
     `max_state_norm` fails closed leaving `dst` untouched.

## 3. Submodule `simulation.robotics_sim`

1. **Receipt Digest Integrity & Round-Trip Law:**
   - `decode_receipt(encode_into(r))` preserves every field and passes
     `verify()`.
   - Mutating any field or frame byte invalidates `verify()` / `decode_receipt`
     (`err_invalid_receipt`).
2. **Deterministic Replay & Seed Sensitivity Law:**
   - Re-running the same `Scenario` on the same deterministic `ProviderRef`
     satisfies `verify_replay_match(r1, r2)` (identical `scenario_digest`,
     `trajectory_digest`, `final_state_digest`).
   - Changing `seed` on a stochastic-noise provider or changing initial
     state/control inputs changes the trajectory digest and fails
     `verify_replay_match` with `err_replay_mismatch`.
3. **Physical Reference Oracles:**
   - `PointMassProvider` (undamped, zero control) matches analytical cosine
     trajectory $q(t) = q_0 \cos(\omega t)$ where $\omega = \sqrt{k/m}$.
   - `DiffDriveProvider` (equal wheel speeds $v_L = v_R = v$) moves in a
     straight line $x(T) = x_0 + v T \cos\theta_0$, $y(T) = y_0 + v T
     \sin\theta_0$ with constant heading $\theta(T) = \theta_0$; opposite wheel
     speeds $v_L = -v_R$ rotate in place with constant $(x, y)$ and
     $\theta(T) = \theta_0 + \frac{2 v_R}{L} T$.
4. **Honest Safety Boundary Invariant:**
   - Every constructed or decoded `Receipt` enforces
     `safety_claim == .no_safety_claim` and non-empty validated `SimToRealGap`.
