# Pre-registered test: does a 4× speed factor change how attacks look?

**Status: criterion fixed before any test flight was run.** This file, the test config
(`scenarios/configs/speedtest_attack.json`) and the evaluation script
(`analysis/speed_factor_attack_test.py`) were committed before the test data existed, so the
criterion can't be adjusted to fit the result. The result is appended at the end afterwards,
without changing anything above it.

## Why

The healthy-flight check (`results/speed_factor_check.md`) showed that 1× and 4× give the same
sensor rates and EKF2 statistics (within ~1%), but it says nothing about attacks, which is what the
detector must find. It also showed an unexplained ~0.48 s phase shift in the flight path. A wall-clock
bug (something using real time instead of simulation time) would show up in an attack test as
attacks developing at a different rate, roughly a factor 3.3 at 4×, not 1%.

Already checked on the 4× pilot: the spoofer's ramp follows the exact formula in simulation time
(max deviation 0.002 cm) and attacks start 0.04–0.08 s after the configured time. So the spoofer
does not use the wall clock. This test adds 1× and the EKF2 response.

## Runs

Three scenarios (`scenarios/configs/speedtest_attack.json`), each flown **twice at 1× and twice at
4×** with identical wind and noise seed (12 flights, ~50 min):

- **A:** naive attacker, 0.3 m/s, no ramp, PX4's built-in GPS noise, 4 m/s wind.
- **B:** consistent attacker, 1.0 m/s, 60 s ramp, realistic GPS noise, 4 m/s wind.
- **C:** consistent attacker, **0.1 m/s**, 60 s ramp, realistic GPS noise, 4 m/s wind: the slow,
  hard case the project is about. Smaller signals make any detection slower, which gives small
  1×-vs-4× differences the longest time to grow into a measurable difference.

Attack starts 60 s into a 300 s mission (rectangle, 20 m, 5 m/s).

## Reference detector (fixed, not tuned)

All times are **simulation time, measured from the attack onset logged by the spoofer** (first
`gnss_spoof_status.active` sample), never from the runner's clock or the mission start.

1. `i_k` = **minus** EKF2's GNSS position innovation (`estimator_aid_src_gnss_pos.innovation`,
   instance 0) projected on the attack's drift direction. PX4 defines innovation as
   *prediction − measurement*, so a measurement drifting along the attack direction gives a
   negative innovation; the minus sign makes the attack push `i_k` upward.
2. `z_k = i_k / σ_k`, with `σ_k` = EKF2's own predicted innovation std along the drift direction
   (from `innovation_variance`). Not a baseline window: realistic GNSS error drifts slowly
   (120 s correlation), which shifts any short baseline and made an earlier draft of this
   yardstick fire on noise alone (found in a dry run on pilot data, before this file was committed).
3. One-sided CUSUM from onset: `g_0 = 0`, `g_k = max(0, g_{k−1} + z_k − 0.5)`.
4. Detection time = first time after onset with `g_k ≥ 50`; "not detected" if that doesn't happen
   before the land command.

This is not the project's detector (that's designed in Session 3). It's a fixed yardstick for
comparing speeds.

**How the yardstick was calibrated:** its design was adjusted after looking at **pilot flights**
(`datasets/dataset_pilot`, flown at 4×), never at test flights. A first draft had the innovation
sign wrong and normalised by a 60 s baseline window. On the pilot flights it never fired on a real
naive attack and fired on noise alone within ~2 s on a consistent attack with realistic GPS noise.
Both were fixed (sign, and normalisation by EKF2's predicted innovation std) and the constants above
(slack 0.5, threshold 50) were then locked. The test flights did not exist at that point; this
document was committed and pushed before the first test flight started.

## Pass criteria

- **C1 (attack timing):** in every run, the logged onset is within 0.1 s of the configured trigger
  time (60 s after mission start), and the spoofer's offset follows the exact ramp formula within
  1 cm over the whole attack.
- **C2 (detection time):** for each scenario,
  `|mean(t_1×) − mean(t_4×)| ≤ max(|t_1×a − t_1×b|, |t_4×a − t_4×b|, floor)`, with
  `floor = max(1.0 s, 10 % of the mean detection time over all four runs)`.
  If no run of a scenario detects the attack, C2 passes only if all four runs agree (none detects).
  The floor exists because same-seed runs at the same speed may be nearly identical; the relative
  part keeps it meaningful when detection is fast (1 s would be 20–30 % of a few-second detection).
- **C3 (true position error at attack end, always valued):** for each scenario, with `e` = true
  horizontal position error (EKF2 estimate vs ground truth) 240 s after onset,
  `|mean(e_1×) − mean(e_4×)| ≤ max(|e_1×a − e_1×b|, |e_4×a − e_4×b|, floor)`, with
  `floor = max(0.5 m, 5 % of the mean e over all four runs)`.

**Honest limits of this test.**
- For the consistent attacker (B, C) the dry run on pilot flights showed the yardstick never fires and
  the mean along-drift signature stays within ±0.03σ: the attack leaves essentially no trace in the
  GNSS position innovations. C2 will therefore most likely pass for B and C because nothing fires,
  which tests little. C3 is what always has a value there.
- C3 mostly checks the attack's *effect*: when EKF2 follows the spoofed GNSS, the true error is close
  to the injected offset, which C1 already checks. C3 is a guard against a gross timing bug in the
  chain spoofer → EKF2 → controller (a 4× wall-clock bug would shift it by ~3×), not a strong test
  of the signals the Session 3 detector will use. That is why those signals are reported below.

## Reported, not decisive

For each scenario, the RMS difference between curves vs time since onset, 1×-vs-4× (mean over the
4 cross pairs) compared with same-speed pairs (mean over the 2 pairs):

- GNSS position innovation along the drift
- GNSS velocity innovation along the drift
- **EKF2 accelerometer bias estimate along the drift** (`estimator_states[13..15]`): one of the
  places EKF2 may "explain away" a consistent attack, so a likely Session 3 signal
- True position error
- Also per run: whether the yardstick fires in the 60 s before onset (noise check), the mean
  along-drift signature `z̄`, and the CUSUM value at the land command.

EKF2's wind estimate is not compared: wind estimation is off by default (`EKF2_DRAG_CTRL = 0`), so
it is always 0. (If Session 3 wants wind-estimate features, drag fusion must be enabled.)

## Decision rule

C1, C2 **and** C3 pass for **all three** scenarios → the full dataset is generated at 4×, and this
comparison goes into the README. Otherwise the full dataset is generated at 1×.

## Result

*(appended after the test; nothing above this line is changed)*

**Timeline (server-side):** this document was pushed to GitHub in commit `2db88fe` at
2026-12-02 03:02:36 (+01:00), per GitHub's activity log for the branch. The first test flight's data
folder was created at 03:46:10. All 12 test flights completed (none failed); full tables in
`results/speed_factor_attack_test.md` (`analysis/speed_factor_attack_test.py`).

### Pre-registered result: PASS

| Scenario | C1 attack timing | C2 detection time | C3 true error at attack end |
|---|---|---|---|
| A naive 0.3 m/s | PASS (onset +0.04–0.06 s, ramp within 0.001 cm) | PASS: 14.4–15.5 s at both speeds; means differ by 0.01 s (tolerance 1.50 s) | PASS: 71.04–71.07 m |
| B consistent 1.0 m/s | PASS | PASS, trivially: not detected in any run | PASS: 207.3–207.5 m |
| C consistent 0.1 m/s | PASS | PASS, trivially: not detected in any run | PASS: 18.8–19.0 m |

By the pre-registered rule, the full dataset would be generated at 4×.

### Decision: deviate from the rule, in the conservative direction: full dataset at 1×

The criterion covered the attack's timing and effect, not the IMU-related EKF2 signals that the
Session 3 detector is likely to need for the consistent attacker. Those were only *reported*. They
show the following. This is an **exploratory, post-hoc** observation, not part of the pre-registered
test.

- In all three scenarios, the curves differ 2–3× more between 1× and 4× than between two runs at the
  same speed (accel bias along the drift: 0.0072–0.0076 vs 0.0034–0.0041 m/s² RMS for B and C).
- EKF2's accelerometer bias estimate along the drift, mean over 60–240 s after onset:

  | | 1× (a) | 1× (b) | 4× (a) | 4× (b) |
  |---|---|---|---|---|
  | B | −0.0093 | −0.0034 | −0.0138 | −0.0136 |
  | C | −0.0089 | −0.0028 | −0.0127 | −0.0142 |

  Both 4× runs lie ~0.005 m/s² below both 1× runs, about the same size as the variation of this
  signal between healthy flights (per-flight means −0.0007 … −0.0061 m/s² on the pilot's
  realistic-noise flights).

**Caveats on this observation:**
1. **It is effectively one observation, not two.** B and C use the same wind and noise seed, and the
   accel-bias estimate barely depends on the attack (see below), so B and C largely measure the same
   flight twice. "Same direction in both scenarios" is not independent confirmation. With 2 runs per
   speed, a systematic shift can't be established.
2. **1× is not the ground truth either.** The two 1× runs differ by ~0.006 m/s² from each other, while
   the two 4× runs agree almost exactly: real time adds timing jitter. That is arguably more realistic,
   but it is not a reference that 4× is "wrong" against. The correct statement is: **4× possibly has a
   systematic shift in the accel-bias estimate of the same size as its natural flight-to-flight
   variation, and 1× is chosen to rule that out.**

**Why deviate:** the extra cost is ~14 h of unattended machine time (full dataset ~20 h at 1× instead
of ~6 h at 4×), while a speed-related shift in exactly the signal family the detector may depend on
would undermine every result built on the dataset. Deviating from a pre-registered rule in the
conservative direction, openly and with the reason stated, doesn't make any result look better; it
only costs time.

**Plan for Session 3:** iterate on the detector with 4× data where convenient, but do the final
evaluation on the 1× full dataset, and **repeat a 1×-vs-4× comparison on the signal the detector
actually uses** once that signal is known.

### Side finding (more important than the speed question)

The accel-bias estimate shows **no clear attack signature**: B (attacker's fake acceleration
0.0167 m/s² during the ramp) and C (0.0017 m/s²) give the same bias levels. In C, the attacker's
acceleration is ~3× *smaller* than the flight-to-flight variation of the bias estimate (~0.005 m/s²);
in B it is ~3× larger. This suggests that a slow consistent attack may be **fundamentally undetectable
with IMU + GNSS alone**, however good the detector, while faster consistent attacks may be detectable.
To be tested on the full dataset in Session 3 (see `docs/notes.md` §10).
