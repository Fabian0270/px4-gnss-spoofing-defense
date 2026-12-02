# px4-gnss-spoofing-defense

Onboard GNSS spoofing detection and autonomous response for PX4, developed and evaluated in SITL (Gazebo).

> **Status: work in progress.** Nothing below is finished yet; the roadmap shows what is done.

## Motivation

GNSS interference, both jamming and spoofing, has become an everyday problem around the Baltic Sea. The Swedish Transport Agency reports that incidents have risen sharply since 2023.

This matters most for drones that operate beyond visual line of sight, for example drones flown remotely over 5G from another city. There is no pilot nearby who can see the drone drifting off course, and the telemetry the operator sees comes from the same spoofed position. The drone has to notice the problem itself.

The hard case is **slow-drift spoofing**: the fake position moves gradually enough to pass the EKF's innovation checks, pulling the vehicle off course without triggering PX4's existing GNSS checks.

## Approach

1. **Spoofer (simulation):** a configurable attack injected into PX4's simulated GPS, with adjustable drift rate, direction and start time. There are two attacker models:
   - **Naive:** position only.
   - **Consistent:** position and velocity drift together.

   The spoofer's true state is logged, so every test has ground truth.
2. **Detector (onboard PX4 module, C++):** a `gnss_integrity` module that monitors EKF innovations and cross-sensor consistency (GPS vs. IMU vs. barometer). It uses CUSUM to catch slow, persistent deviations and a hysteresis state machine with three states: `NOMINAL`, `SUSPECT` and `SPOOFED`.
3. **Response:** when spoofing is confirmed, the vehicle stops trusting GNSS and lands, and the ground station is alerted.
4. **Evaluation:** automated scenario runs that measure detection time vs. drift rate, position error at the moment of detection, and false-alarm rate on healthy flights.

## Roadmap

- [x] PX4 built from source, SITL and failure injection explored
- [x] Spoofer in simulated GPS (naive + consistent attacker)
- [ ] Data collection and feature analysis
- [ ] `gnss_integrity` detector module
- [ ] Autonomous response (land) + QGroundControl warning
- [ ] Evaluation harness, results and plots
- [ ] Degraded link tests (latency/packet loss between vehicle and ground station)
- [ ] *Phase 2:* multi-drone resilience: spoofed drones follow the most recent healthy drone using a GNSS-independent relative measurement, then operator takeover, then descend
- [ ] *Phase 3:* camera-based landing on a moving platform (AprilTag)
- [ ] *Phase 4:* switch from GNSS navigation to vision landing on a known safe landing spot on detection

## Scope and limitations

- Simulation only (PX4 SITL + Gazebo); no flight testing on real hardware.
- Evaluated against the two attacker models above, not against every possible spoofing strategy.

## Stack

C++ · PX4 (uORB, WorkQueue modules) · Gazebo · MAVSDK · Python (log analysis)

## Related

- [px4-leader-follower](https://github.com/Fabian0270/px4-leader-follower): two-drone leader-follower in offboard mode (C++/MAVSDK).
