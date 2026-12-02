# Ground truth of the simulated GNSS spoofing attack (SITL only).
# Published by the patched gz_bridge with every simulated GPS sample, whether
# or not an attack is active, so every log contains the true attack state.
# The onboard detector must never subscribe to this topic: it is for analysis.

uint64 timestamp                # time since system start (microseconds)

uint8 MODE_NAIVE = 0            # only position drifts; reported velocity stays true
uint8 MODE_CONSISTENT = 1       # position and reported velocity drift coherently

bool enabled                    # SPF_EN is set (attack armed; may still be in its start delay)
bool active                     # offset is being applied (start delay has passed)
uint8 mode                      # MODE_* (latched when the attack was enabled)

float32 drift_rate_m_s          # final drift speed (latched)
float32 drift_direction_deg     # drift direction, degrees clockwise from north (latched)
float32 ramp_time_s             # time to ramp the drift speed from 0 to drift_rate_m_s (latched)
float32 time_since_start_s      # time since the drift started (0 while not active)

float32 offset_n_m              # position offset added to the GNSS position, north (m)
float32 offset_e_m              # position offset added to the GNSS position, east (m)
float32 vel_offset_n_m_s        # velocity offset added to the GNSS velocity, north (m/s); 0 for MODE_NAIVE
float32 vel_offset_e_m_s        # velocity offset added to the GNSS velocity, east (m/s); 0 for MODE_NAIVE
