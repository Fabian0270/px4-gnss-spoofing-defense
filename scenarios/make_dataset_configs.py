"""Generate the Session 2 dataset batch files (deterministic: fixed random seed).

  scenarios/configs/dataset_pilot.json   small pilot: checks the pipeline (~3 h of flight); 4x, never used for results
  scenarios/configs/dataset_full.json    full dataset: 90 attack flights + ~10 h healthy flights; 1x real time

Usage: python3 scenarios/make_dataset_configs.py
"""
import json
import random
from pathlib import Path

HERE = Path(__file__).resolve().parent

NOISE_PROFILES = {
    # "sim" = PX4's built-in model (~2 cm). "realistic": assumed standalone single-receiver
    # GNSS, order of magnitude only (not calibrated to a specific receiver):
    # ~1.5 m position error per axis drifting over ~2 min, ~5 cm/s velocity noise.
    "realistic": {"pos_std_m": 1.5, "pos_tau_s": 120, "vel_std_m_s": 0.05, "vel_tau_s": 0.5},
}

DEFAULTS = {"altitude_m": 20, "speed_m_s": 5, "rect_north_m": 150, "rect_east_m": 80}

ATTACK_VARIANTS = [  # (label, mode, ramp_s)
    ("naive", "naive", 0),
    ("consistent", "consistent", 0),
    ("consistentramp60", "consistent", 60),
]
NOISES = ["sim", "realistic"]
ATTACK_FLIGHT_S = 300   # attack starts 60 s into the mission and lasts 240 s
ATTACK_TRIGGER_S = 60
HEALTHY_FLIGHT_S = 900  # 15 min
MAX_WIND = 8.0


def rate_label(r):
    return f"{r:g}".replace(".", "p")


def random_wind(rng):
    return {"speed_m_s": round(rng.uniform(0, MAX_WIND), 1), "direction_deg": round(rng.uniform(0, 360))}


def attack_scenarios(rng, rates, directions, repeats=1):
    """Every attacker variant x rate x direction x noise profile, flown `repeats` times,
    each with its own random wind and noise seed (repeat suffix _r<k> only if repeats > 1)."""
    combos = [(label, mode, ramp, rate, direction, noise, rep)
              for label, mode, ramp in ATTACK_VARIANTS
              for rate in rates
              for direction in directions
              for noise in NOISES
              for rep in range(1, repeats + 1)]
    out = []
    for label, mode, ramp, rate, direction, noise, rep in combos:
        suffix = f"_r{rep}" if repeats > 1 else ""
        out.append({
            "name": f"atk_{label}_{rate_label(rate)}_d{direction}_{noise}{suffix}",
            "flight_duration_s": ATTACK_FLIGHT_S,
            "gps_noise": noise,
            "seed": rng.randrange(1, 2**31 - 1),
            "wind": random_wind(rng),
            "attack": {"mode": mode, "rate_m_s": rate, "direction_deg": direction,
                       "ramp_s": ramp, "trigger_s": ATTACK_TRIGGER_S},
        })
    return out


def healthy_scenarios(rng, count):
    out = []
    for i in range(count):
        noise = NOISES[i % 2]
        wind = random_wind(rng)
        out.append({
            "name": f"healthy_{i:02d}_{noise}_w{rate_label(wind['speed_m_s'])}",
            "flight_duration_s": HEALTHY_FLIGHT_S,
            "gps_noise": noise,
            "seed": rng.randrange(1, 2**31 - 1),
            "wind": wind,
        })
    return out


def write(name, description, scenarios):
    batch = {"batch": name, "description": description, "noise_profiles": NOISE_PROFILES,
             "defaults": DEFAULTS, "scenarios": scenarios}
    path = HERE / "configs" / f"{name}.json"
    path.write_text(json.dumps(batch, indent=2) + "\n")
    hours = sum(s["flight_duration_s"] for s in scenarios) / 3600
    n_atk = sum("attack" in s for s in scenarios)
    print(f"{path.relative_to(HERE.parent)}: {len(scenarios)} scenarios ({n_atk} attacks), {hours:.1f} h of mission flight")


if __name__ == "__main__":
    rng = random.Random(20261202)
    write("dataset_full",
          "Session 2 full dataset (generate at 1x real time): 5 drift rates x 3 directions x 3 attacker variants "
          "x 2 GPS noise profiles, plus 40 x 15 min healthy flights. Random wind 0-8 m/s and its own "
          "noise seed on every flight.",
          attack_scenarios(rng, [0.05, 0.1, 0.3, 1.0, 2.0], [0, 120, 240], repeats=1) + healthy_scenarios(rng, 40))

    rng = random.Random(20261203)
    write("dataset_pilot",
          "Session 2 pilot (pipeline check only, generated at 4x; never used for results): 2 drift rates "
          "x 1 direction x 3 attacker variants x 2 noise profiles, plus 8 x 15 min healthy flights.",
          attack_scenarios(rng, [0.1, 1.0], [0]) + healthy_scenarios(rng, 8))
