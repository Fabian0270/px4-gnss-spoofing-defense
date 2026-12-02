// Scenario definitions: loaded from a batch JSON file (scenarios/configs/*.json).
//
// A batch file has "defaults", named "noise_profiles" and a list of "scenarios".
// Each scenario is the defaults with its own fields merged on top (recursively),
// so a scenario only lists what differs.
#pragma once

#include <nlohmann/json.hpp>

#include <cmath>
#include <fstream>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

struct Attack {
	int mode{1};                 // SPF_MODE: 0 = naive, 1 = consistent
	float rate_m_s{0.f};         // SPF_RATE
	float direction_deg{0.f};    // SPF_DIR (clockwise from north)
	float ramp_s{0.f};           // SPF_RAMP
	double trigger_s{60.0};      // attack starts this long after the mission starts (simulation time)
};

struct GpsNoise {
	std::string profile{"sim"};  // name in "noise_profiles"; "sim" = PX4's built-in model
	float pos_std_m{0.f};        // SIM_GZ_GPS_PSTD (0 and vel_std 0 -> built-in model)
	float pos_tau_s{120.f};      // SIM_GZ_GPS_PTAU
	float vel_std_m_s{0.f};      // SIM_GZ_GPS_VSTD
	float vel_tau_s{0.5f};       // SIM_GZ_GPS_VTAU
};

struct Scenario {
	std::string name;
	double flight_duration_s{240.0};  // time on the mission, from mission start to the land command
	float altitude_m{20.f};
	float speed_m_s{5.f};
	float rect_north_m{150.f};        // rectangle flown around: home -> N -> N+E -> E -> home
	float rect_east_m{80.f};
	float wind_speed_m_s{0.f};
	float wind_direction_deg{0.f};    // direction the wind blows TOWARD, clockwise from north
	GpsNoise noise{};
	int seed{1};                      // SIM_GZ_GPS_SEED
	std::optional<Attack> attack{};   // none = healthy flight
};

namespace scenario_detail
{
inline void merge(nlohmann::json &base, const nlohmann::json &patch)
{
	for (auto it = patch.begin(); it != patch.end(); ++it) {
		if (it->is_object() && base.contains(it.key()) && base[it.key()].is_object()) {
			merge(base[it.key()], *it);

		} else {
			base[it.key()] = *it;
		}
	}
}
} // namespace scenario_detail

class ScenarioFile
{
public:
	explicit ScenarioFile(const std::string &path)
	{
		std::ifstream in(path);

		if (!in) { throw std::runtime_error("cannot open " + path); }

		_root = nlohmann::json::parse(in);
	}

	std::string batch_name() const { return _root.value("batch", "batch"); }

	std::vector<std::string> names() const
	{
		std::vector<std::string> out;

		for (const auto &s : _root.at("scenarios")) { out.push_back(s.at("name").get<std::string>()); }

		return out;
	}

	Scenario get(const std::string &name) const
	{
		for (const auto &s : _root.at("scenarios")) {
			if (s.at("name") == name) {
				nlohmann::json j = _root.value("defaults", nlohmann::json::object());
				scenario_detail::merge(j, s);
				return from_json(j);
			}
		}

		throw std::runtime_error("no scenario named " + name);
	}

private:
	Scenario from_json(const nlohmann::json &j) const
	{
		Scenario sc{};
		sc.name = j.at("name");
		sc.flight_duration_s = j.value("flight_duration_s", sc.flight_duration_s);
		sc.altitude_m = j.value("altitude_m", sc.altitude_m);
		sc.speed_m_s = j.value("speed_m_s", sc.speed_m_s);
		sc.rect_north_m = j.value("rect_north_m", sc.rect_north_m);
		sc.rect_east_m = j.value("rect_east_m", sc.rect_east_m);
		sc.seed = j.value("seed", sc.seed);

		if (j.contains("wind")) {
			sc.wind_speed_m_s = j["wind"].value("speed_m_s", 0.f);
			sc.wind_direction_deg = j["wind"].value("direction_deg", 0.f);
		}

		sc.noise.profile = j.value("gps_noise", std::string("sim"));

		if (sc.noise.profile != "sim") {
			const auto &p = _root.at("noise_profiles").at(sc.noise.profile);
			sc.noise.pos_std_m = p.value("pos_std_m", 0.f);
			sc.noise.pos_tau_s = p.value("pos_tau_s", sc.noise.pos_tau_s);
			sc.noise.vel_std_m_s = p.value("vel_std_m_s", 0.f);
			sc.noise.vel_tau_s = p.value("vel_tau_s", sc.noise.vel_tau_s);
		}

		if (j.contains("attack") && !j["attack"].is_null()) {
			const auto &a = j["attack"];
			Attack at{};
			const std::string mode = a.at("mode");

			if (mode != "naive" && mode != "consistent") { throw std::runtime_error("attack mode must be naive or consistent"); }

			at.mode = (mode == "consistent") ? 1 : 0;
			at.rate_m_s = a.at("rate_m_s");
			at.direction_deg = a.value("direction_deg", 0.f);
			at.ramp_s = a.value("ramp_s", 0.f);
			at.trigger_s = a.value("trigger_s", at.trigger_s);
			sc.attack = at;
		}

		return sc;
	}

	nlohmann::json _root;
};
