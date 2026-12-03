// Scenario runner: flies one scenario against a running PX4 SITL via MAVSDK.
//
//   scenario_runner <batch.json> --list                     print scenario names
//   scenario_runner <batch.json> <name> --print-env         print the per-run settings for
//                                                           scripts/run_batch.sh (KEY=VALUE lines)
//   scenario_runner <batch.json> <name> --fly [--url URL] [--result FILE]
//
// --fly: take off -> rectangle mission -> optional spoofing attack at trigger time ->
// land after the flight duration. All timing uses PX4's simulation clock (IMU
// timestamps), so it stays correct when SITL runs faster than real time.
// The runner identifies as a ground station, which satisfies PX4's GCS arming check.

#include "scenario.hpp"

#include <mavsdk/mavsdk.hpp>
#include <mavsdk/plugins/action/action.hpp>
#include <mavsdk/plugins/mission/mission.hpp>
#include <mavsdk/plugins/param/param.hpp>
#include <mavsdk/plugins/telemetry/telemetry.hpp>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <thread>

using namespace mavsdk;
using std::chrono::seconds;
using std::chrono::milliseconds;

namespace
{

constexpr double kEarthRadius = 6371000.0;

struct Failure : std::runtime_error {
	using std::runtime_error::runtime_error;
};

// Simulation clock from PX4's IMU timestamps (time since boot, lockstep with the simulator)
class SimClock
{
public:
	explicit SimClock(Telemetry &telemetry)
	{
		telemetry.set_rate_imu(50.0);
		_handle = telemetry.subscribe_imu([this](Telemetry::Imu imu) { _us.store(imu.timestamp_us); });
		_telemetry = &telemetry;
	}
	~SimClock() { _telemetry->unsubscribe_imu(_handle); }

	double now_s() const { return static_cast<double>(_us.load()) * 1e-6; }

	// Wait until the simulation clock reaches t_s. Fails if simulated time stops advancing.
	void wait_until(double t_s) const
	{
		double last = now_s();
		auto last_change = std::chrono::steady_clock::now();

		while (now_s() < t_s) {
			std::this_thread::sleep_for(milliseconds(5));

			if (now_s() != last) {
				last = now_s();
				last_change = std::chrono::steady_clock::now();

			} else if (std::chrono::steady_clock::now() - last_change > seconds(10)) {
				throw Failure("simulation clock stopped advancing");
			}
		}
	}

	// Poll cond() until it is true or timeout_s of simulation time has passed.
	template<typename Cond>
	void wait_for(Cond cond, double timeout_s, const std::string &what) const
	{
		const double deadline = now_s() + timeout_s;

		while (!cond()) {
			if (now_s() > deadline) { throw Failure("timeout waiting for " + what); }

			wait_until(now_s() + 0.1);
		}
	}

private:
	std::atomic<uint64_t> _us{0};
	Telemetry::ImuHandle _handle{};
	Telemetry *_telemetry{nullptr};
};

Mission::MissionItem waypoint(double lat0, double lon0, double north, double east, const Scenario &sc)
{
	Mission::MissionItem it{};
	it.latitude_deg = lat0 + north / kEarthRadius * 180.0 / M_PI;
	it.longitude_deg = lon0 + east / (kEarthRadius * std::cos(lat0 * M_PI / 180.0)) * 180.0 / M_PI;
	it.relative_altitude_m = sc.altitude_m;
	it.speed_m_s = sc.speed_m_s;
	it.is_fly_through = true;
	return it;
}

// Enough rectangle laps to cover the flight duration, plus one spare lap.
Mission::MissionPlan rectangle_mission(double lat0, double lon0, const Scenario &sc)
{
	const double perimeter = 2.0 * (sc.rect_north_m + sc.rect_east_m);
	const int laps = static_cast<int>(std::ceil(sc.flight_duration_s * sc.speed_m_s / perimeter)) + 1;
	Mission::MissionPlan plan{};

	for (int i = 0; i < laps; ++i) {
		plan.mission_items.push_back(waypoint(lat0, lon0, sc.rect_north_m, 0, sc));
		plan.mission_items.push_back(waypoint(lat0, lon0, sc.rect_north_m, sc.rect_east_m, sc));
		plan.mission_items.push_back(waypoint(lat0, lon0, 0, sc.rect_east_m, sc));
		plan.mission_items.push_back(waypoint(lat0, lon0, 0, 0, sc));
	}

	return plan;
}

template<typename R>
void check(R result, R ok, const std::string &what)
{
	if (result != ok) {
		std::ostringstream ss;
		ss << what << " failed: " << result;
		throw Failure(ss.str());
	}
}

void print_env(const Scenario &sc)
{
	// Wind as a Gazebo world vector (ENU: x = east, y = north), blowing toward wind_direction_deg
	const double dir = sc.wind_direction_deg * M_PI / 180.0;
	std::printf("WIND_EAST_M_S=%.3f\n", sc.wind_speed_m_s * std::sin(dir));
	std::printf("WIND_NORTH_M_S=%.3f\n", sc.wind_speed_m_s * std::cos(dir));
	std::printf("PX4_PARAM_SIM_GZ_GPS_PSTD=%g\n", sc.noise.pos_std_m);
	std::printf("PX4_PARAM_SIM_GZ_GPS_PTAU=%g\n", sc.noise.pos_tau_s);
	std::printf("PX4_PARAM_SIM_GZ_GPS_VSTD=%g\n", sc.noise.vel_std_m_s);
	std::printf("PX4_PARAM_SIM_GZ_GPS_VTAU=%g\n", sc.noise.vel_tau_s);
	std::printf("PX4_PARAM_SIM_GZ_GPS_SEED=%d\n", sc.seed);
	std::printf("PX4_PARAM_MIS_TAKEOFF_ALT=%g\n", sc.altitude_m);
}

struct Events {
	nlohmann::json j = nlohmann::json::object();
	void mark(const std::string &key, double sim_s) { j["events_sim_s"][key] = sim_s; }
};

void fly(const Scenario &sc, const std::string &url, Events &ev)
{
	Mavsdk mavsdk{Mavsdk::Configuration{ComponentType::GroundStation}};
	check(mavsdk.add_any_connection(url), ConnectionResult::Success, "connection " + url);

	auto system = mavsdk.first_autopilot(60.0);

	if (!system) { throw Failure("no autopilot found within 60 s"); }

	Telemetry telemetry{system.value()};
	Action action{system.value()};
	Mission mission{system.value()};
	Param param{system.value()};
	SimClock clock{telemetry};

	// Wait for the first IMU timestamp, then for a healthy estimator / GPS / home position
	const auto t_wall0 = std::chrono::steady_clock::now();

	while (clock.now_s() <= 0.0) {
		if (std::chrono::steady_clock::now() - t_wall0 > seconds(30)) { throw Failure("no IMU telemetry"); }

		std::this_thread::sleep_for(milliseconds(50));
	}

	clock.wait_for([&] { return telemetry.health_all_ok(); }, 120.0, "health_all_ok");
	const auto home = telemetry.home();

	if (!std::isfinite(home.latitude_deg)) { throw Failure("no home position"); }

	ev.mark("ready", clock.now_s());

	// Take off. PX4's arming checks (incl. "GCS connected", which our heartbeats
	// satisfy after a moment) settle a few seconds after boot: wait, then retry.
	clock.wait_for([&] { return telemetry.health().is_armable; }, 120.0, "armable");
	check(action.set_takeoff_altitude(sc.altitude_m), Action::Result::Success, "set takeoff altitude");
	Action::Result arm_result = Action::Result::Unknown;
	clock.wait_for([&] { arm_result = action.arm(); return arm_result == Action::Result::Success; }, 30.0, "arm");
	ev.mark("armed", clock.now_s());
	check(action.takeoff(), Action::Result::Success, "takeoff");
	clock.wait_for([&] { return telemetry.position().relative_altitude_m > 0.9f * sc.altitude_m; }, 60.0, "takeoff altitude");

	// Mission
	check(mission.set_return_to_launch_after_mission(false), Mission::Result::Success, "disable RTL after mission");
	check(mission.upload_mission(rectangle_mission(home.latitude_deg, home.longitude_deg, sc)), Mission::Result::Success,
	      "upload mission");
	// PX4 checks an uploaded mission asynchronously; Mission mode becomes available
	// a moment after the upload, so retry the start briefly.
	clock.wait_for([&] { return mission.start_mission() == Mission::Result::Success; }, 20.0, "mission start");
	const double t_mission = clock.now_s();
	ev.mark("mission_start", t_mission);

	if (sc.attack) {
		const Attack &a = *sc.attack;
		clock.wait_until(t_mission + a.trigger_s);
		check(param.set_param_int("SPF_MODE", a.mode), Param::Result::Success, "set SPF_MODE");
		check(param.set_param_float("SPF_RATE", a.rate_m_s), Param::Result::Success, "set SPF_RATE");
		check(param.set_param_float("SPF_DIR", a.direction_deg), Param::Result::Success, "set SPF_DIR");
		check(param.set_param_float("SPF_RAMP", a.ramp_s), Param::Result::Success, "set SPF_RAMP");
		check(param.set_param_float("SPF_DELAY", 0.f), Param::Result::Success, "set SPF_DELAY");
		check(param.set_param_int("SPF_EN", 1), Param::Result::Success, "set SPF_EN");
		ev.mark("attack_enabled", clock.now_s());
	}

	clock.wait_until(t_mission + sc.flight_duration_s);

	// Land where the vehicle thinks it is
	check(action.land(), Action::Result::Success, "land");
	ev.mark("land_command", clock.now_s());

	try {
		clock.wait_for([&] { return !telemetry.in_air(); }, 180.0, "landing");
		ev.mark("landed", clock.now_s());
		ev.j["landing_detected"] = true;

	} catch (const Failure &) {
		// A consistent attacker faster than LNDMC_XY_VEL_MAX keeps EKF2's horizontal velocity above
		// the land detector's limit while the vehicle stands still on the ground, so PX4 never
		// declares "landed" and never disarms. Altitude isn't spoofed (horizontal attack only), so
		// the relative altitude still tells whether the vehicle is down: then stop the motors.
		const auto pos = telemetry.position();

		if (!(std::abs(pos.relative_altitude_m) < 1.0f)) {
			throw Failure("landing not detected and vehicle not on the ground (relative altitude "
				      + std::to_string(pos.relative_altitude_m) + " m)");
		}

		ev.j["landing_detected"] = false;
		ev.mark("forced_disarm", clock.now_s());
		check(action.kill(), Action::Result::Success, "kill (forced disarm on the ground)");
	}

	clock.wait_for([&] { return !telemetry.armed(); }, 30.0, "disarm");
	ev.mark("disarmed", clock.now_s());
}

} // namespace

int main(int argc, char **argv)
{
	if (argc < 3) {
		std::cerr << "usage: " << argv[0] << " <batch.json> --list | <name> --print-env | <name> --fly [--url URL] [--result FILE]\n";
		return 2;
	}

	try {
		const ScenarioFile file(argv[1]);

		if (std::string(argv[2]) == "--list") {
			for (const auto &n : file.names()) { std::cout << n << "\n"; }

			return 0;
		}

		const Scenario sc = file.get(argv[2]);
		const std::string mode = (argc > 3) ? argv[3] : "";

		if (mode == "--print-env") {
			print_env(sc);
			return 0;
		}

		if (mode != "--fly") { std::cerr << "unknown mode " << mode << "\n"; return 2; }

		std::string url = "udpin://0.0.0.0:14540";
		std::string result_path;

		for (int i = 4; i + 1 < argc; i += 2) {
			const std::string opt = argv[i];

			if (opt == "--url") { url = argv[i + 1]; }

			else if (opt == "--result") { result_path = argv[i + 1]; }
		}

		Events ev;
		ev.j["scenario"] = sc.name;
		ev.j["batch"] = file.batch_name();
		int rc = 0;

		try {
			fly(sc, url, ev);
			ev.j["status"] = ev.j.value("landing_detected", true) ? "ok" : "ok_landing_not_detected";

		} catch (const std::exception &e) {
			ev.j["status"] = "failed";
			ev.j["error"] = e.what();
			std::cerr << "[scenario_runner] " << sc.name << ": " << e.what() << "\n";
			rc = 1;
		}

		if (!result_path.empty()) { std::ofstream(result_path) << ev.j.dump(2) << "\n"; }

		std::cout << "[scenario_runner] " << sc.name << ": " << ev.j["status"].get<std::string>() << "\n";
		return rc;

	} catch (const std::exception &e) {
		std::cerr << "[scenario_runner] error: " << e.what() << "\n";
		return 2;
	}
}
