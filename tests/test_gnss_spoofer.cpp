// Host unit tests for the spoofer math (GnssSpoofer.hpp, added to gz_bridge by
// patches/0001-gz_bridge-simulated-gnss-spoofing.patch).
// Run: scripts/run_host_tests.sh

#include "GnssSpoofer.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>

static int g_failures = 0;

#define EXPECT_NEAR(actual, expected, tol) do { \
	const double a_ = (actual), e_ = (expected); \
	if (std::fabs(a_ - e_) > (tol)) { \
		std::printf("FAIL %s:%d  %s = %.6f, expected %.6f\n", __FILE__, __LINE__, #actual, a_, e_); \
		++g_failures; \
	} } while (0)

#define EXPECT_TRUE(cond) do { \
	if (!(cond)) { std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); ++g_failures; } \
	} while (0)

static uint64_t s(double seconds) { return static_cast<uint64_t>(seconds * 1e6); }

static GnssSpoofer::Config cfg(GnssSpoofer::Mode mode, float rate, float dir, float ramp, float delay)
{
	GnssSpoofer::Config c{};
	c.enabled = true;
	c.mode = mode;
	c.drift_rate_m_s = rate;
	c.drift_direction_deg = dir;
	c.ramp_time_s = ramp;
	c.start_delay_s = delay;
	return c;
}

static void test_disabled_gives_zero()
{
	GnssSpoofer sp;
	GnssSpoofer::Config c = cfg(GnssSpoofer::Mode::Consistent, 1.f, 0.f, 0.f, 0.f);
	c.enabled = false;
	const auto out = sp.update(s(100), c);
	EXPECT_TRUE(!out.enabled && !out.active);
	EXPECT_NEAR(out.offset_n_m, 0, 0);
	EXPECT_NEAR(out.vel_offset_n_m_s, 0, 0);
}

static void test_start_delay()
{
	GnssSpoofer sp;
	const auto c = cfg(GnssSpoofer::Mode::Consistent, 1.f, 0.f, 0.f, 10.f);
	auto out = sp.update(s(50), c);           // enabled at t = 50 s
	EXPECT_TRUE(out.enabled && !out.active);
	out = sp.update(s(59.9), c);               // still in the delay
	EXPECT_TRUE(!out.active);
	out = sp.update(s(62), c);                 // 2 s after the drift started
	EXPECT_TRUE(out.active);
	EXPECT_NEAR(out.time_since_start_s, 2.0, 1e-4);
	EXPECT_NEAR(out.offset_n_m, 2.0, 1e-4);   // step to 1 m/s (ramp 0)
}

static void test_linear_ramp_kinematics()
{
	// v = 2 m/s, T = 10 s, north
	GnssSpoofer sp;
	const auto c = cfg(GnssSpoofer::Mode::Consistent, 2.f, 0.f, 10.f, 0.f);
	sp.update(s(0), c);

	auto out = sp.update(s(5), c);             // half way up the ramp
	EXPECT_NEAR(out.vel_offset_n_m_s, 1.0, 1e-5);            // v * t / T
	EXPECT_NEAR(out.offset_n_m, 2.0 * 25 / 20, 1e-4);        // v t^2 / 2T = 2.5

	out = sp.update(s(10), c);                 // end of ramp: continuous
	EXPECT_NEAR(out.vel_offset_n_m_s, 2.0, 1e-5);
	EXPECT_NEAR(out.offset_n_m, 10.0, 1e-4);                 // v T / 2

	out = sp.update(s(20), c);                 // constant speed after the ramp
	EXPECT_NEAR(out.vel_offset_n_m_s, 2.0, 1e-5);
	EXPECT_NEAR(out.offset_n_m, 10.0 + 2.0 * 10, 1e-4);      // v T / 2 + v (t - T)
}

static void test_position_is_integral_of_velocity()
{
	// Numerically integrate the reported velocity offset: must match the position offset
	GnssSpoofer sp;
	const auto c = cfg(GnssSpoofer::Mode::Consistent, 0.3f, 37.f, 45.f, 0.f);
	double n = 0, e = 0;
	const double dt = 1.0 / 30.0; // GPS rate
	auto prev = sp.update(s(0), c);

	for (int i = 1; i <= 30 * 120; ++i) {
		const auto out = sp.update(s(i * dt), c);
		n += 0.5 * (prev.vel_offset_n_m_s + out.vel_offset_n_m_s) * dt; // trapezoid rule
		e += 0.5 * (prev.vel_offset_e_m_s + out.vel_offset_e_m_s) * dt;
		prev = out;
	}

	EXPECT_NEAR(n, prev.offset_n_m, 1e-3);
	EXPECT_NEAR(e, prev.offset_e_m, 1e-3);
}

static void test_naive_keeps_velocity_true()
{
	GnssSpoofer sp;
	const auto c = cfg(GnssSpoofer::Mode::Naive, 1.f, 0.f, 10.f, 0.f);
	sp.update(s(0), c);
	const auto out = sp.update(s(20), c);
	EXPECT_NEAR(out.offset_n_m, 5.0 + 10.0, 1e-4); // same position profile as consistent
	EXPECT_NEAR(out.vel_offset_n_m_s, 0.0, 0);
	EXPECT_NEAR(out.vel_offset_e_m_s, 0.0, 0);
}

static void test_direction_east()
{
	GnssSpoofer sp;
	const auto c = cfg(GnssSpoofer::Mode::Consistent, 1.f, 90.f, 0.f, 0.f);
	sp.update(s(0), c);
	const auto out = sp.update(s(10), c);
	EXPECT_NEAR(out.offset_n_m, 0.0, 1e-4);
	EXPECT_NEAR(out.offset_e_m, 10.0, 1e-4);
	EXPECT_NEAR(out.vel_offset_e_m_s, 1.0, 1e-5);
}

static void test_params_latched_until_reenable()
{
	GnssSpoofer sp;
	auto c = cfg(GnssSpoofer::Mode::Consistent, 1.f, 0.f, 0.f, 0.f);
	sp.update(s(0), c);
	c.drift_rate_m_s = 5.f; // changed mid-attack: ignored
	auto out = sp.update(s(10), c);
	EXPECT_NEAR(out.offset_n_m, 10.0, 1e-4);
	EXPECT_NEAR(out.latched.drift_rate_m_s, 1.0, 0);

	c.enabled = false; // attack off: offset gone immediately
	out = sp.update(s(11), c);
	EXPECT_TRUE(!out.active);
	EXPECT_NEAR(out.offset_n_m, 0.0, 0);

	c.enabled = true; // re-enabled: new parameters, time restarts
	out = sp.update(s(20), c);
	sp.update(s(20), c);
	out = sp.update(s(22), c);
	EXPECT_NEAR(out.latched.drift_rate_m_s, 5.0, 0);
	EXPECT_NEAR(out.offset_n_m, 10.0, 1e-4); // 5 m/s * 2 s
}

int main()
{
	test_disabled_gives_zero();
	test_start_delay();
	test_linear_ramp_kinematics();
	test_position_is_integral_of_velocity();
	test_naive_keeps_velocity_true();
	test_direction_east();
	test_params_latched_until_reenable();

	if (g_failures == 0) {
		std::printf("test_gnss_spoofer: all tests passed\n");
		return EXIT_SUCCESS;
	}

	std::printf("test_gnss_spoofer: %d failure(s)\n", g_failures);
	return EXIT_FAILURE;
}
