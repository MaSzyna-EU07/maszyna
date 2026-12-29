#include "stdafx.h"
#include "doctest.h"

#include "physics/vehicle.h"
#include "vehicle.h"

#include <string>

// the Sifa of the German vehicles times the pedal both held and let go (BR 189: held for 30 s, let go at once, the buzzer
// 2.5 s and the braking 5 s after either). the vigilance device with Sifa has the input the other way round: the button is
// the pedal let go. held, it's timed by AwareDelay, let go by MaxHoldTime, so the two run on the keys there are

namespace {

struct reaction {
	double light{-1.0};
	double buzzer{-1.0};
	double braking{-1.0}; // the time of each [s], negative if it didn't come
};

TSecuritySystem sifa() {
	// the line of the file proposed for the BR 189
	auto const text{test::definition::source("docs/br189_v1/es64f4.fiz").text()};
	auto const start{text.find("\nSecurity:")};
	REQUIRE(start != std::string::npos);
	auto const line{text.substr(start + 1, text.find_first_of("\r\n", start + 1) - start - 1)};
	TSecuritySystem device;
	device.load(line, 140.0);
	device.set_enabled(true);
	device.update(0.01, 0.0, true, 1);
	device.cabsignal_reset(); // the alarm the cab signalling (SHP) starts with
	return device;
}

reaction watch(TSecuritySystem &Device, double const Speed, double const Seconds) {
	double const dt{0.01};
	reaction result;
	auto const note{[](double &Time, bool const On, double const Now) {
		if (On && Time < 0.0) {
			Time = Now;
		}
	}};
	for (auto step = 1; step * dt <= Seconds; ++step) {
		Device.update(dt, Speed, true, 1);
		note(result.light, Device.is_blinking(), step * dt);
		note(result.buzzer, Device.is_beeping(), step * dt);
		note(result.braking, Device.is_braking(), step * dt);
	}
	return result;
}

} // namespace

TEST_CASE("sifa: the pedal held is timed for AwareDelay") {
	auto device{sifa()};
	auto const held{watch(device, 60.0, 40.0)};
	CHECK(held.light == doctest::Approx(30.0).epsilon(0.002));
	CHECK(held.buzzer == doctest::Approx(32.5).epsilon(0.002));
	CHECK(held.braking == doctest::Approx(35.0).epsilon(0.002));
}

TEST_CASE("sifa: the pedal let go is timed at once, and pressing it again ends the alarm") {
	auto device{sifa()};
	watch(device, 60.0, 10.0);
	device.acknowledge_press(); // the pedal let go
	auto const released{watch(device, 60.0, 4.0)};
	CHECK(released.buzzer == doctest::Approx(2.5).epsilon(0.01));
	CHECK(released.braking < 0.0);
	device.acknowledge_release(); // and pressed
	CHECK_FALSE(device.is_beeping());
	device.acknowledge_press();
	CHECK(watch(device, 60.0, 6.0).braking == doctest::Approx(5.0).epsilon(0.005));
}

TEST_CASE("sifa: letting the pedal go for a moment starts its 30 s anew") {
	auto device{sifa()};
	watch(device, 60.0, 29.0);
	device.acknowledge_press();
	watch(device, 60.0, 0.5);
	device.acknowledge_release();
	auto const held{watch(device, 60.0, 40.0)};
	CHECK(held.buzzer == doctest::Approx(32.0).epsilon(0.02));
}

TEST_CASE("sifa: under AwareMinSpeed neither runs") {
	auto device{sifa()};
	CHECK(watch(device, 4.0, 60.0).light < 0.0);
	device.acknowledge_press();
	CHECK(watch(device, 4.0, 60.0).light < 0.0);
}
