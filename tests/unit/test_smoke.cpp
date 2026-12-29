#include "stdafx.h"
#include "doctest.h"

#include "vehicle.h"
#include "drive.h"

#include "vehicle/smoke.h"

// the smoke of a vehicle's engine: how many particles the smoke source of the vehicle's model spawns in an update

namespace {

// a source of 20 particles per second, with room for 100
smoke::spawn_rate const source{0.f, 20.f, 1.f, 100.f};
double const update{0.1}; // s

// a diesel at work, its engine in the state of one of the cases below
test::vehicle diesel() {
	test::vehicle vehicle{test::definition::load("wagon")};
	vehicle->MainCtrlPosNo = 1;
	vehicle->DElist[1].RPM = 1500.0;
	vehicle->enrot = 300.0;
	vehicle->EnginePower = 400.0;
	return vehicle;
}

} // namespace

TEST_CASE("smoke: a vehicle taken off the tracks puffs no more (#90)") {
	auto vehicle{diesel()};
	SUBCASE("engine starting") { vehicle->diesel.spinningUp = true; }
	SUBCASE("engine idling") { vehicle->DirAbsolute = 0; }
	SUBCASE("engine under load") {
		vehicle->DirAbsolute = 1;
		vehicle->Im = 400.0;
	}
	// on the tracks the engine puffs
	REQUIRE(smoke::vehicle_spawn_count(vehicle.physics(), true, source, update) >= 1.f);

	// gone through a portal, the pending particles are dropped too
	auto pending{source};
	pending.pending = 5.f;
	CHECK(smoke::vehicle_spawn_count(vehicle.physics(), false, pending, update) == 0.f);
}

TEST_CASE("smoke: a road vehicle back on the road from the pool puffs again") {
	auto vehicle{diesel()};
	// waiting in the pool, the count stays at zero update after update
	auto rate{source};
	for (auto i{0}; i < 10; ++i) {
		rate.pending = smoke::vehicle_spawn_count(vehicle.physics(), false, rate, update);
	}
	REQUIRE(rate.pending == 0.f);

	CHECK(smoke::vehicle_spawn_count(vehicle.physics(), true, rate, update) >= 1.f);
}

TEST_CASE("smoke: the engine adds to the steady rate of the source") {
	auto vehicle{diesel()};
	vehicle->DirAbsolute = 0;
	auto const steady{source.rate * update}; // the rate of a source of the scenery

	vehicle->EnginePower = 0.0;
	CHECK(smoke::vehicle_spawn_count(vehicle.physics(), true, source, update) == doctest::Approx(steady));

	vehicle->EnginePower = 400.0;
	auto const working{smoke::vehicle_spawn_count(vehicle.physics(), true, source, update)};
	CHECK(working > steady);

	// the faster the starting engine turns, the more it puffs
	vehicle->diesel.spinningUp = true;
	vehicle->enrot = 100.0;
	auto const slow{smoke::vehicle_spawn_count(vehicle.physics(), true, source, update)};
	vehicle->enrot = 400.0;
	CHECK(smoke::vehicle_spawn_count(vehicle.physics(), true, source, update) > slow);
}

TEST_CASE("smoke: the pending particles never outgrow the room of the source") {
	auto vehicle{diesel()};
	vehicle->diesel.spinningUp = true;
	vehicle->enrot = 100000.0;
	auto rate{source};
	rate.pending = 99.f;

	CHECK(smoke::vehicle_spawn_count(vehicle.physics(), true, rate, 10.0) == rate.limit);
}

TEST_CASE("smoke: an engine the starter turns lets out no smoke until it fires (#523)") {
	auto vehicle{diesel()};
	vehicle->diesel.spinningUp = true;
	auto pending{source};
	pending.pending = 5.f;

	vehicle->diesel.firingCountdown = 0.5;
	CHECK(smoke::vehicle_spawn_count(vehicle.physics(), true, pending, update) == 0.f);

	vehicle->diesel.firingCountdown = 0.0;
	CHECK(smoke::vehicle_spawn_count(vehicle.physics(), true, pending, update) >= 1.f);
}

namespace {

// the locomotive's engine started the way the AI starts it, a second at a time, until it runs (Mains)
bool start_engine(test::driven const &Driven, test::track const &Track) {
	for (int second = 0; second < 120 && false == Driven.controlling.lineBreaker.IsClosed(); ++second) {
		test::start_up(Driven, Track, 1.0);
	}
	return Driven.controlling.lineBreaker.IsClosed();
}

} // namespace

TEST_CASE("smoke: a real diesel smokes only once its engine has fired, SmokeDelay after the starter began (#523)") {
	// a diesel with a mechanical transmission and a diesel-electric one
	for (auto const *path : {"sm42_v1/6d1", "st44_v2/m62-1151"}) {
		CAPTURE(path);
		test::track const track{};
		{
			// SmokeDelay set in the .fiz of the locomotive
			test::vehicle locomotive{test::definition{test::definition::fiz(path)}.set("Engine", "SmokeDelay", 2)};
			REQUIRE(locomotive->diesel.smokeDelay == doctest::Approx(2.0));
			auto const driven{test::driving(locomotive)};
			REQUIRE(start_engine(driven, track));
			// the engine started less than a second ago: the starter still turns it
			CHECK(locomotive->diesel.firingCountdown > 0.5);
			CHECK(smoke::vehicle_spawn_count(locomotive.physics(), true, source, update) == 0.f);
			// it has fired since
			test::drive(driven, track, 3.0);
			CHECK(locomotive->lineBreaker.IsClosed());
			CHECK(locomotive->diesel.firingCountdown == 0.0);
			CHECK(smoke::vehicle_spawn_count(locomotive.physics(), true, source, update) >= 1.f);
		}
		{
			// a longer delay from the .fiz
			test::vehicle locomotive{test::definition{test::definition::fiz(path)}.set("Engine", "SmokeDelay", 5)};
			auto const driven{test::driving(locomotive)};
			REQUIRE(start_engine(driven, track));
			test::drive(driven, track, 3.0);
			CHECK(smoke::vehicle_spawn_count(locomotive.physics(), true, source, update) == 0.f);
			test::drive(driven, track, 3.0);
			CHECK(smoke::vehicle_spawn_count(locomotive.physics(), true, source, update) >= 1.f);
		}
	}
}

TEST_CASE("smoke: without SmokeDelay in its .fiz a diesel smokes as soon as the starter turns, as before (#523)") {
	for (auto const *path : {"sm42_v1/6d1", "st44_v2/m62-1151"}) {
		CAPTURE(path);
		test::track const track{};
		// a locomotive which has the delay, loaded first, doesn't hand it on to the next one: the value is the vehicle's own
		test::vehicle delayed{test::definition{test::definition::fiz(path)}.set("Engine", "SmokeDelay", 3)};
		REQUIRE(delayed->diesel.smokeDelay == doctest::Approx(3.0));
		test::vehicle locomotive{test::definition::fiz(path)};
		REQUIRE(locomotive->diesel.smokeDelay == 0.0);
		CHECK(delayed->diesel.smokeDelay == doctest::Approx(3.0));
		auto const driven{test::driving(locomotive)};
		REQUIRE(start_engine(driven, track));
		CHECK(locomotive->diesel.firingCountdown == 0.0);
		CHECK(smoke::vehicle_spawn_count(locomotive.physics(), true, source, update) >= 1.f);
	}
}

TEST_CASE("smoke: the genset of a dual-mode vehicle puffs only while it runs (#536)") {
	// the E6ACT (Dragon 2) with the genset of the E6ACTad
	test::vehicle dragon{test::definition::fiz("e6act_v2/e6acta").set("Power", "GensetPower", 520).set("Power", "GensetIdleRPM", 700).set("Power", "GensetMaxRPM", 1800)};
	REQUIRE(dragon->Genset.fitted());
	auto pending{source};
	pending.pending = 5.f;
	// stopped, and while the starter turns it
	CHECK(smoke::vehicle_spawn_count(dragon.physics(), true, pending, update) == 0.f);
	dragon->Genset.is_cranking = true;
	CHECK(smoke::vehicle_spawn_count(dragon.physics(), true, pending, update) == 0.f);
	// running at idle, and giving all its power
	dragon->Genset.is_cranking = false;
	dragon->Genset.is_active = true;
	dragon->Genset.revolutions = dragon->Genset.revolutions_idle;
	auto const idle{smoke::vehicle_spawn_count(dragon.physics(), true, source, update)};
	CHECK(idle > source.rate * update);
	dragon->Genset.output = 520.0;
	CHECK(smoke::vehicle_spawn_count(dragon.physics(), true, source, update) > idle);
	// off the tracks none, as any other vehicle
	CHECK(smoke::vehicle_spawn_count(dragon.physics(), false, pending, update) == 0.f);
}

TEST_CASE("smoke: a vehicle without a genset spawns as before") {
	// the same E6ACT without the key: none of the genset's share, nor its stop
	test::vehicle dragon{test::definition::fiz("e6act_v2/e6acta")};
	REQUIRE_FALSE(dragon->Genset.fitted());
	CHECK(smoke::vehicle_spawn_count(dragon.physics(), true, source, update) == doctest::Approx(source.rate * update));
	// a diesel: the engine's share, as the cases above
	auto vehicle{diesel()};
	vehicle->DirAbsolute = 0;
	CHECK(smoke::vehicle_spawn_count(vehicle.physics(), true, source, update) > source.rate * update);
}

TEST_CASE("smoke: a source has as many particles as it spawns while one fades away, up to the cap") {
	CHECK(smoke::particle_limit(20.f, -0.25f, 500.f) == 80);
	CHECK(smoke::particle_limit(20.f, 0.25f, 500.f) == 80);
	CHECK(smoke::particle_limit(200.f, -0.25f, 500.f) == 500);
	CHECK(smoke::particle_limit(0.f, -0.25f, 500.f) == 0);
}

TEST_CASE("smoke: the cap of a template (eu07/maszyna#623)") {
	// no key in the template
	CHECK(smoke::particle_cap(0) == 500);
	CHECK(smoke::particle_cap(-20) == 500);
	CHECK(smoke::particle_cap(1) == 1);
	CHECK(smoke::particle_cap(2000) == 2000);
	CHECK(smoke::particle_cap(1000000) == smoke::highest_particle_cap);
	// a source of 60 particles per second which live for 20 seconds: the default cuts it short, a higher cap doesn't
	CHECK(smoke::particle_limit(60.f, -0.05f, static_cast<float>(smoke::particle_cap(0))) == 500);
	CHECK(smoke::particle_limit(60.f, -0.05f, static_cast<float>(smoke::particle_cap(2000))) == 1200);
}

TEST_CASE("smoke: a source without opacity_change has the particles of the cap (eu07/maszyna#603)") {
	CHECK(smoke::particle_limit(20.f, 0.f, 500.f) == 500);
	CHECK(smoke::particle_limit(20.f, -0.f, 500.f) == 500);
	// next to none, a count no int holds
	CHECK(smoke::particle_limit(20.f, -1e-12f, 500.f) == 500);
	CHECK(smoke::particle_limit(0.f, 0.f, 500.f) == 0);
}
