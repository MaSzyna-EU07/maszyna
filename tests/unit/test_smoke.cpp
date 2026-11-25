#include "stdafx.h"
#include "doctest.h"

#include "vehicle.h"
#include "drive.h"

#include "vehicle/smoke.h"

#include <numbers>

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

TEST_CASE("smoke: the parts of a steam locomotive its sources show") {
	CHECK(smoke::steam_part_of("exhaust") == smoke::steam_part::exhaust);
	CHECK(smoke::steam_part_of("smoke") == smoke::steam_part::smoke);
	CHECK(smoke::steam_part_of("safety_valves") == smoke::steam_part::safety_valves);
	CHECK(smoke::steam_part_of("cocks") == smoke::steam_part::cocks);
	CHECK(smoke::steam_part_of("chimney") == smoke::steam_part::none);
	// a vehicle with no steam engine gives a part nothing
	auto vehicle{diesel()};
	CHECK(smoke::steam_emission(vehicle.physics(), smoke::steam_part::exhaust).spawn == 0.f);
}

TEST_CASE("smoke: the chimney of a steam locomotive beats with its exhaust") {
	test::vehicle locomotive{test::definition::load("steam_ty2"), 0.0, "test", 1};
	auto &engine{locomotive->Steam};
	// standing with the regulator shut, a little smoke of the fire and next to no steam
	engine.State.exhaust_flow = 0.0;
	engine.State.blower = 0.0;
	auto const standing{smoke::steam_emission(locomotive.physics(), smoke::steam_part::exhaust)};
	CHECK(standing.spawn < 0.05f);
	CHECK(smoke::steam_emission(locomotive.physics(), smoke::steam_part::smoke).spawn > 0.f);
	// working hard at a walking pace: four puffs a turn, strong as the crank comes round to a release, weak between
	engine.State.exhaust_flow = engine.Parameters.steam_rate;
	smoke::steam_works walking;
	walking.revolutions = 0.5;
	engine.CrankAngle = 0.0;
	auto const puff{smoke::steam_emission(engine, walking, smoke::steam_part::exhaust)};
	engine.CrankAngle = std::numbers::pi / 4.0;
	auto const between{smoke::steam_emission(engine, walking, smoke::steam_part::exhaust)};
	CHECK(puff.spawn > 0.9f);
	CHECK(between.spawn < 0.3f * puff.spawn);
	CHECK(puff.velocity > between.velocity);
	// fast, the puffs merge into a steady blast
	smoke::steam_works fast;
	fast.revolutions = 6.0;
	auto const blast{smoke::steam_emission(engine, fast, smoke::steam_part::exhaust)};
	engine.CrankAngle = 0.0;
	CHECK(blast.spawn == doctest::Approx(smoke::steam_emission(engine, fast, smoke::steam_part::exhaust).spawn));
}

TEST_CASE("smoke: a steam locomotive's safety valves and cylinder cocks blow only when open") {
	test::vehicle locomotive{test::definition::load("steam_ty2"), 0.0, "test", 1};
	auto &engine{locomotive->Steam};
	engine.State.safety_valve_flow = 0.0;
	CHECK(smoke::steam_emission(locomotive.physics(), smoke::steam_part::safety_valves).spawn == 0.f);
	engine.State.safety_valve_flow = 0.5 * engine.Parameters.safety_valve_flow;
	CHECK(smoke::steam_emission(locomotive.physics(), smoke::steam_part::safety_valves).spawn > 0.5f);
	// the cocks with steam in the chest
	engine.State.chest_pressure = steam::atmosphere + engine.Parameters.working_pressure;
	engine.Controls.cylinder_cocks = false;
	CHECK(smoke::steam_emission(locomotive.physics(), smoke::steam_part::cocks).spawn == 0.f);
	engine.Controls.cylinder_cocks = true;
	engine.CrankAngle = 0.0;
	CHECK(smoke::steam_emission(locomotive.physics(), smoke::steam_part::cocks).spawn > 0.5f);
}

TEST_CASE("smoke: the other steam of a steam locomotive: air pump, injectors, whistle, generator, glands") {
	CHECK(smoke::steam_part_of("air_pump") == smoke::steam_part::air_pump);
	CHECK(smoke::steam_part_of("injectors") == smoke::steam_part::injectors);
	CHECK(smoke::steam_part_of("whistle") == smoke::steam_part::whistle);
	CHECK(smoke::steam_part_of("generator") == smoke::steam_part::generator);
	CHECK(smoke::steam_part_of("leaks") == smoke::steam_part::leaks);
	test::vehicle locomotive{test::definition::load("steam_ty2"), 0.0, "test", 1};
	auto &vehicle{locomotive.physics()};
	auto &engine{vehicle.Steam};
	smoke::steam_works works;
	// each blows only while it works
	works.air_pump = false;
	CHECK(smoke::steam_emission(engine, works, smoke::steam_part::air_pump).spawn == 0.f);
	works.air_pump = true;
	CHECK(smoke::steam_emission(engine, works, smoke::steam_part::air_pump).spawn > 0.f);
	engine.State.injectors = {0.0, 0.0};
	CHECK(smoke::steam_emission(vehicle, smoke::steam_part::injectors).spawn == 0.f);
	engine.State.injectors = {0.0, 0.8};
	CHECK(smoke::steam_emission(vehicle, smoke::steam_part::injectors).spawn == doctest::Approx(0.8f));
	vehicle.SetWarningSignal(0);
	CHECK(smoke::steam_emission(vehicle, smoke::steam_part::whistle).spawn == 0.f);
	vehicle.SetWarningSignal(1);
	CHECK(smoke::steam_emission(vehicle, smoke::steam_part::whistle).spawn > 0.f);
	// the generator with the boiler in steam, none when it's cold
	CHECK(smoke::steam_emission(vehicle, smoke::steam_part::generator).spawn > 0.f);
	engine.cool_down(20.0);
	CHECK(smoke::steam_emission(vehicle, smoke::steam_part::generator).spawn == 0.f);
	CHECK(smoke::steam_emission(vehicle, smoke::steam_part::whistle).spawn == 0.f);
	// the glands leak with steam in the chests, more with the engine working
	engine.State.chest_pressure = steam::atmosphere;
	CHECK(smoke::steam_emission(vehicle, smoke::steam_part::leaks).spawn == 0.f);
	engine.State.chest_pressure = steam::atmosphere + engine.Parameters.working_pressure;
	works.revolutions = 0.0;
	auto const standing{smoke::steam_emission(engine, works, smoke::steam_part::leaks).spawn};
	works.revolutions = 3.0;
	CHECK(standing > 0.f);
	CHECK(smoke::steam_emission(engine, works, smoke::steam_part::leaks).spawn > standing);
}
