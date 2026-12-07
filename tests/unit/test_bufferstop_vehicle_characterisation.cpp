#include "stdafx.h"
#include "doctest.h"
#include "logcapture.h"
#include "vehicle.h"
#include "physics/bufferstop.h"
#include "physics/vehicle.h"
#include "utilities/Globals.h"

#include <format>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

// physics::Vehicle::buffer_stop_contact() as it is: what a vehicle running into the buffer stop at the end of its track
// is left with, the stop with it, and what the log is told. the numbers are those the code gives, kept so a change of the
// function that changes any of them shows

using test::definition;
using test::vehicle;
namespace bs = bufferstop;

namespace {

constexpr double kmh{1.0 / 3.6};

// the settings of the buffer stops and of the collisions for the test, restored after it
class settings {
public:
	settings(global_settings::bufferstop_mode const Stops, global_settings::collision_model const Collisions) : m_stops{Global.buffer_stops}, m_collisions{Global.collisions} {
		Global.buffer_stops = Stops;
		Global.collisions = Collisions;
	}
	~settings() {
		Global.buffer_stops = m_stops;
		Global.collisions = m_collisions;
	}
	settings(settings const &) = delete;
	settings &operator=(settings const &) = delete;

private:
	global_settings::bufferstop_mode m_stops;
	global_settings::collision_model m_collisions;
};

std::shared_ptr<bs::installation> stop_of(bs::kind const Kind) {
	auto stop{std::make_shared<bs::installation>()};
	stop->stop = bs::preset(Kind);
	stop->track = "stub";
	return stop;
}

// the vehicle, the hit and the stop
std::string state_text(physics::Vehicle const &Vehicle, VehicleEnd const End) {
	auto const &contact{Vehicle.TrackEnds[End]};
	auto const &now{contact.stop->now};
	auto const pending{contact.pending.has_value() ? std::format("{}|{}|{}|{:.1f}", contact.pending->vehicle, contact.pending->track, bs::outcome_name(contact.pending->result), contact.pending->velocity) :
	                                                 std::string{"-"}};
	return std::format("v {:.3f}, touching {}, reported {}, speed {:.1f}, worst {}, crushed {:.3f}, pending {}; stop: absorber {:.3f}, slid {:.3f}, crush {:.3f}, demolished {}, overrun {}, climbed {}, "
	                   "peak {:.0f} kN; end: crush {:.3f}, broken {}, derailed {}",
	                   Vehicle.V(), contact.touching, contact.reported, contact.speed, bs::outcome_name(contact.worst), contact.vehicle_crush, pending, now.absorber, now.slid, now.crush, now.demolished,
	                   now.overrun, now.climbed, now.peak_force / 1000.0, Vehicle.Couplers[End].crush, Vehicle.Couplers[End].broken, Vehicle.DamageFlag.HasAll(VehicleDamage::derailed));
}

std::string joined(std::vector<std::string> const &Lines) {
	std::string result;
	for (auto const &line : Lines) {
		result += line;
		result += " / ";
	}
	return result;
}

struct hit_outcome {
	std::string reported; // the state in the step the hit was reported in
	std::string state; // the state after the run
	std::string log;
};

// the end of the vehicle runs into the stop from the gap at the speed [m/s, towards the stop], stepped as the frames step
// it: the gap found at the start of the frame, the hit taken, the vehicle moved by its velocity. until the vehicle is off
// the rails, or the hit was reported and the vehicle is off the stop, or the time runs out
hit_outcome run_into(physics::Vehicle &Vehicle, VehicleEnd const End, double const Speed, double Gap, double const Seconds = 20.0, double const Dt = 0.01) {
	auto const direction{End == VehicleEnd::front ? 1.0 : -1.0};
	auto &contact{Vehicle.TrackEnds[End]};
	Vehicle.SetV(direction * Speed);
	Vehicle.SetMoveLength(0.0);
	hit_outcome result;
	test::log_capture const log;
	auto const steps{static_cast<int>(Seconds / Dt)};
	auto done{false};
	for (auto index{0}; index < steps && false == done; ++index) {
		contact.gap = Gap;
		Vehicle.buffer_stop_contact(Dt);
		if (result.reported.empty() && contact.reported) {
			result.reported = state_text(Vehicle, End);
		}
		Gap -= direction * Vehicle.V() * Dt;
		done = Vehicle.DamageFlag.HasAll(VehicleDamage::derailed) || (contact.pending.has_value() && direction * Vehicle.V() <= 0.0 && Gap > 0.2);
	}
	// once more, off the rails or off the stop
	contact.gap = Gap;
	Vehicle.buffer_stop_contact(Dt);
	result.state = state_text(Vehicle, End);
	result.log = joined(log.lines());
	return result;
}

} // namespace

TEST_CASE("bufferstop characterisation: a locomotive shunting into a rigid stop is held and bounces off") {
	settings const on{global_settings::bufferstop_mode::marked, global_settings::collision_model::physical};
	vehicle locomotive{definition::fiz("4e_v1/4e"), 0.0, "loco"};
	locomotive->TrackEnds[VehicleEnd::front].stop = stop_of(bs::kind::rigid);
	auto const hit{run_into(locomotive.physics(), VehicleEnd::front, 3.0 * kmh, 0.05)};
	CHECK(hit.reported == "v -0.028, touching true, reported true, speed 3.0, worst held, crushed 0.000, pending loco|stub|held|3.0; stop: absorber 0.000, slid 0.000, crush 0.000, demolished false, overrun false, climbed false, peak 719 kN; end: crush 0.000, broken false, derailed false");
	CHECK(hit.state == "v -0.474, touching false, reported false, speed 3.0, worst none, crushed 0.000, pending loco|stub|held|3.0; stop: absorber 0.000, slid 0.000, crush 0.000, demolished false, overrun false, climbed false, peak 719 kN; end: crush 0.000, broken false, derailed false");
	CHECK(hit.log == "bufferstop: loco hit the buffer stop of stub (rigid) at 3 km/h: held, stop deformed 0.00 m, peak 719 kN, slid 0.00 m, absorber 0.00 m, end crushed 0.00 m / ");
}

TEST_CASE("bufferstop characterisation: a loaded wagon backing into a rigid stop rides up it and derails") {
	settings const on{global_settings::bufferstop_mode::marked, global_settings::collision_model::physical};
	vehicle wagon{definition::fiz("430w_v2/430w"), 0.0, "wagon"};
	wagon->AssignLoad("coal", 59.5f);
	wagon->ComputeMass();
	wagon->TrackEnds[VehicleEnd::rear].stop = stop_of(bs::kind::rigid);
	auto const hit{run_into(wagon.physics(), VehicleEnd::rear, 14.0 * kmh, 0.05)};
	CHECK(hit.reported == "v -0.000, touching true, reported true, speed 14.0, worst rode_up, crushed 0.000, pending wagon|stub|rode_up|14.0; stop: absorber 0.000, slid 0.000, crush 0.350, demolished false, overrun false, climbed true, peak 1500 kN; end: crush 0.000, broken false, derailed true");
	CHECK(hit.state == "v -0.000, touching true, reported true, speed 14.0, worst rode_up, crushed 0.000, pending wagon|stub|rode_up|14.0; stop: absorber 0.000, slid 0.000, crush 0.350, demolished false, overrun false, climbed true, peak 1500 kN; end: crush 0.000, broken false, derailed true");
	CHECK(hit.log == "Bad driving: wagon derailed in a collision, overriding: wagon hit the buffer stop of stub (rigid) at 14 km/h and rode up onto it, its buffers at 940 mm, the beam at 960 mm; stop deformed 0.35 m, peak 1500 kN, slid 0.00 m, absorber 0.00 m, end crushed 0.00 m / bufferstop: wagon hit the buffer stop of stub (rigid) at 14 km/h: rode up, stop deformed 0.35 m, peak 1500 kN, slid 0.00 m, absorber 0.00 m, end crushed 0.00 m / ");
}

TEST_CASE("bufferstop characterisation: a locomotive at speed wrecks a rigid stop and derails") {
	settings const on{global_settings::bufferstop_mode::marked, global_settings::collision_model::physical};
	vehicle locomotive{definition::fiz("4e_v1/4e"), 0.0, "loco"};
	locomotive->TrackEnds[VehicleEnd::front].stop = stop_of(bs::kind::rigid);
	auto const hit{run_into(locomotive.physics(), VehicleEnd::front, 40.0 * kmh, 0.05)};
	CHECK(hit.reported == "v 10.073, touching true, reported true, speed 40.0, worst demolished, crushed 0.000, pending loco|stub|demolished|40.0; stop: absorber 0.000, slid 0.000, crush 0.600, demolished true, overrun false, climbed true, peak 1500 kN; end: crush 0.000, broken false, derailed true");
	CHECK(hit.state == "v 10.073, touching true, reported true, speed 40.0, worst demolished, crushed 0.000, pending loco|stub|demolished|40.0; stop: absorber 0.000, slid 0.000, crush 0.600, demolished true, overrun false, climbed true, peak 1500 kN; end: crush 0.000, broken false, derailed true");
	CHECK(hit.log == "Bad driving: loco derailed in a collision, overriding: loco hit the buffer stop of stub (rigid) at 40 km/h and rode up onto it, its buffers at 1040 mm, the beam at 960 mm; stop deformed 0.60 m, peak 1500 kN, slid 0.00 m, absorber 0.00 m, end crushed 0.00 m / bufferstop: loco hit the buffer stop of stub (rigid) at 40 km/h: demolished, stop deformed 0.60 m, peak 1500 kN, slid 0.00 m, absorber 0.00 m, end crushed 0.00 m / ");
}

TEST_CASE("bufferstop characterisation: a wagon too fast for a hydraulic stop crushes its end on it") {
	settings const on{global_settings::bufferstop_mode::marked, global_settings::collision_model::physical};
	vehicle wagon{definition::fiz("430w_v2/430w"), 0.0, "wagon"};
	SUBCASE("the front end at 35 km/h, the coupler lost, the wagon thrown back") {
		wagon->TrackEnds[VehicleEnd::front].stop = stop_of(bs::kind::hydraulic);
		auto const hit{run_into(wagon.physics(), VehicleEnd::front, 35.0 * kmh, 0.02)};
		CHECK(hit.reported == "v -0.407, touching true, reported true, speed 35.0, worst held, crushed 0.253, pending wagon|stub|held|35.0; stop: absorber 0.600, slid 0.000, crush 0.000, demolished false, overrun false, climbed false, peak 3000 kN; end: crush 0.253, broken true, derailed false");
		CHECK(hit.state == "v -1.251, touching false, reported false, speed 35.0, worst none, crushed 0.000, pending wagon|stub|held|35.0; stop: absorber 0.000, slid 0.000, crush 0.000, demolished false, overrun false, climbed false, peak 3000 kN; end: crush 0.253, broken true, derailed false");
		CHECK(hit.log == "Bad driving: wagon hit the buffer stop of stub (hydraulic) at 35 km/h, the front end of wagon crushed by 0.09 m / Bad driving: wagon broke a coupler / bufferstop: wagon hit the buffer stop of stub (hydraulic) at 35 km/h: held, stop deformed 0.00 m, peak 3000 kN, slid 0.00 m, absorber 0.60 m, end crushed 0.25 m / ");
	}
	SUBCASE("the rear end at 60 km/h, the stop wrecked as well") {
		wagon->TrackEnds[VehicleEnd::rear].stop = stop_of(bs::kind::hydraulic);
		auto const hit{run_into(wagon.physics(), VehicleEnd::rear, 60.0 * kmh, 0.02)};
		CHECK(hit.reported == "v -6.253, touching true, reported true, speed 60.0, worst demolished, crushed 0.457, pending wagon|stub|demolished|60.0; stop: absorber 0.600, slid 0.000, crush 0.400, demolished true, overrun false, climbed true, peak 3000 kN; end: crush 0.457, broken true, derailed true");
		CHECK(hit.state == "v -6.253, touching true, reported true, speed 60.0, worst demolished, crushed 0.457, pending wagon|stub|demolished|60.0; stop: absorber 0.600, slid 0.000, crush 0.400, demolished true, overrun false, climbed true, peak 3000 kN; end: crush 0.457, broken true, derailed true");
		CHECK(hit.log == "Bad driving: wagon hit the buffer stop of stub (hydraulic) at 60 km/h, the rear end of wagon crushed by 0.06 m / Bad driving: wagon broke a coupler / Bad driving: wagon derailed in a collision, overriding: wagon hit the buffer stop of stub (hydraulic) at 60 km/h and rode up onto it, its buffers at 1065 mm, the beam at 1040 mm; stop deformed 0.40 m, peak 3000 kN, slid 0.00 m, absorber 0.60 m, end crushed 0.46 m / bufferstop: wagon hit the buffer stop of stub (hydraulic) at 60 km/h: demolished, stop deformed 0.40 m, peak 3000 kN, slid 0.00 m, absorber 0.60 m, end crushed 0.46 m / ");
	}
}

TEST_CASE("bufferstop characterisation: the stops with a stage before the frame") {
	settings const on{global_settings::bufferstop_mode::automatic, global_settings::collision_model::physical};
	SUBCASE("a buffered stop holds a wagon") {
		vehicle wagon{definition::fiz("430w_v2/430w"), 0.0, "wagon"};
		wagon->TrackEnds[VehicleEnd::front].stop = stop_of(bs::kind::buffered);
		auto const hit{run_into(wagon.physics(), VehicleEnd::front, 5.0 * kmh, 0.02)};
		CHECK(hit.reported == "v -0.106, touching true, reported true, speed 5.0, worst held, crushed 0.000, pending wagon|stub|held|5.0; stop: absorber 0.000, slid 0.000, crush 0.000, demolished false, overrun false, climbed false, peak 387 kN; end: crush 0.000, broken false, derailed false");
		CHECK(hit.state == "v -0.727, touching false, reported false, speed 5.0, worst none, crushed 0.000, pending wagon|stub|held|5.0; stop: absorber 0.000, slid 0.000, crush 0.000, demolished false, overrun false, climbed false, peak 387 kN; end: crush 0.000, broken false, derailed false");
		CHECK(hit.log == "bufferstop: wagon hit the buffer stop of stub (buffered) at 5 km/h: held, stop deformed 0.00 m, peak 387 kN, slid 0.00 m, absorber 0.00 m, end crushed 0.00 m / ");
	}
	SUBCASE("a hydraulic stop takes a locomotive within its stroke") {
		vehicle locomotive{definition::fiz("4e_v1/4e"), 0.0, "loco"};
		locomotive->TrackEnds[VehicleEnd::rear].stop = stop_of(bs::kind::hydraulic);
		auto const hit{run_into(locomotive.physics(), VehicleEnd::rear, 8.0 * kmh, 0.02)};
		CHECK(hit.reported == "v 0.038, touching true, reported true, speed 8.0, worst held, crushed 0.000, pending loco|stub|held|8.0; stop: absorber 0.374, slid 0.000, crush 0.000, demolished false, overrun false, climbed false, peak 560 kN; end: crush 0.000, broken false, derailed false");
		CHECK(hit.state == "v 0.380, touching false, reported false, speed 8.0, worst none, crushed 0.000, pending loco|stub|held|8.0; stop: absorber 0.000, slid 0.000, crush 0.000, demolished false, overrun false, climbed false, peak 560 kN; end: crush 0.000, broken false, derailed false");
		CHECK(hit.log == "bufferstop: loco hit the buffer stop of stub (hydraulic) at 8 km/h: held, stop deformed 0.00 m, peak 560 kN, slid 0.00 m, absorber 0.37 m, end crushed 0.00 m / ");
	}
	SUBCASE("a sliding stop is overrun by a locomotive too fast for it") {
		vehicle locomotive{definition::fiz("4e_v1/4e"), 0.0, "loco"};
		locomotive->TrackEnds[VehicleEnd::front].stop = stop_of(bs::kind::friction);
		auto const hit{run_into(locomotive.physics(), VehicleEnd::front, 25.0 * kmh, 0.02)};
		CHECK(hit.reported == "v 2.818, touching true, reported true, speed 25.0, worst overrun, crushed 0.000, pending loco|stub|overrun|25.0; stop: absorber 0.000, slid 8.000, crush 0.000, demolished false, overrun true, climbed false, peak 240 kN; end: crush 0.000, broken false, derailed false");
		CHECK(hit.state == "v 2.818, touching true, reported true, speed 25.0, worst overrun, crushed 0.000, pending loco|stub|overrun|25.0; stop: absorber 0.000, slid 8.000, crush 0.000, demolished false, overrun true, climbed false, peak 240 kN; end: crush 0.000, broken false, derailed false");
		CHECK(hit.log == "bufferstop: loco hit the buffer stop of stub (friction) at 25 km/h: overrun, stop deformed 0.00 m, peak 240 kN, slid 8.00 m, absorber 0.00 m, end crushed 0.00 m / ");
	}
}

TEST_CASE("bufferstop characterisation: off the stop the hit is forgotten, at it the stop recovers") {
	settings const on{global_settings::bufferstop_mode::marked, global_settings::collision_model::physical};
	vehicle locomotive{definition::fiz("4e_v1/4e"), 0.0, "loco"};
	auto &contact{locomotive->TrackEnds[VehicleEnd::front]};
	contact.stop = stop_of(bs::kind::hydraulic);
	contact.touching = true;
	contact.reported = true;
	contact.worst = bs::outcome::damaged;
	contact.vehicle_crush = 0.2;
	contact.stop->now.absorber = 0.3;
	contact.stop->now.absorbed = 1000.0;
	contact.stop->now.sliding = true;
	test::log_capture const log;
	SUBCASE("within the margin the stop recovers, the hit stays") {
		contact.gap = 0.05;
		locomotive->SetMoveLength(0.0);
		locomotive->buffer_stop_contact(0.01);
		CHECK(state_text(locomotive.physics(), VehicleEnd::front) == "v 0.000, touching true, reported true, speed 0.0, worst damaged, crushed 0.200, pending -; stop: absorber 0.000, slid 0.000, crush 0.000, demolished false, overrun false, climbed false, peak 0 kN; end: crush 0.000, broken false, derailed false");
		CHECK(contact.stop->now.absorbed == 0.0);
		CHECK_FALSE(contact.stop->now.sliding);
	}
	SUBCASE("past the margin the hit is forgotten too") {
		contact.gap = 0.05;
		// the move of the vehicle since the start of the frame takes the front end off the stop
		locomotive->SetMoveLength(-0.2);
		locomotive->buffer_stop_contact(0.01);
		CHECK(state_text(locomotive.physics(), VehicleEnd::front) == "v 0.000, touching false, reported false, speed 0.0, worst none, crushed 0.000, pending -; stop: absorber 0.000, slid 0.000, crush 0.000, demolished false, overrun false, climbed false, peak 0 kN; end: crush 0.000, broken false, derailed false");
	}
	SUBCASE("a stop that holds nothing any more is left as it is") {
		contact.stop->now.demolished = true;
		contact.gap = -0.5;
		locomotive->SetMoveLength(0.0);
		locomotive->SetV(2.0);
		locomotive->buffer_stop_contact(0.01);
		CHECK(state_text(locomotive.physics(), VehicleEnd::front) == "v 2.000, touching true, reported true, speed 0.0, worst damaged, crushed 0.200, pending -; stop: absorber 0.300, slid 0.000, crush 0.000, demolished true, overrun false, climbed false, peak 0 kN; end: crush 0.000, broken false, derailed false");
		CHECK(contact.stop->now.absorbed == 1000.0);
		CHECK(contact.stop->now.sliding);
	}
	CHECK(log.lines().empty());
}

TEST_CASE("bufferstop characterisation: the monitor tells the log what the hit would be, once, and changes nothing") {
	settings const on{global_settings::bufferstop_mode::marked, global_settings::collision_model::monitor};
	vehicle locomotive{definition::fiz("4e_v1/4e"), 0.0, "loco"};
	auto &contact{locomotive->TrackEnds[VehicleEnd::front]};
	contact.stop = stop_of(bs::kind::rigid);
	test::log_capture const log;
	// moving away from the stop it presses on: nothing to tell
	contact.gap = -0.01;
	locomotive->SetMoveLength(0.0);
	locomotive->SetV(-1.0);
	locomotive->buffer_stop_contact(0.01);
	CHECK(log.lines().empty());
	CHECK_FALSE(contact.reported);
	locomotive->SetV(30.0 * kmh);
	locomotive->buffer_stop_contact(0.01);
	locomotive->buffer_stop_contact(0.01);
	CHECK(joined(log.lines()) == "bufferstop monitor: loco hit the buffer stop of stub (rigid) at 30 km/h: would demolished, stop deformed 0.60 m, peak 1500 kN, slid 0.00 m, absorber 0.00 m, end crushed 0.00 m / ");
	CHECK(state_text(locomotive.physics(), VehicleEnd::front) == "v 8.333, touching false, reported true, speed 0.0, worst none, crushed 0.000, pending -; stop: absorber 0.000, slid 0.000, crush 0.000, demolished false, overrun false, climbed false, peak 0 kN; end: crush 0.000, broken false, derailed false");
}

TEST_CASE("bufferstop characterisation: without the stops, with the old collisions, off the rails or derailed nothing is done") {
	vehicle locomotive{definition::fiz("4e_v1/4e"), 0.0, "loco"};
	auto &contact{locomotive->TrackEnds[VehicleEnd::front]};
	contact.stop = stop_of(bs::kind::rigid);
	contact.gap = -0.05;
	locomotive->SetMoveLength(0.0);
	locomotive->SetV(5.0);
	test::log_capture const log;
	auto const untouched{state_text(locomotive.physics(), VehicleEnd::front)};
	SUBCASE("physics.bufferstops off") {
		settings const off{global_settings::bufferstop_mode::off, global_settings::collision_model::physical};
		locomotive->buffer_stop_contact(0.01);
	}
	SUBCASE("physics.collisions old") {
		settings const old{global_settings::bufferstop_mode::marked, global_settings::collision_model::old};
		locomotive->buffer_stop_contact(0.01);
	}
	SUBCASE("not a rail vehicle") {
		settings const on{global_settings::bufferstop_mode::marked, global_settings::collision_model::physical};
		locomotive->CategoryFlag = 2;
		locomotive->buffer_stop_contact(0.01);
	}
	SUBCASE("derailed") {
		settings const on{global_settings::bufferstop_mode::marked, global_settings::collision_model::physical};
		locomotive->DamageFlag.Set(VehicleDamage::derailed);
		locomotive->buffer_stop_contact(0.01);
		CHECK(state_text(locomotive.physics(), VehicleEnd::front) != untouched);
		locomotive->DamageFlag.Clear(VehicleDamage::derailed);
	}
	CHECK(state_text(locomotive.physics(), VehicleEnd::front) == untouched);
	CHECK(locomotive->V() == 5.0);
	CHECK(log.lines().empty());
}
