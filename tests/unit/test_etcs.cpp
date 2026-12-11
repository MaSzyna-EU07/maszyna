#include "stdafx.h"
#include "doctest.h"
#include "scenario.h"
#include "vehicle.h"

#include "physics/etcs/etcscurves.h"
#include "physics/etcs/etcsonboard.h"
#include "physics/vehicle.h"
#include "steps.h"

#include <algorithm>
#include <cmath>
#include <numbers>

// the ETCS on board: the braking curves of SUBSET-026 3.13 from the data the driver entered, the supervision limits, and the
// modes, levels and procedures of the onboard unit

using test::definition;
using test::scenario;
using test::vehicle;
using namespace test::channels;

namespace {

physics::EtcsTrainData passengerTrain() {
	physics::EtcsTrainData train;
	train.category = physics::EtcsTrainCategory::passenger2;
	train.length = 300.0;
	train.brakePercentage = 100.0;
	train.maxSpeed = 160.0;
	return train;
}

// the onboard unit run for Seconds at Speed [km/h], the head moving on
struct Run {
	physics::EtcsOnboard &unit;
	double brakePipe{5.0};
	bool personDriving{true};
	int cab{1};
	physics::AtpDemand last;

	void operator()(double const Seconds, double const Speed, double const Step = 0.1) {
		auto const steps{test::StepsOf(Seconds, Step)};
		for (int step = 0; step < steps; ++step) {
			physics::AtpInputs inputs;
			inputs.velocity = std::abs(Speed);
			inputs.powered = true;
			inputs.cab = cab;
			inputs.moved = Speed / 3.6 * Step;
			inputs.brakePipe = brakePipe;
			inputs.personDriving = personDriving;
			last = unit.Update(inputs, Step);
		}
	}
};

physics::EtcsOnboard onboard() {
	physics::EtcsOnboard unit;
	unit.config.level1 = true;
	unit.config.level2 = true;
	unit.config.nationalSystem = true;
	unit.config.maxSpeed = 160.0;
	return unit;
}

// the test of the emergency brake with its two valves, standing
void passBrakeTest(physics::EtcsOnboard &Unit, Run &Driving) {
	Unit.Request(physics::EtcsRequest::brakeTest, 0);
	for (int valve = 0; valve < 2; ++valve) {
		Driving(0.5, 0.0);
		Driving.brakePipe = 2.0;
		Driving(0.5, 0.0);
		Driving.brakePipe = 5.0;
	}
	Driving(3.0, 0.0);
	REQUIRE(Unit.Display().brakeTest == physics::EtcsBrakeTest::passed);
}

// the mission up to Start: the driver id, level 1, the train data and the train running number
void enterMissionData(physics::EtcsOnboard &Unit) {
	Unit.Request(physics::EtcsRequest::driverId, 1234);
	Unit.Request(physics::EtcsRequest::level, 1);
	Unit.Request(physics::EtcsRequest::brakeRegime, 1);
	Unit.Request(physics::EtcsRequest::brakePercentage, 120);
	Unit.Request(physics::EtcsRequest::trainLength, 300);
	Unit.Request(physics::EtcsRequest::maxSpeed, 160);
	Unit.Request(physics::EtcsRequest::confirmTrainData, 0);
	Unit.Request(physics::EtcsRequest::trainRunningNumber, 12345);
	REQUIRE(Unit.Display().start == physics::EtcsStartStep::start);
}

// a balise group of level 1 at a signal: the authority Length ahead, the line speed Speed up to it
physics::AtpTelegram balise(double const Length, double const Speed, double const Release = 15.0) {
	physics::EtcsMessage message;
	physics::EtcsMovementAuthority authority;
	authority.endOfAuthority = Length;
	authority.releaseSpeed = Release;
	message.authority = authority;
	message.speedProfile.push_back({0.0, Speed});
	physics::AtpTelegram telegram;
	telegram.system = physics::AtpSystem::etcs;
	telegram.etcs = message;
	return telegram;
}

} // namespace

TEST_CASE("etcs: the basic deceleration of the brake percentage conversion model (A.3.7)") {
	// below V_lim = 16.85 * lambda^0.428, 121 km/h for 100 %: AD_0 = 0.0075 * lambda + 0.076
	CHECK(physics::EtcsBasicDeceleration(50.0, 100.0) == doctest::Approx(0.826));
	// 120 to 150 km/h: the third polynomial
	CHECK(physics::EtcsBasicDeceleration(150.0, 100.0) == doctest::Approx(0.6171).epsilon(0.001));
	// the service brake takes at most 135 %
	physics::EtcsBrakeModel model;
	model.train = passengerTrain();
	model.train.brakePercentage = 180.0;
	CHECK(model.ServiceDeceleration(50.0) == doctest::Approx(physics::EtcsBasicDeceleration(50.0, 135.0)));
	CHECK(model.EmergencyDeceleration(50.0) > model.ServiceDeceleration(50.0));
}

TEST_CASE("etcs: the margins of the ceiling supervision (A.3.1) and the build up times (A.3.8, A.3.9)") {
	CHECK(physics::EtcsEbiMargin(100.0) == doctest::Approx(7.5));
	CHECK(physics::EtcsEbiMargin(160.0) == doctest::Approx(11.25));
	CHECK(physics::EtcsEbiMargin(250.0) == doctest::Approx(15.0));
	CHECK(physics::EtcsSbiMargin(210.0) == doctest::Approx(10.0));
	CHECK(physics::EtcsWarningMargin(140.0) == doctest::Approx(5.0));
	physics::EtcsBrakeModel model;
	model.train = passengerTrain();
	// 300 m of a passenger train: 2.30 + 0.17 * 4^2 of the at least 400 m, times Kt_int
	CHECK(model.EmergencyBuildUp(true) == doctest::Approx(1.1 * (2.30 + 0.17 * 16.0)));
	CHECK(model.EmergencyBuildUp(false) == doctest::Approx(1.2 * 1.1 * (2.30 + 0.17 * 16.0)));
	CHECK(model.ServiceBuildUp(true) == doctest::Approx(3.0 + 1.5 * 3.0 + 0.1 * 9.0));
	// the gradient: uphill it helps the brake, downhill it takes from it
	CHECK(physics::EtcsGradientDeceleration(10.0) > 0.0);
	CHECK(physics::EtcsGradientDeceleration(-10.0) < -physics::EtcsGradientDeceleration(10.0));
}

TEST_CASE("etcs: a braking curve on the level, of the safe deceleration") {
	physics::EtcsBrakeModel model;
	model.train = passengerTrain();
	auto const curve{physics::EtcsBrakingCurve::Build(model, {}, 5000.0, 0.0, true, 200.0)};
	// the safe deceleration below V_lim: Kv_int * Kr_int * AD_0
	auto const deceleration{0.7 * 0.9 * 0.826};
	auto const from100{std::pow(100.0 / 3.6, 2) / (2.0 * deceleration)};
	CHECK(curve.LocationOf(100.0) == doctest::Approx(5000.0 - from100).epsilon(0.002));
	CHECK(curve.SpeedAt(5000.0 - from100) == doctest::Approx(100.0).epsilon(0.002));
	CHECK(curve.SpeedAt(6000.0) == 0.0);
	// a gradient down lengthens it
	auto const down{physics::EtcsBrakingCurve::Build(model, {{0.0, -15.0}}, 5000.0, 0.0, true, 200.0)};
	CHECK(down.LocationOf(100.0) < curve.LocationOf(100.0));
}

TEST_CASE("etcs: the supervision of a train braking to the end of its authority") {
	physics::EtcsBrakeModel model;
	model.train = passengerTrain();
	physics::EtcsSupervisor supervisor;
	std::vector<physics::EtcsTarget> targets{{physics::EtcsTarget::Kind::endOfAuthority, 3000.0, 0.0, true}, {physics::EtcsTarget::Kind::supervisedLocation, 3000.0, 0.0, true}};
	supervisor.Prepare(model, targets, {});
	physics::EtcsSupervisionInput input;
	input.profile = {{0.0, 120.0}};
	input.speed = 100.0;
	SUBCASE("far from it: the ceiling speed") {
		input.front = 0.0;
		auto const result{supervisor.Supervise(input)};
		CHECK(result.status == physics::EtcsSupervisionStatus::normal);
		CHECK(result.permitted == doctest::Approx(120.0));
		CHECK_FALSE(result.targetMonitoring);
		CHECK(result.targetDistance == doctest::Approx(3000.0));
	}
	SUBCASE("near it at speed: the indication, then the warning and the service brake") {
		input.front = 1800.0;
		auto const indication{supervisor.Supervise(input)};
		CHECK(indication.targetMonitoring);
		CHECK(indication.permitted < 120.0);
		input.front = 2500.0;
		auto const late{supervisor.Supervise(input)};
		CHECK(late.status == physics::EtcsSupervisionStatus::intervention);
		CHECK(late.serviceBrake);
	}
	SUBCASE("at the release speed right before it: the release speed its EBI, no service brake (3.13.9.4.1)") {
		input.front = 2990.0;
		input.speed = 14.0;
		input.releaseSpeed = 15.0;
		auto const result{supervisor.Supervise(input)};
		CHECK(result.monitoring == physics::EtcsMonitoring::release);
		CHECK(result.releaseSpeed == doctest::Approx(15.0));
		CHECK(result.status == physics::EtcsSupervisionStatus::indication);
		CHECK_FALSE(result.serviceBrake);
		CHECK_FALSE(result.emergencyBrake);
		input.speed = 16.0;
		CHECK(supervisor.Supervise(input).emergencyBrake);
	}
	SUBCASE("in the release speed monitoring the permitted speed is the release speed (3.13.9.4)") {
		input.front = 2990.0;
		input.speed = 14.0;
		input.releaseSpeed = 15.0;
		auto const result{supervisor.Supervise(input)};
		REQUIRE(result.monitoring == physics::EtcsMonitoring::release);
		CHECK(result.permitted == doctest::Approx(15.0));
	}
	SUBCASE("the release speed shown all the way of the target speed monitoring") {
		input.front = 1800.0;
		input.releaseSpeed = 15.0;
		auto const result{supervisor.Supervise(input)};
		CHECK(result.monitoring == physics::EtcsMonitoring::target);
		CHECK(result.releaseSpeed == doctest::Approx(15.0));
	}
}

TEST_CASE("etcs: the acceleration the train still gains before the brake acts counts up to 0.4 m/s2 (3.13.9.3.2.10)") {
	physics::EtcsBrakeModel model;
	model.train = passengerTrain();
	// a traction cut off slow enough that the train still gains speed under traction before the brake acts
	model.tractionCutOff = 10.0;
	physics::EtcsSupervisor supervisor;
	supervisor.Prepare(model, {{physics::EtcsTarget::Kind::supervisedLocation, 3000.0, 0.0, true}}, {});
	physics::EtcsSupervisionInput input;
	input.profile = {{0.0, 120.0}};
	input.speed = 100.0;
	input.front = 1800.0;
	input.acceleration = 0.4;
	auto const capped{supervisor.Supervise(input)};
	input.acceleration = 2.0;
	auto const steep{supervisor.Supervise(input)};
	CHECK(steep.ebi == doctest::Approx(capped.ebi));
	CHECK(steep.permitted == doctest::Approx(capped.permitted));
}

TEST_CASE("etcs: the time to indication in the ceiling speed monitoring, shown under T_dispTTI (3.13.10.3.10)") {
	physics::EtcsBrakeModel model;
	model.train = passengerTrain();
	physics::EtcsSupervisor supervisor;
	supervisor.Prepare(model, {{physics::EtcsTarget::Kind::speedDecrease, 3000.0, 40.0}}, {});
	physics::EtcsSupervisionInput input;
	input.profile = {{0.0, 120.0}};
	input.speed = 100.0;
	auto const distant{supervisor.Supervise(input)};
	REQUIRE(distant.monitoring == physics::EtcsMonitoring::ceiling);
	CHECK(distant.timeToIndication < 0.0);
	auto const indication{distant.indicationDistance};
	// 10 s at 100 km/h before the indication
	input.front = indication - 10.0 * 100.0 / 3.6;
	auto const approaching{supervisor.Supervise(input)};
	REQUIRE(approaching.monitoring == physics::EtcsMonitoring::ceiling);
	CHECK(approaching.timeToIndication == doctest::Approx(10.0).epsilon(0.01));
	// slower than the target speed the train never reaches an indication of it
	input.speed = 35.0;
	CHECK(supervisor.Supervise(input).timeToIndication < 0.0);
	// past the indication: the target speed monitoring, without it
	input.speed = 100.0;
	input.front = indication + 10.0;
	auto const past{supervisor.Supervise(input)};
	REQUIRE(past.monitoring == physics::EtcsMonitoring::target);
	CHECK(past.timeToIndication < 0.0);
}

TEST_CASE("etcs: the time to indication shown sounds the information once (ERA_ERTMS_015560 8.2.2.5.7)") {
	auto unit{onboard()};
	unit.StartForTest(physics::EtcsLevel::level1, passengerTrain());
	Run run{unit};
	run(1.0, 0.0);
	REQUIRE(unit.Read(balise(3000.0, 120.0)));
	run(1.0, 100.0);
	REQUIRE(unit.Mode() == physics::EtcsMode::fullSupervision);
	REQUIRE(unit.Supervision().timeToIndication < 0.0);
	auto const sounds{unit.InformationSound()};
	auto const ceiling = [&unit] { return unit.Supervision().monitoring == physics::EtcsMonitoring::ceiling; };
	for (int i = 0; i < 1200 && ceiling() && unit.Supervision().timeToIndication < 0.0; ++i)
		run(0.1, 100.0);
	REQUIRE(unit.Supervision().timeToIndication >= 0.0);
	CHECK(unit.Supervision().timeToIndication > 13.0);
	CHECK(unit.InformationSound() == sounds + 1);
	// shown up to the indication without another sound; the target speed monitoring then has its own
	for (int i = 0; i < 200 && ceiling(); ++i)
		run(0.1, 100.0);
	REQUIRE_FALSE(ceiling());
	CHECK(unit.Supervision().timeToIndication < 0.0);
	CHECK(unit.InformationSound() == sounds + 2);
}

TEST_CASE("etcs: the speed of a train shaking on its couplers doesn't throw the indication about while it accelerates") {
	// two trains accelerating at 0.3 m/s2 from 60 km/h, the speed of one of them swinging 0.5 km/h at 2 Hz as on its couplers
	auto clean{onboard()};
	auto shaking{onboard()};
	auto deviation{0.0};
	for (auto *unit : {&clean, &shaking}) {
		unit->StartForTest(physics::EtcsLevel::level1, passengerTrain());
		REQUIRE(unit->Read(balise(5000.0, 160.0)));
	}
	auto const step{0.02};
	for (int i = 0; i < test::StepsOf(30.0, step); ++i) {
		auto const time{i * step};
		auto const speed{60.0 + 3.6 * 0.3 * time};
		auto const swing{0.5 * std::sin(2.0 * std::numbers::pi * 2.0 * time)};
		for (auto *unit : {&clean, &shaking}) {
			physics::AtpInputs inputs;
			inputs.velocity = unit == &clean ? speed : speed + swing;
			inputs.powered = true;
			inputs.cab = 1;
			inputs.moved = speed / 3.6 * step;
			inputs.brakePipe = 5.0;
			inputs.personDriving = true;
			unit->Update(inputs, step);
		}
		// past the first seconds, in which the estimate of the acceleration settles
		if (time < 10.0)
			continue;
		auto const reference{clean.Supervision().indicationDistance};
		REQUIRE(reference > 0.0);
		deviation = std::max(deviation, std::abs(shaking.Supervision().indicationDistance - reference));
	}
	// the swing of the speed itself moves it about 11 m; the one of the acceleration must not add tens of metres to that
	CHECK(deviation < 15.0);
}

TEST_CASE("etcs: the desk closed ends the mission: the train stands by, its authority gone, the train data kept") {
	auto unit{onboard()};
	Run run{unit};
	run(9.0, 0.0);
	REQUIRE(unit.Mode() == physics::EtcsMode::standBy);
	enterMissionData(unit);
	passBrakeTest(unit, run);
	unit.Request(physics::EtcsRequest::start, 0);
	unit.Request(physics::EtcsRequest::acknowledge, 0);
	REQUIRE(unit.Mode() == physics::EtcsMode::staffResponsible);
	run(1.0, 30.0);
	REQUIRE(unit.Read(balise(800.0, 120.0)));
	REQUIRE(unit.Mode() == physics::EtcsMode::fullSupervision);
	run(1.0, 0.0);
	// from the other cab the odometer runs the other way: what the mission had along it no longer holds
	run.cab = 0;
	run(1.0, 0.0);
	CHECK(unit.Mode() == physics::EtcsMode::standBy);
	CHECK(unit.Display().start == physics::EtcsStartStep::driverId);
	run.cab = -1;
	run(1.0, 0.0);
	CHECK(unit.Mode() == physics::EtcsMode::standBy);
	CHECK_FALSE(run.last.emergencyBrake);
	CHECK(unit.Display().trainDataValid);
}

TEST_CASE("etcs: the train data entered anew at a standstill doesn't change the ceiling till confirmed") {
	auto unit{onboard()};
	Run run{unit};
	run(9.0, 0.0);
	enterMissionData(unit);
	unit.Request(physics::EtcsRequest::maxSpeed, 100);
	unit.Request(physics::EtcsRequest::confirmTrainData, 0);
	passBrakeTest(unit, run);
	unit.Request(physics::EtcsRequest::start, 0);
	unit.Request(physics::EtcsRequest::acknowledge, 0);
	run(1.0, 30.0);
	REQUIRE(unit.Read(balise(3000.0, 160.0)));
	REQUIRE(unit.Mode() == physics::EtcsMode::fullSupervision);
	run(1.0, 0.0);
	CHECK(unit.Display().supervision.permitted == doctest::Approx(100.0));
	unit.Request(physics::EtcsRequest::maxSpeed, 140);
	run(1.0, 0.0);
	CHECK_FALSE(unit.Display().trainDataValid);
	CHECK(unit.Display().supervision.permitted == doctest::Approx(100.0));
}

TEST_CASE("etcs: the start of a mission in level 1, the full supervision and the trip") {
	auto unit{onboard()};
	Run run{unit};
	run(1.0, 0.0);
	CHECK(unit.Mode() == physics::EtcsMode::noPower); // the power up test
	run(8.0, 0.0);
	REQUIRE(unit.Mode() == physics::EtcsMode::standBy);
	CHECK(unit.Display().start == physics::EtcsStartStep::driverId);
	CHECK(unit.Display().brakeTest == physics::EtcsBrakeTest::due);
	unit.Request(physics::EtcsRequest::driverId, 1234);
	unit.Request(physics::EtcsRequest::level, 1);
	// the train data, then the train running number (SUBSET-026 5.4.3.2 S12, S13)
	CHECK(unit.Display().start == physics::EtcsStartStep::trainData);
	unit.Request(physics::EtcsRequest::brakeRegime, 1);
	unit.Request(physics::EtcsRequest::brakePercentage, 120);
	unit.Request(physics::EtcsRequest::trainLength, 300);
	unit.Request(physics::EtcsRequest::maxSpeed, 160);
	unit.Request(physics::EtcsRequest::confirmTrainData, 0);
	REQUIRE(unit.Display().start == physics::EtcsStartStep::trainRunningNumber);
	unit.Request(physics::EtcsRequest::trainRunningNumber, 12345);
	REQUIRE(unit.Display().start == physics::EtcsStartStep::start);
	passBrakeTest(unit, run);
	unit.Request(physics::EtcsRequest::start, 0);
	CHECK(unit.Display().acknowledgement == physics::EtcsAcknowledgement::staffResponsible);
	unit.Request(physics::EtcsRequest::acknowledge, 0);
	REQUIRE(unit.Mode() == physics::EtcsMode::staffResponsible);
	CHECK_FALSE(unit.NationalSystemActive());
	// above the speed of the staff responsible mode the brakes
	run(1.0, 60.0);
	CHECK(run.last.emergencyBrake);
	run(1.0, 0.0);
	// a balise group of a signal gives the authority: full supervision
	run(1.0, 30.0);
	REQUIRE(unit.Read(balise(800.0, 120.0)));
	CHECK(unit.Mode() == physics::EtcsMode::fullSupervision);
	run(5.0, 30.0);
	CHECK_FALSE(run.last.serviceBrake);
	CHECK(unit.Display().supervision.targetDistance > 700.0);
	// past the end of the authority: the trip, the emergency brake till the train stands, then the acknowledgement
	run(100.0, 30.0);
	REQUIRE(unit.Mode() == physics::EtcsMode::trip);
	CHECK(run.last.emergencyBrake);
	run(1.0, 0.0);
	CHECK(unit.Display().acknowledgement == physics::EtcsAcknowledgement::trip);
	unit.Request(physics::EtcsRequest::acknowledge, 0);
	CHECK(unit.Mode() == physics::EtcsMode::postTrip);
	run(1.0, 0.0);
	CHECK_FALSE(run.last.emergencyBrake);
	// Start offers the staff responsible mode (4.4.14.1.6)
	unit.Request(physics::EtcsRequest::start, 0);
	CHECK(unit.Display().acknowledgement == physics::EtcsAcknowledgement::staffResponsible);
	// the override takes it on in the staff responsible mode, past a signal at stop
	unit.Request(physics::EtcsRequest::overrideEndOfAuthority, 0);
	CHECK(unit.Mode() == physics::EtcsMode::staffResponsible);
	CHECK(unit.Display().overrideActive);
	physics::EtcsMessage stop;
	stop.stopIfInStaffResponsible = true;
	physics::AtpTelegram atStop;
	atStop.system = physics::AtpSystem::etcs;
	atStop.etcs = stop;
	unit.Read(atStop);
	CHECK(unit.Mode() == physics::EtcsMode::staffResponsible);
}

TEST_CASE("etcs: the national system SHP and the transitions to it and back to level 1") {
	auto unit{onboard()};
	unit.StartForTest(physics::EtcsLevel::ntc, passengerTrain());
	REQUIRE(unit.Mode() == physics::EtcsMode::nationalSystem);
	CHECK(unit.NationalSystemActive());
	Run run{unit};
	// a level transition order to level 1, 300 m on: acknowledged out of SHP
	physics::EtcsMessage order;
	order.levelTransition = physics::EtcsLevelTransition{physics::EtcsLevel::level1, 300.0, {}};
	order.authority = physics::EtcsMovementAuthority{2000.0, 0.0, 15.0};
	order.speedProfile.push_back({0.0, 100.0});
	physics::AtpTelegram telegram;
	telegram.system = physics::AtpSystem::etcs;
	telegram.etcs = order;
	REQUIRE(unit.Read(telegram));
	CHECK(unit.Display().announcedLevel == physics::EtcsLevel::level1);
	// out of the national system to level 1 not acknowledged (SUBSET-026 5.10.4.1)
	CHECK(unit.Display().acknowledgement == physics::EtcsAcknowledgement::none);
	run(15.0, 80.0);
	REQUIRE(unit.Level() == physics::EtcsLevel::level1);
	CHECK(unit.Mode() == physics::EtcsMode::fullSupervision); // the authority of level 1 read before the border
	// and back to SHP, not acknowledged: the service brake 5 s after the border
	order.levelTransition = physics::EtcsLevelTransition{physics::EtcsLevel::ntc, 30.0, {}};
	order.authority.reset();
	telegram.etcs = order;
	unit.Read(telegram);
	run(5.0, 30.0);
	REQUIRE(unit.Mode() == physics::EtcsMode::nationalSystem);
	run(6.0, 30.0);
	CHECK(run.last.serviceBrake);
	unit.Request(physics::EtcsRequest::acknowledge, 0);
	run(0.5, 30.0);
	CHECK_FALSE(run.last.serviceBrake);
}

TEST_CASE("etcs: the speed profile of the planning, in steps down to the end of the authority") {
	auto unit{onboard()};
	unit.StartForTest(physics::EtcsLevel::level1, passengerTrain());
	Run run{unit};
	run(1.0, 0.0);
	auto telegram{balise(3000.0, 120.0)};
	telegram.etcs->speedProfile.push_back({1000.0, 100.0});
	telegram.etcs->speedProfile.push_back({2000.0, 40.0});
	REQUIRE(unit.Read(telegram));
	auto const speeds{unit.Display().speeds};
	REQUIRE(speeds.size() == 4);
	CHECK(speeds[0].speed == doctest::Approx(120.0));
	CHECK(speeds[1].start == doctest::Approx(1000.0));
	CHECK(speeds[1].speed == doctest::Approx(100.0));
	CHECK(speeds[2].start == doctest::Approx(2000.0));
	CHECK(speeds[2].speed == doctest::Approx(40.0));
	CHECK(speeds[3].start == doctest::Approx(3000.0)); // the end of the authority
	CHECK(speeds[3].speed == 0.0);
}

TEST_CASE("etcs: the test of the emergency brake, its two valves venting the pipe") {
	auto unit{onboard()};
	Run run{unit};
	run(9.0, 0.0);
	REQUIRE(unit.Mode() == physics::EtcsMode::standBy);
	unit.Request(physics::EtcsRequest::brakeTest, 0);
	run(0.5, 0.0);
	CHECK(run.last.emergencyBrake);
	run.brakePipe = 2.0; // vented
	run(0.5, 0.0);
	CHECK_FALSE(run.last.emergencyBrake);
	run.brakePipe = 5.0; // charged again by the driver
	run(0.5, 0.0);
	CHECK(run.last.emergencyBrake); // the second valve
	run.brakePipe = 2.0;
	run(0.5, 0.0);
	run.brakePipe = 5.0;
	run(3.0, 0.0);
	CHECK(unit.Display().brakeTest == physics::EtcsBrakeTest::passed);
	// moving, it's aborted
	unit.Request(physics::EtcsRequest::brakeTest, 0);
	run(0.5, 5.0);
	CHECK(unit.Display().brakeTest == physics::EtcsBrakeTest::aborted);
}

TEST_CASE("etcs: no Start of a mission before the test of the emergency brake passed") {
	auto unit{onboard()};
	Run run{unit};
	run(9.0, 0.0);
	enterMissionData(unit);
	unit.Request(physics::EtcsRequest::start, 0);
	CHECK(unit.Display().start == physics::EtcsStartStep::start);
	CHECK(unit.Mode() == physics::EtcsMode::standBy);
	CHECK(unit.Display().acknowledgement == physics::EtcsAcknowledgement::none);
	passBrakeTest(unit, run);
	unit.Request(physics::EtcsRequest::start, 0);
	CHECK(unit.Display().start == physics::EtcsStartStep::running);
	CHECK(unit.Display().acknowledgement == physics::EtcsAcknowledgement::staffResponsible);
}

TEST_CASE("etcs: standing by, a train moved over D_NVROLL gets the emergency brake till acknowledged at a standstill (3.14.2)") {
	auto unit{onboard()};
	Run run{unit};
	run(9.0, 0.0);
	REQUIRE(unit.Mode() == physics::EtcsMode::standBy);
	// within D_NVROLL nothing
	run(1.0, 5.0);
	CHECK_FALSE(run.last.emergencyBrake);
	run(1.0, 5.0);
	CHECK(run.last.emergencyBrake);
	CHECK(run.last.tractionCutOff);
	run(1.0, 0.0);
	CHECK(run.last.emergencyBrake);
	REQUIRE(unit.Display().acknowledgement == physics::EtcsAcknowledgement::runaway);
	unit.Request(physics::EtcsRequest::acknowledge, 0);
	run(0.5, 0.0);
	CHECK_FALSE(run.last.emergencyBrake);
	// backwards as well
	run(2.0, -5.0);
	CHECK(run.last.emergencyBrake);
}

TEST_CASE("etcs: standing by, a unit no person drives isn't held: the AI drives it, or it's the far cab of the train") {
	auto unit{onboard()};
	Run run{unit};
	run.personDriving = false;
	run(9.0, 0.0);
	REQUIRE(unit.Mode() == physics::EtcsMode::standBy);
	run(10.0, 40.0);
	CHECK_FALSE(run.last.emergencyBrake);
}

TEST_CASE("etcs: the brake test in a started mission, and its pipe not charged again") {
	auto unit{onboard()};
	unit.StartForTest(physics::EtcsLevel::level1, passengerTrain());
	REQUIRE(unit.Mode() == physics::EtcsMode::staffResponsible);
	Run run{unit};
	// moving it's refused
	run(0.5, 10.0);
	unit.Request(physics::EtcsRequest::brakeTest, 0);
	run(0.5, 10.0);
	CHECK_FALSE(run.last.emergencyBrake);
	// standing in the staff responsible mode it runs
	run(0.5, 0.0);
	unit.Request(physics::EtcsRequest::brakeTest, 0);
	run(0.5, 0.0);
	CHECK(run.last.emergencyBrake);
	run.brakePipe = 2.0;
	run(0.5, 0.0);
	CHECK_FALSE(run.last.emergencyBrake);
	// the driver doesn't charge the pipe: no second application on an empty pipe, the test stops
	run(125.0, 0.0, 0.5);
	CHECK_FALSE(run.last.emergencyBrake);
	CHECK(unit.Display().brakeTest == physics::EtcsBrakeTest::aborted);
}

TEST_CASE("etcs: a vehicle with the ETCS leaves SHP out while the ETCS supervises it") {
	vehicle eu07{definition::fiz("4e_v1/4e").set("Security", "AtpSystems", "SHP,ETCSL1,ETCSL2")};
	REQUIRE(eu07->atp.EtcsEquipped());
	REQUIRE(eu07->atp.Has(physics::AtpSystem::etcs));
	CHECK(eu07->atp.Has(physics::AtpSystem::shp));
	// the ETCS standing by leaves the train to SHP
	CHECK(eu07->atp.ShpActive());
	physics::AtpTelegram shp;
	shp.system = physics::AtpSystem::shp;
	CHECK(eu07->atp.Read(shp));
	CHECK(eu07->atp.TakeCabSignal());
	// in level 1 a resonator is passed by
	eu07->atp.EtcsStartForTest(physics::EtcsLevel::level1, passengerTrain());
	CHECK(eu07->atp.Etcs().Mode() == physics::EtcsMode::staffResponsible);
	CHECK_FALSE(eu07->atp.ShpActive());
	eu07->atp.Read(shp);
	CHECK_FALSE(eu07->atp.TakeCabSignal());
	// a vehicle without the key has no ETCS
	vehicle plain{definition::fiz("4e_v1/4e")};
	CHECK_FALSE(plain->atp.EtcsEquipped());
	CHECK(plain->atp.ShpActive());
}

TEST_CASE("etcs: over the permitted speed the overspeed, the warning, the service brake, the emergency brake (A.3.1, table 5)") {
	auto unit{onboard()};
	unit.StartForTest(physics::EtcsLevel::level1, passengerTrain());
	Run run{unit};
	run(1.0, 0.0);
	REQUIRE(unit.Read(balise(3000.0, 100.0)));
	// 100 km/h: the warning 4 km/h over, the service brake 5.5 km/h over, the emergency brake 7.5 km/h over
	run(1.0, 103.0);
	CHECK(unit.Supervision().status == physics::EtcsSupervisionStatus::overspeed);
	CHECK_FALSE(run.last.tractionCutOff);
	run(1.0, 105.0);
	CHECK(unit.Supervision().status == physics::EtcsSupervisionStatus::warning);
	CHECK_FALSE(run.last.serviceBrake);
	CHECK_FALSE(run.last.tractionCutOff);
	// the warning lasts till the speed is back at the permitted one
	run(1.0, 102.0);
	CHECK(unit.Supervision().status == physics::EtcsSupervisionStatus::warning);
	run(1.0, 100.0);
	CHECK(unit.Supervision().status == physics::EtcsSupervisionStatus::normal);
	run(1.0, 106.0);
	CHECK(run.last.serviceBrake);
	CHECK_FALSE(run.last.emergencyBrake);
	CHECK(run.last.tractionCutOff);
	CHECK(unit.Supervision().status == physics::EtcsSupervisionStatus::intervention);
	// the service brake till the speed is back at the permitted one, the intervention as long
	run(1.0, 101.0);
	CHECK(run.last.serviceBrake);
	CHECK(unit.Supervision().status == physics::EtcsSupervisionStatus::intervention);
	run(1.0, 99.0);
	CHECK_FALSE(run.last.serviceBrake);
	CHECK(unit.Supervision().status == physics::EtcsSupervisionStatus::normal);
	run(1.0, 108.0);
	CHECK(run.last.emergencyBrake);
}

TEST_CASE("etcs: of the levels of a transition order the train takes the first one it is fitted for (packet 41)") {
	// level 2, else level 1, else SHP
	physics::EtcsLevelTransition order{physics::EtcsLevel::level2, 300.0, "7"};
	order.alternatives = {physics::EtcsLevel::level1, physics::EtcsLevel::ntc};
	auto const announced = [&order](bool const Level1, bool const Level2) {
		auto unit{onboard()};
		unit.config.level1 = Level1;
		unit.config.level2 = Level2;
		unit.StartForTest(physics::EtcsLevel::ntc, passengerTrain());
		physics::EtcsMessage message;
		message.levelTransition = order;
		physics::AtpTelegram telegram;
		telegram.system = physics::AtpSystem::etcs;
		telegram.etcs = message;
		unit.Read(telegram);
		return unit.Display().announcedLevel;
	};
	CHECK(announced(true, true) == physics::EtcsLevel::level2);
	CHECK(announced(true, false) == physics::EtcsLevel::level1);
	// a train of SHP only stays in it: no transition to the level it is in
	CHECK(announced(false, false) == physics::EtcsLevel::unknown);
}
