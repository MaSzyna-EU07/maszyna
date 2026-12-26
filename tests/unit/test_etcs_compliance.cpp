#include "stdafx.h"
#include "doctest.h"
#include "vehicle.h"

#include "physics/etcs/etcscurves.h"
#include "physics/etcs/etcsonboard.h"
#include "physics/vehicle.h"
#include "vehicle/etcstrackside.h"
#include "world/EtcsBalise.h"
#include "world/TrackPointDefinition.h"
#include "steps.h"

#include <algorithm>
#include <string>

// the ETCS as UNISIG SUBSET-026, the DMI of ERA_ERTMS_015560 and the instructions of the PKP PLK (Ir-1a, Ir-1b, Ie-4, Ie-30)
// have it: the track side of a signal at stop and of one which lets the train on, the post trip, the staff responsible mode, the
// level 2 authority asked for by Start, the protection against a movement back, the acknowledgements in order, the texts of the
// track, limited supervision, the temporary restrictions by their numbers

using test::definition;
using test::vehicle;

namespace {

physics::EtcsTrainData passengerTrain() {
	physics::EtcsTrainData train;
	train.category = physics::EtcsTrainCategory::passenger2;
	train.length = 300.0;
	train.brakePercentage = 100.0;
	train.maxSpeed = 160.0;
	return train;
}

physics::EtcsOnboard onboard() {
	physics::EtcsOnboard unit;
	unit.config.level1 = true;
	unit.config.level2 = true;
	unit.config.nationalSystem = true;
	unit.config.maxSpeed = 160.0;
	return unit;
}

// the onboard unit run for Seconds at Speed [km/h], the head moving on; a negative speed backwards
struct Run {
	physics::EtcsOnboard &unit;
	physics::AtpDemand last;
	double brakePipe{5.0};

	void operator()(double const Seconds, double const Speed, double const Step = 0.1) {
		auto const steps{test::StepsOf(Seconds, Step)};
		for (int step = 0; step < steps; ++step) {
			physics::AtpInputs inputs;
			inputs.velocity = std::abs(Speed);
			inputs.powered = true;
			inputs.cab = 1;
			inputs.moved = Speed / 3.6 * Step;
			inputs.brakePipe = brakePipe;
			last = unit.Update(inputs, Step);
		}
	}
};

physics::AtpTelegram telegramOf(physics::EtcsMessage const &Message) {
	physics::AtpTelegram telegram;
	telegram.system = physics::AtpSystem::etcs;
	telegram.etcs = Message;
	return telegram;
}

// a balise group of level 1 at a signal: the authority Length ahead, the line speed Speed up to it
physics::AtpTelegram balise(double const Length, double const Speed) {
	physics::EtcsMessage message;
	message.authority = physics::EtcsMovementAuthority{Length, 0.0, 15.0};
	message.speedProfile.push_back({0.0, Speed});
	return telegramOf(message);
}

using Kind = etcstrackside::RouteEvent::Kind;

// a route of 3000 m at 120 km/h with signals at the places given, SetVelocity Value1 Value2
etcstrackside::RouteFacts route(std::vector<etcstrackside::RouteEvent> const &Signals) {
	etcstrackside::RouteFacts facts;
	facts.trackSpeeds.push_back({0.0, 120.0});
	facts.events = Signals;
	facts.length = 3000.0;
	return facts;
}

bool says(physics::EtcsOnboard const &Unit, std::string const &Code) {
	auto const messages{Unit.Display().messages};
	return std::ranges::any_of(messages, [&Code](physics::EtcsTextMessage const &Message) { return Message.code == Code; });
}

} // namespace

TEST_CASE("etcs track side: a group at its signal at stop sends the authority ending at the signal and stop if in staff responsible") {
	using enum etcstrackside::RouteEvent::Kind;
	etcstrackside::RouteRequest request;
	request.group = true;
	auto const message{etcstrackside::RouteMessage(route({{10.0, signal, 0.0, 0.0}, {1500.0, signal, -1.0, -1.0}}), request)};
	REQUIRE(message.authority.has_value());
	CHECK(message.authority->endOfAuthority == doctest::Approx(10.0));
	CHECK(message.authority->dangerPoint == doctest::Approx(request.overlap));
	CHECK(message.stopIfInStaffResponsible);
	// the antenna farther behind the head than the signal is ahead of it: the end behind the head, not moved up to it
	request.ahead = 15.0;
	auto const behind{etcstrackside::RouteMessage(route({{10.0, signal, 0.0, 0.0}}), request)};
	REQUIRE(behind.authority.has_value());
	CHECK(behind.authority->endOfAuthority == doctest::Approx(-5.0));
	request.ahead = 0.0;
	// a group before its signal, the infill of it: the authority to the signal at stop, with its overlap
	request.group = false;
	auto const infill{etcstrackside::RouteMessage(route({{700.0, signal, 0.0, 0.0}}), request)};
	REQUIRE(infill.authority.has_value());
	CHECK(infill.authority->endOfAuthority == doctest::Approx(700.0));
	CHECK(infill.authority->dangerPoint == doctest::Approx(request.overlap));
	CHECK_FALSE(infill.stopIfInStaffResponsible);
}

TEST_CASE("etcs: an authority past a signal from an infill group, the signal back at stop: its group trips the train (3.13.10.2.7)") {
	auto unit{onboard()};
	unit.config.antenna = 5.0;
	unit.StartForTest(physics::EtcsLevel::level1, passengerTrain());
	Run run{unit};
	run(1.0, 0.0);
	// the infill group while the signal showed proceed: the authority on past it
	REQUIRE(unit.Read(balise(2000.0, 100.0)));
	REQUIRE(unit.Mode() == physics::EtcsMode::fullSupervision);
	run(5.0, 60.0);
	// the signal went back to stop; its group, 3.5 m before it, read by the antenna 5 m behind the head
	etcstrackside::RouteRequest request;
	request.group = true;
	request.ahead = unit.config.antenna;
	auto const atSignal{etcstrackside::RouteMessage(route({{3.5, Kind::signal, 0.0, 0.0}, {1500.0, Kind::signal, -1.0, -1.0}}), request)};
	REQUIRE(unit.Read(telegramOf(atSignal)));
	CHECK(unit.Mode() == physics::EtcsMode::fullSupervision);
	// the antenna past the signal: the trip
	run(1.0, 60.0);
	CHECK(unit.Mode() == physics::EtcsMode::trip);
	CHECK(run.last.emergencyBrake);
	CHECK(says(unit, "trip_end_of_authority"));
}

TEST_CASE("etcs track side: a signal showing shunting allowed (Ms2) ends the authority of a train, a shunting disc at stop doesn't") {
	using enum TCommandType;
	// the commands of the memory cells as the route takes them
	auto const ms2{etcstrackside::RouteEventOf(cm_ShuntVelocity, 25.0, 0.0, 600.0)};
	REQUIRE(ms2.has_value());
	CHECK(ms2->kind == Kind::signal);
	CHECK(ms2->AtStop());
	CHECK_FALSE(ms2->LetsOn());
	CHECK(ms2->at == doctest::Approx(600.0));
	// a shunting disc at stop (Ms1) binds the shunting only
	auto const ms1{etcstrackside::RouteEventOf(cm_ShuntVelocity, 0.0, 0.0, 300.0)};
	REQUIRE(ms1.has_value());
	CHECK(ms1->kind == Kind::shuntingStop);
	CHECK_FALSE(ms1->AtStop());
	auto const proceed{etcstrackside::RouteEventOf(cm_SetVelocity, -1.0, 100.0, 300.0)};
	REQUIRE(proceed.has_value());
	CHECK(proceed->kind == Kind::signal);
	CHECK_FALSE(proceed->AtStop());
	auto const section{etcstrackside::RouteEventOf(cm_SectionVelocity, 60.0, 0.0, 100.0)};
	REQUIRE(section.has_value());
	CHECK(section->kind == Kind::speed);
	CHECK_FALSE(etcstrackside::RouteEventOf(cm_PassengerStopPoint, 0.0, 0.0, 100.0).has_value());
	// the authority of the signal before ends at the one showing Ms2, with the overlap behind it
	etcstrackside::RouteRequest request;
	auto const message{etcstrackside::RouteMessage(route({{10.0, Kind::signal, -1.0, -1.0}, *ms1, *ms2}), request)};
	REQUIRE(message.authority.has_value());
	CHECK(message.authority->endOfAuthority == doctest::Approx(600.0));
	CHECK(message.authority->dangerPoint == doctest::Approx(request.overlap));
}

TEST_CASE("etcs track side: the aspect of the signal of a group for a shunting movement (packet 132)") {
	using enum TCommandType;
	auto const at = [](TCommandType const Command, double const Value1, double const At) { return *etcstrackside::RouteEventOf(Command, Value1, 0.0, At); };
	auto const stopFor = [](std::vector<etcstrackside::RouteEvent> const &Events) { return etcstrackside::OwnShuntingStop(route(Events)); };
	// a shunting disc at stop, a signal at stop: stop; a signal showing Ms2, a disc showing it, a signal showing proceed: go
	CHECK(stopFor({at(cm_ShuntVelocity, 0.0, 8.0)}) == std::optional<bool>{true});
	CHECK(stopFor({at(cm_SetVelocity, 0.0, 8.0)}) == std::optional<bool>{true});
	CHECK(stopFor({at(cm_ShuntVelocity, 25.0, 8.0)}) == std::optional<bool>{false});
	CHECK(stopFor({at(cm_SetVelocity, -1.0, 8.0)}) == std::optional<bool>{false});
	// no signal near the group: nothing told
	CHECK_FALSE(stopFor({at(cm_ShuntVelocity, 0.0, 400.0)}).has_value());
	// the first one near the group counts
	CHECK(stopFor({at(cm_ShuntVelocity, 25.0, 5.0), at(cm_SetVelocity, 0.0, 60.0)}) == std::optional<bool>{false});
}

TEST_CASE("etcs track side: the group of a crossing warning disc tells the crossing as the disc shows (Ir-1a 3.7, Ir-1b 2.6)") {
	using enum TCommandType;
	// the cell of the disc (pkp/semafory/tsosp.inc): PointVelocity v d, v at the crossing d m beyond the disc, -1 for none
	auto const osp1{etcstrackside::RouteEventOf(cm_PointVelocity, 20.0, 480.0, 30.0)};
	REQUIRE(osp1.has_value());
	CHECK(osp1->kind == Kind::crossingDisc);
	CHECK_FALSE(osp1->AtStop());
	// it doesn't end the authority
	etcstrackside::RouteRequest request;
	auto const message{etcstrackside::RouteMessage(route({{10.0, Kind::signal, -1.0, -1.0}, *osp1}), request)};
	REQUIRE(message.authority.has_value());
	CHECK(message.authority->endOfAuthority == doctest::Approx(3000.0));
	// Osp1 or dark: the crossing not protected, 20 km/h, where the cell says it is
	auto const unprotected{etcstrackside::OwnCrossingDisc(route({*osp1}), 7)};
	REQUIRE(unprotected.has_value());
	CHECK(unprotected->id == 7);
	CHECK_FALSE(unprotected->isProtected);
	CHECK(unprotected->start == doctest::Approx(510.0));
	CHECK(unprotected->speed == doctest::Approx(20.0));
	CHECK(unprotected->stopArea < 0.0);
	// Osp2: protected
	auto const osp2{*etcstrackside::RouteEventOf(cm_PointVelocity, -1.0, 480.0, 30.0)};
	auto const protectedOne{etcstrackside::OwnCrossingDisc(route({osp2}), 7)};
	REQUIRE(protectedOne.has_value());
	CHECK(protectedOne->isProtected);
	// a disc farther than the signal of a group may be: none
	auto const distant{*etcstrackside::RouteEventOf(cm_PointVelocity, 20.0, 480.0, 400.0)};
	CHECK_FALSE(etcstrackside::OwnCrossingDisc(route({distant}), 7).has_value());
	// the older template (tsosp.inc of the scenery folder): SetProximityVelocity d v, the distance first
	auto const older{etcstrackside::RouteEventOf(cm_SetProximityVelocity, 500.0, 20.0, 30.0)};
	REQUIRE(older.has_value());
	CHECK(older->kind == Kind::crossingDisc);
	auto const olderCrossing{etcstrackside::OwnCrossingDisc(route({*older}), 7)};
	REQUIRE(olderCrossing.has_value());
	CHECK(olderCrossing->start == doctest::Approx(530.0));
	CHECK(olderCrossing->speed == doctest::Approx(20.0));
	// a crossing with a signal at stop (SetProximityVelocity d 0): the train stops before it, then passes at 20 km/h
	auto const stopping{etcstrackside::OwnCrossingDisc(route({*etcstrackside::RouteEventOf(cm_SetProximityVelocity, 500.0, 0.0, 30.0)}), 7)};
	REQUIRE(stopping.has_value());
	CHECK_FALSE(stopping->isProtected);
	CHECK(stopping->stopArea >= 0.0);
	CHECK(stopping->speed == doctest::Approx(physics::etcsvalues::releaseSpeed));
}

TEST_CASE("etcs: the balise group data of a crossing warning disc, read and written") {
	TrackPointDefinition point;
	point.system = physics::AtpSystem::etcs;
	CHECK_FALSE(ReadEtcsBalise(point).crossingDisc);
	point.data = {{"crossing", "disc"}};
	auto const content{ReadEtcsBalise(point)};
	CHECK(content.crossingDisc);
	TrackPointDefinition written;
	written.system = physics::AtpSystem::etcs;
	WriteEtcsBalise(content, written);
	CHECK(ReadEtcsBalise(written).crossingDisc);
	// the place of the crossing where the cell of the disc doesn't tell it (top.inc: always 500 m)
	CHECK(content.crossingStart < 0.0);
	point.data = {{"crossing", "disc:1900:60"}};
	auto const placed{ReadEtcsBalise(point)};
	CHECK(placed.crossingDisc);
	CHECK(placed.crossingStart == doctest::Approx(1900.0));
	CHECK(placed.crossingLength == doctest::Approx(60.0));
	TrackPointDefinition again;
	again.system = physics::AtpSystem::etcs;
	WriteEtcsBalise(placed, again);
	CHECK(ReadEtcsBalise(again).crossingStart == doctest::Approx(1900.0));
	CHECK(ReadEtcsBalise(again).crossingLength == doctest::Approx(60.0));
}

TEST_CASE("etcs: in shunting a balise group telling stop if in shunting trips the train (4.4.8.1.1 c)") {
	auto unit{onboard()};
	Run run{unit};
	run(9.0, 0.0);
	// shunting selected at a standstill, before any mission
	unit.Request(physics::EtcsRequest::shunting, 1);
	REQUIRE(unit.Mode() == physics::EtcsMode::shunting);
	run(1.0, 10.0);
	physics::EtcsMessage go;
	CHECK(unit.Read(telegramOf(go)));
	CHECK(unit.Mode() == physics::EtcsMode::shunting);
	physics::EtcsMessage stop;
	stop.stopIfInShunting = true;
	CHECK(unit.Read(telegramOf(stop)));
	CHECK(unit.Mode() == physics::EtcsMode::trip);
	run(0.5, 10.0);
	CHECK(run.last.emergencyBrake);
	CHECK(says(unit, "trip_stop_in_shunting"));
	// a train in full supervision passes it
	auto other{onboard()};
	other.StartForTest(physics::EtcsLevel::level1, passengerTrain());
	Run running{other};
	running(1.0, 30.0);
	REQUIRE(other.Read(balise(2000.0, 100.0)));
	REQUIRE(other.Mode() == physics::EtcsMode::fullSupervision);
	other.Read(telegramOf(stop));
	CHECK(other.Mode() == physics::EtcsMode::fullSupervision);
}

TEST_CASE("etcs: the balise group data of the aspect for shunting, read and written") {
	TrackPointDefinition point;
	point.system = physics::AtpSystem::etcs;
	CHECK(ReadEtcsBalise(point).shunting == EtcsBaliseShunting::none);
	point.data = {{"shunting", "signal"}};
	CHECK(ReadEtcsBalise(point).shunting == EtcsBaliseShunting::signal);
	point.data = {{"shunting", "stop"}};
	auto const content{ReadEtcsBalise(point)};
	CHECK(content.shunting == EtcsBaliseShunting::stop);
	TrackPointDefinition written;
	written.system = physics::AtpSystem::etcs;
	WriteEtcsBalise(content, written);
	CHECK(ReadEtcsBalise(written).shunting == EtcsBaliseShunting::stop);
}

TEST_CASE("etcs track side: a signal at stop which lets the train on gives on sight to the next signal (Ir-1a 7.3, 7.7)") {
	using enum etcstrackside::RouteEvent::Kind;
	etcstrackside::RouteRequest request;
	request.group = true;
	// the group of an automatic block signal at stop, SetVelocity 0 20: the authority on to the next signal, on sight from here
	auto const own{etcstrackside::RouteMessage(route({{10.0, signal, 0.0, 20.0}, {1200.0, signal, 0.0, 0.0}}), request)};
	REQUIRE(own.authority.has_value());
	CHECK(own.authority->endOfAuthority == doctest::Approx(1200.0));
	CHECK_FALSE(own.stopIfInStaffResponsible);
	REQUIRE(own.modeAreas.size() == 1);
	CHECK(own.modeAreas[0].mode == physics::EtcsMode::onSight);
	CHECK(own.modeAreas[0].start == doctest::Approx(0.0));
	CHECK(own.modeAreas[0].length == doctest::Approx(1200.0));
	CHECK(own.modeAreas[0].speed == doctest::Approx(20.0));
	// the group of the signal before it: the authority ends at it, the train stops there
	request.group = false;
	auto const before{etcstrackside::RouteMessage(route({{900.0, signal, 0.0, 20.0}, {2000.0, signal, 0.0, 0.0}}), request)};
	CHECK(before.authority->endOfAuthority == doctest::Approx(900.0));
	CHECK(before.modeAreas.empty());
	// the radio block centre gives the authority past it, on sight from it to the next signal
	request.radio = true;
	auto const radio{etcstrackside::RouteMessage(route({{900.0, signal, 0.0, -1.0}, {2000.0, signal, 0.0, 0.0}}), request)};
	CHECK(radio.authority->endOfAuthority == doctest::Approx(2000.0));
	REQUIRE(radio.modeAreas.size() == 1);
	CHECK(radio.modeAreas[0].start == doctest::Approx(900.0));
	CHECK(radio.modeAreas[0].length == doctest::Approx(1100.0));
	CHECK(radio.modeAreas[0].speed == doctest::Approx(physics::etcsvalues::onSightSpeed));
}

TEST_CASE("etcs: the override past a signal at stop runs on in staff responsible, the authority of its group isn't taken") {
	auto unit{onboard()};
	unit.StartForTest(physics::EtcsLevel::level1, passengerTrain());
	Run run{unit};
	run(1.0, 0.0);
	unit.Request(physics::EtcsRequest::overrideEndOfAuthority, 0);
	REQUIRE(unit.Display().overrideActive);
	etcstrackside::RouteRequest request;
	request.group = true;
	run(1.0, 20.0);
	auto const atSignal{etcstrackside::RouteMessage(route({{10.0, Kind::signal, 0.0, 0.0}}), request)};
	CHECK(unit.Read(telegramOf(atSignal)));
	CHECK(unit.Mode() == physics::EtcsMode::staffResponsible);
	// past the 200 m of the override the train runs on in staff responsible, nothing brakes it
	run(50.0, 20.0);
	CHECK_FALSE(unit.Display().overrideActive);
	CHECK(unit.Mode() == physics::EtcsMode::staffResponsible);
	CHECK_FALSE(run.last.emergencyBrake);
	CHECK_FALSE(run.last.serviceBrake);
}

TEST_CASE("etcs: the post trip lets the train neither back past D_NVPOTRP, 0 m of the PKP PLK, nor forward (4.4.14)") {
	auto unit{onboard()};
	unit.StartForTest(physics::EtcsLevel::level1, passengerTrain());
	Run run{unit};
	run(1.0, 0.0);
	REQUIRE(unit.Read(balise(100.0, 60.0)));
	run(30.0, 20.0);
	REQUIRE(unit.Mode() == physics::EtcsMode::trip);
	run(1.0, 0.0);
	unit.Request(physics::EtcsRequest::acknowledge, 0);
	REQUIRE(unit.Mode() == physics::EtcsMode::postTrip);
	CHECK(says(unit, "trip_end_of_authority")); // the reason told in the post trip
	// back: the service brake while it goes on back
	run(1.0, -5.0);
	CHECK(run.last.serviceBrake);
	CHECK_FALSE(run.last.emergencyBrake);
	run(1.0, 0.0);
	CHECK_FALSE(run.last.serviceBrake);
	// forward over D_NVROLL: the emergency brake, released at a standstill by the acknowledgement
	run(2.0, 10.0);
	CHECK(run.last.emergencyBrake);
	run(1.0, 0.0);
	CHECK(run.last.emergencyBrake);
	CHECK(unit.Display().acknowledgement == physics::EtcsAcknowledgement::runaway);
	unit.Request(physics::EtcsRequest::acknowledge, 0);
	run(0.5, 0.0);
	CHECK_FALSE(run.last.emergencyBrake);
	// Start in level 1: staff responsible, the reason of the trip goes with the post trip
	unit.Request(physics::EtcsRequest::start, 0);
	REQUIRE(unit.Display().acknowledgement == physics::EtcsAcknowledgement::staffResponsible);
	unit.Request(physics::EtcsRequest::acknowledge, 0);
	CHECK(unit.Mode() == physics::EtcsMode::staffResponsible);
	CHECK_FALSE(says(unit, "trip_end_of_authority"));
}

TEST_CASE("etcs: in level 1 the train trips once its antenna, not its head, is past the end of the authority (3.13.10.2.7)") {
	auto unit{onboard()};
	unit.config.antenna = 9.0;
	unit.StartForTest(physics::EtcsLevel::level1, passengerTrain());
	Run run{unit};
	run(1.0, 0.0);
	REQUIRE(unit.Read(balise(100.0, 60.0)));
	// at 10 km/h, below the release speed: the head 105 m on, 5 m past the end, the antenna 4 m before it
	run(37.8, 10.0);
	CHECK(unit.Mode() != physics::EtcsMode::trip);
	// the antenna past the end by more than the tolerance
	run(5.0, 10.0);
	CHECK(unit.Mode() == physics::EtcsMode::trip);
}

TEST_CASE("etcs: a movement back in full supervision over D_NVROLL: the emergency brake till acknowledged (3.14.3)") {
	auto unit{onboard()};
	unit.StartForTest(physics::EtcsLevel::level1, passengerTrain());
	Run run{unit};
	run(1.0, 0.0);
	REQUIRE(unit.Read(balise(2000.0, 100.0)));
	run(5.0, 20.0);
	run(1.0, 0.0);
	run(0.5, -10.0); // 1.4 m back
	CHECK_FALSE(run.last.emergencyBrake);
	run(0.5, -10.0);
	CHECK(run.last.emergencyBrake);
	CHECK(says(unit, "runaway_movement"));
	run(1.0, 0.0);
	unit.Request(physics::EtcsRequest::acknowledge, 0);
	run(0.5, 0.0);
	CHECK_FALSE(run.last.emergencyBrake);
}

TEST_CASE("etcs: the staff responsible mode at the speed and over the distance the driver entered (4.4.11.1.5)") {
	using enum physics::EtcsRequest;
	auto unit{onboard()};
	unit.StartForTest(physics::EtcsLevel::level1, passengerTrain());
	Run run{unit};
	run(1.0, 0.0);
	REQUIRE(unit.Mode() == physics::EtcsMode::staffResponsible);
	// raised at a standstill, as the PKP PLK does it (Ir-1b 16.5)
	unit.Request(staffResponsibleSpeed, 100);
	unit.Request(staffResponsibleDistance, 2000);
	CHECK(unit.Display().staffResponsibleSpeed == doctest::Approx(100.0));
	run(10.0, 80.0);
	CHECK_FALSE(run.last.serviceBrake);
	CHECK_FALSE(run.last.emergencyBrake);
	CHECK(unit.Display().staffResponsibleDistance < 1800.0);
	// not while running, nor over 160 km/h
	unit.Request(staffResponsibleSpeed, 60);
	CHECK(unit.Display().staffResponsibleSpeed == doctest::Approx(100.0));
	// past the end of the distance the trip
	run(240.0, 30.0);
	CHECK(unit.Mode() == physics::EtcsMode::trip);
	CHECK(says(unit, "trip_staff_responsible_distance"));
	// the override starts the staff responsible mode at the national values again
	run(1.0, 0.0);
	unit.Request(acknowledge, 0);
	unit.Request(overrideEndOfAuthority, 0);
	CHECK(unit.Display().staffResponsibleSpeed == doctest::Approx(physics::etcsvalues::overrideSpeed));
	CHECK(unit.Display().staffResponsibleDistance < 0.0);
}

TEST_CASE("etcs: level 2 out of staff responsible in full supervision only once Start asked for the authority (Ir-1b 17.4)") {
	auto unit{onboard()};
	unit.StartForTest(physics::EtcsLevel::level2, passengerTrain());
	Run run{unit};
	run(1.0, 0.0);
	// the start of the mission asked for the authority
	REQUIRE(unit.Mode() == physics::EtcsMode::staffResponsible);
	physics::EtcsMessage authority;
	authority.authority = physics::EtcsMovementAuthority{3000.0, 0.0, 15.0};
	authority.speedProfile.push_back({0.0, 100.0});
	CHECK(unit.Radio(authority));
	REQUIRE(unit.Mode() == physics::EtcsMode::fullSupervision);
	// the override past a signal the dispatcher let the train past: the radio block centre doesn't take it back to it
	unit.Request(physics::EtcsRequest::overrideEndOfAuthority, 0);
	REQUIRE(unit.Mode() == physics::EtcsMode::staffResponsible);
	authority.authority->endOfAuthority = 20.0;
	CHECK(unit.Radio(authority));
	CHECK(unit.Mode() == physics::EtcsMode::staffResponsible);
	authority.authority->endOfAuthority = 3000.0;
	unit.Request(physics::EtcsRequest::start, 0);
	CHECK(unit.Radio(authority));
	CHECK(unit.Mode() == physics::EtcsMode::fullSupervision);
}

TEST_CASE("etcs: no message of the radio block centre reaches a train in a radio hole") {
	auto unit{onboard()};
	unit.StartForTest(physics::EtcsLevel::level2, passengerTrain());
	Run run{unit};
	run(1.0, 0.0);
	REQUIRE(unit.RadioSession());
	physics::EtcsMessage hole;
	physics::EtcsTrackCondition condition;
	condition.kind = physics::EtcsTrackConditionKind::radioHole;
	condition.start = 10.0;
	condition.length = 200.0;
	hole.conditions.push_back(condition);
	REQUIRE(unit.Radio(hole));
	run(2.0, 36.0);
	CHECK_FALSE(unit.RadioSession());
	// the whole train out of it
	run(60.0, 36.0);
	CHECK(unit.RadioSession());
}

TEST_CASE("etcs: a level selected at a standstill in a started mission, its mode acknowledged") {
	auto unit{onboard()};
	unit.StartForTest(physics::EtcsLevel::level1, passengerTrain());
	Run run{unit};
	run(1.0, 0.0);
	unit.Request(physics::EtcsRequest::level, 0);
	CHECK(unit.Level() == physics::EtcsLevel::level0);
	REQUIRE(unit.Display().acknowledgement == physics::EtcsAcknowledgement::unfitted);
	unit.Request(physics::EtcsRequest::acknowledge, 0);
	CHECK(unit.Mode() == physics::EtcsMode::unfitted);
	// level 0 of the PKP PLK: 160 km/h (Ir-1b 7.3), SHP works beside the ETCS (2.24)
	CHECK(unit.NationalSystemActive());
	run(5.0, 150.0);
	CHECK_FALSE(run.last.serviceBrake);
	CHECK_FALSE(run.last.emergencyBrake);
}

TEST_CASE("etcs: a vehicle in level 0 has SHP working") {
	vehicle eu07{definition::fiz("4e_v1/4e").set("Security", "AtpSystems", "SHP,ETCSL1,ETCSL2")};
	eu07->atp.EtcsStartForTest(physics::EtcsLevel::level0, passengerTrain());
	REQUIRE(eu07->atp.Etcs().Mode() == physics::EtcsMode::unfitted);
	CHECK(eu07->atp.ShpActive());
}

TEST_CASE("etcs: the acknowledgements asked for in their order, each with the information sound") {
	auto unit{onboard()};
	unit.StartForTest(physics::EtcsLevel::level1, passengerTrain());
	Run run{unit};
	run(1.0, 0.0);
	auto telegram{balise(3000.0, 100.0)};
	physics::EtcsModeArea area;
	area.mode = physics::EtcsMode::onSight;
	area.start = 5.0;
	area.length = 300.0;
	telegram.etcs->modeAreas.push_back(area);
	telegram.etcs->text.text = "Uwaga";
	telegram.etcs->text.confirm = 1;
	auto const sound{unit.InformationSound()};
	REQUIRE(unit.Read(telegram));
	CHECK(unit.Display().acknowledgement == physics::EtcsAcknowledgement::text);
	run(1.0, 20.0);
	CHECK(unit.Mode() == physics::EtcsMode::onSight);
	CHECK(unit.InformationSound() > sound + 1);
	// the text first, then the mode
	unit.Request(physics::EtcsRequest::acknowledge, 0);
	CHECK(unit.Display().acknowledgement == physics::EtcsAcknowledgement::onSight);
	unit.Request(physics::EtcsRequest::acknowledge, 0);
	CHECK(unit.Display().acknowledgement == physics::EtcsAcknowledgement::none);
}

TEST_CASE("etcs: a text of the track to be acknowledged with the service brake at its end, an auxiliary one gone after 30 s") {
	auto unit{onboard()};
	unit.StartForTest(physics::EtcsLevel::level1, passengerTrain());
	Run run{unit};
	run(1.0, 0.0);
	auto telegram{balise(3000.0, 100.0)};
	telegram.etcs->text = physics::EtcsTrackText{"Roboty", true, 2, 100.0};
	REQUIRE(unit.Read(telegram));
	REQUIRE(unit.Display().acknowledgement == physics::EtcsAcknowledgement::text);
	CHECK(unit.Display().messages.front().acknowledge);
	run(9.0, 36.0);
	CHECK_FALSE(run.last.serviceBrake);
	run(2.0, 36.0);
	CHECK(run.last.serviceBrake);
	unit.Request(physics::EtcsRequest::acknowledge, 0);
	run(0.5, 36.0);
	CHECK_FALSE(run.last.serviceBrake);
	CHECK_FALSE(says(unit, "text:Roboty"));
	// an auxiliary text, no sound, 30 s
	auto const sound{unit.InformationSound()};
	physics::EtcsMessage plain;
	plain.text.text = "Info";
	REQUIRE(unit.Read(telegramOf(plain)));
	CHECK(unit.InformationSound() == sound);
	CHECK(says(unit, "text:Info"));
	run(31.0, 0.0);
	CHECK_FALSE(says(unit, "text:Info"));
}

TEST_CASE("etcs: the modes leave no messages, a system status message goes after 30 s") {
	auto unit{onboard()};
	unit.StartForTest(physics::EtcsLevel::level1, passengerTrain());
	Run run{unit};
	run(1.0, 0.0);
	REQUIRE(unit.Read(balise(3000.0, 100.0)));
	REQUIRE(unit.Mode() == physics::EtcsMode::fullSupervision);
	auto const messages{unit.Display().messages};
	CHECK(std::ranges::none_of(messages, [](physics::EtcsTextMessage const &Message) { return Message.code.starts_with("mode_"); }));
	CHECK(says(unit, "entering_fs"));
	run(31.0, 0.0);
	CHECK_FALSE(says(unit, "entering_fs"));
}

TEST_CASE("etcs: the target speed monitoring lasts while its target is ahead, braked to harder than the curve") {
	auto unit{onboard()};
	unit.StartForTest(physics::EtcsLevel::level1, passengerTrain());
	Run run{unit};
	run(1.0, 0.0);
	REQUIRE(unit.Read(balise(4000.0, 120.0)));
	run(85.0, 120.0);
	REQUIRE(unit.Supervision().monitoring == physics::EtcsMonitoring::target);
	run(10.0, 40.0);
	CHECK(unit.Supervision().monitoring != physics::EtcsMonitoring::ceiling);
}

TEST_CASE("etcs: the release speed worked out on board from the danger point (3.13.9.4.8)") {
	using enum physics::EtcsTarget::Kind;
	physics::EtcsBrakeModel model;
	model.train = passengerTrain();
	physics::EtcsSupervisor supervisor;
	supervisor.Prepare(model, {{endOfAuthority, 3000.0, 0.0, true}, {supervisedLocation, 3200.0, 0.0, true}}, {});
	auto const release{supervisor.ReleaseSpeed()};
	CHECK(release > 15.0);
	CHECK(release < 80.0);
	// a longer overlap allows more
	physics::EtcsSupervisor longer;
	longer.Prepare(model, {{endOfAuthority, 3000.0, 0.0, true}, {supervisedLocation, 3500.0, 0.0, true}}, {});
	CHECK(longer.ReleaseSpeed() > release);
}

TEST_CASE("etcs: the gradient under the whole train brakes it (3.13.4.2)") {
	std::vector<physics::EtcsGradientStep> const gradients{{0.0, -20.0}, {4800.0, 0.0}};
	CHECK(physics::EtcsLowestGradient(gradients, 4700.0, 5000.0) == doctest::Approx(-20.0));
	CHECK(physics::EtcsLowestGradient(gradients, 4900.0, 5000.0) == doctest::Approx(0.0));
	physics::EtcsBrakeModel model;
	model.train = passengerTrain();
	// the train of 300 m still on the gradient down 200 m before the foot: the curve longer than of the head alone
	auto const curve{physics::EtcsBrakingCurve::Build(model, gradients, 5000.0, 0.0, true, 200.0)};
	auto const level{physics::EtcsBrakingCurve::Build(model, {{0.0, 0.0}}, 5000.0, 0.0, true, 200.0)};
	CHECK(curve.LocationOf(40.0) < level.LocationOf(40.0));
}

TEST_CASE("etcs: an area of limited supervision, acknowledged, at its speed") {
	auto unit{onboard()};
	unit.StartForTest(physics::EtcsLevel::level1, passengerTrain());
	Run run{unit};
	run(1.0, 0.0);
	auto telegram{balise(5000.0, 160.0)};
	physics::EtcsModeArea area;
	area.mode = physics::EtcsMode::limitedSupervision;
	area.start = 10.0;
	area.length = 3000.0;
	area.speed = physics::etcsvalues::limitedSupervisionSpeed;
	telegram.etcs->modeAreas.push_back(area);
	REQUIRE(unit.Read(telegram));
	run(2.0, 36.0);
	REQUIRE(unit.Mode() == physics::EtcsMode::limitedSupervision);
	CHECK(unit.Display().acknowledgement == physics::EtcsAcknowledgement::limitedSupervision);
	CHECK_FALSE(unit.Display().planning);
	unit.Request(physics::EtcsRequest::acknowledge, 0);
	run(5.0, 100.0);
	CHECK_FALSE(run.last.serviceBrake);
	run(2.0, 110.0);
	CHECK(run.last.serviceBrake);
}

TEST_CASE("etcs: temporary restrictions replaced and revoked by their numbers (packets 65, 66)") {
	auto unit{onboard()};
	unit.StartForTest(physics::EtcsLevel::level1, passengerTrain());
	Run run{unit};
	run(1.0, 0.0);
	auto telegram{balise(3000.0, 120.0)};
	telegram.etcs->restrictions.emplace_back(500.0, 200.0, 40.0, 7);
	telegram.etcs->restrictions.emplace_back(1500.0, 200.0, 60.0, 0);
	REQUIRE(unit.Read(telegram));
	auto const lowest = [&unit]() {
		auto const speeds{unit.Display().speeds};
		auto least{1000.0};
		for (auto const &step : speeds)
			if (step.speed > 0.0)
				least = std::min(least, step.speed);
		return least;
	};
	CHECK(lowest() == doctest::Approx(40.0));
	physics::EtcsMessage revoke;
	revoke.revokedRestrictions.push_back(7);
	REQUIRE(unit.Read(telegramOf(revoke)));
	CHECK(lowest() == doctest::Approx(60.0));
}

TEST_CASE("etcs: the train data entered is taken once confirmed, a value changed asks for it again (ERA_ERTMS_015560 10.6)") {
	auto unit{onboard()};
	unit.StartForTest(physics::EtcsLevel::level1, passengerTrain());
	REQUIRE(unit.Display().trainDataValid);
	unit.Request(physics::EtcsRequest::maxSpeed, 100);
	CHECK_FALSE(unit.Display().trainDataValid);
	unit.Request(physics::EtcsRequest::confirmTrainData, 0);
	CHECK(unit.Display().trainDataValid);
	CHECK(unit.Display().trainData.maxSpeed == doctest::Approx(100.0));
}

TEST_CASE("etcs: the balise group data of limited supervision, numbered restrictions, revocations and the text values") {
	TrackPointDefinition point;
	point.system = physics::AtpSystem::etcs;
	point.data = {{"mode", "ls:100:5000"}, {"tsr", "40:500:300:12"}, {"tsrrevoke", "9"}, {"text", "Roboty"}, {"textclass", "1"}, {"textconfirm", "2"}, {"textlength", "800"}};
	auto const content{ReadEtcsBalise(point)};
	REQUIRE(content.modeAreas.size() == 1);
	CHECK(content.modeAreas[0].mode == physics::EtcsMode::limitedSupervision);
	CHECK(content.modeAreas[0].speed == doctest::Approx(physics::etcsvalues::limitedSupervisionSpeed));
	REQUIRE(content.restrictions.size() == 1);
	CHECK(content.restrictions[0].id == 12);
	CHECK(content.revokedRestrictions == std::vector<int>{9});
	CHECK(content.text.important);
	CHECK(content.text.confirm == 2);
	CHECK(content.text.length == doctest::Approx(800.0));
	// written back the same
	TrackPointDefinition written;
	written.system = physics::AtpSystem::etcs;
	WriteEtcsBalise(content, written);
	auto const again{ReadEtcsBalise(written)};
	CHECK(again.modeAreas[0].mode == physics::EtcsMode::limitedSupervision);
	CHECK(again.restrictions[0].id == 12);
	CHECK(again.revokedRestrictions == std::vector<int>{9});
	CHECK(again.text.confirm == 2);
	CHECK(again.text.length == doctest::Approx(800.0));
	// an area of on sight without its speed: 40 km/h of the PKP PLK
	point.data = {{"mode", "os:0:300"}};
	CHECK(ReadEtcsBalise(point).modeAreas[0].speed == doctest::Approx(40.0));
}

TEST_CASE("etcs: a level crossing not protected, its start an end till the train stopped before it, then its speed (5.16.2)") {
	auto unit{onboard()};
	unit.StartForTest(physics::EtcsLevel::level1, passengerTrain());
	Run run{unit};
	run(1.0, 0.0);
	auto telegram{balise(3000.0, 100.0)};
	physics::EtcsLevelCrossing crossing;
	crossing.id = 3;
	crossing.start = 600.0;
	crossing.length = 20.0;
	crossing.speed = 20.0;
	crossing.stopArea = 100.0;
	telegram.etcs->levelCrossings.push_back(crossing);
	REQUIRE(unit.Read(telegram));
	// braked to its start, no release speed
	run(0.1, 0.0);
	CHECK(unit.Display().supervision.targetDistance == doctest::Approx(600.0).epsilon(0.01));
	run(52.0, 40.0); // 578 m on
	CHECK(unit.Display().levelCrossingNotProtected);
	CHECK(run.last.emergencyBrake);
	// stopped in the area before it: on at its speed
	run(1.0, 0.0);
	run(1.0, 0.0);
	CHECK(unit.Display().supervision.targetDistance > 2000.0); // the end of the authority again
	run(6.0, 18.0);
	CHECK_FALSE(run.last.serviceBrake);
	CHECK_FALSE(run.last.emergencyBrake);
	CHECK(unit.Mode() == physics::EtcsMode::fullSupervision);
	run(2.0, 30.0);
	CHECK(run.last.serviceBrake);
	// a crossing protected again: its information taken back
	run(1.0, 0.0);
	physics::EtcsMessage again;
	physics::EtcsLevelCrossing protectedOne;
	protectedOne.id = 3;
	protectedOne.isProtected = true;
	again.levelCrossings.push_back(protectedOne);
	REQUIRE(unit.Read(telegramOf(again)));
	CHECK_FALSE(unit.Display().levelCrossingNotProtected);
}

TEST_CASE("etcs track side: on a line of stop markers the radio block centre ends the authority before an occupied block") {
	using enum etcstrackside::RouteEvent::Kind;
	etcstrackside::RouteRequest request;
	request.radio = true;
	auto facts{route({{400.0, marker, 0.0, 0.0}, {900.0, marker, 0.0, 0.0}, {1300.0, occupied, 0.0, 0.0}, {1400.0, marker, 0.0, 0.0}})};
	auto const message{etcstrackside::RouteMessage(facts, request)};
	REQUIRE(message.authority.has_value());
	CHECK(message.authority->endOfAuthority == doctest::Approx(900.0));
	CHECK(message.authority->dangerPoint == doctest::Approx(request.overlap));
	// a line without markers: the signals decide, the vehicle on the track doesn't
	auto const plain{etcstrackside::RouteMessage(route({{1300.0, occupied, 0.0, 0.0}}), request)};
	CHECK(plain.authority->endOfAuthority == doctest::Approx(3000.0));
}

TEST_CASE("etcs: no message of the radio block centre for T_NVCONTACT: the service brake till one comes (Ir-1b 18.2)") {
	auto unit{onboard()};
	unit.StartForTest(physics::EtcsLevel::level2, passengerTrain());
	Run run{unit};
	physics::EtcsMessage authority;
	authority.authority = physics::EtcsMovementAuthority{20000.0, 0.0, 15.0};
	authority.speedProfile.push_back({0.0, 100.0});
	REQUIRE(unit.Radio(authority));
	REQUIRE(unit.Mode() == physics::EtcsMode::fullSupervision);
	run(physics::etcsvalues::contactTime - 1.0, 80.0, 0.5);
	CHECK_FALSE(run.last.serviceBrake);
	run(2.0, 80.0);
	CHECK(run.last.serviceBrake);
	CHECK(says(unit, "communication_error"));
	REQUIRE(unit.Radio(authority));
	run(0.5, 80.0);
	CHECK_FALSE(run.last.serviceBrake);
	CHECK_FALSE(says(unit, "communication_error"));
}

namespace {

// a train of level 2 in full supervision, stopped by the service brake as no message of the radio block centre came
void loseContact(physics::EtcsOnboard &Unit, Run &Running) {
	physics::EtcsMessage authority;
	authority.authority = physics::EtcsMovementAuthority{20000.0, 0.0, 15.0};
	authority.speedProfile.push_back({0.0, 100.0});
	REQUIRE(Unit.Radio(authority));
	Running(physics::etcsvalues::contactTime + 1.0, 80.0, 0.5);
	Running(1.0, 0.0);
	REQUIRE(Running.last.serviceBrake);
	REQUIRE(says(Unit, "communication_error"));
}

// the test of the emergency brake: each of its two valves vents the pipe, which the driver charges again
void passBrakeTest(physics::EtcsOnboard &Unit, Run &Running) {
	Unit.Request(physics::EtcsRequest::brakeTest, 0);
	for (auto valve = 0; valve < 2; ++valve) {
		Running(0.5, 0.0);
		Running.brakePipe = 2.0;
		Running(0.5, 0.0);
		Running.brakePipe = 5.0;
	}
	Running(3.0, 0.0);
	REQUIRE(Unit.Display().brakeTest == physics::EtcsBrakeTest::passed);
}

} // namespace

TEST_CASE("etcs: the service brake of a contact lost is released once the train leaves level 2") {
	auto unit{onboard()};
	unit.StartForTest(physics::EtcsLevel::level2, passengerTrain());
	Run run{unit};
	loseContact(unit, run);
	SUBCASE("another level selected") {
		unit.Request(physics::EtcsRequest::level, 0);
		REQUIRE(unit.Level() == physics::EtcsLevel::level0);
		unit.Request(physics::EtcsRequest::acknowledge, 0);
		REQUIRE(unit.Mode() == physics::EtcsMode::unfitted);
	}
	SUBCASE("shunting") {
		unit.Request(physics::EtcsRequest::shunting, 1);
		REQUIRE(unit.Mode() == physics::EtcsMode::shunting);
	}
	run(0.5, 0.0);
	CHECK_FALSE(run.last.serviceBrake);
	CHECK_FALSE(says(unit, "communication_error"));
}

TEST_CASE("etcs: the service brake of a contact lost stays while the train is in level 2") {
	auto unit{onboard()};
	unit.StartForTest(physics::EtcsLevel::level2, passengerTrain());
	Run run{unit};
	loseContact(unit, run);
	run(30.0, 0.0, 0.5);
	CHECK(run.last.serviceBrake);
	CHECK(says(unit, "communication_error"));
}

TEST_CASE("etcs: a mission of level 2 started after shunting calls the radio block centre again") {
	auto unit{onboard()};
	unit.StartForTest(physics::EtcsLevel::level2, passengerTrain());
	Run run{unit};
	run(1.0, 0.0);
	unit.Request(physics::EtcsRequest::shunting, 1);
	REQUIRE(unit.Mode() == physics::EtcsMode::shunting);
	CHECK(unit.Display().radio == physics::EtcsRadio::none);
	unit.Request(physics::EtcsRequest::shunting, 0);
	REQUIRE(unit.Mode() == physics::EtcsMode::standBy);
	// no Start of a mission before the test of the emergency brake passed
	passBrakeTest(unit, run);
	unit.Request(physics::EtcsRequest::start, 0);
	CHECK(unit.Display().radio == physics::EtcsRadio::connecting);
	run(5.0, 0.0);
	CHECK(unit.RadioSession());
	physics::EtcsMessage authority;
	authority.authority = physics::EtcsMovementAuthority{3000.0, 0.0, 15.0};
	authority.speedProfile.push_back({0.0, 100.0});
	CHECK(unit.Radio(authority));
	CHECK(unit.Mode() == physics::EtcsMode::fullSupervision);
}

TEST_CASE("etcs: two texts of the track to be acknowledged are asked for one after the other") {
	auto unit{onboard()};
	unit.StartForTest(physics::EtcsLevel::level1, passengerTrain());
	Run run{unit};
	run(1.0, 0.0);
	auto telegram{balise(3000.0, 100.0)};
	telegram.etcs->text = physics::EtcsTrackText{"Roboty", true, 2, 100.0};
	REQUIRE(unit.Read(telegram));
	telegram.etcs->text = physics::EtcsTrackText{"Objazd", true, 2, 100.0};
	REQUIRE(unit.Read(telegram));
	unit.Request(physics::EtcsRequest::acknowledge, 0);
	run(0.5, 36.0);
	// the other one still waits
	REQUIRE(unit.Display().acknowledgement == physics::EtcsAcknowledgement::text);
	unit.Request(physics::EtcsRequest::acknowledge, 0);
	run(0.5, 36.0);
	CHECK(unit.Display().acknowledgement == physics::EtcsAcknowledgement::none);
	// both acknowledged, no brake at their end
	run(12.0, 36.0);
	CHECK_FALSE(run.last.serviceBrake);
}

TEST_CASE("etcs: the emergency stop of the radio block centre trips the train, its next message revokes it (Ir-1b 20.1)") {
	auto unit{onboard()};
	unit.StartForTest(physics::EtcsLevel::level2, passengerTrain());
	Run run{unit};
	physics::EtcsMessage authority;
	authority.authority = physics::EtcsMovementAuthority{5000.0, 0.0, 15.0};
	authority.speedProfile.push_back({0.0, 100.0});
	REQUIRE(unit.Radio(authority));
	run(2.0, 60.0);
	physics::EtcsMessage stop;
	stop.emergencyStop = true;
	unit.Radio(stop);
	CHECK(unit.Mode() == physics::EtcsMode::trip);
	run(0.5, 60.0);
	CHECK(run.last.emergencyBrake);
	run(1.0, 0.0);
	unit.Request(physics::EtcsRequest::acknowledge, 0);
	REQUIRE(unit.Mode() == physics::EtcsMode::postTrip);
	// still stopped: Start asks for an authority, none comes
	unit.Request(physics::EtcsRequest::start, 0);
	unit.Radio(stop);
	CHECK(unit.Mode() == physics::EtcsMode::postTrip);
	// revoked: the authority asked for comes
	unit.Radio(authority);
	CHECK(says(unit, "emergency_stop_revoked"));
	CHECK(unit.Mode() == physics::EtcsMode::fullSupervision);
}

TEST_CASE("etcs: the balise group data of a level crossing, not protected and protected") {
	TrackPointDefinition point;
	point.system = physics::AtpSystem::etcs;
	point.data = {{"lx", "4:700:15:20:80"}, {"lxprotected", "5"}};
	auto const content{ReadEtcsBalise(point)};
	REQUIRE(content.levelCrossings.size() == 2);
	CHECK(content.levelCrossings[0].id == 4);
	CHECK(content.levelCrossings[0].speed == doctest::Approx(20.0));
	CHECK(content.levelCrossings[0].stopArea == doctest::Approx(80.0));
	CHECK(content.levelCrossings[1].isProtected);
	TrackPointDefinition written;
	written.system = physics::AtpSystem::etcs;
	WriteEtcsBalise(content, written);
	auto const again{ReadEtcsBalise(written)};
	REQUIRE(again.levelCrossings.size() == 2);
	CHECK(again.levelCrossings[0].start == doctest::Approx(700.0));
	CHECK(again.levelCrossings[1].id == 5);
}

namespace
{

// the samples of a route along the x axis every metre, From to To [m] along it, the place it's looked for from at 0
std::vector<etcstrackside::RouteSample> straightRoute(int const From, int const To)
{
	std::vector<etcstrackside::RouteSample> samples;
	for (int along = From; along <= To; ++along)
		samples.emplace_back(static_cast<double>(along), glm::dvec3{static_cast<double>(along), 0.0, 0.0});
	return samples;
}

} // namespace

TEST_CASE("etcs: a signal whose memory cell stands past the end of the track of its event is where the route passes it") {
	// Tomaszewo, kal_C1: its event on kaletnik580, its cell 42 m on along kaletnik581
	auto const samples{straightRoute(-150, 150)};
	auto const origin{std::size_t{150}};
	CHECK(samples[etcstrackside::NearestSample(samples, origin, {42.0, 0.0, 3.5})].along == doctest::Approx(42.0));
	// one whose cell stands behind the track of its event
	CHECK(samples[etcstrackside::NearestSample(samples, origin, {-20.0, 0.0, 3.5})].along == doctest::Approx(-20.0));
	// one standing by the place itself stays there
	CHECK(etcstrackside::NearestSample(samples, origin, {0.0, 0.0, 3.5}) == origin);
}

TEST_CASE("etcs: the place of a signal is the nearest one the route comes to from the track of its event, not a farther one") {
	// the route runs 60 m on and bends back past the cell 10 m off the first stretch: the signal is by the first stretch
	auto samples{straightRoute(0, 60)};
	for (int along = 61; along <= 120; ++along)
		samples.emplace_back(static_cast<double>(along), glm::dvec3{120.0 - along, 0.0, 10.0});
	auto const nearest{etcstrackside::NearestSample(samples, 0, {5.0, 0.0, 9.0})};
	CHECK(samples[nearest].along == doctest::Approx(5.0));
}

TEST_CASE("etcs: the signal of a balise group at stop, which the editor marks, is the first one within 100 m") {
	using etcstrackside::OwnSignalAtStop;
	auto const atStop{OwnSignalAtStop(route({{3.5, Kind::signal, 0.0, 0.0}, {900.0, Kind::signal, 0.0, 0.0}}))};
	REQUIRE(atStop.has_value());
	CHECK(*atStop == doctest::Approx(3.5));
	// one showing proceed, one which lets a train on after it stopped and one too far ahead give the authority, no mark
	CHECK_FALSE(OwnSignalAtStop(route({{3.5, Kind::signal, -1.0, -1.0}})).has_value());
	CHECK_FALSE(OwnSignalAtStop(route({{3.5, Kind::signal, 0.0, 20.0}})).has_value());
	CHECK_FALSE(OwnSignalAtStop(route({{150.0, Kind::signal, 0.0, 0.0}})).has_value());
}

TEST_CASE("etcs track side: the speed of a signal comes in at the switch whose path the tracks give it for, not at the signal") {
	etcstrackside::RouteRequest request;
	// a signal showing 40 at 500 m for the diverging path of a switch at 800 m, 30 m long, set to 40 km/h; the next one at 2000 m
	auto facts{route({{500.0, Kind::signal, 40.0, 40.0}, {2000.0, Kind::signal, -1.0, -1.0}})};
	facts.trackSpeeds.push_back({800.0, 40.0});
	facts.trackSpeeds.push_back({830.0, 120.0});
	facts.divergingSwitches.push_back(800.0);
	auto const message{etcstrackside::RouteMessage(facts, request)};
	REQUIRE(message.speedProfile.size() == 3);
	CHECK(message.speedProfile[0].speed == doctest::Approx(120.0));
	CHECK(message.speedProfile[1].start == doctest::Approx(800.0));
	CHECK(message.speedProfile[1].speed == doctest::Approx(40.0));
	CHECK(message.speedProfile[2].start == doctest::Approx(830.0));
	CHECK(message.speedProfile[2].speed == doctest::Approx(120.0));
	SUBCASE("a switch slower than the signal shows: its own speed") {
		auto faster{facts};
		faster.events.front().value1 = 60.0;
		auto const slower{etcstrackside::RouteMessage(faster, request)};
		REQUIRE(slower.speedProfile.size() == 3);
		CHECK(slower.speedProfile[1].start == doctest::Approx(800.0));
		CHECK(slower.speedProfile[1].speed == doctest::Approx(40.0));
	}
	SUBCASE("tracks with no speed of the switch: the signal limits from where it stands, as before") {
		auto const plain{etcstrackside::RouteMessage(route({{500.0, Kind::signal, 40.0, 40.0}, {2000.0, Kind::signal, -1.0, -1.0}}), request)};
		REQUIRE(plain.speedProfile.size() == 3);
		CHECK(plain.speedProfile[1].start == doctest::Approx(500.0));
		CHECK(plain.speedProfile[1].speed == doctest::Approx(40.0));
		// the next signal lifts it
		CHECK(plain.speedProfile[2].start == doctest::Approx(2000.0));
	}
	SUBCASE("a switch past the next signal doesn't take the speed of this one") {
		auto farther{facts};
		farther.events.back().at = 700.0;
		auto const held{etcstrackside::RouteMessage(farther, request)};
		REQUIRE(held.speedProfile.size() >= 2);
		CHECK(held.speedProfile[1].start == doctest::Approx(500.0));
		CHECK(held.speedProfile[1].speed == doctest::Approx(40.0));
	}
	SUBCASE("a switch with no speed of its own before slower tracks: the signal limits from where it stands, as before") {
		// the switch at 800 m leaves its path open, a station track at 900 m is set to 40 km/h
		auto open{route({{500.0, Kind::signal, 40.0, 40.0}, {2000.0, Kind::signal, -1.0, -1.0}})};
		open.trackSpeeds.push_back({800.0, 0.0});
		open.trackSpeeds.push_back({830.0, 120.0});
		open.trackSpeeds.push_back({900.0, 40.0});
		open.divergingSwitches.push_back(800.0);
		auto const held{etcstrackside::RouteMessage(open, request)};
		REQUIRE(held.speedProfile.size() >= 2);
		CHECK(held.speedProfile[1].start == doctest::Approx(500.0));
		CHECK(held.speedProfile[1].speed == doctest::Approx(40.0));
		CHECK(std::ranges::none_of(held.speedProfile, [](physics::EtcsSpeedStep const &Step) { return Step.start > 500.0 && Step.start < 2000.0 && Step.speed > 40.0; }));
	}
	SUBCASE("slower tracks before the signal's switch don't take its speed when the switch leaves its path open") {
		auto open{route({{500.0, Kind::signal, 40.0, 40.0}, {2000.0, Kind::signal, -1.0, -1.0}})};
		open.trackSpeeds.push_back({500.0, 40.0});
		open.trackSpeeds.push_back({600.0, 120.0});
		open.trackSpeeds.push_back({800.0, 0.0});
		open.divergingSwitches.push_back(800.0);
		auto const held{etcstrackside::RouteMessage(open, request)};
		CHECK(std::ranges::none_of(held.speedProfile, [](physics::EtcsSpeedStep const &Step) { return Step.start > 500.0 && Step.start < 2000.0 && Step.speed > 40.0; }));
	}
	// switch A at 800 m taken diverging at 40 km/h of its own, switch B at 900 m taken diverging too
	auto twoSwitches = [](double const SpeedOfB) {
		auto facts{route({{500.0, Kind::signal, 40.0, 40.0}, {2000.0, Kind::signal, -1.0, -1.0}})};
		facts.trackSpeeds.emplace_back(800.0, 40.0);
		facts.trackSpeeds.emplace_back(830.0, 120.0);
		facts.trackSpeeds.emplace_back(900.0, SpeedOfB);
		facts.trackSpeeds.emplace_back(930.0, 120.0);
		facts.divergingSwitches.push_back(800.0);
		facts.divergingSwitches.push_back(900.0);
		return facts;
	};
	SUBCASE("a later diverging switch with no speed of its own: the signal limits from where it stands, as before") {
		auto const held{etcstrackside::RouteMessage(twoSwitches(0.0), request)};
		REQUIRE(held.speedProfile.size() >= 2);
		CHECK(held.speedProfile[1].start == doctest::Approx(500.0));
		CHECK(held.speedProfile[1].speed == doctest::Approx(40.0));
		CHECK(std::ranges::none_of(held.speedProfile, [](physics::EtcsSpeedStep const &Step) { return Step.start > 500.0 && Step.start < 2000.0 && Step.speed > 40.0; }));
	}
	SUBCASE("every diverging switch with a speed of its own: each gives it from where it is") {
		auto const given{etcstrackside::RouteMessage(twoSwitches(40.0), request)};
		REQUIRE(given.speedProfile.size() == 5);
		CHECK(given.speedProfile[1].start == doctest::Approx(800.0));
		CHECK(given.speedProfile[1].speed == doctest::Approx(40.0));
		CHECK(given.speedProfile[2].speed == doctest::Approx(120.0));
		CHECK(given.speedProfile[3].start == doctest::Approx(900.0));
		CHECK(given.speedProfile[3].speed == doctest::Approx(40.0));
	}
	SUBCASE("a switch taken along its main path at the signal's speed doesn't stand for the open diverging one past it") {
		// a station throat: the switch at 700 m taken straight at 40 km/h, the one at 800 m taken diverging with no speed of its
		// own. the walk lists only the switches taken diverging
		auto throat{route({{500.0, Kind::signal, 40.0, 40.0}, {2000.0, Kind::signal, -1.0, -1.0}})};
		throat.trackSpeeds.emplace_back(700.0, 40.0);
		throat.trackSpeeds.emplace_back(730.0, 120.0);
		throat.trackSpeeds.emplace_back(800.0, 0.0);
		throat.divergingSwitches.push_back(800.0);
		auto const held{etcstrackside::RouteMessage(throat, request)};
		REQUIRE(held.speedProfile.size() >= 2);
		CHECK(held.speedProfile[1].start == doctest::Approx(500.0));
		CHECK(std::ranges::none_of(held.speedProfile, [](physics::EtcsSpeedStep const &Step) { return Step.start > 500.0 && Step.start < 2000.0 && Step.speed > 40.0; }));
	}
}
