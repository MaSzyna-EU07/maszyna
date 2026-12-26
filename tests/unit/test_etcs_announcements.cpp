#include "stdafx.h"
#include "doctest.h"

#include "physics/etcs/etcsconditions.h"
#include "physics/etcs/etcsonboard.h"
#include "world/EtcsBalise.h"
#include "world/TrackPointDefinition.h"
#include "steps.h"

#include <algorithm>
#include <string>

// what a balise group of the ETCS announces beside the authority: its data in the scenery (world/EtcsBalise.h), the track
// conditions on board, the temporary speed restrictions, the mode profile and the text messages

namespace {

using physics::EtcsTrackConditionKind;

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

// the onboard unit run for Seconds at Speed [km/h], the head moving on
struct Run {
	physics::EtcsOnboard &unit;
	physics::AtpDemand last;

	void operator()(double const Seconds, double const Speed, double const Step = 0.1) {
		auto const steps{test::StepsOf(Seconds, Step)};
		for (int step = 0; step < steps; ++step) {
			physics::AtpInputs inputs;
			inputs.velocity = Speed;
			inputs.powered = true;
			inputs.cab = 1;
			inputs.moved = Speed / 3.6 * Step;
			inputs.brakePipe = 5.0;
			last = unit.Update(inputs, Step);
		}
	}
};

// a balise group of level 1 at a signal: the authority Length ahead, the line speed Speed up to it
physics::AtpTelegram balise(double const Length, double const Speed) {
	physics::EtcsMessage message;
	message.authority = physics::EtcsMovementAuthority{Length, 0.0, 15.0};
	message.speedProfile.push_back({0.0, Speed});
	physics::AtpTelegram telegram;
	telegram.system = physics::AtpSystem::etcs;
	telegram.etcs = message;
	return telegram;
}

physics::EtcsTrackCondition condition(EtcsTrackConditionKind const Kind, double const Start, double const Length, int const Value = 0) {
	physics::EtcsTrackCondition result;
	result.kind = Kind;
	result.start = Start;
	result.length = Length;
	result.value = Value;
	return result;
}

std::string valueOf(TrackPointDefinition const &Point, std::string const &Key) {
	auto const found{std::ranges::find(Point.data, Key, &std::pair<std::string, std::string>::first)};
	return found != Point.data.end() ? found->second : std::string{};
}

} // namespace

TEST_CASE("etcs: the content of a balise group, written into the data of its point and read back") {
	EtcsBaliseContent content;
	content.authority = true;
	content.releaseSpeed = 20.0;
	content.overlap = 80.0;
	content.levelOrder = EtcsBaliseLevelOrder{physics::EtcsLevel::level2, 400.0, 3};
	content.conditions.push_back(condition(EtcsTrackConditionKind::mainSwitchOff, 200.0, 100.0));
	content.conditions.push_back(condition(EtcsTrackConditionKind::tractionSystem, 1500.0, 0.0, 1));
	content.conditions.push_back(condition(EtcsTrackConditionKind::stationPlatform, 50.0, 200.0, 2));
	content.restrictions.emplace_back(500.0, 300.0, 40.0);
	physics::EtcsModeArea area;
	area.start = 100.0;
	area.length = 300.0;
	area.speed = 25.0;
	content.modeAreas.push_back(area);
	content.text.text = "Roboty na torze";

	TrackPointDefinition point;
	point.system = physics::AtpSystem::etcs;
	point.data = {{"nid_c", "51"}, {"level", "1"}};
	WriteEtcsBalise(content, point);
	CHECK(point.kind == "signal");
	// the data of other keys stay, those of the ETCS are written anew
	CHECK(valueOf(point, "nid_c") == "51");
	CHECK(valueOf(point, "level") == "2");
	CHECK(valueOf(point, "condition") == "main_switch_off:200:100");
	CHECK(valueOf(point, "tsr") == "40:500:300");

	auto const again{ReadEtcsBalise(point)};
	CHECK(again.authority);
	CHECK(again.releaseSpeed == 20.0);
	CHECK(again.overlap == 80.0);
	REQUIRE(again.levelOrder.has_value());
	CHECK(again.levelOrder->level == physics::EtcsLevel::level2);
	CHECK(again.levelOrder->distance == 400.0);
	CHECK(again.levelOrder->rbc == 3);
	REQUIRE(again.conditions.size() == 3);
	CHECK(again.conditions[1].kind == EtcsTrackConditionKind::tractionSystem);
	CHECK(again.conditions[1].value == 1);
	CHECK(again.conditions[2].value == 2);
	REQUIRE(again.restrictions.size() == 1);
	CHECK(again.restrictions[0].speed == 40.0);
	CHECK(again.restrictions[0].start == 500.0);
	REQUIRE(again.modeAreas.size() == 1);
	CHECK(again.modeAreas[0].mode == physics::EtcsMode::onSight);
	CHECK(again.modeAreas[0].speed == 25.0);
	CHECK(again.text.text == "Roboty na torze");

	// a group of a signal which gives no authority says so; one without anything of the ETCS gives nothing
	TrackPointDefinition bound;
	bound.signal = "a_12";
	WriteEtcsBalise(EtcsBaliseContent{}, bound);
	CHECK(bound.kind == "info");
	CHECK_FALSE(ReadEtcsBalise(bound).authority);
	bound.data.clear();
	CHECK(ReadEtcsBalise(bound).authority);
	// the level order of the scenery of before: "data level shp", the distance and the kind "level"
	TrackPointDefinition older;
	older.kind = "level";
	older.data = {{"level", "shp"}, {"distance", "300"}};
	auto const order{ReadEtcsBalise(older)};
	CHECK_FALSE(order.authority);
	REQUIRE(order.levelOrder.has_value());
	CHECK(order.levelOrder->level == physics::EtcsLevel::ntc);
	CHECK(order.levelOrder->distance == 300.0);
	CHECK(EtcsTrackConditionNamed("lower_pantograph") == EtcsTrackConditionKind::lowerPantograph);
	CHECK_FALSE(EtcsTrackConditionNamed("teleport").has_value());
}

TEST_CASE("etcs: a track condition announced, in force, ending and forgotten as the train runs over it") {
	physics::EtcsTrackConditions conditions;
	conditions.Take({condition(EtcsTrackConditionKind::mainSwitchOff, 500.0, 100.0)}, 0.0);
	physics::EtcsTrainPlace place{0.0, 200.0, 100.0, 0.0};
	auto const phaseAt = [&conditions, &place](double const Front, double const Clock) {
		place.front = Front;
		place.clock = Clock;
		conditions.Update(place);
		auto const states{conditions.States(4000.0)};
		return states.empty() ? -1 : static_cast<int>(states.front().phase);
	};
	// at 100 km/h opening the main switch takes 6 s: the announcement 177 m before the start
	CHECK(phaseAt(0.0, 0.0) == static_cast<int>(physics::EtcsConditionPhase::ahead));
	CHECK_FALSE(conditions.Orders().mainSwitchOff);
	CHECK(phaseAt(400.0, 1.0) == static_cast<int>(physics::EtcsConditionPhase::announced));
	CHECK(conditions.Orders().mainSwitchOff);
	CHECK(phaseAt(550.0, 2.0) == static_cast<int>(physics::EtcsConditionPhase::inForce));
	// in force until the rear leaves it
	CHECK(phaseAt(790.0, 3.0) == static_cast<int>(physics::EtcsConditionPhase::inForce));
	CHECK(phaseAt(810.0, 4.0) == static_cast<int>(physics::EtcsConditionPhase::ending));
	CHECK_FALSE(conditions.Orders().mainSwitchOff);
	CHECK(phaseAt(900.0, 10.0) == -1);

	// those of a group replace the ones the train has from the start of the first on; a change of the traction system stays
	conditions.Take({condition(EtcsTrackConditionKind::soundHorn, 1500.0, 20.0), condition(EtcsTrackConditionKind::tractionSystem, 2000.0, 0.0, 3)}, 900.0);
	conditions.Take({condition(EtcsTrackConditionKind::lowerPantograph, 300.0, 50.0)}, 900.0);
	auto const states{conditions.States(4000.0)};
	REQUIRE(states.size() == 2);
	CHECK(states[0].condition.kind == EtcsTrackConditionKind::lowerPantograph);
	CHECK(states[0].condition.start == doctest::Approx(300.0));
	CHECK(states[1].condition.kind == EtcsTrackConditionKind::tractionSystem);
	CHECK(conditions.TractionSystem() == -1);
	place.front = 2950.0;
	conditions.Update(place);
	CHECK(conditions.TractionSystem() == 3);
}

TEST_CASE("etcs: the train interface lowers the pantographs over a powerless section, a neutral section is the driver's") {
	auto unit{onboard()};
	unit.config.trainInterface = true;
	unit.StartForTest(physics::EtcsLevel::level1, passengerTrain());
	Run run{unit};
	run(1.0, 0.0);
	auto telegram{balise(3000.0, 100.0)};
	telegram.etcs->conditions.push_back(condition(EtcsTrackConditionKind::lowerPantograph, 300.0, 50.0));
	telegram.etcs->conditions.push_back(condition(EtcsTrackConditionKind::mainSwitchOff, 1200.0, 50.0));
	REQUIRE(unit.Read(telegram));
	// 72 km/h: lowering the pantographs announced 170 m before the start
	run(6.0, 72.0);
	CHECK_FALSE(run.last.lowerPantographs);
	CHECK(unit.Display().conditionsAutomatic);
	run(1.0, 72.0);
	CHECK(run.last.lowerPantographs);
	// until the rear of the 300 m train leaves it, 650 m on
	run(25.0, 72.0);
	CHECK(run.last.lowerPantographs);
	run(3.0, 72.0);
	CHECK_FALSE(run.last.lowerPantographs);
	// the neutral section is announced to the driver, the vehicle does nothing by itself
	run(20.0, 72.0);
	CHECK_FALSE(run.last.lowerPantographs);
	auto const conditions{unit.Display().conditions};
	CHECK(std::ranges::any_of(conditions, [](physics::EtcsConditionState const &State) {
		return State.condition.kind == EtcsTrackConditionKind::mainSwitchOff && State.phase == physics::EtcsConditionPhase::announced;
	}));

	// without the interface the driver acts on both: the DMI shows them, the unit orders nothing
	auto driven{onboard()};
	driven.StartForTest(physics::EtcsLevel::level1, passengerTrain());
	Run drive{driven};
	drive(1.0, 0.0);
	REQUIRE(driven.Read(telegram));
	drive(7.0, 72.0);
	CHECK_FALSE(drive.last.lowerPantographs);
	REQUIRE_FALSE(driven.Display().conditions.empty());
	CHECK(driven.Display().conditions[0].phase == physics::EtcsConditionPhase::announced);
	CHECK_FALSE(driven.Display().conditionsAutomatic);
}

TEST_CASE("etcs: a temporary speed restriction in the speed profile until the whole train is past it, and a text") {
	auto unit{onboard()};
	unit.StartForTest(physics::EtcsLevel::level1, passengerTrain());
	Run run{unit};
	run(1.0, 0.0);
	auto telegram{balise(3000.0, 120.0)};
	telegram.etcs->restrictions.emplace_back(500.0, 200.0, 40.0);
	telegram.etcs->text.text = "Roboty na torze";
	REQUIRE(unit.Read(telegram));
	auto const speeds{unit.Display().speeds};
	REQUIRE(speeds.size() == 4);
	CHECK(speeds[0].speed == doctest::Approx(120.0));
	CHECK(speeds[1].start == doctest::Approx(500.0));
	CHECK(speeds[1].speed == doctest::Approx(40.0));
	CHECK(speeds[2].start == doctest::Approx(1000.0)); // 200 m and the 300 m of the train
	CHECK(speeds[2].speed == doctest::Approx(120.0));
	auto const messages{unit.Display().messages};
	CHECK(std::ranges::any_of(messages, [](physics::EtcsTextMessage const &Message) { return Message.code == "text:Roboty na torze"; }));
}

TEST_CASE("etcs: an area of on sight of the mode profile, its acknowledgement and full supervision after it") {
	auto unit{onboard()};
	unit.StartForTest(physics::EtcsLevel::level1, passengerTrain());
	Run run{unit};
	run(1.0, 0.0);
	auto telegram{balise(3000.0, 100.0)};
	physics::EtcsModeArea area;
	area.mode = physics::EtcsMode::onSight;
	area.start = 200.0;
	area.length = 300.0;
	area.speed = 30.0;
	telegram.etcs->modeAreas.push_back(area);
	REQUIRE(unit.Read(telegram));
	REQUIRE(unit.Mode() == physics::EtcsMode::fullSupervision);
	run(37.0, 20.0);
	REQUIRE(unit.Mode() == physics::EtcsMode::onSight);
	CHECK(unit.Display().acknowledgement == physics::EtcsAcknowledgement::onSight);
	CHECK_FALSE(run.last.serviceBrake);
	// not acknowledged within 5 s: the service brake until it is
	run(6.0, 20.0);
	CHECK(run.last.serviceBrake);
	unit.Request(physics::EtcsRequest::acknowledge, 0);
	run(0.5, 20.0);
	CHECK_FALSE(run.last.serviceBrake);
	CHECK(unit.Mode() == physics::EtcsMode::onSight);
	// the whole train past the area: full supervision again
	run(110.0, 20.0);
	CHECK(unit.Mode() == physics::EtcsMode::fullSupervision);
	CHECK(unit.Display().acknowledgement == physics::EtcsAcknowledgement::none);
}

TEST_CASE("etcs: the variants of a switchable balise group, selected by the text of its cell") {
	TrackPointDefinition point;
	point.system = physics::AtpSystem::etcs;
	point.memcell = "c_works";
	point.data = {{"tsr", "80:100:200"},        {"text", "always"},           {"tsr@works", "40:500:300"}, {"text@works", "Roboty"},
	              {"level@works", "2"},         {"distance@works", "300"},   {"release@works", "30"},     {"condition@neutral", "main_switch_off:600:60"}};
	CHECK(EtcsBaliseVariants(point) == std::vector<std::string>{"works", "neutral"});

	// what is always sent alone, without a variant or with one the data hasn't
	for (auto const *variant : {"", "closed"}) {
		auto const always{ReadEtcsBalise(point, variant)};
		CHECK(always.restrictions.size() == 1);
		CHECK(always.text.text == "always");
		CHECK_FALSE(always.levelOrder.has_value());
		CHECK(always.conditions.empty());
	}
	// the variant adds its restriction, gives its text and level order; it doesn't change the authority
	auto const works{ReadEtcsBalise(point, "works")};
	REQUIRE(works.restrictions.size() == 2);
	CHECK(works.restrictions[1].speed == 40.0);
	CHECK(works.text.text == "Roboty");
	REQUIRE(works.levelOrder.has_value());
	CHECK(works.levelOrder->level == physics::EtcsLevel::level2);
	CHECK(works.releaseSpeed == physics::etcsvalues::releaseSpeed);
	CHECK(ReadEtcsBalise(point, "neutral").conditions.size() == 1);

	// the editor edits a variant alone, and writes it back without touching the rest
	auto edited{ReadEtcsBaliseVariant(point, "works")};
	CHECK(edited.restrictions.size() == 1);
	edited.restrictions.clear();
	edited.text.text = "Roboty torowe";
	WriteEtcsBalise(edited, point, "works");
	CHECK(ReadEtcsBalise(point, "works").restrictions.size() == 1);
	CHECK(ReadEtcsBalise(point, "works").text.text == "Roboty torowe");
	CHECK(ReadEtcsBalise(point).text.text == "always");
	CHECK(ReadEtcsBalise(point, "neutral").conditions.size() == 1);
	RemoveEtcsBaliseVariant(point, "works");
	CHECK(EtcsBaliseVariants(point) == std::vector<std::string>{"neutral"});
	// writing what is always sent keeps the variants
	WriteEtcsBalise(ReadEtcsBalise(point), point);
	CHECK(EtcsBaliseVariants(point) == std::vector<std::string>{"neutral"});
}

TEST_CASE("etcs: the variants of the route of a balise group, sent as the route runs over their tracks") {
	CHECK(EtcsRouteVariant("T_2") == "route:t_2");
	CHECK(EtcsRouteVariantTrack("route:t_2") == "t_2");
	CHECK(EtcsRouteVariantTrack("works").empty());

	TrackPointDefinition point;
	point.system = physics::AtpSystem::etcs;
	point.data = {{"condition", "sound_horn:100:20"},
	              {"condition@route:t_1", "platform:300:250:1"},
	              {"condition@route:t_2", "platform:300:200:2"},
	              {"condition@route:t_2", "platform:600:100:3"},
	              {"text@works", "Roboty"}};
	// the variants in force sent together: the one of the cell and that of the route
	auto const second{ReadEtcsBalise(point, std::vector<std::string>{"works", EtcsRouteVariant("t_2")})};
	REQUIRE(second.conditions.size() == 3);
	CHECK(second.conditions[1].value == 2);
	CHECK(second.conditions[2].start == 600.0);
	CHECK(second.text.text == "Roboty");
	auto const first{ReadEtcsBalise(point, std::vector<std::string>{EtcsRouteVariant("t_1")})};
	REQUIRE(first.conditions.size() == 2);
	CHECK(first.conditions[1].length == 250.0);
	CHECK(EtcsBaliseVariants(point) == std::vector<std::string>{"route:t_1", "route:t_2", "works"});
}

TEST_CASE("etcs: a level transition announced at once, its acknowledgement asked for in the window before the border") {
	auto unit{onboard()};
	unit.StartForTest(physics::EtcsLevel::level1, passengerTrain());
	REQUIRE(unit.Mode() == physics::EtcsMode::staffResponsible);
	Run run{unit};
	run(1.0, 0.0);
	physics::EtcsMessage order;
	order.levelTransition = physics::EtcsLevelTransition{physics::EtcsLevel::ntc, 300.0, {}, 100.0};
	physics::AtpTelegram telegram;
	telegram.system = physics::AtpSystem::etcs;
	telegram.etcs = order;
	REQUIRE(unit.Read(telegram));
	// the announcement shown, the acknowledgement not asked for until 200 m on
	CHECK(unit.Display().announcedLevel == physics::EtcsLevel::ntc);
	CHECK(unit.Display().acknowledgement == physics::EtcsAcknowledgement::none);
	run(15.0, 36.0);
	CHECK(unit.Display().acknowledgement == physics::EtcsAcknowledgement::none);
	run(6.0, 36.0);
	CHECK(unit.Display().acknowledgement == physics::EtcsAcknowledgement::levelTransition);
	unit.Request(physics::EtcsRequest::acknowledge, 0);
	run(12.0, 36.0);
	CHECK(unit.Level() == physics::EtcsLevel::ntc);
	CHECK_FALSE(run.last.serviceBrake);
}

TEST_CASE("etcs: the balises of a group, as many as SUBSET-091 and its content ask for") {
	TrackPointDefinition point;
	point.system = physics::AtpSystem::etcs;
	point.data = {{"text", "Roboty"}};
	CHECK(EtcsBaliseCount(point).count == 1);
	// a temporary restriction, a level transition: two
	point.data = {{"tsr", "40:500:300"}};
	CHECK(EtcsBaliseCount(point).count == 2);
	CHECK(EtcsBaliseCount(point).critical);
	point.data = {{"level", "1"}, {"distance", "300"}, {"ack", "150"}};
	CHECK(EtcsBaliseCount(point).count == 2);
	CHECK(ReadEtcsBalise(point).levelOrder->acknowledge == 150.0);
	// the encoder of a signal: a fixed and a switched balise
	point.data.clear();
	point.kind = "signal";
	CHECK(EtcsBaliseCount(point).switchable);
	CHECK(EtcsBaliseCount(point).count == 2);
	// a content the telegrams of two balises don't hold
	point.kind = "info";
	point.data = {{"text", std::string(250, 'x')}};
	CHECK(EtcsBaliseCount(point).count == 3);
}

TEST_CASE("etcs: the levels of a transition order in their priority, read and written") {
	TrackPointDefinition point;
	point.system = physics::AtpSystem::etcs;
	point.data = {{"level", "2,1,teleport,shp,1"}, {"distance", "400"}, {"rbc", "7"}};
	auto const content{ReadEtcsBalise(point)};
	REQUIRE(content.levelOrder.has_value());
	CHECK(content.levelOrder->level == physics::EtcsLevel::level2);
	// a name not known and a level twice left out
	REQUIRE(content.levelOrder->alternatives.size() == 2);
	CHECK(content.levelOrder->alternatives[0] == physics::EtcsLevel::level1);
	CHECK(content.levelOrder->alternatives[1] == physics::EtcsLevel::ntc);
	CHECK(content.levelOrder->Orders(physics::EtcsLevel::ntc));
	CHECK_FALSE(content.levelOrder->Orders(physics::EtcsLevel::level0));
	WriteEtcsBalise(content, point);
	CHECK(valueOf(point, "level") == "2,1,shp");
	CHECK(valueOf(point, "rbc") == "7");
	// a level 2 of lower priority calls its radio block centre too
	EtcsBaliseContent lower;
	lower.levelOrder = EtcsBaliseLevelOrder{physics::EtcsLevel::level1, 300.0, 4};
	lower.levelOrder->alternatives = {physics::EtcsLevel::level2};
	WriteEtcsBalise(lower, point);
	CHECK(valueOf(point, "level") == "1,2");
	CHECK(valueOf(point, "rbc") == "4");
}
