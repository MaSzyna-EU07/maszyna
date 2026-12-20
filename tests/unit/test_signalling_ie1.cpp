#include "stdafx.h"
#include "doctest.h"

#include "signalling/systems/plie1.h"

#include <string>
#include <string_view>
#include <vector>

// the signalling of Ie-1 (signalling/systems/plie1.h): what each aspect tells a train, which aspect a signal shows for the
// route set and the next signal (annex 1 of Ie-1), the warning discs, the lamps lit as the templates of the game data light
// them

namespace {

using namespace signalling;

PlIe1 const ie1;

// a main signal with lights: the lamps from the top, and the colour of its stripe
Head mainHead(std::string_view const Lamps, char const Stripe = '\0')
{
	Head head;
	head.lamps = std::string{Lamps};
	head.stripe = Stripe;
	return head;
}

Head kindHead(SignalKind const Kind, std::string_view const Lamps)
{
	Head head;
	head.kind = Kind;
	head.lamps = std::string{Lamps};
	return head;
}

Indication shown(std::string const &Name, Head const &Signal)
{
	return ie1.Interpret(Aspect{Name}, Signal);
}

Indication proceeding(SpeedLimit const Speed, Expectation const Ahead = {})
{
	Indication result;
	result.train = Authority::proceed;
	result.speed = Speed;
	result.ahead = Ahead;
	return result;
}

Indication atStop()
{
	return {};
}

std::string composed(Intent const &Asked, std::optional<Indication> const &Next, Head const &Signal)
{
	auto const aspect{ie1.Compose(Asked, Next, Signal)};
	return aspect.has_value() ? aspect->name : std::string{"none"};
}

Intent proceed(SpeedLimit const Speed)
{
	Intent intent;
	intent.kind = IntentKind::proceed;
	intent.speed = Speed;
	return intent;
}

// the lamps as the lights event of a template writes them: 0 off, 1 on, 2 blinking
std::vector<int> lampValues(Lamps const &Lit)
{
	std::vector<int> values;
	for (auto const state : Lit.lamps)
		values.emplace_back(static_cast<int>(state));
	return values;
}

} // namespace

TEST_CASE("Ie-1: the light aspects give the speed from the signal and the expectation at the next one")
{
	// a head of six lamps with an orange stripe can show all of S1 to S13a but those with the green stripe
	auto const head{mainHead("zpcpb", 'p')};
	struct Row
	{
		char const *name;
		std::optional<int> speed; // none: the line speed
		Expect expect;
		int aheadSpeed;
	};
	std::vector<Row> const rows{
	    {"S2", std::nullopt, Expect::lineSpeed, 0}, {"S3", std::nullopt, Expect::speed, 100}, {"S4", std::nullopt, Expect::speed, 40}, {"S5", std::nullopt, Expect::stop, 0},
	    {"S10", 40, Expect::lineSpeed, 0},          {"S11", 40, Expect::speed, 100},          {"S12", 40, Expect::speed, 40},          {"S13", 40, Expect::stop, 0},
	    {"S10a", 60, Expect::lineSpeed, 0},         {"S11a", 60, Expect::speed, 100},         {"S12a", 60, Expect::speed, 40},         {"S13a", 60, Expect::stop, 0}};
	for (auto const &row : rows)
	{
		CAPTURE(row.name);
		auto const indication{shown(row.name, head)};
		CHECK(indication.train == Authority::proceed);
		REQUIRE(indication.speed.has_value());
		CHECK(indication.speed->kmh == row.speed);
		CHECK(indication.ahead.expect == row.expect);
		CHECK(indication.ahead.speed == row.aheadSpeed);
		CHECK(indication.shunting == Shunting::forbidden); // Ie-1 § 4 ust. 19
		CHECK(indication.scope == (row.speed.has_value() ? Scope::untilSwitchesCleared : Scope::untilNextSignal));
	}
}

TEST_CASE("Ie-1: S6 to S9 give 100 km/h on a head with the green stripe")
{
	auto const head{mainHead("zpcpb", 'z')};
	auto s6{proceeding(SpeedLimit::Of(100), {Expect::lineSpeed})};
	s6.scope = Scope::untilSwitchesCleared;
	s6.shunting = Shunting::forbidden;
	CHECK(shown("S6", head) == s6);
	CHECK(shown("S7", head).ahead == Expectation{Expect::speed, 100});
	CHECK(shown("S8", head).ahead == Expectation{Expect::speed, 40});
	CHECK(shown("S9", head).ahead == Expectation{Expect::stop});
	// the green stripe can't show S10a: a doubtful signal, stop
	CHECK(shown("S10a", head).train == Authority::stop);
}

TEST_CASE("Ie-1: S1, Sz, the dark signal and the automatic block at stop")
{
	auto const head{mainHead("zpcpb")};
	auto const stop{shown("S1", head)};
	CHECK(stop.train == Authority::stop);
	CHECK(stop.shunting == Shunting::forbidden); // Ie-1 § 4 ust. 17

	auto const substitute{shown("Sz", head)};
	CHECK(substitute.train == Authority::onSight);
	CHECK(substitute.speed == SpeedLimit::Of(40));
	CHECK(substitute.scope == Scope::untilSwitchesCleared);
	auto exit{head};
	exit.exitToAutomaticBlock = true;
	CHECK(shown("Sz", exit).scope == Scope::untilSignalPassedAtProceed);

	// a dark or doubtful main signal means stop (Ie-1 § 3 ust. 8)
	CHECK(ie1.Dark(head).train == Authority::stop);
	CHECK(shown("S99", head).train == Authority::stop);

	// a block signal of the automatic block at stop: stop, then on sight at 40 km/h until a signal at proceed (Ir-1 § 32)
	auto block{kindHead(SignalKind::block, "zpc")};
	auto const blockStop{shown("S1", block)};
	CHECK(blockStop.train == Authority::stopThenOnSight);
	CHECK(blockStop.speed == SpeedLimit::Of(40));
	CHECK(blockStop.scope == Scope::untilSignalPassedAtProceed);
	CHECK_FALSE(blockStop.freightMayPassAtStop);
	block.freightMayPassAtStop = true; // W22
	CHECK(shown("S1", block).freightMayPassAtStop);
	CHECK(ie1.Dark(block).train == Authority::stopThenOnSight);
}

TEST_CASE("Ie-1: S3 on the automatic block tells the two blocks ahead are free")
{
	auto const block{kindHead(SignalKind::block, "zpc")};
	CHECK(shown("S3", block).ahead == Expectation{Expect::lineSpeed, 0, 2});
	// the last block signal before the entry (W18) and a semi-automatic one: the next signal at 100 km/h at most
	auto last{block};
	last.lastAutomatic = true;
	CHECK(shown("S3", last).ahead == Expectation{Expect::speed, 100});
	CHECK(shown("S3", mainHead("zpc")).ahead == Expectation{Expect::speed, 100});
}

TEST_CASE("Ie-1: the aspect composed from the speed of the route and the next signal follows annex 1")
{
	auto const head{mainHead("zpcpb", 'p')};
	auto const withGreen{mainHead("zpcpb", 'z')};
	std::vector<std::optional<Indication>> const next{proceeding(SpeedLimit::Line()), proceeding(SpeedLimit::Of(100)), proceeding(SpeedLimit::Of(60)), atStop()};
	std::vector<std::string> const atLine{"S2", "S3", "S4", "S5"};
	std::vector<std::string> const at100{"S6", "S7", "S8", "S9"};
	std::vector<std::string> const at60{"S10a", "S11a", "S12a", "S13a"};
	std::vector<std::string> const at40{"S10", "S11", "S12", "S13"};
	for (std::size_t column = 0; column < next.size(); ++column)
	{
		CAPTURE(column);
		CHECK(composed(proceed(SpeedLimit::Line()), next[column], head) == atLine[column]);
		CHECK(composed(proceed(SpeedLimit::Of(100)), next[column], withGreen) == at100[column]);
		CHECK(composed(proceed(SpeedLimit::Of(60)), next[column], head) == at60[column]);
		CHECK(composed(proceed(SpeedLimit::Of(40)), next[column], head) == at40[column]);
	}
	// a next signal it doesn't depend on: the warning disc tells of it (S10 "if dependent")
	CHECK(composed(proceed(SpeedLimit::Of(40)), std::nullopt, head) == "S10");
	// the next signal at the substitute signal or at the stop of the automatic block counts as stop
	Indication substitute;
	substitute.train = Authority::onSight;
	CHECK(composed(proceed(SpeedLimit::Line()), substitute, head) == "S5");
}

TEST_CASE("Ie-1: a head without the aspect asked shows a more restrictive one, never Sz")
{
	// four lamps, one orange, no stripe: no S12, S13, S6 or S10a
	auto const head{mainHead("zcpb")};
	CHECK(composed(proceed(SpeedLimit::Of(40)), atStop(), head) == "S1"); // S13 needs two orange lamps
	CHECK(composed(proceed(SpeedLimit::Of(40)), proceeding(SpeedLimit::Of(40)), head) == "S1");
	CHECK(composed(proceed(SpeedLimit::Of(40)), proceeding(SpeedLimit::Of(100)), head) == "S11");
	CHECK(composed(proceed(SpeedLimit::Of(100)), proceeding(SpeedLimit::Line()), head) == "S10"); // 100 km/h shown as 40
	CHECK(composed(proceed(SpeedLimit::Of(60)), proceeding(SpeedLimit::Line()), head) == "S10");
	// the shunting asked of a signal without the shunting signals: none, it stays as it was
	Intent shunting;
	shunting.kind = IntentKind::shunting;
	CHECK(composed(shunting, std::nullopt, head) == "none");
	auto withShunting{head};
	withShunting.shunting = true;
	CHECK(composed(shunting, std::nullopt, withShunting) == "Ms2");
	Intent substitute;
	substitute.kind = IntentKind::substitute;
	CHECK(composed(substitute, std::nullopt, head) == "Sz");
	CHECK(composed(substitute, std::nullopt, mainHead("zpc")) == "none"); // no white lamp
}

TEST_CASE("Ie-1: W21 lets the route go faster than the aspect, W24 shows the track of the other direction")
{
	auto head{mainHead("zpcpb")};
	head.speedIndicators = {50, 60, 70, 80, 90};
	head.leftTrackIndicator = true;
	auto intent{proceed(SpeedLimit::Of(80))};
	intent.leftTrack = true;
	auto const aspect{ie1.Compose(intent, proceeding(SpeedLimit::Line()), head)};
	REQUIRE(aspect.has_value());
	CHECK(aspect->name == "S10");
	CHECK(aspect->speedIndicator == 80);
	CHECK(aspect->leftTrack);
	auto const indication{ie1.Interpret(*aspect, head)};
	CHECK(indication.speed == SpeedLimit::Of(80));
	CHECK(indication.leftTrack);
	// 85 km/h: the highest the indicator shows within it
	CHECK(ie1.Compose(proceed(SpeedLimit::Of(85)), std::nullopt, head)->speedIndicator == 80);
	// a route at the class speed lights none
	CHECK_FALSE(ie1.Compose(proceed(SpeedLimit::Of(40)), std::nullopt, head)->speedIndicator.has_value());
}

TEST_CASE("Ie-1: a signal of the four aspect automatic block shows S3 when the next one shows S5")
{
	auto block{kindHead(SignalKind::block, "zpc")};
	block.fourAspectBlock = true;
	auto const nextAtS5{ie1.Interpret(Aspect{"S5"}, block)};
	CHECK(composed(proceed(SpeedLimit::Line()), nextAtS5, block) == "S3");
	CHECK(composed(proceed(SpeedLimit::Line()), atStop(), block) == "S5");
	CHECK(composed(proceed(SpeedLimit::Line()), ie1.Interpret(Aspect{"S3"}, block), block) == "S2");
	// three aspects: S2
	block.fourAspectBlock = false;
	CHECK(composed(proceed(SpeedLimit::Line()), nextAtS5, block) == "S2");
}

TEST_CASE("Ie-1: the warning discs and the repeaters repeat the signal they belong to")
{
	auto const disc{kindHead(SignalKind::distant, "zp")};
	auto const head{mainHead("zpcpb", 'z')};
	CHECK(ie1.Repeat(atStop(), disc).name == "Os1");
	CHECK(ie1.Repeat(shown("S2", head), disc).name == "Os2");
	CHECK(ie1.Repeat(shown("S6", head), disc).name == "Os3");
	CHECK(ie1.Repeat(shown("S10", head), disc).name == "Os4");
	CHECK(ie1.Repeat(shown("Sz", head), disc).name == "Os1");
	auto const repeater{kindHead(SignalKind::repeater, "zpb")};
	CHECK(ie1.Repeat(shown("S2", head), repeater).name == "Sp2");
	CHECK(ie1.Repeat(shown("S10", head), repeater).name == "Sp4");
	// a disc changes no speed, it tells of the signal ahead
	auto const os4{shown("Os4", disc)};
	CHECK(os4.train == Authority::proceed);
	CHECK_FALSE(os4.speed.has_value());
	CHECK(os4.ahead == Expectation{Expect::speed, 40});
	// a dark disc: as the more restrictive, the signal at stop (Ie-1 § 3 ust. 9)
	CHECK(ie1.Dark(disc).ahead.expect == Expect::stop);
}

TEST_CASE("Ie-1: the shunting discs and the shunting signal of a main signal")
{
	auto const disc{kindHead(SignalKind::shunting, "nb")};
	CHECK(shown("Ms1", disc).train == Authority::none);
	CHECK(shown("Ms1", disc).shunting == Shunting::forbidden);
	CHECK(shown("Ms2", disc).shunting == Shunting::permitted);
	Intent stop;
	CHECK(composed(stop, std::nullopt, disc) == "Ms1");
	CHECK(composed(proceed(SpeedLimit::Line()), std::nullopt, disc) == "none");
	auto main{mainHead("zpcpb")};
	main.shunting = true;
	auto const ms2{shown("Ms2", main)};
	CHECK(ms2.train == Authority::stop); // the trains still stop at it
	CHECK(ms2.shunting == Shunting::permitted);
}

TEST_CASE("Ie-1: the semaphores with arms")
{
	Head one;
	one.arms = 1;
	Head two;
	two.arms = 2;
	two.entry = true;
	CHECK(composed(Intent{}, std::nullopt, one) == "Sr1");
	CHECK(composed(proceed(SpeedLimit::Line()), atStop(), one) == "Sr2"); // the arms don't tell of the next signal
	CHECK(composed(proceed(SpeedLimit::Of(40)), std::nullopt, one) == "Sr1"); // one arm can't give 40 km/h
	CHECK(composed(proceed(SpeedLimit::Of(40)), std::nullopt, two) == "Sr3");
	CHECK(shown("Sr2", one).ahead.expect == Expect::unknown);
	// Sr3 at an entry signal holds over the whole route
	CHECK(shown("Sr3", two).scope == Scope::wholeRoute);
	CHECK(shown("Sr3", two).speed == SpeedLimit::Of(40));
}

TEST_CASE("Ie-1: the lamps lit are those the light events of the templates in the game data light")
{
	// scenery/pkp/semafory/ss5zpcpby.inc
	auto const five{mainHead("zpcpb")};
	struct Row
	{
		char const *name;
		std::vector<int> lamps;
	};
	std::vector<Row> const ss5zpcpb{{"S1", {0, 0, 1, 0, 0}},  {"S2", {1, 0, 0, 0, 0}},  {"S3", {2, 0, 0, 0, 0}},  {"S4", {0, 2, 0, 0, 0}},
	                                {"S5", {0, 1, 0, 0, 0}},  {"S10", {1, 0, 0, 1, 0}}, {"S11", {2, 0, 0, 1, 0}}, {"S12", {0, 2, 0, 1, 0}},
	                                {"S13", {0, 1, 0, 1, 0}}, {"Sz", {0, 0, 1, 0, 2}}};
	for (auto const &row : ss5zpcpb)
	{
		CAPTURE(row.name);
		CHECK(lampValues(ie1.LampsOf(Aspect{row.name}, five)) == row.lamps);
	}
	// ss4zcpby.inc: one orange lamp, the lower orange of S10 and the orange of S4 are the same
	auto const four{mainHead("zcpb")};
	CHECK(lampValues(ie1.LampsOf(Aspect{"S4"}, four)) == std::vector<int>{0, 0, 2, 0});
	CHECK(lampValues(ie1.LampsOf(Aspect{"S11"}, four)) == std::vector<int>{2, 0, 1, 0});
	// ss5xzcpby.inc: the chamber without a lamp has no place among the lamps
	CHECK(lampValues(ie1.LampsOf(Aspect{"S10"}, mainHead("xzcpb"))) == std::vector<int>{1, 0, 1, 0});
	// ss6zpcpb-zp.inc: S6 is S10 with the green stripe lit; ss6zpcpb ms2: the white lamp alone
	auto striped{mainHead("zpcpb", 'z')};
	striped.shunting = true;
	auto const s6{ie1.LampsOf(Aspect{"S6"}, striped)};
	CHECK(lampValues(s6) == std::vector<int>{1, 0, 0, 1, 0});
	CHECK(s6.stripe == LampState::on);
	CHECK(ie1.LampsOf(Aspect{"S10"}, striped).stripe == LampState::off);
	CHECK(lampValues(ie1.LampsOf(Aspect{"Ms2"}, striped)) == std::vector<int>{0, 0, 0, 0, 1});
	// an aspect the head can't show lights nothing
	CHECK(lampValues(ie1.LampsOf(Aspect{"S13"}, four)) == std::vector<int>{0, 0, 0, 0});
}

TEST_CASE("Ie-1: the system is found by its name")
{
	REQUIRE(Find("pl.ie1") != nullptr);
	CHECK(Find("pl.ie1")->Id() == "pl.ie1");
	CHECK(Find("xx.none") == nullptr);
}
