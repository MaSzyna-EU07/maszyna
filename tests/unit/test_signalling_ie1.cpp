#include "stdafx.h"
#include "doctest.h"

#include "signalling/systems/plie1.h"

#include <array>
#include <chrono>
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
	if (Stripe != '\0')
		head.stripes = std::string(1, Stripe);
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
	// an entry or a route signal: to the next signal (Ie-1 § 4 ust. 13 pkt 18 lit. a); an exit onto a line without the
	// automatic block: to the end of the switches (lit. b); onto the automatic block: until a signal at proceed
	CHECK(substitute.scope == Scope::untilNextSignal);
	auto exit{head};
	exit.exit = true;
	CHECK(shown("Sz", exit).scope == Scope::untilSwitchesCleared);
	exit.exitToAutomaticBlock = true;
	CHECK(shown("Sz", exit).scope == Scope::untilSignalPassedAtProceed);
	// W24 lights with Sz (Ie-1 § 17 ust. 15 pkt 27 lit. c)
	auto leftTrack{head};
	leftTrack.leftTrackIndicator = true;
	Intent substituteLeft;
	substituteLeft.kind = IntentKind::substitute;
	substituteLeft.leftTrack = true;
	auto const sz{ie1.Compose(substituteLeft, std::nullopt, leftTrack)};
	REQUIRE(sz.has_value());
	CHECK(sz->leftTrack);
	CHECK(ie1.Interpret(*sz, leftTrack).leftTrack);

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
	// the last one dark: on sight to the entry signal, no stop at it (Ie-1 § 17 ust. 15 pkt 20 lit. b)
	block.lastAutomatic = true;
	CHECK(ie1.Dark(block).train == Authority::onSight);
	CHECK(ie1.Dark(block).ahead.expect == Expect::stop);
	CHECK(shown("S1", block).train == Authority::stopThenOnSight);
	// a cancelled signal doesn't apply (W31)
	auto cancelled{head};
	cancelled.cancelled = true;
	CHECK(ie1.Dark(cancelled).train == Authority::none);
	CHECK(shown("S2", cancelled).train == Authority::none);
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
	// the next signal not known: a head depending on it announces the stop; one not depending on it shows S10, and its
	// warning disc tells of the next one (S10 "if dependent")
	CHECK(composed(proceed(SpeedLimit::Of(40)), std::nullopt, head) == "S13");
	auto independent{head};
	independent.dependentOnNext = false;
	CHECK(composed(proceed(SpeedLimit::Of(40)), std::nullopt, independent) == "S10");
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

TEST_CASE("Ie-1: W21 lit or as a plate raises the speed, the signal in the rear announces the aspect")
{
	// lit: a head without the stripe goes 100 km/h only as S10 with W21 "10"
	auto lit{mainHead("zpcpb")};
	lit.speedIndicators = {100};
	auto const aspect{ie1.Compose(proceed(SpeedLimit::Of(100)), proceeding(SpeedLimit::Line()), lit)};
	REQUIRE(aspect.has_value());
	CHECK(aspect->name == "S10");
	CHECK(aspect->speedIndicator == 100);
	auto const raised{ie1.Interpret(*aspect, lit)};
	CHECK(raised.speed == SpeedLimit::Of(100));
	CHECK(raised.announced == SpeedLimit::Of(40));
	// the signal and the distant disc in the rear announce S10, not 100 km/h (W21a only in pilot projects)
	CHECK(composed(proceed(SpeedLimit::Line()), raised, mainHead("zpcpb")) == "S4");
	CHECK(ie1.Repeat(raised, kindHead(SignalKind::distant, "zp")).name == "Os4");
	// a plate: every aspect of a lower speed goes at its speed, the others as they are
	auto plate{mainHead("zpcpb", 'p')};
	plate.speedPlate = 50;
	auto const s10{ie1.Interpret(Aspect{"S10"}, plate)};
	CHECK(s10.speed == SpeedLimit::Of(50));
	CHECK(s10.announced == SpeedLimit::Of(40));
	auto const s10a{ie1.Interpret(Aspect{"S10a"}, plate)};
	CHECK(s10a.speed == SpeedLimit::Of(60));
	CHECK_FALSE(s10a.announced.has_value());
	CHECK(ie1.Interpret(Aspect{"S2"}, plate).speed == SpeedLimit::Line());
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
	CHECK(s6.stripes == std::vector{LampState::on});
	CHECK(ie1.LampsOf(Aspect{"S10"}, striped).stripes == std::vector{LampState::off});
	CHECK(lampValues(ie1.LampsOf(Aspect{"Ms2"}, striped)) == std::vector<int>{0, 0, 0, 0, 1});
	// an aspect the head can't show lights nothing
	CHECK(lampValues(ie1.LampsOf(Aspect{"S13"}, four)) == std::vector<int>{0, 0, 0, 0});
}

TEST_CASE("Ie-1: S1a stops before a tunnel without passing on sight")
{
	// sbl4_s1a.inc: zcpc, S1 the upper red lamp, S1a with the lower one flashing
	auto const tunnel{kindHead(SignalKind::block, "zcpc")};
	Intent absolute;
	absolute.absolute = true;
	CHECK(composed(absolute, std::nullopt, tunnel) == "S1a");
	CHECK(composed(Intent{}, std::nullopt, tunnel) == "S1");
	CHECK(lampValues(ie1.LampsOf(Aspect{"S1"}, tunnel)) == std::vector<int>{0, 1, 0, 0});
	CHECK(lampValues(ie1.LampsOf(Aspect{"S1a"}, tunnel)) == std::vector<int>{0, 1, 0, 2});
	auto const s1a{ie1.Interpret(Aspect{"S1a"}, tunnel)};
	CHECK(s1a.train == Authority::stop);
	CHECK_FALSE(s1a.freightMayPassAtStop);
	CHECK(ie1.Interpret(Aspect{"S1"}, tunnel).train == Authority::stopThenOnSight);
	// a head with one red lamp can't show it and stays at S1
	CHECK(composed(absolute, std::nullopt, kindHead(SignalKind::block, "zcp")) == "S1");
	CHECK_FALSE(ie1.CanShow("S1a", mainHead("zcpc")));
}

TEST_CASE("Ie-1: the old aspects of § 19 are read, never composed")
{
	// two green lamps: reduced speed, the next signal at proceed, its speed not told
	auto const twoGreens{mainHead("zcz")};
	auto const odw1{ie1.Interpret(Aspect{"S-odw1"}, twoGreens)};
	CHECK(odw1.train == Authority::proceed);
	CHECK(odw1.speed == SpeedLimit::Of(40));
	CHECK(odw1.ahead.expect == Expect::proceed);
	CHECK(lampValues(ie1.LampsOf(Aspect{"S-odw1"}, twoGreens)) == std::vector<int>{1, 0, 1});
	CHECK_FALSE(ie1.CanShow("S-odw1", mainHead("zcp")));
	// green under orange: line speed, the next one at reduced speed
	auto const odw2{ie1.Interpret(Aspect{"S-odw2"}, mainHead("pcz"))};
	CHECK(odw2.speed == SpeedLimit::Line());
	CHECK(odw2.ahead.expect == Expect::speed);
	CHECK(odw2.ahead.speed == 40);
	CHECK(ie1.Interpret(Aspect{"Os-odw"}, kindHead(SignalKind::distant, "pz")).ahead.speed == 40);
	CHECK(ie1.Interpret(Aspect{"Sp-odw"}, kindHead(SignalKind::repeater, "pbz")).ahead.speed == 40);
	// the aspects of today come first
	CHECK(composed(proceed(SpeedLimit::Line()), proceeding(SpeedLimit::Of(40)), mainHead("pcz")) == "S4");
	CHECK(ie1.Repeat(proceeding(SpeedLimit::Of(40)), kindHead(SignalKind::repeater, "pbz")).name == "Sp4");
}

TEST_CASE("Ie-1: a signal not interlocked with the next one doesn't tell it, W19 and W20 warn of a short block")
{
	auto head{mainHead("zpcpb")};
	CHECK(shown("S2", head).ahead.expect == Expect::lineSpeed);
	CHECK(shown("S10", head).ahead.expect == Expect::lineSpeed);
	head.dependentOnNext = false;
	CHECK(shown("S2", head).ahead.expect == Expect::unknown);
	CHECK(shown("S10", head).ahead.expect == Expect::unknown);
	CHECK(shown("S5", head).ahead.expect == Expect::stop);
	// the signal in the rear of one that tells nothing announces the stop
	Indication shunting;
	shunting.train = Authority::none;
	CHECK(composed(proceed(SpeedLimit::Line()), shunting, mainHead("zpcpb")) == "S5");
	head.shortBlock = true;
	head.shortBlockAfterNext = true;
	CHECK(shown("S5", head).shortBlock);
	CHECK(shown("S5", head).shortBlockAfterNext);
}

TEST_CASE("Ie-1: the shaped and the fixed warning discs")
{
	auto twoPositions{kindHead(SignalKind::distant, "")};
	twoPositions.arms = 1;
	CHECK(ie1.Repeat(atStop(), twoPositions).name == "Od1");
	// Od2 tells Sr2 or Sr3: reduced speed until the signal is seen (Ir-1 § 64 ust. 7)
	CHECK(ie1.Repeat(proceeding(SpeedLimit::Line()), twoPositions).name == "Od2");
	CHECK(ie1.Interpret(Aspect{"Od2"}, twoPositions).ahead == Expectation{Expect::speed, 40});
	auto threePositions{kindHead(SignalKind::distant, "")};
	threePositions.arms = 2;
	CHECK(ie1.Repeat(atStop(), threePositions).name == "Ot1");
	CHECK(ie1.Repeat(proceeding(SpeedLimit::Line()), threePositions).name == "Ot2");
	CHECK(ie1.Repeat(proceeding(SpeedLimit::Of(40)), threePositions).name == "Ot3");
	CHECK_FALSE(ie1.CanShow("Od1", threePositions));
	CHECK_FALSE(ie1.CanShow("Os1", twoPositions));
	// the fixed disc: always ready to stop
	auto const fixed{kindHead(SignalKind::distant, "")};
	CHECK(ie1.Repeat(proceeding(SpeedLimit::Line()), fixed).name == "On");
	CHECK(ie1.Interpret(Aspect{"On"}, fixed).ahead.expect == Expect::stop);
	CHECK_FALSE(ie1.CanShow("On", kindHead(SignalKind::distant, "zp")));
}

TEST_CASE("Ie-1: the warning disc of a level crossing, the stand-alone substitute signal, two stripes")
{
	// tsosp.inc: bbpp, Osp1 the two orange lamps, Osp2 the two white ones
	auto const disc{kindHead(SignalKind::crossing, "bbpp")};
	CHECK(lampValues(ie1.LampsOf(Aspect{"Osp1"}, disc)) == std::vector<int>{0, 0, 1, 1});
	CHECK(lampValues(ie1.LampsOf(Aspect{"Osp2"}, disc)) == std::vector<int>{1, 1, 0, 0});
	CHECK(ie1.Interpret(Aspect{"Osp1"}, disc).crossingSpeed == 20);
	CHECK_FALSE(ie1.Interpret(Aspect{"Osp2"}, disc).crossingSpeed.has_value());
	// dark until the head passes: as Osp1 (Ie-1 § 7 ust. 5)
	CHECK(ie1.Dark(disc).crossingSpeed == 20);
	// the route over a crossing whose devices work: Osp2; else Osp1
	CHECK(composed(proceed(SpeedLimit::Line()), std::nullopt, disc) == "Osp2");
	CHECK(composed(Intent{}, std::nullopt, disc) == "Osp1");
	CHECK(composed(proceed(SpeedLimit::Line()), std::nullopt, kindHead(SignalKind::crossing, "pp")) == "Osp1");
	CHECK(ie1.Dark(disc).train == Authority::proceed);
	// szi.inc: a white lamp alone
	auto const substitute{mainHead("b")};
	REQUIRE(ie1.CanShow("Sz", substitute));
	CHECK(lampValues(ie1.LampsOf(Aspect{"Sz"}, substitute)) == std::vector<int>{2});
	// ss6zpcpb-zpy.inc: both stripes, each lit with its aspects
	auto both{mainHead("zpcpb")};
	both.stripes = "zp";
	CHECK(ie1.LampsOf(Aspect{"S6"}, both).stripes == std::vector{LampState::on, LampState::off});
	CHECK(ie1.LampsOf(Aspect{"S10a"}, both).stripes == std::vector{LampState::off, LampState::on});
	CHECK(ie1.LampsOf(Aspect{"S10"}, both).stripes == std::vector{LampState::off, LampState::off});
	// ss3zczi.inc: S2 by the lower green, the upper one only with the old two greens
	CHECK(lampValues(ie1.LampsOf(Aspect{"S2"}, mainHead("zcz"))) == std::vector<int>{0, 0, 1});
}

TEST_CASE("Ie-1: the system is found by its name")
{
	REQUIRE(Find("pl.ie1") != nullptr);
	CHECK(Find("pl.ie1")->Id() == "pl.ie1");
	CHECK(Find("xx.none") == nullptr);
}

TEST_CASE("Ie-1: the shaped shunting disc, the blocking disc and the hump disc")
{
	Intent shunt;
	shunt.kind = IntentKind::shunting;
	Intent const stop;
	// mk1.inc: the shaped shunting disc, no lamps; one fixed at M1 can't let the shunting go
	auto shaped{kindHead(SignalKind::shunting, "")};
	shaped.arms = 1;
	CHECK(composed(shunt, std::nullopt, shaped) == "M2");
	CHECK(composed(stop, std::nullopt, shaped) == "M1");
	CHECK(shown("M2", shaped).shunting == Shunting::permitted);
	CHECK(shown("M2", shaped).train == Authority::none);
	CHECK(shown("M1", shaped).shunting == Shunting::forbidden);
	CHECK(shown("Ms2", shaped).shunting == Shunting::forbidden);
	auto const fixedShunting{kindHead(SignalKind::shunting, "")};
	CHECK(composed(shunt, std::nullopt, fixedShunting) == "none");
	CHECK(composed(shunt, std::nullopt, kindHead(SignalKind::shunting, "nb")) == "Ms2");
	CHECK(shown("M2", kindHead(SignalKind::shunting, "nb")).shunting == Shunting::forbidden);

	// tzm.inc: the blocking disc stops trains and shunting at Z1; Z2 lets the shunting go and leaves the trains to the signal
	auto blocking{kindHead(SignalKind::blocking, "")};
	blocking.arms = 1;
	CHECK(composed(shunt, std::nullopt, blocking) == "Z2");
	CHECK(composed(stop, std::nullopt, blocking) == "Z1");
	CHECK(shown("Z1", blocking).train == Authority::stop);
	CHECK(shown("Z1", blocking).shunting == Shunting::forbidden);
	CHECK(shown("Z2", blocking).train == Authority::none);
	CHECK(shown("Z2", blocking).shunting == Shunting::permitted);
	// z1_srk.inc: fixed at Z1 before a buffer stop
	auto const bufferStop{kindHead(SignalKind::blocking, "")};
	CHECK(composed(shunt, std::nullopt, bufferStop) == "none");
	CHECK(shown("Z2", bufferStop).train == Authority::stop);
	CHECK(ie1.Dark(blocking).train == Authority::stop);

	// the hump disc with lights shows Rt1 to Rt5, the shaped one Rt1 to Rt3
	auto const lit{kindHead(SignalKind::hump, "")};
	auto armed{kindHead(SignalKind::hump, "")};
	armed.arms = 1;
	auto humping{shunt};
	humping.hump = Hump::pushSlowly;
	CHECK(composed(humping, std::nullopt, lit) == "Rt2");
	CHECK(shown("Rt2", lit).hump == Hump::pushSlowly);
	CHECK(shown("Rt2", lit).shuntingSpeed == 3);
	humping.hump = Hump::pushModerately;
	CHECK(composed(humping, std::nullopt, armed) == "Rt3");
	CHECK(shown("Rt3", armed).shuntingSpeed == 5);
	humping.hump = Hump::closeUp;
	CHECK(composed(humping, std::nullopt, lit) == "Rt5");
	CHECK(composed(humping, std::nullopt, armed) == "none");
	CHECK(shown("Rt5", lit).shuntingSpeed == 15);
	CHECK(shown("Rt5", lit).shunting == Shunting::permitted);
	humping.hump = Hump::pullBack;
	CHECK(composed(humping, std::nullopt, lit) == "Rt4");
	CHECK_FALSE(shown("Rt4", lit).shuntingSpeed.has_value());
	// Rt4 on a shaped disc is doubtful: no pushing
	CHECK(shown("Rt4", armed).hump == Hump::pushForbidden);
	CHECK(shown("Rt4", armed).shunting == Shunting::forbidden);
	CHECK(composed(stop, std::nullopt, lit) == "Rt1");
	CHECK(shown("Rt1", lit).hump == Hump::pushForbidden);
	CHECK(ie1.Dark(lit).hump == Hump::pushForbidden);
	CHECK(composed(shunt, std::nullopt, lit) == "none");
}

namespace {

// an edition of Ie-1 for the choice of the edition only: it means nothing
class DatedIe1 final : public SignallingSystem
{
  public:
	DatedIe1(std::chrono::year_month_day const From, std::optional<std::chrono::year_month_day> const To) : from{From}, to{To} {}
	std::string_view Id() const override { return "pl.ie1"; }
	std::chrono::year_month_day ValidFrom() const override { return from; }
	std::optional<std::chrono::year_month_day> ValidTo() const override { return to; }
	bool CanShow(std::string_view, Head const &) const override { return false; }
	Indication Interpret(Aspect const &, Head const &) const override { return {}; }
	std::optional<Aspect> Compose(Intent const &, std::optional<Indication> const &, Head const &) const override { return std::nullopt; }
	Aspect Repeat(Indication const &, Head const &) const override { return {}; }
	Indication Dark(Head const &) const override { return {}; }
	Lamps LampsOf(Aspect const &, Head const &) const override { return {}; }
	std::optional<ShuntOrder> HandSignal(std::string_view) const override { return std::nullopt; }
	std::optional<std::string_view> HandSignalOf(ShuntOrder) const override { return std::nullopt; }

  private:
	std::chrono::year_month_day from;
	std::optional<std::chrono::year_month_day> to;
};

} // namespace

TEST_CASE("Ie-1: the edition is chosen by the day of the scenery")
{
	using std::chrono::year;
	using std::chrono::April;
	using std::chrono::January;
	using std::chrono::March;
	auto const *current{Find("pl.ie1")};
	REQUIRE(current != nullptr);
	CHECK(current->ValidFrom() == year{2026} / January / 17);
	CHECK_FALSE(current->ValidTo().has_value());
	// one edition known: every day gets it
	CHECK(Find("pl.ie1", year{1995} / January / 1) == current);
	CHECK(Find("xx.none", year{2026} / January / 17) == nullptr);

	DatedIe1 const older{year{2020} / January / 1, year{2026} / January / 16};
	std::array<SignallingSystem const *, 2> const editions{current, &older};
	CHECK(EditionOn(editions, "pl.ie1", year{2026} / January / 16) == &older);
	CHECK(EditionOn(editions, "pl.ie1", year{2026} / January / 17) == current);
	CHECK(EditionOn(editions, "pl.ie1", year{2040} / January / 1) == current);
	// before the oldest edition known, the oldest one
	CHECK(EditionOn(editions, "pl.ie1", year{1995} / January / 1) == &older);
	CHECK(EditionOn(editions, "xx.none", year{2026} / January / 17) == nullptr);
	// an amendment for a while, ended with nothing after it: the edition still in force holds again
	DatedIe1 const forAWhile{year{2026} / March / 1, year{2026} / March / 31};
	std::array<SignallingSystem const *, 3> const amended{current, &older, &forAWhile};
	CHECK(EditionOn(amended, "pl.ie1", year{2026} / March / 15) == &forAWhile);
	CHECK(EditionOn(amended, "pl.ie1", year{2026} / April / 10) == current);
	// every edition ended: the newest one begun
	std::array<SignallingSystem const *, 1> const ended{&older};
	CHECK(EditionOn(ended, "pl.ie1", year{2030} / January / 1) == &older);
}
