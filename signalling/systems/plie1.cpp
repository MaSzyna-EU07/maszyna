/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "signalling/systems/plie1.h"

#include <algorithm>
#include <array>
#include <memory>
#include <string>
#include <vector>

namespace signalling {

namespace {

// the speed a light aspect gives from the signal on, and the column of annex 1 of Ie-1: what it tells of the next signal
enum class SpeedClass
{
	line,
	v100,
	v60,
	v40
};

enum class Column
{
	line,
	v100,
	v40or60,
	stop,
	proceed // the next one at proceed, its speed not told (Ie-1 § 19); never asked for, so never composed
};

enum class Family
{
	stop, // S1, Sr1
	absoluteStop, // S1a
	main, // S2 to S13a
	arm, // Sr2, Sr3
	substitute, // Sz
	shuntingPermitted, // Ms2
	shuntingForbidden, // Ms1
	distant, // Os1 to Os4, Od, Ot, On
	repeater, // Sp1 to Sp4
	crossing, // Osp1, Osp2
	blocking, // Z1, Z2
	hump // Rt1 to Rt5
};

// a lamp an aspect lights, by its colour and place in the head: the upper orange is the first one from the top, the lower
// orange the last one, the same lamp on a head with one
enum class Role
{
	red,
	lowerRed, // the last red lamp, the same as red on a head with one
	green, // the last green lamp: a green lit alone is the lowest one (the pctga heads zcz)
	upperGreen, // the first green lamp, the same as green on a head with one
	upperOrange,
	lowerOrange,
	white,
	lowerWhite, // the last white lamp, the same as white on a head with one
	blue
};

struct Lit
{
	Role role{Role::red};
	LampState state{LampState::on};
};

struct AspectSpec
{
	std::string_view name;
	Family family{Family::stop};
	SpeedClass speedClass{SpeedClass::line};
	Column column{Column::line};
	std::vector<Lit> lamps;
	char stripe{'\0'}; // the stripe the aspect lights, z green or p orange
	int arms{0}; // the arms the semaphore needs for it, the positions of a shaped warning disc
};

Lit lit(Role const Lamp, LampState const State = LampState::on)
{
	return {Lamp, State};
}

std::vector<AspectSpec> const &table()
{
	using enum Role;
	auto const blink{LampState::blink};
	static std::vector<AspectSpec> const aspects{
	    {"S1", Family::stop, SpeedClass::line, Column::stop, {lit(Role::red)}},
	    {"S2", Family::main, SpeedClass::line, Column::line, {lit(Role::green)}},
	    {"S3", Family::main, SpeedClass::line, Column::v100, {lit(Role::green, blink)}},
	    {"S4", Family::main, SpeedClass::line, Column::v40or60, {lit(Role::upperOrange, blink)}},
	    {"S5", Family::main, SpeedClass::line, Column::stop, {lit(Role::upperOrange)}},
	    {"S6", Family::main, SpeedClass::v100, Column::line, {lit(Role::green), lit(Role::lowerOrange)}, 'z'},
	    {"S7", Family::main, SpeedClass::v100, Column::v100, {lit(Role::green, blink), lit(Role::lowerOrange)}, 'z'},
	    {"S8", Family::main, SpeedClass::v100, Column::v40or60, {lit(Role::upperOrange, blink), lit(Role::lowerOrange)}, 'z'},
	    {"S9", Family::main, SpeedClass::v100, Column::stop, {lit(Role::upperOrange), lit(Role::lowerOrange)}, 'z'},
	    {"S10", Family::main, SpeedClass::v40, Column::line, {lit(Role::green), lit(Role::lowerOrange)}},
	    {"S11", Family::main, SpeedClass::v40, Column::v100, {lit(Role::green, blink), lit(Role::lowerOrange)}},
	    {"S12", Family::main, SpeedClass::v40, Column::v40or60, {lit(Role::upperOrange, blink), lit(Role::lowerOrange)}},
	    {"S13", Family::main, SpeedClass::v40, Column::stop, {lit(Role::upperOrange), lit(Role::lowerOrange)}},
	    {"S10a", Family::main, SpeedClass::v60, Column::line, {lit(Role::green), lit(Role::lowerOrange)}, 'p'},
	    {"S11a", Family::main, SpeedClass::v60, Column::v100, {lit(Role::green, blink), lit(Role::lowerOrange)}, 'p'},
	    {"S12a", Family::main, SpeedClass::v60, Column::v40or60, {lit(Role::upperOrange, blink), lit(Role::lowerOrange)}, 'p'},
	    {"S13a", Family::main, SpeedClass::v60, Column::stop, {lit(Role::upperOrange), lit(Role::lowerOrange)}, 'p'},
	    {"Sz", Family::substitute, SpeedClass::v40, Column::line, {lit(Role::red), lit(Role::white, blink)}},
	    {"Ms1", Family::shuntingForbidden, SpeedClass::line, Column::stop, {lit(Role::blue)}},
	    {"Ms2", Family::shuntingPermitted, SpeedClass::line, Column::line, {lit(Role::white)}},
	    {"Sr1", Family::stop, SpeedClass::line, Column::stop, {lit(Role::red)}, '\0', 1},
	    {"Sr2", Family::arm, SpeedClass::line, Column::line, {lit(Role::green)}, '\0', 1},
	    {"Sr3", Family::arm, SpeedClass::v40, Column::line, {lit(Role::green), lit(Role::lowerOrange)}, '\0', 2},
	    {"Os1", Family::distant, SpeedClass::line, Column::stop, {lit(Role::upperOrange)}},
	    {"Os2", Family::distant, SpeedClass::line, Column::line, {lit(Role::green)}},
	    {"Os3", Family::distant, SpeedClass::line, Column::v100, {lit(Role::green, blink)}},
	    {"Os4", Family::distant, SpeedClass::line, Column::v40or60, {lit(Role::upperOrange, blink)}},
	    {"Sp1", Family::repeater, SpeedClass::line, Column::stop, {lit(Role::upperOrange), lit(Role::white)}},
	    {"Sp2", Family::repeater, SpeedClass::line, Column::line, {lit(Role::green), lit(Role::white)}},
	    {"Sp3", Family::repeater, SpeedClass::line, Column::v100, {lit(Role::green, blink), lit(Role::white)}},
	    {"Sp4", Family::repeater, SpeedClass::line, Column::v40or60, {lit(Role::upperOrange, blink), lit(Role::white)}},
	    // Ie-1 § 18: stop, no passing at stop before a tunnel
	    {"S1a", Family::absoluteStop, SpeedClass::line, Column::stop, {lit(Role::red), lit(Role::lowerRed, blink)}},
	    // Ie-1 § 19: the old aspects, still allowed until revoked; never composed: S-odw1 tells no column asked for, the others
	    // need the lamps of the aspect of today of the same meaning and more
	    {"S-odw1", Family::main, SpeedClass::v40, Column::proceed, {lit(Role::upperGreen), lit(Role::green)}},
	    {"S-odw2", Family::main, SpeedClass::line, Column::v40or60, {lit(Role::upperOrange), lit(Role::green)}},
	    {"Os-odw", Family::distant, SpeedClass::line, Column::v40or60, {lit(Role::upperOrange), lit(Role::green)}},
	    {"Sp-odw", Family::repeater, SpeedClass::line, Column::v40or60, {lit(Role::upperOrange), lit(Role::white), lit(Role::green)}},
	    // Ie-1 § 6: the shaped warning discs; Od2 tells Sr2 or Sr3, read as reduced speed (Ir-1 § 64 ust. 7)
	    {"Od1", Family::distant, SpeedClass::line, Column::stop, {}, '\0', 1},
	    {"Od2", Family::distant, SpeedClass::line, Column::v40or60, {}, '\0', 1},
	    {"Ot1", Family::distant, SpeedClass::line, Column::stop, {}, '\0', 2},
	    {"Ot2", Family::distant, SpeedClass::line, Column::line, {}, '\0', 2},
	    {"Ot3", Family::distant, SpeedClass::line, Column::v40or60, {}, '\0', 2},
	    // the fixed disc: be able to stop before the signal, whatever it shows (Ie-1 § 6 ust. 10)
	    {"On", Family::distant, SpeedClass::line, Column::stop, {}},
	    // Ie-1 § 7: the warning disc of a level crossing
	    {"Osp1", Family::crossing, SpeedClass::line, Column::stop, {lit(Role::upperOrange), lit(Role::lowerOrange)}},
	    {"Osp2", Family::crossing, SpeedClass::line, Column::line, {lit(Role::white), lit(Role::lowerWhite)}},
	    // Ie-1 § 8: the shaped shunting disc; its night lamps belong to its model
	    {"M1", Family::shuntingForbidden, SpeedClass::line, Column::stop, {}},
	    {"M2", Family::shuntingPermitted, SpeedClass::line, Column::line, {}, '\0', 1},
	    // Ie-1 § 10: the blocking disc; Z2 lets the shunting go, and a train together with the signal at proceed
	    {"Z1", Family::blocking, SpeedClass::line, Column::stop, {}},
	    {"Z2", Family::blocking, SpeedClass::line, Column::line, {}, '\0', 1},
	    // Ie-1 § 8 ust. 11: the hump disc; Rt4 and Rt5 only with lights. the rows of its lights belong to its model
	    {"Rt1", Family::hump, SpeedClass::line, Column::stop, {}, '\0', 1},
	    {"Rt2", Family::hump, SpeedClass::line, Column::line, {}, '\0', 1},
	    {"Rt3", Family::hump, SpeedClass::line, Column::line, {}, '\0', 1},
	    {"Rt4", Family::hump, SpeedClass::line, Column::line, {}},
	    {"Rt5", Family::hump, SpeedClass::line, Column::line, {}}};
	return aspects;
}

AspectSpec const *specOf(std::string_view const Name)
{
	auto const found{std::ranges::find(table(), Name, &AspectSpec::name)};
	return found != table().end() ? std::to_address(found) : nullptr;
}

// the letters of the lamps of the head, the chambers without one left out
std::string lampLetters(Head const &Signal)
{
	std::string letters{Signal.lamps};
	std::erase(letters, 'x');
	return letters;
}

// the index of the lamp lighting the role among the lamps of the head; none where the head has none
std::optional<std::size_t> chamberOf(std::string_view const Letters, Role const Lamp)
{
	using enum Role;
	auto index{std::string_view::npos};
	switch (Lamp)
	{
	case red:
		index = Letters.find('c');
		break;
	case lowerRed:
		index = Letters.rfind('c');
		break;
	case green:
		index = Letters.rfind('z');
		break;
	case upperGreen:
		index = Letters.find('z');
		break;
	case upperOrange:
		index = Letters.find('p');
		break;
	case lowerOrange:
		index = Letters.rfind('p');
		break;
	case white:
		index = Letters.find('b');
		break;
	case lowerWhite:
		index = Letters.rfind('b');
		break;
	case blue:
		index = Letters.find('n');
		break;
	}
	if (index == std::string_view::npos)
		return std::nullopt;
	return index;
}

bool hasLamps(AspectSpec const &Spec, Head const &Signal)
{
	auto const letters{lampLetters(Signal)};
	std::vector<std::size_t> chambers;
	for (auto const &lamp : Spec.lamps)
	{
		auto const chamber{chamberOf(letters, lamp.role)};
		// two lamps of a colour lit need two chambers of it
		if (false == chamber.has_value() || std::ranges::find(chambers, *chamber) != chambers.end())
			return false;
		chambers.push_back(*chamber);
	}
	return Spec.stripe == '\0' || Signal.stripes.find(Spec.stripe) != std::string::npos;
}

// the head is of the kind which shows the aspects of the family
bool showsFamily(Family const Kind, Head const &Signal)
{
	switch (Kind)
	{
	case Family::distant:
		return Signal.kind == SignalKind::distant;
	case Family::repeater:
		return Signal.kind == SignalKind::repeater;
	case Family::shuntingForbidden:
		return Signal.kind == SignalKind::shunting;
	case Family::shuntingPermitted:
		return Signal.kind == SignalKind::shunting || (Signal.kind == SignalKind::main && Signal.shunting);
	case Family::absoluteStop:
		return Signal.kind == SignalKind::block;
	case Family::crossing:
		return Signal.kind == SignalKind::crossing;
	case Family::blocking:
		return Signal.kind == SignalKind::blocking;
	case Family::hump:
		return Signal.kind == SignalKind::hump;
	default:
		return Signal.kind == SignalKind::main || Signal.kind == SignalKind::block;
	}
}

// a shaped disc: a shunting one without lamps (M), a blocking one (Z), a hump one (Rt)
bool isDisc(AspectSpec const &Spec)
{
	using enum Family;
	return Spec.family == blocking || Spec.family == hump || ((Spec.family == shuntingForbidden || Spec.family == shuntingPermitted) && Spec.lamps.empty());
}

// a movable disc (arms 1) shows the aspects of its positions, a fixed one only its most restrictive; a hump disc with lights
// shows all of its aspects, a shaped one Rt1 to Rt3
bool discShows(AspectSpec const &Spec, Head const &Signal)
{
	if (Spec.family == Family::hump)
		return Signal.arms == 0 || Spec.arms > 0;
	return Signal.lamps.empty() && Spec.arms <= Signal.arms;
}

bool canShow(AspectSpec const &Spec, Head const &Signal)
{
	if (false == showsFamily(Spec.family, Signal))
		return false;
	if (isDisc(Spec))
		return discShows(Spec, Signal);
	// the substitute signal by its white lamp, on a head with lights, a stand-alone one or a semaphore with arms
	if (Spec.family == Family::substitute)
		return chamberOf(lampLetters(Signal), Role::white).has_value();
	// a shaped warning disc shows the aspects of its positions only
	if (Spec.family == Family::distant && (Spec.arms > 0 || Signal.arms > 0))
		return Spec.arms == Signal.arms;
	// a semaphore with arms: the aspects of the arms and the stop of the arm
	if (Signal.arms > 0)
		return Spec.arms > 0 && Spec.arms <= Signal.arms;
	// the fixed disc has no lamps, and a disc with lamps isn't one
	if (Spec.lamps.empty())
		return Signal.lamps.empty();
	return Spec.arms == 0 && hasLamps(Spec, Signal);
}

// the first aspect of the family, the speed and the column that the head can show
AspectSpec const *specOf(Family const Kind, SpeedClass const Class, Column const Next, Head const &Signal)
{
	auto const found{std::ranges::find_if(table(), [Kind, Class, Next, &Signal](AspectSpec const &Spec) { return Spec.family == Kind && Spec.speedClass == Class && Spec.column == Next && canShow(Spec, Signal); })};
	return found != table().end() ? std::to_address(found) : nullptr;
}

int classSpeed(SpeedClass const Class)
{
	using enum SpeedClass;
	switch (Class)
	{
	case v100:
		return 100;
	case v60:
		return 60;
	case v40:
		return 40;
	default:
		return 0;
	}
}

SpeedClass classOf(SpeedLimit const &Speed)
{
	using enum SpeedClass;
	if (Speed.IsLine())
		return line;
	if (*Speed.kmh >= 100)
		return v100;
	if (*Speed.kmh >= 60)
		return v60;
	return v40;
}

// S3 means the two blocks ahead are free, not a speed of 100 km/h at the next signal (Ie-1 § 4 ust. 13 pkt 3 lit. b)
bool twoBlocksMeaning(Head const &Signal)
{
	return (Signal.kind == SignalKind::block && false == Signal.lastAutomatic) || Signal.exitToAutomaticBlock;
}

Column columnOf(Expectation const &Ahead)
{
	switch (Ahead.expect)
	{
	case Expect::stop:
		return Column::stop;
	case Expect::speed:
		return Ahead.speed < 100 ? Column::v40or60 : Column::v100;
	case Expect::lineSpeed:
		return Column::line;
	default:
		// the next one says nothing of its speed (a shunting disc, a signal not interlocked): announce the stop
		return Column::stop;
	}
}

// the column of the next signal for the head; a signal of the four aspect block shows S3 when the next one shows S5. the
// next signal not known (not loaded, the end of the data): a head depending on it announces the stop, one not depending on
// it doesn't tell, its warning disc does
Column columnOf(std::optional<Indication> const &Next, Head const &Signal)
{
	if (false == Next.has_value())
		return Signal.dependentOnNext ? Column::stop : Column::line;
	auto const column{columnOf(ExpectationOf(*Next))};
	if (column == Column::line && Signal.fourAspectBlock && twoBlocksMeaning(Signal) && Next->ahead.expect == Expect::stop)
		return Column::v100;
	return column;
}

// the speed indicator lit to let the route go faster than the aspect gives (Ie-1 W21): the highest the head shows within
// the speed of the route
std::optional<int> speedIndicatorFor(SpeedLimit const &Route, SpeedClass const Class, Head const &Signal)
{
	if (Class == SpeedClass::line || Route.IsLine())
		return std::nullopt;
	std::optional<int> result;
	for (auto const speed : Signal.speedIndicators)
	{
		if (speed > classSpeed(Class) && speed <= *Route.kmh && speed > result.value_or(0))
			result = speed;
	}
	return result;
}

Aspect stopAspect(Head const &Signal)
{
	if (Signal.kind == SignalKind::shunting)
		return {Signal.lamps.empty() ? "M1" : "Ms1"};
	if (Signal.kind == SignalKind::blocking)
		return {"Z1"};
	if (Signal.kind == SignalKind::hump)
		return {"Rt1"};
	if (Signal.kind == SignalKind::crossing)
		return {"Osp1"};
	if (Signal.arms > 0)
		return {"Sr1"};
	return {"S1"};
}

std::optional<Aspect> namedAspect(std::string_view const Name, Head const &Signal)
{
	if (auto const *spec{specOf(Name)}; spec == nullptr || false == canShow(*spec, Signal))
		return std::nullopt;
	return Aspect{std::string{Name}};
}

// Ie-1 § 7: Osp2 when the route goes over a crossing whose devices work, else Osp1
Aspect crossingAspect(Intent const &Asked, Head const &Signal)
{
	if (auto aspect{Asked.kind == IntentKind::proceed ? namedAspect("Osp2", Signal) : std::nullopt}; aspect.has_value())
		return *aspect;
	return stopAspect(Signal);
}

// the first aspect the head can show, from the speed and the column asked towards the more restrictive ones; a less
// permissive aspect is always a safe one
AspectSpec const *bestAspect(Family const Kind, SpeedClass const Class, Column const Next, Head const &Signal)
{
	for (auto speed{static_cast<int>(Class)}; speed <= static_cast<int>(SpeedClass::v40); ++speed)
	{
		for (auto column{static_cast<int>(Next)}; column <= static_cast<int>(Column::stop); ++column)
		{
			if (auto const *spec{specOf(Kind, static_cast<SpeedClass>(speed), static_cast<Column>(column), Signal)}; spec != nullptr)
				return spec;
		}
	}
	return nullptr;
}

Aspect proceedAspect(Intent const &Asked, std::optional<Indication> const &Next, Head const &Signal)
{
	auto const arms{Signal.arms > 0};
	// the arms don't tell what the next signal shows
	auto const column{arms ? Column::line : columnOf(Next, Signal)};
	auto const *spec{bestAspect(arms ? Family::arm : Family::main, classOf(Asked.speed), column, Signal)};
	if (spec == nullptr)
		return stopAspect(Signal);
	Aspect result{std::string{spec->name}};
	result.speedIndicator = speedIndicatorFor(Asked.speed, spec->speedClass, Signal);
	result.leftTrack = Asked.leftTrack && Signal.leftTrackIndicator;
	return result;
}

Indication stopIndication(Head const &Signal)
{
	using enum SignalKind;
	Indication result;
	switch (Signal.kind)
	{
	case shunting:
		result.train = Authority::none;
		result.shunting = Shunting::forbidden;
		break;
	case distant:
	case repeater:
		result.train = Authority::proceed;
		result.ahead = {Expect::stop};
		break;
	case crossing:
		// Ie-1 § 7 ust. 5: dark until the head passes, as Osp1
		result.train = Authority::proceed;
		result.crossingSpeed = 20;
		break;
	case hump:
		result.train = Authority::none;
		result.shunting = Shunting::forbidden;
		result.hump = Hump::pushForbidden;
		break;
	case block:
		// Ie-1 § 4 ust. 16, Ir-1 § 32: stop, then on sight at 40 km/h until a signal at proceed
		result.train = Authority::stopThenOnSight;
		result.speed = SpeedLimit::Of(40);
		result.scope = Scope::untilSignalPassedAtProceed;
		result.shunting = Shunting::forbidden;
		result.freightMayPassAtStop = Signal.freightMayPassAtStop;
		break;
	default:
		result.shunting = Shunting::forbidden;
		break;
	}
	return result;
}

Expectation aheadOf(AspectSpec const &Spec, Aspect const &Shown, Head const &Signal)
{
	if (Spec.family == Family::arm)
		return {};
	// a signal not interlocked with the next one doesn't tell it; its warning disc does (Ie-1 § 4 ust. 13 pkt 2)
	if (Spec.column == Column::line && Spec.family == Family::main && false == Signal.dependentOnNext)
		return {};
	switch (Spec.column)
	{
	case Column::stop:
		return {Expect::stop};
	case Column::v100:
		if (Spec.name == "S3" && twoBlocksMeaning(Signal))
			return {Expect::lineSpeed, 0, 2};
		return {Expect::speed, Shown.speedIndicatorAhead.value_or(100)};
	case Column::v40or60:
		// 40 or 60 km/h: the lower one
		return {Expect::speed, Shown.speedIndicatorAhead.value_or(40)};
	case Column::proceed:
		return {Expect::proceed};
	default:
		return {Expect::lineSpeed};
	}
}

Indication proceedIndication(AspectSpec const &Spec, Aspect const &Shown, Head const &Signal)
{
	Indication result;
	result.train = Authority::proceed;
	result.ahead = aheadOf(Spec, Shown, Signal);
	result.shunting = Shunting::forbidden;
	result.leftTrack = Shown.leftTrack;
	result.shortBlock = Signal.shortBlock;
	result.shortBlockAfterNext = Signal.shortBlockAfterNext;
	if (Spec.speedClass == SpeedClass::line)
	{
		result.speed = SpeedLimit::Line();
		return result;
	}
	// W21 lit with the aspect, or as a plate, lets the train go faster than the aspect; the signal in the rear still announces
	// the aspect
	auto const aspectSpeed{classSpeed(Spec.speedClass)};
	auto const raised{std::max(Shown.speedIndicator.value_or(0), Signal.speedPlate.value_or(0))};
	result.speed = SpeedLimit::Of(std::max(aspectSpeed, raised));
	if (raised > aspectSpeed)
		result.announced = SpeedLimit::Of(aspectSpeed);
	// Sr3 at an entry or a route signal holds over the whole route (Ie-1 § 4 ust. 5 pkt 3)
	result.scope = (Spec.family == Family::arm && Signal.entry) ? Scope::wholeRoute : Scope::untilSwitchesCleared;
	return result;
}

// how far the substitute signal holds (Ie-1 § 4 ust. 13 pkt 18, Ir-1 § 63): onto the automatic block until a signal at
// proceed, from an exit signal onto another line to the end of the switches, else to the next signal
Scope substituteScope(Head const &Signal)
{
	if (Signal.exitToAutomaticBlock || Signal.kind == SignalKind::block)
		return Scope::untilSignalPassedAtProceed;
	if (Signal.exit)
		return Scope::untilSwitchesCleared;
	return Scope::untilNextSignal;
}

Indication substituteIndication(Aspect const &Shown, Head const &Signal)
{
	Indication result;
	result.train = Authority::onSight;
	result.speed = SpeedLimit::Of(40);
	result.scope = substituteScope(Signal);
	result.shunting = Shunting::forbidden;
	result.leftTrack = Shown.leftTrack;
	return result;
}

// the hump disc: what it bids and the speed of the pushing (Ie-1 § 8 ust. 11)
Indication humpIndication(std::string_view const Name, Head const &Signal)
{
	using enum Hump;
	struct HumpAspect
	{
		std::string_view name;
		Hump bids{pushForbidden};
		std::optional<int> speed;
	};
	static std::array<HumpAspect, 4> const aspects{{{"Rt2", pushSlowly, 3}, {"Rt3", pushModerately, 5}, {"Rt4", pullBack, std::nullopt}, {"Rt5", closeUp, 15}}};
	auto const found{std::ranges::find(aspects, Name, &HumpAspect::name)};
	if (found == aspects.end())
		return stopIndication(Signal);
	Indication result;
	result.train = Authority::none;
	result.shunting = Shunting::permitted;
	result.hump = found->bids;
	result.shuntingSpeed = found->speed;
	return result;
}

std::optional<Aspect> humpAspect(Hump const Bids, Head const &Signal)
{
	using enum Hump;
	switch (Bids)
	{
	case pushSlowly:
		return namedAspect("Rt2", Signal);
	case pushModerately:
		// pushing slowly is the safe one where the disc can't bid the moderate speed
		if (auto aspect{namedAspect("Rt3", Signal)}; aspect.has_value())
			return aspect;
		return namedAspect("Rt2", Signal);
	case pullBack:
		return namedAspect("Rt4", Signal);
	case closeUp:
		return namedAspect("Rt5", Signal);
	default:
		return Aspect{"Rt1"};
	}
}

// the aspect letting the shunting go, by the kind of the head
std::optional<Aspect> shuntingAspect(Intent const &Asked, Head const &Signal)
{
	switch (Signal.kind)
	{
	case SignalKind::blocking:
		return namedAspect("Z2", Signal);
	case SignalKind::hump:
		if (Asked.hump.has_value())
			return humpAspect(*Asked.hump, Signal);
		return std::nullopt;
	case SignalKind::shunting:
		if (Signal.lamps.empty())
			return namedAspect("M2", Signal);
		return namedAspect("Ms2", Signal);
	default:
		return namedAspect("Ms2", Signal);
	}
}

// the hand signals of the shunting (Ie-1 § 12 ust. 7)
struct HandSignalName
{
	std::string_view name;
	ShuntOrder order{ShuntOrder::stop};
};

std::array<HandSignalName, 6> const handSignals{{{"Rm1", ShuntOrder::towardsGiver}, {"Rm2", ShuntOrder::awayFromGiver}, {"Rm3", ShuntOrder::slowDown}, {"Rm4", ShuntOrder::stop}, {"Rm5", ShuntOrder::release}, {"Rm6", ShuntOrder::pressUp}}};

Indication crossingIndication(AspectSpec const &Spec)
{
	Indication result;
	result.train = Authority::proceed;
	if (Spec.column == Column::stop)
		result.crossingSpeed = 20;
	return result;
}

} // namespace

bool PlIe1::CanShow(std::string_view const Name, Head const &Signal) const
{
	auto const *spec{specOf(Name)};
	return spec != nullptr && canShow(*spec, Signal);
}

Indication PlIe1::Interpret(Aspect const &Shown, Head const &Signal) const
{
	auto const *spec{specOf(Shown.name)};
	// an aspect the head can't show is a doubtful one (Ie-1 § 3 ust. 7 to 9)
	if (Signal.cancelled)
		return Dark(Signal);
	if (spec == nullptr || false == canShow(*spec, Signal))
		return Dark(Signal);
	switch (spec->family)
	{
	case Family::main:
	case Family::arm:
		return proceedIndication(*spec, Shown, Signal);
	case Family::substitute:
		return substituteIndication(Shown, Signal);
	case Family::crossing:
		return crossingIndication(*spec);
	case Family::hump:
		return humpIndication(spec->name, Signal);
	case Family::blocking: {
		if (spec->column == Column::stop)
			return stopIndication(Signal);
		// Z2 speaks to the shunting; a train goes by the signal at proceed it is shown with (Ie-1 § 10 ust. 4)
		Indication result;
		result.train = Authority::none;
		result.shunting = Shunting::permitted;
		return result;
	}
	case Family::absoluteStop: {
		// Ie-1 § 18: on only when the signal is off and the dispatcher lets the train in
		Indication result;
		result.shunting = Shunting::forbidden;
		return result;
	}
	case Family::shuntingPermitted: {
		Indication result;
		result.train = Signal.kind == SignalKind::shunting ? Authority::none : Authority::stop;
		result.shunting = Shunting::permitted;
		return result;
	}
	case Family::distant:
	case Family::repeater: {
		Indication result;
		result.train = Authority::proceed;
		result.ahead = aheadOf(*spec, Shown, Signal);
		return result;
	}
	default:
		return stopIndication(Signal);
	}
}

std::optional<Aspect> PlIe1::Compose(Intent const &Asked, std::optional<Indication> const &Next, Head const &Signal) const
{
	if (Signal.kind == SignalKind::distant || Signal.kind == SignalKind::repeater)
		return Repeat(Next.value_or(Indication{}), Signal);
	if (Signal.kind == SignalKind::crossing)
		return crossingAspect(Asked, Signal);
	switch (Asked.kind)
	{
	case IntentKind::substitute:
		if (auto aspect{namedAspect("Sz", Signal)}; aspect.has_value())
		{
			// W24 lights with Sz too (Ie-1 § 17 ust. 15 pkt 27 lit. c)
			aspect->leftTrack = Asked.leftTrack && Signal.leftTrackIndicator;
			return aspect;
		}
		return std::nullopt;
	case IntentKind::shunting:
		return shuntingAspect(Asked, Signal);
	case IntentKind::proceed:
		if (Signal.kind == SignalKind::shunting)
			return std::nullopt;
		return proceedAspect(Asked, Next, Signal);
	default:
		if (auto aspect{Asked.absolute ? namedAspect("S1a", Signal) : std::nullopt}; aspect.has_value())
			return aspect;
		return stopAspect(Signal);
	}
}

Aspect PlIe1::Repeat(Indication const &Repeated, Head const &Signal) const
{
	auto const family{Signal.kind == SignalKind::repeater ? Family::repeater : Family::distant};
	if (auto const *spec{bestAspect(family, SpeedClass::line, columnOf(ExpectationOf(Repeated)), Signal)}; spec != nullptr)
		return {std::string{spec->name}};
	return {family == Family::repeater ? "Sp1" : "Os1"};
}

Indication PlIe1::Dark(Head const &Signal) const
{
	// a cancelled signal doesn't apply (Ie-1 § 3 ust. 11, W31)
	if (Signal.cancelled)
	{
		Indication result;
		result.train = Authority::none;
		return result;
	}
	// the last block signal dark: W18 bids the speed to stop before an obstacle or the entry signal at stop, no stop at it
	// (Ie-1 § 17 ust. 15 pkt 20 lit. b)
	if (Signal.kind == SignalKind::block && Signal.lastAutomatic)
	{
		Indication result;
		result.train = Authority::onSight;
		result.ahead = {Expect::stop};
		result.shunting = Shunting::forbidden;
		return result;
	}
	return stopIndication(Signal);
}

Lamps PlIe1::LampsOf(Aspect const &Shown, Head const &Signal) const
{
	auto const letters{lampLetters(Signal)};
	Lamps result;
	result.lamps.assign(letters.size(), LampState::off);
	result.stripes.assign(Signal.stripes.size(), LampState::off);
	auto const *spec{specOf(Shown.name)};
	if (spec == nullptr || false == canShow(*spec, Signal))
		return result;
	for (auto const &lamp : spec->lamps)
	{
		if (auto const chamber{chamberOf(letters, lamp.role)}; chamber.has_value())
			result.lamps[*chamber] = lamp.state;
	}
	result.stripes.assign(Signal.stripes.size(), LampState::off);
	if (auto const stripe{Signal.stripes.find(spec->stripe)}; spec->stripe != '\0' && stripe != std::string::npos)
		result.stripes[stripe] = LampState::on;
	return result;
}

std::optional<ShuntOrder> PlIe1::HandSignal(std::string_view const Name) const
{
	auto const found{std::ranges::find(handSignals, Name, &HandSignalName::name)};
	if (found == handSignals.end())
		return std::nullopt;
	return found->order;
}

std::optional<std::string_view> PlIe1::HandSignalOf(ShuntOrder const Order) const
{
	auto const found{std::ranges::find(handSignals, Order, &HandSignalName::order)};
	if (found == handSignals.end())
		return std::nullopt;
	return found->name;
}

} // namespace signalling
