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
	stop
};

enum class Family
{
	stop, // S1, Sr1
	main, // S2 to S13a
	arm, // Sr2, Sr3
	substitute, // Sz
	shuntingPermitted, // Ms2
	shuntingForbidden, // Ms1
	distant, // Os1 to Os4
	repeater // Sp1 to Sp4
};

// a lamp an aspect lights, by its colour and place in the head: the upper orange is the first one from the top, the lower
// orange the last one, the same lamp on a head with one
enum class Role
{
	red,
	green,
	upperOrange,
	lowerOrange,
	white,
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
	int arms{0}; // the arms the semaphore needs for it
};

Lit lit(Role const Lamp, LampState const State = LampState::on)
{
	return {Lamp, State};
}

std::vector<AspectSpec> const &table()
{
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
	    {"Sp4", Family::repeater, SpeedClass::line, Column::v40or60, {lit(Role::upperOrange, blink), lit(Role::white)}}};
	return aspects;
}

AspectSpec const *specOf(std::string_view const Name)
{
	auto const found{std::ranges::find(table(), Name, &AspectSpec::name)};
	return found != table().end() ? &*found : nullptr;
}

AspectSpec const *specOf(Family const Kind, SpeedClass const Class, Column const Next)
{
	auto const found{std::ranges::find_if(table(), [Kind, Class, Next](AspectSpec const &Spec) { return Spec.family == Kind && Spec.speedClass == Class && Spec.column == Next; })};
	return found != table().end() ? &*found : nullptr;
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
	auto index{std::string_view::npos};
	switch (Lamp)
	{
	case Role::red:
		index = Letters.find('c');
		break;
	case Role::green:
		index = Letters.find('z');
		break;
	case Role::upperOrange:
		index = Letters.find('p');
		break;
	case Role::lowerOrange:
		index = Letters.rfind('p');
		break;
	case Role::white:
		index = Letters.find('b');
		break;
	case Role::blue:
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
	bool upper{false};
	bool lower{false};
	for (auto const &lamp : Spec.lamps)
	{
		if (false == chamberOf(letters, lamp.role).has_value())
			return false;
		upper = upper || lamp.role == Role::upperOrange;
		lower = lower || lamp.role == Role::lowerOrange;
	}
	// two orange lamps lit need two orange chambers
	if (upper && lower && chamberOf(letters, Role::upperOrange) == chamberOf(letters, Role::lowerOrange))
		return false;
	return Spec.stripe == '\0' || Spec.stripe == Signal.stripe;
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
	default:
		return Signal.kind == SignalKind::main || Signal.kind == SignalKind::block;
	}
}

bool canShow(AspectSpec const &Spec, Head const &Signal)
{
	if (false == showsFamily(Spec.family, Signal))
		return false;
	// a semaphore with arms: the aspects of the arms, the stop of the arm and the substitute signal by its white lamp
	if (Signal.arms > 0)
	{
		if (Spec.family == Family::substitute)
			return chamberOf(lampLetters(Signal), Role::white).has_value();
		return Spec.arms > 0 && Spec.arms <= Signal.arms;
	}
	return Spec.arms == 0 && hasLamps(Spec, Signal);
}

int classSpeed(SpeedClass const Class)
{
	switch (Class)
	{
	case SpeedClass::v100:
		return 100;
	case SpeedClass::v60:
		return 60;
	case SpeedClass::v40:
		return 40;
	default:
		return 0;
	}
}

SpeedClass classOf(SpeedLimit const &Speed)
{
	if (Speed.IsLine())
		return SpeedClass::line;
	if (*Speed.kmh >= 100)
		return SpeedClass::v100;
	if (*Speed.kmh >= 60)
		return SpeedClass::v60;
	return SpeedClass::v40;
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
	default:
		return Column::line;
	}
}

// the column of the next signal for the head; a signal of the four aspect block shows S3 when the next one shows S5
Column columnOf(std::optional<Indication> const &Next, Head const &Signal)
{
	if (false == Next.has_value())
		return Column::line;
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
		return {"Ms1"};
	if (Signal.arms > 0)
		return {"Sr1"};
	return {"S1"};
}

std::optional<Aspect> namedAspect(std::string_view const Name, Head const &Signal)
{
	auto const *spec{specOf(Name)};
	if (spec == nullptr || false == canShow(*spec, Signal))
		return std::nullopt;
	return Aspect{std::string{Name}};
}

// the first aspect the head can show, from the speed and the column asked towards the more restrictive ones; a less
// permissive aspect is always a safe one
AspectSpec const *bestAspect(Family const Kind, SpeedClass const Class, Column const Next, Head const &Signal)
{
	for (auto speed{static_cast<int>(Class)}; speed <= static_cast<int>(SpeedClass::v40); ++speed)
	{
		for (auto column{static_cast<int>(Next)}; column <= static_cast<int>(Column::stop); ++column)
		{
			auto const *spec{specOf(Kind, static_cast<SpeedClass>(speed), static_cast<Column>(column))};
			if (spec != nullptr && canShow(*spec, Signal))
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
	Indication result;
	switch (Signal.kind)
	{
	case SignalKind::shunting:
		result.train = Authority::none;
		result.shunting = Shunting::forbidden;
		break;
	case SignalKind::distant:
	case SignalKind::repeater:
		result.train = Authority::proceed;
		result.ahead = {Expect::stop};
		break;
	case SignalKind::block:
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
	if (Spec.speedClass == SpeedClass::line)
	{
		result.speed = SpeedLimit::Line();
		return result;
	}
	result.speed = SpeedLimit::Of(Shown.speedIndicator.value_or(classSpeed(Spec.speedClass)));
	// Sr3 at an entry or a route signal holds over the whole route (Ie-1 § 4 ust. 5 pkt 3)
	result.scope = (Spec.family == Family::arm && Signal.entry) ? Scope::wholeRoute : Scope::untilSwitchesCleared;
	return result;
}

Indication substituteIndication(Head const &Signal)
{
	Indication result;
	result.train = Authority::onSight;
	result.speed = SpeedLimit::Of(40);
	// Ie-1 § 4 ust. 13 pkt 18: on a line of the automatic block until a signal at proceed, else to the end of the switches
	result.scope = Signal.exitToAutomaticBlock ? Scope::untilSignalPassedAtProceed : Scope::untilSwitchesCleared;
	result.shunting = Shunting::forbidden;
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
	if (spec == nullptr || false == canShow(*spec, Signal))
		return Dark(Signal);
	switch (spec->family)
	{
	case Family::main:
	case Family::arm:
		return proceedIndication(*spec, Shown, Signal);
	case Family::substitute:
		return substituteIndication(Signal);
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
	switch (Asked.kind)
	{
	case IntentKind::substitute:
		return namedAspect("Sz", Signal);
	case IntentKind::shunting:
		return namedAspect("Ms2", Signal);
	case IntentKind::proceed:
		if (Signal.kind == SignalKind::shunting)
			return std::nullopt;
		return proceedAspect(Asked, Next, Signal);
	default:
		return stopAspect(Signal);
	}
}

Aspect PlIe1::Repeat(Indication const &Repeated, Head const &Signal) const
{
	auto const family{Signal.kind == SignalKind::repeater ? Family::repeater : Family::distant};
	auto const *spec{bestAspect(family, SpeedClass::line, columnOf(ExpectationOf(Repeated)), Signal)};
	if (spec != nullptr)
		return {std::string{spec->name}};
	return {family == Family::repeater ? "Sp1" : "Os1"};
}

Indication PlIe1::Dark(Head const &Signal) const
{
	return stopIndication(Signal);
}

Lamps PlIe1::LampsOf(Aspect const &Shown, Head const &Signal) const
{
	auto const letters{lampLetters(Signal)};
	Lamps result;
	result.lamps.assign(letters.size(), LampState::off);
	auto const *spec{specOf(Shown.name)};
	if (spec == nullptr || false == canShow(*spec, Signal))
		return result;
	for (auto const &lamp : spec->lamps)
	{
		if (auto const chamber{chamberOf(letters, lamp.role)}; chamber.has_value())
			result.lamps[*chamber] = lamp.state;
	}
	if (spec->stripe != '\0')
		result.stripe = LampState::on;
	return result;
}

} // namespace signalling
