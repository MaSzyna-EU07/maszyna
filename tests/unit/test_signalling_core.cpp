#include "stdafx.h"
#include "doctest.h"

#include "signalling/systems/plie1.h"

#include <algorithm>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

// the core of the signals, which belongs to no country (signalling/indication.h): the restrictions of the speed and the
// speed in force; and a sketch of the German signalling (DS 301, Ks signals) as a second system, to show the core needs
// nothing Polish to carry it

namespace {

using namespace signalling;

// a part of the Ks signalling of the DB: Ks1 with the speed indicator Zs3, Ks1 flashing with the announcing one Zs3v, Ks2,
// Hp0, Sh1 lit at Hp0, the substitute signal Zs1. made only as far as the tests need it
class KsSketch final : public SignallingSystem
{
  public:
	std::string_view Id() const override { return "de.ds301.sketch"; }
	// the sketch follows no edition of DS 301
	std::chrono::year_month_day ValidFrom() const override { return std::chrono::year{2026} / std::chrono::January / 1; }

	bool CanShow(std::string_view const Name, Head const &) const override
	{
		return std::ranges::find(aspects(), Name) != aspects().end();
	}

	Indication Interpret(Aspect const &Shown, Head const &Signal) const override
	{
		Indication result;
		result.shunting = Shunting::forbidden;
		if (Shown.name == "Sh1")
		{
			result.shunting = Shunting::permitted;
			return result;
		}
		if (Shown.name == "Zs1")
		{
			result.train = Authority::onSight;
			result.speed = SpeedLimit::Of(40);
			return result;
		}
		if (Shown.name != "Ks1" && Shown.name != "Ks1v" && Shown.name != "Ks2")
			return Dark(Signal);
		result.train = Authority::proceed;
		result.speed = Shown.speedIndicator.has_value() ? SpeedLimit::Of(*Shown.speedIndicator) : SpeedLimit::Line();
		result.scope = Shown.speedIndicator.has_value() ? Scope::untilSwitchesCleared : Scope::untilNextSignal;
		if (Shown.name == "Ks2")
			result.ahead = {Expect::stop};
		else if (Shown.name == "Ks1v")
			result.ahead = {Expect::speed, Shown.speedIndicatorAhead.value_or(0)};
		else
			result.ahead = {Expect::lineSpeed};
		return result;
	}

	std::optional<Aspect> Compose(Intent const &Asked, std::optional<Indication> const &Next, Head const &) const override
	{
		using enum IntentKind;
		switch (Asked.kind)
		{
		case stop:
			return Aspect{"Hp0"};
		case shunting:
			return Aspect{"Sh1"};
		case substitute:
			return Aspect{"Zs1"};
		default:
			break;
		}
		Aspect result{"Ks1"};
		result.speedIndicator = Asked.speed.kmh;
		if (auto const ahead{Next.has_value() ? ExpectationOf(*Next) : Expectation{}}; ahead.expect == Expect::stop)
			result.name = "Ks2";
		else if (ahead.expect == Expect::speed)
		{
			result.name = "Ks1v";
			result.speedIndicatorAhead = ahead.speed / 10 * 10;
		}
		return result;
	}

	Aspect Repeat(Indication const &Repeated, Head const &Signal) const override
	{
		return Compose(Intent{IntentKind::proceed}, Repeated, Signal).value_or(Aspect{"Ks2"});
	}

	Indication Dark(Head const &) const override
	{
		Indication result;
		result.shunting = Shunting::forbidden;
		return result;
	}

	Lamps LampsOf(Aspect const &, Head const &) const override { return {}; }

	// the hand signals of the shunting Ra1 to Ra5: Wegfahren, Herkommen, Aufdrücken, Abstoßen, Halt; none to slow down
	std::optional<ShuntOrder> HandSignal(std::string_view const Name) const override
	{
		for (auto const &[name, order] : ra())
		{
			if (name == Name)
				return order;
		}
		return std::nullopt;
	}

	std::optional<std::string_view> HandSignalOf(ShuntOrder const Order) const override
	{
		for (auto const &[name, order] : ra())
		{
			if (order == Order)
				return name;
		}
		return std::nullopt;
	}

  private:
	static std::vector<std::string_view> const &aspects()
	{
		static std::vector<std::string_view> const names{"Hp0", "Ks1", "Ks1v", "Ks2", "Sh1", "Zs1"};
		return names;
	}
	static std::vector<std::pair<std::string_view, ShuntOrder>> const &ra()
	{
		using enum signalling::ShuntOrder;
		static std::vector<std::pair<std::string_view, ShuntOrder>> const signals{{"Ra1", awayFromGiver}, {"Ra2", towardsGiver}, {"Ra3", pressUp}, {"Ra4", release}, {"Ra5", stop}};
		return signals;
	}
};

Intent proceed(SpeedLimit const Speed)
{
	Intent intent;
	intent.kind = IntentKind::proceed;
	intent.speed = Speed;
	return intent;
}

SpeedRestriction restriction(int const Speed, double const From, double const To, Release const Ends = Release::tail)
{
	SpeedRestriction result;
	result.speed = Speed;
	result.from = From;
	result.to = To;
	result.release = Ends;
	return result;
}

} // namespace

TEST_CASE("signalling: the lower of two speeds, the line speed above any number")
{
	CHECK(Lower(SpeedLimit::Line(), SpeedLimit::Of(40)) == SpeedLimit::Of(40));
	CHECK(Lower(SpeedLimit::Of(60), SpeedLimit::Line()) == SpeedLimit::Of(60));
	CHECK(Lower(SpeedLimit::Of(60), SpeedLimit::Of(40)) == SpeedLimit::Of(40));
	CHECK(Lower(SpeedLimit::Line(), SpeedLimit::Line()).IsLine());
}

TEST_CASE("signalling: a restriction holds until the end of the train leaves it, or the head with the letter C")
{
	auto const tail{restriction(60, 100.0, 200.0)};
	auto const length{50.0};
	CHECK_FALSE(tail.Holds(99.0, length));
	CHECK(tail.Holds(100.0, length));
	CHECK(tail.Holds(240.0, length)); // the end of the train at 190 m
	CHECK_FALSE(tail.Holds(250.0, length));
	auto const head{restriction(60, 100.0, 200.0, Release::head)};
	CHECK(head.Holds(199.0, length));
	CHECK_FALSE(head.Holds(200.0, length));
}

TEST_CASE("signalling: the speed in force is the lowest of the track, the restrictions, the signal and the timetable")
{
	std::vector const restrictions{restriction(60, 100.0, 200.0), restriction(80, 150.0, 400.0)};
	auto const track{SpeedLimit::Of(120)};
	auto const signal{SpeedLimit::Of(100)};
	CHECK(InForce(track, restrictions, 50.0, 100.0, signal, SpeedLimit::Line()) == SpeedLimit::Of(100));
	CHECK(InForce(track, restrictions, 160.0, 100.0, signal, SpeedLimit::Line()) == SpeedLimit::Of(60));
	CHECK(InForce(track, restrictions, 350.0, 100.0, signal, SpeedLimit::Line()) == SpeedLimit::Of(80));
	CHECK(InForce(track, restrictions, 600.0, 100.0, signal, SpeedLimit::Of(90)) == SpeedLimit::Of(90));
	CHECK(InForce(SpeedLimit::Line(), {}, 0.0, 100.0, SpeedLimit::Line(), SpeedLimit::Line()).IsLine());
}

TEST_CASE("signalling: the German Ks signals fit the indication with no change of the core")
{
	KsSketch const ks;
	Head const head;
	// Zs3 gives any speed in tens, not only 40, 60 or 100
	auto const seventy{ks.Compose(proceed(SpeedLimit::Of(70)), std::nullopt, head)};
	REQUIRE(seventy.has_value());
	CHECK(seventy->name == "Ks1");
	CHECK(ks.Interpret(*seventy, head).speed == SpeedLimit::Of(70));
	// Ks1 flashing with Zs3v: the speed announced for the next signal
	Indication next80;
	next80.train = Authority::proceed;
	next80.speed = SpeedLimit::Of(80);
	auto const announcing{ks.Compose(proceed(SpeedLimit::Line()), next80, head)};
	REQUIRE(announcing.has_value());
	CHECK(announcing->name == "Ks1v");
	CHECK(ks.Interpret(*announcing, head).ahead == Expectation{Expect::speed, 80});
	// Ks2: the next signal at stop
	CHECK(ks.Interpret(*ks.Compose(proceed(SpeedLimit::Line()), Indication{}, head), head).ahead.expect == Expect::stop);
	// Hp0 with Sh1: the trains stop, the shunting goes: the two channels apart
	auto const sh1{ks.Interpret(Aspect{"Sh1"}, head)};
	CHECK(sh1.train == Authority::stop);
	CHECK(sh1.shunting == Shunting::permitted);
	CHECK(ks.Interpret(Aspect{"Zs1"}, head).train == Authority::onSight);
}

TEST_CASE("signalling: a signal of one system before a signal of another reads its indication")
{
	// a Polish signal before the German border: the next signal gives Ks1 with Zs3 8, so 80 km/h is to be expected there
	KsSketch const ks;
	PlIe1 const ie1;
	auto const german{ks.Interpret(*ks.Compose(proceed(SpeedLimit::Of(80)), std::nullopt, Head{}), Head{})};
	Head polish;
	polish.lamps = "zpcpb";
	auto const aspect{ie1.Compose(proceed(SpeedLimit::Line()), german, polish)};
	REQUIRE(aspect.has_value());
	CHECK(aspect->name == "S4"); // the next signal at less than 100 km/h
}

TEST_CASE("signalling: the hand signals of the shunting of two systems give the same orders")
{
	KsSketch const ks;
	PlIe1 const ie1;
	// Rm1 "Do mnie" and Ra2 "Herkommen": move towards the one giving it
	CHECK(ie1.HandSignal("Rm1") == ShuntOrder::towardsGiver);
	CHECK(ks.HandSignal("Ra2") == ShuntOrder::towardsGiver);
	auto const rm2{ie1.HandSignal("Rm2")};
	auto const ra4{ks.HandSignal("Ra4")};
	REQUIRE(rm2.has_value());
	REQUIRE(ra4.has_value());
	CHECK(ks.HandSignalOf(*rm2) == "Ra1");
	CHECK(ie1.HandSignalOf(*ra4) == "Rm5");
	CHECK(ie1.HandSignalOf(ShuntOrder::pressUp) == "Rm6");
	// the DB has no hand signal to slow down: that order goes by radio
	CHECK(ie1.HandSignalOf(ShuntOrder::slowDown) == "Rm3");
	CHECK_FALSE(ks.HandSignalOf(ShuntOrder::slowDown).has_value());
	CHECK_FALSE(ie1.HandSignal("Ra1").has_value());
}

TEST_CASE("the signs of the speed hold as the AI holds them: a lower one from the head, a higher one from the end of the train")
{
	auto const inForce{[](std::vector<SpeedRestriction> const &Signs, double const Head) { return InForce(SpeedLimit::Line(), Signs, Head, 200.0, SpeedLimit::Line(), SpeedLimit::Line()); }};
	// W27a 120, 60 and 100 along the line, each until the next one
	std::vector<SpeedRestriction> const line{{120, 0.0, 1000.0, {}, RestrictionKind::lineSpeed}, {60, 1000.0, 1100.0, {}, RestrictionKind::lineSpeed}, {100, 1100.0, 5000.0, {}, RestrictionKind::lineSpeed}};
	CHECK(inForce(line, 999.0) == SpeedLimit::Of(120));
	CHECK(inForce(line, 1000.0) == SpeedLimit::Of(60));
	CHECK(inForce(line, 1299.0) == SpeedLimit::Of(60));
	CHECK(inForce(line, 1300.0) == SpeedLimit::Of(100));
	// W9 40 over 300 m
	std::vector<SpeedRestriction> const section{{40, 500.0, 800.0}};
	CHECK(inForce(section, 499.0) == SpeedLimit::Line());
	CHECK(inForce(section, 999.0) == SpeedLimit::Of(40));
	CHECK(inForce(section, 1000.0) == SpeedLimit::Line());
}
