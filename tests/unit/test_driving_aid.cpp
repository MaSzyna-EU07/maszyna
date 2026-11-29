#include "stdafx.h"
#include "doctest.h"
#include "application/drivingaid.h"

#include <limits>
#include <vector>

// the next limit the driving aid tells the driver of (the panel of F1 and the hud of RmlUi), from what the driver knows of the
// line ahead
namespace
{
using driving_aid::next_speed_limit;
using driving_aid::speed_limit_inputs;

// a driver going at Desired with no limit active, no timetable, the proximity distance far off and nothing ahead
speed_limit_inputs open_line(double const Desired)
{
	speed_limit_inputs inputs;
	inputs.desired = Desired;
	inputs.schedule = -1;
	inputs.last_speed = 0.0;
	inputs.last_distance = -1.0;
	inputs.next_speed = Desired;
	inputs.proximity = 1000.0;
	inputs.obstacle = 5000.0;
	inputs.scan_range = 10000.0;
	return inputs;
}
} // namespace

TEST_CASE("a driver who may not move is told of no limit ahead")
{
	auto inputs{open_line(0.0)};
	inputs.next_speed = 60.0;
	auto const ahead{next_speed_limit(inputs)};
	CHECK(ahead.limit == 0);
	CHECK(ahead.distance == std::numeric_limits<double>::max());
}

TEST_CASE("the same speed ahead is no new limit")
{
	auto const ahead{next_speed_limit(open_line(80.0))};
	CHECK(ahead.limit == 80);
	CHECK(ahead.distance == doctest::Approx(1000.0));
}

TEST_CASE("a stricter limit ahead is told of with its distance")
{
	auto inputs{open_line(100.0)};
	inputs.next_speed = 60.0;
	inputs.proximity = 1200.0;
	auto const ahead{next_speed_limit(inputs)};
	CHECK(ahead.limit == 60);
	CHECK(ahead.distance == doctest::Approx(1200.0));
}

TEST_CASE("the end of the current limit is told of")
{
	auto inputs{open_line(40.0)};
	inputs.last_speed = 100.0;
	inputs.last_distance = 300.0;
	inputs.next_speed = 100.0;
	inputs.proximity = 2000.0;
	SUBCASE("as the speed after it")
	{
		auto const ahead{next_speed_limit(inputs)};
		CHECK(ahead.limit == 100);
		CHECK(ahead.distance == doctest::Approx(300.0));
	}
	SUBCASE("held to the timetable")
	{
		inputs.schedule = 70;
		auto const ahead{next_speed_limit(inputs)};
		CHECK(ahead.limit == 70);
		CHECK(ahead.distance == doctest::Approx(300.0));
	}
}

TEST_CASE("a stricter limit after the end of the current lower one")
{
	auto inputs{open_line(40.0)};
	inputs.last_speed = 100.0;
	inputs.last_distance = 500.0;
	inputs.next_speed = 60.0;
	SUBCASE("is told of when it lies past the end")
	{
		inputs.proximity = 800.0;
		auto const ahead{next_speed_limit(inputs)};
		CHECK(ahead.limit == 60);
		CHECK(ahead.distance == doctest::Approx(800.0));
	}
	SUBCASE("isn't when it lies within the current limit, which is lower")
	{
		inputs.proximity = 400.0;
		auto const ahead{next_speed_limit(inputs)};
		CHECK(ahead.limit == 100);
		CHECK(ahead.distance == doctest::Approx(500.0));
	}
}

TEST_CASE("a limit beyond the line scanned isn't told of")
{
	auto inputs{open_line(60.0)};
	inputs.last_speed = 100.0;
	inputs.last_distance = 12000.0;
	inputs.next_speed = 100.0;
	CHECK(next_speed_limit(inputs).limit == 60);
}

TEST_CASE("the vehicle ahead isn't told of as a limit")
{
	auto inputs{open_line(60.0)};
	inputs.next_speed = 0.0;
	inputs.proximity = 150.0;
	inputs.obstacle = 150.0;
	CHECK(next_speed_limit(inputs).limit == 60);
	inputs.obstacle = 400.0;
	CHECK(next_speed_limit(inputs).limit == 0);
}

// what's ahead, as the hud of RmlUi lists it from the table of the speeds the driver scans
namespace
{
using driving_aid::ahead_kind;
using driving_aid::ahead_point;
using driving_aid::points_ahead;

ahead_point point_at(ahead_kind const Kind, double const Distance, double const Speed)
{
	ahead_point point;
	point.kind = Kind;
	point.distance = Distance;
	point.speed = Speed;
	return point;
}
} // namespace

TEST_CASE("the speed of the track is told of where it changes, from the one passed last")
{
	std::vector<ahead_point> table;
	table.push_back(point_at(ahead_kind::speed, -50.0, 100.0));
	table.push_back(point_at(ahead_kind::speed, 200.0, 100.0));
	table.push_back(point_at(ahead_kind::speed, 500.0, 60.0));
	table.push_back(point_at(ahead_kind::speed, 600.0, 60.0));
	table.push_back(point_at(ahead_kind::speed, 700.0, -1.0));
	table.push_back(point_at(ahead_kind::speed, 900.0, 120.0));
	auto const points{points_ahead(table, 5000.0, 6)};
	REQUIRE(points.size() == 2);
	CHECK(points[0].distance == 500.0);
	CHECK(points[0].speed == 60.0);
	CHECK(points[1].distance == 900.0);
	CHECK(points[1].speed == 120.0);
}

TEST_CASE("with no point passed the first speed ahead is told of")
{
	std::vector<ahead_point> table;
	table.push_back(point_at(ahead_kind::speed, 300.0, 80.0));
	auto const points{points_ahead(table, 5000.0, 6)};
	REQUIRE(points.size() == 1);
	CHECK(points[0].speed == 80.0);
}

TEST_CASE("the signals and the stops are told of nearest first, within the range, so many at most")
{
	std::vector<ahead_point> table;
	table.push_back(point_at(ahead_kind::stop, 1500.0, 0.0));
	table.push_back(point_at(ahead_kind::signal, 800.0, 40.0));
	table.push_back(point_at(ahead_kind::track_end, 6000.0, 0.0));
	table.push_back(point_at(ahead_kind::shunting_signal, 1200.0, 0.0));
	auto const points{points_ahead(table, 5000.0, 6)};
	REQUIRE(points.size() == 3);
	CHECK(points[0].kind == ahead_kind::signal);
	CHECK(points[1].kind == ahead_kind::shunting_signal);
	CHECK(points[2].kind == ahead_kind::stop);
	CHECK(points_ahead(table, 5000.0, 2).size() == 2);
}

TEST_CASE("controls of the cab named with their keys")
{
	auto const both{driving_aid::split_control_hint("Master controller [Num+] [Num-]")};
	CHECK(both.name == "Master controller");
	REQUIRE(both.keys.size() == 2);
	CHECK(both.keys[0] == "Num+");
	CHECK(both.keys[1] == "Num-");
	auto const none{driving_aid::split_control_hint("Horn")};
	CHECK(none.name == "Horn");
	CHECK(none.keys.empty());
	auto const bracket{driving_aid::split_control_hint("Wipers [[]")};
	CHECK(bracket.name == "Wipers");
	REQUIRE(bracket.keys.size() == 1);
	CHECK(bracket.keys[0] == "[");
}

// what the timetable of the hud of RmlUi counts down to
TEST_CASE("the timetable counts down to the arrival, the passing or, at the stop, the departure")
{
	using driving_aid::countdown_kind;
	using driving_aid::countdown_to;
	// 10:00, the train due at 10:05 and off at 10:06
	auto const arrival{countdown_to(600.0, 605.0, 606.0, false)};
	CHECK(arrival.kind == countdown_kind::arrival);
	CHECK(arrival.seconds == doctest::Approx(300.0));
	auto const departure{countdown_to(600.0, 598.0, 602.0, true)};
	CHECK(departure.kind == countdown_kind::departure);
	CHECK(departure.seconds == doctest::Approx(120.0));
	auto const passing{countdown_to(600.0, -1.0, 603.5, false)};
	CHECK(passing.kind == countdown_kind::passing);
	CHECK(passing.seconds == doctest::Approx(210.0));
	// the time has come: nothing to count down to
	CHECK(countdown_to(600.0, 590.0, 591.0, false).kind == countdown_kind::none);
	CHECK(countdown_to(600.0, 598.0, 599.0, true).kind == countdown_kind::none);
	CHECK(countdown_to(600.0, -1.0, -1.0, false).kind == countdown_kind::none);
	// over midnight
	auto const late{countdown_to(1439.0, -1.0, 2.0, false)};
	CHECK(late.kind == countdown_kind::passing);
	CHECK(late.seconds == doctest::Approx(180.0));
}

TEST_CASE("the time left told as m:ss, from an hour on as h:mm:ss")
{
	CHECK(driving_aid::countdown_text(125.0) == "2:05");
	CHECK(driving_aid::countdown_text(59.4) == "1:00");
	CHECK(driving_aid::countdown_text(3725.0) == "1:02:05");
}
