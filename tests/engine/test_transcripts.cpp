// the captions of the sounds and how long they stay (application/uitranscripts.cpp)

#include "stdafx.h"
#include "doctest.h"

#include "engine.h"

#include "application/uitranscripts.h"
#include "utilities/Globals.h"

#include <string>

namespace {

// the time of the simulation, given back at the end of the test
struct Clock
{
	explicit Clock(double const Start) : start{Start} { at(0.0); }
	~Clock() { test::clock().now = before; }
	Clock(Clock const &) = delete;
	Clock &operator=(Clock const &) = delete;

	// so many seconds after the start
	void at(double const Seconds) const { test::clock().now = start + Seconds; }

	double before{test::clock().now};
	double start;
};

std::string shown(ui::TTranscripts &Captions)
{
	Captions.Update();
	std::string text;
	for (auto const &line : Captions.Lines())
	{
		text += line.asText + ';';
	}
	return text;
}

} // namespace

TEST_CASE("captions: one which ends while an earlier one lasts goes away at its own end (eu07/maszyna#606)")
{
	auto start{0.0};
	SUBCASE("at the start of the simulation") { start = 0.0; }
	SUBCASE("a week into it") { start = 7.0 * 24.0 * 3600.0; }
	Clock const clock{start};
	ui::TTranscripts captions;
	captions.AddLine("long", 0.f, 20.f, false);
	captions.AddLine("short", 0.f, 5.f, false);
	CHECK(shown(captions) == "long;short;");
	clock.at(4.0);
	CHECK(shown(captions) == "long;short;");
	clock.at(7.0);
	CHECK(shown(captions) == "long;");
	clock.at(19.0);
	CHECK(shown(captions) == "long;");
	clock.at(22.0);
	CHECK(shown(captions).empty());
}

TEST_CASE("captions: they go away one by one when they end in the order they came")
{
	Clock const clock{100.0};
	ui::TTranscripts captions;
	captions.AddLine("first", 0.f, 5.f, false);
	captions.AddLine("second", 0.f, 10.f, false);
	clock.at(7.0);
	CHECK(shown(captions) == "second;");
	captions.AddLine("third", 0.f, 1.f, false);
	clock.at(9.0);
	CHECK(shown(captions) == "second;");
	clock.at(12.0);
	CHECK(shown(captions).empty());
}

TEST_CASE("captions: the clock of the scenery put to another hour or going past midnight changes nothing (eu07/maszyna#718)")
{
	auto const hour{Global.fTimeAngleDeg};
	Clock const clock{100.0};
	Global.fTimeAngleDeg = 359.99;
	ui::TTranscripts captions;
	captions.AddLine("before", 0.f, 5.f, false);
	clock.at(2.0);
	Global.fTimeAngleDeg = 0.01;
	captions.AddLine("after", 0.f, 10.f, false);
	CHECK(shown(captions) == "before;after;");
	Global.fTimeAngleDeg = 120.0;
	CHECK(shown(captions) == "before;after;");
	clock.at(7.0);
	CHECK(shown(captions) == "after;");
	clock.at(14.0);
	CHECK(shown(captions).empty());
	Global.fTimeAngleDeg = hour;
}

TEST_CASE("captions: a line has the times it's shown from and until in seconds of the simulation")
{
	Clock const clock{100.0};
	ui::TTranscripts captions;
	captions.AddLine("later", 2.f, 6.f, false);
	REQUIRE(captions.Lines().size() == 1);
	CHECK(captions.Lines().front().fShow == doctest::Approx(102.0));
	CHECK(captions.Lines().front().fHide == doctest::Approx(106.0));
}
