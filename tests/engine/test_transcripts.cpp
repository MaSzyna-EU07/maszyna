// the captions of the sounds and how long they stay (application/uitranscripts.cpp)

#include "stdafx.h"
#include "doctest.h"

#include "application/uitranscripts.h"
#include "utilities/Globals.h"

#include <string>

namespace {

// the time of the day as the captions count it, given back at the end of the test
struct Clock
{
	explicit Clock(double const Angle) : start{Angle} { at(0.0); }
	~Clock() { Global.fTimeAngleDeg = before; }
	Clock(Clock const &) = delete;
	Clock &operator=(Clock const &) = delete;

	// so many seconds after the start, past midnight in the next day
	void at(double const Seconds) const
	{
		auto const angle{start + Seconds / 240.0};
		Global.fTimeAngleDeg = angle >= 360.0 ? angle - 360.0 : angle;
	}

	double before{Global.fTimeAngleDeg};
	double start;
};

std::string shown(ui::TTranscripts &Captions)
{
	Captions.Update();
	std::string text;
	for (auto const &line : Captions.aLines)
	{
		text += line.asText + ';';
	}
	return text;
}

} // namespace

TEST_CASE("captions: one which ends while an earlier one lasts goes away at its own end (eu07/maszyna#606)")
{
	auto start{0.0};
	SUBCASE("in the day") { start = 180.0; }
	SUBCASE("over midnight, both end in the next day") { start = 360.0 - 1.0 / 240.0; }
	SUBCASE("over midnight, the earlier one alone ends in the next day") { start = 360.0 - 10.0 / 240.0; }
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
	Clock const clock{90.0};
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

TEST_CASE("captions: one from before midnight goes away at its own end when another comes after it, ahead of the refresh")
{
	Clock const clock{360.0 - 1.0 / 240.0};
	ui::TTranscripts captions;
	captions.AddLine("before", 0.f, 5.f, false);
	clock.at(2.0);
	captions.AddLine("after", 0.f, 10.f, false);
	CHECK(shown(captions) == "before;after;");
	clock.at(7.0);
	CHECK(shown(captions) == "after;");
	clock.at(14.0);
	CHECK(shown(captions).empty());
}
