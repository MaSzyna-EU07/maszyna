// the exchange of the passengers at the stops of a timetable (world/station.cpp)

#include "stdafx.h"
#include "doctest.h"
#include "vehicles.h"

#include "world/mtable.h"
#include "world/station.h"

#include <string>
#include <string_view>
#include <vector>

namespace {

// what a stop asked of the vehicle
struct Exchange
{
	int unloaded{0};
	int loaded{0};
};

Exchange &exchange()
{
	static Exchange exchange;
	return exchange;
}

// a stop of a timetable: its name, its station ware and whether the train stops there or only passes
struct Row
{
	std::string_view name;
	std::string_view ware;
	bool stops{true};
};

// a coach with 40 passengers and a timetable of the Rows, the first one with a time of departure only
struct Train
{
	explicit Train(std::vector<Row> const &Rows)
	{
		coach.physics().Doors.range = 1.f;
		coach.physics().LoadType.name = "passengers";
		coach.physics().SetMaxLoad(100.f);
		coach.physics().SetLoadAmount(40.f);
		schedule.StationCount = static_cast<int>(Rows.size());
		auto index{0};
		for (auto const &row : Rows)
		{
			auto &station{schedule.TimeTable[++index]};
			station.StationName = row.name;
			station.StationWare = row.ware;
			station.is_maintenance = (row.ware == "pt");
			station.Ah = ((index > 1) && row.stops) ? 10 : -1;
			station.Dh = 10;
		}
	}

	Exchange at(int const Stop)
	{
		exchange() = {};
		schedule.StationIndex = Stop;
		simulation::Station().update_load(&coach.object(), schedule, 1);
		return exchange();
	}

	test::Car coach{"coach"};
	Mtable::TTrainParameters schedule{"test"};
};

} // namespace

void TDynamicObject::LoadExchange(int const Disembark, int const Embark, int const)
{
	exchange() = {Disembark, Embark};
}
float TDynamicObject::LoadExchangeTime() const { return 1.f; }

TEST_CASE("station: everybody gets off at the last stop of the timetable, and nobody gets on")
{
	Train train{{{"A", ""}, {"B", ""}, {"C", ""}}};
	CHECK(train.at(1).unloaded == 0);
	CHECK(train.at(2).unloaded < 40);
	auto const last{train.at(3)};
	CHECK(last.unloaded == 40);
	CHECK(last.loaded == 0);
}

TEST_CASE("station: with technical stops at the end everybody gets off at the last stop before them (eu07/maszyna#600)")
{
	Train train{{{"A", ""}, {"B", ""}, {"C", ""}, {"passed", "", false}, {"siding", "pt"}, {"depot", "pt"}}};
	CHECK(train.at(2).unloaded < 40);
	auto const last{train.at(3)};
	CHECK(last.unloaded == 40);
	CHECK(last.loaded == 0);
	for (auto const stop : {5, 6})
	{
		CAPTURE(stop);
		auto const technical{train.at(stop)};
		CHECK(technical.unloaded == 0);
		CHECK(technical.loaded == 0);
	}
}

TEST_CASE("station: with a technical stop at the start nobody gets off at the first stop after it")
{
	Train train{{{"depot", "pt"}, {"passed", "", false}, {"A", ""}, {"B", ""}}};
	auto const technical{train.at(1)};
	CHECK(technical.unloaded == 0);
	CHECK(technical.loaded == 0);
	for (auto i = 0; i < 20; ++i)
	{
		CHECK(train.at(3).unloaded == 0);
	}
	CHECK(train.at(4).unloaded == 40);
}

TEST_CASE("station: a stop which is both the first and the last one counts as the last one")
{
	// a return of empty coaches: one station, points passed, a technical stop at the end
	Train train{{{"A", ""}, {"passed", "", false}, {"siding", "pt"}}};
	auto const only{train.at(1)};
	CHECK(only.unloaded == 40);
	CHECK(only.loaded == 0);
	auto const technical{train.at(3)};
	CHECK(technical.unloaded == 0);
	CHECK(technical.loaded == 0);
}

TEST_CASE("station: a timetable of technical stops alone exchanges no passengers")
{
	Train train{{{"depot", "pt"}, {"siding", "pt"}}};
	for (auto const stop : {1, 2})
	{
		CAPTURE(stop);
		CHECK(train.at(stop).unloaded == 0);
		CHECK(train.at(stop).loaded == 0);
	}
}
