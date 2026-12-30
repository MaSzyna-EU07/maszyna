/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/timetablesnapshot.h"
#include "application/timetablecardjson.h"

#include "physics/vehicle.h"
#include "simulation/simulation.h"
#include "simulation/simulationtime.h"
#include "utilities/globalsession.h"
#include "utilities/translation.h"
#include "utilities/utilities.h"
#include "vehicle/Driver.h"
#include "vehicle/DynObj.h"
#include "vehicle/Train.h"
#include "world/mtable.h"
#include "world/stationnames.h"
#include "world/timetablecard.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <format>
#include <memory>

namespace
{

using json = nlohmann::json;

// the driver of the vehicle the player sits in, or of its consist
TController const *playerDriver()
{
	auto const *train{simulation::Train};
	auto const *vehicle{train != nullptr ? train->Dynamic() : nullptr};
	if (vehicle == nullptr)
		return nullptr;
	return vehicle->Mechanik != nullptr && vehicle->Mechanik->primary() ? vehicle->Mechanik : vehicle->ctOwner;
}

// the bytes of a broken name become the replacement character rather than an exception
std::string oneLine(json const &value)
{
	return value.dump(-1, ' ', false, json::error_handler_t::replace);
}

std::string timeOf(int const hour, float const minute)
{
	if (hour < 0)
		return {};
	auto text{std::format("{:02}:{}", hour, to_minutes_str(minute, true, 3))};
	text.erase(text.find_last_not_of(' ') + 1);
	return text;
}

// the drawing of the card as the text of json, made again only for another card: it has thousands of elements. empty without one
std::string const &cachedCard(std::shared_ptr<timetable::Card const> const &card)
{
	static std::shared_ptr<timetable::Card const> drawn;
	static std::string result; // NOSONAR: kept with the card it was made of, main thread only
	if (card != drawn)
	{
		drawn = card;
		result = card != nullptr && false == card->pages.empty() ? timetable::CardJson(*card) : std::string{};
	}
	return result;
}

// the texts of the page, in the language of the simulator (lang in eu07.ini)
json labels()
{
	return {{"lang", Global.asLang},
	        {"title", STR("Timetable")},
	        {"screens", STR("Screens")},
	        {"noscreens", STR("This vehicle has no screens.")},
	        {"station", STR("Station")},
	        {"arrival", STR("Arrival")},
	        {"departure", STR("Departure")},
	        {"ride", STR("Ride")},
	        {"live", STR("Live view")},
	        {"paper", STR("Paper view")},
	        {"night", STR("Night mode")},
	        {"follow", STR("Follow")},
	        {"fullscreen", STR("Full screen")},
	        {"awake", STR("Keep screen on")},
	        {"radio", STR("Radio sound")},
	        {"install", STR("On an iPhone: Share, then Add to Home Screen, to open this without the bars of the browser.")},
	        {"next", STR("Next station")},
	        {"here", STR("At the station")},
	        {"ontime", STR("on time, still")},
	        {"late", STR("late by")},
	        {"minutes", STR("min")},
	        {"none", STR("(no timetable)")},
	        {"offline", STR("Connection lost")},
	        {"outside", STR("The camera is outside the cab: its screens stand still.")}};
}

// the time of the ride to the stop in the given row, as the table of the simulator has it; blank for the first one
std::string rideOf(Mtable::TTrainParameters const &table, int const row)
{
	if (row < 2)
		return {};
	auto const &station{table.TimeTable[row]};
	if (auto const &previous{table.TimeTable[row - 1]}; previous.Dh < 0 || (station.Ah < 0 && station.Dh < 0))
		return {};
	auto text{to_minutes_str(static_cast<float>(table.RideMinutes(row)), false, 3)};
	text.erase(text.find_last_not_of(' ') + 1);
	return text;
}

} // namespace

namespace timetable_snapshot
{

std::string Timetable()
{
	json result{{"labels", labels()}, {"stations", json::array()}};
	auto const *driver{playerDriver()};
	if (driver == nullptr)
		return oneLine(result);

	auto const &table{driver->TrainTimetable()};
	auto relation{table.relation_caption()};
	result["train"] = data_name_to_utf8(driver->TrainName(), true);
	result["category"] = data_name_to_utf8(table.TrainCategory, true);
	result["relation"] = std::move(relation);
	auto const count{std::min(table.StationCount, static_cast<int>(table.TimeTable.size()) - 1)};
	for (auto index{1}; index <= count; ++index)
	{
		auto const &station{table.TimeTable[index]};
		result["stations"].push_back({{"name", timetable::station_caption(station.StationLabel)},
		                              {"ware", data_name_to_utf8(station.StationWare)},
		                              {"km", station.km},
		                              {"vmax", station.vmax},
		                              {"arrival", timeOf(station.Ah, station.Am)},
		                              {"departure", timeOf(station.Dh, station.Dm)},
		                              {"ride", rideOf(table, index)},
		                              {"tracks", station.TrackNo}});
	}
	auto text{oneLine(result)};
	if (auto const &card{cachedCard(table.card)}; false == card.empty())
	{
		// put in before the closing brace as it is, not written out again each time
		text.pop_back();
		text += std::format(R"(,"card":{}}})", card);
	}
	return text;
}

std::string State()
{
	auto const &time{simulation::Time.data()};
	json result{{"time", std::format("{}:{:02}:{:02}", time.wHour, time.wMinute, time.wSecond)}, {"station", 0}, {"mark", ""}, {"outside", FreeFlyModeFlag}, {"paused", Global.iPause != 0}};
	auto const *driver{playerDriver()};
	if (driver == nullptr)
		return oneLine(result);

	// the station the train makes for, or stands at
	auto const &table{driver->TrainTimetable()};
	if (table.StationIndex < 1 || table.StationIndex > table.StationCount)
		return oneLine(result);
	result["station"] = table.StationIndex;

	auto const &station{table.TimeTable[table.StationIndex]};
	auto const *vehicle{simulation::Train->Dynamic()};
	auto const stopped{driver->AtPassengerStop() && vehicle->physics->Vel < 1.0};
	if (stopped)
		result["mark"] = "stopped";

	// what the train is due for: to arrive, or once it stands there, or only passes, to leave
	auto const departing{station.Dh >= 0 && (stopped || station.Ah < 0)};
	auto const hour{departing ? station.Dh : station.Ah};
	auto const minute{departing ? station.Dm : station.Am};
	if (hour < 0)
		return oneLine(result);
	// positive when it is past the scheduled time
	auto const after{-CompareTime(time.wHour, time.wMinute + time.wSecond / 60.0, hour, minute)};
	result["due"] = timeOf(hour, minute);
	result["departing"] = departing;
	result["late"] = after > 0.0;
	result["minutes"] = static_cast<int>(std::ceil(std::abs(after)));
	return oneLine(result);
}

} // namespace timetable_snapshot
