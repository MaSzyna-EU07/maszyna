/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "simulation/scenerystations.h"

#include "simulation/simulation.h"
#include "world/Track.h"
#include "world/Event.h"
#include "world/MemCell.h"
#include "world/stationnames.h"

#include <algorithm>
#include <functional>
#include <map>
#include <string_view>

namespace
{

// whether a name in windows-1250 has any of the polish letters (any character outside of ascii)
bool hasLetters(std::string_view const name)
{
	return std::ranges::any_of(name, [](char const character) { return static_cast<unsigned char>(character) >= 0x80; });
}

// a station being gathered: its name as written, one with the polish letters when any stop point spells it so
struct StationFound
{
	std::string name;
	bool lettered{false};
	std::vector<simulation::StationStop> stops;
};

using StationMap = std::map<std::string, StationFound, std::less<>>;

void addStop(StationMap &found, std::string_view const text, glm::dvec3 const &point, TTrack *track)
{
	auto const name{timetable::stop_point_station(text)};
	if (name.empty())
		return;
	auto &entry{found[timetable::station_key(name)]};
	if (auto const letters{hasLetters(name)}; entry.name.empty() || (letters && false == entry.lettered))
	{
		entry.name = name;
		entry.lettered = letters;
	}
	entry.stops.emplace_back(point, track);
}

} // namespace

std::vector<simulation::SceneryStation> simulation::SceneryStations()
{
	StationMap found;
	for (auto *cell : simulation::Memory.sequence())
	{
		if (cell != nullptr)
			addStop(found, cell->Text(), cell->location(), cell->Track);
	}
	// only the events which put a W4 text: a getvalues event reads the text of a cell gathered above, and may have no cell at all
	for (auto const *sceneryEvent : simulation::Events.sequence())
	{
		if (auto const *values{dynamic_cast<putvalues_event const *>(sceneryEvent)};
		    values != nullptr && values->input_command() == TCommandType::cm_PassengerStopPoint)
			addStop(found, values->input_text(), values->input_location(), nullptr);
	}
	std::vector<SceneryStation> stations;
	for (auto &[key, entry] : found)
	{
		auto &added{stations.emplace_back()};
		added.caption = timetable::station_caption(entry.name);
		added.key = key;
		added.stops = std::move(entry.stops);
	}
	return stations;
}

std::size_t simulation::StationSourcesRevision()
{
	return simulation::Memory.sequence().size() * 104729u ^ simulation::Events.sequence().size();
}
