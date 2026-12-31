/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "environment/weather.h"
#include "simulation/simulationsnapshot.h"
#include "world/drawnsnow.h"
#include "world/trackpassages.h"

#include <optional>

// the weather in a simulation snapshot, past the overcast, the fog range, the temperature and the wind of its entry "weather": the
// entries "weatherstate" (sky, snow, rails, ice) and "trackweather" (what the vehicles left on a track). each is there only when what
// it tells of changed since the start, so a snapshot of a scenery whose weather stands as it began is as it was before they were kept
namespace simulation::snapshot {

// which of them are to be kept. Chosen: the weather is one the player chose over the scenery's (weather.mode), which the settings the
// snapshot is loaded with may not give again: all of them. Physics: the adhesion goes by what lies on the rails (physics.weather)
struct weather_changes {
	bool sky{false}; // the described clouds, fog and air, or a change of them going on
	bool snow{false};
	bool rails{false}; // without Physics only for the water and the ice, which are seen
	bool ice{false}; // not for the temperature of open water alone, which nothing goes by
};
weather_changes changed_weather(world_weather::kept const &Now, world_weather::kept const &Start, bool Chosen, bool Physics);

void set_sky(record &Entry, weather_progress const &Sky);
void set_snow(record &Entry, snow_cover_state const &Snow);
void set_rails(record &Entry, weather_physics::railhead const &Rails);
void set_ice(record &Entry, water_ice::surfaces const &Ice);
void set_passages(record &Entry, track_snow const &Snow, track_wheels const &Wheels);
void set_drawn_snow(record &Entry, DrawnSnow const &Snow, std::string_view const Key = "drawnsnow");

// what the entry gives. a value which has no place in the weather is refused (refuse()), and stays as it is by default; nullopt where
// the numbers of the whole entry can't be read
weather_progress read_sky(record const &Entry);
snow_cover_state read_snow(record const &Entry);
std::optional<weather_physics::railhead> read_rails(record const &Entry);
std::optional<water_ice::surfaces> read_ice(record const &Entry);
// nullopt where the entry says nothing of them
std::optional<track_snow> read_track_snow(record const &Entry);
std::optional<track_wheels> read_track_wheels(record const &Entry);
std::optional<DrawnSnow> read_drawn_snow(record const &Entry, std::string_view const Key = "drawnsnow");

} // namespace simulation::snapshot
