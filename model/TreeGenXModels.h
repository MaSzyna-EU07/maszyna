/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// the models of the trees of TreeGenX (world/trees/treepool.h) as the model manager loads them: a scenery names a variant of the
// pool (treegenx/dab_szypulkowy_h14_o_v2), and the model loaded is the one of that variant made for the time of the year of the
// scenery, made the first time it's asked for and kept among the models of the game (models/treegenx/summer_40/...), where the
// game makes its binary copy as it does for any text model

#include <string>
#include <string_view>

namespace treegenx
{

// Name: as the model manager has it, in lower case and without the extension. For a variant of the pool: the name of its model
// for the time of the year, made first if it isn't there; for any other name the name as it is
std::string resolve(std::string const &Name);

// the share of the leaves of a full tree the trees of the pool carry (eu07.ini: treegenx.share)
float share();

// the time of the year the trees are made for: spring, summer, autumn or winter (eu07.ini: treegenx.season, auto by the date)
std::string_view season_name();

// the name of the variant of the pool a model is of (treegenx/dab_szypulkowy_h14_o_v2), the model made for a time of the year
// (models/treegenx/winter_40/dab_szypulkowy_h14_o_v2) as well; empty for a model which isn't one of the pool. what a scenery
// names, so the trees follow the time of the year it's loaded at
std::string variant_of(std::string_view Name);

// the day of the year the simulation is set to (world_environment::compute_season()): where it turns the time of the year the trees
// are made for, the trees of the scenery get the models of the new one
void follow_day(int Yearday);
// turns a few more trees of the scenery to the time of the year follow_day() set, every frame
void follow();

} // namespace treegenx
