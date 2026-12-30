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
// pool (treegenx/dab_szypulkowy_h14_o_v2), and the model loaded is the one of that variant made for the time of the year the
// scenery is loaded at, made the first time it's asked for and kept among the models of the game
// (models/treegenx/summer_40_g14/..., the number being trees::generator_version), where the game also keeps its binary copy,
// whatever convertmodels says. the game writes there on its own: treegenx.generate no in eu07.ini stops it, and the trees
// whose models aren't there yet are then left out.
// the time of the year is the one of the day the scenery starts on and stays for the session: the trees aren't made again when the
// date changes on the way, a scenery loaded again takes the new one

#include <string>
#include <string_view>

class TModel3d;

namespace treegenx
{

// Name: as the model manager has it, in lower case and without the extension. For a variant of the pool: the name of its model
// for the time of the year, made first if it isn't there; for any other name, and for a variant whose model can't be made, the
// name as it is. a variant is looked for on the disk and made once a scenery, whatever the number of its trees
std::string resolve(std::string const &Name);

// the share of the leaves of a full tree the trees of the pool carry (eu07.ini: treegenx.share), as the scenery was loaded with
float share();

// the time of the year the trees are made for: spring, summer, autumn or winter (eu07.ini: treegenx.season, auto by the date the
// scenery starts at)
std::string_view season_name();

// the name of the variant of the pool a model is of (treegenx/dab_szypulkowy_h14_o_v2), the model made for a time of the year
// (models/treegenx/winter_40_g14/dab_szypulkowy_h14_o_v2) as well; empty for a model which isn't one of the pool. what a scenery
// names, so the trees follow the time of the year it's loaded at
std::string variant_of(std::string_view Name);

// whether a model is a tree of the pool, by the name it was loaded with
bool is_tree(std::string_view Name);

// the farthest the wind takes a vertex of a tree from where it stands, metres (shaders/common/tree_sway.glsl): what the bounds its
// instances are culled with are widened by, on the cpu and the gpu alike. read off the model as it was loaded
float sway_reach(TModel3d const &Model);

// the levels of detail of a tree just loaded drawn treegenx.lodrange as far as its model was written with (trees::ranged_distance())
void range_levels(TModel3d &Model);

// a scenery is about to be loaded: the variants met so far and the time of the year are forgotten
void reset();
// the scenery being loaded, empty once it's loaded: the first tree of it whose model has to be made has the models of all its trees
// made at once, on all the processors
void Loading(std::string_view Scenery);

} // namespace treegenx
