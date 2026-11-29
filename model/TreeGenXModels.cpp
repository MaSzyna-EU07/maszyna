/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "model/TreeGenXModels.h"

#include "model/AnimModel.h"
#include "model/MdlMngr.h"
#include "scene/scene.h"
#include "simulation/simulation.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/utilities.h"
#include "world/trees/treepool.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <filesystem>
#include <format>
#include <optional>

namespace treegenx
{

namespace
{

// the profiles of species which the game takes before the ones it knows: a file a species, named by its id
constexpr char const *profiles_folder{"data/treegenx/"};

// the day of the year the simulation was last set to (follow_day()), 0 before it is
int set_day{0};
// the time of the year the trees were last made for (resolve()), none before any was
std::optional<trees::season> made_for;
// the trees of the scenery turning to another time of the year (follow()): whether they are, the next instance to look at and how
// many have turned
bool turning{false};
std::size_t turned_next{0};
std::size_t turned_count{0};
// the models made so far, which tells follow() that a model it asked for had to be made
std::size_t made_count{0};
// the day of the year the scenery starts on. the clock of the simulation is set only once the scenery is loaded, so till then it's
// worked out as it will be: the day the scenery sets, or the date it starts at
int starting_day()
{
	if (set_day > 0)
		return set_day;
	if (Global.fMoveLight > 0.0)
		return static_cast<int>(Global.fMoveLight);
	auto const date{utc_tm(Global.starting_timestamp)};
	return date.tm_yday + 1;
}

// the time of the year set in eu07.ini, else the one of the day the scenery starts on
trees::season season()
{
	using enum trees::season;
	for (auto const chosen : {spring, summer, autumn, winter})
		if (Global.treegenx_season == trees::season_name(chosen))
			return chosen;
	return trees::season_of(starting_day());
}

bool on_disk(std::string const &Name)
{
	return false == FileCased(Name + ".e3d").empty() || false == FileCased(Name + ".t3d").empty();
}

} // namespace

float share()
{
	return std::clamp(Global.treegenx_share, 0.05f, 1.f);
}

std::string_view season_name()
{
	return trees::season_name(season());
}

std::string variant_of(std::string_view Name)
{
	// a variant is named straight in the folder of the pool; the models made sit a folder deeper, in the folder of a time of the
	// year (a scenery saved before the variants were written out names them so)
	if (Name.starts_with(paths::models))
		Name.remove_prefix(std::string_view{paths::models}.size());
	if (false == Name.starts_with(trees::pool_folder))
		return {};
	auto rest{Name.substr(trees::pool_folder.size())};
	if (auto const slash{rest.find('/')}; slash != std::string_view::npos)
	{
		auto const folder{rest.substr(0, slash)};
		auto const made{std::ranges::any_of(std::array{trees::season::spring, trees::season::summer, trees::season::autumn, trees::season::winter},
		                                    [&folder](trees::season const Season) { return folder.starts_with(std::string{trees::season_name(Season)} + '_'); })};
		if (false == made)
			return {};
		rest.remove_prefix(slash + 1);
	}
	if ((rest.find('/') != std::string_view::npos) || (false == trees::parse_variant(rest).has_value()))
		return {};
	return std::string{trees::pool_folder} + std::string{rest};
}

void follow_day(int const Yearday)
{
	if (Yearday <= 0)
		return;
	set_day = Yearday;
	if ((false == made_for.has_value()) || (*made_for == season()))
		return;
	// the trees turn a few a frame (follow()): a model of a variant takes a third of a second to make, the pool has hundreds of them
	turning = true;
	turned_next = 0;
	turned_count = 0;
	made_for = season();
}

void follow()
{
	if ((false == turning) || (simulation::Region == nullptr))
		return;
	// the trees of the scenery get the models of the new time of the year, as many a frame as fit in the time given to them, and of the
	// models not made yet one a frame, so the window keeps answering. a cell keeps its models in the order of their models (the
	// buckets of the instanced drawing), so a model changed is taken out of its cell and put back
	using namespace std::chrono_literals;
	auto const start{std::chrono::steady_clock::now()};
	auto const &instances{simulation::Instances.sequence()};
	while (turned_next < instances.size())
	{
		if (std::chrono::steady_clock::now() - start > 8ms)
			return;
		auto *instance{instances[turned_next]};
		if ((instance == nullptr) || (instance->Model() == nullptr))
		{
			++turned_next;
			continue;
		}
		auto const variant{variant_of(ToLower(instance->Model()->NameGet()))};
		if (variant.empty())
		{
			++turned_next;
			continue;
		}
		auto const made{made_count};
		auto *model{TModelsManager::GetModel(variant)};
		++turned_next;
		if ((model != nullptr) && (model != instance->Model()))
		{
			simulation::Region->erase(instance);
			instance->replace_model(model);
			simulation::Region->insert(instance);
			++turned_count;
		}
		if (made_count != made)
			return;
	}
	turning = false;
	WriteLog(std::format("TreeGenX: {} trees of the scenery given the models of the {}", turned_count, season_name()), logtype::model);
}

std::string resolve(std::string const &Name)
{
	auto const named{variant_of(Name)};
	if (named.empty())
		return Name;
	auto const variant{trees::parse_variant(std::string_view{named}.substr(trees::pool_folder.size()))};
	if (false == variant.has_value())
		return Name;
	auto const time{season()};
	made_for = time;
	auto const made{trees::made_folder(time, share()) + variant->name()};
	auto const path{std::string{paths::models} + made};
	if (on_disk(path))
	{
		// the text model made once the game has its binary copy: the copy is read, the text only takes the room
		if (auto const text{FileCased(path + ".t3d")}; false == text.empty() && false == FileCased(path + ".e3d").empty())
		{
			std::error_code error;
			std::filesystem::remove(text, error);
		}
		return made;
	}
	auto const start{std::chrono::steady_clock::now()};
	std::string error;
	if (false == trees::write_variant(*variant, time, share(), profiles_folder, path + ".t3d", error))
	{
		ErrorLog(std::format("TreeGenX: the model of {} can't be made: {}", variant->name(), error), logtype::model);
		return Name;
	}
	++made_count;
	auto const took{std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count()};
	WriteLog(std::format("TreeGenX: made the model of {} for the {} in {:.2f} s", variant->name(), trees::season_name(time), took), logtype::model);
	return made;
}

} // namespace treegenx
