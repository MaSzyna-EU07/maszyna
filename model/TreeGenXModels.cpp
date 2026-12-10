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

#include "model/Model3d.h"
#include "rendering/renderer.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/utilities.h"
#include "world/trees/treemodels.h"

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <format>
#include <fstream>
#include <functional>
#include <optional>
#include <string_view>
#include <unordered_set>
#include <vector>

namespace treegenx
{

namespace
{

// the profiles of species which the game takes before the ones it knows: a file a species, named by its id
constexpr char const *profiles_folder{"data/treegenx/"};

// transparent hasher, so the names of the species can be looked up with any string type without a temporary std::string
struct NameHash
{
	using is_transparent = void;
	std::size_t operator()(std::string_view const Text) const noexcept { return std::hash<std::string_view>{}(Text); }
};

// what is kept of the trees of the scenery loaded, till reset()
struct SessionState
{
	// the variants the scenery asked for, with the time of the year and the share of the leaves it was loaded with
	trees::session_models models;
	// whether the folder of the models made can be written to: not known till a model has to be made, and found out once a scenery
	std::optional<bool> folderWritable;
	// the variants left without a model because the folder can't be written to: told of once, not one by one
	std::size_t unwritten{0};
	// the species whose profiles (data/treegenx/) were told to have slips in them: once a species, not for each of its variants
	std::unordered_set<std::string, NameHash, std::equal_to<>> toldProfiles;
	// the variants left without a model because the game isn't to make any (treegenx.generate no): told of once
	std::size_t ungenerated{0};
};

SessionState &state()
{
	static SessionState kept;
	return kept;
}

// the day of the year the scenery starts on: the one the scenery or eu07.ini sets, else the date it starts at. the clock of the
// simulation is set only once the scenery is loaded, so it isn't asked
int starting_day()
{
	if (Global.fMoveLight > 0.0)
		return static_cast<int>(Global.fMoveLight);
	auto const date{utc_tm(Global.starting_timestamp)};
	return date.tm_yday + 1;
}

// the time of the year set in eu07.ini (in any case of the letters), else the one of the day the scenery starts on. a word
// which is none of them is taken for auto, and the log says so
trees::season season_now()
{
	using enum trees::season;
	auto const asked{ToLower(Global.treegenx_season)};
	for (auto const chosen : {spring, summer, autumn, winter})
		if (asked == trees::season_name(chosen))
			return chosen;
	if (asked != "auto")
		ErrorLog(std::format("TreeGenX: treegenx.season \"{}\" is none of auto, spring, summer, autumn, winter; the time of the year is taken from the date", Global.treegenx_season), logtype::model);
	return trees::season_of(starting_day());
}

trees::session_models &session()
{
	auto &models{state().models};
	if (false == models.begun())
	{
		models.begin(season_now(), Global.treegenx_share);
	}
	return models;
}

// whether files can be made in a folder, made first if it isn't there: tried with one, as nothing else tells for sure
bool can_write(std::filesystem::path const &Folder)
{
	std::error_code error;
	std::filesystem::create_directories(Folder, error);
	auto const probe{Folder / ".treegenx_probe"};
	{
		std::ofstream out{probe, std::ios::binary | std::ios::trunc};
		if (false == out.good())
			return false;
	}
	std::filesystem::remove(probe, error);
	return true;
}

// the model of a variant where it isn't there yet (trees::session_models::maker): called once a variant and scenery
bool make(trees::variant const &Variant, std::string const &Made, std::string &Error)
{
	auto const path{std::string{paths::models} + Made};
	auto const binary{FileCased(path + ".e3d")};
	auto const text{FileCased(path + ".t3d")};
	if (false == binary.empty())
	{
		// the text model made once the game has its binary copy: the copy is read, the text only takes the room. the copy is
		// there only when the whole of it was written (TModel3d::Init() writes it under another name first), so the text isn't
		// needed to make it again. with treegenx.generate off nothing of the trees is changed on the disk
		if (Global.treegenx_generate && (false == text.empty()))
		{
			std::error_code error;
			std::filesystem::remove(text, error);
		}
		return true;
	}
	if (false == text.empty())
		return true;
	if (false == Global.treegenx_generate)
	{
		Error = "treegenx.generate is off in eu07.ini";
		return false;
	}
	// growing a tree takes a third of a second: where its model couldn't be written anyway it isn't grown
	auto &kept{state()};
	if (false == kept.folderWritable.has_value())
		kept.folderWritable = can_write(std::filesystem::path{path}.parent_path());
	if (false == *kept.folderWritable)
	{
		Error = std::format("the folder {} can't be written to", std::filesystem::path{path}.parent_path().generic_string());
		return false;
	}
	auto const start{std::chrono::steady_clock::now()};
	std::vector<std::string> warnings;
	auto written{false};
	try
	{
		written = trees::write_variant(Variant, kept.models.time(), kept.models.share(), profiles_folder, path + ".t3d", Error, &warnings);
	}
	catch (std::exception const &fault)
	{
		// the disk full, a path the system refuses: the tree is left out, the scenery loads
		Error = fault.what();
	}
	if ((false == warnings.empty()) && kept.toldProfiles.insert(Variant.species).second)
		for (auto const &warning : warnings)
			ErrorLog("TreeGenX: " + warning, logtype::model);
	if (false == written)
		return false;
	auto const took{std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count()};
	WriteLog(std::format("TreeGenX: made the model of {} for the {} in {:.2f} s", Variant.name(), trees::season_name(kept.models.time()), took), logtype::model);
	return true;
}

// a variant left without its model (trees::session_models::reporter): once a variant, and once for all those a folder which
// can't be written to leaves out
void failed(trees::variant const &Variant, std::string const &Error)
{
	using enum logtype;
	auto &kept{state()};
	if (false == Global.treegenx_generate)
	{
		if (0 == kept.ungenerated++)
			ErrorLog(std::format("TreeGenX: {}; the trees whose models aren't there yet are left out ({} the first of them)", Error, Variant.name()), model);
		return;
	}
	if (kept.folderWritable.has_value() && (false == *kept.folderWritable))
	{
		if (0 == kept.unwritten++)
			ErrorLog(std::format("TreeGenX: {}; the trees whose models aren't there yet are left out ({} the first of them)", Error, Variant.name()), model);
		return;
	}
	ErrorLog(std::format("TreeGenX: the model of {} can't be made, its trees are left out: {}", Variant.name(), Error), model);
}

} // namespace

float share()
{
	return session().share();
}

std::string_view season_name()
{
	return trees::season_name(session().time());
}

std::string variant_of(std::string_view const Name)
{
	return trees::variant_of(Name, paths::models);
}

bool is_tree(std::string_view const Name)
{
	return trees::is_tree(Name);
}

std::string resolve(std::string const &Name)
{
	// most models aren't trees: told by the beginning of the name, before anything is looked up
	if ((false == Name.starts_with(trees::pool_folder)) && (false == Name.starts_with(paths::models)))
		return Name;
	return session().resolve(Name, make, failed);
}

float sway_reach(TModel3d const &Model)
{
	auto reach{0.f};
	std::vector<TSubModel const *> pending{Model.Root};
	while (false == pending.empty())
	{
		auto const *submodel{pending.back()};
		pending.pop_back();
		if (submodel == nullptr)
			continue;
		pending.push_back(submodel->Next);
		pending.push_back(submodel->Child);
		if (submodel->m_geometry.handle == gfx::geometry_handle{0, 0})
			continue;
		for (auto const &vertex : GfxRenderer->UserData(submodel->m_geometry.handle))
			reach = std::max(reach, trees::sway_reach(vertex.data));
	}
	return reach;
}

void reset()
{
	auto &kept{state()};
	kept.models.reset();
	kept.folderWritable.reset();
	kept.unwritten = 0;
	kept.ungenerated = 0;
	kept.toldProfiles.clear();
}

} // namespace treegenx
