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
#include "utilities/parser.h"
#include "utilities/utilities.h"
#include "world/trees/treeclassic.h"
#include "world/trees/treeexport.h"
#include "world/trees/treemodels.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <filesystem>
#include <format>
#include <fstream>
#include <functional>
#include <optional>
#include <set>
#include <thread>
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
	// the scenery being loaded (Loading()), whose trees are made all at once when the first of them has to be made
	std::string scenery;
	bool grownAhead{false};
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
		models.begin(season_now(), Global.treegenx_share, Global.treegenxDetail);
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

// a model of a variant made ahead (growAhead()), as it went
struct Growth
{
	trees::variant variant;
	std::string path; // of the text model, without the extension
	std::string error;
	std::vector<std::string> warnings;
	double seconds{0.0};
	bool written{false};
};

// the variants the classic trees placed as models (treegenx.classicmodels) may be drawn with, the token of their model just read:
// all of the height of the tree, as which of them it is goes by its place with the origins in effect
std::vector<trees::variant> classicModelVariants(std::string const &Model, cParser &Parser)
{
	trees::pool_settings const settings;
	auto const texture{Parser.getToken<std::string>()};
	auto scale{1.f};
	auto token{Parser.getToken<std::string>()};
	while ((false == token.empty()) && (token != "endmodel"))
	{
		if (token == "scale")
		{
			Parser.getToken<std::string>(); // x
			scale = Parser.getToken<float>();
		}
		token = Parser.getToken<std::string>();
	}
	auto const tree{trees::ClassicModelTree(Model, texture, scale, 0.0, 0.0, settings)};
	std::vector<trees::variant> variants;
	if (tree.has_value())
		variants.assign(static_cast<std::size_t>(settings.variants), tree->model);
	for (auto index{0}; auto &variant : variants)
		variant.index = ++index;
	return variants;
}

// Variant noted in Missing, once (Seen), unless its model is in Folder
void noteMissing(trees::variant const &Variant, std::string const &Folder, std::set<std::string, std::less<>> &Seen, std::vector<Growth> &Missing)
{
	if (false == Seen.insert(Variant.name()).second)
		return;
	if (auto const path{Folder + Variant.name()}; FileCased(path + ".e3d").empty() && FileCased(path + ".t3d").empty())
	{
		auto &growth{Missing.emplace_back()};
		growth.variant = Variant;
		growth.path = path;
	}
}

// the variants the scenery names whose models aren't in Folder yet: its text read through once, the classic trees as
// treegenx.classic and treegenx.classicmodels turn them, with no node made of it
std::vector<Growth> missingVariants(std::string const &Scenery, std::string const &Folder)
{
	cParser parser{Scenery, cParser::buffer_FILE, Global.asCurrentSceneryPath, Global.bLoadTraction};
	if (Global.treegenx_classic)
		parser.rewriteIncludes([](std::string const &File, std::vector<std::string> const &Parameters) { return trees::classic_tree_text(File, Parameters, trees::pool_settings{}); });
	std::set<std::string, std::less<>> seen;
	std::vector<Growth> missing;
	// to the first empty token, as the load reads it: a file which can't be read gives none
	auto token{parser.getToken<std::string>()};
	while (false == token.empty())
	{
		if (Global.treegenxClassicModels && (token == "tree.t3d" || token == "tree_small.t3d"))
		{
			for (auto const &variant : classicModelVariants(token, parser))
				noteMissing(variant, Folder, seen, missing);
		}
		else if (auto const variant{trees::is_tree(token) ? trees::parse_variant(token) : std::nullopt}; variant.has_value())
			noteMissing(*variant, Folder, seen, missing);
		token = parser.getToken<std::string>();
	}
	return missing;
}

// the jobs of growAhead() taken one by one by a thread, till there are none left
void growJobs(std::vector<Growth> &Jobs, std::atomic<std::size_t> &Next, trees::MadeAs const &Made)
{
	for (auto index{Next++}; index < Jobs.size(); index = Next++)
	{
		auto &job{Jobs[index]};
		auto const start{std::chrono::steady_clock::now()};
		try
		{
			job.written = trees::write_variant(job.variant, Made, profiles_folder, job.path + ".t3d", job.error, &job.warnings);
		}
		catch (std::exception const &fault)
		{
			job.error = fault.what();
		}
		job.seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
	}
}

// the textures of the species of the jobs, made here one species at a time: the variants of a species share them, and the threads
// of growAhead() then only find them there
void writeTexturesOf(std::vector<Growth> const &Jobs, trees::MadeAs const &Made, std::string const &Folder)
{
	std::error_code ignored;
	std::filesystem::create_directories(Folder, ignored);
	std::set<std::string, std::less<>> species;
	for (auto const &job : Jobs)
	{
		if (false == species.insert(job.variant.species).second)
			continue;
		// a species which can't be read, or textures which can't be written: its jobs fail and are made, and told of, as before
		std::string error;
		if (auto const profile{trees::species_named(job.variant.species, profiles_folder)}; profile.has_value())
			trees::write_textures(*profile, Made.time, Folder, error, Made.detailed);
	}
}

// the models of the variants the scenery names, made at once on all the processors when the first of them has to be made: the load
// waits for them all, but for a fraction of the time it would wait for them one by one. a model which isn't made here is made, or
// told of, by make() as before, so the trees are the same either way
void growAhead(SessionState &Kept)
{
	if (Kept.scenery.empty())
		return;
	auto const start{std::chrono::steady_clock::now()};
	auto const made{Kept.models.Made()};
	auto const folder{std::string{paths::models} + trees::made_folder(made.time, made.share, made.detailed)};
	std::vector<Growth> jobs;
	{
		// read on a thread of its own, where no recording of the logic cache is lent to the includes it opens (cParser), and
		// what the load logs of its files isn't logged twice. the terrain left out for the binary one is counted by the load
		auto const skipped{Global.file_binary_terrain_skipped};
		std::jthread reader{[&jobs, &Kept, &folder] {
			SetLogMuted(true);
			try
			{
				jobs = missingVariants(Kept.scenery, folder);
			}
			catch (std::exception const &)
			{
				// what the load can't read it tells of itself; the trees are then made one by one as they come
				jobs.clear();
			}
		}};
		reader.join();
		Global.file_binary_terrain_skipped = skipped;
	}
	if (jobs.empty())
		return;
	writeTexturesOf(jobs, made, folder);
	auto const threads{std::clamp<std::size_t>(std::thread::hardware_concurrency(), 1, jobs.size())};
	{
		std::atomic<std::size_t> next{0};
		std::vector<std::jthread> workers;
		for (std::size_t thread = 0; thread < threads; ++thread)
			workers.emplace_back([&jobs, &next, &made] { growJobs(jobs, next, made); });
	}
	auto written{0};
	for (auto const &job : jobs)
	{
		if ((false == job.warnings.empty()) && Kept.toldProfiles.insert(job.variant.species).second)
			for (auto const &warning : job.warnings)
				ErrorLog("TreeGenX: " + warning, logtype::model);
		if (false == job.written)
			continue;
		++written;
		WriteLog(std::format("TreeGenX: made the model of {} for the {} in {:.2f} s", job.variant.name(), trees::season_name(made.time), job.seconds), logtype::model);
	}
	auto const took{std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count()};
	WriteLog(std::format("TreeGenX: made {} models of the scenery's trees on {} threads in {:.2f} s", written, threads, took), logtype::model);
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
	// a variant whose species has no profile can't be grown: it doesn't start the batch, which would run on every load then
	if ((false == kept.grownAhead) && trees::species_named(Variant.species, profiles_folder).has_value())
	{
		kept.grownAhead = true;
		growAhead(kept);
		if (false == FileCased(path + ".t3d").empty())
			return true;
	}
	auto const start{std::chrono::steady_clock::now()};
	std::vector<std::string> warnings;
	auto written{false};
	try
	{
		written = trees::write_variant(Variant, kept.models.Made(), profiles_folder, path + ".t3d", Error, &warnings);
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

void range_levels(TModel3d &Model)
{
	auto const range{Global.treegenxLodRange};
	if (range >= 1.f)
		return;
	auto const ranged = [range](float const Square) {
		auto const distance{std::sqrt(Square)};
		auto const result{trees::ranged_distance(distance, range, trees::shaped_leaves_end)};
		return result == distance ? Square : result * result;
	};
	// the levels lie side by side under the root (treeexport.cpp)
	for (auto *submodel{Model.Root}; submodel != nullptr; submodel = submodel->Next)
	{
		submodel->fSquareMinDist = ranged(submodel->fSquareMinDist);
		submodel->fSquareMaxDist = ranged(submodel->fSquareMaxDist);
	}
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
	kept.scenery.clear();
	kept.grownAhead = false;
}

void Loading(std::string_view const Scenery)
{
	state().scenery = Scenery;
}

} // namespace treegenx
