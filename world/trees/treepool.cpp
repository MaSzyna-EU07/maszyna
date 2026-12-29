/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "world/trees/treepool.h"

#include <algorithm>
#include <charconv>
#include <cctype>
#include <cmath>
#include <filesystem>
#include <format>
#include <fstream>
#include <sstream>

#include "world/trees/treemath.h"

namespace trees
{

namespace
{

constexpr float lowest_class{2.f};
constexpr float tallest_class{45.f};

char form_letter(form const Grown)
{
	using enum form;
	switch (Grown)
	{
	case forest:
		return 'f';
	case edge:
		return 'e';
	case open:
	default:
		return 'o';
	}
}

std::optional<form> form_of_letter(char const Letter)
{
	using enum form;
	switch (Letter)
	{
	case 'f':
		return forest;
	case 'e':
		return edge;
	case 'o':
		return open;
	default:
		return std::nullopt;
	}
}

bool number_of(std::string_view const Text, int &Value)
{
	auto const result{std::from_chars(Text.data(), Text.data() + Text.size(), Value)};
	return result.ec == std::errc{} && result.ptr == Text.data() + Text.size();
}

// a number 0..1 of the seed and a salt, the same everywhere
float share_of(std::uint32_t const Seed, std::uint32_t const Salt)
{
	random draw{Seed, 0x7265657300000000ULL + Salt};
	return draw.unit();
}

} // namespace

bool is_tree_model(std::string_view const Filename)
{
	std::string name;
	name.reserve(Filename.size());
	for (char const c : Filename)
	{
		auto const lower{static_cast<char>(std::tolower(static_cast<unsigned char>(c)))};
		name.push_back(lower == '\\' ? '/' : lower);
	}
	return name.starts_with("models/" + std::string{pool_folder}) || name.starts_with(pool_folder);
}

bool two_sided_submodel(std::string_view const Filename, std::string_view const Submodel)
{
	return is_tree_model(Filename) && seen_from_both_sides(Submodel);
}

bool translucent_leaves(std::string_view const Texture)
{
	if (false == is_tree_model(Texture))
		return false;
	auto name{Texture.substr(Texture.find_last_of("/\\") + 1)};
	name = name.substr(0, name.find('.'));
	// the three shades of the leaves, and nothing else of a tree: its bark, its twigs
	constexpr std::string_view leaves{"_leaves"};
	auto const at{name.rfind(leaves)};
	return at != std::string_view::npos && name.size() == at + leaves.size() + 1 && name.back() >= '0' && name.back() <= '2';
}

std::string variant::name() const
{
	return std::format("{}_h{}_{}_v{}", species, height, form_letter(grown), index);
}

std::string variant::model() const
{
	return std::string{pool_folder} + name();
}

std::optional<variant> parse_variant(std::string_view Name)
{
	// the folder and the extension off, if they're there
	if (auto const slash{Name.find_last_of("/\\")}; slash != std::string_view::npos)
		Name.remove_prefix(slash + 1);
	if (auto const dot{Name.rfind('.')}; dot != std::string_view::npos)
		Name.remove_suffix(Name.size() - dot);
	// from the end: _v2, _o, _h14, the rest is the species
	auto const v{Name.rfind("_v")};
	if (v == std::string_view::npos || v < 4)
		return std::nullopt;
	variant result;
	if (false == number_of(Name.substr(v + 2), result.index) || result.index < 1)
		return std::nullopt;
	auto const rest{Name.substr(0, v)};
	if (rest.size() < 3 || rest[rest.size() - 2] != '_')
		return std::nullopt;
	auto const grown{form_of_letter(rest.back())};
	if (false == grown.has_value())
		return std::nullopt;
	result.grown = *grown;
	auto const before{rest.substr(0, rest.size() - 2)};
	auto const h{before.rfind("_h")};
	if (h == std::string_view::npos || h == 0)
		return std::nullopt;
	if (false == number_of(before.substr(h + 2), result.height) || result.height < 1 || result.height > 80)
		return std::nullopt;
	result.species = std::string{before.substr(0, h)};
	return result;
}

int class_height(float const Height, pool_settings const &Settings)
{
	auto const step{1.f + std::max(0.05f, Settings.step)};
	auto height{lowest_class};
	// the class whose height is nearest, by ratio
	while (height * std::sqrt(step) < Height && height < tallest_class)
		height *= step;
	return std::max(1, static_cast<int>(height + 0.5f));
}

placement place(std::string_view const Species, float const Height, form const Grown, std::uint32_t const Seed, pool_settings const &Settings)
{
	placement result;
	result.model.species = std::string{Species};
	result.model.grown = Grown;
	result.model.height = class_height(Height, Settings);
	auto const variants{std::max(1, Settings.variants)};
	result.model.index = 1 + std::min(variants - 1, static_cast<int>(share_of(Seed, 1) * static_cast<float>(variants)));
	auto const tall{std::max(0.3f, Height) / static_cast<float>(result.model.height)};
	// as wide as tall, give or take a little: two trees of the same variant and height aren't the same width
	auto const wide{tall * (0.88f + 0.24f * share_of(Seed, 2))};
	result.scale = glm::vec3{wide, tall, wide};
	result.yaw = 360.f * share_of(Seed, 3);
	return result;
}

instance instance_of(variant const &Variant)
{
	instance result;
	result.seed = static_cast<std::uint32_t>(hash_text(Variant.name()));
	result.height = static_cast<float>(Variant.height);
	result.grown = Variant.grown;
	return result;
}

season season_of(int const YearDay)
{
	using enum season;
	// as the game turns the seasons of its textures (world_environment::compute_season()), so the trees go with the rest
	if (YearDay > 65 && YearDay <= 158)
		return spring;
	if (YearDay > 158 && YearDay <= 252)
		return summer;
	if (YearDay > 252 && YearDay <= 341)
		return autumn;
	return winter;
}

std::string_view season_name(season const Season)
{
	using enum season;
	switch (Season)
	{
	case spring:
		return "spring";
	case autumn:
		return "autumn";
	case winter:
		return "winter";
	case summer:
	default:
		return "summer";
	}
}

std::string made_folder(season const Season, float const Share, bool const detailed)
{
	return std::format("{}{}_{}_g{}{}/", pool_folder, season_name(Season), static_cast<int>(std::clamp(Share, 0.05f, 1.f) * 100.f + 0.5f), generator_version, detailed ? "d" : "");
}

namespace
{

// the profile of the species Id in its file in the folder Profiles, with the warnings it was read with told in Warnings: none where
// there's no such file or it isn't a profile
std::optional<species> profileInFolder(std::string_view const Id, std::string_view const Profiles, std::vector<std::string> *const Warnings)
{
	auto const path{std::filesystem::path{Profiles} / (std::string{Id} + ".txt")};
	std::ifstream file{path, std::ios::binary};
	if (false == file.good())
		return std::nullopt;
	std::stringstream text;
	text << file.rdbuf();
	std::string error;
	std::vector<std::string> warnings;
	auto read{parse_species(text.str(), error, &warnings)};
	if (Warnings != nullptr)
	{
		for (auto const &warning : warnings)
			Warnings->push_back(std::format("{}: {}", path.generic_string(), warning));
		if (false == read.has_value())
			Warnings->push_back(std::format("{}: {}, the species is taken as the game knows it", path.generic_string(), error));
	}
	if (read.has_value())
	{
		// the file is the profile of the species it's named after, whatever id it gives itself
		read->id = std::string{Id};
	}
	return read;
}

} // namespace

std::optional<species> species_named(std::string_view const Id, std::string_view const Profiles, std::vector<std::string> *const Warnings)
{
	if (false == Profiles.empty())
	{
		if (auto read{profileInFolder(Id, Profiles, Warnings)}; read.has_value())
			return read;
	}
	return builtin_species(Id);
}

bool write_variant(variant const &Variant, MadeAs const &madeAs, std::string_view const Profiles, std::filesystem::path const &Path, std::string &Error,
                   std::vector<std::string> *const Warnings)
{
	auto const profile{species_named(Variant.species, Profiles, Warnings)};
	if (false == profile.has_value())
	{
		Error = std::format("no species {}", Variant.species);
		return false;
	}
	auto const tree{instance_of(Variant)};
	auto const skeleton{grow(*profile, tree)};
	// a bare tree shows its twigs: the triangles the leaves don't take go to them
	auto const bare{look_of(*profile, madeAs.time, madeAs.detailed).leaves <= 0.f};
	std::vector<tree_mesh> meshes;
	for (int level = 0; level < levels; ++level)
		meshes.push_back(build_mesh(skeleton, *profile, tree, level, bare ? 1.f : madeAs.share, bare, madeAs.detailed));
	std::error_code made;
	std::filesystem::create_directories(Path.parent_path(), made);
	// the textures of the species beside the model, the first time a model of it is made in the folder
	if (false == write_textures(*profile, madeAs.time, Path.parent_path().generic_string() + "/", Error, madeAs.detailed))
		return false;
	// written aside and renamed, so a model half written is never read
	auto const part{std::filesystem::path{Path}.concat(".part")};
	{
		std::ofstream out{part, std::ios::binary | std::ios::trunc};
		if (false == out.good())
		{
			Error = std::format("can't write {}", part.string());
			return false;
		}
		export_settings settings;
		settings.time = madeAs.time;
		settings.textured = true;
		settings.detailed = madeAs.detailed;
		auto const distances{variant_distances(Variant.height)};
		settings.distances.assign(distances.begin(), distances.end());
		write_t3d(out, meshes, *profile, settings);
		if (false == out.good())
		{
			Error = std::format("can't write {}", part.string());
			return false;
		}
	}
	std::filesystem::rename(part, Path, made);
	if (made)
	{
		Error = std::format("can't put {} in place: {}", Path.string(), made.message());
		return false;
	}
	return true;
}

} // namespace trees
