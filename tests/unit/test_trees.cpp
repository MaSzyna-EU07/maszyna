// the tree generator (world/trees): the profiles of the species, the growth of the skeleton, the geometry and the text model

#include "doctest.h"

#include "scratch.h"
#include "world/trees/treeclassic.h"
#include "world/trees/treeexport.h"
#include "world/trees/treehabitat.h"
#include "world/trees/treemath.h"
#include "world/trees/treemodels.h"
#include "world/trees/treepool.h"
#include "world/trees/treetexture.h"
#include "world/windgust.h"

#include <glm/gtc/packing.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <format>
#include <fstream>
#include <limits>
#include <set>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

namespace
{

trees::species species_named(std::string_view const Id)
{
	auto found{trees::builtin_species(Id)};
	REQUIRE(found.has_value());
	return found.value();
}

trees::instance tree_of(trees::species const &Species, std::uint32_t const Seed, float const Share = 0.5f)
{
	trees::instance tree;
	tree.seed = Seed;
	tree.height = Species.height_min + (Species.height_max - Species.height_min) * Share;
	return tree;
}

std::size_t triangle_count(trees::tree_mesh const &Mesh)
{
	std::size_t count{0};
	for (auto const &part : Mesh.parts)
		count += part.indices.size() / 3;
	return count;
}

// the positions of the points to a centimetre, folded into one number: what a different growth would change
std::uint64_t fingerprint(trees::skeleton const &Skeleton)
{
	auto hash{trees::hash_text("skeleton")};
	auto const fold{[&hash](std::int64_t const Value)
	                {
		                hash ^= static_cast<std::uint64_t>(Value);
		                hash *= 0x100000001b3ULL;
	                }};
	fold(static_cast<std::int64_t>(Skeleton.nodes.size()));
	for (auto const &point : Skeleton.nodes)
	{
		fold(point.parent);
		fold(std::llround(point.position.x * 100.f));
		fold(std::llround(point.position.y * 100.f));
		fold(std::llround(point.position.z * 100.f));
	}
	return hash;
}

bool finite(glm::vec3 const &Vector)
{
	return std::isfinite(Vector.x) && std::isfinite(Vector.y) && std::isfinite(Vector.z);
}

} // namespace

TEST_CASE("trees: every species the game knows reads, with a name and sensible numbers")
{
	auto const ids{trees::builtin_species()};
	CHECK(ids.size() >= 6);
	for (auto const &id : ids)
	{
		CAPTURE(id);
		std::string error;
		auto const species{trees::parse_species(trees::builtin_species_text(id), error)};
		REQUIRE_MESSAGE(species.has_value(), error);
		CHECK(species->id == id);
		CHECK(false == species->name.empty());
		CHECK(species->height_min > 0.f);
		CHECK(species->height_min <= species->height_max);
		CHECK(species->leaf_size > 0.f);
	}
}

TEST_CASE("trees: a fault in a profile is told with its line, and the profile is read without the line")
{
	std::string error;
	std::vector<std::string> warnings;
	// too few numbers: the line is left out, the species keeps the heights it has without a profile
	auto const short_line{trees::parse_species("id test\nheight 5\n", error, &warnings)};
	REQUIRE(short_line.has_value());
	REQUIRE(warnings.size() == 1);
	CHECK(warnings.front().find("line 2") != std::string::npos);
	CHECK(short_line->height_min == doctest::Approx(trees::species{}.height_min));
	CHECK(short_line->height_max == doctest::Approx(trees::species{}.height_max));
	warnings.clear();
	auto const unknown{trees::parse_species("id test\nbranches 4\nleaf_size 0.1\n", error, &warnings)};
	REQUIRE(unknown.has_value());
	REQUIRE(warnings.size() == 1);
	CHECK(warnings.front().find("unknown key") != std::string::npos);
	CHECK(unknown->leaf_size == doctest::Approx(0.1f));
	// the one thing a profile can't do without
	CHECK_FALSE(trees::parse_species("name \"Bez id\"\n", error).has_value());
	CHECK(error.find("no id") != std::string::npos);
	auto const read{trees::parse_species("# a comment\nid test # and another\nname \"Drzewo testowe\"\nheight 4 9\nleaf_summer 1 2 3\nevergreen 1\n", error)};
	REQUIRE(read.has_value());
	CHECK(read->name == "Drzewo testowe");
	CHECK(read->height_max == doctest::Approx(9.f));
	CHECK(read->leaf_summer == glm::ivec3{1, 2, 3});
	CHECK(read->evergreen);
}

TEST_CASE("trees: the same seed grows the same tree, another seed another one")
{
	auto const oak{species_named("dab_szypulkowy")};
	auto const first{trees::grow(oak, tree_of(oak, 7))};
	auto const again{trees::grow(oak, tree_of(oak, 7))};
	auto const other{trees::grow(oak, tree_of(oak, 8))};
	CHECK(fingerprint(first) == fingerprint(again));
	CHECK(fingerprint(first) != fingerprint(other));
	auto const mesh{trees::build_mesh(first, oak, tree_of(oak, 7), 0)};
	auto const mesh_again{trees::build_mesh(again, oak, tree_of(oak, 7), 0)};
	CHECK(mesh.triangles() == mesh_again.triangles());
}

TEST_CASE("trees: a seed gives the same tree on every compiler")
{
	// written down from a build with GCC 13; a build that grows another tree has arithmetic that differs (see treemath.h), and
	// the trees of the sceneries would not be the same for every player
	auto const birch{species_named("brzoza_brodawkowata")};
	auto const skeleton{trees::grow(birch, tree_of(birch, 2026))};
	CHECK(fingerprint(skeleton) == 0x3973b55d262a3c8cULL);
}

TEST_CASE("trees: every species grows as tall as asked, whole, with sound branches")
{
	for (auto const &id : trees::builtin_species())
	{
		CAPTURE(id);
		auto const species{species_named(id)};
		auto const tree{tree_of(species, 11)};
		auto const skeleton{trees::grow(species, tree)};
		REQUIRE(skeleton.nodes.size() > 50);
		CHECK(skeleton.maximum.y == doctest::Approx(tree.height).epsilon(0.15));
		for (std::size_t index = 0; index < skeleton.nodes.size(); ++index)
		{
			auto const &point{skeleton.nodes[index]};
			REQUIRE(point.parent < static_cast<int>(index));
			REQUIRE(finite(point.position));
			REQUIRE(point.radius > 0.f);
			REQUIRE(point.bone >= 0);
			REQUIRE(point.bone < static_cast<int>(skeleton.bones.size()));
		}
		// a branch is never thicker than the one it grows from
		for (auto const &point : skeleton.nodes)
			if (point.parent >= 0)
				REQUIRE(point.radius <= skeleton.nodes[point.parent].radius * 1.01f);
	}
}

TEST_CASE("trees: the bones are few and hang together")
{
	auto const willow{species_named("wierzba_placzaca")};
	auto const skeleton{trees::grow(willow, tree_of(willow, 3))};
	REQUIRE(false == skeleton.bones.empty());
	CHECK(skeleton.bones.size() <= trees::bones_most);
	CHECK(skeleton.bones.front().parent == -1);
	for (std::size_t index = 0; index < skeleton.bones.size(); ++index)
	{
		// up the parents to the trunk, without a loop
		auto bone{static_cast<int>(index)};
		auto steps{0};
		while (bone >= 0 && steps <= trees::bones_most)
		{
			bone = skeleton.bones[bone].parent;
			++steps;
		}
		CHECK(bone == -1);
		CHECK(skeleton.bones[index].stiffness > 0.f);
	}
}

TEST_CASE("trees: nothing grows above a line over the tree")
{
	auto const oak{species_named("dab_szypulkowy")};
	auto tree{tree_of(oak, 5)};
	tree.trim_height = 9.f;
	auto const skeleton{trees::grow(oak, tree)};
	for (auto const &point : skeleton.nodes)
		REQUIRE(point.position.y <= 9.f + 0.05f);
	CHECK(skeleton.maximum.y < 9.5f);
}

TEST_CASE("trees: a tree of the forest has its crown higher, a poor one has dead branches")
{
	auto const oak{species_named("dab_szypulkowy")};
	auto const lowest_leafy{[](trees::skeleton const &Skeleton)
	                        {
		                        auto lowest{1e9f};
		                        for (auto const &point : Skeleton.nodes)
			                        if (point.order >= 1)
				                        lowest = std::min(lowest, point.position.y);
		                        return lowest;
	                        }};
	auto open{tree_of(oak, 9)};
	auto forest{open};
	forest.grown = trees::form::forest;
	CHECK(lowest_leafy(trees::grow(oak, forest)) > lowest_leafy(trees::grow(oak, open)) + 1.f);
	CHECK(std::ranges::none_of(trees::grow(oak, open).nodes, &trees::node::dead));
	auto poor{open};
	poor.vitality = 0.3f;
	CHECK(std::ranges::any_of(trees::grow(oak, poor).nodes, &trees::node::dead));
}

TEST_CASE("trees: the geometry is sound, within its budget, and the leaves come in the order of their rank")
{
	for (auto const &id : trees::builtin_species())
	{
		CAPTURE(id);
		auto const species{species_named(id)};
		auto const tree{tree_of(species, 21, 1.f)};
		auto const skeleton{trees::grow(species, tree)};
		auto const full{trees::build_mesh(skeleton, species, tree, 0)};
		auto const lighter{trees::build_mesh(skeleton, species, tree, 1)};
		// the nearest level of a tall tree in leaf within what a few dozen of them by the tracks can carry
		CHECK(full.triangles() < 70000);
		CHECK(lighter.triangles() < full.triangles());
		for (auto const &part : full.parts)
		{
			REQUIRE(part.indices.size() % 3 == 0);
			for (auto const index : part.indices)
				REQUIRE(index < part.vertices.size());
			for (auto const &point : part.vertices)
			{
				REQUIRE(finite(point.position));
				REQUIRE(glm::length(point.normal) == doctest::Approx(1.f).epsilon(0.01));
				REQUIRE(point.bone < skeleton.bones.size());
			}
		}
		auto const *leaves{full.find(trees::part::leaves)};
		REQUIRE(leaves != nullptr);
		auto const sorted{std::ranges::is_sorted(leaves->indices, {}, [leaves](std::uint32_t const Index) { return leaves->vertices[Index].rank; })};
		CHECK(sorted);
	}
}

TEST_CASE("trees: the triangles of the bark face out")
{
	auto const oak{species_named("dab_szypulkowy")};
	auto const tree{tree_of(oak, 4)};
	auto const mesh{trees::build_mesh(trees::grow(oak, tree), oak, tree, 0)};
	auto const *bark{mesh.find(trees::part::bark)};
	REQUIRE(bark != nullptr);
	std::size_t outward{0};
	std::size_t counted{0};
	for (std::size_t index = 0; index + 2 < bark->indices.size(); index += 3)
	{
		auto const &a{bark->vertices[bark->indices[index]]};
		auto const &b{bark->vertices[bark->indices[index + 1]]};
		auto const &c{bark->vertices[bark->indices[index + 2]]};
		auto const face{glm::cross(b.position - a.position, c.position - a.position)};
		if (glm::length(face) < 1e-9f)
			continue;
		++counted;
		if (glm::dot(face, a.normal + b.normal + c.normal) > 0.f)
			++outward;
	}
	CHECK(static_cast<double>(outward) >= 0.97 * static_cast<double>(counted));
}

TEST_CASE("trees: the text model has every level of detail and drops the leaves of the winter")
{
	auto const oak{species_named("dab_szypulkowy")};
	auto const birch{species_named("brzoza_brodawkowata")};
	auto const write{[](trees::species const &Species, trees::season const Time)
	                 {
		                 auto const tree{tree_of(Species, 1, 0.f)};
		                 auto const skeleton{trees::grow(Species, tree)};
		                 std::vector const levels{trees::build_mesh(skeleton, Species, tree, 0), trees::build_mesh(skeleton, Species, tree, 1)};
		                 std::ostringstream out;
		                 trees::export_settings settings;
		                 settings.time = Time;
		                 trees::write_t3d(out, levels, Species, settings);
		                 return out.str();
	                 }};
	auto const summer{write(birch, trees::season::summer)};
	CHECK(summer.find("Name: lod0_bark") != std::string::npos);
	CHECK(summer.find("Name: lod1_bark") != std::string::npos);
	CHECK(summer.find("Name: lod0_leaves0") != std::string::npos);
	CHECK(summer.find("MinDistance: 150") != std::string::npos);
	auto const winter{write(birch, trees::season::winter)};
	CHECK(winter.find("leaves") == std::string::npos);
	// the oak keeps its dry leaves over the winter
	CHECK(write(oak, trees::season::winter).find("lod0_leaves0") != std::string::npos);
}

TEST_CASE("treegenx: a variant of the pool is named and read back")
{
	trees::variant made;
	made.species = "dab_szypulkowy";
	made.height = 14;
	made.grown = trees::form::forest;
	made.index = 2;
	CHECK(made.name() == "dab_szypulkowy_h14_f_v2");
	CHECK(made.model() == "treegenx/dab_szypulkowy_h14_f_v2");
	for (auto const name : {"dab_szypulkowy_h14_f_v2", "treegenx/dab_szypulkowy_h14_f_v2.t3d", "models/treegenx/dab_szypulkowy_h14_f_v2"})
	{
		CAPTURE(name);
		auto const read{trees::parse_variant(name)};
		REQUIRE(read.has_value());
		CHECK(read->species == "dab_szypulkowy");
		CHECK(read->height == 14);
		CHECK(read->grown == trees::form::forest);
		CHECK(read->index == 2);
	}
	CHECK_FALSE(trees::parse_variant("drzewa/dab01").has_value());
	CHECK_FALSE(trees::parse_variant("dab_h14_x_v2").has_value());
	CHECK_FALSE(trees::parse_variant("dab_h0_o_v2").has_value());
	CHECK_FALSE(trees::parse_variant("dab_h14_o_v0").has_value());
}

TEST_CASE("treegenx: a tree gets its variant and size from its seed, as tall as the data")
{
	trees::pool_settings pool;
	auto const first{trees::place("brzoza_brodawkowata", 17.3f, trees::form::open, 77, pool)};
	auto const again{trees::place("brzoza_brodawkowata", 17.3f, trees::form::open, 77, pool)};
	CHECK(first.model.name() == again.model.name());
	CHECK(first.yaw == again.yaw);
	CHECK(first.model.index >= 1);
	CHECK(first.model.index <= pool.variants);
	CHECK(first.scale.y * static_cast<float>(first.model.height) == doctest::Approx(17.3f));
	CHECK(first.scale.x == doctest::Approx(first.scale.y).epsilon(0.15));
	// the classes go up by the step: a class is never more than half a step off the tree
	for (int step = 0; step < 55; ++step)
	{
		// from 2 m up to under 40 m, every 0.7 m
		auto const height{2.f + 0.7f * static_cast<float>(step)};
		auto const of{static_cast<float>(trees::class_height(height, pool))};
		CHECK(of / height < 1.f + pool.step);
		CHECK(height / of < 1.f + pool.step);
	}
	// the variants of a species of a height spread over the pool
	std::set<int> used;
	for (std::uint32_t seed = 0; seed < 200; ++seed)
		used.insert(trees::place("sosna_zwyczajna", 20.f, trees::form::forest, seed, pool).model.index);
	CHECK(static_cast<int>(used.size()) == pool.variants);
}

TEST_CASE("treegenx: a variant is written as a text model for its time of the year")
{
	test::scratch_folder const folder{"treegenx_variant"};
	auto const path{folder.path("mirabelka_h4_o_v1.t3d")};
	trees::variant shrub;
	shrub.species = "mirabelka";
	shrub.height = 4;
	shrub.index = 1;
	std::string error;
	REQUIRE(trees::write_variant(shrub, trees::MadeAs{trees::season::spring, 0.4f}, "", path, error));
	std::ifstream file{path, std::ios::binary};
	std::stringstream text;
	text << file.rdbuf();
	file.close(); // Windows keeps a file that is open from being removed
	CHECK(text.str().find("Name: lod0_flowers") != std::string::npos);
	CHECK(text.str().find("Name: lod1_bark") != std::string::npos);
	CHECK_FALSE(std::filesystem::exists(path + ".part"));
	trees::variant unknown{shrub};
	unknown.species = "baobab";
	CHECK_FALSE(trees::write_variant(unknown, trees::MadeAs{trees::season::summer, 0.4f}, "", path, error));
	CHECK(error.find("baobab") != std::string::npos);
	CHECK(trees::made_folder(trees::season::autumn, 0.4f) == std::format("treegenx/autumn_40_g{}/", trees::generator_version));
	CHECK(trees::season_of(200) == trees::season::summer);
	CHECK(trees::season_of(10) == trees::season::winter);
}

TEST_CASE("treegenx: every species the mixes name is one the game knows")
{
	auto const known{trees::builtin_species()};
	auto const mixes{trees::mixes::defaults()};
	for (auto const &entries : mixes.entries)
	{
		CHECK(false == entries.empty());
		for (auto const &entry : entries)
		{
			CAPTURE(entry.species);
			CHECK(std::ranges::find(known, entry.species) != known.end());
		}
	}
	for (auto const code : {"SO", "ŚW", "DB", "BK", "BRZ", "OL", "GB", "LP", "TP", "AK"})
	{
		CAPTURE(code);
		CHECK(std::ranges::find(known, trees::species_of_code(code)) != known.end());
	}
}

TEST_CASE("treegenx: the answers of the forest services are read by their words")
{
	auto const pine{trees::read_forest_answer("<table><tr><td>x_kod</td><td>PTLZ01</td></tr><tr><td>rodzaj</td><td>las iglasty</td></tr></table>"
	                                          "<table><tr><td>gatunek panujący</td><td>SO</td><td>siedlisko</td><td>BMśw</td></tr></table>")};
	CHECK(pine.kind == trees::cover::forest);
	CHECK(pine.leaves == trees::leaf_kind::conifer);
	CHECK(pine.species == "sosna_zwyczajna");
	CHECK(pine.habitat == "BMśw");
	auto const bushes{trees::read_forest_answer("<td>zarośla krzewów</td>")};
	CHECK(bushes.kind == trees::cover::bushes);
	auto const nothing{trees::read_forest_answer("<html><body>no features found</body></html>")};
	CHECK(nothing.kind == trees::cover::none);
	CHECK(nothing.species.empty());
	// the habitat says what kind of forest it is, before the leaves
	trees::context wet;
	wet.forest.kind = trees::cover::forest;
	wet.forest.habitat = "Ol";
	trees::nearness const nearby;
	CHECK(trees::setting_of(wet, nearby) == trees::setting::forest_wet);
	trees::context field;
	field.track = 12.f;
	CHECK(trees::setting_of(field, nearby) == trees::setting::trackside);
	field.water = 5.f;
	CHECK(trees::setting_of(field, nearby) == trees::setting::waterside);
}

TEST_CASE("treegenx: the mixes are kept as text and read back, and a species goes only to the heights it's for")
{
	auto mixes{trees::mixes::defaults()};
	mixes.dominant = 0.5f;
	mixes.reach.track = 40.f;
	mixes.of(trees::setting::open) = {{"tarnina", 1.f, 0.f, 4.f}, {"dab_szypulkowy", 1.f, 4.f, 100.f}};
	std::string error;
	auto const read{trees::mixes::read(mixes.write(), error)};
	REQUIRE_MESSAGE(read.has_value(), error);
	CHECK(read->dominant == doctest::Approx(0.5f));
	CHECK(read->reach.track == doctest::Approx(40.f));
	REQUIRE(read->of(trees::setting::open).size() == 2);
	CHECK(read->of(trees::setting::open).front().tallest == doctest::Approx(4.f));
	trees::context place;
	for (std::uint32_t seed = 0; seed < 100; ++seed)
	{
		place.height = 2.5f;
		CHECK(trees::choose(place, *read, seed) == "tarnina");
		place.height = 20.f;
		CHECK(trees::choose(place, *read, seed) == "dab_szypulkowy");
	}
	// the dominant species of the stand, about as often as set
	place.forest.kind = trees::cover::forest;
	place.forest.species = "buk_zwyczajny";
	auto dominant{0};
	for (std::uint32_t seed = 0; seed < 1000; ++seed)
		dominant += trees::choose(place, *read, seed) == "buk_zwyczajny" ? 1 : 0;
	CHECK(dominant > 400);
	CHECK(dominant < 700);
	CHECK_FALSE(trees::mixes::read("dab_szypulkowy 3\n", error).has_value());
	CHECK(error.find("line 1") != std::string::npos);
}

TEST_CASE("treegenx: the textures of a species tile, carry its colours and are written as TGA")
{
	auto const birch{trees::builtin_species("brzoza_brodawkowata")};
	auto const oak{trees::builtin_species("dab_szypulkowy")};
	REQUIRE(birch.has_value());
	REQUIRE(oak.has_value());
	CHECK(trees::look_of_bark(*birch) == trees::bark_look::birch);
	CHECK(trees::look_of_bark(*oak) == trees::bark_look::furrowed);
	auto const bark{trees::bark_image(*oak, oak->bark, false, 64)};
	REQUIRE(bark.rgb.size() == 64u * 64u * 3u);
	// the bark goes on round a branch and up it: its edges meet, the left column like the right one, the top row like the bottom one
	auto const at{[&bark](int const X, int const Y, int const Channel) { return static_cast<int>(bark.rgb[(static_cast<std::size_t>(Y) * 64u + static_cast<std::size_t>(X)) * 3u + static_cast<std::size_t>(Channel)]); }};
	int edges{0};
	for (int y = 0; y < 64; ++y)
		edges = std::max(edges, std::abs(at(0, y, 1) - at(63, y, 1)));
	for (int x = 0; x < 64; ++x)
		edges = std::max(edges, std::abs(at(x, 0, 1) - at(x, 63, 1)));
	CHECK(edges < 40);
	// on average about the colour of the profile
	double green{0.0};
	for (std::size_t index = 1; index < bark.rgb.size(); index += 3)
		green += bark.rgb[index];
	green /= 64.0 * 64.0;
	CHECK(green == doctest::Approx(static_cast<double>(oak->bark.g)).epsilon(0.35));
	auto const leaf{trees::leaf_image(*oak, oak->leaf_summer, 32)};
	CHECK(leaf.rgb.size() == 32u * 32u * 3u);
	// four leaves in a square, in the colours from the first to the last
	auto const atlas{trees::leaf_atlas(*oak, oak->leaf_spring, oak->leaf_autumn, 32)};
	CHECK(atlas.width == 64);
	CHECK(atlas.rgb.size() == 64u * 64u * 3u);
	CHECK(trees::texture_name(*oak, "bark") == "dab_szypulkowy_bark");
	test::scratch_folder const folder{"treegenx_texture"};
	auto const path{folder.path("bark.tga")};
	std::string error;
	REQUIRE(trees::write_tga(bark, path, error));
	CHECK(std::filesystem::file_size(path) == 18u + 64u * 64u * 3u);
}

namespace
{

// the area of the triangles of the leaves of a level, one side
double leaf_area(trees::tree_mesh const &Mesh)
{
	auto const *leaves{Mesh.find(trees::part::leaves)};
	if (leaves == nullptr)
		return 0.0;
	double area{0.0};
	for (std::size_t index = 0; index + 2 < leaves->indices.size(); index += 3)
	{
		auto const &a{leaves->vertices[leaves->indices[index]].position};
		auto const &b{leaves->vertices[leaves->indices[index + 1]].position};
		auto const &c{leaves->vertices[leaves->indices[index + 2]].position};
		area += 0.5 * static_cast<double>(glm::length(glm::cross(b - a, c - a)));
	}
	return area;
}

} // namespace

TEST_CASE("trees: every level of detail is lighter than the one before, and its crown as full")
{
	for (auto const &id : trees::builtin_species())
	{
		CAPTURE(id);
		auto const species{species_named(id)};
		auto const tree{tree_of(species, 5, 0.7f)};
		auto const skeleton{trees::grow(species, tree)};
		std::vector<trees::tree_mesh> levels;
		for (int level = 0; level < trees::levels; ++level)
			levels.push_back(trees::build_mesh(skeleton, species, tree, level));
		for (int level = 1; level < trees::levels; ++level)
		{
			CAPTURE(level);
			CHECK(levels[level].triangles() < levels[level - 1].triangles());
			// the clumps keep the area of the leaves they stand for, a little more for the gaps fewer, larger pieces leave
			auto const nearest{leaf_area(levels[0])};
			auto const area{leaf_area(levels[level])};
			CHECK(area > nearest * 0.6);
			CHECK(area < nearest * 4.0);
		}
		// the far level a few hundred triangles: thousands of trees are drawn with it
		CHECK(levels.back().triangles() < 1500);
	}
}

TEST_CASE("trees: the leaves are lit out of the crown on both sides, and deeper in it darker")
{
	auto const lime{species_named("lipa_drobnolistna")};
	auto const tree{tree_of(lime, 3)};
	auto const skeleton{trees::grow(lime, tree)};
	auto const mesh{trees::build_mesh(skeleton, lime, tree, 0)};
	auto const *leaves{mesh.find(trees::part::leaves)};
	REQUIRE(leaves != nullptr);
	CHECK(leaves->lit_as_crown);
	// the normals point out of the crown: away from its middle for most of the leaves
	glm::vec3 middle{0.f};
	for (auto const &point : leaves->vertices)
		middle += point.position;
	middle /= static_cast<float>(leaves->vertices.size());
	std::size_t outward{0};
	auto deep{0.f};
	auto out{0.f};
	std::size_t deep_count{0};
	std::size_t out_count{0};
	for (auto const &point : leaves->vertices)
	{
		if (glm::dot(point.normal, point.position - middle) > 0.f)
			++outward;
		auto const distance{glm::length(point.position - middle)};
		if (distance < 1.f)
		{
			deep += point.shade;
			++deep_count;
		}
		else if (distance > 3.f)
		{
			out += point.shade;
			++out_count;
		}
	}
	CHECK(static_cast<double>(outward) > 0.8 * static_cast<double>(leaves->vertices.size()));
	REQUIRE(deep_count > 0);
	REQUIRE(out_count > 0);
	CHECK(deep / static_cast<float>(deep_count) < out / static_cast<float>(out_count));
	// the text model keeps the normal out of the crown on the back of a leaf
	std::ostringstream text;
	trees::export_settings settings;
	trees::write_t3d(text, std::vector<trees::tree_mesh>{mesh}, lime, settings);
	CHECK(text.str().find("Name: lod0_leaves0") != std::string::npos);
	CHECK(text.str().find("Name: lod0_leaves2") != std::string::npos);
}

namespace
{

// the triangles of each submodel of a text model, by its name
std::vector<std::pair<std::string, std::size_t>> submodel_triangles(std::string const &Text)
{
	std::vector<std::pair<std::string, std::size_t>> submodels;
	std::istringstream in{Text};
	std::string line;
	std::string name;
	while (std::getline(in, line))
	{
		if (line.starts_with("Name: "))
			name = line.substr(6);
		else if (line.starts_with("NumIndices: "))
			submodels.emplace_back(name, static_cast<std::size_t>(std::stoul(line.substr(12))) / 3);
	}
	return submodels;
}

} // namespace

TEST_CASE("trees: only the leaves of a tree of the generator are drawn from both sides, every other submodel is culled")
{
	constexpr std::string_view tree{"models/treegenx/summer_40_g16/dab_szypulkowy_h14_o_v2"};
	CHECK(trees::two_sided_submodel(tree, "lod0_leaves0"));
	CHECK(trees::two_sided_submodel(tree, "lod3_leaves2"));
	CHECK(trees::two_sided_submodel("treegenx/brzoza_h12_o_v1", "lod1_twigs"));
	// the wood and the petals, written with a back of their own, are culled
	CHECK_FALSE(trees::two_sided_submodel(tree, "lod0_bark"));
	CHECK_FALSE(trees::two_sided_submodel(tree, "lod0_branches"));
	CHECK_FALSE(trees::two_sided_submodel(tree, "lod0_flowers"));
	CHECK_FALSE(trees::two_sided_submodel(tree, "lod0_fruits"));
	// a model which isn't a tree of the generator keeps its culling whatever its submodels are named
	CHECK_FALSE(trees::two_sided_submodel("models/drzewa/dab01", "lod0_leaves0"));
	CHECK_FALSE(trees::two_sided_submodel("models/moje/treegenx/dab", "lod0_twigs"));
	CHECK_FALSE(trees::two_sided_submodel("", "lod0_leaves0"));
}

TEST_CASE("trees: only the textures of the leaves of a tree of the generator let the sun through")
{
	CHECK(trees::translucent_leaves("models/treegenx/summer_40_g16/dab_szypulkowy_leaves0"));
	CHECK(trees::translucent_leaves("models/treegenx/summer_40_g16/dab_szypulkowy_leaves2.tga"));
	CHECK(trees::translucent_leaves("Models\\TreeGenX\\winter_100_g16\\topola_wloska_leaves1"));
	// the bark and the twigs of the tree, and a fourth shade nobody writes
	CHECK_FALSE(trees::translucent_leaves("models/treegenx/summer_40_g16/dab_szypulkowy_bark"));
	CHECK_FALSE(trees::translucent_leaves("models/treegenx/summer_40_g16/dab_szypulkowy_twig"));
	CHECK_FALSE(trees::translucent_leaves("models/treegenx/summer_40_g16/dab_szypulkowy_leaves3"));
	CHECK_FALSE(trees::translucent_leaves("models/treegenx/summer_40_g16/dab_szypulkowy_leaves"));
	// the leaves of any other model are drawn as they always were
	CHECK_FALSE(trees::translucent_leaves("models/drzewa/dab_leaves0"));
	CHECK_FALSE(trees::translucent_leaves("textures/l61_plants/drzewo1024a"));
	CHECK_FALSE(trees::translucent_leaves(""));
}

TEST_CASE("trees: the leaves are written once, the petals with their backs, and the nearest level has far fewer triangles")
{
	// the plum in the spring: its leaves and its flowers
	auto const plum{species_named("mirabelka")};
	auto const tree{tree_of(plum, 5)};
	auto const skeleton{trees::grow(plum, tree)};
	auto const share{trees::pool_settings{}.share};
	auto const mesh{trees::build_mesh(skeleton, plum, tree, 0, share)};
	auto const *leaves{mesh.find(trees::part::leaves)};
	auto const *flowers{mesh.find(trees::part::flowers)};
	REQUIRE(leaves != nullptr);
	REQUIRE(flowers != nullptr);
	REQUIRE(flowers->two_sided);
	REQUIRE_FALSE(flowers->lit_as_crown);
	trees::export_settings settings;
	settings.time = trees::season::summer;
	std::ostringstream summer;
	trees::write_t3d(summer, std::vector<trees::tree_mesh>{mesh}, plum, settings);
	// in the summer every leaf is on, each in one of the shades
	std::size_t leafTriangles{0};
	std::size_t written{0};
	for (auto const &[name, triangles] : submodel_triangles(summer.str()))
	{
		written += triangles;
		if (trees::seen_from_both_sides(name))
			leafTriangles += triangles;
	}
	CHECK(leafTriangles == leaves->indices.size() / 3);
	// the leaves were written twice before: of the nearest level as it was, about two in five triangles are gone
	auto const before{written + leafTriangles};
	MESSAGE("level 0 of the plum: ", written, " triangles, ", before, " with the leaves written twice");
	CHECK(static_cast<double>(written) < 0.7 * static_cast<double>(before));
	// the flowers of the spring keep their backs, which face the other way
	settings.time = trees::season::spring;
	std::ostringstream spring;
	trees::write_t3d(spring, std::vector<trees::tree_mesh>{mesh}, plum, settings);
	auto const submodels{submodel_triangles(spring.str())};
	auto const flowersWritten{std::ranges::find(submodels, std::string{"lod0_flowers"}, &std::pair<std::string, std::size_t>::first)};
	REQUIRE(flowersWritten != submodels.end());
	CHECK(flowersWritten->second == 2 * (flowers->indices.size() / 3));
}

TEST_CASE("trees: a number of a profile out of its bounds is brought into them, one which isn't a number leaves what was there")
{
	std::string error;
	std::vector<std::string> warnings;
	auto const read{trees::parse_species("id test\n"
	                                     "influence 0\n" // what the growth divides by
	                                     "attractors 1e12\n" // points to make room for
	                                     "twigs 100000\n"
	                                     "leaf_size -3\n"
	                                     "stiffness nan\n"
	                                     "kill inf\n"
	                                     "crown_width 1e999\n" // too large for a float
	                                     "height 30 12\n"
	                                     "stems 5 2\n"
	                                     "leaf_summer 300 -4 128\n"
	                                     "bud_day 200\nfull_leaf_day 150\ncolour_day 100\nfall_day 50\n",
	                                     error, &warnings)};
	REQUIRE(read.has_value());
	trees::species const plain;
	CHECK(read->influence == doctest::Approx(1.f));
	CHECK(read->attractors == doctest::Approx(20000.f));
	CHECK(read->twigs == doctest::Approx(12.f));
	CHECK(read->leaf_size == doctest::Approx(0.005f));
	// nothing to bring into the bounds: the species keeps what it has without a profile
	CHECK(read->stiffness == doctest::Approx(plain.stiffness));
	CHECK(read->kill == doctest::Approx(plain.kill));
	CHECK(read->crown_width == doctest::Approx(plain.crown_width));
	// the least and the most the other way round
	CHECK(read->height_min == doctest::Approx(12.f));
	CHECK(read->height_max == doctest::Approx(30.f));
	CHECK(read->stems_min <= read->stems_max);
	CHECK(read->leaf_summer == glm::ivec3{255, 0, 128});
	// the days of the year in their order
	CHECK(read->bud_day <= read->full_leaf_day);
	CHECK(read->full_leaf_day <= read->colour_day);
	CHECK(read->colour_day <= read->fall_day);
	// each of them told of, with its line
	CHECK(warnings.size() >= 13);
	for (auto const &warning : warnings)
		CAPTURE(warning);
	CHECK(std::ranges::any_of(warnings, [](std::string const &Warning) { return Warning.find("line 2:") != std::string::npos && Warning.find("influence") != std::string::npos; }));
	CHECK(std::ranges::any_of(warnings, [](std::string const &Warning) { return Warning.find("line 6:") != std::string::npos && Warning.find("left out") != std::string::npos; }));
	// and the tree of such a profile grows, with every number of it finite
	trees::instance tree;
	tree.seed = 5;
	tree.height = 14.f;
	auto const skeleton{trees::grow(*read, tree)};
	auto const mesh{trees::build_mesh(skeleton, *read, tree, 0)};
	CHECK(mesh.triangles() > 0);
	for (auto const &part : mesh.parts)
		for (auto const &point : part.vertices)
			REQUIRE(finite(point.position));
}

TEST_CASE("trees: no text makes the reading of a profile throw, and the profiles the game knows read without a word")
{
	std::string error;
	for (auto const text : {"", "\n\n\n", "id", "id a b c", "height", "height x y", "stems 1", "stems 99999999999999999999 1", "leaf_summer 1 2", "evergreen yes", "\"", "id \"unclosed",
	                        "id t\nattractors -1e38\nwhorl_step 0\nleaf_density 1e38\nheight 0 0\nheight 1e9 1e10\nstems -5 -9\n", "\xff\xfe\x00garbage\t\t#"})
	{
		CAPTURE(text);
		std::vector<std::string> warnings;
		CHECK_NOTHROW(trees::parse_species(text, error, &warnings));
	}
	// the last but one grows as well
	auto const odd{trees::parse_species("id t\nattractors -1e38\nwhorl_step 0\nleaf_density 1e38\nheight 0 0\nheight 1e9 1e10\nstems -5 -9\ngrowth whorls\n", error)};
	REQUIRE(odd.has_value());
	trees::instance tree;
	tree.seed = 3;
	tree.height = odd->height_max;
	CHECK_NOTHROW(trees::build_mesh(trees::grow(*odd, tree), *odd, tree, 0));
	for (auto const &id : trees::builtin_species())
	{
		CAPTURE(id);
		std::vector<std::string> warnings;
		REQUIRE(trees::parse_species(trees::builtin_species_text(id), error, &warnings).has_value());
		for (auto const &warning : warnings)
			CAPTURE(warning);
		CHECK(warnings.empty());
	}
}

TEST_CASE("treegenx: a file of mixes with a number which isn't one is refused")
{
	std::string error;
	CHECK_FALSE(trees::mixes::read("mix forest_mixed\nsosna_zwyczajna nan\n", error).has_value());
	CHECK_FALSE(trees::mixes::read("mix forest_mixed\nsosna_zwyczajna inf\n", error).has_value());
	CHECK_FALSE(trees::mixes::read("dominant nan\n", error).has_value());
	auto const read{trees::mixes::read("dominant 7\nmix forest_mixed\nsosna_zwyczajna 2\n", error)};
	REQUIRE_MESSAGE(read.has_value(), error);
	CHECK(read->dominant == doctest::Approx(1.f));
}

TEST_CASE("treegenx: the name of the variant is told of a model as a scenery names it and as it was made")
{
	CHECK(trees::variant_of("treegenx/dab_szypulkowy_h14_o_v2") == "treegenx/dab_szypulkowy_h14_o_v2");
	CHECK(trees::variant_of("models/treegenx/dab_szypulkowy_h14_o_v2") == "treegenx/dab_szypulkowy_h14_o_v2");
	CHECK(trees::variant_of(trees::made_folder(trees::season::winter, 0.4f) + "dab_szypulkowy_h14_o_v2") == "treegenx/dab_szypulkowy_h14_o_v2");
	CHECK(trees::variant_of("models/" + trees::made_folder(trees::season::spring, 1.f) + "tarnina_h3_e_v1") == "treegenx/tarnina_h3_e_v1");
	// not of the pool: another folder, a folder which isn't of a time of the year, a folder too deep, a name which isn't a variant
	for (auto const name : {"", "treegenx/", "drzewa/dab_szypulkowy_h14_o_v2", "treegenx/other/dab_szypulkowy_h14_o_v2", "treegenx/summer/dab_szypulkowy_h14_o_v2",
	                        "treegenx/summer_40_g1/more/dab_szypulkowy_h14_o_v2", "treegenx/dab_szypulkowy", "treegenx/dab_szypulkowy_h14_x_v2", "treegenx/dab_szypulkowy_h999_o_v2",
	                        "models/drzewa/treegenx/dab_szypulkowy_h14_o_v2"})
	{
		CAPTURE(name);
		CHECK(trees::variant_of(name).empty());
	}
	CHECK(trees::is_tree("models/treegenx/summer_100_g13/dab_szypulkowy_h14_o_v2.e3d"));
	CHECK(trees::is_tree("TreeGenX\\Dab_Szypulkowy_h14_o_v2.T3D"));
	CHECK_FALSE(trees::is_tree("models/drzewa/dab.e3d"));
	CHECK_FALSE(trees::is_tree("treegenx/readme.txt"));
}

TEST_CASE("treegenx: a variant is looked at once a scenery, whether its model is made or can't be")
{
	trees::session_models models;
	models.begin(trees::season::autumn, 0.4f);
	int asked{0};
	int told{0};
	std::string MadeAs;
	trees::session_models::maker const make{[&asked, &MadeAs](trees::variant const &Variant, std::string_view const Made, std::string &Error)
	                                        {
		                                        ++asked;
		                                        if (Variant.species == "brak")
		                                        {
			                                        Error = "no species brak";
			                                        return false;
		                                        }
		                                        MadeAs = Made;
		                                        return true;
	                                        }};
	trees::session_models::reporter const failed{[&told](trees::variant const &, std::string const &Error)
	                                             {
		                                             ++told;
		                                             CHECK(Error == "no species brak");
	                                             }};
	// a model which isn't a tree goes through as it is, nobody asked
	CHECK(models.resolve("drzewa/dab", make, failed) == "drzewa/dab");
	CHECK(asked == 0);
	// a tree: made the first time, answered from memory after, however the scenery names it
	auto const expected{trees::made_folder(trees::season::autumn, 0.4f) + "dab_szypulkowy_h14_o_v2"};
	for (int instance = 0; instance < 1000; ++instance)
		CHECK(models.resolve("treegenx/dab_szypulkowy_h14_o_v2", make, failed) == expected);
	CHECK(models.resolve("models/treegenx/dab_szypulkowy_h14_o_v2", make, failed) == expected);
	CHECK(models.resolve(trees::made_folder(trees::season::winter, 1.f) + "dab_szypulkowy_h14_o_v2", make, failed) == expected);
	CHECK(asked == 1);
	CHECK(MadeAs == expected);
	// a tree which can't be made: tried once and told of once, the ten thousand of its kind in the scenery cost nothing more; the
	// name goes back as it came, which the model manager finds nowhere, once
	for (int instance = 0; instance < 10000; ++instance)
		CHECK(models.resolve("treegenx/brak_h14_o_v1", make, failed) == "treegenx/brak_h14_o_v1");
	CHECK(asked == 2);
	CHECK(told == 1);
	CHECK(models.made() == 1);
	CHECK(models.failed() == 1);
	// another variant is another model
	CHECK(models.resolve("treegenx/dab_szypulkowy_h14_o_v3", make, failed) != expected);
	CHECK(asked == 3);
}

TEST_CASE("treegenx: a scenery loaded anew remembers nothing of the one before")
{
	trees::session_models models;
	CHECK_FALSE(models.begun());
	models.begin(trees::season::summer, 1.f);
	int asked{0};
	auto fails{true};
	trees::session_models::maker const make{[&asked, &fails](trees::variant const &, std::string const &, std::string &)
	                                        {
		                                        ++asked;
		                                        return false == fails;
	                                        }};
	CHECK(models.resolve("treegenx/dab_szypulkowy_h14_o_v2", make) == "treegenx/dab_szypulkowy_h14_o_v2");
	CHECK(models.resolve("treegenx/dab_szypulkowy_h14_o_v2", make) == "treegenx/dab_szypulkowy_h14_o_v2");
	CHECK(asked == 1);
	models.reset();
	CHECK_FALSE(models.begun());
	CHECK(models.made() == 0);
	CHECK(models.failed() == 0);
	// the next scenery, in the winter and with the folder writable again: the variant is tried again, for the new time of the year
	models.begin(trees::season::winter, 0.25f);
	fails = false;
	CHECK(models.resolve("treegenx/dab_szypulkowy_h14_o_v2", make) == trees::made_folder(trees::season::winter, 0.25f) + "dab_szypulkowy_h14_o_v2");
	CHECK(asked == 2);
	CHECK(models.time() == trees::season::winter);
	// a share out of its bounds is brought into them
	models.reset();
	models.begin(trees::season::summer, 7.f);
	CHECK(models.share() == doctest::Approx(1.f));
}

TEST_CASE("treegenx: a smaller tree leaves its nearest levels of detail nearer by, the far ones and the tall trees as the pool has them")
{
	// a tree as tall as the reference and taller keeps the distances of the pool
	CHECK(trees::variant_distances(static_cast<int>(trees::lod_reference_height)) == trees::pool_distances);
	CHECK(trees::variant_distances(37) == trees::pool_distances);
	// a smaller one leaves the nearest two at the same size on the screen, no nearer than a quarter of them
	auto const shorter{trees::variant_distances(6)};
	CHECK(shorter[0] == doctest::Approx(trees::pool_distances[0] * 6.f / trees::lod_reference_height));
	CHECK(shorter[1] == doctest::Approx(trees::pool_distances[1] * 6.f / trees::lod_reference_height));
	CHECK(trees::variant_distances(1)[0] == doctest::Approx(trees::pool_distances[0] * 0.25f));
	// the far two stay, so the sky occlusion finds its level at the distance it asks with, whatever the height
	for (auto const height : {1, 2, 6, 14, 20, 37})
	{
		auto const distances{trees::variant_distances(height)};
		CHECK(distances[2] == trees::pool_distances[2]);
		CHECK(distances[3] == trees::pool_distances[3]);
		for (std::size_t level = 1; level < distances.size(); ++level)
			CHECK(distances[level] > distances[level - 1]);
		CHECK(trees::level_distance(trees::occlusion_level) > distances[static_cast<std::size_t>(trees::occlusion_level) - 1]);
	}
}

TEST_CASE("treegenx: a bare crown from afar is a haze of thin twigs which covers no more than the twigs it stands for")
{
	auto const area = [](trees::mesh_part const &part, bool const slender) {
		auto sum{0.f};
		for (std::size_t at = 0; at + 2 < part.indices.size(); at += 3)
		{
			auto const &a{part.vertices[part.indices[at]].position};
			auto const &b{part.vertices[part.indices[at + 1]].position};
			auto const &c{part.vertices[part.indices[at + 2]].position};
			auto const width{glm::distance(a, b)};
			auto const length{glm::distance((a + b) * 0.5f, c)};
			if (slender)
				CHECK(length > 10.f * width);
			sum += 0.5f * glm::length(glm::cross(b - a, c - a));
		}
		return sum;
	};
	for (auto const *name : {"klon_zwyczajny", "topola_wloska", "lipa_drobnolistna"})
	{
		auto const kind{species_named(name)};
		auto const tree{tree_of(kind, 18)};
		auto const skeleton{trees::grow(kind, tree)};
		// the bark of the nearest level goes all round the twigs, the haze is flat: it has a small part of its area
		auto const nearest{area(*trees::build_mesh(skeleton, kind, tree, 0, 1.f, true).find(trees::part::bark), false)};
		for (int level = 1; level < trees::levels; ++level)
		{
			auto const mesh{trees::build_mesh(skeleton, kind, tree, level, 1.f, true)};
			auto const *twigs{mesh.find(trees::part::twigs)};
			REQUIRE(twigs != nullptr);
			auto const haze{area(*twigs, true)};
			MESSAGE(name, ": level ", level, ", ", twigs->indices.size() / 3, " twigs of ", haze, " m2, the bark near by ", nearest);
			CHECK(haze > 0.f);
			CHECK(haze < nearest);
		}
	}
}

TEST_CASE("treegenx: the levels of detail end nearer by with treegenx.lodrange, the farthest where it did")
{
	for (auto const height : {1, 6, 14, 37})
	{
		auto const written{trees::variant_distances(height)};
		for (auto const range : {0.1f, 0.3f, 0.6f, 1.f})
		{
			auto last{0.f};
			for (auto const distance : written)
			{
				auto const ranged{trees::ranged_distance(distance, range, trees::shaped_leaves_end)};
				CHECK(ranged <= distance);
				CHECK(ranged >= last);
				last = ranged;
			}
			// no tree goes sooner than it did, and the leaves near by keep their outline as far
			CHECK(last == written.back());
			CHECK(trees::ranged_distance(trees::shaped_leaves_end, range, trees::shaped_leaves_end) == trees::shaped_leaves_end);
			CHECK(trees::ranged_distance(0.f, range, trees::shaped_leaves_end) == 0.f);
			// the sky occlusion still finds its level at the distance it asks with
			auto const asked{trees::ranged_distance(trees::level_distance(trees::occlusion_level), range, 0.f)};
			CHECK(asked < trees::ranged_distance(written[2], range, trees::shaped_leaves_end));
			CHECK(asked > trees::ranged_distance(written[1], range, trees::shaped_leaves_end));
		}
		// 1: as the models were written
		for (auto const distance : written)
			CHECK(trees::ranged_distance(distance, 1.f, trees::shaped_leaves_end) == distance);
	}
}

TEST_CASE("treegenx: the shadows of a tree near by are cast by its second level, further off by the level drawn there")
{
	// the levels of a tree of 6 m, squared as the model holds them
	auto const distances{trees::variant_distances(6)};
	auto const nearestend{distances[0] * distances[0]};
	auto const level{[&distances](float const SquareDistance) {
		auto const reached{std::ranges::count_if(distances, [SquareDistance](float const End) { return End * End <= SquareDistance; })};
		return static_cast<int>(reached);
	}};
	// near by, the second level rather than the nearest
	CHECK(level(trees::shadow_square_distance(0.f, nearestend)) == 1);
	CHECK(level(trees::shadow_square_distance(25.f, nearestend)) == 1);
	CHECK(level(trees::shadow_square_distance(nearestend * 0.99f, nearestend)) == 1);
	// from the end of the nearest on, the level drawn there
	for (auto const square : {nearestend, distances[1] * distances[1], distances[2] * distances[2] * 1.01f})
		CHECK(trees::shadow_square_distance(square, nearestend) == square);
	// a model with no levels (0) picks as it always did
	CHECK(trees::shadow_square_distance(25.f, 0.f) == 25.f);
	// and the second level is the far cheaper shadow: of a few trees of the pool, the triangles of each level
	auto const share{trees::pool_settings{}.share};
	for (auto const *name : {"klon_zwyczajny", "buk_zwyczajny", "dab_szypulkowy", "sosna_zwyczajna"})
	{
		auto const kind{species_named(name)};
		auto const tree{tree_of(kind, 18)};
		auto const skeleton{trees::grow(kind, tree)};
		auto const nearest{triangle_count(trees::build_mesh(skeleton, kind, tree, 0, share))};
		auto const second{triangle_count(trees::build_mesh(skeleton, kind, tree, 1, share))};
		MESSAGE(name, ": level 0 ", nearest, " triangles, level 1 ", second);
		CHECK(second * 2 < nearest);
	}
}

TEST_CASE("treegenx: a tree crossfades its levels over the last tenth of the distance to a bound (treegenx.lodfade)")
{
	auto const bound{100.f * 100.f};
	// short of the fade, and from the bound on: none
	for (auto const distance : {0.f, 50.f, 89.f, 90.f, 100.f, 150.f})
		CHECK(trees::lod_fade(distance * distance, bound) == 0.f);
	// through it, rising with the distance, not squared
	CHECK(trees::lod_fade(95.f * 95.f, bound) == doctest::Approx(0.5f));
	CHECK(trees::lod_fade(91.f * 91.f, bound) == doctest::Approx(0.1f));
	CHECK(trees::lod_fade(99.f * 99.f, bound) == doctest::Approx(0.9f));
	auto previous{0.f};
	for (int step = 1; step < 20; ++step)
	{
		auto const distance{90.f + 0.5f * static_cast<float>(step)};
		auto const fade{trees::lod_fade(distance * distance, bound)};
		CHECK(fade > previous);
		CHECK(fade < 1.f);
		previous = fade;
	}
	// the farthest level has no bound to fade to
	CHECK(trees::lod_fade(1.e6f, std::numeric_limits<float>::max()) == 0.f);
}

TEST_CASE("treegenx: the sky occlusion takes a level of a tree which isn't its nearest, by the distances the models are written with")
{
	// the distances rise, and the one the occlusion asks with falls within its level
	for (std::size_t level = 1; level < trees::pool_distances.size(); ++level)
		CHECK(trees::pool_distances[level] > trees::pool_distances[level - 1]);
	REQUIRE(trees::occlusion_level > 0);
	REQUIRE(trees::occlusion_level < trees::levels);
	auto const asked{trees::level_distance(trees::occlusion_level)};
	CHECK(asked > trees::pool_distances[static_cast<std::size_t>(trees::occlusion_level) - 1]);
	CHECK(asked < trees::pool_distances[static_cast<std::size_t>(trees::occlusion_level)]);
	// the model of a variant as it's written: the submodels the occlusion takes (sky_occlusion::gather_submodel(): those drawn at
	// the distance) are those of that level, none of the nearest, and far fewer triangles than it
	test::scratch_folder const folder{"treegenx_occlusion"};
	auto const path{folder.path("dab_szypulkowy_h14_o_v1.t3d")};
	auto const written{trees::variant_distances(14)};
	std::string error;
	REQUIRE_MESSAGE(trees::write_variant(*trees::parse_variant("dab_szypulkowy_h14_o_v1"), trees::MadeAs{trees::season::summer, 1.f}, "", path, error), error);
	std::ifstream file{path};
	std::string line;
	std::string name;
	float farthest{0.f};
	std::size_t taken{0};
	std::size_t nearest{0};
	std::set<std::string, std::less<>> levels_taken;
	while (std::getline(file, line))
	{
		if (line.starts_with("Name: "))
			name = line.substr(6);
		else if (line.starts_with("MaxDistance: "))
			farthest = std::stof(line.substr(13));
		else if (line.starts_with("MinDistance: "))
		{
			auto const closest{std::stof(line.substr(13))};
			// the distances written are those of the variant's height
			CHECK(std::ranges::find(written, farthest) != written.end());
			if (closest <= asked && farthest > asked)
				levels_taken.insert(name.substr(0, 4));
		}
		else if (line.starts_with("NumIndices: "))
		{
			auto const triangles{static_cast<std::size_t>(std::stoul(line.substr(12))) / 3};
			if (name.starts_with("lod0"))
				nearest += triangles;
			if (levels_taken.contains(name.substr(0, 4)) && name.starts_with(std::format("lod{}", trees::occlusion_level)))
				taken += triangles;
		}
	}
	file.close();
	REQUIRE(levels_taken.size() == 1);
	CHECK(*levels_taken.begin() == std::format("lod{}", trees::occlusion_level));
	CHECK(taken > 0);
	CHECK(taken * 8 < nearest);
}

namespace
{

// the height of the highest vertex of the mesh
float highestVertex(trees::tree_mesh const &Mesh)
{
	auto height{0.f};
	for (auto const &part : Mesh.parts)
		for (auto const &point : part.vertices)
			height = std::max(height, point.position.y);
	return height;
}

// no wind of the ones tried takes a vertex further than its bound, whatever the gust
void checkWinds(glm::vec4 const &Userdata, float const Reach, std::size_t const Index, std::vector<glm::vec3> const &Winds)
{
	for (auto const &wind : Winds)
	{
		auto const time{static_cast<float>(Index % 613) * 1.027f};
		glm::vec2 const place{static_cast<float>(Index % 97) * 13.7f - 600.f, static_cast<float>(Index % 89) * 9.1f};
		for (auto const gust : {-1.f, 0.f, 0.37f, 1.f})
		{
			auto const shift{trees::sway_shift(Userdata, wind, time, place, gust)};
			REQUIRE(finite(shift));
			REQUIRE(glm::length(shift) <= Reach + 1e-4f);
		}
	}
}

// the largest bound of the sway of the vertices of the mesh, no wind taking a vertex past its bound
float checkSway(trees::tree_mesh const &Mesh, trees::species const &Species, float const Height, std::vector<glm::vec3> const &Winds)
{
	auto reachMost{0.f};
	std::size_t index{0};
	for (auto const &part : Mesh.parts)
	{
		for (auto const &point : part.vertices)
		{
			// every vertex is bounded; the sway is tried at one in seven
			auto const userdata{trees::sway_of(point.position.y, point.flex, point.phase, Height, Species.stiffness)};
			auto const reach{trees::sway_reach(userdata)};
			REQUIRE(std::isfinite(reach));
			reachMost = std::max(reachMost, reach);
			if (++index % 7 != 0)
				continue;
			checkWinds(userdata, reach, index, Winds);
		}
	}
	return reachMost;
}

} // namespace

TEST_CASE("treegenx: the wind never takes a vertex further than the bounds of the tree are widened by")
{
	// every species the game knows, a small tree and a tall one, as its vertices are written; winds from none to a hurricane from
	// every side, at many moments and places
	std::vector<glm::vec3> winds;
	for (auto const speed : {0.f, 0.04f, 0.5f, 3.f, 8.f, 10.f, 12.65f, 13.f, 20.f, 27.f, 40.f})
		for (auto const turn : {0.f, 1.1f, 2.3f, 4.f, 5.5f})
			winds.emplace_back(speed * std::cos(turn), 0.f, speed * std::sin(turn));
	auto reach_most{0.f};
	for (auto const &id : trees::builtin_species())
	{
		CAPTURE(id);
		auto const species{species_named(id)};
		for (auto const share : {0.f, 1.f})
		{
			auto const tree{tree_of(species, 11, share)};
			auto const mesh{trees::build_mesh(trees::grow(species, tree), species, tree, 0)};
			auto const height{highestVertex(mesh)};
			reach_most = std::max(reach_most, checkSway(mesh, species, height, winds));
		}
	}
	// the tallest of them go a metre or so, not tens of them
	CHECK(reach_most > 0.2f);
	CHECK(reach_most < 6.f);
	// a model which isn't a tree (no userdata: the attribute reads 0 0 0 1) stays where it is
	CHECK(trees::sway_reach(glm::vec4{0.f, 0.f, 0.f, 1.f}) == 0.f);
	CHECK(trees::sway_shift(glm::vec4{0.f, 0.f, 0.f, 1.f}, glm::vec3{20.f, 0.f, 0.f}, 3.f, glm::vec2{0.f}) == glm::vec3{0.f});
	// whether a model sways at all is told by the model, not by a mark in its userdata (test_tree_sway.cpp)
}

TEST_CASE("treegenx: the sway is the same wherever the camera is, begins anew where the time wraps, and no two trees go together")
{
	glm::vec4 const leaf{0.4f, 0.05f, 0.37f, 2.f};
	glm::vec3 const wind{6.f, 0.f, -8.f};
	// along the wind and up, never out of the ground plane of the wind's side
	auto const shift{trees::sway_shift(leaf, wind, 12.f, glm::vec2{31.f, -7.f})};
	CHECK(glm::length(shift) > 0.01f);
	CHECK(glm::dot(shift, wind) > 0.f);
	// the place of a tree comes to the shader less the whole 64 m of the place of the camera: any number of them is the same tree
	for (auto const time : {0.f, 1.f, 77.7f, 400.f})
	{
		auto const here{trees::sway_shift(leaf, wind, time, glm::vec2{31.f, -7.f})};
		auto const there{trees::sway_shift(leaf, wind, time, glm::vec2{31.f + 64.f * 3.f, -7.f - 64.f * 11.f})};
		CHECK(glm::distance(here, there) < 2e-3f);
		// the last bits of a place change as the camera moves: the tree doesn't jump
		auto const nudged{trees::sway_shift(leaf, wind, time, glm::vec2{31.0004f, -7.0003f})};
		CHECK(glm::distance(here, nudged) < 2e-3f);
		// the time wrapped
		auto const wrapped{trees::sway_shift(leaf, wind, time + trees::sway_period, glm::vec2{31.f, -7.f})};
		CHECK(glm::distance(here, wrapped) < 5e-3f);
	}
	// trees of one variant side by side, none scaled: each in its own time (they went together, told apart only by their scale)
	std::vector<float> leans;
	for (int tree = 0; tree < 12; ++tree)
		leans.push_back(trees::sway_shift(leaf, wind, 50.f, glm::vec2{4.f * static_cast<float>(tree), 3.f * static_cast<float>(tree % 3)}).x);
	std::ranges::sort(leans);
	CHECK(leans.back() - leans.front() > 0.05f);
	CHECK(std::ranges::adjacent_find(leans, [](float const One, float const Other) { return std::abs(One - Other) < 1e-5f; }) == leans.end());
}

TEST_CASE("treegenx: the leaves near by in the outline of their species with treegenx.detail, in a folder of their own")
{
	// the models made in more detail beside those made without it, which stay as they are
	CHECK(trees::made_folder(trees::season::autumn, 0.4f, true) == std::format("treegenx/autumn_40_g{}d/", trees::generator_version));
	CHECK(trees::made_folder(trees::season::autumn, 0.4f, false) == trees::made_folder(trees::season::autumn, 0.4f));
	trees::session_models models;
	models.begin(trees::season::summer, 1.f, true);
	CHECK(models.Made().detailed);
	auto const made{models.resolve("treegenx/dab_szypulkowy_h14_o_v2", [](trees::variant const &, std::string const &, std::string &) { return true; })};
	CHECK(made == trees::made_folder(trees::season::summer, 1.f, true) + "dab_szypulkowy_h14_o_v2");

	// an oak, a maple, a lime, a willow: the nearest level has its leaves in their outline too, at most three times the triangles of
	// the diamonds, which it keeps as they were for beyond shaped_leaves_end; the levels further off and the needles as they were
	for (auto const *id : {"dab_szypulkowy", "klon_zwyczajny", "lipa_drobnolistna", "wierzba_placzaca", "sosna_zwyczajna"})
	{
		CAPTURE(id);
		auto const species{species_named(id)};
		auto const tree{tree_of(species, 11, 1.f)};
		auto const skeleton{trees::grow(species, tree)};
		auto const plain{trees::build_mesh(skeleton, species, tree, 0, 1.f, false, false)};
		auto const detailed{trees::build_mesh(skeleton, species, tree, 0, 1.f, false, true)};
		auto const triangles{[](trees::tree_mesh const &Mesh, trees::part const Kind) {
			auto const *found{Mesh.find(Kind)};
			return found == nullptr ? std::size_t{0} : found->indices.size() / 3;
		}};
		CHECK(triangles(plain, trees::part::shapedLeaves) == 0u);
		CHECK(detailed.find(trees::part::leaves)->indices == plain.find(trees::part::leaves)->indices);
		auto const needled{species.leaves == trees::foliage::needle_tuft || species.leaves == trees::foliage::needle_brush || species.leaves == trees::foliage::needle_flat};
		auto const outlined{triangles(detailed, trees::part::shapedLeaves)};
		if (needled)
			CHECK(outlined == 0u);
		else
		{
			CHECK(outlined > triangles(plain, trees::part::leaves) * 3 / 2);
			CHECK(outlined <= triangles(plain, trees::part::leaves) * 3);
		}
		CHECK(detailed.find(trees::part::bark)->indices == plain.find(trees::part::bark)->indices);
		CHECK(triangles(trees::build_mesh(skeleton, species, tree, 1, 1.f, false, true), trees::part::shapedLeaves) == 0u);
	}

	// written as a band of their own up to shaped_leaves_end, the diamonds from there, seen from both sides as the leaves are
	auto const oak{species_named("dab_szypulkowy")};
	auto const tree{tree_of(oak, 11, 1.f)};
	auto const skeleton{trees::grow(oak, tree)};
	std::vector<trees::tree_mesh> levels;
	for (int level = 0; level < trees::levels; ++level)
		levels.push_back(trees::build_mesh(skeleton, oak, tree, level, 1.f, false, true));
	std::ostringstream out;
	trees::write_t3d(out, levels, oak, trees::export_settings{trees::season::summer, {300.f, 700.f, 1500.f, 3000.f}, true});
	auto const text{out.str()};
	auto const ranges{[&text](std::string_view const Name) {
		auto const at{text.find(std::format("Name: {}\n", Name))};
		REQUIRE(at != std::string::npos);
		return text.substr(text.find("MaxDistance:", at), text.find("Transform:", at) - text.find("MaxDistance:", at));
	}};
	CHECK(ranges("lod0_leaves1_near") == std::format("MaxDistance: {}\nMinDistance: 0\n", trees::shaped_leaves_end));
	CHECK(ranges("lod0_leaves1") == std::format("MaxDistance: 300\nMinDistance: {}\n", trees::shaped_leaves_end));
	CHECK(ranges("lod0_bark") == "MaxDistance: 300\nMinDistance: 0\n");
	CHECK(trees::seen_from_both_sides("lod0_leaves1_near"));
}

TEST_CASE("treegenx: the trees in more detail keep what each time of the year gives them")
{
	test::scratch_folder const folder{"treegenx_detail_seasons"};
	auto const written{[&folder](std::string_view const Name, trees::season const Time) {
		auto const path{folder.path(std::format("{}_{}.t3d", Name, trees::season_name(Time)))};
		std::string error;
		REQUIRE_MESSAGE(trees::write_variant(*trees::parse_variant(Name), trees::MadeAs{Time, 1.f, true}, "", path, error), error);
		std::ifstream file{path, std::ios::binary};
		std::stringstream text;
		text << file.rdbuf();
		return text.str();
	}};
	using enum trees::season;
	for (auto const time : {spring, summer, autumn, winter})
	{
		CAPTURE(trees::season_name(time));
		// the oak keeps its dry leaves over the winter, in their outline near by as the green ones
		auto const oak{written("dab_szypulkowy_h14_o_v1", time)};
		CHECK(oak.find("Name: lod0_leaves1_near\n") != std::string::npos);
		// the birch is bare in winter: no leaves, in their outline or not
		auto const birch{written("brzoza_brodawkowata_h14_o_v1", time)};
		CHECK((birch.find("Name: lod0_leaves1_near\n") == std::string::npos) == (time == winter));
		CHECK((birch.find("Name: lod0_leaves1\n") == std::string::npos) == (time == winter));
	}
	// the flowers of the spring stay
	CHECK(written("mirabelka_h4_o_v1", spring).find("Name: lod0_flowers") != std::string::npos);

	// each species as far on in the spring and the autumn as it is: the willow out before the oak, the birch bare before it
	auto const look{[](std::string_view const Id, trees::season const Time, bool const Detailed) { return trees::look_of(species_named(Id), Time, Detailed); }};
	CHECK(look("wierzba_placzaca", spring, true).leaves > 2.f * look("dab_szypulkowy", spring, true).leaves);
	CHECK(look("dab_szypulkowy", autumn, true).leaves > look("brzoza_brodawkowata", autumn, true).leaves + 0.3f);
	CHECK(look("klon_zwyczajny", autumn, true).last != look("dab_szypulkowy", autumn, true).last);
	// the greens of the summer further apart: the willow lighter, the alder darker than they are without the detail
	auto const green{[&look](std::string_view const Id, bool const Detailed) { return look(Id, trees::season::summer, Detailed).first.g; }};
	CHECK(green("wierzba_placzaca", true) > green("wierzba_placzaca", false));
	CHECK(green("olsza_czarna", true) < green("olsza_czarna", false));
	// without the detail as before: every species alike
	CHECK(look("wierzba_placzaca", spring, false).leaves == look("dab_szypulkowy", spring, false).leaves);
	CHECK(look("dab_szypulkowy", autumn, false).leaves == look("brzoza_brodawkowata", autumn, false).leaves);
}

TEST_CASE("treegenx: the bark has its relief with treegenx.detail, a map of normals tiling as the bark does")
{
	auto const decode{[](trees::image const &Image, int const X, int const Y) {
		auto const texel{static_cast<std::size_t>(Y * Image.width + X) * 3};
		return glm::vec3{Image.rgb[texel], Image.rgb[texel + 1], Image.rgb[texel + 2]} / 127.5f - 1.f;
	}};
	auto const tilt{[&decode](trees::image const &Image) {
		auto sum{0.f};
		for (int y = 0; y < Image.height; y += 3)
			for (int x = 0; x < Image.width; x += 3)
				sum += 1.f - decode(Image, x, y).z;
		return sum;
	}};
	auto const oak{trees::BarkNormals(species_named("dab_szypulkowy"), 64)};
	auto const beech{trees::BarkNormals(species_named("buk_zwyczajny"), 64)};
	REQUIRE(oak.width == 64);
	REQUIRE(oak.rgb.size() == 64u * 64u * 3u);
	for (int y = 0; y < oak.height; ++y)
	{
		for (int x = 0; x < oak.width; ++x)
		{
			auto const normal{decode(oak, x, y)};
			// out of the bark, of unit length to the bytes it's kept in
			REQUIRE(normal.z > 0.f);
			REQUIRE(glm::length(normal) == doctest::Approx(1.f).epsilon(0.02));
		}
	}
	// tiling: the first column follows on from the last as any column from the one before it
	auto across{0.f};
	auto seam{0.f};
	for (int y = 0; y < oak.height; ++y)
	{
		seam += glm::distance(decode(oak, 0, y), decode(oak, oak.width - 1, y));
		for (int x = 1; x < oak.width; ++x)
			across += glm::distance(decode(oak, x, y), decode(oak, x - 1, y));
	}
	CHECK(seam < 2.f * across / static_cast<float>(oak.width - 1));
	// the furrows of an oak deeper than the smooth bark of a beech
	CHECK(tilt(oak) > tilt(beech) * 1.5f);
}

TEST_CASE("treegenx: the big branches swing each on its own with treegenx.detail, kept in the w of the userdata")
{
	// none on the trunk: w stays 2, and the vertex sways as it did
	CHECK(trees::BranchSway(0.f, 5) == 0.f);
	CHECK(trees::BranchOf(2.f) == glm::vec2{0.f});
	// the swing in whole centimetres, 50 at most, and the phase of the branch, both read back from what a binary model keeps
	for (auto const bone : {1, 7, 23, 47})
	{
		CAPTURE(bone);
		auto const w{2.f + trees::BranchSway(0.137f, bone)};
		auto const kept{glm::unpackHalf1x16(glm::packHalf1x16(w))};
		CHECK(trees::BranchOf(kept).x == doctest::Approx(0.14f));
		CHECK(std::abs(trees::BranchOf(kept).y - trees::BranchOf(w).y) < 1.f / 32.f);
		CHECK(trees::BranchOf(2.f + trees::BranchSway(5.f, bone)).x == doctest::Approx(0.5f));
	}
	// the branches of an oak swing, its trunk doesn't; without treegenx.detail nothing does
	auto const oak{species_named("dab_szypulkowy")};
	auto const tree{tree_of(oak, 3, 1.f)};
	auto const skeleton{trees::grow(oak, tree)};
	auto const swinging{[](trees::tree_mesh const &Mesh) {
		std::size_t count{0};
		for (auto const &part : Mesh.parts)
			count += static_cast<std::size_t>(std::ranges::count_if(part.vertices, [](trees::vertex const &Vertex) { return Vertex.swing > 0.f; }));
		return count;
	}};
	auto const detailed{trees::build_mesh(skeleton, oak, tree, 1, 1.f, false, true)};
	CHECK(swinging(detailed) > 0u);
	CHECK(swinging(trees::build_mesh(skeleton, oak, tree, 1, 1.f, false, false)) == 0u);
	for (auto const &point : detailed.find(trees::part::bark)->vertices)
		if (false == skeleton.bones[point.bone].branch)
			REQUIRE(point.swing == 0.f);
	// a branch which grows from a swinging branch swings with it, by the pivot, the stiffness and the phase of the first branch on the
	// way to the trunk, so both sides of a fork move alike
	for (auto const &part : detailed.parts)
		for (auto const &point : part.vertices)
		{
			if (point.swing <= 0.f)
				continue;
			auto const &bone{skeleton.bones[point.bone]};
			REQUIRE(bone.branch);
			REQUIRE((bone.parent < 0 || false == skeleton.bones[static_cast<std::size_t>(bone.parent)].branch));
			CHECK(point.swing == doctest::Approx(0.03f * glm::distance(point.position, bone.pivot) / std::sqrt(std::max(bone.stiffness, 0.01f))));
		}
	CHECK(std::ranges::any_of(skeleton.bones, [&skeleton](trees::bone const &Bone) { return Bone.branch && Bone.parent >= 0 && skeleton.bones[static_cast<std::size_t>(Bone.parent)].branch; }));
	// the reach the bounds are widened by takes the swing in
	CHECK(trees::sway_reach(glm::vec4{0.1f, 0.f, 0.f, 2.f + trees::BranchSway(0.2f, 3)}) > trees::sway_reach(glm::vec4{0.1f, 0.f, 0.f, 2.f}) + 0.3f);
}

TEST_CASE("wind: the trees and the grass sway in one field of gusts, which the wind carries (gfx.wind.gusts)")
{
	// a lull somewhere and a gust somewhere, never out of 0..1, and the same field a whole period of it away, so a place less
	// the whole periods of the camera's is the same place
	auto lowest{1.f};
	auto highest{0.f};
	auto const period{static_cast<float>(wind::gustPeriod)};
	for (int x = 0; x < 64; ++x)
	{
		for (int z = 0; z < 64; ++z)
		{
			glm::vec2 const place{static_cast<float>(x) * 4.03f, static_cast<float>(z) * 3.97f};
			auto const gust{wind::Gust(place)};
			REQUIRE(gust >= 0.f);
			REQUIRE(gust <= 1.f);
			lowest = std::min(lowest, gust);
			highest = std::max(highest, gust);
			CHECK(std::abs(wind::Gust(place + glm::vec2{period * 3.f, -period * 7.f}) - gust) < 2e-3f);
			// smooth: a blade a few centimetres on has all but the same gust
			CHECK(std::abs(wind::Gust(place + glm::vec2{0.05f, -0.04f}) - gust) < 0.01f);
		}
	}
	CHECK(lowest < 0.05f);
	CHECK(highest > 0.95f);
	// the gusts are tens of metres across: a few metres on the field is much the same, fifty metres on it's another
	auto nearby{0.f};
	auto distant{0.f};
	for (int step = 0; step < 100; ++step)
	{
		glm::vec2 const place{static_cast<float>(step) * 7.3f, static_cast<float>(step % 13) * 17.1f};
		nearby += std::abs(wind::Gust(place + glm::vec2{3.f, 0.f}) - wind::Gust(place));
		distant += std::abs(wind::Gust(place + glm::vec2{50.f, 0.f}) - wind::Gust(place));
	}
	CHECK(nearby < 10.f);
	CHECK(distant > 20.f);
	CHECK(distant > nearby * 3.f);

	// carried by the wind, wrapped to the period without a jump: a place downwind later has the gust a place upwind had before
	glm::vec3 const blowing{3.f, 0.f, -4.f};
	glm::dvec2 scroll{250.0, 2.0};
	glm::dvec2 const start{scroll};
	for (int step = 0; step < 600; ++step)
	{
		scroll = wind::Carried(scroll, blowing, 1.0 / 60.0);
		REQUIRE(scroll.x >= 0.0);
		REQUIRE(scroll.x < wind::gustPeriod);
		REQUIRE(scroll.y >= 0.0);
		REQUIRE(scroll.y < wind::gustPeriod);
	}
	glm::vec2 const upwind{40.f, 60.f};
	glm::vec2 const downwind{upwind + glm::vec2{blowing.x, blowing.z} * 10.f};
	CHECK(wind::Gust(downwind - glm::vec2{scroll}) == doctest::Approx(wind::Gust(upwind - glm::vec2{start})).epsilon(0.01));
	// no wind: the gusts stand
	CHECK(wind::Carried(start, glm::vec3{0.f}, 10.0) == start);

	// a tree and the grass beside it: a tree in a gust leans further than in a lull, the same tree, the same moment
	glm::vec4 const leaf{0.4f, 0.05f, 0.37f, 2.f};
	glm::vec3 const blow{6.f, 0.f, -8.f};
	auto const lull{trees::sway_shift(leaf, blow, 12.f, glm::vec2{31.f, -7.f}, 0.f)};
	auto const gusting{trees::sway_shift(leaf, blow, 12.f, glm::vec2{31.f, -7.f}, 1.f)};
	CHECK(glm::dot(gusting, blow) > glm::dot(lull, blow) * 2.f);
	// below 0: the tree's own gusts, as before
	CHECK(trees::sway_shift(leaf, blow, 12.f, glm::vec2{31.f, -7.f}, -1.f) == trees::sway_shift(leaf, blow, 12.f, glm::vec2{31.f, -7.f}));
}

TEST_CASE("trees: the mixing of two numbers is the generator's own, the same on every compiler")
{
	// bit for bit what the sum gives: std::lerp, which the standard libraries work out each its own way, gave other last bits
	CHECK(trees::lerp(0.1f, 0.7f, 0.3f) == 0.1f + (0.7f - 0.1f) * 0.3f);
	CHECK(trees::lerp(3.f, 3.f, 0.9f) == 3.f);
	CHECK(trees::lerp(-2.f, 6.f, 0.f) == -2.f);
	CHECK(trees::lerp(-2.f, 6.f, 1.f) == 6.f);
}

TEST_CASE("treegenx: a classic tree is grown as the species its texture shows, a texture of no tree stays as it is")
{
	CHECK(trees::classic_species("l61_plants/drzewo1024a") == "brzoza_brodawkowata");
	// the columnar poplars of the rows along the roads
	CHECK(trees::classic_species("l61_plants/drzewo512r") == "topola_wloska");
	// as the sceneries write it: another case, backslashes, the extension
	CHECK(trees::classic_species("L61_Plants\\Drzewo1024K.dds") == "sosna_zwyczajna");
	CHECK(trees::classic_species("plants/rozi_krzew_4") == "mirabelka");
	CHECK(trees::classic_species("zima/plants/buk1") == "buk_zwyczajny");
	// one not in the table: by the words of its name
	CHECK(trees::classic_species("zima/plants/jesion2") == "klon_zwyczajny");
	auto const shrub{trees::classic_species("moje/krzaczek7")};
	REQUIRE(shrub.has_value());
	CHECK((*shrub == "tarnina" || *shrub == "mirabelka"));
	CHECK(trees::classic_species("moje/drzewko7").has_value());
	// by the name of the file, not of its folder: a conifer, a rose bush and a broadleaved tree in trees/
	CHECK(trees::classic_species("trees/spruce_m_01") == "swierk_pospolity");
	CHECK(trees::classic_species("trees/winter/pine_m_01_winter") == "sosna_zwyczajna");
	CHECK(trees::classic_species("trees/birch_b_01") == "brzoza_brodawkowata");
	auto const rose{trees::classic_species("moje/rose_b_02")};
	REQUIRE(rose.has_value());
	CHECK((*rose == "tarnina" || *rose == "mirabelka"));
	CHECK_FALSE(trees::classic_species("trees/sign_01").has_value());
	auto const broadleaved{trees::classic_species("trees/tree_m_01")};
	REQUIRE(broadleaved.has_value());
	CHECK(*broadleaved != "sosna_zwyczajna");
	CHECK(*broadleaved != "swierk_pospolity");
	// bare dead trunks and a strip of forest stay as they are
	CHECK_FALSE(trees::classic_species("l61_plants/drzewo512dead1").has_value());
	CHECK_FALSE(trees::classic_species("drzewa-las2_v2").has_value());
	// grass, reeds and crops on the quads of tree.inc
	CHECK_FALSE(trees::classic_species("grass_l61/@18").has_value());
	CHECK_FALSE(trees::classic_species("rzepak").has_value());
	CHECK_FALSE(trees::classic_species("plants/nawloc").has_value());
	CHECK_FALSE(trees::classic_species("plants/trava3").has_value());
}

TEST_CASE("treegenx: the include of a classic tree reads a model node of the pool at its place, the same in every load")
{
	trees::pool_settings const settings;
	std::vector<std::string> const birch{"l61_plants/drzewo1024a", "120.5", "3.0", "-40.25", "30", "14", "4"};
	auto const text{trees::classic_tree_text("tree.inc", birch, settings)};
	REQUIRE(text.has_value());
	CHECK(text->starts_with("origin 120.5 3.0 -40.25\n"));
	CHECK(text->find("node -1 0 none model 0 0 0 ") != std::string::npos);
	CHECK(text->find(" treegenx/brzoza_brodawkowata_h") != std::string::npos);
	// the state after the template as the template leaves it
	CHECK(text->ends_with("rotate 0 0 0\nendorigin\n"));
	CHECK(trees::classic_tree_text("tree.inc", birch, settings) == text);
	// the node the editor plants in place of the include (treegenx_convert_classic()) is the one the include reads
	auto const node{trees::classic_tree_node("tree.inc", birch, settings)};
	REQUIRE(node.has_value());
	CHECK(*text == "origin 120.5 3.0 -40.25\nrotate 0 0 0\n" + *node + "\nrotate 0 0 0\nendorigin\n");
	CHECK_FALSE(trees::classic_tree_node("grass.inc", birch, settings).has_value());
	// the variant named is one the pool makes
	auto const model{text->substr(text->find("treegenx/"), text->find(" none scale") - text->find("treegenx/"))};
	auto const variant{trees::parse_variant(model)};
	REQUIRE(variant.has_value());
	CHECK(variant->height == trees::class_height(14.f, settings));
	// treesmall.inc is seen up to 300 m, as its quads; the folder of the file and its case don't matter
	auto const nearby{trees::classic_tree_text("SCENERY/TreeSmall.inc", birch, settings)};
	REQUIRE(nearby.has_value());
	CHECK(nearby->find("node 300 0 none model") != std::string::npos);
	// another template, a texture of no tree, too few parameters and a tree of no height stay as they are
	CHECK_FALSE(trees::classic_tree_text("grass.inc", birch, settings).has_value());
	std::vector<std::string> grass{birch};
	grass[0] = "grass_l61/@18";
	CHECK_FALSE(trees::classic_tree_text("tree.inc", grass, settings).has_value());
	CHECK_FALSE(trees::classic_tree_text("tree.inc", std::vector<std::string>{birch.begin(), birch.begin() + 5}, settings).has_value());
	std::vector<std::string> flat{birch};
	flat[5] = "0";
	CHECK_FALSE(trees::classic_tree_text("tree.inc", flat, settings).has_value());
}

TEST_CASE("treegenx: a classic tree placed as a model is grown as the species of its skin, as tall as its quads were")
{
	trees::pool_settings const settings;
	auto const tree{trees::ClassicModelTree("tree.t3d", "l61_plants/drzewo1024a", 1.2f, 120.5, -40.25, settings)};
	REQUIRE(tree.has_value());
	CHECK(tree->model.species == "brzoza_brodawkowata");
	CHECK(tree->model.height == trees::class_height(14.9054f * 1.2f, settings));
	CHECK(tree->scale.y * static_cast<float>(tree->model.height) == doctest::Approx(14.9054f * 1.2f));
	// the same in every load, also as the model manager names the model; another tree at another place
	auto const again{trees::ClassicModelTree("models/tree", "L61_Plants\\Drzewo1024A.dds", 1.2f, 120.5000001, -40.25, settings)};
	REQUIRE(again.has_value());
	CHECK(again->model.name() == tree->model.name());
	CHECK(again->yaw == tree->yaw);
	CHECK(trees::ClassicModelTree("tree.t3d", "l61_plants/drzewo1024a", 1.2f, 121.5, -40.25, settings)->yaw != tree->yaw);
	auto const shrubby{trees::ClassicModelTree("tree_small.t3d", "l61_plants/drzewo512c", 1.f, 0.0, 0.0, settings)};
	REQUIRE(shrubby.has_value());
	CHECK(shrubby->model.species == "swierk_pospolity");
	CHECK(shrubby->scale.y * static_cast<float>(shrubby->model.height) == doctest::Approx(5.04492f));
	// grass on the same quads, another model, also of a like name, and a tree of no height stay as they are
	CHECK_FALSE(trees::ClassicModelTree("tree_small.t3d", "grass_l61/@18", 1.f, 0.0, 0.0, settings).has_value());
	CHECK_FALSE(trees::ClassicModelTree("tree.t3d", "none", 1.f, 0.0, 0.0, settings).has_value());
	CHECK_FALSE(trees::ClassicModelTree("bud/tree.t3d", "l61_plants/drzewo1024a", 1.f, 0.0, 0.0, settings).has_value());
	CHECK_FALSE(trees::ClassicModelTree("tree_smalls.t3d", "l61_plants/drzewo1024a", 1.f, 0.0, 0.0, settings).has_value());
	CHECK_FALSE(trees::ClassicModelTree("tree.t3d", "l61_plants/drzewo1024a", 0.f, 0.0, 0.0, settings).has_value());
}
