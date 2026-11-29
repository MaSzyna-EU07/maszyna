// the tree generator (world/trees): the profiles of the species, the growth of the skeleton, the geometry and the text model

#include "doctest.h"

#include "world/trees/treeexport.h"
#include "world/trees/treehabitat.h"
#include "world/trees/treemath.h"
#include "world/trees/treepool.h"
#include "world/trees/treetexture.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <format>
#include <fstream>
#include <set>
#include <sstream>
#include <string>
#include <vector>

namespace
{

trees::species species_named(std::string_view const Id)
{
	auto found{trees::builtin_species(Id)};
	REQUIRE(found.has_value());
	return *found;
}

trees::instance tree_of(trees::species const &Species, std::uint32_t const Seed, float const Share = 0.5f)
{
	trees::instance tree;
	tree.seed = Seed;
	tree.height = Species.height_min + (Species.height_max - Species.height_min) * Share;
	return tree;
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

TEST_CASE("trees: a fault in a profile is told with its line")
{
	std::string error;
	CHECK_FALSE(trees::parse_species("id test\nheight 5\n", error).has_value());
	CHECK(error.find("line 2") != std::string::npos);
	CHECK_FALSE(trees::parse_species("id test\nbranches 4\n", error).has_value());
	CHECK(error.find("unknown key") != std::string::npos);
	CHECK_FALSE(trees::parse_species("name \"Bez id\"\n", error).has_value());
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
		                 std::vector<trees::tree_mesh> const levels{trees::build_mesh(skeleton, Species, tree, 0), trees::build_mesh(skeleton, Species, tree, 1)};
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
	for (float height = 2.f; height < 40.f; height += 0.7f)
	{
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
	auto const path{(std::filesystem::temp_directory_path() / "treegenx_test" / "mirabelka_h4_o_v1.t3d").string()};
	trees::variant shrub;
	shrub.species = "mirabelka";
	shrub.height = 4;
	shrub.index = 1;
	std::string error;
	REQUIRE(trees::write_variant(shrub, trees::season::spring, 0.4f, "", path, error));
	std::ifstream file{path, std::ios::binary};
	std::stringstream text;
	text << file.rdbuf();
	file.close(); // Windows keeps a file that is open from being removed
	CHECK(text.str().find("Name: lod0_flowers") != std::string::npos);
	CHECK(text.str().find("Name: lod1_bark") != std::string::npos);
	CHECK_FALSE(std::filesystem::exists(path + ".part"));
	trees::variant unknown{shrub};
	unknown.species = "baobab";
	CHECK_FALSE(trees::write_variant(unknown, trees::season::summer, 0.4f, "", path, error));
	CHECK(error.find("baobab") != std::string::npos);
	std::filesystem::remove_all(std::filesystem::path{path}.parent_path());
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
	auto const path{(std::filesystem::temp_directory_path() / "treegenx_texture_test" / "bark.tga").string()};
	std::string error;
	REQUIRE(trees::write_tga(bark, path, error));
	CHECK(std::filesystem::file_size(path) == 18u + 64u * 64u * 3u);
	std::filesystem::remove_all(std::filesystem::path{path}.parent_path());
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
