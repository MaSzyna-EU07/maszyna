// characterisation of the tree generator (world/trees) before its longest functions were split (Sonar S3776/S134): the
// reading of a profile line by line, the profiles taken from a folder, the flowers and the fruits of a mesh and the text model,
// each folded into one number written down from the code as it was

#include "doctest.h"

#include "scratch.h"
#include "world/trees/treeexport.h"
#include "world/trees/treemesh.h"
#include "world/trees/treepool.h"
#include "world/trees/treespecies.h"

#include <cmath>
#include <cstdint>
#include <format>
#include <optional>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

namespace
{

// FNV-1a of the text: the same on every compiler
std::uint64_t hashOf(std::string_view const Text)
{
	std::uint64_t hash{0xcbf29ce484222325ULL};
	for (auto const character : Text)
	{
		hash ^= static_cast<std::uint8_t>(character);
		hash *= 0x100000001b3ULL;
	}
	return hash;
}

std::string colourText(glm::ivec3 const &Colour)
{
	return std::format("{} {} {}", Colour.r, Colour.g, Colour.b);
}

// every field of the species, one a line
std::string dumpOf(trees::species const &Species)
{
	std::string text;
	text += std::format("id {}\nname {}\nkind {}\nshape {}\nleaves {}\n", Species.id, Species.name, static_cast<int>(Species.kind), static_cast<int>(Species.shape),
	                    static_cast<int>(Species.leaves));
	text += std::format("height {} {}\nstems {} {}\n", Species.height_min, Species.height_max, Species.stems_min, Species.stems_max);
	text += std::format("{} {} {} {} {} {}\n", Species.stem_spread, Species.crown_base, Species.crown_width, Species.trunk_radius, Species.trunk_wobble, Species.trunk_lean);
	text += std::format("{} {} {} {} {} {} {} {} {} {}\n", Species.attractors, Species.influence, Species.kill, Species.tropism_up, Species.droop, Species.wander, Species.clumps,
	                    Species.twigs, Species.twig_length, Species.hang);
	text += std::format("{} {} {} {} {} {}\n", Species.whorl_step, Species.whorl_branches, Species.branch_angle, Species.branch_droop, Species.branch_upturn, Species.side_branches);
	text += std::format("{} {} {} {}\n", Species.leaf_size, Species.leaf_density, Species.leaf_budget, Species.twig_radius);
	text += std::format("{} | {} | {} | {} | {} | {} | {}\n", colourText(Species.bark), colourText(Species.twig), colourText(Species.leaf_summer), colourText(Species.leaf_spring),
	                    colourText(Species.leaf_autumn), colourText(Species.flower), colourText(Species.fruit));
	text += std::format("{} {} {} {}\n", Species.flower_size, Species.fruit_size, Species.evergreen, Species.keeps_dry_leaves);
	text += std::format("{} {} {} {} {} {} {}\n", Species.bud_day, Species.flower_day, Species.full_leaf_day, Species.fruit_day, Species.colour_day, Species.fall_day, Species.stiffness);
	return text;
}

std::string linesOf(std::vector<std::string> const &Lines)
{
	std::string text;
	for (auto const &line : Lines)
		text += line + '\n';
	return text;
}

// a profile with every key, each kind of slip and numbers out of their bounds
std::string messyProfile()
{
	std::string text{"# a profile with slips in it\n"
	                 "id \"wiśnia ptasia\"\n"
	                 "id one two\n"
	                 "name Wiśnia\n"
	                 "name\n"
	                 "\n"
	                 "growth whorls\n"
	                 "growth spiral\n"
	                 "growth\n"
	                 "crown umbrella\n"
	                 "crown square\n"
	                 "leaves needle_flat\n"
	                 "leaves leaves\n"
	                 "height 30 12   # the most first\n"
	                 "height 0.1 200\n"
	                 "height 5\n"
	                 "height five 10\n"
	                 "height 5 nan\n"
	                 "stems 3 2\n"
	                 "stems 0 40\n"
	                 "stems 2\n"
	                 "stems two 4\n"
	                 "stems 2 4\n"
	                 "\ttwig 10 20 30\r\n"
	                 "bark 300 -5 128\n"
	                 "leaf_summer 1 2\n"
	                 "leaf_spring 1 x 3\n"
	                 "flower 7 8 9 10\n"
	                 "evergreen 1\n"
	                 "evergreen yes\n"
	                 "keeps_dry_leaves 2\n"
	                 "keeps_dry_leaves 0 1\n"
	                 "unknown 1 2 3\n"
	                 "stiffness inf\n"
	                 "stiffness 1e9\n"
	                 "kill\n"};
	// every number: within its bounds, then below and above them, then with a word which isn't one
	std::vector<std::string_view> const numbers{"stem_spread", "crown_base", "crown_width", "trunk_radius", "trunk_wobble", "trunk_lean", "attractors",   "influence",
	                                            "kill",        "tropism_up", "droop",       "wander",       "clumps",       "twigs",      "twig_length",  "hang",
	                                            "whorl_step",  "whorl_branches", "branch_angle", "branch_droop", "branch_upturn", "side_branches", "leaf_size", "leaf_density",
	                                            "leaf_budget", "twig_radius", "flower_size", "fruit_size",   "bud_day",      "flower_day", "full_leaf_day", "fruit_day",
	                                            "colour_day",  "fall_day",   "stiffness"};
	auto step{0};
	for (auto const key : numbers)
	{
		++step;
		text += std::format("{} {}\n{} -1e6\n{} 1e6\n{} 0.{}x\n{} {} {}\n", key, 0.125f * static_cast<float>(step % 7), key, key, key, step, key, step, step);
	}
	// days out of their order: the full leaf before the buds, the colours before the full leaf, the fall before the colours
	text += "bud_day 200\nfull_leaf_day 150\ncolour_day 120\nfall_day 100\n";
	return text;
}

trees::vertex vertexAt(float const X, float const Y, float const Z, float const Flex, float const Rank, float const Shade)
{
	trees::vertex made;
	made.position = {X, Y, Z};
	made.normal = {0.f, 0.f, 1.f};
	made.uv = {X * 0.5f, Y * 0.25f};
	made.tangent = {1.f, 0.f, 0.f, -1.f};
	made.bone = static_cast<std::uint8_t>(Y);
	made.phase = Rank * 0.5f;
	made.flex = Flex;
	made.rank = Rank;
	made.shade = Shade;
	return made;
}

// a part of a quad and a triangle, its vertices told apart by the flex, the rank and the shade
trees::mesh_part partOf(trees::part const Kind, float const Height, bool const TwoSided, bool const LitAsCrown)
{
	trees::mesh_part made;
	made.kind = Kind;
	made.two_sided = TwoSided;
	made.lit_as_crown = LitAsCrown;
	made.vertices = {vertexAt(0.f, Height, 0.f, 0.f, 0.1f, 0.05f), vertexAt(1.f, Height, 0.f, 0.f, 0.3f, 0.4f),   vertexAt(1.f, Height + 1.5f, 0.25f, 0.5f, 0.55f, 0.6f),
	                 vertexAt(0.f, Height + 2.f, 0.5f, 1.f, 0.7f, 0.9f), vertexAt(0.5f, Height + 3.f, -0.5f, 0.25f, 0.95f, 1.f)};
	made.indices = {0, 1, 2, 0, 2, 3, 2, 3, 4};
	return made;
}

std::vector<trees::tree_mesh> levelsOf()
{
	using enum trees::part;
	std::vector<trees::tree_mesh> levels(4);
	levels[0].level = 0;
	levels[0].parts = {partOf(bark, 0.f, false, false), partOf(leaves, 4.f, true, true), partOf(flowers, 6.f, true, false), partOf(fruits, 5.f, false, false)};
	levels[1].level = 1;
	levels[1].parts = {partOf(bark, 0.f, false, false), partOf(leaves, 4.5f, true, false), partOf(twigs, 3.f, false, false)};
	levels[2].level = 2;
	levels[2].parts = {partOf(twigs, 2.f, false, false), partOf(fruits, 7.f, false, false)};
	levels[3].level = -1;
	levels[3].parts = {partOf(leaves, 1.f, false, false)};
	return levels;
}

} // namespace

TEST_SUITE("trees characterisation")
{

TEST_CASE("trees: the lines of a profile are read as they were")
{
	std::string error;
	std::vector<std::string> warnings;
	auto const read{trees::parse_species(messyProfile(), error, &warnings)};
	REQUIRE(read.has_value());
	CHECK(error.empty());
	auto const text{dumpOf(*read) + linesOf(warnings)};
	CAPTURE(text);
	CHECK(warnings.size() == 186);
	CHECK(hashOf(text) == 11322197830917537281ULL);
	// without an id, and without the warnings asked for
	std::string noid;
	CHECK_FALSE(trees::parse_species("name x\nheight 1 2\n", noid).has_value());
	CHECK(noid == "the profile has no id");
	// every profile the game knows
	std::string known;
	for (auto const &id : trees::builtin_species())
	{
		std::vector<std::string> told;
		auto const species{trees::parse_species(trees::builtin_species_text(id), error, &told)};
		REQUIRE(species.has_value());
		known += dumpOf(*species) + linesOf(told);
	}
	CHECK(hashOf(known) == 301564642061951347ULL);
}

TEST_CASE("treegenx: the profiles of a folder are taken as they were")
{
	test::scratch_folder const folder{"trees_characterisation_profiles"};
	folder.write("mirabelka.txt", "id something_else\nheight 3 6\nleaves heart\nflower 1 2\n");
	folder.write("tarnina.txt", "name no id here\nheight 2 3\n");
	folder.write("brzoza_brodawkowata.txt", "");
	std::string text;
	for (auto const id : {"mirabelka", "tarnina", "brzoza_brodawkowata", "dab_szypulkowy", "nothing_such"})
	{
		std::vector<std::string> warnings;
		auto const found{trees::species_named(id, folder.path(), &warnings)};
		text += std::format("{}: {}\n", id, found.has_value());
		if (found.has_value())
			text += dumpOf(*found);
		for (auto line : warnings)
		{
			// the folder is the test's own, somewhere else on every machine
			if (auto const at{line.find(folder.path())}; at != std::string::npos)
				line.replace(at, folder.path().size(), "<folder>/");
			text += line + '\n';
		}
	}
	// without a folder, and without the warnings asked for
	text += std::format("{}\n", trees::species_named("mirabelka", "").has_value());
	text += std::format("{}\n", trees::species_named("mirabelka", folder.path()).value_or(trees::species{}).name);
	CAPTURE(text);
	CHECK(hashOf(text) == 1423977094649114996ULL);
}

// the flowers and the fruits of a mesh as text: their counts, and the vertices to a centimetre, as the growth is checked on every
// compiler (test_trees.cpp)
static void appendFlowersAndFruits(std::string &Text, auto const &Mesh)
{
	for (auto const kind : {trees::part::flowers, trees::part::fruits})
	{
		auto const *part{Mesh.find(kind)};
		if (part == nullptr)
		{
			Text += "none\n";
			continue;
		}
		Text += std::format("{} {} {}\n", static_cast<int>(kind), part->vertices.size(), part->indices.size());
		for (auto const &point : part->vertices)
			Text += std::format("{} {} {}\n", std::lround(point.position.x * 100.f), std::lround(point.position.y * 100.f), std::lround(point.position.z * 100.f));
	}
}

// the text model of a species written for a time of the year, with the textures or without them
static std::string textModelOf(auto const &Levels, trees::species const &Species, trees::season const Time, bool const Textured)
{
	trees::export_settings settings;
	settings.time = Time;
	settings.textured = Textured;
	if (Textured)
		settings.distances = {100.f};
	std::ostringstream out;
	trees::write_t3d(out, Levels, Species, settings);
	return out.str();
}

TEST_CASE("trees: the flowers and the fruits of a mesh are where they were")
{
	std::string text;
	for (auto const id : {"mirabelka", "tarnina", "dab_szypulkowy"})
	{
		auto const species{trees::builtin_species(id)};
		REQUIRE(species.has_value());
		trees::instance tree;
		tree.seed = 77;
		tree.height = 0.5f * (species->height_min + species->height_max);
		auto const skeleton{trees::grow(*species, tree)};
		for (int level = 0; level < trees::levels; ++level)
		{
			for (auto const share : {1.f, 0.3f, 0.05f})
			{
				auto const mesh{trees::build_mesh(skeleton, *species, tree, level, share)};
				appendFlowersAndFruits(text, mesh);
			}
		}
	}
	CHECK(hashOf(text) == 10902539091826053273ULL);
}

TEST_CASE("trees: the text model is written as it was")
{
	auto const levels{levelsOf()};
	auto plum{trees::builtin_species("mirabelka")};
	REQUIRE(plum.has_value());
	auto evergreen{*plum};
	evergreen.evergreen = true;
	evergreen.id = "evergreen";
	auto oak{*plum};
	oak.keeps_dry_leaves = true;
	oak.flower_size = 0.f;
	oak.fruit_day = 100.f;
	oak.id = "oak";
	std::string text;
	for (auto const *species : {&*plum, &evergreen, &oak})
	{
		using enum trees::season;
		for (auto const time : {spring, summer, autumn, winter})
		{
			for (auto const textured : {false, true})
			{
				text += textModelOf(levels, *species, time, textured);
			}
		}
	}
	std::ostringstream none;
	trees::write_t3d(none, {}, *plum, {});
	text += none.str();
	// the leaves written once since generator 16, drawn from both sides (trees::seen_from_both_sides()); the petals keep their backs
	CHECK(text.size() == 152688);
	CHECK(hashOf(text) == 11026629924329257956ULL);
}

} // TEST_SUITE
