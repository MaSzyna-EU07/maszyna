#include "stdafx.h"
#include "doctest.h"

#include "engine.h"
#include "scene/scene.h"
#include "world/MemCell.h"

#include <deque>
#include <format>
#include <limits>
#include <string>

// a node placed outside the region is left out of it (scene/scene.h); the log says so, as of the shapes and the lines

namespace {

TMemCell &cell_at(std::deque<TMemCell> &Cells, std::string const &Name, glm::dvec3 const &Location)
{
	scene::node_data data;
	data.name = Name;
	auto &cell{Cells.emplace_back(data)};
	cell.location(Location);
	return cell;
}

// outside of any region, bounded or not
glm::dvec3 const beyond{2e9, 0.0, 0.0};

bool told(std::string const &Journal, std::string const &Line) { return Journal.find(Line) != std::string::npos; }

std::size_t errors_in(std::string const &Journal)
{
	std::size_t count{0};
	for (auto at{Journal.find("error: ")}; at != std::string::npos; at = Journal.find("error: ", at + 1))
	{
		++count;
	}
	return count;
}

} // namespace

TEST_CASE("node outside the region: the log names it once, however often it's put there")
{
	test::reset_engine();
	scene::basic_region region;
	std::deque<TMemCell> cells;
	auto &lost{cell_at(cells, "lost", beyond)};
	region.insert(&lost);
	auto const text{test::take_journal()};
	CHECK(errors_in(text) == 1);
	CHECK(told(text, "Bad scenario: node \"lost\" placed in location outside region bounds ("));
	CHECK(region.all_sections().empty());
	// moved about out there, as the animals are at each frame
	region.erase(&lost);
	region.insert(&lost);
	CHECK(test::take_journal().empty());
}

TEST_CASE("node outside the region: one without a name is told by its place, one inside isn't told of")
{
	test::reset_engine();
	scene::basic_region region;
	std::deque<TMemCell> cells;
	region.insert(&cell_at(cells, "", {std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0}));
	CHECK(told(test::take_journal(), "Bad scenario: node placed in location outside region bounds ("));
	region.insert(&cell_at(cells, "there", {10.0, 0.0, 10.0}));
	CHECK(test::take_journal().empty());
}

TEST_CASE("nodes outside the region: a scenery full of them doesn't fill the log")
{
	test::reset_engine();
	scene::basic_region region;
	std::deque<TMemCell> cells;
	for (auto index = 0; index < 200; ++index)
	{
		region.insert(&cell_at(cells, std::format("lost_{}", index), beyond));
	}
	auto const text{test::take_journal()};
	CHECK(errors_in(text) == 51);
	CHECK(told(text, "\"lost_49\""));
	CHECK_FALSE(told(text, "\"lost_50\""));
	CHECK(told(text, "further ones aren't listed"));
}
