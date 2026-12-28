#include "stdafx.h"
#include "doctest.h"

#include "engine.h"
#include "audio/sound.h"
#include "scene/scene.h"
#include "tracks.h"
#include "world/MemCell.h"

#include <format>
#include <limits>
#include <string>

// a node placed outside the region is left out of it (scene/scene.h); the log says so, as of the shapes and the lines, unless the node
// works without the region

namespace {

TTrack &track_at(test::Railway &Railway, std::string const &Name, glm::dvec3 const &Location)
{
	auto &track{Railway.add(Name)};
	track.location(Location);
	return track;
}

// outside of any region, bounded or not
glm::dvec3 const beyond{2e9, 0.0, 0.0};

bool told(std::string_view const Journal, std::string_view const Line) { return Journal.find(Line) != std::string_view::npos; }

std::size_t errors_in(std::string_view const Journal)
{
	std::size_t count{0};
	for (auto at{Journal.find("error: ")}; at != std::string_view::npos; at = Journal.find("error: ", at + 1))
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
	test::Railway railway;
	auto &lost{track_at(railway, "lost", beyond)};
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
	test::Railway railway;
	region.insert(&track_at(railway, "", {std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0}));
	CHECK(told(test::take_journal(), "Bad scenario: node placed in location outside region bounds ("));
	region.insert(&track_at(railway, "there", {10.0, 0.0, 10.0}));
	CHECK(test::take_journal().empty());
}

TEST_CASE("node outside the region: a memory cell works there, so it isn't told of")
{
	test::reset_engine();
	scene::basic_region region;
	scene::node_data data;
	data.name = "helper";
	TMemCell cell{data};
	cell.location(beyond);
	region.insert(&cell);
	CHECK(test::take_journal().empty());
	CHECK(region.all_sections().empty());
}

TEST_CASE("node outside the region: a sound is told of only when it has a range")
{
	test::reset_engine();
	scene::basic_region region;
	// played wherever the listener is: as an ambient sound, or as a message of the radio
	for (float const range : {-1.f, 0.f, -20.f})
	{
		CAPTURE(range);
		sound_source sound{sound_placement::external, range};
		sound.name("everywhere");
		sound.offset(glm::vec3{beyond});
		region.insert(&sound);
		CHECK(test::take_journal().empty());
	}
	sound_source bell{sound_placement::external, 100.f};
	bell.name("bell");
	bell.offset(glm::vec3{beyond});
	region.insert(&bell);
	CHECK(told(test::take_journal(), "Bad scenario: node \"bell\" placed in location outside region bounds ("));
}

TEST_CASE("nodes outside the region: a scenery full of them doesn't fill the log")
{
	test::reset_engine();
	scene::basic_region region;
	test::Railway railway;
	for (auto index = 0; index < 200; ++index)
	{
		region.insert(&track_at(railway, std::format("lost_{}", index), beyond));
	}
	auto const text{test::take_journal()};
	CHECK(errors_in(text) == 51);
	CHECK(told(text, "\"lost_49\""));
	CHECK_FALSE(told(text, "\"lost_50\""));
	CHECK(told(text, "further ones aren't listed"));
}
