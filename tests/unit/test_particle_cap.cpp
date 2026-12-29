#include "stdafx.h"
#include "doctest.h"

#include "rendering/common/particlecap.h"
#include "vehicle/snowwake.h"

#include <map>
#include <vector>

// the cap on the particles of the smoke drawn in a view: the nearest sources first (rendering/common/particlecap.h)
namespace
{

// a source as the cap sees it: its particles
struct test_source
{
	std::vector<int> particles;
	std::vector<int> const &sequence() const
	{
		return particles;
	}
};

test_source source_of(std::size_t const Count)
{
	return {std::vector<int>(Count, 0)};
}

using source_map = std::multimap<float, test_source const &>;

} // namespace

TEST_CASE("particle cap: nothing is left out under the limit")
{
	auto const nearby{source_of(200)};
	auto const middle{source_of(500)};
	auto const distant{source_of(300)};
	source_map const sources{{90.f, distant}, {10.f, nearby}, {40.f, middle}};
	// at the limit too
	for (std::size_t const limit : {1000u, 1001u, 100000u})
	{
		CAPTURE(limit);
		auto const shares{particle_cap::NearestFirst(sources, limit)};
		REQUIRE(shares.size() == 3);
		CHECK(shares[0].source == &nearby);
		CHECK(shares[0].count == 200);
		CHECK(shares[1].source == &middle);
		CHECK(shares[1].count == 500);
		CHECK(shares[2].source == &distant);
		CHECK(shares[2].count == 300);
		CHECK(particle_cap::Total(shares) == 1000);
	}
}

TEST_CASE("particle cap: over the limit the nearest sources stay, the furthest ones go")
{
	// the camera stands in the smoke of the nearest one: its distance is negative
	auto const around{source_of(200)};
	auto const nearby{source_of(200)};
	auto const middle{source_of(200)};
	auto const distant{source_of(200)};
	source_map const sources{{900.f, distant}, {15.f, nearby}, {-3.f, around}, {60.f, middle}};
	auto const shares{particle_cap::NearestFirst(sources, 450)};
	REQUIRE(shares.size() == 3);
	CHECK(shares[0].source == &around);
	CHECK(shares[0].count == 200);
	CHECK(shares[1].source == &nearby);
	CHECK(shares[1].count == 200);
	// the one which reaches the limit is drawn in part
	CHECK(shares[2].source == &middle);
	CHECK(shares[2].count == 50);
	CHECK(particle_cap::Total(shares) == 450);
}

TEST_CASE("particle cap: a small source past the limit doesn't get in before a nearer one")
{
	auto const nearby{source_of(100)};
	auto const distant{source_of(1)};
	source_map const sources{{5.f, nearby}, {50.f, distant}};
	auto const shares{particle_cap::NearestFirst(sources, 100)};
	REQUIRE(shares.size() == 1);
	CHECK(shares[0].source == &nearby);
}

TEST_CASE("particle cap: the sources without particles take nothing")
{
	auto const empty{source_of(0)};
	auto const smoking{source_of(20)};
	source_map const sources{{1.f, empty}, {2.f, smoking}};
	auto const shares{particle_cap::NearestFirst(sources, 100)};
	REQUIRE(shares.size() == 1);
	CHECK(shares[0].source == &smoking);
	CHECK(particle_cap::NearestFirst(sources, 0).empty());
	CHECK(particle_cap::NearestFirst(source_map{}, 100).empty());
	CHECK(particle_cap::Total(particle_cap::NearestFirst(source_map{}, 100)) == 0);
}

TEST_CASE("particle cap: a usual scene stays within it")
{
	// the most particles of a source at a fidelity of the smoke of 1 (smoke_source::initialize())
	std::size_t const mostofsource{500};
	auto const snow{snow_wake::DetailOf(snow_wake::LEVEL_MEDIUM)};
	CHECK((snow.sources * snow.places) + (20 * mostofsource) <= particle_cap::MOST_PARTICLES);
	// and at the highest fidelity, 4, without the snow
	CHECK(16 * 4 * mostofsource <= particle_cap::MOST_PARTICLES);
}
