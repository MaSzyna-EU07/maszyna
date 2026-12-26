#include "stdafx.h"

#include "simulation/includedsbt.h"

#include "doctest.h"

using simulation::IncludedSbtDecision;
using simulation::IncludedSbtState;

namespace {

// every state the loader can meet a file in, from the bits of Index
IncludedSbtState state_of(unsigned const Index)
{
	auto const bit{[Index](unsigned const Bit) { return ((Index >> Bit) & 1U) != 0; }};
	return IncludedSbtState{
	    .usable = bit(0),
	    .terrainFiles = bit(1),
	    .alreadyUsed = bit(2),
	    .othersInUse = bit(3),
	    .initialized = bit(4),
	    .defaultSbt = bit(5),
	    .terrain = bit(6),
	    .includedInUse = bit(7),
	    .nothingSkipped = bit(8),
	    .geometryImported = bit(9)};
}

constexpr unsigned stateCount{1U << 10};

// a usable file met first, before any shape and before the initialization
IncludedSbtState first_file()
{
	return IncludedSbtState{.usable = true, .nothingSkipped = true};
}

} // namespace

TEST_CASE("included SBT file: the decision without world.terrain")
{
	using enum IncludedSbtDecision;
	auto state{first_file()};
	CHECK(simulation::DecideIncludedSbt(state) == taken);
	SUBCASE("the scenery uses terrain files")
	{
		state.terrainFiles = true;
		CHECK(simulation::DecideIncludedSbt(state) == ignoredForTerrainFiles);
	}
	SUBCASE("named before")
	{
		state.alreadyUsed = true;
		CHECK(simulation::DecideIncludedSbt(state) == ignoredAlreadyUsed);
	}
	SUBCASE("part of the geometry read from the text")
	{
		state.geometryImported = true;
		CHECK(simulation::DecideIncludedSbt(state) == ignoredForText);
	}
	SUBCASE("the default file loaded at the initialization")
	{
		state.initialized = true;
		state.terrain = true;
		state.defaultSbt = true;
		CHECK(simulation::DecideIncludedSbt(state) == ignoredForDefault);
		state.includedInUse = true;
		CHECK(simulation::DecideIncludedSbt(state) == taken);
	}
	SUBCASE("a file which can't be used")
	{
		state.usable = false;
		CHECK(simulation::DecideIncludedSbt(state) == ignoredUnusable);
		state.othersInUse = true;
		CHECK(simulation::DecideIncludedSbt(state) == fallBackOnText);
		state.nothingSkipped = false;
		CHECK(simulation::DecideIncludedSbt(state) == missing);
		state.defaultSbt = true;
		CHECK(simulation::DecideIncludedSbt(state) == fallBackOnDefault);
		state.initialized = true;
		CHECK(simulation::DecideIncludedSbt(state) == missingTooLate);
	}
}

namespace
{
void checkGivingWay(unsigned const Index, bool const Classic, bool const Replaying)
{
	auto const state{state_of(Index)};
	CAPTURE(Index);
	CAPTURE(Classic);
	CAPTURE(Replaying);
	auto const withoutkey{simulation::DecideIncludedSbt(simulation::WithoutTerrainKey(state, Classic))};
	auto const givesway{simulation::TerrainGivesWay(state, Classic, Replaying)};
	if (givesway)
		CHECK(withoutkey == IncludedSbtDecision::taken);
	// where the two decide apart, it is for one of the three reasons the description of TerrainGivesWay() names
	if (withoutkey == IncludedSbtDecision::taken && false == givesway)
		CHECK((Replaying || state.initialized || state.geometryImported));
}
} // namespace

TEST_CASE("included SBT file: world.terrain gives way only where the load without it takes the file")
{
	for (unsigned index{0}; index < stateCount; ++index)
	{
		for (auto const classic : {false, true})
		{
			for (auto const replaying : {false, true})
			{
				checkGivingWay(index, classic, replaying);
			}
		}
	}
}

TEST_CASE("included SBT file: the cases where world.terrain decides apart from the load without it")
{
	SUBCASE("text shapes ahead of the directive, with the default file: without the key they are skipped and the file is taken")
	{
		auto withkey{first_file()};
		withkey.geometryImported = true;
		CHECK_FALSE(simulation::TerrainGivesWay(withkey, true, false));
		auto withoutkey{simulation::WithoutTerrainKey(first_file(), true)};
		CHECK(simulation::DecideIncludedSbt(withoutkey) == IncludedSbtDecision::taken);
	}
	SUBCASE("FirstInit ahead of the directive, with no default file")
	{
		auto state{first_file()};
		state.initialized = true;
		CHECK_FALSE(simulation::TerrainGivesWay(state, false, false));
		CHECK(simulation::DecideIncludedSbt(simulation::WithoutTerrainKey(state, false)) == IncludedSbtDecision::taken);
	}
	SUBCASE("a replay of the logic cache never gives way: the recording said where it did")
	{
		CHECK(simulation::TerrainGivesWay(first_file(), false, false));
		CHECK_FALSE(simulation::TerrainGivesWay(first_file(), false, true));
	}
}

TEST_CASE("included SBT file: two files, the second one unusable, settle as without world.terrain")
{
	// after the first file world.terrain gave way, and the load goes on as without the key: with the default file the second one falls
	// back on it, as without the key, rather than on the text, which would write the default file and leave no logic cache on every start
	auto second{simulation::WithoutTerrainKey(first_file(), true)};
	second.usable = false;
	second.othersInUse = true;
	second.includedInUse = true;
	CHECK(simulation::DecideIncludedSbt(second) == IncludedSbtDecision::fallBackOnDefault);
	// with no default file yet (the first start) it falls back on the text, which writes the default file, as without the key
	auto first{simulation::WithoutTerrainKey(first_file(), false)};
	first.usable = false;
	first.othersInUse = true;
	CHECK(simulation::DecideIncludedSbt(first) == IncludedSbtDecision::fallBackOnText);
}
