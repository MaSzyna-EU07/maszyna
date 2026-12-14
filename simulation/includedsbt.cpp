/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "simulation/includedsbt.h"

namespace simulation {

namespace {

IncludedSbtDecision decideUnusable(IncludedSbtState const &state)
{
	if (false == state.othersInUse)
		return IncludedSbtDecision::ignoredUnusable;
	if (state.initialized)
		return IncludedSbtDecision::missingTooLate;
	if (state.defaultSbt)
		return IncludedSbtDecision::fallBackOnDefault;
	if (state.nothingSkipped)
		return IncludedSbtDecision::fallBackOnText;
	return IncludedSbtDecision::missing;
}

} // namespace

IncludedSbtDecision DecideIncludedSbt(IncludedSbtState const &state)
{
	using enum IncludedSbtDecision;
	if (state.terrainFiles)
		return ignoredForTerrainFiles;
	if (state.alreadyUsed)
		return ignoredAlreadyUsed;
	if (false == state.usable)
		return decideUnusable(state);
	if (state.geometryImported)
		return ignoredForText;
	if (state.initialized && state.terrain && false == state.includedInUse)
		return ignoredForDefault;
	return taken;
}

IncludedSbtState WithoutTerrainKey(IncludedSbtState state, bool const classicTerrain)
{
	state.defaultSbt = classicTerrain;
	state.terrain = classicTerrain;
	state.includedInUse = false;
	return state;
}

bool TerrainGivesWay(IncludedSbtState const &state, bool const classicTerrain, bool const replaying)
{
	if (replaying || state.initialized || state.geometryImported)
		return false;
	return DecideIncludedSbt(WithoutTerrainKey(state, classicTerrain)) == IncludedSbtDecision::taken;
}

} // namespace simulation
