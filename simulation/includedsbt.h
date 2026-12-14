/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

namespace simulation {

// what the loader knows when it meets a binary terrain file named by a terrain directive of the scenery (an included SBT file), as
// include_binary_terrain() asks it
struct IncludedSbtState {
	bool usable{false};           // the file is there, of a type and version that can be read
	bool terrainFiles{false};     // the scenery keeps its terrain in terrain files (.txtf, .btf)
	bool alreadyUsed{false};      // the file was named before, and is in use
	bool othersInUse{false};      // other included SBT files are in use
	bool initialized{false};      // the scenery went past its initialization (FirstInit)
	bool defaultSbt{false};       // the default binary terrain file of the scenario stands behind the geometry
	bool terrain{false};          // a binary terrain file gives the geometry
	bool includedInUse{false};    // that file is an included one, not the default one
	bool nothingSkipped{false};   // no text definition of the geometry was skipped so far
	bool geometryImported{false}; // some of the geometry was read from the text already
};

// what becomes of an included SBT file without world.terrain, in the order include_binary_terrain() decides it
enum class IncludedSbtDecision {
	ignoredForTerrainFiles, // the scenery uses terrain files
	ignoredAlreadyUsed,     // named before
	ignoredUnusable,        // can't be used, and nothing changes
	missingTooLate,         // can't be used, the other included files are loaded already
	fallBackOnDefault,      // can't be used, the default file stands in for the set
	fallBackOnText,         // can't be used, the scenery is read from the text
	missing,                // can't be used, the geometry it should give will be missing
	ignoredForText,         // part of the geometry was read from the text already
	ignoredForDefault,      // the default file is loaded already
	taken                   // the file gives the geometry
};

IncludedSbtDecision DecideIncludedSbt(IncludedSbtState const &state);

// the state the load without world.terrain would be in at the same file: with the default binary terrain file of the scenario where it
// is usable (Classicterrain)
IncludedSbtState WithoutTerrainKey(IncludedSbtState state, bool classicTerrain);

// whether world.terrain gives way to the file: the load without the key takes it (DecideIncludedSbt() of WithoutTerrainKey()), and no
// shape was read yet, nor was the scenery initialized, nor is this a replay of the logic cache. two loads may still decide apart, as
// the shapes read into the cache of the shapes count as imported while the load without the key skips them for the default file, and
// FirstInit ahead of the directive turns the file down with the key where the load without it, with no default file, takes it
bool TerrainGivesWay(IncludedSbtState const &state, bool classicTerrain, bool replaying);

} // namespace simulation
