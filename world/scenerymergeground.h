/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "scene/heightmapterrain.h"
#include "utilities/functionref.h"
#include "world/scenerymerge.h"

// the heightmap terrains of the two sceneries of a merge (scene/heightmapterrain.h) made into one, as the game reads one for a scenery
namespace scenery_merge {

// a terrain read from its folder, its chunks as they are asked for
class Ground {
public:
	// folder: terrain/<name>. returns the empty string on success, the reason of the failure otherwise
	std::string Open(std::string const &folder);
	heightmap::manifest const &Description() const { return m_manifest; }
	std::map<heightmap::chunk_key, std::size_t> const &Chunks() const { return m_chunks; }
	// none where there is no chunk, or it can't be read
	heightmap::chunk_ptr Chunk(heightmap::chunk_key const &key) const;

private:
	heightmap::manifest m_manifest;
	std::vector<heightmap::pack_file> m_packs;
	std::map<heightmap::chunk_key, std::size_t> m_chunks;
	// the chunks read last: the ones of the added terrain are asked for by each chunk made over them
	mutable std::map<heightmap::chunk_key, heightmap::chunk_ptr> m_read;
};

// what goes where in the terrain made, in the coordinates of the base
struct GroundRule {
	// where both have ground: how much of it is that of the added one, 0 to 1
	function_ref<double(double x, double z)> added;
	// the ground of one is cut out where the other one has the land in triangles
	function_ref<bool(bool ofBase, double x, double z)> cut;
};
// the terrain of the two written into the folder; either may be none. returns the empty string on success, the reason of the failure
// otherwise
std::string JoinGround(Ground const *base, Ground const *added, Placement const &placement, GroundRule const &rule, std::string const &folder);

} // namespace scenery_merge
