/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

namespace gfx
{

// butterflies and flies over the grass of the heightmap terrain (insects.vert, insects.frag), drawn with the tiles of the grass
// near the camera by both renderers: how many there are now. the butterflies fly on warm, bright days, the flies also when it's
// cooler and at dusk; none in the winter, in the rain or the snow, nor at night
struct field_insects
{
	float butterflies{0.f}; // butterflies over a square metre of grass
	float swarms{0.f};      // swarms of flies over a square metre of grass
	float reach{0.f};       // metres from the camera they are drawn to; 0: none now

	// the insects of the time, the weather and the settings now
	static field_insects now();
	bool any() const
	{
		return (reach > 0.f) && ((butterflies > 0.f) || (swarms > 0.f));
	}
	// the instances of a tile Side metres across, the tile Number (x, z) in the world (grass_field::tile_draw::part.z, w): the
	// butterflies (the first ones), and the flies (FLIES_PER_SWARM a swarm). a share of one is rounded up or down at random for
	// each tile, the same in every frame
	int butterflies_of(float Side, float NumberX, float NumberZ) const;
	int flies_of(float Side, float NumberX, float NumberZ) const;
};

// flies in a swarm, as insects.vert has them
int constexpr FLIES_PER_SWARM{8};

} // namespace gfx
