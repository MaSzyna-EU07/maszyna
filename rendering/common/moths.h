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
#include <utility>
#include <vector>
#include "rendering/common/locallights.h"

#include <cstdint>

// moths flying about the lit lamps of the scenery. a part of the lamps of the scenery models which shine downwards
// (Global.moths_share, picked by the places of the lamps, so always the same ones) gets a swarm: ten moths worked out by the
// renderers at the light point (moths.vert: their flight about the lamp, the beats of their wings, the pictures of the atlas
// fx/butterflies), not a model put in the scenery; the swarms differ by their places. the swarm is shown while its lamp shines
// (the light points the local lights gathered in the frame), in the warm part of the year (not in the winter, the air not colder
// than Global.moths_temperature), to Global.moths_range from the camera. the swarms are decided when their lamps first come within
// the range and go with the scenery
namespace gfx
{

class moths
{
  public:
	// a swarm drawn now
	struct DrawnSwarm
	{
		glm::dvec3 position; // of the light point, in the world
		std::uint32_t seed;  // of its place: its moths and their flight (moths.vert)
	};
	// after the lights of the frame were gathered: decides the swarms of the lamps which came within the range, shows the swarms of
	// the lit lamps and hides the others
	void update(std::vector<local_lights::light> const &Lights, glm::dvec3 const &Camera, unsigned int const Framestamp);
	// forgets the swarms: the scenery they were put in is about to be replaced
	void reset();
	// the swarms the renderers draw in this frame (update()); none without the atlas of the butterflies
	std::vector<DrawnSwarm> const &Swarms() const
	{
		return drawnSwarms;
	}
	// swarms decided, and shown in the last frame
	std::size_t count() const
	{
		return m_count;
	}
	std::size_t shown() const
	{
		return m_shown;
	}

  private:
	struct swarm
	{
		glm::dvec3 position{0.0}; // of the light point the swarm was decided for
		bool chosen{false}; // false: the lamp has no swarm
		bool shown{false};
		unsigned int seen{0}; // the frame the lamp shone last in
	};
	// a light point of the frame: the lamp met for the first time within the range is decided on, and gets a swarm if it's chosen
	void meetLamp(local_lights::light const &Light, glm::dvec3 const &Camera, unsigned int const Framestamp, double const Range);
	// the lamps met: the instance and the submodel of the light point
	std::map<std::pair<void const *, void const *>, swarm> m_lamps;
	std::vector<glm::dvec3> m_places; // of the swarms decided, so two light points of one lamp don't both get one
	std::vector<DrawnSwarm> drawnSwarms;
	std::size_t m_count{0};
	std::size_t m_shown{0};
};

// the swarms of the scenery, kept by the local lights (local_lights::gather(), reset())
extern moths Moths;

// the view turned so that what is drawn in it is in the local axes of the body at the point, up along +y, as the moths and the
// insects are worked out (moths.vert, insects.vert): the view itself on the plane
glm::mat4 LocalAxesView(glm::mat4 const &View, glm::dvec3 const &Point);

} // namespace gfx
