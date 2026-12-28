/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <array>
#include <cstdint>
#include <vector>
#include <glm/glm.hpp>
#include "audio/sound.h"

namespace scene
{
class basic_region;
}

// the fireworks of the New Year's Eve (Global.fireworks, on unless eu07.ini turns it off): in the night of the 31st of December, by
// the clock of the simulation (world/fireworksschedule.h), shells are let off at random places around the camera. a shell is only its
// place, its seed and its age: the sparks are worked out of them by the renderers (fireworks.vert). a burst is heard as late as the
// sound needs to come from it. the recordings are looked for in sounds/fireworks: launch_1 .. launch_8, burst_1 .., crackle_1 ..,
// distant_1 .. (as many as there are, in any format the game reads); without them the fireworks are silent
namespace simulation
{

// how a shell bursts (fireworks.vert)
enum class ShellKind : std::uint32_t
{
	peony, // a ball of sparks
	chrysanthemum, // a ball of sparks with long trails
	willow, // golden trails hanging down for long
	ring,
	crackle, // sparks which break up into flashes
	palm // a few thick branches
};

class FireworksShow
{
  public:
	struct Shell
	{
		glm::dvec3 origin; // where it's let off, in the world
		std::uint32_t seed;
		ShellKind kind;
		float rise; // seconds up to the burst
		float height; // of the burst over the origin, metres
		float radius; // of the burst, metres
		float age; // seconds since it was let off

		// what fireworks.vert takes of it
		glm::vec4 Shape() const
		{
			return {age, rise, height, radius};
		}
		// the vertices it draws: a flash and 4 quads of the trail of the rising shell, then 4 quads for each of the 140 sparks
		int Vertices() const
		{
			return (age < rise) ? 6 * (1 + 4) : 6 * (1 + 4 + 140 * 4);
		}
	};

	void Update(double Deltatime);
	// the shells in the air
	std::vector<Shell> const &Shells() const
	{
		return m_shells;
	}

  private:
	enum class Sound
	{
		launch,
		burst,
		crackle,
		distant,
		count
	};
	// a place shells are let off at, one after another
	struct Site
	{
		glm::dvec3 place;
		int shells; // left there
	};
	// a sound on its way to the camera
	struct Echo
	{
		Sound sound;
		glm::dvec3 place;
		double delay; // seconds left
	};

	void loadSounds();
	std::vector<audio::buffer_handle> const &recordings(Sound Kind) const;
	void letOff();
	void hear(Echo const &Heard);

	scene::basic_region const *m_region{nullptr}; // the shells are in
	std::vector<Shell> m_shells;
	std::vector<Site> m_sites;
	std::vector<Echo> m_echoes;
	double m_due{1.0}; // the next shell goes when the shells expected since the last one come to it
	bool m_soundsLoaded{false};
	std::array<std::vector<audio::buffer_handle>, static_cast<std::size_t>(Sound::count)> m_recordings;
	std::vector<sound_source> m_voices;
};

FireworksShow &Fireworks();

} // namespace simulation
