/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "environment/moon.h"
#include "environment/sun.h"
#include "gl/ubo.h"

#include <glm/glm.hpp>

#include <array>

// the sun and the moon on the sky, and what they make of the shadows (celestial.frag), for both renderers
namespace gfx
{

// where the sun is: its direction in the local axes of the body, its height over the horizon in degrees
struct SunPlace
{
	glm::vec3 direction{0.f};
	float elevation{0.f};
};
struct MoonPlace
{
	glm::vec3 direction{0.f};
	float elevation{0.f};
	float radius{0.f};     // of its disc, radians
	float phase{0.f};      // cMoon::getPhase()
	float phaseangle{0.f}; // cMoon::getPhaseAngle()
	float brightness{0.f}; // cMoon::getBrightness()
};

inline SunPlace PlaceOf(cSun const &Sun)
{
	return {.direction = Sun.getDirection(), .elevation = Sun.getAngle()};
}
inline MoonPlace PlaceOf(cMoon const &Moon)
{
	return {.direction = Moon.getDirection(), .elevation = Moon.getAngle(), .radius = Moon.getAngularRadius(), .phase = Moon.getPhase(), .phaseangle = Moon.getPhaseAngle(), .brightness = Moon.getBrightness()};
}

// the direction of the sun in steps, for the shadows not to crawl with it
glm::vec3 SteppedSunlight(glm::vec3 const &Direction);
// the sky and the weather take the sun in the local axes of the body at the camera; its light shades the world, whose axes those are
// only on the plane: on a curved body the direction is turned to the world
glm::vec3 SunlightInWorld(glm::vec3 const &Direction, glm::dvec3 const &Camera);

// height over width of a disc of Radius (radians) at the elevation (degrees): low over the horizon it's flattened by the refraction,
// its lower edge lifted more than the upper one (refraction after Bennett, for the apparent elevation)
float DiscFlattening(float Elevation, float Radius);

// the quads of the sun and the moon, which lie in the plane of the view
class CelestialBodies
{
  public:
	// View: the view of the sky, in the local axes of the body at the camera; Clouds: the volumetric clouds are drawn, which hide the
	// bodies with the fog (without them the overcast fades them); Mainview: the view of the frame, which gets the sun as bright as it
	// is, giving the glare of the bloom: the other views (the environment map, mirrors) keep the old dim disc, the reflections of the
	// sun on surfaces come from their shading
	CelestialBodies(glm::mat4 const &View, bool Clouds, bool Mainview);

	// the old colour of the disc of the sun at the elevation, before the sky has its say (sky_light::sun_disc_color())
	static glm::vec3 SunColour(float Elevation);
	// sets the parameters of the model block (param) and body for the sun. Colour: of its disc; Light: its light on the scenery
	void SetSun(SunPlace const &Sun, glm::vec3 const &Colour, glm::vec3 const &Light, gl::model_ubs &Model);
	// and for the moon, after the sun (its photographed disc goes with the body the sun left). Bright: it's as bright as its surface in
	// the sunlight, in the image of the frame
	void SetMoon(SunPlace const &Sun, MoonPlace const &Moon, bool Bright, gl::model_ubs &Model);

	// the uniforms (or the push constants) of celestial.frag
	std::array<glm::vec4, 3> const &Body() const
	{
		return body;
	}

  private:
	std::array<glm::vec4, 3> body{};
	glm::mat4 view;
	glm::vec2 zenith; // the vertical of the sky on the quads
	bool clouds;
	bool mainview;
	float overcast; // how much of the bodies the overcast leaves
};

// the colour of the shadows of the sun, or of the moon. Cloudshadows: the shadows of the clouds hold back the sun where they fall, else
// the overcast softens the shadows
glm::vec4 ShadowColour(SunPlace const &Sun, MoonPlace const &Moon, bool Cloudshadows);

} // namespace gfx
