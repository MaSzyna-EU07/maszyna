/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/common/celestial.h"

#include "utilities/color.h"
#include "utilities/Globals.h"
#include "world/worldgeometry.h"

#include <algorithm>
#include <cmath>

namespace
{

// the refraction of the air at the height over the horizon in degrees, arc minutes
float refraction(float const Height)
{
	auto const height{std::max(Height, -2.f)};
	return 1.f / std::tan(glm::radians(height + 7.31f / (height + 4.4f)));
}

} // namespace

glm::vec3 gfx::SteppedSunlight(glm::vec3 const &Direction)
{
	auto const step{0.004f};
	return glm::normalize(step * glm::roundEven(Direction * (1.f / step)));
}

glm::vec3 gfx::SunlightInWorld(glm::vec3 const &Direction, glm::dvec3 const &Camera)
{
	auto const &body{world_geometry::current_body()};
	if (false == body.curved())
	{
		return Direction;
	}
	return glm::vec3{glm::transpose(world_geometry::local_frame(body, Camera)) * glm::dvec3{Direction}};
}

float gfx::DiscFlattening(float const Elevation, float const Radius)
{
	auto const radius{glm::degrees(Radius)};
	return std::clamp(1.f - (refraction(Elevation - radius) - refraction(Elevation + radius)) / (2.f * radius * 60.f), 0.5f, 1.f);
}

gfx::CelestialBodies::CelestialBodies(glm::mat4 const &View, bool const Clouds, bool const Mainview)
    : view{View}, zenith{glm::mat3{View} * glm::vec3{0.f, 1.f, 0.f}}, clouds{Clouds}, mainview{Mainview}, overcast{Clouds ? 1.f : std::clamp(1.5f - Global.Overcast, 0.f, 1.f)}
{
	zenith = (glm::length(zenith) > 1e-3f ? glm::normalize(zenith) : glm::vec2{0.f, 1.f});
}

glm::vec3 gfx::CelestialBodies::SunColour(float const Elevation)
{
	auto const dusk{1.0f - std::clamp(std::abs(Elevation), 0.0f, 12.0f) / 12.0f};
	return glm::mix(glm::vec3(1.0f, 242.0f / 255.0f, 231.0f / 255.0f), glm::vec3(235.0f / 255.0f, 140.0f / 255.0f, 36.0f / 255.0f), dusk);
}

void gfx::CelestialBodies::SetSun(SunPlace const &Sun, glm::vec3 const &Colour, glm::vec3 const &Light, gl::model_ubs &Model)
{
	// the true size of the disc, 0.533 degrees across, the quad a little larger for a smooth edge
	float const sunradius{glm::radians(0.2666f)};
	float const quadmargin{1.25f};
	// limb darkening per channel (linear law): the edge of the disc is darker and redder than its centre. the centre is this many
	// times as bright as the disc on average
	glm::vec3 const limbdarkening{0.50f, 0.60f, 0.75f};
	float const limbpeak{1.f / (1.f - 0.75f / 3.f)};
	// the brightest the centre of the disc gets: within the range of the half floats of the image, with the sky added
	float const radiancemax{60000.f};

	glm::vec3 radiance{Colour * overcast};
	if (mainview)
	{
		// radiance of the disc: the illuminance of its sunlight over its solid angle. the shading lights a surface facing the sun with
		// the diffuse colour times SUN_DIFFUSE_SCALE (1.5) and has no 1/pi in its lambert term (light_common.glsl), so its surfaces
		// are pi times as bright as physical ones; the disc is put in the same units. the overcast without the clouds drawn hides the
		// sun, where it only faded the old disc
		auto const solidangle{2.f * glm::pi<float>() * (1.f - std::cos(sunradius))};
		auto const hidden{clouds ? 0.f : glm::smoothstep(0.5f, 1.f, Global.Overcast)};
		auto const physical{Light * (1.5f * glm::pi<float>() / solidangle * Global.gfx_sun_disc)};
		radiance = glm::mix(physical, radiance, hidden);
		auto const peak{std::max({radiance.r, radiance.g, radiance.b}) * limbpeak};
		if (peak > radiancemax)
		{
			radiance *= radiancemax / peak;
		}
	}
	body[0] = glm::vec4{zenith, DiscFlattening(Sun.elevation, sunradius), 1.f / quadmargin};
	body[1] = glm::vec4{0.f};
	body[2] = glm::vec4{limbdarkening, 0.f};
	Model.param[0] = glm::vec4{radiance, 1.f};
	Model.param[1] = glm::vec4(glm::vec3(view * glm::vec4(Sun.direction, 1.0f)), std::tan(sunradius) * quadmargin);
	Model.param[2] = glm::vec4(0.f, 0.f, 0.f, 1.f);
}

void gfx::CelestialBodies::SetMoon(SunPlace const &Sun, MoonPlace const &Moon, bool const Bright, gl::model_ubs &Model)
{
	// the disc of the full moon in the picture of the phases (fx/moon, 3x3): centre and radius in texture units
	glm::vec2 const discposition{0.5f, 0.5f};
	float const discradius{0.1635f};
	float const quadmargin{1.1f};
	// light of the earth on the dark part of the moon, against the light of the sun on the lit part, at the new moon
	float const earthshine{0.005f};
	// extinction of the air per air mass (natural log), red, green and blue
	glm::vec3 const extinction{0.10f, 0.17f, 0.30f};

	glm::vec3 const mooncolour(1.0f, 0.9490196f, 0.9058824f);
	// fade the moon if it's near the sun in the sky, especially during the day
	float visibility = std::max<float>(0.f, static_cast<float>(1.0 - 0.5 * Global.fLuminance - 0.65 * std::max(0.f, glm::dot(Sun.direction, Moon.direction)))) * overcast;
	if (Bright)
	{
		// in the image of the frame the moon is as bright as its surface in the sunlight: about the diffuse colour of the sun
		// (1.0 .. 1.45) times SUN_DIFFUSE_SCALE (1.5, light_common.glsl), taken down by the albedo of the real moon (0.12) against that
		// of the picture (about 0.19). it is laid over the sky, which hides it by day only as much as the real sky does: a pale moon by
		// day, a bright one at night
		visibility = 1.4f * overcast;
	}
	auto const moonview{glm::vec3(view * glm::vec4(Moon.direction, 1.0f))};
	if (Moon.phase == 50)
	{
		// 9th slot of the picture used for easter egg, drawn as it is
		Model.param[0] = glm::vec4(mooncolour, visibility);
		Model.param[1] = glm::vec4(moonview, std::tan(Moon.radius) * (0.1665f / discradius));
		Model.param[2] = glm::vec4(0.66f, 1.0f - 0.667f, 0.333f, 0.f);
		return;
	}
	// the air dims and reddens the moon low over the horizon (air mass after Kasten and Young 1989), against its colour high in the sky
	auto const zenithangle{90.f - std::max(Moon.elevation, -1.f)};
	auto const airmass{1.f / (std::cos(glm::radians(zenithangle)) + 0.50572f * std::pow(std::max(96.07995f - zenithangle, 0.1f), -1.6364f))};
	auto const transmittance{glm::exp(-extinction * (airmass - 1.f))};
	// the dark part of the moon hides the stars behind it. the sky behind it isn't hidden in the twilight (its light is scattered in
	// front of the moon), so this waits until the sky is dark
	auto const night{1.f - glm::smoothstep(-15.f, -9.f, Sun.elevation)};
	// the moon is lit from the direction of the sun, which shapes its phase; the earth, full at the new moon, lights its dark part a
	// little
	auto const earthphase{0.5f * (1.f - std::cos(glm::radians(Moon.phaseangle)))};
	body[0] = glm::vec4{zenith, DiscFlattening(Moon.elevation, Moon.radius), 1.f / quadmargin};
	body[1] = glm::vec4{glm::normalize(glm::mat3{view} * Sun.direction), earthshine * earthphase};
	body[2] = glm::vec4{0.f};
	Model.param[0] = glm::vec4(mooncolour * transmittance * (visibility * Global.gfx_moon_disc), night * overcast);
	Model.param[1] = glm::vec4(moonview, std::tan(Moon.radius) * quadmargin);
	Model.param[2] = glm::vec4(discposition, discradius, 2.f);
}

glm::vec4 gfx::ShadowColour(SunPlace const &Sun, MoonPlace const &Moon, bool const Cloudshadows)
{
	auto colour{glm::mix(glm::vec4{colors::shadow}, glm::vec4{colors::white}, std::clamp(-Sun.elevation, 0.f, 6.f) / 6.f)};
	if ((Sun.elevation < -18.f) && (Moon.elevation > 0.f))
	{
		// turn on moon shadows after astronomical twilight, if the moon is actually up. they come in with the moonlight
		// (simulation/simulationenvironment.cpp) and are as deep as it is strong: full from the gibbous moon, faint from a crescent
		auto const moonshadow{std::clamp(4.f * Moon.brightness * Global.gfx_moonlight, 0.f, 1.f) * std::clamp((-18.f - Sun.elevation) / 2.f, 0.f, 1.f) * std::clamp(Moon.elevation / 5.f, 0.f, 1.f)};
		colour = glm::mix(glm::vec4{colors::white}, glm::vec4{colors::shadow}, moonshadow);
	}
	// soften shadows depending on sky overcast factor
	if (false == Cloudshadows)
	{
		colour = glm::min(colors::white, colour + ((colors::white - colors::shadow) * Global.Overcast));
	}
	return colour;
}
