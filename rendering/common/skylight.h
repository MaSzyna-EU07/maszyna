/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the light of the sky the renderers share (the part which isn't the work of the gpu, taken out of opengl46_sky for the vulkan
// renderer):
// - the directional part of the ambient light, as spherical harmonics (gl::sky_data), worked out from the colours of the sky
//   dome or from the physical atmosphere
// - the parameters of the physical atmosphere (gl::atmosphere_ubs) and when its look-up tables are to be made again
// - what the result of the atmosphere read back from the gpu (gl::atmosphere_result) makes of the sunlight, the ambient light
//   and the fog colour of the frame, the white balance, the share of the atmosphere in the sky and the colour of the sun disc
// switched by Global.gfx_ambient_sh and gfx_atmosphere; off, the light the simulation set is left as it is

#pragma once

#include <algorithm>
#include <array>
#include <optional>

#include "gl/ubo.h"
#include "rendering/light.h"

class CSkyDome;

namespace gfx
{

class sky_light
{
  public:
	// the parameters of the atmosphere valid from the start, the tables stay black until they are first made
	sky_light();

	// the first part of the update of a frame: the overcast of the frame, no atmosphere yet
	void begin_update();
	// the inputs of the look-up tables of the atmosphere for the frame (Sundirection normalized): true when the tables are to be
	// made now, Medium when the transmittance and multiple scattering ones are too (the sky-view one and the ambient light follow
	// the sun). the parameters are set up for them, and the tables are taken as made
	bool atmosphere_changed(glm::vec3 const &Sundirection, bool &Medium);
	// a result of the atmosphere read back from the gpu
	void set_result(gl::atmosphere_result const &Result)
	{
		m_result = Result;
	}
	// the rest of the update: replaces the colours of Sunlight (diffuse, ambient) and Fogcolor, which come in as the simulation
	// set them, with the light of the sky, and works out the directional part of the ambient light. Sundirection and Sunangle
	// (degrees) are those of the sun, also when the moon is the key light
	void end_update(basic_light &Sunlight, glm::vec3 &Fogcolor, CSkyDome const &Skydome, glm::vec3 const &Sundirection, float const Sunangle);

	gl::atmosphere_ubs const &atmosphere() const
	{
		return m_atmosphere;
	}
	// the directional part of the ambient light for the shading
	gl::sky_data const &sky_data() const
	{
		return m_sky_data;
	}
	// share of the atmosphere in the drawn sky of the frame: 1 once the atmosphere has a result, 0 when the old sky is drawn
	float atmosphere_weight() const
	{
		return m_sky.weight;
	}
	bool has_result() const
	{
		return m_result.has_value();
	}
	glm::vec3 const &white_balance() const
	{
		return m_white_balance;
	}
	// the brightness of the sky-view table as drawn (its radiance is exposed, see gl::atmosphere_ubs::skyview_exposure)
	float sky_scale() const
	{
		return lut_scale();
	}
	float overcast() const
	{
		return m_cover.overcast;
	}
	// how much the colours of the sky and of the fog are greyed by the overcast, 0..1
	float greyness() const
	{
		return m_cover.greyness;
	}
	// the colour the fog towards the horizon goes to under the clouds (rgb), and how far (a): a fog under a sky covered over is lit
	// by the light under the clouds, about as bright as a white surface there, not like the haze of a clear horizon. a is 0 but
	// under a described weather
	glm::vec4 overcast_fog() const
	{
		return glm::vec4{m_light.ambient * 0.95f, m_cover.fog};
	}
	// the volumetric clouds are drawn over the sky (it doesn't take the overcast look then), and their shadows hold back the
	// sunlight (it isn't dimmed by the overcast then)
	void set_clouds(bool const Clouds, bool const Shadows)
	{
		m_clouds = Clouds;
		m_cloud_shadows = Shadows;
	}
	// the shader parameters of the sky drawn with the atmosphere (sky_atmosphere.frag), param[0] and param[1]
	void sky_params(glm::vec4 &Param0, glm::vec4 &Param1) const;
	// colour of the sun disc, the old one blended with the colour the atmosphere gives it
	glm::vec3 sun_disc_color(glm::vec3 const &Oldcolor) const;
	// controls of the debug window
	void draw_debug_ui() const;

  private:
	// spherical harmonics of order 2, rgb
	using sh_coefficients = std::array<glm::vec3, gl::SKY_SH_COEFFICIENTS>;

	// atmosphere_changed() without the spectral atmosphere
	bool rgb_atmosphere_changed(glm::vec3 const &Sundirection, bool &Medium);
	// the scale from the radiance of the atmosphere to the drawn sky, by the average radiance of the sun's sky (the result,
	// or the estimate until there is one), the moon's and the night's; also the moon's direction and the radiance of its sky
	void update_sky_scale(float const Sunelevation);
	float lut_scale() const
	{
		return m_sky.scale / std::max(m_atmosphere.skyview_exposure, 1e-30f);
	}
	// directional part of the ambient light from the colours of the dome, scaled so its average is Ambient
	sh_coefficients dome_directional(CSkyDome const &Skydome, glm::vec3 const &Ambient, glm::vec3 const &Sunlight, float const Sunheight) const;
	// the same for the light the simulation set, worked out again when its inputs change; all 0 without gfx.ambient.sh
	sh_coefficients domeLight(basic_light const &Sunlight, CSkyDome const &Skydome, glm::vec3 const &Sundirection);
	// the directional part of the light of the atmosphere, scaled as its ambient light, blended into the one of the dome by its share
	void blendAtmosphere(sh_coefficients &Directional, gl::atmosphere_result const &Result, float const Ambientscale) const;

	gl::atmosphere_ubs m_atmosphere{};
	// inputs the tables were last made for: the transmittance and multiple scattering tables depend on the medium only,
	// the sky-view table also on the sun
	std::optional<glm::vec4> m_tables_medium;
	std::optional<glm::vec3> m_tables_sun;
	std::optional<gl::atmosphere_result> m_result;
	gl::sky_data m_sky_data{};

	// what the update made of the frame, for the sky, the sun disc and the debug window
	// share of the atmosphere in the light of the scene (by the height of the sun) and in the drawn sky
	float m_weight{0.f};
	struct drawn_sky
	{
		float weight{0.f};
		// from the radiance of the atmosphere (a sun of illuminance 1) to the drawn sky, and the average of the drawn sky
		float scale{0.f};
		float average{0.f};
		float flat_luminance{0.f};
	};
	drawn_sky m_sky;
	glm::vec3 m_white_balance{1.f};
	// the sky the moon lights: its average radiance in the units of the atmosphere, and the direction of the moon
	float m_moon_radiance{0.f};
	struct air_state
	{
		// the air of the place and the season, for the debug window
		char const *aerosol_name{"rural"};
		float ozone_du{318.f};
		float aerosol_amount{1.f};
	};
	air_state m_air;
	glm::vec3 m_moon_direction{0.f, 1.f, 0.f};
	struct overcast_state
	{
		float overcast{0.f};
		// how much the overcast greys the light of the sky and the fog, 0..1: half of it as always, all of it under a described
		// weather (a low sun doesn't colour the light under a sky covered over); and the share of the light of the sky what falls
		// lets through, 1 but under a described weather
		float greyness{0.f};
		float falling_share{1.f};
		float fog{0.f};
	};
	overcast_state m_cover;
	bool m_clouds{false};
	bool m_cloud_shadows{false};
	struct light_colors
	{
		glm::vec3 sun_disc{1.f};
		glm::vec3 sun{0.f};
		glm::vec3 ambient{0.f};
		glm::vec3 fog{0.f};
	};
	light_colors m_light;

	// cache of the directional ambient light of the dome, remade when its inputs change
	std::optional<std::array<glm::vec4, 3>> m_dome_key;
	sh_coefficients m_dome_sh{};
};

} // namespace gfx
