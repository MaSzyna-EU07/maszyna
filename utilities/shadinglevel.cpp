#include "stdafx.h"
#include "utilities/Globals.h"

#include <algorithm>
#include <string>
#include <string_view>

// the level of the shading (gfx.shading, global_settings::ShadingLevel)

global_settings::ShadingLevel global_settings::ShadingLevelOf(std::string_view const Value)
{
	if (Value == "medium")
		return ShadingLevel::medium;
	if (Value == "low")
		return ShadingLevel::low;
	if (Value == "simple")
		return ShadingLevel::simple;
	return ShadingLevel::full;
}

std::string global_settings::NameOf(ShadingLevel const Level)
{
	switch (Level)
	{
	case ShadingLevel::medium:
		return "medium";
	case ShadingLevel::low:
		return "low";
	case ShadingLevel::simple:
		return "simple";
	default:
		return "full";
	}
}

namespace
{

// the shadows of the sun at most this far, in maps of at most this size, and none of the models under this many texels
void limitSunShadows(global_settings &Settings, unsigned int const Size, float const Range, float const Smallest)
{
	Settings.shadowtune.map_size = std::min(Settings.shadowtune.map_size, Size);
	Settings.shadowtune.range = std::min(Settings.shadowtune.range, Range);
	Settings.gfx_shadow_smallcasters = std::max(Settings.gfx_shadow_smallcasters, Smallest);
}

// at most this many samples of a pixel, as a power of 2; the other ways of the anti-aliasing stay
void limitSamples(global_settings &Settings, int const Power)
{
	Settings.iMultisampling = std::min(Settings.iMultisampling, Power);
	if ((Settings.iMultisampling == 0) && (Settings.gfx_antialiasing == global_settings::antialiasing_mode::msaa))
		Settings.gfx_antialiasing = global_settings::antialiasing_mode::off;
}

} // namespace

void global_settings::LimitToShading()
{
	if (gfxShading == ShadingLevel::full)
		return;
	// everything which has the depth of the whole scene drawn before its colour
	gfx_ssr = 0;
	gfx_raytracing = false;
	gfx_contactshadows = 0;
	gfx_postfx_ao_lighting = false;
	gfx_depthprepass_scene = false;
	// the rest at its cheapest
	gfx_postfx_ao_slices = std::min(gfx_postfx_ao_slices, 1);
	gfx_postfx_ao_steps = std::min(gfx_postfx_ao_steps, 2);
	gfx_skyvisibility = std::min(gfx_skyvisibility, 1);
	gfx_clouds = std::min(gfx_clouds, 1);
	gfx_fog_quality = std::min(gfx_fog_quality, 1);
	gfx_cabprobe = std::min(gfx_cabprobe, 1);
	gfx_lights_shadows = std::min(gfx_lights_shadows, 1);
	limitSamples(*this, 1);
	limitSunShadows(*this, 2048, 150.f, 1.f);
	if (gfxShading == ShadingLevel::medium)
		return;
	gfx_postfx_ao = 0;
	gfx_fog = 0;
	gfx_cabprobe = 0;
	gfx_lights_shadows = 0;
	// the maps of the sky occlusion stay, at their smallest: without them it rains and is too bright under the roofs
	limitSamples(*this, 0);
	limitSunShadows(*this, 1024, 100.f, 2.f);
	// the simpler levels of the models from about 0.7 of the distance, and the scenery to half of its range
	gfx_distance_factor_max = std::min(gfx_distance_factor_max, 0.5f);
	fDistanceFactor = std::min(fDistanceFactor, gfx_distance_factor_max);
	// half of the memory traffic of the image, at a precision the eye doesn't tell from the full one
	if ((gfx_format_color == GL_RGB16F) || (gfx_format_color == GL_RGB32F))
		gfx_format_color = GL_R11F_G11F_B10F;
	gfx_envmap_ggx = false;
	if (gfxShading == ShadingLevel::low)
		return;
	gfx_postfx_motionblur_enabled = false;
	gfx_clouds = 0;
	// the reflections of the surroundings cost the most of what is left; the glass and the paint are duller without them
	gfx_envmap_enabled = false;
	limitSunShadows(*this, 1024, 75.f, 4.f);
}
