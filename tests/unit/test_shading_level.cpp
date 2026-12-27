#include "stdafx.h"
#include "doctest.h"

// gfx.shading (global_settings::LimitToShading()): the level brings the effects down to it once the settings are read, and only down

#include "utilities/Globals.h"

#include <memory>
#include <string_view>

namespace {

using enum global_settings::ShadingLevel;

// the settings with the level and the changes of a case, the level put on them
template <typename Change_>
std::unique_ptr<global_settings> limited(std::string_view const Level, Change_ const &Change) {
	auto settings{std::make_unique<global_settings>()};
	settings->gfxShading = global_settings::ShadingLevelOf(Level);
	Change(*settings);
	settings->LimitToShading();
	return settings;
}

std::unique_ptr<global_settings> limited(std::string_view const Level) {
	return limited(Level, [](global_settings const &) {});
}

} // namespace

TEST_CASE("shading level: full without the key, with full and with a value it doesn't know") {
	for (auto const *text : {"", "full", "ultra"}) {
		CAPTURE(text);
		auto const settings{limited(text)};
		auto const defaults{std::make_unique<global_settings>()};
		CHECK(settings->gfxShading == full);
		CHECK(settings->gfx_ssr == defaults->gfx_ssr);
		CHECK(settings->gfx_postfx_ao == defaults->gfx_postfx_ao);
		CHECK(settings->gfx_postfx_ao_lighting == defaults->gfx_postfx_ao_lighting);
		CHECK(settings->gfx_skyvisibility == defaults->gfx_skyvisibility);
		CHECK(settings->gfx_clouds == defaults->gfx_clouds);
		CHECK(settings->gfx_fog == defaults->gfx_fog);
		CHECK(settings->gfx_cabprobe == defaults->gfx_cabprobe);
		CHECK(settings->gfx_lights_shadows == defaults->gfx_lights_shadows);
		CHECK(settings->ShadesScreenEffects());
		CHECK(settings->ShadesSkyOcclusion());
		CHECK(settings->ShadesLampDetail());
	}
}

TEST_CASE("shading level: full keeps the code of an effect which is off, the debug windows turn it on") {
	auto const settings{limited("full", [](global_settings &Settings) {
		Settings.gfx_ssr = 0;
		Settings.gfx_skyvisibility = 0;
		Settings.gfx_cabprobe = 0;
	})};
	CHECK(settings->ShadesScreenEffects());
	CHECK(settings->ShadesSkyOcclusion());
	CHECK(settings->ShadesLampDetail());
}

TEST_CASE("shading level: medium has nothing which draws the depth of the scene first") {
	auto const settings{limited("medium", [](global_settings &Settings) {
		Settings.gfx_ssr = 3;
		Settings.gfx_contactshadows = 3;
		Settings.gfx_raytracing = true;
		Settings.gfx_depthprepass_scene = true;
		Settings.gfx_clouds = 4;
		Settings.gfx_fog_quality = 3;
	})};
	CHECK(settings->gfx_ssr == 0);
	CHECK(settings->gfx_contactshadows == 0);
	CHECK_FALSE(settings->gfx_raytracing);
	CHECK_FALSE(settings->gfx_depthprepass_scene);
	CHECK_FALSE(settings->gfx_postfx_ao_lighting);
	// these stay, at their cheapest
	CHECK(settings->gfx_postfx_ao == 2);
	CHECK(settings->gfx_postfx_ao_slices == 1);
	CHECK(settings->gfx_postfx_ao_steps == 2);
	CHECK(settings->gfx_skyvisibility == 1);
	CHECK(settings->gfx_clouds == 1);
	CHECK(settings->gfx_fog == 1);
	CHECK(settings->gfx_fog_quality == 1);
	CHECK(settings->gfx_cabprobe == 1);
	CHECK(settings->gfx_lights_shadows == 1);
	CHECK_FALSE(settings->ShadesScreenEffects());
	CHECK(settings->ShadesSkyOcclusion());
	CHECK(settings->ShadesLampDetail());
}

TEST_CASE("shading level: low also leaves out the occlusion, the volumes and the shadows of the lamps") {
	auto const settings{limited("low")};
	CHECK(settings->gfx_postfx_ao == 0);
	// the maps which keep the rain and the light of the sky out from under the roofs stay
	CHECK(settings->gfx_skyvisibility == 1);
	CHECK(settings->ShadesSkyOcclusion());
	CHECK(settings->gfx_postfx_motionblur_enabled);
	CHECK_FALSE(settings->ShadesSimply());
	CHECK(settings->gfx_clouds == 1);
	CHECK(settings->gfx_fog == 0);
	CHECK(settings->gfx_cabprobe == 0);
	CHECK(settings->gfx_lights_shadows == 0);
	CHECK_FALSE(settings->ShadesScreenEffects());
	CHECK_FALSE(settings->ShadesLampDetail());
}

TEST_CASE("shading level: what is set lower than the level stays so") {
	auto const settings{limited("medium", [](global_settings &Settings) {
		Settings.gfx_clouds = 0;
		Settings.gfx_postfx_ao = 0;
		Settings.gfx_postfx_ao_steps = 1;
		Settings.gfx_fog = 0;
		Settings.gfx_lights_shadows = 0;
	})};
	CHECK(settings->gfx_clouds == 0);
	CHECK(settings->gfx_postfx_ao == 0);
	CHECK(settings->gfx_fog == 0);
	CHECK(settings->gfx_postfx_ao_steps == 1);
	CHECK(settings->gfx_lights_shadows == 0);
}

TEST_CASE("shading level: the sky occlusion turned off stays off at every level, its code left out") {
	for (auto const *text : {"medium", "low", "simple"}) {
		CAPTURE(text);
		auto const settings{limited(text, [](global_settings &Settings) { Settings.gfx_skyvisibility = 0; })};
		CHECK(settings->gfx_skyvisibility == 0);
		CHECK_FALSE(settings->ShadesSkyOcclusion());
	}
}

TEST_CASE("shading level: simple is low with the shorter light of the surfaces and no motion blur") {
	auto const settings{limited("simple")};
	CHECK(settings->gfx_postfx_ao == 0);
	CHECK(settings->gfx_skyvisibility == 1);
	CHECK(settings->gfx_clouds == 0);
	CHECK(settings->gfx_fog == 0);
	CHECK(settings->gfx_lights_shadows == 0);
	CHECK_FALSE(settings->gfx_postfx_motionblur_enabled);
	CHECK_FALSE(settings->ShadesScreenEffects());
	CHECK_FALSE(settings->ShadesLampDetail());
	CHECK(settings->ShadesSimply());
}

TEST_CASE("shading level: the name written is the value read") {
	for (auto const level : {full, medium, low, simple}) {
		CHECK(global_settings::ShadingLevelOf(global_settings::NameOf(level)) == level);
	}
}

TEST_CASE("shading level: the samples, the shadows of the sun and the distances of the models go down with the level") {
	auto const defaults{limited("full")};
	CHECK(defaults->iMultisampling == 2);
	CHECK(defaults->shadowtune.map_size == 2048);
	CHECK(defaults->shadowtune.range == 250.f);
	CHECK(defaults->gfx_shadow_smallcasters == 0.f);
	CHECK(defaults->BaseDrawRange == 2500.f);
	CHECK(defaults->gfx_distance_factor_max == 3.f);
	CHECK(defaults->gfx_format_color == GL_RGB16F);
	CHECK(defaults->gfx_envmap_ggx);
	CHECK(defaults->gfx_envmap_enabled);
	CHECK(defaults->fDistanceFactor == 1.f);

	auto const middle{limited("medium")};
	CHECK(middle->iMultisampling == 1);
	CHECK(middle->gfx_antialiasing == global_settings::antialiasing_mode::msaa);
	CHECK(middle->shadowtune.map_size == 2048);
	CHECK(middle->shadowtune.range == 150.f);
	CHECK(middle->gfx_shadow_smallcasters == 1.f);
	CHECK(middle->BaseDrawRange == 2500.f);
	CHECK(middle->gfx_distance_factor_max == 3.f);
	CHECK(middle->gfx_format_color == GL_RGB16F);
	CHECK(middle->gfx_envmap_ggx);
	CHECK(middle->gfx_envmap_enabled);
	CHECK(middle->fDistanceFactor == 1.f);

	auto const lower{limited("low")};
	CHECK(lower->iMultisampling == 0);
	CHECK(lower->gfx_antialiasing == global_settings::antialiasing_mode::off);
	CHECK(lower->shadowtune.map_size == 1024);
	CHECK(lower->shadowtune.range == 100.f);
	CHECK(lower->gfx_shadow_smallcasters == 2.f);
	CHECK(lower->BaseDrawRange == 2500.f);
	CHECK(lower->gfx_distance_factor_max == 0.5f);
	CHECK(lower->gfx_format_color == GL_R11F_G11F_B10F);
	CHECK_FALSE(lower->gfx_envmap_ggx);
	CHECK(lower->gfx_envmap_enabled);
	CHECK(lower->fDistanceFactor == 0.5f);

	auto const lowest{limited("simple")};
	CHECK(lowest->iMultisampling == 0);
	CHECK(lowest->shadowtune.range == 75.f);
	CHECK(lowest->gfx_shadow_smallcasters == 4.f);
	CHECK(lowest->BaseDrawRange == 2500.f);
	CHECK(lowest->gfx_distance_factor_max == 0.5f);
	CHECK(lowest->gfx_format_color == GL_R11F_G11F_B10F);
	CHECK_FALSE(lowest->gfx_envmap_ggx);
	CHECK_FALSE(lowest->gfx_envmap_enabled);
	CHECK(lowest->fDistanceFactor == 0.5f);
}

TEST_CASE("shading level: the samples, the shadows and the range set lower stay, and so does the temporal anti-aliasing") {
	auto const settings{limited("simple", [](global_settings &Settings) {
		Settings.gfx_antialiasing = global_settings::antialiasing_mode::taa;
		Settings.iMultisampling = 0;
		Settings.shadowtune.map_size = 512;
		Settings.gfx_shadow_smallcasters = 8.f;
		Settings.BaseDrawRange = 900.f;
		Settings.gfx_distance_factor_max = 0.25f;
		Settings.gfx_format_color = GL_RGB8;
	})};
	CHECK(settings->gfx_antialiasing == global_settings::antialiasing_mode::taa);
	CHECK(settings->shadowtune.map_size == 512);
	CHECK(settings->gfx_shadow_smallcasters == 8.f);
	CHECK(settings->BaseDrawRange == 900.f);
	CHECK(settings->gfx_distance_factor_max == 0.25f);
	CHECK(settings->gfx_format_color == GL_RGB8);
}
