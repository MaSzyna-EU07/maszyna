#include "stdafx.h"
#include "doctest.h"

// gfx.shading simple (global_settings::LimitToSimpleShading()): what its shaders can't draw is turned off, the rest stays as its keys have it

#include "utilities/Globals.h"

#include <memory>

namespace {

// the settings with everything the simple shading can't draw turned on
std::unique_ptr<global_settings> settings_of(bool const Simple) {
	auto settings{std::make_unique<global_settings>()};
	settings->gfxSimpleShading = Simple;
	settings->gfx_ssr = 3;
	settings->gfx_raytracing = true;
	settings->gfx_contactshadows = 3;
	settings->gfx_postfx_ao_lighting = true;
	settings->gfx_cabprobe = 2;
	settings->gfx_lights_shadows = 2;
	settings->LimitToSimpleShading();
	return settings;
}

} // namespace

TEST_CASE("simple shading: off by default, and then it turns nothing off") {
	CHECK_FALSE(std::make_unique<global_settings>()->gfxSimpleShading);
	auto const settings{settings_of(false)};
	CHECK(settings->gfx_ssr == 3);
	CHECK(settings->gfx_raytracing);
	CHECK(settings->gfx_contactshadows == 3);
	CHECK(settings->gfx_postfx_ao_lighting);
	CHECK(settings->gfx_cabprobe == 2);
	CHECK(settings->gfx_lights_shadows == 2);
}

TEST_CASE("simple shading: turns off the effects its shaders have no code for") {
	auto const settings{settings_of(true)};
	CHECK(settings->gfx_ssr == 0);
	CHECK_FALSE(settings->gfx_raytracing);
	CHECK(settings->gfx_contactshadows == 0);
	CHECK_FALSE(settings->gfx_postfx_ao_lighting);
	CHECK(settings->gfx_cabprobe == 0);
	CHECK(settings->gfx_lights_shadows == 0);
}

TEST_CASE("simple shading: leaves the effects with keys of their own alone") {
	auto const defaults{std::make_unique<global_settings>()};
	auto const settings{settings_of(true)};
	CHECK(settings->gfx_postfx_ao == defaults->gfx_postfx_ao);
	CHECK(settings->gfx_clouds == defaults->gfx_clouds);
	CHECK(settings->gfx_fog == defaults->gfx_fog);
	CHECK(settings->gfx_envmap_enabled == defaults->gfx_envmap_enabled);
	CHECK(settings->gfx_shadowmap_enabled == defaults->gfx_shadowmap_enabled);
	CHECK(settings->shadowtune.range == defaults->shadowtune.range);
	CHECK(settings->iMultisampling == defaults->iMultisampling);
	CHECK(settings->gfx_distance_factor_max == defaults->gfx_distance_factor_max);
}
