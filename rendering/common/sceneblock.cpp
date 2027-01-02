/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/common/sceneblock.h"

#include "rendering/common/cabprobe.h"
#include "rendering/common/screenreflections.h"
#include "rendering/openglcamera.h"
#include "simulation/simulation.h"
#include "simulation/simulationenvironment.h"
#include "utilities/color.h"
#include "utilities/Globals.h"
#include "utilities/Timer.h"
#include "vehicle/DynObj.h"
#include "vehicle/Train.h"
#include "world/trees/treeexport.h"
#include "world/worldgeometry.h"

#include <algorithm>
#include <array>
#include <cmath>

TDynamicObject *gfx::OccupiedVehicle()
{
	return ((false == FreeFlyModeFlag) && Global.render_cab && (simulation::Train != nullptr)) ? simulation::Train->Dynamic() : nullptr;
}

TDynamicObject *gfx::CabProbeVehicle()
{
	auto *vehicle{OccupiedVehicle()};
	if ((vehicle == nullptr) || (false == vehicle->bDisplayCab) || (vehicle->mdKabina == nullptr) || (vehicle->mdKabina == vehicle->mdModel))
	{
		return nullptr;
	}
	return vehicle;
}

void gfx::SetSceneCamera(gl::scene_ubs &Scene, opengl_camera const &Camera)
{
	Scene.inv_view = glm::inverse(glm::mat4{glm::mat3{Camera.modelview()}});
	gl::set_camera_place(Scene, Camera.position());
}

void gfx::SetSceneWind(gl::scene_ubs &Scene)
{
	// the wind of the simulation is in the local axes of the body, the trees sway in the world's
	auto const wind{Global.treegenx_wind ? glm::vec3{world_geometry::from_local(Global.pCamera.Pos, glm::dvec3{simulation::Environment.wind()})} : glm::vec3{0.f}};
	// the time of the simulation (it stands while the game is paused), wrapped where the sway begins anew: after hours of a session a
	// float no longer tells the frames apart, and the leaves would flutter in steps
	Scene.tree_wind = glm::vec4{wind, static_cast<float>(std::fmod(Timer::GetTime(), static_cast<double>(trees::sway_period)))};
	// no velocity of the sway until the colour pass of a view with the temporal anti-aliasing says otherwise (WindHistory)
	Scene.tree_wind_past = Scene.tree_wind;
	Scene.vegetation = glm::vec4{(Global.gfx_grass_light || Global.grassNatural) ? 1.f : 0.f, (Global.treegenxLeafLight && Global.treegenx_translucency) ? 1.f : 0.f, 0.f, 0.f};
	Scene.wind_gust = gl::WindGust(Global.gfxWindGusts, simulation::Environment.GustScroll());
}

void gfx::SetContactShadows(gl::scene_ubs &Scene)
{
	// steps of the ray towards the sun, of the rays towards lamps and headlights, and how many of those a pixel traces
	struct Level
	{
		float sunsteps;
		float lampsteps;
		float lamps;
	};
	static constexpr std::array levels{Level{8.f, 0.f, 0.f}, Level{12.f, 8.f, 2.f}, Level{16.f, 12.f, 4.f}};
	auto const &level{levels[static_cast<std::size_t>(std::clamp(Global.gfx_contactshadows, 1, 3) - 1)]};
	Scene.contact_shadow_params = glm::vec4{Global.gfx_contactshadows_length, Global.gfx_contactshadows_range, level.sunsteps, level.lampsteps};
	Scene.contact_shadow_lamps = glm::vec4{level.lamps, 0.f, 0.f, 0.f};
}

void gfx::SetAmbientOcclusion(gl::scene_ubs &Scene)
{
	Scene.ao_params = glm::vec4{1.f, Global.gfx_postfx_ao_strength, Global.gfx_postfx_ao_cab, 0.f};
}

void gfx::ForgetViewDepth(gl::scene_ubs &Scene)
{
	Scene.contact_shadow_params = glm::vec4{0.f};
	Scene.contact_shadow_lamps = glm::vec4{0.f};
	Scene.ao_params = glm::vec4{0.f};
	screen_reflections::clear(Scene);
	cab_probe::clear_scene(Scene);
}

void gfx::SetPlainMaterial(gl::model_ubs &Model, glm::mat4 const &Future, glm::vec4 const &Material)
{
	Model.future = Future;
	Model.param[0] = glm::vec4(1.f);
	Model.param[1] = Material;
	Model.param[2] = glm::vec4(0.f);
	Model.emission = 0.f;
	Model.alpha_mult = 1.f;
	Model.opacity = 0.5f;
}

std::optional<glm::vec4> gfx::CabShadowColour(TDynamicObject const &Vehicle, glm::vec4 const &Shadowcolour, bool const Lamplit)
{
	if ((Vehicle.InteriorLightLevel <= 0.f) || Lamplit)
	{
		return std::nullopt;
	}
	return glm::min(colors::white, Shadowcolour + glm::vec4(Vehicle.InteriorLight * Vehicle.InteriorLightLevel, 1.f));
}

bool gfx::ViewMoves(bool const Vehiclesmoved, glm::vec3 const &Cameramovement)
{
	return Vehiclesmoved || (Cameramovement != glm::vec3{0.f}) || ((Global.pCamera.m_owner != nullptr) && (Global.pCamera.m_owner->get_future_movement() != glm::dvec3{0.0}));
}

glm::mat4 gfx::WorldFuture(glm::mat4 const &View, glm::vec3 const &Cameramovement)
{
	if (auto const *vehicle{Global.pCamera.m_owner}; vehicle != nullptr)
	{
		return glm::translate(View, -glm::vec3(vehicle->get_future_movement())) * glm::inverse(View);
	}
	if (Cameramovement != glm::vec3{0.f})
	{
		return glm::translate(View, -Cameramovement) * glm::inverse(View);
	}
	return glm::mat4{1.f};
}
