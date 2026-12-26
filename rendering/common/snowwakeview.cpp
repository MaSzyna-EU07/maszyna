/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/common/snowwakeview.h"

#include <algorithm>
#include <cmath>

#include <glm/gtc/matrix_transform.hpp>

#include "simulation/simulation.h"
#include "utilities/Globals.h"
#include "utilities/utilities.h"
#include "vehicle/Camera.h"
#include "vehicle/DynObj.h"
#include "vehicle/Train.h"
#include "world/worldgeometry.h"

namespace gfx
{

namespace
{

// the vehicle the camera is inside of, if any: the one of the cab, as the renderers take it for its reflections
TDynamicObject const *occupiedVehicle()
{
	if (FreeFlyModeFlag || (false == Global.render_cab) || (simulation::Train == nullptr))
	{
		return nullptr;
	}
	return simulation::Train->Dynamic();
}

} // namespace

SnowWakeView SnowWakeViewOf(int const Level, double const Fogrange, bool const Allaround)
{
	SnowWakeView result;
	if (Level <= snow_wake::LEVEL_NONE)
	{
		return result;
	}
	// the haze shows as far as the fog volume goes, as far as the fog lets one see and as far as the map has it. the fog: twice
	// its range, where 2% of the light is left and the renderers stop drawing the scenery as well
	auto const sightRange{std::min({static_cast<double>(Global.gfx_fog_range), 2.0 * Fogrange, SnowWakeField::ReachOf(Level)})};
	result.sight.range = sightRange;
	// the map and the fog take the haze in the local axes of the body at the camera on a curved body (SnowWakeField): the world
	// around the camera is turned into them
	auto const &body{world_geometry::current_body()};
	auto const tolocal{world_geometry::local_frame(body, glm::dvec3{Global.pCamera.Pos})};
	// the view of the window as the renderers set it up (the colour pass of the main viewport). one whose frustum isn't the
	// camera's own, or which isn't the only one, takes the haze from all around
	if (auto const plain{(false == Allaround) && (false == DebugCameraFlag) && (false == Global.headtrack_conf.magic_window) && Global.extra_viewports.empty() && (Global.window_size.y > 0)}; plain)
	{
		glm::dmat4 view{1.0};
		Global.pCamera.SetMatrix(view);
		view = glm::dmat4{glm::inverse(Global.viewport_rotate)} * view;
		auto const tanheight{std::tan(0.5 * glm::radians(static_cast<double>(Global.FieldOfView) / std::max(static_cast<double>(Global.ZoomFactor), 0.01)))};
		auto const aspect{static_cast<double>(Global.window_size.x) / Global.window_size.y};
		auto rotation{glm::dmat3{view}};
		if (body.curved())
		{
			rotation *= glm::transpose(tolocal);
		}
		result.sight = SnowWakeField::SightOf(rotation, tanheight * aspect, tanheight, sightRange);
	}
	if (auto const *vehicle{occupiedVehicle()}; vehicle != nullptr)
	{
		auto const &size{vehicle->Dimensions()};
		auto tocamera{glm::translate(glm::dmat4{1.0}, vehicle->GetPosition() - glm::dvec3{Global.pCamera.Pos}) * glm::dmat4{vehicle->mMatrix}};
		if (body.curved())
		{
			tocamera = glm::dmat4{tolocal} * tocamera;
		}
		result.clearBox = SnowWakeField::ClearBoxOf(tocamera, glm::dvec3{size.W, size.H, size.L});
	}
	return result;
}

} // namespace gfx
