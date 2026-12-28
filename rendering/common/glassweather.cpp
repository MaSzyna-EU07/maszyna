/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/common/glassweather.h"

#include "rendering/common/sceneblock.h"
#include "rendering/common/windscreenwater.h"
#include "simulation/simulation.h"
#include "simulation/simulationenvironment.h"
#include "utilities/Globals.h"
#include "utilities/Timer.h"
#include "vehicle/DynObj.h"
#include "vehicle/Train.h"
#include "world/worldgeometry.h"

namespace gfx
{

void GlassWeather::Update(gl::scene_ubs &Scene, windscreen_water &Water, bool const Cellsvalid)
{
	auto const intensity = static_cast<float>(glm::saturate(Global.Overcast - 1.));
	Scene.rain_params.x = intensity; // % amount of droplets
	Scene.rain_params.y = static_cast<float>(glm::mix(15., 1., intensity)); // Regeneration time
	Scene.rain_params.z = (Global.Weather == "snow:" ? 1.f : 0.f); // flakes on the glass in place of the drops
	Scene.rain_params.w = Global.AirTemperature; // how fast the flakes melt
	{
		// the air the drops on the glass are blown with: the wind as the particles drift with it, less the velocity of the
		// vehicle (V is along the front of the vehicle)
		glm::dvec3 air{world_geometry::from_local(Global.pCamera.Pos, glm::dvec3{simulation::Environment.wind()} * 0.5)};
		if (TDynamicObject const *owner = Global.pCamera.m_owner)
		{
			air -= owner->VectorFront() * owner->Speed();
		}
		Scene.rain_wind = glm::vec4{glm::vec3{air}, 0.f};
	}
	// the wipers of the vehicle the camera is in, or of the train driven when the camera is outside it: the moments the blades
	// were at the ends of their sweep (the drops on the glass come back from then) are kept while the camera is away, so the glass
	// looks as the blades left it when it's back in the cab. they're forgotten only for another vehicle. the views from outside
	// (freefly, the views of the consist) put the camera at any vehicle of the train, one with an active cab of its own too: they
	// follow the train driven, so going round them doesn't wipe the insects and the memory of the blades
	TDynamicObject const *owner = FreeFlyModeFlag ? nullptr : Global.pCamera.m_owner;
	if ((owner == nullptr) || (owner->ActiveCab() == 0))
	{
		owner = (simulation::Train != nullptr) ? simulation::Train->Dynamic() : nullptr;
	}
	if (owner != vehicle)
	{
		vehicle = owner;
		insects.Forget(Scene);
	}
	// the glass meets the insects and the rain once a frame, not once a view (the views of a frame have its time)
	auto const step{(Scene.time != time) ? Timer::GetDeltaTime() : 0.0};
	time = Scene.time;
	auto const speed{(owner != nullptr) ? owner->Speed() : 0.0};
	// the insects the vehicle meets (mat_bugs_windscreen): none below 20 km/h, above it the more the faster, counted in seconds of
	// driving at 100 km/h. none in winter, and the rain or the snow washes them off: once it stops (and out of winter) the glass
	// gets them anew from none, and what the blades left of them before is forgotten
	auto const theyfly{(Global.Season != "winter:") && (Global.Weather != "rain:") && (Global.Weather != "snow:")};
	insects.Frame(Scene, theyfly, speed, (owner != nullptr) ? owner->VectorFront() : glm::dvec3{0.0}, step);
	rain.Fall(step, intensity, speed, Global.Weather == "rain:");
	Scene.rain_state = glm::vec4{static_cast<float>(rain.Met()), static_cast<float>(rain.Wet()), static_cast<float>(GlassRain::fillRate), Cellsvalid ? 1.f : 0.f};
	// the masks of the wipers of the glasses of the cab of the train from the rubbers of the blades, seen from the place of the
	// driver (worked out again when the driver moves in the cab)
	if (masks.Update(OccupiedVehicle()))
	{
		// the water of the glasses bakes the masks the materials read now
		Water.masks_changed();
	}
	if (owner != nullptr)
	{
		// the blades for the glasses: the rain where they went, their places, the moments they left their ends
		// the blades seen from the cab the crew is in, or the activated one when nobody is in the vehicle (as the insects take it)
		auto const maskcab{GlassInsects::Cab(owner->ActiveCab(), owner->OccupiedCab())};
		insects.Blades(Scene, owner->dWiperPos, owner->wiperDirection, maskcab, owner->WiperMaskChannels(maskcab != 0 ? maskcab : 1), static_cast<float>(rain.Met()));
	}
	else
	{
		Scene.wiper_pos = glm::vec4{0.};
	}
}

} // namespace gfx
