/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/common/precipitationcone.h"

#include "simulation/simulation.h"
#include "simulation/simulationenvironment.h"
#include "utilities/Globals.h"
#include "utilities/utilities.h"
#include "vehicle/DynObj.h"
#include "vehicle/Train.h"
#include "world/worldgeometry.h"

#include <algorithm>
#include <cmath>
#include <numbers>

gfx::PrecipitationCone::PrecipitationCone(int const Longitudes)
{
	std::uint16_t index = 0;
	for (auto const radius : {25.f, 10.f, 5.f, 1.f})
	{
		addShell(radius, Longitudes, index);
	}
}

void gfx::PrecipitationCone::addShell(float const Radius, int const Longitudes, std::uint16_t &Index)
{
	auto const heightfactor{10.f}; // height-to-radius factor
	auto const verticaltexturestretchfactor{1.5f}; // crude motion blur
	auto const latitudes{3}; // just a cylinder with end cones
	auto const longitudehalfstep{0.5f * static_cast<float>(2.0 * std::numbers::pi * 1.f / Longitudes)}; // for crude uv correction
	for (int i = 0; i <= latitudes; ++i)
	{
		auto const latitude{static_cast<float>(std::numbers::pi * (-0.5f + (float)(i) / latitudes))};
		auto const z{std::sin(latitude)};
		auto const zr{std::cos(latitude)};
		for (int j = 0; j <= Longitudes; ++j)
		{
			// NOTE: for the first and last row half of the points we create end up unused but, eh
			auto const longitude{static_cast<float>(2.0 * std::numbers::pi * (float)(j) / Longitudes)};
			auto const x{std::cos(longitude)};
			auto const y{std::sin(longitude)};
			// NOTE: cartesian to opengl swap would be: -x, -z, -y
			vertices.emplace_back(glm::vec3(-x * zr, -z * heightfactor, -y * zr) * Radius);
			// the first and last row receive modified u values to deal with limitation of mapping onto triangles
			auto const nearlast{i == latitudes ? longitude - longitudehalfstep : longitude};
			auto const u{i == 0 ? longitude + longitudehalfstep : nearlast};
			uvs.emplace_back(u / (2.0 * std::numbers::pi) * Radius, 1.f - (float)(i) / latitudes * Radius * heightfactor * 0.5f / verticaltexturestretchfactor);
			if ((i != 0) && (j != 0))
			{
				// the end cones are built from one triangle of each quad, the middle rows use both
				addTriangles(Index, Longitudes, i < latitudes, i > 1);
			}
			++Index;
		}
	}
}

void gfx::PrecipitationCone::addTriangles(std::uint16_t const Index, int const Longitudes, bool const Lower, bool const Upper)
{
	if (Lower)
	{
		indices.emplace_back(Index - 1 - (Longitudes + 1));
		indices.emplace_back(Index - 1);
		indices.emplace_back(Index);
	}
	if (Upper)
	{
		indices.emplace_back(Index);
		indices.emplace_back(Index - (Longitudes + 1));
		indices.emplace_back(Index - 1 - (Longitudes + 1));
	}
}

void gfx::TurnPrecipitation(double &Rotation)
{
	// the cone falls along the vertical: on a curved body it is drawn in the local axes of the body at the camera, the vectors of the
	// world taken into them
	if (auto const &body{world_geometry::current_body()}; body.curved())
	{
		::glMultMatrixd(glm::value_ptr(glm::dmat4{glm::transpose(world_geometry::local_frame(body, Global.pCamera.Pos))}));
	}
	// tilt the precipitation cone against the velocity vector for crude motion blur
	// include current wind vector while at it
	if (auto const velocity{world_geometry::to_local(Global.pCamera.Pos, simulation::Environment.precipitation().camera_move() * -1.0) + glm::dvec3{simulation::Environment.wind()} * 0.5}; glm::length2(velocity) > 0.0)
	{
		auto const forward{glm::normalize(velocity)};
		auto const left{glm::cross(forward, {0.0, 1.0, 0.0})};
		auto const rotationangle{std::min(45.0, ((FreeFlyModeFlag || simulation::Train == nullptr) ? 5 * glm::length(velocity) : simulation::Train->Dynamic()->GetVelocity() * 0.2))};
		::glRotated(rotationangle, left.x, 0.0, left.z);
	}
	if ((false == FreeFlyModeFlag) && (simulation::Train != nullptr))
	{
		// counter potential vehicle roll
		auto const roll{0.5 * glm::degrees(simulation::Train->Dynamic()->Roll())};
		if (roll != 0.0)
		{
			auto const forward{world_geometry::to_local(Global.pCamera.Pos, simulation::Train->Dynamic()->VectorFront())};
			::glRotated(roll, forward.x, 0.0, forward.z);
		}
	}
	if (!Global.iPause)
	{
		// oddly enough random streaks produce more natural looking rain than ones the eye can follow
		Rotation = (Global.Weather == "rain:" ? LocalRandom() * 360 : 0.0);
	}
	::glRotated(Rotation, 0.0, 1.0, 0.0);
}
