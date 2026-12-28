/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/animals.h"
#include <cmath>
#include <numbers>
#include <string>
#include "utilities/globalsession.h"
#include "utilities/Timer.h"
#include "model/AnimModel.h"
#include "model/MdlMngr.h"
#include "scene/scene.h"
#include "simulation/simulation.h"
#include "simulation/simulationenvironment.h"
#include "rendering/renderer.h"
#include "vehicle/DynObj.h"
#include "physics/vehicle.h"

namespace
{

// the sun this far below the horizon is the night, degrees; a rain heavier than this (the overcast past 1) keeps the birds in
constexpr double Night{-4.0};
constexpr double Heavyrain{1.5};

// the material of the model and its textures made now, kept when far away
void makeTextures(std::string const &name)
{
	if (GfxRenderer == nullptr)
	{
		return;
	}
	auto const material{GfxRenderer->Fetch_Material(name, true)};
	if (material == null_handle)
	{
		return;
	}
	for (auto const texture : GfxRenderer->Material(material)->GetAllTextures())
	{
		if (texture != null_handle)
		{
			GfxRenderer->Texture(texture).create(true);
		}
	}
}

} // namespace

bool animals::Pool::Fill(Clip const &Animation, int const Index, std::size_t const Count)
{
	auto const name{std::string{Animation.model}};
	// without the model there are none, quietly
	if (TModelsManager::GetModel(name + ".t3d", false, false) == nullptr)
	{
		return false;
	}
	makeTextures(name);
	// the models made now, out of the scenery till a flock takes them
	auto const now{Timer::GetTime()};
	glm::dvec3 const place{Global.pCamera.Pos};
	while (m_models.size() < Count)
	{
		auto *model{MakeModel(Animation, place, VatTurn(glm::dvec3{1.0, 0.0, 0.0}, Animation, Index, 0.0, now), 0.f, true)};
		if (model == nullptr)
		{
			break;
		}
		simulation::Region->erase(model);
		m_models.emplace_back(model);
	}
	return true;
}

TAnimModel *animals::Pool::Take()
{
	if (m_models.empty())
	{
		return nullptr;
	}
	auto *model{m_models.back()};
	m_models.pop_back();
	return model;
}

void animals::Pool::Give(TAnimModel *Model)
{
	if ((Model != nullptr) && (simulation::Region != nullptr))
	{
		// out of the scenery, kept for the next flock
		simulation::Region->erase(Model);
		m_models.emplace_back(Model);
	}
}

bool animals::FlyingWeather()
{
	if (simulation::Environment.sun().getAngle() < Night)
	{
		return false;
	}
	return (Global.Weather != "rain:") || (Global.Overcast <= Heavyrain);
}

glm::dvec3 animals::LeftOf(glm::dvec3 const &Heading)
{
	return {Heading.z, 0.0, -Heading.x};
}

glm::dvec3 animals::Turned(glm::dvec3 const &Vector, double const Angle)
{
	auto const angle{Angle * std::numbers::pi / 180.0};
	auto const c{std::cos(angle)};
	auto const s{std::sin(angle)};
	return {Vector.x * c - Vector.z * s, 0.0, Vector.x * s + Vector.z * c};
}

animals::TrainFront animals::FrontOf(TDynamicObject const &Vehicle)
{
	auto const *mover{Vehicle.physics};
	auto front{mover->V() > 0.1};
	if (std::abs(mover->V()) <= 0.1)
	{
		front = (mover->CabOccupied() >= 0);
	}
	auto const &axle{front ? Vehicle.Axle0 : Vehicle.Axle1};
	return {axle.GetTrack(), axle.GetTranslation(), front ? axle.GetDirection() : -axle.GetDirection()};
}
