/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// physics.roadsimple: the light model of a road vehicle the AI drives with nobody in it (physics/roadmotion.h)

#include "stdafx.h"
#include "physics/vehicle.h"

#include <cmath>
#include <numbers>

void physics::Vehicle::SetRoadSimple(bool const Active)
{
	if (roadSimple.active == Active)
	{
		return;
	}
	roadSimple.active = Active;
	roadSimple.acceleration = 0.0;
	if (Active)
	{
		// the mass with the load it has now; the load doesn't change while it goes on the road
		roadSimple.limits = road_motion::LimitsOf(totalMass, vmax);
	}
	// back to the forces, the vehicle goes on from the speed and the acceleration the light model left it with. its engine, brakes
	// and circuits are as they were when it went over to the light model, with the controllers where its driver put them since:
	// the power at zero (TController::increase_tractive_force()), and the brakes as the driver keeps them
}

void physics::Vehicle::SetRoadDemand(road_motion::Demand const &Demand, int const Way)
{
	roadSimple.demand = Demand;
	auto const forwards{Way > 0 ? 1 : 0};
	roadSimple.way = Way < 0 ? -1 : forwards;
}

// the sign of the way along the axis of the vehicle its driver goes; with none asked, the way it goes, if it does
int physics::Vehicle::roadSimpleWay() const
{
	if (roadSimple.way != 0)
	{
		return roadSimple.way;
	}
	return travelSpeed < 0.0 ? -1 : 1;
}

// [m/s²] what the slope, the resistance of the rolling, the air and the snow, and the wind give the vehicle along its way: the forces
// ComputeTotalForce() adds to those of the engine and the brakes, from the constants of ComputeConstans()
double physics::Vehicle::roadSimpleOutside(int const Way) const
{
	if (totalMass <= 0.0)
	{
		return 0.0;
	}
	auto force{TotalMassxg * RunningShape.dHtrack + WeatherDragForce()};
	if (travelSpeed * Way > 0.01)
	{
		force -= Way * (FrictionForce() + SnowForce());
	}
	return force * Way / totalMass;
}

// in place of ComputeTotalForce(): the acceleration of the step, from what the driver asks for, the slope and the resistance. the
// forces are what it gives, for whatever reads them; none between this vehicle and others, as it goes alone
// (TDynamicObject::roadSimpleEligible())
void physics::Vehicle::roadSimpleForces(double const dt)
{
	Vel = std::abs(travelSpeed) * 3.6;
	LastSwitchingTime += dt;
	auto const way{roadSimpleWay()};
	auto const outside{roadSimpleOutside(way)};
	roadSimple.acceleration = road_motion::Acceleration(travelSpeed * way, roadSimple.demand, roadSimple.limits, dt, outside) * way;
	FStand = 0.0;
	FTrain = roadSimple.acceleration * totalMass;
	FTotal = FTrain;
	for (auto const end : VehicleEnds)
	{
		auto &coupler{Couplers[end]};
		coupler.hit_handled = false;
		coupler.hit_force = 0.0;
		coupler.hit_duration = 0.0;
		coupler.since_crush += dt;
		coupler.closing = 0.0;
		coupler.CForce = 0.0;
		coupler.contact.reset();
	}
}

// in place of ComputeMovement() and FastComputeMovement(): the speed changed by the acceleration of roadSimpleForces(), the
// distance, and of what compute_movement_() does what a road vehicle going alone needs: the commands, the doors and the lights
// of its compartments
double physics::Vehicle::roadSimpleMovement(double const dt, TLocation const &NewLoc)
{
	location = NewLoc;
	if (dL == 0)
	{
		auto const before{travelSpeed};
		auto const way{roadSimpleWay()};
		// the acceleration takes it to a stand at the most, not back (road_motion::Acceleration())
		travelSpeed = way * std::max((before + roadSimple.acceleration * dt) * way, 0.0);
		accS = roadSimple.acceleration;
		accSVBased = accS;
		// as in ComputeMovement(), the bank of the road in
		accN = (std::abs(RunningShape.R) > 0.01 ? travelSpeed * travelSpeed / RunningShape.R : 0.0) + g * RunningShape.dHrail / TrackW;
		accVert = 0.0;
		dL = (before + travelSpeed) * 0.5 * dt;
		derailmentDistance = 0.0;
	}
	Vel = std::abs(travelSpeed) * 3.6;
	nrotValue = travelSpeed / std::numbers::pi / wheelDiameter;

	auto const d{(EngineType == TEngineType::WheelsDriven ? dL * CabActive : dL)};
	distCounter += std::abs(dL) / 1000.0;
	Odometer.run(dL);
	dL = 0;

	if (loadStatus > 0)
	{
		LastLoadChangeTime += dt;
	}
	RunInternalCommand();
	update_doors(dt);
	LightsCheck(dt);
	return d;
}
