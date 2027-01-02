/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "physics/components/br285/tractioncontroller.h"

#include <algorithm>
#include <cmath>
#include <iterator>

double physics::br285::PowerChain::ShaftFromWheel(double const wheelPower) const
{
	return std::max(0.0, LinkFromWheel(wheelPower) + auxiliaryPower) / generatorEfficiency + fanPower;
}

double physics::br285::PowerChain::LinkFromWheel(double const wheelPower) const
{
	return wheelPower >= 0.0 ? wheelPower / tractionEfficiency : wheelPower * tractionEfficiency;
}

double physics::br285::PowerChain::WheelFromShaft(double const shaftPower) const
{
	return std::max(0.0, ((shaftPower - fanPower) * generatorEfficiency - auxiliaryPower) * tractionEfficiency);
}

bool physics::br285::LoadLine::IsValid() const
{
	if (points.size() < 2 || points.front().rpm <= 0.0)
	{
		return false;
	}
	return std::ranges::adjacent_find(points, [](Point const &previous, Point const &next) { return next.share <= previous.share || next.rpm <= previous.rpm; }) == points.end();
}

double physics::br285::LoadLine::Revolutions(double const share) const
{
	if (points.empty())
	{
		return 0.0;
	}
	if (share <= points.front().share)
	{
		return points.front().rpm;
	}
	auto const next{std::ranges::find_if(points, [share](Point const &point) { return point.share >= share; })};
	if (next == points.end())
	{
		return points.back().rpm;
	}
	auto const &previous{*std::prev(next)};
	return std::lerp(previous.rpm, next->rpm, (share - previous.share) / (next->share - previous.share));
}

double physics::br285::LoadLine::Share(double const rpm) const
{
	if (points.empty())
	{
		return 0.0;
	}
	if (rpm <= points.front().rpm)
	{
		return points.front().share;
	}
	auto const next{std::ranges::find_if(points, [rpm](Point const &point) { return point.rpm >= rpm; })};
	if (next == points.end())
	{
		return points.back().share;
	}
	auto const &previous{*std::prev(next)};
	return std::lerp(previous.share, next->share, (rpm - previous.rpm) / (next->rpm - previous.rpm));
}

double physics::br285::EngineDerating::Share(double const ambient, double const height) const
{
	if (config.lossPer100m <= 0.0)
	{
		return 1.0;
	}
	auto const fullHeight{config.fullHeight - config.heightForTemperature * std::max(0.0, ambient - config.fullTemperature)};
	return std::clamp(1.0 - config.lossPer100m * std::max(0.0, height - fullHeight) / 100.0, std::min(config.leastShare, 1.0), 1.0);
}

double physics::br285::TractionController::limitPower(Inputs const &in)
{
	if (config.chargeAirLimit > 0.0)
	{
		if (in.chargeAirTemperature > config.chargeAirLimit)
		{
			chargeAirAlarm = true;
		}
		else if (in.chargeAirTemperature < std::min(config.chargeAirReset, config.chargeAirLimit))
		{
			chargeAirAlarm = false;
		}
	}
	if (in.engineLoadOff)
	{
		return 0.0;
	}
	return config.derating.Share(in.ambient, in.heightAboveSea) * (chargeAirAlarm ? config.chargeAirShare : 1.0);
}

double physics::br285::TractionController::Envelope(double const speed, double const power) const
{
	auto const forwards{std::max(speed, 0.0)};
	return std::max(0.0, std::min(config.startingForce + config.forceSlope * forwards, power / std::max(forwards, leastPowerSpeed)));
}

double physics::br285::TractionController::BrakeEnvelope(double const speed) const
{
	auto const rolling{std::abs(speed)};
	auto limit{config.brakeForce};
	if (rolling < config.brakeFullSpeed)
	{
		limit *= rolling / config.brakeFullSpeed;
	}
	if (config.brakePower > 0.0 && rolling > 0.0)
	{
		limit = std::min(limit, config.brakePower / rolling);
	}
	return limit;
}

// Z: resistors which take a share of their power cap the power of the dynamic brake, not its force: under the speed
// at which the envelope needs that power the force is whole. without DynBrakePower the share is of the force
double physics::br285::TractionController::brakeForceAvailable(double const speed, double const resistorShare) const
{
	auto const envelope{BrakeEnvelope(speed)};
	auto const rolling{std::abs(speed)};
	if (config.brakePower <= 0.0 || rolling <= 0.0)
	{
		return envelope * resistorShare;
	}
	return std::min(envelope, resistorShare * config.brakePower / rolling);
}

double physics::br285::TractionController::targetForce(Inputs const &in) const
{
	if (brakeDemand > 0.0)
	{
		// against the motion, whichever way the reverser is set; standing there is no motion to brake, whatever the
		// envelope of the file gives at rest
		if (in.speed == 0.0)
		{
			return 0.0;
		}
		// no more than the bogies whose converters brake can give
		auto const braking{std::min(brakeDemand, BrakeEnvelope(in.speed) * in.bogieShare)};
		return in.speed > 0.0 ? -braking : braking;
	}
	auto const speed{std::max(in.speed, 0.0)};
	// the engine is loaded with what its load line gives at the revolutions it has, and a margin which speeds it up
	// along the line: never with more than it can give at them
	auto const linePower{config.loadLine.Share(in.engineRpm) * in.ratedPower + config.lineMargin};
	// and no more than the share of its rated power it may give now, without the margin when it may give none
	auto const allowed{powerShare > 0.0 ? powerShare * in.ratedPower + config.lineMargin : 0.0};
	auto const shaftAvailable{std::min({in.enginePower, linePower, allowed})};
	auto const wheelAvailable{std::min(config.wheelPower, in.chain.WheelFromShaft(shaftAvailable))};
	// the bogies whose converters drive give their share of the envelope of the power the engine may give, by the
	// share of its rated power and, cold, by its load line at the revolutions it is held to, and no more than it gives
	// now: not their share of what it gives now, which its boost holds down at a part load, so that its load, and with
	// it its boost, may rise to give it
	auto bogiePower{config.wheelPower};
	if (in.bogieShare < 1.0)
	{
		auto steady{allowed};
		if (engineCold)
		{
			steady = std::min(steady, config.loadLine.Share(config.coldRevolutions) * in.ratedPower + config.lineMargin);
		}
		bogiePower = std::min(config.wheelPower, in.chain.WheelFromShaft(steady));
	}
	auto const target{std::min({demand, Envelope(speed, bogiePower) * in.bogieShare, Envelope(speed, wheelAvailable)})};
	if (in.speed < 0.0 && in.generatedLimit >= 0.0)
	{
		// rolling against the reverser the motors give back the power of the force, and no more than the resistors take
		return std::min(target, in.generatedLimit / -in.speed);
	}
	return target;
}

double physics::br285::TractionController::TrainBrakeShare(double const pipePressure) const
{
	auto const range{config.brakePipeHigh - config.brakePipeLow};
	auto const drop{config.brakePipeHigh - pipePressure};
	if (range <= 0.0 || drop <= config.trainBrakeLeastDrop)
	{
		return 0.0;
	}
	return std::min(drop / range, 1.0);
}

// the friction brake gives what the motors leave of the force the train brake asks for. the brake pipe released, the
// distributor valve still has the pressure of the application for the time it lets go in: cylinders the motors kept
// under it stay held, with no force left for them, so that letting the brake go never fills them. they are the
// valve's own again with the next application, or an emergency one
double physics::br285::TractionController::forceLeftToFriction(bool const emergency, bool const motorsAsked) const
{
	if (emergency)
	{
		return -1.0;
	}
	if (trainBrakeDemand > 0.0)
	{
		return motorsAsked && IsBraking() ? std::max(0.0, trainBrakeDemand - std::abs(force)) : -1.0;
	}
	return blendedBrakeForce >= 0.0 ? 0.0 : -1.0;
}

// the vehicle's own protections and the main reservoir at any speed, and with the train brake: its handle set off
// running at any speed, until it is back at running with the controller at 0 (A: E186 D-A-PL 4.3, the traction held
// at B-, const, B+ and SOS, let go at 5 bar by the controller; 9.3.1 the controller at 0), and the brake applied over
// the speed under which the locomotive may pull against it, the handle at running, to start on a gradient (S2 1-68)
bool physics::br285::TractionController::lockTraction(Inputs const &in)
{
	if (config.brakedTractionSpeed >= 0.0)
	{
		if (false == in.brakeHandleRunning)
		{
			handleLocked = true;
		}
		else if (in.effort <= 0.0)
		{
			handleLocked = false;
		}
	}
	if (config.mainAirOff > 0.0)
	{
		if (in.mainAirPressure < config.mainAirOff)
		{
			mainAirLocked = true;
		}
		else if (in.mainAirPressure >= std::max(config.mainAirOn, config.mainAirOff))
		{
			mainAirLocked = false;
		}
	}
	if (in.tractionHeld || mainAirLocked)
	{
		return true;
	}
	if (config.brakedTractionSpeed < 0.0)
	{
		return false;
	}
	return handleLocked || (TrainBrakeShare(in.brakePipePressure) > 0.0 && std::abs(in.speed) > config.brakedTractionSpeed);
}

void physics::br285::TractionController::Update(Inputs const &in)
{
	auto const speed{std::max(in.speed, 0.0)};
	auto const running{in.enginePower > 0.0 && in.ratedPower > 0.0};
	powerShare = limitPower(in);
	// what the dynamic brake can give at the speed: of its power, the share the resistors take as hot as they are
	auto const brakeAvailable{brakeForceAvailable(in.speed, std::clamp(in.resistorShare, 0.0, 1.0))};
	// the train brake: the force of the share of the full application, of which the motors give what they can; in an
	// emergency application their own force beside the whole friction brake
	auto const emergency{in.brakePipePressure < config.emergencyPipePressure};
	auto const fullForce{in.rapidBrakeSetting ? config.trainBrakeForceRapid : config.trainBrakeForce};
	trainBrakeDemand = emergency ? 0.0 : TrainBrakeShare(in.brakePipePressure) * fullForce;
	auto const asked{emergency ? config.emergencyBrakeForce : trainBrakeDemand};
	tractionLocked = lockTraction(in);
	// A (the operating manual of the E186 D-A-PL, table 3-11 and 4.3): the button on the head of the brake handle
	// turns the precedence of the dynamic brake off, the controller at 0, and a press again turns it on. a unit driven
	// from another one has what is set there (Z), so the units never differ
	if (in.deskPrecedenceOff.has_value())
	{
		edPriorityOff = *in.deskPrecedenceOff;
	}
	else if (in.edPriorityButton && false == edPriorityButton)
	{
		edPriorityOff = false == edPriorityOff && in.effort == 0.0;
	}
	edPriorityButton = in.edPriorityButton;
	// up to the speed of the interlock the locomotive may pull against the train brake, to start on a gradient: the
	// motors then leave it to the friction brake
	auto const startingAgainstBrake{config.brakedTractionSpeed >= 0.0 && in.effort > 0.0 && false == tractionLocked && std::abs(in.speed) <= config.brakedTractionSpeed};
	// of the train brake the motors take what the bogies whose converters brake can give, the friction brake the rest
	auto const byTrainBrake{in.driveReady && false == startingAgainstBrake && false == edPriorityOff ? std::min(asked, brakeAvailable * in.bogieShare) : 0.0};
	// Z: the button on the head of the controller, which the TRAXX needs pressed to go from 0 into traction and to raise
	// the force (the operating manual of the E186 D-A-PL, table 3-10, 4.1.1), is taken as always pressed: the game has no
	// control for it, and the effort is taken as the controller sets it.
	// no tractive force against the motors braking by the train brake, nor with an interlock holding it off; the
	// motors hot, the share of the envelope they may give
	demand = in.effort > 0.0 && byTrainBrake <= 0.0 && false == tractionLocked ? in.effort * Envelope(speed, config.wheelPower) * in.forceLimit : 0.0;
	// the effort under 0 is the share of what the dynamic brake can give at the speed; the greater of it and of what
	// the train brake asks of the motors holds
	brakeDemand = std::max(in.effort < 0.0 ? -in.effort * brakeAvailable : 0.0, byTrainBrake);
	if (running)
	{
		if (force * in.speed > 0.0 && (brakeDemand > 0.0 || force < 0.0))
		{
			// the force left of the step before would drive: the brake is asked for with the wheels now turning the way
			// of the force, or the force is against the reverser with the wheels turning against it too (the reverser
			// or the motion turned round). converters which brake don't drive, so there is none at once
			force = 0.0;
		}
		auto const step{config.forceRate * in.dt};
		force += std::clamp(targetForce(in) - force, -step, step);
	}
	else
	{
		// no DC link without the generator turning, and no control of the converters to brake by
		force = 0.0;
	}
	wheelPower = force * in.speed;
	blendedBrakeForce = forceLeftToFriction(emergency, byTrainBrake > 0.0);
	// the revolutions by the power the engine is asked for: that of the force there is, and ahead of it that of the
	// force asked for
	shaftDemand = in.chain.ShaftFromWheel(wheelPower);
	if (demand > 0.0)
	{
		shaftDemand = std::max(shaftDemand, in.chain.ShaftFromWheel(std::min(config.wheelPower, demand * speed + config.anticipation)));
	}
	// on the load line no further than the share of the rated power the engine may give
	auto const share{in.ratedPower > 0.0 ? std::clamp(shaftDemand / in.ratedPower, 0.0, powerShare) : 0.0};
	targetRevolutions = config.loadLine.Revolutions(share);
	// a cold engine is held to its revolutions, and so to the power its load line gives at them
	engineCold = config.coldRevolutions > 0.0 && in.engineWaterTemperature < config.coldWaterTemperature;
	if (engineCold)
	{
		targetRevolutions = std::min(targetRevolutions, config.coldRevolutions);
	}
}

void physics::br285::TractionController::SwitchBogiesOff(double const kept)
{
	auto const share{std::clamp(kept, 0.0, 1.0)};
	force *= share;
	wheelPower *= share;
	if (blendedBrakeForce >= 0.0 && trainBrakeDemand > 0.0)
	{
		blendedBrakeForce = std::max(0.0, trainBrakeDemand - std::abs(force));
	}
}

void physics::br285::TractionController::Restore(State const &saved)
{
	force = saved.force;
	targetRevolutions = saved.targetRevolutions;
	blendedBrakeForce = saved.blendedBrakeForce;
	mainAirLocked = saved.mainAirLocked;
	handleLocked = saved.handleLocked;
	edPriorityOff = saved.edPriorityOff;
	edPriorityButton = saved.edPriorityButton;
	chargeAirAlarm = saved.chargeAirAlarm;
	engineCold = saved.engineCold;
	powerShare = saved.powerShare;
}
