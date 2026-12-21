/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the windscreen wipers: their switches and the strokes of their arms

#include "stdafx.h"
#include "physics/components/wipers.h"

namespace physics
{

void Wipers::Fit(int const count)
{
	if (count > Count())
	{
		arms.resize(count);
	}
}

double const &Wipers::Position(int const wiper) const
{
	static constexpr double parked{0.0};
	return wiper >= 0 && wiper < Count() ? arms[wiper].position : parked;
}

double Wipers::Angle(int const wiper) const
{
	if (wiper >= 0 && wiper < controlCount && config.angles[wiper].has_value())
	{
		return *config.angles[wiper];
	}
	// every other one turned the other way
	return (wiper + 1) % 2 == 0 ? -config.angle : config.angle;
}

void Wipers::SetToDefault()
{
	selector = config.defaultPosition;
	selectors.fill(config.defaultPosition);
	cutOff.fill(false);
}

bool Wipers::StepSelector(int const delta)
{
	auto const position{std::clamp(selector + delta, 0, lastPosition())};
	auto const moved{position != selector};
	selector = position;
	return moved;
}

int Wipers::SwitchOf(int const wiper) const
{
	if (wiper < 0)
	{
		return -1;
	}
	switch (config.control)
	{
	case WiperControl::single:
		return wiper < controlCount ? wiper : -1;
	case WiperControl::groups:
		return wiper < static_cast<int>(config.groups.size()) && config.groups[wiper] >= 0 && config.groups[wiper] < controlCount ? config.groups[wiper] : -1;
	default:
		return -1;
	}
}

int Wipers::ReducerOf(int const wiper) const
{
	if (config.control == WiperControl::groups)
	{
		return SwitchOf(wiper);
	}
	return wiper >= 0 && wiper < controlCount ? wiper : -1;
}

int const &Wipers::SelectorPosition(int const control) const
{
	return HasOwnSwitch(control) ? selectors[control] : selector;
}

bool Wipers::StepSelector(int const control, int const delta)
{
	if (false == HasOwnSwitch(control))
	{
		return StepSelector(delta);
	}
	auto const position{std::clamp(selectors[control] + delta, 0, lastPosition())};
	auto const moved{position != selectors[control]};
	selectors[control] = position;
	return moved;
}

void Wipers::RestoreSnapshot(Snapshot const &state)
{
	selector = state.selector;
	selectors = state.selectors;
	cutOff = state.cutOff;
	for (auto wiper{0}; wiper < controlCount; ++wiper)
	{
		SetReducer(wiper, state.reducerSettings[wiper]);
	}
}

// the knob spans the pressures the drive works at: closed it shuts the air off, opened a little it gives the least pressure
// that moves the wiper (its slowest stroke), fully open the full outlet; so the whole turn of the knob sets the speed
double Wipers::DrivePressure(int const wiper, double const mainReservoirPressure) const
{
	if (false == HasReducer())
	{
		return mainReservoirPressure;
	}
	auto const setting{ReducerSetting(ReducerOf(wiper))};
	if (setting <= 0.0)
	{
		return 0.0;
	}
	auto const lowest{std::min(stallPressure(), config.reducerMaxPressure)};
	return std::min(lowest + setting * (config.reducerMaxPressure - lowest), mainReservoirPressure);
}

// the least pressure that moves a pneumatic wiper with a reducer: a tenth of the range from MinPress to the full outlet
double Wipers::stallPressure() const
{
	return config.minPressure + (config.reducerMaxPressure - config.minPressure) / slowestStroke;
}

// the air moves the piston of the drive against its friction and the drag of the blade on the glass, so the wiper goes the
// faster the more the pressure is over MinPress (what it takes to move at all): the stroke of the row at the full outlet of
// the reducer, twice as long at half the pressure over MinPress, and so on. under a tenth of that range the wiper stands
// still, as an air wiper stalls when the air is too low
double Wipers::StrokeSlowdown(double const pressure) const
{
	auto const over{pressure - config.minPressure};
	if (over <= 0.0)
	{
		return 0.0;
	}
	if (false == HasReducer())
	{
		return 1.0;
	}
	auto const range{config.reducerMaxPressure - config.minPressure};
	// (the knob opened a little gives just this pressure, whatever the rounding)
	if (over * slowestStroke < range * (1.0 - 1e-9))
	{
		return 0.0;
	}
	return std::max(range / over, 1.0);
}

bool Wipers::isActive(int const wiper, WiperSupply const &supply, double const slowdown) const
{
	if (wiper < controlCount && cutOff[wiper])
	{
		return false;
	}
	auto const power{config.drive == WiperDrive::pneumatic ? slowdown > 0.0 : supply.batteryOn};
	if (auto const control{SwitchOf(wiper)}; control >= 0)
	{
		return config.schemes[selectors[control]].mask != 0 && power;
	}
	// the common switch works from the active cab, which counts the wipers from its end
	auto const mask{config.schemes[selector].mask};
	if (supply.cabActive == 1)
	{
		return (mask & 1 << wiper) != 0 && power;
	}
	if (supply.cabActive == -1)
	{
		return (mask & 1 << (Count() - 1 - wiper)) != 0 && power;
	}
	return false;
}

// a stroke on the drive: out after the interval in the park position, back after the wait at the far end
WiperMotion Wipers::stepDriven(Arm &arm, int const wiper, bool const active, double const dt, double const slowdown) const
{
	auto const pneumatic{config.drive == WiperDrive::pneumatic};
	// an electric wiper finishes a stroke by the position it started it in, the air follows the switch at once
	auto scheme{config.schemes[pneumatic ? currentPosition(wiper) : arm.workingPosition]};
	if (pneumatic && slowdown > 1.0)
	{
		scheme.strokeTime *= slowdown;
	}
	WiperMotion motion;
	arm.outTimer += dt;
	arm.parkTimer += dt;
	if (false == active && arm.position <= 0.0)
	{
		return motion;
	}
	if (false == active)
	{
		// an electric wiper switched off goes back to the park position
		arm.position = std::max(0.0, arm.position - 1.0 / scheme.strokeTime * dt);
		return motion;
	}
	if (arm.position < 1.0 && false == arm.returning && arm.parkTimer > scheme.interval)
	{
		motion.strokeOut = true;
		arm.position = std::min(1.0, arm.position + 1.0 / scheme.strokeTime * dt);
	}
	if (arm.position > 0.0 && arm.returning && arm.outTimer > scheme.outBackDelay)
	{
		motion.strokeBack = true;
		arm.position = std::max(0.0, arm.position - 1.0 / scheme.strokeTime * dt);
	}
	if (arm.position >= 1.0)
	{
		motion.atEnd = true;
		arm.parkTimer = 0.0;
		arm.returning = true;
	}
	if (arm.position <= 0.0)
	{
		motion.atPark = true;
		arm.outTimer = 0.0;
		arm.returning = false;
		arm.workingPosition = currentPosition(wiper);
	}
	motion.movedByAir = pneumatic && (motion.strokeOut || motion.strokeBack);
	return motion;
}

// a pneumatic wiper moved by the handle on its drive: out to the far end and back, again while the handle is held
void Wipers::stepByHand(Arm &arm, bool const held, double const dt) const
{
	using enum Handle;
	if (arm.handle == none)
	{
		if (false == held)
		{
			return;
		}
		arm.handle = out;
	}
	auto const step{dt / config.manualStrokeTime};
	if (arm.handle == out)
	{
		arm.returning = false;
		arm.position = std::min(1.0, arm.position + step);
		if (arm.position >= 1.0)
		{
			arm.handle = back;
		}
		return;
	}
	arm.returning = true;
	arm.position = std::max(0.0, arm.position - step);
	if (arm.position <= 0.0)
	{
		arm.returning = false;
		arm.handle = held ? out : none;
	}
}

int Wipers::MaskChannelWiper(int const channel, int const count, int const cab, int const cabWipers)
{
	if (cab == 0 || channel < 0)
	{
		return -1;
	}
	if (MaskByCab(count, cabWipers))
	{
		if (channel >= cabWipers)
		{
			return -1;
		}
		auto const wiper{cab > 0 ? channel : cabWipers + channel};
		return wiper < count ? wiper : -1;
	}
	if (channel >= count)
	{
		return -1;
	}
	return cab > 0 ? channel : count - 1 - channel;
}

// a pneumatic wiper whose handle is dragged: towards the position of the handle, one stroke in ManualTime at the most, and
// it stays where it is when it gets there
void Wipers::stepDragged(Arm &arm, double const target, double const dt) const
{
	arm.handle = Handle::none;
	auto const step{dt / config.manualStrokeTime};
	auto const goal{std::clamp(target, 0.0, 1.0)};
	if (goal == arm.position)
	{
		return;
	}
	arm.returning = goal < arm.position;
	arm.position = arm.returning ? std::max(goal, arm.position - step) : std::min(goal, arm.position + step);
}

std::vector<WiperMotion> const &Wipers::Update(WiperSupply const &supply, double const dt)
{
	motions.assign(arms.size(), WiperMotion{});
	for (auto wiper{0}; wiper < Count(); ++wiper)
	{
		auto &arm{arms[wiper]};
		auto const slowdown{StrokeSlowdown(DrivePressure(wiper, supply.mainReservoirPressure))};
		auto const active{isActive(wiper, supply, slowdown)};
		if (config.drive == WiperDrive::pneumatic && false == active)
		{
			// the air stops it where it is; its handle moves it then
			arm.outTimer += dt;
			arm.parkTimer += dt;
			if (wiper < controlCount && handleDrag[wiper].has_value())
			{
				stepDragged(arm, *handleDrag[wiper], dt);
				continue;
			}
			stepByHand(arm, wiper < controlCount && handleHeld[wiper], dt);
			continue;
		}
		arm.handle = Handle::none;
		if (wiper < controlCount && cutOff[wiper])
		{
			// the isolating switch takes the supply of the park circuit too: it stops where it is, as the air does
			arm.outTimer += dt;
			arm.parkTimer += dt;
			continue;
		}
		motions[wiper] = stepDriven(arm, wiper, active, dt, slowdown);
	}
	return motions;
}

} // namespace physics
