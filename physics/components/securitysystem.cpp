/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the security system (vigilance, cab signalling, radio-stop)

#include "stdafx.h"
#include "physics/vehicle.h"
#include "physics/oerlikonest.h"
#include "utilities/Logs.h"
#include "utilities/Timer.h"
#include "utilities/parser.h"
#include "utilities/utilities.h"
#include "simulation/simulation.h"
#include "vehicle/fieldshunting.h"
#include <algorithm>
#include <charconv>
#include <cmath>
#include <format>
#include <functional>
#include <limits>
#include <utility>
#include <vector>
#include "physics/components/internal.h"


std::vector<double> TSecuritySystem::state() const
{
	std::vector values{vigilance_timer,
	                   alert_timer,
	                   press_timer,
	                   velocity,
	                   cabsignal_active ? 1.0 : 0.0,
	                   pressed ? 1.0 : 0.0,
	                   enabled ? 1.0 : 0.0,
	                   cabsignal_lock ? 1.0 : 0.0,
	                   vigilance_suspended ? 1.0 : 0.0,
	                   power ? 1.0 : 0.0};
	// the time standing only for a device with StandAwareDelay: the snapshots of the others stay those a build before
	// it reads
	if (StandAwareDelay > 0.0)
	{
		values.emplace_back(stand_timer);
		values.emplace_back(neutral ? 1.0 : 0.0);
	}
	values.emplace_back(static_cast<double>(cabactive)); // the last, as a snapshot checks it
	return values;
}

void TSecuritySystem::state(std::vector<double> const &State)
{
	// a list of another length comes from a build which keeps other things; the 11 of the builds before StandAwareDelay
	// have nothing else
	if (State.size() != 11 && State.size() != 13)
		return;
	vigilance_timer = State[0];
	alert_timer = State[1];
	press_timer = State[2];
	velocity = State[3];
	cabsignal_active = State[4] != 0.0;
	pressed = State[5] != 0.0;
	enabled = State[6] != 0.0;
	cabsignal_lock = State[7] != 0.0;
	vigilance_suspended = State[8] != 0.0;
	power = State[9] != 0.0;
	auto const longer{State.size() == 13};
	stand_timer = longer ? State[10] : 0.0;
	neutral = longer && State[11] != 0.0;
	cabactive = static_cast<int>(State.back());
}

void TSecuritySystem::set_enabled(bool e)
{
	if (vigilance_enabled || cabsignal_enabled || radiostop_enabled)
		enabled = e;
	if (CabDependent)
		cabactive = 0;
}

void TSecuritySystem::acknowledge_press()
{
	pressed = true;

	if (vigilance_timer > AwareDelay)
	{
		alert_timer = 0.0;
		vigilance_timer = 0.0;
		return;
	}
	vigilance_timer = 0.0;

	if (!separate_acknowledge && cabsignal_active && !cabsignal_lock)
	{
		cabsignal_active = false;
		alert_timer = 0.0;
	}
}

void TSecuritySystem::acknowledge_release()
{
	pressed = false;

	if (press_timer > MaxHoldTime)
		alert_timer = 0.0;
	press_timer = 0.0;
}

void TSecuritySystem::cabsignal_reset()
{
	if (cabsignal_active && !cabsignal_lock)
	{
		cabsignal_active = false;
		alert_timer = 0.0;
	}
}

void TSecuritySystem::update(double dt, double vel, bool pwr, int cab)
{
	if (!enabled || !pwr || DebugModeFlag)
	{
		power = pwr;
		cabsignal_active = false;
		vigilance_timer = 0.0;
		alert_timer = 0.0;
		press_timer = 0.0;
		stand_timer = 0.0;
		return;
	}

	bool just_powered_on = !power && pwr;

	/* enabling battery */
	if (bool just_activated = CabDependent && cabactive != cab; cabsignal_enabled && (just_powered_on || just_activated))
	{
		cabsignal_active = true;
		alert_timer = SoundSignalDelay;
	}

	power = pwr;
	velocity = vel;
	cabactive = cab;

	if (vigilance_suspended)
	{
		// the vigilance device is switched off: no time counts towards a new alarm, of the alerter or of the button held
		// too long. an alarm already on, with the emergency braking it leads to, stays until it's acknowledged as usual
		if (vigilance_timer <= AwareDelay)
			vigilance_timer = 0.0;
		if (press_timer <= MaxHoldTime)
			press_timer = 0.0;
	}
	else
	{
		count_vigilance(dt);
		reset_standing(dt);

		// a passive device is meant to be held: no alarm of it held too long
		if (pressed && false == is_passive && (!is_sifa || velocity > AwareMinSpeed))
			press_timer += dt;
	}

	if (vigilance_timer > AwareDelay || press_timer > MaxHoldTime || cabsignal_active)
		alert_timer += dt;
}

void TSecuritySystem::count_vigilance(double const dt)
{
	if (false == is_passive)
	{
		if (vigilance_enabled && velocity > AwareMinSpeed)
			vigilance_timer += dt;
		return;
	}
	// a passive device counts let go, whatever the speed. with the direction controller in neutral its valve and its relay
	// are fed past the button (the contacts K11-K12 of the SM42), so it resets, an alarm on included
	if (neutral)
	{
		vigilance_timer = 0.0;
		if (false == cabsignal_active)
			alert_timer = 0.0;
		return;
	}
	if (pressed)
	{
		// an alarm already on stays until it's acknowledged, pressing again
		if (vigilance_timer <= AwareDelay)
			vigilance_timer = 0.0;
		return;
	}
	vigilance_timer += dt;
}

// standing or slow in neutral, the device resets itself every StandAwareDelay, before its alarm: no alarm comes
void TSecuritySystem::reset_standing(double const dt)
{
	if (StandAwareDelay <= 0.0 || false == neutral || velocity >= StandMaxSpeed)
	{
		stand_timer = 0.0;
		return;
	}
	stand_timer += dt;
	if (stand_timer < StandAwareDelay)
		return;
	stand_timer = 0.0;
	// an alarm already on stays until it's acknowledged
	if (vigilance_timer <= AwareDelay)
		vigilance_timer = 0.0;
}

void TSecuritySystem::set_cabsignal()
{
	if (cabsignal_enabled && power)
		cabsignal_active = true;
}

bool TSecuritySystem::has_separate_acknowledge() const
{
	return separate_acknowledge;
}

bool TSecuritySystem::is_blinking() const
{
	if (!power)
		return false;

	return alert_timer > 0.0;
}

bool TSecuritySystem::is_vigilance_blinking() const
{
	if (!power)
		return false;

	return press_timer > MaxHoldTime || vigilance_timer > AwareDelay;
}

bool TSecuritySystem::is_cabsignal_blinking() const
{
	if (!power)
		return false;

	return cabsignal_active;
}

bool TSecuritySystem::is_beeping() const
{
	if (!power)
		return false;

	return alert_timer > SoundSignalDelay && (!separate_acknowledge || is_vigilance_blinking());
}

bool TSecuritySystem::is_cabsignal_beeping() const
{
	if (!power)
		return false;

	return alert_timer > SoundSignalDelay && is_cabsignal_blinking();
}

bool TSecuritySystem::is_braking() const
{
	if (!power && enabled)
		return true;

	return alert_timer > SoundSignalDelay + EmergencyBrakeDelay;
}

bool TSecuritySystem::radiostop_available() const
{
	return radiostop_enabled;
}

void TSecuritySystem::set_cabsignal_lock(bool v)
{
	cabsignal_lock = v;
}

void TSecuritySystem::set_shunt_mode(bool const State)
{
	vigilance_suspended = State && AwareOffInShuntMode;
}

void TSecuritySystem::set_neutral(bool const State)
{
	neutral = State;
}

bool TSecuritySystem::is_engine_blocked() const
{
	if (!is_sifa)
		return false;

	return velocity < AwareMinSpeed && pressed;
}

void TSecuritySystem::load(std::string const &line, double vmax)
{
	std::string awaresystem = extract_value("AwareSystem", line);
	if (awaresystem.find("Active") != std::string::npos)
		vigilance_enabled = true;
	if (awaresystem.find("Passive") != std::string::npos)
	{
		vigilance_enabled = true;
		is_passive = true;
	}
	if (awaresystem.find("CabSignal") != std::string::npos)
		cabsignal_enabled = true;
	if (awaresystem.find("Sifa") != std::string::npos)
		is_sifa = true;
	if (awaresystem.find("SeparateAcknowledge") != std::string::npos)
		separate_acknowledge = true;

	extract_value(AwareDelay, "AwareDelay", line, "");
	AwareMinSpeed = 0.1 * vmax; // 10% of Vmax by default
	extract_value(AwareMinSpeed, "AwareMinSpeed", line, "");
	extract_value(SoundSignalDelay, "SoundSignalDelay", line, "");
	extract_value(EmergencyBrakeDelay, "EmergencyBrakeDelay", line, "");
	extract_value(MaxHoldTime, "MaxHoldTime", line, "");
	extract_value(radiostop_enabled, "RadioStop", line, "");
	extract_value(MagnetLocation, "MagnetLocation", line, "");
	extract_value(CabDependent, "CabDependent", line, "");
	extract_value(AwareOffInShuntMode, "AwareOffInShuntMode", line, "");
	extract_value(StandAwareDelay, "StandAwareDelay", line, "");
	extract_value(StandMaxSpeed, "StandMaxSpeed", line, "");
	if (StandAwareDelay > 0.0 && StandMaxSpeed <= 0.0)
	{
		// the device resets itself only under StandMaxSpeed
		WriteLog("StandAwareDelay without StandMaxSpeed: the vigilance device never resets itself standing");
	}
}

// *****************************************************************************
// Q: 20160710
// reset of the vigilance system / SHP
// *****************************************************************************
// hunter-091012: alarms split, test of the vigilance system added
void physics::Vehicle::SecuritySystemReset(void) // reset of the vigilance system/SHP
{
	// reset all, used by AI
	SecuritySystem.acknowledge_press();
	// a passive device is held pressed: let go, it would brake
	if (false == SecuritySystem.is_passive_device())
		SecuritySystem.acknowledge_release();
	SecuritySystem.cabsignal_reset();
}

// *************************************************************************************************
// Q: 20160711
// check of the state of the vigilance system/SHP
// *************************************************************************************************
void physics::Vehicle::SecuritySystemCheck(double dt)
{
	bool isPower = lowVoltage.Is24vAvailable() || lowVoltage.Is110vAvailable();
	// the shunt mode of the SM42 switches its vigilance device (CA) off, on the vehicles with AwareOffInShuntMode=Yes (eu07/maszyna#457)
	SecuritySystem.set_shunt_mode(ShuntMode);
	SecuritySystem.set_neutral(DirActive == 0);
	SecuritySystem.update(dt, Vel, isPower, CabActive);
	AtpInputs inputs;
	inputs.velocity = Vel;
	inputs.powered = isPower;
	inputs.cab = CabActive;
	inputs.moved = travelSpeed * dt * CabActive;
	inputs.brakePipe = brakePipe.Pressure();
	inputs.personDriving = atpPersonDriving;
	atp.Update(inputs, dt);
	followAtpOrders();

	if (!lowVoltage.IsBatteryOn() || !radio || !radioFuse)
	{ // turning the battery off deactivates the device
		RadiostopSwitch(false);
	}
}

// the orders of the track conditions the train interface carries out: the pantographs lowered over a powerless section and raised
// again. a neutral section is the driver's: the DMI tells it, the driver opens the main circuit breaker
void physics::Vehicle::followAtpOrders()
{
	auto const &demand{atp.Demand()};
	if (demand.lowerPantographs != atpOrders.pantographsDown)
	{
		atpOrders.pantographsDown = demand.lowerPantographs;
		DropAllPantographs(demand.lowerPantographs);
	}
}

bool physics::Vehicle::AtpRadio(EtcsMessage const &Message)
{
	return atp.EtcsRadio(Message);
}

void physics::Vehicle::AtpDmi(EtcsRequest const Request, int const Value)
{
	atp.EtcsRequest(Request, Value);
}

void physics::Vehicle::AtpPersonDriving(bool const Person)
{
	atpPersonDriving = Person;
}

// a point of the train protection run over: the unit of its system takes it, an SHP resonator sets off the cab signal
bool physics::Vehicle::AtpRead(AtpTelegram const &Telegram)
{
	if (false == atp.Read(Telegram))
		return false;
	if (atp.TakeCabSignal())
		SecuritySystem.set_cabsignal();
	return true;
}

// *************************************************************************************************
// Q: 20160711
// turns the emergency braking on / off
// *************************************************************************************************
bool physics::Vehicle::RadiostopSwitch(bool Switch)
{
	bool EBS;
	if (brakes.config.kind != TBrakeSystem::Individual && brakes.config.handlePositions > 0)
	{

		if (true == Switch && false == radioStopFlag)
		{
			radioStopFlag = Switch;
			EBS = true;
		}
		else
		{
			if (Switch == false && std::abs(travelSpeed) < 0.1)
			{
				// the safety brake is released only after a stop
				radioStopFlag = Switch;
				EBS = true;
			}
			else
			{
				EBS = false;
			}
		}
	}
	else
	{
		// no safety brake without the train brake
		EBS = false;
	}

	return EBS;
}
