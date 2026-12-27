/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the devices of a vehicle: pumps, fans, valves, pantographs, doors, the genset (nested in physics::Vehicle before)

#pragma once

#include <algorithm>
#include <vector>

#include "physics/vehicletypes.h"
#include "vehicle/doorwings.h"

namespace physics
{

// GE#611: implement jumper_cable, the control cable exchanging signals with the adjacent vehicle (paired flags swap ends when front meets front or back meets back)
// basic approximation of a generic device
// TBD: inheritance or composition?
struct basic_device
{
	// config
	start_t start_type{start_t::manual};
	// ld inputs
	bool is_enabled{false}; // device is allowed/requested to operate
	bool is_disabled{false}; // device is requested to stop
	// GE#611: add remaining inputs; start conditions and potential breakers
	// ld outputs
	bool is_active{false}; // device is working
};

struct basic_light : public basic_device
{
	// config
	float dimming{1.0f}; // light strength multiplier
	// ld outputs
	float intensity{0.0f}; // current light strength
};

struct cooling_fan : public basic_device
{
	// config
	float speed{0.f}; // cooling fan rpm; either fraction of parent rpm, or absolute value if negative
	float sustain_time{0.f}; // time of sustaining work of cooling fans after stop
	float min_start_velocity{-1.f}; // minimal velocity of vehicle, when cooling fans activate
	// ld outputs
	float revolutions{0.f}; // current fan rpm
	float stop_timer{0.f}; // current time, when shut off condition is active
	// whether it's heard to work: with a recording of the stop only till it's switched off, as that has the slowing down in it
	bool is_heard(bool const HasStopRecording) const { return revolutions > 1.f && (is_active || false == HasStopRecording); }
};

// basic approximation of a fuel pump
struct fuel_pump : public basic_device
{
	// GE#611: fuel consumption, optional automatic engine start after activation
};

// basic approximation of an oil pump
struct oil_pump : public basic_device
{
	// config
	float pressure_minimum{0.f}; // lowest acceptable working pressure
	float pressure_maximum{0.65f}; // oil pressure at maximum engine revolutions
	// ld inputs
	float resource_amount{1.f}; // amount of affected resource, compared to nominal value
	// internal data
	float pressure_target{0.f};
	// ld outputs
	float pressure{0.f}; // current pressure
};

// the diesel generator set of a dual-mode vehicle: a second source of the traction circuit, next to the
// pantographs (eu07/maszyna#536). none unless the .fiz gives GensetPower
struct genset_device : public basic_device
{
	// config (Power: Genset*), revolutions in rev/s, the .fiz gives rpm
	double power{0.0}; // GensetPower, electric output at full revolutions [kW]; 0 = no genset
	double voltage_nominal{0.0}; // GensetVoltage, regulated DC voltage from the idle revolutions up [V]
	double revolutions_idle{0.0}; // GensetIdleRPM
	double revolutions_max{0.0}; // GensetMaxRPM
	double start_time{8.0}; // GensetStartTime, from the start request to running at idle [s]
	double spinup_time{3.0}; // GensetSpinUpTime, time constant of the revolutions [s]
	double traction_share{1.0}; // GensetPmaxRatio, part of the power the traction may take
	double fuel_rate{250.0}; // GensetNomFuelConsRate, fuel burnt for its electric output [g/kWh]
	double fuel_capacity{0.0}; // GensetFuelCapacity, its tank [l]; 0 = no tank, it never runs dry
	bool feeds_heating{false}; // GensetHeating, what the heating and the high voltage line take of it leaves the traction less
	// state
	double timer{0.0}; // of the start [s]
	bool is_cranking{false};
	double target{0.0}; // the revolutions it heads for [rev/s]
	double fuel_level{0.0}; // in its tank [l]
	enum class fault_t
	{
		none,
		fuel // ran dry
	};
	fault_t fault{fault_t::none}; // holds it stopped until its start request is taken back, with fuel in the tank
	// ld outputs
	double revolutions{0.0}; // [rev/s]
	double voltage{0.0}; // [V]
	double auxiliary_load{0.0}; // what is taken of it beside the traction of its vehicle [kW]
	double output{0.0}; // the electric power it gives, the traction of its vehicle and the rest [kW]
	double fuel_flow{0.0}; // [l/h]
	double fuel_used{0.0}; // since the vehicle was loaded [l]
	bool fitted() const { return power > 0.0; }
	// the power the genset gives at its present revolutions [kW]
	double available_power() const { return revolutions_max > 0.0 ? power * std::clamp(revolutions / revolutions_max, 0.0, 1.0) : 0.0; }
	// the power left for the traction of its vehicle, the auxiliaries served first [kW]
	double traction_power() const { return std::max(0.0, available_power() - auxiliary_load) * traction_share; }
	bool has_tank() const { return fuel_capacity > 0.0; }
	bool has_fuel() const { return false == has_tank() || fuel_level > 0.0; }
	// a tenth of the tank or less left
	bool fuel_reserve() const { return has_tank() && fuel_level <= 0.1 * fuel_capacity; }
	// the share of its power it gives, 0-1
	double load() const { return power > 0.0 ? std::clamp(output / power, 0.0, 1.0) : 0.0; }
	// the revolutions [rpm] its engine sound is mixed by, and the share of the volume factor of the sound, as a
	// diesel-electric's: a quarter by the load, three quarters by the revolutions
	double sound_rpm() const { return revolutions * 60.0; }
	double sound_share() const { return revolutions_max > 0.0 ? 0.25 * load() + 0.75 * std::clamp(revolutions / revolutions_max, 0.0, 1.0) : 0.0; }
	// its share of the climb from idle to full revolutions still ahead, 0-1
	double rise() const { return is_active && revolutions_max > revolutions_idle ? std::clamp((target - revolutions) / (revolutions_max - revolutions_idle), 0.0, 1.0) : 0.0; }
	// the smoke: how dark (the fill of a diesel engine, which the smoke sources of the model take), and the share of
	// the spawn rate it adds; none unless it runs
	double smoke_fill() const { return is_active ? std::clamp(0.2 + 0.35 * rise() + 0.5 * load(), 0.05, 1.0) : 0.0; }
	double smoke_load() const { return is_active ? 0.2 + 0.8 * load() : 0.0; }
};
// basic approximation of a water pump
struct water_pump : public basic_device
{
	// ld inputs
	// GE#611: move to breaker list in the basic device once implemented
	bool breaker{false}; // device is allowed to operate
};

// basic approximation of a solenoid valve
struct basic_valve : basic_device
{
	// config
	bool solenoid{true}; // requires electric power to operate
	bool spring{true}; // spring return or double acting actuator
};

// basic approximation of a pantograph
struct basic_pantograph
{
	// ld inputs
	basic_valve valve; // associated pneumatic valve
	// ld outputs
	bool is_active{false}; // device is working
	double voltage{0.0};
};

// basic approximation of doors
struct basic_door
{
	// config
	// ld inputs
	bool open_permit{false}; // door can be opened
	bool local_open{false}; // local attempt to open the door
	bool local_close{false}; // local attempt to close the door
	bool remote_open{false}; // received remote signal to open the door
	bool remote_close{false}; // received remote signal to close the door
	// internal data
	float auto_timer{-1.f}; // delay between activation of open state and closing state for automatic doors
	float close_delay{0.f}; // delay between activation of closing state and actual closing
	float open_delay{0.f}; // delay between activation of opening state and actual opening
	float position{0.f}; // current shift of the door from the closed position
	// the motion of a folding door (type 3), which holds on the way; its rocking is for the animation only. only
	// door_data::Move() sets the position, so the two stay in step: whatever sets the position directly clears fold.begun
	door_wings::fold_state fold;
	float step_position{0.f}; // current shift of the movable step from the retracted position
	// ld outputs
	bool is_closed{true}; // the door is fully closed
	bool is_door_closed{true}; // the door is fully closed, step doesn't matter
	bool is_closing{false}; // the door is currently closing
	bool is_opening{false}; // the door is currently opening
	bool is_open{false}; // the door is fully open
	bool step_folding{false}; // the doorstep is currently closing
	bool step_unfolding{false}; // the doorstep is currently opening
};

struct door_data
{
	// config
	control_t open_control{control_t::passenger};
	float open_rate{1.f};
	float open_delay{0.f};
	control_t close_control{control_t::passenger};
	float close_rate{1.f};
	float close_delay{0.f};
	int type{2};
	float range{0.f}; // extent of primary move/rotation
	float range_out{0.f}; // extent of shift outward, applicable for plug doors
	float foldHold{0.f}; // folding doors: the hold at half way on closing [s] (DoorFoldHold)
	int step_type{2};
	float step_rate{0.5f};
	float step_range{0.f};
	bool has_lock{false};
	bool has_warning{false};
	bool has_autowarning{false};
	float auto_duration{-1.f}; // automatic door closure delay period
	float auto_velocity{-1.f}; // automatic door closure velocity threshold
	bool auto_include_remote{false}; // automatic door closure applies also to remote control
	bool permit_needed{false};
	bool closure_signal{false}; // the door closure lamp (SOD) of the cab signals the doors of the whole consist in three states
	std::vector<int> permit_presets; // permit presets selectable with preset switch
	float voltage{0.f}; // power type required for door movement
	// ld inputs
	bool lock_enabled{true};
	bool step_enabled{true};
	bool remote_only{false}; // door ignores local control signals
	// internal data
	int permit_preset{-1}; // curent position of preset selection switch
	// vehicle parts
	BySide<basic_door> instances; // door on the right and left side of the vehicle
	// ld outputs
	bool is_locked{false};
	double doorLockSpeed = 10.0; // predkosc przy ktorej wyzwalana jest blokada drzwi

	// what the doors need to know of the vehicle in the step
	struct StepInputs
	{
		double velocity{0.0}; // [km/h]
		bool powered{false}; // the doors have the voltage they work on
		bool multipleUnit{false}; // the steps fold only once the door has closed
		bool exchangingLoad{false}; // the passengers get in or out: the doors that close after a while stay open
	};
	// the step of the doors: the lock, the requests, the movement of the doors and their steps, the timers
	// (physics/components/doors.cpp)
	void Update(StepInputs const &Inputs, double Deltatime);
	// the state of the door closure signalling (SOD) of the vehicle
	door_closure_t Closure() const;

  private:
	// the permit, the state and the requests of a door, and whether it and its step open or close
	void UpdateRequests(basic_door &door, StepInputs const &Inputs, bool localopencontrol, bool remoteopencontrol, bool localclosecontrol, bool remoteclosecontrol) const;
	bool OpenRequest(basic_door const &door, bool localopencontrol, bool remoteopencontrol) const;
	bool CloseRequest(basic_door const &door, StepInputs const &Inputs, bool localclosecontrol, bool remoteclosecontrol) const;
	bool StepFolding(basic_door const &door) const;
	float OpenDuration(basic_door const &door, bool localopencontrol, bool remoteopencontrol) const;
	void Move(basic_door &door, StepInputs const &Inputs, double Deltatime) const;
	float moveFold(basic_door &door, bool opening, double deltatime) const;
	void UpdateTimers(StepInputs const &Inputs, double Deltatime);
};

struct water_heater
{
	// config
	struct heater_config_t
	{
		float temp_min{-1}; // lowest accepted temperature
		float temp_max{-1}; // highest accepted temperature
	};
	heater_config_t config;
	// ld inputs
	bool breaker{false}; // device is allowed to operate
	bool is_enabled{false}; // device is requested to operate
	// ld outputs
	bool is_active{false}; // device is working
	bool is_damaged{false}; // device is damaged
};

} // namespace physics
