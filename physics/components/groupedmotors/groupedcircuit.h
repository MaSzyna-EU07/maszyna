/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// what the main circuits of the diesel-electrics whose traction motors are in groups on the main generator have alike
// (the ST43, st43/dieselcircuit.h, and the SP32, sp32/dieselcircuit.h): the traction motors by their own curve
// (TractionMotor:, seriesmotor.h) in groups (MotorGroups:, seriesmotorgroups.h), the power the field regulator holds on
// each position (LoadSchedule:) and the emergency contactor (EmergencyContactor:), which takes the excitation off and the
// engine to idling when a protection acts, until the controller is back at 0. the circuit of each model holds its own
// generator, field regulator and relays of the field shunting besides these.
// as the parts of the main circuit (maincircuit.h): the definition in `config`, the state behind queries and operations

#pragma once

#include <array>
#include <cstddef>
#include <vector>

#include "physics/components/groupedmotors/seriesmotorgroups.h"
#include "physics/components/seriesmotor.h"

namespace physics
{

class GroupedCircuit
{
  public:
	using MotorGroups = SeriesMotorGroups;

	SeriesMotor motor;
	MotorGroups groups;

	struct Config
	{
		// LoadSchedule:, the power the engine gives its shaft on each position of the controller, which the field regulator
		// holds [kW]
		std::vector<double> schedule;
		// EmergencyContactor:, what makes it act besides the overcurrent relays of the groups
		bool idleWithoutBlowers{false}; // Blowers: the engine only idles while the blowers of the motors stand
		bool idleOnTemperature{false}; // Temperatures: the water or the oil of the engine too hot
		bool idleOnSecurity{false}; // Security: the vigilance device or the cab signalling braking
		double idlePipePressure{0.0}; // PipePressure, of the brake pipe, under which it acts [bar]; 0, never
	};
	Config config;

	// what makes the emergency contactor act
	struct Protections
	{
		bool overcurrent{false}; // an overcurrent relay of a group
		bool waterTemperature{false};
		bool oilTemperature{false};
		bool pipePressure{false}; // the brake pipe emptied
		bool security{false}; // the vigilance device or the cab signalling braking

		bool Any() const { return overcurrent || waterTemperature || oilTemperature || pipePressure || security; }
		// these and those given
		void Add(Protections const &other)
		{
			overcurrent = overcurrent || other.overcurrent;
			waterTemperature = waterTemperature || other.waterTemperature;
			oilTemperature = oilTemperature || other.oilTemperature;
			pipePressure = pipePressure || other.pipePressure;
			security = security || other.security;
		}
	};

	// how far over what the air burns the rack has to ask, of the full fuel, for the boost protection to count as acting
	static constexpr double boostMargin{0.005};

	// the power of the engine's shaft the regulator holds on the position [kW]
	double Schedule(int position) const;

	// what a step goes by
	struct Inputs
	{
		int position{0}; // of the controller, 0 with no power asked for
		bool contactors{false}; // the line contactors closed
		double engineRevolutions{0.0}; // [1/s]
		double rack{0.0}; // the fill of the engine's fuel rack, 0 to 1
		double rackSchedule{0.0}; // the fill the engine is meant to run at on the position
		bool boostLimited{false}; // the boost protection of the engine holds the fuel back
		// the revolutions of the engine under those set, of its greatest ones (SpeedBand of the SP32's regulator)
		double revolutionsShortfall{0.0};
		std::array<double, MotorGroups::maxMotors> motorOmega{}; // [rad/s], in the direction the motors drive in
		std::array<bool, MotorGroups::maxGroups> groupsOut{}; // the groups the disconnector takes out
		Protections idleCauses{}; // the protections acting now, besides the overcurrent relays
		// the excitation taken away by the vehicle's own protection (the overspeed relay, the security system braking
		// with SecurityExcitationOff=Yes), which holds it until the controller is back at 0 itself
		bool excitationCut{false};
		bool blowers{true}; // the blowers of the motors running
		int stages{0}; // the stages of field shunting the relays may let in
		double ambient{20.0}; // [deg C]
		double dt{0.0}; // [s]
	};

	// the generator's current [A] and voltage [V] after the last step
	double Current() const { return last.current; }
	double Voltage() const { return last.voltage; }
	// the moment of a motor [N m], in the direction it drives in
	double MotorMoment(std::size_t const index) const { return last.moments[index]; }
	// the power the generator takes from the crankshaft [W]
	double ShaftPower() const { return shaftPower; }
	// the emergency contactor picked up: no excitation, the engine idling, until the controller is back at 0
	bool IsIdleForced() const { return idleCauses.Any(); }
	// what made it pick up
	Protections const &IdleCauses() const { return idleCauses; }
	// the engine held at idling: by the emergency contactor, or with the blowers of the motors standing
	bool IsEngineHeldIdling() const { return IsIdleForced() || blowersMissing; }
	// the excitation contactor closed in the last step
	bool IsExcited() const { return excited; }

	// the state the circuits of the models have alike, for a snapshot
	struct SharedState
	{
		MotorGroups::State groups{};
		Protections idleCauses{};
		MotorGroups::Result last{};
		double shaftPower{0.0};
	};
	SharedState SaveShared() const { return {groups.Save(), idleCauses, last, shaftPower}; }
	void RestoreShared(SharedState const &saved);

  protected:
	// the start of a step: the emergency contactor by the protections acting now, the blowers, and the excitation
	// contactor, the regulator holding the load from the position given on
	void beginStep(Inputs const &in, int firstPosition);
	// the groups on the generator at the stage of field shunting given: their currents, voltage and moments
	void stepGroups(Inputs const &in, int stage, VoltageSource const &source);

	MotorGroups::Result last{};
	double shaftPower{0.0};
	bool excited{false};

  private:
	Protections idleCauses{}; // held until the controller is back at 0
	bool blowersMissing{false};
};

} // namespace physics
