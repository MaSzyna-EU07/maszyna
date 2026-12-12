/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the main circuit of a diesel-electric put together of its own parts rather than of the tables of the positions: the
// generator by its windings (MainGenerator:, compoundgenerator.h), the field regulator the engine's governor turns
// (FieldRegulator:, FieldRheostat:, LoadSchedule:, fieldregulator.h), the traction motors by their own curve
// (TractionMotor:, seriesmotor.h) in groups on the generator (MotorGroups:, motorgroups.h) and the relays of their field
// shunting (FieldWeakening:, fieldweakeningrelays.h), as on the ST43 (J. Gronowicz, H. Obremski, "Lokomotywy spalinowe
// serii ST43", ch. 9). with these sections a diesel-electric takes its current, voltage and force from this circuit:
// WWList only gives the revolutions of the positions then, Ftmax, Vhyp, Vadd, Cr and MotorParamTable aren't read for it.
// the emergency contactor of the circuit takes the excitation off and the engine to idling when a protection acts, until
// the controller is back at 0.
// the generator may be excited by an exciter with a carbon-pile regulator instead of the rheostat of the field regulator
// (Exciter: and the rest, exciterregulation.h), as on the SM41: the positions of the controller then close the line
// contactors and the relays of the excitation as ExcitationSteps: says, the field shunting is that of FieldShunting:
// (fieldshuntsequence.h), the wheel-slip relay in the bridge of the motor groups puts a resistor into the circuit of the
// exciter until the controller is back under SlipResetPosition, and with a group of motors out the same resistor stays in.
// held by physics::Vehicle as dieselCircuit. as the parts of the main circuit (maincircuit.h): the definition in `config`,
// the state behind queries and operations

#pragma once

#include <algorithm>
#include <array>
#include <vector>

#include "physics/components/compoundgenerator.h"
#include "physics/components/exciterregulation.h"
#include "physics/components/fieldregulator.h"
#include "physics/components/fieldshuntsequence.h"
#include "physics/components/fieldweakeningrelays.h"
#include "physics/components/motorgroups.h"
#include "physics/components/seriesmotor.h"

namespace physics
{

class DieselElectricCircuit
{
  public:
	SeriesMotor motor;
	CompoundGenerator generator;
	FieldRegulator regulator;
	MotorGroups groups;
	FieldWeakeningRelays weakening;
	ExciterRegulation excitation;
	FieldShuntSequence shunting;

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
		// Exciter:, with the excitation by an exciter
		// SlipResetPosition, of the controller, under which the wheel-slip relay lets its resistor out of the exciter's
		// circuit again
		int slipResetPosition{1};
		// OneGroupRack: the stop of the engine's rack with a group of motors out; 1, none
		double oneGroupRack{1.0};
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
	// the tractive force under which the wheelsets carry it alike [N]
	static constexpr double leastSharedForce{100.0};

	// the circuit is defined: all its parts are there
	bool IsDefined() const { return generator.config.enabled && groups.IsDefined() && motor.IsDefined() && (regulator.IsDefined() || excitation.IsDefined()); }
	// the generator is excited by an exciter with its own regulator, not through the rheostat of the field regulator
	bool HasExciter() const { return excitation.IsDefined(); }
	// the first position of the controller which closes the line contactors
	int ContactorsPosition() const { return HasExciter() ? excitation.ContactorsPosition() : 1; }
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
		// with the excitation by an exciter
		double batteryVoltage{26.0}; // [V]
		bool manualShunting{false}; // the driver's button of the field shunting pressed
		bool regulatorOut{false}; // the regulator of the exciter disconnected (the manual control)
	};
	// a step of the whole circuit
	void Update(Inputs const &in);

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
	// the stage of field shunting
	int Stage() const { return HasExciter() ? static_cast<int>(shunting.IsAnyClosed()) : weakening.Stage(); }
	// the position of the controller the engine's governor goes by: under that of the controller while the field shunting
	// holds the valve of its further steps cut
	int EnginePosition(int const position) const { return HasExciter() && shunting.IsValveCut() ? std::min(position, shunting.config.enginePosition) : position; }
	// the stop of the engine's rack the circuit sets: with a group of motors out
	double RackLimit() const { return oneGroup ? config.oneGroupRack : 1.0; }
	// the wheel-slip relay has put its resistor into the circuit of the exciter
	bool IsSlipLatched() const { return slipLatched; }

	// the state of the circuit, for a snapshot
	struct State
	{
		CompoundGenerator::State generator{};
		double regulator{0.0};
		MotorGroups::State groups{};
		FieldWeakeningRelays::State weakening{};
		Protections idleCauses{};
		MotorGroups::Result last{};
		double shaftPower{0.0};
		ExciterRegulation::State excitation{};
		FieldShuntSequence::State shunting{};
		bool slipLatched{false};
	};
	State Save() const { return {generator.Save(), regulator.Save(), groups.Save(), weakening.Save(), idleCauses, last, shaftPower, excitation.Save(), shunting.Save(), slipLatched}; }
	void Restore(State const &saved);

  private:
	// the emergency contactor by the protections acting now
	void updateIdleContactor(Inputs const &in);
	// a step with the generator excited by an exciter
	void updateWithExciter(Inputs const &in);

	MotorGroups::Result last{};
	double shaftPower{0.0};
	Protections idleCauses{}; // held until the controller is back at 0
	bool blowersMissing{false};
	bool excited{false};
	bool slipLatched{false}; // the resistor of the wheel-slip relay in the circuit of the exciter
	bool oneGroup{false}; // a group of motors out in the last step
};

} // namespace physics
