/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the main circuit of the SM41 (Ganz-MAVAG, S. Bolewski, "Lokomotywy spalinowe serii SM40 i SM41", WKiL 1968): the main
// generator by its windings (MainGenerator:, GeneratorMagnetisation:, GeneratorIronLoss:, compoundgenerator.h) excited
// by an exciter with a carbon-pile regulator (Exciter:, ExciterMagnetisation:, PileRegulator:, TachoGenerator:,
// ExcitationSteps:, exciterregulation.h), the traction motors by their own curve (TractionMotor:, seriesmotor.h) in two
// groups, one to a bogie, with their fields ahead of their armatures and a bridge between them (MotorGroups:,
// motorgroups.h), and the field shunting let in by the current of the generator's separate winding (FieldShunting:,
// fieldshuntsequence.h). the positions of the controller close the line contactors and the relays of the excitation as
// ExcitationSteps: says; the wheel-slip relay in the bridge puts a resistor into the circuit of the exciter until the
// controller is back under SlipResetPosition, and with a group of motors out the same resistor stays in. the emergency
// contactor takes the excitation off and the engine to idling when a protection acts, until the controller is back at 0.
// held by physics::sm41::MainCircuit, which physics::Vehicle takes it through (maincircuit.h): the definition in
// `config`, the state behind queries and operations

#pragma once

#include <algorithm>
#include <array>

#include "physics/components/sm41/compoundgenerator.h"
#include "physics/components/sm41/exciterregulation.h"
#include "physics/components/sm41/fieldshuntsequence.h"
#include "physics/components/sm41/motorgroups.h"
#include "physics/components/sm41/seriesmotor.h"

namespace physics::sm41
{

class DieselElectricCircuit
{
  public:
	SeriesMotor motor;
	CompoundGenerator generator;
	MotorGroups groups;
	ExciterRegulation excitation;
	FieldShuntSequence shunting;

	struct Config
	{
		// EmergencyContactor:, what makes it act besides the overcurrent relays of the groups
		bool idleOnTemperature{false}; // Temperatures: the water or the oil of the engine too hot
		bool idleOnSecurity{false}; // Security: the vigilance device or the cab signalling braking
		double idlePipePressure{0.0}; // PipePressure, of the brake pipe, under which it acts [bar]; 0, never
		// Exciter: SlipResetPosition, of the controller, under which the wheel-slip relay lets its resistor out of the exciter's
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

	// the tractive force under which the wheelsets carry it alike [N]
	static constexpr double leastSharedForce{100.0};

	// the circuit is defined: all its parts are there
	bool IsDefined() const { return generator.config.enabled && groups.IsDefined() && motor.IsDefined() && excitation.IsDefined(); }
	// the first position of the controller which closes the line contactors
	int ContactorsPosition() const { return excitation.ContactorsPosition(); }

	// what a step goes by
	struct Inputs
	{
		int position{0}; // of the controller, 0 with no power asked for
		bool contactors{false}; // the line contactors closed
		double engineRevolutions{0.0}; // [1/s]
		std::array<double, MotorGroups::maxMotors> motorOmega{}; // [rad/s], in the direction the motors drive in
		std::array<bool, MotorGroups::maxGroups> groupsOut{}; // the groups the disconnector takes out
		Protections idleCauses{}; // the protections acting now, besides the overcurrent relays
		// the excitation taken away by the vehicle's own protection (the overspeed relay, the security system braking
		// with SecurityExcitationOff=Yes), which holds it until the controller is back at 0 itself
		bool excitationCut{false};
		bool blowers{true}; // the blowers of the motors running
		double ambient{20.0}; // [deg C]
		double dt{0.0}; // [s]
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
	// the engine held at idling: by the emergency contactor
	bool IsEngineHeldIdling() const { return IsIdleForced(); }
	// the excitation contactor closed in the last step
	bool IsExcited() const { return excited; }
	// the stage of field shunting
	int Stage() const { return static_cast<int>(shunting.IsAnyClosed()); }
	// the position of the controller the engine's governor goes by: under that of the controller while the field shunting
	// holds the valve of its further steps cut
	int EnginePosition(int const position) const { return shunting.IsValveCut() ? std::min(position, shunting.config.enginePosition) : position; }
	// the stop of the engine's rack the circuit sets: with a group of motors out
	double RackLimit() const { return oneGroup ? config.oneGroupRack : 1.0; }
	// the wheel-slip relay has put its resistor into the circuit of the exciter
	bool IsSlipLatched() const { return slipLatched; }

	// the state of the circuit, for a snapshot
	struct State
	{
		CompoundGenerator::State generator{};
		MotorGroups::State groups{};
		Protections idleCauses{};
		MotorGroups::Result last{};
		double shaftPower{0.0};
		ExciterRegulation::State excitation{};
		FieldShuntSequence::State shunting{};
		bool slipLatched{false};
	};
	State Save() const { return {generator.Save(), groups.Save(), idleCauses, last, shaftPower, excitation.Save(), shunting.Save(), slipLatched}; }
	void Restore(State const &saved);

  private:
	// the emergency contactor by the protections acting now
	void updateIdleContactor(Inputs const &in);

	MotorGroups::Result last{};
	double shaftPower{0.0};
	Protections idleCauses{}; // held until the controller is back at 0
	bool excited{false};
	bool slipLatched{false}; // the resistor of the wheel-slip relay in the circuit of the exciter
	bool oneGroup{false}; // a group of motors out in the last step
};

} // namespace physics::sm41
