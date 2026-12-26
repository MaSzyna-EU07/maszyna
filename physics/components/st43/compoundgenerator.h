/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the main generator of a diesel-electric by its windings (MainGenerator:), in place of a characteristic for each position
// (DEGenUI:), as the GCE 1100/10 of the ST43 (J. Gronowicz, H. Obremski, "Lokomotywy spalinowe serii ST43", ch. 3.1,
// fig. 3-7; ch. 9.3): a separately excited winding fed from the auxiliary network through the rheostat of the field
// regulator (fieldregulator.h) and the resistors the first positions leave in, with a damping resistor across it; a shunt
// winding on the generator's own voltage; and a series winding against them, which bends the voltage down with the
// current up to the short circuit. the electromotive force goes by their ampere-turns together along the magnetisation
// curve, and with the revolutions.
// held by physics::st43::DieselElectricCircuit and physics::sm41::DieselElectricCircuit as `generator`; the SM41's
// excited by its exciter (sm41/exciterregulation.h), with the keys only it gives. as the parts of the main circuit
// (maincircuit.h): the definition in `config`, the state behind queries and operations

#pragma once

#include <vector>

#include "physics/components/groupedmotors/measuredcurve.h"
#include "physics/components/groupedmotors/seriesmotorgroups.h"

namespace physics::st43
{

class CompoundGenerator
{
  public:
	// a point of a measured curve
	using CurvePoint = physics::CurvePoint;

	struct Config
	{
		bool enabled{false}; // the section MainGenerator: is there
		double ratedSpeed{1080.0}; // RatedSpeed, of the generator, at which the magnetisation curve is given [rpm]
		double gearRatio{1.0}; // GearRatio, the revolutions of the generator to those of the engine
		double gearEfficiency{1.0}; // GearEff, of the gear between them
		struct Emf
		{
			// the electromotive force at RatedSpeed [V] by the excitation F, in amperes of the separate winding:
			// EmfResidual + EmfSat * tanh(F / EmfKnee) + EmfSlope * F
			double residual{0.0}; // EmfResidual [V]
			double saturation{0.0}; // EmfSat [V]
			double knee{1.0}; // EmfKnee [A]
			double slope{0.0}; // EmfSlope [V / A]
		};
		Emf emf;
		struct ShuntWinding
		{
			double turns{0.0}; // ShuntTurns, the excitation an ampere of the shunt winding gives
			double resistance{0.0}; // ShuntRes, of the circuit of the shunt winding [ohm]; 0, no shunt winding
			double time{0.0}; // ShuntTime, of the shunt winding [s]
			double windingResistance{0.0}; // ShuntWindingRes, of the shunt winding itself at 20 deg C, besides ShuntRes [ohm]
			double openResistance{0.0}; // ShuntOpenRes, more in the circuit of the shunt winding with the excitation off [ohm]
		};
		ShuntWinding shunt;
		double seriesTurns{0.0}; // SeriesTurns, the excitation an ampere of the armature takes away
		struct Armature
		{
			double resistance{0.0}; // ArmatureRes, of the armature's circuit at ArmatureTemp [ohm]
			double temperature{75.0}; // ArmatureTemp [deg C]
			// ArmatureReactionSq: the excitation the reaction of the armature takes away besides SeriesTurns, by the square of
			// its current [A for (1 kA)^2]
			double reactionSquare{0.0};
			// HeatRes, of the armature winding alone at 20 deg C [ohm], which heats it; 0, ArmatureRes heats it, at any temperature
			double heatResistance{0.0};
		};
		Armature armature;
		double brushDrop{2.0}; // BrushDrop [V]
		struct SeparateWinding
		{
			double resistance{0.0}; // FieldRes, of the separate winding at 20 deg C [ohm]
			double temperature{20.0}; // FieldTemp, the winding runs at [deg C]
			double time{0.0}; // FieldTime, of the separate winding [s]
			double voltage{170.0}; // FieldVoltage, of the auxiliary network feeding the separate winding [V]
			// FieldVoltageSpeed, the revolutions of the generator from which the auxiliary generator holds that voltage [rpm]
			double voltageSpeed{0.0};
		};
		SeparateWinding field;
		struct FieldCircuit
		{
			double damping{0.0}; // DampingRes, across the separate winding [ohm]; 0, none
			double fixed{0.0}; // FixedRes, of the circuit of the separate winding besides the rheostat [ohm]
			double start1{0.0}; // StartRes1, in the circuit on the first position only [ohm]
			double start2{0.0}; // StartRes2, in the circuit on the first two positions [ohm]
			double groupOut{0.0}; // GroupOutRes, in the circuit with a group of motors disconnected [ohm]
		};
		FieldCircuit fieldCircuit;
		double constantLoss{0.0}; // ConstLoss, of the iron, the bearings and the air at RatedSpeed [W]
		struct Rating
		{
			double temperatureRise{55.0}; // TempRise, of the armature at RatedCurrent [K]
			double current{1.0}; // RatedCurrent, of the continuous rating [A]
			double thermalTime{2400.0}; // ThermalTime [s]
		};
		Rating rating;

		// what the generator of a locomotive excited by an exciter needs besides, as the EBSc 41/200 of the SM41
		// (sm41/exciterregulation.h): its separate winding on the voltage of the exciter, UpdateFieldFromExciter()
		// GeneratorMagnetisation:, the electromotive force at RatedSpeed [V] by the excitation [A of the separate winding],
		// measured; with it the four Emf keys aren't used
		std::vector<CurvePoint> magnetisation;
		// WindingsFollowArmature: the separate and the shunt winding at the temperature of the armature, FieldRes and
		// ShuntWindingRes being theirs at 20 deg C; without it the separate one at FieldTemp
		bool windingsFollowArmature{false};
		// SeriesWindingRes, of the series winding at 20 deg C [ohm]: the drop on it feeds the differential winding of the exciter
		double seriesWindingResistance{0.0};
		// GeneratorIronLoss:, the losses of the iron and the bearings at RatedSpeed [W] by the electromotive force there [V],
		// besides ConstLoss
		std::vector<CurvePoint> ironLoss;
	};
	Config config;

	// the temperature coefficient of copper: the resistance goes with 235 + t
	static constexpr double copperZero{235.0};
	// the exponent of the constant losses by the revolutions
	static constexpr double constantLossExponent{1.5};

	// what a step of the windings goes by
	struct FieldInputs
	{
		double supplyVoltage{0.0}; // of the auxiliary network [V]
		bool excited{false}; // the excitation contactor closed
		double rheostat{0.0}; // of the field regulator [ohm]
		int position{0}; // of the controller: the first ones leave their resistors in
		bool allGroups{true}; // no group of motors disconnected
		double terminalVoltage{0.0}; // of the generator, the step before [V]
		double dt{0.0}; // [s]
	};
	// a step of the currents of the separate and the shunt winding
	void UpdateField(FieldInputs const &in);
	// the same with the separate winding on the terminals of an exciter giving the voltage [V]: with no voltage its current
	// dies away through the exciter. Excited, the relay of the excitation shorts ShuntOpenRes
	void UpdateFieldFromExciter(double exciterVoltage, bool excited, double terminalVoltage, double dt);

	// the resistance of the circuit of the separate winding outside it [ohm]
	double ExternalResistance(double rheostat, int position, bool allGroups) const;
	// the voltage the auxiliary network gives the separate winding at the revolutions of the generator [V]
	double SupplyVoltage(double generatorRpm) const;
	// the excitation [A of the separate winding] with the current of the armature given
	double Excitation(double const armatureCurrent) const
	{
		auto const kiloamperes{0.001 * armatureCurrent};
		return fieldCurrent + config.shunt.turns * shuntCurrent - config.seriesTurns * armatureCurrent - config.armature.reactionSquare * kiloamperes * kiloamperes;
	}
	// the electromotive force at RatedSpeed [V] by the excitation
	double RatedEmf(double ampereturns) const;
	// the electromotive force [V] at the revolutions of the generator and the current of the armature
	double Emf(double generatorRpm, double armatureCurrent) const;
	// its slope by the current of the armature [V / A], not over 0
	double EmfSlope(double generatorRpm, double armatureCurrent) const;
	// the resistance of the armature's circuit [ohm] at its temperature now
	double ArmatureResistance() const;
	// the voltage at the terminals [V]
	double TerminalVoltage(double generatorRpm, double armatureCurrent) const;
	// the losses which don't go with the load [W]
	double ConstantLoss(double generatorRpm) const;
	// the power the generator takes from the crankshaft [W], giving the current at the revolutions of the generator
	double ShaftPower(double generatorRpm, double armatureCurrent) const;

	// the temperature of the armature follows the heat of its current, in the air of Ambient [deg C], cooled Cooling times
	// as well as at the continuous rating
	void Heat(double armatureCurrent, double ambient, double dt, double cooling = 1.0);
	// the resistance of the series winding [ohm] at its temperature now
	double SeriesWindingResistance() const;
	// the losses of the iron and the bearings [W] by the electromotive force, GeneratorIronLoss:
	double IronLoss(double generatorRpm, double armatureCurrent) const;

	double FieldCurrent() const { return fieldCurrent; }
	double ShuntCurrent() const { return shuntCurrent; }
	double Temperature() const { return temperature; }

	// the state of the generator, for a snapshot
	struct State
	{
		double fieldCurrent{0.0};
		double shuntCurrent{0.0};
		double temperature{20.0};
	};
	State Save() const { return {fieldCurrent, shuntCurrent, temperature}; }
	void Restore(State const &saved);

  private:
	// the resistance of the separate winding at the temperature it runs at [ohm]
	double fieldWindingResistance() const;
	// that of the circuit of the shunt winding [ohm]; 0, no shunt winding
	double shuntCircuitResistance(bool excited) const;
	// the slope of the electromotive force at RatedSpeed by the excitation [V / A]
	double ratedEmfSlope(double ampereturns) const;

	double fieldCurrent{0.0}; // of the separate winding [A]
	double shuntCurrent{0.0}; // of the shunt winding [A]
	double temperature{20.0}; // of the armature [deg C]
};

// the generator at its revolutions, as the groups of motors take it (seriesmotorgroups.h)
class GeneratorSource final : public VoltageSource
{
  public:
	GeneratorSource(CompoundGenerator const &source, double const rpm) : generator{&source}, generatorRpm{rpm} {}
	double Voltage(double const current) const override { return generator->TerminalVoltage(generatorRpm, current); }
	double Slope(double const current) const override { return generator->EmfSlope(generatorRpm, current) - generator->ArmatureResistance(); }
	double OpenVoltage() const override { return generator->Emf(generatorRpm, 0.0); }

  private:
	CompoundGenerator const *generator;
	double generatorRpm;
};

} // namespace physics::st43
