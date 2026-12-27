/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the excitation of the main generator of a diesel-electric by an exciter whose own fields a carbon-pile regulator
// shunts (Exciter:, ExciterMagnetisation:, PileRegulator:, TachoGenerator:, ExcitationSteps:), as the Ganz system of the
// SM41 (S. Bolewski, "Lokomotywy spalinowe serii SM40 i SM41", WKiL 1968, p. 110-128; "Obsluga i utrzymanie lokomotywy
// spalinowej serii SM41", COBiRTK 1966): the exciter 3EC 85/4 feeds the separate winding of the generator. it has three
// windings: a separate one on a tap of the potentiometer the controller chooses for each position, across the battery; a
// shunt one on its own voltage; and one against them on the drop of the generator's series winding, which bends the
// voltage of the generator down with its current. a series tachogenerator (UNc 7,3) driven by the engine, with a bias
// current from the battery for each position, feeds the coil of the regulator Fs: at its balance current the core stays
// where it is, over it the two carbon piles across the separate and the shunt winding are let loose and the excitation
// grows, under it they are pressed and it falls. the engine running faster than the position is meant to is so loaded
// until it slows down to it: each position holds its revolutions, and with the fill of its step of the engine's governor
// (dieselgovernor.h) its power.
// held by physics::sm41::DieselElectricCircuit as `excitation`. as the parts of the main circuit (maincircuit.h): the definition
// in `config`, the state behind queries and operations

#pragma once

#include <cstddef>
#include <vector>

#include "physics/components/groupedmotors/measuredcurve.h"

namespace physics::sm41
{

class ExciterRegulation
{
  public:
	// a point of a measured curve
	using CurvePoint = physics::CurvePoint;
	// ExcitationSteps:, what a position of the controller sets
	struct Step
	{
		bool contactors{false}; // the line contactors closed
		bool excited{false}; // the relays of the excitation picked up
		double tapResistance{0.0}; // of the potentiometer between its tap and the negative [ohm]
		double biasCurrent{0.0}; // from the battery into the coil of the regulator, at BatteryVoltage [A]
	};

	struct Config
	{
		// Exciter:
		double gearRatio{1.0}; // GearRatio, the revolutions of the exciter and the tachogenerator to those of the engine
		double ratedSpeed{2800.0}; // RatedSpeed, at which ExciterMagnetisation: is given [rpm]
		// ExciterMagnetisation:, the electromotive force at RatedSpeed [V] by the excitation [A of the separate winding]
		std::vector<CurvePoint> magnetisation;
		double armatureResistance{0.0}; // ArmatureRes, with the reaction of the armature [ohm]
		double separateResistance{0.0}; // SeparateRes, of the separate winding [ohm]
		struct ShuntWinding
		{
			double resistance{0.0}; // ShuntRes, of the shunt winding [ohm]
			double turns{0.0}; // ShuntTurns, the excitation an ampere of the shunt winding gives
			double seriesResistor{0.0}; // ShuntSeriesRes, between the armature and FeedbackRes [ohm]
			double openResistor{0.0}; // ShuntOpenRes, in series with the shunt winding with the excitation off [ohm]
		};
		ShuntWinding shunt;
		// SeriesConductance: the excitation the winding against the others takes away for a volt of the drop on the series
		// winding of the main generator [A / V]
		double seriesConductance{0.0};
		double fieldTime{0.25}; // FieldTime, of the field of the exciter [s]
		double rectifierDrop{0.6}; // RectifierDrop, of a blocking rectifier [V]
		double potentiometer{0.0}; // Potentiometer, the whole of it, across the battery [ohm]
		double separateSeriesResistor{0.0}; // SeparateSeriesRes, between the tap and the separate winding [ohm]
		// SlipRes, put in there by the wheel-slip relay and with a group of motors out: about half the current [ohm]
		double slipResistor{0.0};
		// FeedbackRes, between that and the negative: its drop feeds the separate winding through a rectifier where it is over
		// the voltage of the tap [ohm]
		double feedbackResistor{0.0};
		double efficiency{0.75}; // Efficiency, of the exciter
		double batteryVoltage{26.0}; // BatteryVoltage, the bias currents are given at [V]
		struct PileRegulator
		{
			// PileRegulator:
			double balanceCurrent{4.0}; // BalanceCurrent, of the coil, at which the core stays where it is [A]
			double travelTime{4.0}; // TravelTime, of the whole stroke with the coil 1 A off its balance [s]
			// Compliance: the piles answer the force of the coil at once, before the oil damper lets the core move: the stroke
			// an ampere off the balance is worth
			double compliance{0.0};
			double minResistance{4.0}; // PileMinRes, of a pile pressed [ohm]
			double maxResistance{150.0}; // PileMaxRes, of a pile let loose [ohm]
		};
		PileRegulator pile;
		struct TachoGenerator
		{
			// TachoGenerator:, its electromotive force for a revolution a minute [V / rpm] by its current [A]
			std::vector<CurvePoint> flux;
			double resistance{0.0}; // TachoRes, of the tachogenerator, its resistors and the coil together [ohm]
		};
		TachoGenerator tacho;
		std::vector<Step> steps; // ExcitationSteps:, from position 0 on
	};
	Config config;

	// the most the current of the tachogenerator is looked for up to [A]
	static constexpr double mostTachoCurrent{8.0};
	// the electromotive force the residual field of the exciter loses for an ampere of excitation turned round [V / A]
	static constexpr double reversalSlope{90.0};

	bool IsDefined() const { return config.magnetisation.size() > 1 && config.tacho.flux.size() > 1 && false == config.steps.empty() && config.potentiometer > 0.0; }
	// what the position of the controller sets; past the last one, that
	Step const &StepOf(int position) const;
	// the first position which closes the line contactors; 1 without steps
	int ContactorsPosition() const;

	// what a step goes by
	struct Inputs
	{
		int position{0}; // of the controller
		bool excited{false}; // the relays of the excitation picked up: the position asks for it and nothing holds it off
		double engineRpm{0.0};
		double batteryVoltage{26.0}; // [V]
		double generatorFieldCurrent{0.0}; // of the separate winding of the main generator, which the exciter carries [A]
		double generatorCurrent{0.0}; // of the main generator [A]
		double seriesWindingResistance{0.0}; // of the main generator, at its temperature [ohm]
		bool slipResistor{false}; // SlipRes in the circuit
		bool regulatorOut{false}; // the regulator disconnected (the manual control): the piles carry nothing
		double dt{0.0}; // [s]
	};
	// a step: the voltage of the exciter after it [V]
	double Update(Inputs const &in);

	// the voltage of the exciter [V]
	double Voltage() const { return voltage; }
	// the power the exciter takes from the engine [W], carrying the current of the generator's separate winding [A]
	double ShaftPower(double const generatorFieldCurrent) const { return voltage * (generatorFieldCurrent + shuntBranchCurrent) / config.efficiency; }
	// the current of the tachogenerator at the revolutions of the engine [A]
	double TachoCurrent(double engineRpm) const;
	// the current of the coil of the regulator [A]
	double CoilCurrent() const { return coilCurrent; }
	// the stroke of the piles, 0 pressed to 1 let loose: of the core, and with the compliance of the piles
	double Stroke() const { return stroke; }
	double EffectiveStroke() const { return effectiveStroke; }
	// the currents of the windings of the exciter [A]
	double SeparateCurrent() const { return separateCurrent; }
	double ShuntCurrent() const { return shuntCurrent; }
	double SeriesExcitation() const { return seriesExcitation; }

	// the state, for a snapshot
	struct State
	{
		double stroke{0.0};
		double excitation{0.0};
		double shuntCurrent{0.0};
		double feedbackVoltage{0.0};
		double voltage{0.0};
		double shuntBranchCurrent{0.0};
	};
	State Save() const { return {stroke, excitation, shuntCurrent, feedbackVoltage, voltage, shuntBranchCurrent}; }
	void Restore(State const &saved);

  private:
	// the resistance of a pile at the stroke [ohm]
	double pileResistance(double at) const;
	// the regulator: the stroke of the piles after the step
	void updateRegulator(Inputs const &in);

	double stroke{0.0}; // of the core
	double effectiveStroke{0.0};
	double coilCurrent{0.0};
	double excitation{0.0}; // of the exciter, behind the time of its field [A of the separate winding]
	double separateCurrent{0.0};
	double shuntCurrent{0.0};
	double seriesExcitation{0.0};
	double feedbackVoltage{0.0}; // the drop on FeedbackRes [V]
	double voltage{0.0};
	double shuntBranchCurrent{0.0}; // of the armature into the shunt winding, its pile and their resistors [A]
};

} // namespace physics::sm41
