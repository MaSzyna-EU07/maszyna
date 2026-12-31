/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the excitation of the main generator of a diesel-electric by a magnetic amplifier, its selective node and the load
// regulator of the engine governor, as the ST44 (M62) has it (E. Domański, Z. Ożóg, "Lokomotywy spalinowe serii ST44",
// WKiŁ 1984, ch. 6, 7 and 11), section DEExcitation: of the .fiz.
//
// the amplistat AW-3A compares the setting of its winding fed from the tachometric block, which goes with the speed of
// the engine (and from position 4 on, less what the winding fed from the inductive transmitter ID of the load regulator
// takes), with the greater of the signals of its voltage and current transformers (the selective node,
// F = max(U, r I, c (U + r I))). its output feeds the magnetising winding of the exciter W-600 against its demagnetising
// one; the exciter, driven by the engine, feeds the field of the generator GP-312, whose electromotive force goes with the
// field and the speed of the engine. the stabilising transformer TS feeds the rate of the voltage of the exciter back.
// held steady, the amplistat gives the generator three pieces of its characteristic: U = s, U = s/c - r I and I = s/r.
// the hyperbola of the power comes from the load regulator: the governor's plunger moves the core of ID in when its rack
// is over the rack set for the position, out when under, so the excitation holds the engine at its set load.
// held by st44::MainCircuit (maincircuit.h). the definition in `config`, the state behind queries and operations

#pragma once

#include <array>
#include <cstddef>

namespace physics::st44
{

class SelectiveExcitation
{
  public:
	static constexpr std::size_t positions{33}; // as DElist

	struct Config
	{
		bool enabled{false}; // the section DEExcitation: with SelectiveExcitation=Yes
		// the selective node: the ratio of the voltage to the current of its limits [V/A] and the share of its sloping piece
		double currentRatio{0.0926}; // r
		double slope{0.717}; // c
		// the setting by the tachometric block from position SettingFromPosition on: s = SettingA + SettingB n [V, rpm]
		double settingA{-182.9};
		double settingB{1.0095};
		int settingFromPosition{4};
		// the setting of the positions under it [V] at the revolutions of their own, going with the speed of the engine
		std::array<double, positions> lowSettings{};
		struct Regulator
		{
			// the share of the setting the regulating winding takes with the core of ID all in
			double share{0.187};
			int fromPosition{4}; // the load regulator works from it on (RU10)
			double time{6.0}; // of the whole stroke of ID [s]
			double deadBand{0.01}; // of the rack set, the share it doesn't move for
		};
		Regulator regulator;
		struct Amplistat
		{
			// the amplistat: its least and greatest output [A], its bias [A], the gain [A/V] and its time constant with the
			// field of the exciter [s]
			double outputMin{0.5};
			double outputMax{8.5};
			double bias{4.25};
			double gain{0.25};
			double time{0.15};
		};
		Amplistat amplistat;
		struct Stabiliser
		{
			// the stabilising transformer: its gain [A/(V/s)] and time constant [s]
			double gain{0.12};
			double time{0.3};
		};
		Stabiliser stabiliser;
		struct Exciter
		{
			// the exciter: the turns of its magnetising and demagnetising windings, the current of the latter [A], its
			// electromotive force E = ExciterEmf tanh(AT/ExciterAT) at ExciterRpm, the speed ratio to the engine, the resistance
			// of its armature [ohm]
			double magnetisingTurns{188.0};
			double demagnetisingTurns{140.0};
			double demagnetisingCurrent{1.3};
			double emf{240.0};
			double ampereTurns{1200.0};
			double rpm{1800.0};
			double ratio{2.408};
			double resistance{0.08};
		};
		Exciter exciter;
		// the field of the generator: its resistance at 20 degrees [ohm] and time constant there [s]
		double fieldResistance{1.2};
		double fieldTime{0.9};
		// the electromotive force of the generator at GeneratorRpm: E = EmfA tanh(If/EmfB) + EmfC If [V, A]
		double emfA{687.5};
		double emfB{120.0};
		double emfC{0.8};
		double generatorRpm{750.0};
		struct Emergency
		{
			// the emergency excitation: the magnetising current from the 75 V circuit through its resistor [A], on the first
			// positions and on the others
			double low{1.0};
			double high{4.6};
			int lowPositions{2};
		};
		Emergency emergency;
	};
	Config config;

	// the longest step of the integration [s]
	static constexpr double maxStep{0.002};

	// what a step goes by
	struct Inputs
	{
		int position{0}; // of the controller; 0, no setting
		double engineRpm{0.0};
		double positionRpm{0.0}; // the revolutions set at the position, which the settings of the first positions go by
		double voltage{0.0}; // of the generator [V]
		double current{0.0}; // of the generator [A]
		bool excited{false}; // the contactors of the excitation closed, nothing taking it away
		bool emergency{false}; // the emergency excitation switched on: the amplistat left out
		double fieldTemperature{20.0}; // of the field of the generator [degrees C]
		// the load regulator: the rack of the governor now and that set for the position, 0..1; a set rack under 0, none
		double rack{0.0};
		double setRack{-1.0};
		double dt{0.0}; // [s]
	};
	// a step: the electromotive force of the generator [V]
	double Update(Inputs const &In);

	// the setting of the amplistat at the position, the revolutions, those of the position and the core of ID [V]
	double Setting(int Position, double EngineRpm, double PositionRpm, double Core) const;
	// the electromotive force of the generator at the field current and the revolutions [V]
	double Emf(double FieldCurrent, double EngineRpm) const;

	double Output() const { return output; } // of the amplistat [A]
	double FieldCurrent() const { return fieldCurrent; } // of the generator [A]
	double ExciterVoltage() const { return exciterVoltage; } // [V]
	double Core() const { return core; } // of ID, 1 out (the most excitation), 0 in
	double SettingNow() const { return setting; } // [V]
	double Signal() const { return signal; } // of the selective node [V]
	double ElectromotiveForce() const { return emf; } // of the generator [V]
	// the power the exciter takes from the shaft [W]
	double ExciterPower() const;

	struct State
	{
		double output{0.0};
		double fieldCurrent{0.0};
		double exciterVoltage{0.0};
		double stabilising{0.0};
		double core{1.0};
	};
	State Save() const { return {output, fieldCurrent, exciterVoltage, stabilising, core}; }
	void Restore(State const &Saved);

  private:
	void updateRegulator(Inputs const &In);
	// the magnetising current of the emergency excitation at the position [A]
	double emergencyOutput(int Position) const;

	double output{0.0};
	double fieldCurrent{0.0};
	double exciterVoltage{0.0};
	double stabilising{0.0}; // the rate of the voltage of the exciter through TS [V/s]
	double core{1.0};
	double setting{0.0};
	double signal{0.0};
	double emf{0.0};
};

} // namespace physics::st44
