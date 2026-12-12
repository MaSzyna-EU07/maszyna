/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the main circuit of a diesel-electric with its series motors in parallel on the generator, each branch on its own
// wheelset: the armature of the generator and every motor with its own current, electromotive force, field shunting,
// temperature and moment (section DEMotors: of the .fiz), as the ST44 (M62) has it: the generator GP-312 and six motors
// ED-107/ED-118 (E. Domański, Z. Ożóg, "Lokomotywy spalinowe serii ST44", WKiŁ 1984, ch. 5).
//
//   U = E - Rg(T) I - dUg,  I = sum Ik
//   L dIk/dt = U - kPhi(F) wk - (Ra + alpha Rf)(T) Ik - dUm,  F = alpha Ik
//   Mk = kPhi(F) Ik - Pconst / wk
// the magnetisation of a motor kPhi(F) = A tanh(F/B) + C F [N m/A] is that of its full field (fig. 5-9); alpha the share of
// the current in the field at a stage of shunting. the branches are integrated implicitly, the electromotive force
// linearised in the current, so a step of the vehicle holds however stiff the motors are at speed.
// the slip relays compare the voltages of the bridges of pairs of motors: the drop on their fields; a pair with a branch
// open, running on part of the motors, has none.
// held by physics::Vehicle as tractionCircuit. the definition in `config`, the state behind queries and operations

#pragma once

#include <array>
#include <cstddef>
#include <span>
#include <vector>

namespace physics
{

class TractionCircuit
{
  public:
	struct Config
	{
		bool enabled{false}; // the section DEMotors:
		// the magnetisation of a motor at full field
		double fluxA{4.4895};
		double fluxB{250.2};
		double fluxC{0.003474};
		// the field at each stage of shunting, 0 full: given outright (FieldShare), or, where the resistances of the shunts are
		// given (ShuntRes), as they divide the current with the field at its temperature
		std::array<double, 3> fieldShare{1.0, 0.486, 0.281};
		std::array<double, 3> shuntResistance{0.0, 0.0, 0.0}; // [ohm], 0 none
		// the resistances at 15 degrees [ohm]: armature with the interpoles, the field
		double armatureResistance{0.02112};
		double fieldResistance{0.0105};
		double inductance{0.0045}; // of a branch [H]
		double brushDrop{2.0}; // of a motor [V]
		double constantLoss{7000.0}; // of a motor, iron, friction and windage, from MinLossRpm on [W]
		double minLossRpm{300.0};
		// the generator: the resistance of its armature with the interpoles at 20 degrees [ohm], its brushes [V], its
		// constant losses at GeneratorRpm and 500 V [W]
		double generatorResistance{0.0019};
		double generatorBrushDrop{2.0};
		double generatorConstantLoss{30000.0};
		double generatorRpm{750.0};
		// the temperatures: the heat capacity of a motor [J/K] and its time constant [s], those of the generator
		double motorCapacity{499100.0};
		double motorTime{3600.0};
		double generatorCapacity{1021200.0};
		double generatorConductance{1600.0}; // [W/K]
		// the slip relays: the voltage of the bridge of a pair they pick up at [V], the share of it they drop out at
		double slipRelayVoltage{0.0}; // 0, none
		double slipRelayReturn{0.85};
	};
	Config config;

	// the most motors a circuit has
	static constexpr std::size_t maxMotors{12};
	// the current of a branch under which it is taken as none [A]
	static constexpr double smallestCurrent{0.5};
	// how fast the current of an open branch dies away through its arc chute [s]
	static constexpr double openTime{0.02};

	// what a step goes by
	struct Inputs
	{
		double emf{0.0}; // of the generator [V]
		double generatorRpm{0.0};
		std::span<bool const> closed; // the line contactor of each motor
		std::span<double const> omega; // the angular speed of each motor in the direction it drives [rad/s]
		int stage{0}; // of field shunting
		double ambient{20.0}; // of the air cooling the machines [degrees C]
		double dt{0.0};
	};
	// a step: the moments of the motors [N m] in the direction they drive
	std::span<double const> Update(Inputs const &In);

	// the motors as cold and without current, at the temperature
	void Reset(std::size_t Motors, double Temperature);

	double Voltage() const { return voltage; } // of the generator [V]
	double Current() const { return current; } // of the generator [A]
	std::span<double const> Currents() const { return currents; }
	std::span<double const> Moments() const { return moments; }
	std::span<double const> Temperatures() const { return temperatures; }
	double GeneratorTemperature() const { return generatorTemperature; }
	// the moment the generator takes from the shaft at the speed [N m]: its electromagnetic power and constant losses
	double GeneratorMoment(double Omega) const;
	// the electromagnetic power of the generator [W]
	double ElectromagneticPower() const { return emf * current; }
	// the slip relays picked up
	bool IsSlipping() const { return slipping; }
	// the magnetisation of a motor at the current and the stage [N m/A]
	// the flux kPhi [Nm/A] of a motor at the current, the stage and the temperature of its field
	double Flux(double Current, int Stage, double Temperature) const;
	// the resistance of a branch at the stage and temperature [ohm]
	double BranchResistance(int Stage, double Temperature) const;
	// the resistance of the field at the stage and temperature, its shunt in parallel [ohm]
	double FieldResistance(int Stage, double Temperature) const;

	struct State
	{
		std::vector<double> currents;
		std::vector<double> temperatures;
		double generatorTemperature{20.0};
		bool slipping{false};
		// of the generator, which the excitation goes by in the next step
		double voltage{0.0};
		double current{0.0};
		double emf{0.0};
	};
	State Save() const { return {currents, temperatures, generatorTemperature, slipping, voltage, current, emf}; }
	void Restore(State const &Saved);

  private:
	void updateSlipRelays(int Stage, std::span<bool const> Closed);
	void updateTemperatures(double Ambient, int Stage, double Dt);
	double share(int Stage, double Temperature) const;

	std::vector<double> currents;
	std::vector<double> moments;
	std::vector<double> temperatures;
	double generatorTemperature{20.0};
	double voltage{0.0};
	double current{0.0};
	double emf{0.0};
	double generatorRpm{0.0};
	bool slipping{false};
};

} // namespace physics
