/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the main circuit of the ST44 (M62) as physics::Vehicle takes it (dieselelectricmaincircuit.h): the excitation of its
// generator by an amplistat and its selective node (DEExcitation:, selectiveexcitation.h), a branch and a current for
// each of its motors (DEMotors:, tractioncircuit.h) and the settings of its positions (DEExcitationSettings: ...
// END-DXS), its step by what the vehicle gives it, and its record of a snapshot. it takes part in the vehicle's own drive
// as it did when it was a part of physics::Vehicle (InVehicleDrive()): the protections of the engine, the starter, the
// cooling and the relays of field shunting by U/I of the generator (RelayType=4) stay the vehicle's
// (physics/components/selective.cpp)

#pragma once

#include <array>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "physics/components/dieselelectricmaincircuit.h"
#include "physics/components/st44/selectiveexcitation.h"
#include "physics/components/st44/tractioncircuit.h"

namespace physics::st44
{

class MainCircuit final : public DieselElectricMainCircuit
{
  public:
	// the line of the .fiz begins a section of its own, which makes a vehicle's circuit this one
	static bool Decides(std::string const &line);
	// the section of this circuit the line begins
	static Section SectionOf(std::string const &line);
	// the end of a list of this circuit
	static bool EndsList(std::string const &line);

	std::unique_ptr<DieselElectricMainCircuit> Clone() const override { return std::make_unique<MainCircuit>(*this); }
	Section FindSection(std::string const &line) const override { return SectionOf(line); }
	void ReadSection(std::string const &line) override;
	bool IsListEnd(std::string const &line) const override { return EndsList(line); }
	void ReadListRow(std::string const &line) override;
	void Complete(Definition const &vehicle) override;
	bool IsDefined() const override { return excitation.config.enabled && motors.config.enabled; }

	void Update(Inputs const &in) override;
	double Current() const override { return motors.Current(); }
	double Voltage() const override { return motors.Voltage(); }
	double GreatestMotorCurrent() const override;
	// the ammeter of the desk shows the current of the generator, whichever it is
	double AmmeterCurrent(int /*ammeter*/) const override;
	std::size_t Motors() const override { return motorCount; }
	double MotorMoment(std::size_t index) const override;
	double ShaftPower() const override;
	int Stage() const override { return stage; }
	bool IsIdleForced() const override { return false; }
	bool IsEngineHeldIdling() const override { return false; }
	bool IsOvercurrentTripped() const override { return false; }

	bool InVehicleDrive() const override { return true; }
	// the current of the generator, which the overcurrent relay and the relays of field shunting by U/I go by
	double VehicleCurrent() const override { return motors.Current(); }
	// the generator by its electromagnetic power and its losses at the revolutions
	double ShaftPowerAt(double revolutions) const override;
	// the exciter turns with the engine, and takes what it gives the field
	double ExciterPower() const override;
	// the powered wheelsets carry the tractive force as their motors give it, of whatever sign: the forces of the powered
	// ones, divided by their sum
	double ShareForce(std::span<double> forces, int poweredAxles) const override;
	bool HasEmergencyExcitation() const override { return IsDefined(); }

	std::string_view RecordName() const override { return "dieselcircuit"; }
	std::vector<double> SaveNumbers() const override;
	Numbers NumbersOf(std::span<double const> numbers) const override;
	void RestoreNumbers(std::span<double const> numbers) override;

	// the parts
	SelectiveExcitation const &Excitation() const { return excitation; }
	TractionCircuit const &MotorCircuit() const { return motors; }
	// for the tests: the circuit set otherwise, without its slip relays for a test of the generator on a resistor say
	TractionCircuit &CircuitForTest() { return motors; }
	// the windings of the generator and the motors at the temperature, for a test at the reference of their
	// characteristics [degrees C]
	void SetTemperatureForTest(double value);
	// the shaft power the load regulator holds at the position [kW], from DEExcitationSettings, on all the motors or on
	// part of them
	double SetPower(int position, bool partMotors) const;

	// the numbers of its state in a snapshot: the amplistat and the exciter, then the generator's temperature, its slip
	// relays, the count of the motors, their currents and temperatures, and the voltage, the current and the electromotive
	// force of the generator
	static constexpr std::size_t excitationNumbers{5};
	static constexpr std::size_t circuitScalars{3};
	static constexpr std::size_t generatorNumbers{3};

  private:
	SelectiveExcitation excitation;
	TractionCircuit motors;
	// DEExcitationSettings: the shaft power of the load regulator on all the motors and on part of them [kW], by the
	// position
	std::array<double, SelectiveExcitation::positions> setPower{};
	std::array<double, SelectiveExcitation::positions> setPowerEmergency{};
	std::size_t motorCount{0}; // of the wheelsets, each with its motor
	int stage{0}; // of field shunting, as the vehicle's relays set it
	double revolutions{0.0}; // of the engine at the last step [1/s]
	bool settingsList{false}; // DEExcitationSettings: being read
	int listLine{0};
};

} // namespace physics::st44
