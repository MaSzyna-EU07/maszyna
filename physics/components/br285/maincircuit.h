/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the main circuit of the BR 285 (Bombardier TRAXX F140 DE) as physics::Vehicle takes it (dieselelectricmaincircuit.h):
// a diesel engine with a synchronous generator on a diode rectifier, a DC link (dclink.h), two traction converters, one
// for the two asynchronous motors of each bogie, and the control of the drive (TraxxDrive:, TraxxLoadLine: ... END-TLL,
// tractioncontroller.h), which takes a tractive effort from the integrated controller and sets the revolutions of the
// engine itself by the power it needs (TakesEffort()). with the effort under 0 the motors brake, and what they give the
// DC link over the needs of the auxiliaries goes to the braking resistor (TraxxBrakeResistor:, brakingresistor.h); they
// brake by the train brake too, and the friction brake of the vehicle then gives only what they leave. the control of
// the slip (TraxxSlipControl:, slipcontroller.h) takes the force of a bogie back while its wheelsets slip, and asks for
// sand. the motors and the converters warm (TraxxMotors:, motorheat.h; TraxxInverters:, inverterheat.h): hot motors
// have the force of the drive taken back, a converter too hot switches its bogie off until it has cooled. the discs of
// the friction brake warm by the power it gives (TraxxBrakeDiscs:, discheat.h), and hot they take a share of its
// friction. there
// is no table of the positions (WWList) and no drive by it: left undefined the circuit gives no force. the engine itself,
// its governor and its cooling stay the vehicle's

#pragma once

#include <array>
#include <cstddef>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "physics/components/br285/brakingresistor.h"
#include "physics/components/br285/dclink.h"
#include "physics/components/br285/discheat.h"
#include "physics/components/br285/enginecooling.h"
#include "physics/components/br285/inverterheat.h"
#include "physics/components/br285/motorheat.h"
#include "physics/components/br285/slipcontroller.h"
#include "physics/components/br285/tractioncontroller.h"
#include "physics/components/dieselelectricmaincircuit.h"

namespace physics::br285
{

class MainCircuit final : public DieselElectricMainCircuit
{
  public:
	// what TraxxDrive: gives besides the definitions of the parts, the numbers those of the file alone: 0, the key isn't
	// there, and without an efficiency the circuit is left undefined
	struct Config
	{
		double converterEfficiency{0.0}; // EtaConv, of a traction converter, over 0 to 1
		double motorEfficiency{0.0}; // EtaMotor, of a traction motor, over 0 to 1
		// what the auxiliaries take from the DC link [W]: AuxPower all the time, ConverterPower the pumps and the fans of
		// the converters, and the fans of the traction motors, MotorFanHigh with the force over MotorFanForce [N], else
		// MotorFanLow
		double auxiliaryPower{0.0};
		double converterPower{0.0};
		double motorFanHigh{0.0};
		double motorFanLow{0.0};
		double motorFanForce{0.0};
		// CompressorDraw: what the compressor of the main reservoir takes from the DC link through the auxiliary
		// converter while it runs [W]
		double compressorDraw{0.0};
		// OverspeedBrakeSpeed: the speed over which the train protection vents the brake pipe, for as long as the
		// vehicle stays over it [m/s]; 0, the key isn't there: it doesn't
		double overspeedBrakeSpeed{0.0};
		// RatedMoment [N m] and PhaseCurrent [A] of TraxxMotors:, together: the current of a phase of a traction motor
		// at that moment at its shaft, which it takes in proportion to its moment; 0, the keys aren't there: the current
		// of a motor shown is its share of what the traction converters take from the DC link
		double ratedMoment{0.0};
		double phaseCurrent{0.0};
	};
	Config config; // written only by the reader of the .fiz

	// the line of the .fiz begins a section of its own, which makes a vehicle's circuit this one
	static bool Decides(std::string_view line);
	// the section of this circuit the line begins
	static Section SectionOf(std::string const &line);
	// the end of a list of this circuit
	static bool EndsList(std::string_view line);

	std::unique_ptr<DieselElectricMainCircuit> Clone() const override { return std::make_unique<MainCircuit>(*this); }
	Section FindSection(std::string const &line) const override { return SectionOf(line); }
	void ReadSection(std::string const &line) override;
	bool IsListEnd(std::string const &line) const override { return EndsList(line); }
	void ReadListRow(std::string const &line) override;
	void Complete(Definition const &vehicle) override;
	bool IsDefined() const override { return defined; }

	void Update(Inputs const &in) override;
	// of the DC link: what the rectifier gives it
	double Current() const override { return link.Current(); }
	double Voltage() const override { return link.Voltage(); }
	// of a phase of the motor with the greatest moment, by RatedMoment and PhaseCurrent, under 0 while the motors give
	// the power back; without the keys, of the DC link, the share of a motor in what the traction converters take
	double GreatestMotorCurrent() const override;
	// what the traction converter of a bogie takes from the DC link: 1, of the first one, 2, of the second; 0, both
	// of them; any other, nothing
	double AmmeterCurrent(int ammeter) const override;
	std::size_t Motors() const override { return motorCount; }
	double MotorMoment(std::size_t index) const override;
	double ShaftPower() const override { return shaftPower; }
	int Stage() const override { return 0; }
	bool IsIdleForced() const override { return false; }
	bool IsEngineHeldIdling() const override { return false; }
	bool IsOvercurrentTripped() const override { return false; }

	bool TakesEffort() const override { return true; }
	// the revolutions of the first row of TraxxLoadLine: at least; without a row there are no idling revolutions and
	// the engine isn't run
	double TargetRevolutions() const override;
	double IdleRevolutions() const override { return controller.config.loadLine.Idle(); }
	double RatedRevolutions() const override { return controller.config.loadLine.Rated(); }
	bool IsDynamicBraking() const override { return controller.IsBraking(); }
	int BrakingResistorFanStage() const override { return static_cast<int>(resistor.FanState()); }
	double BlendedBrakeForce() const override;
	bool BrakesForOverspeed() const override { return overspeedBraking; }
	bool IsTractionHeldByBrakeHandle() const override { return controller.IsHandleLocked(); }
	bool IsDynamicBrakePrecedenceOff() const override { return controller.IsEDPriorityOff(); }
	// the water of the engine over LoadSheddingWaterTemperature idles it (A)
	bool GuardsEngine() const override { return true; }
	// the control of the slip asks for sand
	bool SandRequested() const override { return slipControl.IsSanding(); }
	// for the screens of the cab: the share of its rated power the engine may give (engine_power_limit), the
	// temperatures of the traction motors, of the converters of the two bogies and of the braking resistor (t_motor,
	// t_inverter1, t_inverter2, t_brake_resistor [deg C]), the fan of the resistor (brake_resistor_fan: 0 standing, 1
	// slow, 2 fast) and the slip of the two bogies the control of the slip went by (slip_bogie1, slip_bogie2 [km/h])
	std::vector<Indication> Indications() const override;
	// for the row of the force of the cab: the force the control asks for (traction, or the dynamic brake under 0), the
	// force at the rims the motors give, the force at full effort at the speed, of the dynamic brake while the motors
	// brake and of traction else, and what the rectifier gives the DC link
	std::optional<DriveIndication> DriveIndications(double speed) const override;
	// the discs of the friction brake, with TraxxBrakeDiscs:, whatever the drive does
	void UpdateBrakeHeat(BrakeHeatInputs const &in) override;
	double BrakeHeatFactor() const override { return discHeat.FrictionShare(); }

	std::string_view RecordName() const override { return "dieselcircuit"; }
	std::vector<double> SaveNumbers() const override;
	Numbers NumbersOf(std::span<double const> numbers) const override;
	void RestoreNumbers(std::span<double const> numbers) override;

	// the parts
	TractionController const &Controller() const { return controller; }
	DcLink const &Link() const { return link; }
	BrakingResistor const &Resistor() const { return resistor; }
	SlipController const &SlipControl() const { return slipControl; }
	MotorHeat const &MotorsHeat() const { return motorHeat; }
	InverterHeat const &InvertersHeat() const { return inverterHeat; }
	DiscHeat const &DiscsHeat() const { return discHeat; }
	// the cooling of the engine, with TraxxCooling:, in place of the vehicle's (Engine: CoolingModel)
	physics::EngineCooling *OwnCooling() override { return cooling.config.enabled ? &cooling : nullptr; }
	physics::EngineCooling const *OwnCooling() const override { return cooling.config.enabled ? &cooling : nullptr; }
	EngineCooling const &Cooling() const { return cooling; }
	// the emergency start, with EmergencyStartTime and EmergencyStartTemp of TraxxDrive:
	void UpdateStart(bool requested, double dt) override;
	bool StartsCold(double water) const override;
	// the sand before the outer wheelsets, with SandMu0Gain and SandMu0GainTrailing of TraxxSlipControl:
	SandGains Sand() const override { return sand; }
	// the share of the force of the control the motors give at the rims, by what the control of the slip lets each
	// bogie have, 0 to 1. the motors of a bogie whose converter is off give nothing, and the others the whole force of
	// the control, which their envelope holds to their share
	double ForceShare() const;
	// what the auxiliaries take from the DC link with the force at the rims given, without the fans of the braking
	// resistor and the compressor [W]
	double AuxiliaryPower(double force) const;

	// the temperature of the branches of the braking resistor set [deg C], for a test
	void SetResistorTemperatureForTest(double value) { resistor.SetTemperatureForTest(value); }
	// the temperature of the traction motors set [deg C], for a test
	void SetMotorTemperatureForTest(double value) { motorHeat.SetTemperatureForTest(value); }
	// the temperature of the converter of a bogie set [deg C], for a test: over its TripTemp it switches its bogie off
	void SetInverterTemperatureForTest(std::size_t bogie, double value);
	// the cooling of the converters working or not, for a test: the vehicle has nothing which stops it
	void SetInverterCoolingForTest(bool value) { invertersCooled = value; }
	// the temperatures of the faces and of the core of the brake discs set [deg C], for a test
	void SetDiscTemperatureForTest(double surface, double core) { discHeat.SetTemperatureForTest(surface, core); }
	// the temperatures of the water of the engine with its block, of the oil and of the water of the second circuit set
	// [deg C], for a test in the conditions of a measurement
	void SetCoolingForTest(double water, double oil, double oilWater);

	// the numbers of its state in a snapshot: the force and the revolutions set of the control, the power taken from the
	// shaft, the voltage and the two currents of the DC link, and of the braking resistor the temperature, the power,
	// the fan and whether the temperature is its own yet, and of the control again the force left to the friction brake,
	// the interlock of the main reservoir and the alarm of the charge air, and of the control of the slip the shares of
	// the two bogies, the sand, how long it is still held for and the effort it was asked for at; then the temperature of
	// the traction motors and whether it is their own yet, the temperatures of the two converters, whether each has its
	// bogie switched off and whether their temperatures are their own yet, of the control the engine held cold and the
	// share of the power the engine may give, the train protection braking for the speed, and the slips of the two
	// bogies the control of the slip went by; then of the brake discs the temperatures of the faces and of the core, and
	// whether they are their own yet, the interlock of the handle of the train brake and the precedence of the dynamic
	// brake with its button; then of the cooling of the engine the water, the oil, the water of the second circuit, the
	// fan, the two shutters, the charge air and the block
	static constexpr std::size_t snapshotNumbers{44};

  private:
	void readResistor(std::string const &line);
	void readSlipControl(std::string const &line);
	void readMotors(std::string const &line);
	void readInverters(std::string const &line);
	void readDiscs(std::string const &line);
	// the motors of the bogies whose converters drive
	std::size_t drivingMotors() const;
	// the bogie of a motor, whose converter feeds it
	std::size_t bogieOf(std::size_t motor) const;
	// a converter switched its bogie off since the share of the bogies was that given: the force at once that of the
	// bogies left
	void followBogies(double shareBefore);

	TractionController controller;
	DcLink link;
	BrakingResistor resistor;
	SlipController slipControl;
	MotorHeat motorHeat;
	InverterHeat inverterHeat;
	DiscHeat discHeat;
	EngineCooling cooling;
	bool resistorRead{false}; // TraxxBrakeResistor: read
	bool motorsRead{false}; // TraxxMotors: read
	bool invertersRead{false}; // TraxxInverters: read
	bool discsRead{false}; // TraxxBrakeDiscs: read
	bool invertersCooled{true};
	bool defined{false};
	bool loadLineList{false}; // TraxxLoadLine: being read
	bool slipList{false}; // TraxxSlipControl: being read
	int listLine{0};
	std::size_t motorCount{0}; // of the powered wheelsets, each with its motor
	// the moment at the shaft of a motor for a newton at the rim of its wheelset, without the losses of the gear [m], and
	// the efficiency of the gear
	double momentArm{0.0};
	double gearEfficiency{1.0};
	// of each motor at the last step [rad/s], in the direction the motors drive in: under 0, the vehicle rolls against the
	// reverser
	std::array<double, maxMotors> motorOmega{};
	double shaftPower{0.0}; // taken from the crankshaft at the last step [W]
	// the emergency start of the engine with its water too cold for it to start (WaterMinTemperature): the start held
	// EmergencyStartTime [s] starts it with its water no colder than EmergencyStartTemp [deg C]; 0, none. the start is
	// asked for at every step of the cab, which the steps of the physics may outnumber: asked again within
	// startHeldGap [s] it is held still
	SandGains sand;
	double emergencyStartTime{0.0};
	double emergencyStartTemperature{0.0};
	static constexpr double startHeldGap{0.5};
	double startHeld{0.0}; // how long the start has been asked for without a break of startHeldGap [s]
	double startGap{0.0}; // how long it hasn't been [s]
	bool overspeedBraking{false}; // over the speed of overspeedBrakeSpeed at the last step
};

} // namespace physics::br285
