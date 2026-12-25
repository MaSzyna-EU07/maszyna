/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the main circuit of a diesel-electric put together of its own parts rather than of the tables of the positions, as
// physics::Vehicle sees it: what it gives the circuit each step, what it takes from it, and the sections of the .fiz and
// the record of a snapshot the circuit reads and writes itself. each model of such a circuit is a class of its own in a
// directory of its own (physics/components/st43/ and so on), so that a change to one leaves the others as they were;
// they share only the laws of the physics (seriesmotor.h, the shares of the tractive force of wheelsetadhesion.h).
// the models may name their sections alike (TractionMotor:, MotorGroups:, LoadSchedule: and so on), so the sections of a
// main circuit are kept until the whole .fiz is read; a section of its own then says which model the circuit is
// (MakeDieselElectricCircuit()), and that one reads them all. a vehicle holds the circuit as dieselMainCircuit; with the
// circuit defined it takes its current, voltage and force from it (DieselCircuitInCharge())

#pragma once

#include <array>
#include <cstddef>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace physics
{

class DieselGovernor;
class EngineCooling;

class DieselElectricMainCircuit
{
  public:
	// the traction motors a circuit may have, one on each powered wheelset
	static constexpr std::size_t maxMotors{8};
	// the tractive force under which the wheelsets carry it alike [N]
	static constexpr double leastSharedForce{100.0};

	virtual ~DieselElectricMainCircuit() = default;
	// a copy, for a copy of the vehicle
	virtual std::unique_ptr<DieselElectricMainCircuit> Clone() const = 0;

	// the definition

	// a section of the .fiz of the circuit: one of values, kept in the definition's lines by its name, or one whose rows
	// follow it until the end of its list
	enum class SectionKind
	{
		none,
		values,
		list
	};
	struct Section
	{
		SectionKind kind{SectionKind::none};
		std::string_view name; // of a section of values, as the definition's lines keep it
	};
	// the section the line begins, if it is one of the circuit
	virtual Section FindSection(std::string const &line) const = 0;
	// reads the line of a section FindSection() found; a list begun is read by ReadListRow() until IsListEnd()
	virtual void ReadSection(std::string const &line) = 0;
	// the end of the list being read
	virtual bool IsListEnd(std::string const &line) const = 0;
	virtual void ReadListRow(std::string const &line) = 0;
	// what the rest of the vehicle's definition gives the circuit to check itself by
	struct Definition
	{
		bool dieselElectric{false}; // EngineType=DieselElectric
		bool governor{false}; // DieselTorqueModel=Yes
		int poweredAxles{0};
		int positions{0}; // of the master controller, MainCtrlPosNo
		// the steps of the fill of a governor with a droop (GovernorDroop, DieselFillSteps:); 0, it has none
		std::size_t fillSteps{0};
		int wheelsets{0}; // all of them, powered or not
		// the transmission between a motor and its wheelset, which the vehicle puts the moments of the motors through
		// itself: the diameter of the wheels [m] (Wheels: D), the ratio and the efficiency of the gear (Engine: Trans,
		// TransEff)
		double wheelDiameter{0.0};
		double transmissionRatio{0.0};
		double transmissionEfficiency{1.0};
		// the pressures of the brake pipe with the train brake released and at its full service application [bar]
		// (Brake: HiPP, LoPP)
		double brakePipeHigh{0.0};
		double brakePipeLow{0.0};
		// the temperatures the heat of the engine starts with [deg C]: of its water, of its oil, of the water of its second
		// circuit
		double engineWater{20.0};
		double oil{20.0};
		double oilWater{20.0};
	};
	// the whole definition read: what the circuit misses of it is logged, and the circuit left undefined
	virtual void Complete(Definition const &vehicle) = 0;
	// all the parts of the circuit are there
	virtual bool IsDefined() const = 0;

	// a step

	struct Inputs
	{
		int position{0}; // of the controller, 0 with no power asked for
		bool contactors{false}; // the line contactors and the line breaker closed, the reverser set
		double engineRevolutions{0.0}; // [1/s]
		DieselGovernor const *governor{nullptr}; // the engine's governor and its curves
		// the revolutions of the engine on each position of the controller, from 0 to the last [rpm] (WWList)
		std::span<double const> positionRevolutions;
		// the revolutions the train heating raises the engine to while it is allowed, its HeatingRPM [rpm]; 0, it doesn't
		double heatingRevolutions{0.0};
		std::array<double, maxMotors> motorOmega{}; // of each motor [rad/s], in the direction the motors drive in
		int poweredAxles{0}; // those the disconnector leaves the motors of
		// what the protections of the vehicle see
		bool waterHot{false};
		bool oilHot{false};
		double brakePipePressure{0.0}; // [bar]
		bool securityBraking{false}; // the vigilance device or the cab signalling braking
		// the excitation taken away by the vehicle's own protection (the overspeed relay, the security system braking
		// with SecurityExcitationOff=Yes), which holds it until the controller is back at 0 itself
		bool excitationCut{false};
		bool blowers{true}; // the blowers of the motors running
		int stages{0}; // the stages of field shunting the driver lets in
		double ambient{20.0}; // [deg C]
		double dt{0.0}; // [s]
		// the effort of the vehicle's dynamic brake asked for (Engine: EDBrake), 0 to 1, for a circuit whose motors brake by
		// themselves (HasOwnDynamicBrake())
		double brakeDemand{0.0};
		// what some of the models take besides
		bool lineContactors{false}; // the line contactors closed and the fuse whole, whatever the line breaker and the reverser
		// the excitation held off while it lasts by the vehicle's own protections: the pressure switch, the pressure of the
		// oil of the engine, the load taken off by its temperatures
		bool excitationHeld{false};
		bool emergencyExcitation{false}; // the switch of the emergency excitation on the desk
		bool partMotors{false}; // the disconnector runs the vehicle on part of its motors
		int stage{0}; // of field shunting, as the vehicle's own relays set it
		// what a circuit which takes the effort set (TakesEffort()) goes by
		// the effort the integrated controller sets, -1 to 1 (under 0, braking); 0 with the line breaker open or the
		// reverser in neutral
		double effort{0.0};
		// of the vehicle [m/s] in the direction the reverser is set to, forwards with it in neutral
		double speed{0.0};
		// what the fan of the cooling (Cooling:) takes from the shaft of the engine [W]; 0 without CoolingModel=HeatBalance
		double radiatorFanPower{0.0};
		// the line breaker closed and the reverser set: the force of the circuit's motors acts on the vehicle
		bool driveReady{false};
		// the distributor valve of the vehicle's brake set to R
		bool rapidBrakeSetting{false};
		// what the compressor takes from the shaft of the engine, which the governor adds to the load of the circuit
		// itself (Engine: CompressorShaftPower) [W]
		double compressorShaftPower{0.0};
		// the pressure of the main reservoir [bar], the temperature of the water of the engine [deg C], and the handle
		// of the train brake at running or at the filling stroke
		double mainAirPressure{0.0};
		double engineWaterTemperature{0.0};
		bool brakeHandleRunning{true};
		// the charge air of the engine [deg C] (Cooling: ChargeAirRise); 0 without CoolingModel=HeatBalance
		double chargeAirTemperature{0.0};
		// the height of the track above the sea [m]; 0, as long as the sceneries give none
		double heightAboveSea{0.0};
		// the compressor of the main reservoir running
		bool compressorWorking{false};
		// the engine unloaded by its temperatures (LoadSheddingWaterTemperature and the like, GuardsEngine())
		bool engineLoadOff{false};
		// the button on the head of the handle of the train brake held: a universal brake button with ub_EDPriority
		bool edPriorityButton{false};
		// of a unit driven from another one, whose circuit says it (IsDynamicBrakePrecedenceOff()): the precedence of the
		// dynamic brake as it is set there, which the unit takes instead of going by the button itself
		std::optional<bool> deskPrecedenceOff;
	};
	virtual void Update(Inputs const &in) = 0;

	// the generator's current [A] and voltage [V] after the last step
	virtual double Current() const = 0;
	virtual double Voltage() const = 0;
	// the current of a traction motor: that of the one which carries the most [A]
	virtual double GreatestMotorCurrent() const = 0;
	// what an ammeter of the cab shows, by its number [A]
	virtual double AmmeterCurrent(int ammeter) const = 0;
	// the motors of the circuit, and the moment of each [N m] in the direction it drives in
	virtual std::size_t Motors() const = 0;
	virtual double MotorMoment(std::size_t index) const = 0;
	// the power the generator takes from the crankshaft [W]
	virtual double ShaftPower() const = 0;
	// the stage of field shunting, which the second controller shows
	virtual int Stage() const = 0;
	// a protection of the circuit holds the excitation off and the engine idling until the controller is back at 0
	virtual bool IsIdleForced() const = 0;
	// the engine held at idling, by a protection or otherwise
	virtual bool IsEngineHeldIdling() const = 0;
	// an overcurrent relay of the circuit tripped, which shows as the fuse
	virtual bool IsOvercurrentTripped() const = 0;
	// the current of a group of motors over which its overcurrent relay of the circuit trips [A]; 0, the circuit has no
	// such relays
	virtual double OvercurrentThreshold() const { return 0.0; }
	// the first position of the controller which closes the line contactors
	virtual int ContactorsPosition() const { return 1; }
	// the position of the controller a governor with steps of the fill goes by on the position given: lower while the
	// circuit holds the engine back
	virtual int EnginePosition(int const position) const { return position; }
	// the stop of the engine's rack the circuit sets, of the full fill
	virtual double RackLimit() const { return 1.0; }

	// what some of the models do otherwise than the rest

	// the circuit takes part in the vehicle's own drive of a diesel-electric, as the ST44 was written: it steps only with
	// the traction, not with the reverser in neutral; the speed of each motor is that of the wheels with the slip of its
	// wheelset against the mean of them; after it the vehicle's own overcurrent relay (by VehicleCurrent() and Imax) and
	// relays of field shunting act, whose stage it takes as Inputs::stage
	virtual bool InVehicleDrive() const { return false; }
	// the current the vehicle takes as that of its motors (Im): that of the motor which carries the most
	virtual double VehicleCurrent() const { return GreatestMotorCurrent(); }
	// the motors of the circuit brake the vehicle by themselves at the effort of Inputs::brakeDemand, their moments then
	// against the turning: the vehicle's dynamic brake (Engine: EDBrake) gives the effort only, not the force of its
	// EDBrakeFmax and EDBrakePmax
	virtual bool HasOwnDynamicBrake() const { return false; }
	// after the last step the motors brake
	virtual bool IsOwnDynamicBrakeOn() const { return false; }
	// the power the generator takes from the crankshaft at the revolutions the engine has now [1/s], without the exciter
	// [W]
	virtual double ShaftPowerAt(double /*revolutions*/) const { return ShaftPower(); }
	// the power an exciter driven by the engine takes from it, counted among the engine's own needs [W]
	virtual double ExciterPower() const { return 0.0; }
	// the forces of the motors at the rims of their wheelsets [N] made the shares of the tractive force each wheelset
	// carries: the share of each is its number divided by what this gives; 0, the powered wheelsets carry it alike. by
	// itself: the shares of the forces, divided by 1, where they are more than leastSharedForce and mostly of one sign
	virtual double ShareForce(std::span<double> forces, int poweredAxles) const;
	// the switch of the emergency excitation on the desk acts on the circuit
	virtual bool HasEmergencyExcitation() const { return false; }
	// the vehicle's protections of the engine (LoadShedding..., EngineOverspeedRpm) act on a vehicle of this circuit, as
	// they do on one with the emergency excitation
	virtual bool GuardsEngine() const { return false; }

	// a circuit driven by the effort set rather than by the positions of the controller

	// the circuit takes the effort of the integrated controller (EIMCtrlType over 0, Inputs::effort) and sets the
	// revolutions of the engine itself, with no table of the positions (WWList); the vehicle then never drives by that
	// table: with such a circuit left undefined it has no tractive force
	virtual bool TakesEffort() const { return false; }
	// of a circuit which takes the effort: the revolutions it sets the engine to after its last step, those of idling
	// before its first one and left undefined [rpm]
	virtual double TargetRevolutions() const { return 0.0; }
	// of a circuit which takes the effort: the idling and the rated revolutions of its engine [rpm]; 0, not known
	virtual double IdleRevolutions() const { return 0.0; }
	virtual double RatedRevolutions() const { return 0.0; }
	// of a circuit which takes the effort: its motors brake the vehicle, as the dynamic brake of the vehicle shows
	virtual bool IsDynamicBraking() const { return false; }
	// of a circuit which takes the effort: the fans of its braking resistor, 0 standing, 1 and up the speed they run at
	virtual int BrakingResistorFanStage() const { return 0; }
	// of a circuit which takes the effort, while its motors brake by the train brake: the force the friction brake of
	// the vehicle is left to give at the rims [N], which the vehicle holds the pressure of its distributor valve to;
	// under 0, the circuit leaves the friction brake alone
	virtual double BlendedBrakeForce() const { return -1.0; }
	// of a circuit which takes the effort: after its last step the vehicle is over the speed at which its train
	// protection vents the brake pipe, for as long as it stays over it
	virtual bool BrakesForOverspeed() const { return false; }
	// of a circuit which takes the effort: an interlock of its own holds the tractive force off from the handle of the
	// train brake set off running until the handle is back at running with the controller at 0
	virtual bool IsTractionHeldByBrakeHandle() const { return false; }
	// of a circuit which takes the effort: the precedence of its dynamic brake over the train brake is turned off, by the
	// button on the head of the brake handle
	virtual bool IsDynamicBrakePrecedenceOff() const { return false; }
	// of a circuit which takes the effort: after its last step its control of the slip asks for sand, which the vehicle
	// then gives as its automatic sanding
	virtual bool SandRequested() const { return false; }
	// the discs of the friction brake of a vehicle whose circuit has them warm by the power that brake gave at the last
	// step: the vehicle hands it every step, whatever the circuit does
	struct BrakeHeatInputs
	{
		double power{0.0}; // of the friction brake, at the rims [W]
		double speed{0.0}; // [m/s]
		double ambient{20.0}; // [deg C]
		double dt{0.0}; // [s]
	};
	virtual void UpdateBrakeHeat(BrakeHeatInputs const & /*in*/)
	{
		// a circuit without discs of its own has nothing to warm
	}
	// after UpdateBrakeHeat(): the share of their friction the pads keep by the heat of the discs, which the vehicle
	// gives its distributor valve; 1, they lose none
	virtual double BrakeHeatFactor() const { return 1.0; }
	// the cooling of the engine, where the circuit's type has one of its own (sections of its own of the .fiz), which the
	// vehicle steps and reads in place of its own of CoolingModel=HeatBalance; the circuit keeps it in its snapshot
	// record. nullptr, the vehicle's
	virtual EngineCooling *OwnCooling() { return nullptr; }
	virtual EngineCooling const *OwnCooling() const { return nullptr; }
	// a step of the start of the engine: asked for or not; a circuit whose type has an emergency start counts how long
	// it is held
	virtual void UpdateStart(bool /*requested*/, double /*dt*/)
	{
		// a circuit without an emergency start counts nothing
	}
	// the start held goes ahead with only the water of the engine too cold for it, at the temperature of the water
	// [deg C]: the emergency start of the circuit's type; none, the engine waits for its water
	virtual bool StartsCold(double /*water*/) const { return false; }
	// the sand as the circuit's type has it: with it mu0 at least gain times what it is without, on a dry rail too; with
	// trailing over 0 the sand goes before the leading wheelset of the vehicle alone, the wheelsets behind it run on
	// what it leaves, at trailing times their mu0. gain 1 and trailing 0, the shared law of the sand alone
	struct SandGains
	{
		double gain{1.0};
		double trailing{0.0};
	};
	virtual SandGains Sand() const { return {}; }
	// what a circuit shows the screens of the cab besides what every vehicle shows them: a key of the dictionary of the
	// Python screens and its value
	struct Indication
	{
		std::string_view key;
		double value{0.0};
	};
	// after its last step; none by default, and then the vehicle adds none of the keys of the indications of its engine
	// either (physics::Vehicle::DieselCircuitIndications())
	virtual std::vector<Indication> Indications() const { return {}; }
	// what a circuit with a control of its own sets and gives of the force, for the row of the force of the cab which a
	// vehicle with induction motors fills (the eimp_ keys of the Python screens)
	struct DriveIndication
	{
		double asked{0.0}; // the force asked for at the rims, under 0 of the dynamic brake [N]
		double given{0.0}; // the force at the rims, in the direction driven, under 0 braking [N]
		double full{0.0}; // the force at full effort at the speed, of the dynamic brake while it brakes [N]
		double current{0.0}; // what the DC link takes [A]
	};
	// after its last step, the speed in the direction driven [m/s]; none by default, and then the cab leaves the row as
	// it is for any other vehicle
	virtual std::optional<DriveIndication> DriveIndications(double /*speed*/) const { return std::nullopt; }

	// a snapshot

	// the name of the record of the vehicle's snapshot the circuit keeps its state in
	virtual std::string_view RecordName() const = 0;
	virtual std::vector<double> SaveNumbers() const = 0;
	// how many of the numbers read from a record are a state of the circuit: none, they aren't; whole, with what its
	// last step gave
	struct Numbers
	{
		std::size_t count{0};
		bool whole{false};
	};
	virtual Numbers NumbersOf(std::span<double const> numbers) const = 0;
	// back from as many of the numbers as NumbersOf() gave
	virtual void RestoreNumbers(std::span<double const> numbers) = 0;
};

// the circuit a vehicle holds, if any: copied with the vehicle
class DieselElectricCircuitSlot
{
  public:
	DieselElectricCircuitSlot() = default;
	DieselElectricCircuitSlot(DieselElectricCircuitSlot const &other) : circuit{other.circuit ? other.circuit->Clone() : nullptr} {}
	DieselElectricCircuitSlot &operator=(DieselElectricCircuitSlot const &other)
	{
		if (this != &other)
		{
			circuit = other.circuit ? other.circuit->Clone() : nullptr;
		}
		return *this;
	}
	DieselElectricCircuitSlot(DieselElectricCircuitSlot &&) noexcept = default;
	DieselElectricCircuitSlot &operator=(DieselElectricCircuitSlot &&) noexcept = default;
	~DieselElectricCircuitSlot() = default;

	void Set(std::unique_ptr<DieselElectricMainCircuit> made) { circuit = std::move(made); }
	DieselElectricMainCircuit *Get() { return circuit.get(); }
	DieselElectricMainCircuit const *Get() const { return circuit.get(); }
	DieselElectricMainCircuit *operator->() { return circuit.get(); }
	DieselElectricMainCircuit const *operator->() const { return circuit.get(); }
	explicit operator bool() const { return circuit != nullptr; }

  private:
	std::unique_ptr<DieselElectricMainCircuit> circuit;
};

// the models there are: physics/components/dieselelectriccircuits.cpp
// the circuit of the model a section of its own among the lines of the .fiz says, if one does
std::unique_ptr<DieselElectricMainCircuit> MakeDieselElectricCircuit(std::span<std::string const> lines);
// the section of a main circuit of any model the line begins, if it begins one
DieselElectricMainCircuit::Section DieselElectricCircuitSection(std::string const &line);
// the end of a list of a main circuit of any model
bool IsDieselElectricCircuitListEnd(std::string const &line);

} // namespace physics
