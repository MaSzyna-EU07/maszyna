/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the control of the drive of the BR 285 (TRAXX F140 DE), which sets a tractive force and not a position: the envelope of
// the force by the speed, the power it asks the engine for and the revolutions that power is given at (the load line),
// the power the engine can give now, and the pace the force changes at; with the effort under 0 the force of the
// dynamic brake, against the motion, by its own envelope and by what the braking resistors can take; the same brake by
// the train brake, which leaves the friction brake of the locomotive only what the motors don't give. the efficiencies
// between the shaft of the engine and the rims of the wheels and what the auxiliaries take on the way are those of
// PowerChain. as the parts of the main circuit (maincircuit.h): the definition in `config`, the state behind queries and
// operations

#pragma once

#include <optional>
#include <vector>

namespace physics::br285
{

// the power between the shaft of the engine and the rims of the wheels: the fan of the cooling on the shaft, the
// generator, the auxiliaries on the DC link, then the converters, the motors and the gear
struct PowerChain
{
	double generatorEfficiency{1.0};
	double tractionEfficiency{1.0}; // of the converters, the motors and the gear together
	double auxiliaryPower{0.0}; // taken from the DC link [W]
	double fanPower{0.0}; // taken from the shaft [W]

	// the power on the shaft which gives that at the rims [W]. with the power under 0 the motors give it back to the DC
	// link, where the auxiliaries take it first: the shaft then carries the fan and what the auxiliaries still miss
	double ShaftFromWheel(double wheelPower) const;
	// what the traction converters take from the DC link for the power at the rims [W]; under 0, what they give it
	double LinkFromWheel(double wheelPower) const;
	// the power at the rims the one on the shaft gives [W], none under what the auxiliaries take
	double WheelFromShaft(double shaftPower) const;
};

// TraxxLoadLine: the revolutions of the engine by the share of its rated power it is asked for
class LoadLine
{
  public:
	struct Point
	{
		double share{0.0}; // of the rated power
		double rpm{0.0};
	};
	std::vector<Point> points; // written only by the reader of the .fiz

	// two rows or more, the shares and the revolutions rising
	bool IsValid() const;
	// the revolutions the share of the rated power is given at [rpm], and the share the engine may give at the
	// revolutions; both held past the ends of the line
	double Revolutions(double share) const;
	double Share(double rpm) const;
	// the revolutions of its first row and of its last one [rpm]; 0 without rows
	double Idle() const { return points.empty() ? 0.0 : points.front().rpm; }
	double Rated() const { return points.empty() ? 0.0 : points.back().rpm; }
};

// the share of its rated power the engine may give in the air and at the height it works in: whole up to
// fullHeight [m] in air up to fullTemperature [deg C], up to fullHeight less heightForTemperature [m] for each degree
// warmer, and less by lossPer100m for each 100 m over that, no less than leastShare. without lossPer100m, whole
class EngineDerating
{
  public:
	struct Config
	{
		double fullHeight{0.0}; // DerateAlt [m]
		double fullTemperature{0.0}; // DerateTemp [deg C]
		bool hasFullTemperature{false}; // DerateTemp is given, 0 deg C and under too
		double heightForTemperature{0.0}; // DerateSlope [m/K]
		double lossPer100m{0.0}; // DeratePer100m, of the rated power
		double leastShare{0.0}; // DerateLeast, of the rated power
	};
	Config config;

	// the share of the rated power at the temperature of the air [deg C] and the height above the sea [m], 0 to 1
	double Share(double ambient, double height) const;
};

class TractionController
{
  public:
	struct Config
	{
		bool enabled{false}; // TraxxDrive: read
		// the envelope of the tractive force at the rims: startingForce + forceSlope * speed, and no more than wheelPower
		// gives at the speed. the numbers are those of the file alone: 0, the key isn't there, and without F0, Pwheel or
		// ForceRate the circuit is left undefined
		double startingForce{0.0}; // F0 [N]
		double forceSlope{0.0}; // Fslope [N s/m], not over 0
		double wheelPower{0.0}; // Pwheel [W]
		double forceRate{0.0}; // ForceRate [N/s]
		// LineMargin: how much more than the load line gives at its revolutions the engine may be loaded with [W], which
		// lets it speed up along the line
		double lineMargin{0.0};
		// Anticipation: the revolutions are set for the power of the force asked for, this much over it [W], not only
		// for the power of the force there is
		double anticipation{0.0};
		LoadLine loadLine; // TraxxLoadLine:
		// the envelope of the dynamic brake at the rims: brakeForce, from brakeFullSpeed up, falling evenly to none at
		// rest under it, and no more than brakePower gives at the speed. 0, the key isn't there; without DynBrakeForce
		// there is no dynamic brake, and with it the circuit needs DynBrakeFullSpeed. standing the brake gives nothing
		// whatever the numbers, and a force which would drive the vehicle is never kept while the brake is asked for
		double brakeForce{0.0}; // DynBrakeForce [N]
		double brakePower{0.0}; // DynBrakePower [W]; 0, the force isn't held under a power
		double brakeFullSpeed{0.0}; // DynBrakeFullSpeed [m/s]
		// the train brake. the locomotive brakes by the brake pipe with the force of the share of the full service
		// application: the whole trainBrakeForceRapid with its distributor valve in R, trainBrakeForce in P and G. the
		// motors give of it what they can and the friction brake the rest (BlendedBrakeForce()). the share goes evenly
		// from the pressure of the pipe released to that of the full application, and is none while the pipe is under
		// the former by no more than trainBrakeLeastDrop. with the pipe under emergencyPipePressure the motors give
		// emergencyBrakeForce and the friction brake is left whole. 0, the key isn't there: no braking by the pipe
		double trainBrakeForceRapid{0.0}; // TrainBrakeForceR [N]
		double trainBrakeForce{0.0}; // TrainBrakeForcePG [N]
		double trainBrakeLeastDrop{0.0}; // TrainBrakeMinDrop [bar]
		double emergencyBrakeForce{0.0}; // EmergencyBrakeForce [N]
		double emergencyPipePressure{0.0}; // EmergencyPipePressure [bar]
		// of the brake pipe released and at the full service application [bar], the vehicle's own (Brake: HiPP, LoPP)
		double brakePipeHigh{0.0};
		double brakePipeLow{0.0};
		// the interlocks of the traction, besides those of the vehicle (Inputs::tractionHeld). the main reservoir: no
		// tractive force from under mainAirOff until it is back at mainAirOn [bar]; 0, the key isn't there: none by it
		double mainAirOff{0.0}; // MainReservoirOff
		double mainAirOn{0.0}; // MainReservoirOn
		// the train brake: no tractive force from its handle set off running (B-, const, B+, SOS) until it is back at
		// running with the controller at 0, nor over brakedTractionSpeed [m/s] with the brake applied (the brake pipe
		// under the share of none, TrainBrakeShare()); under 0, the key isn't there: none by the train brake
		double brakedTractionSpeed{-1.0}; // BrakedTractionSpeed
		// the engine cold, its water under coldWaterTemperature [deg C], is set to no more than coldRevolutions [rpm];
		// 0, the key isn't there: no limit
		double coldWaterTemperature{0.0}; // ColdEngineTemp
		double coldRevolutions{0.0}; // ColdEngineRpm
		EngineDerating derating; // DerateAlt, DerateTemp, DerateSlope, DeratePer100m, DerateLeast
		// the charge air over chargeAirLimit [deg C] leaves the engine chargeAirShare of the power it may give, until
		// it is under chargeAirReset again; 0, the key isn't there: no alarm
		double chargeAirLimit{0.0}; // ChargeAirLimit
		double chargeAirReset{0.0}; // ChargeAirReset
		double chargeAirShare{1.0}; // ChargeAirDerate
	};
	Config config;

	// the speed under which the power is taken to give the force it gives at it [m/s]
	static constexpr double leastPowerSpeed{0.5 / 3.6};

	struct Inputs
	{
		double effort{0.0}; // of the controller, -1 to 1
		double speed{0.0}; // [m/s], in the direction driven in
		double engineRpm{0.0};
		double enginePower{0.0}; // what the engine can give its shaft at its revolutions now [W]; 0, it doesn't run
		double ratedPower{0.0}; // of the engine [W]
		PowerChain chain;
		double dt{0.0}; // [s]
		// the share of their rated power the braking resistors can take, which the force of the dynamic brake goes by;
		// 0, there are none
		double resistorShare{0.0};
		// the most the motors may give back at the rims, by what the resistors can take [W]; under 0, not limited
		double generatedLimit{-1.0};
		// the train brake: the pressure of the brake pipe [bar], the distributor valve set to R, and whether the force
		// of the motors acts on the vehicle (the line breaker closed, the reverser set), without which they don't brake
		// by the pipe
		double brakePipePressure{0.0};
		bool rapidBrakeSetting{false};
		bool driveReady{false};
		// what the interlocks go by: the tractive force held off by the vehicle's own protections (its pressure switch
		// of the brake pipe and the like), the pressure of the main reservoir [bar], the handle of the train brake at
		// running (5 bar) or at the filling stroke, the temperature of the water of the engine [deg C]
		bool tractionHeld{false};
		double mainAirPressure{0.0};
		bool brakeHandleRunning{true};
		double engineWaterTemperature{0.0};
		// what the power the engine may give goes by: the air [deg C], the height above the sea [m], the charge air
		// [deg C], and the engine unloaded by the protections of its temperatures, which idle it
		double ambient{20.0};
		double heightAboveSea{0.0};
		double chargeAirTemperature{0.0};
		bool engineLoadOff{false};
		// the button on the head of the handle of the train brake held (UBB with ub_EDPriority): a press turns the
		// precedence of the dynamic brake over the train brake off, the controller at 0, and on again
		bool edPriorityButton{false};
		// of a unit driven from another one: the precedence as it is set there, taken instead of the button
		std::optional<bool> deskPrecedenceOff;
		// the share of its envelope the tractive force may be asked for by the temperature of the motors, and the share
		// of the bogies whose converters drive and brake: the envelopes of the force and of the dynamic brake the motors
		// can give go with it, and the friction brake gives what they leave of the train brake
		double forceLimit{1.0};
		double bogieShare{1.0};
	};
	void Update(Inputs const &in);
	// the converters of some of the bogies switched off since the step: the force at once that of the bogies left, the
	// share of it given, and the friction brake gives what it leaves of the train brake
	void SwitchBogiesOff(double kept);

	// the envelope of the tractive force at the speed [m/s] with the power at the rims given [W], [N]
	double Envelope(double speed, double power) const;
	// the force of the dynamic brake at full effort at the speed [m/s], against the motion [N]
	double BrakeEnvelope(double speed) const;
	// the force at the rims after the last step, in the direction driven in [N], and the power of it [W]: under 0, the
	// motors give it back
	double Force() const { return force; }
	double WheelPower() const { return wheelPower; }
	// the tractive force asked for, and the force of the dynamic brake asked for, against the motion [N]
	double Demand() const { return demand; }
	double BrakeDemand() const { return brakeDemand; }
	// the dynamic brake asked for and the motors braking
	bool IsBraking() const { return brakeDemand > 0.0 && wheelPower < 0.0; }
	// the share of the full service application the brake pipe asks for at the pressure [bar], 0 to 1
	double TrainBrakeShare(double pipePressure) const;
	// the braking force the train brake asks of the locomotive [N]: none released and in an emergency application
	double TrainBrakeDemand() const { return trainBrakeDemand; }
	// while the motors brake by the train brake, the force they leave to the friction brake [N], and none from the
	// brake pipe being released after that until the next application; under 0, they don't take its part: no service
	// application the motors braked by, an emergency one, or the motors not braking
	double BlendedBrakeForce() const { return blendedBrakeForce; }
	// the power the engine is asked for [W] and the revolutions it is set to for it [rpm]
	double ShaftDemand() const { return shaftDemand; }
	double TargetRevolutions() const { return targetRevolutions; }
	// an interlock held the tractive force off at the last step, and of them that of the main reservoir, which holds
	// until the reservoir is back at its pressure
	bool IsTractionLocked() const { return tractionLocked; }
	bool IsMainAirLocked() const { return mainAirLocked; }
	// the interlock of the handle of the train brake, which holds from the handle set off running until it is back at
	// running with the controller at 0
	bool IsHandleLocked() const { return handleLocked; }
	// the precedence of the dynamic brake turned off by the button on the head of the brake handle: the motors don't
	// brake by the train brake, the friction brake takes the whole of it
	bool IsEDPriorityOff() const { return edPriorityOff; }
	// the engine held to the revolutions of a cold one at the last step
	bool IsEngineCold() const { return engineCold; }
	// the share of its rated power the engine may give after the last step: by the air and the height, the alarm of
	// the charge air, none unloaded by its temperatures
	double PowerShare() const { return powerShare; }
	// the charge air too warm: its alarm holds until it is under ChargeAirReset again
	bool IsChargeAirAlarm() const { return chargeAirAlarm; }

	struct State
	{
		double force{0.0};
		double targetRevolutions{0.0};
		double blendedBrakeForce{-1.0};
		bool mainAirLocked{false};
		bool handleLocked{false};
		bool edPriorityOff{false};
		bool edPriorityButton{false};
		bool chargeAirAlarm{false};
		// the engine held cold at the step before, which the force of a bogie switched off goes by, and the share of the
		// power PowerShare() shows until the next step
		bool engineCold{false};
		double powerShare{1.0};
	};
	State Save() const { return {force, targetRevolutions, blendedBrakeForce, mainAirLocked, handleLocked, edPriorityOff, edPriorityButton, chargeAirAlarm, engineCold, powerShare}; }
	void Restore(State const &saved);

  private:
	// the interlocks of the traction at the step, the one of the main reservoir set or let go by its pressure, the one of
	// the handle of the train brake by the handle and the controller
	bool lockTraction(Inputs const &in);
	// the force the step goes towards with the engine running [N]
	double targetForce(Inputs const &in) const;
	// the force the dynamic brake can give at the speed with the share of their power the resistors take [N]
	double brakeForceAvailable(double speed, double resistorShare) const;
	// what BlendedBrakeForce() gives after the step, by the one before
	double forceLeftToFriction(bool emergency, bool motorsAsked) const;
	// the share of the rated power at the step, the alarm of the charge air set or let go by its temperature
	double limitPower(Inputs const &in);

	double force{0.0};
	double wheelPower{0.0};
	double demand{0.0};
	double brakeDemand{0.0};
	double trainBrakeDemand{0.0};
	double blendedBrakeForce{-1.0};
	double shaftDemand{0.0};
	double targetRevolutions{0.0};
	bool tractionLocked{false};
	bool mainAirLocked{false};
	bool handleLocked{false};
	bool edPriorityOff{false};
	bool edPriorityButton{false}; // the button held at the step before
	bool engineCold{false};
	double powerShare{1.0};
	bool chargeAirAlarm{false};
};

} // namespace physics::br285
