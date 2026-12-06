/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the speed and distance monitoring of the ETCS on board (UNISIG SUBSET-026 3.13): the braking of the train worked out from the
// data the driver entered (the conversion model, 3.13.3), the braking curves to the targets ahead (3.13.8) and the supervision
// limits drawn from them (3.13.9), with the fixed and default values of its appendix A.3. the distances are on the odometer of
// the train, the speeds in km/h, the decelerations in m/s2

#pragma once

#include <optional>
#include <vector>

#include "physics/etcs/etcstypes.h"

namespace physics
{

// the fixed values of the supervision (SUBSET-026 A.3.1) and the default national values (A.3.2) it uses
namespace etcsvalues
{
double constexpr tWarning{2.0}; // [s] between the warning and the service brake intervention
double constexpr tDriver{4.0}; // [s] the reaction of the driver between the permitted speed and the service brake intervention
double constexpr kvInt{0.7}; // the integrated correction factor of the speed, the default national value
double constexpr krInt{0.9}; // of the train length
double constexpr ktInt{1.1}; // of the brake build up time
double constexpr rotatingMassMax{15.0}; // [%] of the weight of the train
double constexpr rotatingMassMin{2.0};
// the speeds of the modes as the PKP PLK has them: shunting 25 km/h, staff responsible and on sight 40 km/h (Ir-1a 2.18-2.22,
// Ir-1b 2.23-2.26), where the defaults of SUBSET-026 are 30, 40 and 30
double constexpr shuntingSpeed{25.0}; // [km/h] V_NVSHUNT
double constexpr staffResponsibleSpeed{40.0}; // V_NVSTFF
double constexpr onSightSpeed{40.0}; // V_NVONSIGHT
double constexpr unfittedSpeed{100.0}; // V_NVUNFIT
double constexpr releaseSpeed{40.0}; // V_NVREL
double constexpr overrideSpeed{30.0}; // V_NVSUPOVTRP
double constexpr overrideDistance{200.0}; // [m] D_NVOVTRP
double constexpr overrideTime{60.0}; // [s] T_NVOVTRP
double constexpr postTripDistance{200.0}; // [m] D_NVPOTRP, back after a trip
double constexpr acknowledgeTime{5.0}; // [s] of the driver to acknowledge a level or a mode transition
double constexpr rollAwayDistance{2.0}; // [m] D_NVROLL
// over the permitted speed of the ceiling: up to the warning the overspeed is shown and told once (S1), up to the emergency brake
// the warning sounds (S2), neither brakes nor cuts the traction off; past it the emergency brake applies
double constexpr ceilingWarningMargin{5.0}; // [km/h]
double constexpr ceilingEmergencyMargin{10.0}; // [km/h]
} // namespace etcsvalues

// the margins of the ceiling supervision limits above the permitted speed, by the permitted speed (3.13.9.2)
double EtcsEbiMargin(double const Speed);
double EtcsSbiMargin(double const Speed);
double EtcsWarningMargin(double const Speed);
// the basic deceleration of the brake percentage conversion model at the speed, for the brake percentage given (A.3.7)
double EtcsBasicDeceleration(double const Speed, double const Lambda);
// the deceleration a gradient adds to the braking, negative downhill (3.13.4), [per mille] positive uphill
double EtcsGradientDeceleration(double const Gradient);
// the gradient in force at the place, 0 where none is known
double EtcsGradientAt(std::vector<EtcsGradientStep> const &Gradients, double const Location);

// the braking of the train, from the data the driver entered, by the conversion model
struct EtcsBrakeModel
{
	EtcsTrainData train;
	double tractionCutOff{1.0}; // [s] of the vehicle, from the command of the brake to the traction gone

	double EmergencyDeceleration(double const Speed) const; // A_brake_emergency
	double ServiceDeceleration(double const Speed) const; // A_brake_service
	// the safe deceleration of the emergency brake on the gradient, A_safe
	double SafeDeceleration(double const Speed, double const Gradient) const;
	// the expected deceleration of the service brake on the gradient, A_expected
	double ExpectedDeceleration(double const Speed, double const Gradient) const;
	// [s] the build up time of the emergency brake T_be, and of the service brake T_bs, for a target at a stop or not
	double EmergencyBuildUp(bool const ToStop) const;
	double ServiceBuildUp(bool const ToStop) const;
};

// a braking curve: the speed against the place, worked out back from its foot, where it reaches its lowest speed
class EtcsBrakingCurve
{
  public:
	// the curve of the safe (EBD) or the expected (SBD) deceleration, at FootSpeed at Foot, up to TopSpeed
	static EtcsBrakingCurve Build(EtcsBrakeModel const &Model, std::vector<EtcsGradientStep> const &Gradients, double const Foot, double const FootSpeed, bool const Safe, double const TopSpeed);
	// [km/h] of the curve at the place: the foot speed at the foot and past it
	double SpeedAt(double const Location) const;
	// the place where the curve has the speed, the foot for a speed at or below the foot speed
	double LocationOf(double const Speed) const;
	double Foot() const { return foot; }
	double FootSpeed() const { return footSpeed; }

  private:
	struct Point
	{
		double location;
		double speed;
	};
	std::vector<Point> points; // from the foot back, the speed growing
	double foot{0.0};
	double footSpeed{0.0};
};

// what is supervised ahead of the train
struct EtcsTarget
{
	enum class Kind
	{
		speedDecrease, // a lower speed of the most restrictive speed profile, supervised by the emergency brake
		endOfAuthority, // the end of the movement authority, supervised by the service brake
		supervisedLocation // the danger point beyond the end, supervised by the emergency brake
	};
	Kind kind{Kind::speedDecrease};
	double location{0.0};
	double speed{0.0}; // [km/h] to be reached there
};

// where the train is and what it knows ahead, for a step of the supervision
struct EtcsSupervisionInput
{
	double front{0.0}; // [m] the head of the train on the odometer
	double speed{0.0}; // [km/h]
	double acceleration{0.0}; // [m/s2]
	std::vector<EtcsSpeedStep> profile; // the most restrictive speed profile, from the head on, the first step in force at it
	std::vector<EtcsTarget> targets; // ahead of the head
	std::vector<EtcsGradientStep> gradients;
	double releaseSpeed{0.0}; // [km/h] near the end of the authority, 0 for none
	double releaseFrom{0.0}; // [m] where the release speed takes over from the curve of the end of the authority
};

// the outcome of a step of the supervision
struct EtcsSupervision
{
	EtcsSupervisionStatus status{EtcsSupervisionStatus::normal};
	bool targetMonitoring{false}; // braking to a target, not the ceiling speed
	bool serviceBrake{false}; // the service brake intervention limit passed
	bool emergencyBrake{false}; // the emergency brake intervention limit passed
	bool warning{false}; // the warning limit passed: the alarm sounds
	double permitted{0.0}; // [km/h] at the head
	double warningSpeed{0.0};
	double sbi{0.0};
	double ebi{0.0};
	double targetSpeed{0.0}; // of the most restrictive target, the one shown
	double targetDistance{-1.0}; // [m] to it, below 0 for none
	double releaseSpeed{0.0}; // shown in the release speed monitoring
	double indicationDistance{-1.0}; // [m] to the indication of the shown target, below 0 past it or none
};

// the curves the targets need, made once while the targets and the model don't change
class EtcsSupervisor
{
  public:
	// the targets, the gradients or the model changed: the curves are made again
	void Prepare(EtcsBrakeModel const &Model, std::vector<EtcsTarget> const &Targets, std::vector<EtcsGradientStep> const &Gradients);
	EtcsSupervision Supervise(EtcsSupervisionInput const &Input) const;

  private:
	struct Curve
	{
		EtcsTarget target;
		EtcsBrakingCurve curve;
	};
	struct Limits
	{
		double ebi{0.0}; // [m] locations of the limits for the present speed
		double sbi{0.0};
		double warning{0.0};
		double permitted{0.0};
		double indication{0.0};
		double permittedSpeed{0.0}; // [km/h] at the head
		double warningSpeed{0.0};
		double sbiSpeed{0.0};
		double ebiSpeed{0.0};
	};
	Limits limitsOf(Curve const &Target, EtcsSupervisionInput const &Input) const;

	EtcsBrakeModel model;
	std::vector<Curve> curves;
};

} // namespace physics
