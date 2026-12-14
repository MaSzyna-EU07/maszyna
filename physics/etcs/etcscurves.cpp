/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the speed and distance monitoring of the ETCS on board, by UNISIG SUBSET-026 3.13 and its appendix A.3

#include "stdafx.h"
#include "physics/etcs/etcscurves.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace physics
{

namespace
{

double constexpr kGravity{9.81};
double constexpr kSpeedStep{0.5}; // [km/h] of a braking curve as it's worked out
double constexpr kLeastDeceleration{0.05}; // [m/s2] a curve is worked out with at least, so it ends

double metres(double const Speed)
{
	return Speed / 3.6;
}

double kmh(double const Speed)
{
	return Speed * 3.6;
}

// the margin above the permitted speed growing from Low at LowSpeed to High at HighSpeed (3.13.9.2.3)
double margin(double const Speed, double const Low, double const High, double const LowSpeed, double const HighSpeed)
{
	if (Speed <= LowSpeed)
		return Low;
	return std::min(Low + (High - Low) / (HighSpeed - LowSpeed) * (Speed - LowSpeed), High);
}

// the coefficients of the polynomials of the basic deceleration above its first step, a3 a2 a1 a0, by the speed band (A.3.7)
struct Band
{
	double upTo; // [km/h]
	std::array<double, 4> a;
};

constexpr std::array<Band, 5> kBands{{{100.0, {-6.30e-07, 6.10e-05, 4.72e-03, 0.0663}},
                                      {120.0, {2.73e-07, -4.54e-06, 5.14e-03, 0.1300}},
                                      {150.0, {5.58e-08, -6.76e-06, 5.81e-03, 0.0479}},
                                      {180.0, {3.00e-08, -3.85e-06, 5.52e-03, 0.0480}},
                                      {std::numeric_limits<double>::max(), {3.23e-09, 1.66e-06, 5.06e-03, 0.0559}}}};

enum class BrakePosition
{
	passengerP,
	freightP,
	freightG
};

BrakePosition positionOf(EtcsTrainCategory const Category)
{
	switch (Category)
	{
	case EtcsTrainCategory::freightP: return BrakePosition::freightP;
	case EtcsTrainCategory::freightG: return BrakePosition::freightG;
	default: return BrakePosition::passengerP;
	}
}

double quadratic(double const A, double const B, double const C, double const Length)
{
	auto const x{Length / 100.0};
	return A + B * x + C * x * x;
}

// T_brake_basic_eb (A.3.8)
double basicEmergencyBuildUp(BrakePosition const Position, double const Length)
{
	switch (Position)
	{
	case BrakePosition::passengerP: return quadratic(2.30, 0.0, 0.17, std::max(400.0, Length));
	case BrakePosition::freightP:
		if (Length <= 900.0)
			return quadratic(2.30, 0.0, 0.17, std::max(400.0, Length));
		return quadratic(-0.40, 1.60, 0.03, Length);
	default:
		if (Length <= 900.0)
			return quadratic(12.00, 0.0, 0.05, Length);
		return quadratic(-0.40, 1.60, 0.03, Length);
	}
}

// T_brake_basic_sb (A.3.9)
double basicServiceBuildUp(BrakePosition const Position, double const Length)
{
	if (Position == BrakePosition::passengerP)
		return quadratic(3.00, 1.50, 0.10, Length);
	auto const length{Position == BrakePosition::freightG ? std::max(400.0, Length) : Length};
	if (length <= 900.0)
		return quadratic(3.00, 2.77, 0.0, length);
	return quadratic(10.50, 0.32, 0.18, length);
}

// the correction of the build up time for a target not at a stop
double kto(BrakePosition const Position)
{
	return 1.0 + (Position == BrakePosition::freightG ? 0.16 : 0.20);
}

} // namespace

double EtcsEbiMargin(double const Speed)
{
	return margin(Speed, 7.5, 15.0, 110.0, 210.0);
}

double EtcsSbiMargin(double const Speed)
{
	return margin(Speed, 5.5, 10.0, 110.0, 210.0);
}

double EtcsWarningMargin(double const Speed)
{
	return margin(Speed, 4.0, 5.0, 110.0, 140.0);
}

double EtcsBasicDeceleration(double const Speed, double const Lambda)
{
	auto const lambda{std::clamp(Lambda, 30.0, 250.0)};
	auto const limit{16.85 * std::pow(lambda, 0.428)};
	if (Speed <= limit)
		return 0.0075 * lambda + 0.076;
	// the last band is open upwards; a speed that is not a number falls through all of them to it too
	auto const band{std::ranges::find_if(kBands, [Speed](Band const &Entry) { return Speed <= Entry.upTo; })};
	auto const &a{band == kBands.end() ? kBands.back().a : band->a};
	return ((a[0] * lambda + a[1]) * lambda + a[2]) * lambda + a[3];
}

double EtcsGradientDeceleration(double const Gradient)
{
	// uphill the rotating mass takes the most of the help of the gradient, downhill the least of its push
	auto const rotating{Gradient >= 0.0 ? etcsvalues::rotatingMassMax : etcsvalues::rotatingMassMin};
	return kGravity * Gradient / (1000.0 + 10.0 * rotating);
}

double EtcsGradientAt(std::vector<EtcsGradientStep> const &Gradients, double const Location)
{
	auto gradient{0.0};
	for (auto const &step : Gradients)
	{
		if (step.start > Location)
			break;
		gradient = step.gradient;
	}
	return gradient;
}

double EtcsLowestGradient(std::vector<EtcsGradientStep> const &Gradients, double const Rear, double const Front)
{
	auto lowest{EtcsGradientAt(Gradients, Rear)};
	for (auto const &step : Gradients)
		if (step.start > Rear && step.start <= Front)
			lowest = std::min(lowest, step.gradient);
	return lowest;
}

double EtcsBrakeModel::EmergencyDeceleration(double const Speed) const
{
	return EtcsBasicDeceleration(Speed, train.brakePercentage);
}

double EtcsBrakeModel::ServiceDeceleration(double const Speed) const
{
	return EtcsBasicDeceleration(Speed, std::min(train.brakePercentage, 135.0));
}

double EtcsBrakeModel::SafeDeceleration(double const Speed, double const Gradient) const
{
	return etcsvalues::kvInt * etcsvalues::krInt * EmergencyDeceleration(Speed) + EtcsGradientDeceleration(Gradient);
}

double EtcsBrakeModel::ExpectedDeceleration(double const Speed, double const Gradient) const
{
	return ServiceDeceleration(Speed) + EtcsGradientDeceleration(Gradient);
}

double EtcsBrakeModel::EmergencyBuildUp(bool const ToStop) const
{
	auto const position{positionOf(train.category)};
	auto const basic{basicEmergencyBuildUp(position, train.length)};
	return etcsvalues::ktInt * (ToStop ? basic : kto(position) * basic);
}

double EtcsBrakeModel::ServiceBuildUp(bool const ToStop) const
{
	auto const position{positionOf(train.category)};
	auto const basic{basicServiceBuildUp(position, train.length)};
	return ToStop ? basic : kto(position) * basic;
}

EtcsBrakingCurve EtcsBrakingCurve::Build(EtcsBrakeModel const &Model, std::vector<EtcsGradientStep> const &Gradients, double const Foot, double const FootSpeed, bool const Safe, double const TopSpeed)
{
	EtcsBrakingCurve curve;
	curve.foot = Foot;
	curve.footSpeed = FootSpeed;
	auto location{Foot};
	auto speed{FootSpeed};
	curve.points.push_back({location, speed});
	// from the foot back, a step of the speed at a time: the deceleration of the middle of the step, of the lowest gradient under
	// the train with its head there
	while (speed < TopSpeed)
	{
		auto const next{speed + kSpeedStep};
		auto const middle{speed + 0.5 * kSpeedStep};
		auto const gradient{EtcsLowestGradient(Gradients, location - Model.train.length, location)};
		auto const deceleration{std::max(Safe ? Model.SafeDeceleration(middle, gradient) : Model.ExpectedDeceleration(middle, gradient), kLeastDeceleration)};
		location -= (metres(next) * metres(next) - metres(speed) * metres(speed)) / (2.0 * deceleration);
		speed = next;
		curve.points.push_back({location, speed});
	}
	return curve;
}

double EtcsBrakingCurve::SpeedAt(double const Location) const
{
	if (points.empty() || Location >= foot)
		return footSpeed;
	if (Location <= points.back().location)
		return points.back().speed;
	// the places fall along the points: the first point at or before the place
	auto const after{std::ranges::partition_point(points, [Location](Point const &Entry) { return Entry.location > Location; })};
	// a place that is not a number is past none of the points
	if (after == points.begin() || after == points.end())
		return footSpeed;
	auto const &before{*(after - 1)};
	auto const share{(before.location - Location) / std::max(before.location - after->location, 1e-9)};
	return std::lerp(before.speed, after->speed, share);
}

double EtcsBrakingCurve::LocationOf(double const Speed) const
{
	if (points.empty() || Speed <= footSpeed)
		return foot;
	if (Speed >= points.back().speed)
		return points.back().location;
	auto const after{std::ranges::partition_point(points, [Speed](Point const &Entry) { return Entry.speed < Speed; })};
	// a speed that is not a number is below none of the points
	if (after == points.begin() || after == points.end())
		return foot;
	auto const &before{*(after - 1)};
	auto const share{(Speed - before.speed) / std::max(after->speed - before.speed, 1e-9)};
	return std::lerp(before.location, after->location, share);
}

void EtcsSupervisor::Prepare(EtcsBrakeModel const &Model, std::vector<EtcsTarget> const &Targets, std::vector<EtcsGradientStep> const &Gradients)
{
	model = Model;
	curves.clear();
	auto const top{std::max(Model.train.maxSpeed, 100.0) + 60.0};
	for (auto const &target : Targets)
	{
		switch (target.kind)
		{
		case EtcsTarget::Kind::endOfAuthority: curves.push_back({target, EtcsBrakingCurve::Build(Model, Gradients, target.location, 0.0, false, top)}); break;
		case EtcsTarget::Kind::supervisedLocation: curves.push_back({target, EtcsBrakingCurve::Build(Model, Gradients, target.location, 0.0, true, top)}); break;
		default:
			// it crosses the ceiling emergency brake limit of the lower speed at the place of the decrease (3.13.8.3.1)
			curves.push_back({target, EtcsBrakingCurve::Build(Model, Gradients, target.location, target.speed + EtcsEbiMargin(target.speed), true, top)});
			break;
		}
	}
}

EtcsSupervisor::Limits EtcsSupervisor::limitsOf(Curve const &Target, EtcsSupervisionInput const &Input) const
{
	Limits limits;
	auto const toStop{Target.target.speed <= 0.0};
	auto const speed{metres(Input.speed)};
	auto const target{metres(Target.target.speed)};
	auto const serviceBuildUp{model.ServiceBuildUp(toStop)};
	auto const indicationTime{std::max(0.8 * serviceBuildUp, 5.0) + etcsvalues::tDriver};
	auto const &curve{Target.curve};
	if (Target.target.kind == EtcsTarget::Kind::endOfAuthority)
	{
		// from the curve of the service brake (3.13.9.3.3.1)
		limits.sbi = curve.LocationOf(Input.speed) - speed * serviceBuildUp;
		limits.warning = limits.sbi - speed * etcsvalues::tWarning;
		limits.permitted = limits.sbi - speed * etcsvalues::tDriver;
		limits.indication = limits.permitted - speed * indicationTime;
		limits.ebi = std::numeric_limits<double>::max();
		limits.sbiSpeed = curve.SpeedAt(Input.front + speed * serviceBuildUp);
		limits.warningSpeed = curve.SpeedAt(Input.front + speed * (etcsvalues::tWarning + serviceBuildUp));
		limits.permittedSpeed = curve.SpeedAt(Input.front + speed * (etcsvalues::tDriver + serviceBuildUp));
		limits.ebiSpeed = std::numeric_limits<double>::max();
		return limits;
	}
	// from the curve of the emergency brake, with the speed the train still gains before the brake acts (3.13.9.3.2)
	auto const emergencyBuildUp{model.EmergencyBuildUp(toStop)};
	auto const traction{std::max(model.tractionCutOff - (etcsvalues::tWarning + serviceBuildUp), 0.0)};
	auto const remaining{std::max(emergencyBuildUp - traction, 0.0)};
	auto const gain1{std::clamp(Input.acceleration, 0.0, 0.4) * traction};
	auto const gain2{std::clamp(Input.acceleration, 0.0, 0.4) * remaining};
	auto const compensated{std::max(speed + gain1, target) + gain2};
	auto const run{std::max(speed + 0.5 * gain1, target) * traction + (std::max(speed + gain1, target) + 0.5 * gain2) * remaining};
	limits.ebi = curve.LocationOf(kmh(compensated)) - run;
	limits.sbi = limits.ebi - speed * serviceBuildUp;
	limits.warning = limits.sbi - speed * etcsvalues::tWarning;
	limits.permitted = limits.sbi - speed * etcsvalues::tDriver;
	limits.indication = limits.permitted - speed * indicationTime;
	// the speeds at the head, for the display and the comparison with the speed of the train (3.13.9.3.3.8, 3.13.9.3.5.7)
	auto const display{(speed + 0.5 * gain1) * traction + (speed + gain1 + 0.5 * gain2) * remaining};
	auto const gained{kmh(gain1 + gain2)};
	auto const speedAt = [&curve, &Input, gained, display](double const Ahead, double const Floor) { return std::max(curve.SpeedAt(Input.front + Ahead + display) - gained, Floor); };
	// over the target speed the limits of the ceiling supervision of the lower speed (3.13.9.2)
	auto const targetSpeed{Target.target.speed};
	auto const floorOf = [targetSpeed, toStop](double const Margin) { return toStop ? 0.0 : targetSpeed + Margin; };
	limits.ebiSpeed = speedAt(0.0, floorOf(EtcsEbiMargin(targetSpeed)));
	limits.sbiSpeed = speedAt(speed * serviceBuildUp, floorOf(EtcsSbiMargin(targetSpeed)));
	limits.warningSpeed = speedAt(speed * (serviceBuildUp + etcsvalues::tWarning), floorOf(EtcsWarningMargin(targetSpeed)));
	limits.permittedSpeed = speedAt(speed * (serviceBuildUp + etcsvalues::tDriver), targetSpeed);
	return limits;
}

double EtcsSupervisor::releaseStart(double const Release) const
{
	EtcsSupervisionInput input;
	input.speed = Release;
	auto start{std::numeric_limits<double>::max()};
	for (auto const &target : curves)
		if (target.target.release)
			start = std::min(start, limitsOf(target, input).sbi);
	return start;
}

double EtcsSupervisor::ReleaseSpeed() const
{
	auto const of = [this](EtcsTarget::Kind const Kind) { return std::ranges::find_if(curves, [Kind](Curve const &Entry) { return Entry.target.kind == Kind && Entry.target.release; }); };
	auto const end{of(EtcsTarget::Kind::endOfAuthority)};
	auto const supervised{of(EtcsTarget::Kind::supervisedLocation)};
	if (end == curves.end() || supervised == curves.end() || supervised->target.location <= end->target.location)
		return 0.0;
	// the highest speed whose EBI of the supervised location lies at the end of the authority or beyond, by halving
	auto low{0.0};
	auto high{200.0};
	EtcsSupervisionInput input;
	for (int i = 0; i < 40; ++i)
	{
		input.speed = 0.5 * (low + high);
		if (limitsOf(*supervised, input).ebi >= end->target.location)
			low = input.speed;
		else
			high = input.speed;
	}
	return std::floor(low);
}

EtcsSupervisionStatus EtcsNextStatus(EtcsSupervisionStatus const Previous, EtcsSupervision const &Now, double const Speed, bool const BrakeCommanded)
{
	using enum EtcsSupervisionStatus;
	if (Now.serviceBrake || Now.emergencyBrake || (Previous == intervention && BrakeCommanded))
		return intervention;
	// the release speed monitoring knows the indication and the intervention only
	if (Now.monitoring == EtcsMonitoring::release)
		return indication;
	auto const above{Speed > Now.permitted};
	if (Speed > Now.warningSpeed || (above && Previous == warning))
		return warning;
	if (above)
		return overspeed;
	return Now.monitoring == EtcsMonitoring::ceiling ? normal : indication;
}

EtcsSupervision EtcsSupervisor::Supervise(EtcsSupervisionInput const &Input) const
{
	EtcsSupervision result;
	auto const ceiling{Input.profile.empty() ? 0.0 : Input.profile.front().speed};
	// the ceiling supervision limits over the permitted speed (3.13.9.2, table 5)
	result.permitted = ceiling;
	result.warningSpeed = ceiling + EtcsWarningMargin(ceiling);
	result.sbi = ceiling + EtcsSbiMargin(ceiling);
	result.ebi = ceiling + EtcsEbiMargin(ceiling);
	auto const release{Input.releaseSpeed};
	auto const inRelease{release > 0.0 && Input.front >= releaseStart(release)};
	auto shown{std::numeric_limits<double>::max()};
	for (auto const &target : curves)
	{
		auto const endOfMovement{target.target.kind != EtcsTarget::Kind::speedDecrease};
		if (target.target.location < Input.front && false == endOfMovement)
			continue;
		auto const limits{limitsOf(target, Input)};
		auto const releasing{target.target.release && inRelease};
		// in the release speed monitoring the permitted speed is the release speed (3.13.9.4)
		result.permitted = std::min(result.permitted, releasing ? release : limits.permittedSpeed);
		if (releasing)
		{
			// near the end the release speed is its EBI, with no SBI, warning or permitted speed of its own (3.13.9.4.1)
			result.ebi = std::min(result.ebi, release);
		}
		else
		{
			result.warningSpeed = std::min(result.warningSpeed, limits.warningSpeed);
			result.sbi = std::min(result.sbi, limits.sbiSpeed);
			result.ebi = std::min(result.ebi, limits.ebiSpeed);
		}
		// the target shown is the one which allows the least now, the nearer one of two the same
		if (target.target.speed >= ceiling || limits.permittedSpeed >= shown)
			continue;
		shown = limits.permittedSpeed;
		result.targetSpeed = target.target.speed;
		result.targetLocation = target.target.location;
		result.targetDistance = std::max(target.target.location - Input.front, 0.0);
		result.indicationDistance = limits.indication - Input.front;
		result.targetMonitoring = Input.front >= limits.indication;
	}
	if (inRelease)
		result.monitoring = EtcsMonitoring::release;
	else if (result.targetMonitoring)
		result.monitoring = EtcsMonitoring::target;
	result.targetMonitoring = result.monitoring != EtcsMonitoring::ceiling;
	if (result.targetMonitoring)
		result.releaseSpeed = release;
	// the time to the indication at the present speed, of a target below it: one slower the train never reaches (3.13.10.3.10)
	if (result.monitoring == EtcsMonitoring::ceiling && result.indicationDistance > 0.0 && result.targetSpeed < Input.speed)
	{
		if (auto const time{result.indicationDistance / metres(Input.speed)}; time < etcsvalues::dispTti)
			result.timeToIndication = time;
	}
	result.emergencyBrake = Input.speed > result.ebi;
	result.serviceBrake = Input.speed > result.sbi;
	result.warning = false == inRelease && Input.speed > result.warningSpeed;
	result.status = EtcsNextStatus(EtcsSupervisionStatus::normal, result, Input.speed, false);
	return result;
}

} // namespace physics
