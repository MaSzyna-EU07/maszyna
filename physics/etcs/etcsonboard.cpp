/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the ETCS on board: modes, levels, the start of a mission, the supervision, the trip, the override and the brake test

#include "stdafx.h"
#include "physics/etcs/etcsonboard.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <string>

namespace physics
{

namespace
{

double constexpr kPowerUpTime{8.0}; // [s] of the power up test
double constexpr kRadioConnectTime{3.0}; // [s] to open a session with the radio block centre
double constexpr kStandstill{0.1}; // [km/h] below the train stands
double constexpr kAccelerationLag{1.0}; // [s] of each of the two lags the estimate of the acceleration goes through
double constexpr kTripTolerance{1.0}; // [m] past the end of the authority before the train trips
double constexpr kTestPipeDrop{3.0}; // [bar] the brake pipe falls below at an application of the brake test
double constexpr kTestPipeCharged{4.6}; // [bar] the brake pipe is charged again above
double constexpr kTestApplyTime{10.0}; // [s] for an application to vent the pipe
double constexpr kTestChargeTime{120.0}; // [s] for the driver to charge the pipe again
double constexpr kTestTractionTime{1.0}; // [s] the traction cut off is tried for
double constexpr kNoLimit{std::numeric_limits<double>::max()};
std::size_t constexpr kMessagesKept{10};
double constexpr kConditionsShown{8000.0}; // [m] ahead the track conditions are shown to, as far as the planning area reaches

// the ranges of the train data the Vectron takes (ETCS p.17)
double constexpr kLeastBrakePercentage{30.0};
double constexpr kMostBrakePercentage{200.0};
double constexpr kLeastLength{20.0};
double constexpr kMostLength{750.0};
double constexpr kLeastSpeed{10.0};
double constexpr kMostSpeedG{120.0};
double constexpr kMostSpeedP{200.0};
double constexpr kLeastStaffResponsibleSpeed{5.0}; // [km/h] the driver may enter

// a speed in force over a stretch [m] on the odometer
struct SpeedSpan
{
	double start{0.0};
	double end{0.0};
	double speed{0.0};
};

// the steps of a static profile as spans, each to the next step, the last one without an end
void addStaticSpans(std::vector<EtcsSpeedStep> const &Profile, std::vector<SpeedSpan> &Spans)
{
	for (std::size_t i = 0; i < Profile.size(); ++i)
	{
		auto const end{i + 1 < Profile.size() ? Profile[i + 1].start : std::numeric_limits<double>::max()};
		Spans.emplace_back(Profile[i].start, end, Profile[i].speed);
	}
}

// [km/h] the speed the head of a train Length long at Front may run at: the lowest of the spans the train is over
double speedOver(std::vector<SpeedSpan> const &Spans, double const Front, double const Length, double const Ceiling)
{
	auto speed{Ceiling};
	for (auto const &span : Spans)
		if (span.start <= Front && span.end > Front - Length)
			speed = std::min(speed, span.speed);
	return speed;
}

std::string levelCode(EtcsLevel const Level)
{
	return std::string{EtcsLevelName(Level)};
}

EtcsLevel levelOfRequest(int const Value)
{
	using enum EtcsLevel;

	switch (Value)
	{
	case 0: return level0;
	case 1: return level1;
	case 2: return level2;
	case 3: return ntc;
	default: return unknown;
	}
}

// the modes in which the ETCS runs the train on a line
bool running(EtcsMode const Mode)
{
	using enum EtcsMode;

	switch (Mode)
	{
	case staffResponsible:
	case fullSupervision:
	case onSight:
	case limitedSupervision:
	case unfitted:
	case nationalSystem:
	case postTrip: return true;
	default: return false;
	}
}

// the modes the unauthorised direction movement protection keeps the train going forward in (SUBSET-026 3.14.3)
bool forwardOnly(EtcsMode const Mode)
{
	using enum EtcsMode;

	switch (Mode)
	{
	case staffResponsible:
	case fullSupervision:
	case onSight:
	case limitedSupervision: return true;
	default: return false;
	}
}

// a transition to the level the track orders is acknowledged by the driver: to level 0 and to the national system (5.10.4.1)
bool acknowledgedTransition(EtcsLevel const To)
{
	return To == EtcsLevel::level0 || To == EtcsLevel::ntc;
}

EtcsAcknowledgement acknowledgementOf(EtcsMode const Mode)
{
	switch (Mode)
	{
	case EtcsMode::shunting: return EtcsAcknowledgement::shunting;
	case EtcsMode::limitedSupervision: return EtcsAcknowledgement::limitedSupervision;
	default: return EtcsAcknowledgement::onSight;
	}
}

} // namespace

bool EtcsOnboard::NationalSystemActive() const
{
	switch (mode)
	{
	case EtcsMode::nationalSystem:
	// in level 0 SHP works beside the ETCS (Ir-1b 2.24)
	case EtcsMode::unfitted:
	// the ETCS which doesn't supervise the train leaves it to the national system, as the Vectron with its ETCS cut off does
	case EtcsMode::noPower:
	case EtcsMode::standBy:
	case EtcsMode::isolation:
	case EtcsMode::systemFailure: return true;
	default: return false;
	}
}

AtpDemand EtcsOnboard::Update(AtpInputs const &Inputs, double const dt)
{
	power(Inputs, dt);
	if (false == powered || mode == EtcsMode::noPower)
		return {};
	moveOn(Inputs, dt);
	protectMovement(Inputs);
	runBrakeTest(Inputs, dt);
	transitions(Inputs, dt);
	supervise(Inputs);
	expireMessages();
	return demandOf();
}

void EtcsOnboard::power(AtpInputs const &Inputs, double const dt)
{
	if (false == Inputs.powered)
	{
		if (false == powered)
			return;
		// the mission ends with the power: what was entered of the train stays, as the EVC stores it
		powered = false;
		mode = EtcsMode::noPower;
		start = EtcsStartStep::notStarted;
		acks.clear();
		radio = EtcsRadio::none;
		authorityRequested = false;
		driverId = 0;
		trainRunningNumber = 0;
		overrideActive = false;
		staffResponsible = {};
		hasTransition = false;
		transitionAckDue = false;
		runaway = false;
		postTripBack = false;
		contactLost = false;
		emergencyStopped = false;
		brakes = {};
		test = {};
		messages.clear();
		dropAuthority();
		restrictions.clear();
		trackConditions.Clear();
		return;
	}
	if (false == powered)
	{
		powered = true;
		powerUpTimer = 0.0;
		clock = 0.0;
		say("power_up_test");
	}
	clock += dt;
	if (mode != EtcsMode::noPower)
		return;
	powerUpTimer += dt;
	if (powerUpTimer < kPowerUpTime)
		return;
	// the test passed: stand by, the driver id is asked for, and the test of the brakes is due after the restart
	unsay("power_up_test");
	enterMode(EtcsMode::standBy);
	start = EtcsStartStep::driverId;
	test.result = EtcsBrakeTest::due;
	say("brake_test_due");
}

void EtcsOnboard::moveOn(AtpInputs const &Inputs, double const dt)
{
	odometer += Inputs.moved;
	if (dt > 0.0)
	{
		// the speed of a step swings with the train on its couplers, and its change over a step all the more: smoothed twice over
		// the time, not over the steps, so that the compensation of the acceleration doesn't throw the limits about
		auto const share{dt / (kAccelerationLag + dt)};
		measuredAcceleration = std::lerp(measuredAcceleration, (Inputs.velocity - speed) / 3.6 / dt, share);
		acceleration = std::lerp(acceleration, measuredAcceleration, share);
	}
	speed = Inputs.velocity;
	if (Inputs.cab != cab)
	{
		// driven from the other cab the train faces the other way: the movement it supervises starts anew
		auto const closed{cab != 0};
		cab = Inputs.cab;
		farthest = odometer;
		if (closed)
			closeDesk();
	}
	trackConditions.Update({odometer, train.length, speed, clock});
	auto const rear{odometer - train.length};
	if (std::erase_if(restrictions, [rear](EtcsSpeedRestriction const &Restriction) { return Restriction.start + Restriction.length < rear; }) > 0)
		supervisorDirty = true;
	if (std::erase_if(crossings, [rear](Crossing const &Stored) { return Stored.crossing.start + Stored.crossing.length < rear; }) > 0)
		supervisorDirty = true;
}

// the desk of the cab closed: the mission ends and the system stands by (SUBSET-026 4.6.3, transition 29). what it was given lies
// along the odometer, which runs the other way from the other cab; the train data stays, as the EVC stores it
void EtcsOnboard::closeDesk()
{
	if (mode == EtcsMode::isolation || mode == EtcsMode::systemFailure || mode == EtcsMode::nonLeading)
		return;
	enterMode(EtcsMode::standBy);
	if (start != EtcsStartStep::notStarted)
		start = EtcsStartStep::driverId;
	acks.clear();
	authorityRequested = false;
	overrideActive = false;
	staffResponsible = {};
	hasTransition = false;
	transitionAckDue = false;
	postTripBack = false;
	restrictions.clear();
	trackConditions.Clear();
	supervisorDirty = true;
}

void EtcsOnboard::protectMovement(AtpInputs const &Inputs)
{
	// the post trip: back over the distance allowed the service brake, for each further movement back (4.4.14.1.3)
	postTripBack = mode == EtcsMode::postTrip && Inputs.moved < 0.0 && odometer < postTripFrom - etcsvalues::postTripDistance;
	// the standstill supervision of the stand by mode, of a train a person drives working the DMI (3.14.2)
	auto const standingBy{mode == EtcsMode::standBy && Inputs.personDriving};
	if (auto const guarded{cab != 0 && (mode == EtcsMode::postTrip || forwardOnly(mode) || standingBy)}; false == guarded || runaway)
	{
		farthest = odometer;
		return;
	}
	// the movement against the way allowed, over D_NVROLL from the farthest place reached the allowed way: forward in the post
	// trip, back otherwise (3.14.3); standing by, either way from where the train stood
	if (standingBy)
	{
		if (std::abs(odometer - farthest) <= etcsvalues::rollAwayDistance)
			return;
	}
	else if (mode == EtcsMode::postTrip)
	{
		farthest = std::min(farthest, odometer);
		if (odometer - farthest <= etcsvalues::rollAwayDistance)
			return;
	}
	else
	{
		farthest = std::max(farthest, odometer);
		if (farthest - odometer <= etcsvalues::rollAwayDistance)
			return;
	}
	runaway = true;
	say("runaway_movement", true);
}

void EtcsOnboard::transitions(AtpInputs const &Inputs, double const dt)
{
	static_cast<void>(Inputs);
	connectRadio(dt);
	superviseContact();
	askTransitionAcknowledgement();
	if (hasTransition && odometer >= transition.at)
	{
		hasTransition = false;
		changeLevel(transition.level);
	}
	modeProfile();
	superviseAcknowledgements();
	if (overrideActive)
	{
		overrideTimer += dt;
		if (odometer - overrideFrom > etcsvalues::overrideDistance || overrideTimer > etcsvalues::overrideTime)
		{
			overrideActive = false;
			unsay("override_active");
		}
	}
	// in level 1 the train trips once its antenna is past the end, so it reads the group at the signal before (3.13.10.2.7); in
	// level 2 once its head is (3.13.10.2.6)
	if (auto const passing{level == EtcsLevel::level1 ? odometer - config.antenna : odometer}; supervisesAuthority() && hasAuthority && false == overrideActive && passing > authority.endOfAuthority + kTripTolerance)
		trip("trip_end_of_authority");
	passCrossings();
	if (auto const pastCrossing = [this](Crossing const &Stored) { return false == Stored.passing && odometer > Stored.crossing.start + kTripTolerance; }; supervisesAuthority() && false == overrideActive && std::ranges::any_of(crossings, pastCrossing))
		trip("trip_end_of_authority");
	// the distance of the staff responsible mode overpassed (4.4.11.1.3 b)
	if (auto const end{staffResponsibleEnd()}; end.has_value() && false == overrideActive && odometer > *end + kTripTolerance)
		trip("trip_staff_responsible_distance");
	auto const standing{speed < kStandstill};
	if (mode == EtcsMode::trip && standing)
		ask(EtcsAcknowledgement::trip);
	// the emergency brake of a movement the mode doesn't allow is released at a standstill, acknowledged (3.14.1.5)
	if (runaway && standing)
		ask(EtcsAcknowledgement::runaway);
}

void EtcsOnboard::callRadioBlockCentre(int const Number)
{
	radioBlockCentre = Number;
	radio = EtcsRadio::connecting;
	radioTimer = 0.0;
	say("rbc_connecting");
}

void EtcsOnboard::connectRadio(double const dt)
{
	if (radio != EtcsRadio::connecting)
		return;
	radioTimer += dt;
	if (radioTimer >= kRadioConnectTime)
	{
		radio = EtcsRadio::connected;
		unsay("rbc_connecting");
		say("rbc_connected", false, true, etcsvalues::messageTime);
	}
}

void EtcsOnboard::superviseAcknowledgements()
{
	// a transition which needs it not acknowledged within the time after the border: the service brake until it is (5.10.4.2);
	// the same for the mode of an area of the mode profile reached (4.6.3)
	auto const late = [this](EtcsAcknowledgement const Kind) {
		auto const since{askedSince(Kind)};
		return since >= 0.0 && clock - since > etcsvalues::acknowledgeTime;
	};
	auto const transitionLate{false == hasTransition && late(EtcsAcknowledgement::levelTransition)};
	auto const modeLate{late(EtcsAcknowledgement::onSight) || late(EtcsAcknowledgement::shunting) || late(EtcsAcknowledgement::limitedSupervision)};
	// a text of the track to be acknowledged, its end reached without it: the brake it asks for (3.14.1.7.5)
	auto textBrake{0};
	for (auto const &message : messages)
		if (message.shown.acknowledge && message.endAt >= 0.0 && odometer >= message.endAt)
			textBrake = std::max(textBrake, message.confirm);
	serviceForAcknowledgement = transitionLate || modeLate || textBrake == 2;
	emergencyForAcknowledgement = textBrake == 3;
}

void EtcsOnboard::superviseContact()
{
	// a train out of level 2, or shunting with its session closed, waits for no message: none would come to release the brake
	if (contactLost && (level != EtcsLevel::level2 || mode == EtcsMode::shunting))
	{
		contactLost = false;
		unsay("communication_error");
	}
	// the time runs while the train has a session of level 2 out of a radio hole (3.16.3.4.1)
	if (auto const supervised{RadioSession() && level == EtcsLevel::level2 && running(mode) && mode != EtcsMode::postTrip}; false == supervised)
	{
		lastRadio = clock;
		return;
	}
	if (contactLost || clock - lastRadio <= etcsvalues::contactTime)
		return;
	contactLost = true;
	say("communication_error", true);
}

void EtcsOnboard::passCrossings()
{
	auto const standing{speed < kStandstill};
	for (auto &stored : crossings)
	{
		auto const &crossing{stored.crossing};
		if (stored.passing || odometer > crossing.start)
			continue;
		if (auto const passes{crossing.stopArea >= 0.0 ? standing && odometer >= crossing.start - crossing.stopArea
		                                               : speed <= crossing.speed && supervision.permitted <= crossing.speed + 0.5};
		    false == passes)
			continue;
		stored.passing = true;
		stored.passingFrom = odometer;
		supervisorDirty = true;
	}
}

double EtcsOnboard::modeSpeed() const
{
	if (overrideActive)
		return etcsvalues::overrideSpeed;
	switch (mode)
	{
	case EtcsMode::staffResponsible: return staffResponsible.speed > 0.0 ? staffResponsible.speed : etcsvalues::staffResponsibleSpeed;
	case EtcsMode::shunting: return etcsvalues::shuntingSpeed;
	case EtcsMode::onSight: return etcsvalues::onSightSpeed;
	case EtcsMode::limitedSupervision: return etcsvalues::limitedSupervisionSpeed;
	case EtcsMode::unfitted: return etcsvalues::unfittedSpeed;
	default: return kNoLimit;
	}
}

bool EtcsOnboard::supervisesAuthority() const
{
	return mode == EtcsMode::fullSupervision || mode == EtcsMode::onSight || mode == EtcsMode::limitedSupervision;
}

std::optional<double> EtcsOnboard::staffResponsibleEnd() const
{
	if (mode != EtcsMode::staffResponsible || staffResponsible.distance < 0.0)
		return std::nullopt;
	return staffResponsible.from + staffResponsible.distance;
}

std::vector<EtcsSpeedStep> EtcsOnboard::mostRestrictiveProfile() const
{
	// the speed of the train as last confirmed, which the brake model takes too: data being entered anew doesn't change it
	auto const ceiling{std::min({train.Valid() ? train.maxSpeed : config.maxSpeed, config.maxSpeed, modeSpeed()})};
	if (false == supervisesAuthority())
		return {{odometer, ceiling}};
	// the static profile, the temporary restrictions and the areas of the mode profile: a higher speed is in force once the
	// whole train is past the lower one
	std::vector<SpeedSpan> spans;
	addStaticSpans(staticProfile, spans);
	for (auto const &restriction : restrictions)
		spans.emplace_back(restriction.start, restriction.start + restriction.length, restriction.speed);
	for (auto const &stored : crossings)
		if (stored.passing)
			spans.emplace_back(stored.passingFrom, stored.crossing.start + stored.crossing.length, stored.crossing.speed);
	for (auto const &area : modeAreas)
	{
		auto const end{area.mode == EtcsMode::shunting ? std::numeric_limits<double>::max() : area.start + area.length};
		spans.emplace_back(area.start, end, area.speed);
	}
	std::vector places{odometer};
	for (auto const &span : spans)
	{
		places.push_back(span.start);
		if (span.end < std::numeric_limits<double>::max())
			places.push_back(span.end + train.length);
	}
	// a place that is not a number can't be ordered: sorting it is undefined
	std::erase_if(places, [](double const Place) { return std::isnan(Place); });
	std::ranges::sort(places);
	std::vector<EtcsSpeedStep> profile;
	for (auto const place : places)
	{
		if (place < odometer)
			continue;
		auto const limit{speedOver(spans, place, train.length, ceiling)};
		if (profile.empty() || limit != profile.back().speed)
			profile.emplace_back(place, limit);
	}
	return profile;
}

std::vector<EtcsTarget> EtcsOnboard::targetsOf(std::vector<EtcsSpeedStep> const &Profile) const
{
	using enum EtcsTarget::Kind;

	std::vector<EtcsTarget> targets;
	for (std::size_t i = 1; i < Profile.size(); ++i)
		if (Profile[i].speed < Profile[i - 1].speed)
			targets.emplace_back(speedDecrease, Profile[i].start, Profile[i].speed);
	// the end of the distance of the staff responsible mode, braked to as to an end of an authority (4.4.11.1.3 b)
	if (auto const end{staffResponsibleEnd()}; end.has_value())
	{
		targets.emplace_back(endOfAuthority, *end, 0.0);
		targets.emplace_back(supervisedLocation, *end, 0.0);
	}
	if (false == supervisesAuthority())
		return targets;
	// the start of a level crossing not protected: an end and a supervised location with no release speed (3.12.5.8)
	for (auto const &stored : crossings)
	{
		if (stored.passing)
			continue;
		targets.emplace_back(endOfAuthority, stored.crossing.start, 0.0);
		targets.emplace_back(supervisedLocation, stored.crossing.start, 0.0);
	}
	if (false == hasAuthority)
		return targets;
	if (authority.targetSpeed > 0.0)
	{
		// the limit of the authority: a lower speed there, not an end
		targets.emplace_back(speedDecrease, authority.endOfAuthority, authority.targetSpeed);
		return targets;
	}
	targets.emplace_back(endOfAuthority, authority.endOfAuthority, 0.0, true);
	targets.emplace_back(supervisedLocation, authority.endOfAuthority + authority.dangerPoint, 0.0, true);
	return targets;
}

void EtcsOnboard::supervise(AtpInputs const &Inputs)
{
	static_cast<void>(Inputs);
	if (auto const supervised{running(mode) && mode != EtcsMode::nationalSystem}; false == supervised)
	{
		supervision = {};
		brakes.supervisionService = false;
		brakes.service = serviceForAcknowledgement || contactLost;
		brakes.emergency = mode == EtcsMode::trip || runaway || (brakes.emergency && speed >= kStandstill && mode != EtcsMode::standBy);
		brakes.tractionCutOff = brakes.service || brakes.emergency;
		return;
	}
	auto const profile{mostRestrictiveProfile()};
	auto const targets{targetsOf(profile)};
	if (auto const sameTargets{std::ranges::equal(targets, preparedTargets, [](EtcsTarget const &A, EtcsTarget const &B) { return A.kind == B.kind && A.location == B.location && A.speed == B.speed && A.release == B.release; })};
	    supervisorDirty || false == sameTargets)
	{
		EtcsBrakeModel model;
		model.train = train;
		model.tractionCutOff = config.tractionCutOff;
		supervisor.Prepare(model, targets, gradients);
		preparedTargets = targets;
		supervisorDirty = false;
	}
	EtcsSupervisionInput input;
	input.front = odometer;
	input.speed = speed;
	input.acceleration = acceleration;
	input.profile = profile;
	input.gradients = gradients;
	if (hasAuthority && supervisesAuthority() && authority.targetSpeed <= 0.0)
	{
		// the release speed of the authority, or worked out on board from its danger point when it gives none (3.13.9.4.3)
		input.releaseSpeed = authority.releaseSpeed > 0.0 ? authority.releaseSpeed : supervisor.ReleaseSpeed();
	}
	auto const previous{supervision};
	supervision = supervisor.Supervise(input);
	followStatus(previous);
	// the brakes: the emergency one until the train stands, the service one of the supervision until the speed is back under the
	// permitted one. the traction is cut off with a brake applied, not by the warning, which only sounds (3.13.10.3)
	brakes.emergency = supervision.emergencyBrake || runaway || emergencyForAcknowledgement || (brakes.emergency && speed >= kStandstill);
	brakes.supervisionService = supervision.serviceBrake || (brakes.supervisionService && speed > supervision.permitted);
	brakes.service = brakes.supervisionService || serviceForAcknowledgement || postTripBack || contactLost;
	brakes.tractionCutOff = brakes.service || brakes.emergency;
	supervision.status = EtcsNextStatus(previous.status, supervision, speed, brakes.supervisionService || brakes.emergency);
	// a brake intervention released without an acknowledgement: the information sound (ERA_ERTMS_015560 8.2.2.3.6)
	if (previous.status == EtcsSupervisionStatus::intervention && supervision.status != EtcsSupervisionStatus::intervention)
		++informationSound;
}

void EtcsOnboard::followStatus(EtcsSupervision const &Previous)
{
	using enum EtcsMonitoring;

	// the target speed monitoring lasts while its target is ahead: a train braking harder than the curve doesn't fall back to the
	// ceiling speed monitoring as its indication moves on with the lower speed (3.13.10.4)
	auto const sameTarget{std::abs(Previous.targetLocation - supervision.targetLocation) < 1.0 && Previous.targetSpeed == supervision.targetSpeed};
	if (supervision.monitoring == ceiling && Previous.monitoring != ceiling && sameTarget && supervision.targetDistance > 0.0)
	{
		supervision.monitoring = target;
		supervision.targetMonitoring = true;
		supervision.releaseSpeed = Previous.releaseSpeed;
		supervision.timeToIndication = -1.0;
	}
	// the time to indication shown in the full supervision: the information sound, once for a target (ERA_ERTMS_015560 8.2.2.5.7)
	if (mode == EtcsMode::fullSupervision && supervision.timeToIndication >= 0.0 && std::abs(supervision.targetLocation - timeToIndicationTarget) >= 1.0)
	{
		timeToIndicationTarget = supervision.targetLocation;
		++informationSound;
	}
	// the information sound as the train comes into the target or the release speed monitoring, and as the most restrictive
	// target changes in it; not in limited supervision (ERA_ERTMS_015560 7.4.1.1, 7.5.1.1)
	if (mode == EtcsMode::limitedSupervision)
		return;
	auto const leftCeiling{Previous.monitoring == ceiling && supervision.monitoring != ceiling};
	auto const newTarget{Previous.monitoring == target && supervision.monitoring == target && false == sameTarget};
	if (leftCeiling || newTarget)
		++informationSound;
}

AtpDemand EtcsOnboard::demandOf() const
{
	AtpDemand demand;
	auto const testApplies{test.phase == 1 || test.phase == 3};
	demand.emergencyBrake = brakes.emergency || testApplies;
	demand.serviceBrake = brakes.service;
	demand.tractionCutOff = brakes.tractionCutOff || testApplies || test.phase == 5;
	if (config.trainInterface && running(mode))
	{
		// the vehicle lowers the pantographs by itself; a neutral section only tells the driver to open the main circuit breaker
		demand.lowerPantographs = trackConditions.Orders().lowerPantographs;
	}
	return demand;
}

void EtcsOnboard::runBrakeTest(AtpInputs const &Inputs, double const dt)
{
	if (test.phase == 0)
		return;
	if (Inputs.velocity > 0.5)
	{
		endBrakeTest(EtcsBrakeTest::aborted, "brake_test_aborted");
		return;
	}
	test.timer += dt;
	if (auto const applying{test.phase == 1 || test.phase == 3}; applying && (Inputs.brakePipe < kTestPipeDrop || test.timer > kTestApplyTime))
	{
		// a valve which vented the pipe in time passed; the driver charges the pipe again with the brake valve
		auto const vented{Inputs.brakePipe < kTestPipeDrop};
		if (test.phase == 1)
			test.firstPassed = vented;
		else
			test.secondPassed = vented;
		++test.phase;
		test.timer = 0.0;
		say("brake_test_charge", true);
		return;
	}
	if (test.phase == 2 || test.phase == 4)
	{
		if (Inputs.brakePipe >= kTestPipeCharged)
		{
			unsay("brake_test_charge");
			++test.phase;
			test.timer = 0.0;
		}
		else if (test.timer > kTestChargeTime)
			endBrakeTest(EtcsBrakeTest::aborted, "brake_test_not_charged");
		return;
	}
	if (test.phase != 5 || test.timer < kTestTractionTime)
		return;
	if (test.firstPassed && test.secondPassed)
		endBrakeTest(EtcsBrakeTest::passed, "brake_test_passed");
	else if (test.firstPassed || test.secondPassed)
		endBrakeTest(EtcsBrakeTest::partlyFailed, "brake_test_partly_failed");
	else
		endBrakeTest(EtcsBrakeTest::failed, "brake_test_failed");
}

void EtcsOnboard::endBrakeTest(EtcsBrakeTest const Result, std::string const &Code)
{
	test.phase = 0;
	test.result = Result;
	unsay("brake_test_running");
	unsay("brake_test_charge");
	if (Result == EtcsBrakeTest::passed)
		unsay("brake_test_due");
	say(Code, Result != EtcsBrakeTest::passed);
}

bool EtcsOnboard::brakeTestAllowed() const
{
	// at a standstill, in a mode which doesn't move the train by itself (ETCS p.30)
	switch (mode)
	{
	case EtcsMode::noPower:
	case EtcsMode::shunting:
	case EtcsMode::trip:
	case EtcsMode::nonLeading:
	case EtcsMode::isolation:
	case EtcsMode::systemFailure: return false;
	default: return speed < kStandstill && test.phase == 0;
	}
}

bool EtcsOnboard::Read(AtpTelegram const &Telegram)
{
	using enum EtcsLevel;

	if (Telegram.system != AtpSystem::etcs || false == Telegram.etcs.has_value())
		return false;
	// in shunting, with or without a mission, a balise group only trips the train by "stop if in shunting"; the rest isn't taken
	// (SUBSET-026 4.4.8.1.1, 4.4.8.1.5)
	if (mode == EtcsMode::shunting)
	{
		if (Telegram.etcs->stopIfInShunting)
			trip("trip_stop_in_shunting");
		return true;
	}
	if (start != EtcsStartStep::running)
		return false;
	if (false == running(mode) && mode != EtcsMode::trip)
		return false;
	auto const &message{*Telegram.etcs};
	if (message.levelTransition.has_value())
		announce(*message.levelTransition);
	if (auto const etcsArea{level == level1 || level == level2 || transitionTo(level1) || transitionTo(level2)}; etcsArea)
		takeAnnouncements(message);
	// the authority of level 1 is taken in level 1, and before its border, so the train runs on in full supervision past it
	if (level != level1 && false == transitionTo(level1))
		return true;
	if (level == level1 && mode == EtcsMode::staffResponsible && message.stopIfInStaffResponsible && false == overrideActive)
	{
		trip("trip_stop_in_staff_responsible");
		return true;
	}
	// the post trip takes no authority of a balise group: Start takes the train into the staff responsible mode first (4.4.14.1.6)
	if (false == message.authority.has_value() || mode == EtcsMode::postTrip)
		return true;
	// the override lets the train past the signal at stop: the authority of its group, ending at the signal, isn't taken
	if (overrideActive && message.stopIfInStaffResponsible)
		return true;
	accept(message);
	// on sight and limited supervision last to the end of their area (modeProfile())
	if (level == level1 && mode == EtcsMode::staffResponsible)
		enterMode(EtcsMode::fullSupervision);
	return true;
}

bool EtcsOnboard::transitionTo(EtcsLevel const Level) const
{
	return hasTransition && transition.level == Level;
}

bool EtcsOnboard::stopByRadio(bool const Stop)
{
	if (Stop)
	{
		// the unconditional emergency stop trips a train the system supervises (SUBSET-026 3.10, Ir-1b 20.1)
		if (auto const supervised{supervisesAuthority() || mode == EtcsMode::staffResponsible}; false == emergencyStopped && supervised)
			trip("trip_emergency_stop");
		emergencyStopped = true;
		return true;
	}
	if (emergencyStopped)
	{
		emergencyStopped = false;
		say("emergency_stop_revoked", true, true, etcsvalues::messageTime);
	}
	return false;
}

bool EtcsOnboard::RadioSession() const
{
	// the radio block centre sends the authority in level 2, and before its border; not in a radio hole (3.12.1.3)
	return radio == EtcsRadio::connected && (level == EtcsLevel::level2 || transitionTo(EtcsLevel::level2)) && false == trackConditions.InRadioHole();
}

bool EtcsOnboard::Radio(EtcsMessage const &Message)
{
	auto const waitingForStart{mode == EtcsMode::standBy && start == EtcsStartStep::running};
	if (false == RadioSession() || (false == running(mode) && false == waitingForStart))
		return false;
	lastRadio = clock;
	if (contactLost)
	{
		contactLost = false;
		unsay("communication_error");
	}
	if (stopByRadio(Message.emergencyStop))
		return true;
	if (Message.levelTransition.has_value())
		announce(*Message.levelTransition);
	takeAnnouncements(Message);
	if (false == Message.authority.has_value())
		return true;
	// in the staff responsible mode and the post trip the radio block centre gives an authority once Start asked for it (Ir-1b
	// 17.4): a train let past a signal by the dispatcher isn't taken back to the signal behind it
	auto const asked{waitingForStart || mode == EtcsMode::staffResponsible || mode == EtcsMode::postTrip};
	if (asked && false == authorityRequested)
		return true;
	accept(Message);
	if (level == EtcsLevel::level2 && asked)
	{
		authorityRequested = false;
		drop(EtcsAcknowledgement::staffResponsible);
		enterMode(EtcsMode::fullSupervision);
	}
	return true;
}

void EtcsOnboard::accept(EtcsMessage const &Message)
{
	auto const base{odometer};
	if (Message.authority.has_value())
	{
		authority = *Message.authority;
		authority.endOfAuthority += base;
		authority.received = base;
		hasAuthority = true;
	}
	staticProfile.clear();
	for (auto const &step : Message.speedProfile)
		staticProfile.push_back({base + step.start, step.speed});
	if (false == Message.gradients.empty())
	{
		gradients.clear();
		for (auto const &step : Message.gradients)
			gradients.push_back({base + step.start, step.gradient});
	}
	supervisorDirty = true;
}

void EtcsOnboard::takeAnnouncements(EtcsMessage const &Message)
{
	auto const base{odometer};
	trackConditions.Take(Message.conditions, base);
	for (auto const id : Message.revokedRestrictions)
		std::erase_if(restrictions, [id](EtcsSpeedRestriction const &Stored) { return Stored.id == id; });
	for (auto restriction : Message.restrictions)
	{
		restriction.start += base;
		// a restriction of the same number replaces the one stored; one without a number those over the same track (3.11.5)
		std::erase_if(restrictions, [&restriction](EtcsSpeedRestriction const &Stored) {
			if (restriction.id != 0)
				return Stored.id == restriction.id;
			return Stored.start < restriction.start + restriction.length && restriction.start < Stored.start + Stored.length;
		});
		restrictions.push_back(restriction);
	}
	for (auto area : Message.modeAreas)
	{
		area.start += base;
		std::erase_if(modeAreas, [&area](EtcsModeArea const &Stored) { return std::abs(Stored.start - area.start) < 1.0; });
		modeAreas.push_back(area);
	}
	takeCrossings(Message.levelCrossings);
	takeText(Message.text);
	supervisorDirty = true;
}

void EtcsOnboard::takeCrossings(std::vector<EtcsLevelCrossing> const &Given)
{
	for (auto crossing : Given)
	{
		// a crossing of the same identity replaces the one stored; one protected is passed as the line (3.12.5.3)
		std::erase_if(crossings, [&crossing](Crossing const &Stored) { return Stored.crossing.id == crossing.id; });
		if (crossing.isProtected)
			continue;
		crossing.start += odometer;
		crossings.emplace_back(crossing);
	}
}

void EtcsOnboard::takeText(EtcsTrackText const &Text)
{
	if (Text.text.empty())
		return;
	auto const code{"text:" + Text.text};
	unsay(code);
	StoredMessage message;
	message.shown = {++messageCounter, code, Text.important, Text.confirm > 0};
	message.confirm = Text.confirm;
	if (Text.length >= 0.0)
		message.endAt = odometer + Text.length;
	else if (Text.confirm == 0)
		message.until = clock + etcsvalues::messageTime;
	messages.push_back(message);
	if (Text.confirm > 0)
		ask(EtcsAcknowledgement::text);
	else if (Text.important)
		++informationSound; // an auxiliary text comes without it (ERA_ERTMS_015560 8.2.3.4.7 h)
}

void EtcsOnboard::modeProfile()
{
	auto const supervised{supervisesAuthority()};
	for (auto const &area : modeAreas)
	{
		if (auto const inside{odometer >= area.start && (area.mode == EtcsMode::shunting || odometer < area.start + area.length)}; false == inside || false == supervised)
			continue;
		reachModeArea(area);
	}
	// an area of on sight or of limited supervision the whole train left: full supervision again, unless the train is in another
	auto const rear{odometer - train.length};
	auto const left = [rear](EtcsModeArea const &Area) { return Area.mode != EtcsMode::shunting && rear > Area.start + Area.length; };
	auto const within = [this](EtcsModeArea const &Area) { return odometer >= Area.start && odometer - train.length <= Area.start + Area.length; };
	if (auto const inArea{mode == EtcsMode::onSight || mode == EtcsMode::limitedSupervision}; inArea && hasAuthority && std::ranges::any_of(modeAreas, left) && std::ranges::none_of(modeAreas, within))
		enterMode(EtcsMode::fullSupervision);
	if (std::erase_if(modeAreas, left) > 0)
		supervisorDirty = true;
}

void EtcsOnboard::reachModeArea(EtcsModeArea const &Area)
{
	// the head reached the area: on sight and limited supervision right away, shunting once the driver acknowledges it; the
	// service brake follows an acknowledgement late (SUBSET-026 4.6.3)
	if (Area.mode != EtcsMode::shunting && mode != Area.mode)
		enterMode(Area.mode);
	// each area is asked for once
	if (std::abs(Area.start - modeAreaAsked) < 1.0)
		return;
	modeAreaAsked = Area.start;
	ask(acknowledgementOf(Area.mode));
}

bool EtcsOnboard::fitted(EtcsLevel const Level) const
{
	using enum EtcsLevel;

	return (Level == level1 && config.level1) || (Level == level2 && config.level2) || (Level == ntc && config.nationalSystem) ||
	       Level == level0;
}

void EtcsOnboard::announce(EtcsLevelTransition const &Order)
{
	// the level of the highest priority the train is fitted for, as the table of packet 41 orders them; none: the order is left as it is
	auto chosen{Order};
	if (false == fitted(chosen.level))
	{
		auto const lower{std::ranges::find_if(Order.alternatives, [this](EtcsLevel const Level) { return fitted(Level); })};
		if (lower == Order.alternatives.end())
			return;
		chosen.level = *lower;
	}
	if (chosen.level == level || (hasTransition && chosen.level == transition.level))
		return;
	hasTransition = true;
	transition = chosen;
	transition.at += odometer;
	say("announce_level_" + levelCode(chosen.level));
	// to level 0 and to the national system the driver acknowledges, not in the mode NL (5.10.4.1): asked for as the head passes
	// the place the track gave in rear of the border, or as the order comes
	transitionAckDue = acknowledgedTransition(chosen.level) && mode != EtcsMode::nonLeading;
	transitionAckFrom = chosen.acknowledgeWindow < 0.0 ? odometer : std::max(transition.at - chosen.acknowledgeWindow, odometer);
	askTransitionAcknowledgement();
	if (chosen.level == EtcsLevel::level2 && radio != EtcsRadio::connected)
	{
		callRadioBlockCentre(chosen.rbc.empty() ? std::max(radioBlockCentre, 1) : std::atoi(chosen.rbc.c_str()));
	}
}

void EtcsOnboard::askTransitionAcknowledgement()
{
	if (false == transitionAckDue || odometer < transitionAckFrom)
		return;
	transitionAckDue = false;
	ask(EtcsAcknowledgement::levelTransition);
}

void EtcsOnboard::changeLevel(EtcsLevel const Level)
{
	level = Level;
	storedLevel = Level;
	unsay("announce_level_" + levelCode(Level));
	say("level_" + levelCode(Level), false, true, etcsvalues::messageTime);
	// the time to acknowledge runs from the border
	for (auto &ack : acks)
		if (ack.kind == EtcsAcknowledgement::levelTransition)
			ack.since = clock;
	switch (Level)
	{
	case EtcsLevel::level0:
		dropAuthority();
		enterMode(EtcsMode::unfitted);
		break;
	case EtcsLevel::ntc:
		dropAuthority();
		enterMode(EtcsMode::nationalSystem);
		break;
	case EtcsLevel::level2:
		if (radio != EtcsRadio::connected)
			say("rbc_failed", true);
		[[fallthrough]];
	default:
		if (hasAuthority)
			enterMode(EtcsMode::fullSupervision);
		else
		{
			enterMode(EtcsMode::staffResponsible);
			say("no_authority_at_border", true);
		}
		break;
	}
}

void EtcsOnboard::enterMode(EtcsMode const Mode)
{
	if (Mode == mode)
		return;
	auto const left{mode};
	mode = Mode;
	supervisorDirty = true;
	farthest = odometer;
	if (Mode == EtcsMode::staffResponsible || Mode == EtcsMode::standBy || Mode == EtcsMode::shunting || Mode == EtcsMode::postTrip)
		dropAuthority();
	// the staff responsible mode starts with the national values (4.4.11.1.6.2)
	if (Mode == EtcsMode::staffResponsible)
		staffResponsible = {};
	if (Mode == EtcsMode::postTrip)
		postTripFrom = odometer;
	// the reason of the trip is told till the post trip is left (ERA_ERTMS_015560 table 68)
	if (left == EtcsMode::postTrip)
	{
		std::erase_if(messages, [](StoredMessage const &Stored) { return Stored.shown.code.starts_with("trip_"); });
		drop(EtcsAcknowledgement::trip);
	}
	// the modes the system status messages tell (table 68); the symbol of a mode tells the others
	if (Mode == EtcsMode::fullSupervision)
		say("entering_fs", true, true, etcsvalues::messageTime);
	else if (Mode == EtcsMode::onSight)
		say("entering_os", true, true, etcsvalues::messageTime);
}

void EtcsOnboard::trip(std::string const &Code)
{
	enterMode(EtcsMode::trip);
	brakes.emergency = true;
	overrideActive = false;
	authorityRequested = false;
	dropAuthority();
	say(Code, true);
}

void EtcsOnboard::dropAuthority()
{
	hasAuthority = false;
	authority = {};
	staticProfile.clear();
	modeAreas.clear();
	crossings.clear();
	supervisorDirty = true;
}

void EtcsOnboard::Request(EtcsRequest const Request, int const Value)
{
	if (false == powered || mode == EtcsMode::noPower)
		return;
	auto const standing{speed < kStandstill};
	switch (Request)
	{
	case EtcsRequest::driverId:
		driverId = Value;
		if (start == EtcsStartStep::driverId)
			start = EtcsStartStep::level;
		break;
	case EtcsRequest::level: requestLevel(Value); break;
	case EtcsRequest::radioBlockCentre: requestRadioBlockCentre(Value); break;
	case EtcsRequest::trainRunningNumber:
		trainRunningNumber = Value;
		if (start == EtcsStartStep::trainRunningNumber)
			start = EtcsStartStep::start;
		break;
	case EtcsRequest::brakePercentage:
	case EtcsRequest::trainLength:
	case EtcsRequest::maxSpeed:
	case EtcsRequest::brakeRegime:
	case EtcsRequest::trainCategory:
	case EtcsRequest::confirmTrainData:
		if (standing)
			setTrainData(Request, Value);
		break;
	case EtcsRequest::start:
		if (standing)
			requestStart();
		break;
	case EtcsRequest::acknowledge: acknowledge(); break;
	case EtcsRequest::overrideEndOfAuthority: requestOverride(); break;
	case EtcsRequest::shunting: requestShunting(Value != 0); break;
	case EtcsRequest::nonLeading:
		if (standing && Value != 0 && mode == EtcsMode::standBy)
			enterMode(EtcsMode::nonLeading);
		else if (standing && Value == 0 && mode == EtcsMode::nonLeading)
			enterMode(EtcsMode::standBy);
		break;
	case EtcsRequest::brakeTest: requestBrakeTest(); break;
	case EtcsRequest::reboot:
		if (standing)
		{
			// the EVC restarts: the power up test again
			AtpInputs off;
			power(off, 0.0);
		}
		break;
	case EtcsRequest::staffResponsibleSpeed:
	case EtcsRequest::staffResponsibleDistance:
		if (standing && mode == EtcsMode::staffResponsible)
			setStaffResponsible(Request, Value);
		else
			say("data_invalid");
		break;
	default: break;
	}
}

void EtcsOnboard::setTrainData(EtcsRequest const Request, int const Value)
{
	auto const value{static_cast<double>(Value)};
	auto valid{true};
	switch (Request)
	{
	case EtcsRequest::brakePercentage:
		valid = value >= kLeastBrakePercentage && value <= kMostBrakePercentage;
		entered.brakePercentage = valid ? value : 0.0;
		break;
	case EtcsRequest::trainLength:
		valid = value >= kLeastLength && value <= kMostLength;
		entered.length = valid ? value : 0.0;
		break;
	case EtcsRequest::maxSpeed:
		valid = value >= kLeastSpeed && value <= (brakeRegime == 0 ? kMostSpeedG : kMostSpeedP);
		entered.maxSpeed = valid ? value : 0.0;
		break;
	case EtcsRequest::brakeRegime:
		brakeRegime = Value == 0 ? 0 : 1;
		entered.category = brakeRegime == 0 ? EtcsTrainCategory::freightG : EtcsTrainCategory::passenger2;
		break;
	case EtcsRequest::trainCategory:
		entered.category = static_cast<EtcsTrainCategory>(std::clamp(Value, 0, 4));
		brakeRegime = entered.category == EtcsTrainCategory::freightG ? 0 : 1;
		break;
	default:
		valid = confirmTrainData();
		break;
	}
	// a value entered: the data is to be confirmed again (ERA_ERTMS_015560 10.6)
	if (Request != EtcsRequest::confirmTrainData)
		trainDataValid = false;
	if (false == valid)
		say("data_invalid");
}

bool EtcsOnboard::confirmTrainData()
{
	// the data confirmed: complete and consistent, the speed within the one of the regime; the supervision takes it then
	auto const valid{entered.Valid() && entered.maxSpeed <= (brakeRegime == 0 ? kMostSpeedG : kMostSpeedP)};
	trainDataValid = valid;
	if (false == valid)
		return false;
	train = entered;
	supervisorDirty = true;
	if (start == EtcsStartStep::trainData)
		start = EtcsStartStep::trainRunningNumber;
	return true;
}

void EtcsOnboard::requestLevel(int const Value)
{
	using enum physics::EtcsLevel;
	auto const chosen{levelOfRequest(Value)};
	if (auto const available{(chosen == level1 && config.level1) || (chosen == level2 && config.level2) || (chosen == ntc && config.nationalSystem) || chosen == level0}; false == available)
	{
		say("level_unavailable");
		return;
	}
	if (start == EtcsStartStep::running)
	{
		selectLevel(chosen);
		return;
	}
	storedLevel = chosen;
	if (start != EtcsStartStep::level)
		return;
	start = chosen == level2 ? EtcsStartStep::radioBlockCentre : EtcsStartStep::trainData;
}

void EtcsOnboard::requestRadioBlockCentre(int const Value)
{
	radioBlockCentre = Value;
	radio = Value > 0 ? EtcsRadio::connecting : EtcsRadio::failed;
	radioTimer = 0.0;
	say(Value > 0 ? "rbc_connecting" : "rbc_failed");
	if (start == EtcsStartStep::radioBlockCentre)
		start = EtcsStartStep::trainData;
}

void EtcsOnboard::requestStart()
{
	if (start == EtcsStartStep::start)
	{
		// the mission starts once the test of the emergency brake passed
		if (test.result == EtcsBrakeTest::passed)
			startMission();
		else
			say("brake_test_due");
	}
	else if (start == EtcsStartStep::running)
		restart();
}

void EtcsOnboard::requestBrakeTest()
{
	if (false == brakeTestAllowed())
	{
		say("brake_test_refused");
		return;
	}
	test = {};
	test.phase = 1;
	test.result = EtcsBrakeTest::running;
	say("brake_test_running");
}

void EtcsOnboard::setStaffResponsible(EtcsRequest const Request, int const Value)
{
	if (Request == EtcsRequest::staffResponsibleSpeed)
	{
		if (auto const most{std::min(etcsvalues::staffResponsibleSpeedMost, train.Valid() ? train.maxSpeed : config.maxSpeed)}; Value < kLeastStaffResponsibleSpeed || Value > most)
		{
			say("data_invalid");
			return;
		}
		staffResponsible.speed = Value;
	}
	else
	{
		staffResponsible.distance = Value > 0 ? static_cast<double>(Value) : -1.0;
		staffResponsible.from = odometer;
	}
	supervisorDirty = true;
}

void EtcsOnboard::startMission()
{
	using enum EtcsLevel;

	level = storedLevel;
	start = EtcsStartStep::running;
	acks.clear();
	switch (level)
	{
	case level0: ask(EtcsAcknowledgement::unfitted); break;
	case ntc: ask(EtcsAcknowledgement::nationalSystem); break;
	case level2:
		// the authority asked for: it takes the train into full supervision, the staff responsible mode is offered meanwhile
		authorityRequested = true;
		// the shunting closed the session, and its end leads straight to Start: the radio block centre is called again
		if (radio == EtcsRadio::none)
			callRadioBlockCentre(std::max(radioBlockCentre, 1));
		if (RadioSession() && hasAuthority)
		{
			authorityRequested = false;
			enterMode(EtcsMode::fullSupervision);
			break;
		}
		ask(EtcsAcknowledgement::staffResponsible);
		break;
	default: ask(EtcsAcknowledgement::staffResponsible); break;
	}
}

void EtcsOnboard::restart()
{
	if (level == EtcsLevel::level2 && (mode == EtcsMode::staffResponsible || mode == EtcsMode::postTrip))
	{
		authorityRequested = true;
		say("authority_requested", false, true, etcsvalues::messageTime);
		return;
	}
	if (level == EtcsLevel::level1 && mode == EtcsMode::postTrip)
		ask(EtcsAcknowledgement::staffResponsible);
}

void EtcsOnboard::selectLevel(EtcsLevel const Level)
{
	if (speed >= kStandstill || Level == level)
		return;
	// the mission goes on in the level selected, as a mission started in it: its mode acknowledged
	hasTransition = false;
	transitionAckDue = false;
	drop(EtcsAcknowledgement::levelTransition);
	unsay("announce_level_" + levelCode(transition.level));
	enterMode(EtcsMode::standBy);
	storedLevel = Level;
	if (Level == EtcsLevel::level2 && radio != EtcsRadio::connected)
	{
		callRadioBlockCentre(std::max(radioBlockCentre, 1));
	}
	startMission();
	say("level_" + levelCode(Level), false, true, etcsvalues::messageTime);
}

void EtcsOnboard::acknowledge()
{
	if (acks.empty())
		return;
	auto const what{acks.front().kind};
	acks.erase(acks.begin());
	switch (what)
	{
	case EtcsAcknowledgement::unfitted: enterMode(EtcsMode::unfitted); break;
	case EtcsAcknowledgement::nationalSystem: enterMode(EtcsMode::nationalSystem); break;
	case EtcsAcknowledgement::staffResponsible: enterMode(EtcsMode::staffResponsible); break;
	case EtcsAcknowledgement::shunting: enterMode(EtcsMode::shunting); break;
	case EtcsAcknowledgement::trip:
		brakes.emergency = false;
		enterMode(EtcsMode::postTrip);
		break;
	case EtcsAcknowledgement::runaway:
		runaway = false;
		brakes.emergency = false;
		farthest = odometer;
		unsay("runaway_movement");
		break;
	case EtcsAcknowledgement::text:
	{
		// the text goes on as one not to be acknowledged, without the sound, till its end (8.2.3.4.8)
		auto const found{std::ranges::find_if(messages, [](StoredMessage const &Stored) { return Stored.shown.acknowledge; })};
		if (found == messages.end())
			break;
		found->shown.acknowledge = false;
		if (found->endAt < 0.0)
			found->until = clock + etcsvalues::messageTime;
		break;
	}
	default: break; // on sight, limited supervision, a level transition: acknowledged, the brake of a late one released
	}
}

void EtcsOnboard::requestOverride()
{
	if (auto const allowed{speed < kStandstill && (level == EtcsLevel::level1 || level == EtcsLevel::level2) &&
	                       (supervisesAuthority() || mode == EtcsMode::staffResponsible || mode == EtcsMode::postTrip)};
	    false == allowed)
	{
		say("override_refused");
		return;
	}
	overrideActive = true;
	overrideFrom = odometer;
	overrideTimer = 0.0;
	enterMode(EtcsMode::staffResponsible);
	// the values of the staff responsible mode the driver entered give way to the national ones (4.4.11.1.6.5)
	staffResponsible = {};
	say("override_active");
}

void EtcsOnboard::requestShunting(bool const Enter)
{
	if (speed >= kStandstill)
		return;
	if (Enter)
	{
		if (auto const allowed{mode == EtcsMode::standBy || running(mode)}; false == allowed)
			return;
		enterMode(EtcsMode::shunting);
		if (level == EtcsLevel::level2)
			radio = EtcsRadio::none; // the end of the mission closes the session
		return;
	}
	if (mode != EtcsMode::shunting)
		return;
	enterMode(EtcsMode::standBy);
	start = trainDataValid ? EtcsStartStep::start : EtcsStartStep::trainData;
}

void EtcsOnboard::ask(EtcsAcknowledgement const Kind)
{
	if (asking(Kind))
		return;
	acks.push_back({Kind, clock});
	++informationSound;
}

void EtcsOnboard::drop(EtcsAcknowledgement const Kind)
{
	std::erase_if(acks, [Kind](Asked const &Entry) { return Entry.kind == Kind; });
}

bool EtcsOnboard::asking(EtcsAcknowledgement const Kind) const
{
	return askedSince(Kind) >= 0.0;
}

double EtcsOnboard::askedSince(EtcsAcknowledgement const Kind) const
{
	auto const found{std::ranges::find(acks, Kind, &Asked::kind)};
	return found != acks.end() ? found->since : -1.0;
}

void EtcsOnboard::say(std::string const &Code, bool const Important, bool const Sound, double const Lifetime)
{
	unsay(Code);
	StoredMessage message;
	message.shown = {++messageCounter, Code, Important, false};
	if (Lifetime > 0.0)
		message.until = clock + Lifetime;
	messages.push_back(message);
	// the oldest goes first, a text to be acknowledged stays
	while (messages.size() > kMessagesKept)
	{
		auto const oldest{std::ranges::find_if(messages, [](StoredMessage const &Stored) { return false == Stored.shown.acknowledge; })};
		if (oldest == messages.end())
			break;
		messages.erase(oldest);
	}
	if (Sound)
		++informationSound;
}

void EtcsOnboard::unsay(std::string const &Code)
{
	std::erase_if(messages, [&Code](StoredMessage const &Stored) { return Stored.shown.code == Code; });
}

void EtcsOnboard::expireMessages()
{
	std::erase_if(messages, [this](StoredMessage const &Stored) {
		if (Stored.shown.acknowledge)
			return false;
		return (Stored.until >= 0.0 && clock >= Stored.until) || (Stored.endAt >= 0.0 && odometer >= Stored.endAt);
	});
	// an acknowledgement answers one text: while another waits for its own, it's asked for again
	if (std::ranges::any_of(messages, [](StoredMessage const &Stored) { return Stored.shown.acknowledge; }))
		ask(EtcsAcknowledgement::text);
	else
		drop(EtcsAcknowledgement::text);
}

void EtcsOnboard::StartForTest(EtcsLevel const Level, EtcsTrainData const &Train)
{
	powered = true;
	mode = EtcsMode::standBy;
	train = Train;
	entered = Train;
	brakeRegime = Train.category == EtcsTrainCategory::freightG ? 0 : 1;
	trainDataValid = Train.Valid();
	driverId = 1;
	storedLevel = Level;
	if (Level == EtcsLevel::level2)
	{
		radioBlockCentre = 1;
		radio = EtcsRadio::connected;
	}
	start = EtcsStartStep::start;
	startMission();
	acknowledge();
}

EtcsDisplay EtcsOnboard::Display() const
{
	EtcsDisplay display;
	display.powered = powered;
	display.mode = mode;
	display.level = start == EtcsStartStep::running ? level : EtcsLevel::unknown;
	display.storedLevel = storedLevel;
	display.start = start;
	display.acknowledgement = pending();
	display.acknowledgedLevel = hasTransition ? transition.level : level;
	display.supervision = supervision;
	display.planning = mode == EtcsMode::fullSupervision || mode == EtcsMode::onSight;
	display.brake = brakes.service ? 1 : 0;
	if (brakes.emergency)
	{
		display.brake = 2;
	}
	display.overrideActive = overrideActive;
	display.radio = radio;
	display.radioBlockCentre = radioBlockCentre;
	display.driverId = driverId;
	display.trainRunningNumber = trainRunningNumber;
	display.trainData = entered;
	display.trainDataValid = trainDataValid;
	display.brakeRegime = brakeRegime;
	display.brakeTest = test.result;
	if (hasTransition)
	{
		display.announcedLevel = transition.level;
		display.announcedDistance = std::max(transition.at - odometer, 0.0);
	}
	if (supervisesAuthority())
		showProfile(display);
	// a text to be acknowledged first, the others the newest first
	for (auto const &message : messages)
		display.messages.push_back(message.shown);
	std::ranges::stable_sort(display.messages, [](EtcsTextMessage const &A, EtcsTextMessage const &B) { return A.acknowledge && false == B.acknowledge; });
	display.informationSound = informationSound;
	if (running(mode) && mode != EtcsMode::shunting)
		display.conditions = trackConditions.States(kConditionsShown);
	display.conditionsAutomatic = config.trainInterface;
	display.staffResponsibleSpeed = mode == EtcsMode::staffResponsible ? modeSpeed() : 0.0;
	if (auto const end{staffResponsibleEnd()}; end.has_value())
		display.staffResponsibleDistance = std::max(*end - odometer, 0.0);
	// a crossing not protected told once its start is the target shown, or once its speed is in force, till the head leaves it
	// (5.16.1.5)
	display.levelCrossingNotProtected = supervisesAuthority() && std::ranges::any_of(crossings, [this](Crossing const &Stored) {
		auto const shown{supervision.targetMonitoring && std::abs(supervision.targetLocation - Stored.crossing.start) < 1.0};
		return (Stored.passing || shown) && odometer < Stored.crossing.start + Stored.crossing.length;
	});
	return display;
}

void EtcsOnboard::showProfile(EtcsDisplay &Display) const
{
	for (auto const &step : mostRestrictiveProfile())
		Display.speeds.push_back({std::max(step.start - odometer, 0.0), step.speed});
	for (auto const &step : gradients)
		if (step.start > odometer - 1000.0)
			Display.gradients.push_back({step.start - odometer, step.gradient});
	if (hasAuthority)
		Display.speeds.push_back({std::max(authority.endOfAuthority - odometer, 0.0), authority.targetSpeed});
}

} // namespace physics
