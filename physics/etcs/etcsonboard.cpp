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
double constexpr kTripTolerance{1.0}; // [m] past the end of the authority before the train trips
double constexpr kReleaseReach{150.0}; // [m] before the end of the authority the release speed is shown from
double constexpr kInfillReach{1500.0}; // [m] before the end of the authority the infill of level 1 reaches the train
double constexpr kTestPipeDrop{3.0}; // [bar] the brake pipe falls below at an application of the brake test
double constexpr kTestPipeCharged{4.6}; // [bar] the brake pipe is charged again above
double constexpr kTestApplyTime{10.0}; // [s] for an application to vent the pipe
double constexpr kTestChargeTime{120.0}; // [s] for the driver to charge the pipe again
double constexpr kTestTractionTime{1.0}; // [s] the traction cut off is tried for
double constexpr kNoLimit{std::numeric_limits<double>::max()};
std::size_t constexpr kMessagesKept{10};

// the ranges of the train data the Vectron takes (ETCS p.17)
double constexpr kLeastBrakePercentage{30.0};
double constexpr kMostBrakePercentage{200.0};
double constexpr kLeastLength{20.0};
double constexpr kMostLength{750.0};
double constexpr kLeastSpeed{10.0};
double constexpr kMostSpeedG{120.0};
double constexpr kMostSpeedP{200.0};

std::string levelCode(EtcsLevel const Level)
{
	return std::string{EtcsLevelName(Level)};
}

EtcsLevel levelOfRequest(int const Value)
{
	switch (Value)
	{
	case 0: return EtcsLevel::level0;
	case 1: return EtcsLevel::level1;
	case 2: return EtcsLevel::level2;
	case 3: return EtcsLevel::ntc;
	default: return EtcsLevel::unknown;
	}
}

// the modes in which the ETCS runs the train on a line
bool running(EtcsMode const Mode)
{
	switch (Mode)
	{
	case EtcsMode::staffResponsible:
	case EtcsMode::fullSupervision:
	case EtcsMode::onSight:
	case EtcsMode::unfitted:
	case EtcsMode::nationalSystem:
	case EtcsMode::postTrip: return true;
	default: return false;
	}
}

} // namespace

bool EtcsOnboard::NationalSystemActive() const
{
	switch (mode)
	{
	case EtcsMode::nationalSystem:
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
	runBrakeTest(Inputs, dt);
	transitions(Inputs, dt);
	supervise(Inputs);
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
		pending = EtcsAcknowledgement::none;
		radio = EtcsRadio::none;
		driverId = 0;
		trainRunningNumber = 0;
		overrideActive = false;
		hasTransition = false;
		brakes = {};
		test = {};
		messages.clear();
		dropAuthority();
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
		acceleration = std::lerp(acceleration, (Inputs.velocity - speed) / 3.6 / dt, 0.2);
	speed = Inputs.velocity;
}

void EtcsOnboard::transitions(AtpInputs const &Inputs, double const dt)
{
	static_cast<void>(Inputs);
	if (radio == EtcsRadio::connecting)
	{
		radioTimer += dt;
		if (radioTimer >= kRadioConnectTime)
		{
			radio = EtcsRadio::connected;
			unsay("rbc_connecting");
			say("rbc_connected");
		}
	}
	if (hasTransition && odometer >= transition.at)
	{
		hasTransition = false;
		changeLevel(transition.level);
	}
	// a transition which needs it not acknowledged within the time after the border: the service brake until it is (5.10.3.11)
	serviceForAcknowledgement = pending == EtcsAcknowledgement::levelTransition && false == hasTransition && clock - pendingSince > etcsvalues::acknowledgeTime;
	if (overrideActive)
	{
		overrideTimer += dt;
		if (odometer - overrideFrom > etcsvalues::overrideDistance || overrideTimer > etcsvalues::overrideTime)
		{
			overrideActive = false;
			unsay("override_active");
		}
	}
	if (supervisesAuthority() && hasAuthority && false == overrideActive && odometer > authority.endOfAuthority + kTripTolerance)
		trip("trip_end_of_authority");
	if (mode == EtcsMode::trip && speed < kStandstill && pending != EtcsAcknowledgement::trip)
	{
		pending = EtcsAcknowledgement::trip;
		pendingSince = clock;
	}
}

double EtcsOnboard::modeSpeed() const
{
	if (overrideActive)
		return etcsvalues::overrideSpeed;
	switch (mode)
	{
	case EtcsMode::staffResponsible: return etcsvalues::staffResponsibleSpeed;
	case EtcsMode::shunting: return etcsvalues::shuntingSpeed;
	case EtcsMode::onSight: return etcsvalues::onSightSpeed;
	case EtcsMode::unfitted: return etcsvalues::unfittedSpeed;
	case EtcsMode::postTrip: return 0.0;
	default: return kNoLimit;
	}
}

bool EtcsOnboard::supervisesAuthority() const
{
	return mode == EtcsMode::fullSupervision || mode == EtcsMode::onSight;
}

std::vector<EtcsSpeedStep> EtcsOnboard::mostRestrictiveProfile() const
{
	auto const ceiling{std::min({trainDataValid ? train.maxSpeed : config.maxSpeed, config.maxSpeed, modeSpeed()})};
	// a higher speed is in force once the whole train is past its start
	std::vector<EtcsSpeedStep> steps;
	auto previous{kNoLimit};
	for (auto const &step : (supervisesAuthority() ? staticProfile : std::vector<EtcsSpeedStep>{}))
	{
		auto const start{step.speed > previous ? step.start + train.length : step.start};
		previous = step.speed;
		steps.push_back({start, std::min(step.speed, ceiling)});
	}
	std::ranges::stable_sort(steps, {}, &EtcsSpeedStep::start);
	std::vector<EtcsSpeedStep> profile{{odometer, ceiling}};
	for (auto const &step : steps)
	{
		if (step.start <= odometer)
			profile.front().speed = step.speed;
		else if (step.speed != profile.back().speed)
			profile.push_back(step);
	}
	return profile;
}

std::vector<EtcsTarget> EtcsOnboard::targetsOf(std::vector<EtcsSpeedStep> const &Profile) const
{
	std::vector<EtcsTarget> targets;
	for (std::size_t i = 1; i < Profile.size(); ++i)
		if (Profile[i].speed < Profile[i - 1].speed)
			targets.push_back({EtcsTarget::Kind::speedDecrease, Profile[i].start, Profile[i].speed});
	if (false == supervisesAuthority() || false == hasAuthority)
		return targets;
	if (authority.targetSpeed > 0.0)
	{
		// the limit of the authority: a lower speed there, not an end
		targets.push_back({EtcsTarget::Kind::speedDecrease, authority.endOfAuthority, authority.targetSpeed});
		return targets;
	}
	targets.push_back({EtcsTarget::Kind::endOfAuthority, authority.endOfAuthority, 0.0});
	targets.push_back({EtcsTarget::Kind::supervisedLocation, authority.endOfAuthority + authority.dangerPoint, 0.0});
	return targets;
}

void EtcsOnboard::supervise(AtpInputs const &Inputs)
{
	static_cast<void>(Inputs);
	auto const supervised{running(mode) && mode != EtcsMode::nationalSystem};
	if (false == supervised)
	{
		supervision = {};
		brakes.service = serviceForAcknowledgement;
		brakes.emergency = mode == EtcsMode::trip || (brakes.emergency && speed >= kStandstill && mode != EtcsMode::standBy);
		brakes.tractionCutOff = brakes.service || brakes.emergency;
		return;
	}
	auto const profile{mostRestrictiveProfile()};
	auto const targets{targetsOf(profile)};
	auto const sameTargets{std::ranges::equal(targets, preparedTargets, [](EtcsTarget const &A, EtcsTarget const &B) { return A.kind == B.kind && A.location == B.location && A.speed == B.speed; })};
	if (supervisorDirty || false == sameTargets)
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
	if (hasAuthority && supervisesAuthority())
	{
		input.releaseSpeed = authority.releaseSpeed;
		input.releaseFrom = authority.endOfAuthority - kReleaseReach;
	}
	supervision = supervisor.Supervise(input);
	// the brakes: the emergency one until the train stands, the service one until the speed is back under the permitted one
	brakes.emergency = supervision.emergencyBrake || (brakes.emergency && speed >= kStandstill);
	brakes.service = supervision.serviceBrake || serviceForAcknowledgement || (brakes.service && speed > supervision.permitted);
	brakes.tractionCutOff = brakes.service || brakes.emergency || supervision.warning;
}

AtpDemand EtcsOnboard::demandOf() const
{
	AtpDemand demand;
	auto const testApplies{test.phase == 1 || test.phase == 3};
	demand.emergencyBrake = brakes.emergency || testApplies;
	demand.serviceBrake = brakes.service;
	demand.tractionCutOff = brakes.tractionCutOff || testApplies || test.phase == 5;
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
	auto const applying{test.phase == 1 || test.phase == 3};
	if (applying && (Inputs.brakePipe < kTestPipeDrop || test.timer > kTestApplyTime))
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
	if (Telegram.system != AtpSystem::etcs || false == Telegram.etcs.has_value() || start != EtcsStartStep::running)
		return false;
	if (false == running(mode) && mode != EtcsMode::trip)
		return false;
	auto const &message{*Telegram.etcs};
	if (message.levelTransition.has_value())
		announce(*message.levelTransition);
	// the authority of level 1 is taken in level 1, and before its border, so the train runs on in full supervision past it
	if (level != EtcsLevel::level1 && false == transitionTo(EtcsLevel::level1))
		return true;
	if (level == EtcsLevel::level1 && mode == EtcsMode::staffResponsible && message.stopIfInStaffResponsible && false == overrideActive)
	{
		trip("trip_stop_in_staff_responsible");
		return true;
	}
	if (false == message.authority.has_value())
		return true;
	accept(message);
	if (level == EtcsLevel::level1 && (mode == EtcsMode::staffResponsible || mode == EtcsMode::onSight))
		enterMode(EtcsMode::fullSupervision);
	return true;
}

bool EtcsOnboard::transitionTo(EtcsLevel const Level) const
{
	return hasTransition && transition.level == Level;
}

bool EtcsOnboard::RadioSession() const
{
	// the radio block centre sends the authority in level 2, and before its border
	return radio == EtcsRadio::connected && (level == EtcsLevel::level2 || transitionTo(EtcsLevel::level2));
}

bool EtcsOnboard::Radio(EtcsMessage const &Message)
{
	if (false == RadioSession() || false == running(mode))
		return false;
	if (Message.levelTransition.has_value())
		announce(*Message.levelTransition);
	if (false == Message.authority.has_value())
		return true;
	accept(Message);
	if (level == EtcsLevel::level2 && mode == EtcsMode::staffResponsible && false == overrideActive)
	{
		enterMode(EtcsMode::fullSupervision);
		say("accepted_full_supervision");
	}
	return true;
}

bool EtcsOnboard::WantsInfill() const
{
	return level == EtcsLevel::level1 && supervisesAuthority() && hasAuthority && authority.endOfAuthority - odometer < kInfillReach;
}

bool EtcsOnboard::Infill(EtcsMessage const &Message)
{
	if (false == WantsInfill() || false == Message.authority.has_value())
		return false;
	// it extends the authority, never shortens it: a shorter one comes by the balise group at the signal
	if (odometer + Message.authority->endOfAuthority <= authority.endOfAuthority + kTripTolerance)
		return false;
	accept(Message);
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
	modeAreas.clear();
	for (auto area : Message.modeAreas)
	{
		area.start += base;
		modeAreas.push_back(area);
	}
	supervisorDirty = true;
}

void EtcsOnboard::announce(EtcsLevelTransition const &Transition)
{
	if (Transition.level == level || (hasTransition && Transition.level == transition.level))
		return;
	auto const available{(Transition.level == EtcsLevel::level1 && config.level1) || (Transition.level == EtcsLevel::level2 && config.level2) ||
	                     (Transition.level == EtcsLevel::ntc && config.nationalSystem) || Transition.level == EtcsLevel::level0};
	if (false == available)
		return;
	hasTransition = true;
	transition = Transition;
	transition.at += odometer;
	say("announce_level_" + levelCode(Transition.level));
	// to a lower supervision, and from the national system, the driver acknowledges (5.10.3.11)
	auto const lower{Transition.level == EtcsLevel::level0 || Transition.level == EtcsLevel::ntc};
	if (lower || level == EtcsLevel::ntc)
	{
		pending = EtcsAcknowledgement::levelTransition;
		pendingSince = clock;
		transitionAcknowledged = false;
	}
	if (Transition.level == EtcsLevel::level2 && radio != EtcsRadio::connected)
	{
		radioBlockCentre = Transition.rbc.empty() ? std::max(radioBlockCentre, 1) : std::atoi(Transition.rbc.c_str());
		radio = EtcsRadio::connecting;
		radioTimer = 0.0;
		say("rbc_connecting");
	}
}

void EtcsOnboard::changeLevel(EtcsLevel const Level)
{
	level = Level;
	storedLevel = Level;
	unsay("announce_level_" + levelCode(Level));
	say("level_" + levelCode(Level));
	if (pending == EtcsAcknowledgement::levelTransition)
		pendingSince = clock; // the time to acknowledge runs from the border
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
	mode = Mode;
	supervisorDirty = true;
	if (Mode == EtcsMode::staffResponsible || Mode == EtcsMode::standBy || Mode == EtcsMode::shunting || Mode == EtcsMode::postTrip)
		dropAuthority();
	if (Mode == EtcsMode::postTrip)
		postTripFrom = odometer;
	// the symbol of the mode tells it: no sound
	say("mode_" + std::string{EtcsModeName(Mode)}, false, false);
}

void EtcsOnboard::trip(std::string const &Code)
{
	enterMode(EtcsMode::trip);
	brakes.emergency = true;
	overrideActive = false;
	dropAuthority();
	say(Code, true);
}

void EtcsOnboard::dropAuthority()
{
	hasAuthority = false;
	authority = {};
	staticProfile.clear();
	modeAreas.clear();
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
	case EtcsRequest::level:
	{
		auto const chosen{levelOfRequest(Value)};
		auto const available{(chosen == EtcsLevel::level1 && config.level1) || (chosen == EtcsLevel::level2 && config.level2) || (chosen == EtcsLevel::ntc && config.nationalSystem) || chosen == EtcsLevel::level0};
		if (false == available)
		{
			say("level_unavailable");
			break;
		}
		storedLevel = chosen;
		if (start != EtcsStartStep::level)
			break;
		start = chosen == EtcsLevel::level2 ? EtcsStartStep::radioBlockCentre : EtcsStartStep::trainRunningNumber;
		break;
	}
	case EtcsRequest::radioBlockCentre:
		radioBlockCentre = Value;
		radio = Value > 0 ? EtcsRadio::connecting : EtcsRadio::failed;
		radioTimer = 0.0;
		say(Value > 0 ? "rbc_connecting" : "rbc_failed");
		if (start == EtcsStartStep::radioBlockCentre)
			start = EtcsStartStep::trainRunningNumber;
		break;
	case EtcsRequest::trainRunningNumber:
		trainRunningNumber = Value;
		if (start == EtcsStartStep::trainRunningNumber)
			start = trainDataValid ? EtcsStartStep::start : EtcsStartStep::trainData;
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
		if (start == EtcsStartStep::start && standing)
			startMission();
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
	case EtcsRequest::brakeTest:
		if (false == brakeTestAllowed())
		{
			say("brake_test_refused");
			break;
		}
		test = {};
		test.phase = 1;
		test.result = EtcsBrakeTest::running;
		say("brake_test_running");
		break;
	case EtcsRequest::reboot:
		if (standing)
		{
			// the EVC restarts: the power up test again
			AtpInputs off;
			power(off, 0.0);
		}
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
		train.brakePercentage = valid ? value : 0.0;
		break;
	case EtcsRequest::trainLength:
		valid = value >= kLeastLength && value <= kMostLength;
		train.length = valid ? value : 0.0;
		break;
	case EtcsRequest::maxSpeed:
		valid = value >= kLeastSpeed && value <= (brakeRegime == 0 ? kMostSpeedG : kMostSpeedP);
		train.maxSpeed = valid ? value : 0.0;
		break;
	case EtcsRequest::brakeRegime:
		brakeRegime = Value == 0 ? 0 : 1;
		train.category = brakeRegime == 0 ? EtcsTrainCategory::freightG : EtcsTrainCategory::passenger2;
		break;
	case EtcsRequest::trainCategory:
		train.category = static_cast<EtcsTrainCategory>(std::clamp(Value, 0, 4));
		brakeRegime = train.category == EtcsTrainCategory::freightG ? 0 : 1;
		break;
	default:
		// the data confirmed: complete and consistent, the speed within the one of the regime
		valid = train.Valid() && train.maxSpeed <= (brakeRegime == 0 ? kMostSpeedG : kMostSpeedP);
		trainDataValid = valid;
		supervisorDirty = true;
		if (valid && start == EtcsStartStep::trainData)
			start = EtcsStartStep::start;
		break;
	}
	if (false == valid)
	{
		trainDataValid = false;
		say("data_invalid");
	}
}

void EtcsOnboard::startMission()
{
	level = storedLevel;
	start = EtcsStartStep::running;
	pendingSince = clock;
	switch (level)
	{
	case EtcsLevel::level0: pending = EtcsAcknowledgement::unfitted; break;
	case EtcsLevel::ntc: pending = EtcsAcknowledgement::nationalSystem; break;
	case EtcsLevel::level2:
		if (RadioSession() && hasAuthority)
		{
			enterMode(EtcsMode::fullSupervision);
			say("accepted_full_supervision");
			break;
		}
		pending = EtcsAcknowledgement::staffResponsible;
		break;
	default: pending = EtcsAcknowledgement::staffResponsible; break;
	}
}

void EtcsOnboard::acknowledge()
{
	auto const what{pending};
	pending = EtcsAcknowledgement::none;
	switch (what)
	{
	case EtcsAcknowledgement::unfitted: enterMode(EtcsMode::unfitted); break;
	case EtcsAcknowledgement::nationalSystem: enterMode(EtcsMode::nationalSystem); break;
	case EtcsAcknowledgement::staffResponsible: enterMode(EtcsMode::staffResponsible); break;
	case EtcsAcknowledgement::onSight: enterMode(EtcsMode::onSight); break;
	case EtcsAcknowledgement::levelTransition:
		transitionAcknowledged = true;
		serviceForAcknowledgement = false;
		break;
	case EtcsAcknowledgement::trip:
		brakes.emergency = false;
		enterMode(EtcsMode::postTrip);
		break;
	default: break;
	}
}

void EtcsOnboard::requestOverride()
{
	auto const allowed{speed < kStandstill && (level == EtcsLevel::level1 || level == EtcsLevel::level2) &&
	                   (mode == EtcsMode::fullSupervision || mode == EtcsMode::onSight || mode == EtcsMode::staffResponsible || mode == EtcsMode::postTrip)};
	if (false == allowed)
	{
		say("override_refused");
		return;
	}
	overrideActive = true;
	overrideFrom = odometer;
	overrideTimer = 0.0;
	enterMode(EtcsMode::staffResponsible);
	say("override_active");
}

void EtcsOnboard::requestShunting(bool const Enter)
{
	if (speed >= kStandstill)
		return;
	if (Enter)
	{
		auto const allowed{mode == EtcsMode::standBy || running(mode)};
		if (false == allowed)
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

void EtcsOnboard::say(std::string const &Code, bool const Important, bool const Sound)
{
	unsay(Code);
	messages.push_back({++messageCounter, Code, Important});
	if (messages.size() > kMessagesKept)
		messages.erase(messages.begin());
	if (Sound)
		++informationSound;
}

void EtcsOnboard::unsay(std::string const &Code)
{
	std::erase_if(messages, [&Code](EtcsTextMessage const &Message) { return Message.code == Code; });
}

void EtcsOnboard::StartForTest(EtcsLevel const Level, EtcsTrainData const &Train)
{
	powered = true;
	mode = EtcsMode::standBy;
	train = Train;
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
	display.acknowledgement = pending;
	display.acknowledgedLevel = hasTransition ? transition.level : level;
	display.supervision = supervision;
	display.planning = supervisesAuthority();
	display.brake = brakes.emergency ? 2 : (brakes.service ? 1 : 0);
	display.overrideActive = overrideActive;
	display.radio = radio;
	display.radioBlockCentre = radioBlockCentre;
	display.driverId = driverId;
	display.trainRunningNumber = trainRunningNumber;
	display.trainData = train;
	display.trainDataValid = trainDataValid;
	display.brakeRegime = brakeRegime;
	display.brakeTest = test.result;
	if (hasTransition)
	{
		display.announcedLevel = transition.level;
		display.announcedDistance = std::max(transition.at - odometer, 0.0);
	}
	if (supervisesAuthority())
	{
		for (auto const &step : mostRestrictiveProfile())
			display.speeds.push_back({std::max(step.start - odometer, 0.0), step.speed});
		for (auto const &step : gradients)
			if (step.start > odometer - 1000.0)
				display.gradients.push_back({step.start - odometer, step.gradient});
		if (hasAuthority)
			display.speeds.push_back({std::max(authority.endOfAuthority - odometer, 0.0), authority.targetSpeed});
	}
	display.messages = messages;
	display.informationSound = informationSound;
	return display;
}

} // namespace physics
