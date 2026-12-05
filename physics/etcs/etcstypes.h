/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the vocabulary of the ETCS on board (physics/etcs/etcsonboard.h): its levels and modes, the data of the train the driver
// enters, and what the track tells it (a movement authority, the speed and gradient profiles, the orders of a level transition),
// as the system requirements (UNISIG SUBSET-026) name them. on board the distances are kept on the odometer of the train: [m] its
// head ran since the system was powered, growing the way the cab driven from faces. in a message the track sends they are [m]
// ahead of the head of the train as the message comes

#pragma once

#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace physics
{

// the levels of the application of the ETCS
enum class EtcsLevel
{
	level0, // a line without ETCS: the system supervises the ceiling speed of the train only
	ntc, // a line of a national system, run by its specific transmission module: SHP
	level1, // balises at the signals give the movement authority
	level2, // the radio block centre gives the movement authority
	unknown // not entered yet
};

// the modes of the ETCS on board (SUBSET-026 4.4)
enum class EtcsMode
{
	noPower, // NP
	standBy, // SB: powered, no mission started
	staffResponsible, // SR: no movement authority, the driver runs the train on sight of the signals, at 40 km/h at most
	fullSupervision, // FS
	onSight, // OS
	shunting, // SH
	trip, // TR: the end of the authority passed: emergency brake
	postTrip, // PT: after a trip, acknowledged
	nationalSystem, // SN: the national system (SHP) runs the train
	unfitted, // UN: level 0
	isolation, // IS: the system cut off by its switch
	systemFailure, // SF
	nonLeading // NL: a locomotive in the train, not leading
};

// the categories of the train the driver enters, as the Vectron offers them
enum class EtcsTrainCategory
{
	passenger1, // PASS 1
	passenger2,
	passenger3,
	freightP, // FP: freight, brake position P
	freightG // FG: freight, brake position G
};

// the data of the train the driver enters at the start of a mission (SUBSET-026 3.18.3)
struct EtcsTrainData
{
	EtcsTrainCategory category{EtcsTrainCategory::passenger2};
	double length{0.0}; // [m]
	double brakePercentage{0.0}; // [%] lambda, the braked weight of the train against its weight
	double maxSpeed{0.0}; // [km/h]
	std::string axleLoad{"D4"}; // the axle load category
	bool airtight{false};
	std::string loadingGauge{"G1"};

	bool Valid() const { return length > 0.0 && brakePercentage > 0.0 && maxSpeed > 0.0; }
};

// a speed in force from a place on: of a static speed profile, of a temporary restriction, of a mode profile
struct EtcsSpeedStep
{
	double start{0.0}; // [m] on the odometer
	double speed{0.0}; // [km/h], the speed in force from there on
};

// a gradient in force from a place on
struct EtcsGradientStep
{
	double start{0.0}; // [m] on the odometer
	double gradient{0.0}; // [per mille], positive uphill
};

// an area of a mode the track gives ahead: on sight or shunting
struct EtcsModeArea
{
	EtcsMode mode{EtcsMode::onSight};
	double start{0.0}; // [m] on the odometer
	double length{0.0}; // [m]
	double speed{30.0}; // [km/h] in the area
};

// the track conditions (SUBSET-026 3.12.1, packets 39, 40, 67, 68): what the train is to do over a stretch of the track
enum class EtcsTrackConditionKind
{
	nonStoppingArea, // the train is not to stop in it (a bridge, a tunnel)
	tunnelStoppingArea, // the place to stop in a tunnel
	soundHorn,
	lowerPantograph, // a powerless section: the pantographs down
	mainSwitchOff, // a powerless section: the main circuit breaker open (a neutral section)
	radioHole, // no radio: the session isn't supervised
	airTightness, // the air conditioning closed
	regenerativeBrakeOff,
	eddyCurrentBrakeOff,
	magneticShoeBrakeOff,
	bigMetalMasses, // the balises can't be read reliably
	tractionSystem, // a change of the traction system, at its start; the value: 0 not fitted, 1 AC 25 kV, 2 AC 15 kV, 3 DC 3 kV,
	                // 4 DC 1.5 kV, 5 DC 600/750 V
	currentLimit, // the current the train may draw, from its start; the value [A]
	stationPlatform // the value: the side, 1 left, 2 right, 3 both
};

struct EtcsTrackCondition
{
	EtcsTrackConditionKind kind{EtcsTrackConditionKind::lowerPantograph};
	double start{0.0}; // [m] on the odometer, in a message from the head of the train
	double length{0.0}; // [m]; 0 for a change at a place (the traction system, the current)
	int value{0};
};

// a temporary speed restriction (packet 65)
struct EtcsSpeedRestriction
{
	double start{0.0}; // [m]
	double length{0.0}; // [m]
	double speed{0.0}; // [km/h]
};

// a level the track orders the train to change to, at a place
struct EtcsLevelTransition
{
	EtcsLevel level{EtcsLevel::level1};
	double at{0.0}; // [m] on the odometer, where the border lies
	std::string rbc; // the radio block centre to call, for level 2
};

// the movement authority: how far the train may go, at what speed it may reach that end
struct EtcsMovementAuthority
{
	double endOfAuthority{0.0}; // [m] on the odometer: EoA
	double targetSpeed{0.0}; // [km/h] at the end: 0, or the speed of the limit of the authority (LoA)
	double releaseSpeed{0.0}; // [km/h] the train may approach the end at, 0 for one worked out on board
	double dangerPoint{0.0}; // [m] beyond the end, the overlap the release speed is worked out from
	double received{0.0}; // [m] on the odometer where it was received
};

// what the track tells the train at a balise group (level 1) or by the radio (level 2), the distances ahead of the head of the
// train as it comes. only what is given replaces what the train has
struct EtcsMessage
{
	std::string source; // the balise group or the radio block centre, for the log
	bool fromRadio{false};
	std::optional<EtcsMovementAuthority> authority;
	bool shortened{false}; // the authority given replaces a longer one (the signal went to stop)
	std::vector<EtcsSpeedStep> speedProfile; // the static speed profile from the place on, to the end of the authority
	std::vector<EtcsGradientStep> gradients;
	std::vector<EtcsModeArea> modeAreas;
	std::vector<EtcsTrackCondition> conditions;
	std::vector<EtcsSpeedRestriction> restrictions;
	std::optional<EtcsLevelTransition> levelTransition;
	bool stopIfInStaffResponsible{false}; // a balise group at a signal at stop: a train in SR passing it trips
	bool signalAtStop{false}; // the signal of the balise group shows stop: a train in FS passing it is past its authority
	std::string text; // a text message for the driver
};

// how the train runs against the supervised speeds
enum class EtcsSupervisionStatus
{
	normal, // below the indication: grey
	indication, // the target is near: yellow
	overspeed, // above the permitted speed: orange
	warning, // above the warning speed: orange, the alarm sounds
	intervention // the brakes are applied: red
};

std::string_view EtcsLevelName(EtcsLevel const Level);
std::optional<EtcsLevel> EtcsLevelNamed(std::string_view const Name);
// the abbreviation of the mode, as the DMI shows it: FS, SR, SN...
std::string_view EtcsModeName(EtcsMode const Mode);
std::string_view EtcsTrainCategoryName(EtcsTrainCategory const Category);

} // namespace physics
