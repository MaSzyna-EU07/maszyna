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

#include <cstdint>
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
	nonLeading, // NL: a locomotive in the train, not leading
	limitedSupervision // LS: an area of the mode profile; the driver obeys the signals, the system supervises the speeds only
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

// an area of a mode the track gives ahead (packet 80): on sight, shunting or limited supervision
struct EtcsModeArea
{
	EtcsMode mode{EtcsMode::onSight};
	double start{0.0}; // [m] on the odometer
	double length{0.0}; // [m]
	double speed{40.0}; // [km/h] in the area, of on sight as the PKP PLK has it (Ir-1b 2.26)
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
	// NID_TSR: a restriction of the same one replaces it, packet 66 revokes it; 0 for none: it replaces a restriction it overlaps
	int id{0};
};

// a level crossing (packet 88): one not protected is passed at its speed, after the train stopped before it where that's asked
// for (SUBSET-026 3.12.5, 5.16)
struct EtcsLevelCrossing
{
	int id{0}; // NID_LX: a crossing of the same one replaces it
	double start{0.0}; // [m]
	double length{0.0}; // [m]
	bool isProtected{false};
	double speed{0.0}; // [km/h] V_LX, of one not protected
	double stopArea{-1.0}; // [m] L_STOPLX in rear of its start the train stops in; negative: no stop asked for
};

// a text message of the track (packet 72)
struct EtcsTrackText
{
	std::string text;
	bool important{false}; // Q_TEXTCLASS: shown in bold with the sound, not as an auxiliary one
	// Q_TEXTCONFIRM: 0 not acknowledged, 1 acknowledged, 2 the service brake, 3 the emergency brake till it is, once the train
	// ran the length it is shown over
	int confirm{0};
	double length{-1.0}; // [m] L_TEXTDISPLAY: shown until the train ran so far; negative: until acknowledged, or 30 s
};

// a level the track orders the train to change to, at a place
struct EtcsLevelTransition
{
	EtcsLevel level{EtcsLevel::level1};
	double at{0.0}; // [m] on the odometer, where the border lies
	std::string rbc; // the radio block centre to call, for level 2
	// [m] in rear of the border the driver is asked to acknowledge a transition which needs it from (L_ACKLEVELTR); negative: as
	// the order comes
	double acknowledgeWindow{-1.0};
	// the levels of lower priority than the level, in their order (the table of packet 41): a train not fitted for the level takes
	// the first of them it is fitted for
	std::vector<EtcsLevel> alternatives;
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
	std::vector<EtcsSpeedStep> speedProfile; // the static speed profile from the place on, to the end of the authority
	std::vector<EtcsGradientStep> gradients;
	std::vector<EtcsModeArea> modeAreas;
	std::vector<EtcsTrackCondition> conditions;
	std::vector<EtcsSpeedRestriction> restrictions;
	std::vector<int> revokedRestrictions; // NID_TSR of the restrictions revoked (packet 66)
	std::vector<EtcsLevelCrossing> levelCrossings;
	std::optional<EtcsLevelTransition> levelTransition;
	bool stopIfInStaffResponsible{false}; // a balise group at a signal at stop: a train in SR passing it trips
	bool stopIfInShunting{false}; // a balise group of a shunting signal at stop, or of the border of a shunting area (packet 132)
	EtcsTrackText text; // a text message for the driver, none for an empty text
	// the radio block centre: an unconditional emergency stop (message 16); its next message without it revokes it (message 18)
	bool emergencyStop{false};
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
// the numbers the desks are told the mode and the level by, those of SimRail: 0 FS, 1 LS, 2 OS, 3 SR, 4 SH, 5 UN, 7 SL, 8 SB, 9 TR,
// 10 PT, 11 SF, 12 IS, 13 NP, 14 NL, 15 SN; 0 to 2 the levels, 4 NTC, 5 not known
std::uint8_t EtcsModeNumber(EtcsMode Mode);
std::uint8_t EtcsLevelNumber(EtcsLevel Level);
std::string_view EtcsTrainCategoryName(EtcsTrainCategory const Category);

} // namespace physics
