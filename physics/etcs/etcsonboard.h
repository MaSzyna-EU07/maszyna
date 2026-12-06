/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the ETCS on board (the EVC): its levels and modes, the start of a mission, the level transitions, the supervision of the
// speed and the distance, the trip, the override, the shunting and the test of its emergency brake. it reads the balise groups
// of level 1 as the points of the train protection (AtpTelegram::etcs) and gets the messages of the radio block centre of level
// 2 from the vehicle (Radio()). the driver talks to it through a DMI, which hands it what was entered (Request()) and shows
// what it tells (Display()); the DMI itself, its windows and keys, is the screen of the vehicle. the national system SHP runs as
// its specific transmission module: in the mode SN the SHP unit of the vehicle acts, otherwise it is left out
//
// the behaviour follows UNISIG SUBSET-026 v3.6.0 where the game needs it, simplified: a single train, the movement authority as
// one end with its release speed, the gradients and the speeds of the track, no linking, no track conditions

#pragma once

#include <string>
#include <vector>

#include "physics/components/atpunit.h"
#include "physics/etcs/etcsconditions.h"
#include "physics/etcs/etcscurves.h"
#include "physics/etcs/etcstypes.h"

namespace physics
{

// what the DMI hands the ETCS: a value entered or a request of the driver. the numbers are those of the command of the screen
// (etcsdmi;<request>;<value>), kept as they are
enum class EtcsRequest
{
	driverId = 1, // the value: the number of the driver
	level = 2, // the value: 0 level 0, 1 level 1, 2 level 2, 3 the national system SHP
	trainRunningNumber = 3,
	brakePercentage = 4, // [%]
	trainLength = 5, // [m]
	maxSpeed = 6, // [km/h]
	brakeRegime = 7, // the value: 0 G, 1 P
	confirmTrainData = 8,
	radioBlockCentre = 9, // the value: the number of the RBC to call
	start = 10,
	acknowledge = 11,
	overrideEndOfAuthority = 12,
	shunting = 13, // the value: 1 into the shunting, 0 out of it
	nonLeading = 14, // the value: 1 into the mode, 0 out of it
	brakeTest = 15,
	reboot = 16,
	trainCategory = 17, // the value: 0 PASS 1, 1 PASS 2, 2 PASS 3, 3 FP, 4 FG
	keyPressed = 18 // a key of the DMI pressed, for its click; nothing else
};

// what the ETCS asks the driver to acknowledge
enum class EtcsAcknowledgement
{
	none,
	unfitted, // "Potwierdzenie! Tryb Unfitted"
	nationalSystem, // "Potwierdzenie! Tryb STM National"
	staffResponsible,
	onSight,
	levelTransition, // the level announced, to a level which needs it
	trip, // the train stands after a trip: the acknowledgement takes it to the post trip
	brakeTestDue, // "Przeprowadzić test systemu ETCS!"
	shunting // a shunting area of the mode profile reached: the acknowledgement takes the train into SH
};

// where the start of a mission is
enum class EtcsStartStep
{
	notStarted, // powered off, or the power up test running
	driverId,
	level,
	radioBlockCentre,
	trainRunningNumber,
	trainData,
	start, // everything entered: Start is waited for
	running // the mission started
};

// the state of the radio session with the radio block centre
enum class EtcsRadio
{
	none,
	connecting,
	connected,
	failed
};

// the test of the emergency brake of the ETCS (ETCS p.30): two applications through its two valves, the traction cut off
enum class EtcsBrakeTest
{
	none,
	due, // after a restart, before the first test
	running,
	passed,
	partlyFailed, // one valve of the two
	failed,
	aborted
};

// a message to the driver, kept until it goes away; the DMI words it by its code
struct EtcsTextMessage
{
	int id{0}; // growing, so the DMI knows a new one
	std::string code;
	bool important{false};
};

// what the DMI shows
struct EtcsDisplay
{
	bool powered{false};
	EtcsMode mode{EtcsMode::noPower};
	EtcsLevel level{EtcsLevel::unknown};
	EtcsLevel storedLevel{EtcsLevel::unknown};
	EtcsStartStep start{EtcsStartStep::notStarted};
	EtcsAcknowledgement acknowledgement{EtcsAcknowledgement::none};
	EtcsLevel acknowledgedLevel{EtcsLevel::unknown}; // the level of a transition to acknowledge
	EtcsSupervision supervision;
	bool planning{false}; // the planning area is shown: FS, OS
	int brake{0}; // 0 none, 1 the service brake, 2 the emergency brake
	bool overrideActive{false};
	EtcsRadio radio{EtcsRadio::none};
	int radioBlockCentre{0};
	int driverId{0};
	int trainRunningNumber{0};
	EtcsTrainData trainData;
	bool trainDataValid{false};
	int brakeRegime{1}; // 0 G, 1 P
	EtcsBrakeTest brakeTest{EtcsBrakeTest::none};
	EtcsLevel announcedLevel{EtcsLevel::unknown};
	double announcedDistance{-1.0}; // [m] to the border of the announced level
	std::vector<EtcsSpeedStep> speeds; // the most restrictive speed profile ahead, [m] from the head
	std::vector<EtcsGradientStep> gradients; // [m] from the head
	std::vector<EtcsTextMessage> messages;
	int informationSound{0}; // grows by each event the sound S_information goes with
	// the track conditions announced, in force, ending, and ahead within the planning area, [m] from the head
	std::vector<EtcsConditionState> conditions;
	bool conditionsAutomatic{false}; // the train acts on them by itself: their symbols grey, not yellow
};

// the ETCS on board
class EtcsOnboard final : public AtpUnit
{
  public:
	struct Config
	{
		bool level1{false};
		bool level2{false};
		bool nationalSystem{false}; // SHP, run as the specific transmission module
		double tractionCutOff{1.0}; // [s] of the vehicle
		double maxSpeed{160.0}; // [km/h] of the vehicle, offered at the train data
		bool trainInterface{false}; // the vehicle lowers the pantographs over a powerless section by itself
	};
	Config config;

	AtpSystem System() const override { return AtpSystem::etcs; }
	bool Read(AtpTelegram const &Telegram) override;
	AtpDemand Update(AtpInputs const &Inputs, double const dt) override;
	// a message of the radio block centre the train has a session with. returns: true if it takes it
	bool Radio(EtcsMessage const &Message);
	// level 1: the train braking to the end of its authority gets it extended by the infill ahead of the signal there, as soon as
	// the signal clears (the infill balise groups and loops of the Polish level 1), so it isn't to wait for the group at the signal
	bool WantsInfill() const;
	// the authority of the infill. returns: true if it takes it: only one which reaches farther than the authority the train has
	bool Infill(EtcsMessage const &Message);
	// what the DMI hands over
	void Request(EtcsRequest const Request, int const Value);

	bool Equipped() const { return config.level1 || config.level2; }
	EtcsMode Mode() const { return mode; }
	EtcsLevel Level() const { return level; }
	// the national system acts: the train runs in the mode SN, or the ETCS is out of the way
	bool NationalSystemActive() const;
	// the session with the radio block centre is open: the vehicle hands it its messages
	bool RadioSession() const;
	int RadioBlockCentre() const { return radioBlockCentre; }
	// [m] the head of the train on the odometer
	double Odometer() const { return odometer; }
	EtcsDisplay Display() const;
	// grows by each event the information sound goes with: a new message, a request refused
	int InformationSound() const { return informationSound; }
	EtcsSupervision const &Supervision() const { return supervision; }
	// the test of the vehicle sets the state directly
	void StartForTest(EtcsLevel const Level, EtcsTrainData const &Train);

  private:
	struct Brakes
	{
		bool service{false};
		bool emergency{false};
		bool tractionCutOff{false};
	};
	struct TestState
	{
		EtcsBrakeTest result{EtcsBrakeTest::none};
		int phase{0}; // 0 none, 1 first application, 2 its release, 3 the second application, 4 its release, 5 the traction
		double timer{0.0};
		bool firstPassed{false};
		bool secondPassed{false};
	};

	// the steps of an update
	void power(AtpInputs const &Inputs, double const dt);
	void moveOn(AtpInputs const &Inputs, double const dt);
	void transitions(AtpInputs const &Inputs, double const dt);
	void supervise(AtpInputs const &Inputs);
	void runBrakeTest(AtpInputs const &Inputs, double const dt);
	void endBrakeTest(EtcsBrakeTest const Result, std::string const &Code);
	bool brakeTestAllowed() const;
	AtpDemand demandOf() const;
	// the speed profile, the targets and the curves of what the train knows
	std::vector<EtcsSpeedStep> mostRestrictiveProfile() const;
	std::vector<EtcsTarget> targetsOf(std::vector<EtcsSpeedStep> const &Profile) const;
	double modeSpeed() const;
	bool supervisesAuthority() const;
	// what the track tells taken into what the train knows
	void accept(EtcsMessage const &Message);
	// what a message announces beside the authority: track conditions, temporary restrictions, mode areas, a text
	void takeAnnouncements(EtcsMessage const &Message);
	void modeProfile();
	void reachModeArea(EtcsModeArea const &Area);
	void announce(EtcsLevelTransition const &Transition);
	// a transition to the level is announced
	bool transitionTo(EtcsLevel const Level) const;
	void changeLevel(EtcsLevel const Level);
	void enterMode(EtcsMode const Mode);
	void trip(std::string const &Code);
	void startMission();
	void acknowledge();
	void requestOverride();
	void requestShunting(bool const Enter);
	void setTrainData(EtcsRequest const Request, int const Value);
	void dropAuthority();
	// a message to the driver; Sound: the information sound goes with it
	void say(std::string const &Code, bool const Important = false, bool const Sound = true);
	void unsay(std::string const &Code);

	bool powered{false};
	double powerUpTimer{0.0};
	double clock{0.0}; // [s] since powered
	EtcsMode mode{EtcsMode::noPower};
	EtcsLevel level{EtcsLevel::unknown};
	EtcsLevel storedLevel{EtcsLevel::level1};
	EtcsStartStep start{EtcsStartStep::notStarted};
	EtcsAcknowledgement pending{EtcsAcknowledgement::none};
	double pendingSince{0.0};
	int driverId{0};
	int trainRunningNumber{0};
	EtcsTrainData train;
	int brakeRegime{1};
	bool trainDataValid{false};
	int radioBlockCentre{0};
	EtcsRadio radio{EtcsRadio::none};
	double radioTimer{0.0};
	// what the track gave, on the odometer
	double odometer{0.0};
	double speed{0.0}; // [km/h]
	double acceleration{0.0};
	bool hasAuthority{false};
	EtcsMovementAuthority authority;
	std::vector<EtcsSpeedStep> staticProfile;
	std::vector<EtcsGradientStep> gradients;
	std::vector<EtcsModeArea> modeAreas;
	std::vector<EtcsSpeedRestriction> restrictions;
	EtcsTrackConditions trackConditions;
	bool hasTransition{false};
	EtcsLevelTransition transition;
	bool transitionAcknowledged{false};
	// the override of the end of the authority
	bool overrideActive{false};
	double overrideFrom{0.0};
	double overrideTimer{0.0};
	double postTripFrom{0.0};
	// the supervision
	EtcsSupervisor supervisor;
	bool supervisorDirty{true};
	std::vector<EtcsTarget> preparedTargets;
	EtcsSupervision supervision;
	Brakes brakes;
	bool serviceForAcknowledgement{false}; // a level transition, or a mode of the mode profile, not acknowledged in time
	double modeAreaAsked{-1.0}; // [m] the start of the area of the mode profile its mode was asked for
	double modeProfileSince{-1.0}; // [s] of the clock the mode of an area of the mode profile is to be acknowledged since
	TestState test;
	std::vector<EtcsTextMessage> messages;
	int messageCounter{0};
	int informationSound{0};
};

} // namespace physics
