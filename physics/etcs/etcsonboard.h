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
// its specific transmission module: in the mode SN, and in level 0, the SHP unit of the vehicle acts, otherwise it is left out
//
// the behaviour follows UNISIG SUBSET-026 where the game needs it, simplified: a single train, the movement authority as one end
// with its release speed, the gradients and the speeds of the track, the place of the train known exactly: no linking, no
// confidence interval of the odometer

#pragma once

#include <limits>
#include <optional>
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
	keyPressed = 18, // a key of the DMI pressed, for its click; nothing else
	staffResponsibleSpeed = 19, // [km/h] the speed of the staff responsible mode the driver enters at a standstill
	staffResponsibleDistance = 20 // [m] the distance of the staff responsible mode, 0 for none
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
	shunting, // a shunting area of the mode profile reached: the acknowledgement takes the train into SH
	limitedSupervision, // an area of limited supervision reached
	text, // a text message of the track to be acknowledged: the first of EtcsDisplay::messages which is
	runaway // the emergency brake of a movement backwards, the train standing: the acknowledgement releases it
};

// where the start of a mission is
enum class EtcsStartStep
{
	notStarted, // powered off, or the power up test running
	driverId,
	level,
	radioBlockCentre,
	trainRunningNumber, // after the train data (SUBSET-026 5.4.3.2 S12, S13)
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
	bool acknowledge{false}; // to be acknowledged: shown alone while it is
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
	double staffResponsibleSpeed{0.0}; // [km/h] in force in SR
	double staffResponsibleDistance{-1.0}; // [m] left of the SR distance, negative for none
	bool levelCrossingNotProtected{false}; // LX01 (ERA_ERTMS_015560 8.2.3.8)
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
		double antenna{0.0}; // [m] the Eurobalise antenna behind the head of the train
	};
	Config config;

	AtpSystem System() const override { return AtpSystem::etcs; }
	bool Read(AtpTelegram const &Telegram) override;
	AtpDemand Update(AtpInputs const &Inputs, double const dt) override;
	// a message of the radio block centre the train has a session with. returns: true if it takes it
	bool Radio(EtcsMessage const &Message);
	// what the DMI hands over
	void Request(EtcsRequest const Request, int const Value);

	bool Equipped() const { return config.level1 || config.level2; }
	EtcsMode Mode() const { return mode; }
	EtcsLevel Level() const { return level; }
	// the national system acts: the train runs in the mode SN or in level 0, where SHP works beside the ETCS (Ir-1b 2.24), or the
	// ETCS is out of the way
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
		bool supervisionService{false}; // of the speed and distance monitoring, till the speed is back at the permitted one
	};
	struct TestState
	{
		EtcsBrakeTest result{EtcsBrakeTest::none};
		int phase{0}; // 0 none, 1 first application, 2 its release, 3 the second application, 4 its release, 5 the traction
		double timer{0.0};
		bool firstPassed{false};
		bool secondPassed{false};
	};
	// what the driver is asked to acknowledge, in the order asked (ERA_ERTMS_015560 5.4.1.9)
	struct Asked
	{
		EtcsAcknowledgement kind{EtcsAcknowledgement::none};
		double since{0.0}; // [s] of the clock
	};
	struct StoredMessage
	{
		EtcsTextMessage shown;
		double until{-1.0}; // [s] of the clock it goes away at, negative: when it is taken away
		double endAt{-1.0}; // [m] on the odometer, of a text of the track shown over a length
		int confirm{0}; // Q_TEXTCONFIRM of a text of the track
	};
	// a level crossing not protected ahead, on the odometer: its start an end of the authority and a supervised location, till the
	// speed of the crossing takes over from where the train is (SUBSET-026 5.16)
	struct Crossing
	{
		EtcsLevelCrossing crossing;
		bool passing{false}; // the speed of the crossing in force, from Passing on
		double passingFrom{0.0};
	};
	// the staff responsible mode as the driver set it (SUBSET-026 4.4.11.1.5)
	struct StaffResponsible
	{
		double speed{0.0}; // [km/h] entered by the driver, 0 for the national value
		double distance{-1.0}; // [m] negative for none
		double from{0.0}; // [m] on the odometer the distance runs from
	};

	// the steps of an update
	void power(AtpInputs const &Inputs, double const dt);
	void moveOn(AtpInputs const &Inputs, double const dt);
	void closeDesk();
	// the protections against a movement the mode doesn't allow: backwards, or beyond the distance of the post trip (3.14)
	void protectMovement(AtpInputs const &Inputs);
	void transitions(AtpInputs const &Inputs, double const dt);
	// the radio block centre of the number called, a session opens once connectRadio() is done with it
	void callRadioBlockCentre(int const Number);
	// the radio block centre connected once the time of connecting is over
	void connectRadio(double const dt);
	// the brakes for what is not acknowledged in time: a level transition, the mode of an area, a text of the track
	void superviseAcknowledgements();
	void supervise(AtpInputs const &Inputs);
	// the monitoring and the status as they follow the last ones, with the information sound of a new target
	void followStatus(EtcsSupervision const &Previous);
	void runBrakeTest(AtpInputs const &Inputs, double const dt);
	void endBrakeTest(EtcsBrakeTest const Result, std::string const &Code);
	bool brakeTestAllowed() const;
	AtpDemand demandOf() const;
	// the speed profile, the targets and the curves of what the train knows
	std::vector<EtcsSpeedStep> mostRestrictiveProfile() const;
	std::vector<EtcsTarget> targetsOf(std::vector<EtcsSpeedStep> const &Profile) const;
	double modeSpeed() const;
	bool supervisesAuthority() const;
	// [m] on the odometer, the end of the distance of the staff responsible mode; none without one
	std::optional<double> staffResponsibleEnd() const;
	// what the track tells taken into what the train knows
	void accept(EtcsMessage const &Message);
	// what a message announces beside the authority: track conditions, temporary restrictions, mode areas, a text
	void takeAnnouncements(EtcsMessage const &Message);
	void takeCrossings(std::vector<EtcsLevelCrossing> const &Given);
	// the level crossings passed at their speed once the train stopped before them, or slowed down to it (5.16.2, 5.16.3)
	void passCrossings();
	// the safe radio connection: no message of the radio block centre for T_NVCONTACT, the service brake
	void superviseContact();
	// an unconditional emergency stop of the radio block centre, or its revocation. returns: true while the train is stopped by it
	bool stopByRadio(bool const Stop);
	void takeText(EtcsTrackText const &Text);
	void modeProfile();
	void reachModeArea(EtcsModeArea const &Area);
	void announce(EtcsLevelTransition const &Order);
	// the train is fitted for the level: level 0 always
	bool fitted(EtcsLevel const Level) const;
	// the acknowledgement of the transition announced asked for, once the head is in its window
	void askTransitionAcknowledgement();
	// a transition to the level is announced
	bool transitionTo(EtcsLevel const Level) const;
	void changeLevel(EtcsLevel const Level);
	void enterMode(EtcsMode const Mode);
	void trip(std::string const &Code);
	void startMission();
	// Start pressed in a started mission: in level 1 from the post trip the staff responsible mode, in level 2 a request of an
	// authority the radio block centre answers (4.4.11.1.6, 4.4.14.1.6)
	void restart();
	void acknowledge();
	void requestOverride();
	void requestShunting(bool const Enter);
	// a level the driver selects at a standstill in a started mission
	void selectLevel(EtcsLevel const Level);
	void setTrainData(EtcsRequest const Request, int const Value);
	// the train data entered confirmed. returns: true where it's complete and consistent, taken by the supervision then
	bool confirmTrainData();
	// the requests of the driver at the desk
	void requestLevel(int const Value);
	void requestRadioBlockCentre(int const Value);
	void requestStart();
	void requestBrakeTest();
	// the speeds, the gradients and the end of the authority ahead shown on the planning area
	void showProfile(EtcsDisplay &Display) const;
	void setStaffResponsible(EtcsRequest const Request, int const Value);
	void dropAuthority();
	// the acknowledgements asked for: a new one at the end, with the information sound (ERA_ERTMS_015560 5.4.1.5)
	void ask(EtcsAcknowledgement const Kind);
	void drop(EtcsAcknowledgement const Kind);
	bool asking(EtcsAcknowledgement const Kind) const;
	// [s] of the clock the acknowledgement is asked for since; negative: it isn't
	double askedSince(EtcsAcknowledgement const Kind) const;
	EtcsAcknowledgement pending() const { return acks.empty() ? EtcsAcknowledgement::none : acks.front().kind; }
	// a message to the driver; Sound: the information sound goes with it; Lifetime [s]: it goes away after, negative: when taken
	// away
	void say(std::string const &Code, bool const Important = false, bool const Sound = true, double const Lifetime = -1.0);
	void unsay(std::string const &Code);
	void expireMessages();

	bool powered{false};
	double powerUpTimer{0.0};
	double clock{0.0}; // [s] since powered
	EtcsMode mode{EtcsMode::noPower};
	EtcsLevel level{EtcsLevel::unknown};
	EtcsLevel storedLevel{EtcsLevel::level1};
	EtcsStartStep start{EtcsStartStep::notStarted};
	std::vector<Asked> acks;
	int driverId{0};
	int trainRunningNumber{0};
	EtcsTrainData train; // as validated, the one the supervision takes
	EtcsTrainData entered; // as the driver enters it, taken once confirmed (ERA_ERTMS_015560 10.6)
	int brakeRegime{1};
	bool trainDataValid{false};
	int radioBlockCentre{0};
	EtcsRadio radio{EtcsRadio::none};
	double radioTimer{0.0};
	// level 2: an authority asked for by Start, out of the staff responsible mode or the post trip
	bool authorityRequested{false};
	StaffResponsible staffResponsible;
	// what the track gave, on the odometer
	double odometer{0.0};
	double speed{0.0}; // [km/h]
	double measuredAcceleration{0.0}; // [m/s2] of the change of the speed, smoothed once
	double acceleration{0.0}; // [m/s2] smoothed again, for the supervision
	int cab{0}; // driven from, as the last update had it
	bool hasAuthority{false};
	EtcsMovementAuthority authority;
	std::vector<EtcsSpeedStep> staticProfile;
	std::vector<EtcsGradientStep> gradients;
	std::vector<EtcsModeArea> modeAreas;
	std::vector<EtcsSpeedRestriction> restrictions;
	std::vector<Crossing> crossings;
	EtcsTrackConditions trackConditions;
	bool hasTransition{false};
	EtcsLevelTransition transition;
	// a transition which needs the acknowledgement: it's asked for once the head passes this place [m] on the odometer
	bool transitionAckDue{false};
	double transitionAckFrom{0.0};
	// the override of the end of the authority
	bool overrideActive{false};
	double overrideFrom{0.0};
	double overrideTimer{0.0};
	double postTripFrom{0.0};
	// [m] on the odometer the head reached farthest in the mode: the reverse movement protection supervises a movement back from it
	double farthest{0.0};
	bool runaway{false}; // the emergency brake of a movement back, till the driver acknowledges it at a standstill
	bool postTripBack{false}; // the post trip: the distance allowed back overpassed, the service brake
	// the supervision
	EtcsSupervisor supervisor;
	bool supervisorDirty{true};
	std::vector<EtcsTarget> preparedTargets;
	EtcsSupervision supervision;
	Brakes brakes;
	bool serviceForAcknowledgement{false}; // a level transition, a mode of the mode profile or a text not acknowledged in time
	double lastRadio{0.0}; // [s] of the clock the last message of the radio block centre came at, or the session was opened
	bool contactLost{false}; // T_NVCONTACT ran out: the service brake till a message comes (3.16.3.4)
	bool emergencyStopped{false}; // an unconditional emergency stop of the radio block centre not revoked yet
	bool emergencyForAcknowledgement{false}; // a text of the track not acknowledged, which asks for the emergency brake
	double modeAreaAsked{-1.0}; // [m] the start of the area of the mode profile its mode was asked for
	TestState test;
	std::vector<StoredMessage> messages;
	int messageCounter{0};
	int informationSound{0};
	double timeToIndicationTarget{std::numeric_limits<double>::max()}; // [m] on the odometer, of the target whose time to indication sounded
};

} // namespace physics
