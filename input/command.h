/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <unordered_map>
#include <queue>
#include <unordered_set>

#include "utilities/transparenthash.h"

enum class user_command
{

	aidriverenable = 0,
	aidriverdisable,
	jointcontrollerset,
	mastercontrollerincrease,
	mastercontrollerincreasefast,
	mastercontrollerdecrease,
	mastercontrollerdecreasefast,
	mastercontrollerset,
	dynamicbrakecontrollerincrease,
	dynamicbrakecontrollerdecrease,
	dynamicbrakecontrollerset,
	dynamicbrakecontrollerincreasefast,
	dynamicbrakecontrollerdecreasefast,
	secondcontrollerincrease,
	secondcontrollerincreasefast,
	secondcontrollerdecrease,
	secondcontrollerdecreasefast,
	secondcontrollerset,
	mucurrentindicatorothersourceactivate,
	independentbrakeincrease,
	independentbrakeincreasefast,
	independentbrakedecrease,
	independentbrakedecreasefast,
	independentbrakeset,
	independentbrakebailoff,
	universalbrakebutton1,
	universalbrakebutton2,
	universalbrakebutton3,
	trainbrakeincrease,
	trainbrakedecrease,
	trainbrakeset,
	trainbrakecharging,
	trainbrakerelease,
	trainbrakefirstservice,
	trainbrakeservice,
	trainbrakefullservice,
	trainbrakehandleoff,
	trainbrakeemergency,
	trainbrakebasepressureincrease,
	trainbrakebasepressuredecrease,
	trainbrakebasepressurereset,
	trainbrakeoperationtoggle,
	manualbrakeincrease,
	manualbrakedecrease,
	alarmchaintoggle,
	alarmchainenable,
	alarmchaindisable,
	wheelspinbrakeactivate,
	sandboxactivate,
	autosandboxtoggle,
	autosandboxactivate,
	autosandboxdeactivate,
	reverserincrease,
	reverserdecrease,
	reverserforwardhigh,
	reverserforward,
	reverserneutral,
	reverserbackward,
	waterpumpbreakertoggle,
	waterpumpbreakerclose,
	waterpumpbreakeropen,
	waterpumptoggle,
	waterpumpenable,
	waterpumpdisable,
	waterheaterbreakertoggle,
	waterheaterbreakerclose,
	waterheaterbreakeropen,
	waterheatertoggle,
	waterheaterenable,
	waterheaterdisable,
	watercircuitslinktoggle,
	watercircuitslinkenable,
	watercircuitslinkdisable,
	fuelpumptoggle,
	fuelpumpenable,
	fuelpumpdisable,
	oilpumptoggle,
	oilpumpenable,
	oilpumpdisable,
	linebreakertoggle,
	linebreakeropen,
	linebreakerclose,
	convertertoggle,
	converterenable,
	converterdisable,
	convertertogglelocal,
	converteroverloadrelayreset,
	compressortoggle,
	compressorenable,
	compressordisable,
	compressortogglelocal,
	compressorpresetactivatenext,
	compressorpresetactivateprevious,
	compressorpresetactivatedefault,
	motoroverloadrelaythresholdtoggle,
	motoroverloadrelaythresholdsetlow,
	motoroverloadrelaythresholdsethigh,
	motoroverloadrelayreset,
	universalrelayreset1,
	universalrelayreset2,
	universalrelayreset3,
	notchingrelaytoggle,
	epbrakecontroltoggle,
	epbrakecontrolenable,
	epbrakecontroldisable,
	trainbrakeoperationmodeincrease,
	trainbrakeoperationmodedecrease,
	brakeactingspeedincrease,
	brakeactingspeeddecrease,
	brakeactingspeedsetcargo,
	brakeactingspeedsetpassenger,
	brakeactingspeedsetrapid,
	brakeloadcompensationincrease,
	brakeloadcompensationdecrease,
	mubrakingindicatortoggle,
	alerteracknowledge,
	cabsignalacknowledge,
	hornlowactivate,
	hornhighactivate,
	whistleactivate,
	radiotoggle,
	radioenable,
	radiodisable,
	radiochannelincrease,
	radiochanneldecrease,
	radiochannelset,
	radiostopsend,
	radiostopenable,
	radiostopdisable,
	radiostoptest,
	radiocall1send,
	radiocall3send,
	radiovolumeincrease,
	radiovolumedecrease,
	radiovolumeset,
	radiofusetoggle,
	radiofuseenable,
	radiofusedisable,
	cabchangeforward,
	cabchangebackward,

	modernlightdimmerdecrease,
	modernlightdimmerincrease,

	viewturn,
	movehorizontal,
	movehorizontalfast,
	movevertical,
	moveverticalfast,
	moveleft,
	moveright,
	moveforward,
	moveback,
	moveup,
	movedown,

	nearestcarcouplingincrease,
	nearestcarcouplingdisconnect,
	nearestcarcoupleradapterattach,
	nearestcarcoupleradapterremove,
	occupiedcarcouplingdisconnect,
	occupiedcarcouplingdisconnectback,
	doortoggleleft,
	doortoggleright,
	doorpermitleft,
	doorpermitright,
	doorpermitpresetactivatenext,
	doorpermitpresetactivateprevious,
	dooropenleft,
	dooropenright,
	dooropenall,
	doorcloseleft,
	doorcloseright,
	doorcloseall,
	doorsteptoggle,
	doormodetoggle,
	mirrorstoggle,
	departureannounce,
	doorlocktoggle,
	pantographcompressorvalvetoggle,
	pantographcompressorvalveenable,
	pantographcompressorvalvedisable,
	pantographcompressoractivate,
	pantographtogglefront,
	pantographtogglerear,
	pantographraisefront,
	pantographraiserear,
	pantographlowerfront,
	pantographlowerrear,
	pantographlowerall,
	pantographselectnext,
	pantographselectprevious,
	pantographtoggleselected,
	pantographraiseselected,
	pantographlowerselected,
	pantographvalvesupdate,
	pantographvalvesoff,
	heatingtoggle,
	heatingenable,
	heatingdisable,
	lightspresetactivatenext,
	lightspresetactivateprevious,
	headlighttoggleleft,
	headlightenableleft,
	headlightdisableleft,
	headlighttoggleright,
	headlightenableright,
	headlightdisableright,
	headlighttoggleupper,
	headlightenableupper,
	headlightdisableupper,
	redmarkertoggleleft,
	redmarkerenableleft,
	redmarkerdisableleft,
	redmarkertoggleright,
	redmarkerenableright,
	redmarkerdisableright,
	headlighttogglerearleft,
	headlightenablerearleft,
	headlightdisablerearleft,
	headlighttogglerearright,
	headlightenablerearright,
	headlightdisablerearright,
	headlighttogglerearupper,
	headlightenablerearupper,
	headlightdisablerearupper,
	redmarkertogglerearleft,
	redmarkerenablerearleft,
	redmarkerdisablerearleft,
	redmarkertogglerearright,
	redmarkerenablerearright,
	redmarkerdisablerearright,
	redmarkerstoggle,
	endsignalstoggle,
	headlightsdimtoggle,
	headlightsdimenable,
	headlightsdimdisable,
	motorconnectorsopen,
	motorconnectorsclose,
	motordisconnect,
	interiorlighttoggle,
	interiorlightenable,
	interiorlightdisable,
	interiorlightdimtoggle,
	interiorlightdimenable,
	interiorlightdimdisable,
	compartmentlightstoggle,
	compartmentlightsenable,
	compartmentlightsdisable,
	instrumentlighttoggle,
	instrumentlightenable,
	instrumentlightdisable,
	dashboardlighttoggle,
	dashboardlightenable,
	dashboardlightdisable,
	timetablelighttoggle,
	timetablelightenable,
	timetablelightdisable,

	generictoggle0,
	generictoggle1,
	generictoggle2,
	generictoggle3,
	generictoggle4,
	generictoggle5,
	generictoggle6,
	generictoggle7,
	generictoggle8,
	generictoggle9,
	generictoggle10,
	generictoggle11,
	generictoggle12,
	generictoggle13,
	generictoggle14,
	generictoggle15,
	generictoggle16,
	generictoggle17,
	generictoggle18,
	generictoggle19,
	generictoggle20,
	generictoggle21,
	generictoggle22,
	generictoggle23,
	generictoggle24,
	generictoggle25,
	generictoggle26,
	generictoggle27,
	generictoggle28,
	generictoggle29,

	batterytoggle,
	batteryenable,
	batterydisable,
	cabactivationtoggle,
	cabactivationenable,
	cabactivationdisable,
	motorblowerstogglefront,
	motorblowerstogglerear,
	motorblowersdisableall,
	coolingfanstoggle,
	tempomattoggle,
	springbraketoggle,
	springbrakeenable,
	springbrakedisable,
	springbrakeshutofftoggle,
	springbrakeshutoffenable,
	springbrakeshutoffdisable,
	springbrakerelease,
	distancecounteractivate,
	speedcontrolincrease,
	speedcontroldecrease,
	speedcontrolpowerincrease,
	speedcontrolpowerdecrease,
	speedcontrolbutton0,
	speedcontrolbutton1,
	speedcontrolbutton2,
	speedcontrolbutton3,
	speedcontrolbutton4,
	speedcontrolbutton5,
	speedcontrolbutton6,
	speedcontrolbutton7,
	speedcontrolbutton8,
	speedcontrolbutton9,
	inverterenable1,
	inverterenable2,
	inverterenable3,
	inverterenable4,
	inverterenable5,
	inverterenable6,
	inverterenable7,
	inverterenable8,
	inverterenable9,
	inverterenable10,
	inverterenable11,
	inverterenable12,
	inverterdisable1,
	inverterdisable2,
	inverterdisable3,
	inverterdisable4,
	inverterdisable5,
	inverterdisable6,
	inverterdisable7,
	inverterdisable8,
	inverterdisable9,
	inverterdisable10,
	inverterdisable11,
	inverterdisable12,
	invertertoggle1,
	invertertoggle2,
	invertertoggle3,
	invertertoggle4,
	invertertoggle5,
	invertertoggle6,
	invertertoggle7,
	invertertoggle8,
	invertertoggle9,
	invertertoggle10,
	invertertoggle11,
	invertertoggle12,
    globalradiostop,
    timejump,
    timejumplarge,
    timejumpsmall,
    setdatetime,
    setweather,
    settemperature,
    vehiclemoveforwards,
    vehiclemovebackwards,
    vehicleboost,
    debugtoggle,
    focuspauseset,
    pausetoggle,
    entervehicle,
    resetconsist,
    fillcompressor,
    consistreleaser,
    queueevent,
    setlight,
    insertmodel,
    deletemodel,
    dynamicmove,
    consistteleport,
    pullalarmchain,
    sendaicommand,
    spawntrainset,
    destroytrainset,
    quitsimulation,
	wiperswitchincrease,
	wiperswitchdecrease,
	wiper1switchincrease,
	wiper2switchincrease,
	wiper3switchincrease,
	wiper4switchincrease,
	wiper1switchdecrease,
	wiper2switchdecrease,
	wiper3switchdecrease,
	wiper4switchdecrease,
	wiper1cutofftoggle,
	wiper2cutofftoggle,
	wiper3cutofftoggle,
	wiper4cutofftoggle,
	wiper1handle,
	wiper2handle,
	wiper3handle,
	wiper4handle,
	wiper1handleset,
	wiper2handleset,
	wiper3handleset,
	wiper4handleset,
	wiper1reducerincrease,
	wiper2reducerincrease,
	wiper3reducerincrease,
	wiper4reducerincrease,
	wiper1reducerdecrease,
	wiper2reducerdecrease,
	wiper3reducerdecrease,
	wiper4reducerdecrease,
	wiper1reducerset,
	wiper2reducerset,
	wiper3reducerset,
	wiper4reducerset,
	lightsset,
	fmradiotoggle,
	fmradiovolumeincrease,
	fmradiovolumedecrease,
	fmradiovolumeset,
	fmradiotuneincrease,
	fmradiotunedecrease,
	fmradiotuneset,
	oilfuelpumptoggle,
	linebreakertoggleb,
	linebreakeropenb,
	linebreakercloseb,
	linebreakertogglec,
	linebreakeropenc,
	linebreakerclosec,
	repaircoupler, // the broken coupler of the vehicle (payload) at the end (param1)
	// sets universal control N to the position given in param1, 0-1 (MaSzyna-EU07/maszyna#62)
	genericset0,
	genericset1,
	genericset2,
	genericset3,
	genericset4,
	genericset5,
	genericset6,
	genericset7,
	genericset8,
	genericset9,
	genericset10,
	genericset11,
	genericset12,
	genericset13,
	genericset14,
	genericset15,
	genericset16,
	genericset17,
	genericset18,
	genericset19,
	genericset20,
	genericset21,
	genericset22,
	genericset23,
	genericset24,
	genericset25,
	genericset26,
	genericset27,
	genericset28,
	genericset29,
	// the traction selector and the genset of a dual-mode vehicle (eu07/maszyna#536)
	tractionmodetoggle,
	tractionmodecatenary,
	tractionmodegenset,
	gensettoggle,
	gensetenable,
	gensetdisable,
	// the flashlight of the player (Global.flashlight), at the end so the numbers of the commands before it stay as they were.
	// an entity command, taken by the camera of the player (TCamera::OnCommand()): it isn't sent to the other machines of a network game
	flashlighttoggle,
	snapshotsave, // writes a snapshot of the simulation to the snapshots folder (simulation/simulationsnapshotworld.h)
	// the DMI of the ETCS hands the ETCS a value entered or a request of the driver: etcsdmi;<request>;<value>, the request as
	// physics::EtcsRequest numbers it. sent by the screen of the vehicle
	etcsdmi,
	emergencymotorstoggle, // running on part of the motors (PoweredAxlesEmergency), at the end as the commands above
	emergencyexcitationtoggle, // the emergency excitation of the generator (DEExcitation), at the end as the commands above
	coolingautomatictoggle, // the automatic control of the radiators (CoolingModel=HeatBalance)
	watershutterstoggle, // the shutters of the water radiator by hand
	oilshutterstoggle, // the shutters of the oil radiator by hand
	radiatorfantoggle, // the fan of the radiators by hand
	tempomatdisable, // the cruise control off, never on: its own off button (tempomatoff_sw:)
	// the events keyctrl00..keyctrl09 of the scenery, by a key. local to the player as the flashlight, see input/eventkeys.h
	eventkey0,
	eventkey1,
	eventkey2,
	eventkey3,
	eventkey4,
	eventkey5,
	eventkey6,
	eventkey7,
	eventkey8,
	eventkey9,
	// the blinds of the cab, by the mouse: param2 is the number of the blind in the cab, at the end as the commands above
	blindset, // pulled to the position in param1, 0 rolled up .. 1 all the way down
	blindroll, // its cord held, which rolls it up
	// takes the power off, whatever gives it, for who set the controller and is gone (a desk unplugged); a controller which brakes stays
	controllerpoweroff,
	none = -1
};

enum class command_target {

    userinterface,
/*
    NOTE: there's no need for consist- and unit-specific commands at this point, but it's a possibility.
    since command targets are mutually exclusive these don't reduce ranges for individual vehicles etc
    consist = 0x4000,
    unit    = 0x8000,
*/
    // values are combined with object id. 0xffff objects of each type should be quite enough ("for everyone")
    vehicle = 0x10000,
    signal  = 0x20000,
    entity  = 0x40000,
    simulation = 0x80000
};

enum class command_mode {
	oneoff,
	continuous
};

struct command_description {
    std::string name;
    command_target target;
	command_mode mode;
};

struct command_data {

    user_command command;
    int action; // press, repeat or release
    double param1;
    double param2;
    double time_delta;

	bool freefly;
	glm::vec3 location;

    std::string payload;
};

// command_queues: collects and holds commands from input sources, for processing by their intended recipients
// each recipient looks its queue up in the map: a few lookups in a frame, some ten nanoseconds each

class command_queue {

public:
// types
	using commanddata_sequence = std::deque<command_data>;
	using commands_map = std::unordered_map<uint32_t, commanddata_sequence>;
// methods
	// posts specified command for specified recipient into m_intercept_queue
	void
	    push( command_data const &Command, uint32_t const Recipient );
    // retrieves oldest posted command for specified recipient, if any. returns: true on retrieval, false if there's nothing to retrieve
    bool
        pop( command_data &Command, uint32_t const Recipient );
    // generates active continuous commands
    void
        update();
    // checks if given command must be scheduled on server
	bool
	    is_network_target(const uint32_t Recipient) const;

	// pops commands from intercept queue
	commands_map pop_intercept_queue();

	// pushes commands into main queue
	void push_commands(const commands_map &commands);

private:
// members
	// contains command ready to execution
	commands_map m_commands;

	// contains intercepted commands to be read by application layer
	commands_map m_intercept_queue;

	void push_direct( command_data const &Command, uint32_t const Recipient );

	// hash operator for m_active_continuous
	struct command_set_hash {
		uint64_t operator() (const std::pair<user_command, uint32_t> &pair) const {
			return (uint64_t)pair.first << 32 | (uint64_t)pair.second;
		}
	};

	// currently pressed continuous commands
	std::unordered_set<std::pair<user_command, uint32_t>, command_set_hash> m_active_continuous;
};

template<typename A, typename B>
void add_to_dequemap(std::unordered_map<A, std::deque<B>> &lhs, const std::unordered_map<A, std::deque<B>> &rhs) {
	for (auto const &kv : rhs) {
		auto lookup = lhs.emplace(kv.first, std::deque<B>());
		for (B const &data : kv.second)
			lookup.first->second.emplace_back(data);
	}
}

// NOTE: simulation should be a (light) wrapper rather than namespace so we could potentially instance it,
//       but realistically it's not like we're going to run more than one simulation at a time
namespace simulation {

using commanddescription_sequence = std::vector<command_description>;

extern command_queue Commands;
extern commanddescription_sequence const Commands_descriptions;

// the commands by their names, for the screens of the cab and the diagnostic channel
extern std::unordered_map<std::string, user_command, transparent_string_hash, std::equal_to<>> const commandMap;
}

// command_relay: composite class component, passes specified command to appropriate command stack

class command_relay {

public:
// methods
	// posts specified command for the specified recipient
    void
	    post(user_command const Command, double const Param1, double const Param2,
	        int const Action, uint16_t Recipient, glm::vec3 Position = glm::vec3(0.0f) , const std::string *Payload = nullptr) const;
// types
// members
};

//---------------------------------------------------------------------------
