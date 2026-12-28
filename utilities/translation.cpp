/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/
/*
    MaSzyna EU07 locomotive simulator
    Copyright (C) 2001-2004  Marcin Wozniak, Maciej Czapkiewicz and others
*/

#include "stdafx.h"
#include "utilities/translation.h"
#include "utilities/Logs.h"
#include "utilities/globalsession.h"
#include "physics/vehicle.h"
#include <format>

void locale::init()
{
	std::fstream stream("lang/" + Global.asLang + ".po", std::ios_base::in | std::ios_base::binary);

	if (!stream.is_open()) {
		WriteLog("translation: cannot open lang file: lang/" + Global.asLang + ".po");
		return;
	}

	crashreport_add_info("translation", Global.asLang);

	while (parse_translation(stream));

	// texts of the scenery editor, kept apart from the translation of the simulator
	if (std::fstream editor("lang/editor_" + Global.asLang + ".po", std::ios_base::in | std::ios_base::binary); editor.is_open())
		while (parse_translation(editor));

	// and those of the window and the page of the timetable on a phone
	if (std::fstream phone("lang/phone_" + Global.asLang + ".po", std::ios_base::in | std::ios_base::binary); phone.is_open())
		while (parse_translation(phone));

	// texts of a multiplayer session (--ip, --admin), kept apart in the same way and read only for one
	if (Global.multiplayer.enabled)
	{
		if (std::fstream session("lang/multiplayer_" + Global.asLang + ".po", std::ios_base::in | std::ios_base::binary); session.is_open())
			while (parse_translation(session));
	}

	// and those of the lesson of driving
	if (std::fstream lesson("lang/lesson_" + Global.asLang + ".po", std::ios_base::in | std::ios_base::binary); lesson.is_open())
		while (parse_translation(lesson));

	WriteLog(std::format("translation: {} strings and {} plural strings loaded", strings(), plural_strings()));
}

const char* locale::lookup_n(const char *singular, const char *plural, long long n)
{
	return translation_catalogue::lookup_n(singular, plural, n, Global.asLang);
}

std::string locale::label_cab_control(std::string const &Label)
{
    if( Label.empty() ) { return ""; }

	static std::unordered_map<std::string, std::string, string_hash, std::equal_to<>> cabcontrols_labels = {
	    { "mainctrl:", STRN("master controller") },
	    { "jointctrl:", STRN("master controller") },
	    { "scndctrl:", STRN("second controller") },
	    { "shuntmodepower:", STRN("shunt mode power") },
	    { "tempomat_sw:", STRN("cruise control") },
	    { "tempomatoff_sw:", STRN("cruise control") },
	    { "speedinc_bt:", STRN("cruise control (speed)") },
	    { "speeddec_bt:", STRN("cruise control (speed)") },
	    { "speedctrlpowerinc_bt:", STRN("cruise control (power)") },
	    { "speedctrlpowerdec_bt:", STRN("cruise control (power)") },
	    { "speedbutton0:", STRN("cruise control (speed)") },
	    { "speedbutton1:", STRN("cruise control (speed)") },
	    { "speedbutton2:", STRN("cruise control (speed)") },
	    { "speedbutton3:", STRN("cruise control (speed)") },
	    { "speedbutton4:", STRN("cruise control (speed)") },
	    { "speedbutton5:", STRN("cruise control (speed)") },
	    { "speedbutton6:", STRN("cruise control (speed)") },
	    { "speedbutton7:", STRN("cruise control (speed)") },
	    { "speedbutton8:", STRN("cruise control (speed)") },
	    { "speedbutton9:", STRN("cruise control (speed)") },
	    { "distancecounter_sw:", STRN("distance counter") },
	    { "dirkey:", STRN("reverser") },
	    { "dirbackward_bt:", STRN("reverser") },
	    { "dirforward_bt:", STRN("reverser") },
	    { "dirneutral_bt:", STRN("reverser") },
	    { "brakectrl:", STRN("train brake") },
	    { "localbrake:", STRN("independent brake") },
	    { "manualbrake:", STRN("manual brake") },
	    { "alarmchain:", STRN("emergency brake") },
	    { "brakeprofile_sw:", STRN("brake acting speed") },
	    { "brakeprofileg_sw:", STRN("brake acting speed: cargo") },
	    { "brakeprofiler_sw:", STRN("brake acting speed: rapid") },
	    { "brakeopmode_sw:", STRN("brake operation mode") },
	    { "maxcurrent_sw:", STRN("motor overload relay threshold") },
	    { "emergencymotors_sw:", STRN("running on part of the motors") },
	    { "emergencyexcitation_sw:", STRN("emergency excitation") },
	    { "coolingauto_sw:", STRN("automatic control of the radiators") },
	    { "watershutters_sw:", STRN("water radiator shutters") },
	    { "oilshutters_sw:", STRN("oil radiator shutters") },
	    { "radiatorfan_sw:", STRN("radiator fan") },
	    { "waterpump_sw:", STRN("water pump") },
	    { "waterpumpbreaker_sw:", STRN("water pump breaker") },
	    { "waterheater_sw:", STRN("water heater") },
	    { "waterheaterbreaker_sw:", STRN("water heater breaker") },
	    { "watercircuitslink_sw:", STRN("water circuits link") },
	    { "fuelpump_sw:", STRN("fuel pump") },
	    { "oilpump_sw:", STRN("oil pump") },
	    { "oilfuelpump_sw:", STRN("oil and fuel pumps") },
	    { "tractionmode_sw:", STRN("traction mode selector") },
	    { "genset_sw:", STRN("diesel generator") },
	    { "genset_on_bt:", STRN("diesel generator start") },
	    { "genset_off_bt:", STRN("diesel generator stop") },
	    { "motorblowersfront_sw:", STRN("motor blowers A") },
	    { "motorblowersrear_sw:", STRN("motor blowers B") },
	    { "motorblowersalloff_sw:", STRN("all motor blowers") },
	    { "coolingfans_sw:", STRN("cooling fans") },
	    { "main_off_bt:", STRN("line breaker") },
	    { "main_on_bt:", STRN("line breaker") },
	    { "mainb_off_bt:", STRN("line breaker B") },
	    { "mainb_on_bt:", STRN("line breaker B") },
	    { "mainc_off_bt:", STRN("line breaker C") },
	    { "mainc_on_bt:", STRN("line breaker C") },
	    { "security_reset_bt:", STRN("alerter") },
	    { "shp_reset_bt:", STRN("shp") },
	    { "releaser_bt:", STRN("independent brake releaser") },
	    { "sand_bt:", STRN("sandbox") },
	    { "antislip_bt:", STRN("wheelspin brake") },
	    { "horn_bt:", STRN("horn") },
	    { "hornlow_bt:", STRN("low tone horn") },
	    { "hornhigh_bt:", STRN("high tone horn") },
	    { "whistle_bt:", STRN("whistle") },
	    { "fuse_bt:", STRN("motor overload relay reset") },
	    { "converterfuse_bt:", STRN("converter overload relay reset") },
	    { "stlinoff_bt:", STRN("motor connectors") },
	    { "doorleftpermit_sw:", STRN("left door (permit)") },
	    { "doorrightpermit_sw:", STRN("right door (permit)") },
	    { "doorpermitpreset_sw:", STRN("door (permit)") },
	    { "door_left_sw:", STRN("left door") },
	    { "door_right_sw:", STRN("right door") },
	    { "doorlefton_sw:", STRN("left door (open)") },
	    { "doorrighton_sw:", STRN("right door (open)") },
	    { "doorleftoff_sw:", STRN("left door (close)") },
	    { "doorrightoff_sw:", STRN("right door (close)") },
	    { "doorallon_sw:", STRN("all doors (open)") },
	    { "dooralloff_sw:", STRN("all doors (close)") },
	    { "doorstep_sw:", STRN("doorstep") },
	    { "doormode_sw:", STRN("door control mode") },
	    { "departure_signal_bt:", STRN("departure signal") },
	    { "upperlight_sw:", STRN("upper headlight") },
	    { "leftlight_sw:", STRN("left headlight") },
	    { "rightlight_sw:", STRN("right headlight") },
	    { "dimheadlights_sw:", STRN("headlights dimmer") },
	    { "moderndimmer_sw:", STRN("headlights dimmer") },
	    { "leftend_sw:", STRN("left marker light") },
	    { "rightend_sw:", STRN("right marker light") },
	    { "lights_sw:", STRN("light pattern") },
	    { "rearupperlight_sw:", STRN("rear upper headlight") },
	    { "rearleftlight_sw:", STRN("rear left headlight") },
	    { "rearrightlight_sw:", STRN("rear right headlight") },
	    { "rearleftend_sw:", STRN("rear left marker light") },
	    { "rearrightend_sw:", STRN("rear right marker light") },
	    { "compressor_sw:", STRN("compressor") },
	    { "compressorlocal_sw:", STRN("local compressor") },
	    { "converter_sw:", STRN("converter") },
	    { "converterlocal_sw:", STRN("local converter") },
	    { "converteroff_sw:", STRN("converter") },
	    { "main_sw:", STRN("line breaker") },
	    { "mainb_sw:", STRN("line breaker B") },
	    { "mainc_sw:", STRN("line breaker C") },
	    { "radio_sw:", STRN("radio") },
	    { "radioon_sw:", STRN("radio") },
	    { "radiooff_sw:", STRN("radio") },
	    { "radiofuse_sw:", STRN("radio fuse") },
	    { "radiofuseon_sw:", STRN("radio fuse") },
	    { "radiofuseoff_sw:", STRN("radio fuse") },
	    { "radiochannel_sw:", STRN("radio channel") },
	    { "radiochannelprev_sw:", STRN("radio channel") },
	    { "radiochannelnext_sw:", STRN("radio channel") },
	    { "radiotest_sw:", STRN("radiostop test") },
	    { "radiostop_sw:", STRN("radiostop") },
	    { "radiocall3_sw:", STRN("radio call 3") },
	    { "radiovolume_sw:", STRN("radio volume") },
	    { "radiovolumenext_sw:", STRN("radio volume") },
	    { "radiovolumeprev_sw:", STRN("radio volume") },
	    { "pantfront_sw:", STRN("pantograph A") },
	    { "pantrear_sw:", STRN("pantograph B") },
	    { "pantfrontoff_sw:", STRN("pantograph A") },
	    { "pantrearoff_sw:", STRN("pantograph B") },
	    { "pantalloff_sw:", STRN("all pantographs") },
	    { "pantselected_sw:", STRN("selected pantograph") },
	    { "pantselectedoff_sw:", STRN("selected pantograph") },
	    { "pantselect_sw:", STRN("selected pantograph") },
	    { "pantvalves_sw:", STRN("selected pantograph") },
	    { "pantvalvesoff_bt:", STRN("all pantographs down") },
	    { "pantvalvesupdate_bt:", STRN("selected pantographs up") },
	    { "pantcompressor_sw:", STRN("pantograph compressor") },
	    { "pantcompressorvalve_sw:", STRN("pantograph 3 way valve") },
	    { "trainheating_sw:", STRN("heating") },
	    { "signalling_sw:", STRN("braking indicator") },
	    { "door_signalling_sw:", STRN("door locking") },
	    { "nextcurrent_sw:", STRN("current indicator source") },
	    { "instrumentlight_sw:", STRN("instrument light") },
	    { "dashboardlight_sw:", STRN("dashboard light") },
	    { "timetablelight_sw:", STRN("timetable light") },
	    { "cablight_sw:", STRN("interior light") },
	    { "cablightdim_sw:", STRN("interior light dimmer") },
	    { "compartmentlights_sw:", STRN("compartment lights") },
	    { "compartmentlightsoff_sw:", STRN("compartment lights") },
	    { "compartmentlightson_sw:", STRN("compartment lights") },
	    { "couplingdisconnect_sw:", STRN("coupling") },
	    { "battery_sw:", STRN("battery") },
	    { "batteryon_sw:", STRN("battery") },
	    { "batteryoff_sw:", STRN("battery") },
	    { "epbrake_bt:", STRN("ep brake") },
	    { "relayreset1_bt:", STRN("relay reset") },
	    { "relayreset2_bt:", STRN("relay reset") },
	    { "relayreset3_bt:", STRN("relay reset") },
	    { "springbrakeoff_bt:", STRN("spring brake") },
	    { "springbrakeon_bt:", STRN("spring brake") },
	    { "springbraketoggle_bt:", STRN("spring brake") },
	    { "universalbrake1_bt:", STRN("train brake") },
	    { "universalbrake2_bt:", STRN("train brake") },
	    { "universalbrake3_bt:", STRN("train brake") },
	    {"universal0:", STRN("interactive part")},
	    {"universal1:", STRN("interactive part")},
	    {"universal2:", STRN("interactive part")},
	    {"universal3:", STRN("interactive part")},
	    {"universal4:", STRN("interactive part")},
	    {"universal5:", STRN("interactive part")},
	    {"universal6:", STRN("interactive part")},
	    {"universal7:", STRN("interactive part")},
	    {"universal8:", STRN("interactive part")},
	    {"universal9:", STRN("interactive part")},
	    {"universal10:", STRN("interactive part")},
	    {"universal11:", STRN("interactive part")},
	    {"universal12:", STRN("interactive part")},
	    {"universal13:", STRN("interactive part")},
	    {"universal14:", STRN("interactive part")},
	    {"universal15:", STRN("interactive part")},
	    {"universal16:", STRN("interactive part")},
	    {"universal17:", STRN("interactive part")},
	    {"universal18:", STRN("interactive part")},
	    {"universal19:", STRN("interactive part")},
	    {"universal20:", STRN("interactive part")},
	    {"universal21:", STRN("interactive part")},
	    {"universal22:", STRN("interactive part")},
	    {"universal23:", STRN("interactive part")},
	    {"universal24:", STRN("interactive part")},
	    {"universal25:", STRN("interactive part")},
	    {"universal26:", STRN("interactive part")},
	    {"universal27:", STRN("interactive part")},
	    {"universal28:", STRN("interactive part")},
	    {"universal29:", STRN("interactive part")},
	    { "wipers_sw:", STRN("wipers mode selector") },
	    { "wiper1_sw:", STRN("wiper switch") },
	    { "wiper1cutoff_sw:", STRN("wiper cut-off valve") },
	    { "wiper1drive:", STRN("wiper drive handle") },
	    { "wiper2_sw:", STRN("wiper switch") },
	    { "wiper2cutoff_sw:", STRN("wiper cut-off valve") },
	    { "wiper2drive:", STRN("wiper drive handle") },
	    { "wiper3_sw:", STRN("wiper switch") },
	    { "wiper3cutoff_sw:", STRN("wiper cut-off valve") },
	    { "wiper3drive:", STRN("wiper drive handle") },
	    { "wiper4_sw:", STRN("wiper switch") },
	    { "wiper4cutoff_sw:", STRN("wiper cut-off valve") },
	    { "wiper4drive:", STRN("wiper drive handle") },
	    { "wiper1reducer:", STRN("wiper air reducer") },
	    { "wiper2reducer:", STRN("wiper air reducer") },
	    { "wiper3reducer:", STRN("wiper air reducer") },
	    { "wiper4reducer:", STRN("wiper air reducer") },
	};

	auto const it = cabcontrols_labels.find( Label );
    return it != cabcontrols_labels.end() ? lookup_s(it->second) : "";
}

const std::string& locale::coupling_name(int c)
{
	using enum Coupling;
	static std::unordered_map<Coupling, std::string> coupling_names =
	{
	    { none, STRN("faux") },
	    { coupler, STRN("coupler") },
	    { brakeHose, STRN("brake hose") },
	    { control, STRN("control") },
	    { highVoltage, STRN("high voltage") },
	    { gangway, STRN("gangway") },
	    { mainHose, STRN("main hose") },
	    { heating, STRN("heating") },
	    { permanent, STRN("permanent") },
        { power24v, STRN("power 24V") },
        { power110v, STRN("power 110V") },
        { power3x400v, STRN("power 3x400V") },
	};

	static std::string unknown(STRN("unknown"));

	auto it = coupling_names.find(static_cast<Coupling>(c));
	if (it != coupling_names.end())
		return lookup_s(it->second);
	else
		return lookup_s(unknown);
}

locale &Translations()
{
	static locale instance;
	return instance;
}
