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

// setting the cab up from its definition: its gauges and its buttons

#include "stdafx.h"
#include "vehicle/Train.h"
#include "vehicle/horn.h"
#include "vehicle/linebreaker.h"
#include "vehicle/holdcoillever.h"
#include "vehicle/compartmentlightsswitch.h"
#include "vehicle/heatingswitch.h"
#include "vehicle/odometer.h"
#include "vehicle/cabdefinitions.h"
#include "vehicle/driverplace.h"
#include "vehicle/mainctrlact.h"
#include "utilities/Globals.h"
#include "utilities/lazyrandom.h"
#include "simulation/simulation.h"
#include "simulation/blackboxrecorder.h"
#include "world/Event.h"
#include "simulation/simulationtime.h"
#include "vehicle/Camera.h"
#include "utilities/Logs.h"
#include "model/MdlMngr.h"
#include "model/Model3d.h"
#include "utilities/Timer.h"
#include "vehicle/Driver.h"
#include "vehicle/DynObj.h"
#include "world/mtable.h"
#include "Console/Console.h"
#include "application/application.h"
#include "rendering/renderer.h"
#include "physics/vehicle.h"
#include <future>
#include <thread>
#include <cmath>
#include <algorithm>
#include <array>
#include <format>
#include <string_view>
#include "vehicle/cab/internal.h"

namespace
{

// the position a switch of the cab is set to: a push button in the middle, any other one by what it switches
float switch_position(TGauge const &Gauge, bool const On)
{
	if (Gauge.type() == TGaugeType::push)
	{
		return 0.5f;
	}
	return On ? 1.f : 0.f;
}

// makes the frequency of a sound given in the config file, if any, rise the slower the faster the vehicle can go
void slowFrequencyWithVmax(std::optional<sound_source> &sound, double const maxVelocity)
{
	if (sound)
	{
		sound->m_frequencyfactor /= static_cast<float>(1 + maxVelocity);
	}
}

// the position of a control which is either on or off
float onOffPosition(bool const on)
{
	return on ? 1.f : 0.f;
}

// sets the toggle of the inverter given by its number among the inverters of the vehicles, from the given one on
void setInverterToggle(TGauge &toggle, TDynamicObject const *vehicle, int itemindex, CouplingSet const flag, bool const kier)
{
	while (vehicle)
	{
		if (vehicle->physics->inductionMotor.traction.maxPower > 1)
		{
			if (itemindex < vehicle->physics->inductionMotor.inverterCount)
			{
				// visual feedback
				toggle.PutValue(vehicle->physics->inductionMotor.inverters[itemindex].Activate ? 1.0 : 0.0);
				return;
			}
			itemindex -= vehicle->physics->inductionMotor.inverterCount;
		}
		vehicle = kier ? vehicle->Next(flag) : vehicle->Prev(flag);
	}
}

// what a label of the .mmd stands for: a value shown by a gauge, or the gauge itself
template <typename Item_>
struct LabelledItem
{
	std::string_view label;
	Item_ *item;
};

// null when none of the items has the label
template <typename Item_, std::size_t Count_>
Item_ *findItem(std::array<LabelledItem<Item_>, Count_> const &items, std::string_view const label)
{
	auto const lookup{std::ranges::find(items, label, &LabelledItem<Item_>::label)};
	return lookup != items.end() ? lookup->item : nullptr;
}

// the sets of the cab ([ a b ] in its .mmd) are drawn apart from the run: a saved game loads the cab of the player after the
// engine of the run is back, and what the cab drew would put everything drawn after it out of step with the run which was saved.
// each time a cab loads they're drawn anew, and the same ones in every run of a seed
own_run_draws cab_draws(TDynamicObject const &Vehicle)
{
	// how many times something of a cab was drawn so far
	static std::uint64_t drawn{0};
	++drawn;
	// the other phases are taken: by the frames of the run, the vehicles of the regions as they load and the spawn points
	constexpr std::uint32_t phase{7};
	return own_run_draws{own_draw_seed(drawn, phase), own_draw_key(Vehicle.name())};
}

} // namespace

// McZapkie-310302
// wczytywanie pliku z danymi multimedialnymi (dzwieki, kontrolki, kabiny)
bool TTrain::LoadMMediaFile(std::string const &asFileName)
{
	using enum sound_placement;
	using enum sound_type;
	auto const draws{cab_draws(*DynamicObject)};
	// initialize sounds so potential entries from previous vehicle don't stick around
	std::unordered_map<std::string, std::tuple<std::optional<sound_source> &, sound_placement, float, sound_type, int, double>, transparent_string_hash, std::equal_to<>> internalsounds = {
	    {"ctrl:", {dsbNastawnikJazdy, internal, EU07_SOUND_CABCONTROLSCUTOFFRANGE, single, 0, 100.0}},
	    {"ctrlscnd:", {dsbNastawnikBocz, internal, EU07_SOUND_CABCONTROLSCUTOFFRANGE, single, 0, 100.0}},
	    {"reverserkey:", {dsbReverserKey, internal, EU07_SOUND_CABCONTROLSCUTOFFRANGE, single, 0, 100.0}},
	    {"buzzer:", {dsbBuzzer, internal, EU07_SOUND_CABCONTROLSCUTOFFRANGE, single, 0, 100.0}},
	    {"buzzershp:", {dsbBuzzerShp, internal, EU07_SOUND_CABCONTROLSCUTOFFRANGE, single, 0, 100.0}},
	    {"etcsinfo:", {etcsInfoSound, internal, EU07_SOUND_CABCONTROLSCUTOFFRANGE, single, 0, 100.0}},
	    {"etcsoverspeed:", {etcsOverspeedSound, internal, EU07_SOUND_CABCONTROLSCUTOFFRANGE, single, 0, 100.0}},
	    {"etcswarning:", {etcsWarningSound, internal, EU07_SOUND_CABCONTROLSCUTOFFRANGE, single, 0, 100.0}},
	    {"etcsclick:", {etcsClickSound, internal, EU07_SOUND_CABCONTROLSCUTOFFRANGE, single, 0, 100.0}},
	    {"radiostop:", {m_radiostop, internal, EU07_SOUND_CABCONTROLSCUTOFFRANGE, single, 0, 100.0}},
	    {"slipalarm:", {dsbSlipAlarm, internal, EU07_SOUND_CABCONTROLSCUTOFFRANGE, single, 0, 100.0}},
	    {"distancecounter:", {m_distancecounterclear, internal, EU07_SOUND_CABCONTROLSCUTOFFRANGE, single, 0, 100.0}},
	    {"tachoclock:", {dsbHasler, internal, EU07_SOUND_CABCONTROLSCUTOFFRANGE, single, 0, 100.0}},
	    {"switch:", {dsbSwitch, internal, EU07_SOUND_CABCONTROLSCUTOFFRANGE, single, 0, 100.0}},
	    {"pneumaticswitch:", {dsbPneumaticSwitch, internal, EU07_SOUND_CABCONTROLSCUTOFFRANGE, single, 0, 100.0}},
	    {"airsound:", {rsHiss, internal, EU07_SOUND_CABCONTROLSCUTOFFRANGE, single, sound_parameters::amplitude, 100.0}},
	    {"airsound2:", {rsHissU, internal, EU07_SOUND_CABCONTROLSCUTOFFRANGE, single, sound_parameters::amplitude, 100.0}},
	    {"airsound3:", {rsHissE, internal, EU07_SOUND_CABCONTROLSCUTOFFRANGE, single, sound_parameters::amplitude, 100.0}},
	    {"airsound4:", {rsHissX, internal, EU07_SOUND_CABCONTROLSCUTOFFRANGE, single, sound_parameters::amplitude, 100.0}},
	    {"airsound5:", {rsHissT, internal, EU07_SOUND_CABCONTROLSCUTOFFRANGE, single, sound_parameters::amplitude, 100.0}},
	    {"localbrakesound:", {rsSBHiss, internal, EU07_SOUND_CABCONTROLSCUTOFFRANGE, single, sound_parameters::amplitude, 100.0}},
	    {"localbrakesound2:", {rsSBHissU, internal, EU07_SOUND_CABCONTROLSCUTOFFRANGE, single, sound_parameters::amplitude, 100.0}},
	    {"brakesound:", {rsBrake, internal, -1, single, sound_parameters::amplitude | sound_parameters::frequency, 100.0}},
	    {"fadesound:", {rsFadeSound, internal, EU07_SOUND_CABCONTROLSCUTOFFRANGE, single, 0, 100.0}},
	    {"runningnoise:", {rsRunningNoise, internal, EU07_SOUND_GLOBALRANGE, single, sound_parameters::amplitude | sound_parameters::frequency, occupied->Vmax()}},
	    {"resonancenoise:", {rsResonanceNoise, internal, EU07_SOUND_GLOBALRANGE, single, sound_parameters::amplitude | sound_parameters::frequency, occupied->Vmax()}},
	    {"windsound:", {rsWindSound, internal, EU07_SOUND_GLOBALRANGE, single, sound_parameters::amplitude | sound_parameters::frequency, occupied->Vmax()}},
	    {"huntingnoise:", {rsHuntingNoise, internal, EU07_SOUND_GLOBALRANGE, single, sound_parameters::amplitude | sound_parameters::frequency, occupied->Vmax()}},
	    {"rainsound:", {m_rainsound, internal, -1, single, 0, 100.0}},
	};
	for (auto &[soundname, soundsource] : internalsounds)
	{
		std::get<std::optional<sound_source> &>(soundsource).reset();
	}
	// NOTE: since radiosound is an incomplete template not using std::optional it gets a special treatment
	m_radiosound.owner(DynamicObject);
	m_fmradiosound.owner(DynamicObject);
	CabSoundLocations.clear();

	cParser parser(asFileName, cParser::buffer_FILE, DynamicObject->asBaseDir, true, std::vector<std::string>(), true);
	// NOTE: yaml-style comments are disabled until conflict in use of # is resolved
	// parser.addCommentStyle( "#", "\n" );
	std::string token;
	do
	{
		token = "";
		parser.getTokens();
		parser >> token;
	} while (token != "" && token != "internaldata:");

	if (token == "internaldata:")
	{

		do
		{
			token = "";
			parser.getTokens();
			parser >> token;

			auto lookup{internalsounds.find(token)};
			if (lookup == internalsounds.end())
			{
				continue;
			}

			auto const soundconfig{lookup->second};
			sound_source sound{std::get<sound_placement>(soundconfig), std::get<float>(soundconfig)};
			sound.deserialize(parser, std::get<sound_type>(soundconfig), std::get<int>(soundconfig), static_cast<int>(std::get<double>(soundconfig)));
			sound.owner(DynamicObject);
			std::get<std::optional<sound_source> &>(soundconfig) = sound;
		} while (token != "");

		// assign default samples to sound emitters which weren't included in the config file
		if (!m_rainsound)
		{
			sound_source rainsound;
			rainsound.deserialize("rainsound_default", single);
			rainsound.owner(DynamicObject);
			m_rainsound = rainsound;
		}
		if (!rsSBHiss)
		{
			// fallback for vehicles without defined local brake hiss sound
			rsSBHiss = rsHiss;
		}
		if (!rsSBHissU)
		{
			// fallback for vehicles without defined local brake hiss sound
			rsSBHissU = rsHissU;
		}
		slowFrequencyWithVmax(rsBrake, occupied->Vmax());
		slowFrequencyWithVmax(rsResonanceNoise, occupied->Vmax());
		slowFrequencyWithVmax(rsWindSound, occupied->Vmax());
		slowFrequencyWithVmax(rsRunningNoise, occupied->Vmax());
		slowFrequencyWithVmax(rsHuntingNoise, occupied->Vmax());
	}
	std::vector<std::reference_wrapper<std::optional<sound_source>>> sounds = {
	    dsbReverserKey, dsbNastawnikJazdy, dsbNastawnikBocz, dsbSwitch,        dsbPneumaticSwitch, rsHiss,         rsHissU,   rsHissE,   rsHissX,      rsHissT,      rsSBHiss,
	    rsSBHissU,      rsFadeSound,       rsRunningNoise,   rsResonanceNoise, rsWindSound,        rsHuntingNoise, dsbHasler, dsbBuzzer, dsbBuzzerShp, dsbSlipAlarm, m_distancecounterclear,
	    m_rainsound,    m_radiostop,       etcsInfoSound,    etcsOverspeedSound, etcsWarningSound,  etcsClickSound};
	for (auto &sound : sounds)
	{
		if (sound.get())
		{
			CabSoundLocations.emplace_back(sound, sound.get()->offset());
		}
	}

	return true;
}

void TTrain::clearCab()
{
	m_controlmapper.clear();
	// clear python screens
	m_screens.clear();
	m_scriptscreens.clear();
	// reset sound positions
	auto const nullvector{glm::vec3()};
	std::vector<std::reference_wrapper<std::optional<sound_source>>> sounds = {
	    dsbReverserKey, dsbNastawnikJazdy, dsbNastawnikBocz, dsbSwitch,        dsbPneumaticSwitch, rsHiss,         rsHissU,   rsHissE,   rsHissX,      rsHissT,      rsSBHiss,
	    rsSBHissU,      rsFadeSound,       rsRunningNoise,   rsResonanceNoise, rsWindSound,        rsHuntingNoise, dsbHasler, dsbBuzzer, dsbBuzzerShp, dsbSlipAlarm, m_distancecounterclear,
	    m_rainsound,    m_radiostop,       etcsInfoSound,    etcsOverspeedSound, etcsWarningSound,  etcsClickSound};
	for (auto const &sound : sounds)
	{
		if (sound.get())
		{
			sound.get()->offset(nullvector);
		}
	}
	m_radiosound.offset(nullvector);
	m_fmradiosound.offset(nullvector);
	m_fmradiopresent = false;
	for (auto const &[soundsource, soundoffset] : CabSoundLocations)
	{
		if (soundsource.get() && soundsource.get()->offset() == nullvector)
		{
			soundsource.get()->offset(soundoffset);
		}
	}
	// reset view angles
	pMechViewAngle = {0.0, 0.0};
	DynamicObject->mdKabina = nullptr; // likwidacja wskaźnika na dotychczasową kabinę
}

bool TTrain::InitializeCab(int NewCabNo, std::string const &asFileName)
{
	is_cab_initialized = true; // the attempt may fail, but it's the attempt that counts
	auto const draws{cab_draws(*DynamicObject)};

	bool parse = false;
	// ustalenie numeru kabiny do wczytania
	int const cabindex{cab_definitions::Index(NewCabNo)};

	std::string cabstr(std::format("cab{}definition:", cabindex));

	cParser parser(asFileName, cParser::buffer_FILE, DynamicObject->asBaseDir, true, std::vector<std::string>(), true);
	// NOTE: yaml-style comments are disabled until conflict in use of # is resolved
	// parser.addCommentStyle( "#", "\n" );
	std::string token;
	do
	{
		// szukanie kabiny
		token = "";
		parser.getTokens();
		parser >> token;
	} while (token != "" && token != cabstr);

	if (token != cabstr)
	{
		// the .mmd has no such cab: the cab loaded so far stays as it is, the caller decides what to do without the new one
		return false;
	}
	clearCab();
	iCabn = cabindex;

	// jeśli znaleziony wpis kabiny
	Cabine[cabindex].Load(parser);
	parser.getTokens();
	parser >> token;
	loadDriverPlace(parser, token, cabindex);
	do
	{
		if (parse == true)
		{
			token = "";
			parser.getTokens();
			parser >> token;
		}
		else
		{
			parse = true;
		}
		loadCabKeyword(parser, token, cabindex);
		// btLampkaUnknown`"unknown",mdKabina,false);
		// the switches of a .mmd stand once: behind the definitions of both cabs, which share them, or behind that of the only
		// cab with a desk. so the reading goes on through the definition of the other cab and ends at the machine room
	} while (token != "" && token != "cab0definition:");
	setScreenUpdateTimes();
	placeCabSounds(cabindex);

	if (DynamicObject->mdKabina)
	{
		DynamicObject->mdKabina->Init(); // obrócenie modelu oraz optymalizacja, również zapisanie binarnego
		checkBlinds();
		updateBlinds(0.0);
		// the vehicle has a cab, a player is in it: the odometer store keeps the vehicle also when its type has no
		// driver's brake valve (eu07/maszyna#72)
		DynamicObject->physics->ShowOdometer();
	}

	set_cab_controls(NewCabNo < 0 ? 2 : NewCabNo);

	// set pantograpths (hujhujhuj)
	change_pantograph_selection(0);

	return true;
}

// the view angle and the places of the driver; leaves the first token behind them
void TTrain::loadDriverPlace(cParser &parser, std::string &token, int const cabindex)
{
	// what the .mmd doesn't give stays as it was
	auto const place{read_driver_place(parser, token, cabindex)};
	if (place.angle)
	{
		pMechViewAngle = *place.angle;
		Global.pCamera.Angle.x = pMechViewAngle.x;
		Global.pCamera.Angle.y = pMechViewAngle.y;
	}
	pMechOffset = place.position.value_or(pMechOffset);
	pMechSittingPosition = place.sitting.value_or(pMechSittingPosition);
}

void TTrain::loadCabKeyword(cParser &parser, std::string &token, int const cabindex)
{
	// inicjacja kabiny
	// Ra 2014-08: zmieniamy zasady - zamiast przypisywać submodel do
	// istniejących obiektów animujących
	// będziemy teraz uaktywniać obiekty animujące z tablicy i podawać im
	// submodel oraz wskaźnik na parametr
	if (token == std::format("cab{}model:", cabindex))
	{
		loadCabModel(parser, token, cabindex);
		return;
	}
	if (initialize_gauge(parser, token, cabindex) || initialize_button(parser, token, cabindex))
	{
		// matched the token, grab the next one
		return;
	}
	if (token == "pyscreen:")
	{
		loadPythonScreen(parser);
	}
	else if (token == "luascreen:")
	{
		load_script_screen(parser, script_language::lua);
	}
	else if (token == "wasmscreen:")
	{
		load_script_screen(parser, script_language::wasm);
	}
	else if (token == "pyscreenupdatetime:")
	{
		parser.getTokens();
		parser >> ScreenUpdateRate;
	}
	else if (token == "blind:")
	{
		loadBlind(parser);
	}
	else if (token == "fmradio:")
	{
		// broadcast radio receiver, the parameter selects character of its sound
		std::string fmradiotype;
		parser.getTokens();
		parser >> fmradiotype;
		m_fmradiotype = (fmradiotype == "wooden" ? audio::fmradio_type::wooden : audio::fmradio_type::cheap);
		m_fmradiopresent = true;
	}
	else if (token == "fmradiospeaker:")
	{
		loadFmRadioSpeaker(parser);
	}
}

// model kabiny
void TTrain::loadCabModel(cParser &parser, std::string &token, int const cabindex)
{
	parser.getTokens();
	parser >> token;
	std::ranges::replace(token, '\\', '/');
	if (token != "none")
	{
		// bieżąca sciezka do tekstur to dynamic/...
		Global.asCurrentTexturePath = DynamicObject->asBaseDir;
		// szukaj kabinę jako oddzielny model
		// name can contain leading slash, erase it to avoid creation of double slashes when the name is combined with current directory
		replace_slashes(token);
		erase_leading_slashes(token);
		if (token[0] == '/')
		{
			token.erase(0, 1);
		}
		TModel3d *kabina = TModelsManager::GetModel(DynamicObject->asBaseDir + token, true, true, Global.network_servers.empty() && !Global.network_client ? 0 : id());
		// z powrotem defaultowa sciezka do tekstur
		Global.asCurrentTexturePath = paths::textures;
		// if (DynamicObject->mdKabina!=k)
		if (kabina != nullptr)
		{
			DynamicObject->mdKabina = kabina; // nowa kabina
			kabina->Unclip(); // the blinds of the cab it was used for last
		}
		//(mdKabina) może zostać to samo po przejściu do innego członu bez
		// zmiany kabiny, przy powrocie musi być wiązanie ponowne
		// else
		// break; //wyjście z pętli, bo model zostaje bez zmian
	}
	else if (cabindex == 1)
	{
		// model tylko, gdy nie ma kabiny 1
		// McZapkie-170103: szukaj elementy kabiny w glownym modelu
		DynamicObject->mdKabina = DynamicObject->mdModel;
	}
	clear_cab_controls();
}

void TTrain::loadPythonScreen(cParser &parser)
{
	screen_entry screen;
	screen.deserialize(parser);
	if (false == screen.script.empty() && substr_path(screen.script).empty())
	{
		screen.script = DynamicObject->asBaseDir + screen.script;
	}

	ITexture *tex = nullptr;
	TSubModel *submodel = nullptr;
	if (screen.target != "none")
	{
		if (false == find_screen_surface(screen.target, "Python Screen", submodel, tex))
		{
			return;
		}
	}
	else
	{
		tex = ITexture::null_texture();
		tex->make_stub();
	}

	auto rt = std::make_shared<python_rt>();
	rt->shared_tex = tex;
	// the surface isn't released if the user spends long time outside the cab, only after the cab is gone and the last task
	// drawing into it is done
	rt->kept_texture = tex->keep();
	tex->create();

	// record renderer and material binding for future update requests
	m_screens.emplace_back(screen);
	m_screens.back().rt = rt;

	m_screens.back().touch_list = std::make_shared<std::vector<glm::vec2>>();
	if (submodel)
		submodel->screen_touch_list = m_screens.back().touch_list;

	if (Global.python_displaywindows)
		m_screens.back().viewer = std::make_unique<python_screen_viewer>(rt, m_screens.back().touch_list, m_screens.back().script);
}

// submodel marking location of the receiver speaker, the sound is emitted from there
void TTrain::loadFmRadioSpeaker(cParser &parser)
{
	std::string speakername;
	parser.getTokens();
	parser >> speakername;
	TSubModel const *speaker{nullptr};
	for (auto const *source : {DynamicObject->mdKabina, DynamicObject->mdLowPolyInt})
	{
		if (source == nullptr)
		{
			continue;
		}
		speaker = source->GetFromName(speakername);
		if (speaker != nullptr)
		{
			break;
		}
	}
	if (speaker != nullptr)
	{
		m_fmradiosound.offset(speaker->offset(1.f));
	}
	else
	{
		ErrorLog("Bad config: failed to locate fm radio speaker submodel \"" + speakername + "\"", logtype::model);
	}
	m_fmradiopresent = true;
}

void TTrain::setScreenUpdateTimes()
{
	for (auto &screen : m_screens)
	{
		if (screen.updatetime > 0)
		{
			screen.updatetime = std::max((int)screen.updatetime, Global.PythonScreenUpdateRate) * 0.001;
		}
		if (screen.updatetime == 0)
		{
			screen.updatetime = std::max(Global.PythonScreenUpdateRate, ScreenUpdateRate) * 0.001;
		}
		if (screen.updatetime < -1)
		{
			screen.updatetime = -screen.updatetime * 0.001;
		}
	}
}

// configure placement of sound emitters which aren't bound with any device model, and weren't placed manually
void TTrain::placeCabSounds(int const cabindex)
{
	auto const nullvector{glm::vec3()};
	auto const caboffset{glm::dvec3{(Cabine[cabindex].CabPos1 + Cabine[cabindex].CabPos2) * 0.5f} + glm::dvec3{0, 1, 0}};
	// NOTE: since radiosound is an incomplete template not using std::optional it gets a special treatment
	if (m_radiosound.offset() == nullvector)
	{
		m_radiosound.offset(btLampkaRadio.model_offset());
	}
	if (m_radiosound.offset() == nullvector)
	{
		m_radiosound.offset(caboffset);
	}
	if (m_fmradiosound.offset() == nullvector)
	{
		m_fmradiosound.offset(caboffset);
	}
	if (m_fmradiopresent && false == m_fmradiopower && m_controlmapper.contains("fmradiovolume_sw:") && false == m_controlmapper.contains("fmradio_sw:"))
	{
		// receivers without dedicated switch are switched with the volume knob, so it has to start at the off position
		m_fmradiovolume = 0.f;
	}
	std::vector<std::pair<std::reference_wrapper<std::optional<sound_source>>, glm::vec3>> soundlocations = {
	    {dsbReverserKey, ggDirKey.model_offset()},
	    {dsbNastawnikJazdy, ggJointCtrl.model_offset()},
	    {dsbNastawnikJazdy, ggMainCtrl.model_offset()}, // NOTE: fallback for vehicles without universal controller
	    {dsbNastawnikBocz, ggScndCtrl.model_offset()},
	    {dsbSwitch, caboffset},
	    {dsbPneumaticSwitch, caboffset},
	    {rsHiss, ggBrakeCtrl.model_offset()},
	    {rsHissU, ggBrakeCtrl.model_offset()},
	    {rsHissE, ggBrakeCtrl.model_offset()},
	    {rsHissX, ggBrakeCtrl.model_offset()},
	    {rsHissT, ggBrakeCtrl.model_offset()},
	    {rsSBHiss, ggLocalBrake.model_offset()},
	    {rsSBHiss, ggBrakeCtrl.model_offset()}, // NOTE: fallback if the local brake model can't be located
	    {rsSBHissU, ggLocalBrake.model_offset()},
	    {rsSBHissU, ggBrakeCtrl.model_offset()}, // NOTE: fallback if the local brake model can't be located
	    {rsFadeSound, caboffset},
	    {rsRunningNoise, caboffset},
	    {rsResonanceNoise, caboffset},
	    {rsWindSound, caboffset},
	    {rsHuntingNoise, caboffset},
	    {dsbHasler, caboffset},
	    {dsbBuzzer, btLampkaCzuwaka.model_offset()},
	    {dsbBuzzerShp, btLampkaCzuwaka.model_offset()},
	    {dsbSlipAlarm, caboffset},
	    {etcsInfoSound, caboffset},
	    {etcsOverspeedSound, caboffset},
	    {etcsWarningSound, caboffset},
	    {etcsClickSound, caboffset},
	    {m_distancecounterclear, btLampkaCzuwaka.model_offset()},
	    {m_rainsound, caboffset},
	    {m_radiostop, m_radiosound.offset()},
	};
	for (auto const &[soundsource, soundoffset] : soundlocations)
	{
		if (soundsource.get() && soundsource.get()->offset() == nullvector)
		{
			soundsource.get()->offset(soundoffset);
		}
	}
	// second pass, in case some items received no positioning due to missing submodels etc
	for (auto const &[soundsource, soundoffset] : soundlocations)
	{
		if (soundsource.get() && soundsource.get()->offset() == nullvector)
		{
			soundsource.get()->offset(caboffset);
		}
	}
}

glm::dvec3 TTrain::MirrorPosition(bool lewe)
{ // zwraca współrzędne widoku kamery z lusterka
	auto const shiftdirection{(lewe ? -1 : 1) * (iCabn == 2 ? 1 : -1)};

	return DynamicObject->mMatrix *
	       glm::dvec4(occupied->Dim.W * (0.5 * shiftdirection) + 0.2 * shiftdirection, 1.5 + Cabine[iCabn].CabPos1.y, std::lerp(Cabine[iCabn].CabPos1.z, Cabine[iCabn].CabPos2.z, 0.5), 1.0);
};

// clears state of all cabin controls
void TTrain::clear_cab_controls()
{
	// indicators exposed to custom control devices
	btLampkaSHP.Clear(0);
	btLampkaCzuwaka.Clear(1);
	btLampkaOpory.Clear(2);
	btLampkaWylSzybki.Clear(3);
	btLampkaNadmSil.Clear(4);
	btLampkaStyczn.Clear(5);
	btLampkaPoslizg.Clear(6);
	btLampkaNadmPrzetw.Clear(controlled->TrainType() == train_type::emu ? -1 : 7); // EN57 nie ma tej lampki
	btLampkaPrzetwOff.Clear(controlled->TrainType() == train_type::emu ? 7 : -1); // za to ma tę
	btLampkaNadmSpr.Clear(8);
	btLampkaNadmWent.Clear(9);
	btLampkaWysRozr.Clear(controlled->TrainType() == train_type::et22 ? -1 : 10); // ET22 nie ma tej lampki
	btLampkaOgrzewanieSkladu.Clear(11);
	// overheat indicator lamps
	btLampkaOilOverheat.Clear(-1);
	btLampkaLoadOff.Clear(-1);
	btLampkaWaterOverheat.Clear(-1);
	btLampkaWaterAuxOverheat.Clear(-1);
	btLampkaEngineOverheat.Clear(-1);
	btHaslerBrakes.Clear(12); // ciśnienie w cylindrach do odbijania na haslerze
	btHaslerCurrent.Clear(13); // prąd na silnikach do odbijania na haslerze
	// Numer 14 jest używany dla buczka SHP w update_sounds()
	// Jeśli ustawiamy nową wartość dla PoKeys wolna jest 15

	// other cab controls
	// GE#626: arrange in more readable manner, and eventually refactor
	ggJointCtrl.Clear();
	ggMainCtrl.Clear();
	ggMainCtrlAct.Clear();
	ggScndCtrl.Clear();
	ggScndCtrlButton.Clear();
	ggScndCtrlOffButton.Clear();
	ggDistanceCounterButton.Clear();
	ggDirKey.Clear();
	ggDirForwardButton.Clear();
	ggDirNeutralButton.Clear();
	ggDirBackwardButton.Clear();
	ggBrakeCtrl.Clear();
	ggLocalBrake.Clear();
	ggAlarmChain.Clear();
	ggBrakeProfileCtrl.Clear();
	ggBrakeProfileG.Clear();
	ggBrakeProfileR.Clear();
	ggBrakeOperationModeCtrl.Clear();
	ggWiperSw.Clear();
	std::ranges::for_each(wiperSwitchGauges, [](TGauge &gauge) { gauge.Clear(); });
	std::ranges::for_each(wiperCutOffGauges, [](TGauge &gauge) { gauge.Clear(); });
	std::ranges::for_each(wiperDriveGauges, [](TGauge &gauge) { gauge.Clear(); });
	ggMaxCurrentCtrl.Clear();
	ggEmergencyMotorsSwitch.Clear();
	ggEmergencyExcitationSwitch.Clear();
	ggCoolingAutoSwitch.Clear();
	ggWaterShuttersSwitch.Clear();
	ggOilShuttersSwitch.Clear();
	ggRadiatorFanSwitch.Clear();
	ggAutoRelayButton.Clear();
	ggMainOffButton.Clear();
	ggMainOnButton.Clear();
	for (auto &remotelinebreaker : m_remotelinebreakers)
	{
		remotelinebreaker.main_switch.Clear();
		remotelinebreaker.on_button.Clear();
		remotelinebreaker.off_button.Clear();
		remotelinebreaker.held_without_switch = false;
	}
	ggSecurityResetButton.Clear();
	ggSHPResetButton.Clear();
	ggReleaserButton.Clear();
	ggSpringBrakeOnButton.Clear();
	ggSpringBrakeOffButton.Clear();
	ggUniveralBrakeButton1.Clear();
	ggUniveralBrakeButton2.Clear();
	ggUniveralBrakeButton3.Clear();
	ggEPFuseButton.Clear();
	ggSandButton.Clear();
	ggAutoSandButton.Clear();
	ggAntiSlipButton.Clear();
	ggHornButton.Clear();
	ggHornLowButton.Clear();
	ggHornHighButton.Clear();
	ggWhistleButton.Clear();
	ggHelperButton.Clear();
	ggNextCurrentButton.Clear();
	ggSpeedControlIncreaseButton.Clear();
	ggSpeedControlDecreaseButton.Clear();
	ggSpeedControlPowerIncreaseButton.Clear();
	ggSpeedControlPowerDecreaseButton.Clear();
	for (auto &speedctrlbutton : ggSpeedCtrlButtons)
	{
		speedctrlbutton.Clear();
	}
	for (auto &universal : ggUniversals)
	{
		universal.Clear();
	}
	for (auto &item : ggInverterEnableButtons)
	{
		item.Clear();
	}
	for (auto &item : ggInverterDisableButtons)
	{
		item.Clear();
	}
	for (auto &item : ggInverterToggleButtons)
	{
		item.Clear();
	}
	for (auto &relayresetbutton : ggRelayResetButtons)
	{
		relayresetbutton.Clear();
	}
	ggInstrumentLightButton.Clear();
	ggDashboardLightButton.Clear();
	ggTimetableLightButton.Clear();
	// hunter-091012
	ggCabLightDimButton.Clear();
	ggCompartmentLightsButton.Clear();
	ggCompartmentLightsOnButton.Clear();
	ggCompartmentLightsOffButton.Clear();
	ggBatteryButton.Clear();
	ggBatteryOnButton.Clear();
	ggBatteryOffButton.Clear();
	ggCabActivationButton.Clear();
	//-------
	ggFuseButton.Clear();
	ggConverterFuseButton.Clear();
	ggStLinOffButton.Clear();
	ggRadioChannelSelector.Clear();
	ggRadioChannelPrevious.Clear();
	ggRadioChannelNext.Clear();
	ggRadioStop.Clear();
	ggRadioTest.Clear();
	ggRadioCall1.Clear();
	ggRadioCall3.Clear();
	ggRadioVolumeSelector.Clear();
	ggRadioVolumePrevious.Clear();
	ggRadioVolumeNext.Clear();
	ggRadioOnButton.Clear();
	ggRadioOffButton.Clear();
	ggRadioFuseOnButton.Clear();
	ggRadioFuseOffButton.Clear();
	ggDoorLeftPermitButton.Clear();
	ggDoorRightPermitButton.Clear();
	ggDoorPermitPresetButton.Clear();
	ggDoorLeftButton.Clear();
	ggDoorRightButton.Clear();
	ggDoorLeftOnButton.Clear();
	ggDoorRightOnButton.Clear();
	ggDoorLeftOffButton.Clear();
	ggDoorRightOffButton.Clear();
	ggDoorAllOnButton.Clear();
	ggDoorAllOffButton.Clear();
	ggTrainHeatingButton.Clear();
	ggSignallingButton.Clear();
	ggDoorSignallingButton.Clear();
	ggDoorStepButton.Clear();
	ggDepartureSignalButton.Clear();
	ggCompressorButton.Clear();
	ggCompressorLocalButton.Clear();
	ggConverterButton.Clear();
	ggConverterOffButton.Clear();
	ggConverterLocalButton.Clear();
	ggMainButton.Clear();
	ggPantAllDownButton.Clear();
	ggPantSelectedButton.Clear();
	ggPantSelectedDownButton.Clear();
	ggPantValvesButton.Clear();
	ggPantCompressorButton.Clear();
	ggPantCompressorValve.Clear();

	ggPantValvesOff.Clear();
	ggPantValvesUpdate.Clear();

	ggI1B.Clear();
	ggI2B.Clear();
	ggI3B.Clear();
	ggItotalB.Clear();
	ggOilPressB.Clear();
	ggWater1TempB.Clear();

	ggClockSInd.Clear();
	ggClockMInd.Clear();
	ggClockHInd.Clear();
	ggEngineVoltage.Clear();
	ggLVoltage.Clear();
	ggMainGearStatus.Clear();
	ggIgnitionKey.Clear();

	ggWaterPumpBreakerButton.Clear();
	ggWaterPumpButton.Clear();
	ggWaterHeaterBreakerButton.Clear();
	ggWaterHeaterButton.Clear();
	ggWaterCircuitsLinkButton.Clear();
	ggFuelPumpButton.Clear();
	ggOilPumpButton.Clear();
	ggOilFuelPumpButton.Clear();
	ggTractionModeSwitch.Clear();
	ggGensetButton.Clear();
	ggGensetOnButton.Clear();
	ggGensetOffButton.Clear();
	ggMotorBlowersFrontButton.Clear();
	ggMotorBlowersRearButton.Clear();
	ggMotorBlowersAllOffButton.Clear();

	btLampkaPrzetw.Clear();
	btLampkaPrzetwB.Clear();
	btLampkaPrzetwBOff.Clear();
	btLampkaPrzetwAOff.Clear();
	btLampkaPrzekRozn.Clear();
	btLampkaPrzekRoznPom.Clear();
	btLampkaUkrotnienie.Clear();
	btLampkaHamPosp.Clear();
	btLampkaWylSzybkiOff.Clear();
	btLampkaWylSzybkiB.Clear();
	btLampkaWylSzybkiBOff.Clear();
	btLampkaMainBreakerReady.Clear();
	btLampkaMainBreakerBlinkingIfReady.Clear();
	btLampkaBezoporowa.Clear();
	btLampkaBezoporowaB.Clear();
	btLampkaMaxSila.Clear();
	btLampkaPrzekrMaxSila.Clear();
	btLampkaRadio.Clear();
	btLampkaRadioMessage.Clear();
	btLampkaRadioStop.Clear();
	btLampkaHamulecReczny.Clear();
	btLampkaBlokadaDrzwi.Clear();
	btLampkaDoorLockOff.Clear();
	for (auto &universal : btUniversals)
	{
		universal.Clear();
	}
	btInstrumentLight.Clear();
	btDashboardLight.Clear();
	btTimetableLight.Clear();
	btLampkaWentZaluzje.Clear();
	btLampkaDoorLeft.Clear();
	btLampkaDoorRight.Clear();
	btLampkaDepartureSignal.Clear();
	btLampkaRezerwa.Clear();
	btLampkaBoczniki.Clear();
	btLampkaBocznik1.Clear();
	btLampkaBocznik2.Clear();
	btLampkaBocznik3.Clear();
	btLampkaBocznik4.Clear();
	btLampkaGear1.Clear();
	btLampkaGear2.Clear();
	btLampkaHydroLockup.Clear();
	btLampkaHamienie.Clear();
	btLampkaBrakingOff.Clear();
	btLampkaED.Clear();
	btLampkaBrakeProfileG.Clear();
	btLampkaBrakeProfileP.Clear();
	btLampkaBrakeProfileR.Clear();
	btLampkaSpringBrakeActive.Clear();
	btLampkaSpringBrakeInactive.Clear();
	btLampkaSprezarka.Clear();
	btLampkaSprezarkaB.Clear();
	btLampkaSprezarkaOff.Clear();
	btLampkaSprezarkaBOff.Clear();
	btLampkaFuelPumpOff.Clear();
	btLampkaOilPump.Clear();
	btLampkaGenset.Clear();
	btLampkaGensetStart.Clear();
	btLampkaGensetB.Clear();
	btLampkaGensetFuel.Clear();
	btLampkaTractionGenset.Clear();
	btLampkaTractionCatenary.Clear();
	btLampkaNapNastHam.Clear();
	btLampkaOporyB.Clear();
	btLampkaStycznB.Clear();
	btLampkaHamowanie1zes.Clear();
	btLampkaHamowanie2zes.Clear();
	btLampkaNadmPrzetwB.Clear();
	btLampkaHVoltageB.Clear();
	btLampkaForward.Clear();
	btLampkaBackward.Clear();
	btLampkaNeutral.Clear();
	// light indicators
	btLampkaUpperLight.Clear();
	btLampkaLeftLight.Clear();
	btLampkaRightLight.Clear();
	btLampkaLeftEndLight.Clear();
	btLampkaRightEndLight.Clear();
	btLampkaRearUpperLight.Clear();
	btLampkaRearLeftLight.Clear();
	btLampkaRearRightLight.Clear();
	btLampkaRearLeftEndLight.Clear();
	btLampkaRearRightEndLight.Clear();
	// others
	btLampkaMalfunction.Clear();
	btLampkaMalfunctionB.Clear();
	btLampkaMotorBlowers.Clear();
	btLampkaCoolingFans.Clear();
	btLampkaLouvresClosed.Clear();
	btLampkaTempomat.Clear();
	btLampkaDistanceCounter.Clear();

	ggLeftLightButton.Clear();
	ggRightLightButton.Clear();
	ggUpperLightButton.Clear();
	ggDimHeadlightsButton.Clear();
	ggModernLightDimSw.Clear();
	ggLeftEndLightButton.Clear();
	ggRightEndLightButton.Clear();
	ggLightsButton.Clear();
	ggCompressorListButton.Clear();
	// hunter-230112
	ggRearLeftLightButton.Clear();
	ggRearRightLightButton.Clear();
	ggRearUpperLightButton.Clear();
	ggRearLeftEndLightButton.Clear();
	ggRearRightEndLightButton.Clear();
}

cab_state TTrain::CabState() const
{
	cab_state state;
	static_assert(std::tuple_size_v<decltype(state.lights)> == std::tuple_size_v<decltype(Cabine)>);
	std::ranges::transform(Cabine, state.blinds.begin(), &TCab::blindPositions);
	std::ranges::transform(Cabine, state.lights.begin(), [](TCab const &Cab) { return cab_state::light{Cab.bLight, Cab.bLightDim}; });
	state.instruments = InstrumentLightActive;
	state.desk = DashboardLightActive;
	state.timetable = TimetableLightActive;
	state.radio_volume = m_radiovolume;
	state.fm_power = m_fmradiopower;
	state.fm_volume = m_fmradiovolume;
	if (m_fmradiotuned)
		state.fm_dial = m_fmradiodial;
	if (m_distancecounter >= 0.f)
		state.measured_distance = m_distancecounter;
	if (trainLengthMeasureTimer >= 0.f)
		state.measurement_press = trainLengthMeasureTimer;
	return state;
}

void TTrain::CabState(cab_state const &State)
{
	for (std::size_t cab{0}; cab < Cabine.size(); ++cab)
	{
		Cabine[cab].bLight = State.lights[cab].on;
		Cabine[cab].bLightDim = State.lights[cab].dimmed;
		// the .mmd may have got more blinds since
		Cabine[cab].blindPositions = State.blinds[cab];
		Cabine[cab].blindPositions.resize(std::max(State.blinds[cab].size(), Cabine[cab].blinds.size()));
	}
	InstrumentLightActive = State.instruments;
	DashboardLightActive = State.desk;
	TimetableLightActive = State.timetable;
	m_radiovolume = State.radio_volume;
	m_fmradiopower = State.fm_power;
	m_fmradiovolume = State.fm_volume;
	if (State.fm_dial.has_value())
	{
		m_fmradiodial = *State.fm_dial;
		m_fmradiotuned = true;
	}
	updateBlinds(0.0);
	m_distancecounter = State.measured_distance.value_or(-1.f);
	trainLengthMeasureTimer = State.measurement_press.value_or(-1.f);
	// the switch of the lamp of the cab and the knobs of the receiver follow their states by themselves
	ggCabLightDimButton.PutValue(Cabine[iCabn].bLightDim ? 1.f : 0.f);
	ggInstrumentLightButton.PutValue(InstrumentLightActive ? 1.f : 0.f);
	ggDashboardLightButton.PutValue(DashboardLightActive ? 1.f : 0.f);
	ggTimetableLightButton.PutValue(TimetableLightActive ? 1.f : 0.f);
	ggRadioVolumeSelector.PutValue(m_radiovolume);
}

// NOTE: we can get rid of this function once we have per-cab persistent state
void TTrain::set_cab_controls(int const Cab)
{
	setLineBreakerControls();

	if (ggModernLightDimSw.SubModel != nullptr)
	{
		occupied->SetDimmerPosition(occupied->modernDimmerDefaultPosition);
		ggModernLightDimSw.PutValue(static_cast<float>(occupied->modernDimmerDefaultPosition));
	}

	setPantographControls();
	setDriveControls();
	setLightControls(Cab);
	setDoorControls();
	setHeatingAndBrakeControls();
	setWiperControls();

	if (ggBrakeOperationModeCtrl.SubModel != nullptr)
	{
		ggBrakeOperationModeCtrl.PutValue(occupied->brakes.operatingMode > 0 ? static_cast<float>(std::log2(occupied->brakes.operatingMode)) : 0);
	}
	// alarm chain
	ggAlarmChain.PutValue(onOffPosition(occupied->brakes.alarmChain));
	// brake signalling
	ggSignallingButton.PutValue(onOffPosition(controlled->Signalling()));
	// multiple-unit current indicator source
	ggNextCurrentButton.PutValue(onOffPosition(ShowNextCurrent));
	setPumpControls();
	setMotorFanControls();
	// second controller
	if (ggScndCtrl.is_push())
	{
		ggScndCtrl.PutValue(ggScndCtrl.is_toggle() ? 0.5f : // pushtoggle is two-way control with neutral position in the middle
		                                             0.f); // push is on/off control, active while held down, due to legacy use
	}
	// tempomat
	if (false == ggScndCtrlButton.is_push())
	{
		ggScndCtrlButton.PutValue(onOffPosition(controlled->IsSpeedCtrlEngaged()));
	}
	// sandbox
	if (ggAutoSandButton.type() != TGaugeType::push)
	{
		ggAutoSandButton.PutValue(onOffPosition(occupied->SandDoseAutoAllow));
	}
	// radio
	ggRadioVolumeSelector.PutValue(m_radiovolume);

	setInverterControls();

	// we reset all indicators, as they're set during the update pass
	// GE#626: when cleaning up break setting indicator state into a separate function, so we can reuse it
}

void TTrain::setLineBreakerControls()
{
	// switches
	// battery
	ggBatteryButton.PutValue(switch_position(ggBatteryButton, occupied->lowVoltage.Is24vAvailable()));
	// activation
	ggCabActivationButton.PutValue(switch_position(ggCabActivationButton, occupied->IsCabMaster()));
	// line breaker
	if (ggMainButton.SubModel != nullptr)
	{ // instead of single main button there can be on/off pair
		ggMainButton.PutValue(switch_position(ggMainButton, m_linebreakerstate != linebreaker::state::open));
	}
	// line breakers of the other vehicles in multiple
	for (std::size_t index = 0; index < m_remotelinebreakers.size(); ++index)
	{
		auto &mainswitch{m_remotelinebreakers[index].main_switch};
		if (mainswitch.SubModel == nullptr)
		{
			continue;
		}
		if (mainswitch.type() == TGaugeType::push)
		{
			mainswitch.PutValue(0.5f);
			continue;
		}
		auto const *engine{remote_engine(index)};
		mainswitch.PutValue(onOffPosition(engine != nullptr && engine_start::remote_switch::is_running(*engine)));
	}
}

// the controls of the pantographs and of their compressor, with these of the motor connectors and the radio channel
void TTrain::setPantographControls()
{
	// Init separate buttons
	if (ggPantValvesUpdate.SubModel != nullptr)
	{
		ggPantValvesUpdate.PutValue(0.f);
	}
	if (ggPantValvesOff.SubModel != nullptr)
	{
		ggPantValvesOff.PutValue(0.f);
	}

	// motor connectors
	ggStLinOffButton.PutValue(onOffPosition(controlled->lineContactors.IsForcedOpen()));
	// radio
	ggRadioChannelSelector.PutValue(static_cast<float>((Dynamic()->Mechanik ? Dynamic()->Mechanik->RadioChannel() : 1) - 1));
	// pantographs
	// front/end pantograph selection is relative to occupied cab
	if (ggPantSelectedButton.type() == TGaugeType::toggle)
	{
		ggPantSelectedButton.PutValue(onOffPosition(pantographUnit->pantographAir.valve.is_enabled));
	}
	else
	{
		if (false == m_controlmapper.contains("pantselectedoff_sw:"))
		{
			// single impulse switch arrangement, with neutral position mid-way
			ggPantSelectedButton.PutValue(0.5f);
		}
	}
	if (ggPantSelectedDownButton.type() == TGaugeType::toggle)
	{
		ggPantSelectedDownButton.PutValue(onOffPosition(pantographUnit->pantographAir.valve.is_disabled));
	}

	ggPantValvesButton.PutValue(0.5f);

	// auxiliary compressor
	ggPantCompressorValve.PutValue(controlled->pantographAir.IsConnectedToMainReservoir() ? 0.f : // default setting is pantographs connected with primary tank
	                                                           1.f);
	ggPantCompressorButton.PutValue(onOffPosition(pantographUnit->pantographAir.IsCompressorRunning()));
}

// the controls of the converter, the compressor, the motor relays and the cooling
void TTrain::setDriveControls()
{
	// converter
	if (occupied->converter.config.switchType != "impulse")
	{
		ggConverterButton.PutValue(onOffPosition(occupied->converter.IsAllowed()));
	}
	ggConverterLocalButton.PutValue(onOffPosition(occupied->converter.LocalSwitchOn()));
	// compressor
	// in a multiple unit it can be in any of the vehicles, the one occupied and the powered one may have none
	auto const compressorenabled{occupied->air.compressor.IsAllowed() || (DynamicObject->Mechanik != nullptr && DynamicObject->Mechanik->ConsistCompressorExplicitlyEnabled())};
	ggCompressorButton.PutValue(onOffPosition(compressorenabled));
	ggCompressorLocalButton.PutValue(onOffPosition(occupied->air.compressor.LocalSwitchOn()));
	ggCompressorListButton.PutValue(static_cast<float>(occupied->air.compressor.ListPosition() - 1));
	// motor overload relay threshold / shunt mode
	ggMaxCurrentCtrl.PutValue(onOffPosition(controlled->CurrentSwitchOn()));
	ggEmergencyMotorsSwitch.PutValue(onOffPosition(controlled->EmergencyMotors()));
	ggEmergencyExcitationSwitch.PutValue(onOffPosition(controlled->EmergencyExcitation()));
	ggCoolingAutoSwitch.PutValue(onOffPosition(controlled->CoolingControl().automatic));
	ggWaterShuttersSwitch.PutValue(onOffPosition(controlled->CoolingControl().waterShutters));
	ggOilShuttersSwitch.PutValue(onOffPosition(controlled->CoolingControl().oilShutters));
	ggRadiatorFanSwitch.PutValue(onOffPosition(controlled->CoolingControl().fan));
	// automatic relays (AutoRelay)
	ggAutoRelayButton.PutValue(onOffPosition(occupied->AutoRelayFlag()));
}

void TTrain::setLightControls(int const Cab)
{
	// lights
	ggLightsButton.PutValue(static_cast<float>(occupied->LightsPos() - 1));

	auto const vehicleend{cab_to_end(Cab)};

	if ((occupied->LitLights()[vehicleend] & light::headlight_left) != 0)
	{
		ggLeftLightButton.PutValue(1.f);
	}
	if ((occupied->LitLights()[vehicleend] & light::headlight_right) != 0)
	{
		ggRightLightButton.PutValue(1.f);
	}
	if ((occupied->LitLights()[vehicleend] & light::headlight_upper) != 0)
	{
		ggUpperLightButton.PutValue(1.f);
	}
	if ((occupied->LitLights()[vehicleend] & light::redmarker_left) != 0)
	{
		if (ggLeftEndLightButton.SubModel != nullptr)
		{
			ggLeftEndLightButton.PutValue(1.f);
		}
		else
		{
			ggLeftLightButton.PutValue(-1.f);
		}
	}
	if ((occupied->LitLights()[vehicleend] & light::redmarker_right) != 0)
	{
		if (ggRightEndLightButton.SubModel != nullptr)
		{
			ggRightEndLightButton.PutValue(1.f);
		}
		else
		{
			ggRightLightButton.PutValue(-1.f);
		}
	}
	if (1 == DynamicObject->physics->DimmerPosition())
	{
		ggDimHeadlightsButton.PutValue(static_cast<float>(DynamicObject->physics->DimmerPosition()));
	}
	// cab lights
	if (true == Cabine[Cab].bLightDim)
	{
		ggCabLightDimButton.PutValue(1.f);
	}
	// compartment lights
	ggCompartmentLightsButton.PutValue(switch_position(ggCompartmentLightsButton, occupied->CompartmentLights.is_enabled));
	// instrument lights
	ggInstrumentLightButton.PutValue(onOffPosition(InstrumentLightActive));
	ggDashboardLightButton.PutValue(onOffPosition(DashboardLightActive));
	ggTimetableLightButton.PutValue(onOffPosition(TimetableLightActive));
}

void TTrain::setDoorControls()
{
	// doors permits
	using enum VehicleSide;
	auto const &leftdoor{occupied->Doors.instances[cab_to_end() == VehicleEnd::front ? left : right]};
	auto const &rightdoor{occupied->Doors.instances[cab_to_end() == VehicleEnd::front ? right : left]};
	if (false == ggDoorLeftPermitButton.is_push())
	{
		ggDoorLeftPermitButton.PutValue(onOffPosition(leftdoor.open_permit));
	}
	if (false == ggDoorRightPermitButton.is_push())
	{
		ggDoorRightPermitButton.PutValue(onOffPosition(rightdoor.open_permit));
	}
	ggDoorPermitPresetButton.PutValue(static_cast<float>(occupied->Doors.permit_preset));
	// door controls
	ggDoorLeftButton.PutValue(leftdoor.is_closed ? 0.f : 1.f);
	ggDoorRightButton.PutValue(rightdoor.is_closed ? 0.f : 1.f);
	// door lock
	ggDoorSignallingButton.PutValue(onOffPosition(occupied->Doors.lock_enabled));
	// door step
	if (false == ggDoorStepButton.is_push())
	{
		ggDoorStepButton.PutValue(onOffPosition(occupied->Doors.step_enabled));
	}
}

void TTrain::setHeatingAndBrakeControls()
{
	// heating
	if (false == ggTrainHeatingButton.is_push() && false == occupied->trainHeating.config.switchImpulse)
	{
		ggTrainHeatingButton.PutValue(onOffPosition(heating_switch::shown_on(controlled->trainHeating)));
	}
	// brake acting time
	if (ggBrakeProfileCtrl.SubModel != nullptr)
	{
		ggBrakeProfileCtrl.PutValue((occupied->brakes.delaySetting & bdelay_R) != 0 ? 2.f : static_cast<float>(occupied->brakes.delaySetting - 1));
	}
	if (ggBrakeProfileG.SubModel != nullptr)
	{
		ggBrakeProfileG.PutValue(onOffPosition(occupied->brakes.delaySetting == bdelay_G));
	}
	if (ggBrakeProfileR.SubModel != nullptr)
	{
		ggBrakeProfileR.PutValue(onOffPosition((occupied->brakes.delaySetting & bdelay_R) != 0));
	}
}

void TTrain::setWiperControls()
{
	if (ggWiperSw.SubModel != nullptr)
	{
		ggWiperSw.PutValue(static_cast<float>(occupied->wipers.SelectorPosition()));
	}
	for (auto wiper{0}; wiper < physics::Wipers::controlCount; ++wiper)
	{
		wiperSwitchGauges[wiper].PutValue(static_cast<float>(occupied->wipers.SelectorPosition(wiper)));
		wiperCutOffGauges[wiper].PutValue(onOffPosition(occupied->wipers.IsCutOff(wiper)));
	}
	for (auto wiper{0}; wiper < physics::Wipers::controlCount; ++wiper)
	{
		wiperReducerGauges[wiper].PutValue(static_cast<float>(occupied->wipers.ReducerSetting(wiper)));
	}
}

// the controls of the pumps and the water heater, the traction selector and the genset
void TTrain::setPumpControls()
{
	// water pump
	ggWaterPumpBreakerButton.PutValue(onOffPosition(controlled->WaterPump.breaker));
	if (ggWaterPumpButton.type() != TGaugeType::push)
	{
		ggWaterPumpButton.PutValue(onOffPosition(controlled->WaterPump.is_enabled));
	}
	// water heater
	ggWaterHeaterBreakerButton.PutValue(onOffPosition(controlled->WaterHeater.breaker));
	ggWaterHeaterButton.PutValue(onOffPosition(controlled->WaterHeater.is_enabled));
	ggWaterCircuitsLinkButton.PutValue(onOffPosition(controlled->WaterCircuitsLink()));
	// fuel pump
	if (ggFuelPumpButton.type() != TGaugeType::push)
	{
		ggFuelPumpButton.PutValue(onOffPosition(controlled->FuelPump.is_enabled));
	}
	// oil pump
	if (ggOilPumpButton.type() != TGaugeType::push)
	{
		ggOilPumpButton.PutValue(onOffPosition(controlled->OilPump.is_enabled));
	}
	// joint oil and fuel pump
	if (ggOilFuelPumpButton.type() != TGaugeType::push)
	{
		ggOilFuelPumpButton.PutValue(onOffPosition(controlled->OilFuelPumpsEnabled()));
	}
	// traction selector and genset of a dual-mode vehicle
	ggTractionModeSwitch.PutValue(onOffPosition(controlled->GensetSelected()));
	if (ggGensetButton.type() != TGaugeType::push)
	{
		ggGensetButton.PutValue(onOffPosition(controlled->Genset.is_enabled));
	}
}

void TTrain::setMotorFanControls()
{
	using enum TGaugeType;
	using enum VehicleEnd;
	// traction motor fans
	if (ggMotorBlowersFrontButton.type() != push)
	{
		ggMotorBlowersFrontButton.PutValue(onOffPosition(controlled->MotorBlowers[front].is_enabled));
	}
	if (ggMotorBlowersRearButton.type() != push)
	{
		ggMotorBlowersRearButton.PutValue(onOffPosition(controlled->MotorBlowers[rear].is_enabled));
	}
	if (ggMotorBlowersAllOffButton.type() != push)
	{
		ggMotorBlowersAllOffButton.PutValue(onOffPosition(controlled->MotorBlowers[front].is_disabled || controlled->MotorBlowers[rear].is_disabled));
	}
}

void TTrain::setInverterControls()
{
	// finding each inverter - not so optimal, but action ins performed only during changing cabin
	bool const kier = DynamicObject->DirectionGet() * occupied->CabOccupied() > 0;
	auto const flag{CouplingSet::FromBits(DynamicObject->physics->inductionMotor.inverterControlCouplings)};
	int itemindex = 0;
	for (auto &toggle : ggInverterToggleButtons) // for each button
	{
		setInverterToggle(toggle, DynamicObject->GetFirstDynamic(occupied->CabOccupied() < 0 ? VehicleEnd::rear : VehicleEnd::front, flag), itemindex, flag, kier);
		++itemindex;
	}
}

// initializes a button matching provided label. returns: true if the label was found, false otherwise
// GE#626: refactor the cabin controls into some sensible structure
bool TTrain::initialize_button(cParser &Parser, std::string const &Label, int const Cabindex)
{

	std::unordered_map<std::string, TButton &, transparent_string_hash, std::equal_to<>> const lights = {
	    {"i-maxft:", btLampkaMaxSila},
	    {"i-maxftt:", btLampkaPrzekrMaxSila},
	    {"i-radio:", btLampkaRadio},
	    {"i-radiomessage:", btLampkaRadioMessage},
	    {"i-radiostop:", btLampkaRadioStop},
	    {"i-manual_brake:", btLampkaHamulecReczny},
	    {"i-door_blocked:", btLampkaBlokadaDrzwi},
	    {"i-door_blockedoff:", btLampkaDoorLockOff},
	    {"i-slippery:", btLampkaPoslizg},
	    {"i-contactors:", btLampkaStyczn},
	    {"i-conv_ovld:", btLampkaNadmPrzetw},
	    {"i-converter:", btLampkaPrzetw},
	    {"i-converteroff:", btLampkaPrzetwOff},
	    {"i-converteraoff:", btLampkaPrzetwAOff},
	    {"i-converterb:", btLampkaPrzetwB},
	    {"i-converterboff:", btLampkaPrzetwBOff},
	    {"i-diff_relay:", btLampkaPrzekRozn},
	    {"i-diff_relay2:", btLampkaPrzekRoznPom},
	    {"i-motor_ovld:", btLampkaNadmSil},
	    {"i-train_controll:", btLampkaUkrotnienie},
	    {"i-brake_delay_r:", btLampkaHamPosp},
	    {"i-mainbreaker:", btLampkaWylSzybki},
	    {"i-mainbreakerb:", btLampkaWylSzybkiB},
	    {"i-mainbreakeroff:", btLampkaWylSzybkiOff},
	    {"i-mainbreakerboff:", btLampkaWylSzybkiBOff},
	    {"i-mainbreakerready:", btLampkaMainBreakerReady},
	    {"i-mainbreakerblinking:", btLampkaMainBreakerBlinkingIfReady},
	    {"i-vent_ovld:", btLampkaNadmWent},
	    {"i-comp_ovld:", btLampkaNadmSpr},
	    // overheat indicator lamps
	    {"i-oil_overheat:", btLampkaOilOverheat},
	    {"i-loadoff:", btLampkaLoadOff},
	    {"i-water_overheat:", btLampkaWaterOverheat},
	    {"i-wateraux_overheat:", btLampkaWaterAuxOverheat},
	    {"i-engine_overheat:", btLampkaEngineOverheat},
	    {"i-resistors:", btLampkaOpory},
	    {"i-no_resistors:", btLampkaBezoporowa},
	    {"i-no_resistors_b:", btLampkaBezoporowaB},
	    {"i-highcurrent:", btLampkaWysRozr},
	    {"i-vent_trim:", btLampkaWentZaluzje},
	    {"i-motorblowers:", btLampkaMotorBlowers},
	    {"i-coolingfans:", btLampkaCoolingFans},
	    {"i-louvresclosed:", btLampkaLouvresClosed},
	    {"i-tempomat:", btLampkaTempomat},
	    {"i-distancecounter:", btLampkaDistanceCounter},
	    {"i-trainheating:", btLampkaOgrzewanieSkladu},
	    {"i-security_aware:", btLampkaCzuwaka},
	    {"i-security_cabsignal:", btLampkaSHP},
	    {"i-security_aware_cabsignal:", btLampkaCzuwakaSHP},
	    {"i-door_left:", btLampkaDoorLeft},
	    {"i-door_right:", btLampkaDoorRight},
	    {"i-departure_signal:", btLampkaDepartureSignal},
	    {"i-reserve:", btLampkaRezerwa},
	    {"i-scnd:", btLampkaBoczniki},
	    {"i-scnd1:", btLampkaBocznik1},
	    {"i-scnd2:", btLampkaBocznik2},
	    {"i-scnd3:", btLampkaBocznik3},
	    {"i-scnd4:", btLampkaBocznik4},
	    {"i-gear1:", btLampkaGear1},
	    {"i-gear2:", btLampkaGear2},
	    {"i-hydrolockup:", btLampkaHydroLockup},
	    {"i-braking:", btLampkaHamienie},
	    {"i-brakingoff:", btLampkaBrakingOff},
	    {"i-dynamicbrake:", btLampkaED},
	    {"i-brakeprofileg:", btLampkaBrakeProfileG},
	    {"i-brakeprofilep:", btLampkaBrakeProfileP},
	    {"i-brakeprofiler:", btLampkaBrakeProfileR},
	    {"i-springbrakeactive:", btLampkaSpringBrakeActive},
	    {"i-springbrakeinactive:", btLampkaSpringBrakeInactive},
	    {"i-braking-ezt:", btLampkaHamowanie1zes},
	    {"i-braking-ezt2:", btLampkaHamowanie2zes},
	    {"i-compressor:", btLampkaSprezarka},
	    {"i-compressorb:", btLampkaSprezarkaB},
	    {"i-compressoroff:", btLampkaSprezarkaOff},
	    {"i-compressorboff:", btLampkaSprezarkaBOff},
	    {"i-fuelpumpoff:", btLampkaFuelPumpOff},
	    {"i-oilpump:", btLampkaOilPump},
	    {"i-genset:", btLampkaGenset},
	    {"i-gensetstart:", btLampkaGensetStart},
	    {"i-gensetb:", btLampkaGensetB},
	    {"i-gensetfuel:", btLampkaGensetFuel},
	    {"i-tractiongenset:", btLampkaTractionGenset},
	    {"i-tractioncatenary:", btLampkaTractionCatenary},
	    {"i-voltbrake:", btLampkaNapNastHam},
	    {"i-resistorsb:", btLampkaOporyB},
	    {"i-contactorsb:", btLampkaStycznB},
	    {"i-conv_ovldb:", btLampkaNadmPrzetwB},
	    {"i-hvoltageb:", btLampkaHVoltageB},
	    {"i-malfunction:", btLampkaMalfunction},
	    {"i-malfunctionb:", btLampkaMalfunctionB},
	    {"i-forward:", btLampkaForward},
	    {"i-backward:", btLampkaBackward},
	    {"i-neutral:", btLampkaNeutral},
	    {"i-upperlight:", btLampkaUpperLight},
	    {"i-leftlight:", btLampkaLeftLight},
	    {"i-rightlight:", btLampkaRightLight},
	    {"i-leftend:", btLampkaLeftEndLight},
	    {"i-rightend:", btLampkaRightEndLight},
	    {"i-rearupperlight:", btLampkaRearUpperLight},
	    {"i-rearleftlight:", btLampkaRearLeftLight},
	    {"i-rearrightlight:", btLampkaRearRightLight},
	    {"i-rearleftend:", btLampkaRearLeftEndLight},
	    {"i-rearrightend:", btLampkaRearRightEndLight},
	    {"i-dashboardlight:", btDashboardLight},
	    {"i-timetablelight:", btTimetableLight},
	    {"i-universal0:", btUniversals[0]},
	    {"i-universal1:", btUniversals[1]},
	    {"i-universal2:", btUniversals[2]},
	    {"i-universal3:", btUniversals[3]},
	    {"i-universal4:", btUniversals[4]},
	    {"i-universal5:", btUniversals[5]},
	    {"i-universal6:", btUniversals[6]},
	    {"i-universal7:", btUniversals[7]},
	    {"i-universal8:", btUniversals[8]},
	    {"i-universal9:", btUniversals[9]},
	    {"i-cabactived:", btCabActived},
	    {"i-aklvents:", btAKLVents},
	    {"i-compressorany:", btCompressors},
	    {"i-edenabled", btEDenabled},
	};
	{
		auto lookup = lights.find(Label);
		if (lookup != lights.end())
		{
			lookup->second.Load(Parser, DynamicObject);
			m_controlmapper.place(Label, lookup->second.Model());
			return true;
		}
	}
	// GE#626: move viable dedicated lights to the automatic light array
	std::unordered_map<std::string, bool const *, transparent_string_hash, std::equal_to<>> const autolights = {
	    {"i-doors:", &m_doors},
	    {"i-doorpermit_left:", &m_doorspermitleft},
	    {"i-doorpermit_right:", &m_doorspermitright},
	    {"i-doorpermit_any:", &m_doorpermits},
	    {"i-doorstep:", &occupied->Doors.step_enabled},
	    {"i-mainpipelock:", &occupied->brakes.pipeLock.locked},
	    {"i-battery:", &occupied->lowVoltage.Is24vAvailable()},
	    {"i-cablight:", &Cabine[iCabn].bLight},
	    {"i-compartmentlights:", &occupied->CompartmentLights.is_active},
	};
	{
		auto lookup = autolights.find(Label);
		if (lookup != autolights.end())
		{
			auto &button = Cabine[Cabindex].Button(-1); // pierwsza wolna lampka
			button.Load(Parser, DynamicObject);
			button.AssignBool(lookup->second);
			m_controlmapper.place(Label, button.Model());
			return true;
		}
	}
	// custom lights
	if (Label == "i-instrumentlight:")
	{
		btInstrumentLight.Load(Parser, DynamicObject);
		InstrumentLightType = 0;
	}
	else if (Label == "i-instrumentlight_m:")
	{
		btInstrumentLight.Load(Parser, DynamicObject);
		InstrumentLightType = 1;
	}
	else if (Label == "i-instrumentlight_c:")
	{
		btInstrumentLight.Load(Parser, DynamicObject);
		InstrumentLightType = 2;
	}
	else if (Label == "i-instrumentlight_a:")
	{
		btInstrumentLight.Load(Parser, DynamicObject);
		InstrumentLightType = 3;
	}
	else if (Label == "i-instrumentlight_l:")
	{
		btInstrumentLight.Load(Parser, DynamicObject);
		InstrumentLightType = 4;
	}
	else if (Label == "i-doors:")
	{
		int i = Parser.getToken<int>() - 1;
		auto &button = Cabine[Cabindex].Button(-1); // pierwsza wolna lampka
		button.Load(Parser, DynamicObject);
		button.AssignBool(bDoors[0].data() + 3 * i);
	}
	else
	{
		// failed to match the label
		return false;
	}

	return true;
}

// initializes a gauge matching provided label. returns: true if the label was found, false otherwise
// GE#626: refactor the cabin controls into some sensible structure
bool TTrain::initialize_gauge(cParser &Parser, std::string const &Label, int const Cabindex)
{
	return initializeMappedGauge(Parser, Label) ||
	       initializeStateGauge(Parser, Label) ||
	       initializeBoolGauge(Parser, Label, Cabindex) ||
	       initializeIntGauge(Parser, Label, Cabindex) ||
	       initializeFmRadioGauge(Parser, Label, Cabindex) ||
	       initializeDedicatedGauge(Parser, Label) ||
	       initializeTachometer(Parser, Label, Cabindex) ||
	       initializeFloatGauge(Parser, Label, Cabindex) ||
	       initializePressureGauge(Parser, Label, Cabindex) ||
	       initializeDoubleGauge(Parser, Label, Cabindex) ||
	       initializeSpecialGauge(Parser, Label, Cabindex);
}

// the controls and indicators of the cab with a gauge of their own, the controls mapped for the commands
bool TTrain::initializeMappedGauge(cParser &Parser, std::string const &Label)
{

	std::unordered_map<std::string, TGauge &, transparent_string_hash, std::equal_to<>> const gauges = {{"jointctrl:", ggJointCtrl},
	                                                          {"mainctrl:", ggMainCtrl},
	                                                          {"scndctrl:", ggScndCtrl},
	                                                          {"dirkey:", ggDirKey},
	                                                          {"brakectrl:", ggBrakeCtrl},
	                                                          {"localbrake:", ggLocalBrake},
	                                                          {"alarmchain:", ggAlarmChain},
	                                                          {"brakeprofile_sw:", ggBrakeProfileCtrl},
	                                                          {"brakeprofileg_sw:", ggBrakeProfileG},
	                                                          {"brakeprofiler_sw:", ggBrakeProfileR},
	                                                          {"brakeopmode_sw:", ggBrakeOperationModeCtrl},
	                                                          {"maxcurrent_sw:", ggMaxCurrentCtrl},
	                                                          {"emergencymotors_sw:", ggEmergencyMotorsSwitch},
	                                                          {"emergencyexcitation_sw:", ggEmergencyExcitationSwitch},
	                                                          {"coolingauto_sw:", ggCoolingAutoSwitch},
	                                                          {"watershutters_sw:", ggWaterShuttersSwitch},
	                                                          {"oilshutters_sw:", ggOilShuttersSwitch},
	                                                          {"radiatorfan_sw:", ggRadiatorFanSwitch},
	                                                          {"autorelay_sw:", ggAutoRelayButton},
	                                                          {"main_off_bt:", ggMainOffButton},
	                                                          {"main_on_bt:", ggMainOnButton},
	                                                          {"mainb_sw:", m_remotelinebreakers[0].main_switch},
	                                                          {"mainb_off_bt:", m_remotelinebreakers[0].off_button},
	                                                          {"mainb_on_bt:", m_remotelinebreakers[0].on_button},
	                                                          {"mainc_sw:", m_remotelinebreakers[1].main_switch},
	                                                          {"mainc_off_bt:", m_remotelinebreakers[1].off_button},
	                                                          {"mainc_on_bt:", m_remotelinebreakers[1].on_button},
	                                                          {"security_reset_bt:", ggSecurityResetButton},
	                                                          {"shp_reset_bt:", ggSHPResetButton},
	                                                          {"releaser_bt:", ggReleaserButton},
	                                                          {"springbrakeon_bt:", ggSpringBrakeOnButton},
	                                                          {"springbrakeoff_bt:", ggSpringBrakeOffButton},
	                                                          {"universalbrake1_bt:", ggUniveralBrakeButton1},
	                                                          {"universalbrake2_bt:", ggUniveralBrakeButton2},
	                                                          {"universalbrake3_bt:", ggUniveralBrakeButton3},
	                                                          {"epbrake_bt:", ggEPFuseButton},
	                                                          {"sand_bt:", ggSandButton},
	                                                          {"autosandallow_sw:", ggAutoSandButton},
	                                                          {"antislip_bt:", ggAntiSlipButton},
	                                                          {"horn_bt:", ggHornButton},
	                                                          {"hornlow_bt:", ggHornLowButton},
	                                                          {"hornhigh_bt:", ggHornHighButton},
	                                                          {"whistle_bt:", ggWhistleButton},
	                                                          {"helper_bt:", ggHelperButton},
	                                                          {"fuse_bt:", ggFuseButton},
	                                                          {"converterfuse_bt:", ggConverterFuseButton},
	                                                          {"stlinoff_bt:", ggStLinOffButton},
	                                                          {"doorpermitpreset_sw:", ggDoorPermitPresetButton},
	                                                          {"door_left_sw:", ggDoorLeftButton},
	                                                          {"door_right_sw:", ggDoorRightButton},
	                                                          {"doorlefton_sw:", ggDoorLeftOnButton},
	                                                          {"doorrighton_sw:", ggDoorRightOnButton},
	                                                          {"doorleftoff_sw:", ggDoorLeftOffButton},
	                                                          {"doorrightoff_sw:", ggDoorRightOffButton},
	                                                          {"doorallon_sw:", ggDoorAllOnButton},
	                                                          {"departure_signal_bt:", ggDepartureSignalButton},
	                                                          {"upperlight_sw:", ggUpperLightButton},
	                                                          {"leftlight_sw:", ggLeftLightButton},
	                                                          {"rightlight_sw:", ggRightLightButton},
	                                                          {"dimheadlights_sw:", ggDimHeadlightsButton},
	                                                          {"leftend_sw:", ggLeftEndLightButton},
	                                                          {"rightend_sw:", ggRightEndLightButton},
	                                                          {"lights_sw:", ggLightsButton},
	                                                          {"moderndimmer_sw:", ggModernLightDimSw},
	                                                          {"rearupperlight_sw:", ggRearUpperLightButton},
	                                                          {"rearleftlight_sw:", ggRearLeftLightButton},
	                                                          {"rearrightlight_sw:", ggRearRightLightButton},
	                                                          {"rearleftend_sw:", ggRearLeftEndLightButton},
	                                                          {"rearrightend_sw:", ggRearRightEndLightButton},
	                                                          {"compressor_sw:", ggCompressorButton},
	                                                          {"compressorlocal_sw:", ggCompressorLocalButton},
	                                                          {"compressorlist_sw:", ggCompressorListButton},
	                                                          {"converter_sw:", ggConverterButton},
	                                                          {"converterlocal_sw:", ggConverterLocalButton},
	                                                          {"converteroff_sw:", ggConverterOffButton},
	                                                          {"main_sw:", ggMainButton},
	                                                          {"waterpumpbreaker_sw:", ggWaterPumpBreakerButton},
	                                                          {"waterpump_sw:", ggWaterPumpButton},
	                                                          {"waterheaterbreaker_sw:", ggWaterHeaterBreakerButton},
	                                                          {"waterheater_sw:", ggWaterHeaterButton},
	                                                          {"water1tempb:", ggWater1TempB},
	                                                          {"watercircuitslink_sw:", ggWaterCircuitsLinkButton},
	                                                          {"fuelpump_sw:", ggFuelPumpButton},
	                                                          {"oilpump_sw:", ggOilPumpButton},
	                                                          {"oilfuelpump_sw:", ggOilFuelPumpButton},
	                                                          {"tractionmode_sw:", ggTractionModeSwitch},
	                                                          {"genset_sw:", ggGensetButton},
	                                                          {"genset_on_bt:", ggGensetOnButton},
	                                                          {"genset_off_bt:", ggGensetOffButton},
	                                                          {"oilpressb:", ggOilPressB},
	                                                          {"motorblowersfront_sw:", ggMotorBlowersFrontButton},
	                                                          {"motorblowersrear_sw:", ggMotorBlowersRearButton},
	                                                          {"motorblowersalloff_sw:", ggMotorBlowersAllOffButton},
	                                                          {"radiochannel_sw:", ggRadioChannelSelector},
	                                                          {"radiochannelprev_sw:", ggRadioChannelPrevious},
	                                                          {"radiochannelnext_sw:", ggRadioChannelNext},
	                                                          {"radiostop_sw:", ggRadioStop},
	                                                          {"radiotest_sw:", ggRadioTest},
	                                                          {"radiocall1_sw:", ggRadioCall1},
	                                                          {"radiocall3_sw:", ggRadioCall3},
	                                                          {"radiovolume_sw:", ggRadioVolumeSelector},
	                                                          {"radiovolumeprev_sw:", ggRadioVolumePrevious},
	                                                          {"radiovolumenext_sw:", ggRadioVolumeNext},
	                                                          {"radioon_sw:", ggRadioOnButton},
	                                                          {"radiooff_sw:", ggRadioOffButton},
	                                                          {"radiofuseon_sw:", ggRadioFuseOnButton},
	                                                          {"radiofuseoff_sw:", ggRadioFuseOffButton},
	                                                          {"pantalloff_sw:", ggPantAllDownButton},
	                                                          {"pantselected_sw:", ggPantSelectedButton},
	                                                          {"pantselectedoff_sw:", ggPantSelectedDownButton},
	                                                          {"pantvalves_sw:", ggPantValvesButton},
	                                                          {"pantcompressor_sw:", ggPantCompressorButton},
	                                                          {"pantcompressorvalve_sw:", ggPantCompressorValve},
	                                                          {"trainheating_sw:", ggTrainHeatingButton},
	                                                          {"signalling_sw:", ggSignallingButton},
	                                                          {"door_signalling_sw:", ggDoorSignallingButton},
	                                                          {"nextcurrent_sw:", ggNextCurrentButton},
	                                                          {"instrumentlight_sw:", ggInstrumentLightButton},
	                                                          {"dashboardlight_sw:", ggDashboardLightButton},
	                                                          {"timetablelight_sw:", ggTimetableLightButton},
	                                                          {"cablightdim_sw:", ggCabLightDimButton},
	                                                          {"compartmentlights_sw:", ggCompartmentLightsButton},
	                                                          {"compartmentlightson_sw:", ggCompartmentLightsOnButton},
	                                                          {"compartmentlightsoff_sw:", ggCompartmentLightsOffButton},
	                                                          {"battery_sw:", ggBatteryButton},
	                                                          {"batteryon_sw:", ggBatteryOnButton},
	                                                          {"batteryoff_sw:", ggBatteryOffButton},
	                                                          {"cabactivation_sw:", ggCabActivationButton},
	                                                          {"distancecounter_sw:", ggDistanceCounterButton},
	                                                          {"relayreset1_bt:", ggRelayResetButtons[0]},
	                                                          {"relayreset2_bt:", ggRelayResetButtons[1]},
	                                                          {"relayreset3_bt:", ggRelayResetButtons[2]},
	                                                          {"universal0:", ggUniversals[0]},
	                                                          {"universal1:", ggUniversals[1]},
	                                                          {"universal2:", ggUniversals[2]},
	                                                          {"universal3:", ggUniversals[3]},
	                                                          {"universal4:", ggUniversals[4]},
	                                                          {"universal5:", ggUniversals[5]},
	                                                          {"universal6:", ggUniversals[6]},
	                                                          {"universal7:", ggUniversals[7]},
	                                                          {"universal8:", ggUniversals[8]},
	                                                          {"universal9:", ggUniversals[9]},
	                                                          {"universal10:", ggUniversals[10]},
	                                                          {"universal11:", ggUniversals[11]},
	                                                          {"universal12:", ggUniversals[12]},
	                                                          {"universal13:", ggUniversals[13]},
	                                                          {"universal14:", ggUniversals[14]},
	                                                          {"universal15:", ggUniversals[15]},
	                                                          {"universal16:", ggUniversals[16]},
	                                                          {"universal17:", ggUniversals[17]},
	                                                          {"universal18:", ggUniversals[18]},
	                                                          {"universal19:", ggUniversals[19]},
	                                                          {"universal20:", ggUniversals[20]},
	                                                          {"universal21:", ggUniversals[21]},
	                                                          {"universal22:", ggUniversals[22]},
	                                                          {"universal23:", ggUniversals[23]},
	                                                          {"universal24:", ggUniversals[24]},
	                                                          {"universal25:", ggUniversals[25]},
	                                                          {"universal26:", ggUniversals[26]},
	                                                          {"universal27:", ggUniversals[27]},
	                                                          {"universal28:", ggUniversals[28]},
	                                                          {"universal29:", ggUniversals[29]},
	                                                          {"inverterenable1_bt:", ggInverterEnableButtons[0]},
	                                                          {"inverterenable2_bt:", ggInverterEnableButtons[1]},
	                                                          {"inverterenable3_bt:", ggInverterEnableButtons[2]},
	                                                          {"inverterenable4_bt:", ggInverterEnableButtons[3]},
	                                                          {"inverterenable5_bt:", ggInverterEnableButtons[4]},
	                                                          {"inverterenable6_bt:", ggInverterEnableButtons[5]},
	                                                          {"inverterenable7_bt:", ggInverterEnableButtons[6]},
	                                                          {"inverterenable8_bt:", ggInverterEnableButtons[7]},
	                                                          {"inverterenable9_bt:", ggInverterEnableButtons[8]},
	                                                          {"inverterenable10_bt:", ggInverterEnableButtons[9]},
	                                                          {"inverterenable11_bt:", ggInverterEnableButtons[10]},
	                                                          {"inverterenable12_bt:", ggInverterEnableButtons[11]},
	                                                          {"inverterdisable1_bt:", ggInverterDisableButtons[0]},
	                                                          {"inverterdisable2_bt:", ggInverterDisableButtons[1]},
	                                                          {"inverterdisable3_bt:", ggInverterDisableButtons[2]},
	                                                          {"inverterdisable4_bt:", ggInverterDisableButtons[3]},
	                                                          {"inverterdisable5_bt:", ggInverterDisableButtons[4]},
	                                                          {"inverterdisable6_bt:", ggInverterDisableButtons[5]},
	                                                          {"inverterdisable7_bt:", ggInverterDisableButtons[6]},
	                                                          {"inverterdisable8_bt:", ggInverterDisableButtons[7]},
	                                                          {"inverterdisable9_bt:", ggInverterDisableButtons[8]},
	                                                          {"inverterdisable10_bt:", ggInverterDisableButtons[9]},
	                                                          {"inverterdisable11_bt:", ggInverterDisableButtons[10]},
	                                                          {"inverterdisable12_bt:", ggInverterDisableButtons[11]},
	                                                          {"invertertoggle1_bt:", ggInverterToggleButtons[0]},
	                                                          {"invertertoggle2_bt:", ggInverterToggleButtons[1]},
	                                                          {"invertertoggle3_bt:", ggInverterToggleButtons[2]},
	                                                          {"invertertoggle4_bt:", ggInverterToggleButtons[3]},
	                                                          {"invertertoggle5_bt:", ggInverterToggleButtons[4]},
	                                                          {"invertertoggle6_bt:", ggInverterToggleButtons[5]},
	                                                          {"invertertoggle7_bt:", ggInverterToggleButtons[6]},
	                                                          {"invertertoggle8_bt:", ggInverterToggleButtons[7]},
	                                                          {"invertertoggle9_bt:", ggInverterToggleButtons[8]},
	                                                          {"invertertoggle10_bt:", ggInverterToggleButtons[9]},
	                                                          {"invertertoggle11_bt:", ggInverterToggleButtons[10]},
	                                                          {"invertertoggle12_bt:", ggInverterToggleButtons[11]},
	                                                          {"pantvalvesupdate_bt:", ggPantValvesUpdate},
	                                                          {"pantvalvesoff_bt:", ggPantValvesOff},
	                                                          {"wipers_sw:", ggWiperSw},
	                                                          {"wiper1_sw:", wiperSwitchGauges[0]},
	                                                          {"wiper2_sw:", wiperSwitchGauges[1]},
	                                                          {"wiper3_sw:", wiperSwitchGauges[2]},
	                                                          {"wiper4_sw:", wiperSwitchGauges[3]},
	                                                          {"wiper1cutoff_sw:", wiperCutOffGauges[0]},
	                                                          {"wiper2cutoff_sw:", wiperCutOffGauges[1]},
	                                                          {"wiper3cutoff_sw:", wiperCutOffGauges[2]},
	                                                          {"wiper4cutoff_sw:", wiperCutOffGauges[3]},
	                                                          {"wiper1drive:", wiperDriveGauges[0]},
	                                                          {"wiper2drive:", wiperDriveGauges[1]},
	                                                          {"wiper3drive:", wiperDriveGauges[2]},
	                                                          {"wiper4drive:", wiperDriveGauges[3]},
	                                                          {"wiper1reducer:", wiperReducerGauges[0]},
	                                                          {"wiper2reducer:", wiperReducerGauges[1]},
	                                                          {"wiper3reducer:", wiperReducerGauges[2]},
	                                                          {"wiper4reducer:", wiperReducerGauges[3]}};
	{
		auto const lookup{gauges.find(Label)};
		if (lookup != gauges.end())
		{
			lookup->second.Load(Parser, DynamicObject);
			m_controlmapper.insert(lookup->second, lookup->first);
			return true;
		}
	}
	return false;
}

// dedicated gauges with state-driven optional submodel
bool TTrain::initializeStateGauge(cParser &Parser, std::string const &Label)
{
	// GE#626: move viable gauges here
	// GE#626: convert dedicated gauges to auto-allocated ones, replace dedicated references in command handlers to mapper lookups
	std::unordered_map<std::string, std::tuple<TGauge &, bool const *>, transparent_string_hash, std::equal_to<>> const stategauges = {
	    {"tempomat_sw:", {ggScndCtrlButton, &occupied->SpeedCtrlUnit.IsActive}},
	    {"tempomatoff_sw:", {ggScndCtrlOffButton, &occupied->SpeedCtrlUnit.IsActive}},
	    {"speedinc_bt:", {ggSpeedControlIncreaseButton, &occupied->SpeedCtrlUnit.IsActive}},
	    {"speeddec_bt:", {ggSpeedControlDecreaseButton, &occupied->SpeedCtrlUnit.IsActive}},
	    {"speedctrlpowerinc_bt:", {ggSpeedControlPowerIncreaseButton, &occupied->SpeedCtrlUnit.IsActive}},
	    {"speedctrlpowerdec_bt:", {ggSpeedControlPowerDecreaseButton, &occupied->SpeedCtrlUnit.IsActive}},
	    {"speedbutton0:", {ggSpeedCtrlButtons[0], &occupied->SpeedCtrlUnit.IsActive}},
	    {"speedbutton1:", {ggSpeedCtrlButtons[1], &occupied->SpeedCtrlUnit.IsActive}},
	    {"speedbutton2:", {ggSpeedCtrlButtons[2], &occupied->SpeedCtrlUnit.IsActive}},
	    {"speedbutton3:", {ggSpeedCtrlButtons[3], &occupied->SpeedCtrlUnit.IsActive}},
	    {"speedbutton4:", {ggSpeedCtrlButtons[4], &occupied->SpeedCtrlUnit.IsActive}},
	    {"speedbutton5:", {ggSpeedCtrlButtons[5], &occupied->SpeedCtrlUnit.IsActive}},
	    {"speedbutton6:", {ggSpeedCtrlButtons[6], &occupied->SpeedCtrlUnit.IsActive}},
	    {"speedbutton7:", {ggSpeedCtrlButtons[7], &occupied->SpeedCtrlUnit.IsActive}},
	    {"speedbutton8:", {ggSpeedCtrlButtons[8], &occupied->SpeedCtrlUnit.IsActive}},
	    {"speedbutton9:", {ggSpeedCtrlButtons[9], &occupied->SpeedCtrlUnit.IsActive}},
	    {"doorleftpermit_sw:", {ggDoorLeftPermitButton, &m_doorspermitleft}},
	    {"doorrightpermit_sw:", {ggDoorRightPermitButton, &m_doorspermitright}},
	    {"dooralloff_sw:", {ggDoorAllOffButton, &m_doors}},
	    {"doorstep_sw:", {ggDoorStepButton, &occupied->Doors.step_enabled}},
	    {"dirforward_bt:", {ggDirForwardButton, &m_dirforward}},
	    {"dirneutral_bt:", {ggDirNeutralButton, &m_dirneutral}},
	    {"dirbackward_bt:", {ggDirBackwardButton, &m_dirbackward}},
	};
	{
		auto const lookup{stategauges.find(Label)};
		if (lookup != stategauges.end())
		{
			auto &gauge{std::get<TGauge &>(lookup->second)};
			gauge.Load(Parser, DynamicObject);
			gauge.AssignState(std::get<bool const *>(lookup->second));
			m_controlmapper.insert(gauge, lookup->first);
			return true;
		}
	}
	return false;
}

bool TTrain::initializeBoolGauge(cParser &Parser, std::string const &Label, int const Cabindex)
{
	// GE#626: move viable dedicated gauges to the automatic array
	std::unordered_map<std::string, bool const *, transparent_string_hash, std::equal_to<>> const autoboolgauges = {
	    {"doormode_sw:", &occupied->Doors.remote_only},
	    {"coolingfans_sw:", &controlled->RVentForceOn()},
	    {"pantfront_sw:", &pantographUnit->pantographs[VehicleEnd::front].valve.is_enabled},
	    {"pantrear_sw:", &pantographUnit->pantographs[VehicleEnd::rear].valve.is_enabled},
	    {"pantfrontoff_sw:", &pantographUnit->pantographs[VehicleEnd::front].valve.is_disabled},
	    {"pantrearoff_sw:", &pantographUnit->pantographs[VehicleEnd::rear].valve.is_disabled},
	    {"radio_sw:", &occupied->Radio()},
	    {"radiofuse_sw:", &occupied->RadioFuse()},
	    {"cablight_sw:", &Cabine[iCabn].bLight},
	    {"springbraketoggle_bt:", &occupied->brakes.spring.activate},
	    {"couplingdisconnect_sw:", &m_couplingdisconnect},
	    {"couplingdisconnectback_sw:", &m_couplingdisconnectback},
	    {"mirrors_sw:", &occupied->MirrorForbidden()},
	};
	{
		auto lookup = autoboolgauges.find(Label);
		if (lookup != autoboolgauges.end())
		{
			auto &gauge = Cabine[Cabindex].Gauge(-1); // pierwsza wolna lampka
			gauge.Load(Parser, DynamicObject);
			gauge.AssignBool(lookup->second);
			m_controlmapper.insert(gauge, lookup->first);
			return true;
		}
	}
	return false;
}

bool TTrain::initializeIntGauge(cParser &Parser, std::string const &Label, int const Cabindex)
{
	// GE#626: move viable dedicated gauges to the automatic array
	std::unordered_map<std::string, int const *, transparent_string_hash, std::equal_to<>> const autointgauges = {
	    {"manualbrake:", &occupied->brakes.HandBrakePosition()},
	    {"pantselect_sw:", &occupied->pantographCircuit.presets.second[cab_to_end()]},
	};
	{
		auto lookup = autointgauges.find(Label);
		if (lookup != autointgauges.end())
		{
			auto &gauge = Cabine[Cabindex].Gauge(-1); // pierwsza wolna lampka
			gauge.Load(Parser, DynamicObject);
			gauge.AssignInt(lookup->second);
			m_controlmapper.insert(gauge, lookup->first);
			return true;
		}
	}
	return false;
}

// broadcast radio receiver
bool TTrain::initializeFmRadioGauge(cParser &Parser, std::string const &Label, int const Cabindex)
{
	if (Label != "fmradio_sw:" && Label != "fmradiovolume_sw:" && Label != "fmradiotune_sw:" && Label != "fmradioscale:")
	{
		return false;
	}

	auto &gauge = Cabine[Cabindex].Gauge(-1); // pierwsza wolna gałka
	gauge.Load(Parser, DynamicObject);
	if (Label == "fmradio_sw:")
	{
		gauge.AssignBool(&m_fmradiopower);
	}
	else
	{
		gauge.AssignFloat(Label == "fmradiovolume_sw:" ? &m_fmradiovolume : &m_fmradiodial);
	}
	if (Label != "fmradioscale:")
	{
		// the scale pointer is an indicator, the rest are controls
		m_controlmapper.insert(gauge, Label);
	}
	m_fmradiopresent = true;
	// unless the speaker location is defined explicitly, the sound comes from the first defined element of the receiver
	if (m_fmradiosound.offset() == glm::vec3())
	{
		m_fmradiosound.offset(gauge.model_offset());
	}
	return true;
}

// the gauges of the cab which aren't mapped for the commands
bool TTrain::initializeDedicatedGauge(cParser &Parser, std::string const &Label)
{
	std::array const gauges{
	    // ABu 090305: uniwersalne przyciski lub inne rzeczy
	    LabelledItem<TGauge>{"mainctrlact:", &ggMainCtrlAct},
	    // yB - dla drugiej sekcji
	    LabelledItem<TGauge>{"hvbcurrent1:", &ggI1B}, // 1szy amperomierz
	    LabelledItem<TGauge>{"hvbcurrent2:", &ggI2B}, // 2gi amperomierz
	    LabelledItem<TGauge>{"hvbcurrent3:", &ggI3B}, // 3ci amperomierz
	    LabelledItem<TGauge>{"hvbcurrent:", &ggItotalB}, // amperomierz calkowitego pradu
	    LabelledItem<TGauge>{"clock_seconds:", &ggClockSInd},
	    LabelledItem<TGauge>{"evoltage:", &ggEngineVoltage}, // woltomierz napiecia silnikow
	    LabelledItem<TGauge>{"lvoltage:", &ggLVoltage}, // woltomierz niskiego napiecia
	    LabelledItem<TGauge>{"maingearstatus:", &ggMainGearStatus}, // np. ciśnienie sterownika skrzyni biegów
	    LabelledItem<TGauge>{"ignitionkey:", &ggIgnitionKey},
	};
	auto *gauge{findItem(gauges, Label)};
	if (gauge == nullptr)
	{
		return false;
	}
	gauge->Load(Parser, DynamicObject);
	return true;
}

bool TTrain::initializeTachometer(cParser &Parser, std::string const &Label, int const Cabindex)
{
	std::array const values{
	    // predkosciomierz wskaźnikowy z szarpaniem
	    LabelledItem<float const>{"tachometer:", &fTachoVelocityJump},
	    LabelledItem<float const>{"tachometerb:", &fTachoVelocityJump},
	    LabelledItem<float const>{"tachometern:", &fTachoVelocity}, // predkosciomierz wskaźnikowy bez szarpania
	    LabelledItem<float const>{"tachometerd:", &fTachoVelocity}, // predkosciomierz cyfrowy
	};
	auto const *value{findItem(values, Label)};
	if (value == nullptr)
	{
		return false;
	}
	auto &gauge = Cabine[Cabindex].Gauge(-1); // pierwsza wolna gałka
	gauge.Load(Parser, DynamicObject);
	gauge.AssignFloat(value);
	// bind tachometer sound location to the meter
	if (dsbHasler && dsbHasler->offset() == glm::vec3())
	{
		dsbHasler->offset(gauge.model_offset());
	}
	return true;
}

bool TTrain::initializeFloatGauge(cParser &Parser, std::string const &Label, int const Cabindex)
{
	std::array const values{
	    // 1szy amperomierz
	    LabelledItem<float const>{"hvcurrent1:", fHCurrent.data() + 1},
	    LabelledItem<float const>{"hvcurrent1b:", fHCurrent.data() + 1},
	    // 2gi amperomierz
	    LabelledItem<float const>{"hvcurrent2:", fHCurrent.data() + 2},
	    LabelledItem<float const>{"hvcurrent2b:", fHCurrent.data() + 2},
	    // 3ci amperomierz
	    LabelledItem<float const>{"hvcurrent3:", fHCurrent.data() + 3},
	    LabelledItem<float const>{"hvcurrent3b:", fHCurrent.data() + 3},
	    // amperomierz calkowitego pradu
	    LabelledItem<float const>{"hvcurrent:", fHCurrent.data()},
	    LabelledItem<float const>{"hvcurrentb:", fHCurrent.data()},
	    LabelledItem<float const>{"oilpress:", &controlled->OilPump.pressure}, // oil pressure
	    LabelledItem<float const>{"oiltemp:", &controlled->diesel.heat.To}, // oil temperature
	    LabelledItem<float const>{"water1temp:", &controlled->diesel.heat.temperatura1}, // main circuit water temperature
	    LabelledItem<float const>{"water2temp:", &controlled->diesel.heat.temperatura2}, // auxiliary circuit water temperature
	    LabelledItem<float const>{"hvoltage:", &fHVoltage}, // woltomierz wysokiego napiecia
	    // obrotomierz
	    LabelledItem<float const>{"enrot1m:", fEngine.data() + 1},
	    LabelledItem<float const>{"enrot2m:", fEngine.data() + 2},
	    LabelledItem<float const>{"enrot3m:", fEngine.data() + 3},
	};
	auto const *value{findItem(values, Label)};
	if (value == nullptr)
	{
		return false;
	}
	auto &gauge = Cabine[Cabindex].Gauge(-1); // pierwsza wolna gałka
	gauge.Load(Parser, DynamicObject);
	gauge.AssignFloat(value);
	m_controlmapper.place(Label, gauge.SubModel);
	return true;
}

// the pressure gauges and the gauge of the ep brake, scaled by a tenth
bool TTrain::initializePressureGauge(cParser &Parser, std::string const &Label, int const Cabindex)
{
	std::array const values{
	    // manometr cylindrow hamulcowych
	    // Ra 2014-08: przeniesione do TCab
	    LabelledItem<double const>{"brakepress:", &occupied->brakes.cylinderPressure},
	    LabelledItem<double const>{"brakepressb:", &occupied->brakes.cylinderPressure},
	    // manometr przewodu hamulcowego
	    LabelledItem<double const>{"pipepress:", &occupied->brakePipe.Pressure()},
	    LabelledItem<double const>{"pipepressb:", &occupied->brakePipe.Pressure()},
	    LabelledItem<double const>{"scndpress:", &occupied->mainPipe.Pressure()},
	    LabelledItem<double const>{"limpipepress:", &m_brakehandlecp}, // manometr zbiornika sterujacego zaworu maszynisty
	    LabelledItem<double const>{"cntrlpress:", &pantographUnit->pantographAir.Pressure()}, // manometr zbiornika kontrolnego
	    LabelledItem<double const>{"springbrakepress:", &occupied->brakes.spring.pressure}, // manometr cylindra hamulca sprężynowego
	    LabelledItem<double const>{"epctrlvalue:", &occupied->EpForce}, // wskazowka sterowania sila hamulca ep
	    // manometr sprezarki/zbiornika glownego
	    LabelledItem<double const>{"compressor:", &occupied->air.MainReservoirPressure()},
	    LabelledItem<double const>{"compressorb:", &occupied->air.MainReservoirPressure()},
	    LabelledItem<double const>{"pantpress:", &pantographUnit->pantographAir.Pressure()}, // pantograph tank pressure
	};
	auto const *value{findItem(values, Label)};
	if (value == nullptr)
	{
		return false;
	}
	auto &gauge = Cabine[Cabindex].Gauge(-1); // pierwsza wolna gałka
	gauge.Load(Parser, DynamicObject, 0.1);
	gauge.AssignDouble(value);
	m_controlmapper.place(Label, gauge.SubModel);
	return true;
}

bool TTrain::initializeDoubleGauge(cParser &Parser, std::string const &Label, int const Cabindex)
{
	std::array const values{
	    LabelledItem<double const>{"gensetfuellevel:", &controlled->Genset.fuel_level}, // the fuel in the tank of the genset of a dual-mode vehicle [l]
	    LabelledItem<double const>{"engageratio:", &controlled->diesel.clutchPressure}, // np. ciśnienie sterownika sprzęgła
	    LabelledItem<double const>{"heatingcurrent:", &controlled->TotalCurrent},
	};
	auto const *value{findItem(values, Label)};
	if (value == nullptr)
	{
		return false;
	}
	auto &gauge = Cabine[Cabindex].Gauge(-1); // pierwsza wolna gałka
	gauge.Load(Parser, DynamicObject);
	gauge.AssignDouble(value);
	m_controlmapper.place(Label, gauge.SubModel);
	return true;
}

// the gauges with parameters of their own, or set up in a way of their own
bool TTrain::initializeSpecialGauge(cParser &Parser, std::string const &Label, int const Cabindex)
{
	if (Label == "eimscreen:")
	{
		// amperomierz calkowitego pradu
		int i;
		int j;
		Parser.getTokens(2, false);
		Parser >> i >> j;
		auto &gauge = Cabine[Cabindex].Gauge(-1); // pierwsza wolna gałka
		gauge.Load(Parser, DynamicObject);
		gauge.AssignFloat(&fEIMParams[i][j]);
	}
	else if (Label == "brakes:")
	{
		// specified pipe pressure of specified consist vehicle
		int i;
		int j;
		Parser.getTokens(2, false);
		Parser >> i >> j;
		auto &gauge = Cabine[Cabindex].Gauge(-1); // pierwsza wolna gałka
		gauge.Load(Parser, DynamicObject, 0.1);
		gauge.AssignFloat(&fPress[std::clamp(i, 1, 20) - 1][std::clamp(j, 0, 3)]);
	}
	else if (Label == "clock:")
	{
		// zegar analogowy
		if (Parser.getToken<std::string>() == "analog" && DynamicObject->mdKabina)
		{
			using enum TGaugeAnimation;
			// McZapkie-300302: zegarek
			ggClockSInd.Init(DynamicObject->mdKabina->GetFromName("ClockShand"), nullptr, gt_Rotate, static_cast<float>(1.0 / 60.0));
			ggClockMInd.Init(DynamicObject->mdKabina->GetFromName("ClockMhand"), nullptr, gt_Rotate, static_cast<float>(1.0 / 60.0));
			ggClockHInd.Init(DynamicObject->mdKabina->GetFromName("ClockHhand"), nullptr, gt_Rotate, static_cast<float>(1.0 / 12.0));
		}
	}
	else if (Label == "distcounter:")
	{
		// Ra 2014-07: licznik kilometrów
		auto &gauge = Cabine[Cabindex].Gauge(-1); // pierwsza wolna gałka
		gauge.Load(Parser, DynamicObject);
		// the counter shows the odometer of the vehicle, kept between the sessions (eu07/maszyna#72). its offset
		// was the state it started each session with, now it is that only for a vehicle with no known state
		if (auto const seed{odometer::counter_seed(gauge.offset(), gauge.scale())}; seed.has_value())
			controlled->Odometer.seed(*seed);
		gauge.offset(0.f);
		gauge.AssignDouble(&controlled->Odometer.km);
		// the vehicle the counter counts for is one the odometer store keeps, also in the sessions the counter seeds
		// nothing (its state is a saved one by then) and when it's the motor car of the unit the cab is in
		controlled->ShowOdometer();
	}
	else if (Label == "shuntmodepower:")
	{
		// shunt mode power slider
		auto &gauge = Cabine[Cabindex].Gauge(-1); // pierwsza wolna gałka
		gauge.Load(Parser, DynamicObject);
		gauge.AssignDouble(&controlled->AnPos());
		m_controlmapper.insert(gauge, "shuntmodepower:");
	}
	else if (Label == "heatingvoltage:")
	{
		if (controlled->HeatingPowerSource.SourceType == TPowerSource::Generator)
		{
			auto &gauge = Cabine[Cabindex].Gauge(-1); // pierwsza wolna gałka
			gauge.Load(Parser, DynamicObject);
			gauge.AssignDouble(&controlled->HeatingPowerSource.EngineGenerator.voltage);
		}
	}
	else
	{
		// failed to match the label
		return false;
	}

	return true;
}
