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
#include "utilities/Globals.h"

#include "simulation/simulation.h"
#include "simulation/scenariovalues.h"
#include "simulation/simulationenvironment.h"
#include "vehicle/Driver.h"
#include "vehicle/snowwake.h"
#include "utilities/Logs.h"
#include "utilities/inionlysettings.h"
#include "utilities/pwmoutputs.h"
#include "utilities/utilities.h"
#include "world/catenary_span.h"
#include "world/worldimport.h"
#include "Console/Console.h"
#include "scripting/PyInt.h"
#include "utilities/Timer.h"
#include "utilities/parser.h"
#include "vao.h"

#include <array>
#include <chrono>
#include <format>
#include <optional>
#include <stdexcept>
#include <string_view>

namespace
{
// the day of the year of today, by the clock of the system: 1 for the first of January
int yearDayToday()
{
	return local_tm(std::chrono::system_clock::to_time_t(std::chrono::system_clock::now())).tm_yday + 1;
}
} // namespace

void global_settings::LoadIniFile(std::string const &asFileName)
{
	// initialize season data in case the main config file doesn't. a file read on top of it (-ini) leaves the day it gave
	if (fMoveLight == 0.f)
	{
		std::tm const tm = local_tm(std::time(nullptr));

		fMoveLight = static_cast<float>(tm.tm_yday + 1); // numer bieżącego dnia w roku
		simulation::Environment.compute_season(static_cast<int>(fMoveLight));
	}

	cParser parser(asFileName, cParser::buffer_FILE);
	ConfigParse(parser);
}

template <typename T>
static void ParseOne(cParser& parser, T& out, int tokenCount = 1, bool convert = false)
{
    parser.getTokens(tokenCount, convert);
    parser >> out;
}

namespace
{
// the day of the year of a date DD.MM (a year of 365 days); 0 for today, nullopt for a date which isn't one
std::optional<int> year_day_of(std::string_view const Date)
{
	if (Date == "today" || Date == "0")
		return 0;
	auto const dot{Date.find('.')};
	if (dot == std::string_view::npos)
		return std::nullopt;
	int day{0};
	int month{0};
	try
	{
		day = std::stoi(std::string{Date.substr(0, dot)});
		month = std::stoi(std::string{Date.substr(dot + 1)});
	}
	catch (std::invalid_argument const &)
	{
		return std::nullopt; // no number
	}
	catch (std::out_of_range const &)
	{
		return std::nullopt;
	}
	static constexpr std::array<int, 12> lengths{31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
	if (month < 1 || month > 12 || day < 1 || day > lengths[static_cast<std::size_t>(month - 1)])
		return std::nullopt;
	auto yearday{day};
	for (int i = 0; i < month - 1; ++i)
		yearday += lengths[static_cast<std::size_t>(i)];
	return yearday;
}

// the value of gfx.antialiasing for the mode, as it's read: msaa without samples is off
std::string antialiasingName(global_settings::antialiasing_mode const mode, bool const dlaa, bool const fsraa, int const multisampling)
{
	using enum global_settings::antialiasing_mode;
	switch (mode)
	{
	case taa:
		return "taa";
	case dlss:
		return dlaa ? "dlaa" : "dlss";
	case metalfx:
		return "metalfx";
	case fsr:
		return fsraa ? "fsraa" : "fsr";
	case off:
		return "off";
	case msaa:
		break;
	}
	if (multisampling == 0)
	{
		return "off";
	}
	return std::format("msaax{}", 1 << multisampling);
}

// the level of a setting of no/low/medium/high, given by its name or its number: 0 for no and for anything unknown
int qualityLevel(std::string_view const level)
{
	if (level == "low" || level == "1")
		return 1;
	if (level == "medium" || level == "yes" || level == "true" || level == "2")
		return 2;
	if (level == "high" || level == "3")
		return 3;
	return 0;
}

char const *qualityName(int const level)
{
	switch (level)
	{
	case 1:
		return "low";
	case 2:
		return "medium";
	case 3:
		return "high";
	default:
		return "no";
	}
}

// gfx.clouds: as the other levels, and ultra
int cloudsLevel(std::string_view const level)
{
	return level == "ultra" || level == "4" ? 4 : qualityLevel(level);
}

char const *cloudsName(int const level)
{
	return level == 4 ? "ultra" : qualityName(level);
}

// gfx.fog.quality: medium for anything unknown
int fogQualityLevel(std::string_view const level)
{
	if (level == "low" || level == "1")
		return 1;
	if (level == "high" || level == "3")
		return 3;
	if (level == "ultra" || level == "4")
		return 4;
	return 2;
}

char const *fogQualityName(int const level)
{
	switch (level)
	{
	case 1:
		return "low";
	case 3:
		return "high";
	case 4:
		return "ultra";
	default:
		return "medium";
	}
}

// gfx.gpucull: 1 culled and drawn from the gpu, 2 culled on both, 0 cpu
int gpuCullMode(std::string_view const mode)
{
	if (mode == "yes" || mode == "true" || mode == "1")
		return 1;
	return mode == "compare" || mode == "2" ? 2 : 0;
}

char const *gpuCullName(int const mode)
{
	if (mode == 1)
		return "yes";
	return mode == 2 ? "compare" : "no";
}

// gfx.vulkan.validation: 2 also gpu-assisted
int vulkanValidationLevel(std::string_view const value)
{
	if (value == "2")
		return 2;
	return value == "yes" || value == "true" || value == "1" ? 1 : 0;
}

// gfx.postfx.ao: 2 ground truth ambient occlusion, 1 the older one, 0 off
int ambientOcclusionMode(std::string_view const mode)
{
	if (mode == "yes" || mode == "true" || mode == "1" || mode == "gtao")
		return 2;
	return mode == "ssao" ? 1 : 0;
}

char const *ambientOcclusionName(int const mode)
{
	if (mode == 2)
		return "gtao";
	return mode == 1 ? "ssao" : "no";
}

// the multisampling of an msaa mode, as the power of two of its samples
int msaaPower(std::string_view const mode)
{
	if (mode == "msaax2")
		return 1;
	if (mode == "msaax4")
		return 2;
	return mode == "msaax8" ? 3 : 4;
}

// the number of the preset in the dlss sdk, 0 for the default one and for anything unknown
int dlssPreset(std::string_view const preset)
{
	if (preset == "j")
		return 10;
	if (preset == "k")
		return 11;
	if (preset == "l")
		return 12;
	return preset == "m" ? 13 : 0;
}

char const *dlssPresetName(int const preset)
{
	switch (preset)
	{
	case 10:
		return "j";
	case 11:
		return "k";
	case 12:
		return "l";
	case 13:
		return "m";
	default:
		return "default";
	}
}

// gfx.framegeneration: how many frames are shown for one drawn, 1 for off and for anything unknown
int frameGenerationFactor(std::string_view const mode)
{
	if (mode == "x2" || mode == "on" || mode == "yes" || mode == "2")
		return 2;
	if (mode == "x3" || mode == "3")
		return 3;
	return mode == "x4" || mode == "4" ? 4 : 1;
}

// gfx.reflex: 1 on, 2 boost, 0 for off and for anything unknown
int reflexMode(std::string_view const mode)
{
	if (mode == "on" || mode == "yes" || mode == "1")
		return 1;
	return mode == "boost" || mode == "2" ? 2 : 0;
}

char const *reflexName(int const mode)
{
	if (mode == 2)
		return "boost";
	return mode == 1 ? "on" : "off";
}

char const *trackBucklingName(global_settings::track_buckling_mode const mode)
{
	if (mode == global_settings::track_buckling_mode::off)
		return "off";
	return mode == global_settings::track_buckling_mode::automatic ? "auto" : "scenery";
}

char const *terrainChecksumName(int const mode)
{
	if (mode == 0)
		return "off";
	return mode == 1 ? "simple" : "full";
}
} // namespace

template <typename T>
static void ParseOneClamped(cParser& parser, T& out, T minValue, T maxValue, int tokenCount = 1, bool convert = false)
{
    parser.getTokens(tokenCount, convert);
    parser >> out;
    out = std::clamp(out, minValue, maxValue);
}

void global_settings::FinalizeConfig()
{
    if (!bLoadTraction)
    {
        bEnableTraction = false;
        bLiveTraction = false;
    }

    if (vr)
    {
        gfx_skippipeline = false;
        VSync = false;
    }

    if (iPause)
        iTextMode = GLFW_KEY_F1;

#ifndef WITH_PYTHON
    python_enabled = false;
#endif

#ifndef WITH_WASM
    wasm_enabled = false;
#endif

#ifndef WITH_LUA
    luascreens_enabled = false;
#endif

    if (restrain_weather_model())
    {
        WriteLog(std::format("Weather: {}, the weather model is off (physics.weather 0, physics.snow 0, weather.mode scenery, weather.scenerymodel 0)",
                             network_session() ? "a network session" : "a test run"));
    }

#ifdef _WIN32
    Console::ModeSet(iFeedbackMode, iFeedbackPort);
#endif
}

glm::ivec2 GlobalGraphics::gfx_buffer_size(float const Scale) const
{
    auto const scale{Scale > 0.f ? Scale : gfx_buffer_scale};
    return glm::max(glm::ivec2(glm::round(glm::vec2(fb_size) * scale)), glm::ivec2(1));
}

bool global_settings::ConfigParseGeneral(cParser& Parser, std::string_view const token)
{
    if (token == "sceneryfile")
    {
        ParseOne(Parser, SceneryFile);
        return true;
    }

    if (token == "humanctrlvehicle")
    {
        ParseOne(Parser, local_start_vehicle);
        return true;
    }

    if (token == "width")
    {
        ParseOne(Parser, window_size.x, 1, false);
        return true;
    }

    if (token == "height")
    {
        ParseOne(Parser, window_size.y, 1, false);
        return true;
    }

    if (token == "fullscreen")
    {
        ParseOne(Parser, bFullScreen);
        return true;
    }

    if (token == "fullscreenmonitor")
    {
        ParseOne(Parser, fullscreen_monitor, 1, false);
        return true;
    }

    if (token == "fullscreenwindowed")
    {
        ParseOne(Parser, fullscreen_windowed);
        return true;
    }

    if (token == "hideconsole")
    {
        Parser.getTokens(); // no longer used, the value is read past
        return true;
    }

    if (token == "lang")
    {
        ParseOne(Parser, asLang, 1, false);
        return true;
    }

    if (token == "screenshotsdir")
    {
        ParseOne(Parser, Global.screenshot_dir, 1);
        return true;
    }

    if (token == "snapshotsdir")
    {
        ParseOne(Parser, snapshot_dir, 1);
        return true;
    }

    if (token == "autosave")
    {
        // minutes of play between the saves the game makes by itself, 0 for none
        constexpr auto day{24 * 60};
        ParseOneClamped(Parser, autosave_minutes, 0, day, 1);
        return true;
    }

    if (token == "execonexit")
    {
        ParseOne(Parser, exec_on_exit, 1);
        std::ranges::replace(exec_on_exit, '_', ' ');
        return true;
    }

    if (token == "prepend_scn")
    {
        ParseOne(Parser, prepend_scn, 1);
        return true;
    }

    return false;
}

bool global_settings::ConfigParseAudio(cParser& Parser, std::string_view const token)
{
    if (token == "soundenabled")
    {
        ParseOne(Parser, bSoundEnabled);
        return true;
    }

    if (token == "sound.openal.renderer")
    {
        AudioRenderer = Parser.getToken<std::string>(false);
        return true;
    }

    if (token == "sound.volume")
    {
        ParseOneClamped(Parser, AudioVolume, 0.f, 2.f);
        return true;
    }

    if (token == "sound.volume.radio")
    {
        ParseOneClamped(Parser, DefaultRadioVolume, 0.f, 1.f);
        return true;
    }

    if (token == "sound.clatterinside")
    {
        // yes: inside a vehicle the clatter of its own wheels comes through its body and fades less with the distance, no: as heard from outside, as before
        ParseOne(Parser, clatterInside);
        return true;
    }

    if (token == "sound.switchclatter")
    {
        // yes: the wheels clatter on the joints at the ends of a switch and on its frog, no: on the joints of gfx.railjoints alone
        ParseOne(Parser, switchClatter);
        return true;
    }

    if (token == "sound.maxsources")
    {
        ParseOne(Parser, audio_max_sources);
        return true;
    }

    if (token == "sound.asyncload")
    {
        ParseOne(Parser, AudioAsyncLoad);
        return true;
    }

    if (token == "fmradio.enabled")
    {
        ParseOne(Parser, fmradio_enabled);
        return true;
    }

    if (token == "fmradio.cleansound")
    {
        ParseOne(Parser, fmradio_cleansound);
        return true;
    }

    if (token == "fmradio.stations")
    {
        fmradio_stations = Parser.getToken<std::string>(false);
        return true;
    }

    if (token == "sound.volume.vehicle")
    {
        ParseOneClamped(Parser, VehicleVolume, 0.f, 1.f);
        return true;
    }

    if (token == "sound.volume.positional")
    {
        ParseOneClamped(Parser, EnvironmentPositionalVolume, 0.f, 1.f);
        return true;
    }

    if (token == "sound.volume.ambient")
    {
        ParseOneClamped(Parser, EnvironmentAmbientVolume, 0.f, 1.f);
        return true;
    }

    if (token == "sound.railsinging")
    {
        ParseOne(Parser, RailSinging);
        return true;
    }

    // the tuning of the singing is no longer set here, but in the code: the values of these are read past
    if (constexpr std::array<std::string_view, 5> retiredRailSinging{
            "sound.railsinging.volume", "sound.railsinging.range", "sound.railsinging.full", "sound.railsinging.decay",
            "sound.railsinging.nearboost"};
        std::ranges::find(retiredRailSinging, token) != retiredRailSinging.end())
    {
        Parser.getTokens();
        return true;
    }

    return ConfigParseAudioDevice(Parser, token);
}

bool global_settings::ConfigParseAudioDevice(cParser& Parser, std::string_view const token)
{
    if (token == "sound.outputmode")
    {
        AudioOutputMode = Parser.getToken<std::string>(true);
        return true;
    }

    if (token == "sound.hrtf")
    {
        AudioHrtf = Parser.getToken<std::string>(true);
        return true;
    }

    if (token == "sound.hrtf.profile")
    {
        AudioHrtfProfile = Parser.getToken<std::string>(false);
        return true;
    }

    if (token == "sound.resampler")
    {
        AudioResampler = Parser.getToken<std::string>(false);
        return true;
    }

    if (token == "sound.limiter")
    {
        AudioLimiter = Parser.getToken<std::string>(true);
        return true;
    }

    if (token == "sound.frequency")
    {
        ParseOneClamped(Parser, AudioFrequency, 0, 192000);
        return true;
    }

    if (token == "sound.doppler")
    {
        ParseOneClamped(Parser, AudioDoppler, 0.f, 10.f);
        return true;
    }

    if (token == "sound.efx.lowpass")
    {
        ParseOne(Parser, AudioLowpass);
        return true;
    }

    if (token == "sound.efx.airabsorption")
    {
        ParseOneClamped(Parser, AudioAirAbsorption, 0.f, 10.f);
        return true;
    }

    return false;
}

bool global_settings::ConfigParseGraphics(cParser& Parser, std::string_view const token)
{
    if (token == "fieldofview")
    {
        ParseOneClamped(Parser, FieldOfView, 10.0f, 75.0f, 1, false);
        return true;
    }

    if (token == "targetfps")
    {
        ParseOne(Parser, targetfps, 1, false);
        return true;
    }

    if (token == "heightbase")
    {
        ParseOne(Parser, fDistanceFactor, 1, false);
        return true;
    }

    if (token == "basedrawrange")
    {
        ParseOne(Parser, BaseDrawRange, 1);
        return true;
    }

    if (token == "vsync")
    {
        ParseOne(Parser, VSync);
        return true;
    }

    if (token == "wireframe")
    {
        ParseOne(Parser, bWireFrame);
        return true;
    }

    if (token == "skyenabled")
    {
        std::string value;
        ParseOne(Parser, value);
        asSky = value == "yes" ? "1" : "0";
        return true;
    }

    if (token == "defaultext")
    {
        std::string value;
        ParseOne(Parser, value);

        if (value == "tga")
            szDefaultExt = szTexturesTGA;
        else
            szDefaultExt = value[0] == '.' ? value : "." + value;

        return true;
    }

    if (token == "anisotropicfiltering")
    {
        ParseOne(Parser, AnisotropicFiltering, 1, false);
        if (AnisotropicFiltering < 1.0f)
            AnisotropicFiltering = 1.0f;
        return true;
    }

    if (token == "usevbo")
    {
        // only the removed legacy renderer had a non-VBO path; read and ignore so old eu07.ini files still load
        bool usevbo{true};
        ParseOne(Parser, usevbo);
        WriteLog("eu07.ini: \"usevbo\" is no longer supported and was ignored");
        return true;
    }

    if (token == "maxtexturesize")
    {
		unsigned int size = 0;
        ParseOne(Parser, size, 1, false);
		iMaxTextureSize = static_cast<GLint>(clamp_power_of_two(size, 64u, 8192u));
        return true;
    }

    if (token == "maxcabtexturesize")
    {
		unsigned int size = 0;
        ParseOne(Parser, size, 1, false);
		iMaxCabTextureSize = static_cast<GLint>(clamp_power_of_two(size, 512u, 8192u));
        return true;
    }

    if (token == "dynamiclights")
    {
        ParseOne(Parser, DynamicLightCount, 1, false);
        DynamicLightCount = std::clamp(DynamicLightCount, 0, 7);
        return true;
    }

    if (token == "gfxrenderer")
    {
        ParseOne(Parser, GfxRenderer);
        // read in any case, as the starter does: "Legacy" written by hand is the legacy renderer
        GfxRenderer = ToLower(GfxRenderer);

        // "default": the opengl 4.6 renderer, "vulkan": the vulkan 1.4 one (opengl when it can't run on the machine)
        if ((GfxRenderer == "full") || (GfxRenderer == "opengl") || (GfxRenderer == "gl46"))
            GfxRenderer = "default";
        else if (GfxRenderer == "vulkan14")
            GfxRenderer = "vulkan";

        // "null" draws nothing, for the test runs: it reads the materials and what the texture files say of them, with no texture made
        if ((GfxRenderer != "default") && (GfxRenderer != "vulkan") && (GfxRenderer != "null"))
        {
            // the legacy OpenGL 2.1 renderer ("legacy", "simple" and other values) and the NVRHI renderer ("experimental") were removed
            WriteLog(std::format(R"(eu07.ini: gfxrenderer "{}" is no longer supported, using "default")", GfxRenderer));
            GfxRenderer = "default";
        }
        return true;
    }

    if (token == "shadows")
    {
        Parser.getTokens(); // no longer used, the value is read past
        return true;
    }

    if (token == "shadowtune")
    {
        Parser.getTokens(4, false);

        float discard = 0.f;
        Parser >> shadowtune.map_size >> discard >> shadowtune.range >> discard;

        shadowtune.map_size = clamp_power_of_two<unsigned int>(shadowtune.map_size, 512, 8192);
        shadowtune.range =
            std::max(shadowtune.map_size <= 2048 ? 75.f : 75.f * static_cast<float>(shadowtune.map_size) / 2048,
                     shadowtune.range);
        return true;
    }

    if (token == "scalespeculars")
    {
        ParseOne(Parser, ScaleSpecularValues);
        return true;
    }

    if (token == "rendercab")
    {
        ParseOne(Parser, render_cab);
        return true;
    }

    if (token == "multisampling")
    {
        ParseOne(Parser, iMultisampling, 1, false);
        iMultisampling = std::clamp(iMultisampling, 0, 4);
        gfx_antialiasing = (iMultisampling > 0 ? antialiasing_mode::msaa : antialiasing_mode::off);
        return true;
    }

    if (token == "compresstex")
    {
        Parser.getTokens(1);
        Parser >> compress_tex;
        return true;
    }

    if (token == "gfx.angleplatform")
    {
        // the OpenGL ES / ANGLE path was removed; read and ignore so old eu07.ini files still load
        std::string angleplatform;
        ParseOne(Parser, angleplatform, 1);
        WriteLog("eu07.ini: \"gfx.angleplatform\" is no longer supported and was ignored");
        return true;
    }

    if (token == "gfx.gldebug")
    {
        ParseOne(Parser, gfx_gldebug, 1);
        return true;
    }

    if (token == "extraviewport")
    {
        Parser.getTokens(16, false);

        extraviewport_config conf;
        Parser >> conf.monitor >> conf.width >> conf.height
               >> conf.draw_range
               >> conf.projection.pa.x >> conf.projection.pa.y >> conf.projection.pa.z
               >> conf.projection.pb.x >> conf.projection.pb.y >> conf.projection.pb.z
               >> conf.projection.pc.x >> conf.projection.pc.y >> conf.projection.pc.z
               >> conf.projection.pe.x >> conf.projection.pe.y >> conf.projection.pe.z;

        extra_viewports.push_back(conf);

        if (gl::vao::use_vao && conf.monitor != "MAIN")
        {
            gl::vao::use_vao = false;
            WriteLog("using multiple windows, disabling vao!");
        }
        return true;
    }

    return false;
}

bool global_settings::ConfigParseInput(cParser& Parser, std::string_view const token)
{
    if (token == "freefly")
    {
        ParseOne(Parser, FreeFlyModeFlag);
        Parser.getTokens(3, false);
        Parser >> FreeFlyRead.x >> FreeFlyRead.y >> FreeFlyRead.z;
        // from the config block of a scenery put onto the planet (world.planet), onto the planet as well
        FreeCameraInit[0] = world_geometry::scenery_point(FreeFlyRead);
        return true;
    }

    if (token == "mousescale")
    {
        Parser.getTokens(2, false);
        Parser >> fMouseXScale >> fMouseYScale;
        return true;
    }

    if (token == "mousecontrol")
    {
        ParseOne(Parser, InputMouse);
        return true;
    }

    if (token == "consistviews")
    {
        // no: [Shift]+[F4] cycles through the four views of the train it had before the views of its vehicles
        ParseOne(Parser, ConsistViews);
        return true;
    }

    if (token == "input.gamepad")
    {
        ParseOne(Parser, InputGamepad);
        return true;
    }

    if (token == "headtrack")
    {
        Parser.getTokens(14);
        Parser >> headtrack_conf.joy
               >> headtrack_conf.magic_window
               >> headtrack_conf.move_axes[0] >> headtrack_conf.move_axes[1] >> headtrack_conf.move_axes[2]
               >> headtrack_conf.move_mul[0] >> headtrack_conf.move_mul[1] >> headtrack_conf.move_mul[2]
               >> headtrack_conf.rot_axes[0] >> headtrack_conf.rot_axes[1] >> headtrack_conf.rot_axes[2]
               >> headtrack_conf.rot_mul[0] >> headtrack_conf.rot_mul[1] >> headtrack_conf.rot_mul[2];
        return true;
    }

    return false;
}

bool global_settings::ConfigParseTest(cParser& Parser, std::string_view const Token)
{
    // integration test limits, usually given in the config block of a test scenery
    if (Token == "test.timeout")
    {
        double value{ test.timeout };
        ParseOne(Parser, value);
        if (false == test.timeout_from_command_line)
            test.timeout = std::max(0.0, value);
        return true;
    }

    if (Token == "test.wall_timeout")
    {
        double value{ 0.0 };
        ParseOne(Parser, value);
        if (false == test.wall_timeout_from_command_line)
            test.wall_timeout = std::max(0.0, value);
        return true;
    }

    if (Token == "test.vehicle")
    {
        // a vehicle of a train under test, by its name in the scenery; the pass and the standstill wait for its
        // consist only, not for other trains (eu07/maszyna#541). given more than once, for each of them
        std::string name;
        ParseOne(Parser, name, 1, true);
        if (false == name.empty() && std::ranges::find(test.vehicles, name) == test.vehicles.end())
            test.vehicles.emplace_back(name);
        return true;
    }

    if (Token == "test.step")
    {
        // the length of a frame of the test, see simulation::test_frame_step()
        ParseOne(Parser, test.step);
        return true;
    }

    if (Token == "test.standstill")
    {
        ParseOne(Parser, test.standstill);
        test.standstill = std::max(0.0, test.standstill);
        return true;
    }

    if (Token == "test.pass_on_standstill")
    {
        ParseOne(Parser, test.pass_on_standstill);
        return true;
    }

    if (Token == "test.fail_if_stop_overran")
    {
        ParseOne(Parser, test.fail_if_stop_overran);
        return true;
    }

    if (Token == "test.no_movement_before_pass")
    {
        ParseOne(Parser, test.no_movement_before_pass);
        return true;
    }

    if (Token == "test.noassets")
    {
        // no models, textures nor sounds in the test mode (eu07/maszyna#507); a scenery can't change it, see ini_only_settings
        ParseOne(Parser, test.no_assets);
        return true;
    }

    if (Token == "test.roadtraffic")
    {
        // the road vehicles in a test run without the assets; a scenery can't change it, it loads with it (ini_only_settings)
        ParseOne(Parser, test.road_traffic);
        return true;
    }

    if (Token == "test.fail_on_derailment")
    {
        ParseOne(Parser, test.fail_on_derailment);
        return true;
    }

    return false;
}

bool global_settings::ConfigParseSimulation(cParser& Parser, std::string_view const token)
{
    // never matched, as the keys come lowercase (cParser::getTokens()), and left so on purpose: the value is in the eu07.ini of
    // players, and train_table::updateAsync() it would switch on isn't safe (the trains share the list of the sounds and the
    // random engine, with no lock)
    if (token == "async.trainThreads")
    {
        ParseOne(Parser, trainThreads);
        return true;
    }

    if (token == "physicslog")
    {
        ParseOne(Parser, WriteLogFlag);
        return true;
    }

    // the physics logs of the trains only, of the drivers of rail vehicles; "physicslog yes" writes them all anyway
    if (token == "physicslog.trains")
    {
        ParseOne(Parser, WriteTrainLogFlag);
        return true;
    }

    // the saved odometer states of the vehicles not run for this many days are dropped, 0 = never (vehicle/odometer.h)
    if (token == "odometer.expiry")
    {
        ParseOne(Parser, odometer_expiry);
        odometer_expiry = std::max(0, odometer_expiry);
        return true;
    }

    if (token == "blackbox")
    {
        bool blackbox{false};
        ParseOne(Parser, blackbox);
        BlackBox = blackbox;
        return true;
    }

    if (token == "fullphysics")
    {
        ParseOne(Parser, FullPhysics);
        return true;
    }

    if (token == "physics.sleepheld")
    {
        ParseOne(Parser, physics_sleepheld);
        return true;
    }

    if (token == "physics.snow")
    {
        ParseOne(Parser, physics_snow);
        return true;
    }

    for (auto const &parameter : weather_physics::bool_parameters)
    {
        if (token == parameter.key)
        {
            ParseOne(Parser, physics_weather.*parameter.member);
            return true;
        }
    }
    for (auto const &parameter : weather_physics::float_parameters)
    {
        if (token == parameter.key)
        {
            auto &value{physics_weather.*parameter.member};
            ParseOne(Parser, value);
            value = std::clamp(value, parameter.minimum, parameter.maximum);
            return true;
        }
    }

    if (token == "physics.fixedstep")
    {
        ParseOne(Parser, physics_fixedstep);
        return true;
    }

    if (token == "physics.roadlod")
    {
        ParseOne(Parser, physics_roadlod);
        return true;
    }

    if (token == "physics.roadsimple")
    {
        ParseOne(Parser, physics_roadsimple);
        return true;
    }

    if (token == "physics.parallelupdate")
    {
        ParseOne(Parser, physics_parallelupdate);
        return true;
    }

    if (token == "physics.lod")
    {
        ParseOne(Parser, physics_lod);
        return true;
    }

    if (token == "physics.pipewake")
    {
        ParseOne(Parser, physics_pipewake);
        return true;
    }

    if (token == "performance.multithreading")
    {
        ParseOne(Parser, performance_multithreading);
        return true;
    }

    if (token == "enabletraction")
    {
        ParseOne(Parser, bEnableTraction);
        return true;
    }

    if (token == "loadtraction")
    {
        ParseOne(Parser, bLoadTraction);
        return true;
    }

    if (token == "friction")
    {
        ParseOne(Parser, fFriction, 1, false);
        return true;
    }

    if (token == "livetraction")
    {
        ParseOne(Parser, bLiveTraction);
        return true;
    }

    if (token == "newaircouplers")
    {
        ParseOne(Parser, bnewAirCouplers);
        return true;
    }

    if (token == "movelight")
    {
        ParseOne(Parser, fMoveLight, 1, false);

        if (fMoveLight == 0.f)
        {
            fMoveLight = static_cast<float>(yearDayToday());
        }

        simulation::Environment.compute_season(static_cast<int>(fMoveLight));
        return true;
    }

    if (token == "scenario.date")
    {
        // the day the simulation goes on, DD.MM, or today: as movelight, given as a date
        std::string date;
        ParseOne(Parser, date, 1, false);
        if (auto const yearday{year_day_of(date)}; yearday.has_value())
        {
            ScenarioDate = date;
            fMoveLight = (*yearday > 0 ? static_cast<float>(*yearday) : static_cast<float>(yearDayToday()));
            simulation::Environment.compute_season(static_cast<int>(fMoveLight));
        }
        else
            ErrorLog("Bad config: scenario.date \"" + date + "\" isn't a date DD.MM, nor today");
        return true;
    }

    if (token == "seasons.wintertextures")
    {
        ParseOne(Parser, WinterTextures, 1, false);
        simulation::Environment.compute_season(static_cast<int>(fMoveLight));
        return true;
    }

    if (token == "seasons.editorsummer")
    {
        ParseOne(Parser, EditorSummerTextures, 1, false);
        return true;
    }

    if (token == "weather.mode")
    {
        std::string mode;
        ParseOne(Parser, mode, 1, false);
        using enum weather_mode;
        WeatherMode = scenery;
        if (mode == "manual")
            WeatherMode = manual;
        else if (mode == "auto")
            WeatherMode = automatic;
        else if (mode == "preset")
            WeatherMode = preset;
        else if (mode == "live")
            WeatherMode = live;
        return true;
    }

    if (token == "weather.preset")
    {
        ParseOne(Parser, WeatherPreset, 1, false);
        return true;
    }

    if (token == "weather.scenerymodel")
    {
        ParseOne(Parser, WeatherSceneryModel);
        return true;
    }

    if (token == "weather.live.locktime")
    {
        ParseOne(Parser, WeatherLiveLockTime);
        return true;
    }

    if (token == "weather.live.interval")
    {
        ParseOne(Parser, WeatherLiveInterval);
        WeatherLiveInterval = std::clamp(WeatherLiveInterval, 60.f, 300.f);
        return true;
    }

    if (token == "weather.manual")
    {
        // the body of a weather section, as a scenery has it, up to endweather
        WeatherManual.clear();
        for (;;)
        {
            Parser.getTokens(1, false);
            std::string entry;
            Parser >> entry;
            if (entry.empty() || entry == "endweather")
                break;
            WeatherManual.emplace_back(entry);
        }
        return true;
    }

    if (token == "scenario.time.override")
    {
        Parser.getTokens(1, false);

        std::string value;
        Parser >> value;

        std::istringstream stream(value);

        if (value.find(':') != std::string::npos)
        {
            float hours = 0.f;
            float minutes = 0.f;
            char sep = '\0';

            stream >> hours >> sep >> minutes;
            ScenarioTimeOverride = hours + minutes / 60.0f;
        }
        else
        {
            stream >> ScenarioTimeOverride;
        }

        ScenarioTimeOverride = std::clamp(ScenarioTimeOverride, 0.f, 24 * 1439 / 1440.f);
        return true;
    }

    if (token == "scenario.time.offset")
    {
        ParseOne(Parser, ScenarioTimeOffset, 1, false);
        return true;
    }

    if (token == "scenario.time.current")
    {
        ParseOne(Parser, ScenarioTimeCurrent, 1, false);
        return true;
    }

    if (token == "scenario.weather.temperature")
    {
        ParseOneClamped(Parser, AirTemperature, -15.f, 45.f);
        return true;
    }

    if (token == "smoothtraction")
    {
        Parser.getTokens(); // no longer used, the value is read past
        return true;
    }

    if (token == "catenary.procedural")
    {
        ParseOne(Parser, CatenaryProcedural);
        return true;
    }

    if (token == "catenary.solidrange")
    {
        // zasięg rysowania przewodów sieci trakcyjnej jako brył [m]; 0 wyłącza
        ParseOne(Parser, CatenarySettings.solid_range);
        CatenarySettings.solid_range = std::clamp(CatenarySettings.solid_range, 0.f, 2000.f);
        return true;
    }

    if (token == "splinefidelity")
    {
        float splinefidelity = 0.f;
        ParseOne(Parser, splinefidelity);
        SplineFidelity = std::clamp(splinefidelity, 1.f, 4.f);
        return true;
    }

    if (token == "sleeperdistance")
    {
        float sleeperdistance = 0.f;
        ParseOne(Parser, sleeperdistance);
        // negative values disable the cap; we clamp at 0 so 0 means "do not render sleepers"
        SleeperDistance = std::max(0.f, sleeperdistance);
        return true;
    }

    if (token == "sleepers3d")
    {
        // model of the sleepers and switch timbers, put together from its submodels begin, main and end; none: no such sleepers
        ParseOne(Parser, Sleepers3D);
        if (Sleepers3D == "none")
        {
            Sleepers3D.clear();
        }
        return true;
    }

    if (token == "sleepers3dbed")
    {
        // the ballast under the tracks with 3D sleepers; no: the sleepers are laid on the ground alone
        ParseOne(Parser, Sleepers3DBed);
        return true;
    }

    if (token == "sleepers3dplain")
    {
        // model, skin and the height of the rail seat of the sleepers of a track running alone, square to it; none: the timbers of sleepers3d there too
        Parser.getTokens(3, false);
        Parser >> Sleepers3DPlain >> Sleepers3DPlainSkin >> Sleepers3DPlainSeat;
        if (Sleepers3DPlain == "none")
        {
            Sleepers3DPlain.clear();
        }
        if (Sleepers3DPlainSkin == "none")
        {
            Sleepers3DPlainSkin.clear();
        }
        return true;
    }

    if (token == "createswitchtrackbeds")
    {
        ParseOne(Parser, CreateSwitchTrackbeds);
        return true;
    }

    if (token == "frogs")
    {
        // yes: the rails of the plain tracks and of the switches cut where they cross other rails
        ParseOne(Parser, Frogs);
        return true;
    }

    if (token == "timespeed")
    {
        ParseOne(Parser, default_timespeed, 1, false);
        fTimeSpeed = default_timespeed;
        return true;
    }

    if (token == "deltaoverride")
    {
        float deltaoverride = 0.f;
        ParseOne(Parser, deltaoverride, 1, false);

        if (deltaoverride > 0.f)
            Timer::set_delta_override(1.0f / deltaoverride);
        return true;
    }

    if (token == "latitude")
    {
        ParseOne(Parser, fLatitudeDeg, 1, false);
        return true;
    }

    if (token == "convertmodels")
    {
        ParseOne(Parser, iConvertModels, 1, false);
        return true;
    }

    if (token == "models.asyncload")
    {
        ParseOne(Parser, modelsAsyncLoad);
        return true;
    }

    if (token == "convertindexrange")
    {
        ParseOne(Parser, iConvertIndexRange, 1, false);
        return true;
    }

    if (token == "file.binary.terrain")
    {
        ParseOne(Parser, file_binary_terrain, 1, false);
        return true;
    }

    if (token == "file.loadcache")
    {
        ParseOne(Parser, file_loadcache, 1, false);
        return true;
    }

    if (token == "file.openahead")
    {
        ParseOne(Parser, file_open_ahead, 1, false);
        return true;
    }

    if (token == "world.binary")
    {
        ParseOne(Parser, world_binary, 1, false);
        return true;
    }
    if (token == "world.binary.standalone")
    {
        ParseOne(Parser, world_binary_standalone, 1, false);
        return true;
    }
    if (token == "world.prefab.records")
    {
        ParseOne(Parser, world_prefab_records, 1, false);
        return true;
    }
    if (token == "world.load.records")
    {
        ParseOne(Parser, world_load_records, 1, false);
        return true;
    }
    if (token == "world.load.tiles")
    {
        ParseOne(Parser, world_load_tiles, 1, false);
        return true;
    }
    if (token == "world.terrain")
    {
        ParseOne(Parser, world_terrain, 1, false);
        return true;
    }
    if (token == "world.streaming")
    {
        ParseOne(Parser, world_streaming, 1, false);
        return true;
    }
    if (token == "world.terrain.heights")
    {
        ParseOne(Parser, world_terrain_heights, 1, false);
        return true;
    }
    if (token == "world.terrain.prefabs")
    {
        ParseOne(Parser, world_terrain_prefabs, 1, false);
        return true;
    }
    if (token == "gfx.terrain.far")
    {
        ParseOne(Parser, gfx_terrain_far, 1, false);
        return true;
    }
    if (token == "world.source")
    {
        ParseOne(Parser, world_source, 1, false);
        return true;
    }
    if (token == "world.source.read")
    {
        ParseOne(Parser, world_source_read, 1, false);
        return true;
    }
    if (token == "world.regions")
    {
        ParseOne(Parser, world_regions, 1, false);
        return true;
    }
    if (token == "world.regions.release")
    {
        ParseOne(Parser, world_regions_release, 1, false);
        return true;
    }
    if (token == "world.chunks")
    {
        ParseOne(Parser, world_chunks, 1, false);
        return true;
    }

    if (token == "world.planet")
    {
        ParseOne(Parser, world_planet, 1, false);
        return true;
    }

    if (token == "world.planet.radius")
    {
        Parser.getTokens(1, false);
        Parser >> world_planet_radius;
        // a sphere smaller than a kilometre has its tracks bend more than the physics expects; 0 is the ellipsoid
        if (world_planet_radius < 1000.0)
            world_planet_radius = 0.0;
        return true;
    }

    if (token == "world.planet.ecef")
    {
        ParseOne(Parser, world_planet_ecef, 1, false);
        return true;
    }

    if (token == "sky.cameraplace")
    {
        ParseOne(Parser, sky_camera_place, 1, false);
        return true;
    }

    if (token == "file.binary.terrain.checksum")
    {
        // off, simple or full; anything else leaves the setting as it was
        std::string mode;
        ParseOne(Parser, mode, 1, true);
        if (mode == "off")
            file_binary_terrain_checksum = 0;
        else if (mode == "simple")
            file_binary_terrain_checksum = 1;
        else if (mode == "full")
            file_binary_terrain_checksum = 2;
        return true;
    }

    if (token == "inactivepause")
    {
        ParseOne(Parser, bInactivePause);
        return true;
    }

    if (token == "slowmotion")
    {
        Parser.getTokens(1, false); // no longer used, the value is read past
        return true;
    }

    if (token == "fpsaverage")
    {
        ParseOne(Parser, fFpsAverage, 1, false);
        return true;
    }

    if (token == "fpsdeviation")
    {
        ParseOne(Parser, fFpsDeviation, 1, false);
        return true;
    }

    if (token == "brakestep")
    {
        ParseOne(Parser, fBrakeStep, 1, false);
        return true;
    }

    if (token == "brakespeed")
    {
        ParseOne(Parser, brake_speed, 1, false);
        return true;
    }

    if (token == "joinduplicatedevents")
    {
        ParseOne(Parser, bJoinEvents);
        return true;
    }

    if (token == "hiddenevents")
    {
        ParseOne(Parser, iHiddenEvents, 1, false);
        return true;
    }

    if (token == "ai.signalscope")
    {
        ParseOne(Parser, AISignalScope, 1, false);
        return true;
    }

    if (token == "ai.powerlessahead")
    {
        ParseOne(Parser, AIPowerlessAhead, 1, false);
        return true;
    }

    if (token == "ai.trainman")
    {
        ParseOne(Parser, AITrainman, 1, false);
        return true;
    }

    if (token == "driverfigure.followsdirection")
    {
        ParseOne(Parser, DriverFigureFollowsDirection, 1, false);
        return true;
    }

    if (token == "ai.brakesetting.cw1")
    {
        ParseOne(Parser, AIBrakeSettingCw1, 1, false);
        return true;
    }

    if (token == "pause")
    {
        // any of the words for yes, as in the other entries
        bool value{false};
        ParseOne(Parser, value);
        iPause |= value ? 1 : 0;
        return true;
    }

    if (token == "priorityloadtext3d")
    {
        std::string value;
        ParseOne(Parser, value, 1);
        priorityLoadText3D = value == "yes";
        return true;
    }

    if (token == "modelformat")
    {
        // ng3d: a model with an .ng3d file beside its .e3d / .t3d is loaded from it; legacy: the .ng3d files are left alone
        std::string value;
        ParseOne(Parser, value, 1);
        modelformat_eu07m = value == "ng3d";
        return true;
    }

    if (token == "modelstreaming")
    {
        // yes: the geometry of the larger scenery models of .ng3d files is read when they're about to be drawn
        ParseOne(Parser, modelstreaming);
        return true;
    }

    if (token == "modelstreaming.minsize")
    {
        ParseOneClamped(Parser, modelstreaming_minsize, 0, 1 << 20);
        return true;
    }

    if (token == "modelstreaming.evictafter")
    {
        ParseOneClamped(Parser, modelstreaming_evictafter, 1.f, 3600.f);
        return true;
    }

    if (token == "modelstreaming.budget")
    {
        ParseOneClamped(Parser, modelstreaming_budget, 0, 1 << 20);
        return true;
    }

    if (token == "fpslimit")
    {
        float fpslimit = 0.f;
        ParseOne(Parser, fpslimit, 1);

        if (fpslimit > 0.f)
            minframetime = std::chrono::duration<float>(1.0f / fpslimit);
        return true;
    }

    if (token == "randomseed")
    {
        std::string text;
        ParseOne(Parser, text);
        // nothing after the key gives no seed; anything else does, 0 too
        if (auto const seed{seed_given(text)}; seed.has_value())
        {
            Global.random_seed = *seed;
            Global.random_seed_given = true;
        }
        return true;
    }

    if (token == "map.manualswitchcontrol")
    {
        ParseOne(Parser, map_manualswitchcontrol, 1);
        return true;
    }

    if (token == "map.highlightdistance")
    {
        ParseOne(Parser, map_highlight_distance, 1);
        return true;
    }

    if (token == "crashdamage")
    {
        ParseOne(Parser, crash_damage, 1);
        return true;
    }

    if (token == "physics.trackbuckling")
    {
        // off, scenery: the buckles of the scenery and its events, auto: also by the temperature of the rails
        std::string mode;
        ParseOne(Parser, mode, 1);
        using enum track_buckling_mode;
        if (mode == "off" || mode == "no")
            track_buckling = off;
        else if (mode == "auto")
            track_buckling = automatic;
        else
            track_buckling = scenery;
        return true;
    }

    if (token == "couplerphysics")
    {
        // yes: the player's train and the trains it closes in on, all: every train
        std::string scope;
        ParseOne(Parser, scope, 1);
        coupler_physics_all = scope == "all";
        coupler_physics = coupler_physics_all || scope == "yes" || scope == "true" || scope == "1";
        return true;
    }

    if (token == "physics.derailment")
    {
        // new (the default): the physical criteria (physics/derailment.h), old: the legacy draw, off: no derailment
        // from the speed, monitor: the legacy draw, and the criteria to the log
        std::string model;
        ParseOne(Parser, model, 1);
        derailment = derailment_model_of(model);
        return true;
    }

    if (token == "physics.derailment.trustlimits")
    {
        ParseOne(Parser, derailment_trust_limits, 1);
        return true;
    }

    if (token == "physics.derailment.runthrough")
    {
        ParseOne(Parser, derailment_run_through_damage, 1);
        return true;
    }

    if (token == "physics.trackcheck")
    {
        ParseOne(Parser, track_check, 1);
        return true;
    }

    if (token == "physics.collisions.flank")
    {
        ParseOne(Parser, collisions_flank, 1);
        return true;
    }

    if (token == "physics.collisions.road")
    {
        ParseOne(Parser, collisionsRoad, 1);
        return true;
    }

    if (token == "physics.collisions.road.junctions")
    {
        ParseOne(Parser, collisionsRoadJunctions, 1);
        return true;
    }

    if (token == "physics.collisions.road.yield")
    {
        ParseOne(Parser, collisionsRoadYield, 1);
        return true;
    }

    if (token == "physics.collisions")
    {
        // new: the crush of the ends past the buffers (physics/collision.h), old: the legacy rule, monitor: the legacy
        // rule, and the crush to the log
        std::string model;
        ParseOne(Parser, model, 1);
        collisions = collision_model_of(model);
        return true;
    }

    if (token == "physics.parallelchecks")
    {
        ParseOne(Parser, physics_parallelchecks);
        return true;
    }

    if (token == "physics.bufferstops")
    {
        // marked: the track ends the scenery marks as buffer stops, auto: those and the ends with a model of a stop,
        // off: none (physics/bufferstop.h)
        std::string mode;
        ParseOne(Parser, mode, 1);
        buffer_stops = bufferstop_mode_of(mode);
        return true;
    }

    if (token == "controlcoupling.enginecheck")
    {
        ParseOne(Parser, control_coupling_engine_check, 1);
        return true;
    }

    return false;
}

bool global_settings::ConfigParseUI(cParser& Parser, std::string_view const token)
{
    if (token == "uitextcolor")
    {
        Parser.getTokens(3, false);
        Parser >> UITextColor.r >> UITextColor.g >> UITextColor.b;
        UITextColor = glm::clamp(UITextColor, 0.f, 255.f);
        UITextColor = UITextColor / 255.f;
        UITextColor.a = 1.f;
        return true;
    }

    if (token == "ui.bg.opacity")
    {
        ParseOneClamped(Parser, UIBgOpacity, 0.f, 1.f);
        return true;
    }

    if (token == "ui.fontsize")
    {
        ParseOne(Parser, ui_fontsize, 1);
        return true;
    }

    if (token == "ui.scale")
    {
        ParseOne(Parser, ui_scale, 1);
        return true;
    }

    if (token == "ui.timetable.dark")
    {
        ParseOne(Parser, ui_timetable_dark, 1);
        return true;
    }

    if (token == "ui.viewports")
    {
        ParseOne(Parser, ui_viewports, 1);
        return true;
    }

    if (token == "gui.defaultwindows")
    {
        ParseOne(Parser, gui_defaultwindows, 1);
        return true;
    }

    if (token == "gui.showtranscripts")
    {
        ParseOne(Parser, gui_showtranscripts, 1);
        return true;
    }

    if (token == "gui.trainingdefault")
    {
        ParseOne(Parser, gui_trainingdefault, 1);
        return true;
    }

    return false;
}

bool global_settings::ConfigParseScriptScreens(cParser& Parser, std::string_view const token)
{
    if (token == "luascreens.enabled")
    {
        ParseOne(Parser, luascreens_enabled, 1);
        return true;
    }

    // the scenery scripts (lua in the .scn) with all of LuaJIT's libraries, for a scenery that needs io, ffi or
    // require: they then reach files and programs as the player does. from eu07.ini only: a config block of the
    // scenery doesn't change it (utilities/inionlysettings.h)
    if (token == "lua.fulllibraries")
    {
        ParseOne(Parser, lua_fulllibraries, 1);
        return true;
    }

    if (token == "wasm.enabled")
    {
        ParseOne(Parser, wasm_enabled, 1);
        return true;
    }

    // wasm.cabframes and wasm.externalframes: the first names of the keys, from before the Lua screens
    if (token == "screens.cabframes" || token == "wasm.cabframes")
    {
        ParseOneClamped(Parser, screens_cabframes, 1, 1000);
        return true;
    }

    if (token == "screens.externalframes" || token == "wasm.externalframes")
    {
        ParseOneClamped(Parser, screens_externalframes, 1, 1000);
        return true;
    }

    if (token == "screens.gpupost")
    {
        ParseOne(Parser, screens_gpupost, 1);
        return true;
    }

    if (token == "screens.display")
    {
        ParseOne(Parser, screensDisplay, 1);
        return true;
    }

    return false;
}

bool global_settings::ConfigParsePython(cParser& Parser, std::string_view const token)
{
    if (token == "python.enabled")
    {
        ParseOne(Parser, python_enabled, 1);
        return true;
    }

    if (token == "python.updatetime")
    {
        ParseOne(Parser, PythonScreenUpdateRate);
        return true;
    }

    if (token == "python.displaywindows")
    {
        ParseOne(Parser, python_displaywindows, 1);
        return true;
    }

    if (token == "python.threadedupload")
    {
        ParseOne(Parser, python_threadedupload, 1);
        return true;
    }

    if (token == "python.sharectx")
    {
        ParseOne(Parser, python_sharectx, 1);
        return true;
    }

    if (token == "python.uploadmain")
    {
        ParseOne(Parser, python_uploadmain, 1);
        return true;
    }

    if (token == "python.fpslimit")
    {
        float fpslimit = 0.f;
        ParseOne(Parser, fpslimit, 1);

        if (fpslimit > 0.f)
            python_minframetime = std::chrono::duration<float>(1.0f / fpslimit);
        return true;
    }

    if (token == "python.vsync")
    {
        ParseOne(Parser, python_vsync, 1);
        return true;
    }

    if (token == "python.mipmaps")
    {
        ParseOne(Parser, python_mipmaps, 1);
        return true;
    }

    if (token == "python.viewport")
    {
        Parser.getTokens(8, false);

        pythonviewport_config conf;
        Parser >> conf.surface >> conf.monitor
               >> conf.size.x >> conf.size.y
               >> conf.offset.x >> conf.offset.y
               >> conf.scale.x >> conf.scale.y;

        python_viewports.push_back(conf);
        return true;
    }

    return false;
}

bool global_settings::ConfigParseNetwork(cParser& Parser, std::string_view const token)
{
    if (token == "network.server")
    {
        Parser.getTokens(2);

        std::string backend;
        std::string conf;
        Parser >> backend >> conf;

        network_servers.emplace_back(backend, conf);
        return true;
    }

    if (token == "network.client")
    {
        Parser.getTokens(2);

        network_client.emplace();
        Parser >> network_client->first >> network_client->second;
        return true;
    }

    return false;
}

bool global_settings::ConfigParseHardware(cParser& Parser, std::string_view const token)
{
    if (token == "feedbackmode")
    {
        ParseOne(Parser, iFeedbackMode, 1, false);
        return true;
    }

    if (token == "feedbackport")
    {
        ParseOne(Parser, iFeedbackPort, 1, false);
        return true;
    }

    if (token == "remotetimetable.port")
    {
        ParseOne(Parser, remoteTimetablePort, 1, false);
        return true;
    }

    if (token == "multiplayer")
    {
        ParseOne(Parser, iMultiplayer, 1, false);
        return true;
    }

    if (token == "isolatedtrainnumber")
    {
        ParseOne(Parser, bIsolatedTrainName, 1, false);
        return true;
    }

    if (token == "motiontelemetry")
    {
        Parser.getTokens(8);
        Global.motiontelemetry_conf.enable = true;
        Parser >> Global.motiontelemetry_conf.proto
               >> Global.motiontelemetry_conf.address
               >> Global.motiontelemetry_conf.port
               >> Global.motiontelemetry_conf.updatetime
               >> Global.motiontelemetry_conf.includegravity
               >> Global.motiontelemetry_conf.fwdposbased
               >> Global.motiontelemetry_conf.latposbased
               >> Global.motiontelemetry_conf.axlebumpscale;
        return true;
    }

    if (token == "vr.enabled")
    {
        ParseOne(Parser, vr, 1);
        return true;
    }

    if (token == "vr.backend")
    {
        // of the time there was openvr: there's only openxr to choose now
        Parser.getTokens();
        return true;
    }

#ifdef WITH_UART
    if (token == "uart")
    {
        uart_conf.enable = true;
        Parser.getTokens(3, false);
        Parser >> uart_conf.port
               >> uart_conf.baud
               >> uart_conf.updatetime;
        return true;
    }

    if (token == "uarttune")
    {
        Parser.getTokens(18);
        Parser >> uart_conf.mainbrakemin >> uart_conf.mainbrakemax
               >> uart_conf.localbrakemin >> uart_conf.localbrakemax
               >> uart_conf.tankmax >> uart_conf.tankuart
               >> uart_conf.pipemax >> uart_conf.pipeuart
               >> uart_conf.brakemax >> uart_conf.brakeuart
               >> uart_conf.pantographmax >> uart_conf.pantographuart
               >> uart_conf.hvmax >> uart_conf.hvuart
               >> uart_conf.currentmax >> uart_conf.currentuart
               >> uart_conf.lvmax >> uart_conf.lvuart;
        return true;
    }

    if (token == "uarttachoscale")
    {
        ParseOne(Parser, uart_conf.tachoscale, 1);
        return true;
    }

    if (token == "uartfeature")
    {
        Parser.getTokens(1);

        if (std::string const firstToken = Parser.peek(); firstToken.find('|') != std::string::npos || firstToken == "none" || uartfeatures_map.contains(firstToken))
        {
            for (auto const &[name, enabled] : uartfeatures_map)
            {
                *enabled = false;
            }

            std::string key;
            std::stringstream firstTokenStream(firstToken);

            while (!firstTokenStream.eof())
            {
                std::getline(firstTokenStream, key, '|');

                if (uartfeatures_map.contains(key))
                {
                    *uartfeatures_map[key] = true;
                }
            }
        }
        else
        {
            Parser >> uart_conf.mainenable;
            Parser.getTokens(3);
            Parser >> uart_conf.scndenable
                   >> uart_conf.trainenable
                   >> uart_conf.localenable;
        }

        return true;
    }

    if (token == "uartdebug")
    {
        ParseOne(Parser, uart_conf.debug, 1);
        return true;
    }

    if (token == "uartmainpercentage")
    {
        ParseOne(Parser, uart_conf.mainpercentage, 1);
        return true;
    }
#endif

#ifdef WITH_HARDWARE_PROTOCOL_V2
    // hardware protocol v2 (uart v2). the legacy uart entries above keep working unchanged, both
    // protocols may be used at the same time as long as they don't share a port
    if (token == "uart2")
    {
        Parser.getTokens(2, false);
        hardware::serial_link_config link;
        Parser >> link.port
               >> link.baud;
        if (false == link.port.empty())
        {
            hardware_conf.serial_links.emplace_back(link);
        }
        return true;
    }

    if (token == "uart2framesize")
    {
        auto framesize = static_cast<int>(hardware_conf.frame_size);
        ParseOneClamped(Parser, framesize, static_cast<int>(hardware::protocol_frame_size_min), static_cast<int>(hardware::protocol_frame_size_max));
        hardware_conf.frame_size = static_cast<std::size_t>(framesize);
        return true;
    }

    if (token == "uart2heartbeat")
    {
        ParseOneClamped(Parser, hardware_conf.heartbeat_interval_ms, 50, 10000);
        return true;
    }

    if (token == "uart2timeout")
    {
        ParseOneClamped(Parser, hardware_conf.heartbeat_timeout_count, 2, 100);
        return true;
    }

    if (token == "uart2ratelimit")
    {
        // a limit below 1 would refuse every frame, the greeting of the device included
        ParseOneClamped(Parser, hardware_conf.max_frames_per_second, 1, 1000000);
        ParseOneClamped(Parser, hardware_conf.max_payload_bytes_per_second, 1024, 1000000000);
        ParseOneClamped(Parser, hardware_conf.max_commands_per_second, 1, 1000000);
        return true;
    }

    if (token == "uart2pollinterval")
    {
        ParseOneClamped(Parser, hardware_conf.poll_interval_ms, 1, 100);
        return true;
    }

    if (token == "uart2reconnect")
    {
        ParseOneClamped(Parser, hardware_conf.reconnect_interval, 0.1f, 60.0f);
        return true;
    }

    if (token == "uart2debug")
    {
        ParseOne(Parser, hardware_conf.debug, 1);
        return true;
    }

    if (token == "uart2debugframes")
    {
        ParseOne(Parser, hardware_conf.debug_frames, 1);
        return true;
    }
#endif

#ifdef WITH_ZMQ
    if (token == "zmq.address")
    {
        ParseOne(Parser, zmq_address, 1);
        return true;
    }
#endif

#ifdef USE_EXTCAM_CAMERA
    if (token == "extcam.cmd")
    {
        ParseOne(Parser, extcam_cmd, 1);
        return true;
    }

    if (token == "extcam.rec")
    {
        ParseOne(Parser, extcam_rec, 1);
        return true;
    }

    if (token == "extcam.res")
    {
        Parser.getTokens(2);
        Parser >> extcam_res.x >> extcam_res.y;
        return true;
    }
#endif

    return false;
}

namespace
{

// the value of "debuglog"
int writeLogLevel(std::string const &value)
{
    if (value == "yes")
        return 3;
    if (value == "no")
        return 0;
    return stol_def(value, 3);
}

// the number of a row of the calibration, a wrong one is the last one
int calibrationRow(cParser& parser, int const last)
{
    parser.getTokens(1, false);

    int row = 0;
    parser >> row;

    if (row < 0 || row > last)
        row = last;

    return row;
}

// the keys of the console connected to the computer: the calibration of its inputs and outputs, and its PWM outputs
bool parseConsoleHardware(global_settings& settings, cParser& parser, std::string_view const token)
{
    if (token == "calibratein")
    {
        int const in = calibrationRow(parser, 5);

        parser.getTokens(4, false);
        parser >> settings.fCalibrateIn[in][0]
               >> settings.fCalibrateIn[in][1]
               >> settings.fCalibrateIn[in][2]
               >> settings.fCalibrateIn[in][3];

        settings.fCalibrateIn[in][4] = 0.0;
        settings.fCalibrateIn[in][5] = 0.0;
        return true;
    }

    if (token == "calibrate5din")
    {
        int const in = calibrationRow(parser, 5);

        parser.getTokens(6, false);
        parser >> settings.fCalibrateIn[in][0]
               >> settings.fCalibrateIn[in][1]
               >> settings.fCalibrateIn[in][2]
               >> settings.fCalibrateIn[in][3]
               >> settings.fCalibrateIn[in][4]
               >> settings.fCalibrateIn[in][5];
        return true;
    }

    if (token == "calibrateout")
    {
        int const out = calibrationRow(parser, 6);

        parser.getTokens(4, false);
        parser >> settings.fCalibrateOut[out][0]
               >> settings.fCalibrateOut[out][1]
               >> settings.fCalibrateOut[out][2]
               >> settings.fCalibrateOut[out][3];

        settings.fCalibrateOut[out][4] = 0.0;
        settings.fCalibrateOut[out][5] = 0.0;
        return true;
    }

    if (token == "calibrate5dout")
    {
        int const out = calibrationRow(parser, 6);

        parser.getTokens(6, false);
        parser >> settings.fCalibrateOut[out][0]
               >> settings.fCalibrateOut[out][1]
               >> settings.fCalibrateOut[out][2]
               >> settings.fCalibrateOut[out][3]
               >> settings.fCalibrateOut[out][4]
               >> settings.fCalibrateOut[out][5];
        return true;
    }

    if (token == "calibrateoutmaxvalues")
    {
        parser.getTokens(7, false);
        parser >> settings.fCalibrateOutMax[0]
               >> settings.fCalibrateOutMax[1]
               >> settings.fCalibrateOutMax[2]
               >> settings.fCalibrateOutMax[3]
               >> settings.fCalibrateOutMax[4]
               >> settings.fCalibrateOutMax[5]
               >> settings.fCalibrateOutMax[6];
        return true;
    }

    if (token == "calibrateoutdebuginfo")
    {
        ParseOne(parser, settings.iCalibrateOutDebugInfo, 1, false);
        return true;
    }

    if (token == "pwm")
    {
        parser.getTokens(2, false);

        int pwm_out = 0;
        int pwm_no = 0;
        parser >> pwm_out >> pwm_no;

        if (false == set_pwm_channel(settings.iPoKeysPWM, pwm_out, pwm_no))
            ErrorLog(std::format("Bad config: pwm {} {} passed over, both numbers go from 0 to {}", pwm_out, pwm_no, std::size(settings.iPoKeysPWM) - 1));
        return true;
    }

    return false;
}
} // namespace

bool global_settings::ConfigParseDebug(cParser& Parser, std::string_view const token)
{
    if (token == "debugmode")
    {
        ParseOne(Parser, DebugModeFlag);
        return true;
    }

    if (token == "debug.memorystats")
    {
        ParseOne(Parser, debug_memorystats);
        return true;
    }

    if (token == "debug.perflog")
    {
        ParseOne(Parser, debug_perflog);
        return true;
    }

    if (token == "debuglog")
    {
        std::string value;
        ParseOne(Parser, value);
        iWriteLogEnabled = writeLogLevel(value);
        return true;
    }

    if (token == "multiplelogs")
    {
        ParseOne(Parser, MultipleLogs);
        return true;
    }

    if (token == "crashdump.full")
    {
        ParseOne(Parser, crashdump_full);
        return true;
    }

    if (token == "gpu.policy")
    {
        ParseOne(Parser, gpu_policy);
        return true;
    }

    if (token == "crashdump.wer")
    {
        ParseOne(Parser, crashdump_wer);
        return true;
    }

    if (token == "showsystemconsole")
    {
        ParseOne(Parser, ShowSystemConsole);
        return true;
    }

    if (token == "shakefactor")
    {
        ParseOne(Parser, ShakingMultiplierBF);
        ParseOne(Parser, ShakingMultiplierRL);
        ParseOne(Parser, ShakingMultiplierUD);
        return true;
    }

    if (token == "logs.filter")
    {
        ParseOne(Parser, DisabledLogTypes);
        return true;
    }

    if (token == "logs.filecase")
    {
        ParseOne(Parser, FileCaseLog);
        return true;
    }

    if (token == "rollfix")
    {
        ParseOne(Parser, bRollFix);
        return true;
    }

    if (token == "loadinglog")
    {
        ParseOne(Parser, loading_log, 1);
        return true;
    }

    if (token == "captureonstart")
    {
        ParseOne(Parser, captureonstart, 1);
        return true;
    }

    if (token == "ddsupperorigin")
    {
        ParseOne(Parser, dds_upper_origin, 1);
        return true;
    }

    return parseConsoleHardware(*this, Parser, token);
}

namespace
{
// puts back what a config block of a scenery doesn't change, and logs the keys it gave of them
void restoreIniOnly(global_settings &Settings, std::optional<ini_only_settings> const &IniOnly)
{
    if (false == IniOnly.has_value())
        return;
    // put back before FinalizeConfig() acts on them (feedbackmode)
    for (auto const key : IniOnly->restore(Settings))
    {
        ErrorLog("scenery config: \"" + std::string(key) + "\" is read from eu07.ini only, ignored");
    }
}

// the keys of the parser up to its end or endconfig, each read from the words after it
void parseKeys(global_settings &Settings, cParser &Parser)
{
    std::string token;
    do
    {
        token.clear();
        Parser.getTokens();
        Parser >> token;

        if (token.empty() || token == "endconfig")
            break;

        static_cast<void>(Settings.ConfigParseKey(Parser, token));
    } while (true);
}
} // namespace

void global_settings::ConfigParse(cParser& Parser, config_source const Source)
{
    // what a scenery doesn't change, kept before its keys are read
    std::optional<ini_only_settings> const inionly{Source == config_source::scenery ? std::make_optional<ini_only_settings>(*this) : std::nullopt};
    parseKeys(*this, Parser);
    restoreIniOnly(*this, inionly);
    FinalizeConfig();
}

void global_settings::ConfigParseScenery(std::span<config_setting const> const Settings)
{
    std::optional<ini_only_settings> const inionly{std::in_place, *this};
    // the keys and their values in their order, the words of the block: a key reads the words after it whichever setting of the record
    // holds them, as it reads them in the block
    auto const words{scenario_values::ConfigText(Settings)};
    cParser parser{words, cParser::buffer_TEXT};
    parseKeys(*this, parser);
    restoreIniOnly(*this, inionly);
    FinalizeConfig();
}

bool global_settings::ConfigParseKey(cParser &Parser, std::string const &token)
{
    return ConfigParse_gfx(Parser, token) || ConfigParse_gfx_lamps(Parser, token) || ConfigParse_ravens(Parser, token) ||
           ConfigParse_sparrows(Parser, token) || ConfigParseGeneral(Parser, token) || ConfigParseAudio(Parser, token) ||
           ConfigParseGraphics(Parser, token) || ConfigParseInput(Parser, token) || ConfigParseSimulation(Parser, token) ||
           ConfigParseUI(Parser, token) || ConfigParsePython(Parser, token) || ConfigParseScriptScreens(Parser, token) ||
           ConfigParseNetwork(Parser, token) || ConfigParseHardware(Parser, token) || ConfigParseDebug(Parser, token) ||
           ConfigParseTest(Parser, token);
}

bool
global_settings::ConfigParse_gfx( cParser &Parser, std::string_view const Token ) {

    // GE#669: move other graphics switches here
    auto tokenparsed { true };

    if (Token == "gfx.shadows.cab.range")
    {
        Parser.getTokens(); // no longer used, the value is read past
    }
    else if (Token == "gfx.smoke")
    {
        // smoke visualization toggle
        Parser.getTokens();
        Parser >> Smoke;
    }
    else if (Token == "gfx.smoke.fidelity")
    {
        // smoke visualization fidelity
        float smokefidelity;
        Parser.getTokens();
        Parser >> smokefidelity;
        SmokeFidelity = std::clamp(smokefidelity, 1.f, 4.f);
    }
    else if (Token == "gfx.resource.sweep")
    {
        Parser.getTokens();
        Parser >> ResourceSweep;
    }
    else if (Token == "gfx.resource.move")
    {
        Parser.getTokens();
        Parser >> ResourceMove;
    }
    else if (Token == "gfx.textures.streaming")
    {
        Parser.getTokens();
        Parser >> gfx_texture_streaming;
        gfx_texture_streaming_set = true;
    }
    else if (Token == "gfx.textures.releasedistance")
    {
        // multiplier of the draw range, 0 turns the release off. textures within the draw range are never released
        Parser.getTokens();
        Parser >> gfx_texture_releasedistance;
        gfx_texture_releasedistance = (gfx_texture_releasedistance > 0.f ? std::max(gfx_texture_releasedistance, 1.f) : 0.f);
    }
    else if (Token == "gfx.reflections.framerate")
    {
        auto const updatespersecond{std::abs(Parser.getToken<double>())};
        reflectiontune.update_interval = 1.0 / updatespersecond;
    }
    else if (Token == "gfx.reflections.fidelity")
    {
        Parser.getTokens(1, false);
        Parser >> reflectiontune.fidelity;
        reflectiontune.fidelity = std::clamp(reflectiontune.fidelity, 0, 2);
    }
    else if (Token == "gfx.reflections.range_instances")
    {
        Parser.getTokens(1, false);
        Parser >> reflectiontune.range_instances;
    }
    else if (Token == "gfx.reflections.range_vehicles")
    {
        Parser.getTokens(1, false);
        Parser >> reflectiontune.range_vehicles;
    }
    else if ((Token == "gfx.framebuffer.width") || (Token == "gfx.framebuffer.height"))
    {
        // the size of the image is a part of the size of the window now (gfx.buffer.percent)
        Parser.getTokens(1, false);
        int ignored{0};
        Parser >> ignored;
        WriteLog("eu07.ini: \"" + std::string(Token) + "\" is no longer supported and was ignored, use gfx.buffer.percent");
    }
    else if (Token == "gfx.buffer.percent")
    {
        // a part of the window: 0.5 is half its width and half its height. a value over 4 is taken as percents (50: 0.5)
        Parser.getTokens(1, false);
        Parser >> gfx_buffer_scale;
        if (gfx_buffer_scale > 4.f)
        {
            gfx_buffer_scale *= 0.01f;
        }
        gfx_buffer_scale = std::clamp(gfx_buffer_scale, 0.25f, 2.f);
    }
    else if (Token == "gfx.shadowmap.enabled")
    {
        Parser.getTokens(1);
        Parser >> gfx_shadowmap_enabled;
    }
    else if (Token == "gfx.envmap.enabled")
    {
        Parser.getTokens(1);
        Parser >> gfx_envmap_enabled;
    }
    else if (Token == "gfx.lights.clustered")
    {
        Parser.getTokens(1);
        Parser >> gfx_lights_clustered;
    }
    else if (Token == "gfx.gpucull")
    {
        // yes: culled and drawn from the gpu, compare: culled on both, drawn by the cpu, anything else: cpu
        Parser.getTokens(1);
        std::string mode;
        Parser >> mode;
        gfx_gpucull = gpuCullMode(mode);
    }
    else if (Token == "gfx.gpucull.occlusion")
    {
        Parser.getTokens(1);
        Parser >> gfx_gpucull_occlusion;
    }
    else if (Token == "gfx.gpucull.occlusion.instances")
    {
        Parser.getTokens(1);
        Parser >> gfx_gpucull_occlusion_instances;
    }
    else if (Token == "gfx.depthprepass")
    {
        Parser.getTokens(1);
        Parser >> gfx_depthprepass;
    }
    else if (Token == "gfx.gpucull.multidraw")
    {
        Parser.getTokens(1);
        Parser >> gfx_gpucull_multidraw;
    }
    else if (Token == "gfx.gpucull.shadows")
    {
        Parser.getTokens(1);
        Parser >> gfx_gpucull_shadows;
    }
    else if (Token == "gfx.gpucull.reflections")
    {
        Parser.getTokens(1); // no longer used, the value is read past
    }
    else if (Token == "gfx.gpucull.shadows.headlights")
    {
        Parser.getTokens(1);
        Parser >> gfx_gpucull_shadows_headlights;
    }
    else if (Token == "gfx.gpucull.shadows.lamps")
    {
        Parser.getTokens(1);
        Parser >> gfx_gpucull_shadows_lamps;
    }
    else if (Token == "gfx.gpucull.sleepers")
    {
        Parser.getTokens(1);
        Parser >> gfx_gpucull_sleepers;
    }
    else if (Token == "gfx.gpucull.models")
    {
        Parser.getTokens(1);
        Parser >> gfx_gpucull_models;
    }
    else if (Token == "gfx.instancedlights")
    {
        Parser.getTokens(1);
        Parser >> gfx_instancedlights;
    }
    else if (Token == "gfx.skinning.gpu")
    {
        Parser.getTokens(1);
        Parser >> gfx_skinning_gpu;
    }
    else if (Token == "treegenx.share")
    {
        Parser.getTokens(1);
        Parser >> treegenx_share;
    }
    else if (Token == "treegenx.season")
    {
        Parser.getTokens(1);
        Parser >> treegenx_season;
    }
    else if (Token == "treegenx.wind")
    {
        Parser.getTokens(1);
        Parser >> treegenx_wind;
    }
    else if (Token == "treegenx.translucency")
    {
        Parser.getTokens(1);
        Parser >> treegenx_translucency;
    }
    else if (Token == "treegenx.generate")
    {
        Parser.getTokens(1);
        Parser >> treegenx_generate;
    }
    else if (Token == "treegenx.classic")
    {
        Parser.getTokens(1);
        Parser >> treegenx_classic;
    }
    else if (Token == "treegenx.classicmodels")
    {
        Parser.getTokens(1);
        Parser >> treegenxClassicModels;
    }
    else if (Token == "treegenx.shadowlod")
    {
        Parser.getTokens(1);
        Parser >> treegenx_shadowlod;
    }
    else if (Token == "treegenx.lodfade")
    {
        Parser.getTokens(1);
        Parser >> treegenx_lodfade;
    }
    else if (Token == "gfx.wind.gusts")
    {
        Parser.getTokens(1);
        Parser >> gfxWindGusts;
    }
    else if (Token == "treegenx.detail")
    {
        Parser.getTokens(1);
        Parser >> treegenxDetail;
    }
    else if (Token == "treegenx.lodrange")
    {
        Parser.getTokens(1);
        Parser >> treegenxLodRange;
        treegenxLodRange = std::clamp(treegenxLodRange, 0.1f, 1.f);
    }
    else if (Token == "gfx.gpucull.bucketrange")
    {
        Parser.getTokens(1);
        Parser >> gfx_gpucull_bucketrange;
    }
    else if (Token == "gfx.gpucull.walkcache")
    {
        Parser.getTokens(1);
        Parser >> gfx_gpucull_walkcache;
    }
    else if (Token == "gfx.geometry.shared")
    {
        Parser.getTokens(1);
        Parser >> gfx_geometry_shared;
    }
    else if (Token == "gfx.models.simplify")
    {
        Parser.getTokens(1);
        Parser >> gfx_models_simplify;
        gfx_models_simplify = std::clamp(gfx_models_simplify, 0.f, 16.f);
    }
    else if (Token == "gfx.geometry.compact")
    {
        Parser.getTokens(1);
        Parser >> gfx_geometry_compact;
    }
    else if (Token == "gfx.geometry.compact.cache")
    {
        Parser.getTokens(1);
        Parser >> gfx_geometry_compact_cache;
    }
    else if (Token == "gfx.depthprepass.scene")
    {
        Parser.getTokens(1);
        Parser >> gfx_depthprepass_scene;
    }
    else if (Token == "gfx.depthprepass.replay")
    {
        Parser.getTokens(1);
        Parser >> gfx_depthprepass_replay;
    }
    else if (Token == "gfx.grass")
    {
        Parser.getTokens(1);
        Parser >> gfx_grass;
    }
    else if (Token == "gfx.grass.classic")
    {
        Parser.getTokens(1);
        Parser >> gfx_grass_classic;
    }
    else if (Token == "gfx.grass.ground")
    {
        Parser.getTokens(1);
        Parser >> grassGround;
    }
    else if (Token == "gfx.grass.far")
    {
        Parser.getTokens(1);
        Parser >> gfx_grass_far;
    }
    else if (Token == "gfx.grass.light")
    {
        Parser.getTokens(1);
        Parser >> gfx_grass_light;
    }
    else if (Token == "gfx.grass.shade")
    {
        Parser.getTokens(1);
        Parser >> gfx_grass_shade;
    }
    else if (Token == "gfx.grass.winter")
    {
        Parser.getTokens(1);
        Parser >> grassWinter;
    }
    else if (Token == "gfx.grass.distance")
    {
        Parser.getTokens(1);
        Parser >> gfx_grass_distance;
        gfx_grass_distance = std::clamp(gfx_grass_distance, 5.f, 500.f);
    }
    else if (Token == "gfx.grass.fadedistance")
    {
        Parser.getTokens(1);
        Parser >> gfx_grass_fadedistance;
        gfx_grass_fadedistance = std::clamp(gfx_grass_fadedistance, 5.f, 600.f);
    }
    else if (Token == "gfx.grass.density")
    {
        Parser.getTokens(1);
        Parser >> gfx_grass_density;
        gfx_grass_density = std::clamp(gfx_grass_density, 0.f, 4.f);
    }
    else if (Token == "gfx.grass.crops")
    {
        Parser.getTokens(1);
        Parser >> gfx_grass_crops;
        gfx_grass_crops = std::clamp(gfx_grass_crops, 0.f, 4.f);
    }
    else if (Token == "catenary.arcing")
    {
        Parser.getTokens(1);
        Parser >> CatenaryArcing;
    }
    else if (Token == "catenary.arcing.scale")
    {
        Parser.getTokens(1);
        Parser >> CatenaryArcingScale;
        CatenaryArcingScale = std::clamp(CatenaryArcingScale, 0.f, 10.f);
    }
    else if (Token == "gfx.smoke.gpu")
    {
        Parser.getTokens(1);
        Parser >> gfx_smoke_gpu;
    }
    else if (Token == "gfx.smoke.lighting")
    {
        Parser.getTokens(1);
        Parser >> gfx_smoke_lighting;
    }
    else if (Token == "gfx.particles.soft")
    {
        Parser.getTokens(1);
        Parser >> gfx_particles_soft;
        gfx_particles_soft = std::clamp(gfx_particles_soft, 0.f, 4.f);
    }
    else if (Token == "gfx.railjoints")
    {
        Parser.getTokens(1);
        Parser >> gfx_rail_joints;
    }
    else if (Token == "gfx.catenary.snow")
    {
        Parser.getTokens(1);
        Parser >> gfx_catenary_snow;
    }
    else if (Token == "gfx.catenary.far_supports")
    {
        Parser.getTokens(1);
        Parser >> gfx_catenary_far_supports;
    }
    else if (Token == "gfx.catenary.profiled_wire")
    {
        // przewód jezdny z bliska jako profil Djp (rowki, starty spód) zamiast sześciokąta; domyślnie wyłączone
        Parser.getTokens(1);
        Parser >> CatenarySettings.profiled_wire;
    }
    else if (Token == "gfx.catenary.pole_numbers")
    {
        // tablice numerowe słupów sieci z wpisów "number" plików sieci; domyślnie włączone
        Parser.getTokens(1);
        Parser >> CatenarySettings.pole_numbers;
    }
    else if (Token == "gfx.precipitation.gpu")
    {
        Parser.getTokens(1);
        Parser >> gfx_precipitation_gpu;
    }
    else if (Token == "gfx.precipitation.flakes")
    {
        Parser.getTokens(1);
        Parser >> gfx_precipitation_flakes;
    }
    else if (Token == "gfx.precipitation.particles")
    {
        Parser.getTokens(1);
        Parser >> gfx_precipitation_particles;
        gfx_precipitation_particles = std::clamp(gfx_precipitation_particles, 0, 1 << 20);
    }
    else if (Token == "gfx.bufferstreaming")
    {
        Parser.getTokens(1);
        Parser >> gfx_bufferstreaming;
    }
    else if (Token == "gfx.lights.clusterheatmap")
    {
        Parser.getTokens(1);
        Parser >> gfx_lights_clusterheatmap;
    }
    else if (Token == "gfx.postfx.motionblur.enabled")
    {
        Parser.getTokens(1);
        Parser >> gfx_postfx_motionblur_enabled;
    }
    else if (Token == "gfx.postfx.motionblur.shutter")
    {
        Parser.getTokens(1);
        Parser >> gfx_postfx_motionblur_shutter;
    }
    else if (Token == "gfx.postfx.motionblur.format")
    {
        Parser.getTokens(1);
        std::string value;
        Parser >> value;
        if (value == "rg16f")
            gfx_postfx_motionblur_format = GL_RG16F;
        else if (value == "rg32f")
            gfx_postfx_motionblur_format = GL_RG32F;
    }
    else if (Token == "gfx.postfx.chromaticaberration.enabled")
    {
        Parser.getTokens(1);
        Parser >> gfx_postfx_chromaticaberration_enabled;
    }
    else if (Token == "gfx.format.color")
    {
        Parser.getTokens(1);
        std::string value;
        Parser >> value;
        if (value == "rgb8")
            gfx_format_color = GL_RGB8;
        else if (value == "rgb16f")
            gfx_format_color = GL_RGB16F;
        else if (value == "rgb32f")
            gfx_format_color = GL_RGB32F;
        else if (value == "r11f_g11f_b10f")
            gfx_format_color = GL_R11F_G11F_B10F;
    }
    else if (Token == "gfx.format.depth")
    {
        Parser.getTokens(1);
        std::string value;
        Parser >> value;
        if (value == "z16")
            gfx_format_depth = GL_DEPTH_COMPONENT16;
        else if (value == "z24")
            gfx_format_depth = GL_DEPTH_COMPONENT24;
        else if (value == "z32")
            gfx_format_depth = GL_DEPTH_COMPONENT32;
        else if (value == "z32f")
            gfx_format_depth = GL_DEPTH_COMPONENT32F;
    }
    else if (Token == "gfx.skiprendering")
    {
        Parser.getTokens(1);
        Parser >> gfx_skiprendering;
    }
    else if (Token == "gfx.skippipeline")
    {
        Parser.getTokens(1);
        Parser >> gfx_skippipeline;
    }
    else if (Token == "gfx.extraeffects")
    {
        Parser.getTokens(1);
        Parser >> gfx_extraeffects;
    }
    else if (Token == "gfx.usegles")
    {
        // the OpenGL ES / ANGLE path was removed; read and ignore so old eu07.ini files still load
        bool usegles{false};
        Parser.getTokens(1);
        Parser >> usegles;
        WriteLog("eu07.ini: \"gfx.usegles\" is no longer supported and was ignored");
    }
    else if (Token == "gfx.shadergamma")
    {
        Parser.getTokens(1);
        Parser >> gfx_shadergamma;
    }
    else if (Token == "gfx.retina")
    {
        Parser.getTokens(1);
        Parser >> gfxRetina;
    }
    else if (Token == "gfx.shaders.binaries")
    {
        Parser.getTokens(1);
        Parser >> gfx_shader_binaries;
    }
    else if (Token == "gfx.drawrange.factor.max")
    {
        Parser.getTokens(1);
        Parser >> gfx_distance_factor_max;
    }
    else if (Token == "gfx.shadow.angle.min")
    {
        Parser.getTokens(1);
        Parser >> gfx_shadow_angle_min;
        // variable internally uses negative values, but is presented as positive in settings
        // so it's likely it'll be supplied as positive number by external launcher
        if( gfx_shadow_angle_min > 0 ) {
            gfx_shadow_angle_min *= -1;
        }
        gfx_shadow_angle_min = std::clamp(gfx_shadow_angle_min, -1.f, -0.2f);
    }
    else if (Token == "gfx.shadow.rank.cutoff")
    {
        Parser.getTokens(1);
        Parser >> gfx_shadow_rank_cutoff;
        gfx_shadow_rank_cutoff = std::clamp(gfx_shadow_rank_cutoff, 1, 3);
    }
    else if (Token == "gfx.shadow.sdsm")
    {
        Parser.getTokens(1);
        Parser >> gfx_shadow_sdsm;
    }
    else if (Token == "gfx.shadow.cascade.interval")
    {
        Parser.getTokens(1);
        Parser >> gfx_shadow_cascade_interval;
        gfx_shadow_cascade_interval = std::clamp(gfx_shadow_cascade_interval, 1, 8);
    }
    else if (Token == "gfx.shadow.smallcasters")
    {
        Parser.getTokens(1);
        Parser >> gfx_shadow_smallcasters;
        gfx_shadow_smallcasters = std::clamp(gfx_shadow_smallcasters, 0.f, 16.f);
    }
    else if (Token == "gfx.shadow.sdsm.split")
    {
        Parser.getTokens(1);
        Parser >> gfx_shadow_sdsm_split;
        gfx_shadow_sdsm_split = std::clamp(gfx_shadow_sdsm_split, 0.f, 1.f);
    }
    else if (Token == "gfx.shadow.blend")
    {
        Parser.getTokens(1);
        Parser >> gfx_shadow_blend;
        gfx_shadow_blend = std::clamp(gfx_shadow_blend, 0.f, 0.5f);
    }
    else if (Token == "gfx.vulkan.device")
    {
        // index of the gpu in the list of the log, or a part of its name
        Parser.getTokens(1, false);
        Parser >> gfx_vulkan_device;
    }
    else if (Token == "gfx.vulkan.validation")
    {
        // no/yes, 2: also gpu-assisted
        std::string value;
        Parser.getTokens(1);
        Parser >> value;
        gfx_vulkan_validation = vulkanValidationLevel(value);
    }
    else if (Token == "gfx.vulkan.framesinflight")
    {
        Parser.getTokens(1);
        Parser >> gfx_vulkan_framesinflight;
        gfx_vulkan_framesinflight = std::clamp(gfx_vulkan_framesinflight, 2, 3);
    }
    else if (Token == "gfx.vulkan.renderthread")
    {
        Parser.getTokens(1);
        Parser >> gfx_vulkan_renderthread;
    }
    else if (Token == "gfx.threads")
    {
        // 0: the cores less two
        Parser.getTokens(1);
        Parser >> gfx_threads;
        gfx_threads = std::clamp(gfx_threads, 0, 64);
    }
    else if (Token == "gfx.vulkan.asyncresources")
    {
        Parser.getTokens(1);
        Parser >> gfx_vulkan_asyncresources;
    }
    else if (Token == "gfx.vulkan.releasetextures")
    {
        Parser.getTokens(1);
        Parser >> gfx_vulkan_releasetextures;
    }
    else if (Token == "gfx.vulkan.parallelpasses")
    {
        Parser.getTokens(1);
        Parser >> gfx_vulkan_parallelpasses;
    }
    else if (Token == "gfx.vulkan.parallelmodels")
    {
        Parser.getTokens(1);
        Parser >> gfx_vulkan_parallelmodels;
    }
    else if (Token == "gfx.vulkan.asynccompute")
    {
        Parser.getTokens(1);
        Parser >> gfx_vulkan_asynccompute;
    }
    else if (Token == "gfx.vulkan.checkpoints")
    {
        Parser.getTokens(1);
        Parser >> gfx_vulkan_checkpoints;
    }

    else if (ConfigParse_gfx_sky(Parser, Token))
    {
        // parsed
    }
    else
    {
        tokenparsed = false;
    }

    return tokenparsed;
}

bool
global_settings::ConfigParse_gfx_sky( cParser &Parser, std::string_view const Token ) {

    // switches take yes/no (or true/false, 1/0), scales take a number. a missing entry keeps the default
    auto const readswitch = [&]( bool &Value ) {
        Parser.getTokens( 1 );
        Parser >> Value; };
    auto const readvalue = [&]( float &Value, float const Min, float const Max ) {
        Parser.getTokens( 1 );
        Parser >> Value;
        Value = std::clamp( Value, Min, Max ); };

    if( Token == "gfx.ambient.sh" ) { readswitch( gfx_ambient_sh ); }
    else if( Token == "gfx.ambient.sh.strength" ) { readvalue( gfx_ambient_sh_strength, 0.f, 2.f ); }
    else if( Token == "gfx.ambient.groundalbedo" ) { readvalue( gfx_ambient_groundalbedo, 0.f, 1.f ); }
    else if( Token == "gfx.envmap.ggx" ) { readswitch( gfx_envmap_ggx ); }
    else if( Token == "gfx.atmosphere" ) { readswitch( gfx_atmosphere ); }
    else if( Token == "gfx.atmosphere.sky" ) { readvalue( gfx_atmosphere_sky, 0.f, 16.f ); }
    else if( Token == "gfx.atmosphere.ambient" ) { readvalue( gfx_atmosphere_ambient, 0.f, 16.f ); }
    else if( Token == "gfx.atmosphere.sun" ) { readvalue( gfx_atmosphere_sun, 0.f, 16.f ); }
    else if( Token == "gfx.atmosphere.haze" ) { readvalue( gfx_atmosphere_haze, 0.f, 32.f ); }
    else if( Token == "gfx.atmosphere.spectral" ) { readswitch( gfx_atmosphere_spectral ); }
    else if( Token == "gfx.atmosphere.aerosol" ) { Parser.getTokens( 1 ); Parser >> gfx_atmosphere_aerosol; }
    else if( Token == "gfx.atmosphere.altitude" ) { readvalue( gfx_atmosphere_altitude, 0.f, 9000.f ); }
    else if( Token == "gfx.postfx.autoexposure" ) { readswitch( gfx_postfx_autoexposure ); }
    else if( Token == "gfx.postfx.autoexposure.key" ) { readvalue( gfx_postfx_autoexposure_key, 0.001f, 100.f ); }
    else if( Token == "gfx.postfx.autoexposure.min" ) { readvalue( gfx_postfx_autoexposure_min, -16.f, 0.f ); }
    else if( Token == "gfx.postfx.autoexposure.max" ) { readvalue( gfx_postfx_autoexposure_max, 0.f, 16.f ); }
    else if( Token == "gfx.postfx.autoexposure.max.cab" ) { readvalue( gfx_postfx_autoexposure_max_cab, 0.f, 16.f ); }
    else if( Token == "gfx.postfx.autoexposure.speed.dark" ) { readvalue( gfx_postfx_autoexposure_speed_dark, 0.01f, 100.f ); }
    else if( Token == "gfx.postfx.autoexposure.speed.bright" ) { readvalue( gfx_postfx_autoexposure_speed_bright, 0.01f, 100.f ); }
    else if( Token == "gfx.postfx.autoexposure.compensation" ) { readvalue( gfx_postfx_autoexposure_compensation, -16.f, 16.f ); }
    else if( Token == "gfx.postfx.bloom" ) { readswitch( gfx_postfx_bloom ); }
    else if( Token == "gfx.postfx.bloom.intensity" ) { readvalue( gfx_postfx_bloom_intensity, 0.f, 1.f ); }
    else if( Token == "gfx.postfx.bloom.threshold" ) { readvalue( gfx_postfx_bloom_threshold, 0.f, 1000.f ); }
    else if( Token == "gfx.postfx.whitebalance" ) { readswitch( gfx_postfx_whitebalance ); }
    else if( Token == "gfx.postfx.whitebalance.temperature" ) { readvalue( gfx_postfx_whitebalance_temperature, 4000.f, 25000.f ); }
    else if( Token == "gfx.postfx.whitebalance.tint" ) { readvalue( gfx_postfx_whitebalance_tint, -1.f, 1.f ); }
    else if( Token == "gfx.postfx.ao" ) {
        // yes/gtao: ground truth ambient occlusion, ssao: the older one, anything else: off
        Parser.getTokens( 1 );
        std::string mode;
        Parser >> mode;
        gfx_postfx_ao = ambientOcclusionMode( mode ); }
    else if( Token == "gfx.postfx.ao.radius" ) { readvalue( gfx_postfx_ao_radius, 0.1f, 10.f ); }
    else if( Token == "gfx.postfx.ao.strength" ) { readvalue( gfx_postfx_ao_strength, 0.f, 4.f ); }
    else if( Token == "gfx.postfx.ao.bounce" ) { readvalue( gfx_postfx_ao_bounce, 0.f, 1.f ); }
    else if( Token == "gfx.postfx.ao.cab" ) { readvalue( gfx_postfx_ao_cab, 0.f, 1.f ); }
    else if( Token == "gfx.postfx.ao.quality" ) {
        // slices and steps per side
        Parser.getTokens( 2, false );
        Parser >> gfx_postfx_ao_slices >> gfx_postfx_ao_steps;
        gfx_postfx_ao_slices = std::clamp( gfx_postfx_ao_slices, 1, 8 );
        gfx_postfx_ao_steps = std::clamp( gfx_postfx_ao_steps, 1, 16 ); }
    else if( Token == "gfx.postfx.ao.lighting" ) { readswitch( gfx_postfx_ao_lighting ); }
    else if( Token == "gfx.lights.scenery" ) { readswitch( gfx_lights_scenery ); }
    else if( Token == "gfx.lights.vehicles" ) { readswitch( gfx_lights_vehicles ); }
    else if( Token == "gfx.lights.headlights" ) { readswitch( gfx_lights_headlights ); }
    else if( Token == "gfx.lights.cab" ) { readswitch( gfx_lights_cab ); }
    else if( Token == "gfx.lights.freespot.intensity" ) { readvalue( gfx_lights_freespot_intensity, 0.f, 1000.f ); }
    else if( Token == "gfx.lights.freespot.far" ) { readswitch( gfx_lights_freespot_far ); }
    else if( Token == "gfx.lights.compartment.intensity" ) { readvalue( gfx_lights_compartment_intensity, 0.f, 100.f ); }
    else if( Token == "gfx.lights.cab.intensity" ) { readvalue( gfx_lights_cab_intensity, 0.f, 100.f ); }
    else if( Token == "gfx.lights.cab.bounce" ) { readvalue( gfx_lights_cab_bounce, 0.f, 1.f ); }
    else if( Token == "gfx.cabprobe" ) {
        // no/low/medium/high, or the number of the level
        Parser.getTokens( 1 );
        std::string level;
        Parser >> level;
        gfx_cabprobe = qualityLevel( level ); }
    else if( Token == "gfx.cabprobe.interval" ) {
        Parser.getTokens( 1 );
        Parser >> gfx_cabprobe_interval;
        gfx_cabprobe_interval = std::clamp( gfx_cabprobe_interval, 1, 120 ); }
    else if( Token == "gfx.cabprobe.bounce" ) { readvalue( gfx_cabprobe_bounce, 0.f, 4.f ); }
    else if( Token == "gfx.cabprobe.reflections" ) { readswitch( gfx_cabprobe_reflections ); }
    else if( Token == "gfx.cabprobe.sun" ) { readvalue( gfx_cabprobe_sun, 0.f, 4.f ); }
    else if( Token == "gfx.interior.bounce" ) { readvalue( gfx_interior_bounce, 0.f, 1.f ); }
    else if( Token == "gfx.water.realistic" ) { readswitch( gfx_water_realistic ); }
    else if( Token == "gfx.water.fog" ) { readswitch( gfx_water_fog ); }
    else if( Token == "gfx.shading" ) {
        // full or simple; anything else: full
        Parser.getTokens( 1 );
        std::string shading;
        Parser >> shading;
        gfxSimpleShading = ( shading == "simple" ); }
    else if( Token == "gfx.skyvisibility" ) {
        // no/low/medium/high, or the number of the level
        Parser.getTokens( 1 );
        std::string level;
        Parser >> level;
        gfx_skyvisibility = qualityLevel( level ); }
    else if( Token == "gfx.skyvisibility.sun" ) { readswitch( gfx_skyvisibility_sun ); }
    else if( Token == "gfx.snow" ) {
        // no/surfaces/drifts, or the number of the level
        Parser.getTokens( 1 );
        std::string level;
        Parser >> level;
        if( ( level == "no" ) || ( level == "false" ) || ( level == "0" ) ) { gfx_snow = 0; }
        else if( ( level == "surfaces" ) || ( level == "1" ) ) { gfx_snow = 1; }
        else { gfx_snow = 2; } }
    else if( Token == "gfx.wetsurfaces" ) { readswitch( gfx_wetsurfaces ); }
    else if( Token == "gfx.snow.wake" ) {
        // no, medium or max; yes, as of a switch, is medium
        Parser.getTokens( 1 );
        std::string level;
        Parser >> level;
        gfx_snow_wake = snow_wake::ParseLevel( level ); }
    else if( Token == "gfx.skyvisibility.fog" ) { readswitch( gfx_skyvisibility_fog ); }
    else if( Token == "gfx.skyvisibility.tunnels" ) { readswitch( gfx_skyvisibility_tunnels ); }
    else if( Token == "gfx.tunnelflags" ) { readswitch( gfx_tunnelflags ); }
    else if( Token == "gfx.lights.range" ) { readvalue( gfx_lights_range, 0.f, 2000.f ); }
    else if( Token == "moths" ) { readswitch( moths ); }
    else if( Token == "moths.share" ) { readvalue( moths_share, 0.f, 1.f ); }
    else if( Token == "moths.range" ) { readvalue( moths_range, 0.f, 500.f ); }
    else if( Token == "moths.temperature" ) { readvalue( moths_temperature, -50.f, 50.f ); }
    else if( Token == "insects" ) { readswitch( insects ); }
    else if( Token == "insects.density" ) { readvalue( insectsDensity, 0.f, 3.f ); }
    else if( Token == "insects.range" ) { readvalue( insectsRange, 10.f, 100.f ); }
    else if( Token == "deer" ) { readswitch( deer ); }
    else if( Token == "deer.interval" ) { readvalue( deer_interval, 0.0f, 100000.0f ); }
    else if( Token == "deer.distance" ) { readvalue( deer_distance, 100.0f, 10000.0f ); }
    else if( Token == "deer.chance" ) { readvalue( deer_chance, 0.0f, 1.0f ); }
    else if( Token == "deer.hornrange" ) { readvalue( deer_hornrange, 0.0f, 5000.0f ); }
    else if( Token == "deer.reactiontime" ) { readvalue( deer_reactiontime, 0.0f, 60.0f ); }
    else if( Token == "deer.reactiondistance" ) { readvalue( deer_reactiondistance, 0.0f, 1000.0f ); }
    else if( Token == "deer.fleedistance" ) {
        // of the test builds before deer.reactiontime, never in a release: its value is passed over
        Parser.getTokens( 1 ); }
    else if( Token == "gfx.lights.shadows" ) {
        // no/low/medium/high, or the number of the level
        Parser.getTokens( 1 );
        std::string level;
        Parser >> level;
        gfx_lights_shadows = qualityLevel( level ); }
    else if( Token == "gfx.lights.shadows.cab" ) {
        Parser.getTokens( 1 );
        Parser >> gfx_lights_shadows_cab;
        gfx_lights_shadows_cab = std::clamp( gfx_lights_shadows_cab, 0, 16 ); }
    else if( Token == "gfx.lights.shadows.lamps" ) {
        Parser.getTokens( 1 );
        Parser >> gfx_lights_shadows_lamps;
        gfx_lights_shadows_lamps = std::clamp( gfx_lights_shadows_lamps, 0, 32 ); }
    else if( Token == "gfx.lights.shadows.lamps.size" ) {
        Parser.getTokens( 1 );
        Parser >> gfx_lights_shadows_lamps_size;
        gfx_lights_shadows_lamps_size = std::clamp( gfx_lights_shadows_lamps_size, 128, 2048 ); }
    else if( Token == "gfx.lights.shadows.lamps.range" ) { readvalue( gfx_lights_shadows_lamps_range, 0.f, 1000.f ); }
    else if( Token == "gfx.lights.shadows.vehicles.range" ) { readvalue( gfx_lights_shadows_vehicles_range, 0.f, 1000.f ); }
    else if( Token == "gfx.lights.shadows.headlights" ) {
        Parser.getTokens( 1 );
        Parser >> gfx_lights_shadows_headlights;
        gfx_lights_shadows_headlights = std::clamp( gfx_lights_shadows_headlights, 0, 4 ); }
    else if( Token == "gfx.lights.shadows.headlights.range" ) { readvalue( gfx_lights_shadows_headlights_range, 10.f, 1000.f ); }
    else if( Token == "gfx.contactshadows" ) {
        // no/low/medium/high, or the number of the level
        Parser.getTokens( 1 );
        std::string level;
        Parser >> level;
        gfx_contactshadows = qualityLevel( level ); }
    else if( Token == "gfx.contactshadows.length" ) { readvalue( gfx_contactshadows_length, 0.05f, 5.f ); }
    else if( Token == "gfx.contactshadows.range" ) { readvalue( gfx_contactshadows_range, 1.f, 1000.f ); }
    else if( Token == "gfx.ssr" ) {
        // no/low/medium/high, or the number of the level
        Parser.getTokens( 1 );
        std::string level;
        Parser >> level;
        gfx_ssr = qualityLevel( level ); }
    else if( Token == "gfx.ssr.range" ) { readvalue( gfx_ssr_range, 10.f, 2000.f ); }
    else if( Token == "gfx.ssr.roughness" ) { readvalue( gfx_ssr_roughness, 0.f, 1.f ); }
    else if( Token == "gfx.raytracing" ) { readswitch( gfx_raytracing ); }
    else if( Token == "gfx.raytracing.range" ) { readvalue( gfx_raytracing_range, 10.f, 5000.f ); }
    else if( Token == "gfx.fog" ) {
        // volumetric (yes) or analytic (no, old): the same weather either way
        Parser.getTokens( 1 );
        std::string mode;
        Parser >> mode;
        gfx_fog = ( mode == "analytic" || mode == "old" || mode == "no" || mode == "false" || mode == "0" ) ? 0 : 1; }
    else if( Token == "gfx.fog.quality" ) {
        Parser.getTokens( 1 );
        std::string level;
        Parser >> level;
        gfx_fog_quality = fogQualityLevel( level ); }
    else if( Token == "gfx.antialiasing" ) {
        // off, msaax2, msaax4, msaax8, taa, dlss, dlaa, metalfx, fsr or fsraa; it sets the multisampling too, the key which used to say it
        Parser.getTokens( 1 );
        std::string mode;
        Parser >> mode;
        std::ranges::transform( mode, mode.begin(), []( unsigned char c ) { return static_cast<char>( std::tolower( c ) ); } );
        gfx_dlss_native = false;
        gfxFsrNative = false;
        if( mode == "taa" ) {
            gfx_antialiasing = antialiasing_mode::taa;
            iMultisampling = 0; }
        else if( mode == "dlss" || mode == "dlaa" ) {
            gfx_antialiasing = antialiasing_mode::dlss;
            gfx_dlss_native = ( mode == "dlaa" );
            iMultisampling = 0; }
        else if( mode == "metalfx" ) {
#ifdef __APPLE__
            gfx_antialiasing = antialiasing_mode::metalfx;
            iMultisampling = 0;
#else
            WriteLog( "gfx.antialiasing metalfx is of macOS only, ignored" );
#endif
        }
        else if( mode == "fsr" || mode == "fsraa" ) {
            gfx_antialiasing = antialiasing_mode::fsr;
            gfxFsrNative = ( mode == "fsraa" );
            iMultisampling = 0; }
        else if( mode == "msaax2" || mode == "msaax4" || mode == "msaax8" || mode == "msaax16" ) {
            gfx_antialiasing = antialiasing_mode::msaa;
            iMultisampling = msaaPower( mode ); }
        else if( mode == "off" || mode == "no" || mode == "none" || mode == "0" ) {
            gfx_antialiasing = antialiasing_mode::off;
            iMultisampling = 0; }
        else {
            ErrorLog( "Bad config: unknown gfx.antialiasing \"" + mode + "\", expected off, msaax2, msaax4, msaax8, taa, dlss, dlaa, fsr or fsraa" ); } }
    else if( Token == "gfx.dlss.preset" ) {
        // the presets of the dlss sdk 310 (the others are gone, deprecated or reserved)
        Parser.getTokens( 1 );
        std::string preset;
        Parser >> preset;
        std::ranges::transform( preset, preset.begin(), []( unsigned char c ) { return static_cast<char>( std::tolower( c ) ); } );
        gfx_dlss_preset = dlssPreset( preset );
        if( ( gfx_dlss_preset == 0 ) && ( preset != "default" ) ) {
            ErrorLog( "Bad config: unknown gfx.dlss.preset \"" + preset + "\", expected default, j, k, l or m" ); } }
    else if( Token == "gfx.dlss.autoexposure" ) { readswitch( gfx_dlss_autoexposure ); }
    else if( Token == "gfx.dlss.lodbias" ) { readvalue( gfx_dlss_lodbias, -2.f, 2.f ); }
    else if( Token == "gfx.dlss.developer" ) { readswitch( gfx_dlss_developer ); }
    else if( Token == "gfx.upscaler.reactivemask" ) { readswitch( gfxUpscalerReactiveMask ); }
    else if( Token == "gfx.framegeneration" ) {
        Parser.getTokens( 1 );
        std::string mode;
        Parser >> mode;
        std::ranges::transform( mode, mode.begin(), []( unsigned char c ) { return static_cast<char>( std::tolower( c ) ); } );
        gfx_framegeneration = frameGenerationFactor( mode );
        if( ( gfx_framegeneration == 1 ) && ( mode != "off" ) && ( mode != "no" ) && ( mode != "1" ) ) {
            ErrorLog( "Bad config: unknown gfx.framegeneration \"" + mode + "\", expected off, x2, x3 or x4" ); } }
    else if( Token == "gfx.reflex" ) {
        Parser.getTokens( 1 );
        std::string mode;
        Parser >> mode;
        std::ranges::transform( mode, mode.begin(), []( unsigned char c ) { return static_cast<char>( std::tolower( c ) ); } );
        gfx_reflex = reflexMode( mode );
        if( ( gfx_reflex == 0 ) && ( mode != "off" ) && ( mode != "no" ) && ( mode != "0" ) ) {
            ErrorLog( "Bad config: unknown gfx.reflex \"" + mode + "\", expected off, on or boost" ); } }
    else if( Token == "gfx.fog.range" ) { readvalue( gfx_fog_range, 100.f, 10000.f ); }
    else if( Token == "gfx.fog.lights" ) { readvalue( gfx_fog_lights, 0.f, 10.f ); }
    else if( Token == "gfx.fog.shadows" ) { readswitch( gfx_fog_shadows ); }
    else if( Token == "gfx.fog.temporal" ) { readswitch( gfx_fog_temporal ); }
    else if( Token == "gfx.fog.temporal.share" ) { readvalue( gfx_fog_temporal_share, 0.02f, 1.f ); }
    else if( Token == "gfx.weather.occlusion" ) { readswitch( gfx_weather_occlusion ); }
    else if( Token == "gfx.clouds.interleave" ) { readswitch( gfx_clouds_interleave ); }
    else if( Token == "gfx.clouds" ) {
        // no, or the quality: low, medium (yes), high, ultra
        Parser.getTokens( 1 );
        std::string level;
        Parser >> level;
        gfx_clouds = cloudsLevel( level ); }
    else if( Token == "gfx.clouds.distance" ) { readvalue( gfx_clouds_distance, 5000.f, 200000.f ); }
    else if( Token == "gfx.clouds.shadows" ) { readswitch( gfx_clouds_shadows ); }
    else if( Token == "gfx.clouds.shadows.size" ) {
        Parser.getTokens( 1 );
        Parser >> gfx_clouds_shadows_size;
        gfx_clouds_shadows_size = std::clamp( gfx_clouds_shadows_size, 64, 2048 ); }
    else if( Token == "gfx.clouds.shadows.range" ) { readvalue( gfx_clouds_shadows_range, 1000.f, 100000.f ); }
    else if( Token == "gfx.stars" ) { readswitch( gfx_stars ); }
    else if( Token == "gfx.stars.brightness" ) { readvalue( gfx_stars_brightness, 0.f, 16.f ); }
    else if( Token == "gfx.sun.disc" ) { readvalue( gfx_sun_disc, 0.f, 4.f ); }
    else if( Token == "gfx.moon.disc" ) { readvalue( gfx_moon_disc, 0.f, 16.f ); }
    else if( Token == "gfx.moonlight" ) { readvalue( gfx_moonlight, 0.f, 10.f ); }
    else { return false; }

    return true;
}

bool
global_settings::ConfigParse_gfx_lamps( cParser &Parser, std::string_view const Token ) {

    // a list of names separated with |, or "no" for none
    auto const readlist = [&Parser]( std::string &Value ) {
        Parser.getTokens( 1 );
        Parser >> Value;
        if( Value == "no" ) { Value.clear(); } };
    auto const readvalue = [&Parser]( float &Value, float const Min, float const Max ) {
        Parser.getTokens( 1 );
        Parser >> Value;
        Value = std::clamp( Value, Min, Max ); };

    if( Token == "gfx.lights.points.near" ) {
        Parser.getTokens( 1 );
        Parser >> gfx_lights_points_near; }
    else if( Token == "gfx.lights.stars" ) { readlist( gfx_lights_stars ); }
    else if( Token == "gfx.lights.freespot.mincone" ) { readvalue( gfx_lights_freespot_mincone, 0.f, 89.f ); }
    else if( Token == "gfx.lights.lamps.gain" ) { readvalue( gfx_lights_lamps_gain, 0.1f, 10.f ); }
    else if( Token == "gfx.lights.lamps.range" ) { readvalue( gfx_lights_lamps_range, 0.f, 10000.f ); }
    else if( Token == "gfx.lights.hideglow" ) { readlist( gfx_lights_hideglow ); }
    else if( Token == "gfx.lights.glare.fade" ) {
        Parser.getTokens( 1 );
        Parser >> gfx_lights_glare_fade; }
    else { return false; }

    return true;
}

// the ravens (world/ravens.cpp) and the fireworks (world/fireworks.cpp) in the sky; apart from ConfigParse_gfx_sky, whose chain of the keys is as long as MSVC takes
bool
global_settings::ConfigParse_ravens( cParser &Parser, std::string_view const Token ) {

    auto const readvalue = [&Parser]( float &Value, float const Min, float const Max ) {
        Parser.getTokens( 1 );
        Parser >> Value;
        Value = std::clamp( Value, Min, Max ); };

    if( Token == "ravens" ) {
        Parser.getTokens( 1 );
        Parser >> ravens; }
    else if( Token == "fireworks" ) {
        Parser.getTokens( 1 );
        Parser >> fireworks; }
    else if( Token == "ravens.maxflocks" ) { readvalue( ravens_maxflocks, 1.0f, 10.0f ); }
    else if( Token == "ravens.flocksize" ) { readvalue( ravens_flocksize, 2.0f, 20.0f ); }
    else if( Token == "ravens.interval" ) { readvalue( ravens_interval, 5.0f, 600.0f ); }
    else { return false; }

    return true;
}

// the sparrows at the tracks (world/sparrows.cpp); apart from ConfigParse_gfx_sky, whose chain of the keys is as long as MSVC takes
bool
global_settings::ConfigParse_sparrows( cParser &Parser, std::string_view const Token ) {

    auto const readvalue = [&Parser]( float &Value, float const Min, float const Max ) {
        Parser.getTokens( 1 );
        Parser >> Value;
        Value = std::clamp( Value, Min, Max ); };

    if( Token == "sparrows" ) {
        Parser.getTokens( 1 );
        Parser >> sparrows; }
    else if( Token == "sparrows.flushchance" ) { readvalue( sparrows_flushchance, 0.0f, 1.0f ); }
    else if( Token == "sparrows.crossinterval" ) { readvalue( sparrows_crossinterval, 0.0f, 100000.0f ); }
    else if( Token == "sparrows.crosschance" ) { readvalue( sparrows_crosschance, 0.0f, 1.0f ); }
    else { return false; }

    return true;
}

namespace {

// the names gfx.postfx.motionblur.format, gfx.format.color and gfx.format.depth are read by, of the formats they're kept as
std::string format_name( GLenum const Format ) {

    switch( Format ) {
        case GL_RG16F: { return "rg16f"; }
        case GL_RG32F: { return "rg32f"; }
        case GL_RGB8: { return "rgb8"; }
        case GL_RGB16F: { return "rgb16f"; }
        case GL_RGB32F: { return "rgb32f"; }
        case GL_R11F_G11F_B10F: { return "r11f_g11f_b10f"; }
        case GL_DEPTH_COMPONENT16: { return "z16"; }
        case GL_DEPTH_COMPONENT24: { return "z24"; }
        case GL_DEPTH_COMPONENT32: { return "z32"; }
        case GL_DEPTH_COMPONENT32F: { return "z32f"; }
        default: { return {}; }
    }
}

// a switch among the values of a key of several, as the reader takes it
char const *yes_no( bool const Value ) {

    return ( Value ? "yes" : "no" );
}

// the frames per second of the frame time a limit is kept as (fpslimit, python.fpslimit), rounded off the float error
float frame_rate( std::chrono::duration<float> const Frametime ) {

    return std::round( 1.f / Frametime.count() * 1000.f ) / 1000.f;
}

} // namespace

void
global_settings::export_as_text( std::ostream &Output ) const {

    export_as_text( Output, "sceneryfile", SceneryFile );
    export_as_text( Output, "humanctrlvehicle", local_start_vehicle );
    export_as_text( Output, "prepend_scn", prepend_scn );
    export_as_text( Output, "fieldofview", FieldOfView );
    export_as_text( Output, "width", window_size.x );
    export_as_text( Output, "height", window_size.y );
    export_as_text( Output, "targetfps", targetfps );
    export_as_text( Output, "basedrawrange", BaseDrawRange );
    export_as_text( Output, "heightbase", fDistanceFactor );
    export_as_text( Output, "gfx.drawrange.factor.max", gfx_distance_factor_max );
    export_as_text( Output, "fullscreen", bFullScreen );
    export_as_text( Output, "fullscreenmonitor", fullscreen_monitor );
    export_as_text( Output, "fullscreenwindowed", fullscreen_windowed );
    export_as_text( Output, "vsync", VSync );
    for( auto const &viewport : extra_viewports ) {
        auto const &projection { viewport.projection };
        Output
            << "extraviewport "
            << viewport.monitor << " "
            << viewport.width << " "
            << viewport.height << " "
            << viewport.draw_range << " "
            << projection.pa.x << " " << projection.pa.y << " " << projection.pa.z << " "
            << projection.pb.x << " " << projection.pb.y << " " << projection.pb.z << " "
            << projection.pc.x << " " << projection.pc.y << " " << projection.pc.z << " "
            << projection.pe.x << " " << projection.pe.y << " " << projection.pe.z << "\n";
    }
    export_as_text( Output, "vr.enabled", vr );
    // the camera as read: the one in use moves, and is put onto the planet (world.planet) as it's read. the reader takes the three
    // coordinates after the switch, off as well
    Output
        << "freefly " << yes_no( FreeFlyModeFlag ) << " "
        << FreeFlyRead.x << " "
        << FreeFlyRead.y << " "
        << FreeFlyRead.z << "\n";
    export_as_text( Output, "wireframe", bWireFrame );
    export_as_text( Output, "debugmode", DebugModeFlag );
    export_as_text( Output, "soundenabled", bSoundEnabled );
    export_as_text( Output, "sound.openal.renderer", AudioRenderer );
    export_as_text( Output, "sound.volume", AudioVolume );
    export_as_text( Output, "sound.volume.radio", DefaultRadioVolume );
    export_as_text( Output, "sound.volume.vehicle", VehicleVolume );
    export_as_text( Output, "sound.volume.positional", EnvironmentPositionalVolume );
    export_as_text( Output, "sound.volume.ambient", EnvironmentAmbientVolume );
    export_as_text( Output, "sound.railsinging", RailSinging );
    export_as_text( Output, "sound.asyncload", AudioAsyncLoad );
    export_as_text( Output, "sound.switchclatter", switchClatter );
    export_as_text( Output, "sound.clatterinside", clatterInside );
    export_as_text( Output, "fmradio.enabled", fmradio_enabled );
    export_as_text( Output, "fmradio.cleansound", fmradio_cleansound );
    export_as_text( Output, "fmradio.stations", fmradio_stations );
    export_as_text( Output, "sound.maxsources", audio_max_sources );
    export_as_text( Output, "sound.outputmode", AudioOutputMode );
    export_as_text( Output, "sound.hrtf", AudioHrtf );
    export_as_text( Output, "sound.hrtf.profile", AudioHrtfProfile );
    export_as_text( Output, "sound.resampler", AudioResampler );
    export_as_text( Output, "sound.limiter", AudioLimiter );
    export_as_text( Output, "sound.frequency", AudioFrequency );
    export_as_text( Output, "sound.doppler", AudioDoppler );
    export_as_text( Output, "sound.efx.lowpass", AudioLowpass );
    export_as_text( Output, "sound.efx.airabsorption", AudioAirAbsorption );
    export_as_text( Output, "physicslog", WriteLogFlag );
    export_as_text( Output, "physicslog.trains", WriteTrainLogFlag );
    export_as_text( Output, "odometer.expiry", odometer_expiry );
    if( BlackBox.has_value() ) {
        export_as_text( Output, "blackbox", *BlackBox );
    }
    export_as_text( Output, "fullphysics", FullPhysics );
    export_as_text( Output, "physics.sleepheld", physics_sleepheld );
    export_as_text( Output, "physics.snow", physics_snow );
    for( auto const &parameter : weather_physics::bool_parameters ) {
        export_as_text( Output, parameter.key, physics_weather.*parameter.member );
    }
    for( auto const &parameter : weather_physics::float_parameters ) {
        export_as_text( Output, parameter.key, physics_weather.*parameter.member );
    }
    export_as_text( Output, "physics.fixedstep", physics_fixedstep );
    export_as_text( Output, "physics.roadlod", physics_roadlod );
    export_as_text( Output, "physics.roadsimple", physics_roadsimple );
    export_as_text( Output, "physics.parallelupdate", physics_parallelupdate );
    export_as_text( Output, "physics.lod", physics_lod );
    export_as_text( Output, "physics.pipewake", physics_pipewake );
    export_as_text( Output, "performance.multithreading", performance_multithreading );
    export_as_text( Output, "debug.memorystats", debug_memorystats );
    export_as_text( Output, "debug.perflog", debug_perflog );
    export_as_text( Output, "debuglog", iWriteLogEnabled );
    export_as_text( Output, "multiplelogs", MultipleLogs );
    export_as_text( Output, "crashdump.full", crashdump_full );
    export_as_text( Output, "crashdump.wer", crashdump_wer );
    export_as_text( Output, "gpu.policy", gpu_policy );
    export_as_text( Output, "showsystemconsole", ShowSystemConsole );
    export_as_text( Output, "logs.filter", DisabledLogTypes );
    export_as_text( Output, "logs.filecase", FileCaseLog );
    export_as_text( Output, "loadinglog", loading_log );
    export_as_text( Output, "captureonstart", captureonstart );
    export_as_text( Output, "ddsupperorigin", dds_upper_origin );
    Output
        << "mousescale "
        << fMouseXScale << " "
        << fMouseYScale << "\n";
    Output
        << "shakefactor "
        << ShakingMultiplierBF << " "
        << ShakingMultiplierRL << " "
        << ShakingMultiplierUD << "\n";
    export_as_text( Output, "mousecontrol", InputMouse );
    export_as_text( Output, "consistviews", ConsistViews );
    export_as_text( Output, "enabletraction", bEnableTraction );
    export_as_text( Output, "loadtraction", bLoadTraction );
    export_as_text( Output, "friction", fFriction );
    export_as_text( Output, "livetraction", bLiveTraction );
    // kept as 1 or 0, read as yes or anything else
    export_as_text( Output, "skyenabled", asSky == "1" );
    export_as_text( Output, "defaultext", szDefaultExt );
    export_as_text( Output, "newaircouplers", bnewAirCouplers );
    export_as_text( Output, "anisotropicfiltering", AnisotropicFiltering );
    export_as_text( Output, "feedbackmode", iFeedbackMode );
    export_as_text( Output, "feedbackport", iFeedbackPort );
    export_as_text( Output, "multiplayer", iMultiplayer );
    export_as_text( Output, "remotetimetable.port", remoteTimetablePort );
	export_as_text( Output, "isolatedtrainnumber", bIsolatedTrainName);
    if( motiontelemetry_conf.enable ) {
        Output
            << "motiontelemetry "
            << motiontelemetry_conf.proto << " "
            << motiontelemetry_conf.address << " "
            << motiontelemetry_conf.port << " "
            << motiontelemetry_conf.updatetime << " "
            << yes_no( motiontelemetry_conf.includegravity ) << " "
            << yes_no( motiontelemetry_conf.fwdposbased ) << " "
            << yes_no( motiontelemetry_conf.latposbased ) << " "
            << motiontelemetry_conf.axlebumpscale << "\n";
    }
    export_as_text( Output, "maxtexturesize", iMaxTextureSize );
    export_as_text( Output, "maxcabtexturesize", iMaxCabTextureSize );
    export_as_text( Output, "movelight", fMoveLight );
    if( false == ScenarioDate.empty() ) {
        export_as_text( Output, "scenario.date", ScenarioDate );
    }
    export_as_text( Output, "seasons.wintertextures", WinterTextures );
    export_as_text( Output, "seasons.editorsummer", EditorSummerTextures );
    {
        std::array<char const *, 5> const weathermodes { "scenery", "manual", "auto", "preset", "live" };
        export_as_text( Output, "weather.mode", std::string{ weathermodes[ static_cast<std::size_t>( WeatherMode ) ] } );
    }
    export_as_text( Output, "weather.preset", WeatherPreset );
    export_as_text( Output, "weather.scenerymodel", WeatherSceneryModel );
    export_as_text( Output, "weather.live.interval", WeatherLiveInterval );
    export_as_text( Output, "weather.live.locktime", WeatherLiveLockTime );
    if( false == WeatherManual.empty() ) {
        std::string manual;
        for( auto const &entry : WeatherManual ) {
            manual += entry + " ";
        }
        export_as_text( Output, "weather.manual", manual + "endweather" );
    }
    export_as_text( Output, "dynamiclights", DynamicLightCount );
    if( std::isnormal( ScenarioTimeOverride ) ) {
        export_as_text( Output, "scenario.time.override", ScenarioTimeOverride );
    }
    export_as_text( Output, "scenario.time.offset", ScenarioTimeOffset );
    export_as_text( Output, "scenario.time.current", ScenarioTimeCurrent );
    export_as_text( Output, "scenario.weather.temperature", AirTemperature );
    export_as_text( Output, "physics.trackbuckling", std::string{ trackBucklingName( track_buckling ) } );
    export_as_text( Output, "ai.trainman", AITrainman );
    export_as_text( Output, "ai.signalscope", AISignalScope );
    export_as_text( Output, "ai.powerlessahead", AIPowerlessAhead );
    export_as_text( Output, "driverfigure.followsdirection", DriverFigureFollowsDirection );
    export_as_text( Output, "controlcoupling.enginecheck", control_coupling_engine_check );
    std::string couplerphysics { coupler_physics ? "yes" : "no" };
    if( coupler_physics_all ) {
        couplerphysics = "all";
    }
    export_as_text( Output, "couplerphysics", couplerphysics );
    export_as_text( Output, "physics.derailment", std::string{ name_of( derailment ) } );
    export_as_text( Output, "physics.derailment.trustlimits", derailment_trust_limits );
    export_as_text( Output, "physics.derailment.runthrough", derailment_run_through_damage );
    export_as_text( Output, "physics.trackcheck", track_check );
    export_as_text( Output, "physics.parallelchecks", physics_parallelchecks );
    export_as_text( Output, "physics.collisions", std::string{ name_of( collisions ) } );
    export_as_text( Output, "physics.collisions.flank", collisions_flank );
    export_as_text( Output, "physics.collisions.road", collisionsRoad );
    export_as_text( Output, "physics.collisions.road.junctions", collisionsRoadJunctions );
    export_as_text( Output, "physics.collisions.road.yield", collisionsRoadYield );
    export_as_text( Output, "physics.bufferstops", std::string{ name_of( buffer_stops ) } );
    export_as_text( Output, "crashdamage", crash_damage );
    export_as_text( Output, "ai.brakesetting.cw1", AIBrakeSettingCw1 );
    export_as_text( Output, "scalespeculars", ScaleSpecularValues );
    export_as_text( Output, "gfxrenderer", GfxRenderer );
    Output
        << "shadowtune "
        << shadowtune.map_size << " "
        << 0 << " "
        << shadowtune.range << " "
        << 0 << "\n";
    export_as_text( Output, "gfx.smoke", Smoke );
    export_as_text( Output, "gfx.smoke.fidelity", SmokeFidelity );
    export_as_text( Output, "catenary.procedural", CatenaryProcedural );
    export_as_text( Output, "catenary.solidrange", CatenarySettings.solid_range );
    export_as_text( Output, "splinefidelity", SplineFidelity );
    export_as_text( Output, "sleeperdistance", SleeperDistance );
    export_as_text( Output, "sleepers3d", ( Sleepers3D.empty() ? std::string{ "none" } : Sleepers3D ) );
    export_as_text( Output, "sleepers3dbed", Sleepers3DBed );
    Output << "sleepers3dplain " << ( Sleepers3DPlain.empty() ? std::string{ "none" } : Sleepers3DPlain ) << ' ' << ( Sleepers3DPlainSkin.empty() ? std::string{ "none" } : Sleepers3DPlainSkin ) << ' ' << Sleepers3DPlainSeat << '\n';
    export_as_text( Output, "rendercab", render_cab );
    export_as_text( Output, "createswitchtrackbeds", CreateSwitchTrackbeds );
    export_as_text( Output, "frogs", Frogs );
    export_as_text( Output, "gfx.resource.sweep", ResourceSweep );
    export_as_text( Output, "gfx.resource.move", ResourceMove );
    export_as_text( Output, "gfx.textures.streaming", gfx_texture_streaming );
    export_as_text( Output, "gfx.textures.releasedistance", gfx_texture_releasedistance );
    export_as_text( Output, "gfx.reflections.framerate", 1.0 / reflectiontune.update_interval );
    export_as_text( Output, "gfx.reflections.fidelity", reflectiontune.fidelity );
    export_as_text( Output, "gfx.reflections.range_instances", reflectiontune.range_instances );
    export_as_text( Output, "gfx.reflections.range_vehicles", reflectiontune.range_vehicles );
    export_as_text( Output, "timespeed", fTimeSpeed );
    export_as_text( Output, "multisampling", iMultisampling );
    export_as_text( Output, "gfx.antialiasing", antialiasingName( gfx_antialiasing, gfx_dlss_native, gfxFsrNative, iMultisampling ) );
    export_as_text( Output, "gfx.buffer.percent", gfx_buffer_scale );
    export_as_text( Output, "gfx.dlss.preset", std::string{ dlssPresetName( gfx_dlss_preset ) } );
    export_as_text( Output, "gfx.dlss.autoexposure", gfx_dlss_autoexposure );
    export_as_text( Output, "gfx.dlss.lodbias", gfx_dlss_lodbias );
    export_as_text( Output, "gfx.dlss.developer", gfx_dlss_developer );
    export_as_text( Output, "gfx.upscaler.reactivemask", gfxUpscalerReactiveMask );
    export_as_text( Output, "gfx.framegeneration", std::string{ gfx_framegeneration > 1 ? std::format( "x{}", gfx_framegeneration ) : "off" } );
    export_as_text( Output, "gfx.reflex", std::string{ reflexName( gfx_reflex ) } );
    export_as_text( Output, "latitude", fLatitudeDeg );
    export_as_text( Output, "convertmodels", iConvertModels );
    export_as_text( Output, "models.asyncload", modelsAsyncLoad );
    export_as_text( Output, "convertindexrange", iConvertIndexRange );
    export_as_text( Output, "file.binary.terrain", file_binary_terrain );
    export_as_text( Output, "file.loadcache", file_loadcache );
    export_as_text( Output, "file.openahead", file_open_ahead );
    export_as_text( Output, "world.binary", world_binary );
    export_as_text( Output, "world.binary.standalone", world_binary_standalone );
    export_as_text( Output, "world.prefab.records", world_prefab_records );
    export_as_text( Output, "world.load.records", world_load_records );
    export_as_text( Output, "world.load.tiles", world_load_tiles );
    export_as_text( Output, "world.terrain", world_terrain );
    export_as_text( Output, "world.streaming", world_streaming );
    export_as_text( Output, "world.terrain.heights", world_terrain_heights );
    export_as_text( Output, "world.terrain.prefabs", world_terrain_prefabs );
    export_as_text( Output, "gfx.terrain.far", gfx_terrain_far );
    export_as_text( Output, "world.source", world_source );
    export_as_text( Output, "world.source.read", world_source_read );
    export_as_text( Output, "world.chunks", world_chunks );
    export_as_text( Output, "world.regions", world_regions );
    export_as_text( Output, "world.regions.release", world_regions_release );
    export_as_text( Output, "sky.cameraplace", sky_camera_place );
    export_as_text( Output, "world.planet", world_planet );
    export_as_text( Output, "world.planet.radius", world_planet_radius );
    export_as_text( Output, "world.planet.ecef", world_planet_ecef );
    export_as_text( Output, "file.binary.terrain.checksum", std::string{ terrainChecksumName( file_binary_terrain_checksum ) } );
    export_as_text( Output, "inactivepause", bInactivePause );
    export_as_text( Output, "rollfix", bRollFix );
    export_as_text( Output, "fpsaverage", fFpsAverage );
    export_as_text( Output, "fpsdeviation", fFpsDeviation );
    for( auto idx = 0; idx < 6; ++idx ) {
        Output
            << "calibrate5din "
            << idx << " "
            << fCalibrateIn[ idx ][ 0 ] << " "
            << fCalibrateIn[ idx ][ 1 ] << " "
            << fCalibrateIn[ idx ][ 2 ] << " "
            << fCalibrateIn[ idx ][ 3 ] << " "
            << fCalibrateIn[ idx ][ 4 ] << " "
            << fCalibrateIn[ idx ][ 5 ] << "\n";
    }
    for( auto idx = 0; idx < 7; ++idx ) {
        Output
            << "calibrate5dout "
            << idx << " "
            << fCalibrateOut[ idx ][ 0 ] << " "
            << fCalibrateOut[ idx ][ 1 ] << " "
            << fCalibrateOut[ idx ][ 2 ] << " "
            << fCalibrateOut[ idx ][ 3 ] << " "
            << fCalibrateOut[ idx ][ 4 ] << " "
            << fCalibrateOut[ idx ][ 5 ] << "\n";
    }
    Output
        << "calibrateoutmaxvalues "
        << fCalibrateOutMax[ 0 ] << " "
        << fCalibrateOutMax[ 1 ] << " "
        << fCalibrateOutMax[ 2 ] << " "
        << fCalibrateOutMax[ 3 ] << " "
        << fCalibrateOutMax[ 4 ] << " "
        << fCalibrateOutMax[ 5 ] << " "
        << fCalibrateOutMax[ 6 ] << "\n";
    export_as_text( Output, "calibrateoutdebuginfo", iCalibrateOutDebugInfo );
    for( auto idx = 0; idx < 7; ++idx ) {
        Output
            << "pwm "
            << idx << " "
            << iPoKeysPWM[ idx ] << "\n";
    }
    export_as_text( Output, "brakestep", fBrakeStep );
    export_as_text( Output, "brakespeed", brake_speed );
    export_as_text( Output, "joinduplicatedevents", bJoinEvents );
    export_as_text( Output, "hiddenevents", iHiddenEvents );
    export_as_text( Output, "pause", ( iPause & 1 ) != 0 );
	export_as_text(Output, "priorityLoadText3D", priorityLoadText3D);
	export_as_text(Output, "modelformat", std::string{modelformat_eu07m ? "ng3d" : "legacy"});
	export_as_text(Output, "modelstreaming", modelstreaming);
	export_as_text(Output, "modelstreaming.minsize", modelstreaming_minsize);
	export_as_text(Output, "modelstreaming.evictafter", modelstreaming_evictafter);
	export_as_text(Output, "modelstreaming.budget", modelstreaming_budget);
    export_as_text( Output, "lang", asLang );
    export_as_text( Output, "python.updatetime", PythonScreenUpdateRate );
    Output
        << "uitextcolor "
        << UITextColor.r * 255 << " "
        << UITextColor.g * 255 << " "
        << UITextColor.b * 255 << "\n";
    export_as_text( Output, "ui.bg.opacity", UIBgOpacity );
    export_as_text( Output, "ui.timetable.dark", ui_timetable_dark );
    export_as_text( Output, "ui.fontsize", ui_fontsize );
    export_as_text( Output, "ui.scale", ui_scale );
    export_as_text( Output, "ui.viewports", ui_viewports );
    export_as_text( Output, "gui.defaultwindows", gui_defaultwindows );
    export_as_text( Output, "gui.showtranscripts", gui_showtranscripts );
    export_as_text( Output, "gui.trainingdefault", gui_trainingdefault );
    export_as_text( Output, "map.manualswitchcontrol", map_manualswitchcontrol );
    export_as_text( Output, "map.highlightdistance", map_highlight_distance );
    export_as_text( Output, "input.gamepad", InputGamepad );
    if( false == headtrack_conf.joy.empty() ) {
        Output
            << "headtrack "
            << headtrack_conf.joy << " "
            << yes_no( headtrack_conf.magic_window ) << " "
            << headtrack_conf.move_axes.x << " " << headtrack_conf.move_axes.y << " " << headtrack_conf.move_axes.z << " "
            << headtrack_conf.move_mul.x << " " << headtrack_conf.move_mul.y << " " << headtrack_conf.move_mul.z << " "
            << headtrack_conf.rot_axes.x << " " << headtrack_conf.rot_axes.y << " " << headtrack_conf.rot_axes.z << " "
            << headtrack_conf.rot_mul.x << " " << headtrack_conf.rot_mul.y << " " << headtrack_conf.rot_mul.z << "\n";
    }
#ifdef WITH_UART
    if( uart_conf.enable ) {
        Output
            << "uart "
            << uart_conf.port << " "
            << uart_conf.baud << " "
            << uart_conf.updatetime << "\n";
    }
    Output
        << "uarttune "
        << uart_conf.mainbrakemin << " "
        << uart_conf.mainbrakemax << " "
        << uart_conf.localbrakemin << " "
        << uart_conf.localbrakemax << " "
        << uart_conf.tankmax << " "
        << uart_conf.tankuart << " "
        << uart_conf.pipemax << " "
        << uart_conf.pipeuart << " "
        << uart_conf.brakemax << " "
        << uart_conf.brakeuart << " "
        << uart_conf.pantographmax << " "
        << uart_conf.pantographuart << " "
        << uart_conf.hvmax << " "
        << uart_conf.hvuart << " "
        << uart_conf.currentmax << " "
        << uart_conf.currentuart << " "
        << uart_conf.lvmax << " "
        << uart_conf.lvuart << "\n";
    export_as_text( Output, "uarttachoscale", uart_conf.tachoscale );

    std::vector<std::string> enabled_uartfeatures;
    for(auto const &[name, enabled] : uartfeatures_map) {
        if(*enabled) {
            enabled_uartfeatures.push_back(name);
        }
    }
    Output << "uartfeature ";
    if(enabled_uartfeatures.empty()) {
        Output << "none\n";
    } else {
        for(auto const &feature : enabled_uartfeatures) {
            Output << feature;
            if(&feature != &enabled_uartfeatures.back()) {
                Output << "|";
            }
        }
        Output << "\n";
    }
    export_as_text( Output, "uartdebug", uart_conf.debug );
    export_as_text( Output, "uartmainpercentage", uart_conf.mainpercentage );
#endif
#ifdef WITH_HARDWARE_PROTOCOL_V2
    if( false == hardware_conf.serial_links.empty() ) {
        for( auto const &link : hardware_conf.serial_links ) {
            Output << "uart2 " << link.port << " " << link.baud << "\n";
        }
        export_as_text( Output, "uart2framesize", hardware_conf.frame_size );
        export_as_text( Output, "uart2heartbeat", hardware_conf.heartbeat_interval_ms );
        export_as_text( Output, "uart2timeout", hardware_conf.heartbeat_timeout_count );
        Output
            << "uart2ratelimit "
            << hardware_conf.max_frames_per_second << " "
            << hardware_conf.max_payload_bytes_per_second << " "
            << hardware_conf.max_commands_per_second << "\n";
        export_as_text( Output, "uart2pollinterval", hardware_conf.poll_interval_ms );
        export_as_text( Output, "uart2reconnect", hardware_conf.reconnect_interval );
        export_as_text( Output, "uart2debug", hardware_conf.debug );
        export_as_text( Output, "uart2debugframes", hardware_conf.debug_frames );
    }
#endif
#ifdef WITH_ZMQ
    export_as_text( Output, "zmq.address", zmq_address );
#endif

    export_as_text( Output, "extcam.cmd", extcam_cmd );
    export_as_text( Output, "extcam.rec", extcam_rec );
    Output
        << "extcam.res "
        << extcam_res.x << " "
        << extcam_res.y << "\n";

    export_as_text( Output, "compresstex", compress_tex );
    export_as_text( Output, "gfx.shadowmap.enabled", gfx_shadowmap_enabled );
    if( minframetime.count() > 0.f ) {
        export_as_text( Output, "fpslimit", frame_rate( minframetime ) );
    }
    export_as_text( Output, "randomseed", Global.random_seed );
    export_as_text( Output, "test.timeout", test.timeout );
    if( test.wall_timeout.has_value() ) {
        export_as_text( Output, "test.wall_timeout", *test.wall_timeout );
    }
    export_as_text( Output, "test.step", test.step );
    export_as_text( Output, "test.standstill", test.standstill );
    export_as_text( Output, "test.pass_on_standstill", test.pass_on_standstill );
    export_as_text( Output, "test.fail_if_stop_overran", test.fail_if_stop_overran );
    export_as_text( Output, "test.no_movement_before_pass", test.no_movement_before_pass );
    export_as_text( Output, "test.noassets", test.no_assets );
    export_as_text( Output, "test.roadtraffic", test.road_traffic );
    export_as_text( Output, "test.fail_on_derailment", test.fail_on_derailment );
    for( auto const &vehicle : test.vehicles ) {
        export_as_text( Output, "test.vehicle", vehicle );
    }
    export_as_text( Output, "gfx.envmap.enabled", gfx_envmap_enabled );
    export_as_text( Output, "gfx.lights.clustered", gfx_lights_clustered );
    export_as_text( Output, "gfx.lights.clusterheatmap", gfx_lights_clusterheatmap );
    export_as_text( Output, "gfx.gpucull", std::string{ gpuCullName( gfx_gpucull ) } );
    export_as_text( Output, "gfx.gpucull.occlusion", gfx_gpucull_occlusion );
    export_as_text( Output, "gfx.gpucull.occlusion.instances", gfx_gpucull_occlusion_instances );
    export_as_text( Output, "gfx.depthprepass", gfx_depthprepass );
    export_as_text( Output, "gfx.gpucull.multidraw", gfx_gpucull_multidraw );
    export_as_text( Output, "gfx.gpucull.shadows", gfx_gpucull_shadows );
    export_as_text( Output, "gfx.gpucull.shadows.headlights", gfx_gpucull_shadows_headlights );
    export_as_text( Output, "gfx.gpucull.shadows.lamps", gfx_gpucull_shadows_lamps );
    export_as_text( Output, "gfx.gpucull.sleepers", gfx_gpucull_sleepers );
    export_as_text( Output, "gfx.gpucull.models", gfx_gpucull_models );
    export_as_text( Output, "gfx.instancedlights", gfx_instancedlights );
    export_as_text( Output, "gfx.skinning.gpu", gfx_skinning_gpu );
    export_as_text( Output, "treegenx.share", treegenx_share );
    export_as_text( Output, "treegenx.wind", treegenx_wind );
    export_as_text( Output, "treegenx.translucency", treegenx_translucency );
    export_as_text( Output, "treegenx.season", treegenx_season );
    export_as_text( Output, "treegenx.generate", treegenx_generate );
    export_as_text( Output, "treegenx.classic", treegenx_classic );
    export_as_text( Output, "treegenx.classicmodels", treegenxClassicModels );
    export_as_text( Output, "treegenx.shadowlod", treegenx_shadowlod );
    export_as_text( Output, "treegenx.lodfade", treegenx_lodfade );
    export_as_text( Output, "gfx.wind.gusts", gfxWindGusts );
    export_as_text( Output, "treegenx.detail", treegenxDetail );
    export_as_text( Output, "treegenx.lodrange", treegenxLodRange );
    export_as_text( Output, "gfx.gpucull.bucketrange", gfx_gpucull_bucketrange );
    export_as_text( Output, "gfx.gpucull.walkcache", gfx_gpucull_walkcache );
    export_as_text( Output, "gfx.geometry.shared", gfx_geometry_shared );
    export_as_text( Output, "gfx.models.simplify", gfx_models_simplify );
    export_as_text( Output, "gfx.geometry.compact", gfx_geometry_compact );
    export_as_text( Output, "gfx.geometry.compact.cache", gfx_geometry_compact_cache );
    export_as_text( Output, "gfx.depthprepass.scene", gfx_depthprepass_scene );
    export_as_text( Output, "gfx.depthprepass.replay", gfx_depthprepass_replay );
    export_as_text( Output, "gfx.grass", gfx_grass );
    export_as_text( Output, "gfx.grass.classic", gfx_grass_classic );
    export_as_text( Output, "gfx.grass.ground", grassGround );
    export_as_text( Output, "gfx.grass.far", gfx_grass_far );
    export_as_text( Output, "gfx.grass.light", gfx_grass_light );
    export_as_text( Output, "gfx.grass.shade", gfx_grass_shade );
    export_as_text( Output, "gfx.grass.winter", grassWinter );
    export_as_text( Output, "gfx.grass.distance", gfx_grass_distance );
    export_as_text( Output, "gfx.grass.fadedistance", gfx_grass_fadedistance );
    export_as_text( Output, "gfx.grass.density", gfx_grass_density );
    export_as_text( Output, "gfx.grass.crops", gfx_grass_crops );
    export_as_text( Output, "catenary.arcing", CatenaryArcing );
    export_as_text( Output, "catenary.arcing.scale", CatenaryArcingScale );
    export_as_text( Output, "gfx.smoke.gpu", gfx_smoke_gpu );
    export_as_text( Output, "gfx.smoke.lighting", gfx_smoke_lighting );
    export_as_text( Output, "gfx.particles.soft", gfx_particles_soft );
    export_as_text( Output, "gfx.precipitation.gpu", gfx_precipitation_gpu );
    export_as_text( Output, "gfx.catenary.snow", gfx_catenary_snow );
    export_as_text( Output, "gfx.railjoints", gfx_rail_joints );
    export_as_text( Output, "gfx.catenary.far_supports", gfx_catenary_far_supports );
    export_as_text( Output, "gfx.catenary.profiled_wire", CatenarySettings.profiled_wire );
    export_as_text( Output, "gfx.catenary.pole_numbers", CatenarySettings.pole_numbers );
    export_as_text( Output, "gfx.precipitation.particles", gfx_precipitation_particles );
    export_as_text( Output, "gfx.precipitation.flakes", gfx_precipitation_flakes );
    export_as_text( Output, "gfx.bufferstreaming", gfx_bufferstreaming );
    export_as_text( Output, "gfx.postfx.motionblur.enabled", gfx_postfx_motionblur_enabled );
    export_as_text( Output, "gfx.postfx.motionblur.shutter", gfx_postfx_motionblur_shutter );
    export_as_text( Output, "gfx.postfx.motionblur.format", format_name( gfx_postfx_motionblur_format ) );
    export_as_text( Output, "gfx.postfx.chromaticaberration.enabled", gfx_postfx_chromaticaberration_enabled );
    export_as_text( Output, "gfx.format.color", format_name( gfx_format_color ) );
    export_as_text( Output, "gfx.format.depth", format_name( gfx_format_depth ) );
    export_as_text( Output, "gfx.skiprendering", gfx_skiprendering );
    export_as_text( Output, "gfx.skippipeline", gfx_skippipeline );
    export_as_text( Output, "gfx.extraeffects", gfx_extraeffects );
    export_as_text( Output, "gfx.shadergamma", gfx_shadergamma );
    export_as_text( Output, "gfx.retina", gfxRetina );
    export_as_text( Output, "gfx.shaders.binaries", gfx_shader_binaries );
    export_as_text( Output, "gfx.gldebug", gfx_gldebug );
    export_as_text( Output, "gfx.vulkan.device", gfx_vulkan_device );
    export_as_text( Output, "gfx.vulkan.validation", gfx_vulkan_validation );
    export_as_text( Output, "gfx.vulkan.framesinflight", gfx_vulkan_framesinflight );
    export_as_text( Output, "gfx.vulkan.renderthread", gfx_vulkan_renderthread );
    export_as_text( Output, "gfx.threads", gfx_threads );
    export_as_text( Output, "gfx.vulkan.asyncresources", gfx_vulkan_asyncresources );
    export_as_text( Output, "gfx.vulkan.releasetextures", gfx_vulkan_releasetextures );
    export_as_text( Output, "gfx.vulkan.parallelpasses", gfx_vulkan_parallelpasses );
    export_as_text( Output, "gfx.vulkan.parallelmodels", gfx_vulkan_parallelmodels );
    export_as_text( Output, "gfx.vulkan.asynccompute", gfx_vulkan_asynccompute );
    export_as_text( Output, "gfx.vulkan.checkpoints", gfx_vulkan_checkpoints );
    export_as_text( Output, "gfx.shadow.angle.min", gfx_shadow_angle_min );
    export_as_text( Output, "gfx.shadow.rank.cutoff", gfx_shadow_rank_cutoff );
    export_as_text( Output, "gfx.shadow.sdsm", gfx_shadow_sdsm );
    export_as_text( Output, "gfx.shadow.sdsm.split", gfx_shadow_sdsm_split );
    export_as_text( Output, "gfx.shadow.blend", gfx_shadow_blend );
    export_as_text( Output, "gfx.shadow.cascade.interval", gfx_shadow_cascade_interval );
    export_as_text( Output, "gfx.shadow.smallcasters", gfx_shadow_smallcasters );
    export_as_text( Output, "gfx.ambient.sh", gfx_ambient_sh );
    export_as_text( Output, "gfx.ambient.sh.strength", gfx_ambient_sh_strength );
    export_as_text( Output, "gfx.ambient.groundalbedo", gfx_ambient_groundalbedo );
    export_as_text( Output, "gfx.envmap.ggx", gfx_envmap_ggx );
    export_as_text( Output, "gfx.atmosphere", gfx_atmosphere );
    export_as_text( Output, "gfx.atmosphere.sky", gfx_atmosphere_sky );
    export_as_text( Output, "gfx.atmosphere.ambient", gfx_atmosphere_ambient );
    export_as_text( Output, "gfx.atmosphere.sun", gfx_atmosphere_sun );
    export_as_text( Output, "gfx.atmosphere.haze", gfx_atmosphere_haze );
    export_as_text( Output, "gfx.atmosphere.spectral", gfx_atmosphere_spectral );
    export_as_text( Output, "gfx.atmosphere.aerosol", gfx_atmosphere_aerosol );
    export_as_text( Output, "gfx.atmosphere.altitude", gfx_atmosphere_altitude );
    export_as_text( Output, "gfx.postfx.autoexposure", gfx_postfx_autoexposure );
    export_as_text( Output, "gfx.postfx.autoexposure.key", gfx_postfx_autoexposure_key );
    export_as_text( Output, "gfx.postfx.autoexposure.min", gfx_postfx_autoexposure_min );
    export_as_text( Output, "gfx.postfx.autoexposure.max", gfx_postfx_autoexposure_max );
    export_as_text( Output, "gfx.postfx.autoexposure.max.cab", gfx_postfx_autoexposure_max_cab );
    export_as_text( Output, "gfx.postfx.autoexposure.speed.dark", gfx_postfx_autoexposure_speed_dark );
    export_as_text( Output, "gfx.postfx.autoexposure.speed.bright", gfx_postfx_autoexposure_speed_bright );
    export_as_text( Output, "gfx.postfx.autoexposure.compensation", gfx_postfx_autoexposure_compensation );
    export_as_text( Output, "gfx.postfx.bloom", gfx_postfx_bloom );
    export_as_text( Output, "gfx.postfx.bloom.intensity", gfx_postfx_bloom_intensity );
    export_as_text( Output, "gfx.postfx.bloom.threshold", gfx_postfx_bloom_threshold );
    export_as_text( Output, "gfx.postfx.whitebalance", gfx_postfx_whitebalance );
    export_as_text( Output, "gfx.postfx.whitebalance.temperature", gfx_postfx_whitebalance_temperature );
    export_as_text( Output, "gfx.postfx.whitebalance.tint", gfx_postfx_whitebalance_tint );
    export_as_text( Output, "gfx.postfx.ao", std::string{ ambientOcclusionName( gfx_postfx_ao ) } );
    export_as_text( Output, "gfx.postfx.ao.radius", gfx_postfx_ao_radius );
    export_as_text( Output, "gfx.postfx.ao.strength", gfx_postfx_ao_strength );
    export_as_text( Output, "gfx.postfx.ao.bounce", gfx_postfx_ao_bounce );
    export_as_text( Output, "gfx.postfx.ao.cab", gfx_postfx_ao_cab );
    Output << "gfx.postfx.ao.quality " << gfx_postfx_ao_slices << " " << gfx_postfx_ao_steps << "\n";
    export_as_text( Output, "gfx.postfx.ao.lighting", gfx_postfx_ao_lighting );
    export_as_text( Output, "gfx.lights.scenery", gfx_lights_scenery );
    export_as_text( Output, "gfx.lights.vehicles", gfx_lights_vehicles );
    export_as_text( Output, "gfx.lights.headlights", gfx_lights_headlights );
    export_as_text( Output, "gfx.lights.cab", gfx_lights_cab );
    export_as_text( Output, "gfx.lights.freespot.intensity", gfx_lights_freespot_intensity );
    export_as_text( Output, "gfx.lights.freespot.far", gfx_lights_freespot_far );
    export_as_text( Output, "gfx.lights.compartment.intensity", gfx_lights_compartment_intensity );
    export_as_text( Output, "gfx.lights.cab.intensity", gfx_lights_cab_intensity );
    export_as_text( Output, "gfx.lights.cab.bounce", gfx_lights_cab_bounce );
    export_as_text( Output, "gfx.lights.points.near", gfx_lights_points_near );
    export_as_text( Output, "gfx.lights.stars", gfx_lights_stars.empty() ? std::string{ "no" } : gfx_lights_stars );
    export_as_text( Output, "gfx.lights.freespot.mincone", gfx_lights_freespot_mincone );
    export_as_text( Output, "gfx.lights.lamps.gain", gfx_lights_lamps_gain );
    export_as_text( Output, "gfx.lights.lamps.range", gfx_lights_lamps_range );
    export_as_text( Output, "gfx.lights.hideglow", gfx_lights_hideglow.empty() ? std::string{ "no" } : gfx_lights_hideglow );
    export_as_text( Output, "gfx.cabprobe", std::string{ qualityName( gfx_cabprobe ) } );
    export_as_text( Output, "gfx.cabprobe.interval", gfx_cabprobe_interval );
    export_as_text( Output, "gfx.cabprobe.bounce", gfx_cabprobe_bounce );
    export_as_text( Output, "gfx.cabprobe.reflections", gfx_cabprobe_reflections );
    export_as_text( Output, "gfx.cabprobe.sun", gfx_cabprobe_sun );
    export_as_text( Output, "gfx.interior.bounce", gfx_interior_bounce );
    export_as_text( Output, "gfx.water.realistic", gfx_water_realistic );
    export_as_text( Output, "gfx.water.fog", gfx_water_fog );
    export_as_text( Output, "gfx.shading", std::string{ gfxSimpleShading ? "simple" : "full" } );
    export_as_text( Output, "gfx.skyvisibility", std::string{ qualityName( gfx_skyvisibility ) } );
    export_as_text( Output, "gfx.skyvisibility.sun", gfx_skyvisibility_sun );
    {
        std::array<char const *, 3> const snowlevels { "no", "surfaces", "drifts" };
        export_as_text( Output, "gfx.snow", std::string{ snowlevels[ static_cast<std::size_t>( std::clamp( gfx_snow, 0, 2 ) ) ] } );
    }
    export_as_text( Output, "gfx.wetsurfaces", gfx_wetsurfaces );
    {
        std::array<std::string_view, 3> const wakelevels { "no", "medium", "max" };
        export_as_text( Output, "gfx.snow.wake", std::string{ wakelevels[ static_cast<std::size_t>( std::clamp( gfx_snow_wake, 0, 2 ) ) ] } );
    }
    export_as_text( Output, "gfx.skyvisibility.fog", gfx_skyvisibility_fog );
    export_as_text( Output, "gfx.skyvisibility.tunnels", gfx_skyvisibility_tunnels );
    export_as_text( Output, "gfx.tunnelflags", gfx_tunnelflags );
    export_as_text( Output, "gfx.lights.glare.fade", gfx_lights_glare_fade );
    export_as_text( Output, "gfx.lights.range", gfx_lights_range );
    export_as_text( Output, "moths", moths );
    export_as_text( Output, "moths.share", moths_share );
    export_as_text( Output, "moths.range", moths_range );
    export_as_text( Output, "moths.temperature", moths_temperature );
    export_as_text( Output, "insects", insects );
    export_as_text( Output, "insects.density", insectsDensity );
    export_as_text( Output, "insects.range", insectsRange );
    export_as_text( Output, "deer", deer );
    export_as_text( Output, "deer.interval", deer_interval );
    export_as_text( Output, "deer.distance", deer_distance );
    export_as_text( Output, "deer.chance", deer_chance );
    export_as_text( Output, "deer.hornrange", deer_hornrange );
    export_as_text( Output, "deer.reactiontime", deer_reactiontime );
    export_as_text( Output, "deer.reactiondistance", deer_reactiondistance );
    export_as_text( Output, "sparrows", sparrows );
    export_as_text( Output, "sparrows.flushchance", sparrows_flushchance );
    export_as_text( Output, "sparrows.crossinterval", sparrows_crossinterval );
    export_as_text( Output, "sparrows.crosschance", sparrows_crosschance );
    export_as_text( Output, "fireworks", fireworks );
    export_as_text( Output, "ravens", ravens );
    export_as_text( Output, "ravens.maxflocks", ravens_maxflocks );
    export_as_text( Output, "ravens.flocksize", ravens_flocksize );
    export_as_text( Output, "ravens.interval", ravens_interval );
    export_as_text( Output, "gfx.lights.shadows", std::string{ qualityName( gfx_lights_shadows ) } );
    export_as_text( Output, "gfx.lights.shadows.cab", gfx_lights_shadows_cab );
    export_as_text( Output, "gfx.lights.shadows.lamps", gfx_lights_shadows_lamps );
    export_as_text( Output, "gfx.lights.shadows.lamps.size", gfx_lights_shadows_lamps_size );
    export_as_text( Output, "gfx.lights.shadows.lamps.range", gfx_lights_shadows_lamps_range );
    export_as_text( Output, "gfx.lights.shadows.vehicles.range", gfx_lights_shadows_vehicles_range );
    export_as_text( Output, "gfx.lights.shadows.headlights", gfx_lights_shadows_headlights );
    export_as_text( Output, "gfx.lights.shadows.headlights.range", gfx_lights_shadows_headlights_range );
    export_as_text( Output, "gfx.contactshadows", std::string{ qualityName( gfx_contactshadows ) } );
    export_as_text( Output, "gfx.contactshadows.length", gfx_contactshadows_length );
    export_as_text( Output, "gfx.contactshadows.range", gfx_contactshadows_range );
    export_as_text( Output, "gfx.ssr", std::string{ qualityName( gfx_ssr ) } );
    export_as_text( Output, "gfx.ssr.range", gfx_ssr_range );
    export_as_text( Output, "gfx.ssr.roughness", gfx_ssr_roughness );
    export_as_text( Output, "gfx.raytracing", gfx_raytracing );
    export_as_text( Output, "gfx.raytracing.range", gfx_raytracing_range );
    export_as_text( Output, "gfx.fog", std::string{ gfx_fog == 1 ? "volumetric" : "analytic" } );
    export_as_text( Output, "gfx.fog.quality", std::string{ fogQualityName( gfx_fog_quality ) } );
    export_as_text( Output, "gfx.fog.range", gfx_fog_range );
    export_as_text( Output, "gfx.fog.lights", gfx_fog_lights );
    export_as_text( Output, "gfx.fog.shadows", gfx_fog_shadows );
    export_as_text( Output, "gfx.fog.temporal", gfx_fog_temporal );
    export_as_text( Output, "gfx.fog.temporal.share", gfx_fog_temporal_share );
    export_as_text( Output, "gfx.weather.occlusion", gfx_weather_occlusion );
    export_as_text( Output, "gfx.clouds.interleave", gfx_clouds_interleave );
    export_as_text( Output, "gfx.clouds", std::string{ cloudsName( gfx_clouds ) } );
    export_as_text( Output, "gfx.clouds.distance", gfx_clouds_distance );
    export_as_text( Output, "gfx.clouds.shadows", gfx_clouds_shadows );
    export_as_text( Output, "gfx.clouds.shadows.size", gfx_clouds_shadows_size );
    export_as_text( Output, "gfx.clouds.shadows.range", gfx_clouds_shadows_range );
    export_as_text( Output, "gfx.stars", gfx_stars );
    export_as_text( Output, "gfx.stars.brightness", gfx_stars_brightness );
    export_as_text( Output, "gfx.sun.disc", gfx_sun_disc );
    export_as_text( Output, "gfx.moon.disc", gfx_moon_disc );
    export_as_text( Output, "gfx.moonlight", gfx_moonlight );
    export_as_text( Output, "python.enabled", python_enabled );
    export_as_text( Output, "python.threadedupload", python_threadedupload );
    export_as_text( Output, "python.uploadmain", python_uploadmain );
    export_as_text( Output, "python.mipmaps", python_mipmaps );
    export_as_text( Output, "python.displaywindows", python_displaywindows );
    export_as_text( Output, "python.sharectx", python_sharectx );
    export_as_text( Output, "python.vsync", python_vsync );
    export_as_text( Output, "python.fpslimit", frame_rate( python_minframetime ) );
    for( auto const &viewport : python_viewports ) {
        Output
            << "python.viewport "
            << viewport.surface << " "
            << viewport.monitor << " "
            << viewport.size.x << " " << viewport.size.y << " "
            << viewport.offset.x << " " << viewport.offset.y << " "
            << viewport.scale.x << " " << viewport.scale.y << "\n";
    }
    export_as_text( Output, "luascreens.enabled", luascreens_enabled );
    export_as_text( Output, "lua.fulllibraries", lua_fulllibraries );
    export_as_text( Output, "wasm.enabled", wasm_enabled );
    export_as_text( Output, "screens.cabframes", screens_cabframes );
    export_as_text( Output, "screens.externalframes", screens_externalframes );
    export_as_text( Output, "screens.gpupost", screens_gpupost );
    export_as_text( Output, "screens.display", screensDisplay );
    export_as_text( Output, "async.trainThreads", trainThreads );
    for( auto const &[backend, address] : network_servers ) {
        Output
            << "network.server "
            << backend << " " << address << "\n";
    }
    if( network_client ) {
        Output
            << "network.client "
            << network_client->first << " " << network_client->second << "\n";
    }
    export_as_text( Output, "execonexit", exec_on_exit );
    export_as_text( Output, "autosave", autosave_minutes );
    export_as_text( Output, "snapshotsdir", snapshot_dir );
    export_as_text( Output, "screenshotsdir", screenshot_dir );
}

template <>
void
global_settings::export_as_text( std::ostream &Output, std::string_view const Key, std::string const &Value ) const {

    if( Value.empty() ) { return; }

    if( contains( Value, ' ' ) ) {
        Output << Key << " \"" << Value << "\"\n";
    }
    else {
        Output << Key << " " << Value << "\n";
    }
}

template <> void global_settings::export_as_text(std::ostream &Output, std::string_view const Key, bool const &Value) const
{

	Output << Key << " " << (Value ? "yes" : "no") << "\n";
}

std::atomic<GlobalSession *> global_settings_detail::instance{nullptr}; // NOSONAR(cpp:S5421): set once, when the settings are made, so it can't be const

GlobalSession &global_settings_detail::make()
{
	static global_settings global{};
	instance.store(&global, std::memory_order_release); // NOSONAR(cpp:S8417): release publishes the made settings to the acquire load of GetGlobalSettings()
	return global;
}
