/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/pausemenu.h"

#ifdef WITH_RMLUI

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <filesystem>
#include <format>
#include <fstream>
#include <functional>
#include <iterator>
#include <string_view>
#include <utility>
#include <vector>

#include <RmlUi/Core.h>

#include "application/application.h"
#include "application/inisettings.h"
#include "application/rmluidocument.h"
#include "application/rmluilayer.h"
#include "audio/audiorenderer.h"
#include "input/command.h"
#include "input/keyboardinput.h"
#include "simulation/simulation.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/translation.h"
#include "utilities/utilities.h"
#include "vehicle/Train.h"
#include "world/catenary_span.h"

namespace
{

// staticFiles/ui/pausemenu.rml of the sources, written out by CMake as the bytes of pausemenu_rml
#include "pausemenu_rml.inc"

// the levels of the settings (the reflections, the clouds, the fog, the shadows of the lamps, the contact shadows), as the menu
// names them and as eu07.ini does
constexpr std::array level_names{STRN("off"), STRN("low"), STRN("medium"), STRN("high"), STRN("ultra")};
constexpr std::array level_keys{"no", "low", "medium", "high", "ultra"};

// the ambient occlusion, as the menu names it and as eu07.ini does (gfx.postfx.ao)
constexpr std::array occlusion_names{STRN("off"), "SSAO", "GTAO"};
constexpr std::array occlusion_keys{"no", "ssao", "gtao"};

// a kind of the antialiasing: as gfx.antialiasing names it, the multisampling which agrees with it (-1: none does, the key
// isn't written), as the menu names it
struct antialiasing_option
{
	char const *key;
	int multisampling;
	char const *name;
};
// the last two only with the renderer which has dlss (vulkan)
constexpr std::array antialiasing_options{
    antialiasing_option{"off", 0, STRN("off")}, antialiasing_option{"msaax2", 1, "MSAA 2x"}, antialiasing_option{"msaax4", 2, "MSAA 4x"},
    antialiasing_option{"msaax8", 3, "MSAA 8x"}, antialiasing_option{"taa", -1, "TAA"},       antialiasing_option{"dlss", -1, "DLSS"},
    antialiasing_option{"dlaa", -1, "DLAA"}};
constexpr int antialiasing_without_dlss{4};

// the sizes go from the smallest to 16 times that
constexpr int size_steps{4};
constexpr unsigned int smallest_texture{512};

// the settings which take effect after the simulator is restarted, as the menu chooses them: written into eu07.ini when they're
// saved, the simulation keeps those it started with (some of them changed in the middle of it would crash the renderer)
struct restart_settings
{
	int texture_size{0};         // smallest_texture << n px (maxtexturesize)
	int cab_texture_size{0};     // smallest_texture << n px (maxcabtexturesize)
	int anisotropy{0};           // 1 << n (anisotropicfiltering)
	bool sun_shadows{false};     // gfx.shadowmap.enabled
	int shadow_size{0};          // smallest_texture << n px (the first number of shadowtune)
	int antialiasing{0};         // of antialiasing_options (gfx.antialiasing, multisampling)
	int render_scale{100};       // percent (gfx.buffer.percent)
	bool vsync{false};           // vsync
	int occlusion{0};            // of occlusion_keys (gfx.postfx.ao)
	bool motion_blur{false};     // gfx.postfx.motionblur.enabled
	bool environment_map{false}; // gfx.envmap.enabled

	bool operator==(restart_settings const &) const = default;
};

// how many times Smallest is doubled to get Size, at most size_steps
int size_index(unsigned int const Size, unsigned int const Smallest)
{
	auto const doublings{static_cast<int>(std::bit_width(std::max(Size, Smallest))) - static_cast<int>(std::bit_width(Smallest))};
	return std::clamp(doublings, 0, size_steps);
}

unsigned int size_of(int const Index, unsigned int const Smallest)
{
	return Smallest << static_cast<unsigned int>(std::clamp(Index, 0, size_steps));
}

antialiasing_option const &antialiasing_of(int const Index)
{
	return antialiasing_options[static_cast<std::size_t>(std::clamp(Index, 0, static_cast<int>(antialiasing_options.size()) - 1))];
}

int antialiasing_in_effect()
{
	using enum global_settings::antialiasing_mode;
	switch (Global.gfx_antialiasing)
	{
	case msaa:
		return std::clamp(Global.iMultisampling, 0, 3);
	case taa:
		return 4;
	case dlss:
		return Global.gfx_dlss_native ? 6 : 5;
	default:
		return 0;
	}
}

// the last kind of the antialiasing the menu offers: dlss only with the renderer which has it, or when it's chosen already
int antialiasing_last(int const Saved)
{
	if (Global.GfxRenderer == "vulkan" || Saved > antialiasing_without_dlss)
		return static_cast<int>(antialiasing_options.size()) - 1;
	return antialiasing_without_dlss;
}

restart_settings restart_settings_in_effect()
{
	restart_settings settings;
	settings.texture_size = size_index(static_cast<unsigned int>(Global.iMaxTextureSize), smallest_texture);
	settings.cab_texture_size = size_index(static_cast<unsigned int>(Global.iMaxCabTextureSize), smallest_texture);
	settings.anisotropy = size_index(static_cast<unsigned int>(Global.AnisotropicFiltering), 1);
	settings.sun_shadows = Global.gfx_shadowmap_enabled;
	settings.shadow_size = size_index(Global.shadowtune.map_size, smallest_texture);
	settings.antialiasing = antialiasing_in_effect();
	settings.render_scale = static_cast<int>(std::lround(Global.gfx_buffer_scale * 100.f));
	settings.vsync = Global.VSync;
	settings.occlusion = std::clamp(Global.gfx_postfx_ao, 0, 2);
	settings.motion_blur = Global.gfx_postfx_motionblur_enabled;
	settings.environment_map = Global.gfx_envmap_enabled;
	return settings;
}

// a key of the controls, as the page of the controls lists it
struct binding_row
{
	Rml::String action;
	Rml::String key;
};

// the values of the data model of the document, see staticFiles/ui/pausemenu.rml; the settings which take effect at once are
// bound to the globals
struct menu_values
{
	bool shown{false};
	Rml::String page{"main"};
	Rml::String tab{"graphics"}; // the tab of the settings: graphics, sound or interface
	Rml::String save_status;
	bool confirm_restart{false}; // Save was pressed with settings changed which take effect after a restart: it's asked first
	bool radio_shown{false};
	std::vector<binding_row> bindings;
	bool hud_reset{false};                                        // Reset of the editing of the hud was pressed
	restart_settings restart{restart_settings_in_effect()};       // as the player chose them
	restart_settings restart_saved{restart_settings_in_effect()}; // as the simulation started with them, or as they were saved
};

std::string yes_no(bool const Value)
{
	return Value ? "yes" : "no";
}

// the name of a level, First to Last (translated; a copy, lookup_s gives back what it's given when there's no translation)
std::string level_name(int const Level, int const First, int const Last)
{
	return Translations.lookup_s(level_names[static_cast<std::size_t>(std::clamp(Level, First, Last))]);
}

std::string level_key(int const Level, int const First, int const Last)
{
	return level_keys[static_cast<std::size_t>(std::clamp(Level, First, Last))];
}

float radio_volume()
{
	return simulation::Train != nullptr ? simulation::Train->get_radiovolume() : Global.DefaultRadioVolume;
}

// the radio of the vehicle driven, and of the vehicles entered later
void set_radio_volume(float const Volume)
{
	Global.DefaultRadioVolume = std::clamp(Volume, 0.f, 1.f);
	if (simulation::Train == nullptr)
		return;
	command_relay relay;
	relay.post(user_command::radiovolumeset, Global.DefaultRadioVolume, 0.0, GLFW_PRESS, 0);
}

// a volume of the sounds, which the sources take up again
void set_volume(float &Volume, float const Value)
{
	Volume = std::clamp(Value, 0.f, 1.f);
	audio::event_volume_change = true;
}

void bind_float(Rml::DataModelConstructor &Constructor, Rml::String const &Name, std::function<float()> const &Get, std::function<void(float)> const &Set)
{
	Constructor.BindFunc(
	    Name, [Get](Rml::Variant &Value) { Value = Get(); }, [Set](Rml::Variant const &Value) { Set(Value.Get<float>()); });
}

void bind_int(Rml::DataModelConstructor &Constructor, Rml::String const &Name, std::function<int()> const &Get, std::function<void(int)> const &Set)
{
	Constructor.BindFunc(
	    Name, [Get](Rml::Variant &Value) { Value = Get(); }, [Set](Rml::Variant const &Value) { Set(Value.Get<int>()); });
}

// a level of a setting, First to Last, and its name as Name_name
void bind_level(Rml::DataModelConstructor &Constructor, Rml::String const &Name, int &Level, int const First, int const Last)
{
	bind_int(
	    Constructor, Name, [level = &Level] { return *level; }, [level = &Level, First, Last](int const Value) { *level = std::clamp(Value, First, Last); });
	Constructor.BindFunc(Name + "_name", [level = &Level, First, Last](Rml::Variant &Value) { Value = level_name(*level, First, Last); });
}

// the settings of the graphics which take effect at once
void bind_graphics(Rml::DataModelConstructor &Constructor)
{
	bind_float(
	    Constructor, "draw_range", [] { return Global.BaseDrawRange; },
	    [](float const Range) { Global.BaseDrawRange = std::clamp(quantize(Range, 250.f), 500.f, 20000.f); });
	Constructor.Bind("grass", &Global.gfx_grass);
	bind_float(
	    Constructor, "grass_distance", [] { return Global.gfx_grass_distance; },
	    [](float const Distance) { Global.gfx_grass_distance = std::clamp(quantize(Distance, 5.f), 5.f, 500.f); });
	bind_float(
	    Constructor, "grass_density", [] { return Global.gfx_grass_density; },
	    [](float const Density) { Global.gfx_grass_density = std::clamp(quantize(Density, 0.1f), 0.f, 4.f); });
	Constructor.Bind("smoke", &Global.Smoke);
	bind_level(Constructor, "clouds", Global.gfx_clouds, 0, 4);
	bind_level(Constructor, "fog", Global.gfx_fog_quality, 1, 4);
	bind_float(
	    Constructor, "catenary_range", [] { return CatenarySettings.solid_range; },
	    [](float const Range) { CatenarySettings.solid_range = std::clamp(quantize(Range, 10.f), 0.f, 2000.f); });
	Constructor.Bind("bloom", &Global.gfx_postfx_bloom);
	bind_level(Constructor, "ssr", Global.gfx_ssr, 0, 3);
	bind_level(Constructor, "lamp_shadows", Global.gfx_lights_shadows, 0, 3);
	bind_level(Constructor, "contact_shadows", Global.gfx_contactshadows, 0, 3);
	bind_int(
	    Constructor, "shadow_ranks", [] { return Global.gfx_shadow_rank_cutoff; }, [](int const Ranks) { Global.gfx_shadow_rank_cutoff = std::clamp(Ranks, 1, 3); });
	// shown as a positive angle, as eu07.ini takes it
	bind_float(
	    Constructor, "shadow_angle", [] { return -Global.gfx_shadow_angle_min; },
	    [](float const Angle) { Global.gfx_shadow_angle_min = -std::clamp(quantize(Angle, 0.05f), 0.2f, 1.f); });
}

// the settings of the graphics which take effect after a restart, chosen in the menu, and the names of the choices
void bind_restart_settings(Rml::DataModelConstructor &Constructor, restart_settings &Settings, restart_settings const &Saved)
{
	Constructor.Bind("texture_size", &Settings.texture_size);
	Constructor.Bind("cab_texture_size", &Settings.cab_texture_size);
	Constructor.Bind("anisotropy", &Settings.anisotropy);
	Constructor.Bind("sun_shadows", &Settings.sun_shadows);
	Constructor.Bind("shadow_size", &Settings.shadow_size);
	Constructor.Bind("antialiasing", &Settings.antialiasing);
	Constructor.Bind("render_scale", &Settings.render_scale);
	Constructor.Bind("vsync", &Settings.vsync);
	Constructor.Bind("occlusion", &Settings.occlusion);
	Constructor.Bind("motion_blur", &Settings.motion_blur);
	Constructor.Bind("environment_map", &Settings.environment_map);
	Constructor.BindFunc("texture_size_name", [settings = &Settings](Rml::Variant &Value) { Value = std::format("{} px", size_of(settings->texture_size, smallest_texture)); });
	Constructor.BindFunc(
	    "cab_texture_size_name", [settings = &Settings](Rml::Variant &Value) { Value = std::format("{} px", size_of(settings->cab_texture_size, smallest_texture)); });
	Constructor.BindFunc("shadow_size_name", [settings = &Settings](Rml::Variant &Value) { Value = std::format("{} px", size_of(settings->shadow_size, smallest_texture)); });
	Constructor.BindFunc("anisotropy_name", [settings = &Settings](Rml::Variant &Value) {
		if (settings->anisotropy == 0)
			Value = level_name(0, 0, 0);
		else
			Value = std::format("{}x", size_of(settings->anisotropy, 1));
	});
	Constructor.BindFunc("antialiasing_name", [settings = &Settings](Rml::Variant &Value) { Value = Translations.lookup_s(antialiasing_of(settings->antialiasing).name); });
	Constructor.BindFunc("antialiasing_last", [saved = &Saved](Rml::Variant &Value) { Value = antialiasing_last(saved->antialiasing); });
	Constructor.BindFunc("occlusion_name", [settings = &Settings](Rml::Variant &Value) {
		Value = Translations.lookup_s(occlusion_names[static_cast<std::size_t>(std::clamp(settings->occlusion, 0, 2))]);
	});
	Constructor.BindFunc("restart_changed", [settings = &Settings, saved = &Saved](Rml::Variant &Value) { Value = *settings != *saved; });
}

void bind_sound(Rml::DataModelConstructor &Constructor)
{
	bind_float(Constructor, "volume", [] { return Global.AudioVolume; }, [](float const Volume) { Global.AudioVolume = std::clamp(Volume, 0.f, 2.f); });
	bind_float(Constructor, "volume_vehicle", [] { return Global.VehicleVolume; }, [](float const Volume) { set_volume(Global.VehicleVolume, Volume); });
	bind_float(
	    Constructor, "volume_positional", [] { return Global.EnvironmentPositionalVolume; },
	    [](float const Volume) { set_volume(Global.EnvironmentPositionalVolume, Volume); });
	bind_float(
	    Constructor, "volume_ambient", [] { return Global.EnvironmentAmbientVolume; },
	    [](float const Volume) { set_volume(Global.EnvironmentAmbientVolume, Volume); });
	bind_float(Constructor, "radio", &radio_volume, &set_radio_volume);
}

// the parts of the hud shown: all of them, or the speed and the limit alone
void set_hud_parts(bool const All)
{
	Global.ui_hud_ahead = All;
	Global.ui_hud_controls = All;
	Global.ui_hud_speedbar = All;
	Global.ui_hud_hint = All;
}

// the settings of the interface, which take effect at once
void bind_interface(Rml::DataModelConstructor &Constructor)
{
	Constructor.Bind("hint_keys", &Global.ui_hints_keys);
	Constructor.Bind("hud_ahead", &Global.ui_hud_ahead);
	Constructor.Bind("hud_controls", &Global.ui_hud_controls);
	Constructor.Bind("hud_speedbar", &Global.ui_hud_speedbar);
	Constructor.Bind("hud_hint", &Global.ui_hud_hint);
	bind_float(
	    Constructor, "hud_opacity", [] { return Global.ui_hud_opacity; },
	    [](float const Opacity) { Global.ui_hud_opacity = std::clamp(quantize(Opacity, 0.01f), 0.f, 1.f); });
	Constructor.BindEventCallback("hud_full", [](Rml::DataModelHandle, Rml::Event &, Rml::VariantList const &) { set_hud_parts(true); });
	Constructor.BindEventCallback("hud_minimal", [](Rml::DataModelHandle, Rml::Event &, Rml::VariantList const &) { set_hud_parts(false); });
}

// the settings which take effect at once as eu07.ini holds them
std::vector<ini_settings::value> settings_values()
{
	std::vector<ini_settings::value> values;
	values.emplace_back("basedrawrange", std::format("{:.0f}", Global.BaseDrawRange));
	values.emplace_back("gfx.grass", yes_no(Global.gfx_grass));
	values.emplace_back("gfx.grass.distance", std::format("{:.0f}", Global.gfx_grass_distance));
	values.emplace_back("gfx.grass.density", std::format("{:.1f}", Global.gfx_grass_density));
	values.emplace_back("gfx.smoke", yes_no(Global.Smoke));
	values.emplace_back("gfx.clouds", level_key(Global.gfx_clouds, 0, 4));
	values.emplace_back("gfx.fog.quality", level_key(Global.gfx_fog_quality, 1, 4));
	values.emplace_back("gfx.postfx.bloom", yes_no(Global.gfx_postfx_bloom));
	values.emplace_back("gfx.ssr", level_key(Global.gfx_ssr, 0, 3));
	values.emplace_back("gfx.lights.shadows", level_key(Global.gfx_lights_shadows, 0, 3));
	values.emplace_back("gfx.contactshadows", level_key(Global.gfx_contactshadows, 0, 3));
	values.emplace_back("gfx.shadow.rank.cutoff", std::to_string(Global.gfx_shadow_rank_cutoff));
	values.emplace_back("gfx.shadow.angle.min", std::format("{:.2f}", -Global.gfx_shadow_angle_min));
	values.emplace_back("catenary.solidrange", std::format("{:.0f}", CatenarySettings.solid_range));
	values.emplace_back("sound.volume", std::format("{:.2f}", Global.AudioVolume));
	values.emplace_back("sound.volume.radio", std::format("{:.2f}", radio_volume()));
	values.emplace_back("sound.volume.vehicle", std::format("{:.2f}", Global.VehicleVolume));
	values.emplace_back("sound.volume.positional", std::format("{:.2f}", Global.EnvironmentPositionalVolume));
	values.emplace_back("sound.volume.ambient", std::format("{:.2f}", Global.EnvironmentAmbientVolume));
	values.emplace_back("ui.hints.keys", yes_no(Global.ui_hints_keys));
	values.emplace_back("ui.hud.ahead", yes_no(Global.ui_hud_ahead));
	values.emplace_back("ui.hud.controls", yes_no(Global.ui_hud_controls));
	values.emplace_back("ui.hud.speedbar", yes_no(Global.ui_hud_speedbar));
	values.emplace_back("ui.hud.hint", yes_no(Global.ui_hud_hint));
	values.emplace_back("ui.hud.opacity", std::format("{:.2f}", Global.ui_hud_opacity));
	return values;
}

// the settings which take effect after a restart, of those the player changed, as eu07.ini holds them
std::vector<ini_settings::value> restart_values(restart_settings const &Settings, restart_settings const &Saved)
{
	std::vector<ini_settings::value> values;
	auto const add = [&values](bool const Changed, char const *Key, std::string Text) {
		if (Changed)
			values.emplace_back(Key, std::move(Text));
	};
	add(Settings.texture_size != Saved.texture_size, "maxtexturesize", std::to_string(size_of(Settings.texture_size, smallest_texture)));
	add(Settings.cab_texture_size != Saved.cab_texture_size, "maxcabtexturesize", std::to_string(size_of(Settings.cab_texture_size, smallest_texture)));
	add(Settings.anisotropy != Saved.anisotropy, "anisotropicfiltering", std::to_string(size_of(Settings.anisotropy, 1)));
	add(Settings.sun_shadows != Saved.sun_shadows, "gfx.shadowmap.enabled", yes_no(Settings.sun_shadows));
	// the size and the range of the shadows; the second and the fourth number aren't read
	add(Settings.shadow_size != Saved.shadow_size, "shadowtune", std::format("{} 0 {:.0f} 0", size_of(Settings.shadow_size, smallest_texture), Global.shadowtune.range));
	add(Settings.render_scale != Saved.render_scale, "gfx.buffer.percent", std::to_string(Settings.render_scale));
	add(Settings.vsync != Saved.vsync, "vsync", yes_no(Settings.vsync));
	add(Settings.occlusion != Saved.occlusion, "gfx.postfx.ao", occlusion_keys[static_cast<std::size_t>(std::clamp(Settings.occlusion, 0, 2))]);
	add(Settings.motion_blur != Saved.motion_blur, "gfx.postfx.motionblur.enabled", yes_no(Settings.motion_blur));
	add(Settings.environment_map != Saved.environment_map, "gfx.envmap.enabled", yes_no(Settings.environment_map));
	if (Settings.antialiasing != Saved.antialiasing)
	{
		auto const &option{antialiasing_of(Settings.antialiasing)};
		values.emplace_back("gfx.antialiasing", option.key);
		// the old key, which sets the antialiasing too, set to agree
		if (option.multisampling >= 0)
			values.emplace_back("multisampling", std::to_string(option.multisampling));
	}
	return values;
}

// Text of eu07.ini with the settings of the menu in it
std::string with_settings(std::string_view const Text, menu_values const &Values)
{
	auto values{settings_values()};
	std::ranges::move(restart_values(Values.restart, Values.restart_saved), std::back_inserter(values));
	// the multisampling sets the antialiasing to msaa or none: read after gfx.antialiasing it would undo taa or dlss, so it's
	// commented out. with msaa or none it's written as well, agreeing
	auto const dropped{
	    Values.restart.antialiasing != Values.restart_saved.antialiasing && antialiasing_of(Values.restart.antialiasing).multisampling < 0 &&
	    ini_settings::read_after(Text, "multisampling", "gfx.antialiasing")};
	if (dropped)
		return ini_settings::with_values(ini_settings::commented_out(Text, "multisampling"), values);
	return ini_settings::with_values(Text, values);
}

// the eu07.ini the game reads: the one of the profile of the user, or the one of the game folder when the profile has none
std::filesystem::path settings_file()
{
	auto const profile{user_config_path("eu07.ini")};
	if (false == profile.empty() && std::filesystem::exists(profile))
		return profile;
	return std::filesystem::path{"eu07.ini"};
}

std::string path_text(std::filesystem::path const &Path)
{
	auto const text{Path.u8string()};
	return std::string{reinterpret_cast<char const *>(text.data()), text.size()};
}

// Text put in place of the file: written aside first, so a failed write leaves the file whole. returns: whether it's written
bool replace_file(std::filesystem::path const &Path, std::string const &Text)
{
	auto temporary{Path};
	temporary += ".tmp";
	{
		std::ofstream output{temporary, std::ios::binary | std::ios::trunc};
		output << Text;
		// a failed write may show only when the file is closed
		output.close();
		if (output.fail())
		{
			ErrorLog("settings: can't write " + path_text(temporary));
			return false;
		}
	}
	std::error_code error;
	std::filesystem::rename(temporary, Path, error);
	if (error)
	{
		ErrorLog("settings: can't replace " + path_text(Path) + ": " + error.message());
		return false;
	}
	return true;
}

// the settings written into eu07.ini, the rest of the file left as it was; save_status tells what became of it
void save_settings(menu_values &Values)
{
	auto const path{settings_file()};
	std::string text;
	{
		std::ifstream input{path, std::ios::binary};
		if (false == input.is_open())
		{
			ErrorLog("settings: can't read " + path_text(path));
			Values.save_status = STR("Can't save the settings to") + " " + path_text(path);
			return;
		}
		text.assign(std::istreambuf_iterator<char>{input}, std::istreambuf_iterator<char>{});
	}
	if (false == replace_file(path, with_settings(text, Values)))
	{
		Values.save_status = STR("Can't save the settings to") + " " + path_text(path);
		return;
	}
	WriteLog("settings: saved to " + path_text(path));
	Values.save_status = STR("Settings saved to") + " " + path_text(path);
	if (Values.restart != Values.restart_saved)
		Values.save_status += ". " + STR("Restart the simulator for all the changes to take effect.");
	Values.restart_saved = Values.restart;
}

// Save: with settings changed which take effect after a restart, the player is asked first
void request_save(menu_values &Values)
{
	Values.save_status.clear();
	if (Values.restart != Values.restart_saved)
	{
		Values.confirm_restart = true;
		return;
	}
	save_settings(Values);
}

// the keys of the controls of the driver which have one, with their descriptions of eu07_input-keyboard.ini (in Windows-1250 or
// UTF-8), or the names of the commands without one
std::vector<binding_row> binding_rows(keyboard_input const &Keyboard)
{
	std::vector<binding_row> rows;
	for (auto const &[command, setup] : Keyboard.bindings())
	{
		auto key{Keyboard.binding_hint(command)};
		if (key.empty())
			continue;
		auto description{std::get<std::string>(setup)};
		if (description.empty())
			description = simulation::Commands_descriptions[static_cast<std::size_t>(command)].name;
		else if (false == ini_settings::is_utf8(description))
			description = win1250_to_utf8(description);
		rows.emplace_back(std::move(description), std::move(key));
	}
	return rows;
}

void resume()
{
	command_relay relay;
	relay.post(user_command::pausetoggle, 0.0, 0.0, GLFW_RELEASE, 0);
}

// a page of the menu shown: main, settings, controls, quit or hud
void show_page(menu_values &Values, keyboard_input const &Keyboard, Rml::String const &Page)
{
	Values.page = Page;
	Values.save_status.clear();
	Values.confirm_restart = false;
	// the settings of the restart which weren't saved are dropped
	Values.restart = Values.restart_saved;
	if (Values.page == "controls")
		Values.bindings = binding_rows(Keyboard);
}

void bind_menu(Rml::DataModelConstructor &Constructor, menu_values &Values, keyboard_input const &Keyboard)
{
	if (auto row{Constructor.RegisterStruct<binding_row>()})
	{
		row.RegisterMember("action", &binding_row::action);
		row.RegisterMember("key", &binding_row::key);
	}
	Constructor.RegisterArray<std::vector<binding_row>>();
	Constructor.Bind("shown", &Values.shown);
	Constructor.Bind("page", &Values.page);
	Constructor.Bind("tab", &Values.tab);
	Constructor.Bind("save_status", &Values.save_status);
	Constructor.Bind("confirm_restart", &Values.confirm_restart);
	Constructor.Bind("radio_shown", &Values.radio_shown);
	Constructor.Bind("bindings", &Values.bindings);
	bind_graphics(Constructor);
	bind_restart_settings(Constructor, Values.restart, Values.restart_saved);
	bind_sound(Constructor);
	bind_interface(Constructor);
	Constructor.BindEventCallback("resume", [](Rml::DataModelHandle, Rml::Event &, Rml::VariantList const &) { resume(); });
	Constructor.BindEventCallback("quit", [](Rml::DataModelHandle, Rml::Event &, Rml::VariantList const &) { Application.queue_quit(false); });
	Constructor.BindEventCallback("save", [values = &Values](Rml::DataModelHandle, Rml::Event &, Rml::VariantList const &) { request_save(*values); });
	Constructor.BindEventCallback("save_confirmed", [values = &Values](Rml::DataModelHandle, Rml::Event &, Rml::VariantList const &) {
		values->confirm_restart = false;
		save_settings(*values);
	});
	Constructor.BindEventCallback("hud_reset", [values = &Values](Rml::DataModelHandle, Rml::Event &, Rml::VariantList const &) { values->hud_reset = true; });
	Constructor.BindEventCallback("show", [values = &Values, keyboard = &Keyboard](Rml::DataModelHandle, Rml::Event &, Rml::VariantList const &Arguments) {
		if (false == Arguments.empty())
			show_page(*values, *keyboard, Arguments.front().Get<Rml::String>());
	});
}

} // namespace

struct pause_menu::state
{
	menu_values values;
	rmlui::document document;
};

pause_menu::pause_menu(keyboard_input const &Keyboard) : m_keyboard(&Keyboard) {}

pause_menu::~pause_menu() = default;

bool pause_menu::open()
{
	auto opened{std::make_unique<state>()};
	auto const bound = [values = &opened->values, keyboard = m_keyboard](Rml::DataModelConstructor &Constructor) { bind_menu(Constructor, *values, *keyboard); };
	if (false == opened->document.open("pause_menu", "ui/pausemenu.rml", pausemenu_rml, bound))
		return false;
	m_state = std::move(opened);
	return true;
}

bool pause_menu::update(bool const Paused)
{
	if (m_failed || false == rmlui::active())
		return false;
	if (m_state == nullptr)
	{
		// loaded when it's needed
		if (false == Paused)
			return true;
		if (false == open())
		{
			m_failed = true;
			return false;
		}
	}
	auto &values{m_state->values};
	if (Paused != values.shown)
	{
		// each pause starts at the first page
		values.shown = Paused;
		show_page(values, *m_keyboard, "main");
		if (Paused)
			m_state->document.show(true);
		else
			m_state->document.hide();
	}
	values.radio_shown = simulation::Train != nullptr;
	if (Paused)
		m_state->document.dirty();
	return true;
}

bool pause_menu::on_key(int const Key, int const Action)
{
	if (Key != GLFW_KEY_ESCAPE || m_state == nullptr)
		return false;
	if (Action == GLFW_RELEASE)
	{
		auto const taken{m_escape};
		m_escape = false;
		return taken;
	}
	auto &values{m_state->values};
	if (false == values.shown || values.page == "main")
		return false;
	show_page(values, *m_keyboard, "main");
	m_escape = true;
	return true;
}

bool pause_menu::editing_hud() const
{
	return m_state != nullptr && m_state->values.shown && m_state->values.page == "hud";
}

bool pause_menu::take_hud_reset()
{
	return m_state != nullptr && std::exchange(m_state->values.hud_reset, false);
}

#else

struct pause_menu::state
{
};

pause_menu::pause_menu(keyboard_input const &Keyboard) : m_keyboard(&Keyboard) {}

pause_menu::~pause_menu() = default;

bool pause_menu::open()
{
	return false;
}

bool pause_menu::update(bool)
{
	return false;
}

bool pause_menu::on_key(int, int)
{
	return false;
}

bool pause_menu::editing_hud() const
{
	return false;
}

bool pause_menu::take_hud_reset()
{
	return false;
}

#endif
