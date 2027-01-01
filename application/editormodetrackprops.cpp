/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// properties of the selected tracks in the inspector: one sheet for one track and for many, a value shared by all of
// them shown as it is and values which differ as "different", a value typed or chosen going to all of them in one
// step of the undo; the properties copied from one track and pasted on others; the tracks like the selected ones
// selected in the whole scenery

#include "stdafx.h"
#include "application/editormode.h"
#include "application/editoruilayer.h"
#include "application/editormodeselftest.h"
#include "application/editormodeshared.h"
#include "application/editorcommandmenu.h"
#include "editor/editorArcReading.hpp"
#include "editor/editorCommands.hpp"
#include "editor/editorFormat.hpp"
#include "editor/editorGeometry.hpp"
#include "editor/editorTrackPresets.hpp"

#include "rendering/renderer.h"
#include "world/Track.h"
#include "utilities/Globals.h"
#include "world/TrackSleepers.h"
#include "scene/scenelayers.h"
#include "simulation/simulation.h"
#include "utilities/Logs.h"
#include "utilities/translation.h"
#include "utilities/utilities.h"

#include "imgui/imgui.h"
#include "imgui/imgui_internal.h"
#include "utilities/transparenthash.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <format>
#include <functional>
#include <limits>
#include <map>
#include <set>
#include <span>
#include <sstream>
#include <string>
#include <string_view>
#include <unordered_map>
#include <unordered_set>

namespace
{

using geometry::bezier;

int const kRailCategory{1};
std::size_t const kListedValues{8}; // in the tooltip of a property whose values differ
std::size_t const kLargeSelection{300}; // above it the values are gathered again only every few frames
double const kOutcomeSeconds{10.0}; // the line under a row telling how a value went

bool rail(TTrack const &Track)
{
	return (Track.iCategoryFlag & 15) == kRailCategory && false == Track.m_editorremoved && Track.visible();
}

// a number as short as it can be written: no trailing zeros
std::string decimal(double const Value, int const Digits)
{
	auto text{format("%.*f", Digits, Value)};
	if (text.find('.') != std::string::npos)
	{
		while (text.back() == '0')
			text.pop_back();
		if (text.back() == '.')
			text.pop_back();
	}
	return text == "-0" ? std::string{"0"} : text;
}

bool parse_number(std::string Text, double &Value)
{
	std::ranges::replace(Text, ',', '.');
	auto const *start{Text.c_str()};
	char *end{nullptr};
	Value = std::strtod(start, &end);
	if (end == start)
		return false;
	while (*end == ' ')
		++end;
	return *end == '\0' && std::isfinite(Value);
}

std::vector<std::string> words_of(std::string const &Text)
{
	std::istringstream stream{Text};
	std::vector<std::string> words;
	for (std::string word; stream >> word;)
		words.push_back(word);
	return words;
}

material_handle bed_of(TTrack const &Track)
{
	if (Track.eType == tt_Switch)
		return Track.SwitchExtension ? Track.SwitchExtension->m_material3 : null_handle;
	return Track.m_material2;
}

// what a track keeps of a texture typed into a field, as TTrack::Load() keeps it: the name, nothing for none
std::string keptName(std::string_view const Text)
{
	std::string name{Text};
	if (name == "none")
		return {};
	replace_slashes(name);
	return name;
}

// texture 1 or 2 of the track, or the trackbed of a switch, by the place of its name in TTrack::materialNames
material_handle heldMaterial(TTrack const &Track, std::size_t const Index)
{
	if (Index == 2)
		return Track.SwitchExtension ? Track.SwitchExtension->m_material3 : null_handle;
	return Index == 0 ? Track.m_material1 : Track.m_material2;
}

// the texture of the track is already the one typed; of the ones which don't load the names tell
bool holdsMaterial(TTrack const &Track, std::size_t const Index, material_handle const Material, std::string_view const Kept)
{
	return heldMaterial(Track, Index) == Material && (Material != null_handle || Track.materialNames[Index] == Kept);
}

// the name a field shows for the texture of the track: the name it keeps of one which didn't load, so a copied style carries it too
std::string shownMaterial(TTrack const &Track, std::size_t const Index)
{
	auto const material{heldMaterial(Track, Index)};
	if (material == null_handle && false == Track.materialNames[Index].empty())
		return Track.materialNames[Index];
	return editor_track::material_name(material);
}

// the material of a name a texture field shows, fetched once: a name which doesn't load would be looked for on the disk, and logged, at every frame
material_handle fieldMaterial(std::string const &Name)
{
	static std::unordered_map<std::string, material_handle, transparent_string_hash, std::equal_to<>> fetched;
	auto const [entry, fresh]{fetched.try_emplace(Name, null_handle)};
	if (fresh)
		entry->second = editor_track::fetch_material(Name);
	return entry->second;
}

// image of the first texture of a material, 0 while there's none; reading a texture takes a moment, a few of them go in a frame
std::uint64_t material_image(material_handle const Material)
{
	static int frame{-1};
	static int loads{0};
	if (Material == null_handle)
		return 0;
	auto const *data{GfxRenderer->Material(Material)};
	if (data == nullptr)
		return 0;
	auto const texture{data->GetTexture(0)};
	if (texture == null_handle)
		return 0;
	auto &image{GfxRenderer->Texture(texture)};
	if (false == image.get_is_ready())
	{
		if (frame != ImGui::GetFrameCount())
		{
			frame = ImGui::GetFrameCount();
			loads = 0;
		}
		if (loads >= 3)
			return 0;
		++loads;
		image.create();
	}
	return image.get_is_ready() ? static_cast<std::uint64_t>(image.get_id()) : 0;
}

std::string lowered(std::string Text)
{
	std::ranges::transform(Text, Text.begin(), [](unsigned char const Character) { return static_cast<char>(std::tolower(Character)); });
	return Text;
}

bool texture_extension(std::string_view const Extension)
{
	return Extension == ".dds" || Extension == ".ktx2" || Extension == ".tga" || Extension == ".png" || Extension == ".bmp" || Extension == ".jpg" || Extension == ".tex";
}

// a name in two lines under a tile: as much as fits, then the rest; the end, where the names differ, is kept when the rest is too long
std::pair<std::string, std::string> two_lines(std::string const &Text, float const Width)
{
	if (ImGui::CalcTextSize(Text.c_str()).x <= Width)
		return {Text, {}};
	std::size_t split{0};
	while (split < Text.size() && ImGui::CalcTextSize(Text.c_str(), Text.c_str() + split + 1).x <= Width)
		++split;
	while (split > 0 && (static_cast<unsigned char>(Text[split]) & 0xC0) == 0x80)
		--split;
	auto rest{Text.substr(split)};
	if (ImGui::CalcTextSize(rest.c_str()).x > Width)
	{
		while (rest.size() > 1 && ImGui::CalcTextSize(("..." + rest).c_str()).x > Width)
		{
			rest.erase(0, 1);
			while (false == rest.empty() && (static_cast<unsigned char>(rest.front()) & 0xC0) == 0x80)
				rest.erase(0, 1);
		}
		rest = "..." + rest;
	}
	return {Text.substr(0, split), rest};
}

// the text put into the buffer of a field, cut to what fits
void put_text(std::span<char> const Buffer, std::string_view const Text)
{
	*std::format_to_n(Buffer.data(), std::ssize(Buffer) - 1, "{}", Text).out = '\0';
}

// the width of each of Count buttons in a row across the panel
float button_width(int const Count)
{
	auto const spacing{ImGui::GetStyle().ItemSpacing.x};
	return std::max(1.0f, (ImGui::GetContentRegionAvail().x - spacing * static_cast<float>(Count - 1)) / static_cast<float>(Count));
}

enum class field
{
	number,
	text,
	choice,
	check,
	texture,
	slider // a number dragged between least and most, or typed with Ctrl+click
};

// parts of the sheet, in their order
enum section : int
{
	traffic,
	look,
	look_bed,
	look_sleepers,
	ride
};

// what can be pasted, each by itself
enum group : int
{
	speed,
	surroundings,
	overhead_line,
	circuits,
	rails,
	trackbed,
	trackbed_shape,
	sleepers,
	ride_sound,
	frogs,
	sleeper_placement, // spacing and shift of the sleepers and of the trackbed under them, apart from their models
	blending, // how far from the ends the textures blend into those of the tracks joined there
	gauge, // of its own: pasting how a track rides or sounds doesn't change its gauge
	group_count
};

std::array<char const *, group_count> const kGroupLabels{"Speed", "Environment", "Overhead line", "Track circuits", "Rails", "Trackbed", "Shape of the trackbed", "Sleepers", "Ride and sound", "Frog and check rails", "Sleeper placement", "Texture blending", "Gauge"};
// the groups as the presets keep them in their file, by names which don't change with the order of the groups
std::array<char const *, group_count> const kGroupKeys{"speed", "environment", "overhead", "circuits", "rails", "trackbed", "bedshape", "sleepers", "ride", "frogs", "sleeperplacement", "blending", "gauge"};

struct track_property
{
	char const *key{""}; // names it in the self-tests and in the copied properties
	field kind{field::number};
	int part{section::traffic};
	int group{group::speed};
	bool rebuild{false}; // the geometry of the track is made again after a change
	bool late{false};    // pasted after the others, it depends on them
	bool more{false};
	int texture{-1};     // which list of the textures on the tracks: 0 rails, 1 trackbed
	float least{0.f};    // the range of a slider
	float most{1.f};
	char const *label{""};
	char const *tooltip{""};
	char const *empty{nullptr}; // hint of an empty field
	std::vector<char const *> choices;
	std::function<bool(TTrack const &)> applies;
	std::function<std::string(TTrack const &)> get;
	// false: the text doesn't fit the track or changes nothing, the track stays as it was
	std::function<bool(TTrack &, std::string const &)> set;
};

track_property &add(std::vector<track_property> &List, char const *Key, field const Kind, int const Part, int const Group, char const *Label, char const *Tooltip)
{
	auto &property{List.emplace_back()};
	property.key = Key;
	property.kind = Kind;
	property.part = Part;
	property.group = Group;
	property.label = Label;
	property.tooltip = Tooltip;
	property.applies = [](TTrack const &Track) { return Track.m_visible; };
	return property;
}

// a number kept in a member of the track, Least the lowest value it takes
void add_float(std::vector<track_property> &List, char const *Key, int const Part, int const Group, char const *Label, char const *Tooltip, float TTrack::*Member, int const Digits, float const Least, bool const Rebuild)
{
	auto &property{add(List, Key, field::number, Part, Group, Label, Tooltip)};
	property.rebuild = Rebuild;
	property.get = [Member, Digits](TTrack const &Track) { return decimal(Track.*Member, Digits); };
	property.set = [Member, Digits, Least](TTrack &Track, std::string const &Text) {
		double value;
		if (false == parse_number(Text, value))
			return false;
		auto const clamped{std::max(Least, static_cast<float>(value))};
		if (decimal(clamped, Digits) == decimal(Track.*Member, Digits))
			return false;
		Track.*Member = clamped;
		return true;
	};
}

// the speed limit of one path of a switch (0 main, 1 diverging), the other one kept
void add_path_speed(std::vector<track_property> &List, int const Path, char const *Key, char const *Label, char const *Tooltip)
{
	auto &property{add(List, Key, field::number, section::traffic, group::speed, Label, Tooltip)};
	property.applies = [](TTrack const &Track) { return Track.eType == tt_Switch && Track.SwitchExtension; };
	property.empty = "no limit";
	property.get = [Path](TTrack const &Track) {
		auto const velocity{editor_track::path_velocity(Track, Path)};
		return velocity < 0.0 ? std::string{} : decimal(velocity, 1);
	};
	property.set = [Path](TTrack &Track, std::string const &Text) {
		double velocity{-1.0};
		if (false == words_of(Text).empty() && false == parse_number(Text, velocity))
			return false;
		// as editor_track::path_velocities() keeps it
		velocity = velocity < 0.0 ? -1.0 : std::max(2.0, velocity);
		if (std::abs(editor_track::path_velocity(Track, Path) - velocity) < 1e-6)
			return false;
		auto const other{editor_track::path_velocity(Track, 1 - Path)};
		editor_track::path_velocities(Track, Path == 0 ? velocity : other, Path == 0 ? other : velocity);
		return true;
	};
}

bool any_track(TTrack const &)
{
	return true;
}

float constexpr kLowest{std::numeric_limits<float>::lowest()};

// the helpers of make_properties() below, a few properties of the sheet each, in their order in it
void add_speeds(std::vector<track_property> &list)
{
	{
		auto &property{add(list, "speed", field::number, section::traffic, group::speed, "Speed (km/h)", "Speed limit of the track for the AI drivers and the timetable.\nEmpty or -1: no limit of its own")};
		property.applies = any_track;
		property.empty = "no limit";
		property.get = [](TTrack const &Track) {
			auto const velocity{editor_track::velocity(Track)};
			return velocity < 0.0 ? std::string{} : decimal(velocity, 1);
		};
		property.set = [](TTrack &Track, std::string const &Text) {
			double velocity{-1.0};
			if (false == words_of(Text).empty() && false == parse_number(Text, velocity))
				return false;
			if (velocity < 0.0)
				velocity = -1.0;
			if (std::abs(editor_track::velocity(Track) - velocity) < 1e-6)
				return false;
			editor_track::velocity(Track, velocity);
			return true;
		};
	}
	add_path_speed(list, 0, "speedmain", "Speed on the main track (km/h)", "Speed limit of the main path of the switch, from point 1 to point 2.\nEmpty: no limit of its own");
	add_path_speed(list, 1, "speeddiverging", "Speed on the diverging track (km/h)", "Speed limit of the diverging path of the switch, from point 3 to point 4.\nEmpty: no limit of its own");
}

void add_environment(std::vector<track_property> &list)
{
	auto &property{add(list, "environment", field::choice, section::traffic, group::surroundings, "Environment", "Surroundings of the track, they affect the sound of the passing vehicles")};
	property.applies = any_track;
	property.choices = {"flat", "mountains", "canyon", "tunnel", "bridge", "bank"};
	property.get = [](TTrack const &Track) { return std::to_string(std::clamp(static_cast<int>(Track.eEnvironment), 0, 5)); };
	property.set = [](TTrack &Track, std::string const &Text) {
		double index;
		if (false == parse_number(Text, index) || index < 0.0 || index > 5.0 || static_cast<int>(index) == static_cast<int>(Track.eEnvironment))
			return false;
		Track.eEnvironment = static_cast<TEnvironmentType>(static_cast<int>(index));
		return true;
	};
}

// the choice in the list which stands for the state of the overhead line
char const *overhead_choice(float const Overhead)
{
	if (Overhead < 0.f)
		return "0";
	return Overhead == 0.f ? "1" : "2";
}

// the state of the overhead line of the choice, the speed limit the track has kept
float overhead_chosen(int const mode, float const Overhead)
{
	if (mode == 0)
		return -1.f;
	if (mode == 1)
		return 0.f;
	return Overhead > 0.f ? Overhead : 40.f;
}

void add_overhead_line(std::vector<track_property> &list)
{
	{
		auto &property{add(list, "overhead", field::choice, section::traffic, group::overhead_line, "Overhead line", "State of the overhead line over the track: the trains coast through a section with no current,\nor lower the pantographs and keep to the speed limit given")};
		property.applies = any_track;
		property.more = true;
		property.choices = {"Normal", "No current, coasting", "Pantographs lowered, speed limit"};
		property.get = [](TTrack const &Track) { return std::string{overhead_choice(Track.fOverhead)}; };
		property.set = [](TTrack &Track, std::string const &Text) {
			double index;
			if (false == parse_number(Text, index) || index < 0.0 || index > 2.0)
				return false;
			auto const mode{static_cast<int>(index)};
			auto const overhead{overhead_chosen(mode, Track.fOverhead)};
			if (overhead == Track.fOverhead)
				return false;
			editor_track::overhead(Track, overhead);
			return true;
		};
	}
	{
		auto &property{add(list, "overheadspeed", field::number, section::traffic, group::overhead_line, "Speed with the pantographs lowered (km/h)", "Speed limit of the trains with the pantographs lowered")};
		property.more = true;
		property.applies = [](TTrack const &Track) { return Track.fOverhead > 0.f; };
		property.get = [](TTrack const &Track) { return decimal(Track.fOverhead, 0); };
		property.set = [](TTrack &Track, std::string const &Text) {
			double limit;
			if (false == parse_number(Text, limit))
				return false;
			auto const overhead{std::max(1.f, static_cast<float>(limit))};
			if (overhead == Track.fOverhead)
				return false;
			editor_track::overhead(Track, overhead);
			return true;
		};
	}
}

void add_circuits(std::vector<track_property> &list)
{
	auto &property{add(list, "circuits", field::text, section::traffic, group::circuits, "Track circuits", "Names of the track circuits (isolated) the track belongs to, separated by spaces.\nA name which doesn't exist yet makes a new circuit. Tracks with vehicles on them keep theirs")};
	property.applies = any_track;
	property.more = true;
	property.empty = "no circuits";
	property.get = [](TTrack const &Track) {
		std::string text;
		for (auto const *isolated : Track.Isolated)
			text += (text.empty() ? "" : " ") + isolated->asName;
		return text;
	};
	property.set = [get = property.get](TTrack &Track, std::string const &Text) {
		auto const names{words_of(Text)};
		std::string joined;
		for (auto const &name : names)
			joined += (joined.empty() ? "" : " ") + name;
		if (false == Track.Dynamics.empty() || joined == get(Track))
			return false;
		editor_track::isolated(Track, names);
		return true;
	};
}

void add_rails(std::vector<track_property> &list)
{
	{
		auto &property{add(list, "rails", field::texture, section::look, group::rails, "Rails", "Texture of the rails; of both paths of a switch, those of its diverging track can then be set apart.\nA material dragged from the texture browser can be dropped here")};
		property.rebuild = true;
		property.texture = 0;
		property.empty = "No texture";
		property.get = [](TTrack const &Track) { return shownMaterial(Track, 0); };
		property.set = [](TTrack &Track, std::string const &Text) {
			auto const material{editor_track::fetch_material(Text)};
			auto const kept{keptName(Text)};
			if (holdsMaterial(Track, 0, material, kept) && (Track.eType != tt_Switch || holdsMaterial(Track, 1, material, kept)))
				return false;
			Track.m_material1 = material;
			Track.materialNames[0] = kept;
			if (Track.eType == tt_Switch)
			{
				Track.m_material2 = material;
				Track.materialNames[1] = kept;
			}
			return true;
		};
	}
	{
		// a switch keeps the rails of its path 2 in its second texture, its trackbed is m_material3
		auto &property{add(list, "rails2", field::texture, section::look, group::rails, "Rails of the diverging track",
		                   "Texture of the rails of the diverging track of the switch.\nThe main track keeps the texture of the rails above.\nA material dragged from the texture browser can be dropped here")};
		property.rebuild = true;
		property.late = true; // after the rails, which set both paths
		property.texture = 0;
		property.empty = "No texture";
		property.applies = [](TTrack const &Track) { return Track.m_visible && Track.eType == tt_Switch; };
		property.get = [](TTrack const &Track) { return shownMaterial(Track, 1); };
		property.set = [](TTrack &Track, std::string const &Text) {
			auto const material{editor_track::fetch_material(Text)};
			auto const kept{keptName(Text)};
			if (Track.eType != tt_Switch || holdsMaterial(Track, 1, material, kept))
				return false;
			Track.m_material2 = material;
			Track.materialNames[1] = kept;
			return true;
		};
	}
}

void add_rail_profile(std::vector<track_property> &list)
{
	// the profiles of the rails the game has (models/tory/railprofile_*), the first: none, the default shape
	static std::array const profiles = {"", "s60", "uic60", "s49", "s42", "s39", "s30pn", "s30din", "s24", "s20", "s18", "s14", "s10", "r-65", "ri60n", "lk1"};
	auto &property{add(list, "railprofile", field::choice, section::look, group::rails, "Rail profile",
	                   "Shape of the rails, the railprofile of the track. It also picks the switch templates of the rail: S60 60E1, S49 49E1.\nNo profile: the default shape, and the templates of all the rails are offered")};
	property.rebuild = true;
	property.more = true;
	property.applies = [](TTrack const &Track) { return Track.m_visible && (Track.iCategoryFlag & 15) == 1; };
	property.choices = {"No profile", "S60 (60E1)", "UIC60", "S49 (49E1)", "S42", "S39", "S30 PN", "S30 DIN", "S24", "S20", "S18", "S14", "S10", "R65", "Ri60N", "LK1"};
	property.get = [](TTrack const &Track) {
		auto const at{std::ranges::find_if(profiles, [&](char const *Name) { return Track.m_profile1.first == Name; })};
		return at != std::end(profiles) ? std::to_string(at - std::begin(profiles)) : Track.m_profile1.first;
	};
	property.set = [](TTrack &Track, std::string const &Text) {
		double index;
		if (false == parse_number(Text, index) || index < 0.0 || index >= static_cast<double>(std::size(profiles)))
			return false;
		std::string const name{profiles[static_cast<int>(index)]};
		if (name == Track.m_profile1.first)
			return false;
		Track.rail_profile(name);
		return true;
	};
}

void add_trackbed(std::vector<track_property> &list)
{
	auto &property{add(list, "trackbed", field::texture, section::look, group::trackbed, "Trackbed", "Texture of the trackbed (ballast) under the rails.\nA material dragged from the texture browser can be dropped here")};
	property.rebuild = true;
	property.texture = 1;
	property.empty = "No texture";
	property.applies = [](TTrack const &Track) { return Track.m_visible && (Track.eType != tt_Switch || Track.SwitchExtension != nullptr); };
	property.get = [](TTrack const &Track) { return shownMaterial(Track, Track.eType == tt_Switch ? 2 : 1); };
	property.set = [](TTrack &Track, std::string const &Text) {
		auto const material{editor_track::fetch_material(Text)};
		auto const kept{keptName(Text)};
		std::size_t const index{Track.eType == tt_Switch ? 2u : 1u};
		if ((index == 2 && Track.SwitchExtension == nullptr) || holdsMaterial(Track, index, material, kept))
			return false;
		(index == 2 ? Track.SwitchExtension->m_material3 : Track.m_material2) = material;
		Track.materialNames[index] = kept;
		return true;
	};
}

void add_frogs(std::vector<track_property> &list)
{
	{
		auto &property{add(list, "movablenose", field::check, section::look, group::frogs, "Movable nose", "The nose of the frog moves with the blades over to the wing rail of the track set, leaving no gap; the frog has no check rails")};
		property.rebuild = true;
		property.applies = [](TTrack const &Track) { return Track.eType == tt_Switch && Track.SwitchExtension != nullptr; };
		property.get = [](TTrack const &Track) { return std::string{Track.SwitchExtension->m_movablenose ? "1" : "0"}; };
		property.set = [](TTrack const &Track, std::string_view const Text) {
			auto const movable{Text == "1"};
			if (movable == Track.SwitchExtension->m_movablenose)
				return false;
			Track.SwitchExtension->m_movablenose = movable;
			return true;
		};
	}
}

// a measure of the blades of a switch
void add_blade(std::vector<track_property> &list, char const *Key, char const *Label, char const *Tooltip, double TSwitchExtension::*Member)
{
	auto &property{add(list, Key, field::number, section::look, group::frogs, Label, Tooltip)};
	property.rebuild = true;
	property.applies = [](TTrack const &Track) { return Track.eType == tt_Switch && Track.SwitchExtension != nullptr; };
	property.get = [Member](TTrack const &Track) { return decimal(( *Track.SwitchExtension ).*Member, 3); };
	property.set = [Member](TTrack const &Track, std::string const &Text) {
		double value;
		if (false == parse_number(Text, value))
			return false;
		value = std::max(0.0, value);
		if (decimal(value, 3) == decimal(( *Track.SwitchExtension ).*Member, 3))
			return false;
		( *Track.SwitchExtension ).*Member = value;
		return true;
	};
}

void add_blades(std::vector<track_property> &list)
{
	add_blade(list, "bladeheel", "Blade heel (m)", "Where the moving blades end, from the start of the switch, as the template of the switch gives it.\n0: as long as the flangeway of 58 mm behind them needs", &TSwitchExtension::m_bladeheel);
	add_blade(list, "bladethrow", "Blade throw (m)", "How far the tips of the blades move over between the two paths.\n0: the usual 0.160 m", &TSwitchExtension::m_bladethrow);
}

void add_blending(std::vector<track_property> &list)
{
	// how far from each end the ballast and the rails blend, apart: the ends of a plain track are p1 and p2, a switch has p4 as
	// the end of its second path; a switch blends its trackbed alone, not its rails
	struct blend_field
	{
		char const *key;
		char const *label;
		char const *tooltip;
		track_blend::kind kind;
		int end;
	};
	std::array const fields{
	    blend_field{"blendballast1", "Ballast blending at the start (m)", "How far from the start of the track the ballast fades into that of the track joined there, where their textures differ; 0: the joint stays sharp, whatever the track joined there has", track_blend::kind::ballast, 0},
	    blend_field{"blendballast2", "Ballast blending at the end (m)", "How far from the end of the track the ballast fades into that of the track joined there, where their textures differ; 0: the joint stays sharp, whatever the track joined there has", track_blend::kind::ballast, 1},
	    blend_field{"blendballast3", "Ballast blending at the diverging end (m)", "How far from the end of the diverging track of the switch its trackbed fades into the ballast of the track joined there, where their textures differ; 0: the joint stays sharp, whatever the track joined there has", track_blend::kind::ballast, 2},
	    blend_field{"blendrails1", "Rails blending at the start (m)", "How far from the start of the track the rails fade into those of the track joined there, where their textures differ; 0: the joint stays sharp, whatever the track joined there has", track_blend::kind::rails, 0},
	    blend_field{"blendrails2", "Rails blending at the end (m)", "How far from the end of the track the rails fade into those of the track joined there, where their textures differ; 0: the joint stays sharp, whatever the track joined there has", track_blend::kind::rails, 1}};
	for (auto const &blend : fields)
	{
		auto &property{add(list, blend.key, field::slider, section::look, group::blending, blend.label, blend.tooltip)};
		property.rebuild = true;
		property.more = true;
		property.least = 0.f;
		property.most = 20.f;
		auto const kind{static_cast<int>(blend.kind)};
		auto const end{blend.end};
		auto const onRails{blend.kind == track_blend::kind::rails};
		property.applies = [end, onRails](TTrack const &Track) {
			return Track.m_visible && (Track.iCategoryFlag & 15) == kRailCategory && (Track.eType == tt_Normal ? end < 2 : (Track.eType == tt_Switch && false == onRails));
		};
		property.get = [kind, end](TTrack const &Track) { return decimal(Track.m_blend[kind][end], 2); };
		property.set = [kind, end](TTrack &Track, std::string const &Text) {
			double length;
			if (false == parse_number(Text, length))
				return false;
			auto const clamped{static_cast<float>(std::max(0.0, length))};
			if (decimal(clamped, 2) == decimal(Track.m_blend[kind][end], 2))
				return false;
			Track.m_blend[kind][end] = clamped;
			return true;
		};
	}
}

// how deep the track has sunk into the ground (world/SunkenTrackBed.h), a slider for each of its values
void add_sunken(std::vector<track_property> &list)
{
	struct value
	{
		char const *key;
		char const *label;
		char const *tooltip;
		float track_bed::Sunken::*member;
		float most;
	};
	static std::array const values{
	    value{"sunken", "Sunk into the ground", "How far the ground has come up: 0 not at all, about 0.25 the sleepers just show, 0.75 the heads of the rails stick out, 1 level with them, more covers them until a train goes over. The blades of a switch push it aside", &track_bed::Sunken::between, track_bed::mostSunken},
	    value{"sunkenleft", "Sunk, left of the track", "The same outside the left rail, looking from the start of the track to its end", &track_bed::Sunken::left, track_bed::mostSunken},
	    value{"sunkenright", "Sunk, right of the track", "The same outside the right rail, looking from the start of the track to its end", &track_bed::Sunken::right, track_bed::mostSunken},
	    value{"sunkenpatches", "Patches", "How much the depth changes along the track, in waves of 10 to 30 m", &track_bed::Sunken::patches, 1.f},
	    value{"sunkenrough", "Unevenness of the ground", "1: soil going up and down by a few centimetres, 0: flat, with a sharp edge, as for a paving", &track_bed::Sunken::rough, 1.f}};
	for (auto const &entry : values)
	{
		auto &property{add(list, entry.key, field::slider, section::look_bed, group::trackbed_shape, entry.label, entry.tooltip)};
		property.rebuild = true;
		property.most = entry.most;
		property.applies = [](TTrack const &Track) { return Track.m_visible && (Track.eType == tt_Normal || Track.eType == tt_Switch) && (Track.iCategoryFlag & 15) == kRailCategory; };
		property.get = [member = entry.member](TTrack const &Track) { return decimal(Track.m_sunken.*member, 2); };
		property.set = [member = entry.member, most = entry.most](TTrack &Track, std::string const &Text) {
			double number;
			if (false == parse_number(Text, number))
				return false;
			auto const clamped{std::clamp(static_cast<float>(number), 0.f, most)};
			if (decimal(clamped, 2) == decimal(Track.m_sunken.*member, 2))
				return false;
			// the sides go along with the middle until they're set apart
			auto const together{member == &track_bed::Sunken::between && Track.m_sunken.uniform()};
			auto values{Track.m_sunken};
			values.*member = clamped;
			if (together)
			{
				values.left = clamped;
				values.right = clamped;
			}
			Track.sunken(values);
			return true;
		};
	}
}

void add_trackbed_shape(std::vector<track_property> &list)
{
	add_float(list, "texlength", section::look_bed, group::trackbed_shape, "Texture length (m)", "Length after which the texture of the rails and the trackbed repeats", &TTrack::fTexLength, 2, 0.01f, true);
	{
		auto &property{add(list, "bedheight", field::number, section::look_bed, group::trackbed_shape, "Trackbed height (m)", "Height of the slope of the trackbed: how far its outer edge lies below its top, the level of the rail foot")};
		property.rebuild = true;
		property.get = [](TTrack const &Track) { return decimal(editor_track::texture_height(Track), 3); };
		property.set = [](TTrack &Track, std::string const &Text) {
			double height;
			if (false == parse_number(Text, height) || decimal(height, 3) == decimal(editor_track::texture_height(Track), 3))
				return false;
			editor_track::texture_height(Track, static_cast<float>(height));
			return true;
		};
	}
	add_float(list, "bedwidth", section::look_bed, group::trackbed_shape, "Trackbed width (m)", "Width of the trackbed outside of the rail", &TTrack::fTexWidth, 3, kLowest, true);
	add_float(list, "bedslope", section::look_bed, group::trackbed_shape, "Trackbed slope (m)", "Horizontal reach of the slope at the outer edge of the trackbed", &TTrack::fTexSlope, 3, kLowest, true);
	add_sunken(list);
}

// the ready shapes of the trackbed, their values as the rows of its shape have them
struct bed_shape
{
	char const *label;
	char const *height;
	char const *width;
	char const *slope;
	std::array<char const *, 5> sunken; // between, left, right, patches, rough
};
std::array<bed_shape, 14> const kBedShapes{{{STRN("Full ballast"), "0.6", "0.9", "0.9", {"0", "0", "0", "0", "1"}},
                                            {STRN("Low ballast"), "0.2", "0.5", "1.1", {"0", "0", "0", "0", "1"}},
                                            {STRN("Fouled ballast"), "0.2", "0.5", "1.1", {"0.1", "0.1", "0.1", "0", "1"}},
                                            {STRN("Sunk, the sleepers show"), "0.2", "0.6", "1.1", {"0.25", "0.25", "0.25", "0", "1"}},
                                            {STRN("Sunk, the sleepers covered"), "0.2", "0.6", "1.1", {"0.5", "0.5", "0.5", "0", "1"}},
                                            {STRN("Sunk, the heads stick out"), "0.2", "0.6", "1.1", {"0.75", "0.75", "0.75", "0", "1"}},
                                            {STRN("Level with the heads, grooves"), "0.2", "0.6", "1.1", {"1", "1", "1", "0", "1"}},
                                            {STRN("Covered, a train uncovers it"), "0.2", "0.6", "1.1", {"1.2", "1.2", "1.2", "0", "1"}},
                                            {STRN("Covered in patches"), "0.2", "0.6", "1.1", {"0.9", "0.9", "0.9", "0.6", "1"}},
                                            {STRN("Filled between the rails"), "0.2", "0.5", "1.1", {"0.4", "0", "0", "0", "1"}},
                                            {STRN("Worn hollow"), "0.2", "0.6", "1.1", {"0.1", "0.4", "0.4", "0", "1"}},
                                            {STRN("Path on the right"), "0.2", "1.2", "1.1", {"0.25", "0.25", "0.45", "0", "1"}},
                                            {STRN("One rail gone"), "0.2", "0.6", "1.1", {"0.8", "1.2", "0.4", "0.2", "1"}},
                                            {STRN("Paved, with grooves"), "0.2", "0.6", "0.1", {"1", "1", "1", "0", "0.05"}}}};

void add_sleeper_model(std::vector<track_property> &list)
{
	{
		auto &property{add(list, "sleepermodel", field::text, section::look_sleepers, group::sleepers, "Sleeper model", "Path of the .e3d model, as in the scenery file")};
		property.rebuild = true;
		property.empty = "no model";
		property.get = [](TTrack const &Track) { return Track.m_sleeper_model_name; };
		property.set = [](TTrack &Track, std::string const &Text) {
			auto const words{words_of(Text)};
			auto const model{words.empty() ? std::string{} : words.front()};
			if (model == Track.m_sleeper_model_name)
				return false;
			Track.m_sleeper_model_name = model;
			if (model.empty())
				Track.m_sleeper_enabled = false;
			return true;
		};
	}
	{
		auto &property{add(list, "sleepers", field::check, section::look_sleepers, group::sleepers, "Sleeper models", "Repeats the model along the track, the sleepers in place of the drawn trackbed.\nOnly on the tracks with a sleeper model")};
		property.rebuild = true;
		property.late = true;
		property.get = [](TTrack const &Track) { return std::string{Track.m_sleeper_enabled ? "1" : "0"}; };
		property.set = [](TTrack &Track, std::string_view const Text) {
			auto const enabled{Text == "1"};
			if (enabled == Track.m_sleeper_enabled || (enabled && Track.m_sleeper_model_name.empty()))
				return false;
			Track.m_sleeper_enabled = enabled;
			return true;
		};
	}
}

void add_sleeper_skin(std::vector<track_property> &list)
{
	auto &property{add(list, "sleeperskin", field::text, section::look_sleepers, group::sleepers, "Sleeper skin", "Replaceable skin of the model, empty: the one of the model")};
	property.rebuild = true;
	property.empty = "of the model";
	property.get = [](TTrack const &Track) { return Track.m_sleeper_skin_name; };
	property.set = [](TTrack &Track, std::string const &Text) {
		auto const words{words_of(Text)};
		auto skin{words.empty() ? std::string{} : words.front()};
		if (skin == "none")
			skin.clear();
		if (skin == Track.m_sleeper_skin_name)
			return false;
		Track.m_sleeper_skin_name = skin;
		return true;
	};
}

// the models of sleepers and timbers of the scenery data, chosen by the name; the first choice leaves the default one
struct model_pack
{
	std::vector<std::string> sleeperNames;
	std::vector<std::string> timbers;
};

model_pack read_model_pack()
{
	model_pack pack;
	for (auto const &model : track_sleepers::pack_models())
		(model.timber ? pack.timbers : pack.sleeperNames).push_back(model.name);
	return pack;
}

model_pack const &sleeper_models()
{
	static model_pack const pack{read_model_pack()};
	return pack;
}

std::vector<char const *> model_choices(std::vector<std::string> const &Models)
{
	std::vector<char const *> result{"(default)"};
	for (auto const &model : Models)
		result.push_back(model.c_str());
	return result;
}

int model_index(std::vector<std::string> const &Models, std::string const &Name)
{
	auto const found{std::ranges::find(Models, Name)};
	return found == Models.end() ? 0 : static_cast<int>(found - Models.begin()) + 1;
}

void add_sleeper_pack(std::vector<track_property> &list)
{
	auto &property{add(list, "sleeperpack", field::choice, section::look_sleepers, group::sleepers, "Sleeper model from the pack", "Model of the sleepers of the track running alone, of the models of sleepers in the scenery data, laid as 3D sleepers\nin place of the default ones")};
	property.rebuild = true;
	property.choices = model_choices(sleeper_models().sleeperNames);
	property.get = [](TTrack const &Track) { return std::to_string(Track.m_sleeper_enabled ? model_index(sleeper_models().sleeperNames, Track.m_sleeper_model_name) : 0); };
	property.set = [](TTrack &Track, std::string const &Text) {
		double index;
		if (false == parse_number(Text, index) || index < 0.0 || index > static_cast<double>(sleeper_models().sleeperNames.size()))
			return false;
		auto const model{index < 1.0 ? std::string{} : sleeper_models().sleeperNames[static_cast<std::size_t>(index) - 1]};
		if (model == (Track.m_sleeper_enabled ? Track.m_sleeper_model_name : std::string{}))
			return false;
		Track.m_sleeper_model_name = model;
		Track.m_sleeper_enabled = (false == model.empty());
		return true;
	};
}

void add_timber_pack(std::vector<track_property> &list)
{
	{
		auto &property{add(list, "timbermodel", field::choice, section::look_sleepers, group::sleepers, "Timber model", "Model of the timbers under the switch or the crossing the track is part of, of the models of timbers in the scenery data,\nin place of the default ones. It's put together from its submodels begin, main and end to the length of each timber")};
		property.rebuild = true;
		property.choices = model_choices(sleeper_models().timbers);
		property.get = [](TTrack const &Track) { return std::to_string(model_index(sleeper_models().timbers, Track.m_timber_model_name)); };
		property.set = [](TTrack &Track, std::string const &Text) {
			double index;
			if (false == parse_number(Text, index) || index < 0.0 || index > static_cast<double>(sleeper_models().timbers.size()))
				return false;
			auto const model{index < 1.0 ? std::string{} : sleeper_models().timbers[static_cast<std::size_t>(index) - 1]};
			if (model == Track.m_timber_model_name)
				return false;
			Track.m_timber_model_name = model;
			return true;
		};
	}
	{
		auto &property{add(list, "timberskin", field::text, section::look_sleepers, group::sleepers, "Timber skin", "Replaceable skin of the timber model, empty: the one of the model")};
		property.rebuild = true;
		property.empty = "of the model";
		property.get = [](TTrack const &Track) { return Track.m_timber_skin_name; };
		property.set = [](TTrack &Track, std::string const &Text) {
			auto const words{words_of(Text)};
			auto skin{words.empty() ? std::string{} : words.front()};
			if (skin == "none")
				skin.clear();
			if (skin == Track.m_timber_skin_name)
				return false;
			Track.m_timber_skin_name = skin;
			return true;
		};
	}
}

void add_sleeper_placement(std::vector<track_property> &list)
{
	add_float(list, "sleeperspacing", section::look_sleepers, group::sleeper_placement, "Sleeper spacing (m)", "Distance between the sleepers along the track", &TTrack::m_sleeper_frequency, 3, 0.1f, true);
	std::array const offsets{std::array{"sleeperside", "Sleeper shift sideways (m)", "Shift of each model sideways, to the right of the track"},
	                         std::array{"sleeperalong", "Sleeper shift along (m)", "Shift of each model along the track"},
	                         std::array{"sleeperup", "Sleeper shift up (m)", "Shift of each model up"}};
	for (int axis = 0; axis < 3; ++axis)
	{
		auto &property{add(list, offsets[axis][0], field::number, section::look_sleepers, group::sleeper_placement, offsets[axis][1], offsets[axis][2])};
		property.rebuild = true;
		property.get = [axis](TTrack const &Track) { return decimal(Track.m_sleeper_offset[axis], 3); };
		property.set = [axis](TTrack &Track, std::string const &Text) {
			double offset;
			if (false == parse_number(Text, offset) || decimal(offset, 3) == decimal(Track.m_sleeper_offset[axis], 3))
				return false;
			Track.m_sleeper_offset[axis] = static_cast<float>(offset);
			return true;
		};
	}
	add_float(list, "bedshift", section::look_sleepers, group::sleeper_placement, "Trackbed shift (m)", "Vertical shift of the drawn trackbed under the sleepers, negative lowers it", &TTrack::m_sleeper_ballast_z, 3, kLowest, true);
}

void add_wear(std::vector<track_property> &list)
{
	add_float(list, "friction", section::ride, group::ride_sound, "Friction", "Friction coefficient of the rails, 0.15 for the dry rails; lower values make the wheels slip", &TTrack::fFriction, 3, 0.f, false);
	list.back().applies = any_track;
	// the rails dip at the joints of an uneven track, every sound distance
	add_float(list, "sounddistance", section::ride, group::ride_sound, "Sound distance (m)", "Distance between the rail joints, sets the rhythm of the wheel clatter; 0: no clatter; -1: the rhythm of the track driven on before goes on", &TTrack::fSoundDistance, 1, -1.f, true);
	list.back().applies = any_track;
}

// a track of rails, its unevenness is felt
bool uneven_track(TTrack const &Track)
{
	return (Track.eType == tt_Normal || Track.eType == tt_Switch) && (Track.iCategoryFlag & 15) == 1;
}

// a component set apart from the unevenness, empty or negative: the unevenness
void add_uneven_component(std::vector<track_property> &list, char const *Key, char const *Label, char const *Tooltip, float track_uneven::attribute::*Member, std::function<bool(TTrack const &)> Applies)
{
	auto &fieldEntry{add(list, Key, field::number, section::ride, group::ride_sound, Label, Tooltip)};
	fieldEntry.applies = std::move(Applies);
	fieldEntry.rebuild = true;
	fieldEntry.empty = "as the unevenness";
	fieldEntry.get = [Member](TTrack const &Track) { return Track.m_uneven.*Member < 0.f ? std::string{} : decimal(Track.m_uneven.*Member, 1); };
	fieldEntry.set = [Member](TTrack &Track, std::string const &Text) {
		double value{-1.0};
		if (false == words_of(Text).empty() && false == parse_number(Text, value))
			return false;
		auto const clamped{value < 0.0 ? -1.f : std::min(static_cast<float>(value), track_uneven::most)};
		if (decimal(clamped, 1) == decimal(Track.m_uneven.*Member, 1))
			return false;
		Track.m_uneven.*Member = clamped;
		return true;
	};
}

void add_unevenness(std::vector<track_property> &list)
{
	auto &property{add(list, "uneven", field::number, section::ride, group::ride_sound, "Unevenness (mm)",
	    "Peak deviation of a rail on a 10 m chord. Id-14 limits: 6 mm at 160 km/h, 10 at 120, 18 at 80, 35 at 40.\nWith a sound distance set, the rails also dip at the joints. Joined switches use the lowest of their values")};
	property.applies = uneven_track;
	property.rebuild = true;
	property.get = [](TTrack const &Track) { return decimal(Track.m_uneven.value, 1); };
	property.set = [](TTrack &Track, std::string const &Text) {
		double value;
		if (false == parse_number(Text, value))
			return false;
		auto const clamped{std::clamp(static_cast<float>(value), 0.f, track_uneven::most)};
		if (decimal(clamped, 1) == decimal(Track.m_uneven.value, 1))
			return false;
		Track.m_uneven.value = clamped;
		return true;
	};
	auto const plain = [](TTrack const &Track) { return uneven_track(Track) && Track.eType == tt_Normal; };
	auto const turnout = [](TTrack const &Track) { return uneven_track(Track) && Track.eType == tt_Switch; };
	char const *const apart{"Set apart from the unevenness, mm. Empty: the unevenness"};
	add_uneven_component(list, "unevenup", "Up and down (mm)", apart, &track_uneven::attribute::up, uneven_track);
	add_uneven_component(list, "unevenside", "Sideways (mm)", apart, &track_uneven::attribute::side, uneven_track);
	add_uneven_component(list, "unevencross", "Cross level (mm)", apart, &track_uneven::attribute::cross, plain);
	add_uneven_component(list, "unevenbranch", "Diverging path (mm)", apart, &track_uneven::attribute::branch, turnout);
	add_uneven_component(list, "unevenbranchup", "Diverging, up and down (mm)", apart, &track_uneven::attribute::branchup, turnout);
	add_uneven_component(list, "unevenbranchside", "Diverging, sideways (mm)", apart, &track_uneven::attribute::branchside, turnout);
	add_uneven_component(list, "jointdip", "Dip at rail joints (mm)", "Depth of the dip at each rail joint, every sound distance. Works with unevenness at 0. Empty: 0.4 of the unevenness",
	    &track_uneven::attribute::dip, plain);
}

void add_condition(std::vector<track_property> &list)
{
	{
		auto &property{add(list, "quality", field::number, section::ride, group::ride_sound, "Quality", "Quality of the track, 20 is the nominal one; it only sets how loud the wheels sound on it, lower values quieter, and doesn't change the ride")};
		property.applies = any_track;
		property.get = [](TTrack const &Track) { return std::to_string(Track.iQualityFlag); };
		property.set = [](TTrack &Track, std::string const &Text) {
			double quality;
			if (false == parse_number(Text, quality) || static_cast<int>(quality) == Track.iQualityFlag)
				return false;
			Track.iQualityFlag = static_cast<int>(quality);
			return true;
		};
	}
	{
		auto &property{add(list, "damage", field::number, section::ride, group::ride_sound, "Damage flags", "Numbers added up. 0: track in order; 2 worn, 4 loose, 8 thin, 16 bent rails: the vehicles derail more easily; 128: no rails, the vehicles derail on the track")};
		property.applies = any_track;
		property.get = [](TTrack const &Track) { return std::to_string(Track.iDamageFlag); };
		property.set = [](TTrack &Track, std::string const &Text) {
			double damage;
			if (false == parse_number(Text, damage) || static_cast<int>(damage) == Track.iDamageFlag)
				return false;
			editor_track::damage(Track, static_cast<int>(damage));
			return true;
		};
	}
	add_float(list, "gauge", section::ride, group::gauge, "Gauge (m)", "Gauge of the track, 1.435 m for the standard gauge", &TTrack::fTrackWidth, 3, 0.01f, true);
	list.back().applies = any_track;
}

std::vector<track_property> make_properties()
{
	std::vector<track_property> list;

	// traffic
	add_speeds(list);
	add_environment(list);
	add_overhead_line(list);
	add_circuits(list);

	// look
	add_rails(list);
	add_rail_profile(list);
	add_trackbed(list);
	add_frogs(list);
	add_blades(list);
	add_blending(list);
	add_trackbed_shape(list);
	add_sleeper_model(list);
	add_sleeper_skin(list);
	add_sleeper_pack(list);
	add_timber_pack(list);
	add_sleeper_placement(list);

	// ride and sound
	add_wear(list);
	add_unevenness(list);
	add_condition(list);
	return list;
}

std::vector<track_property> const &properties()
{
	static std::vector<track_property> const list{make_properties()};
	return list;
}

using value_counts = std::vector<std::pair<std::string, int>>;

// values of the property over the tracks it applies to, each with the number of the tracks having it, the most common first
value_counts values_of(track_property const &Property, std::span<TTrack *const> const Tracks)
{
	std::map<std::string, int, std::less<>> counted;
	for (auto const *track : Tracks)
		if (track != nullptr && false == track->m_editorremoved && Property.applies(*track))
			++counted[Property.get(*track)];
	value_counts result(counted.begin(), counted.end());
	std::ranges::stable_sort(result, [](auto const &Left, auto const &Right) { return Left.second > Right.second; });
	return result;
}

// a value as the user reads it
std::string shown_value(track_property const &Property, std::string const &Value)
{
	switch (Property.kind)
	{
	case field::choice:
	{
		auto const index{std::atoi(Value.c_str())};
		return index >= 0 && index < static_cast<int>(Property.choices.size()) ? std::string{STR_C(Property.choices[index])} : Value;
	}
	case field::check: return Value == "1" ? STR_C("yes") : STR_C("no");
	default: return Value.empty() || Value == "none" ? std::string{STR_C(Property.empty != nullptr ? Property.empty : "(none)")} : Value;
	}
}

std::string tracks_count(std::size_t const Count)
{
	return format(STR_P("%d track", "%d tracks", static_cast<long long>(Count)), static_cast<int>(Count));
}

std::size_t tracks_signature(std::span<TTrack *const> const Tracks)
{
	std::size_t signature{Tracks.size()};
	for (auto const *track : Tracks)
		signature = signature * 31 + reinterpret_cast<std::uintptr_t>(track);
	return signature;
}

// the tooltip of a row: what the property is, and the values of the tracks when they differ
void row_tooltip(track_property const &Property, value_counts const &Values, std::size_t const Applies, std::size_t const Selected)
{
	// not over a field being typed into, it would cover the rows under it
	if (false == ImGui::IsItemHovered(ImGuiHoveredFlags_DelayShort) || ImGui::IsItemActive())
		return;
	ImGui::BeginTooltip();
	ImGui::PushTextWrapPos(ImGui::GetFontSize() * 30.0f);
	ImGui::TextUnformatted(STR_C(Property.tooltip));
	if (Applies < Selected)
		ImGui::TextColored(ui_style::Ink(ImVec4(1.0f, 0.75f, 0.3f, 1.0f)), STR_C("Applies to %d of the %d selected tracks, the others don't have it"), static_cast<int>(Applies), static_cast<int>(Selected));
	if (Values.size() > 1)
	{
		ImGui::Separator();
		ImGui::TextUnformatted(STR_C("The tracks differ:"));
		for (std::size_t i = 0; i < Values.size() && i < kListedValues; ++i)
			ImGui::BulletText("%s  —  %s", shown_value(Property, Values[i].first).c_str(), tracks_count(static_cast<std::size_t>(Values[i].second)).c_str());
		if (Values.size() > kListedValues)
			ImGui::BulletText(STR_C("and %d more values"), static_cast<int>(Values.size() - kListedValues));
		ImGui::TextDisabled("%s", STR_C("A value given here goes to all of them"));
	}
	ImGui::PopTextWrapPos();
	ImGui::EndTooltip();
}

// the values of the properties of the track, as they're copied and kept by the presets
std::vector<std::pair<std::string, std::string>> values_of_track(TTrack const &Track)
{
	std::vector<std::pair<std::string, std::string>> values;
	for (auto const &property : properties())
		if (property.applies(Track))
			values.emplace_back(property.key, property.get(Track));
	return values;
}

// the groups some of the values are of
std::array<bool, group_count> groups_in(std::vector<std::pair<std::string, std::string>> const &Values)
{
	std::array<bool, group_count> groups{};
	for (auto const &[key, value] : Values)
		for (auto const &property : properties())
			if (key == property.key)
				groups[property.group] = true;
	return groups;
}

// the groups the preset overwrites, from the names it keeps them by
std::array<bool, group_count> groups_of(editor_track_preset const &Preset)
{
	std::array<bool, group_count> groups{};
	for (auto const &key : Preset.groups)
		for (int group = 0; group < group_count; ++group)
			if (key == kGroupKeys[group])
				groups[group] = true;
	return groups;
}

std::vector<std::string> group_keys(std::array<bool, group_count> const &Groups)
{
	std::vector<std::string> keys;
	for (int group = 0; group < group_count; ++group)
		if (Groups[group])
			keys.emplace_back(kGroupKeys[group]);
	return keys;
}

// what the preset puts on the tracks, for its tooltip
std::string preset_summary(editor_track_preset const &Preset)
{
	auto const groups{groups_of(Preset)};
	auto const available{groups_in(Preset.values)};
	std::string overwrites;
	for (int group = 0; group < group_count; ++group)
		if (groups[group] && available[group])
			overwrites += (overwrites.empty() ? "" : ", ") + std::string{STR_C(kGroupLabels[group])};
	auto text{overwrites.empty() ? std::string{STR_C("Overwrites nothing: choose what it overwrites in the inspector")} : format(STR_C("Overwrites: %s"), overwrites.c_str())};
	if (false == Preset.from.empty())
		text += "\n" + format(STR_C("Taken from %s"), Preset.from.c_str());
	return text;
}

} // namespace

std::vector<TTrack *> editor_mode::selected_tracks()
{
	track_set_prune();
	if (m_track_set.size() >= 2)
		return m_track_set;
	if (auto *track{selected_track()}; track != nullptr && false == track->m_editorremoved)
		return {track};
	return {};
}

void editor_mode::select_tracks(std::vector<TTrack *> const &Tracks)
{
	// the tracks may be the set itself
	std::vector<TTrack *> tracks;
	for (auto *track : Tracks)
		if (track != nullptr && false == track->m_editorremoved && std::ranges::find(tracks, track) == tracks.end())
			tracks.push_back(track);
	m_track_set.clear();
	if (tracks.size() >= 2)
		m_track_set = tracks;
	m_node = tracks.empty() ? nullptr : tracks.back();
	m_track_point = {};
	m_lay.laid = {};
	ui()->set_node(m_node);
}

bool editor_mode::select_route_between(std::vector<TTrack *> const &Tracks)
{
	auto const middle = [](TTrack const &Track) { return bezier{Track.m_paths.front()}.point(0.5); };
	TTrack *from{nullptr};
	TTrack const *to{nullptr};
	double farthest{-1.0};
	for (std::size_t i = 0; i < Tracks.size(); ++i)
		for (std::size_t j = i + 1; j < Tracks.size(); ++j)
			if (auto const distance{geometry::plan_distance(middle(*Tracks[i]), middle(*Tracks[j]))}; distance > farthest)
			{
				farthest = distance;
				from = Tracks[i];
				to = Tracks[j];
			}
	// fewer than two tracks: no route between them
	if (from == nullptr || to == nullptr)
		return false;
	editor_track::route route;
	if (std::string error; false == editor_track::find_route(from, to, route, error))
	{
		ui()->set_status(STR(error), true);
		return false;
	}
	std::vector<TTrack *> tracks;
	tracks.reserve(route.spans.size());
	for (auto const &span : route.spans)
		tracks.push_back(span.track);
	select_tracks(tracks);
	ui()->set_status(format(STR_C("The route from %s to %s: %s selected"), from->name().c_str(), to->name().c_str(), tracks_count(selected_tracks().size()).c_str()), false);
	return true;
}

std::size_t editor_mode::tracks_apply(std::vector<TTrack *> const &Tracks, function_ref<bool(TTrack &)> const Change, bool const Rebuild, char const *What)
{
	std::vector<std::pair<TTrack *, editor_track::state>> states;
	std::vector<TTrack *> changed;
	std::size_t locked{0};
	for (auto *track : Tracks)
	{
		if (track == nullptr || track->m_editorremoved)
			continue;
		if (false == scene::Layers.editable(track))
		{
			++locked;
			continue;
		}
		auto const before{editor_track::capture(*track)};
		if (false == Change(*track))
			continue;
		states.emplace_back(track, before);
		changed.push_back(track);
	}
	if (false == changed.empty())
	{
		push_track_snapshot(std::move(states));
		for (auto *track : changed)
		{
			if (Rebuild)
				editor_track::commit_parameters(*track);
			else
				track->mark_dirty();
		}
		// the drives of the switches go by their timbers, which another model of them or none changes
		if (Rebuild)
			switch_drives_committed(changed);
		++m_track_values.generation;
	}
	if (Tracks.size() > 1 || locked > 0)
	{
		auto status{changed.empty() ? format(STR_C("%s: nothing to change"), STR_C(What)) : format(STR_P("%s: changed on %d track, Ctrl+Z takes it back", "%s: changed on %d tracks, Ctrl+Z takes it back", static_cast<long long>(changed.size())), STR_C(What), static_cast<int>(changed.size()))};
		if (locked > 0)
			status += format(STR_C(", %zu in the files which can't be changed are left as they are"), locked);
		ui()->set_status(status, locked > 0);
	}
	return changed.size();
}

int editor_mode::track_property_index(std::string_view const Key) const
{
	auto const &list{properties()};
	for (std::size_t i = 0; i < list.size(); ++i)
		if (Key == list[i].key)
			return static_cast<int>(i);
	return -1;
}

namespace
{
// the tracks the property can be set on; the others counted
std::vector<TTrack *> tracks_having(track_property const &property, std::vector<TTrack *> const &Tracks, std::size_t &without)
{
	std::vector<TTrack *> targets;
	for (auto *track : Tracks)
	{
		if (track == nullptr || track->m_editorremoved)
			continue;
		if (property.applies(*track))
			targets.push_back(track);
		else
			++without;
	}
	return targets;
}

// why the first of the tracks which can't be changed is left as it is
std::string locked_reason(std::span<TTrack *const> targets)
{
	std::string reason;
	for (auto const *track : targets)
		if (false == scene::Layers.editable(track, &reason))
			break;
	return reason;
}
} // namespace

std::size_t editor_mode::track_property_apply(int const Property, std::vector<TTrack *> const &Tracks, std::string const &Text)
{
	auto const &property{properties()[Property]};
	std::string const key{property.key};
	std::size_t without{0};
	auto const targets{tracks_having(property, Tracks, without)};
	auto const tell = [this, Property, &Tracks, &property](std::string const &Outcome, bool const Refused) {
		m_track_outcome = {Property, Outcome, Refused, tracks_signature(Tracks), m_history.size(), ImGui::GetTime()};
		ui()->set_status(format("%s: %s", STR_C(property.label), Outcome.c_str()), Refused);
	};
	// only the speed takes an empty field, for no limit
	if (double number; (property.kind == field::number || property.kind == field::slider) && false == parse_number(Text, number) && (property.empty == nullptr || false == words_of(Text).empty()))
	{
		tell(format(STR_C("\"%s\" isn't a number"), Text.c_str()), true);
		return 0;
	}
	std::size_t same{0};
	std::size_t occupied{0};
	std::size_t nomodel{0};
	auto const changed{tracks_apply(targets, [&property, &Text, &key, &occupied, &nomodel, &same](TTrack &Track) {
		if (property.set(Track, Text))
			return true;
		if (key == "circuits" && false == Track.Dynamics.empty() && property.get(Track) != Text)
			++occupied;
		else if (key == "sleepers" && Text == "1" && Track.m_sleeper_model_name.empty())
			++nomodel;
		else
			++same;
		return false;
	}, property.rebuild, property.label)};
	auto const locked{targets.size() - changed - same - occupied - nomodel};

	auto outcome{changed > 0 ? format(STR_P("Set on %d track, Ctrl+Z takes it back", "Set on %d tracks, Ctrl+Z takes it back", static_cast<long long>(changed)), static_cast<int>(changed)) : std::string{STR_C("Nothing changed")}};
	auto const also = [&outcome](std::size_t const Count, char const *Format) {
		if (Count > 0)
			outcome += "; " + format(Format, static_cast<int>(Count));
	};
	also(same, STR_P("%d track has it already", "%d tracks have it already", static_cast<long long>(same)));
	also(without, STR_P("%d track doesn't have it", "%d tracks don't have it", static_cast<long long>(without)));
	also(occupied, STR_P("%d track has vehicles on it", "%d tracks have vehicles on them", static_cast<long long>(occupied)));
	also(nomodel, STR_P("%d track has no sleeper model", "%d tracks have no sleeper model", static_cast<long long>(nomodel)));
	if (locked > 0)
		outcome += "; " + format(STR_P("%d track can't be changed: %s", "%d tracks can't be changed: %s", static_cast<long long>(locked)), static_cast<int>(locked), locked_reason(targets).c_str());
	tell(outcome, locked > 0 || occupied > 0 || nomodel > 0);
	return changed;
}

void editor_mode::track_field_finish()
{
	// what was typed goes on the tracks the field was started on
	auto &edit{m_track_field};
	if (edit.property < 0)
		return;
	auto const property{edit.property};
	auto const tracks{edit.tracks};
	std::string const typed{edit.text.data()};
	auto const initial{edit.initial};
	edit = {};
	if (typed != initial)
		track_property_apply(property, tracks, typed);
}

void editor_mode::track_field_settle()
{
	// a field left without being drawn again, the selection gone or folded away: what was typed is taken as it is
	if (auto const &edit{m_track_field}; edit.property < 0 || edit.frame + 1 >= ImGui::GetFrameCount())
		return;
	track_field_finish();
}

void editor_mode::track_textures_scan()
{
	for (int kind = 0; kind < 2; ++kind)
	{
		std::map<material_handle, int> counted;
		for (auto const *track : simulation::Paths.sequence())
			if (track != nullptr && rail(*track) && track->m_visible && (kind == 0 || track->eType != tt_Switch || track->SwitchExtension))
				++counted[kind == 0 ? track->m_material1 : bed_of(*track)];
		auto &list{m_track_textures[kind]};
		list.clear();
		for (auto const &[material, count] : counted)
			if (material != null_handle)
				list.emplace_back(material, editor_track::material_name(material), count, format(STR_C("In this scenery: %s"), tracks_count(static_cast<std::size_t>(count)).c_str()));
		std::ranges::stable_sort(list, [](auto const &Left, auto const &Right) { return Left.count > Right.count; });
	}
}

void editor_mode::textures_index()
{
	if (m_texture_indexed)
		return;
	m_texture_indexed = true;
	std::map<std::string, bool, std::less<>> found; // the name, whether there's a .mat of it
	std::filesystem::path const root{paths::textures};
	auto const options{std::filesystem::directory_options::follow_directory_symlink | std::filesystem::directory_options::skip_permission_denied};
	std::error_code error;
	for (std::filesystem::recursive_directory_iterator entry{root, options, error}, end; false == static_cast<bool>(error) && entry != end; entry.increment(error))
	{
		std::error_code ignored;
		try
		{
			if (entry->is_directory(ignored))
			{
				// the normal maps go with their textures, not on a track by themselves; the previews of the node bank, thousands of
				// them, are images of models and not textures of anything
				if (auto const folder{lowered(entry->path().filename().string())}; folder == "normals" || (folder == "previews" && entry.depth() == 0))
					entry.disable_recursion_pending();
				continue;
			}
			auto const extension{lowered(entry->path().extension().string())};
			auto const material{extension == ".mat"};
			if (false == material && false == texture_extension(extension))
				continue;
			auto path{entry->path().lexically_relative(root)};
			path.replace_extension();
			auto const name{path.generic_string()};
			// names with spaces can't be put in a scenery file
			if (name.find(' ') != std::string::npos)
				continue;
			auto &known{found[name]};
			known = known || material;
		}
		catch (std::exception const &)
		{
			continue;
		}
	}
	m_texture_index.clear();
	m_texture_index.reserve(found.size());
	for (auto const &[name, material] : found)
		m_texture_index.emplace_back(name, lowered(name), material);
}

std::uint64_t editor_mode::track_texture_image(int const Kind, std::string const &Name)
{
	return texture_image(m_track_textures[Kind], Name);
}

std::uint64_t editor_mode::texture_image(std::vector<texture_use> const &Used, std::string const &Name)
{
	for (auto const &use : Used)
		if (use.material != null_handle && use.name == Name)
			return material_image(use.material);
	auto const &index{m_texture_index};
	auto const found{std::ranges::lower_bound(index, Name, {}, &texture_index_entry::name)};
	texture_browser::item item;
	item.name = Name;
	item.material = found == index.end() || found->name != Name || found->material;
	return texture_thumbnail(item);
}

bool editor_mode::track_texture_picker(int const Kind, std::string const &Current, bool const Mixed, std::string &Chosen)
{
	return texture_picker({STR_C("On the tracks of this scenery:"),
	                       [this, Kind]() {
		                       track_textures_scan();
		                       return m_track_textures[Kind];
	                       },
	                       STR_C("No texture"), "none"},
	                      Current, Mixed, Chosen);
}

// the textures whose names hold all the words: those in use first, then every other one of the folder
struct editor_mode::texture_finds
{
	std::vector<texture_use const *> used;
	std::vector<texture_index_entry const *> files;

	texture_finds(editor_mode const &editor, std::vector<std::string> const &words)
	{
		auto const matches = [&words](std::string const &Lowered) {
			return std::ranges::all_of(words, [&](std::string_view const Word) { return Lowered.find(Word) != std::string::npos; });
		};
		std::set<std::string, std::less<>> usednames;
		for (auto const &use : editor.m_texture_used)
		{
			auto const name{lowered(use.name)};
			usednames.insert(name);
			if (matches(name))
				used.push_back(&use);
		}
		for (auto const &entry : editor.m_texture_index)
			if (false == usednames.contains(entry.lowered) && matches(entry.lowered))
				files.push_back(&entry);
	}
	// the name of the first one, Enter chooses it; none: empty
	std::string first() const
	{
		if (false == used.empty())
			return used.front()->name;
		return false == files.empty() ? files.front()->name : std::string{};
	}
	bool empty() const { return used.empty() && files.empty(); }
};

// the tiles of the picker, a click chooses
struct editor_mode::texture_tiles
{
	editor_mode &editor;
	std::string const &current; // the texture set now, in lower case
	bool Mixed;
	float tile;
	float label;
	int columns;
	std::string &Chosen;
	int column{0};
	bool picked{false};

	void draw(std::string const &Name, int const Count)
	{
		if (column++ % columns != 0)
			ImGui::SameLine();
		ImGui::PushID(Name.c_str());
		auto const low{ImGui::GetCursorScreenPos()};
		if (ImGui::Selectable("##tile", false == Mixed && lowered(Name) == current, ImGuiSelectableFlags_None, ImVec2(tile, tile + label)))
		{
			Chosen = Name;
			picked = true;
		}
		item_tooltip("A click chooses this texture; the number in its corner: on how many tracks of the scenery it is");
		if (ImGui::IsItemHovered())
			editor.m_texture_hovered = Name;
		if (ImGui::IsItemVisible())
			draw_face(Name, Count, low);
		ImGui::PopID();
	}
	void draw_face(std::string const &Name, int const Count, ImVec2 const &low) const
	{
		auto *drawlist{ImGui::GetWindowDrawList()};
		if (auto const image{editor.texture_image(editor.m_texture_used, Name)}; image != 0)
			drawlist->AddImage(static_cast<ImTextureID>(image), low, ImVec2(low.x + tile, low.y + tile), ImVec2(0, 1), ImVec2(1, 0));
		else
			drawlist->AddRect(low, ImVec2(low.x + tile, low.y + tile), ImGui::GetColorU32(ImGuiCol_Border));
		auto const slash{Name.find_last_of('/')};
		auto const [line1, line2]{two_lines(slash == std::string::npos ? Name : Name.substr(slash + 1), tile)};
		drawlist->AddText(ImVec2(low.x, low.y + tile), ImGui::GetColorU32(ImGuiCol_Text), line1.c_str());
		drawlist->AddText(ImVec2(low.x, low.y + tile + ImGui::GetTextLineHeight()), ImGui::GetColorU32(ImGuiCol_Text), line2.c_str());
		if (Count > 0)
		{
			// how many tracks of the scenery have it
			auto const badge{format("%d", Count)};
			auto const size{ImGui::CalcTextSize(badge.c_str())};
			drawlist->AddRectFilled(low, ImVec2(low.x + size.x + 6.0f, low.y + size.y + 2.0f), IM_COL32(0, 0, 0, 190), 3.0f);
			drawlist->AddText(ImVec2(low.x + 3.0f, low.y + 1.0f), IM_COL32(255, 220, 120, 255), badge.c_str());
		}
	}
	// thousands of them: only the rows in sight are drawn
	void draw_files(std::vector<texture_index_entry const *> const &files, float const spacing)
	{
		ImGuiListClipper clipper;
		clipper.Begin((static_cast<int>(files.size()) + columns - 1) / columns, tile + label + spacing);
		while (clipper.Step())
			for (int row = clipper.DisplayStart; row < clipper.DisplayEnd; ++row)
			{
				column = 0;
				for (int i = row * columns; i < (row + 1) * columns && i < static_cast<int>(files.size()); ++i)
					draw(files[i]->name, 0);
			}
	}
};

// what is told of the texture shown large
void editor_mode::texture_shown_note(std::string const &shown, std::string_view const current, bool const Mixed) const
{
	auto const use{std::ranges::find_if(m_texture_used, [&shown](texture_use const &Use) { return Use.name == shown; })};
	auto const isset{false == Mixed && lowered(shown) == current};
	if (use != m_texture_used.end())
		ImGui::TextDisabled("%s", use->note.c_str());
	else if (false == isset)
		ImGui::TextDisabled("%s", STR_C("From the textures folder, not used here yet"));
	if (isset)
		ImGui::TextDisabled("%s", STR_C("Set now"));
}

// large: the tile under the mouse, or what Enter would choose, or the current texture
void editor_mode::render_texture_shown(texture_offer const &Offer, std::string const &shown, std::string_view const first, std::string const &current, bool const typed, bool const Mixed)
{
	auto const big{std::round(ImGui::GetFontSize() * 10.0f)};
	auto const corner{ImGui::GetCursorScreenPos()};
	if (auto const image{shown.empty() || shown == "none" ? 0 : texture_image(m_texture_used, shown)}; image != 0)
		ImGui::Image(static_cast<ImTextureID>(image), ImVec2(big, big), ImVec2(0, 1), ImVec2(1, 0));
	else
	{
		ImGui::Dummy(ImVec2(big, big));
		ImGui::GetWindowDrawList()->AddRect(corner, ImVec2(corner.x + big, corner.y + big), ImGui::GetColorU32(ImGuiCol_Border));
	}
	ImGui::SameLine();
	ImGui::BeginGroup();
	ImGui::PushTextWrapPos(0.0f);
	if (shown.empty() && typed)
		ImGui::TextDisabled("%s", STR_C("No texture of this name"));
	else if (shown.empty() && Mixed)
		ImGui::TextDisabled("%s", STR_C("The selected tracks have different ones"));
	else if (shown.empty() || shown == "none")
		ImGui::TextUnformatted(Offer.none != nullptr ? Offer.none : STR_C("No texture"));
	else
	{
		ImGui::TextUnformatted(shown.c_str());
		texture_shown_note(shown, current, Mixed);
		if (typed && shown == first)
			ImGui::TextColored(ui_style::Ink(ImVec4(0.55f, 0.8f, 1.0f, 1.0f)), "%s", STR_C("Enter chooses this one"));
	}
	ImGui::PopTextWrapPos();
	ImGui::EndGroup();
}

bool editor_mode::texture_picker(texture_offer const &Offer, std::string const &Current, bool const Mixed, std::string &Chosen)
{
	auto &filter{m_texture_filter};
	if (ImGui::IsWindowAppearing())
	{
		m_texture_used = Offer.used();
		textures_index();
		filter[0] = '\0';
		m_texture_hovered.clear();
		ImGui::SetKeyboardFocusHere();
	}
	ImGui::SetNextItemWidth(-FLT_MIN);
	auto const entered{ImGui::InputTextWithHint("##filter", STR_C("find a texture"), filter.data(), filter.size(), ImGuiInputTextFlags_EnterReturnsTrue)};
	item_tooltip("Shows only the textures whose names hold all the words typed; Enter chooses the first one found");
	auto const words{words_of(lowered(filter.data()))};
	texture_finds const found{*this, words};
	auto const first{found.first()};
	if (entered && false == words.empty() && false == first.empty())
	{
		Chosen = first;
		return true;
	}

	auto const current{lowered(Current)};
	std::string shown;
	if (false == m_texture_hovered.empty())
		shown = m_texture_hovered;
	else if (false == words.empty())
		shown = first;
	else if (false == Mixed)
		shown = Current;
	m_texture_hovered.clear();
	render_texture_shown(Offer, shown, first, current, false == words.empty(), Mixed);

	auto const tile{std::round(ImGui::GetFontSize() * 6.0f)};
	auto const label{ImGui::GetTextLineHeight() * 2.0f};
	auto const spacing{ImGui::GetStyle().ItemSpacing};
	ImGui::BeginChild("##tiles", ImVec2(0.0f, std::round((tile + label + spacing.y) * 4.5f)), ImGuiChildFlags_Borders);
	auto const columns{std::max(1, static_cast<int>((ImGui::GetContentRegionAvail().x + spacing.x) / (tile + spacing.x)))};
	texture_tiles tiles{*this, current, Mixed, tile, label, columns, Chosen};
	if (false == found.used.empty())
	{
		ImGui::TextDisabled("%s", Offer.title);
		for (auto const *use : found.used)
			tiles.draw(use->name, use->count);
	}
	if (false == found.files.empty())
	{
		ImGui::TextDisabled("%s", STR_C("In the textures folder:"));
		tiles.draw_files(found.files, spacing.y);
	}
	if (found.empty())
		ImGui::TextDisabled("%s", STR_C("No texture of this name"));
	ImGui::EndChild();
	if (Offer.none != nullptr && ImGui::Selectable(Offer.none, false == Mixed && (Current == Offer.none_name || Current == "none")))
	{
		Chosen = Offer.none_name;
		tiles.picked = true;
	}
	if (Offer.none != nullptr)
		item_tooltip(std::strcmp(Offer.none_name, "none") == 0 ? "Takes the texture off, nothing is drawn with it" : "Gives back the material named here in place of the one chosen");
	return tiles.picked;
}

bool editor_mode::texture_field(char const *Label, float const Width, std::string &Value, texture_offer const &Offer)
{
	bool changed{false};
	auto const none{Value.empty() || Value == "none"};
	auto const side{ImGui::GetFrameHeight()};
	auto const corner{ImGui::GetCursorScreenPos()};
	if (auto const image{none ? 0 : texture_image({}, Value)}; image != 0)
	{
		ImGui::Image(static_cast<ImTextureID>(image), ImVec2(side, side), ImVec2(0, 1), ImVec2(1, 0));
		if (ImGui::IsItemHovered())
		{
			auto const big{std::round(ImGui::GetFontSize() * 14.0f)};
			ImGui::BeginTooltip();
			ImGui::Image(static_cast<ImTextureID>(image), ImVec2(big, big), ImVec2(0, 1), ImVec2(1, 0));
			ImGui::TextUnformatted(Value.c_str());
			ImGui::EndTooltip();
		}
	}
	else
	{
		ImGui::Dummy(ImVec2(side, side));
		ImGui::GetWindowDrawList()->AddRect(corner, ImVec2(corner.x + side, corner.y + side), ImGui::GetColorU32(ImGuiCol_Border));
	}
	ImGui::SameLine(0.0f, 4.0f);
	ImGui::SetNextItemWidth(Width);
	ImGui::SetNextWindowSizeConstraints(ImVec2(ImGui::GetFontSize() * 36.0f, 0.0f), ImVec2(FLT_MAX, FLT_MAX));
	auto const slash{Value.find_last_of('/')};
	std::string preview{Value};
	if (none)
		preview = Offer.none != nullptr ? Offer.none : "";
	else if (slash != std::string::npos)
		preview = Value.substr(slash + 1);
	if (ImGui::BeginCombo(Label, preview.c_str(), ImGuiComboFlags_HeightLargest))
	{
		if (std::string chosen; texture_picker(Offer, Value, false, chosen))
		{
			changed = chosen != Value;
			Value = chosen;
			ImGui::CloseCurrentPopup();
		}
		ImGui::EndCombo();
	}
	if (std::string dropped; MaterialDrop(dropped))
	{
		changed = changed || dropped != Value;
		Value = dropped;
	}
	return changed;
}

bool editor_mode::texture_field(char const *Label, float const Width, char *Buffer, std::size_t const Size, texture_offer const &Offer)
{
	std::string value{Buffer};
	if (false == texture_field(Label, Width, value, Offer))
		return false;
	put_text({Buffer, Size}, value);
	return true;
}

namespace
{
// what an empty field of the property shows
std::string value_hint(track_property const &property, value_counts const &values)
{
	if (values.size() > 1)
		return format(STR_C("different (%d)"), static_cast<int>(values.size()));
	return property.empty != nullptr ? std::string{STR_C(property.empty)} : std::string{};
}

// the name shown in the closed field of a texture
std::string texture_preview(track_property const &property, value_counts const &values)
{
	if (values.size() > 1)
		return format(STR_C("different (%d)"), static_cast<int>(values.size()));
	auto const &common{values.front().first};
	return common == "none" ? std::string{STR_C(property.empty)} : common;
}
} // namespace

void editor_mode::gather_track_values(std::vector<TTrack *> const &Tracks, std::size_t const signature)
{
	auto const &list{properties()};
	auto &cache{m_track_values};
	cache.signature = signature;
	cache.generation_seen = cache.generation;
	cache.history = m_history.size();
	cache.frame = ImGui::GetFrameCount();
	cache.values.assign(list.size(), {});
	cache.applies.assign(list.size(), 0);
	for (std::size_t i = 0; i < list.size(); ++i)
	{
		auto values{values_of(list[i], Tracks)};
		std::size_t applies{0};
		for (auto const &[value, count] : values)
			applies += static_cast<std::size_t>(count);
		cache.applies[i] = applies;
		cache.values[i] = std::move(values);
	}
	cache.unsaved = static_cast<std::size_t>(std::ranges::count_if(Tracks, [](TTrack const *Track) { return Track != nullptr && Track->dirty(); }));
}

// the lines under the rows: what leaving the field typed in does, how the last value given went
void editor_mode::update_track_notes(std::size_t const signature)
{
	auto const &cache{m_track_values};
	m_track_notes.clear();
	auto const &edit{m_track_field};
	auto const typing{edit.property >= 0 && edit.initial != edit.text.data()};
	if (typing)
	{
		auto const count{cache.applies[edit.property]};
		m_track_notes.emplace_back(edit.property, format(STR_P("Enter or leaving the field sets it on %d track, Esc gives up", "Enter or leaving the field sets it on %d tracks, Esc gives up", static_cast<long long>(count)), static_cast<int>(count)), track_note::kind::typing);
	}
	auto const &outcome{m_track_outcome};
	if (outcome.property >= 0 && (false == typing || outcome.property != edit.property) && outcome.signature == signature && outcome.history == m_history.size() && ImGui::GetTime() - outcome.time < kOutcomeSeconds)
		m_track_notes.emplace_back(outcome.property, outcome.text, outcome.refused ? track_note::kind::refused : track_note::kind::done);
}

// the tooltip of a row would cover the line under it
void editor_mode::property_row_help(std::vector<TTrack *> const &Tracks, std::size_t const Index) const
{
	auto const &cache{m_track_values};
	if (std::ranges::none_of(m_track_notes, [&Index](track_note const &Note) { return Note.property == static_cast<int>(Index); }))
		row_tooltip(properties()[Index], cache.values[Index], cache.applies[Index], Tracks.size());
}

void editor_mode::render_property_label(std::vector<TTrack *> const &Tracks, std::size_t const Index) const
{
	auto const &cache{m_track_values};
	auto const &property{properties()[Index]};
	ImGui::TableNextRow();
	ImGui::TableSetColumnIndex(0);
	ImGui::AlignTextToFramePadding();
	auto const partial{cache.applies[Index] < Tracks.size()};
	auto const mixed{cache.values[Index].size() > 1};
	ImGui::PushTextWrapPos(0.0f);
	if (mixed)
		ImGui::TextColored(ui_style::Ink(ImVec4(1.0f, 0.8f, 0.45f, 1.0f)), "%s", STR_C(property.label));
	else
		ImGui::TextUnformatted(STR_C(property.label));
	ImGui::PopTextWrapPos();
	if (partial)
	{
		ImGui::SameLine(0.0f, 4.0f);
		ImGui::TextDisabled("(%d)", static_cast<int>(cache.applies[Index]));
	}
	property_row_help(Tracks, Index);
	ImGui::TableSetColumnIndex(1);
	ImGui::SetNextItemWidth(-FLT_MIN);
}

void editor_mode::render_property_text(std::vector<TTrack *> const &Tracks, std::size_t const Index)
{
	auto const &property{properties()[Index]};
	auto const &values{m_track_values.values[Index]};
	auto &edit{m_track_field};
	auto const editing{edit.property == static_cast<int>(Index)};
	std::array<char, 256> shown{};
	if (values.size() == 1)
		put_text(shown, values.front().first == "none" ? std::string_view{} : std::string_view{values.front().first});
	auto *buffer{editing ? edit.text.data() : shown.data()};
	auto const hint{value_hint(property, values)};
	// a number clicked is typed anew, the digits wouldn't add up to what's meant going after the old ones
	ImGui::InputTextWithHint("##value", hint.c_str(), buffer, shown.size(), property.kind == field::number ? ImGuiInputTextFlags_CharsDecimal | ImGuiInputTextFlags_AutoSelectAll : 0);
	if (ImGui::IsItemActivated())
	{
		// the field left for this one, lower down, is drawn after it: it would find its place here taken and what was typed lost
		std::string const text{buffer};
		track_field_finish();
		edit.property = static_cast<int>(Index);
		edit.tracks = Tracks;
		edit.initial = text;
		put_text(edit.text, text);
	}
	if (edit.property == static_cast<int>(Index))
		edit.frame = ImGui::GetFrameCount();
	property_row_help(Tracks, Index);
	if (ImGui::IsItemDeactivated() && edit.property == static_cast<int>(Index))
		track_field_finish();
}

// dragged without changing the tracks, which are changed once as it's let go, in one step of the undo
void editor_mode::render_property_slider(std::vector<TTrack *> const &Tracks, std::size_t const Index)
{
	auto const &property{properties()[Index]};
	auto const &values{m_track_values.values[Index]};
	auto &edit{m_track_field};
	auto const editing{edit.property == static_cast<int>(Index)};
	double shown{0.0};
	if (false == values.empty())
		parse_number(values.front().first, shown);
	auto value{static_cast<float>(shown)};
	if (editing)
	{
		double typed;
		if (parse_number(edit.text.data(), typed))
			value = static_cast<float>(typed);
	}
	// the most common value, marked where the tracks differ
	auto const format{values.size() > 1 && false == editing ? std::string{"%.2f m *"} : std::string{"%.2f m"}};
	ImGui::SetNextItemWidth(-FLT_MIN);
	auto const changed{ImGui::SliderFloat("##value", &value, property.least, property.most, format.c_str())};
	if (ImGui::IsItemActivated())
	{
		edit.property = static_cast<int>(Index);
		edit.tracks = Tracks;
		edit.initial = decimal(shown, 2);
		put_text(edit.text, edit.initial);
	}
	if (changed && edit.property == static_cast<int>(Index))
		put_text(edit.text, decimal(std::max(0.f, value), 2));
	if (edit.property == static_cast<int>(Index))
		edit.frame = ImGui::GetFrameCount();
	row_tooltip(property, values, m_track_values.applies[Index], Tracks.size());
	if (ImGui::IsItemDeactivated() && edit.property == static_cast<int>(Index))
	{
		auto const tracks{edit.tracks};
		std::string const typed{edit.text.data()};
		auto const initial{edit.initial};
		edit = {};
		if (typed != initial)
			track_property_apply(static_cast<int>(Index), tracks, typed);
	}
}

void editor_mode::render_property_choice(std::vector<TTrack *> const &Tracks, std::size_t const Index)
{
	auto const &property{properties()[Index]};
	auto const &values{m_track_values.values[Index]};
	auto const current{values.size() == 1 ? std::atoi(values.front().first.c_str()) : -1};
	if (auto const preview{current >= 0 && current < static_cast<int>(property.choices.size()) ? std::string{STR_C(property.choices[current])} : format(STR_C("different (%d)"), static_cast<int>(values.size()))}; ImGui::BeginCombo("##value", preview.c_str()))
	{
		for (int i = 0; i < static_cast<int>(property.choices.size()); ++i)
			if (ImGui::Selectable(STR_C(property.choices[i]), i == current))
				track_property_apply(static_cast<int>(Index), Tracks, std::to_string(i));
		ImGui::EndCombo();
	}
	property_row_help(Tracks, Index);
}

void editor_mode::render_property_check(std::vector<TTrack *> const &Tracks, std::size_t const Index)
{
	auto const &values{m_track_values.values[Index]};
	auto const mixed{values.size() > 1};
	bool value{false == mixed && values.front().first == "1"};
	if (mixed)
		ImGui::PushItemFlag(ImGuiItemFlags_MixedValue, true);
	if (ImGui::Checkbox("##value", &value))
		track_property_apply(static_cast<int>(Index), Tracks, value ? "1" : "0");
	if (mixed)
		ImGui::PopItemFlag();
	property_row_help(Tracks, Index);
}

void editor_mode::render_property_texture(std::vector<TTrack *> const &Tracks, std::size_t const Index)
{
	auto const &property{properties()[Index]};
	auto const &values{m_track_values.values[Index]};
	auto const mixed{values.size() > 1};
	auto const common{mixed ? std::string{} : values.front().first};
	auto const preview{texture_preview(property, values)};
	auto const side{ImGui::GetFrameHeight()};
	if (false == mixed)
	{
		if (auto const image{material_image(fieldMaterial(common))}; image != 0)
		{
			ImGui::Image(static_cast<ImTextureID>(image), ImVec2(side, side), ImVec2(0, 1), ImVec2(1, 0));
			if (ImGui::IsItemHovered())
			{
				auto const big{std::round(ImGui::GetFontSize() * 14.0f)};
				ImGui::BeginTooltip();
				ImGui::Image(static_cast<ImTextureID>(image), ImVec2(big, big), ImVec2(0, 1), ImVec2(1, 0));
				ImGui::TextUnformatted(common.c_str());
				ImGui::EndTooltip();
			}
			ImGui::SameLine(0.0f, 4.0f);
		}
	}
	ImGui::SetNextItemWidth(-FLT_MIN);
	ImGui::SetNextWindowSizeConstraints(ImVec2(ImGui::GetFontSize() * 36.0f, 0.0f), ImVec2(FLT_MAX, FLT_MAX));
	if (ImGui::BeginCombo("##value", preview.c_str(), ImGuiComboFlags_HeightLargest))
	{
		if (std::string chosen; track_texture_picker(property.texture, common, mixed, chosen))
		{
			track_property_apply(static_cast<int>(Index), Tracks, chosen);
			ImGui::CloseCurrentPopup();
		}
		ImGui::EndCombo();
	}
	property_row_help(Tracks, Index);
	if (std::string dropped; MaterialDrop(dropped))
		track_property_apply(static_cast<int>(Index), Tracks, dropped);
}

bool editor_mode::any_property_in(int const Part, bool const More) const
{
	auto const &list{properties()};
	for (std::size_t i = 0; i < list.size(); ++i)
		if (list[i].part == Part && list[i].more == More && m_track_values.applies[i] > 0)
			return true;
	return false;
}

// the lines under the row of the property
void editor_mode::render_property_notes(std::size_t const i) const
{
	for (auto const &note : m_track_notes)
		if (note.property == static_cast<int>(i))
		{
			ImGui::TableNextRow();
			ImGui::TableSetColumnIndex(1);
			ImGui::PushTextWrapPos(0.0f);
			auto colour{ImVec4(1.0f, 0.75f, 0.3f, 1.0f)};
			if (note.type == track_note::kind::typing)
				colour = ImVec4(0.55f, 0.8f, 1.0f, 1.0f);
			else if (note.type == track_note::kind::done)
				colour = ImVec4(0.45f, 0.9f, 0.45f, 1.0f);
			ImGui::TextColored(ui_style::Ink(colour), "%s", note.text.c_str());
			ImGui::PopTextWrapPos();
		}
}

void editor_mode::render_property_row(std::vector<TTrack *> const &Tracks, std::size_t const i)
{
	auto const &property{properties()[i]};
	ImGui::PushID(property.key);
	render_property_label(Tracks, i);
	using enum field;
	switch (property.kind)
	{
	case choice: render_property_choice(Tracks, i); break;
	case check: render_property_check(Tracks, i); break;
	case texture: render_property_texture(Tracks, i); break;
	case slider: render_property_slider(Tracks, i); break;
	default: render_property_text(Tracks, i); break;
	}
	ImGui::PopID();
	render_property_notes(i);
}

void editor_mode::render_property_rows(std::vector<TTrack *> const &Tracks, int const Part, bool const More)
{
	auto const &list{properties()};
	if (false == any_property_in(Part, More))
		return;
	if (false == ImGui::BeginTable(format("##trackprops%d%d", Part, More ? 1 : 0).c_str(), 2, ImGuiTableFlags_SizingStretchProp))
		return;
	ImGui::TableSetupColumn("label", ImGuiTableColumnFlags_WidthStretch, 0.45f);
	ImGui::TableSetupColumn("value", ImGuiTableColumnFlags_WidthStretch, 0.55f);
	for (std::size_t i = 0; i < list.size(); ++i)
	{
		if (list[i].part != Part || list[i].more != More || m_track_values.applies[i] == 0)
			continue;
		render_property_row(Tracks, i);
	}
	ImGui::EndTable();
}

// the properties of the part set less often, folded away
// a ready shape of the trackbed put on the tracks
void editor_mode::render_bed_shapes(std::vector<TTrack *> const &Tracks)
{
	ImGui::SetNextItemWidth(-FLT_MIN);
	auto const open{ImGui::BeginCombo("##bedshapes", STR_C("Ready shapes..."))};
	if (false == open)
	{
		item_tooltip("Sets the height, the width, the slope and the sinking of the trackbed at once; the texture stays. Ctrl+Z takes it back");
		return;
	}
	for (auto const &shape : kBedShapes)
		if (ImGui::Selectable(STR_C(shape.label)))
		{
			track_groups groups{};
			groups[group::trackbed_shape] = true;
			apply_track_values({{"bedheight", shape.height}, {"bedwidth", shape.width}, {"bedslope", shape.slope}, {"sunken", shape.sunken[0]}, {"sunkenleft", shape.sunken[1]}, {"sunkenright", shape.sunken[2]}, {"sunkenpatches", shape.sunken[3]}, {"sunkenrough", shape.sunken[4]}}, groups, Tracks, "Changed the shape of the trackbed");
		}
	ImGui::EndCombo();
}

void editor_mode::render_look_properties(std::vector<TTrack *> const &Tracks)
{
	bool look_open{false};
	if (any_property_in(section::look, false) || any_property_in(section::look, true) || any_property_in(section::look_bed, false) || any_property_in(section::look_sleepers, false))
	{
		look_open = ImGui::CollapsingHeader(STR_C("Look"), ImGuiTreeNodeFlags_DefaultOpen);
		item_tooltip("How the track is drawn: its rails, trackbed, frogs and sleepers");
	}
	if (look_open)
	{
		render_property_rows(Tracks, section::look, false);
	}
}

void editor_mode::render_track_properties(std::vector<TTrack *> const &Tracks)
{
	auto const &cache{m_track_values};
	// the values are gathered again when the selection or the tracks change, for a large selection not on every frame
	auto const signature{tracks_signature(Tracks)};
	if (auto const stale{cache.signature != signature || cache.generation_seen != cache.generation || cache.history != m_history.size() || Tracks.size() <= kLargeSelection || ImGui::GetFrameCount() - cache.frame > 15}; stale)
		gather_track_values(Tracks, signature);

	// the lines under the rows come and go with no mouse button held: rows moved under a click would give it to another row
	if (false == ImGui::IsAnyMouseDown())
		update_track_notes(signature);

	// whether what's set here is in the file yet; the same height either way, the rows don't move
	if (cache.unsaved > 0)
	{
		ImGui::TextColored(ui_style::Ink(ImVec4(1.0f, 0.75f, 0.3f, 1.0f)), STR_P("Not saved to the file: %d track", "Not saved to the file: %d tracks", static_cast<long long>(cache.unsaved)), static_cast<int>(cache.unsaved));
		ImGui::SameLine();
		if (ImGui::SmallButton(format("%s##tracksheet", STR_C("Save")).c_str()))
			save();
		item_tooltip("Saves the scenery, as Ctrl+S does");
	}
	else
		ImGui::TextDisabled("%s", STR_C("Saved in the file"));

	auto const traffic_open{ImGui::CollapsingHeader(STR_C("Traffic"), ImGuiTreeNodeFlags_DefaultOpen)};
	item_tooltip("What the trains meet on the track: its speed limit, its surroundings, the overhead line and the track circuits");
	if (traffic_open)
	{
		render_property_rows(Tracks, section::traffic, false);
	}
	render_look_properties(Tracks);
}

void editor_mode::render_ride_properties(std::vector<TTrack *> const &Tracks)
{
	auto const ride_open{ImGui::CollapsingHeader(STR_C("Ride and sound"))};
	item_tooltip("How the vehicles ride on the track and how it sounds: the friction, the rail joints, the unevenness, the quality and the gauge");
	if (ride_open)
		render_property_rows(Tracks, section::ride, false);
}

void editor_mode::copy_track_style(TTrack const &Track)
{
	auto &style{m_track_style};
	style.from = name_of(Track);
	style.values = values_of_track(Track);
	style.picking = false;
	style.reveal = true;
	ui()->set_status(format(STR_C("Taken from %s: the inspector lists what it changes on the selected tracks, %s sets what's ticked"), style.from.c_str(), editor_commands::key_text(editor_commands::command::tracks_paste_properties)), false);
}

bool editor_mode::track_style_takes(std::string const &Key) const
{
	auto const &style{m_track_style};
	if (auto const tick{style.ticks.find(Key)}; tick != style.ticks.end())
		return tick->second;
	auto const index{track_property_index(Key)};
	return index >= 0 && style.groups[properties()[index].group];
}

std::vector<editor_mode::track_style_line> editor_mode::track_style_lines(std::vector<TTrack *> const &Tracks) const
{
	std::vector<track_style_line> lines;
	auto const &list{properties()};
	auto const &cache{m_track_values};
	// the values of the selected tracks gathered for the sheet, when it was drawn for them
	auto const known{cache.signature == tracks_signature(Tracks) && cache.values.size() == list.size()};
	for (auto const &[key, value] : m_track_style.values)
	{
		auto const index{track_property_index(key)};
		if (index < 0)
			continue;
		auto const &property{list[index]};
		auto const values{known ? cache.values[index] : values_of(property, Tracks)};
		std::size_t differ{0};
		for (auto const &[other, count] : values)
			if (other != value)
				differ += static_cast<std::size_t>(count);
		if (differ == 0)
			continue;
		lines.emplace_back(index, values.size() == 1 ? shown_value(property, values.front().first) : format(STR_C("different (%d)"), static_cast<int>(values.size())), shown_value(property, value), differ);
	}
	return lines;
}

std::size_t editor_mode::paste_track_style(std::vector<TTrack *> const &Tracks)
{
	auto const &style{m_track_style};
	if (style.values.empty() || Tracks.empty())
		return 0;
	std::vector<std::pair<std::string, std::string>> ticked;
	for (auto const &value : style.values)
		if (track_style_takes(value.first))
			ticked.push_back(value);
	track_groups all;
	all.fill(true);
	auto const changed{apply_track_values(ticked, all, Tracks, "From another track")};
	if (false == changed.has_value())
	{
		ui()->set_status(STR_C("Nothing is ticked to be set"), true);
		return 0;
	}
	if (Tracks.size() == 1)
		ui()->set_status(*changed > 0 ? format(STR_C("Set as on %s, Ctrl+Z takes it back"), style.from.c_str()) : std::string{STR_C("The track has these properties already")}, false);
	return *changed;
}

std::optional<std::size_t> editor_mode::apply_track_values(std::vector<std::pair<std::string, std::string>> const &Values, track_groups const &Groups, std::vector<TTrack *> const &Tracks, char const *What)
{
	static_assert(group_count == std::tuple_size_v<track_groups>, "a choice for each group of the pasted properties");
	auto const &list{properties()};
	std::vector<std::pair<track_property const *, std::string>> pasted;
	bool rebuild{false};
	for (auto const late : {false, true})
		for (auto const &[key, value] : Values)
		{
			auto const index{track_property_index(key)};
			if (index < 0)
				continue;
			auto const &property{list[index]};
			if (property.late != late || false == Groups[property.group])
				continue;
			pasted.emplace_back(&property, value);
			rebuild |= property.rebuild;
		}
	if (pasted.empty())
		return std::nullopt;
	return tracks_apply(Tracks, [&pasted](TTrack &Track) {
		bool any{false};
		for (auto const &[property, value] : pasted)
			if (property->applies(Track))
				any |= property->set(Track, value);
		return any;
	}, rebuild, What);
}

std::size_t editor_mode::apply_track_preset(int const Id, std::vector<TTrack *> const &Tracks)
{
	auto const *preset{EditorTrackPresets.find(Id)};
	if (preset == nullptr || Tracks.empty())
		return 0;
	auto const &name{preset->name};
	auto const changed{apply_track_values(preset->values, groups_of(*preset), Tracks, "Applied a track preset")};
	if (false == changed.has_value())
	{
		ui()->set_status(format(STR_C("The preset \"%s\" overwrites nothing: choose what it overwrites"), name.c_str()), true);
		return 0;
	}
	if (*changed > 0)
		ui()->set_status(format(STR_P("Preset \"%s\" applied on %d track, Ctrl+Z takes it back", "Preset \"%s\" applied on %d tracks, Ctrl+Z takes it back", static_cast<long long>(*changed)), name.c_str(), static_cast<int>(*changed)), false);
	else
		ui()->set_status(STR_C("The tracks have the properties of the preset already"), false);
	return *changed;
}

// the list of the presets, the one chosen shown
void editor_mode::render_preset_list(editor_track_preset const *selected)
{
	auto &panel{m_track_presets};
	ImGui::SetNextItemWidth(-FLT_MIN);
	if (ImGui::BeginCombo("##trackpreset", selected != nullptr ? selected->name.c_str() : STR_C("No presets yet")))
	{
		for (auto const &preset : EditorTrackPresets.presets())
		{
			if (ImGui::Selectable(preset.name.c_str(), preset.id == panel.selected))
				panel.selected = preset.id;
			if (ImGui::IsItemHovered())
				ImGui::SetTooltip("%s", preset_summary(preset).c_str());
		}
		ImGui::EndCombo();
	}
	if (selected != nullptr && ImGui::IsItemHovered())
		ImGui::SetTooltip("%s", preset_summary(*selected).c_str());
}

// the preset applied on the tracks, or a new one taken from the only one of them
void editor_mode::render_preset_buttons(std::vector<TTrack *> const &Tracks, editor_track_preset const *selected, float const width)
{
	auto &panel{m_track_presets};
	auto const single{Tracks.size() == 1};
	ImGui::BeginDisabled(selected == nullptr);
	if (ImGui::Button(format(STR_P("Apply on %d track", "Apply on %d tracks", static_cast<long long>(Tracks.size())), static_cast<int>(Tracks.size())).c_str(), ImVec2(width, 0.0f)))
		apply_track_preset(panel.selected, Tracks);
	ImGui::EndDisabled();
	item_tooltip("Puts the values of the preset on the selected tracks, of what it overwrites; Ctrl+Z takes them back.\nTools in the menu applies the presets too");
	ImGui::SameLine();
	ImGui::BeginDisabled(false == single);
	if (ImGui::Button(STR_C("New from the track"), ImVec2(width, 0.0f)))
	{
		// rails, trackbed, its shape, sleepers, frogs and sleeper placement at first, the look of the track
		std::array<bool, group_count> groups{};
		for (auto const group : {group::rails, group::trackbed, group::trackbed_shape, group::sleepers, group::frogs, group::sleeper_placement, group::blending})
			groups[group] = true;
		panel.selected = EditorTrackPresets.create(STR_C("New preset"), name_of(*Tracks.front()), values_of_track(*Tracks.front()), group_keys(groups));
		panel.nameid = 0;
		ui()->set_status(format(STR_C("Properties of %s saved as a preset: give it a name and choose what it overwrites"), name_of(*Tracks.front()).c_str()), false);
	}
	ImGui::EndDisabled();
	if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
		ImGui::SetTooltip("%s", STR_C(single ? "Saves the properties of this track as a new preset" : "Select one track to save its properties as a preset"));
}

void editor_mode::render_preset_name(editor_track_preset const *&selected)
{
	auto &panel{m_track_presets};
	auto const id{selected->id};
	if (panel.nameid != id)
	{
		put_text(panel.name, selected->name);
		panel.nameid = id;
	}
	ImGui::PushItemWidth(ImGui::GetContentRegionAvail().x - ImGui::CalcTextSize(STR_C("Rename")).x - ImGui::GetStyle().FramePadding.x * 2 - ImGui::GetStyle().ItemSpacing.x);
	auto const entered{ImGui::InputText("##presetname", panel.name.data(), panel.name.size(), ImGuiInputTextFlags_EnterReturnsTrue)};
	item_tooltip("The name of the preset; Enter or Rename gives it to the preset");
	ImGui::PopItemWidth();
	ImGui::SameLine();
	if (ImGui::Button(STR_C("Rename")) || entered)
	{
		EditorTrackPresets.rename(id, panel.name.data());
		panel.nameid = 0; // reload, the name could have been adjusted to stay unique
		selected = EditorTrackPresets.find(id);
	}
	item_tooltip("Gives the preset the name typed; a name taken already is changed to stay unique");
}

namespace
{
// what it overwrites, of the groups it has values of
void render_preset_groups(editor_track_preset const *&selected)
{
	auto const id{selected->id};
	ImGui::TextDisabled("%s", STR_C("Overwrites:"));
	// its own id scope: the group checkboxes share their labels with the sections of the properties
	ImGui::PushID("presetgroups");
	auto const available{groups_in(selected->values)};
	auto groups{groups_of(*selected)};
	auto changed{false};
	int column{0};
	auto const half{ImGui::GetCursorPosX() + ImGui::GetContentRegionAvail().x * 0.5f};
	for (int group = 0; group < group_count; ++group)
	{
		if (false == available[group])
			continue;
		if (column % 2 == 1)
			ImGui::SameLine(half);
		changed |= ImGui::Checkbox(STR_C(kGroupLabels[group]), &groups[group]);
		item_tooltip("Ticked, the preset puts these properties on the tracks; unticked, the tracks keep theirs");
		++column;
	}
	ImGui::PopID();
	if (changed)
	{
		// the groups it has no values of are kept as they were, for a track they're taken again from
		auto kept{groups_of(*selected)};
		for (int group = 0; group < group_count; ++group)
			if (available[group])
				kept[group] = groups[group];
		EditorTrackPresets.set_groups(id, group_keys(kept));
		selected = EditorTrackPresets.find(id);
	}
}
} // namespace

// the preset taken again from the only track selected, or deleted after a question
void editor_mode::render_preset_changes(std::vector<TTrack *> const &Tracks, editor_track_preset const *selected, float const width)
{
	auto &panel{m_track_presets};
	auto const single{Tracks.size() == 1};
	auto const id{selected->id};
	ImGui::BeginDisabled(false == single);
	if (ImGui::Button(STR_C("Update from the track"), ImVec2(width, 0.0f)))
	{
		EditorTrackPresets.update(id, name_of(*Tracks.front()), values_of_track(*Tracks.front()));
		ui()->set_status(format(STR_C("Preset \"%s\" takes the properties of %s now"), selected->name.c_str(), name_of(*Tracks.front()).c_str()), false);
	}
	ImGui::EndDisabled();
	if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
		ImGui::SetTooltip("%s", STR_C(single ? "The preset takes the properties of this track in place of the ones it had; what it overwrites stays" : "Select one track to take its properties into the preset"));
	ImGui::SameLine();
	if (ImGui::Button(STR_C("Delete"), ImVec2(width, 0.0f)))
		ImGui::OpenPopup("##deletepreset");
	item_tooltip("Deletes the preset, after a question; the tracks keep what it put on them");
	if (ImGui::BeginPopup("##deletepreset"))
	{
		ImGui::Text(STR_C("Delete preset \"%s\"?"), selected->name.c_str());
		if (ImGui::Button(STR_C("Delete##confirm")))
		{
			EditorTrackPresets.remove(id);
			panel.selected = 0;
			ImGui::CloseCurrentPopup();
		}
		item_tooltip("Deletes the preset for good");
		ImGui::SameLine();
		if (ImGui::Button(STR_C("Cancel")))
			ImGui::CloseCurrentPopup();
		item_tooltip("Keeps the preset");
		ImGui::EndPopup();
	}
}

void editor_mode::render_track_presets(std::vector<TTrack *> const &Tracks)
{
	if (Tracks.empty())
		return;
	// a section of its own, after the one taking the properties of another track; the id stays that of the tree node it was before
	auto const open{ImGui::CollapsingHeader(format("%s###Presets", STR_C("Track presets")).c_str())};
	item_tooltip("Saved sets of the properties of a track, to put on other tracks with the choice of what they overwrite; kept next to the user's settings");
	if (false == open)
		return;
	auto &panel{m_track_presets};
	auto const &presets{EditorTrackPresets.presets()};
	if (EditorTrackPresets.find(panel.selected) == nullptr)
		panel.selected = presets.empty() ? 0 : presets.front().id;
	auto const *selected{EditorTrackPresets.find(panel.selected)};

	render_preset_list(selected);

	auto const width{button_width(2)};
	render_preset_buttons(Tracks, selected, width);

	// pointers to the presets don't outlive a change of their list
	selected = EditorTrackPresets.find(panel.selected);
	if (selected == nullptr)
	{
		ImGui::PushTextWrapPos(0.0f);
		ImGui::TextDisabled("%s", STR_C("A preset keeps the properties of a track: its rails, trackbed, sleepers... to put them on other tracks,\nwith the choice of what it overwrites"));
		ImGui::PopTextWrapPos();
		return;
	}
	render_preset_name(selected);
	render_preset_groups(selected);
	render_preset_changes(Tracks, selected, width);
}

void editor_mode::render_track_presets_menu()
{
	if (false == ui::icon_submenu(editor_icons::icon::track_presets, "Track presets", STR_C("Track presets"), STR_C("The saved sets of the properties of a track: choose one to give it to the selected tracks")))
		return;
	auto const &presets{EditorTrackPresets.presets()};
	if (presets.empty())
		ImGui::TextDisabled("%s", STR_C("No presets: save one in the inspector of a track, in its section Track presets"));
	auto const tracks{selected_tracks()};
	int chosen{0};
	for (auto const &preset : presets)
	{
		if (ImGui::MenuItem(preset.name.c_str(), nullptr, false, false == tracks.empty()))
			chosen = preset.id;
		if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
			ImGui::SetTooltip("%s", tracks.empty() ? STR_C("Select the tracks to apply the preset on first") : (format(STR_P("Applies the preset on %d selected track", "Applies the preset on %d selected tracks", static_cast<long long>(tracks.size())), static_cast<int>(tracks.size())) + "\n" + preset_summary(preset)).c_str());
	}
	ImGui::EndMenu();
	if (chosen != 0)
		apply_track_preset(chosen, tracks);
}

// the button which takes the properties of the next track clicked
void editor_mode::render_style_pick()
{
	auto &style{m_track_style};
	if (style.picking)
	{
		ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.85f, 0.55f, 0.1f, 1.0f));
		if (ImGui::Button(STR_C("Click a track in the view, Esc gives up"), ImVec2(-FLT_MIN, 0.0f)))
			style.picking = false;
		ImGui::PopStyleColor();
	}
	else
	{
		if (ImGui::Button(STR_C(style.values.empty() ? "Take from a track..." : "Take from another track..."), ImVec2(-FLT_MIN, 0.0f)))
			style.picking = true;
		item_tooltip("Then click a track in the view: the list under shows what it changes on the selected tracks, each with a tick");
	}
}

// a property of the track taken: the tick, then how it changes, the text a part of the tick; true: ticked
bool editor_mode::render_style_line(track_style_line const &line, std::size_t const selected)
{
	auto &style{m_track_style};
	// a texture by the name of its file alone
	auto const brief = [&line](std::string const &Text) {
		auto const slash{properties()[line.property].kind == field::texture ? Text.find_last_of('/') : std::string::npos};
		return slash == std::string::npos ? Text : Text.substr(slash + 1);
	};
	auto const &property{properties()[line.property]};
	ImGui::PushID(property.key);
	auto take{track_style_takes(property.key)};
	if (ImGui::Checkbox("##take", &take))
		style.ticks[property.key] = take;
	item_tooltip("Ticked, the button below sets this property of the track taken on the selected tracks");
	auto const help = [&property, &line, &style]() {
		if (false == ImGui::IsItemHovered(ImGuiHoveredFlags_DelayShort))
			return;
		ImGui::BeginTooltip();
		ImGui::PushTextWrapPos(ImGui::GetFontSize() * 30.0f);
		ImGui::TextUnformatted(STR_C(property.tooltip));
		ImGui::Separator();
		ImGui::Text(STR_C("Now: %s\nOn %s: %s"), line.now.c_str(), style.from.c_str(), line.taken.c_str());
		ImGui::Text(STR_P("Changes %d selected track", "Changes %d selected tracks", static_cast<long long>(line.differ)), static_cast<int>(line.differ));
		ImGui::PopTextWrapPos();
		ImGui::EndTooltip();
	};
	help();
	ImGui::SameLine();
	auto text{format("%s: %s -> %s", STR_C(property.label), brief(line.now).c_str(), brief(line.taken).c_str())};
	if (line.differ < selected)
		text += format(STR_C("  (%d of %d)"), static_cast<int>(line.differ), static_cast<int>(selected));
	ImGui::PushTextWrapPos(0.0f);
	if (take)
		ImGui::TextUnformatted(text.c_str());
	else
		ImGui::TextDisabled("%s", text.c_str());
	ImGui::PopTextWrapPos();
	if (ImGui::IsItemClicked())
		style.ticks[property.key] = false == take;
	help();
	ImGui::PopID();
	return take;
}

// what the track taken changes on the selected ones and the button which sets the ticked of it
void editor_mode::render_style_lines(std::vector<TTrack *> const &Tracks)
{
	auto const &style{m_track_style};
	auto const lines{track_style_lines(Tracks)};
	if (lines.empty())
	{
		ImGui::PushTextWrapPos(0.0f);
		ImGui::TextDisabled(STR_C("The selected tracks have all of it as %s has"), style.from.c_str());
		ImGui::PopTextWrapPos();
	}
	ImGui::PushID("taken");
	int ticked{0};
	for (auto const &line : lines)
		ticked += render_style_line(line, Tracks.size()) ? 1 : 0;
	ImGui::PopID();
	if (false == lines.empty())
	{
		ImGui::BeginDisabled(ticked == 0);
		if (ImGui::Button(format(STR_P("Set on %d track", "Set on %d tracks", static_cast<long long>(Tracks.size())), static_cast<int>(Tracks.size())).c_str(), ImVec2(-FLT_MIN, 0.0f)))
			paste_track_style(Tracks);
		ImGui::EndDisabled();
		if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
			ImGui::SetTooltip("%s", ticked == 0 ? STR_C("Tick what's to be set first")
			                                    : ui::with_key(STR_C("Sets what's ticked on the selected tracks, in one step of the undo; the same as the key"), editor_commands::command::tracks_paste_properties));
	}
}

// what's set now and then, folded into one line; true when it's open
bool editor_mode::render_track_more(std::vector<TTrack *> const &Tracks)
{
	// a track taken is listed in there
	if (m_track_style.reveal)
		ImGui::SetNextItemOpen(true);
	if (false == ImGui::CollapsingHeader(format("%s###tracksheetmore", STR_C("More")).c_str()))
		return false;
	render_track_select_tools(Tracks);
	render_track_geometry(Tracks);
	render_track_terrain(Tracks);
	if (any_property_in(section::traffic, true) && ImGui::CollapsingHeader(format("%s###trafficmore", STR_C("Traffic")).c_str()))
		render_property_rows(Tracks, section::traffic, true);
	if (ImGui::CollapsingHeader(format("%s###lookmore", STR_C("Look")).c_str()))
	{
		render_property_rows(Tracks, section::look, true);
		bool bed_open{false};
		if (any_property_in(section::look_bed, false))
		{
			bed_open = ImGui::TreeNode(STR_C("Shape of the trackbed"));
			item_tooltip("The height, width and slope of the drawn trackbed, and the length its texture repeats after");
		}
		if (bed_open)
		{
			render_bed_shapes(Tracks);
			render_property_rows(Tracks, section::look_bed, false);
			ImGui::TreePop();
		}
		bool sleepers_open{false};
		if (any_property_in(section::look_sleepers, false))
		{
			sleepers_open = ImGui::TreeNode(STR_C("Sleeper models"));
			item_tooltip("The 3D sleepers laid along the track in place of the drawn trackbed: their model, skin and placement");
		}
		if (sleepers_open)
		{
			render_property_rows(Tracks, section::look_sleepers, false);
			ImGui::TreePop();
		}
	}
	render_ride_properties(Tracks);
	render_track_style(Tracks);
	return true;
}

void editor_mode::render_track_style(std::vector<TTrack *> const &Tracks)
{
	auto &style{m_track_style};
	if (style.reveal)
	{
		ImGui::SetNextItemOpen(true);
		style.reveal = false;
	}
	auto const open{ImGui::CollapsingHeader(format("%s###trackfrom", STR_C("From another track")).c_str())};
	item_tooltip("Takes the properties of another track and sets the ones you tick on the selected tracks");
	if (false == open)
	{
		// the presets, a section of their own under it, shown whether this one is open or not
		render_track_presets(Tracks);
		return;
	}
	render_style_pick();

	if (style.values.empty())
	{
		ImGui::PushTextWrapPos(0.0f);
		ImGui::TextDisabled("%s", STR_C("Click a track after it: the list shows what it changes on the selected tracks, one button sets it"));
		ImGui::PopTextWrapPos();
	}
	else
	{
		ImGui::TextColored(ui_style::Ink(ImVec4(0.55f, 0.8f, 1.0f, 1.0f)), STR_C("From %s:"), style.from.c_str());
		ImGui::SameLine();
		if (auto const room{ImGui::GetContentRegionAvail().x - ImGui::CalcTextSize(STR_C("Forget")).x - ImGui::GetStyle().FramePadding.x * 2.0f}; room > 0.0f)
			ImGui::SetCursorPosX(ImGui::GetCursorPosX() + room);
		auto forget{ImGui::SmallButton(STR_C("Forget"))};
		item_tooltip("Forgets the track taken");
		render_style_lines(Tracks);
		if (forget)
		{
			style.from.clear();
			style.values.clear();
		}
	}
	render_track_presets(Tracks);
}

std::vector<TTrack *> editor_mode::similar_tracks(int const Property, std::span<TTrack *const> const Tracks) const
{
	auto const &property{properties()[Property]};
	std::set<std::string, std::less<>> wanted;
	for (auto const *track : Tracks)
		if (track != nullptr && property.applies(*track))
			wanted.insert(property.get(*track));
	std::vector<TTrack *> found;
	if (wanted.empty())
		return found;
	for (auto *track : simulation::Paths.sequence())
		if (track != nullptr && rail(*track) && property.applies(*track) && wanted.contains(property.get(*track)))
			found.push_back(track);
	return found;
}

// a row of the list of the selected tracks: the cross takes the track out, a double click keeps it alone
void editor_mode::render_listed_track(TTrack *track, float const column, TTrack *&removed, TTrack *&alone)
{
	if (ImGui::SmallButton("x"))
		removed = track;
	item_tooltip("Takes the track out of the selection");
	ImGui::SameLine();
	if (ImGui::Selectable(name_of(*track).c_str(), false, ImGuiSelectableFlags_AllowDoubleClick))
	{
		if (ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left))
			alone = track;
		else
			focus_track(*track, 0, bezier{track->m_paths.front()}.point(0.5));
	}
	if (ImGui::IsItemHovered())
	{
		m_track_list_hover = track;
		m_track_list_hover_frame = ImGui::GetFrameCount();
		ImGui::SetTooltip("%s", STR_C("Click: look at it, double click: select only this one"));
	}
	ImGui::SameLine(column);
	ImGui::TextDisabled("%s, %.1f m", STR_C(track_type_name(*track)), track->Length());
}

void editor_mode::render_track_list(std::vector<TTrack *> const &Tracks, TTrack *&removed, TTrack *&alone)
{
	auto const rows{std::min<std::size_t>(Tracks.size(), 10)};
	ImGui::BeginChild("##selectedtracks", ImVec2(0.0f, ImGui::GetFrameHeightWithSpacing() * static_cast<float>(rows) + 8.0f), ImGuiChildFlags_Borders);
	auto const column{ImGui::GetCursorPosX() + ImGui::GetContentRegionAvail().x * 0.62f};
	ImGuiListClipper clipper;
	clipper.Begin(static_cast<int>(Tracks.size()));
	while (clipper.Step())
		for (int i = clipper.DisplayStart; i < clipper.DisplayEnd; ++i)
		{
			auto *track{Tracks[i]};
			ImGui::PushID(i);
			render_listed_track(track, column, removed, alone);
			ImGui::PopID();
		}
	ImGui::EndChild();
}

void editor_mode::render_track_set_header(std::vector<TTrack *> const &Tracks)
{
	double length{0.0};
	int switches{0};
	for (auto const *track : Tracks)
	{
		length += track->Length();
		switches += track->eType == tt_Switch ? 1 : 0;
	}
	ImGui::TextColored(ui_style::Ink(ImVec4(1.0f, 0.65f, 0.2f, 1.0f)), STR_P("%d track selected, %.1f m", "%d tracks selected, %.1f m", static_cast<long long>(Tracks.size())), static_cast<int>(Tracks.size()), length);
	item_tooltip("What is set below goes to all of them, in one step of the undo");
	ImGui::SameLine();
	if (auto const room{ImGui::GetContentRegionAvail().x - ImGui::CalcTextSize(STR_C("Deselect")).x - ImGui::GetStyle().FramePadding.x * 2.0f}; room > 0.0f)
		ImGui::SetCursorPosX(ImGui::GetCursorPosX() + room);
	if (ImGui::SmallButton(STR_C("Deselect")))
	{
		select_tracks({});
		return;
	}
	item_tooltip("Clears the selection (Esc)");
	if (switches > 0)
		ImGui::TextDisabled(STR_P("among them %d switch", "among them %d switches", static_cast<long long>(switches)), switches);
	ImGui::TextDisabled("%s", STR_C("What is set below goes to all of them"));

	// the list: hovering a row shows the track in the view, a click flies to it, a double click keeps it alone
	auto const listed{ImGui::TreeNode(STR_C("List of the selected tracks"))};
	item_tooltip("The selected tracks one by one, with their type and length in m; a track can be looked at or taken out of the selection here");
	if (listed)
	{
		TTrack *removed{nullptr};
		TTrack *alone{nullptr};
		render_track_list(Tracks, removed, alone);
		ImGui::TreePop();
		if (removed != nullptr)
			track_set_toggle(*removed);
		else if (alone != nullptr)
			select_tracks({alone});
	}
}

bool editor_mode::track_filter_takes(TTrack const &Track) const
{
	auto const &filter{m_track_filter};
	if (filter.all())
		return true;
	if (Track.eType == tt_Switch)
		return filter.switches;
	if (Track.m_paths.empty())
		return false;
	auto const straight{arc_reading::Read({arc_reading::PlanPoints(Track.m_paths.front())}).Straight()};
	return straight ? filter.straights : filter.curves;
}

void editor_mode::render_track_filter_ui()
{
	auto &filter{m_track_filter};
	auto const open{ImGui::CollapsingHeader(format("%s###trackfilter", filter.all() ? STR_C("Selection filter") : STR_C("Selection filter (on)")).c_str())};
	item_tooltip("Which tracks a box, the spread along the joins and + Joined select");
	if (false == open)
		return;
	if (toggle_chips("trackfilter", {{STR_C("switches"), &filter.switches}, {STR_C("straights"), &filter.straights, "Plain tracks with no curve"}, {STR_C("curves"), &filter.curves, "Plain tracks with a curve"}}) >= 0)
		m_spread.from = nullptr;
	auto tracks{selected_tracks()};
	ImGui::BeginDisabled(filter.all() || tracks.empty());
	if (ImGui::Button(STR_C("Keep only these in the selection"), ImVec2(-1.0f, 0.0f)))
	{
		std::erase_if(tracks, [this](TTrack const *Track) { return false == track_filter_takes(*Track); });
		select_tracks(tracks);
		ui()->set_status(format(STR_C("%s left in the selection"), tracks_count(selected_tracks().size()).c_str()), false);
	}
	ImGui::EndDisabled();
	item_tooltip("Takes out of the selection the tracks the filter doesn't take");
}

bool editor_mode::select_between_switches(std::vector<TTrack *> const &Tracks)
{
	// the spread up to the switches, by no other rule: the filter of the selection left out too
	auto const rules{m_spread};
	auto const filter{m_track_filter};
	m_spread = {};
	m_track_filter = {};
	std::vector<TTrack *> found;
	std::unordered_set<TTrack const *> taken;
	for (auto *track : Tracks)
	{
		if (track->eType == tt_Switch)
			continue;
		for (auto *other : track_spread_from(*track))
			if (taken.insert(other).second)
				found.push_back(other);
	}
	m_spread = rules;
	m_spread.from = nullptr;
	m_track_filter = filter;
	if (found.empty())
	{
		ui()->set_status(STR_C("Select a track which isn't a switch first"), true);
		return false;
	}
	select_tracks(found);
	ui()->set_status(format(STR_C("From switch to switch: %s selected"), tracks_count(selected_tracks().size()).c_str()), false);
	return true;
}

void editor_mode::render_track_geometry(std::vector<TTrack *> const &Tracks)
{
	std::vector<std::vector<glm::dvec2>> lines;
	std::vector<TTrack *> switches;
	for (auto *track : Tracks)
	{
		if (track->eType == tt_Switch)
			switches.push_back(track);
		else if (rail(*track) && false == track->m_paths.empty())
			lines.push_back(arc_reading::PlanPoints(track->m_paths.front()));
	}
	if ((lines.empty() && switches.empty()) || false == ImGui::CollapsingHeader(STR_C("Geometry"), ImGuiTreeNodeFlags_DefaultOpen))
		return;
	if (false == lines.empty())
	{
		if (auto const reading{arc_reading::Read(lines)}; reading.Straight())
			ImGui::Text(STR_C("A straight, %.0f m"), reading.length);
		else
			ImGui::TextWrapped(STR_C("Curve R %.0f m at the sharpest, turning %.1f° over %.0f m"), reading.sharpest, glm::degrees(reading.turn), reading.length);
		item_tooltip("Read roughly from the shape of the plain tracks selected: the smallest radius along them, how far they turn and their length");
	}
	if (switches.empty())
		return;
	if (switches.size() == 1)
	{
		if (auto const reading{read_switch(*switches.front())}; false == reading.name.empty())
		{
			if (reading.measured)
				ImGui::TextWrapped(STR_C("Switch like %s"), reading.name.c_str());
			else
				ImGui::TextWrapped(STR_C("Switch %s"), reading.name.c_str());
		}
		else if (reading.radius > 0.0)
			ImGui::Text(STR_C("Switch R %.0f m, 1:%.1f, of no template known"), reading.radius, reading.ratio);
		else
			ImGui::TextDisabled("%s", STR_C("Switch of a shape not read"));
		item_tooltip("The template the switch was laid by, or the one of the catalogue nearest to its shape: the radius and the angle of its diverging path");
	}
	if (ImGui::Button(STR_C("Speed on the diverging track from its radius"), ImVec2(-1.0f, 0.0f)))
		switch_speeds_from_radius(switches);
	item_tooltip("Sets the speed of the diverging path of each selected switch as its radius allows it; the main path keeps its speed");
}

std::size_t editor_mode::switch_speeds_from_radius(std::vector<TTrack *> const &Switches)
{
	return tracks_apply(Switches, [this](TTrack &Track) { return set_speed_from_radius(Track); }, false, "Speed on the diverging track from its radius");
}

bool editor_mode::set_speed_from_radius(TTrack &Switch)
{
	auto const reading{read_switch(Switch)};
	if (reading.radius <= 0.0)
		return false;
	auto const diverging{editor_track::diverging_speed(reading.radius)};
	if (std::abs(editor_track::path_velocity(Switch, 1) - diverging) < 1e-6)
		return false;
	editor_track::path_velocities(Switch, editor_track::path_velocity(Switch, 0), diverging);
	return true;
}

void editor_mode::render_track_select_tools(std::vector<TTrack *> const &Tracks)
{
	auto const single{Tracks.size() == 1};
	auto const open{ImGui::CollapsingHeader(format("%s  (?)###trackselect%d", STR_C("Selection"), single ? 1 : 2).c_str(), single ? 0 : ImGuiTreeNodeFlags_DefaultOpen)};
	if (ImGui::IsItemHovered())
		ImGui::SetTooltip("%s", std::format("{}\n{} / {}: {}",
		                                    STR_C("Shift+click: add or take out a track\n"
		                                          "Ctrl+click: the same\n"
		                                          "Drag on the ground: select the tracks in a box, with Shift: add them\n"
		                                          "Ctrl+Shift+click: the whole run of joined tracks\n"
		                                          "Esc: clear the selection, Del: delete the selected tracks"),
		                                    editor_commands::key_text(editor_commands::command::tracks_take_properties), editor_commands::key_text(editor_commands::command::tracks_paste_properties),
		                                    STR_C("take the properties of a track, set them on the selected ones"))
		                            .c_str());
	if (false == open)
		return;
	auto const width{button_width(2)};
	if (ImGui::Button(STR_C("+ Joined"), ImVec2(width, 0.0f)))
	{
		if (m_track_set.empty() && false == Tracks.empty())
			m_track_set = Tracks;
		track_set_grow();
		select_tracks(m_track_set);
	}
	item_tooltip("Adds the tracks joined to the selection, by the rules of the spread in the tool options");
	ImGui::SameLine();
	if (ImGui::Button(STR_C("Alike..."), ImVec2(width, 0.0f)))
		ImGui::OpenPopup("##similar");
	item_tooltip("Selects the tracks of the whole scenery which have the same rails, trackbed, speed... as the selected ones");
	ImGui::BeginDisabled(Tracks.size() < 2);
	if (ImGui::Button(STR_C("Route between"), ImVec2(-1.0f, 0.0f)))
		select_route_between(Tracks);
	ImGui::EndDisabled();
	item_tooltip("Selects all the tracks of the route between the first and the last track of a stretch, through the switches between them: select the two with Shift+click, then set the speed or another property of the whole stretch below");
	ImGui::BeginDisabled(std::ranges::none_of(Tracks, [](TTrack const *Track) { return Track->eType != tt_Switch; }));
	if (ImGui::Button(STR_C("Switch to switch"), ImVec2(-1.0f, 0.0f)))
		select_between_switches(Tracks);
	ImGui::EndDisabled();
	item_tooltip("Selects the plain tracks joined to the selected ones, up to the switches on both sides");
	if (ImGui::BeginPopup("##similar"))
	{
		std::array const keys = {"rails", "trackbed", "speed", "environment", "circuits", "overhead"};
		std::array const labels = {"The same rails", "The same trackbed", "The same speed", "The same environment", "The same track circuits", "The same overhead line"};
		if (ImGui::IsWindowAppearing())
		{
			m_track_similar.clear();
			for (auto const *key : keys)
				m_track_similar.push_back(similar_tracks(track_property_index(key), Tracks));
		}
		for (std::size_t i = 0; i < std::size(keys) && i < m_track_similar.size(); ++i)
		{
			if (auto const &found{m_track_similar[i]}; ImGui::MenuItem(STR_C(labels[i]), tracks_count(found.size()).c_str(), false, false == found.empty()))
			{
				select_tracks(found);
				ui()->set_status(format(STR_C("%s: %s selected in the scenery"), STR_C(labels[i]), tracks_count(found.size()).c_str()), false);
			}
			item_tooltip("Selects all the tracks of the scenery which have this property as one of the selected tracks has; the number is how many");
		}
		ImGui::EndPopup();
	}
}

void editor_mode::selftest_geometry(std::vector<TTrack *> const &Tracks)
{
	std::vector<std::vector<glm::dvec2>> lines;
	std::size_t switches{0};
	for (auto *track : Tracks)
	{
		if (track->eType != tt_Switch)
		{
			if (false == track->m_paths.empty())
				lines.push_back(arc_reading::PlanPoints(track->m_paths.front()));
			continue;
		}
		++switches;
		auto const reading{read_switch(*track)};
		WriteLog(format("SELFTEST trackgeometry switch %s: [%s] R %.1f 1:%.2f %s, speeds %.0f / %.0f", track->name().c_str(), reading.name.c_str(), reading.radius, reading.ratio, reading.measured ? "measured" : "known",
		                editor_track::path_velocity(*track, 0), editor_track::path_velocity(*track, 1)));
	}
	auto const reading{arc_reading::Read(lines)};
	WriteLog(format("SELFTEST trackgeometry: %zu plain, %zu switches, R %.1f, turn %.2f deg, %.1f m", lines.size(), switches, reading.sharpest, glm::degrees(reading.turn), reading.length));
}

void editor_mode::selftest_tracksel(std::istringstream &Words)
{
	std::vector<TTrack *> tracks;
	for (std::string name; Words >> name;)
		if (auto *track{simulation::Paths.find(name)}; track != nullptr)
			tracks.push_back(track);
	select_tracks(tracks);
	WriteLog(format("SELFTEST tracksel: %zu tracks selected", selected_tracks().size()));
}

void editor_mode::selftest_trackprop(std::istringstream &Words)
{
	std::string key;
	Words >> key;
	std::string value;
	std::getline(Words, value);
	value = words_of(value).empty() ? std::string{} : value.substr(value.find_first_not_of(' '));
	auto const index{track_property_index(key)};
	if (index < 0)
	{
		WriteLog("SELFTEST trackprop: no property " + key);
		return;
	}
	auto const changed{track_property_apply(index, selected_tracks(), value)};
	WriteLog(format("SELFTEST trackprop %s=\"%s\": %zu changed: %s", key.c_str(), value.c_str(), changed, m_track_outcome.text.c_str()));
}

void editor_mode::selftest_trackprops()
{
	auto const tracks{selected_tracks()};
	for (auto const &property : properties())
	{
		auto const values{values_of(property, tracks)};
		std::string text;
		for (auto const &[value, count] : values)
			text += format(" [%s]x%d", value.c_str(), count);
		WriteLog(format("SELFTEST trackprops %s:%s", property.key, text.c_str()));
	}
	for (auto const &note : m_track_notes)
		WriteLog(format("SELFTEST trackprops note %s: %s", properties()[note.property].key, note.text.c_str()));
	WriteLog(format("SELFTEST trackprops unsaved: %zu", m_track_values.unsaved));
}

void editor_mode::selftest_trackstyle_list()
{
	auto const lines{track_style_lines(selected_tracks())};
	WriteLog(format("SELFTEST trackstyle list: %zu lines from %s", lines.size(), m_track_style.from.c_str()));
	for (auto const &line : lines)
	{
		auto const &property{properties()[line.property]};
		WriteLog(format("SELFTEST trackstyle line %s [%s] %s -> %s (%zu)", property.key, track_style_takes(property.key) ? "x" : " ", line.now.c_str(), line.taken.c_str(), line.differ));
	}
}

void editor_mode::selftest_trackstyle(std::istringstream &Words)
{
	std::string action;
	Words >> action;
	if (action == "copy")
	{
		std::string name;
		Words >> name;
		if (auto const *track{name.empty() ? selected_track() : simulation::Paths.find(name)}; track != nullptr)
			copy_track_style(*track);
		WriteLog(format("SELFTEST trackstyle copy: %zu values from %s", m_track_style.values.size(), m_track_style.from.c_str()));
	}
	else if (action == "groups")
	{
		// the groups ticked, as their numbers: 0 speed ... 9 frogs, 10 sleeper placement, 11 texture blending, 12 gauge
		m_track_style.groups.fill(false);
		m_track_style.ticks.clear();
		for (int group; Words >> group;)
			if (group >= 0 && group < group_count)
				m_track_style.groups[group] = true;
	}
	else if (action == "tick")
	{
		std::string key;
		int tick{1};
		Words >> key >> tick;
		m_track_style.ticks[key] = tick != 0;
	}
	else if (action == "paste")
		WriteLog(format("SELFTEST trackstyle paste: %zu changed", paste_track_style(selected_tracks())));
	else if (action == "panel")
		m_track_style.reveal = true;
	else if (action == "list")
		selftest_trackstyle_list();
}

void editor_mode::selftest_trackfilter(std::istringstream &Words)
{
	// trackfilter <switches> <straights> <curves>: 1 takes them, 0 leaves them out
	int switches{1};
	int straights{1};
	int curves{1};
	Words >> switches >> straights >> curves;
	m_track_filter = {switches != 0, straights != 0, curves != 0};
	m_spread.from = nullptr;
	auto tracks{selected_tracks()};
	std::erase_if(tracks, [this](TTrack const *Track) { return false == track_filter_takes(*Track); });
	WriteLog(format("SELFTEST trackfilter: %zu of the selected tracks taken", tracks.size()));
}

editor_mode::selftest_result editor_mode::selftest_props(std::string_view const Command, std::istringstream &Words)
{
	if (Command == "tracksel")
	{
		selftest_tracksel(Words);
		return selftest_result::handled;
	}
	if (Command == "trackroute")
	{
		auto const found{select_route_between(selected_tracks())};
		WriteLog(format("SELFTEST trackroute: %s, %zu tracks selected", found ? "found" : "none", selected_tracks().size()));
		return selftest_result::handled;
	}
	if (Command == "tracksetdelete")
	{
		// the set made of the tracks, also of one, and the last of them selected, as the set stays the selection only with it
		m_track_set.clear();
		for (std::string name; Words >> name;)
		{
			if (auto *track{simulation::Paths.find(name)}; track != nullptr && false == track->m_editorremoved)
			{
				m_track_set.push_back(track);
				continue;
			}
			editor_selftest::fail();
			WriteLog("SELFTEST FAIL tracksetdelete: no track " + name);
		}
		m_node = m_track_set.empty() ? nullptr : m_track_set.back();
		m_track_point = {};
		ui()->set_node(m_node);
		auto const count{m_track_set.size()};
		track_set_delete();
		WriteLog(format("SELFTEST tracksetdelete: %zu tracks in the set", count));
		return selftest_result::handled;
	}
	if (Command == "trackprop")
	{
		selftest_trackprop(Words);
		return selftest_result::handled;
	}
	if (Command == "trackprops")
	{
		selftest_trackprops();
		return selftest_result::handled;
	}
	if (Command == "trackstyle")
	{
		selftest_trackstyle(Words);
		return selftest_result::handled;
	}
	if (Command == "trackfilter")
	{
		selftest_trackfilter(Words);
		return selftest_result::handled;
	}
	if (Command == "trackbetween")
	{
		auto const found{select_between_switches(selected_tracks())};
		WriteLog(format("SELFTEST trackbetween: %s, %zu tracks selected", found ? "found" : "none", selected_tracks().size()));
		return selftest_result::handled;
	}
	if (Command == "trackgeometry")
	{
		selftest_geometry(selected_tracks());
		return selftest_result::handled;
	}
	if (Command == "switchspeeds")
	{
		std::vector<TTrack *> switches{selected_tracks()};
		std::erase_if(switches, [](TTrack const *Track) { return Track->eType != tt_Switch; });
		WriteLog(format("SELFTEST switchspeeds: %zu changed", switch_speeds_from_radius(switches)));
		return selftest_result::handled;
	}
	if (Command == "tracksimilar")
	{
		std::string key;
		Words >> key;
		if (auto const index{track_property_index(key)}; index >= 0)
			select_tracks(similar_tracks(index, selected_tracks()));
		WriteLog(format("SELFTEST tracksimilar %s: %zu selected", key.c_str(), selected_tracks().size()));
		return selftest_result::handled;
	}
	return selftest_result::unhandled;
}
