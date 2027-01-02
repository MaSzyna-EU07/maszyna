/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/editorSettings.hpp"
#include "utilities/Logs.h"
#include "utilities/utilities.h"

#include <array>
#include <format>
#include <algorithm>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <locale>
#include <sstream>
#include <string_view>

editorSettings EditorSettings;

namespace
{
namespace fs = std::filesystem;

fs::path settings_path()
{
	fs::path p = user_config_path("eu07_editor.ini");
	return p.empty() ? fs::path("eu07_editor.ini") : p;
}

const char *scheme_to_string(editorSettings::movement_scheme scheme)
{
	return scheme == editorSettings::movement_scheme::legacy ? "legacy" : "wsad";
}

// numbers are stored locale-independent
template <typename Type_> void parse(std::string_view const Text, Type_ &Out)
{
	std::istringstream stream{std::string{Text}};
	stream.imbue(std::locale::classic());
	Type_ value;
	if (stream >> value)
		Out = value;
}

const std::string origin_prefix{"ortho_origin@"};
const std::string on_prefix{"ortho_on@"};
const std::string sheets_prefix{"nmt_sheets@"};
const std::string photos_prefix{"photo_folder@"}; // a line for each folder
const std::string catenary_prefix{"catenary_file@"};
const std::string offset_prefix{"nmt_offset@"};
const std::string survey_prefix{"nmt_year@"};

// settings are whitespace separated key/value pairs, so the scenery name used in the key can't contain spaces
std::string scenery_key(std::string const &Prefix, std::string const &Scenery)
{
	std::string key = Prefix + Scenery;
	for (char &c : key)
		if (std::isspace(static_cast<unsigned char>(c)))
			c = '_';
	return key;
}

// a field of a WMS layer in the settings, which keep values with no blank in them: the blanks, the separator of the fields and the
// percent sign go as %XX
std::string encoded(std::string const &Text)
{
	std::string out;
	for (unsigned char const c : Text)
	{
		if (std::isspace(c) || c == ';' || c == '%')
		{
			out += std::format("%{:02X}", c);
		}
		else
			out += static_cast<char>(c);
	}
	return out;
}

std::string decoded(std::string const &Text)
{
	std::string out;
	std::size_t i{0};
	while (i < Text.size())
	{
		if (Text[i] == '%' && i + 2 < Text.size() && std::isxdigit(static_cast<unsigned char>(Text[i + 1])) && std::isxdigit(static_cast<unsigned char>(Text[i + 2])))
		{
			out += static_cast<char>(std::strtoul(Text.substr(i + 1, 2).c_str(), nullptr, 16));
			i += 3;
		}
		else
		{
			out += Text[i];
			++i;
		}
	}
	return out;
}

// each of the readers below takes one key with its value; false when the key isn't one of its own
bool readOrthophoto(editorSettings::orthophoto_settings &Orthophoto, std::string_view const Key, std::string const &Value)
{
	if (Key == "ortho_radius")
		parse(Value, Orthophoto.radius);
	else if (Key == "ortho_height")
		parse(Value, Orthophoto.height);
	else if (Key == "ortho_opacity")
		parse(Value, Orthophoto.opacity);
	else if (Key == "ortho_year")
		parse(Value, Orthophoto.year);
	else if (Key == "ortho_4k")
		Orthophoto.hires = (Value == "1");
	else if (Key == "ortho_drape")
		Orthophoto.drape = (Value == "1");
	else if (Key == "ortho_lift")
		parse(Value, Orthophoto.lift);
	else if (Key == "ortho_in_scene")
		Orthophoto.in_scene = (Value == "1");
	else
		return false;
	return true;
}

// Photos stays empty while the file has none
bool readDownloads(std::optional<bool> &Photos, bool &Terrain, std::string_view const Key, std::string_view const Value)
{
	if (Key == "download_photos")
		Photos = (Value == "1");
	else if (Key == "download_terrain")
		Terrain = (Value == "1");
	else
		return false;
	return true;
}

bool readTerrainModel(editorSettings::terrain_model_settings &Model, std::string_view const Key, std::string const &Value)
{
	if (Key == "nmt_band")
		parse(Value, Model.band);
	else if (Key == "nmt_around")
		parse(Value, Model.around);
	else if (Key == "nmt_shape")
		Model.shape = (Value == "1");
	else if (Key == "nmt_follow")
		Model.follow = (Value == "1");
	else if (Key == "nmt_area")
		Model.area = (Value == "1");
	else
		return false;
	return true;
}

bool readCamera(editorSettings::camera_settings &Camera, std::string_view const Key, std::string const &Value)
{
	if (Key == "camera_speed")
	{
		parse(Value, Camera.speed);
		Camera.speed = std::clamp(Camera.speed, 0.05, 10.0);
	}
	else if (Key == "camera_fast")
	{
		parse(Value, Camera.fast);
		Camera.fast = std::clamp(Camera.fast, 1.0, 30.0);
	}
	else if (Key == "camera_zoomed")
		Camera.zoomed = (Value == "1");
	else
		return false;
	return true;
}

editorSettings::lay_heights layHeights(std::string_view const Value)
{
	using enum editorSettings::lay_heights;
	if (Value == "points")
		return points;
	return Value == "level" ? level : fitted;
}

// the radius and the strength of the brush of a tool of the terrain
void readBrush(std::map<int, std::pair<float, float>> &Brushes, std::string_view const Key, std::string_view const Value)
{
	// radius;strength
	int tool{-1};
	parse(Key.substr(14), tool);
	auto const separator = Value.find(';');
	if (tool < 0 || separator == std::string::npos)
		return;
	float radius{12.f};
	float strength{4.f};
	parse(Value.substr(0, separator), radius);
	parse(Value.substr(separator + 1), strength);
	Brushes[tool] = {radius, strength};
}

std::optional<editorSettings::nmt_sheets> readSheets(std::string_view const Value)
{
	// on;correction;folder, the spaces of the folder written as |
	auto const first = Value.find(';');
	auto const second = first == std::string::npos ? std::string::npos : Value.find(';', first + 1);
	if (second == std::string::npos)
		return std::nullopt;
	editorSettings::nmt_sheets sheets;
	sheets.on = Value.starts_with("1;");
	parse(Value.substr(first + 1, second - first - 1), sheets.correction);
	sheets.folder = Value.substr(second + 1);
	std::ranges::replace(sheets.folder, '|', ' ');
	return sheets;
}

// kind;source;set;density;spacing;clearance
void readPool(std::map<std::string, editorSettings::vegetation_pool, std::less<>> &Pools, std::string_view Value)
{
	std::array<std::string, 6> fields;
	for (auto &field : fields)
	{
		auto const separator{Value.find(';')};
		field = Value.substr(0, separator);
		Value = separator == std::string_view::npos ? std::string_view{} : Value.substr(separator + 1);
	}
	if (fields[5].empty())
		return;
	auto &pool{Pools[decoded(fields[0])]};
	parse(fields[1], pool.source);
	parse(fields[2], pool.set);
	parse(fields[3], pool.density);
	parse(fields[4], pool.spacing);
	parse(fields[5], pool.clearance);
}

// visible;opacity;address;layers;title;terms
std::optional<editorSettings::wms_layer> readLayer(std::string_view const Value)
{
	std::vector<std::string> fields;
	for (std::size_t from{0};;)
	{
		auto const separator{Value.find(';', from)};
		fields.push_back(decoded(std::string{Value.substr(from, separator == std::string::npos ? std::string::npos : separator - from)}));
		if (separator == std::string::npos)
			break;
		from = separator + 1;
	}
	if (fields.size() < 4 || fields[2].empty() || fields[3].empty())
		return std::nullopt;
	editorSettings::wms_layer layer;
	layer.visible = fields[0] == "1";
	parse(fields[1], layer.opacity);
	layer.url = fields[2];
	layer.layers = fields[3];
	if (fields.size() > 4)
		layer.title = fields[4];
	if (fields.size() > 5)
		layer.terms = fields[5];
	return layer;
}

std::optional<std::pair<double, double>> readOrigin(std::string_view const Value)
{
	// northing;easting
	auto const separator = Value.find(';');
	if (separator == std::string::npos)
		return std::nullopt;
	double north{0.0};
	double east{0.0};
	parse(Value.substr(0, separator), north);
	parse(Value.substr(separator + 1), east);
	return std::pair{north, east};
}

std::optional<std::pair<double, bool>> readOffset(std::string_view const Value)
{
	// offset;fitted
	auto const separator = Value.find(';');
	if (separator == std::string::npos)
		return std::nullopt;
	double offset{0.0};
	parse(Value.substr(0, separator), offset);
	return std::pair{offset, Value.size() == separator + 2 && Value.ends_with('1')};
}

const char *heightsName(editorSettings::lay_heights const Heights)
{
	if (Heights == editorSettings::lay_heights::points)
		return "points";
	return Heights == editorSettings::lay_heights::level ? "level" : "fitted";
}

void writeOrthophoto(std::ostream &Stream, editorSettings::orthophoto_settings const &Orthophoto)
{
	Stream << "ortho_radius " << Orthophoto.radius << "\n";
	Stream << "ortho_height " << Orthophoto.height << "\n";
	Stream << "ortho_opacity " << Orthophoto.opacity << "\n";
	Stream << "ortho_year " << Orthophoto.year << "\n";
	Stream << "ortho_4k " << (Orthophoto.hires ? 1 : 0) << "\n";
	Stream << "ortho_drape " << (Orthophoto.drape ? 1 : 0) << "\n";
	Stream << "ortho_lift " << Orthophoto.lift << "\n";
	Stream << "ortho_in_scene " << (Orthophoto.in_scene ? 1 : 0) << "\n";
}

void writeTerrainModel(std::ostream &Stream, editorSettings::terrain_model_settings const &Model)
{
	Stream << "nmt_band " << Model.band << "\n";
	Stream << "nmt_around " << Model.around << "\n";
	Stream << "nmt_shape " << (Model.shape ? 1 : 0) << "\n";
	Stream << "nmt_follow " << (Model.follow ? 1 : 0) << "\n";
	Stream << "nmt_area " << (Model.area ? 1 : 0) << "\n";
}

void writeCamera(std::ostream &Stream, editorSettings::camera_settings const &Camera)
{
	Stream << "camera_speed " << Camera.speed << "\n";
	Stream << "camera_fast " << Camera.fast << "\n";
	Stream << "camera_zoomed " << (Camera.zoomed ? 1 : 0) << "\n";
}
}

bool editorSettings::readTools(std::string_view const Key, std::string const &Value)
{
	if (Key == "movement_scheme")
		m_movement = (Value == "legacy") ? movement_scheme::legacy : movement_scheme::wsad;
	else if (Key == "platform_edge")
		parse(Value, m_platform_edge);
	else if (Key == "signal_offset")
		parse(Value, m_signal_offset);
	else if (Key == "signal_plate_look")
		parse(Value, m_signal_plate_look);
	else if (Key == "nodebank_previews")
		m_nodebank_previews = (Value == "1");
	else if (Key == "nodebank_card")
		parse(Value, m_nodebank_card);
	else if (Key == "colours")
		parse(Value, m_palette);
	else if (Key == "first_steps")
		m_first_steps = (Value == "1");
	else if (Key == "model_editing")
		m_model_editing = (Value == "1");
	else if (Key == "terrain_offer")
		m_terrain_offer = (Value == "1");
	else if (Key == "terrain_buried_ask")
		m_terrain_buried_ask = (Value == "1");
	else if (Key == "track_tools_all")
		m_track_tools_more = (Value == "1");
	else if (Key == "turn_step")
	{
		auto step{m_turn_step};
		parse(Value, step);
		turn_step(step);
	}
	else if (Key == "terrain_while_laying")
		m_terrain_while_laying = (Value == "1");
	else if (Key == "catenary_follow")
		m_catenary_follows_tracks = (Value == "1");
	else if (Key == "catenary_view")
		m_catenary_view = Value;
	else if (Key == "nmt_shallower")
		parse(Value, m_nmt_shallower);
	else
		return false;
	return true;
}

bool editorSettings::readTopView(std::string_view const Key, std::string const &Value)
{
	if (Key == "top_ballast")
		m_top_tracks = Value == "1" ? 0 : 1;
	else if (Key == "top_tracks")
		m_top_tracks = std::clamp(std::atoi(Value.c_str()), 0, 2);
	else if (Key == "context_card")
		m_context_card = Value == "1";
	else if (Key == "top_rails")
		m_top_rails = static_cast<std::uint32_t>(std::strtoul(Value.c_str(), nullptr, 16)) | 0xff000000u;
	// under a key of its own since the laying goes from point to point unless told otherwise: the fitted heights chosen
	// before, when they were the default, are left behind
	else if (Key == "laying_heights")
		m_heights = layHeights(Value);
	else
		return false;
	return true;
}

// the entries kept per tool or per scenery, their keys go on with its name, and the list of the WMS layers
void editorSettings::readKept(std::string const &Key, std::string const &Value)
{
	if (Key.starts_with("terrain_brush_"))
		readBrush(m_terrain_brushes, Key, Value);
	else if (Key.starts_with(photos_prefix))
	{
		if (auto &folders{m_photo_folders[Key]}; std::ranges::find(folders, decoded(Value)) == folders.end())
			folders.push_back(decoded(Value));
	}
	else if (Key.starts_with(sheets_prefix))
	{
		if (auto const sheets{readSheets(Value)})
			m_sheets[Key] = *sheets;
	}
	else if (Key.starts_with(catenary_prefix))
	{
		// the spaces of the file written as |
		auto &file{m_catenary_files[Key]};
		file = Value;
		std::ranges::replace(file, '|', ' ');
	}
	else if (Key == "catenary_muted")
		m_catenary_muted.insert(Value);
	else if (Key == "wms_layer")
	{
		if (auto const layer{readLayer(Value)})
			m_wms_layers.push_back(*layer);
	}
	else if (Key == "vegetation_pool")
		readPool(m_vegetation_pools, Value);
	else if (Key == "verge_recipe")
		m_verge_recipes.push_back(decoded(Value));
	else if (Key.starts_with(origin_prefix))
	{
		if (auto const origin{readOrigin(Value)})
			m_orthophoto_origins[Key] = *origin;
	}
	// the photo turned on or off for every scenery (ortho_on), as an older editor kept it, is left behind: it's the scenery's now, and a
	// global off hid the photo of the sceneries the wizard made with it on
	else if (Key.starts_with(on_prefix))
		m_orthophoto_on[Key] = Value == "1";
	else if (Key.starts_with(offset_prefix))
	{
		if (auto const offset{readOffset(Value)})
			m_terrain_model_offsets[Key] = *offset;
	}
	else if (Key.starts_with(survey_prefix))
		m_terrain_surveys[Key] = Value;
}

void editorSettings::turn_step(float const Degrees)
{
	m_turn_step = std::clamp(Degrees, 0.0f, 180.0f);
}

bool editorSettings::load()
{
	const fs::path path = settings_path();
	if (std::error_code ec; !fs::exists(path, ec))
		return false;

	std::ifstream stream(path);
	if (!stream.is_open())
		return false;

	read(stream);
	return true;
}

void editorSettings::read(std::istream &Stream)
{
	std::optional<bool> photos;
	std::optional<bool> shown; // the photos on or off for every scenery, as the older builds kept it
	std::string key;
	std::string value;
	while (Stream >> key >> value)
	{
		if (key == "ortho_on")
			shown = (value == "1");
		if (readDownloads(photos, m_downloads.terrain, key, value))
			continue;
		if (bool const known{readTools(key, value) || readOrthophoto(m_orthophoto, key, value) || readTerrainModel(m_terrain_model, key, value) || readTopView(key, value) || readCamera(m_camera, key, value)}; false == known)
			readKept(key, value);
	}
	// not chosen yet: whoever turned the photos off had none downloaded ahead either
	m_downloads.photos = photos.value_or(shown.value_or(true));
}

void editorSettings::writeTools(std::ostream &Stream) const
{
	Stream << "platform_edge " << m_platform_edge << "\n";
	Stream << "signal_offset " << m_signal_offset << "\n";
	Stream << "signal_plate_look " << m_signal_plate_look << "\n";
	Stream << "nodebank_previews " << (m_nodebank_previews ? 1 : 0) << "\n";
	Stream << "nodebank_card " << m_nodebank_card << "\n";
	Stream << "colours " << m_palette << "\n";
	Stream << "first_steps " << (m_first_steps ? 1 : 0) << "\n";
	Stream << "model_editing " << (m_model_editing ? 1 : 0) << "\n";
	Stream << "download_photos " << (m_downloads.photos ? 1 : 0) << "\n";
	Stream << "download_terrain " << (m_downloads.terrain ? 1 : 0) << "\n";
	Stream << "terrain_offer " << (m_terrain_offer ? 1 : 0) << "\n";
	Stream << "terrain_buried_ask " << (m_terrain_buried_ask ? 1 : 0) << "\n";
	Stream << "track_tools_all " << (m_track_tools_more ? 1 : 0) << "\n";
	Stream << "turn_step " << m_turn_step << "\n";
	if (false == m_catenary_view.empty())
		Stream << "catenary_view " << m_catenary_view << "\n";
	Stream << "nmt_shallower " << m_nmt_shallower << "\n";
	for (auto const &[tool, brush] : m_terrain_brushes)
		Stream << "terrain_brush_" << tool << " " << brush.first << ";" << brush.second << "\n";
	Stream << "terrain_while_laying " << (m_terrain_while_laying ? 1 : 0) << "\n";
	Stream << "catenary_follow " << (m_catenary_follows_tracks ? 1 : 0) << "\n";
}

void editorSettings::writeTopView(std::ostream &Stream) const
{
	Stream << "top_tracks " << m_top_tracks << "\n";
	Stream << "context_card " << (m_context_card ? 1 : 0) << "\n";
	Stream << std::format("top_rails {:x}\n", m_top_rails & 0xffffffu);
	Stream << "laying_heights " << heightsName(m_heights) << "\n";
	for (auto const &[kind, pool] : m_vegetation_pools)
		Stream << "vegetation_pool " << encoded(kind) << ";" << pool.source << ";" << pool.set << ";" << pool.density << ";" << pool.spacing << ";" << pool.clearance << "\n";
	for (auto const &recipe : m_verge_recipes)
		Stream << "verge_recipe " << encoded(recipe) << "\n";
	for (auto const &layer : m_wms_layers)
		Stream << "wms_layer " << (layer.visible ? 1 : 0) << ";" << layer.opacity << ";" << encoded(layer.url) << ";" << encoded(layer.layers) << ";" << encoded(layer.title) << ";" << encoded(layer.terms) << "\n";
}

// the entries kept per scenery
void editorSettings::writeSceneries(std::ostream &Stream) const
{
	for (auto const &[scenery, origin] : m_orthophoto_origins)
		Stream << scenery << " " << origin.first << ";" << origin.second << "\n";
	for (auto const &[scenery, on] : m_orthophoto_on)
		Stream << scenery << " " << (on ? 1 : 0) << "\n";
	for (auto const &[scenery, offset] : m_terrain_model_offsets)
		Stream << scenery << " " << offset.first << ";" << (offset.second ? 1 : 0) << "\n";
	for (auto const &[scenery, survey] : m_terrain_surveys)
		Stream << scenery << " " << survey << "\n";
	for (auto const &[scenery, folders] : m_photo_folders)
		for (auto const &folder : folders)
			Stream << scenery << " " << encoded(folder) << "\n";
	for (auto const &[scenery, sheet] : m_sheets)
	{
		auto folder = sheet.folder;
		std::ranges::replace(folder, ' ', '|');
		Stream << scenery << " " << (sheet.on ? 1 : 0) << ";" << sheet.correction << ";" << folder << "\n";
	}
	for (auto const &[scenery, catenary] : m_catenary_files)
	{
		auto file = catenary;
		std::ranges::replace(file, ' ', '|');
		Stream << scenery << " " << file << "\n";
	}
	for (auto const &rule : m_catenary_muted)
		Stream << "catenary_muted " << rule << "\n";
}

bool editorSettings::save() const
{
	const fs::path path = settings_path();
	std::error_code ec;
	fs::create_directories(path.parent_path(), ec);

	std::ofstream stream(path, std::ios::trunc);
	if (!stream.is_open())
	{
		ErrorLog("failed to save editor settings");
		return false;
	}
	write(stream);
	return true;
}

void editorSettings::write(std::ostream &Stream) const
{
	Stream.imbue(std::locale::classic());
	Stream << "movement_scheme " << scheme_to_string(m_movement) << "\n";
	writeOrthophoto(Stream, m_orthophoto);
	writeTools(Stream);
	writeTerrainModel(Stream, m_terrain_model);
	writeTopView(Stream);
	writeCamera(Stream, m_camera);
	Stream << std::fixed << std::setprecision(3);
	writeSceneries(Stream);
}

bool editorSettings::orthophoto_origin(std::string const &Scenery, double &North, double &East) const
{
	auto const lookup = m_orthophoto_origins.find(scenery_key(origin_prefix, Scenery));
	if (lookup == m_orthophoto_origins.end())
		return false;
	North = lookup->second.first;
	East = lookup->second.second;
	return true;
}

void editorSettings::orthophoto_origin(std::string const &Scenery, double North, double East)
{
	m_orthophoto_origins[scenery_key(origin_prefix, Scenery)] = {North, East};
}

std::optional<bool> editorSettings::orthophoto_on(std::string const &Scenery) const
{
	auto const lookup{m_orthophoto_on.find(scenery_key(on_prefix, Scenery))};
	if (lookup == m_orthophoto_on.end())
		return std::nullopt;
	return lookup->second;
}

void editorSettings::orthophoto_on(std::string const &Scenery, bool const On)
{
	m_orthophoto_on[scenery_key(on_prefix, Scenery)] = On;
}

void editorSettings::orthophoto_forget(std::string const &Scenery)
{
	m_orthophoto_on.erase(scenery_key(on_prefix, Scenery));
	m_orthophoto_origins.erase(scenery_key(origin_prefix, Scenery));
}

bool editorSettings::terrain_model_offset(std::string const &Scenery, double &Offset, bool &Fitted) const
{
	auto const lookup = m_terrain_model_offsets.find(scenery_key(offset_prefix, Scenery));
	if (lookup == m_terrain_model_offsets.end())
		return false;
	Offset = lookup->second.first;
	Fitted = lookup->second.second;
	return true;
}

void editorSettings::terrain_model_offset(std::string const &Scenery, double Offset, bool Fitted)
{
	// the model as it is, never fitted, is what a scenery without the line has
	if (Offset == 0.0 && false == Fitted)
		m_terrain_model_offsets.erase(scenery_key(offset_prefix, Scenery));
	else
		m_terrain_model_offsets[scenery_key(offset_prefix, Scenery)] = {Offset, Fitted};
}

std::string editorSettings::terrain_survey(std::string const &Scenery) const
{
	auto const found{m_terrain_surveys.find(scenery_key(survey_prefix, Scenery))};
	return found == m_terrain_surveys.end() ? std::string{} : found->second;
}

void editorSettings::terrain_survey(std::string const &Scenery, std::string_view const Name)
{
	if (Name.empty())
		m_terrain_surveys.erase(scenery_key(survey_prefix, Scenery));
	else
		m_terrain_surveys[scenery_key(survey_prefix, Scenery)] = Name;
}

std::vector<std::string> editorSettings::photo_folders(std::string const &Scenery) const
{
	auto const found{m_photo_folders.find(scenery_key(photos_prefix, Scenery))};
	return found == m_photo_folders.end() ? std::vector<std::string>{} : found->second;
}

void editorSettings::photo_folders(std::string const &Scenery, std::vector<std::string> Folders)
{
	m_photo_folders[scenery_key(photos_prefix, Scenery)] = std::move(Folders);
}

editorSettings::nmt_sheets editorSettings::sheets(std::string const &Scenery) const
{
	auto key = sheets_prefix + Scenery;
	for (char &c : key)
		if (std::isspace(static_cast<unsigned char>(c)))
			c = '_';
	auto const lookup = m_sheets.find(key);
	return lookup == m_sheets.end() ? nmt_sheets{} : lookup->second;
}

void editorSettings::sheets(std::string const &Scenery, nmt_sheets const &Sheets)
{
	auto key = sheets_prefix + Scenery;
	for (char &c : key)
		if (std::isspace(static_cast<unsigned char>(c)))
			c = '_';
	m_sheets[key] = Sheets;
}

std::string editorSettings::catenary_file(std::string const &Scenery) const
{
	auto key = catenary_prefix + Scenery;
	for (char &c : key)
		if (std::isspace(static_cast<unsigned char>(c)))
			c = '_';
	auto const lookup = m_catenary_files.find(key);
	return lookup == m_catenary_files.end() ? std::string{} : lookup->second;
}

void editorSettings::catenary_file(std::string const &Scenery, std::string_view const File)
{
	auto key = catenary_prefix + Scenery;
	for (char &c : key)
		if (std::isspace(static_cast<unsigned char>(c)))
			c = '_';
	if (File.empty())
		m_catenary_files.erase(key);
	else
		m_catenary_files[key] = File;
}

bool editorSettings::terrain_brush_stored(int const Tool, float &Radius, float &Strength) const
{
	auto const lookup = m_terrain_brushes.find(Tool);
	if (lookup == m_terrain_brushes.end())
		return false;
	Radius = lookup->second.first;
	Strength = lookup->second.second;
	return true;
}

void editorSettings::terrain_brush(int const Tool, float const Radius, float const Strength)
{
	m_terrain_brushes[Tool] = {Radius, Strength};
}
