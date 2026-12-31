/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/editorGeoMap.hpp"
#include "editor/editorFormat.hpp"
#include "editor/editorForeign.hpp"
#include "editor/editorHttp.hpp"
#include "editor/editorMapTracks.hpp"
#include "editor/editorOrthophoto.hpp"
#include "utilities/translation.h"

#include "imgui/imgui.h"
#include "rendering/renderer.h"
#include "stb/stb_image.h"

#include <format>
#include <algorithm>
#include <array>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>

namespace
{

double constexpr kSemiMajor{6378137.0};
double constexpr kFlattening{1.0 / 298.257222101};
double constexpr kScale{0.9993};
double constexpr kFalseEasting{500000.0};
double constexpr kFalseNorthing{-5300000.0};
double constexpr kCentralMeridian{19.0};
glm::dvec2 const kPolandLow{140000.0, 120000.0};
glm::dvec2 const kPolandHigh{890000.0, 800000.0};
std::string const kMapService{"https://mapy.geoportal.gov.pl/wss/ext/OSM/BaseMap/service"};
// the orthophoto of GUGiK, the service the photos under the scenery in the editor come from
std::string const kPhotoService{"https://mapy.geoportal.gov.pl/wss/service/PZGIK/ORTO/WMS/StandardResolution"};
// the layer of editor/foreign_sources.txt drawn instead, when the file has it: OpenStreetMap of the whole world, so the
// neighbours (and Finland) are on the map too. without it the map of geoportal.gov.pl
std::string const kForeignLayer{"osm"};

bool foreign_map()
{
	auto const layers{editor_foreign::layers()};
	return std::ranges::any_of(layers, [](editor_foreign::layer_info const &Layer) { return Layer.name == kForeignLayer; });
}

double seconds()
{
	return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

// the words of a place typed in, the letters and the signs around the numbers out, as of "52.2297° N, 21.0122° E" or
// "X: 456787 Y: 579897"
std::vector<std::string> placeWords(std::string_view const Text)
{
	std::string text;
	for (unsigned char const letter : Text)
		text += std::isdigit(letter) || letter == '.' || letter == ',' || letter == '-' ? static_cast<char>(letter) : ' ';
	std::vector<std::string> words;
	for (std::size_t at{0}; at < text.size();)
	{
		auto const begin{text.find_first_not_of(" ,", at)};
		if (begin == std::string::npos)
			break;
		auto end{text.find(' ', begin)};
		if (end == std::string::npos)
			end = text.size();
		auto word{text.substr(begin, end - begin)};
		while (false == word.empty() && word.back() == ',')
			word.pop_back();
		words.push_back(word);
		at = end;
	}
	return words;
}

// one word: the comma parts the numbers, or the numbers and their decimals
std::vector<std::string> numbersOf(std::string_view const Word)
{
	std::vector<std::string> parts;
	for (std::size_t at{0};;)
	{
		auto const comma{Word.find(',', at)};
		parts.emplace_back(Word.substr(at, comma == std::string::npos ? std::string::npos : comma - at));
		if (comma == std::string::npos)
			break;
		at = comma + 1;
	}
	if (parts.size() == 2)
		return parts;
	if (parts.size() == 4)
		return {parts[0] + "." + parts[1], parts[2] + "." + parts[3]};
	return {};
}

// the two numbers of a place; false when they aren't there
bool placeNumbers(std::string_view const Text, std::array<double, 2> &Values)
{
	auto const words{placeWords(Text)};
	std::vector<std::string> numbers;
	if (words.size() == 1)
		numbers = numbersOf(words[0]);
	else if (words.size() == 2)
		for (auto word : words)
		{
			std::ranges::replace(word, ',', '.');
			numbers.push_back(word);
		}
	if (numbers.size() != 2)
		return false;
	for (int i = 0; i < 2; ++i)
	{
		char *end{nullptr};
		Values[i] = std::strtod(numbers[i].c_str(), &end);
		if (end == numbers[i].c_str() || *end != '\0')
			return false;
	}
	return true;
}

void drawMark(ImDrawList &Drawlist, ImVec2 const &At)
{
	auto const colour{IM_COL32(220, 30, 30, 255)};
	Drawlist.AddCircle(At, 10.f, colour, 24, 2.5f);
	Drawlist.AddLine(ImVec2(At.x - 16.f, At.y), ImVec2(At.x + 16.f, At.y), colour, 2.f);
	Drawlist.AddLine(ImVec2(At.x, At.y - 16.f), ImVec2(At.x, At.y + 16.f), colour, 2.f);
}

void drawInfo(ImDrawList &Drawlist, ImVec2 const &Origin, std::string const &Info)
{
	auto const size{ImGui::CalcTextSize(Info.c_str())};
	Drawlist.AddRectFilled(ImVec2(Origin.x + 4.f, Origin.y + 4.f), ImVec2(Origin.x + 12.f + size.x, Origin.y + 8.f + size.y), IM_COL32(0, 0, 0, 170), 4.f);
	Drawlist.AddText(ImVec2(Origin.x + 8.f, Origin.y + 6.f), IM_COL32(255, 255, 255, 240), Info.c_str());
}

void drawHint(ImDrawList &Drawlist, ImVec2 const &Origin, glm::vec2 const &Size, std::string const &Hint)
{
	auto const size{ImGui::CalcTextSize(Hint.c_str())};
	ImVec2 const at{std::round(Origin.x + (Size.x - size.x) * 0.5f), Origin.y + Size.y - size.y - 12.f};
	Drawlist.AddRectFilled(ImVec2(at.x - 8.f, at.y - 4.f), ImVec2(at.x + size.x + 8.f, at.y + size.y + 4.f), IM_COL32(0, 0, 0, 190), 4.f);
	Drawlist.AddText(at, IM_COL32(255, 255, 255, 250), Hint.c_str());
}

// a text on a plate, its right edge and its top at the point
void drawNote(ImDrawList &Drawlist, ImVec2 const &At, char const *Text)
{
	auto const size{ImGui::CalcTextSize(Text)};
	auto const left{At.x - size.x};
	Drawlist.AddRectFilled(ImVec2(left - 4.f, At.y - 2.f), ImVec2(At.x + 4.f, At.y + size.y + 2.f), IM_COL32(0, 0, 0, 170), 4.f);
	Drawlist.AddText(ImVec2(left, At.y), IM_COL32(255, 255, 255, 240), Text);
}

// the switch of the map and the photos in the top right corner of the map, a part for each, and the one of the tracks beside it
struct LayerSwitch
{
	static constexpr float pad{4.f};
	static constexpr int tracks{0};
	static constexpr int map{1};
	static constexpr int photos{2};
	std::array<char const *, 3> labels{STR_C("Tracks"), STR_C("Map"), STR_C("Photos")};
	std::array<ImVec2, 3> low{};
	std::array<ImVec2, 3> high{};

	LayerSwitch(ImVec2 const &Origin, glm::vec2 const &Size)
	{
		auto right{Origin.x + Size.x - 6.f};
		for (int i = photos; i >= tracks; --i)
		{
			auto const text{ImGui::CalcTextSize(labels[i])};
			high[i] = ImVec2(right, Origin.y + 6.f + text.y + 2.f * pad);
			low[i] = ImVec2(right - text.x - 4.f * pad, Origin.y + 6.f);
			right = low[i].x - (i == map ? 8.f : 2.f);
		}
	}
	bool over(int const Part, glm::vec2 const &Mouse) const { return Mouse.x >= low[Part].x && Mouse.x < high[Part].x && Mouse.y >= low[Part].y && Mouse.y < high[Part].y; }
	bool over(glm::vec2 const &Mouse) const { return over(tracks, Mouse) || over(map, Mouse) || over(photos, Mouse); }
	// in the colours of the interface, the layers shown lit as a button pressed
	void draw(ImDrawList &Drawlist, glm::vec2 const &Mouse, bool const Hovered, std::array<bool, 3> const &Lit) const
	{
		for (int i = tracks; i <= photos; ++i)
		{
			auto colour{ImGuiCol_PopupBg};
			if (Lit[i])
				colour = ImGuiCol_ButtonActive;
			else if (Hovered && over(i, Mouse))
				colour = ImGuiCol_ButtonHovered;
			Drawlist.AddRectFilled(low[i], high[i], ImGui::GetColorU32(ImGuiCol_PopupBg), 4.f);
			Drawlist.AddRectFilled(low[i], high[i], ImGui::GetColorU32(colour), 4.f);
			Drawlist.AddText(ImVec2(low[i].x + 2.f * pad, low[i].y + pad), ImGui::GetColorU32(ImGuiCol_Text), labels[i]);
		}
	}
};

// the pixels of the image file, four bytes each, the north edge in the first row; false when it isn't an image
bool decode_image(std::vector<std::uint8_t> const &Data, int &Width, int &Height, std::vector<std::uint8_t> &Pixels)
{
	int width{0};
	int height{0};
	int components{0};
	// the texture loader turns the stb flip on for the whole process only once it loads its first texture: this thread
	// keeps the north edge in the first row whatever it is by then
	stbi_set_flip_vertically_on_load_thread(0);
	auto *pixels{stbi_load_from_memory(Data.data(), static_cast<int>(Data.size()), &width, &height, &components, 4)};
	if (pixels == nullptr)
		return false;
	Width = width;
	Height = height;
	Pixels.assign(pixels, pixels + static_cast<std::size_t>(width) * height * 4);
	stbi_image_free(pixels);
	return true;
}
} // namespace

namespace editor_geo
{

glm::dvec2 to_puwg(double const Latitude, double const Longitude)
{
	auto const e2{2.0 * kFlattening - kFlattening * kFlattening};
	auto const ep2{e2 / (1.0 - e2)};
	auto const phi{glm::radians(Latitude)};
	auto const sine{std::sin(phi)};
	auto const cosine{std::cos(phi)};
	auto const n{kSemiMajor / std::sqrt(1.0 - e2 * sine * sine)};
	auto const t{std::tan(phi) * std::tan(phi)};
	auto const c{ep2 * cosine * cosine};
	auto const a{glm::radians(Longitude - kCentralMeridian) * cosine};
	auto const m{kSemiMajor * ((1.0 - e2 / 4.0 - 3.0 * e2 * e2 / 64.0 - 5.0 * e2 * e2 * e2 / 256.0) * phi - (3.0 * e2 / 8.0 + 3.0 * e2 * e2 / 32.0 + 45.0 * e2 * e2 * e2 / 1024.0) * std::sin(2.0 * phi) +
	                          (15.0 * e2 * e2 / 256.0 + 45.0 * e2 * e2 * e2 / 1024.0) * std::sin(4.0 * phi) - (35.0 * e2 * e2 * e2 / 3072.0) * std::sin(6.0 * phi))};
	auto const x{kScale * n * (a + (1.0 - t + c) * std::pow(a, 3) / 6.0 + (5.0 - 18.0 * t + t * t + 72.0 * c - 58.0 * ep2) * std::pow(a, 5) / 120.0)};
	auto const y{kScale * (m + n * std::tan(phi) * (a * a / 2.0 + (5.0 - t + 9.0 * c + 4.0 * c * c) * std::pow(a, 4) / 24.0 + (61.0 - 58.0 * t + t * t + 600.0 * c - 330.0 * ep2) * std::pow(a, 6) / 720.0))};
	return {kFalseEasting + x, y + kFalseNorthing};
}

glm::dvec2 to_degrees(glm::dvec2 const &Point)
{
	auto const e2{2.0 * kFlattening - kFlattening * kFlattening};
	auto const ep2{e2 / (1.0 - e2)};
	auto const x{Point.x - kFalseEasting};
	auto const m{(Point.y - kFalseNorthing) / kScale};
	auto const mu{m / (kSemiMajor * (1.0 - e2 / 4.0 - 3.0 * e2 * e2 / 64.0 - 5.0 * e2 * e2 * e2 / 256.0))};
	auto const e1{(1.0 - std::sqrt(1.0 - e2)) / (1.0 + std::sqrt(1.0 - e2))};
	auto const phi1{mu + (3.0 * e1 / 2.0 - 27.0 * std::pow(e1, 3) / 32.0) * std::sin(2.0 * mu) + (21.0 * e1 * e1 / 16.0 - 55.0 * std::pow(e1, 4) / 32.0) * std::sin(4.0 * mu) +
	                (151.0 * std::pow(e1, 3) / 96.0) * std::sin(6.0 * mu) + (1097.0 * std::pow(e1, 4) / 512.0) * std::sin(8.0 * mu)};
	auto const sine{std::sin(phi1)};
	auto const c1{ep2 * std::cos(phi1) * std::cos(phi1)};
	auto const t1{std::tan(phi1) * std::tan(phi1)};
	auto const n1{kSemiMajor / std::sqrt(1.0 - e2 * sine * sine)};
	auto const r1{kSemiMajor * (1.0 - e2) / std::pow(1.0 - e2 * sine * sine, 1.5)};
	auto const d{x / (n1 * kScale)};
	auto const phi{phi1 - (n1 * std::tan(phi1) / r1) * (d * d / 2.0 - (5.0 + 3.0 * t1 + 10.0 * c1 - 4.0 * c1 * c1 - 9.0 * ep2) * std::pow(d, 4) / 24.0 +
	                                                     (61.0 + 90.0 * t1 + 298.0 * c1 + 45.0 * t1 * t1 - 252.0 * ep2 - 3.0 * c1 * c1) * std::pow(d, 6) / 720.0)};
	auto const lambda{(d - (1.0 + 2.0 * t1 + c1) * std::pow(d, 3) / 6.0 + (5.0 - 2.0 * c1 + 28.0 * t1 - 3.0 * c1 * c1 + 8.0 * ep2 + 24.0 * t1 * t1) * std::pow(d, 5) / 120.0) / std::cos(phi1)};
	return {glm::degrees(phi), kCentralMeridian + glm::degrees(lambda)};
}

bool in_poland(glm::dvec2 const &Point)
{
	return Point.x >= kPolandLow.x && Point.x <= kPolandHigh.x && Point.y >= kPolandLow.y && Point.y <= kPolandHigh.y;
}

bool parse_place(std::string const &Text, glm::dvec2 &Point)
{
	std::array<double, 2> values;
	if (false == placeNumbers(Text, values))
		return false;
	// with the world map of the foreign sources the whole of Europe, Finland too; else around Poland
	auto const wide{foreign_map()};
	auto const latitude = [wide](double const Value) { return wide ? Value >= 34.0 && Value <= 72.0 : Value >= 48.0 && Value <= 56.0; };
	if (auto const longitude = [wide](double const Value) { return wide ? Value >= -25.0 && Value <= 45.0 : Value >= 13.0 && Value <= 25.0; }; latitude(values[0]) && longitude(values[1]))
		Point = to_puwg(values[0], values[1]);
	else if (longitude(values[0]) && latitude(values[1]))
		Point = to_puwg(values[1], values[0]);
	else if (values[0] > 1000.0 && values[1] > 1000.0)
		Point = {values[1], values[0]};
	else
		return false;
	return wide || in_poland(Point);
}

} // namespace editor_geo

editor_map::~editor_map()
{
	// the download running is broken off rather than waited for to its end or its timeout
	m_closing = true;
	if (m_request.valid())
		m_request.wait();
	if (m_tracks.request.valid())
		m_tracks.request.wait();
	release();
	releaseTracks();
}

void editor_map::release()
{
	if (m_texture != 0 && GfxRenderer && GfxRenderer->GetImguiRenderer() != nullptr)
		GfxRenderer->GetImguiRenderer()->Release_Image(m_texture);
	m_texture = 0;
}

void editor_map::photos(bool const Photos)
{
	if (Photos == m_photos)
		return;
	m_photos = Photos;
	m_dirty = true;
}

void editor_map::tracks(bool const Tracks)
{
	m_tracks.shown = Tracks;
	if (false == Tracks)
		m_tracks.givenUp = true;
	else if (false == m_tracks.error.empty())
		m_tracks.dirty = true; // switched on again, they're tried again
}

void editor_map::pick(glm::dvec2 const &Point)
{
	m_point = Point;
	m_picked = true;
}

void editor_map::show(glm::dvec2 const &Point, double const Scale)
{
	m_fitted = true;
	m_centre = Point;
	m_scale = std::min(m_scale, Scale);
	m_dirty = true;
}

void editor_map::fit(glm::dvec2 const &Low, glm::dvec2 const &High)
{
	// before the first render the map's size isn't known: about the size of the map of the wizard
	glm::dvec2 const size{m_size.x > 0.f ? m_size.x : 600.0, m_size.y > 0.f ? m_size.y : 500.0};
	m_fitted = true;
	m_centre = (Low + High) * 0.5;
	m_scale = std::clamp(std::max((High.x - Low.x) / size.x, (High.y - Low.y) / size.y) * 1.4, 0.25, 2000.0);
	m_dirty = true;
}

glm::dvec2 editor_map::worldAt(glm::vec2 const &Screen, glm::vec2 const &Middle) const
{
	return glm::dvec2{m_centre.x + (Screen.x - Middle.x) * m_scale, m_centre.y - (Screen.y - Middle.y) * m_scale};
}

ImVec2 editor_map::screenAt(glm::dvec2 const &World, glm::vec2 const &Middle) const
{
	return ImVec2(Middle.x + static_cast<float>((World.x - m_centre.x) / m_scale), Middle.y - static_cast<float>((World.y - m_centre.y) / m_scale));
}

std::optional<std::size_t> editor_map::cornerAt(MapView const &View) const
{
	std::optional<std::size_t> found;
	if (false == m_corners || m_outline_closed)
		return found;
	auto best{10.f}; // pixels
	for (std::size_t i = 0; i < m_outline.size(); ++i)
	{
		auto const at{screenAt(m_outline[i], View.middle)};
		if (auto const away{glm::length(glm::vec2{at.x, at.y} - View.mouse)}; away < best)
		{
			best = away;
			found = i;
		}
	}
	return found;
}

// the wheel zooms the map about the cursor, a drag moves it, or the corner of the outline it began at
void editor_map::navigate(MapView const &View, bool const Active)
{
	auto const &io{ImGui::GetIO()};
	auto const &mouse{View.mouse};
	auto const &middle{View.middle};
	if (View.hovered && io.MouseWheel != 0.f)
	{
		auto const under{worldAt(mouse, middle)};
		m_scale = std::clamp(m_scale * std::pow(0.8, static_cast<double>(io.MouseWheel)), 0.25, 2000.0);
		m_centre = {under.x - (mouse.x - middle.x) * m_scale, under.y + (mouse.y - middle.y) * m_scale};
		m_dirty = true;
		m_changed = seconds();
	}
	if (ImGui::IsItemActivated())
	{
		m_pressed = mouse;
		m_dragging = false;
		m_shift = false;
		m_grabbed = cornerAt(View);
	}
	if (Active)
	{
		// held at any time of the click: it may be let go a moment before the button
		m_shift = m_shift || io.KeyShift;
		if (glm::length(mouse - m_pressed) > 4.f)
			m_dragging = true;
		if (m_dragging && m_grabbed.has_value() && *m_grabbed < m_outline.size())
		{
			m_corner_change = corner_change{*m_grabbed, worldAt(mouse, middle), false};
			m_outline[*m_grabbed] = m_corner_change->to;
		}
		else if (m_dragging && (io.MouseDelta.x != 0.f || io.MouseDelta.y != 0.f))
		{
			m_centre.x -= io.MouseDelta.x * m_scale;
			m_centre.y += io.MouseDelta.y * m_scale;
			m_dirty = true;
			m_changed = seconds();
		}
	}
}

void editor_map::drawOutline(ImDrawList &Drawlist, MapView const &View) const
{
	std::vector<ImVec2> points;
	points.reserve(m_outline.size());
	for (auto const &point : m_outline)
		points.push_back(screenAt(point, View.middle));
	auto const edge{IM_COL32(0, 120, 215, 255)};
	auto const closed{m_outline_closed && points.size() >= 3};
	// with corners which can be moved the area is seen whole as it's drawn
	auto const whole{closed || (m_corners && points.size() >= 3)};
	if (whole)
		Drawlist.AddConcavePolyFilled(points.data(), static_cast<int>(points.size()), IM_COL32(0, 120, 215, 50));
	Drawlist.AddPolyline(points.data(), static_cast<int>(points.size()), edge, whole ? ImDrawFlags_Closed : ImDrawFlags_None, 2.5f);
	if (false == m_outline_closed)
	{
		for (auto const &point : points)
			Drawlist.AddCircleFilled(point, 4.5f, edge);
		// the edge on to the cursor, where the next point goes
		if (View.hovered && false == m_dragging)
			Drawlist.AddLine(points.back(), ImVec2(View.mouse.x, View.mouse.y), IM_COL32(0, 120, 215, 140), 1.5f);
	}
}

// the place under the cursor, and the state of the download
std::string editor_map::statusLine(MapView const &View) const
{
	std::string info;
	if (View.hovered)
	{
		auto const world{worldAt(View.mouse, View.middle)};
		auto const degrees{editor_geo::to_degrees(world)};
		info = format(STR_C("E %.3f km, N %.3f km  (%.5f N, %.5f E)"), world.x / 1000.0, world.y / 1000.0, degrees.x, degrees.y);
	}
	if (m_request.valid())
		info += (info.empty() ? "" : "   ") + std::string{STR_C("loading the map...")};
	else if (false == m_error.empty())
		info += (info.empty() ? "" : "   ") + m_error;
	else if (m_tracks.shown && m_tracks.request.valid())
		info += (info.empty() ? "" : "   ") + std::string{STR_C("loading the tracks...")};
	else if (m_tracks.shown && false == m_tracks.error.empty())
		info += (info.empty() ? "" : "   ") + m_tracks.error;
	return info;
}

bool editor_map::render(glm::vec2 const &Size)
{
	upload();
	uploadTracks();
	m_size = Size;
	m_corner_change.reset();
	auto const origin{ImGui::GetCursorScreenPos()};
	if (false == m_fitted)
	{
		m_fitted = true;
		m_centre = (kPolandLow + kPolandHigh) * 0.5;
		m_scale = std::max((kPolandHigh.x - kPolandLow.x) / Size.x, (kPolandHigh.y - kPolandLow.y) / Size.y);
	}
	ImGui::InvisibleButton("##map", ImVec2(Size.x, Size.y));
	auto const active{ImGui::IsItemActive()};
	auto const &io{ImGui::GetIO()};
	MapView const seen{{io.MousePos.x, io.MousePos.y}, {origin.x + Size.x * 0.5f, origin.y + Size.y * 0.5f}, ImGui::IsItemHovered()};
	navigate(seen, active);
	auto const released{ImGui::IsItemDeactivated() && false == m_dragging};
	if (released && m_grabbed.has_value() && (m_shift || io.KeyShift))
		m_corner_change = corner_change{*m_grabbed, {}, true};
	// a click on the switch of the layers isn't a click on the map
	LayerSwitch const layers{origin, Size};
	auto clicked{released && false == m_grabbed.has_value()};
	if (clicked && layers.over(seen.mouse))
	{
		if (layers.over(LayerSwitch::tracks, seen.mouse))
			tracks(false == m_tracks.shown);
		else
			photos(layers.over(LayerSwitch::photos, seen.mouse));
		clicked = false;
	}
	if (clicked)
	{
		m_clicked = worldAt(seen.mouse, seen.middle);
		if (m_picking)
			pick(m_clicked);
	}

	if (m_dirty && seconds() - m_changed > 0.25 && false == m_request.valid())
		request(Size);
	if (m_tracks.shown && m_tracks.dirty && false == m_dirty && false == m_tracks.request.valid())
		requestTracks(Size);

	auto *drawlist{ImGui::GetWindowDrawList()};
	drawlist->PushClipRect(origin, ImVec2(origin.x + Size.x, origin.y + Size.y), true);
	drawlist->AddRectFilled(origin, ImVec2(origin.x + Size.x, origin.y + Size.y), IM_COL32(200, 214, 222, 255));
	if (m_texture != 0)
		drawlist->AddImage(static_cast<ImTextureID>(m_texture), screenAt({m_image_low.x, m_image_high.y}, seen.middle), screenAt({m_image_high.x, m_image_low.y}, seen.middle), ImVec2(0, 0), ImVec2(1, 1));
	drawTracks(*drawlist, seen);
	if (false == m_outline.empty())
		drawOutline(*drawlist, seen);
	if (m_picked)
		drawMark(*drawlist, screenAt(m_point, seen.middle));
	// the switch, the layer shown lit; the photos asked for but the map zoomed out too far for them told under it
	layers.draw(*drawlist, seen.mouse, seen.hovered, {m_tracks.shown, false == m_photos, m_photos});
	if (seen.hovered && layers.over(LayerSwitch::tracks, seen.mouse))
		ImGui::SetTooltip("%s", STR_C("The tracks of the railway drawn in black over the map and the photos, from the topographic database BDOT10k of GUGiK"));
	else if (seen.hovered && layers.over(seen.mouse))
		ImGui::SetTooltip("%s", STR_C("The aerial photos of geoportal.gov.pl, the same as under the scenery in the editor, once the map is zoomed in"));
	if (m_photos && m_scale > photo_scale)
		drawNote(*drawlist, ImVec2(layers.high[LayerSwitch::photos].x - 4.f, layers.high[LayerSwitch::photos].y + 4.f), STR_C("Zoom in for the photos"));
	else if (m_tracks.shown && m_tracks.tooFar)
		drawNote(*drawlist, ImVec2(layers.high[LayerSwitch::photos].x - 4.f, layers.high[LayerSwitch::photos].y + 4.f), STR_C("Zoom in for the tracks"));
	// the photos shown: whose they are, in the corner under them, as the base map has it in its picture
	if (photos_shown())
		drawNote(*drawlist, ImVec2(origin.x + Size.x - 8.f, origin.y + Size.y - ImGui::GetTextLineHeight() - 6.f), STR_C("Imagery: GUGiK, geoportal.gov.pl"));
	if (auto const line{statusLine(seen)}; false == line.empty())
		drawInfo(*drawlist, origin, line);
	if (false == m_hint.empty())
		drawHint(*drawlist, origin, Size, m_hint);
	drawlist->PopClipRect();
	return clicked;
}

void editor_map::request(glm::vec2 const &Size)
{
	m_dirty = false;
	// the tracks of the place before aren't wanted any more; between the map and the photos of one place they stay
	if (glm::dvec3 const place{m_centre, m_scale}; place != m_tracks.place)
	{
		m_tracks.place = place;
		m_tracks.dirty = true;
		m_tracks.givenUp = true;
	}
	auto width{std::clamp(static_cast<int>(Size.x), 64, 2048)};
	auto height{std::clamp(static_cast<int>(Size.y), 64, 2048)};
	// zoomed in the photos, as the orthophoto of the editor gives them, where there are any; further out the map, the photos of a whole
	// region aren't read
	auto const photo{m_photos && m_scale <= photo_scale && editor_geo::in_poland(m_centre)};
	auto const foreign{false == photo && foreign_map()};
	// the layers of the foreign sources come as squares: one covering the whole map
	if (foreign)
	{
		height = std::max(width, height);
		width = height;
	}
	glm::dvec2 const half{width * 0.5 * m_scale, height * 0.5 * m_scale};
	auto const low{m_centre - half};
	auto const high{m_centre + half};
	if (foreign)
	{
		start(std::packaged_task<image()>{[low, high, width]() {
			image result;
			result.low = low;
			result.high = high;
			editor_http::client client;
			editor_foreign::area const area{low.x, low.y, high.x, high.y};
			if (auto const cache{std::filesystem::path{editor_orthophoto::cache_directory()} / "foreign"}; false == editor_foreign::layer(client, kForeignLayer, {area, width, result.pixels}, cache, result.error, []() { return false; }, true))
			{
				result.pixels.clear();
				if (result.error.empty())
					result.error = STR("The map service sent no image");
				return result;
			}
			result.width = width;
			result.height = width;
			result.error.clear();
			return result;
		}});
		return;
	}
	auto const bbox{std::format("{:.1f},{:.1f},{:.1f},{:.1f}", low.x, low.y, high.x, high.y)};
	auto const url{std::format("{}?SERVICE=WMS&VERSION=1.1.1&REQUEST=GetMap&LAYERS={}&STYLES=&SRS=EPSG:2180&BBOX={}&WIDTH={}&HEIGHT={}&FORMAT=image/{}", photo ? kPhotoService : kMapService, photo ? "Raster" : "osm", bbox, width, height, photo ? "jpeg" : "png")};
	start(std::packaged_task<image()>{[url, low, high, photo, closing = &m_closing, client = &m_client]() {
		image result;
		result.low = low;
		result.high = high;
		result.photo = photo;
		std::vector<std::uint8_t> data;
		if (*client == nullptr)
			*client = std::make_unique<editor_http::client>();
		if (false == (*client)->get(url, data, result.error, [closing]() { return closing->load(); }))
			return result;
		if (false == decode_image(data, result.width, result.height, result.pixels))
			result.error = STR("The map service sent no image");
		return result;
	}});
}

void editor_map::start(std::packaged_task<image()> Task)
{
	m_request = Task.get_future();
	// the worker of the request before is done with it: a request starts only once the one before was taken
	m_worker = std::jthread{std::move(Task)};
}

void editor_map::upload()
{
	if (false == m_request.valid() || m_request.wait_for(std::chrono::seconds(0)) != std::future_status::ready)
		return;
	auto result{m_request.get()};
	if (false == result.error.empty() || result.pixels.empty())
	{
		m_error = result.error.empty() ? std::string{STR("The map service sent no image")} : STR("No map: ") + result.error;
		return;
	}
	m_error.clear();
	release();
	// the colours of the map and the photos are srgb, as in any picture: taken as plain values they would be encoded again on the way to
	// the screen and come out pale
	auto *renderer{GfxRenderer ? GfxRenderer->GetImguiRenderer() : nullptr};
	m_texture = renderer != nullptr ? renderer->Create_Image(result.pixels.data(), result.width, result.height) : 0;
	m_image_low = result.low;
	m_image_high = result.high;
	m_image_photo = result.photo;
}

void editor_map::requestTracks(glm::vec2 const &Size)
{
	m_tracks.dirty = false;
	m_tracks.error.clear();
	map_tracks::Size const map{std::clamp(static_cast<int>(Size.x), 64, 2048), std::clamp(static_cast<int>(Size.y), 64, 2048)};
	auto const picture{map_tracks::Asked(map, m_scale)};
	m_tracks.tooFar = false == picture.has_value();
	if (m_tracks.tooFar || false == editor_geo::in_poland(m_centre))
	{
		releaseTracks();
		return;
	}
	glm::dvec2 const half{map.width * 0.5 * m_scale, map.height * 0.5 * m_scale};
	auto const low{m_centre - half};
	auto const high{m_centre + half};
	m_tracks.givenUp = false;
	std::packaged_task<image()> task{[low, high, map, asked = *picture, scale = m_scale, closing = &m_closing, layer = &m_tracks]() {
		image result;
		result.low = low;
		result.high = high;
		if (layer->client == nullptr)
			layer->client = std::make_unique<editor_http::client>(editor_http::geoportal_answer);
		std::vector<std::uint8_t> data;
		if (false == layer->client->get(map_tracks::Url(low, high, asked), data, result.error, [closing, layer]() { return closing->load() || layer->givenUp.load(); }))
			return result;
		map_tracks::Size got;
		std::vector<std::uint8_t> pixels;
		if (false == decode_image(data, got.width, got.height, pixels))
		{
			result.error = STR("The map service sent no image");
			return result;
		}
		result.width = map.width;
		result.height = map.height;
		result.pixels = map_tracks::Drawn(pixels, got, map, scale);
		return result;
	}};
	m_tracks.request = task.get_future();
	// the worker of the request before is done with it, as with the map
	m_tracks.worker = std::jthread{std::move(task)};
}

void editor_map::uploadTracks()
{
	if (false == m_tracks.request.valid() || m_tracks.request.wait_for(std::chrono::seconds(0)) != std::future_status::ready)
		return;
	auto const result{m_tracks.request.get()};
	if (m_tracks.givenUp)
	{
		// the map moved on meanwhile, or the tracks were switched off: asked for again when they're shown
		m_tracks.dirty = true;
		return;
	}
	if (false == result.error.empty() || result.pixels.empty())
	{
		// the tracks there were, if any, are of another place
		releaseTracks();
		m_tracks.error = STR("No tracks: ") + (result.error.empty() ? std::string{STR("The map service sent no image")} : result.error);
		return;
	}
	releaseTracks();
	auto *renderer{GfxRenderer ? GfxRenderer->GetImguiRenderer() : nullptr};
	m_tracks.texture = renderer != nullptr ? renderer->Create_Image(result.pixels.data(), result.width, result.height) : 0;
	m_tracks.low = result.low;
	m_tracks.high = result.high;
}

void editor_map::releaseTracks()
{
	if (m_tracks.texture != 0 && GfxRenderer && GfxRenderer->GetImguiRenderer() != nullptr)
		GfxRenderer->GetImguiRenderer()->Release_Image(m_tracks.texture);
	m_tracks.texture = 0;
}

void editor_map::drawTracks(ImDrawList &Drawlist, MapView const &View) const
{
	if (false == m_tracks.shown || m_tracks.texture == 0)
		return;
	Drawlist.AddImage(static_cast<ImTextureID>(m_tracks.texture), screenAt({m_tracks.low.x, m_tracks.high.y}, View.middle), screenAt({m_tracks.high.x, m_tracks.low.y}, View.middle), ImVec2(0, 0), ImVec2(1, 1));
	// whose they are, in the corner opposite to the one the map and the photos have theirs in
	auto const *const credit{STR_C("Tracks: GUGiK, BDOT10k")};
	drawNote(Drawlist, ImVec2(View.middle.x - m_size.x * 0.5f + 8.f + ImGui::CalcTextSize(credit).x, View.middle.y + m_size.y * 0.5f - ImGui::GetTextLineHeight() - 6.f), credit);
}

std::string editor_map::credit()
{
	// the credit of the foreign layer, when the map is drawn from it
	for (auto const &layer : editor_foreign::layers())
		if (layer.name == kForeignLayer)
			return layer.credit.empty() ? layer.title : layer.credit;
	return {};
}
