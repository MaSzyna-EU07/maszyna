/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/editorSheets.hpp"
#include "editor/editorGeometry.hpp"
#include "editor/editorHttp.hpp"
#include "editor/editorKruger.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <charconv>
#include <cmath>
#include <cstdio>
#include <format>
#include <map>
#include <set>
#include <tuple>

namespace
{

// one index for the sheets in each system of heights
std::array<char const *, 2> constexpr services{"https://mapy.geoportal.gov.pl/wss/service/PZGIK/NumerycznyModelTerenuEVRF2007/WFS/Skorowidze",
                                               "https://mapy.geoportal.gov.pl/wss/service/PZGIK/NumerycznyModelTerenuKRON86/WFS/Skorowidze"};
int constexpr most_sheets{3000}; // of a year, asked for at once
int constexpr readers{4}; // requests at a time
double constexpr character_count{7.0}; // of a height in the files, the space after it too
double constexpr largest_file{60.0e6}; // bytes: the http client takes no larger ones

double number(std::string_view const Text)
{
	double value{0.0};
	std::from_chars(Text.data(), Text.data() + Text.size(), value);
	return value;
}

// the word At stands on, in lower case; goes to the end of it
std::string word(char const *&At, char const *const End)
{
	std::string result;
	for (; At < End && static_cast<unsigned char>(*At) > ' '; ++At)
		result += static_cast<char>(std::tolower(static_cast<unsigned char>(*At)));
	return result;
}

// the text of the first element of the name, whatever its attributes
std::string_view element(std::string_view const Xml, std::string_view const Name)
{
	auto const open{Xml.find("<" + std::string{Name})};
	if (open == std::string_view::npos)
		return {};
	auto const from{Xml.find('>', open)};
	if (from == std::string_view::npos)
		return {};
	auto const to{Xml.find('<', from)};
	return to == std::string_view::npos ? std::string_view{} : Xml.substr(from + 1, to - from - 1);
}

std::vector<double> numbers(std::string_view const Text)
{
	std::vector<double> result;
	auto const *at{Text.data()};
	auto const *end{at + Text.size()};
	while (at < end)
	{
		double value{0.0};
		auto const [next, fault]{std::from_chars(at, end, value)};
		if (fault == std::errc{})
		{
			result.push_back(value);
			at = next;
		}
		else
			++at;
	}
	return result;
}

struct projection
{
	double meridian;
	double scale;
	double false_east;
	double false_north;
};
projection constexpr puwg_1992{19.0 * editor_kruger::degree, 0.9993, 500000.0, -5300000.0};

projection puwg_2000(int const Zone)
{
	return {Zone * 3.0 * editor_kruger::degree, 0.999923, Zone * 1.0e6 + 500000.0, 0.0};
}

bool parse_sheet(std::string_view const Member, editor_sheets::sheet &Out)
{
	if (element(Member, "gugik:format") != "ARC/INFO ASCII GRID")
		return false;
	Out.name = element(Member, "gugik:godlo");
	Out.url = element(Member, "gugik:url_do_pobrania");
	Out.year = static_cast<int>(number(element(Member, "gugik:akt_rok")));
	Out.cell = number(element(Member, "gugik:char_przestrz"));
	Out.error = number(element(Member, "gugik:blad_sr_wys"));
	Out.laser = element(Member, "gugik:zrodlo_danych").starts_with("Skaning");
	Out.evrf = element(Member, "gugik:uklad_h").find("EVRF") != std::string_view::npos;
	auto const system{element(Member, "gugik:uklad_xy")};
	if (auto const zone{system.find(":S")}; zone != std::string_view::npos)
		Out.zone = static_cast<int>(number(system.substr(zone + 2)));
	else if (system != "PL-1992")
		return false;
	// northing first, as EPSG:2180 has its axes
	auto const points{numbers(element(Member, "gml:posList"))};
	for (std::size_t i = 0; i + 1 < points.size(); i += 2)
		Out.outline.emplace_back(points[i + 1], points[i]);
	if (geometry::polygon_area(Out.outline) / std::max(0.01, Out.cell * Out.cell) * character_count > largest_file)
		return false;
	auto const known_zone{Out.zone == 0 || (Out.zone >= 5 && Out.zone <= 8)};
	return known_zone && Out.year > 0 && Out.cell > 0.0 && Out.cell <= editor_sheets::coarsest && Out.outline.size() >= 3 && Out.url.starts_with("https://opendata.geoportal.gov.pl/") && Out.url.ends_with(".asc");
}

} // namespace

std::string editor_sheets::sheet::file() const
{
	return url.substr(url.rfind('/') + 1);
}

bool editor_sheets::sheet::touches(glm::dvec2 const &Low, glm::dvec2 const &High) const
{
	auto low{outline.front()};
	auto high{low};
	for (auto const &point : outline)
	{
		low = glm::min(low, point);
		high = glm::max(high, point);
	}
	return low.x < High.x && high.x > Low.x && low.y < High.y && high.y > Low.y;
}

std::string editor_sheets::survey::name() const
{
	return std::format("{}_{:.2f}_{}", year, cell, laser ? "laser" : "photo");
}

double editor_sheets::survey::megabytes() const
{
	double pixels{0.0};
	for (auto const &item : sheets)
		pixels += geometry::polygon_area(item.outline) / (item.cell * item.cell);
	return pixels * character_count / 1.0e6;
}

bool editor_sheets::grid::at(double const East, double const North, float &Height) const
{
	// up to a pixel past its last row or column too: the next sheet begins there, and neither has the points between them
	auto column{(East - west) / cell};
	auto row{(north - North) / cell};
	if (column <= -1.0 || row <= -1.0 || column >= width || row >= height)
		return false;
	column = std::clamp(column, 0.0, width - 1.0);
	row = std::clamp(row, 0.0, height - 1.0);
	auto const c{std::min(static_cast<int>(column), width - 2)};
	auto const r{std::min(static_cast<int>(row), height - 2)};
	auto const *line{heights.data() + static_cast<std::size_t>(r) * width + c};
	std::array const corners{line[0], line[1], line[width], line[width + 1]};
	if (std::ranges::any_of(corners, [](float const Value) { return Value <= missing; }))
	{
		// at the slanting edge of a sheet: the nearest pixel, if it has a height
		Height = corners[(row - r > 0.5 ? 2 : 0) + (column - c > 0.5 ? 1 : 0)];
		return Height > missing;
	}
	auto const fc{static_cast<float>(column - c)};
	auto const fr{static_cast<float>(row - r)};
	Height = std::lerp(std::lerp(corners[0], corners[1], fc), std::lerp(corners[2], corners[3], fc), fr);
	return true;
}

std::vector<editor_sheets::sheet> editor_sheets::parse_index(std::string_view const Xml)
{
	std::vector<sheet> result;
	std::string_view constexpr member{"<wfs:member>"};
	for (auto at{Xml.find(member)}; at != std::string_view::npos;)
	{
		auto const next{Xml.find(member, at + member.size())};
		if (sheet item; parse_sheet(Xml.substr(at, next == std::string_view::npos ? next : next - at), item))
			result.push_back(std::move(item));
		at = next;
	}
	return result;
}

std::vector<std::string> editor_sheets::parse_layers(std::string_view const Xml)
{
	std::string_view constexpr prefix{"gugik:SkorowidzNMT"};
	std::set<std::string, std::less<>> found;
	for (auto at{Xml.find(prefix)}; at != std::string_view::npos; at = Xml.find(prefix, at + prefix.size()))
	{
		auto const year{Xml.substr(at + prefix.size(), 4)};
		if (year.size() == 4 && std::ranges::all_of(year, [](char const Digit) { return Digit >= '0' && Digit <= '9'; }))
			found.emplace(Xml.substr(at, prefix.size() + 4));
	}
	return {found.begin(), found.end()};
}

std::vector<editor_sheets::survey> editor_sheets::group(std::vector<sheet> const &Sheets, std::vector<glm::dvec2> const &Area)
{
	std::map<std::tuple<int, double, bool>, survey> found;
	// how much of the area they cover, by points of it
	glm::dvec2 low{Area.front()};
	glm::dvec2 high{low};
	for (auto const &point : Area)
	{
		low = glm::min(low, point);
		high = glm::max(high, point);
	}
	std::vector<glm::dvec2> points;
	int constexpr steps{40};
	for (int y = 0; y < steps; ++y)
		for (int x = 0; x < steps; ++x)
			if (auto const point{low + (high - low) * glm::dvec2{(x + 0.5) / steps, (y + 0.5) / steps}}; geometry::point_in_polygon(Area, point))
				points.push_back(point);
	// only the sheets the squares of the area need: the index gives those of the box around it, which for a line are many more. A
	// square has a pixel of its neighbours around it
	auto const squares{geometry::squares_in(Area, square_side)};
	std::set<std::pair<int, int>> wider;
	for (auto const &[east, north] : squares)
		for (int i = 0; i < 9; ++i)
			wider.emplace(east + i % 3 - 1, north + i / 3 - 1);
	auto const reaches = [](sheet const &Sheet) {
		return [&Sheet](std::pair<int, int> const &Square) {
			glm::dvec2 const corner{Square.first * square_side, Square.second * square_side};
			return Sheet.touches(corner - glm::dvec2{1.0}, corner + glm::dvec2{square_side + 1.0});
		};
	};
	for (auto const &item : Sheets)
	{
		if (std::ranges::none_of(wider, reaches(item)))
			continue;
		auto &into{found[{item.year, item.cell, item.laser}]};
		if (std::ranges::none_of(squares, reaches(item)))
		{
			into.beside.push_back(item);
			continue;
		}
		into.year = item.year;
		into.cell = item.cell;
		into.laser = item.laser;
		into.error = std::max(into.error, item.error);
		into.sheets.push_back(item);
	}
	std::vector<survey> result;
	for (auto &[key, item] : found)
	{
		auto const inside{std::ranges::count_if(points, [&item](glm::dvec2 const &Point) {
			return std::ranges::any_of(item.sheets, [&Point](sheet const &Sheet) { return geometry::point_in_polygon(Sheet.outline, Point); });
		})};
		item.covered = points.empty() ? 0.0 : static_cast<double>(inside) / static_cast<double>(points.size());
		// sheets which only touch the box around the area aren't of any use
		if (inside == 0)
			continue;
		item.squares.assign(wider.begin(), wider.end());
		result.push_back(std::move(item));
	}
	std::ranges::sort(result, [](survey const &A, survey const &B) { return std::tuple{-A.year, A.error, A.cell} < std::tuple{-B.year, B.error, B.cell}; });
	return result;
}

bool editor_sheets::read(std::string_view const Text, grid &Out)
{
	auto const *at{Text.data()};
	auto const *end{at + Text.size()};
	auto const skip = [&at, end]() {
		while (at < end && static_cast<unsigned char>(*at) <= ' ')
			++at;
	};
	std::map<std::string, double, std::less<>> header;
	skip();
	while (at < end && std::isalpha(static_cast<unsigned char>(*at)) != 0)
	{
		auto const key{word(at, end)};
		skip();
		double value{0.0};
		auto const [next, fault]{std::from_chars(at, end, value)};
		if (fault != std::errc{})
			return false;
		at = next;
		header[key] = value;
		skip();
	}
	auto const has = [&header](std::string_view const Key) { return header.contains(Key); };
	auto const corner{has("xllcorner") && has("yllcorner")};
	if (false == has("ncols") || false == has("nrows") || false == has("cellsize") || (false == corner && (false == has("xllcenter") || false == has("yllcenter"))))
		return false;
	Out.width = static_cast<int>(header["ncols"]);
	Out.height = static_cast<int>(header["nrows"]);
	Out.cell = header["cellsize"];
	if (Out.width < 2 || Out.height < 2 || Out.width > 20000 || Out.height > 20000 || Out.cell <= 0.0)
		return false;
	auto const half{corner ? 0.5 * Out.cell : 0.0};
	Out.west = (corner ? header["xllcorner"] : header["xllcenter"]) + half;
	Out.north = (corner ? header["yllcorner"] : header["yllcenter"]) + half + (Out.height - 1) * Out.cell;
	auto const none{has("nodata_value") ? static_cast<float>(header["nodata_value"]) : missing};
	auto const count{static_cast<std::size_t>(Out.width) * Out.height};
	Out.heights.clear();
	Out.heights.reserve(count);
	while (Out.heights.size() < count)
	{
		skip();
		float value{0.f};
		auto const [next, fault]{std::from_chars(at, end, value)};
		// cut short, or not a grid
		if (fault != std::errc{})
			return false;
		at = next;
		Out.heights.push_back(value == none ? missing : value);
	}
	return true;
}

glm::dvec2 editor_sheets::in_system(sheet const &Sheet, glm::dvec2 const &Point)
{
	if (Sheet.zone == 0)
		return Point;
	double latitude{0.0};
	double longitude{0.0};
	editor_kruger::to_geographic(puwg_1992, Point.x, Point.y, latitude, longitude);
	glm::dvec2 result{0.0};
	editor_kruger::to_grid(puwg_2000(Sheet.zone), latitude, longitude, result.x, result.y);
	return result;
}

void editor_sheets::place(sheet const &Sheet, grid &Grid)
{
	glm::dvec2 middle{0.0};
	for (auto const &point : Sheet.outline)
		middle += point / static_cast<double>(Sheet.outline.size());
	middle = in_system(Sheet, middle);
	auto const south{Grid.north - (Grid.height - 1) * Grid.cell};
	// from the lower left corner to the middle of the sheet it's under its size
	if (auto const reach{std::max(Grid.width, Grid.height) * Grid.cell}; std::abs(middle.x - Grid.west) <= reach || std::abs(middle.x - south) > reach)
		return;
	Grid.north = Grid.west + (Grid.height - 1) * Grid.cell;
	Grid.west = south;
}

editor_sheets::index::~index() = default;

std::string editor_sheets::index::error() const
{
	std::scoped_lock lock{m_mutex};
	return m_error;
}

std::vector<editor_sheets::survey> editor_sheets::index::surveys() const
{
	std::scoped_lock lock{m_mutex};
	return m_surveys;
}

void editor_sheets::index::look(std::vector<glm::dvec2> const &Area)
{
	// the reading for the area before, if any, is given up
	m_worker = {};
	{
		std::scoped_lock lock{m_mutex};
		m_surveys.clear();
		m_error.clear();
	}
	if (Area.size() < 3 || false == editor_http::available())
	{
		m_state = state::idle;
		return;
	}
	m_state = state::looking;
	m_worker = std::jthread{[this, Area](std::stop_token const &Stop) { work(Stop, Area); }};
}

void editor_sheets::index::work(std::stop_token const &Stop, std::vector<glm::dvec2> const &Area)
{
	editor_http::stop_check const stop = [&Stop]() { return Stop.stop_requested(); };
	glm::dvec2 low{Area.front()};
	glm::dvec2 high{low};
	for (auto const &point : Area)
	{
		low = glm::min(low, point);
		high = glm::max(high, point);
	}
	// the squares at its edge reach past it, those next to them further, with a pixel around
	low -= glm::dvec2{2.0 * square_side + 1.0};
	high += glm::dvec2{2.0 * square_side + 1.0};
	auto const box{std::format("&BBOX={:.0f},{:.0f},{:.0f},{:.0f},EPSG:2180&COUNT={}", low.y, low.x, high.y, high.x, most_sheets)};
	std::vector<std::string> requests;
	std::vector<sheet> sheets;
	std::string error;
	{
		editor_http::client client;
		for (auto const *service : services)
		{
			std::vector<std::uint8_t> data;
			if (false == client.get(std::string{service} + "?SERVICE=WFS&REQUEST=GetCapabilities", data, error, stop))
				break;
			for (auto const &layer : parse_layers({reinterpret_cast<char const *>(data.data()), data.size()}))
				requests.push_back(std::string{service} + "?SERVICE=WFS&VERSION=2.0.0&REQUEST=GetFeature&SRSNAME=EPSG:2180&TYPENAMES=" + layer + box);
		}
	}
	if (error.empty() && requests.empty())
		error = "no layers in the index of the sheets";
	std::atomic<std::size_t> next{0};
	std::mutex shared; // the sheets and the error
	auto const read_layers = [&stop, &next, &requests, &shared, &sheets, &error]() {
		editor_http::client client;
		for (auto i{next++}; i < requests.size() && false == stop(); i = next++)
		{
			std::vector<std::uint8_t> data;
			std::string fault;
			auto const came{client.get(requests[i], data, fault, stop) || client.get(requests[i], data, fault, stop)};
			auto const found{came ? parse_index({reinterpret_cast<char const *>(data.data()), data.size()}) : std::vector<sheet>{}};
			std::scoped_lock lock{shared};
			sheets.insert(sheets.end(), found.begin(), found.end());
			if (false == came)
				error = fault;
		}
	};
	if (error.empty())
	{
		std::vector<std::jthread> threads;
		for (int i = 0; i < readers; ++i)
			threads.emplace_back(read_layers);
	}
	if (stop())
		return;
	auto surveys{group(sheets, Area)};
	std::scoped_lock lock{m_mutex};
	m_surveys = std::move(surveys);
	m_error = error;
	// years missing would look as if there were none
	m_state = error.empty() ? state::ready : state::failed;
}
