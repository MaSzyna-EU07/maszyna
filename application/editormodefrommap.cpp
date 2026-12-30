/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/editormodefrommap.h"
#include "application/editormodeshared.h"
#include "application/editorprojection.h"
#include "editor/editorGeoLines.hpp"
#include "editor/editorGeometry.hpp"
#include "editor/editorHttp.hpp"
#include "editor/editorSettings.hpp"
#include "environment/georeference.h"
#include "utilities/functionref.h"
#include "utilities/Logs.h"
#include "utilities/translation.h"
#include "utilities/utilities.h"
#include "imgui/imgui_internal.h"

#include <algorithm>
#include <atomic>
#include <cctype>
#include <charconv>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <format>
#include <limits>
#include <new>
#include <ranges>
#include <set>
#include <stdexcept>
#include <sstream>
#include <string_view>
#include <thread>

// what the map has in the area: read in the background, shown over the ground, chosen from. The roads are laid by
// application/editormoderoadsfrommap.cpp

namespace
{

double constexpr margin{100.0}; // m round the area the roads are read in too: where they go on past its edge
double constexpr seen{2000.0}; // m from the camera what was read is drawn to
double constexpr leastDrawn{5.0}; // m, a rectangle smaller than this is a slip of the hand
double constexpr mostModels{15000.0}; // more of them in one go are put a chunk of the terrain at a time
double constexpr orchardMargin{1000.0}; // m round what's read the orchards are looked at in, for their rows to be turned by the whole of them
double constexpr hectare{10000.0};
double constexpr kilometre{1000.0};
float constexpr leastStep{0.3f}; // m between the models of a row or a clump
double constexpr bridgeMargin{1000.0}; // m round what's read the bridges are looked at in, the same
double constexpr pondMargin{2000.0}; // m round what's read the ponds are looked at in, to be made whole
float constexpr groundUnderWater{2.0f}; // m, the step of the ground made finer under the water
float constexpr mostAtPoint{100.0f}; // models of a clump

// marked for the translations and looked up where it's shown
#ifndef STRN
#define STRN(x) x
#endif

struct Look
{
	std::string_view begins; // of the class of the road
	ImU32 colour;
};
// the class names of the database that need no Polish letters to be told apart
constexpr std::array looks{Look{"autostrada", IM_COL32(70, 120, 255, 255)},  Look{"droga eks", IM_COL32(70, 120, 255, 255)}, Look{"droga g", IM_COL32(255, 80, 70, 255)}, Look{"droga zb", IM_COL32(255, 160, 40, 255)},
                           Look{"droga lok", IM_COL32(255, 230, 70, 255)}, Look{"droga doj", IM_COL32(255, 255, 255, 255)}, Look{"droga wew", IM_COL32(200, 200, 215, 255)}};
ImU32 constexpr dirtColour{IM_COL32(190, 135, 80, 255)};

ImU32 colourOf(std::string_view const RoadClass, bool const Paved)
{
	if (false == Paved)
		return dirtColour;
	auto const found{std::ranges::find_if(looks, [RoadClass](Look const &Candidate) { return RoadClass.starts_with(Candidate.begins); })};
	return found == looks.end() ? IM_COL32(200, 200, 215, 255) : found->colour;
}

double lengthOf(std::vector<glm::dvec2> const &Line)
{
	double length{0.0};
	for (std::size_t i = 1; i < Line.size(); ++i)
		length += glm::distance(Line[i - 1], Line[i]);
	return length;
}

// the name of the pool of a kind of lines, points or orchards, without the Polish letters of the one of the database; empty: not
// greenery (the lines the forest is divided by and the rocks are in the same layers)
std::string poolOf(std::string_view const Kind)
{
	if (Kind.ends_with("grupa drzew"))
		return "drzewa";
	if (Kind.ends_with(" drzew"))
		return "rzedy drzew";
	if (Kind.starts_with("pas krzew"))
		return "zywoploty";
	if (Kind.find("pa krzew") != std::string_view::npos)
		return "kepy krzewow";
	if (Kind == "sad")
		return "sady";
	if (Kind.starts_with("ogr"))
		return "dzialki";
	if (Kind.starts_with("szk") || Kind == "plantacja")
		return "szkolki";
	return {};
}

// how the rows of an orchard are turned, kept with it as it's cut into the parts of the chunks
constexpr std::string_view rowTurn{"rowTurn"};

double turnOf(geo_data::Feature const &Orchard)
{
	auto const text{geo_data::DetailOf(Orchard, rowTurn)};
	double turn{0.0};
	std::from_chars(text.data(), text.data() + text.size(), turn);
	return turn;
}

// m, of a stream: as the database gives it, or a guess by its kind
double widthOf(geo_data::Feature const &Stream)
{
	auto const text{geo_data::DetailOf(Stream, "szerokosc")};
	double width{0.0};
	std::from_chars(text.data(), text.data() + text.size(), width);
	if (width > 0.0)
		return width;
	return Stream.kind == "rzeka" ? 5.0 : 1.5;
}

// which of the kinds of the panel a bridge is: a bridge, a viaduct or a footbridge; none: a passage under the ground
std::optional<std::size_t> kindOf(geo_data::Feature const &Bridge)
{
	if (Bridge.kind == "most")
		return 0;
	if (Bridge.kind == "wiadukt" || Bridge.kind == "estakada")
		return 1;
	if (Bridge.kind.starts_with("k"))
		return 2;
	return std::nullopt;
}

// m2, the outer ring less the holes
double sizeOf(geo_data::Feature const &Area)
{
	double size{0.0};
	for (std::size_t ring = 0; ring < Area.parts.size(); ++ring)
	{
		auto const &points{Area.parts[ring]};
		double twice{0.0};
		for (std::size_t i = 1; i < points.size(); ++i)
			twice += points[i - 1].x * points[i].y - points[i].x * points[i - 1].y;
		size += (ring == 0 ? 0.5 : -0.5) * std::abs(twice);
	}
	return size;
}

// the world and the map: x of the world runs to the west of the origin (east, north), z to the north
glm::dvec2 swapped(glm::dvec2 const &Point, glm::dvec2 const &Origin)
{
	return {Origin.x - Point.x, Point.y - Origin.y};
}

glm::dvec2 onMap(glm::dvec2 const &World, glm::dvec2 const &Origin)
{
	return {Origin.x - World.x, World.y + Origin.y};
}

geo_data::Box boxOf(std::pair<glm::dvec2, glm::dvec2> const &World, glm::dvec2 const &Origin, double const Wider)
{
	auto const one{onMap(World.first, Origin)};
	auto const other{onMap(World.second, Origin)};
	return {.low = glm::min(one, other) - Wider, .high = glm::max(one, other) + Wider};
}

// the counties turned into files are kept with the other downloads of the user, for every scenery. The path is written the way the
// files are opened by it: in UTF-8 it would name another folder on Windows, for a user whose name isn't in plain letters
std::string mapFolder()
{
	return user_cache_path("bdot10k").string();
}

void warning(std::string const &Text)
{
	ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0f, 0.75f, 0.2f, 1.0f));
	ImGui::TextWrapped("%s", Text.c_str());
	ImGui::PopStyleColor();
}

// the county from the answer of the service: its status, 0, then teryt|name; empty: there's none at the place, which it tells by -1 and
// "brak wynik\xC3\xB3w". None: an answer which tells nothing
std::optional<std::string> countyOf(std::string_view const Answer)
{
	if (Answer.starts_with("-1 brak wynik"))
		return std::string{};
	auto const line{Answer.find('\n')};
	if (false == Answer.starts_with("0") || line == std::string_view::npos)
		return std::nullopt;
	auto const code{Answer.substr(line + 1, 4)};
	return geo_data::TerytValid(code) ? std::optional{std::string{code}} : std::nullopt;
}

// every kind of the objects of a layer within each of the boxes, handed over with the number of its box; false with the reason in Error
// when the file can't be read. A layer with no file is one the county has nothing of
bool eachOfLayer(std::string const &Path, std::vector<geo_data::Box> const &Boxes, std::atomic<bool> const &Stop, std::string &Error,
                 function_ref<void(std::string const &, std::size_t, std::vector<geo_data::Feature> &&)> const Take)
{
	if (std::error_code error; false == std::filesystem::exists(Path, error))
		return true;
	geo_data::Contents contents;
	if (false == geo_data::ReadContents(Path, contents, Error))
		return false;
	for (auto const &kind : contents.kinds | std::views::keys)
		for (std::size_t index = 0; index < Boxes.size() && false == Stop; ++index)
		{
			std::vector<geo_data::Feature> found;
			if (false == geo_data::Query(Path, kind, Boxes[index], found, Error))
				return false;
			if (false == found.empty())
				Take(kind, index, std::move(found));
		}
	return true;
}

} // namespace

MapImport::~MapImport()
{
	m_stop = true;
	if (m_reading.valid())
		m_reading.wait();
}

std::optional<MapImport::Rectangle> MapImport::area() const
{
	if (m_scope == Scope::drawn)
		return m_drawn;
	if (m_scope == Scope::chunk)
	{
		auto const camera{m_editor.cameraPosition()};
		auto const corner{heightmap::chunk_corner(heightmap::chunk_at(camera.x, camera.z))};
		return Rectangle{corner, corner + heightmap::chunk_size};
	}
	if (m_chunks.empty())
		return std::nullopt;
	Rectangle all{glm::dvec2{std::numeric_limits<double>::max()}, glm::dvec2{std::numeric_limits<double>::lowest()}};
	for (auto const &key : m_chunks)
	{
		auto const corner{heightmap::chunk_corner(key)};
		all.first = glm::min(all.first, corner);
		all.second = glm::max(all.second, corner + heightmap::chunk_size);
	}
	return all;
}

void MapImport::choose(Scope const Which)
{
	m_scope = Which;
	m_drawing = Which == Scope::drawn && false == m_drawn.has_value();
	m_ready = false;
	m_readFor = {};
	m_chunks = Which == Scope::whole ? m_editor.chunks() : std::vector<heightmap::chunk_key>{};
}

bool MapImport::landed(Rectangle const &Of) const
{
	auto const [firstX, firstZ]{heightmap::chunk_at(Of.first.x, Of.first.y)};
	auto const [lastX, lastZ]{heightmap::chunk_at(Of.second.x - 0.01, Of.second.y - 0.01)};
	for (auto x{firstX}; x <= lastX; ++x)
		for (auto z{firstZ}; z <= lastZ; ++z)
			if (false == m_editor.chunkThere({x, z}))
				return false;
	return true;
}

std::string MapImport::trouble() const
{
	if (false == georeference::scenery_origin().has_value())
		return STR_C("The origin of the scenery in PUWG 1992 isn't known, so the map can't be laid on it. It's set in Terrain, Terrain model, Location");
	auto const wanted{area()};
	if (m_scope == Scope::whole)
		return wanted.has_value() ? std::string{} : std::string{STR_C("The scenery has no heightmap. Make the terrain first: Terrain, Terrain model")};
	if (false == wanted.has_value())
		return STR_C("Draw the area first");
	if (false == landed(*wanted))
		return m_scope == Scope::chunk ? STR_C("There's no heightmap under the camera. Make the terrain there first: Terrain, Terrain model") :
		                                 STR_C("A part of the area drawn has no heightmap. Make the terrain there first, or draw the area smaller");
	return {};
}

// ---- the reading, in the background

// Places: on the map, east and north
bool MapImport::findCounties(std::vector<glm::dvec2> const &Places, std::vector<std::string> &Out, std::string &Error)
{
	m_stage = Stage::counties;
	std::set<std::string, std::less<>> found;
	editor_http::client client;
	for (auto const &point : Places)
	{
		std::pair const place{static_cast<int>(std::lround(point.x)), static_cast<int>(std::lround(point.y))};
		auto known{m_counties.find(place)};
		if (known == m_counties.end())
		{
			std::vector<std::uint8_t> body;
			if (false == client.get(std::format("https://uldk.gugik.gov.pl/?request=GetCountyByXY&xy={},{}&result=teryt,county", place.first, place.second), body, Error, [this]() { return m_stop.load(); }))
				return false;
			auto const county{countyOf(std::string{body.begin(), body.end()})};
			if (false == county.has_value())
			{
				Error = STR("the service of the counties gave an answer which can't be read");
				return false;
			}
			known = m_counties.try_emplace(place, *county).first;
		}
		if (false == known->second.empty())
			found.insert(known->second);
	}
	Out.assign(found.begin(), found.end());
	if (Out.empty())
		Error = STR("there's no county of Poland there");
	return false == Out.empty();
}

bool MapImport::fetchCounty(std::string const &Teryt, std::string &Error)
{
	if (geo_data::Converted(mapFolder(), Teryt))
		return true;
	geo_data::Fetch fetch;
	fetch.Start(mapFolder(), Teryt);
	while (fetch.Running())
	{
		m_stage = fetch.Now() == geo_data::Fetch::Stage::converting ? Stage::converting : Stage::fetching;
		m_fetched = fetch.FetchedMb();
		if (m_stop)
			fetch.Stop();
		std::this_thread::sleep_for(std::chrono::milliseconds{50});
	}
	if (fetch.Now() == geo_data::Fetch::Stage::done)
		return true;
	// one told to stop didn't fail, so it has no reason to give; without one the map would be taken for read, with nothing in it
	Error = fetch.Now() == geo_data::Fetch::Stage::stopped ? STR("stopped") : fetch.Error();
	return false;
}

bool MapImport::readCounty(std::string const &County, glm::dvec2 const &Origin, Rectangle const &Of, std::vector<heightmap::chunk_key> const &Chunks, Reading &Out)
{
	m_stage = Stage::reading;
	auto const each = [this, &Out, &County](std::string_view const Code, std::vector<geo_data::Box> const &Boxes, auto const &Take) {
		return eachOfLayer(geo_data::LayerPath(mapFolder(), County, Code), Boxes, m_stop, Out.error, Take);
	};
	std::vector<geo_data::Box> exact;
	for (auto const &key : Chunks)
	{
		auto const corner{heightmap::chunk_corner(key)};
		exact.push_back(boxOf({corner, corner + heightmap::chunk_size}, Origin, 0.0));
	}
	if (exact.empty())
		exact.push_back(boxOf(Of, Origin, 0.0));
	// the roads whole, to tell where they meet: not cut at the edges of the chunks
	std::vector const wide{boxOf(Of, Origin, margin)};
	auto const into = [](Features &Where, Features &&Found) { std::ranges::move(Found, std::back_inserter(Where)); };
	auto const green = [&Out, &into, count = exact.size()](std::string const &Kind, std::size_t const Index, Features &&Found) {
		auto &parts{Out.greenery[Kind]};
		parts.resize(count);
		into(parts[Index], std::move(Found));
	};
	auto const named = [&green](std::string const &Kind, std::size_t const Index, Features &&Found) {
		if (auto const pool{poolOf(Kind)}; false == pool.empty())
			green(pool, Index, std::move(Found));
	};
	std::vector<geo_data::Box> round;
	for (auto const &box : exact)
		round.push_back({.low = box.low - orchardMargin, .high = box.high + orchardMargin});
	auto const orchards = [&named, &exact](std::string const &Kind, std::size_t const Index, Features Found) {
		Features parts;
		for (auto &orchard : Found)
		{
			orchard.details.emplace_back(rowTurn, std::format("{}", geo_data::RowTurn(orchard.parts.front())));
			std::ranges::move(geo_data::Cut(orchard, geo_data::Shape::area, exact[Index]), std::back_inserter(parts));
		}
		if (false == parts.empty())
			named(Kind, Index, std::move(parts));
	};
	return each("SKJZ_L", wide, [&Out, &into](std::string const &, std::size_t, Features &&Found) { into(Out.roadways, std::move(Found)); }) &&
	       each("SKTR_L", exact, [&Out, &into](std::string const &, std::size_t, Features &&Found) { into(Out.tracks, std::move(Found)); }) && each("PTLZ_A", exact, green) && each("PTRK_A", exact, green) &&
	       each("OIPR_L", exact, named) && each("OIPR_P", exact, named) && each("PTUT_A", round, orchards) && readWaters(County, exact, Out) && readBridges(County, exact, Out);
}

bool MapImport::readWaters(std::string const &County, std::vector<geo_data::Box> const &Boxes, Reading &Out) const
{
	Out.ponds.resize(Boxes.size());
	Out.streams.resize(Boxes.size());
	std::error_code error;
	auto wide{Boxes.front()};
	for (auto const &box : Boxes)
	{
		wide.low = glm::min(wide.low, box.low);
		wide.high = glm::max(wide.high, box.high);
	}
	wide.low -= pondMargin;
	wide.high += pondMargin;
	if (auto const path{geo_data::LayerPath(mapFolder(), County, "PTWP_A")}; std::filesystem::exists(path, error))
	{
		Features ponds;
		// the rivers are among the areas too, but they come by their axes, which go down with the water
		if (false == geo_data::Query(path, "woda stoj\xC4\x85" "ca", wide, ponds, Out.error))
			return false;
		for (auto &pond : ponds)
			if (auto const box{std::ranges::find_if(Boxes, [&pond](geo_data::Box const &Of) { return false == geo_data::Cut(pond, geo_data::Shape::area, Of).empty(); })}; box != Boxes.end())
				Out.ponds[static_cast<std::size_t>(box - Boxes.begin())].push_back(std::move(pond));
	}
	for (auto const code : {"SWRS_L", "SWRM_L"})
	{
		auto const take = [&Out](std::string const &, std::size_t const Index, Features &&Found) { std::ranges::move(Found, std::back_inserter(Out.streams[Index])); };
		if (false == eachOfLayer(geo_data::LayerPath(mapFolder(), County, code), Boxes, m_stop, Out.error, take))
			return false;
	}
	for (auto &streams : Out.streams)
		std::erase_if(streams, [](geo_data::Feature const &Stream) { return geo_data::DetailOf(Stream, "polozenie").starts_with("pod "); });
	return true;
}

bool MapImport::readBridges(std::string const &County, std::vector<geo_data::Box> const &Boxes, Reading &Out) const
{
	auto const path{geo_data::LayerPath(mapFolder(), County, "BUIN_L")};
	if (std::error_code error; false == std::filesystem::exists(path, error))
		return true;
	geo_data::Contents contents;
	if (false == geo_data::ReadContents(path, contents, Out.error))
		return false;
	auto wide{Boxes.front()};
	for (auto const &box : Boxes)
	{
		wide.low = glm::min(wide.low, box.low);
		wide.high = glm::max(wide.high, box.high);
	}
	wide.low -= bridgeMargin;
	wide.high += bridgeMargin;
	Features found;
	for (auto const &kind : contents.kinds | std::views::keys)
		if (false == geo_data::Query(path, kind, wide, found, Out.error))
			return false;
	std::ranges::copy_if(found, std::back_inserter(Out.bridges), [&Boxes](geo_data::Feature const &Bridge) {
		return kindOf(Bridge).has_value() && std::ranges::any_of(Boxes, [&Bridge](geo_data::Box const &Of) { return false == geo_data::Cut(Bridge, geo_data::Shape::line, Of).empty(); });
	});
	return true;
}

MapImport::Reading MapImport::read(glm::dvec2 const &Origin, Rectangle const &Of, std::vector<heightmap::chunk_key> const &Chunks)
{
	// a reading which fails is told of, the editor goes on with its scenery
	Reading failed;
	try
	{
		return readArea(Origin, Of, Chunks);
	}
	catch (std::bad_alloc const &problem)
	{
		// a large area, mostly
		failed.error = problem.what();
	}
	catch (std::runtime_error const &problem)
	{
		failed.error = problem.what();
	}
	return failed;
}

MapImport::Reading MapImport::readArea(glm::dvec2 const &Origin, Rectangle const &Of, std::vector<heightmap::chunk_key> const &Chunks)
{
	Reading made;
	std::vector<glm::dvec2> places;
	if (Chunks.empty())
	{
		// the corners of the area, the middles of its sides and its own, and the crossings of a grid over it and round it
		auto const exact{boxOf(Of, Origin, 0.0)};
		for (int i = 0; i < 9; ++i)
			places.push_back(exact.low + (exact.high - exact.low) * glm::dvec2{0.5 * (i % 3), 0.5 * (i / 3)});
		auto const box{boxOf(Of, Origin, margin)};
		auto const extent{glm::max(box.high.x - box.low.x, box.high.y - box.low.y)};
		auto const step{std::max(1000.0, std::ceil(extent / 8000.0) * 1000.0)};
		auto const low{glm::ivec2{glm::floor(box.low / step)}};
		auto const high{glm::ivec2{glm::ceil(box.high / step)}};
		for (auto x{low.x}; x <= high.x; ++x)
			for (auto y{low.y}; y <= high.y; ++y)
				places.push_back(step * glm::dvec2{x, y});
	}
	else
	{
		// a chunk of each block of them
		int constexpr side{6};
		std::set<heightmap::chunk_key> blocks;
		for (auto const &[x, z] : Chunks)
			if (blocks.emplace(static_cast<int>(std::floor(static_cast<double>(x) / side)), static_cast<int>(std::floor(static_cast<double>(z) / side))).second)
				places.push_back(onMap(heightmap::chunk_corner({x, z}) + 0.5 * heightmap::chunk_size, Origin));
	}
	std::vector<std::string> counties;
	if (false == findCounties(places, counties, made.error))
		return made;
	for (auto const &county : counties)
		if (false == fetchCounty(county, made.error) || false == readCounty(county, Origin, Of, Chunks, made))
			return made;
	if (m_stop)
		made.error = STR("stopped");
	else if (false == Chunks.empty())
	{
		// of the roads of the rectangle round the terrain only the ones on it
		std::set<heightmap::chunk_key> const there{Chunks.begin(), Chunks.end()};
		std::erase_if(made.roadways, [&there, &Origin](geo_data::Feature const &Road) {
			return std::ranges::none_of(Road.parts, [&there, &Origin](std::vector<glm::dvec2> const &Line) {
				return std::ranges::any_of(Line, [&there, &Origin](glm::dvec2 const &Point) {
					auto const place{swapped(Point, Origin)};
					return there.contains(heightmap::chunk_at(place.x, place.y));
				});
			});
		});
	}
	return made;
}

void MapImport::startReading(Rectangle const &Of)
{
	auto const origin{georeference::scenery_origin()};
	if (false == origin.has_value() || busy())
		return;
	m_origin = {origin->y, origin->x};
	m_readFor = Of;
	m_ready = false;
	m_error.clear();
	m_stop = false;
	std::packaged_task<Reading()> reading{[this, at = m_origin, Of, chunks = m_chunks]() { return read(at, Of, chunks); }};
	auto made{reading.get_future()};
	m_reader = std::jthread{std::move(reading)};
	m_reading = std::move(made);
}

void MapImport::finishReading()
{
	if (false == m_reading.valid() || m_reading.wait_for(std::chrono::seconds{0}) != std::future_status::ready)
		return;
	auto made{m_reading.get()};
	m_error = made.error;
	m_ready = made.error.empty();
	if (false == m_ready)
	{
		// not asked again by itself: the button is there for that
		m_asked = false;
		made = {};
	}
	m_greenery = std::move(made.greenery);
	m_tracks = std::move(made.tracks);
	m_ponds = std::move(made.ponds);
	m_streams = std::move(made.streams);
	m_bridges = std::move(made.bridges);
	takeRoads(made.roadways);
	WriteLog(std::format("Editor: the map read: {} roads, {} kinds of greenery, {} tracks {}", m_roads.size(), m_greenery.size(), m_tracks.size(), m_error));
}

void MapImport::forget()
{
	m_greenery.clear();
	m_tracks.clear();
	m_ponds.clear();
	m_streams.clear();
	m_bridges.clear();
	m_remarks.clear();
	takeRoads({});
}

void MapImport::takeRoads(std::vector<geo_data::Feature> const &Roadways)
{
	// the groups ticked before stay so in another place
	std::set<std::pair<std::string, bool>> wanted;
	for (std::size_t group = 0; group < m_groups.size(); ++group)
		if (std::ranges::all_of(m_roads, [group](MapRoad const &Road) { return Road.group != group || Road.wanted; }))
			wanted.emplace(m_groups[group].roadClass, m_groups[group].paved);
	m_roads.clear();
	m_groups.clear();
	std::map<std::tuple<int, bool, std::string>, std::vector<MapRoad>> sorted;
	for (auto &about : road_data::RoadsOf(Roadways))
	{
		MapRoad road;
		for (auto const &point : about.axis)
			road.axis.push_back(swapped(point, m_origin));
		road.length = lengthOf(road.axis);
		auto const found{std::ranges::find_if(looks, [&about](Look const &Candidate) { return about.roadClass.starts_with(Candidate.begins); })};
		road.about = std::move(about);
		sorted[{static_cast<int>(found - looks.begin()), false == road.about.paved, road.about.roadClass}].push_back(std::move(road));
	}
	for (auto &[about, roads] : sorted)
	{
		auto const &[place, dirt, name]{about};
		Group group{.roadClass = name, .paved = false == dirt};
		for (auto &road : roads)
		{
			group.length += road.length;
			road.group = m_groups.size();
			road.wanted = wanted.contains({name, false == dirt});
			m_roads.push_back(std::move(road));
		}
		m_groups.push_back(std::move(group));
	}
}

// whether the scenery was moved on the map since it was read: what was read isn't where it's drawn any more
bool MapImport::moved() const
{
	auto const origin{georeference::scenery_origin()};
	return false == origin.has_value() || glm::dvec2{origin->y, origin->x} != m_origin;
}

void MapImport::update()
{
	finishReading();
	if (m_ready && moved() && false == working())
	{
		m_ready = false;
		m_readFor = {};
		forget();
	}
	if (m_laying.has_value())
	{
		layNext();
		return;
	}
	if (m_planting.has_value())
	{
		plantNext();
		return;
	}
	if (false == m_watering.empty())
	{
		makeNextWater();
		return;
	}
	if (false == m_shown || false == m_asked || m_reading.valid() || m_scope == Scope::whole || m_corner.has_value())
		return;
	// the camera over another chunk, or another rectangle drawn
	if (auto const wanted{area()}; wanted.has_value() && *wanted != m_readFor && trouble().empty())
		startReading(*wanted);
}

// ---- over the ground

void MapImport::drawLine(screen_projection const &Projection, std::vector<glm::dvec2> const &Points, ImU32 const Colour, float const Thickness) const
{
	auto const camera{m_editor.cameraPosition()};
	auto const place = [this, &camera](glm::dvec2 const &Point) {
		auto height{camera.y};
		if (false == m_editor.height(Point, false, height))
			height = 0.0;
		return glm::dvec3{Point.x, height + 0.4, Point.y};
	};
	double constexpr step{10.0}; // m, for the line to go with the ground
	for (std::size_t i = 1; i < Points.size(); ++i)
	{
		if (geometry::distance_to_line({camera.x, camera.z}, {Points[i - 1], Points[i]}) > seen)
			continue;
		auto const steps{std::clamp(static_cast<int>(std::ceil(glm::distance(Points[i - 1], Points[i]) / step)), 1, 50)};
		auto before{place(Points[i - 1])};
		for (int k = 1; k <= steps; ++k)
		{
			auto const next{place(glm::mix(Points[i - 1], Points[i], static_cast<double>(k) / steps))};
			Projection.line(ImGui::GetBackgroundDrawList(), before, next, Colour, Thickness);
			before = next;
		}
	}
}

void MapImport::drawRoads(screen_projection const &Projection) const
{
	for (auto const &road : m_roads)
	{
		auto const colour{colourOf(road.about.roadClass, road.about.paved)};
		if (road.wanted)
			drawLine(Projection, road.axis, IM_COL32(0, 0, 0, 200), 7.0f);
		drawLine(Projection, road.axis, colour, road.wanted ? 4.0f : 1.5f);
	}
}

void MapImport::drawGreenery(screen_projection const &Projection) const
{
	auto const outline = [this, &Projection](std::vector<glm::dvec2> const &Ring) {
		std::vector<glm::dvec2> points;
		for (auto const &point : Ring)
			points.push_back(swapped(point, m_origin));
		drawLine(Projection, points, IM_COL32(110, 220, 90, 220), 2.0f);
	};
	auto const camera{m_editor.cameraPosition()};
	auto const dot = [this, &Projection, &camera](glm::dvec2 const &Point) {
		auto const plan{swapped(Point, m_origin)};
		auto height{0.0};
		if (ImVec2 at; glm::distance(plan, {camera.x, camera.z}) < seen && m_editor.height(plan, false, height) && Projection.project({plan.x, height, plan.y}, at))
			ImGui::GetBackgroundDrawList()->AddCircle(at, 5.0f, IM_COL32(110, 220, 90, 220), 0, 2.0f);
	};
	for (auto const &batches : m_greenery | std::views::values)
		for (auto const &part : batches | std::views::join | std::views::transform(&geo_data::Feature::parts) | std::views::join)
			if (part.size() == 1)
				dot(part.front());
			else
				outline(part);
}

void MapImport::drawWaters(screen_projection const &Projection) const
{
	auto const draw = [this, &Projection](geo_data::Feature const &Of) {
		std::vector<glm::dvec2> points;
		for (auto const &point : Of.parts.front())
			points.push_back(swapped(point, m_origin));
		drawLine(Projection, points, IM_COL32(80, 170, 255, 230), 2.0f);
	};
	std::ranges::for_each(m_ponds | std::views::join, draw);
	std::ranges::for_each(m_streams | std::views::join | std::views::filter([this](geo_data::Feature const &Stream) { return streamWanted(Stream); }), draw);
}

void MapImport::drawBridges(screen_projection const &Projection) const
{
	for (auto const &bridge : m_bridges | std::views::filter([this](geo_data::Feature const &Of) { return bridgeWanted(Of); }))
	{
		std::vector<glm::dvec2> points;
		for (auto const &point : bridge.parts.front())
			points.push_back(swapped(point, m_origin));
		drawLine(Projection, points, IM_COL32(255, 120, 230, 255), 5.0f);
	}
}

void MapImport::render_windows()
{
	if (false == m_shown || false == georeference::scenery_origin().has_value())
		return;
	screen_projection const projection;
	auto const frame = [this, &projection](Rectangle const &Of) {
		drawLine(projection, {Of.first, {Of.second.x, Of.first.y}, Of.second, {Of.first.x, Of.second.y}, Of.first}, IM_COL32(255, 225, 60, 255), 3.0f);
	};
	if (m_corner.has_value())
	{
		// being drawn
		if (auto const other{m_editor.cursor()}; other.has_value())
			frame({*m_corner, *other});
		return;
	}
	if (auto const wanted{area()}; wanted.has_value() && m_scope != Scope::whole)
		frame(*wanted);
	if (false == m_ready)
		return;
	drawGreenery(projection);
	drawWaters(projection);
	drawRoads(projection);
	drawBridges(projection);
}

std::size_t MapImport::roadAt(glm::dvec2 const &Plan) const
{
	double constexpr reach{4.0};
	auto nearest{std::numeric_limits<double>::max()};
	auto found{m_roads.size()};
	for (std::size_t i = 0; i < m_roads.size(); ++i)
		if (auto const away{geometry::distance_to_line(Plan, m_roads[i].axis)}; away < nearest && away < std::max(reach, 0.5 * m_roads[i].about.width + 1.0))
		{
			nearest = away;
			found = i;
		}
	return found;
}

void MapImport::Click(glm::dvec2 const &Plan, bool const Pressed)
{
	if (m_drawing || m_corner.has_value())
	{
		if (Pressed)
		{
			m_corner = Plan;
			return;
		}
		if (false == m_corner.has_value())
			return;
		Rectangle const drawn{glm::min(*m_corner, Plan), glm::max(*m_corner, Plan)};
		m_corner.reset();
		if (auto const size{drawn.second - drawn.first}; std::min(size.x, size.y) < leastDrawn)
			return;
		m_drawn = drawn;
		m_drawing = false;
		return;
	}
	if (false == Pressed || false == m_ready || working())
		return;
	if (auto const index{roadAt(Plan)}; index < m_roads.size())
		m_roads[index].wanted = false == m_roads[index].wanted;
}

// ---- the page

void MapImport::Render()
{
	loadPools();
	renderArea();
	auto const problem{trouble()};
	if (false == problem.empty())
		warning(problem);
	ImGui::BeginDisabled(false == problem.empty() || working());
	renderReading();
	ImGui::BeginDisabled(false == m_ready || m_reading.valid());
	renderRoads();
	renderGreenery();
	renderWaters();
	renderBridges();
	renderTracks();
	ImGui::EndDisabled();
	ImGui::EndDisabled();
	renderRemarks();
}

void MapImport::renderArea()
{
	ImGui::BeginDisabled(busy());
	ImGui::TextUnformatted(STR_C("Where to lay it"));
	auto const button = [this](char const *Label, Scope const Which) {
		if (ImGui::RadioButton(Label, m_scope == Which))
			choose(Which);
	};
	button(STR_C("The chunk under the camera"), Scope::chunk);
	item_tooltip("The square of the terrain, 250 m a side, the camera is over: drawn yellow. The map follows the camera to the next one");
	button(STR_C("An area I draw"), Scope::drawn);
	item_tooltip("A rectangle drawn on the ground with the left button held down");
	if (m_scope == Scope::drawn)
	{
		ImGui::SameLine();
		if (ImGui::SmallButton(m_drawing ? STR_C("Drag over the ground...") : STR_C("Draw anew")))
			m_drawing = false == m_drawing;
	}
	button(STR_C("The whole terrain at once (the option for dummies)"), Scope::whole);
	item_tooltip("Everything on every chunk of the terrain in one go. It takes long, nobody looks at what comes out of it, and it's a lot to put right afterwards");
	ImGui::EndDisabled();
	ImGui::Separator();
}

void MapImport::renderReading()
{
	if (m_reading.valid())
	{
		using enum Stage;
		switch (m_stage.load())
		{
		case counties:
			ImGui::TextUnformatted(STR_C("Looking up the county..."));
			break;
		case fetching:
			ImGui::Text(STR_C("Fetching the map of the county: %.0f MB"), m_fetched.load());
			break;
		case converting:
			ImGui::TextUnformatted(STR_C("Sorting the map of the county..."));
			break;
		case reading:
			ImGui::TextUnformatted(STR_C("Reading the map of the area..."));
			break;
		}
		if (ImGui::SmallButton(STR_C("Stop##map")))
			m_stop = true;
		return;
	}
	if (false == m_error.empty())
		warning(format(STR_C("The map can't be read: %s"), m_error.c_str()));
	if (m_ready)
		return;
	if (main_button(STR_C("Read the map of the area"), ImVec2(-FLT_MIN, tall_button_height())))
	{
		m_asked = true;
		if (auto const wanted{area()}; wanted.has_value())
			startReading(*wanted);
	}
	item_tooltip("The topographic database BDOT10k of GUGiK, free to use with its source named. The first time in a county the whole of it is fetched, some tens of megabytes; then it's read from the disk");
}

// the roads of one group: how many of them are picked, picked or left out together
void MapImport::renderRoadGroup(std::size_t const Index)
{
	auto const &group{m_groups[Index]};
	std::size_t all{0};
	std::size_t wanted{0};
	for (auto const &road : m_roads)
		if (road.group == Index)
		{
			++all;
			wanted += road.wanted ? 1 : 0;
		}
	ImGui::PushID(static_cast<int>(Index));
	auto ticked{wanted == all};
	ImGui::PushItemFlag(ImGuiItemFlags_MixedValue, wanted > 0 && wanted < all);
	if (ImGui::Checkbox("##wanted", &ticked))
		for (auto &road : m_roads)
			if (road.group == Index)
				road.wanted = ticked;
	ImGui::PopItemFlag();
	ImGui::SameLine();
	ImGui::ColorButton("##colour", ImGui::ColorConvertU32ToFloat4(colourOf(group.roadClass, group.paved)), ImGuiColorEditFlags_NoTooltip | ImGuiColorEditFlags_NoDragDrop, ImVec2(ImGui::GetFontSize(), ImGui::GetFontSize()));
	ImGui::SameLine();
	ImGui::Text("%s, %s  %.2f km", group.roadClass.c_str(), group.paved ? STR_C("paved") : STR_C("dirt"), group.length / 1000.0);
	ImGui::PopID();
}

void MapImport::renderRoads()
{
	if (false == ImGui::CollapsingHeader(STR_C("Roads##frommap"), ImGuiTreeNodeFlags_DefaultOpen))
		return;
	if (m_ready && m_groups.empty())
		ImGui::TextDisabled("%s", STR_C("None in the area"));
	for (std::size_t index = 0; index < m_groups.size(); ++index)
		renderRoadGroup(index);
	auto const count{std::ranges::count(m_roads, true, &MapRoad::wanted)};
	if (false == m_groups.empty())
		ImGui::TextDisabled("%s", STR_C("A click on a road in the view picks it too, or leaves it out"));
	ImGui::BeginDisabled(count == 0);
	if (main_button(format(STR_C("Lay the roads picked (%d)###layroads"), static_cast<int>(count)).c_str(), ImVec2(-FLT_MIN, tall_button_height())))
		startLaying();
	ImGui::EndDisabled();
	item_tooltip("The roads with their widths, their junctions and their bends, led over the ground. One Ctrl+Z takes all of them back");
}

double MapImport::sizeOfAll(Pool const &Of) const
{
	auto const found{m_greenery.find(Of.kind)};
	if (found == m_greenery.end())
		return 0.0;
	double size{0.0};
	using enum Form;
	for (auto const &feature : found->second | std::views::join)
		switch (Of.form)
		{
		case areas:
		case orchards:
			size += sizeOf(feature) / hectare;
			break;
		case lines:
			size += lengthOf(feature.parts.front()) / kilometre;
			break;
		case points:
			size += 1.0;
			break;
		}
	return size;
}

double MapImport::modelsFor(Pool const &Of) const
{
	auto const size{sizeOfAll(Of)};
	if (Of.form == Form::orchards)
		return size * hectare / (std::max(Of.spacing, leastStep) * std::max(Of.density, leastStep));
	return Of.form == Form::lines ? size * kilometre / std::max(Of.spacing, leastStep) : size * Of.density;
}

void MapImport::renderGreenery()
{
	if (false == ImGui::CollapsingHeader(STR_C("Forests and bushes##frommap"), ImGuiTreeNodeFlags_DefaultOpen))
		return;
	for (auto &pool : m_pools)
		renderPool(pool);
	if (ImGui::SmallButton(STR_C("Make a set of models...")))
		m_editor.openSets();
	item_tooltip("The sets are the pools the models are drawn from: name one and put the trees or the bushes in it. They're shared with the area fill and the brush");
}

void MapImport::renderPool(Pool &Of)
{
	auto const size{sizeOfAll(Of)};
	if (m_ready && size <= 0.0)
	{
		ImGui::TextDisabled("%s: %s", STR_C(Of.title), STR_C("None in the area"));
		return;
	}
	ImGui::PushID(Of.kind);
	if (Of.form == Form::points)
		ImGui::Text("%s  %.0f", STR_C(Of.title), size);
	else
		ImGui::Text(Of.form == Form::lines ? "%s  %.2f km" : "%s  %.2f ha", STR_C(Of.title), size);
	auto changed{m_editor.chooseSet(STR_C("Models"), Of.models)};
	auto const number = [&changed](char const *Label, float &Value, float const Least, char const *Format) {
		ImGui::SetNextItemWidth(ImGui::GetFontSize() * 6.0f);
		if (ImGui::InputFloat(Label, &Value, 0.0f, 0.0f, Format))
			Value = std::clamp(Value, Least, 10000.0f);
		changed = ImGui::IsItemDeactivatedAfterEdit() || changed;
	};
	if (Of.form == Form::points)
	{
		number(STR_C("at each place"), Of.density, 1.0f, "%.0f");
		Of.density = std::min(std::round(Of.density), mostAtPoint);
	}
	else if (Of.form == Form::areas)
		number(STR_C("to the hectare"), Of.density, 1.0f, "%.0f");
	else if (Of.form == Form::orchards)
		number(STR_C("m between the rows"), Of.density, leastStep, "%.1f");
	number(STR_C("m between them"), Of.spacing, Of.form == Form::areas ? 0.0f : leastStep, "%.1f");
	number(STR_C("m from the tracks and the roads"), Of.clearance, 0.0f, "%.1f");
	if (changed)
		keepPools();
	auto const models{m_editor.modelsOf(Of.models)};
	auto const wanted{modelsFor(Of)};
	ImGui::BeginDisabled(models == 0 || wanted < 1.0);
	if (ImGui::Button(format(STR_C("Plant about %.0f###plant"), wanted).c_str()))
		fillWith(Of);
	ImGui::EndDisabled();
	if (models == 0)
	{
		ImGui::SameLine();
		ImGui::TextDisabled("%s", STR_C("pick a set of models first"));
	}
	ImGui::PopID();
	ImGui::Separator();
}

// what there is in each chunk of the area read which has any of it
std::deque<MapImport::Features> MapImport::cutByChunks(Features const &Of, geo_data::Shape const Shape) const
{
	std::deque<Features> cut;
	auto const [firstX, firstZ]{heightmap::chunk_at(m_readFor.first.x, m_readFor.first.y)};
	auto const [lastX, lastZ]{heightmap::chunk_at(m_readFor.second.x, m_readFor.second.y)};
	for (auto x{firstX}; x <= lastX; ++x)
		for (auto z{firstZ}; z <= lastZ; ++z)
		{
			auto const corner{heightmap::chunk_corner({x, z})};
			auto const box{boxOf({corner, corner + heightmap::chunk_size}, m_origin, 0.0)};
			Features parts;
			for (auto const &feature : Of)
				std::ranges::move(geo_data::Cut(feature, Shape, box), std::back_inserter(parts));
			if (false == parts.empty())
				cut.push_back(std::move(parts));
		}
	return cut;
}

void MapImport::fillWith(Pool const &Of)
{
	auto const found{m_greenery.find(Of.kind)};
	if (found == m_greenery.end())
		return;
	Planting planting{.order = {.label = STR(Of.title), .models = Of.models, .density = Of.density, .spacing = Of.spacing, .clearance = Of.clearance}, .form = Of.form};
	if (found->second.size() > 1 || modelsFor(Of) <= mostModels)
		std::ranges::copy_if(found->second, std::back_inserter(planting.waiting), [](Features const &Batch) { return false == Batch.empty(); });
	else
	{
		// too many for one go: a chunk of the area at a time
		auto shape{geo_data::Shape::area};
		if (Of.form == Form::lines || Of.form == Form::points)
			shape = Of.form == Form::lines ? geo_data::Shape::line : geo_data::Shape::point;
		planting.waiting = cutByChunks(found->second.front(), shape);
	}
	planting.all = planting.waiting.size();
	m_planting = std::move(planting);
}

void MapImport::plantNext()
{
	auto &planting{*m_planting};
	if (planting.waiting.empty())
	{
		// each chunk is a step, and the history keeps only so many of them
		if (auto const steps{m_editor.historySteps()}; planting.all > steps)
			m_status = format(STR_C("%s: planted on %zu chunks. Ctrl+Z takes back one chunk at a time, but only the last %zu of them: the history keeps no more steps"), planting.order.label.c_str(), planting.all, steps);
		else if (planting.all > 1)
			m_status = format(STR_C("%s: planted on %zu chunks, each of them a step of its own for Ctrl+Z"), planting.order.label.c_str(), planting.all);
		m_planting.reset();
		return;
	}
	auto const order{orderFor(planting.waiting.front())};
	planting.waiting.pop_front();
	std::size_t least{3};
	if (planting.form != Form::areas)
		least = planting.form == Form::points ? 1 : 2;
	if (order.outline.size() >= least)
		m_status = m_editor.fill(order);
}

MapImport::Greenery MapImport::orderFor(Features const &Parts) const
{
	auto order{m_planting->order};
	std::vector<std::vector<std::vector<glm::dvec2>>> areas;
	for (auto const &feature : Parts)
	{
		auto &area{areas.emplace_back(m_planting->form == Form::orchards ? geo_data::RowsWithin(feature.parts, turnOf(feature), std::max(order.density, leastStep)) : feature.parts)};
		for (auto &point : area | std::views::join)
			point = swapped(point, m_origin);
	}
	if (m_planting->form == Form::areas)
	{
		order.outline = geo_data::OneOutline(areas);
		return order;
	}
	for (auto const &part : areas | std::views::join)
	{
		if (m_planting->form != Form::points)
			order.rows.push_back(order.outline.size());
		std::ranges::copy(part, std::back_inserter(order.outline));
	}
	if (m_planting->form == Form::points)
		order.atPoint = static_cast<int>(order.density);
	order.density = 0.0f;
	return order;
}

// ---- the waters

bool MapImport::streamWanted(geo_data::Feature const &Stream) const
{
	return widthOf(Stream) >= m_leastStream;
}

void MapImport::renderWaters()
{
	if (false == ImGui::CollapsingHeader(STR_C("Water##frommap"), ImGuiTreeNodeFlags_DefaultOpen))
		return;
	auto const number = [](char const *Label, float &Value, float const Least, float const Most) {
		ImGui::SetNextItemWidth(ImGui::GetFontSize() * 6.0f);
		if (ImGui::InputFloat(Label, &Value, 0.0f, 0.0f, "%.1f"))
			Value = std::clamp(Value, Least, Most);
	};
	std::size_t ponds{0};
	double area{0.0};
	for (auto const &pond : m_ponds | std::views::join)
	{
		++ponds;
		area += sizeOf(pond) / hectare;
	}
	double length{0.0};
	for (auto const &stream : m_streams | std::views::join)
		if (streamWanted(stream))
			length += lengthOf(stream.parts.front()) / kilometre;
	ImGui::Text(STR_C("Ponds and lakes: %zu, %.2f ha"), ponds, area);
	number(STR_C("m deep##ponds"), m_pondDepth, 0.2f, 20.0f);
	ImGui::BeginDisabled(ponds == 0);
	if (ImGui::Button(STR_C("Make the ponds")))
		makeWaters(false);
	ImGui::EndDisabled();
	item_tooltip("Each pond the area reaches is made whole, also where it goes on past the area. Its level is taken from the heightmap and a bed is dug under it");
	ImGui::Text(STR_C("Rivers and streams: %.2f km"), length);
	number(STR_C("m wide at least"), m_leastStream, 0.0f, 100.0f);
	item_tooltip("The narrower ones are left out: the ditches are mostly 1 m wide, less than the ground can be shaped to");
	number(STR_C("m deep##streams"), m_streamDepth, 0.2f, 20.0f);
	ImGui::BeginDisabled(length <= 0.0);
	if (ImGui::Button(STR_C("Make the rivers and the streams")))
		makeWaters(true);
	ImGui::EndDisabled();
	item_tooltip("The water goes down with the ground, in a bed dug along the axis. Under the tracks and the roads the ground is left, so the water goes under them; under the bridges made here the bed goes on. Make the ponds first, the streams are led into them");
	ImGui::Checkbox(STR_C("Finer ground under the water and the bridges (2 m)"), &m_finerGround);
	item_tooltip("The chunks with a coarser grid get one of 2 m where there's water or a bridge. Without it a stream on a 5 m grid gets a bed 8 m wide and ragged banks");
	ImGui::TextDisabled("%s", STR_C("It's kept in the terrain, which other sceneries may use too"));
}

// the shore of a pond with its islands, or the axis of a stream
MapImport::Water::Shape MapImport::waterOf(geo_data::Feature const &Of, bool const Stream) const
{
	Water::Shape shape{.width = Stream ? widthOf(Of) : 0.0, .name = std::string{geo_data::DetailOf(Of, "nazwa")}};
	for (std::size_t part = 0; part < (Stream ? 1 : Of.parts.size()); ++part)
	{
		auto &line{part == 0 ? shape.line : shape.islands.emplace_back()};
		std::ranges::transform(Of.parts[part], std::back_inserter(line), [this](glm::dvec2 const &Point) { return swapped(Point, m_origin); });
	}
	std::erase_if(shape.islands, [](std::vector<glm::dvec2> const &Island) { return Island.size() < 4; });
	return shape;
}

void MapImport::makeWaters(bool const Streams)
{
	m_watered = 0;
	for (auto const &batch : Streams ? m_streams : m_ponds)
	{
		Water order{.depth = Streams ? m_streamDepth : m_pondDepth, .grid = m_finerGround ? groundUnderWater : 0.0f};
		for (auto const &feature : batch)
		{
			if (Streams && false == streamWanted(feature))
				continue;
			order.shapes.push_back(waterOf(feature, Streams));
		}
		if (false == order.shapes.empty())
			m_watering.push_back(std::move(order));
	}
	m_watersAll = m_watering.size();
}

void MapImport::makeNextWater()
{
	m_watered += m_editor.makeWater(m_watering.front());
	m_watering.pop_front();
	if (false == m_watering.empty())
		return;
	m_status = m_watered == 0 ? STR("No water made: it's there already, or the terrain has no ground there") : format(STR_C("Waters made: %zu. They're listed in Terrain, Water"), m_watered);
	WriteLog("Editor: from the map - " + m_status);
}

// ---- the bridges

bool MapImport::bridgeWanted(geo_data::Feature const &Bridge) const
{
	auto const kind{kindOf(Bridge)};
	return kind.has_value() && m_bridgeKinds[*kind];
}

void MapImport::renderBridges()
{
	if (false == ImGui::CollapsingHeader(STR_C("Bridges##frommap"), ImGuiTreeNodeFlags_DefaultOpen))
		return;
	if (m_bridges.empty())
	{
		if (m_ready)
			ImGui::TextDisabled("%s", STR_C("None in the area"));
		return;
	}
	std::array const names{STR_C("Bridges"), STR_C("Viaducts"), STR_C("Footbridges")};
	for (std::size_t kind = 0; kind < names.size(); ++kind)
	{
		auto const count{std::ranges::count_if(m_bridges, [kind](geo_data::Feature const &Of) { return kindOf(Of) == kind; })};
		ImGui::BeginDisabled(count == 0);
		ImGui::Checkbox(std::format("{}: {}###bridges{}", names[kind], count, kind).c_str(), &m_bridgeKinds[kind]);
		ImGui::EndDisabled();
	}
	if (ImGui::TreeNode(STR_C("Textures##bridges")))
	{
		m_editor.bridgeTextures();
		ImGui::TreePop();
	}
	ImGui::BeginDisabled(std::ranges::none_of(m_bridges, [this](geo_data::Feature const &Of) { return bridgeWanted(Of); }));
	if (ImGui::Button(STR_C("Put up the bridges")))
		putBridges();
	ImGui::EndDisabled();
	item_tooltip("A deck with railings on abutments and piers, as long as the map gives it and as wide, or narrower where what goes over it needs less, under the road or the tracks laid there, moved onto them where they run a few metres off. Lay first what goes over a bridge: with nothing there the deck lies level with the ground of its ends. "
	             "The embankment is taken from under it, and comes back when the bridge is deleted. One Ctrl+Z takes all of them back");
}

// what the map has going over the bridge, along it from one end to the other, and what under it
void MapImport::waysBy(Bridge &Of) const
{
	double constexpr along{3.0}; // m
	auto roads{false};
	auto tracks{false};
	auto const add = [&Of](std::vector<glm::dvec2> const &Line, double const Width, bool &Carried) {
		if (geometry::distance_to_line(Of.line.front(), Line) <= along && geometry::distance_to_line(Of.line.back(), Line) <= along)
			Carried = true;
		else if (std::ranges::any_of(Of.line, [&Line, &Of](glm::dvec2 const &Point) { return geometry::distance_to_line(Point, Line) <= lengthOf(Of.line) + Of.width; }))
			Of.under.emplace_back(Line, Width);
	};
	for (auto const &road : m_roads)
		if (false == road.about.raised || geometry::distance_to_line(Of.line.front(), road.axis) <= along)
			add(road.axis, road.about.width, roads);
	double constexpr trackWidth{4.0}; // m
	for (auto const &track : m_tracks)
	{
		std::vector<glm::dvec2> line;
		for (auto const &point : track.parts.front())
			line.push_back(swapped(point, m_origin));
		add(line, trackWidth, tracks);
	}
	// of a bridge with both, a street with tram tracks, whichever of them is laid counts
	if (roads != tracks)
		Of.carries = roads ? Bridge::Carries::road : Bridge::Carries::tracks;
}

MapImport::Bridge MapImport::bridgeOf(geo_data::Feature const &Of) const
{
	Bridge bridge{.width = std::max(1.0, widthOf(Of)), .footbridge = kindOf(Of) == std::size_t{2}};
	for (auto const &point : Of.parts.front())
		bridge.line.push_back(swapped(point, m_origin));
	return bridge;
}

// whether a place of a road is where it goes under a bridge of the map, put up already or not
bool MapImport::underBridge(glm::dvec2 const &Plan, std::vector<glm::dvec2> const &Road) const
{
	double constexpr slopes{20.0}; // m past the sides of the bridge: the embankment there is as long as it isn't put up
	return std::ranges::any_of(m_bridges, [this, &Plan, &Road](geo_data::Feature const &Feature) {
		if (geometry::distance_to_line(swapped(Feature.parts.front().front(), m_origin), Road) > 200.0)
			return false;
		auto const bridge{bridgeOf(Feature)};
		return geometry::distance_to_line(Plan, bridge.line) < 0.5 * bridge.width + slopes && geometry::lines_cross(bridge.line, Road);
	});
}

void MapImport::putBridges()
{
	Bridges order{.grid = m_finerGround ? groundUnderWater : 0.0f, .waterDepth = m_streamDepth};
	for (auto const &feature : m_bridges)
	{
		if (false == bridgeWanted(feature))
			continue;
		auto bridge{bridgeOf(feature)};
		waysBy(bridge);
		order.bridges.push_back(std::move(bridge));
	}
	auto const [made, there, left, unkept]{m_editor.makeBridges(order)};
	m_status = format(STR_C("Bridges put up: %zu. There already: %zu, left out as too short or with no ground: %zu"), made, there, left);
	if (unkept > 0)
		m_status += "\n" + format(STR_C("The files beside the models of %zu of them couldn't be written: the embankment won't come back when these are deleted"), unkept);
	WriteLog("Editor: from the map - " + m_status);
}

void MapImport::renderTracks()
{
	if (false == ImGui::CollapsingHeader(STR_C("Tracks##frommap"), ImGuiTreeNodeFlags_DefaultOpen))
		return;
	if (m_tracks.empty())
	{
		if (m_ready)
			ImGui::TextDisabled("%s", STR_C("None in the area"));
		return;
	}
	double length{0.0};
	for (auto const &track : m_tracks)
		length += lengthOf(track.parts.front());
	ImGui::Text(STR_C("%.2f km of tracks"), length / 1000.0);
	if (ImGui::Button(STR_C("Design the tracks...")))
		m_status = m_editor.layTracks(m_tracks, boxOf(m_readFor, m_origin, 0.0));
	item_tooltip("Hands the tracks of the area over to the window which designs them by the norms: there they're looked at and laid. It makes no switches");
}

void MapImport::remark(std::string Text, glm::dvec2 const &At)
{
	// told once of a place, however many roads it's true of
	if (std::ranges::none_of(m_remarks, [&Text, &At](Remark const &Other) { return Other.text == Text && glm::distance(Other.at, At) < 1.0; }))
		m_remarks.emplace_back(std::move(Text), At);
}

void MapImport::renderRemarks()
{
	if (working())
	{
		auto all{m_watersAll};
		auto left{m_watering.size()};
		if (m_laying.has_value())
		{
			all = m_laying->all;
			left = m_laying->waiting.size();
		}
		else if (m_planting.has_value())
		{
			all = m_planting->all;
			left = m_planting->waiting.size();
		}
		ImGui::ProgressBar(1.0f - static_cast<float>(left) / static_cast<float>(std::max<std::size_t>(all, 1)), ImVec2(-FLT_MIN, 0.0f));
		// what's done already stays, to be taken back or not
		if (ImGui::SmallButton(STR_C("Stop##map")))
		{
			if (m_laying.has_value())
				m_laying->waiting.clear();
			else if (false == m_planting.has_value())
				m_watering.clear();
			else
			{
				m_planting->all -= m_planting->waiting.size();
				m_planting->waiting.clear();
			}
		}
	}
	if (false == m_status.empty())
		ImGui::TextWrapped("%s", m_status.c_str());
	if (m_remarks.empty())
		return;
	ImGui::Text(STR_C("To look at (%zu), a click takes the camera there:"), m_remarks.size());
	ImGui::BeginChild("##remarks", ImVec2(0.0f, ImGui::GetTextLineHeightWithSpacing() * static_cast<float>(std::min<std::size_t>(m_remarks.size(), 8) + 1)), true);
	ImGuiListClipper clipper;
	clipper.Begin(static_cast<int>(m_remarks.size()));
	while (clipper.Step())
		for (auto index{clipper.DisplayStart}; index < clipper.DisplayEnd; ++index)
		{
			auto const &remark{m_remarks[static_cast<std::size_t>(index)]};
			ImGui::PushID(index);
			if (ImGui::Selectable(remark.text.c_str()))
			{
				auto height{0.0};
				m_editor.height(remark.at, true, height);
				m_editor.lookAt({remark.at.x, height, remark.at.y});
			}
			ImGui::PopID();
		}
	ImGui::EndChild();
}

void MapImport::loadPools()
{
	if (false == m_pools.empty())
		return;
	// how dense they come to start with is a guess to be set by the eye, not a measure of a real forest
	using enum Form;
	m_pools = {{"las", STRN("Forest"), {}, 300.0f, 3.0f, 5.0f},
	           {"zagajnik", STRN("Young forest"), {}, 500.0f, 2.0f, 5.0f},
	           {"zadrzewienie", STRN("Trees outside the forest"), {}, 120.0f, 4.0f, 5.0f},
	           {"krzewy", STRN("Bushes"), {}, 300.0f, 1.5f, 3.0f},
	           {"rzedy drzew", STRN("Rows of trees"), {}, 0.0f, 8.0f, 2.0f, lines},
	           {"zywoploty", STRN("Hedges"), {}, 0.0f, 1.5f, 1.5f, lines},
	           {"drzewa", STRN("Single trees"), {}, 1.0f, 4.0f, 2.0f, points},
	           {"kepy krzewow", STRN("Clumps of bushes"), {}, 5.0f, 1.5f, 1.5f, points},
	           {"sady", STRN("Orchards"), {}, 5.0f, 4.0f, 3.0f, orchards},
	           {"dzialki", STRN("Allotments"), {}, 10.0f, 10.0f, 3.0f, orchards},
	           {"szkolki", STRN("Nurseries and plantations"), {}, 2.0f, 1.5f, 3.0f, orchards}};
	for (auto &pool : m_pools)
		if (auto const kept{EditorSettings.vegetation_pools().find(pool.kind)}; kept != EditorSettings.vegetation_pools().end())
		{
			auto const &[source, set, density, spacing, clearance]{kept->second};
			pool.models = {.kind = static_cast<model_set_ref::source>(std::clamp(source, 0, 2)), .id = set};
			pool.density = density;
			pool.spacing = spacing;
			pool.clearance = clearance;
		}
}

void MapImport::keepPools() const
{
	for (auto const &pool : m_pools)
		EditorSettings.vegetation_pools()[pool.kind] = {static_cast<int>(pool.models.kind), pool.models.id, pool.density, pool.spacing, pool.clearance};
	EditorSettings.save();
}

// the area chosen for a test, by one of the words area, drag and whole; nothing for the other words
void MapImport::selftestArea(std::string_view const What, std::istringstream &Words)
{
	if (What == "area")
	{
		// two corners in the world (x, z), or none: the chunk under the camera
		Rectangle drawn;
		choose(Words >> drawn.first.x >> drawn.first.y >> drawn.second.x >> drawn.second.y ? Scope::drawn : Scope::chunk);
		if (m_scope == Scope::drawn)
			m_drawn = drawn;
	}
	else if (What == "drag")
	{
		// as the left button draws the area from one place to another
		glm::dvec2 from{0.0};
		glm::dvec2 to{0.0};
		Words >> from.x >> from.y >> to.x >> to.y;
		choose(Scope::drawn);
		m_drawing = true;
		Click(from, true);
		Click(to, false);
	}
	else if (What == "whole")
	{
		// a number: no more chunks than it, the nearest ones to the camera
		choose(Scope::whole);
		auto most{m_chunks.size()};
		Words >> most;
		if (most > 0 && most < m_chunks.size())
		{
			auto const camera{m_editor.cameraPosition()};
			std::ranges::sort(m_chunks, {}, [&camera](heightmap::chunk_key const &Key) { return glm::distance(heightmap::chunk_corner(Key) + 0.5 * heightmap::chunk_size, glm::dvec2{camera.x, camera.z}); });
			m_chunks.resize(most);
		}
	}
}

void MapImport::selftestState() const
{
	for (auto const &pool : m_pools)
		WriteLog(std::format("SELFTEST frommap {} {:.2f}, {} models", pool.kind, sizeOfAll(pool), m_editor.modelsOf(pool.models)));
	WriteLog(std::format("SELFTEST frommap bridges {}", m_bridges.size()));
	WriteLog(std::format("SELFTEST frommap ponds {} streams {}", std::ranges::distance(m_ponds | std::views::join), std::ranges::count_if(m_streams | std::views::join, [this](geo_data::Feature const &Stream) { return streamWanted(Stream); })));
	for (auto const &remark : m_remarks)
		WriteLog(std::format("SELFTEST frommap remark {:.1f} {:.1f} {}", remark.at.x, remark.at.y, remark.text));
}

// what the areas are planted with, by one of the words set and plant; nothing for the other words
void MapImport::selftestPools(std::string_view const What, std::istringstream &Words)
{
	if (What == "set" && m_pools.size() > 3)
	{
		// the group of the node bank every kind is planted with
		int group{0};
		Words >> group;
		for (auto &pool : m_pools)
			pool.models = {.kind = model_set_ref::source::nodebank, .id = group};
	}
	else if (What == "plant" && m_ready)
	{
		std::string kind;
		std::getline(Words >> std::ws, kind);
		if (auto const pool{std::ranges::find(m_pools, std::string_view{kind}, [](Pool const &Of) { return std::string_view{Of.kind}; })}; pool != m_pools.end())
			fillWith(*pool);
	}
}

// what was read laid in the scenery, by one of the words roads, water, bridges and tracks; nothing for the other words
void MapImport::selftestLaying(std::string_view const What, std::istringstream &Words)
{
	if (false == m_ready)
		return;
	if (What == "roads")
		startLaying();
	else if (What == "water")
	{
		std::string kind;
		Words >> kind;
		makeWaters(kind == "streams");
	}
	else if (What == "bridges")
		putBridges();
	else if (What == "tracks")
		m_status = m_editor.layTracks(m_tracks, boxOf(m_readFor, m_origin, 0.0));
}

editor_selftest_result MapImport::selftest(std::string const &Command, std::istringstream &Words)
{
	if (Command != "frommap")
		return editor_selftest_result::unhandled;
	std::string what;
	Words >> what;
	loadPools();
	selftestArea(what, Words);
	selftestPools(what, Words);
	selftestLaying(what, Words);
	if (what == "read")
	{
		m_asked = true;
		if (auto const wanted{area()}; wanted.has_value() && trouble().empty())
			startReading(*wanted);
	}
	else if (what == "pick")
	{
		// every road, or the ones paved or not
		std::string which;
		Words >> which;
		for (auto &road : m_roads)
			road.wanted = which == "all" || road.about.paved == (which == "paved");
	}
	else if (what == "wait" && busy())
		return editor_selftest_result::again;
	WriteLog(std::format(R"(SELFTEST frommap {}: trouble "{}" ready {} roads {} groups {} tracks {} remarks {} status "{}" error "{}")", what, trouble(), m_ready, m_roads.size(), m_groups.size(), m_tracks.size(), m_remarks.size(), m_status, m_error));
	if (what == "state")
		selftestState();
	return editor_selftest_result::handled;
}
