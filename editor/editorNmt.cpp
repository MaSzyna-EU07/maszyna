/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/editorNmt.hpp"
#include "editor/editorKruger.hpp"
#include "editor/editorHttp.hpp"
#include "editor/editorForeign.hpp"
#include "editor/editorGeometry.hpp"
#include "editor/editorGeoTiff.hpp"
#include "utilities/Logs.h"
#include "utilities/translation.h"
#include "utilities/utilities.h"

#include <format>
#include <algorithm>
#include <array>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <limits>
#include <optional>
#include <charconv>
#include <sstream>

namespace
{

namespace fs = std::filesystem;

static_assert(editor_sheets::square_side == editor_nmt::square_size, "the sheets are listed for the squares made of them");

// the model at 1 m of the WCS service of geoportal.gov.pl; the name of the model is read from its capabilities
char const *const service{"https://mapy.geoportal.gov.pl/wss/service/PZGIK/NMT/GRID1/WCS/DigitalTerrainModelFormatTIFF"};
char const *const fallback_coverage{"DTM_PL-KRON86-NH_TIFF"};
char const *const game_cache_folder{"editor/cache/nmt/grid1"}; // in the game folder: older builds kept the squares there
int constexpr worker_count{4};
int constexpr area_worker_count{3}; // of them for the download area at most: one is always there for the terrain asked for
int constexpr area_block{4}; // squares a side fetched with one request, 2002 pixels of the 4096 the service gives at most
std::size_t constexpr grids_kept{4}; // sheets of the survey in the memory, some 20 MB each
int constexpr border{1}; // pixels of the neighbouring squares fetched around a square, so the heights interpolate across its edges
float constexpr no_data{-1000.f}; // the model gives far lower values outside of the country
double constexpr retry_after{15.0}; // s, a square the service didn't give is asked for again

double seconds()
{
	return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

// among the files kept to be fetched again faster, as the orthophoto: the game folder may not be writable. Without a folder of the
// user's cache, in the game folder
fs::path cache_root()
{
	auto const root{user_cache_path("nmt")};
	return root.empty() ? fs::path{game_cache_folder} : root / "grid1";
}

// a sheet of a year as it was downloaded
fs::path sheet_file(std::string_view const Name)
{
	return cache_root().parent_path() / "sheets" / Name;
}

bool read_file(fs::path const &Path, std::vector<std::uint8_t> &Out)
{
	std::ifstream file{Path, std::ios::binary};
	if (false == file.is_open())
		return false;
	Out.assign(std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>());
	return true;
}

// written under a name of its own and renamed, so a write broken off never leaves a part of a square behind
bool write_file(fs::path const &Path, std::vector<std::uint8_t> const &Data)
{
	std::error_code fault;
	fs::create_directories(Path.parent_path(), fault);
	std::ostringstream suffix;
	suffix << ".part" << std::this_thread::get_id();
	auto temporary{Path};
	temporary += suffix.str();
	{
		std::ofstream file{temporary, std::ios::binary | std::ios::trunc};
		if (false == file.is_open())
			return false;
		file.write(reinterpret_cast<char const *>(Data.data()), static_cast<std::streamsize>(Data.size()));
		if (false == static_cast<bool>(file))
		{
			file.close();
			fs::remove(temporary, fault);
			return false;
		}
	}
	RenameHeld(temporary, Path, fault);
	if (fault)
	{
		fs::remove(temporary, fault);
		return false;
	}
	return true;
}

// the name of the model among the names the capabilities of the service list: the first which says it's a terrain model
std::string coverage_of(std::string_view const Capabilities)
{
	std::vector<std::string> names;
	for (std::size_t at{0}; (at = Capabilities.find("name>", at)) != std::string::npos;)
	{
		at += 5;
		auto const end{Capabilities.find('<', at)};
		if (end == std::string::npos)
			break;
		names.emplace_back(Capabilities.substr(at, end - at));
	}
	for (auto const &name : names)
	{
		std::string lower{name};
		std::ranges::transform(lower, lower.begin(), [](unsigned char const Letter) { return static_cast<char>(std::tolower(Letter)); });
		if (lower.find("dtm") != std::string::npos || lower.find("nmt") != std::string::npos || lower.find("terrain") != std::string::npos)
			return name;
	}
	return fallback_coverage;
}

// transverse Mercator on GRS80 (editorKruger.hpp, millimetres over the width of a zone): PUWG 1992 and the zones of PUWG 2000
// share the ellipsoid and the datum, so a point goes from one to the other through its latitude and longitude, with no shift
struct mercator
{
	double meridian; // radians
	double scale;
	double false_east;
	double false_north;
};

using editor_kruger::degree;

mercator system_of(int const Zone)
{
	if (Zone == 0)
		return {19.0 * degree, 0.9993, 500000.0, -5300000.0};
	return {3.0 * Zone * degree, 0.999923, Zone * 1000000.0 + 500000.0, 0.0};
}

// a point from one system to the other (0: PUWG 1992, 5-8: zones of PUWG 2000)
void regrid(int const From, int const To, double const East, double const North, double &OutEast, double &OutNorth)
{
	if (From == To)
	{
		OutEast = East;
		OutNorth = North;
		return;
	}
	double latitude;
	double longitude;
	editor_kruger::to_geographic(system_of(From), East, North, latitude, longitude);
	editor_kruger::to_grid(system_of(To), latitude, longitude, OutEast, OutNorth);
}

// paths are kept as UTF-8, as ImGui gives them
fs::path from_utf8(std::string_view const Text)
{
	return fs::path(std::u8string(Text.begin(), Text.end()));
}

std::string to_utf8(fs::path const &Path)
{
	auto const text{Path.u8string()};
	return std::string(text.begin(), text.end());
}

std::string lowercase(std::string Text)
{
	std::ranges::transform(Text, Text.begin(), [](unsigned char const Letter) { return static_cast<char>(std::tolower(Letter)); });
	return Text;
}

// the header of an ESRI ASCII grid: the keys and the values, up to the first number of the grid. false if it isn't one.
// Body: where the numbers begin
bool read_asc_header(std::string const &Text, std::map<std::string, double, std::less<>> &Header, std::size_t &Body)
{
	std::size_t at{0};
	while (at < Text.size())
	{
		while (at < Text.size() && std::isspace(static_cast<unsigned char>(Text[at])))
			++at;
		if (at >= Text.size() || false == std::isalpha(static_cast<unsigned char>(Text[at])))
			break;
		auto const keyend{Text.find_first_of(" \t\r\n", at)};
		if (keyend == std::string::npos)
			return false;
		auto const key{lowercase(Text.substr(at, keyend - at))};
		at = keyend;
		while (at < Text.size() && (Text[at] == ' ' || Text[at] == '\t'))
			++at;
		auto const valueend{Text.find_first_of(" \t\r\n", at)};
		auto const value{Text.substr(at, valueend == std::string::npos ? std::string::npos : valueend - at)};
		double number{0.0};
		if (auto const parsed{std::from_chars(value.data(), value.data() + value.size(), number)}; parsed.ec != std::errc{})
			return false;
		Header[key] = number;
		at = valueend == std::string::npos ? Text.size() : valueend;
	}
	Body = at;
	return Header.contains("ncols") && Header.contains("nrows") && Header.contains("cellsize") && (Header.contains("xllcorner") || Header.contains("xllcenter")) &&
	       (Header.contains("yllcorner") || Header.contains("yllcenter"));
}

// the answer of the service for a place it has no model of
bool outside_model(std::vector<std::uint8_t> const &Data)
{
	std::string const text(Data.begin(), Data.end());
	return text.find("outside requested coverage") != std::string::npos;
}

// what the square has no height for from another one of the place, its nearest pixel; they may be of different pixels
template <typename Square> void fill_missing(Square &Out, Square const &Base)
{
	for (int row = 0; row < Out.height; ++row)
		for (int column = 0; column < Out.width; ++column)
		{
			auto &height{Out.heights[static_cast<std::size_t>(row) * Out.width + column]};
			if (height > no_data)
				continue;
			auto const x{std::clamp(static_cast<int>((Out.east + (column + 0.5) * Out.pixel - Base.east) / Base.pixel), 0, Base.width - 1)};
			auto const y{std::clamp(static_cast<int>((Base.north - Out.north + (row + 0.5) * Out.pixel) / Base.pixel), 0, Base.height - 1)};
			height = Base.heights[static_cast<std::size_t>(y) * Base.width + x];
		}
}

// where the model of GUGiK has nothing (outside Poland): the heights of the other countries and the world-wide ones
// (editor_foreign), into a copy of the square; the square as it was when they have nothing either
template <typename Square>
std::shared_ptr<Square const> fill_foreign(std::shared_ptr<Square const> Square_, double const East, double const North, int const Pixels, std::string &Error,
                                           editor_http::stop_check const &Stop)
{
	editor_foreign::area const area{East, North - Pixels, East + Pixels, North};
	auto const valid = [](float const Value) { return std::isfinite(Value) && Value > no_data; };
	// along the German and Czech border the service gives exactly 0 outside the country instead of no data: such pixels are
	// filled too (a real height of exactly 0.0 is as good as never met on land; on water at sea level it stays, see below)
	auto const usable = [&](float const Value) { return valid(Value) && Value != 0.f; };
	if (bool const holes{Square_->failed || false == std::ranges::all_of(Square_->heights, usable)}; false == holes || false == editor_http::available() || false == editor_foreign::reaches(editor_foreign::kind::terrain, area))
		return Square_;
	// a square the service failed on inside the rectangle of Poland is to be asked for again, not made of the coarser ones
	// (outside the country the service gives it with no data, which is filled)
	if (Square_->failed && East > 140000.0 && East < 880000.0 && North > 120000.0 && North < 800000.0)
		return Square_;
	auto filled{std::make_shared<Square>(*Square_)};
	if (filled->failed || filled->width < 2 || filled->height < 2)
	{
		// nothing from the service: the square as it would have come
		filled->failed = false;
		filled->height = Pixels;
		filled->width = filled->height;
		filled->pixel = 1.0;
		filled->east = East;
		filled->north = North;
		filled->heights.assign(static_cast<std::size_t>(Pixels) * Pixels, no_data - 1.f);
	}
	// the zeros made holes for the other sources, remembered to be put back where none of them has a height, and never let
	// below 0 (the world model has the sea bottom: a lagoon at sea level would sink)
	auto const count{filled->heights.size()};
	std::vector<char> zero(count, 0);
	for (std::size_t i = 0; i < count; ++i)
		if (filled->heights[i] == 0.f)
		{
			zero[i] = 1;
			filled->heights[i] = no_data - 1.f;
		}
	editor_http::client client;
	std::string error;
	if (false == editor_foreign::terrain(client, {filled->east, filled->north, filled->pixel, filled->width, filled->height}, filled->heights, no_data, error, Stop))
		WriteLog(std::format("Editor: NMT square at {:f},{:f}, the other sources: {}", East, North, error), logtype::generic);
	auto const filledCount{filled->heights.size()};
	for (std::size_t i = 0; i < filledCount; ++i)
		if (zero[i])
			filled->heights[i] = valid(filled->heights[i]) ? std::max(filled->heights[i], 0.f) : 0.f;
	if (std::ranges::none_of(filled->heights, valid))
	{
		if (false == error.empty())
			Error = error;
		return Square_;
	}
	Error = error;
	return filled;
}

std::size_t constexpr kept_sheets{8}; // sheets whose heights stay read, ~25 MB each at 1 m

} // namespace

editor_nmt::editor_nmt() = default;

editor_nmt::~editor_nmt()
{
	{
		std::scoped_lock lock{m_mutex};
		m_stop = true;
		m_queue.clear();
	}
	m_wake.notify_all();
	for (auto &worker : m_workers)
		if (worker.joinable())
			worker.join();
}

bool editor_nmt::can_download()
{
	return editor_http::available();
}

void editor_nmt::place(double const North, double const East)
{
	std::scoped_lock lock{m_mutex};
	m_north = North;
	m_east = East;
	// which system a sheet is in is told by where it lands against the scenery
	if (false == m_local.folder.empty() && (m_local.indexed_north != North || m_local.indexed_east != East))
	{
		index_sheets();
		++m_model.count;
		m_queue.clear();
		m_queued.clear();
		m_squares.clear();
	}
}

void editor_nmt::local(std::string_view const Folder, double const Correction)
{
	{
		std::scoped_lock lock{m_mutex};
		if (Folder == m_local.folder && Correction == m_local.correction)
			return;
		m_local.folder = Folder;
		m_local.correction = Correction;
		m_local.sheets.clear();
		m_local.status.clear();
		if (false == m_local.folder.empty())
			index_sheets();
		++m_model.count;
		m_queue.clear();
		m_queued.clear();
		m_squares.clear();
	}
	std::scoped_lock lock{m_sheetmutex};
	m_sheetheights.clear();
}

bool editor_nmt::from_folder(glm::dvec2 const &Min, glm::dvec2 const &Max) const
{
	std::scoped_lock lock{m_mutex};
	glm::dvec2 const low{m_east - Max.x, m_north + Min.y};
	glm::dvec2 const high{m_east - Min.x, m_north + Max.y};
	return std::ranges::any_of(m_local.sheets, [&low, &high](sheet const &Item) { return Item.high_east > low.x && Item.low_east < high.x && Item.high_north > low.y && Item.low_north < high.y; });
}

std::string editor_nmt::local_status() const
{
	std::scoped_lock lock{m_mutex};
	return m_local.status;
}

namespace
{

std::vector<std::string> ascFiles(fs::path const &Folder)
{
	std::error_code fault;
	std::vector<std::string> files;
	auto it{fs::recursive_directory_iterator(Folder, fs::directory_options::skip_permission_denied, fault)};
	while (it != fs::recursive_directory_iterator())
	{
		if (fault)
			break;
		if (it->is_regular_file(fault) && lowercase(to_utf8(it->path().extension())) == ".asc")
			files.push_back(to_utf8(it->path()));
		it.increment(fault);
	}
	// where sheets overlap the one first by name is taken
	std::ranges::sort(files);
	return files;
}

// where a sheet may lie: one of the systems with one of the orders of the coordinates
struct SheetGuess
{
	int zone;
	bool swapped;
	double east;
	double north; // the middle in PUWG 1992
};

// the system the coordinates fit: 0 PUWG 1992, 5-8 the zones of PUWG 2000, below 0 none
int zoneOf(double const East, double const North)
{
	if (East > 0.0 && East < 1000000.0 && North > 0.0 && North < 1000000.0)
		return 0;
	if (auto const millions{static_cast<int>(std::floor(East / 1000000.0))}; millions >= 5 && millions <= 8 && North > 5000000.0 && North < 6300000.0)
		return millions;
	return -1;
}

// the system and the order of the coordinates told apart: PUWG 1992 has both under a million, PUWG 2000 has the zone in
// the millions of the easting; some tools write the northing first, as the surveyors do. of what fits, what lands
// nearest the scenery
template <typename Sheet> std::vector<SheetGuess> guessesOf(Sheet const &Item, double const X, double const Y)
{
	std::vector<SheetGuess> guesses;
	for (auto const swapped : {false, true})
	{
		auto const east{swapped ? Y : X};
		auto const north{swapped ? X : Y};
		auto const zone{zoneOf(east, north)};
		if (zone < 0)
			continue;
		double middleeast;
		double middlenorth;
		regrid(zone, 0, east + 0.5 * Item.columns * Item.cell, north + 0.5 * Item.rows * Item.cell, middleeast, middlenorth);
		guesses.emplace_back(zone, swapped, middleeast, middlenorth);
	}
	return guesses;
}

// the extent in PUWG 1992 from its corners and the middles of its edges; a zone of 2000 turns the grid a little
template <typename Sheet> void setExtent(Sheet &Item)
{
	Item.low_north = std::numeric_limits<double>::max();
	Item.low_east = Item.low_north;
	Item.high_north = std::numeric_limits<double>::lowest();
	Item.high_east = Item.high_north;
	for (int i = 0; i <= 2; ++i)
		for (int j = 0; j <= 2; ++j)
		{
			double e;
			double n;
			regrid(Item.zone, 0, Item.east + 0.5 * i * Item.columns * Item.cell, Item.south + 0.5 * j * Item.rows * Item.cell, e, n);
			Item.low_east = std::min(Item.low_east, e);
			Item.high_east = std::max(Item.high_east, e);
			Item.low_north = std::min(Item.low_north, n);
			Item.high_north = std::max(Item.high_north, n);
		}
}

template <typename Sheet> bool readGrid(std::string const &File, Sheet &Item, double &X, double &Y)
{
	std::ifstream input{from_utf8(File), std::ios::binary};
	std::string text(4096, '\0');
	input.read(text.data(), static_cast<std::streamsize>(text.size()));
	text.resize(static_cast<std::size_t>(input.gcount()));
	std::map<std::string, double, std::less<>> header;
	if (std::size_t body; false == read_asc_header(text, header, body))
	{
		WriteLog("Editor: NMT sheet " + File + " skipped: not an ESRI ASCII grid", logtype::generic);
		return false;
	}
	Item.file = File;
	Item.cell = header["cellsize"];
	Item.columns = static_cast<int>(header["ncols"]);
	Item.rows = static_cast<int>(header["nrows"]);
	if (header.contains("nodata_value"))
		Item.nodata = header["nodata_value"];
	X = header.contains("xllcorner") ? header["xllcorner"] : header["xllcenter"] - 0.5 * Item.cell;
	Y = header.contains("yllcorner") ? header["yllcorner"] : header["yllcenter"] - 0.5 * Item.cell;
	return false == (Item.cell <= 0.0 || Item.columns < 2 || Item.rows < 2);
}

} // namespace

// the sheet of the file with its place told; false if it's of no use
// NOTE: called with m_mutex held
bool editor_nmt::place_sheet(std::string const &File, sheet &Item) const
{
	double x;
	double y;
	if (false == readGrid(File, Item, x, y))
		return false;
	auto const guesses{guessesOf(Item, x, y)};
	if (guesses.empty())
	{
		WriteLog("Editor: NMT sheet " + File + " skipped: its coordinates are neither PUWG 1992 nor PUWG 2000", logtype::generic);
		return false;
	}
	auto best{guesses.front()};
	if (m_north != 0.0 || m_east != 0.0)
		for (auto const &other : guesses)
			if (std::hypot(other.east - m_east, other.north - m_north) < std::hypot(best.east - m_east, best.north - m_north))
				best = other;
	Item.zone = best.zone;
	Item.east = best.swapped ? y : x;
	Item.south = best.swapped ? x : y;
	setExtent(Item);
	return true;
}

// NOTE: called with m_mutex held
void editor_nmt::index_sheets()
{
	m_local.sheets.clear();
	m_local.indexed_north = m_north;
	m_local.indexed_east = m_east;
	if (std::error_code fault; false == fs::is_directory(from_utf8(m_local.folder), fault))
	{
		m_local.status = STR("The folder isn't there");
		return;
	}
	// where sheets overlap the one first by name is taken
	auto const files{ascFiles(from_utf8(m_local.folder))};
	std::array<int, 9> counts{};
	std::size_t skipped{0};
	for (auto const &file : files)
	{
		sheet item;
		if (false == place_sheet(file, item))
		{
			++skipped;
			continue;
		}
		++counts[item.zone];
		m_local.sheets.push_back(std::move(item));
	}
	std::ostringstream status;
	status << STR("Sheets") << ": " << m_local.sheets.size() << " (PUWG 1992: " << counts[0];
	for (int zone = 5; zone <= 8; ++zone)
		if (counts[zone] > 0)
			status << ", PUWG 2000/" << zone << ": " << counts[zone];
	status << ")";
	if (skipped > 0)
		status << ", " << STR("skipped") << ": " << skipped;
	m_local.status = status.str();
	WriteLog("Editor: NMT sheets in " + m_local.folder + " - " + m_local.status, logtype::generic);
}

namespace
{

// the numbers of the text into the heights in turn, up to the end of the text or to what is no number; those of no data are left
void readHeights(char const *Cursor, char const *const End, double const Nodata, std::vector<float> &Heights)
{
	for (auto &value : Heights)
	{
		while (Cursor < End && (*Cursor == ' ' || *Cursor == '\t' || *Cursor == '\r' || *Cursor == '\n'))
			++Cursor;
		if (Cursor >= End)
			return;
		double number;
		auto const parsed{std::from_chars(Cursor, End, number)};
		if (parsed.ec != std::errc{})
			return;
		Cursor = parsed.ptr;
		if (std::abs(number - Nodata) > 1e-3)
			value = static_cast<float>(number);
	}
}

} // namespace

std::shared_ptr<std::vector<float> const> editor_nmt::sheet_heights(sheet const &Sheet)
{
	std::scoped_lock lock{m_sheetmutex};
	for (auto it{m_sheetheights.begin()}; it != m_sheetheights.end(); ++it)
		if (it->first == Sheet.file)
		{
			// the one read last goes to the front, the rest stay in their order
			std::rotate(m_sheetheights.begin(), it, std::next(it));
			return m_sheetheights.front().second;
		}
	std::ifstream input{from_utf8(Sheet.file), std::ios::binary};
	if (false == input.is_open())
		return nullptr;
	std::string text{std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>()};
	std::map<std::string, double, std::less<>> header;
	std::size_t at;
	if (false == read_asc_header(text, header, at))
		return nullptr;
	auto heights{std::make_shared<std::vector<float>>(static_cast<std::size_t>(Sheet.columns) * Sheet.rows, no_data - 1.f)};
	readHeights(text.data() + at, text.data() + text.size(), Sheet.nodata, *heights);
	m_sheetheights.emplace_front(Sheet.file, heights);
	while (m_sheetheights.size() > kept_sheets)
		m_sheetheights.pop_back();
	return heights;
}

namespace
{

// the places of the pixels of a square in the system of a sheet, worked out exactly on a coarse net and between its knots along
// straight lines: over 50 m the turn of a zone of 2000 against 1992 bends nothing
struct PlaceNet
{
	static int constexpr knots{50};
	int pixels;
	int net;
	std::vector<glm::dvec2> places;

	PlaceNet(int const Zone, double const East, double const North, int const Pixels) : pixels{Pixels}, net{Pixels / knots + 2}, places(static_cast<std::size_t>(net) * net)
	{
		for (int j = 0; j < net; ++j)
			for (int i = 0; i < net; ++i)
				regrid(0, Zone, East + std::min(i * knots, pixels), North - std::min(j * knots, pixels), places[j * net + i].x, places[j * net + i].y);
	}

	// the middle of the pixel on the net
	glm::dvec2 at(int const Column, int const Row) const
	{
		auto const u{(Column + 0.5) / knots};
		auto const v{(Row + 0.5) / knots};
		auto const i{std::min(static_cast<int>(u), net - 2)};
		auto const j{std::min(static_cast<int>(v), net - 2)};
		// the knots lie every 50 px but the last one at the edge
		auto const spanu{std::min((i + 1) * knots, pixels) - i * knots};
		auto const spanv{std::min((j + 1) * knots, pixels) - j * knots};
		auto const fu{(Column + 0.5 - i * knots) / spanu};
		auto const fv{(Row + 0.5 - j * knots) / spanv};
		return (places[j * net + i] * (1.0 - fu) + places[j * net + i + 1] * fu) * (1.0 - fv) + (places[(j + 1) * net + i] * (1.0 - fu) + places[(j + 1) * net + i + 1] * fu) * fv;
	}
};

// the height of the sheet at the place in its system; nothing out of it or where it has none
template <typename Sheet> std::optional<float> sheetHeight(Sheet const &Item, std::vector<float> const &Heights, glm::dvec2 const &Place)
{
	auto const at = [&Item, &Heights](int const C, int const R) { return Heights[static_cast<std::size_t>(R) * Item.columns + C]; };
	auto const top{Item.south + Item.rows * Item.cell};
	auto const c{(Place.x - Item.east) / Item.cell - 0.5};
	auto const r{(top - Place.y) / Item.cell - 0.5};
	if (c < -0.5 || r < -0.5 || c > Item.columns - 0.5 || r > Item.rows - 0.5)
		return std::nullopt;
	auto const c0{std::clamp(static_cast<int>(std::floor(c)), 0, Item.columns - 2)};
	auto const r0{std::clamp(static_cast<int>(std::floor(r)), 0, Item.rows - 2)};
	auto const fc{std::clamp(c - c0, 0.0, 1.0)};
	auto const fr{std::clamp(r - r0, 0.0, 1.0)};
	std::array<float, 4> const corners{at(c0, r0), at(c0 + 1, r0), at(c0, r0 + 1), at(c0 + 1, r0 + 1)};
	if (std::ranges::all_of(corners, [](float const Value) { return Value > no_data; }))
		return static_cast<float>((corners[0] * (1.0 - fc) + corners[1] * fc) * (1.0 - fr) + (corners[2] * (1.0 - fc) + corners[3] * fc) * fr);
	auto const value{corners[(fr > 0.5 ? 2 : 0) + (fc > 0.5 ? 1 : 0)]};
	if (value <= no_data)
		return std::nullopt;
	return value;
}

// the pixels of the square not filled yet from the sheet; true if it has a height for any of them
template <typename Square, typename Sheet> bool fillFrom(Square &Out, std::vector<char> &Filled, Sheet const &Item, std::vector<float> const &Heights, double const Correction)
{
	PlaceNet const net{Item.zone, Out.east, Out.north, Out.width};
	int const rows{Out.height};
	int const columns{Out.width};
	bool any{false};
	for (int row = 0; row < rows; ++row)
		for (int column = 0; column < columns; ++column)
		{
			auto const index{static_cast<std::size_t>(row) * columns + column};
			if (Filled[index])
				continue;
			auto const value{sheetHeight(Item, Heights, net.at(column, row))};
			if (false == value.has_value())
				continue;
			Out.heights[index] = static_cast<float>(*value + Correction);
			Filled[index] = 1;
			any = true;
		}
	return any;
}

} // namespace

std::vector<editor_nmt::sheet> editor_nmt::folder_sheets(key const &Key) const
{
	auto const low_east{Key.first * square_size - border};
	auto const low_north{Key.second * square_size - border};
	auto const high_east{low_east + square_size + 2 * border};
	auto const high_north{low_north + square_size + 2 * border};
	std::vector<sheet> result;
	std::scoped_lock lock{m_mutex};
	std::ranges::copy_if(m_local.sheets, std::back_inserter(result),
	                     [&](sheet const &Item) { return Item.high_east > low_east && Item.low_east < high_east && Item.high_north > low_north && Item.low_north < high_north; });
	return result;
}

std::shared_ptr<editor_nmt::square> editor_nmt::fetch_local(key const &Key, bool &Missing)
{
	auto const sheets{folder_sheets(Key)};
	double correction;
	{
		std::scoped_lock lock{m_mutex};
		correction = m_local.correction;
	}
	Missing = true;
	if (sheets.empty())
		return nullptr;
	auto result{std::make_shared<square>()};
	auto const pixels{static_cast<int>(square_size) + 2 * border};
	result->height = pixels;
	result->width = result->height;
	result->pixel = 1.0;
	result->east = Key.first * square_size - border;
	result->north = Key.second * square_size - border + pixels;
	result->heights.assign(static_cast<std::size_t>(pixels) * pixels, no_data - 1.f);
	std::vector<char> filled(result->heights.size(), 0);
	bool any{false};
	for (auto const &item : sheets)
	{
		auto const heights{sheet_heights(item)};
		if (heights != nullptr && fillFrom(*result, filled, item, *heights, correction))
			any = true;
	}
	if (false == any)
		return nullptr;
	Missing = std::ranges::find(filled, 0) != filled.end();
	return result;
}

bool editor_nmt::placed() const
{
	std::scoped_lock lock{m_mutex};
	return m_north != 0.0 || m_east != 0.0;
}

editor_nmt::key editor_nmt::key_of(double const East, double const North) const
{
	return {static_cast<int>(std::floor(East / square_size)), static_cast<int>(std::floor(North / square_size))};
}

bool editor_nmt::height(double const X, double const Z, double &Height) const
{
	std::shared_ptr<square const> found;
	double east;
	double north;
	{
		std::scoped_lock lock{m_mutex};
		east = m_east - X;
		north = m_north + Z;
		auto const it{m_squares.find(key_of(east, north))};
		if (it == m_squares.end())
			return false;
		found = it->second;
	}
	auto const &grid{*found};
	if (grid.failed)
		return false;
	// the values lie in the middles of the pixels
	auto const column{(east - grid.east) / grid.pixel - 0.5};
	auto const row{(grid.north - north) / grid.pixel - 0.5};
	auto const c0{std::clamp(static_cast<int>(std::floor(column)), 0, grid.width - 2)};
	auto const r0{std::clamp(static_cast<int>(std::floor(row)), 0, grid.height - 2)};
	auto const fc{std::clamp(column - c0, 0.0, 1.0)};
	auto const fr{std::clamp(row - r0, 0.0, 1.0)};
	auto const at = [&](int const C, int const R) { return grid.heights[static_cast<std::size_t>(R) * grid.width + C]; };
	std::array<float, 4> const corners{at(c0, r0), at(c0 + 1, r0), at(c0, r0 + 1), at(c0 + 1, r0 + 1)};
	if (std::ranges::all_of(corners, [](float const Value) { return std::isfinite(Value) && Value > no_data; }))
	{
		Height = (corners[0] * (1.0 - fc) + corners[1] * fc) * (1.0 - fr) + (corners[2] * (1.0 - fc) + corners[3] * fc) * fr;
		return true;
	}
	// at the edge of the data: the nearest value there is
	auto const nearest{corners[(fr > 0.5 ? 2 : 0) + (fc > 0.5 ? 1 : 0)]};
	if (false == std::isfinite(nearest) || nearest <= no_data)
		return false;
	Height = nearest;
	return true;
}

bool editor_nmt::request(glm::dvec2 const &Min, glm::dvec2 const &Max)
{
	std::vector<key> wanted;
	bool all{true};
	{
		std::scoped_lock lock{m_mutex};
		auto const [lowEast, lowNorth]{key_of(m_east - Max.x, m_north + Min.y)};
		auto const [highEast, highNorth]{key_of(m_east - Min.x, m_north + Max.y)};
		auto const [middleEast, middleNorth]{key_of(m_east - 0.5 * (Min.x + Max.x), m_north + 0.5 * (Min.y + Max.y))};
		auto const now{seconds()};
		for (auto e = lowEast; e <= highEast; ++e)
			for (auto n = lowNorth; n <= highNorth; ++n)
			{
				key const square{e, n};
				auto const found{m_squares.find(square)};
				bool const known{found != m_squares.end()};
				if (known && (false == found->second->failed || found->second->outside || now - found->second->failed_at < retry_after))
					continue;
				if (known)
					m_squares.erase(found);
				all = false;
				if (false == m_queued.contains(square))
					wanted.push_back(square);
			}
		std::ranges::sort(wanted, [centreEast = middleEast, centreNorth = middleNorth](key const &Left, key const &Right) {
			auto const distance = [centreEast, centreNorth](key const &Square) { return std::abs(Square.first - centreEast) + std::abs(Square.second - centreNorth); };
			return distance(Left) < distance(Right);
		});
		for (auto const &square : wanted)
		{
			m_queued.insert(square);
			m_queue.push_back(square);
		}
		if (false == wanted.empty())
			start_workers();
	}
	if (false == wanted.empty())
		m_wake.notify_all();
	return all;
}

void editor_nmt::start_workers()
{
	if (m_workers.empty())
		for (int i = 0; i < worker_count; ++i)
			m_workers.emplace_back([this]() { work(); });
}

std::filesystem::path editor_nmt::file_of(key const &Key) const
{
	return cache_root() / std::format("{}_{}.tif", Key.first, Key.second);
}

void editor_nmt::prefetch(std::vector<glm::dvec2> const &Polygon)
{
	auto const squares{can_download() ? geometry::squares_in(Polygon, square_size) : std::vector<key>{}};
	{
		std::scoped_lock lock{m_mutex};
		m_prefetch.squares.set(squares);
		if (false == squares.empty())
			start_workers();
	}
	m_wake.notify_all();
}

void editor_nmt::prefetch_paused(bool const Paused)
{
	{
		std::scoped_lock lock{m_mutex};
		m_prefetch.paused = Paused;
	}
	m_wake.notify_all();
}

void editor_nmt::prefetch_focus(glm::dvec2 const &Puwg)
{
	std::scoped_lock lock{m_mutex};
	m_prefetch.focus = key_of(Puwg.x, Puwg.y);
}

void editor_nmt::prefetch_retry()
{
	{
		std::scoped_lock lock{m_mutex};
		m_prefetch.squares.retry();
	}
	m_wake.notify_all();
}

editor_download::progress editor_nmt::prefetched() const
{
	std::scoped_lock lock{m_mutex};
	return m_prefetch.squares.state(seconds());
}

std::size_t editor_nmt::waiting() const
{
	std::scoped_lock lock{m_mutex};
	return m_queued.size();
}

bool editor_nmt::retrying(glm::dvec2 const &Min, glm::dvec2 const &Max) const
{
	std::scoped_lock lock{m_mutex};
	auto const [lowEast, lowNorth]{key_of(m_east - Max.x, m_north + Min.y)};
	auto const [highEast, highNorth]{key_of(m_east - Min.x, m_north + Max.y)};
	for (auto e = lowEast; e <= highEast; ++e)
		for (auto n = lowNorth; n <= highNorth; ++n)
			if (auto const found{m_squares.find({e, n})}; found != m_squares.end() && found->second->failed && false == found->second->outside)
				return true;
	return false;
}

void editor_nmt::retry()
{
	std::scoped_lock lock{m_mutex};
	std::erase_if(m_squares, [](auto const &Square) { return Square.second->failed && false == Square.second->outside; });
}

void editor_nmt::cancel()
{
	std::scoped_lock lock{m_mutex};
	for (auto const &square : m_queue)
		m_queued.erase(square);
	m_queue.clear();
}

std::string editor_nmt::error(bool *Again) const
{
	std::scoped_lock lock{m_mutex};
	std::string result;
	bool outside{false};
	if (Again != nullptr)
		*Again = false;
	for (auto const &[key, square] : m_squares)
	{
		if (false == square->failed)
			continue;
		if (Again != nullptr && false == square->outside)
			*Again = true;
		if (result.empty() || (square->outside && false == outside))
		{
			result = square->error;
			outside = square->outside;
		}
	}
	return result;
}

void editor_nmt::clear()
{
	std::scoped_lock lock{m_mutex};
	m_queue.clear();
	m_queued.clear();
	m_squares.clear();
}

// waits for something to do: a square asked for, or squares of the download area while none is. false: the end of the work
bool editor_nmt::next(key &Square, editor_download::ticket &Area)
{
	std::unique_lock lock{m_mutex};
	auto const area_ready = [this]() {
		return false == m_prefetch.paused && m_prefetch.workers < area_worker_count && (m_model.name.empty() || m_model.survey != nullptr) && m_prefetch.squares.ready(seconds());
	};
	Area.squares.clear();
	while (false == m_stop)
	{
		if (false == m_queue.empty())
		{
			Square = m_queue.front();
			m_queue.pop_front();
			return true;
		}
		if (area_ready())
			// of a survey each square by itself: they come of its sheets, not of one request
			Area = m_prefetch.squares.take(m_prefetch.focus, m_model.name.empty() ? area_block : 1, seconds());
		if (false == Area.squares.empty())
		{
			++m_prefetch.workers;
			return true;
		}
		// looked at every second also with nobody waking it: the squares which failed come up again with time
		m_wake.wait_for(lock, std::chrono::seconds(1));
	}
	return false;
}

void editor_nmt::work()
{
	editor_http::client client{editor_http::geoportal_answer};
	key square;
	editor_download::ticket area;
	while (next(square, area))
	{
		if (area.squares.empty())
		{
			fetch_asked(client, square);
			continue;
		}
		fetch_area(client, area);
		{
			std::scoped_lock lock{m_mutex};
			--m_prefetch.workers;
		}
		m_wake.notify_all();
	}
}

editor_nmt::model editor_nmt::chosen() const
{
	std::scoped_lock lock{m_mutex};
	return m_model;
}

// a square asked for: into the memory
void editor_nmt::fetch_asked(editor_http::client &Client, key const &Key)
{
	auto const count{chosen().count};
	// another survey or another folder chosen meanwhile: given up
	auto const superseded = [this, count]() {
		std::scoped_lock lock{m_mutex};
		return m_stop || count != m_model.count;
	};
	auto fetched{fetch(Client, Key, superseded)};
	if (superseded())
		return;
	auto const pixels{static_cast<int>(square_size) + 2 * border};
	std::string error;
	fetched = fill_foreign(fetched, Key.first * square_size - border, Key.second * square_size - border + pixels, pixels, error, superseded);
	std::scoped_lock lock{m_mutex};
	if (count != m_model.count || false == m_queued.contains(Key))
		return; // cleared meanwhile
	m_queued.erase(Key);
	m_squares[Key] = std::move(fetched);
}

// squares of the download area put into the disk cache only, the files there not read
void editor_nmt::fetch_area(editor_http::client &Client, editor_download::ticket const &Ticket)
{
	// given up as soon as another area is drawn, or none is to be downloaded any more
	auto const stop = [this, &Ticket]() {
		std::scoped_lock lock{m_mutex};
		return m_stop || Ticket.generation != m_prefetch.squares.generation();
	};
	auto const model{chosen()};
	std::vector<key> missing;
	for (auto const &key : Ticket.squares)
	{
		std::error_code fault;
		if (fs::exists(stored_file(model, key), fault))
		{
			std::scoped_lock lock{m_mutex};
			m_prefetch.squares.report(Ticket, key, editor_download::outcome::stored, seconds());
		}
		else if (false == model.name.empty() || fs::exists(fs::path{game_cache_folder} / file_of(key).filename(), fault) || false == folder_sheets(key).empty())
			fetch_area_square(Client, Ticket, key, stop); // of the sheets, or kept by an older build: moved
		else
			missing.push_back(key);
	}
	if (missing.size() > 1)
	{
		std::string error;
		auto const result{fetch_block(Client, missing, error, stop)};
		if (stop())
			return;
		if (result != block::outside)
		{
			std::scoped_lock lock{m_mutex};
			for (auto const &key : missing)
				m_prefetch.squares.report(Ticket, key, result == block::stored ? editor_download::outcome::stored : editor_download::outcome::failed, seconds(), error);
			if (result == block::failed)
				m_prefetch.squares.request_failed(Ticket, seconds());
			return;
		}
	}
	// one, or some of them outside of the model: each on its own, to tell which
	for (auto const &key : missing)
	{
		if (stop())
			return;
		fetch_area_square(Client, Ticket, key, stop);
	}
}

void editor_nmt::fetch_area_square(editor_http::client &Client, editor_download::ticket const &Ticket, key const &Key, editor_http::stop_check const &Stop)
{
	using enum editor_download::outcome;
	auto const square{fetch(Client, Key, Stop)};
	if (Stop())
		return;
	std::scoped_lock lock{m_mutex};
	if (false == square->failed)
		m_prefetch.squares.report(Ticket, Key, stored, seconds());
	else if (square->outside)
		m_prefetch.squares.report(Ticket, Key, nothing, seconds());
	else
	{
		m_prefetch.squares.report(Ticket, Key, failed, seconds(), square->error);
		m_prefetch.squares.request_failed(Ticket, seconds());
	}
}

editor_nmt::block editor_nmt::fetch_block(editor_http::client &Client, std::vector<key> const &Squares, std::string &Error, editor_http::stop_check const &Stop)
{
	auto low{Squares.front()};
	auto high{low};
	for (auto const &[east, north] : Squares)
	{
		low = {std::min(low.first, east), std::min(low.second, north)};
		high = {std::max(high.first, east), std::max(high.second, north)};
	}
	auto constexpr side{static_cast<int>(square_size)};
	auto constexpr pixels{side + 2 * border};
	glm::ivec2 const size{(high.first - low.first + 1) * side + 2 * border, (high.second - low.second + 1) * side + 2 * border};
	std::vector<std::uint8_t> data;
	square whole;
	if (auto const came{download(Client, {low.first * side - border, low.second * side - border}, size, data, Error, Stop) && editor_geotiff::read(data, whole, no_data - 1.f)};
	    false == came || whole.width != size.x || whole.height != size.y)
	{
		if (outside_model(data))
			return block::outside;
		if (Error.empty())
			Error = STRN("The service gave no terrain model");
		if (false == Stop())
			WriteLog(std::format("Editor: NMT squares from {},{} not fetched: {}", low.first, low.second, Error), logtype::generic);
		return block::failed;
	}
	// the rows go from the north
	for (auto const &key : Squares)
		if (false == write_file(file_of(key), editor_geotiff::write(whole, (key.first - low.first) * side, (high.second - key.second) * side, pixels)))
		{
			Error = editor_download::not_written;
			return block::failed;
		}
	return block::stored;
}

// the sheets of the folder where they lie, else the model chosen; the edge of the sheets filled from it
std::shared_ptr<editor_nmt::square const> editor_nmt::fetch(editor_http::client &Client, key const &Key, editor_http::stop_check const &Stop)
{
	bool missing{true};
	auto local{fetch_local(Key, missing)};
	if (local == nullptr)
		return fetch_model(Client, Key, Stop);
	if (missing)
		if (auto const rest{fetch_model(Client, Key, Stop)}; false == rest->failed)
			fill_missing(*local, *rest);
	return local;
}

std::shared_ptr<editor_nmt::square const> editor_nmt::fetch_model(editor_http::client &Client, key const &Key, editor_http::stop_check const &Stop)
{
	auto const model{chosen()};
	return model.name.empty() ? fetch_service(Client, Key, Stop) : fetch_survey(Client, model, Key, Stop);
}

void editor_nmt::survey(std::string_view const Name, std::shared_ptr<editor_sheets::survey const> const &Survey)
{
	survey_sheets sheets;
	if (Survey != nullptr)
		for (auto const &item : Survey->sheets)
		{
			std::error_code fault;
			sheets.states[item.file()] = fs::exists(sheet_file(item.file()), fault) ? sheet_state::stored : sheet_state::waiting;
		}
	{
		std::scoped_lock lock{m_mutex};
		++m_model.count;
		m_model.name = Name;
		m_model.survey = Survey;
		// the locks stay: a worker may hold one
		m_survey.states = std::move(sheets.states);
		m_survey.grids.clear();
		m_queue.clear();
		m_queued.clear();
		m_squares.clear();
	}
	m_wake.notify_all();
}

std::map<std::string, editor_nmt::sheet_state, std::less<>> editor_nmt::sheets() const
{
	std::scoped_lock lock{m_mutex};
	return m_survey.states;
}

void editor_nmt::note_sheet(std::string_view const File, sheet_state const State)
{
	std::scoped_lock lock{m_mutex};
	if (auto const found{m_survey.states.find(File)}; found != m_survey.states.end())
		found->second = State;
}

std::filesystem::path editor_nmt::stored_file(model const &Model, key const &Key) const
{
	auto const file{file_of(Key)};
	return Model.name.empty() ? file : cache_root().parent_path() / ("year_" + Model.name) / file.filename();
}

namespace
{

// the height between the middles of the pixels, as editor_nmt::height() has it; none where the model has no data
template <typename Square> std::optional<double> height_between(Square const &Grid, glm::dvec2 const &At)
{
	auto const column{std::clamp((At.x - Grid.east) / Grid.pixel - 0.5, 0.0, Grid.width - 1.001)};
	auto const row{std::clamp((Grid.north - At.y) / Grid.pixel - 0.5, 0.0, Grid.height - 1.001)};
	auto const c{static_cast<int>(column)};
	auto const r{static_cast<int>(row)};
	auto const value = [&Grid, c, r](int const Dc, int const Dr) { return static_cast<double>(Grid.heights[static_cast<std::size_t>(r + Dr) * Grid.width + c + Dc]); };
	if (std::min({value(0, 0), value(1, 0), value(0, 1), value(1, 1)}) <= no_data)
		return std::nullopt;
	return std::lerp(std::lerp(value(0, 0), value(1, 0), column - c), std::lerp(value(0, 1), value(1, 1), column - c), row - r);
}

} // namespace

std::string editor_nmt::survey_name() const
{
	return chosen().name;
}

std::optional<bool> editor_nmt::service_ground(std::vector<glm::dvec3> const &Points) const
{
	double north{0.0};
	double east{0.0};
	{
		std::scoped_lock lock{m_mutex};
		north = m_north;
		east = m_east;
	}
	std::map<key, square> squares;
	double least{std::numeric_limits<double>::max()};
	double most{std::numeric_limits<double>::lowest()};
	for (auto const &point : Points)
	{
		glm::dvec2 const at{east - point.x, north + point.z};
		auto const own{key_of(at.x, at.y)};
		auto const [found, fresh]{squares.try_emplace(own)};
		auto &grid{found->second};
		if (std::vector<std::uint8_t> data; fresh && (false == read_file(file_of(own), data) || false == editor_geotiff::read(data, grid, no_data - 1.f)))
			return std::nullopt;
		auto const height{height_between(grid, at)};
		if (false == height.has_value())
			continue;
		auto const difference{point.y - *height};
		least = std::min(least, difference);
		most = std::max(most, difference);
	}
	// no point with the ground of the service under it
	if (least > most)
		return std::nullopt;
	// the heights are kept in the files in steps
	double constexpr same{0.06};
	return most - least < same;
}

std::shared_ptr<editor_sheets::grid const> editor_nmt::survey_sheet(editor_http::client &Client, editor_sheets::sheet const &Sheet, std::string &Error, editor_http::stop_check const &Stop)
{
	auto const file{Sheet.file()};
	// the locks are never taken out of the map, so the one of the sheet stays where it is
	auto const lock_of = [this, &file]() -> std::mutex & {
		std::scoped_lock lock{m_mutex};
		return m_survey.locks[file];
	};
	// another worker may be on it already: it's there then
	std::scoped_lock reading{lock_of()};
	{
		std::scoped_lock lock{m_mutex};
		if (auto const found{std::ranges::find(m_survey.grids, file, [](auto const &Entry) { return Entry.first; })}; found != m_survey.grids.end())
			return found->second;
	}
	if (Stop())
		return nullptr;
	auto const path{sheet_file(file)};
	auto result{std::make_shared<editor_sheets::grid>()};
	std::vector<std::uint8_t> data;
	auto const parse = [&data, &result]() { return editor_sheets::read({reinterpret_cast<char const *>(data.data()), data.size()}, *result); };
	if (false == read_file(path, data) || false == parse())
	{
		note_sheet(file, sheet_state::running);
		if (auto const came{Client.get(Sheet.url, data, Error, Stop)}; false == came || false == parse())
		{
			note_sheet(file, sheet_state::waiting);
			if (Error.empty())
				Error = STRN("The service gave no terrain model");
			if (false == Stop())
				WriteLog(std::format("Editor: NMT sheet {} not fetched: {}", file, Error), logtype::generic);
			return nullptr;
		}
		write_file(path, data);
	}
	note_sheet(file, sheet_state::stored);
	editor_sheets::place(Sheet, *result);
	std::scoped_lock lock{m_mutex};
	m_survey.grids.emplace_back(file, result);
	if (m_survey.grids.size() > grids_kept)
		m_survey.grids.pop_front();
	return result;
}

// the sheets no other worker is downloading first, each looked at as its turn comes: waiting for the same one, they came one at a time
void editor_nmt::free_sheet_first(editor_http::client &Client, model const &Model, std::vector<editor_sheets::sheet> &Needed, std::size_t const Index, editor_http::stop_check const &Stop)
{
	auto const states{sheets()};
	auto const is = [&states](editor_sheets::sheet const &Sheet, sheet_state const State) {
		auto const found{states.find(Sheet.file())};
		return found != states.end() && found->second == State;
	};
	auto const turn{Needed.begin() + static_cast<std::ptrdiff_t>(Index)};
	if (auto const free{std::find_if(turn, Needed.end(), [&is](editor_sheets::sheet const &Sheet) { return false == is(Sheet, sheet_state::running); })}; free != Needed.end())
	{
		std::iter_swap(turn, free);
		return;
	}
	// all it needs is on its way to others: another one of the area meanwhile, rather than an idle wait. One which doesn't come is
	// told of with the square which needs it
	if (auto const other{std::ranges::find_if(Model.survey->sheets, [&is](editor_sheets::sheet const &Sheet) { return is(Sheet, sheet_state::waiting); })}; other != Model.survey->sheets.end())
	{
		std::string ignored;
		survey_sheet(Client, *other, ignored, Stop);
	}
}

namespace
{

// the heights the square has none for yet from the sheet
template <typename Square> void lay_sheet(Square &Out, editor_sheets::sheet const &Sheet, editor_sheets::grid const &Grid)
{
	auto const lowered{Sheet.evrf ? editor_sheets::evrf_over_kron : 0.f};
	for (int row = 0; row < Out.height; ++row)
		for (int column = 0; column < Out.width; ++column)
		{
			auto &height{Out.heights[static_cast<std::size_t>(row) * Out.width + column]};
			if (height > no_data)
				continue;
			// the values lie in the middles of the pixels
			auto const at{editor_sheets::in_system(Sheet, {Out.east + (column + 0.5) * Out.pixel, Out.north - (row + 0.5) * Out.pixel})};
			if (float value; Grid.at(at.x, at.y, value))
				height = value - lowered;
		}
}

// the square with no data, for the reason; asked for again after a while
template <typename Square> std::shared_ptr<Square const> failed_square(std::shared_ptr<Square> const &Out, std::string_view const Error)
{
	Out->failed = true;
	Out->error = Error;
	Out->failed_at = seconds();
	return Out;
}

} // namespace

std::shared_ptr<editor_nmt::square const> editor_nmt::fetch_survey(editor_http::client &Client, model const &Model, key const &Key, editor_http::stop_check const &Stop)
{
	auto result{std::make_shared<square>()};
	auto const file{stored_file(Model, Key)};
	if (std::vector<std::uint8_t> data; read_file(file, data) && editor_geotiff::read(data, *result, no_data - 1.f))
		return result;
	// as fine as the sheets are, a pixel of each neighbour around it
	auto const cell{Model.survey != nullptr && Model.survey->cell <= 0.5 ? 0.5 : 1.0};
	auto const pixels{static_cast<int>(square_size / cell) + 2 * border};
	result->width = pixels;
	result->height = pixels;
	result->pixel = cell;
	result->east = Key.first * square_size - border * cell;
	result->north = (Key.second + 1) * square_size + border * cell;
	result->heights.assign(static_cast<std::size_t>(pixels) * pixels, no_data - 1.f);
	if (Model.survey == nullptr)
		return failed_square(result, STRN("The index of the terrain sheets isn't read yet"));
	// away from the area nobody knows what sheets there are: the ground of the service, not kept as the one of the year
	if (false == std::ranges::binary_search(Model.survey->squares, Key))
		return fetch_service(Client, Key, Stop);
	glm::dvec2 const low{result->east, result->north - pixels * cell};
	auto const high{low + glm::dvec2{pixels * cell}};
	std::vector<editor_sheets::sheet> needed;
	for (auto const *sheets : {&Model.survey->sheets, &Model.survey->beside})
		std::ranges::copy_if(*sheets, std::back_inserter(needed), [&low, &high](editor_sheets::sheet const &Sheet) { return Sheet.touches(low, high); });
	for (std::size_t i = 0; i < needed.size(); ++i)
	{
		free_sheet_first(Client, Model, needed, i, Stop);
		std::string error;
		auto const grid{survey_sheet(Client, needed[i], error, Stop)};
		if (grid == nullptr)
			return failed_square(result, error);
		lay_sheet(*result, needed[i], *grid);
	}
	// what the sheets don't cover from the model of the service
	if (std::ranges::any_of(result->heights, [](float const Value) { return Value <= no_data; }))
	{
		auto const base{fetch_service(Client, Key, Stop)};
		if (base->failed && false == base->outside)
			return failed_square(result, base->error);
		if (false == base->failed)
			fill_missing(*result, *base);
	}
	write_file(file, editor_geotiff::write(*result, 0, 0, pixels));
	return result;
}

namespace
{

// the square in the file, read; one damaged is deleted, to be fetched again
template <typename Square> bool readCached(fs::path const &File, Square &Out)
{
	std::vector<std::uint8_t> data;
	if (false == read_file(File, data))
		return false;
	if (editor_geotiff::read(data, Out, no_data - 1.f))
		return true;
	std::error_code fault;
	fs::remove(File, fault);
	return false;
}

// a square an older build kept in the game folder, moved to the cache as it's asked for
template <typename Square> bool readOld(fs::path const &File, Square &Out)
{
	auto const old{fs::path{game_cache_folder} / File.filename()};
	std::vector<std::uint8_t> data;
	if (old == File || false == read_file(old, data))
		return false;
	std::error_code fault;
	if (false == editor_geotiff::read(data, Out, no_data - 1.f))
	{
		// damaged
		fs::remove(old, fault);
		return false;
	}
	// moved as it is when the cache is on the same disk, written there and deleted otherwise; one that can't be
	// written there stays where it is
	fs::create_directories(File.parent_path(), fault);
	fs::rename(old, File, fault);
	if (fault && write_file(File, data))
		fs::remove(old, fault);
	return true;
}

} // namespace

// the name of the model in the service, of its capabilities
std::string editor_nmt::coverage(editor_http::client &Client, editor_http::stop_check const &Stop)
{
	{
		std::scoped_lock lock{m_mutex};
		if (false == m_coverage.empty())
			return m_coverage;
	}
	std::vector<std::uint8_t> capabilities;
	// for this request only: the capabilities are asked for again with the next one
	if (std::string unused; false == Client.get(std::string{service} + "?SERVICE=WCS&VERSION=1.0.0&REQUEST=GetCapabilities", capabilities, unused, Stop))
		return fallback_coverage;
	auto const result{coverage_of(std::string(capabilities.begin(), capabilities.end()))};
	std::scoped_lock lock{m_mutex};
	m_coverage = result;
	return result;
}

bool editor_nmt::download(editor_http::client &Client, glm::ivec2 const &Corner, glm::ivec2 const &Size, std::vector<std::uint8_t> &Data, std::string &Error, editor_http::stop_check const &Stop)
{
	auto const url{std::format("{}?SERVICE=WCS&VERSION=1.0.0&REQUEST=GetCoverage&COVERAGE={}&CRS=EPSG:2180&RESPONSE_CRS=EPSG:2180&BBOX={},{},{},{}&WIDTH={}&HEIGHT={}&FORMAT=GEOTIFF", service,
	                           coverage(Client, Stop), Corner.x, Corner.y, Corner.x + Size.x, Corner.y + Size.y, Size.x, Size.y)};
	return Client.get(url, Data, Error, Stop);
}

std::shared_ptr<editor_nmt::square const> editor_nmt::fetch_service(editor_http::client &Client, key const &Key, editor_http::stop_check const &Stop)
{
	auto result{std::make_shared<square>()};
	auto const file{file_of(Key)};
	if (readCached(file, *result) || readOld(file, *result))
		return result;
	if (false == can_download())
	{
		result->outside = true;
		return failed_square(result, STRN("This build can't fetch from the internet"));
	}
	// the square with a pixel of each neighbour around it
	auto constexpr side{static_cast<int>(square_size)};
	auto constexpr pixels{side + 2 * border};
	std::string error;
	std::vector<std::uint8_t> data;
	for (int attempt = 0; attempt < 3 && false == result->outside && false == Stop(); ++attempt)
	{
		if (download(Client, {Key.first * side - border, Key.second * side - border}, {pixels, pixels}, data, error, Stop) && editor_geotiff::read(data, *result, no_data - 1.f))
		{
			write_file(file, data);
			return result;
		}
		result->outside = outside_model(data);
		if (result->outside)
			error = STRN("The place lies outside of the terrain model of Poland: check the location of the scenery");
		else if (error.empty())
			error = STRN("The service gave no terrain model");
	}
	if (false == Stop())
		WriteLog(std::format("Editor: NMT square {},{} not fetched: {}", Key.first, Key.second, error), logtype::generic);
	return failed_square(result, error);
}
