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
#include "editor/editorHttp.hpp"
#include "editor/editorGeometry.hpp"
#include "editor/editorGeoTiff.hpp"
#include "utilities/Logs.h"
#include "utilities/translation.h"
#include "utilities/utilities.h"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <format>
#include <fstream>
#include <iterator>
#include <limits>
#include <sstream>

namespace
{

namespace fs = std::filesystem;

static_assert(editor_sheets::square_side == editor_nmt::square_size, "the sheets are listed for the squares made of them");

// the model at 1 m of the WCS service of geoportal.gov.pl; the name of the model is read from its capabilities
char const *const service{"https://mapy.geoportal.gov.pl/wss/service/PZGIK/NMT/GRID1/WCS/DigitalTerrainModelFormatTIFF"};
char const *const fallback_coverage{"DTM_PL-KRON86-NH_TIFF"};
char const *const game_cache_folder{"editor/cache/nmt/grid1"}; // in the game folder: older builds kept the squares there
int constexpr worker_count{4}; // the service is quick, but isn't to be hammered
int constexpr area_worker_count{3}; // of them at most on the download area: the terrain under the track laid never waits for it
// squares along a side of the block of the download area one request brings: 16 squares come in about three times the time of one
int constexpr area_block{4};
std::size_t constexpr grids_kept{4}; // sheets in the memory, some 20 MB each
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

// the sheets as they came, whatever survey they're in
fs::path sheet_file(std::string const &File)
{
	return cache_root().parent_path() / "sheets" / File;
}

bool read_file(fs::path const &Path, std::vector<std::uint8_t> &Out)
{
	// read whole, not a character at a time: a sheet is 36 MB
	std::ifstream file{Path, std::ios::binary | std::ios::ate};
	if (false == file.is_open())
		return false;
	Out.resize(static_cast<std::size_t>(std::max<std::streamoff>(0, file.tellg())));
	file.seekg(0);
	file.read(reinterpret_cast<char *>(Out.data()), static_cast<std::streamsize>(Out.size()));
	return static_cast<bool>(file);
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
	fs::rename(temporary, Path, fault);
	if (fault)
	{
		fs::remove(temporary, fault);
		return false;
	}
	return true;
}

// the name of the model among the names the capabilities of the service list: the first which says it's a terrain model
std::string coverage_of(std::string const &Capabilities)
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
		std::transform(lower.begin(), lower.end(), lower.begin(), [](unsigned char const Letter) { return static_cast<char>(std::tolower(Letter)); });
		if (lower.find("dtm") != std::string::npos || lower.find("nmt") != std::string::npos || lower.find("terrain") != std::string::npos)
			return name;
	}
	return fallback_coverage;
}

// the answer of the service for a place it has no model of
bool outside_model(std::vector<std::uint8_t> const &Data)
{
	std::string const text(Data.begin(), Data.end());
	return text.find("outside requested coverage") != std::string::npos;
}

} // namespace

editor_nmt::editor_nmt() = default;

editor_nmt::~editor_nmt()
{
	{
		std::lock_guard<std::mutex> lock{m_mutex};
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
	std::lock_guard<std::mutex> lock{m_mutex};
	m_north = North;
	m_east = East;
}

bool editor_nmt::placed() const
{
	std::lock_guard<std::mutex> lock{m_mutex};
	return m_north != 0.0 || m_east != 0.0;
}

editor_nmt::key editor_nmt::key_of(double const East, double const North) const
{
	return {static_cast<int>(std::floor(East / square_size)), static_cast<int>(std::floor(North / square_size))};
}

bool editor_nmt::height(double const X, double const Z, double &Height) const
{
	std::shared_ptr<square const> found;
	double east, north;
	{
		std::lock_guard<std::mutex> lock{m_mutex};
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
	float const corners[4]{at(c0, r0), at(c0 + 1, r0), at(c0, r0 + 1), at(c0 + 1, r0 + 1)};
	if (std::all_of(std::begin(corners), std::end(corners), [](float const Value) { return std::isfinite(Value) && Value > no_data; }))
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
		std::lock_guard<std::mutex> lock{m_mutex};
		auto const low{key_of(m_east - Max.x, m_north + Min.y)};
		auto const high{key_of(m_east - Min.x, m_north + Max.y)};
		auto const middle{key_of(m_east - 0.5 * (Min.x + Max.x), m_north + 0.5 * (Min.y + Max.y))};
		auto const now{seconds()};
		for (auto e = low.first; e <= high.first; ++e)
			for (auto n = low.second; n <= high.second; ++n)
			{
				key const square{e, n};
				if (auto const found{m_squares.find(square)}; found != m_squares.end())
				{
					if (false == found->second->failed || found->second->outside || now - found->second->failed_at < retry_after)
						continue;
					m_squares.erase(found);
				}
				all = false;
				if (false == m_queued.contains(square))
					wanted.push_back(square);
			}
		std::sort(wanted.begin(), wanted.end(), [&](key const &Left, key const &Right) {
			auto const distance = [&](key const &Square) { return std::abs(Square.first - middle.first) + std::abs(Square.second - middle.second); };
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
	return cache_root() / (std::to_string(Key.first) + "_" + std::to_string(Key.second) + ".tif");
}

void editor_nmt::prefetch(std::vector<glm::dvec2> const &Polygon)
{
	auto const squares{can_download() ? geometry::squares_in(Polygon, square_size) : std::vector<key>{}};
	{
		std::scoped_lock lock{m_mutex};
		m_area.set(squares);
		if (false == squares.empty())
			start_workers();
	}
	m_wake.notify_all();
}

void editor_nmt::prefetch_paused(bool const Paused)
{
	{
		std::scoped_lock lock{m_mutex};
		m_prefetch_paused = Paused;
	}
	m_wake.notify_all();
}

void editor_nmt::prefetch_focus(glm::dvec2 const &Puwg)
{
	std::scoped_lock lock{m_mutex};
	m_area_focus = key_of(Puwg.x, Puwg.y);
}

void editor_nmt::prefetch_retry()
{
	{
		std::scoped_lock lock{m_mutex};
		m_area.retry();
	}
	m_wake.notify_all();
}

editor_download::progress editor_nmt::prefetched() const
{
	std::scoped_lock lock{m_mutex};
	return m_area.state(seconds());
}

std::size_t editor_nmt::waiting() const
{
	std::lock_guard<std::mutex> lock{m_mutex};
	return m_queued.size();
}

bool editor_nmt::retrying(glm::dvec2 const &Min, glm::dvec2 const &Max) const
{
	std::lock_guard<std::mutex> lock{m_mutex};
	auto const low{key_of(m_east - Max.x, m_north + Min.y)};
	auto const high{key_of(m_east - Min.x, m_north + Max.y)};
	for (auto e = low.first; e <= high.first; ++e)
		for (auto n = low.second; n <= high.second; ++n)
			if (auto const found{m_squares.find({e, n})}; found != m_squares.end() && found->second->failed && false == found->second->outside)
				return true;
	return false;
}

void editor_nmt::retry()
{
	std::lock_guard<std::mutex> lock{m_mutex};
	std::erase_if(m_squares, [](auto const &Square) { return Square.second->failed && false == Square.second->outside; });
}

void editor_nmt::cancel()
{
	std::lock_guard<std::mutex> lock{m_mutex};
	for (auto const &square : m_queue)
		m_queued.erase(square);
	m_queue.clear();
}

std::string editor_nmt::error(bool *Again) const
{
	std::lock_guard<std::mutex> lock{m_mutex};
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
	std::lock_guard<std::mutex> lock{m_mutex};
	m_queue.clear();
	m_queued.clear();
	m_squares.clear();
}

bool editor_nmt::next(key &Square, editor_download::ticket &Area)
{
	std::unique_lock lock{m_mutex};
	auto const area_ready = [this]() { return false == m_prefetch_paused && m_area_workers < area_worker_count && (m_model.name.empty() || m_model.survey != nullptr) && m_area.ready(seconds()); };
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
			Area = m_area.take(m_area_focus, m_model.name.empty() ? area_block : 1, seconds());
		if (false == Area.squares.empty())
		{
			++m_area_workers;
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
		if (false == area.squares.empty())
		{
			fetch_area(client, area);
			{
				std::scoped_lock lock{m_mutex};
				--m_area_workers;
			}
			m_wake.notify_all();
			continue;
		}
		std::uint32_t count{0};
		{
			std::scoped_lock lock{m_mutex};
			count = m_model.count;
		}
		// another survey chosen meanwhile: given up
		auto const superseded = [this, count]() {
			std::scoped_lock lock{m_mutex};
			return m_stop || count != m_model.count;
		};
		auto fetched{fetch(client, square, superseded)};
		std::scoped_lock lock{m_mutex};
		if (count != m_model.count || false == m_queued.contains(square))
			continue; // cleared meanwhile
		m_queued.erase(square);
		m_squares[square] = std::move(fetched);
	}
}

void editor_nmt::fetch_area(editor_http::client &Client, editor_download::ticket const &Ticket)
{
	// given up as soon as another area is drawn, or none is to be downloaded any more
	auto const stop = [this, &Ticket]() {
		std::scoped_lock lock{m_mutex};
		return m_stop || Ticket.generation != m_area.generation();
	};
	model chosen;
	{
		std::scoped_lock lock{m_mutex};
		chosen = m_model;
	}
	std::vector<key> missing;
	for (auto const &key : Ticket.squares)
	{
		std::error_code fault;
		if (fs::exists(stored_file(chosen, key), fault))
		{
			std::scoped_lock lock{m_mutex};
			m_area.report(Ticket, key, editor_download::outcome::stored, seconds());
		}
		else if (false == chosen.name.empty() || fs::exists(fs::path{game_cache_folder} / file_of(key).filename(), fault))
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
				m_area.report(Ticket, key, result == block::stored ? editor_download::outcome::stored : editor_download::outcome::failed, seconds(), error);
			if (result == block::failed)
				m_area.request_failed(Ticket, seconds());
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
		m_area.report(Ticket, Key, stored, seconds());
	else if (square->outside)
		m_area.report(Ticket, Key, nothing, seconds());
	else
	{
		m_area.report(Ticket, Key, failed, seconds(), square->error);
		m_area.request_failed(Ticket, seconds());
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
	auto const came{download(Client, {low.first * side - border, low.second * side - border}, size, data, Error, Stop) && editor_geotiff::read(data, whole, no_data - 1.f)};
	if (false == came || whole.width != size.x || whole.height != size.y)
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

std::string editor_nmt::coverage(editor_http::client &Client, editor_http::stop_check const &Stop)
{
	{
		std::scoped_lock lock{m_mutex};
		if (false == m_coverage.empty())
			return m_coverage;
	}
	std::vector<std::uint8_t> capabilities;
	std::string unused;
	// for this request only: the capabilities are asked for again with the next one
	if (false == Client.get(std::string{service} + "?SERVICE=WCS&VERSION=1.0.0&REQUEST=GetCapabilities", capabilities, unused, Stop))
		return fallback_coverage;
	auto const result{coverage_of(std::string(capabilities.begin(), capabilities.end()))};
	std::scoped_lock lock{m_mutex};
	m_coverage = result;
	return result;
}

bool editor_nmt::download(editor_http::client &Client, glm::ivec2 const &Corner, glm::ivec2 const &Size, std::vector<std::uint8_t> &Data, std::string &Error, editor_http::stop_check const &Stop)
{
	auto const url{std::format("{}?SERVICE=WCS&VERSION=1.0.0&REQUEST=GetCoverage&COVERAGE={}&CRS=EPSG:2180&RESPONSE_CRS=EPSG:2180&BBOX={},{},{},{}&WIDTH={}&HEIGHT={}&FORMAT=GEOTIFF", service, coverage(Client, Stop), Corner.x, Corner.y,
	                           Corner.x + Size.x, Corner.y + Size.y, Size.x, Size.y)};
	return Client.get(url, Data, Error, Stop);
}

void editor_nmt::survey(std::string_view const Name, std::shared_ptr<editor_sheets::survey const> const &Survey)
{
	sheet_states states;
	if (Survey != nullptr)
		for (auto const &item : Survey->sheets)
		{
			std::error_code fault;
			states[item.file()] = fs::exists(sheet_file(item.file()), fault) ? sheet_state::stored : sheet_state::waiting;
		}
	{
		std::scoped_lock lock{m_mutex};
		++m_model.count;
		m_model.name = Name;
		m_model.survey = Survey;
		m_sheets = std::move(states);
		m_grids.clear();
		m_queue.clear();
		m_queued.clear();
		m_squares.clear();
	}
	m_wake.notify_all();
}

std::string editor_nmt::survey_name() const
{
	std::scoped_lock lock{m_mutex};
	return m_model.name;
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
		// as height(), between the middles of the pixels
		auto const column{std::clamp((at.x - grid.east) / grid.pixel - 0.5, 0.0, grid.width - 1.001)};
		auto const row{std::clamp((grid.north - at.y) / grid.pixel - 0.5, 0.0, grid.height - 1.001)};
		auto const c{static_cast<int>(column)};
		auto const r{static_cast<int>(row)};
		auto const value = [&grid, c, r](int const Dc, int const Dr) { return static_cast<double>(grid.heights[static_cast<std::size_t>(r + Dr) * grid.width + c + Dc]); };
		if (std::min({value(0, 0), value(1, 0), value(0, 1), value(1, 1)}) <= no_data)
			continue;
		auto const difference{point.y - std::lerp(std::lerp(value(0, 0), value(1, 0), column - c), std::lerp(value(0, 1), value(1, 1), column - c), row - r)};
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

editor_nmt::sheet_states editor_nmt::sheets() const
{
	std::scoped_lock lock{m_mutex};
	return m_sheets;
}

void editor_nmt::note_sheet(std::string_view const File, sheet_state const State)
{
	std::scoped_lock lock{m_mutex};
	if (auto const found{m_sheets.find(File)}; found != m_sheets.end())
		found->second = State;
}

std::filesystem::path editor_nmt::stored_file(model const &Model, key const &Key) const
{
	auto const file{file_of(Key)};
	return Model.name.empty() ? file : cache_root().parent_path() / ("year_" + Model.name) / file.filename();
}

std::shared_ptr<editor_sheets::grid const> editor_nmt::sheet(editor_http::client &Client, editor_sheets::sheet const &Sheet, std::string &Error, editor_http::stop_check const &Stop)
{
	auto const file{Sheet.file()};
	// the locks are never taken out of the map, so the one of the sheet stays where it is
	auto const lock_of = [this, &file]() -> std::mutex & {
		std::scoped_lock lock{m_mutex};
		return m_sheet_locks[file];
	};
	// another worker may be on it already: it's there then
	std::scoped_lock reading{lock_of()};
	{
		std::scoped_lock lock{m_mutex};
		if (auto const found{std::ranges::find(m_grids, file, [](auto const &Entry) { return Entry.first; })}; found != m_grids.end())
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
		if (false == Client.get(Sheet.url, data, Error, Stop) || false == parse())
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
	m_grids.emplace_back(file, result);
	if (m_grids.size() > grids_kept)
		m_grids.pop_front();
	return result;
}

void editor_nmt::free_sheet_first(editor_http::client &Client, model const &Model, std::span<editor_sheets::sheet> const Needed, editor_http::stop_check const &Stop)
{
	auto const states{sheets()};
	auto const is = [&states](editor_sheets::sheet const &Sheet, sheet_state const State) {
		auto const found{states.find(Sheet.file())};
		return found != states.end() && found->second == State;
	};
	if (auto const free{std::ranges::find_if(Needed, [&is](editor_sheets::sheet const &Sheet) { return false == is(Sheet, sheet_state::running); })}; free != Needed.end())
	{
		std::iter_swap(Needed.begin(), free);
		return;
	}
	// all it needs is on its way to others: another one of the area meanwhile, rather than an idle wait. One which doesn't come is
	// told of with the square which needs it
	auto const other{std::ranges::find_if(Model.survey->sheets, [&is](editor_sheets::sheet const &Sheet) { return is(Sheet, sheet_state::waiting); })};
	if (other == Model.survey->sheets.end())
		return;
	std::string ignored;
	sheet(Client, *other, ignored, Stop);
}

void editor_nmt::lay_sheet(editor_sheets::sheet const &Sheet, editor_sheets::grid const &Grid, square &Into)
{
	auto const lowered{Sheet.evrf ? editor_sheets::evrf_over_kron : 0.f};
	for (int row = 0; row < Into.height; ++row)
		for (int column = 0; column < Into.width; ++column)
		{
			auto &height{Into.heights[static_cast<std::size_t>(row) * Into.width + column]};
			// the values lie in the middles of the pixels
			auto const at{editor_sheets::in_system(Sheet, {Into.east + (column + 0.5) * Into.pixel, Into.north - (row + 0.5) * Into.pixel})};
			if (float value; height <= no_data && Grid.at(at.x, at.y, value))
				height = value - lowered;
		}
}

void editor_nmt::fill_gaps(square const &From, square &Into)
{
	for (int row = 0; row < Into.height; ++row)
		for (int column = 0; column < Into.width; ++column)
			if (auto &height{Into.heights[static_cast<std::size_t>(row) * Into.width + column]}; height <= no_data)
			{
				auto const x{std::clamp(static_cast<int>((Into.east + (column + 0.5) * Into.pixel - From.east) / From.pixel), 0, From.width - 1)};
				auto const y{std::clamp(static_cast<int>((From.north - Into.north + (row + 0.5) * Into.pixel) / From.pixel), 0, From.height - 1)};
				height = From.heights[static_cast<std::size_t>(y) * From.width + x];
			}
}

std::shared_ptr<editor_nmt::square const> editor_nmt::fetch_survey(editor_http::client &Client, model const &Model, key const &Key, editor_http::stop_check const &Stop)
{
	auto result{std::make_shared<square>()};
	auto const file{stored_file(Model, Key)};
	std::vector<std::uint8_t> data;
	if (read_file(file, data) && editor_geotiff::read(data, *result, no_data - 1.f))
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
	auto const failed = [&result](std::string_view const Error) {
		result->failed = true;
		result->error = Error;
		result->failed_at = seconds();
		return result;
	};
	if (Model.survey == nullptr)
		return failed(STRN("The index of the terrain sheets isn't read yet"));
	// away from the area nobody knows what sheets there are: the ground of the service, not kept as the one of the year
	if (false == std::ranges::binary_search(Model.survey->squares, Key))
		return fetch_service(Client, Key, Stop);
	glm::dvec2 const low{result->east, result->north - pixels * cell};
	auto const high{low + glm::dvec2{pixels * cell}};
	std::vector<editor_sheets::sheet> needed;
	for (auto const *sheets : {&Model.survey->sheets, &Model.survey->beside})
		std::ranges::copy_if(*sheets, std::back_inserter(needed), [&low, &high](editor_sheets::sheet const &Sheet) { return Sheet.touches(low, high); });
	// the sheets no other worker is downloading first, each looked at as its turn comes: waiting for the same one, they came one at a time
	for (std::size_t i = 0; i < needed.size(); ++i)
	{
		free_sheet_first(Client, Model, std::span{needed}.subspan(i), Stop);
		std::string error;
		auto const grid{sheet(Client, needed[i], error, Stop)};
		if (grid == nullptr)
			return failed(error);
		lay_sheet(needed[i], *grid, *result);
	}
	// what the sheets don't cover from the model of the service, its nearest pixel
	if (std::ranges::any_of(result->heights, [](float const Value) { return Value <= no_data; }))
	{
		auto const base{fetch_service(Client, Key, Stop)};
		if (base->failed && false == base->outside)
			return failed(base->error);
		if (false == base->failed)
			fill_gaps(*base, *result);
	}
	write_file(file, editor_geotiff::write(*result, 0, 0, pixels));
	return result;
}

std::shared_ptr<editor_nmt::square const> editor_nmt::fetch(editor_http::client &Client, key const &Key, editor_http::stop_check const &Stop)
{
	model chosen;
	{
		std::scoped_lock lock{m_mutex};
		chosen = m_model;
	}
	return chosen.name.empty() ? fetch_service(Client, Key, Stop) : fetch_survey(Client, chosen, Key, Stop);
}

std::shared_ptr<editor_nmt::square const> editor_nmt::fetch_service(editor_http::client &Client, key const &Key, editor_http::stop_check const &Stop)
{
	auto result{std::make_shared<square>()};
	std::error_code fault;
	auto const file{file_of(Key)};
	std::vector<std::uint8_t> data;
	if (read_file(file, data))
	{
		if (editor_geotiff::read(data, *result, no_data - 1.f))
			return result;
		// damaged: fetched again
		fs::remove(file, fault);
	}
	// a square an older build kept in the game folder is moved to the cache, as it's asked for
	if (auto const old{fs::path{game_cache_folder} / file.filename()}; old != file && read_file(old, data))
	{
		auto const whole{editor_geotiff::read(data, *result, no_data - 1.f)};
		if (whole)
		{
			// moved as it is when the cache is on the same disk, written there and deleted otherwise; one that can't be
			// written there stays where it is
			fs::create_directories(file.parent_path(), fault);
			fs::rename(old, file, fault);
			if (fault && write_file(file, data))
				fs::remove(old, fault);
			return result;
		}
		// damaged
		fs::remove(old, fault);
	}
	std::string error;
	if (false == can_download())
	{
		result->failed = true;
		result->outside = true;
		result->error = STRN("This build can't fetch from the internet");
		return result;
	}
	// the square with a pixel of each neighbour around it
	auto constexpr side{static_cast<int>(square_size)};
	auto constexpr pixels{side + 2 * border};
	for (int attempt = 0; attempt < 3; ++attempt)
	{
		if (download(Client, {Key.first * side - border, Key.second * side - border}, {pixels, pixels}, data, error, Stop) && editor_geotiff::read(data, *result, no_data - 1.f))
		{
			write_file(file, data);
			return result;
		}
		if (Stop())
			break;
		if (outside_model(data))
		{
			error = STRN("The place lies outside of the terrain model of Poland: check the location of the scenery");
			result->outside = true;
			break;
		}
		if (error.empty())
			error = STRN("The service gave no terrain model");
	}
	if (false == Stop())
		WriteLog(std::format("Editor: NMT square {},{} not fetched: {}", Key.first, Key.second, error), logtype::generic);
	result->failed = true;
	result->error = error;
	result->failed_at = seconds();
	return result;
}
