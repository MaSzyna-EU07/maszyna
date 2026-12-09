/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/editorTreeGenX.hpp"
#include "editor/editorHttp.hpp"
#include "editor/editorOrthophoto.hpp"
#include "utilities/Logs.h"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <format>
#include <fstream>
#include <sstream>

namespace treegenx_data
{

namespace
{

// the services asked: BDOT10k for what covers the ground, the Forest Data Bank for the stands
constexpr char const *bdot_service{"https://mapy.geoportal.gov.pl/wss/service/pub/guest/kompozycja_BDOT10k_WMS/MapServer/WMSServer"};
constexpr char const *bdl_service{"https://mapserver.bdl.lasy.gov.pl/ArcGIS/services/WMS_BDL/MapServer/WMSServer"};

std::string lowered(std::string Text)
{
	std::ranges::transform(Text, Text.begin(), [](char const Character) { return Character >= 'A' && Character <= 'Z' ? static_cast<char>(Character - 'A' + 'a') : Character; });
	return Text;
}

std::string question(std::string_view const Service, std::string_view const Layers, double const East, double const North)
{
	// WMS 1.1.1: the box in EPSG:2180 as east, north, as ZIELSKO asks
	constexpr double half{5.0};
	return std::format("{}?SERVICE=WMS&VERSION=1.1.1&REQUEST=GetFeatureInfo&LAYERS={}&QUERY_LAYERS={}&SRS=EPSG:2180&BBOX={:.1f},{:.1f},{:.1f},{:.1f}"
	                   "&WIDTH=11&HEIGHT=11&X=5&Y=5&INFO_FORMAT=text/html&FEATURE_COUNT=5&STYLES=",
	                   Service, Layers, Layers, East - half, North - half, East + half, North + half);
}

char kind_letter(trees::cover const Kind)
{
	switch (Kind)
	{
	case trees::cover::forest:
		return 'f';
	case trees::cover::young:
		return 'y';
	case trees::cover::trees:
		return 't';
	case trees::cover::bushes:
		return 'b';
	case trees::cover::none:
	default:
		return '-';
	}
}

trees::cover kind_of_letter(char const Letter)
{
	switch (Letter)
	{
	case 'f':
		return trees::cover::forest;
	case 'y':
		return trees::cover::young;
	case 't':
		return trees::cover::trees;
	case 'b':
		return trees::cover::bushes;
	default:
		return trees::cover::none;
	}
}

char leaves_letter(trees::leaf_kind const Leaves)
{
	switch (Leaves)
	{
	case trees::leaf_kind::conifer:
		return 'c';
	case trees::leaf_kind::broadleaf:
		return 'b';
	case trees::leaf_kind::mixed:
		return 'm';
	case trees::leaf_kind::unknown:
	default:
		return '-';
	}
}

trees::leaf_kind leaves_of_letter(char const Letter)
{
	switch (Letter)
	{
	case 'c':
		return trees::leaf_kind::conifer;
	case 'b':
		return trees::leaf_kind::broadleaf;
	case 'm':
		return trees::leaf_kind::mixed;
	default:
		return trees::leaf_kind::unknown;
	}
}

// the words the layers of the services are found by
std::vector<std::string> const bdot_words{"ptlz", "las", "leśn", "lesn", "zadrzew", "krzew", "roslin", "roślin"};
std::vector<std::string> const bdl_words{"wydziel", "drzewost", "siedlis", "gatun"};

} // namespace

std::string layers_matching(std::vector<std::pair<std::string, std::string>> const &Layers, std::vector<std::string> const &Words)
{
	std::string result;
	for (auto const &[name, title] : Layers)
	{
		auto const text{lowered(name + " " + title)};
		if (std::ranges::none_of(Words, [&text](std::string const &Word) { return text.find(Word) != std::string::npos; }))
			continue;
		if (false == result.empty())
			result += ',';
		result += name;
	}
	return result;
}

std::uint64_t forest_map::key(double const East, double const North) const
{
	auto const column{static_cast<std::int64_t>(std::floor(East / m_step))};
	auto const row{static_cast<std::int64_t>(std::floor(North / m_step))};
	return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(column)) << 32) | static_cast<std::uint32_t>(row);
}

bool forest_map::known(double const East, double const North) const
{
	return m_cells.contains(key(East, North));
}

std::optional<trees::forest_record> forest_map::at(double const East, double const North) const
{
	auto const found{m_cells.find(key(East, North))};
	if (found == m_cells.end())
		return std::nullopt;
	return found->second;
}

void forest_map::put(double const East, double const North, trees::forest_record const &Record)
{
	m_cells[key(East, North)] = Record;
}

void forest_map::counts(std::size_t &Forest, std::size_t &Trees, std::size_t &None) const
{
	Forest = 0;
	Trees = 0;
	None = 0;
	for (auto const &[key, record] : m_cells)
	{
		if (record.kind == trees::cover::forest || record.kind == trees::cover::young)
			++Forest;
		else if (record.kind == trees::cover::none)
			++None;
		else
			++Trees;
	}
}

bool forest_map::save(std::string const &Path) const
{
	std::error_code error;
	std::filesystem::create_directories(std::filesystem::path{Path}.parent_path(), error);
	std::ofstream out{Path + ".part", std::ios::binary | std::ios::trunc};
	if (false == out.good())
		return false;
	out << std::format("treegenx_forest {}\n", m_step);
	// in the order of the cells, so the file doesn't change for nothing
	std::vector<std::pair<std::uint64_t, trees::forest_record const *>> cells;
	cells.reserve(m_cells.size());
	for (auto const &[key, record] : m_cells)
		cells.emplace_back(key, &record);
	std::ranges::sort(cells, {}, &std::pair<std::uint64_t, trees::forest_record const *>::first);
	for (auto const &[key, record] : cells)
	{
		auto const column{static_cast<std::int32_t>(static_cast<std::uint32_t>(key >> 32))};
		auto const row{static_cast<std::int32_t>(static_cast<std::uint32_t>(key & 0xffffffffU))};
		out << std::format("{} {} {} {} {} {}\n", column, row, kind_letter(record->kind), leaves_letter(record->leaves), record->species.empty() ? "-" : record->species,
		                   record->habitat.empty() ? "-" : record->habitat);
	}
	out.close();
	std::filesystem::rename(Path + ".part", Path, error);
	return false == static_cast<bool>(error);
}

bool forest_map::load(std::string const &Path)
{
	std::ifstream in{Path, std::ios::binary};
	if (false == in.good())
		return false;
	std::string head;
	double step{0.0};
	if (false == static_cast<bool>(in >> head >> step) || head != "treegenx_forest" || step <= 0.0)
		return false;
	m_step = step;
	m_cells.clear();
	std::int64_t column{0};
	std::int64_t row{0};
	std::string kind;
	std::string leaves;
	std::string species;
	std::string habitat;
	while (in >> column >> row >> kind >> leaves >> species >> habitat)
	{
		trees::forest_record record;
		record.kind = kind_of_letter(kind.front());
		record.leaves = leaves_of_letter(leaves.front());
		record.species = species == "-" ? std::string{} : species;
		record.habitat = habitat == "-" ? std::string{} : habitat;
		m_cells[(static_cast<std::uint64_t>(static_cast<std::uint32_t>(column)) << 32) | static_cast<std::uint32_t>(row)] = record;
	}
	return true;
}

void survey::start(std::string Path, std::vector<glm::dvec2> Points, forest_map Known)
{
	stop();
	m_stop = false;
	m_finished = false;
	m_running = true;
	m_progress = 0.0;
	{
		std::scoped_lock lock{m_mutex};
		m_map = std::move(Known);
		m_status.clear();
	}
	m_thread = std::jthread(
	    [this, Path = std::move(Path), Points = std::move(Points)]() mutable
	    {
		    run(std::move(Path), std::move(Points));
		    m_running = false;
	    });
}

void survey::stop()
{
	m_stop = true;
	if (m_thread.joinable())
		m_thread.join();
	m_running = false;
}

std::string survey::status() const
{
	std::scoped_lock lock{m_mutex};
	return m_status;
}

forest_map survey::result() const
{
	std::scoped_lock lock{m_mutex};
	return m_map;
}

void survey::set_status(std::string Text)
{
	std::scoped_lock lock{m_mutex};
	m_status = std::move(Text);
}

void survey::run(std::string Path, std::vector<glm::dvec2> Points)
{
	if (false == editor_http::available())
	{
		set_status("This build can't fetch anything over the network");
		return;
	}
	// the cells still to be asked, each once
	std::vector<glm::dvec2> wanted;
	{
		std::scoped_lock lock{m_mutex};
		std::unordered_map<std::uint64_t, bool> taken;
		for (auto const &point : Points)
		{
			auto const key{m_map.key(point.x, point.y)};
			if (m_map.known(point.x, point.y) || false == taken.try_emplace(key, true).second)
				continue;
			// the middle of the cell
			auto const step{m_map.step()};
			wanted.emplace_back((std::floor(point.x / step) + 0.5) * step, (std::floor(point.y / step) + 0.5) * step);
		}
	}
	if (wanted.empty())
	{
		set_status("Every cell of the area is known already");
		m_finished = true;
		return;
	}
	set_status("Reading what the services have");
	auto const bdot{editor_orthophoto::describe(bdot_service)};
	auto const bdl{editor_orthophoto::describe(bdl_service)};
	auto const bdot_layers{layers_matching(bdot.layers, bdot_words)};
	auto const bdl_layers{layers_matching(bdl.layers, bdl_words)};
	WriteLog(std::format("TreeGenX: BDOT10k layers asked: {}; Forest Data Bank layers asked: {}", bdot_layers.empty() ? "none" : bdot_layers, bdl_layers.empty() ? "none" : bdl_layers));
	if (bdot_layers.empty() && bdl_layers.empty())
	{
		set_status(
		    std::format("No layer of forests found in the services ({}; {})", bdot.error.empty() ? "BDOT10k answered" : bdot.error, bdl.error.empty() ? "the Forest Data Bank answered" : bdl.error));
		return;
	}
	editor_http::client client;
	auto const stopping{[this]() { return m_stop.load(); }};
	std::size_t asked{0};
	std::size_t failed{0};
	for (auto const &cell : wanted)
	{
		if (m_stop)
			break;
		std::string answer;
		auto unanswered{false};
		auto const ask{[&client, &answer, &failed, &unanswered, &stopping](std::string const &Url)
		               {
			               std::vector<std::uint8_t> body;
			               std::string error;
			               if (client.get(Url, body, error, stopping))
			               {
				               if (false == body.empty())
					               answer.append(reinterpret_cast<char const *>(body.data()), body.size());
			               }
			               else
			               {
				               ++failed;
				               unanswered = true;
			               }
		               }};
		if (false == bdot_layers.empty())
			ask(question(bdot_service, bdot_layers, cell.x, cell.y));
		auto record{trees::read_forest_answer(answer)};
		// the stand only where there's a forest: the Forest Data Bank has nothing elsewhere
		auto const forested{record.kind == trees::cover::forest || record.kind == trees::cover::young || bdot_layers.empty()};
		if (forested && false == bdl_layers.empty())
		{
			ask(question(bdl_service, bdl_layers, cell.x, cell.y));
			record = trees::read_forest_answer(answer);
		}
		++asked;
		{
			std::scoped_lock lock{m_mutex};
			// a cell a question failed for stays unknown, to be asked again
			if (false == unanswered)
				m_map.put(cell.x, cell.y, record);
			if (asked % 200 == 0)
				m_map.save(Path);
		}
		m_progress = static_cast<double>(asked) / static_cast<double>(wanted.size());
		set_status(std::format("Asked {} of {} cells{}", asked, wanted.size(), failed > 0 ? std::format(", {} questions failed", failed) : std::string{}));
	}
	{
		std::scoped_lock lock{m_mutex};
		m_map.save(Path);
	}
	if (false == m_stop)
		m_finished = true;
	WriteLog(std::format("TreeGenX: forest data, {} cells asked, {} questions failed", asked, failed));
}

} // namespace treegenx_data
