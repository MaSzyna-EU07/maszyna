/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "environment/georeference.h"

#include "editor/editorGeoMap.hpp"
#include "editor/editorSettings.hpp"
#include "utilities/globalsession.h"
#include "utilities/utilities.h"
#include "world/worldsource.h"

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <fstream>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

namespace
{

// the name of the file; none when it can't be put in the characters of the system
std::optional<std::string> nameOf(std::filesystem::path const &File)
{
	try
	{
		return File.filename().string();
	}
	catch (std::system_error const &)
	{
		return std::nullopt;
	}
}

std::string lowered(std::string Text)
{
	std::ranges::transform(Text, Text.begin(), [](unsigned char const Character) { return static_cast<char>(std::tolower(Character)); });
	return Text;
}

// a file by its path, whatever the case of the letters of its name
std::filesystem::path scenery_file(std::filesystem::path const &Path)
{
	std::filesystem::path path{Path};
	std::error_code error;
	if (std::filesystem::exists(path, error))
		return path;
	auto const folder{path.parent_path()};
	auto const wanted{lowered(path.filename().string())};
	for (std::filesystem::directory_iterator entry{folder, error}, end; entry != end; entry.increment(error))
	{
		if (auto const name{nameOf(entry->path())}; name.has_value() && lowered(*name) == wanted)
			return entry->path();
	}
	return path;
}

// the file an include <file> ... end line names, with the slashes made forward; nullopt for any other line
std::optional<std::string> included_name(std::string_view const Line)
{
	auto const start{Line.find_first_not_of(" \t")};
	if ((start == std::string_view::npos) || (lowered(std::string{Line.substr(start, 8)}) != "include "))
		return std::nullopt;
	std::istringstream words(std::string{Line.substr(start + 8)});
	std::string name;
	if ((false == static_cast<bool>(words >> name)) || (name.find("//") == 0))
		return std::nullopt;
	std::ranges::replace(name, '\\', '/');
	return name;
}

// how far into a file of the scenery its //$g line is looked for
constexpr int marked_lines{200};

// a file to read, or the text of its stored file where it isn't there; empty if neither is there
std::unique_ptr<std::istream> file_stream(std::filesystem::path const &Path)
{
	if (auto file{std::make_unique<std::ifstream>(scenery_file(Path))}; file->is_open())
		return file;
	std::string text;
	if (auto const stored{world_source::StoredFileName(Global.asCurrentSceneryPath, Path.generic_string())}; false == stored.empty())
		world_source::ReadStoredFile(FileOnDisk(stored), text);
	return std::make_unique<std::istringstream>(std::move(text));
}

// the scenario itself, whose name comes from the player or the launcher: in the folder of the sceneries, or where a full path leads
std::unique_ptr<std::istream> scenario_stream(std::string const &Name)
{
	return file_stream(std::filesystem::path{Global.asCurrentSceneryPath} / Name);
}

} // namespace

std::unique_ptr<std::istream> georeference::SceneryStream(std::filesystem::path const &Name)
{
	auto const name{Name.generic_string()};
	if (false == name.empty() && Name == std::filesystem::path{Global.SceneryFile})
		return scenario_stream(name);
	// the name may be one an include of the scenery gives: looked for as the parser looks for it, after the folder of the scenery
	if (name.empty() || false == DataPathAllowed(Global.asCurrentSceneryPath, name))
		return std::make_unique<std::istringstream>();
	return file_stream(Global.asCurrentSceneryPath + name);
}

namespace
{

// the //$g line of the scenery file, or of a file it includes near its top
std::optional<glm::dvec2> origin_of_files()
{
	std::vector files{Global.SceneryFile};
	std::string line;
	std::size_t index{0};
	while (index < files.size())
	{
		auto const stream{georeference::SceneryStream(files[index])};
		int count{0};
		while ((count < marked_lines) && std::getline(*stream, line))
		{
			++count;
			if (auto const origin{georeference::parse_line(line)})
				return origin;
			// include <file> ... end, from the scenery file only
			if ((index != 0) || (files.size() >= 8))
				continue;
			if (auto const name{included_name(line)})
				files.emplace_back(*name);
		}
		++index;
	}
	return std::nullopt;
}

} // namespace

namespace
{

// the words of a //$g line: the system, the easting and the northing as written
struct mark_words
{
	std::string system;
	double east{0.0};
	double north{0.0};
};

std::optional<mark_words> read_mark(std::string_view const Line)
{
	auto const mark{Line.find("//$g")};
	if (mark == std::string_view::npos)
		return std::nullopt;
	std::istringstream words(std::string{Line.substr(mark + 4)});
	mark_words result;
	if (false == static_cast<bool>(words >> result.system >> result.east >> result.north))
		return std::nullopt;
	return result;
}

} // namespace

std::optional<glm::dvec2> georeference::parse_line(std::string const &Line)
{
	auto const mark{read_mark(Line)};
	if ((false == mark.has_value()) || (mark->system.find("1992") == std::string::npos))
		return std::nullopt;
	auto const scale{((mark->east < 10000.0) && (mark->north < 10000.0)) ? 1000.0 : 1.0};
	return glm::dvec2{mark->north * scale, mark->east * scale};
}

world_geometry::SceneryGeoreference georeference::ParseGeoreference(std::string const &Line)
{
	using enum world_geometry::SceneryGrid;
	if (auto const origin{parse_line(Line)})
		return {puwg1992, origin->y, origin->x};
	if (auto const mark{read_mark(Line)}; mark.has_value() && (mark->system == "EU07-424"))
		return {eu07424, mark->east, mark->north};
	return {};
}

world_geometry::SceneryGeoreference georeference::MainFileGeoreference(std::string const &Scenariofile)
{
	auto const stream{scenario_stream(Scenariofile)};
	std::string line;
	for (int count = 0; (count < marked_lines) && std::getline(*stream, line); ++count)
	{
		auto const found{ParseGeoreference(line)};
		if (found.grid == world_geometry::SceneryGrid::none)
			continue;
		// only a place in Poland: the PUWG 1992 doesn't reach further
		if ((found.grid == world_geometry::SceneryGrid::puwg1992) && (false == editor_geo::in_poland(glm::dvec2{found.east, found.north})))
			return {};
		return found;
	}
	return {};
}

std::optional<glm::dvec2> georeference::scenery_origin()
{
	// the files are read once for a scenery
	static std::string scenery;
	static std::string name;
	static std::optional<glm::dvec2> filesorigin;
	static bool filesread{false};
	if (scenery != Global.SceneryFile)
	{
		scenery = Global.SceneryFile;
		filesread = false;
		name = scenery;
		if (auto const slash = name.find_last_of("/\\"); slash != std::string::npos)
			name = name.substr(slash + 1);
		if (auto const dot = name.find_last_of('.'); dot != std::string::npos)
			name = name.substr(0, dot);
	}
	std::optional<glm::dvec2> origin;
	// the place the editor keeps for the scenery wins, as it does in the editor; asked each time, as it's set and corrected there
	double north{0.0};
	if (double east{0.0}; (false == name.empty()) && std::as_const(EditorSettings).orthophoto_origin(name, north, east))
		origin = glm::dvec2{north, east};
	else
	{
		if (false == filesread)
		{
			filesorigin = origin_of_files();
			filesread = true;
		}
		origin = filesorigin;
	}
	// only a place in Poland: the PUWG 1992 doesn't reach further
	if (origin && (false == editor_geo::in_poland(glm::dvec2{origin->y, origin->x})))
		origin.reset();
	return origin;
}

glm::dvec2 georeference::to_degrees(glm::dvec2 const &Origin, glm::dvec3 const &World)
{
	auto const east{Origin.y - World.x};
	auto const north{Origin.x + World.z};
	return editor_geo::to_degrees(glm::dvec2{east, north});
}
