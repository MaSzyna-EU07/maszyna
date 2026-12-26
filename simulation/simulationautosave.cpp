/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "simulation/simulationautosave.h"

#include <algorithm>
#include <array>
#include <filesystem>
#include <format>
#include <optional>
#include <system_error>

namespace simulation::snapshot {

namespace {

constexpr std::array<std::string_view, 3> files{"autosave_1.snapshot", "autosave_2.snapshot", "autosave_3.snapshot"};
// a frame which took longer (a window dragged, a computer woken up) isn't time played [s]
constexpr double longest_frame{1.0};

} // namespace

bool autosave_clock::pass(double const Seconds, int const Minutes, bool const Allowed)
{
	auto const seconds{std::clamp(Seconds, 0.0, longest_frame)};
	m_played += seconds;
	if (Minutes <= 0)
	{
		m_waited = 0.0;
		return false;
	}
	m_waited += seconds;
	if (false == Allowed || m_waited < 60.0 * Minutes)
		return false;
	m_waited = 0.0;
	return true;
}

std::string autosave_file(std::string const &Folder)
{
	std::string oldest;
	std::optional<std::filesystem::file_time_type> written;
	for (auto const name : files)
	{
		auto file{std::format("{}/{}", Folder, name)};
		std::error_code error;
		auto const time{std::filesystem::last_write_time(file, error)};
		if (error)
			return file;
		if (written.has_value() && time >= *written)
			continue;
		oldest = std::move(file);
		written = time;
	}
	return oldest;
}

bool is_autosave(std::string_view const File)
{
	auto const name{File.substr(File.find_last_of("/\\") + 1)};
	return std::ranges::find(files, name) != files.end();
}

} // namespace simulation::snapshot
