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

#include "simulation/simulationsnapshotwriter.h"
#include "utilities/Globals.h"

#include <algorithm>
#include <array>
#include <filesystem>
#include <format>
#include <optional>
#include <system_error>
#include <utility>
#include <vector>

namespace simulation::snapshot {

namespace {

constexpr std::array<std::string_view, 3> files{"autosave_1.snapshot", "autosave_2.snapshot", "autosave_3.snapshot"};
// a frame which took longer (a window dragged, a computer woken up) isn't time played [s]
constexpr double longest_frame{1.0};

using file_time = std::optional<std::filesystem::file_time_type>;

file_time time_of(std::string const &File)
{
	std::error_code error;
	auto const time{std::filesystem::last_write_time(File, error)};
	return error ? file_time{} : file_time{time};
}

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

bool saves_itself(global_settings const &Settings, command_line const &Requests)
{
	return Settings.autosave_minutes > 0 && false == Settings.test.enabled && false == Settings.test.build_caches && false == Settings.editor_session && Requests.saves.empty();
}

save_kind next_save(bool const Writing, bool const Asked, bool const Due)
{
	if (Writing)
		return save_kind::none;
	if (Asked)
		return save_kind::by_player;
	return Due ? save_kind::by_itself : save_kind::none;
}

std::string autosave_file(std::string const &Folder)
{
	// another game may put its file in place between the look at the times and the claim: they're looked at again then
	constexpr auto tries{4};
	for (auto attempt{0}; attempt < tries; ++attempt)
	{
		std::vector<std::pair<file_time, std::string>> candidates;
		for (auto const name : files)
		{
			auto file{std::format("{}/{}", Folder, name)};
			candidates.emplace_back(time_of(file), file);
		}
		// one which isn't there has no time, and goes first
		std::ranges::stable_sort(candidates, {}, &std::pair<file_time, std::string>::first);
		auto changed{false};
		for (auto const &[time, file] : candidates)
		{
			auto const claimed{claim_file(file)};
			if (claimed == claim::taken)
				continue;
			if (claimed == claim::failed || time_of(file) == time)
				return file;
			give_up_claim(file);
			changed = true;
			break;
		}
		if (false == changed)
			return {};
	}
	return {};
}

bool is_autosave(std::string_view const File)
{
	auto const name{File.substr(File.find_last_of("/\\") + 1)};
	return std::ranges::find(files, name) != files.end();
}

} // namespace simulation::snapshot
