/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "simulation/simulationsnapshotwriter.h"

#include <chrono>
#include <exception>
#include <filesystem>
#include <format>
#include <memory>
#include <system_error>
#include <utility>
#include <vector>

namespace simulation::snapshot {

namespace {

written_file write_whole(std::string const &File, document const &Document)
{
	using clock = std::chrono::steady_clock;
	auto const start{clock::now()};
	written_file result{File, {}, Document.records.size(), 0.0};
	try
	{
		result.error = write_file(File, Document);
	}
	catch (std::exception const &problem)
	{
		result.error = std::format("writing file \"{}\" failed: {}", File, problem.what());
	}
	result.milliseconds = std::chrono::duration<double, std::milli>(clock::now() - start).count();
	return result;
}

} // namespace

background_writer::~background_writer()
{
	if (m_writing.valid())
		m_writing.wait();
}

bool background_writer::start(std::string File, document Document)
{
	if (busy())
		return false;
	// the document goes to the thread whole, and is let go of there too
	auto task{std::make_shared<std::pair<std::string, document>>(std::move(File), std::move(Document))};
	try
	{
		m_writing = std::async(std::launch::async, [task] { return write_whole(task->first, task->second); });
	}
	catch (std::system_error const &)
	{
		// no thread to be had: the game waits for this one
		std::promise<written_file> done;
		m_writing = done.get_future();
		done.set_value(write_whole(task->first, task->second));
	}
	return true;
}

std::optional<written_file> background_writer::take()
{
	if (false == busy() || m_writing.wait_for(std::chrono::seconds{0}) != std::future_status::ready)
		return std::nullopt;
	return m_writing.get();
}

std::optional<written_file> background_writer::wait()
{
	if (false == busy())
		return std::nullopt;
	return m_writing.get();
}

int remove_leftovers(std::string const &Folder)
{
	std::error_code error;
	std::vector<std::filesystem::path> leftovers;
	auto const old{std::filesystem::file_time_type::clock::now() - std::chrono::hours{1}};
	std::filesystem::directory_iterator entry{Folder, std::filesystem::directory_options::skip_permission_denied, error};
	for (; entry != std::filesystem::directory_iterator{}; entry.increment(error))
	{
		auto const &path{entry->path()};
		if (path.extension() != ".tmp" || path.stem().extension() != ".snapshot" || false == entry->is_regular_file(error))
			continue;
		if (auto const written{entry->last_write_time(error)}; false == static_cast<bool>(error) && written < old)
			leftovers.emplace_back(path);
	}
	auto removed{0};
	for (auto const &path : leftovers)
	{
		if (std::filesystem::remove(path, error))
			++removed;
	}
	return removed;
}

} // namespace simulation::snapshot
