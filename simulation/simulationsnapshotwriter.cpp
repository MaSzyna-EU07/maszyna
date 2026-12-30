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
#include <cstdio>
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

std::filesystem::path beside(std::string const &File)
{
	return {File + ".tmp"};
}

} // namespace

claim claim_file(std::string const &File)
{
	using enum claim;
	auto const path{beside(File)};
	std::error_code error;
	if (auto const written{std::filesystem::last_write_time(path, error)}; false == static_cast<bool>(error) && written < std::filesystem::file_time_type::clock::now() - leftover_age)
		std::filesystem::remove(path, error);
	// x: only if it isn't there, told by the system in one step
	if (auto *const file{std::fopen(path.string().c_str(), "wbx")}; file != nullptr)
	{
		std::fclose(file);
		return made;
	}
	return std::filesystem::exists(path, error) ? taken : failed;
}

void give_up_claim(std::string const &File)
{
	std::error_code error;
	std::filesystem::remove(beside(File), error);
}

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
		std::packaged_task<written_file()> writing{[task] { return write_whole(task->first, task->second); }};
		auto written{writing.get_future()};
		m_writer = std::jthread{std::move(writing)};
		m_writing = std::move(written);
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

namespace
{

// whether the entry is a snapshot whose writing was broken off before the moment
bool left_over(std::filesystem::directory_entry const &Entry, std::filesystem::file_time_type const Before)
{
	std::error_code error;
	if (auto const &path{Entry.path()}; path.extension() != ".tmp" || path.stem().extension() != ".snapshot" || false == Entry.is_regular_file(error))
		return false;
	auto const written{Entry.last_write_time(error)};
	return false == static_cast<bool>(error) && written < Before;
}

} // namespace

int remove_leftovers(std::string const &Folder)
{
	std::error_code error;
	std::vector<std::filesystem::path> leftovers;
	auto const old{std::filesystem::file_time_type::clock::now() - leftover_age};
	std::filesystem::directory_iterator entry{Folder, std::filesystem::directory_options::skip_permission_denied, error};
	while (entry != std::filesystem::directory_iterator{})
	{
		if (left_over(*entry, old))
			leftovers.emplace_back(entry->path());
		entry.increment(error);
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
