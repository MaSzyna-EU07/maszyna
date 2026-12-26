/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "utilities/filesopenedahead.h"

#include "utilities/Logs.h"
#include "utilities/transparenthash.h"
#include "utilities/utilities.h"
#include "world/worldsourcepaths.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <format>
#include <fstream>
#include <memory>
#include <mutex>
#include <stop_token>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace files_opened_ahead {

namespace {

// the first line of a list, which says what the file is and the version of its form
constexpr std::string_view header{"eu07 files opened ahead 1"};
// what a list may hold: a longer name, more names or a larger file make it one which isn't read
constexpr std::size_t longestName{1024};
constexpr std::size_t mostNames{200000};
constexpr std::uintmax_t largestList{32u << 20};
// the threads which open the files. the scans of files run at once: opened alone, 300 fresh files took 7.1 ms each on one thread,
// 1.23 ms on 8 and 0.75 ms on 16 (2026-12)
constexpr std::size_t openers{8};

// what became of a listed file
enum class file_state : std::uint8_t {
	waiting, // neither a thread nor the load came to it yet
	opening, // a thread is opening it
	opened, // a thread opened it
	passed // the load came to it first: the threads pass it over
};

// the files of the list of the load, opened by the threads in its order
struct listed_files {
	std::vector<std::string> names;
	std::unordered_map<std::string, std::size_t, transparent_string_hash, std::equal_to<>> places;
	std::vector<std::atomic<file_state>> states;
	std::atomic<std::size_t> next{0};
};

// the files a load opens, and the opening of those of its last list
struct load_state {
	std::mutex lock;
	std::atomic<bool> noting{false};
	std::filesystem::path list;
	std::unordered_set<std::string, transparent_string_hash, std::equal_to<>> seen;
	std::vector<std::string> opened;
	std::shared_ptr<listed_files> files;
	std::vector<std::jthread> threads;
	counts numbers;
};

load_state &current() {
	static load_state state;
	return state;
}

void openListed(std::stop_token const &Stop, std::shared_ptr<listed_files> const &Files) {
	while (false == Stop.stop_requested()) {
		auto const place{Files->next.fetch_add(1)};
		if (place >= Files->names.size()) {
			return;
		}
		if (auto waiting{file_state::waiting}; false == Files->states[place].compare_exchange_strong(waiting, file_state::opening)) {
			continue;
		}
		// opened and closed, nothing read: what the first opening costs is paid here
		{ std::ifstream const file{std::filesystem::path{Files->names[place]}, std::ios::binary}; }
		Files->states[place].store(file_state::opened);
	}
}

// the threads stopped and the noting ended, the list kept or not; with the lock of the load held
void stop(load_state &Load) {
	Load.noting.store(false);
	for (auto &thread : Load.threads) {
		thread.request_stop();
	}
	Load.threads.clear(); // joins them: each ends after the file it opens
	Load.files.reset();
	Load.seen = {};
	Load.opened = {};
}

// the threads of the load set to open the files of the list, those of another load stopped
void openList(load_state &Load, std::filesystem::path const &List) {
	stop(Load);
	Load.numbers = {};
	Load.list = List;
	auto names{ReadList(List)};
	if (false == names.has_value() || names->empty()) {
		return;
	}
	auto files{std::make_shared<listed_files>()};
	files->names = std::move(*names);
	files->states = std::vector<std::atomic<file_state>>(files->names.size());
	for (std::size_t place = 0; place < files->names.size(); ++place) {
		files->places.try_emplace(files->names[place], place);
	}
	Load.numbers.listed = files->names.size();
	Load.files = files;
	for (std::size_t thread = 0; thread < openers; ++thread) {
		Load.threads.emplace_back([files](std::stop_token const &Stop) { openListed(Stop, files); });
	}
}

std::uint64_t hashOf(std::string_view const Text) {
	std::uint64_t hash{14695981039346656037ULL};
	for (auto const character : Text) {
		hash = (hash ^ static_cast<unsigned char>(character)) * 1099511628211ULL;
	}
	return hash;
}

bool safeInName(char const Character) {
	return (Character >= 'a' && Character <= 'z') || (Character >= 'A' && Character <= 'Z') || (Character >= '0' && Character <= '9')
	       || Character == '-' || Character == '_';
}

} // namespace

std::optional<std::string> ListedName(std::string_view const Name) {
	std::string name{Name};
	std::ranges::replace(name, '\\', '/');
	while (name.starts_with("./")) {
		name.erase(0, 2);
	}
	if (name.empty() || name.size() > longestName || false == world_source_paths::Inside(name)) {
		return std::nullopt;
	}
	return name;
}

std::string ListName(std::string_view const Scenario) {
	std::string name{Scenario};
	std::ranges::replace(name, '\\', '/');
	auto const hash{hashOf(ToLower(name))};
	// the file name of the scenario, readable, and the hash of its whole name for the scenarios of the same file name in other folders
	auto const slash{name.find_last_of('/')};
	auto readable{ToLower(slash == std::string::npos ? name : name.substr(slash + 1))};
	std::ranges::replace_if(readable, [](char const Character) { return false == safeInName(Character); }, '_');
	readable.resize(std::min<std::size_t>(readable.size(), 48));
	return std::format("{}-{:016x}.txt", readable, hash);
}

std::optional<std::vector<std::string>> ReadList(std::filesystem::path const &File) {
	std::error_code error;
	if (auto const size{std::filesystem::file_size(File, error)}; error || size > largestList) {
		return std::nullopt;
	}
	std::ifstream input{File, std::ios::binary};
	std::string line;
	if (std::getline(input, line).fail() || line != header) {
		return std::nullopt;
	}
	std::vector<std::string> names;
	while (std::getline(input, line)) {
		if (auto const name{ListedName(line)}; false == name.has_value() || *name != line || names.size() == mostNames) {
			return std::nullopt;
		}
		names.emplace_back(line);
	}
	if (input.bad()) {
		return std::nullopt;
	}
	return names;
}

bool WriteList(std::filesystem::path const &File, std::vector<std::string> const &Names) {
	std::error_code error;
	std::filesystem::create_directories(File.parent_path(), error);
	// written beside it under a name of its own, then put in its place: a write broken off leaves the list as it was
	auto temporary{File};
	temporary += std::format(".{}.tmp", std::chrono::steady_clock::now().time_since_epoch().count());
	{
		std::ofstream output{temporary, std::ios::binary | std::ios::trunc};
		output << header << '\n';
		for (auto const &name : Names) {
			output << name << '\n';
		}
		output.flush();
		if (false == output.good()) {
			output.close();
			std::filesystem::remove(temporary, error);
			return false;
		}
	}
	std::filesystem::rename(temporary, File, error);
	if (error) {
		std::filesystem::remove(temporary, error);
		return false;
	}
	return true;
}

std::filesystem::path ListFile(std::string_view const Scenario) {
	return user_cache_path("filesahead/" + ListName(Scenario));
}

void OpenAhead(std::filesystem::path const &List) {
	auto &load{current()};
	std::scoped_lock const lock{load.lock};
	openList(load, List);
	if (load.files != nullptr) {
		WriteLog(std::format("Files opened ahead: {} listed, opened from the start", load.numbers.listed));
	}
}

void Begin(std::filesystem::path const &List) {
	auto &load{current()};
	std::scoped_lock const lock{load.lock};
	// the threads started with the program (OpenAhead()) go on with the list of this scenario; what a load begun before noted is
	// forgotten, so that its list isn't written with this one
	if (load.files == nullptr || load.list != List) {
		openList(load, List);
	} else {
		load.seen = {};
		load.opened = {};
		load.numbers = {.listed = load.numbers.listed};
	}
	load.noting.store(true);
}

void Opened(std::string_view const Name) {
	auto &load{current()};
	if (false == load.noting.load()) {
		return;
	}
	auto name{ListedName(Name)};
	if (false == name.has_value()) {
		return;
	}
	std::scoped_lock const lock{load.lock};
	if (false == load.noting.load() || false == load.seen.insert(*name).second) {
		return;
	}
	if (load.opened.size() < mostNames) {
		load.opened.emplace_back(*name);
	}
	if (load.files == nullptr) {
		++load.numbers.unlisted;
		return;
	}
	auto const place{load.files->places.find(*name)};
	if (place == load.files->places.end()) {
		++load.numbers.unlisted;
		return;
	}
	auto &state{load.files->states[place->second]};
	if (auto waiting{file_state::waiting}; state.compare_exchange_strong(waiting, file_state::passed)) {
		++load.numbers.first;
	}
	else if (waiting == file_state::opening) {
		++load.numbers.during;
	}
	else {
		++load.numbers.ahead;
	}
}

void End() {
	auto &load{current()};
	std::scoped_lock const lock{load.lock};
	if (false == load.noting.load()) {
		return;
	}
	auto const opened{std::move(load.opened)};
	stop(load);
	auto const &numbers{load.numbers};
	WriteLog(std::format("Files opened ahead: {} listed, {} opened ahead of the load, {} while it came to them, {} reached by it first; {} not "
	                     "listed",
	    numbers.listed, numbers.ahead, numbers.during, numbers.first, numbers.unlisted));
	if (false == opened.empty() && false == load.list.empty()) {
		WriteList(load.list, opened);
	}
}

void Stop() {
	auto &load{current()};
	std::scoped_lock const lock{load.lock};
	stop(load);
}

counts Counts() {
	auto &load{current()};
	std::scoped_lock const lock{load.lock};
	return load.numbers;
}

} // namespace files_opened_ahead
