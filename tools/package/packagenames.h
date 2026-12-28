/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cstddef>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <stop_token>
#include <string>
#include <string_view>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

#include "utilities/transparenthash.h"

// the names of a scenery: what its files define under a name (an event, a node of any kind, an isolated circuit), the names a template
// makes of its parameters among them. a file is read once for what it defines and what it includes, and the values of an include go
// into the names of its template: the whole text of a scenario is never put together
namespace package_tool {

// a file as it is read for its names, a name with (pN) in it as written
struct FileNames {
	struct Defined {
		std::string name;
		// "event", "isolated circuit", or the kind of a node
		std::string kind;
		std::size_t line{0};
	};
	struct Included {
		std::string file;
		std::vector<std::string> parameters;
	};
	std::vector<Defined> defined;
	std::vector<Included> included;
	// whether it has events of one name joined into one (config joinduplicatedevents)
	bool joinsEvents{false};
};
FileNames ReadNames(std::string_view text);

// where a name is defined
struct NamePlace {
	std::string kind;
	// relative to the folder of the sceneries, with / between its parts
	std::string file;
	std::size_t line{0};
};
class SceneryNames {
public:
	struct Name {
		// as it is written where it is defined first
		std::string name;
		std::vector<NamePlace> places;
	};
	// none for a name which isn't there; the letters small or not
	Name const *Find(std::string_view name) const;
	using Names = std::unordered_map<std::string, Name, transparent_string_hash, std::equal_to<>>;
	Names const &All() const { return m_names; }
	// the files read, and the scenarios they are of; no scenario for a file none includes
	std::vector<std::string> const &Files() const { return m_files; }
	std::vector<std::string> const &Scenarios() const { return m_scenarios; }
	// whether a file couldn't be read, so that a name which isn't here may be there
	bool Incomplete() const { return m_incomplete; }
	// whether a scenario joins the events of one name, which are an error otherwise
	bool JoinsEvents() const { return m_joinsEvents; }

private:
	friend SceneryNames ReadSceneryNames(std::filesystem::path const &, std::string const &, std::stop_token const &);
	Names m_names;
	std::vector<std::string> m_files;
	std::vector<std::string> m_scenarios;
	bool m_incomplete{false};
	bool m_joinsEvents{false};
};
// the names of the scenarios of the folder which include the file (relative to the folder), themselves or by a file they include; of the
// scenario itself where the file is one. stops early when asked to, the names then of no use
SceneryNames ReadSceneryNames(std::filesystem::path const &folder, std::string const &file, std::stop_token const &stop);
// the folder of the sceneries the file is in: the one named scenery, or the one its folder source/ is in; empty for none
std::filesystem::path SceneryFolderOfFile(std::filesystem::path const &file);

// a place of the files where a name stands as a word
struct NameUse {
	std::string file;
	std::size_t line{0};
	std::string text;
};
// the lines of the files which hold the name as a word of its own, but for the events defined under it; as many as most at the most
std::vector<NameUse> FindNameUses(std::filesystem::path const &folder, std::vector<std::string> const &files, std::string_view name, std::size_t most, std::stop_token const &stop);

// something read on a thread of its own, for a window
template <typename Result_> class Background {
public:
	Background() = default;
	~Background() { Forget(); }
	Background(Background const &) = delete;
	Background &operator=(Background const &) = delete;

	// begins to read, forgetting what was read before
	void Begin(std::function<Result_(std::stop_token const &)> read) {
		Forget();
		m_thread = std::jthread{[this, read = std::move(read)](std::stop_token const &stop) {
			auto result{attempted(read, stop)};
			if (stop.stop_requested())
				return;
			std::scoped_lock const lock{m_mutex};
			m_result = std::move(result);
		}};
	}
	void Forget() {
		if (m_thread.joinable()) {
			m_thread.request_stop();
			m_thread.join();
		}
		std::scoped_lock const lock{m_mutex};
		m_result.reset();
	}
	// what was read, nullptr until it is
	std::shared_ptr<Result_ const> Result() const {
		std::scoped_lock const lock{m_mutex};
		return m_result;
	}
	// waits for it, for a test
	void Wait() {
		if (m_thread.joinable())
			m_thread.join();
	}

private:
	// an exception would end the program, with what isn't saved in the window: nothing is read then
	static std::shared_ptr<Result_ const> attempted(std::function<Result_(std::stop_token const &)> const &read, std::stop_token const &stop) {
		try {
			return std::make_shared<Result_ const>(read(stop));
		}
		catch (std::exception const &) {
			return std::make_shared<Result_ const>();
		}
	}

	mutable std::mutex m_mutex;
	std::shared_ptr<Result_ const> m_result;
	std::jthread m_thread;
};

} // namespace package_tool
