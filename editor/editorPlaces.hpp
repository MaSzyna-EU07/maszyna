/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the towns and villages of Poland found by name, for the new scenery wizard to put its centre on. they're asked of the Nominatim
// service of OpenStreetMap, on a thread of their own, and as its usage policy wants
// (https://operations.osmfoundation.org/policies/nominatim/): only when the user asks (Enter or a button), never as the name is
// typed; at most one request a second for the whole program; a query asked once a session, its answer kept. the data is
// (c) OpenStreetMap contributors, ODbL, and the window that shows it says so

#pragma once

#include <atomic>
#include <future>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include <glm/glm.hpp>

namespace editor_places
{

struct place
{
	std::string name;
	std::string where; // the county and the province
	double latitude{0.0}; // degrees
	double longitude{0.0};
	bool town{false};
};

// the server asked when the game data doesn't name another
inline constexpr std::string_view default_server{"https://nominatim.openstreetmap.org/search"};
// a file of the game data whose first line that isn't empty or a # comment is the address of the search of another server (the
// https address of a Nominatim API), so the service can be changed without a new build of the simulator
inline constexpr std::string_view server_file{"editor/places_search.txt"};

// the query as it's asked and kept: the white space at its ends dropped and the inner runs of it made one space
std::string trimmed(std::string_view Query);

// the address of the search of the query on the server: the settlements of Poland, their names in Polish, at most 20
std::string search_url(std::string_view Server, std::string_view Query);

// the places of an answer of the server (Nominatim, jsonv2 with addressdetails); a result without a name, or whose position isn't
// a number inside the box of Poland, is left out. none for a text which isn't such an answer
std::vector<place> read_answer(std::string_view Answer);

// latitude and longitude of the place in degrees; none when they aren't finite or lie outside the box of Poland, so a broken
// entry never moves the centre of a scenery
std::optional<glm::dvec2> degrees(place const &Place);

// the search of one window: a query at a time, answered on a thread of its own
class search
{
public:
	search() = default;
	~search();
	search(search const &) = delete;
	search &operator=(search const &) = delete;

	// whether this build can ask a server at all
	static bool available();
	// asks for the query, unless it's blank, the one asked last or a search is on; a query asked before in this session is answered
	// at once, from what was kept
	void ask(std::string_view Query);
	// takes the answer of the thread when it has come; called each frame
	void update();
	bool busy() const { return m_answer.valid(); }
	// the query asked last, blank before the first
	std::string const &query() const { return m_query; }
	// the places found for it, in the order of the server; empty while it's asked and when nothing was found
	std::vector<place> const &found() const { return m_found; }
	// the query asked last wasn't answered: no connection, or the server refused
	bool failed() const { return m_failed; }

private:
	std::string m_query;
	std::vector<place> m_found;
	bool m_failed{false};
	std::future<std::optional<std::vector<place>>> m_answer;
	std::shared_ptr<std::atomic<bool>> m_stop{std::make_shared<std::atomic<bool>>(false)};
};

} // namespace editor_places
