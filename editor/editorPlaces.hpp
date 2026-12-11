/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the towns and villages of Poland found by name, for the new scenery wizard to put its centre on. they're read from a file of the
// game data (editor/places.txt, written by tools/places/make_places.py); without it there are none, and the wizard has no search

#pragma once

#include <cstddef>
#include <cstdint>
#include <istream>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include <glm/glm.hpp>

namespace editor_places
{

struct place
{
	std::string name;
	std::string where; // the district and the province
	std::int32_t latitude{0}; // 1e-4 degrees
	std::int32_t longitude{0};
	bool town{false};
};

// the file of the game data the places are read from
inline constexpr std::string_view file{"editor/places.txt"};

// the places of a file of tools/places/make_places.py: a line each, the name, the district and province, the latitude and the
// longitude in 1e-4 degrees and 1 for a town, 0 for a village, apart by tabs. lines starting with # are comments; a line which
// isn't a place, or whose position isn't in Poland, is left out
std::vector<place> read(std::istream &Input);

// the name for the search: lower case, the Polish letters without their marks ("Ząbkowice" -> "zabkowice"), the white space
// at the ends dropped and the inner runs of it made one space; bytes that aren't text are kept as they are
std::string folded(std::string_view Text);

// places with their names folded for the search
class table
{
public:
	table() = default;
	explicit table(std::vector<place> Places);

	std::span<place const> all() const { return m_places; }
	bool empty() const { return m_places.empty(); }
	// the places whose folded name holds the folded Query, at most Most of them: the ones whose name is the query first, then
	// those it starts, then those with a word it starts, then the rest; the towns before the villages, the shorter names before
	// the longer. none for a query shorter than two letters
	std::vector<std::size_t> find(std::string_view Query, std::size_t Most) const;

private:
	std::vector<place> m_places;
	std::vector<std::string> m_folded;
};

// the places of the game data, read from file the first time they're asked for; none when the file isn't there
table const &game();

// latitude and longitude of the place in degrees; none when they aren't finite or lie outside the box of Poland, so a broken
// entry never moves the centre of a scenery
std::optional<glm::dvec2> degrees(place const &Place);

} // namespace editor_places
