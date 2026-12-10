/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the towns and villages of Poland found by name (PRNG, editor/editorPlaces.inc), for the new scenery wizard to put its centre on

#pragma once

#include <cstddef>
#include <cstdint>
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
	char const *name;
	char const *where; // the district and the province
	std::int32_t latitude; // 1e-4 degrees
	std::int32_t longitude;
	bool town;
};

// every place, the towns first, each part by name
std::span<place const> all();

// the name for the search: lower case, the Polish letters without their marks ("Ząbkowice" -> "zabkowice"), the white space
// at the ends dropped and the inner runs of it made one space; bytes that aren't text are kept as they are
std::string folded(std::string_view Text);

// the places whose folded name holds the folded Query, at most Most of them: the ones whose name is the query first, then those
// it starts, then the rest; the towns before the villages, the shorter names before the longer. none for a query shorter than
// two letters
std::vector<std::size_t> find(std::string_view Query, std::size_t Most);

// latitude and longitude of the place in degrees; none when they aren't finite or lie outside the box of Poland, so a broken
// entry never moves the centre of a scenery
std::optional<glm::dvec2> degrees(place const &Place);

} // namespace editor_places
