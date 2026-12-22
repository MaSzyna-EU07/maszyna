/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// The tracks of the topographic database (the layer SKTR_L of editor/editorGeoData) as a map of railway lines the Tracks
// design from (editor/editorRailData). The map is written as a GeoJSON file of the folder tory/, the one form
// rail_data::read_geojson reads, so the tracks of the database are designed and laid the way those of any other map are.
// The database draws a track or a group of tracks as a line and says how many they are, whether they're electrified and,
// on some, the number of the railway line. It knows neither the speed nor the kilometres, so the map made here has none:
// the speed comes from the default of the Tracks.

#include <string>
#include <string_view>
#include <vector>

#include "editor/editorGeoData.hpp"

namespace rail_source
{

// the tracks, joined into lines, as the text of a GeoJSON file in PUWG 1992: each line with LN (the number of its railway
// line, "bdot" where the database gives none; with _1, _2... after it where several lines have the same, so the reader
// keeps them apart), NT and EL (1 electrified, 0 not). Two tracks that meet turning by more than 30 degrees stay two lines
std::string GeoJson(std::vector<geo_data::Feature> const &Tracks);

// the name of the file of the tracks of one kind within one rectangle, the same for the same question, so asking again
// writes over the file rather than adding the tracks twice: bdot_<kind>_<east>_<north>_<east>_<north>.geojson, the kind in
// letters and digits, the corners of the rectangle in whole metres
std::string FileName(std::string_view Kind, geo_data::Box const &Within);

} // namespace rail_source
