/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// where a scenery made after the real land lies on the map (the sceneries of IRT and the ones the editor laid on the aerial photos):
// the origin of its world in PUWG 1992 (EPSG:2180). the world x runs to the west and z to the north of it, as the editor lays the
// orthophoto (editor_orthophoto::camera_tile()). a scenery without it isn't on the map, and the live weather leaves it alone

#pragma once

#include <filesystem>
#include <istream>
#include <memory>
#include <optional>
#include <string>

#include <glm/glm.hpp>

#include "world/worldimport.h"

namespace georeference
{

// the origin of the scenery loaded (Global.SceneryFile), PUWG 1992 metres (north, east): the place the editor keeps for it, else the
// "//$g <1992 system> <easting> <northing>" line Rainsted writes into the scenery file or a file it includes near its top (the IRT
// sceneries); nullopt for a scenery not laid on the map. read once a scenery
std::optional<glm::dvec2> scenery_origin();

// the origin out of the //$g line of a text, PUWG 1992 metres (north, east); kilometres as Rainsted writes them are taken too
std::optional<glm::dvec2> parse_line(std::string const &Line);

// the georeference of a //$g line for the place of a scenery on the fictional planet (world.planet): PUWG 1992 as parse_line() reads
// it, in metres, and EU07-424 in kilometres; none for a line without the mark or of a system the game doesn't know
world_geometry::SceneryGeoreference ParseGeoreference(std::string const &Line);
// the georeference of the //$g line of the main scenery file alone, not of the files it includes, which may hold lines of their own
// for their own zero: the first such line of its first 200 lines, as the editor reads them. none for a PUWG 1992 point outside
// Poland, as for scenery_origin()
world_geometry::SceneryGeoreference MainFileGeoreference(std::string const &Scenariofile);

// a file of the scenery folder (Name, relative to it) to read whatever the case of its name, or the text of its stored file where it
// isn't there: a scenario stored only (world_source::StoreScenario()), or a file read from its stored file. empty if neither is there, or
// if DataPathAllowed() doesn't take the name, unless it's that of the scenario being run (Global.SceneryFile)
std::unique_ptr<std::istream> SceneryStream(std::filesystem::path const &Name);

// degrees (latitude, longitude) of a World point of a scenery of the Origin (north, east)
glm::dvec2 to_degrees(glm::dvec2 const &Origin, glm::dvec3 const &World);

} // namespace georeference
