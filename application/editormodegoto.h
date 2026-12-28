/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "application/editortool.h"
#include "editor/editorGeoMap.hpp"
#include "editor/editorPlaces.hpp"
#include "editor/editorTerrainStreamer.hpp"

#include <array>
#include <cstddef>
#include <limits>
#include <optional>
#include <string>
#include <vector>

#include <glm/glm.hpp>

// Map, Go to: the map with the camera, the towns and villages found, the places of the camera kept
class GoToWindow final : public editor_tool
{
  public:
	explicit GoToWindow(editor_view &View) : view{View} {}
	void render_windows() override;
	bool IsOpen() const { return shown; }
	void Toggle() { shown = !shown; }

  private:
	struct CameraPlace
	{
		glm::dvec3 position{0.0};
		glm::dvec3 angle{0.0}; // pitch, yaw, roll
		std::string name;
	};
	void goToPlan(glm::dvec2 const &Plan); // the camera taken to x, z of the scenery
	void readPlaces();
	void writePlaces() const;
	void renderMap(std::optional<glm::dvec2> const &Origin);
	void renderTowns(std::optional<glm::dvec2> const &Origin);
	// the list of the places found; a click shows one on the map, a double click goes there
	void renderFound(std::optional<glm::dvec2> const &Origin);
	void renderPlaces();

	editor_view &view;
	terrain_streamer &streamer{EditorTerrain};
	bool shown{false};
	editor_map map;
	std::array<char, 64> query{};
	std::size_t chosenTown{std::numeric_limits<std::size_t>::max()}; // of the places found, the one chosen: none before a search
	editor_places::search towns; // the places found for the name, asked of GUGiK's UUG
	std::vector<CameraPlace> places;
	std::string placesOf; // the scenery they were read for
	std::array<char, 64> placeName{};
};
