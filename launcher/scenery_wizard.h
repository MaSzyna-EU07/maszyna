/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "application/uilayer.h"
#include "editor/editorGeoMap.hpp"
#include "editor/editorProjectSetup.hpp"
#include "editor/editorPlaces.hpp"

#include <array>
#include <cstdint>
#include <future>
#include <string>
#include <vector>

namespace ui
{

class scenerywizard_panel : public ui_panel
{
  public:
	scenerywizard_panel();
	~scenerywizard_panel() override;

	void render_contents() override;

  private:
	// how the range of the aerial photos is given: a square around the centre, or an area of the user's clicked on the map
	enum class range_shape
	{
		square,
		drawn
	};

	void render_form();
	void render_place();
	// the search of a town or a village by name under the coordinates, asked on Enter or with the button, never as it's typed
	void render_town_search();
	// the list of the places found; a click goes to one
	void render_town_list();
	// the centre put on the place, unless its position can't be used
	void go_to_town(editor_places::place const &Place);
	// the centre put on Point, PUWG (east, north), and the map taken there
	void centre_on(glm::dvec2 const &Point);
	void render_range();
	void render_square_sides();
	void render_drawing();
	void render_range_told() const;
	// the last step: what's drawn, the assumptions of the project, a fictional scenery too (it has norms as any other)
	void render_setup(int const Step);
	void pick(glm::dvec2 const &Point);
	// the range as it's written to the scenery, PUWG (east, north); empty while there's none
	std::vector<glm::dvec2> range() const;
	// why the scenery can't be created yet, as the user reads it; empty when it can
	std::string missing(bool const Named, bool const Exists) const;
	void show_range();
	// the corners of an area of the user's clicked on the map from now on; ended kept (with three corners at least) or given up,
	// the area there was before back then
	void start_drawing();
	void stop_drawing(bool const Keep);
	bool create_scenery();

	editor_map m_map;
	bool m_realistic{true};
	std::array<char, 64> m_filename{};
	std::array<char, 128> m_title{};
	std::array<char, 64> m_place{};
	std::array<char, 64> m_town{};   // the name typed in the search
	editor_places::search m_towns;   // the places found for it, asked of the geocoding service of GUGiK
	bool m_town_listed{false};       // the list is shown: from a search until a place is gone to
	std::string m_status;
	range_shape m_shape{range_shape::square};
	int m_side{2}; // km, the side of the square
	std::vector<glm::dvec2> m_drawn; // the area of the user's
	bool m_drawing{false};           // its corners are being clicked
	std::vector<glm::dvec2> m_before; // the area there was before the drawing began, back with Cancel
	project_setup::setup m_setup; // written into the scenery, //$j
};

} // namespace ui
