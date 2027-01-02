/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "utilities/functionref.h"
#include "application/editortool.h"
#include "editor/editorAlignment.hpp"
#include "editor/editorRailData.hpp"
#include "editor/editorRailDesign.hpp"
#include "editor/editorTrack.hpp"
#include "world/Segment.h"

#include <array>
#include <cstddef>
#include <functional>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <glm/glm.hpp>

class TTrack;

// F3 Tracks, From data: the lines of a railway map designed by the norms and laid as tracks (editor/editorRailData.cpp,
// editor/editorRailDesign.cpp)
class RailMapTool final : public editor_tool
{
  public:
	// PlaceScenery: opens where the scenery is placed on the map
	RailMapTool(editor_view const &View, editor_history &History, editor_laying &Laying, std::function<void()> PlaceScenery) : view{View}, history{History}, rules{Laying}, placeScenery{std::move(PlaceScenery)} {}
	// the area, the lines of the map and the tracks designed from them, while the window is open
	void draw_overlay() const override;
	void render_windows() override;
	bool IsOpen() const { return shown; }
	void Toggle() { shown = !shown; }
	std::string Folder() const; // of the maps of the lines, beside the terrain
	// the maps read again, and the window shown with them
	void Open()
	{
		readMap();
		shown = true;
	}

  private:
	struct Settings
	{
		int radius{1}; // chunks round the one under the camera
		float spacing{4.0f}; // m between the axes of the two tracks of a double line
		float piece{100.0f}; // m, the pieces of track no longer
		rail_data::stretch_settings data;
	};
	// a stretch of a line of the map in the plan of the scenery
	struct MapLine
	{
		rail_data::stretch stretch;
		std::vector<glm::dvec2> bends;
		std::vector<glm::dvec2> points; // of the map, the ones the stretch was made of
	};
	// a stretch designed as the axis of its line, in pieces
	struct LinePlan
	{
		std::size_t line{0};
		float spacing{4.0f}; // the settings it was designed with
		float piece{100.0f};
		alignment::limits norms;
		alignment::transition_shape shape{alignment::transition_shape::cubic_parabola};
		bool pair{false}; // two tracks, either side of the axis
		rail_design::plan design;
		rail_design::deviation deviation;
		std::vector<segment_data> axis;
		std::vector<double> speeds; // km/h, of the pieces
		std::vector<std::vector<segment_data>> tracks; // in the plan, not at their heights yet: the axis, or the two beside it
		std::size_t waiting{0}; // pieces within the area not laid yet
	};
	void countWaiting();
	glm::dvec2 worldOf(glm::dvec2 const &Map) const; // east and north of PUWG 1992 as x and z of the scenery
	void readMap();
	void makeLines();
	void area(glm::dvec2 &Low, glm::dvec2 &High) const;
	std::vector<std::size_t> linesInArea() const;
	bool isCurrent(LinePlan const &Plan) const; // designed with the settings there are now
	void designTracks();
	bool isLaid(segment_data const &Piece) const;
	std::vector<std::pair<std::size_t, std::size_t>> runsOf(LinePlan const &Plan) const;
	std::optional<editor_track::snap_target> jointAt(glm::dvec2 const &At) const;
	bool isMissed(glm::dvec2 const &At, glm::dvec2 const &Heading) const;
	std::size_t fitHeights(std::vector<segment_data> &Run, double Speed, double Offset) const;
	void createPaths(LinePlan const &Plan, std::vector<segment_data> const &Pieces, std::size_t Track, std::size_t First, std::vector<TTrack *> &Created) const;
	std::size_t layPlan(LinePlan const &Plan, std::vector<TTrack *> &Created, std::size_t &Missed) const;
	void layTracks();
	using LinePen = function_ref<void(std::vector<glm::dvec2> const &, unsigned int, float)>; // draws a line on the ground
	void drawPlan(LinePen Line, LinePlan const &Plan) const;
	void renderLines();
	void renderPlans();
	void renderSettings();
	void renderPanel();

	editor_view const &view;
	editor_history &history;
	editor_laying &rules;
	std::function<void()> placeScenery;
	bool shown{false}; // the window of the railway map, opened from the toolbar of the Tracks
	std::array<int, 3> counted{0, 0, -1}; // the chunk of the camera and the radius the waiting pieces were counted for
	Settings settings;
	rail_data::stretch_settings cutWith; // the settings the stretches were made with
	std::optional<glm::dvec2> placedBy; // the origin of the scenery the lines were placed by
	rail_data::dataset mapData;
	std::vector<MapLine> mapLines;
	std::vector<LinePlan> designs;
	bool mapRead{false};
	std::string status;
};
