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
#include "world/TrackPointDefinition.h"

#include <cstddef>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

class TrackPoint;

// what a step of the history of the points of the train protection changed
struct TrackPointChanges
{
	std::vector<std::pair<TrackPoint *, TrackPointDefinition>> changed; // the points changed, with what they were before
	std::vector<TrackPoint *> created;
	std::vector<TrackPoint *> removed;

	bool empty() const { return changed.empty() && created.empty() && removed.empty(); }
};

// the points of the train protection (ATP) on the tracks: placed by a click on a track, their facing, cell, data and model set,
// listed. the SHP resonators for now, the points of the other systems once these are in the simulator
class AtpTool final : public editor_tool
{
  public:
	AtpTool(editor_view &View, editor_history &History) : view{View}, history{History} {}
	void update() override;
	void draw_overlay() const override;
	void render_options() override;
	void forget(scene::basic_node const *Node) override;
	editor_selftest_result selftest(std::string const &Command, std::istringstream &Words) override;
	void SetOpen(bool const Open) { open = Open; }
	bool IsOpen() const { return open; }
	// what a click at the point of the track under the mouse does, for the label at the mouse; Valid: it does something
	std::string Hover(TTrack const *Track, glm::dvec3 const &Point, bool &Valid);
	// the click the last Hover() told of: a point placed, or the one under the mouse selected
	void Click();
	// the tracks given changed, all of them if none is given: the points on them follow them
	void TracksChanged(std::vector<TTrack *> const &Tracks);
	// a step of the history made or taken back: the panel shows the points as they are now
	void AfterHistory();
	// the selected point, nullptr for none
	TrackPoint *Selected() const { return selected; }
	// the step of the history given made (Undo false) or taken back. the points as they are before it go to Opposite
	static void Restore(TrackPointChanges const &Changes, bool const Undo, TrackPointChanges &Opposite);

  private:
	editor_view &view;
	editor_history &history;
	bool open{false};
	// what the next point placed is like
	int towards{0}; // of the trains it faces: 0 both ways, 1 those running away from the camera, 2 those running towards it
	bool withModel{true};
	// what the mouse is over
	TrackPoint *hovered{nullptr};
	TTrack const *target{nullptr};
	glm::dvec3 targetPlace{0.0}; // on the axis of the target
	glm::dvec3 targetWay{0.0, 0.0, 1.0}; // of the target there, towards the end of its path
	// the selected point and its fields being edited
	TrackPoint *selected{nullptr};
	TrackPointDefinition draft;
	double draftOffset{0.0}; // of the draft along its track
	std::string status;
	bool refused{false};

	void select(TrackPoint *Point);
	// the facing of a point placed now: the way the trains it faces run, as the panel gives it, against the way of its track
	TrackPointFacing facingOf(glm::dvec3 const &Way) const;
	TrackPoint *place(TTrack const &Track, glm::dvec3 const &Point, TrackPointFacing const Facing);
	// the draft given to the selected point: one step of the history
	void commit();
	void removeSelected();
	void refuse(std::string Text);
	void renderNew();
	void renderSelected();
	void renderList();
	bool renderModel(TrackPointModel &Model);
	bool renderData(std::vector<std::pair<std::string, std::string>> &Data);
	void focus(TrackPoint const &Point);
	void selftestPlace(std::map<std::string, std::string> const &Values);
	void selftestSet(std::map<std::string, std::string> const &Values);
	void selftestCount() const;

	static TrackPoint *create(TrackPointDefinition const &Definition);
	static void apply(TrackPoint &Point, TrackPointDefinition const &Definition);
	static void remove(std::vector<TrackPoint *> const &Points);
	static void revive(std::vector<TrackPoint *> const &Points);
};
