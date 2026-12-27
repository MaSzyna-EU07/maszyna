/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// a point of the train protection (ATP) on a track: an SHP resonator, and in time the points of the other systems (balises,
// magnets, loops). the scenery entry is in world/TrackPointDefinition.h. the point lies on the axis of its track, at a distance
// from the start of the path; the antenna of the cab a train is driven from reads it when it runs over it (TDynamicObject), and
// the vehicle hands what it tells to its train protection (physics::Vehicle::AtpRead())

#pragma once

#include <unordered_map>
#include <vector>

#include "scene/scenenode.h"
#include "utilities/Names.h"
#include "world/TrackPointDefinition.h"

class TTrack;
class TMemCell;
class TDynamicObject;
class TAnimModel;
class cParser;

class TrackPoint : public scene::basic_node
{
  public:
	explicit TrackPoint(scene::node_data const &Nodedata);
	// restores the point from its scenery entry, after the keyword of the node, up to and including the closing statement
	void ImportFrom(cParser &Input, glm::dvec3 const &Offset);
	// the point of its definition as read (ReadTrackPoint()), from the text or from its record alike, with what couldn't be read
	void ImportFrom(TrackPointDefinition Definition, std::vector<std::string> const &Problems, glm::dvec3 const &Offset);
	TrackPointDefinition const &Definition() const { return definition; }
	// replaces what the point is. what it lies on stays: it's up to the caller to bind it again and show its model
	void Define(TrackPointDefinition const &Definition);
	// puts the point on its track and finds its cell, as they are at the moment. returns: false if no track takes it
	bool Bind();
	void Unbind();
	// the track it lies on, nullptr while there's none
	TTrack *Track() const { return track; }
	// [m] along the path of its track, from its start
	double Offset() const { return offset; }
	// on the axis of the track
	glm::dvec3 const &Place() const { return place; }
	// the way the path of the track goes at the point, towards its end, a unit in the plan
	glm::dvec3 const &Way() const { return way; }
	// the way the trains it faces run, a unit in the plan: of those running towards the end of the path, unless it faces the others
	glm::dvec3 Facing() const;
	// the point is read by a train running over it towards the end of the path of its track (Along), or towards its start
	bool ReadBy(bool const Along) const;
	// what the point tells such a train, the cell of a switched point read now
	physics::AtpTelegram Telegram(bool const Along) const;
	// the events of the point put in the queue for the train of the Owner running over it towards the end of the path (Along) or
	// towards its start, which the train protection of the train Read or not
	void RunEvents(bool const Along, bool const Read, TDynamicObject const *Owner) const;
	// the variant of the data the cell of the point selects: its text in lower case; empty for a point without a cell
	std::string Variant() const;
	// puts the model of the point in the scene, or takes it back
	void Show();
	void Hide();
	// puts the model given in the scene in place of the one of the point, until it's shown again (a model being edited)
	void Preview(TrackPointModel const &Look);
	// the node is one of the models of the point put in the scene
	bool Shows(scene::basic_node const *Node) const;
	// the models of the point in view, out of it while its cell says "hide"
	void FollowCell() const;
	// members
	bool m_editorremoved{false}; // removed in the editor; kept around so the removal can be undone

  private:
	void showModel(TrackPointModel const &Look);
	float radius_() const override;
	void serialize_(std::ostream &Output) const override;
	void deserialize_(std::istream &Input) override;
	void export_as_text_(std::ostream &Output) const override;

	TrackPointDefinition definition;
	TTrack *track{nullptr};
	double offset{0.0};
	glm::dvec3 place{0.0};
	glm::dvec3 way{0.0, 0.0, 1.0};
	TMemCell *memcell{nullptr};
	std::vector<TAnimModel *> models; // made by the game, not a part of the scenery: one, or one for each balise of a group
};

// the points of the train protection present in the scene
class TrackPointTable : public basic_table<TrackPoint>
{
  public:
	// puts the points on their tracks, once the tracks of the scenery are tied together
	void Bind();
	// puts the models of the points in the scene, once it's ready to take them; the ones made from then on are put in at once
	void CreateModels();
	bool ModelsReady() const { return modelsPlaced; }
	// the models of the points in view or out of it, as their cells say now
	void FollowCells() const;
	// the points by the tracks they lie on, made anew after a point or a track changed
	void Reindex();
	// there are points on the tracks: the trains look for them
	bool Active() const { return false == index.empty(); }
	// the points lying on the track, by their distance from the start of its path; nullptr for none
	std::vector<TrackPoint *> const *On(TTrack const *Track) const;
	// the point whose model is the node given, nullptr for none
	TrackPoint *OfModel(scene::basic_node const *Node) const;

  private:
	std::unordered_map<TTrack const *, std::vector<TrackPoint *>> index;
	bool modelsPlaced{false};
};
