/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "application/editormodeatpetcs.h"
#include "application/editortool.h"
#include "world/EtcsBalise.h"
#include "world/TrackPointDefinition.h"

#include <array>
#include <cstddef>
#include <map>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

class TrackPoint;
struct ImDrawList;

// what is wrong with a point of the train protection: an error, which keeps it from working as it is meant to, or a warning
struct AtpProblem
{
	bool error{false};
	std::string text;
};

// a balise group the autobind couldn't bind to a signal, with the signal nearest to it in a straight line
struct AtpUnbound
{
	TrackPoint *point{nullptr};
	std::string signal; // none if the editor knows no signal
	double distance{0.0}; // [m]
	bool read{true}; // a track reads the signal, so the trains see it
	bool locked{false}; // bound to a signal ahead, but its layer can't be changed
};

// what a step of the history of the points of the train protection changed
struct TrackPointChanges
{
	std::vector<std::pair<TrackPoint *, TrackPointDefinition>> changed; // the points changed, with what they were before
	std::vector<TrackPoint *> created;
	std::vector<TrackPoint *> removed;

	bool empty() const { return changed.empty() && created.empty() && removed.empty(); }
};

// the points of the train protection (ATP) on the tracks: placed by a click on a track or at the signals, dragged from track to
// track, bound to the signals they stand before, their facing, cell, data and model set, listed. the SHP resonators for now, the
// points of the other systems once these are in the simulator
class AtpTool final : public editor_tool
{
  public:
	AtpTool(editor_view &View, editor_history &History, editor_signals &Signals) : view{View}, history{History}, signals{Signals} {}
	void update() override;
	void draw_overlay() const override;
	void render_options() override;
	void forget(scene::basic_node const *Node) override;
	editor_selftest_result selftest(std::string const &Command, std::istringstream &Words) override;
	void SetOpen(bool const Open)
	{
		open = Open;
		if (false == Open)
			grab = {};
	}
	bool IsOpen() const { return open; }
	// what a click at the point of the track under the mouse does, for the label at the mouse; Valid: it does something
	std::string Hover(TTrack const *Track, glm::dvec3 const &Point, bool &Valid);
	// the press the last Hover() told of: a point placed, or the one under the mouse selected and taken to be dragged
	void Click();
	// a point taken by the press is dragged: Drag() follows the track under the mouse each frame, Release() puts it there
	bool Grabbing() const { return grab.active; }
	void Drag(TTrack const *Track, glm::dvec3 const &Point);
	void Release();
	// the point given selected and the camera taken to it (its model clicked elsewhere in the editor)
	void SelectPoint(TrackPoint *Point);
	// the tracks given changed, all of them if none is given: the points on them follow them
	void TracksChanged(std::vector<TTrack *> const &Tracks);
	// the signal moved from where Before tells to where After does: the points bound to it go with it, as far before it as they
	// stood. returns: what they changed, a part of the step of the history of the move
	TrackPointChanges FollowSignal(standing_signal const &Before, standing_signal const &After);
	// a step of the history made or taken back: the panel shows the points as they are now
	void AfterHistory();
	// the selected point, nullptr for none
	TrackPoint *Selected() const { return selected; }
	// the label of a variant in the list: its name, or the track of a variant of the route
	static std::string VariantLabel(std::string const &Variant);
	// the step of the history given made (Undo false) or taken back. the points as they are before it go to Opposite
	static void Restore(TrackPointChanges const &Changes, bool const Undo, TrackPointChanges &Opposite);

  private:
	// a point being dragged to another place
	struct Grab
	{
		bool active{false};
		bool moved{false}; // the mouse went farther than a click
		glm::dvec2 pressed{0.0}; // [px] where the press was
		TTrack const *track{nullptr}; // where it goes, nullptr while it's over no rail track
		double offset{0.0};
		glm::dvec3 place{0.0};
		glm::dvec3 way{0.0, 0.0, 1.0};
	};
	// a signal found ahead of a place on the tracks
	struct SignalAhead
	{
		standing_signal const *signal{nullptr};
		double distance{0.0}; // [m] along the tracks
		int way{1}; // the trains reading it run 1: towards the end of the path of the track of the place, -1: towards its start
	};

	editor_view &view;
	editor_history &history;
	editor_signals &signals;
	bool open{false};
	// what the next point placed is like
	int towards{0}; // of the trains it faces: 0 both ways, 1 those running away from the camera, 2 those running towards it
	bool withModel{true};
	physics::AtpSystem newSystem{physics::AtpSystem::shp};
	// a balise group of the ETCS placed: 0 at a signal, its authority given by the route ahead, 1 the order of a level transition,
	// 2 the announcements of the track ahead only (track conditions, restrictions, a text), filled in once it's selected
	int baliseKind{0};
	int transitionLevel{1}; // 0, 1, 2, 3 the national system SHP
	int transitionDistance{300}; // [m] from the balise group to the border
	int transitionRbc{1};
	double baliseApproach{10.0}; // [m] before the signal its balise group goes
	bool bindNew{true}; // a point placed by hand belongs to the signal ahead of it
	// the points placed at the signals
	double approach{200.0}; // [m] before the signal
	// the signals they go with: main, block, warning discs, crossing warning discs (off, as before them)
	std::array<bool, 4> kinds{true, true, true, false};
	// what the mouse is over
	TrackPoint *hovered{nullptr};
	TTrack const *target{nullptr};
	glm::dvec3 targetPlace{0.0}; // on the axis of the target
	glm::dvec3 targetWay{0.0, 0.0, 1.0}; // of the target there, towards the end of its path
	double targetOffset{0.0};
	Grab grab;
	// the selected point and its fields being edited
	TrackPoint *selected{nullptr};
	TrackPointDefinition draft;
	EtcsBaliseContent etcsDraft; // what the draft transmits, of a balise group of the ETCS: of the variant edited
	std::string etcsVariant; // the variant of the content edited, none for what is always sent
	std::array<char, 64> pickFilter{}; // of the list of the names of the scenery picked from
	std::array<char, 32> newVariant{};
	// a place of the content of the selected balise group picked on the tracks, and the distance under the mouse
	std::optional<EtcsPick> pick;
	std::optional<double> pickAt;
	std::string pickTrack; // the track under the mouse a variant of the route is for
	// [m] ahead of the selected group, the end of the authority it gives, as the preview found it
	std::optional<double> previewEnd;
	// [m] ahead of the selected group, its own signal while it shows stop and the group gives no authority
	std::optional<double> previewStop;
	// the points with problems, as all of them were checked last
	std::vector<std::pair<TrackPoint *, std::vector<AtpProblem>>> checked;
	bool checkedAll{false};
	// the balise groups the last autobind left unbound
	std::vector<AtpUnbound> unbound;
	bool autobound{false};
	double draftOffset{0.0}; // of the draft along its track
	std::string status;
	bool refused{false};
	// the signals of the scenery as they were looked at last, and those standing by each track
	std::vector<standing_signal> known;
	std::unordered_map<TTrack const *, std::vector<std::size_t>> knownOn;
	// where the trains meet each of them on the track it stands by in knownOn: the route past the track of its event, where the
	// signal stands beyond it
	struct KnownPlace
	{
		double offset{0.0}; // [m] along the path of the track
		int way{1}; // of the trains reading it
	};
	std::vector<KnownPlace> knownPlaces;
	double knownTime{-100.0};

	void select(TrackPoint *Point);
	// the facing of a point placed now: the way the trains it faces run, as the panel gives it, against the way of its track
	TrackPointFacing facingOf(glm::dvec3 const &Way) const;
	TrackPoint *place(TTrack const &Track, double const Offset, TrackPointFacing const Facing);
	// the draft given to the selected point: one step of the history
	void commit();
	void removeSelected();
	// the point moved belongs to the signal ahead of its new place, where it belongs to one at all
	void bindMoved(TTrack const &Track, double Offset);
	// the selected point moved to the place given, keeping the way the trains it faces run: one step of the history
	void moveSelected(TTrack const &Track, double const Offset);
	void refuse(std::string Text);
	TrackPoint *pointUnderMouse() const;
	// the signals looked at again, at once (Force) or once they were looked at a while ago
	void refreshSignals(bool const Force);
	bool takes(standing_signal const &Signal) const;
	// what became of one signal as points are placed at all of them
	enum class Placing { skipped, bound, older, blocked, placed };
	Placing placeAtSignal(standing_signal const &Signal, TrackPointChanges &Changes) const;
	// the nearest signal the point gets bound to, ahead of the place for the trains it faces, none if there's none near: of the kinds
	// chosen, or of the Kind given
	std::optional<SignalAhead> signalAhead(TTrack const &Track, double const Offset, TrackPointFacing const Facing, std::string_view const Kind = {}) const;
	standing_signal const *signalNamed(std::string const &Name) const;
	// what a balise group of the ETCS placed now is: its kind and the data of its level transition, or the signal it belongs to
	void defineBalise(TrackPointDefinition &Definition, TTrack const &Track, double const Offset) const;
	void renderBalise();
	// the definition bound to the signal ahead of the place (of the kinds chosen, or of the Kind given), or to none
	void bind(TrackPointDefinition &Definition, TTrack const &Track, double const Offset, std::string_view const Kind = {}) const;
	// an SHP point Approach before each signal of the kinds chosen which has none: one step of the history
	void placeAtSignals();
	// each balise group which gives the authority and belongs to no signal bound to the signal ahead of it: one step of the
	// history; those it can't bind go to unbound
	void autobind();
	void renderAutobind();
	// the group with the known signal nearest to it in a straight line
	AtpUnbound nearestSignal(TrackPoint &Point) const;
	void renderNew();
	void renderSignals();
	void renderPlaceAtSignals();
	void renderSelected();
	// the parts of the selected point panel. returns: true once the draft changed
	bool renderOffset(TTrack const &Track);
	bool renderFacing();
	bool renderSystemFields();
	bool renderModelOptions(TTrack const *Track);
	void renderBinding();
	void renderList();
	// one point of the list of the scenery: selectable, marked as it was found when checked last
	void renderListEntry(TrackPoint *point);
	bool renderModel(TrackPointModel &Model);
	// the variants of the content of the selected balise group, the one edited chosen. returns: true once the draft changed
	bool renderVariants();
	// the popup naming a new variant, or sending one by the route
	void renderNewVariantPopup();
	// the events the selected point runs as a train runs over it. returns: true once the draft changed
	bool renderEvents();
	// a name typed, or picked from those of the scenery: of the events, or of the memory cells. returns: true once it changed
	bool nameField(char const *Label, std::string &Value, bool const Events);
	// the name of the signal the point belongs to typed, or picked of the signals the editor knows and those known by their memory
	// cell <name>_sem_mem, the nearest first: where the search for the signal ahead doesn't find it
	bool signalField(std::string &Value);
	// the draft bound to the signal named (none for empty), what a balise group sends always kept as it was: bound to a signal it
	// doesn't start giving the authority of its route
	void setSignal(std::string_view Name);
	// what is wrong with the point, as its definition given would be (editormodeatpcheck.cpp)
	std::vector<AtpProblem> problemsOf(TrackPoint const &Point, TrackPointDefinition const &Definition) const;
	void referenceProblems(TrackPoint const &Point, TrackPointDefinition const &Definition, std::vector<AtpProblem> &Problems) const;
	void etcsProblems(TrackPoint const &Point, TrackPointDefinition const &Definition, std::vector<AtpProblem> &Problems) const;
	// what the PKP PLK asks of a group of the speed of its track: the overlap (Ie-4), the place before a temporary restriction
	// (Ie-30), an infill group before its signal (Ie-4 § 59)
	void plkProblems(TrackPoint const &Point, TrackPointDefinition const &Definition, EtcsBaliseContent const &Content, std::vector<AtpProblem> &Problems) const;
	// [m] along the tracks from the point to where the trains it faces read the signal; none if it isn't ahead of it
	std::optional<double> distanceToSignal(TrackPoint const &Point, standing_signal const &Signal) const;
	// the problems of the selected point as it's edited
	void renderProblems() const;
	// what a train running over the selected balise group reads there: the route ahead as it's set now, what the group adds
	void renderPreview();
	// all the points checked at once, those with problems listed
	void checkAll();
	// the point changed checked anew, in the list of the last check
	void checkChanged(TrackPoint &Point);
	void renderCheckAll();
	// the stretches of the content of the selected balise group drawn along the route ahead of it
	void drawSpans(ImDrawList *Drawlist) const;
	// [m] along the route ahead of the selected group to the place of the track nearest the point; none off the route. the route is
	// the one of the variant edited: over its track, of a variant of the route
	std::optional<double> pickDistance(TTrack const *Track, glm::dvec3 const &Point) const;
	// a route from the selected group runs over the track: the switches ahead can lead it there
	bool reachableVia(TTrack const &Track) const;
	bool renderData(std::vector<std::pair<std::string, std::string>> &Data) const;
	void focus(TrackPoint const &Point);
	void selftestPlace(std::map<std::string, std::string, std::less<>> const &Values);
	void selftestSet(std::map<std::string, std::string, std::less<>> const &Values);
	void selftestSystem(std::map<std::string, std::string, std::less<>> const &Values);
	void selftestMove(std::map<std::string, std::string, std::less<>> const &Values);
	void selftestCount() const;
	void selftestPick(std::map<std::string, std::string, std::less<>> const &Values);
	void selftestSelect(std::map<std::string, std::string, std::less<>> const &Values);
	void selftestSignals(std::map<std::string, std::string, std::less<>> const &Values);
	void selftestSignalNames(std::map<std::string, std::string, std::less<>> const &Values) const;
	void selftestAutobind();
	// atpcheck: the problems of every point told in the log, as Check all the points finds them
	void selftestCheck();
	// atpmessage: what a train reads at the selected balise group now, in the log
	void selftestMessage() const;

	static TrackPoint *create(TrackPointDefinition const &Definition);
	static void apply(TrackPoint &Point, TrackPointDefinition const &Definition);
	static void remove(std::vector<TrackPoint *> const &Points);
	static void revive(std::vector<TrackPoint *> const &Points);
};
