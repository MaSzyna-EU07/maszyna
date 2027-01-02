/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include <glm/glm.hpp>

#include "world/worldimport.h"

// two sceneries of the binary format (a stored scenario and the packages of its maps, world/worldsource.h) joined into a new one, for
// the scenery editor (application/editormodemerge.h). nothing of the two is changed: the new scenery gets packages of its own. text
// sceneries aren't taken.
//
// the base stays where it is, the added one is placed in its coordinates: two sceneries laid on the same grid (//$g, PUWG 1992 or
// EU07-424) by the difference of their zeros, which is exact, the others by joining two ends of their tracks. where both have the same
// land, the tracks both have are left in one of them, and the rest goes to the scenery whose tracks are nearer. the names both use get a
// prefix in the added one, with all that refers to them, the parameters of the templates included
namespace scenery_merge {

// where the added scenery goes: turned about the vertical through its zero (degrees, as rotate of a scenery), then moved
struct Placement {
	glm::dvec3 shift{0.0};
	double turn{0.0};
};
glm::dvec3 Placed(Placement const &placement, glm::dvec3 const &point);

// a loose end of a rail track: nothing else ends there. outward: the unit direction the track would go on in
struct TrackEnd {
	glm::dvec3 point{0.0};
	glm::dvec3 outward{0.0};
	// the line it ends, and whether at its start
	std::size_t line{0};
	bool atStart{false};
};
// the axis of a rail track, as the plan draws it and as the tracks of two sceneries are compared
struct TrackLine {
	std::vector<glm::dvec3> points;
	std::size_t item{0};
	// which path of the item
	std::size_t path{0};
};

class Scene;

// how far a work on another thread is, 0 to 100, and whether it is to stop
struct Progress {
	std::atomic<int> percent{0};
	std::atomic<bool> stop{false};
};

// lets go of a scene where only its name is known
struct SceneRelease {
	void operator()(Scene *scene) const noexcept;
};

// a scenery read for a merge
class Scenery {
public:
	Scenery();

	// reads the stored scenario (relative to the folder of the sceneries) with its packages. returns the empty string on success, the
	// reason why it can't be merged otherwise. on any thread
	std::string Read(std::string const &sceneryFolder, std::string const &scenario, Progress *progress = nullptr);
	std::string const &Name() const;
	// the place of its zero, of its //$g line; Locate() sets the one the editor keeps for it, more exact than the line
	world_geometry::SceneryGeoreference const &Georeference() const;
	void Locate(world_geometry::SceneryGeoreference const &georeference);
	std::vector<TrackLine> const &Lines() const;
	std::vector<TrackEnd> const &Ends() const;
	// the middles (x, z) of the squares of landSquare metres it has objects or terrain in, for the plan
	static constexpr double landSquare{500.0};
	std::vector<glm::dvec2> Land() const;
	Scene const &Content() const { return *m_scene; }

private:
	std::unique_ptr<Scene, SceneRelease> m_scene;
};

// how a placement was found
enum class Match : std::uint8_t {
	// not on one grid: the user joins two ends of the tracks
	none,
	// by the zeros of the two on their grid
	grid,
	// by the grid, then moved so that the tracks both have fall on each other
	tracks
};
struct Suggestion {
	Placement placement;
	Match match{Match::none};
	// of tracks: how far the grid alone was from it, m
	double corrected{0.0};
};
Suggestion Suggest(Scenery const &base, Scenery const &added);
// the placement which puts the end of the added scenery (in its own coordinates) on the end of the base, the tracks going on in one
// line; without the turn only moved
Placement Join(TrackEnd const &base, TrackEnd const &added, bool turn);
// the added scenery drawn to the base as it's moved by hand: the nearest two ends within the reach (m, on the plan) which face each other
// put together, with the turn as Join() does, without it only moved. end: the only end of the added one to look at, all without it.
// none where no two are near enough
struct Snapped {
	Placement placement;
	glm::dvec3 point{0.0};
};
std::optional<Snapped> Snap(Scenery const &base, Scenery const &added, Placement const &placement, double reach, bool turn, std::optional<std::size_t> end = {});
// the end of a track of each nearest to the other on the plan, that of the added one as placed; none without ends
struct Joint {
	TrackEnd base;
	TrackEnd added;
};
std::optional<Joint> Nearest(Scenery const &base, Scenery const &added, Placement const &placement);
// the height (shift.y) which puts the end of a track of the added scenery nearest to one of the base at the height of that one
double LevelWith(Scenery const &base, Scenery const &added, Placement const &placement);
// the placement turned by the angle (degrees) about the point of the base (x, z)
Placement Turned(Placement const &placement, glm::dvec2 const &about, double angle);

struct Options {
	Placement placement;
	// the tracks both have stay those of the base, otherwise those of the added one
	bool keepBase{true};
	// where both have the same land, one of the two is left there: the tracks both have, the terrain and the objects. otherwise all
	// of both stays, one in the other
	bool divide{true};
	// the trains of the added scenario too; the time and the weather, which a scenario has one of, are those of the base
	bool trains{true};
	// a new track across the gaps between the ends of the two
	bool joinTracks{true};
	// the scenario made, relative to the folder of the sceneries (joined.scn)
	std::string result;
	// ahead of the names of the added scenery the base has too; empty: made of its name
	std::string prefix;
};

// a remark for the user: its text with {} in place of the values, for the translations, and the values
struct Remark {
	std::string text;
	std::vector<std::string> values;

	std::string Text() const { return Filled(text); }
	// the text translated, with the values put in
	std::string Filled(std::string_view translated) const;
};

// a place of the merged scenery to look at
struct Place {
	std::string text;
	glm::dvec3 point{0.0};
};
struct Report {
	// the tracks of one which the other has, left out; those cut where the other's begin
	std::size_t sameTracks{0};
	std::size_t cutTracks{0};
	// the objects and the triangles left out where the other scenery has the land
	std::size_t objects{0};
	std::size_t triangles{0};
	// what named only what was left out, left out too: events, circuits, launchers
	std::size_t logic{0};
	std::size_t trains{0};
	std::size_t renamed{0};
	// the ends of the two which meet as they are
	std::vector<Place> met;
	// the tracks added across the gaps, and where they are
	std::vector<Place> joined;
	// the ends facing each other left apart
	std::vector<Place> apart;
	// what to look at or can't be taken over
	std::vector<Remark> warnings;
	std::string prefix;
};

// whether the result can be made under the name: the empty string, or the reason
std::string CheckResult(std::string const &sceneryFolder, std::string_view result);
// works the merge out without writing it. returns the empty string on success, the reason why it can't be made otherwise
std::string Check(Scenery const &base, Scenery const &added, Options const &options, Report &report, Progress *progress = nullptr);
// makes the new scenery: its packages, its stored scenario and its index. a failure leaves nothing of it behind
std::string Make(Scenery const &base, Scenery const &added, Options const &options, Report &report, Progress *progress = nullptr);

} // namespace scenery_merge
