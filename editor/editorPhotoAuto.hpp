/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cstddef>
#include <optional>
#include <unordered_map>
#include <vector>
#include <glm/glm.hpp>

#include "editor/editorPhotoFollow.hpp"
#include "editor/editorTraceStation.hpp"

// The tracks of an area of the aerial photo found by themselves. The photo is looked at along lines across the area for the axis of a
// track (editor/editorPhotoSnap); from each axis found the track is followed both ways (editor/editorPhotoFollow), straight on through
// the turnouts, till it runs into a track found before or isn't seen any more. Where one runs into another there's a turnout: of the
// catalogue, the one whose diverging track fits the axis of the track leaving (editor/editorTraceStation), on a curve too.
//
// The domain alone: the photo comes from the caller; no scene; the plan in metres.
namespace photo_auto
{

struct seed
{
	glm::dvec2 point{0.0};
	glm::dvec2 way{0.0, 1.0};
	double strength{0.0};
};

// a track found; an end running into another one tells which one
struct track
{
	std::vector<photo_follow::point> axis; // from one end to the other, along from its first point
	int from{-1};
	int into{-1};
	int shape{-1}; // of the turnouts at its ends, where its rails told it: a crossover
	double length() const { return axis.empty() ? 0.0 : axis.back().along; }
};

// a turnout: on the track Main, of the shape of the catalogue given, from Start along its axis the way Direction, its diverging track to
// the side (+1 left of the way it runs), the track Branch leaving it
struct turnout
{
	int main{-1};
	int branch{-1};
	bool branch_start{true}; // the branch leaves it with its first point, or with its last
	int shape{-1};
	double start{0.0};
	double length{0.0};
	int direction{1};
	int side{1};
	double rms{0.0}; // m, the axis of the branch off the diverging track
	glm::dvec2 tip{0.0};
	glm::dvec2 end{0.0};     // of the diverging track
	glm::dvec2 heading{0.0}; // there, away from the turnout
	bool beyond_frog{false}; // told by the branch beyond the frog alone, up to there it was seen too badly
	bool doubtful{false}; // its branch was looked for far from where it was seen, and the photo shows the track alone there: none, more likely
	double alike{0.0}; // how alike the photo is to its blades and rails there
};

// the straight piece of a crossover, from the track From to the track To: its middle, half way between them, and the way it runs
struct crossover
{
	int from{-1};
	int to{-1};
	glm::dvec2 middle{0.0};
	glm::dvec2 way{0.0, 1.0};
	std::vector<glm::dvec2> axis; // of its own, between the two
	int shape{-1}; // of its turnouts
	double strength{0.0}; // grey levels its rails are darker than what's beside them, the fainter half of the fainter one
	double plain{1.0}; // how plain the rails of the two tracks are there: 1 as plain as usual, less on a pale photo
};

// a slip, or a crossing alone: on the track Main, the other track crossing it at its middle cut in two there, Before and After
// a kind of slip, or of crossing, looked for
struct slip_pattern
{
	double ratio{9.0};   // 1 in that
	double radius{190.0}; // m, of its curves; 0: a crossing alone
	double half{17.0};   // m from its middle to its end
};

struct slip
{
	int main{-1};
	glm::dvec2 middle{0.0};
	glm::dvec2 way{0.0, 1.0};    // of the main track
	glm::dvec2 across{0.0, 1.0}; // of the crossing one, the same way about
	int side{1};                 // +1: the crossing track goes over to the left of the main one
	int curves{0};               // 2 a double slip, 1 a single one, 0 a crossing
	int before{-1};              // the track it goes on as on either side, beginning there with its first point; -1 none found
	int after{-1};
	double strength{0.0};
	slip_pattern pattern;
	double turned{0.0}; // degrees from the track it was looked for at
};

// the axis of a track as a line: a point at the distance along it and the way there; and back, how far along it a point is and how far to
// the left of it
std::pair<glm::dvec2, glm::dvec2> point_on(track const &Track, double Along);
glm::dvec2 place_by(track const &Track, glm::dvec2 const &Point, double Near, double Within = 100.0);

class finder
{
  public:
	finder(photo_follow::photo_source Photo, double Rails);
	// the track through the seed followed and kept, unless one found before runs there; true: a track more
	bool follow(seed const &Seed, photo_follow::progress const &Progress = {});
	// the tracks leaving one found at a turnout, looked for beside it from a distance along it to another: a short one, as a trap siding,
	// may lie between the lines
	// tracks standing beside a track found, some metres off to either side of it and about its way: the others of a station, of a fan
	std::vector<seed> seeds_around(int const Track, double const From, double const To) const;
	std::vector<seed> seeds_beside(int Track, double From, double To) const;
	// tracks beyond an open end of one, any way they run within some tens of degrees of its own: of a fan whose throat the photo hides, or
	// beyond a road and a train
	std::vector<seed> seeds_beyond(int Track) const;
	// the crossovers between a track and the ones beside it to its left, from a distance along it to another: between two tracks a few
	// metres apart nothing but the straight piece from frog to frog shows of one, too short to be followed. Looked for half way between
	// the two, at the angles of the turnouts (1 in Ratios); where a track found runs there already none is told
	std::vector<crossover> crossovers(int Track, double From, double To, std::vector<double> const &Ratios) const;
	// which turnouts it's made of: the ones whose rails, from tip to tip, are the darkest on the photo; nothing where none are
	std::optional<crossover> judged(crossover const &Crossover, std::vector<trace_station::turnout_shape> const &Shapes) const;
	// the turnouts but those told upon a slip, whose blades and frogs look like theirs
	static std::vector<turnout> off_slips(std::vector<turnout> Turnouts, std::vector<slip> const &Slips);
	// the same for the short tracks followed from one track to the one beside it: how many are crossovers whose rails tell the turnouts
	int judge_crossovers(std::vector<trace_station::turnout_shape> const &Shapes);
	// one of them made a track, from the one to the other
	void add(crossover const &Crossover);
	// the slips and crossings of the patterns on the track, their rails looked for on the photo along it; at each place the one most alike
	std::vector<slip> slips(int Track, std::vector<slip_pattern> const &Patterns) const;
	// where two tracks come together at an angle; and the slip there however it lies, for the tracks followed through one may have taken
	// its curves: no track is told of it
	std::vector<seed> meeting_places() const;
	std::optional<slip> slip_near(seed const &Place, std::vector<slip_pattern> const &Patterns) const;
	// a slip looked for freely is one only where a track goes on at each of its four ends. The two are led straight through it, for the ones
	// followed may have gone round by its curves; false: it's none, or what goes on there can't be led through
	bool lead_through(slip &Slip);
	// the tracks cut at them, the best first, each place once: what's left are the ones both the tracks of which are there
	std::vector<slip> cut_at(std::vector<slip> Slips);
	// a track known already
	void add(track const &Track);
	std::vector<track> const &tracks() const { return m_tracks; }
	// how much fainter than on the photos of 6 cm the rails between two tracks may show, on coarser ones: a share of the usual
	void rails_fainter(double const Share) { m_fainter = Share; }
	// the axes the photo shows along the line from A to B, looked for every Step metres, each once: past the tracks found already, and by
	// them, as tracks beside run about the same way, that way alone. Lines may be gone through at the same time, not while one is followed
	std::vector<seed> seeds_along(glm::dvec2 const &A, glm::dvec2 const &B, double Step = 2.0) const;
	// the turnouts where the tracks run into others, of the shapes of the catalogue; Preferred where the photo doesn't tell which
	std::vector<turnout> turnouts(std::vector<trace_station::turnout_shape> const &Shapes, int Preferred) const;
	// two tracks ending where one goes on into the other, as in the throat of a station where a turnout parted them, made one; how many were
	int connect();
	// a short track the greater part of which was led on, not seen, forgotten, and one whose two rails aren't alike: the frames of flat
	// wagons look like rails here and there, so do the roofs of a train and the slabs of a platform;
	// how many were
	int forget_unseen();
	// forgets furrows and the traces of wheels on the fields: what's joined to no track, shows no sleepers, runs beside no track and lies
	// on no station. How many it forgot
	int forget_fields();
	// a track led on for long, unseen, across another one is two, each running into that one: straight on through a turnout it had caught
	// a track which is none of its own; how many were cut
	int cut_crossing();
	// cuts a track led on blindly where a branch of it, seen, leaves in the very stretch it isn't seen in and no vehicles stand there:
	// the track goes on by the branch, and what was met straight on is another one. How many were cut
	int cut_blind();
	// the ends of the tracks which run into no other one: the track, and whether it's its last point
	std::vector<std::pair<int, bool>> open_ends() const;
	// the vehicles standing in a row beyond an open end, from there on; nothing where none stand. A row of bodies has a track under its
	// middle, also where no rails show. Ends may be looked beyond at the same time, not while one goes on
	std::vector<photo_follow::point> vehicles_beyond(int Track, bool Last) const;
	// the track gone on from its end along them; false: another one runs there by now
	bool go_along(int Track, bool Last, std::vector<photo_follow::point> const &Vehicles);
	// the lines along vehicles put back by how far their roofs lean aside on the photo thereabouts, told where a row begins at rails seen;
	// how many tracks were
	int lean_back();
	// a track led on, unseen, where another one seen lies nearer than two tracks can, for longer than a turnout takes: it had lost its own way
	// there. What was led is left out and the track is two; how many were cut
	int cut_led();
	// the end of a track running beside another one nearer than two tracks can lie, for longer than a turnout takes, left out: the edge of
	// the ballast taken for rails; and a track lying so all along, the edge of a platform or the same one once more; how many were
	int trim_beside();
	// a track which runs into another one at a turnout, along it for a while and out of it again at the next one is two, each running
	// into that one: neither of the turnouts is seen else; how many were parted, or ended where they run into it
	int part_merged();
	// the turnout as its rails on the photo tell it, from the blades to the frog: turnouts of one angle and another radius, as 1:9 of 190 m
	// and of 300 m, lead to the same branch and differ in where their blades begin alone. Of the shapes Likely; unchanged where the photo
	// doesn't tell them apart
	turnout by_blades(turnout const &Turnout, std::vector<trace_station::turnout_shape> const &Shapes, std::vector<int> const &Likely, std::vector<std::pair<double, double>> const &Taken = {}) const;
	// two turnouts of one track don't lie one on the other: the less sure one told again where the track is free. How many were
	int part_turnouts(std::vector<turnout> &Turnouts, std::vector<trace_station::turnout_shape> const &Shapes, std::vector<int> const &Likely) const;
	// where a track followed took the diverging way of a turnout and another one goes straight on from there, the two change what lies
	// beyond the turnout; how many did
	int straighten(std::vector<trace_station::turnout_shape> const &Shapes, int Preferred);

  private:
	struct sample
	{
		glm::dvec2 point{0.0};
		glm::dvec2 way{0.0, 1.0};
		int track{-1};
		bool led{false};
	};
	// how far aside a roof lay of the rails its vehicle stands on, to the left given
	struct lean
	{
		glm::dvec2 at{0.0};
		glm::dvec2 left{0.0};
		double off{0.0};
	};
	photo_follow::photo_source m_photo;
	double m_rails;
	double m_fainter{1.0};
	std::vector<track> m_tracks;
	std::vector<lean> m_leans;
	std::unordered_map<long long, std::vector<sample>> m_cells;
	std::unordered_map<long long, glm::dvec2> m_ways; // about how the tracks run there, in cells of 64 m
	void cover(int Track);
	// a piece of track which goes on from the open end of another one, straight or along an arc, what's between hidden by a train
	bool goes_on_from_end(std::vector<photo_follow::point> const &Axis) const;
	bool goes_on(turnout const &Turnout) const;
	// the same told on the spot, where no straight lies before the tip: its track turns off by as much as a turnout, the branch keeps on
	bool turns_off(turnout const &Turnout) const;
	// what of a track goes on from an end of a slip outwards: its first point there, and whether its points run outwards
	struct arm
	{
		int track{-1};
		std::size_t first{0};
		bool outwards{true};
	};
	std::optional<arm> arm_of(slip const &Slip, glm::dvec2 const &Way) const;
	std::vector<photo_follow::point> outer_part(arm const &Arm) const;
	// a longer track the whole of this one runs beside, nearer than two tracks can lie; -1 none
	int other_beside(int Track) const;
	void exchange(turnout const &Turnout);
	void cover_all();
	// what lies between the two ends runs along a track seen there, longer than a turnout takes, or on it: no track of its own is hidden there
	bool along_another(int One, glm::dvec2 const &From, int Other, glm::dvec2 const &To) const;
	void forget(int Track, int Instead);
	// the tracks which ran into the one cut: into which of its two parts now
	double sleepers_plain(track const &Track) const;
	void run_into_part(int Track, int Rest);
	// the end of the one goes on into the end of the other, over the gap between along a bend (1/m, above 0 to the left): one track of both
	void join(int One, bool OneLast, int Other, bool OtherLast, double Bend);
	double place_near(int Track, glm::dvec2 const &Point) const;
	// the track found before running at the point the same way, within Distance and Turn degrees; -1 none
	std::pair<int, glm::dvec2> met_beyond(photo_follow::point const &End, glm::dvec2 const &Out, int Itself) const;
	int covered(glm::dvec2 const &Point, glm::dvec2 const &Way, double Distance, double Turn = 5.0) const;
	// a track, and no other pair of lines: its sleepers seen, or, overgrown or in concrete, its rails alone running on for long enough
	bool is_track(photo_snap::result const &Axis) const;
	// the photo isn't the same about its two rails: none
	bool rails_differ(track const &Track) const;
	// the axis of a track seen there about that way, within Reach metres and Spread degrees, where none found before runs
	std::optional<photo_snap::result> new_axis(glm::dvec2 const &At, glm::dvec2 const &Way, double Reach, double Spread) const;
	// the track beside another one, the nearest one that way aside, and where it was met; -1 none
	std::pair<int, glm::dvec2> beside_at(int Track, glm::dvec2 const &On, glm::dvec2 const &Way, glm::dvec2 const &Beside) const;
	// how plain the rails of two tracks are, the fainter ones: a share of the usual
	double plain_at(glm::dvec2 const &On, glm::dvec2 const &Beside, glm::dvec2 const &Way) const;
	// the crossovers seen from one place of a track, to the track on its left (Hand above 0) or on its right
	std::vector<crossover> crossovers_at(int Track, double Along, double Hand, std::vector<double> const &Ratios) const;
	// the tracks lying on the way across a slip, the nearest one before it and beyond it; -1 none
	std::pair<int, int> across_at(slip const &Slip) const;
	// what of a track lies beyond the slip, away from it: Way 1 on along the way across, -1 back
	std::optional<track> part_beyond(slip const &Slip, int Track, double Way) const;
	// the part made that track; -1: nothing of it
	int keep(int Index, std::optional<track> const &Part);
	// a track crossing at the slip, seen on both sides of it, made two; the other slips led to the one of them they lie by
	void part_in_two(slip &Slip, int Whole, std::optional<track> const &Before, std::optional<track> const &After, std::vector<slip> &All);
	void cut(slip &Slip, std::vector<slip> &All);
};

} // namespace photo_auto
