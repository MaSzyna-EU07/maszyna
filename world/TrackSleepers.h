/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <glm/glm.hpp>

class TTrack;
class TModel3d;
class TSubModel;

// sleepers and switch timbers laid under the rails of the tracks whose ballast the simulator makes, when a model of them
// is set with sleepers3d in eu07.ini. A timber is put together from the parts of the model: its two ends and the piece between
// them, repeated and stretched to the length of the beam, so one model makes the timbers of any length; a model without such
// parts is drawn whole, stretched. The sleepers of plain tracks are a whole model of their own, set with sleepers3dplain, drawn
// at their own length. A track can have models of its own: of its sleepers with sleepermodel, of its timbers with timbermodel.
// A model of timbers put together from parts can have the fastenings of the rails among its submodels too: plate, chair and
// check, put on the timbers where the rails lie on them, and the rails sit on the plate. With clip the rails of a frog, too close for the
// plates with their clips, lie on a plain plate and are held on the sides with the room for it.
namespace track_sleepers {

// the parts of the model a beam is put together from, by the names of the submodels, as the indices of what's kept of each
int constexpr part_begin { 0 }; // the end of the beam on its +x side
int constexpr part_main { 1 }; // the piece between the ends
int constexpr part_end { 2 }; // the end on the -x side
int constexpr part_plate { 3 }; // the fastening of a rail, its origin under the middle of the foot of the rail
int constexpr part_chair { 4 }; // the brace of the slide chair of a stock rail with the blade beside it, its origin under the stock rail, on
                                // its +x side
int constexpr part_check { 5 }; // the fastening of a rail with another one close beside it, as a check rail or a rail of the frog, its
                                // origin under the rail, the other one on its +x side
int constexpr part_slide { 6 }; // the slide plate of the chair, apart from it on its -x side, from the edge of the foot of the stock rail
                                // on, shortened toward it where another rail lies close
int constexpr part_clip { 7 }; // a clip by itself with its bolt, its origin under the middle of the foot of the rail it holds, on its +x side: put
                               // on a plain plate where a plate with its clips doesn't fit among the rails close beside
int constexpr part_count { 8 };
// the names of the submodels of the parts
inline constexpr std::array<char const *, part_count> part_names { "begin", "main", "end", "plate", "chair", "check", "slide", "clip" };
// the parts a timber is put together from, the fastenings after them
int constexpr timber_parts { part_end + 1 };

// a sleeper or a timber, by the middle of its top face at both ends
struct beam {
    glm::dvec3 from;
    glm::dvec3 to;
    glm::dvec3 along; // unit vector across the beam, along the tracks it carries
    bool plain { false }; // a sleeper of a track running alone, square to it, not a timber of a switch or a crossing
    double corefrom { 0.0 }; // the stretch the feet of the rails it carries take, along it from its from end
    double coreto { 0.0 };
    TTrack const *panel { nullptr }; // of the tracks its line carries, the one with a model of timbers of its own: its own track first; else
                                     // that of the nearest timber with one
};

// a model sleepers or timbers are made of, as found in it
struct beam_model {
    std::string name;
    std::string skinname;
    TModel3d *model { nullptr };
    int skin { 0 }; // the replacable skin, 0 for the textures of the model
    // put together from its submodels begin, main and end, the one between stretched and repeated to the length of a timber; a
    // model without these is drawn whole, a plain sleeper at its own length and a timber stretched to its length
    bool stretchable { false };
    std::array<TSubModel *, part_count> parts {};
    std::vector<TSubModel *> others; // the submodels of the top level besides the parts, not drawn
    std::array<glm::vec2, part_count> spans {}; // from and to along x, of the parts
    glm::vec2 span { -1.3f, 1.3f }; // from and to along x, of the most detailed submodels of the whole model
    float seat { 0.f }; // the height in the model the feet of the rails go to
    float slide { 0.f }; // how far over the seat the blades of a switch slide, on the slide plates of the chairs; 0 without chairs
    float bed { 0.f }; // the height in the model of the top of the timber
    std::array<glm::vec2, part_count> heights {}; // from and to along y, of the parts
    std::vector<float> bands; // the squared distances the levels of detail of the model are seen from, the nearest first
    float length() const { return span.y - span.x; }
    // the model has the fastenings of the rails, put where the rails lie on its timbers
    bool fastened() const { return stretchable && parts[ part_plate ] != nullptr; }
};

// a run of beams of a track drawn or left out together, by the sphere around them
struct chunk {
    glm::vec3 centre; // relative to the origin of the track
    float radius { 0.f };
    std::array<std::uint32_t, part_count> first {};
    std::array<std::uint32_t, part_count> last {};
    std::uint32_t wholefirst { 0 }; // the timbers of the run made of a whole model
    std::uint32_t wholelast { 0 };
    std::uint32_t plainfirst { 0 }; // the sleepers of the run made of the model of the plain sleepers
    std::uint32_t plainlast { 0 };
};

// the beams laid under a track, as the instances of the parts of the model
struct laid {
    bool active { false }; // the track gets beams and its ballast is lowered under them; set as its geometry is made
    double lowered { 0.0 }; // how far its ballast was lowered under them as its geometry was made, bed_lowering()
    bool dirty { true }; // the beams are to be laid again before they're drawn
    bool laying { false }; // the beams are being placed, so the tracks about it work out its beams themselves meanwhile
    beam_model const *timbers { nullptr }; // the model the timbers are made of
    beam_model const *plains { nullptr }; // the model of the plain sleepers, null where they're made of that of the timbers
    std::array<std::vector<glm::mat4>, part_count> instances; // transforms of the parts relative to the origin of the track
    std::vector<glm::mat4> whole; // transforms of the timbers of a model without parts, drawn whole
    std::vector<glm::mat4> plain; // transforms of the plain sleepers, whole models, relative to the origin of the track
    std::vector<chunk> chunks;
    std::uint64_t made { 0 }; // which making of the instances they are, none other of any track the same: a copy of them tells by it
    bool fastened { false }; // the fastenings are laid, else they're laid as the track comes near where they're drawn
    std::vector<beam> beams; // kept for the fastenings till they're laid
};

// how far the ballast of a track with beams is lowered, so they stick out of it
double constexpr bed_drop { 0.06 };

// how far the ballast already moved by Applied is to go down yet to lie Wished up, or bed_drop down where that's deeper
constexpr double lowering_left( double const Applied, double const Wished ) {

    return Applied - std::min( Wished, -bed_drop );
}

// the model the timbers are made of where a track has none of its own, set with sleepers3d in eu07.ini and loaded on the first
// use; null when there's none, and only the tracks with a timbermodel of their own lay beams
beam_model const *timber_model();
// the model of the sleepers of the tracks running alone, set with sleepers3dplain; null when there's none
beam_model const *plain_model();
// the models the track lays its beams of: those set for it with timbermodel and sleepermodel, else the ones of eu07.ini. with no
// timbers in eu07.ini a track with sleepers of its own takes the timbers of the switch it goes on from, so that behind the switch it
// lies on timbers with the other track rather than on sleepers running into those of it
beam_model const *timber_model( TTrack const &Track );
beam_model const *plain_model( TTrack const &Track );
// the model of timbers set for the track itself or in eu07.ini, not looking at the tracks about it
beam_model const *own_timber_model( TTrack const &Track );
// how high over the points of the track the tops of its timbers lie, by the plates under the feet of its rails; none where it lays none
std::optional<double> timber_top( TTrack const &Track );
// the model the track lays the timbers of the beams of: its own, else that of the tracks most of its timbers carry with one of their
// own, as a switch it shares its timbers with, else the one of eu07.ini
beam_model const *timber_model( TTrack const &Track, std::vector<beam> const &Beams );
// whether the models not loaded yet are loaded by the thread asking for them; the thread laying the beams in the background loads
// none, finding only those loaded for it already, as the renderer runs in the thread loading them
void models_loaded( bool const Loaded );
// the replacable skins of the models of the beams
std::vector<int> BeamSkins();
// how long the plain sleepers of the track are, of the model it lays them of; 2.6 m at the standard gauge where there's none
double plain_length( TTrack const &Track );
// whether the track has the ballast the simulator makes, which the beams are laid on when there's a model of them
bool bedded( TTrack const &Track );
// whether the track gets beams: a rail track with the ballast made by the simulator, and the model is there, its own or of eu07.ini
bool lays( TTrack const &Track );
// how far the ballast of the track is lowered for the timbers to stick out of it, over the shift set for its own sleepers. A track with
// sleepers of its own has it lowered only for the timbers set on the tracks (timbermodel), those of eu07.ini leave it where it was
double bed_lowering( TTrack const &Track );
// how far the feet of the blades of the switch ride over those of its other rails, on the slide plates of the chairs of its
// timbers; 0 where it lays none with chairs
double blade_rise( TTrack const &Track );
// how far the feet of its wing rails of the low section of the blades are raised as the blades; 0 where it lays no timbers with chairs
double wing_rise( TTrack const &Track );
// the stretch along the path its rail of Side is the stock rail of the blade of the other path along, with the slide chairs from
// a little before the tip of the blade to its heel; from past to where there's none
glm::dvec2 stock_stretch( TTrack const &Track, int const Path, int const Side );
// how far along the path its rail of Side is the blade of the path, to its heel, the rail going on from there; 0 where it's none
double blade_heel( TTrack const &Track, int const Path, int const Side );
// where along the path of the track its rails lie on timbers shared with other tracks: where another track runs so near that
// the plain sleepers of the two would touch, of the lengths of the models they'd be made of. this goes by the shape of the
// tracks alone, so it holds whether the beams are drawn or not. the stretches in the order along the path, none where there
// are no shared timbers
std::vector<std::pair<double, double>> shared_zones( TTrack const &Track, int const Path );
// from the start of the first of these stretches to the end of the last, both zero where there's none
std::pair<double, double> shared_zone( TTrack const &Track, int const Path );
// a model of sleepers or timbers in the scenery data, by the name it's loaded by
struct pack_model {
    std::string name;
    bool timber { false }; // has the submodels begin, main and end a timber is put together from
};
// the models of sleepers and timbers in the scenery data, found once in models/ by the names of their files telling sleepers
// or timbers: podklad, podrozjazd, sleeper, timber. the timber ones first, then by the name
std::vector<pack_model> const &pack_models();
// the models of sleepers and timbers among the files under the folder given, named relative to it, in the same order; a file
// named with a character the code page lacks is left out
std::vector<pack_model> pack_models( std::filesystem::path const &Root );
// the beams of the track placed anew, as instances of the parts of the model; with the fastenings, or those left for later
void lay( TTrack &Track, bool const Fastened = true );
// a piece of the rails of the tracks around the track, which its fastenings go by, found ahead. returns: whether all of them are
// found, so that fasten() has little left to do
bool find_rails( TTrack const &Track );
// the fastenings left out laid on the beams of the track
void fasten( TTrack &Track );
// the beams of the tracks around the track to be placed again, as they depend on where it runs
void unsettle_around( TTrack const &Track );
// the rails of the track kept for the fastenings of the tracks around let go, as they're laid anew or the track goes far
void forget_rails( TTrack const &Track );
// the beams worked out in a thread of their own as the tracks come near, while the simulation runs; off in the editor, where the
// tracks change and the beams are worked out as they're needed. turning it off waits for the beams being worked out
void lay_in_background( bool const Background );
// the beams of the track worked out ahead, before it comes in range
void prefetch( TTrack &Track );
// the beams of the tracks far from the camera let go, a slice of the tracks each call, to be laid again as they come near;
// otherwise each track keeps the beams laid since it was first seen
void release_far( glm::dvec3 const &Camera, double const Range );

// what's wrong with the layout of the beams of all the tracks: beams over each other, rails with too few beams under them,
// timbers shared by rails out of one plane
struct layout_check {
    std::size_t beams { 0 };
    std::size_t overlaps { 0 };
    std::size_t gaps { 0 }; // stretches of rail with the beams under it further apart than the pitch allows
    std::size_t bare { 0 }; // rails with no beams under them at all
    std::size_t toolong { 0 };
    std::size_t offplane { 0 }; // timbers shared by rails out of one plane, where the tracks run too close to part them
    std::size_t clipped { 0 }; // beam ends cut shorter than the least overhang to keep clear of the beams of other tracks
    std::size_t dropped { 0 }; // beams left out where they'd lie over one laid before
    double slowest { 0.0 }; // the longest a cluster of tracks took to lay, in ms
    std::size_t biggest { 0 }; // the most tracks in a cluster
    std::size_t panels { 0 }; // switches with their paths out of one plane where they share the timbers of the panel
    std::uint64_t digest { 0 }; // of where all the beams lie, to tell whether a change of the code moved any
    double longest { 0.0 };
    double widest { 0.0 }; // the widest spacing of the beams under a rail
    std::string widestat;
    std::vector<std::string> examples;
};
layout_check check();

// the beams laid with the track: the tracks whose plain sleepers would meet make a cluster laid together, lines of timbers
// across all of their rails turned to the bisectors of frogs and crossings, and the plain sleepers square to each track where no
// timber carries it, in step with the timbers. every beam is laid with one track of the cluster
std::vector<beam> place( TTrack const &Track );
// the beams laid with all the tracks of its cluster, those under the track among them whichever of the tracks they're laid with
std::vector<beam> place_around( TTrack const &Track );

} // namespace track_sleepers
