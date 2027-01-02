/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <array>
#include <functional>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include <glm/glm.hpp>

#include "world/Knots.h"
#include "world/TrackSleepers.h"

// the fastenings of the rails on the timbers: where a rail lies on a timber, the part of the model of the timbers which holds it
// there. a stock rail with the blade beside it lies in a slide chair, a rail with a check rail or another rail of the frog close
// beside it in a fastening of both, the blade on the chair of its stock rail, and the other rails each in a plate of its own
namespace track_sleepers {

// a fastening on a timber
struct fastening {
    int part { part_plate };
    glm::dvec3 point { 0.0 }; // under the middle of the rail, on the top of the timber
    glm::dvec2 across { 1.0, 0.0 }; // unit vector in plan square to the rail, the way the +x of the part goes
    float scale { 1.f }; // along its x, a plate or a slide plate narrowed where it'd lie over the fastenings of rails close beside, a plate stretched under two
    float pivot { 0.f }; // the x of the part kept in place as it's narrowed
    float shift { 0.f }; // along its x, how far the pivot is moved
    bool both { false }; // the fastening of two rails close beside each other, neither with a check rail of its own seated
    bool whole { false }; // holding more rails than its seats, out to its ends: not narrowed
    float lift { 0.f }; // how far up it's moved, under a rail of the low section raised as a blade
    float height { 1.f }; // along its y, from the bottom of the part: a pad stretched to fill under a raised rail
    bool pad { false }; // under a raised rail or its fastening, not holding a rail itself
    // where an x of the part lands along its across, at the scale
    double placed( double const X, double const Scale ) const {
        return pivot + shift + Scale * ( X - pivot ); }
};

// the rails of the tracks around a track, which lie on its timbers
class fastened_rails {

public:
    // what a rail is where it lies on a timber
    enum class role {
        plain,
        blade, // a blade of a switch, which slides on the chair of its stock rail
        stock, // the stock rail of a switch with the blade beside it
        checked // a rail with a check rail beside it
    };
    // where a rail crosses a timber
    struct hit {
        double at { 0.0 }; // along the timber, from its from end
        role kind { role::plain };
        glm::dvec2 inward { 1.0, 0.0 };
        double foot { 0.0 };
        double rise { 0.0 };
    };

    explicit fastened_rails( TTrack const &Track );
    // a piece of the rails of the tracks around the track found ahead of the constructor; false once none are left to find
    static bool find_one( TTrack const &Track );
    // the fastenings of the rails on the timber, of the parts the model has
    std::vector<fastening> on( beam const &Beam, beam_model const &Model ) const;
    // the rails lying on the timber, in the order along it
    std::vector<hit> lying( beam const &Beam ) const;
    // where the rails on the timber lie over none of the fastenings
    std::vector<glm::dvec2> bare( beam const &Beam, beam_model const &Model, std::vector<fastening> const &Fastenings ) const;

private:
    // a rail by points along its middle
    struct rail {
        TTrack *track { nullptr };
        int path { 0 };
        int side { 1 };
        knots::line rises; // of its foot, along the path: a wing rail of the low section raised as the blades, the rail going on from the heel of a blade
        std::vector<glm::dvec2> points;
        std::vector<double> heights;
        std::vector<glm::dvec2> inward; // unit vectors in plan from the rail toward the middle of its path
        std::vector<double> distances;
        glm::dvec2 low { 0.0 };
        glm::dvec2 high { 0.0 };
        double foot { 0.0 }; // from the middle of the rail to the edge of its foot toward the middle of the path
        // the stretches along the path the rail is a blade, a stock rail with a chair, checked along
        glm::dvec2 blade { -1.0 };
        glm::dvec2 stock { -1.0 };
        std::vector<glm::dvec2> checks;
        std::vector<glm::dvec2> guards; // with the guard rail of a crossing at a wide angle inside it
        bool guard { false }; // the guard rail itself
        role at( double const Distance ) const;
        bool guarded( double const Distance ) const;
    };
    // the rails of each track, worked out as the first track around it is laid and kept until it's laid anew or goes far, or
    // the crossings change
    using kept_rails = std::unordered_map<TTrack const *, std::shared_ptr<std::vector<rail> const>>;
    static kept_rails &kept();
    friend void forget_rails( TTrack const &Track );
    // the rails of the track, in their parts between the cuts, and its guard rails
    static std::vector<rail> rails_of( TTrack &Track );
    // what rails_of() lays the rails of a track by
    struct track_layout;
    // the rails of the side of the path in their parts between the cuts, and its guard rails
    static void side_rails( track_layout const &Layout, std::vector<rail> &Result, int Path, int Side, double Length );
    // the rail of the side of the path from and to along it, by points the given way out from the middle of the path
    static rail sampled( track_layout const &Layout, int Path, int Side, double From, double To, double Middle, knots::line const &Offsets );
    // what the rail is along the path: a blade, the stock rail of a blade, checked
    static void mark_roles( track_layout const &Layout, rail &Line, int Path, int Side );

    // the rails lying on the timber, in the order along it, one where several lie on one another, but the blades
    std::vector<hit> rails_on( beam const &Beam ) const;
    // the fastenings of rails close by fitted to the room between them: narrowed across, a plate cut short at the fastening of the
    // rail beside it or left out, the plates of two rails lying over each other made one
    static void fit( std::vector<fastening> &Fastenings, beam const &Beam, beam_model const &Model );
    // the fastenings under the raised rails: one holding them moved up on a pad as far as the least raised of them, a rail not raised
    // sunk in it, a rail raised more on a pad of its own on it
    static void lift( std::vector<fastening> &Fastenings, std::vector<hit> const &Rails, beam const &Beam, beam_model const &Model );
    // the plates of the rails lying along the timber rather than across it, as of a track crossing another square to it, on two
    // timbers side by side under each of its rails: as far apart as the beams at most, in the room the fastenings of the rails
    // across leave, on the timber with the rail over its middle or over its side toward the next one
    void along( std::vector<fastening> &Fastenings, beam const &Beam, beam_model const &Model ) const;
    // where a rail lies over the timber, along it (along())
    struct stretch;
    // the stretches of the rails lying along the timber over its middle or over its side toward the next one
    std::vector<stretch> stretches_along( beam const &Beam ) const;
    // the fastening At along the timber of the rail of the stretches from the first to the last, under the first of them there
    static void plate_along( std::vector<fastening> &Fastenings, std::vector<stretch> const &Stretches, std::size_t First, std::size_t Last, double At, beam const &Beam, beam_model const &Model );

    std::vector<std::shared_ptr<std::vector<rail> const>> m_kept;
    std::vector<std::reference_wrapper<rail const>> m_rails;
};

// where along the timber, from start along axis, the fastening reaches, from and to
glm::dvec2 fastening_reach( fastening const &Fastening, glm::dvec2 const &start, glm::dvec2 const &axis, beam_model const &Model );
// a plain plate on the timber where the fastening is, along its across over the Reach, up from Bottom to Top in the model: the slide plate
// of the model, or its plate
fastening plain_plate( fastening const &Over, glm::dvec2 const &Reach, float Bottom, float Top, beam_model const &Model );
// the clips of the fastening reach into a rail: it's scaled, or a rail lies over it off its seats
bool clips_sunk( fastening const &Fastening, std::vector<fastened_rails::hit> const &Rails, glm::dvec2 const &start, glm::dvec2 const &axis, beam_model const &Model );
// the fastenings whose clips would reach into the rails, as those narrowed or stretched among the rails of a frog, made a plain plate,
// and the rails on it held by clips of their own on the sides with the room for them, where the model has these
void part_clips( std::vector<fastening> &Fastenings, std::vector<fastened_rails::hit> const &Rails, beam const &Beam, beam_model const &Model );
// where a rail or a check rail on the timber has the room for a clip reaching so far from its middle and none of the fastenings holds it
std::vector<glm::dvec2> missing_clips( std::vector<fastening> const &Fastenings, std::vector<fastened_rails::hit> const &Rails, beam const &Beam, beam_model const &Model, double Clip );

// the fastenings of a track with them in the model of its timbers, as laid on the timbers laid with it
struct fastening_row {
    std::string track;
    std::size_t beams { 0 };
    std::array<std::size_t, part_count> parts {};
    std::size_t overlaps { 0 }; // fastenings lying over one another on a timber, along it
    std::size_t sunk { 0 }; // fastenings with their clips reaching into a rail
    std::vector<glm::dvec2> loose; // where a rail has room for a clip and isn't held
    std::vector<glm::dvec2> bares; // where rails lie on a timber over no fastening
    double worst { 0.0 };
    glm::dvec3 worstat { 0.0 };
    std::string worstparts;
    struct overlap {
        std::array<int, 2> parts;
        double apart; // of the rails the two lie under
        double over;
        glm::dvec3 at;
    };
    std::vector<overlap> cases;
};
// those of all the tracks laying timbers with fastenings
std::vector<fastening_row> check_fastenings();

// a check rail of a track with timbers under it and no fastening seating it there, along some of its length
struct check_rail_gap {
    std::string track;
    int path { 0 };
    int side { 1 };
    double from { 0.0 }; // the check rail, along the path
    double to { 0.0 };
    std::size_t timbers { 0 }; // with the fastenings, under it
    double bare { 0.0 }; // of those, with no seat under it
    std::size_t unsupported { 0 }; // of those, with no fastening under it at all
    glm::dvec2 at { 0.0 }; // where the first of those crosses it
};
// those of all the tracks with fastenings in the model of their timbers
std::vector<check_rail_gap> check_rail_seats();

} // namespace track_sleepers
