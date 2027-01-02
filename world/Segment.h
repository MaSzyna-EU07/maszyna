/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "world/worldgeometry.h"
#include <array>
#include <atomic>
#include <cstdint>
#include <optional>
#include <utility>

#include "utilities/Classes.h"
#include "rendering/geometrybank.h"
#include "world/TrackUneven.h"
#include <glm/glm.hpp>
#include <memory>
#include <vector>
#include "world/Knots.h"
#include "world/TrackReading.h"

struct map_colored_paths {
	std::vector<gfx::geometrybank_handle> switches;
	std::vector<gfx::geometrybank_handle> occupied;
	std::vector<gfx::geometrybank_handle> future;
    std::vector<gfx::geometrybank_handle> highlighted;
};

struct loft_end {
    double bend { 0.0 };
};

// a rail profile made over below its head into a lower section, as the wing rails of a frog of the section of the blades: its web, its
// foot inwards and outwards as many times as thick and wide, the top of the edges of its foot and the root of its web as many times as high
struct loft_low {
    double web { 1.0 };
    double inward { 1.0 };
    double outward { 1.0 };
    double edge { 1.0 };
    double root { 1.0 };
};

struct loft_span {
    int side { 1 };
    float halfwidth { 0.f };
    double texturelength { 1.0 };
    double from { 0.0 };
    double to { 0.0 };
    knots::line offsets;
    knots::line extents;
    knots::line inner;
    float lift { 0.f };
    gfx::userdata_array *userdata { nullptr };
    knots::line ramp;
    double rampwidth { 0.0 };
    bool walls { false };
    float wallu { -1.f };
    loft_end fromend;
    loft_end toend;
    knots::line drops;
    glm::dvec2 head { 0.0 };
    double rise { 0.0 }; // how far the foot of the profile is raised, the web below the head (head.x) shortened by as much
    knots::line rises; // along the span, in place of rise where given
    knots::line lows; // along the span, how much of the low section the profile is made over into below its head, 0 to 1
    loft_low low; // what the profile is made over into along lows
};

struct segment_data {
// types
    enum point {
        start = 0,
        control1,
        control2,
        end
    };
// members
    std::array<glm::dvec3, 4> points {};
    std::array<float, 2> rolls {};
    float radius {};
    std::vector<segment_data> pieces; // consecutive parts of the path, which then is their approximation for older versions
// constructors
    segment_data() = default;
// methods
    void deserialize( cParser &Input, glm::dvec3 const &Offset );
    // the path read (track_reading::ReadPath()), its ends moved by Offset and put onto the body of world.planet
    void place( track_reading::Path const &Path, glm::dvec3 const &Offset );
    void translate( glm::dvec3 const &Offset );
    // maps the ends of the path and of its pieces with Point and their control vectors with Vector
    template <typename Pointmap, typename Vectormap>
    void transform( Pointmap const &Point, Vectormap const &Vector ) {
        for( auto const index : { point::start, point::end } ) {
            points[ index ] = Point( points[ index ] ); }
        for( auto const index : { point::control1, point::control2 } ) {
            points[ index ] = Vector( points[ index ] ); }
        for( auto &piece : pieces ) {
            piece.transform( Point, Vector ); } }
};

class TSegment
{ // path of a track as a curve (a switch has two of them, one is active)
  private:
    glm::dvec3 Point1;
    glm::dvec3 CPointOut;
    glm::dvec3 CPointIn;
    glm::dvec3 Point2;
    float fRoll1 { 0.f };
    float fRoll2 { 0.f }; // cant at the ends
    // how the path sits among the others
    struct setting {
        std::array<float, 2> designrolls { 0.f, 0.f }; // as entered; fRoll1 and fRoll2 can differ at a joint
        bool uneven { false }; // see TrackUneven.h
        bool buckled { false }; // see TrackBuckle.h
        int path { 0 }; // which path of a switch
        // where the path meets the next one: the middle of their ends and their common vector across
        std::array<std::optional<std::pair<glm::dvec3, glm::dvec3>>, 2> joints;
    };
    setting m_setting;
    inline static std::atomic<std::uint64_t> s_revision { 0 }; // see revision(); the paths may be made on many threads
    double fLength { -1.0 }; // computed length
    // the curve at equal intervals of s, for FastGetTFromS(): the two it reads of a point side by side, in one cache line
    struct ts_point {
        double t; // value of the parameter t of the curve at equal intervals of s
        double slope; // slope dt/du (= dt/ds * fStep) at this point
    };
    std::vector<ts_point> fTs;
    double fStep = 0.0;
    int iSegCount = 0; // number of the sections the curve is drawn with
    double fDirection = 0.0; // Ra: angle of a straight in the plan; for a curve the angle from Point1
    double fStoop = 0.0; // Ra: angle of the gradient; for a curve from Point1
	glm::dvec3 vA;
	glm::dvec3 vB;
	glm::dvec3 vC; // coefficients of the third degree polynomials, vD==Point1
    TTrack *pOwner = nullptr; // the track it belongs to
    std::vector<std::shared_ptr<TSegment>> m_pieces; // parts of a path made of several curves, parametrized by distance
    std::vector<double> m_starts; // distance from Point1 to the start of each part
    double m_dense { 0.0 };
    // a switch makes the profiles of its rails and its bed at the mean of the rolls of its paths: lofted along a path, they're turned
    // from it to the roll of the path there, so a switch on a cant ramp follows it; none for the other paths
    std::optional<float> m_baked_roll;

    glm::dvec3 GetFirstDerivative(double const fTime) const;
	double RombergIntegral(double const fA, double const fB) const;
	void InitTFromSInterpolateData();
	double GetTFromS(double const s) const;
	double FastGetTFromS(double const s) const;
	glm::dvec3 RaInterpolate(double const t) const;
	glm::dvec3 RaInterpolate0(double const t) const;
    std::size_t piece_at(double const s) const;
    // the vertex of a profile lofted at the point and across the path there, turned from the baked roll to the one of the path at the distance
    void roll_vertex( gfx::basic_vertex &Vertex, glm::vec3 const &Position, glm::vec3 const &Parallel, double const Distance ) const;

    // moves a lofted vertex with the unevenness of the track
    void settle_vertex( gfx::basic_vertex &Vertex, glm::dvec3 const &Origin, glm::vec3 const &Position, glm::vec3 const &Parallel, double const Distance ) const;
    // displacement of a point by the unevenness, at a distance along the path, and by the buckle of the track across it, along Across
    // (none along a zero vector)
    glm::dvec3 stray( glm::dvec3 const &Point, track_uneven::amounts const &Amount, double const Distance, glm::dvec3 const &Across ) const;
    // the unevenness of RaPositionGet() on a curved body: the field in the local axes of the body at the point, up along its vertical
    void uneven_on_body( double const Distance, double const Gauge, track_uneven::amounts const &Amount, glm::dvec3 &Position, glm::vec3 &Rotation ) const;

    bool bCurve = false;

public:
    explicit TSegment(TTrack *owner);
    bool Init(glm::dvec3 NewPoint1, glm::dvec3 NewPoint2, double fNewStep, double fNewRoll1 = 0, double fNewRoll2 = 0);
	bool Init(glm::dvec3 const &NewPoint1, glm::dvec3 NewCPointOut, glm::dvec3 NewCPointIn, glm::dvec3 const &NewPoint2, double fNewStep, double fNewRoll1 = 0, double fNewRoll2 = 0);
    bool InitChain(std::vector<std::shared_ptr<TSegment>> Pieces);
    inline
    std::size_t
        PieceCount() const {
            return m_pieces.size(); };
    inline
    double
        PieceStart( std::size_t const Piece ) const {
            return m_starts[ Piece ]; };
    double
        ComputeLength() const; // McZapkie-150503
    // finds point on segment closest to specified point in 3d space. returns: point on segment as value in range 0-1
    double
        find_nearest_point( glm::dvec3 const &Point ) const;
    // distance [m] to that point along the segment: from its start with a positive Direction, from its end otherwise
    double
        DistanceToNearestPoint( glm::dvec3 const &Point, double const Direction ) const;
    inline 
    glm::dvec3
        GetDirection1() const {
            return world_geometry::view_vector( bCurve ? CPointOut - Point1 : CPointOut ); };
    inline
    glm::dvec3
        GetDirection2() const {
            return world_geometry::view_vector( bCurve ? CPointIn - Point2 : CPointIn ); };
	glm::dvec3
        GetDirection(double const fDistance) const;
    inline
    glm::dvec3
        GetDirection() const {
            return world_geometry::view_vector( CPointOut ); };
	glm::dvec3
        FastGetDirection(double const fDistance, double const fOffset) const;

	/// <summary>
	/// finds the position of an axle on the track, the cant, the gradient and the direction
	/// </summary>
	/// <param name="fDistance">Distance from p1</param>
	/// <param name="position">Calculated position</param>
	/// <param name="rotation">Calculated rotation</param>
	void RaPositionGet(double const fDistance, glm::dvec3 &position, glm::vec3 &rotation) const;
    // how many times a path was made, for what is kept of them: the ones of a turntable are made anew as it turns
    static std::uint64_t
        revision() {
            return s_revision; }
    // call before Init, it sets the density of the geometry
    void
        set_uneven( bool const Uneven, int const Path = 0 ) {
            m_setting.uneven = Uneven;
            m_setting.path = Path; }
    bool
        uneven() const {
            return m_setting.uneven; }
    // call before Init too
    void
        set_buckled( bool const Buckled ) {
            m_setting.buckled = Buckled; }
    // a point of the path and the unit vector across it in the plan, towards the right rail profile; zero for a path never made
    void
        plan_frame( double const Distance, glm::dvec3 &Point, glm::dvec3 &Across ) const;
    float
        design_roll( int const End ) const {
            return m_setting.designrolls[ End ]; }
    void
        set_joint( int const End, std::optional<std::pair<glm::dvec3, glm::dvec3>> const &Joint, float const Roll ) {
            // kept in the world: a joint found in a view goes back out of it
            m_setting.joints[ End ] = Joint;
            if( Joint && world_geometry::current_view() != nullptr ) {
                m_setting.joints[ End ] = std::make_pair( world_geometry::world_point( Joint->first ), world_geometry::world_vector( Joint->second ) ); }
            ( End == 0 ? fRoll1 : fRoll2 ) = Roll; }
    // second derivative of the displacement along the path; times speed squared: acceleration of an axle
    glm::dvec3
        uneven_bend( double const Distance ) const;
    // the unit vector across the path at the distance, towards its right
    glm::dvec3
        across_at( double const Distance ) const;
	glm::dvec3 FastGetPoint(double const t) const;
    inline
    glm::dvec3
        FastGetPoint_0() const {
            return world_geometry::view_point( Point1 ); };
    inline
    glm::dvec3
        FastGetPoint_1() const {
            return world_geometry::view_point( Point2 ); };
    inline
    float
        GetRoll(double const Distance) const {
            if( false == m_pieces.empty() ) {
                auto const piece { piece_at( Distance ) };
                return m_pieces[ piece ]->GetRoll( Distance - m_starts[ piece ] ); }
            return std::lerp( fRoll1, fRoll2, static_cast<float>(Distance / fLength) ); }
    inline
    void
        GetRolls(float &r1, float &r2) const {
            // cants (for making the triangles)
            r1 = fRoll1;
            r2 = fRoll2; }

    bool
        RenderLoft( gfx::vertex_array &Output, glm::dvec3 const &Origin, gfx::vertex_array const &ShapePoints, bool const Transition, double fTextureLength, double Texturescale = 1.0, int iSkip = 0, int iEnd = 0, std::pair<float, float> fOffsetX = {0.f, 0.f}, glm::vec3 **p = nullptr, bool bRender = true );
    // a transition profile lofted in Steps pieces of equal length, so two paths of different make-up line up piece by piece
    bool
        RenderLoftSteps( gfx::vertex_array &Output, glm::dvec3 const &Origin, gfx::vertex_array const &ShapePoints, double fTextureLength, int const Steps ) const;
    // the profile lofted from distance From to To, moved outwards by Offsets and cut on its outer side to Extents beyond the gauge line, both as (distance, value) knots
    bool
        RenderLoftSpan( gfx::vertex_array &Output, glm::dvec3 const &Origin, gfx::vertex_array const &ShapePoints, loft_span const &Span ) const;
    void
        set_dense( double const Distance ) {
            m_dense = Distance; }
    void
        set_baked_roll( std::optional<float> const Roll ) {
            m_baked_roll = Roll; }
    inline
    double
        GetLength() const {
            return fLength; };
    inline
    int
        RaSegCount() const {
            return fTs.empty() ? 1 : iSegCount; };

	void
	    render_lines(std::vector<gfx::basic_vertex> &out, float quality = 1.0f) const;

	glm::vec3
	    get_nearest_point(const glm::dvec3 &point, float quality = 1.0f) const;
};

//---------------------------------------------------------------------------
