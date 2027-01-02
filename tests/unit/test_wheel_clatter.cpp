#include "stdafx.h"
#include "doctest.h"
#include "world/RailClatter.h"
#include "world/SwitchJoint.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <string>
#include <vector>

// the clatter of the wheels: the gaps of switches and crossings found where rails cross, and the volume of the clatter heard inside a vehicle

namespace {

constexpr double halfGauge { 0.7175 };

// a rail of a path given by its centre line and its direction at a distance along it, Side metres to the left
template <typename Centre, typename Heading>
rail_clatter::Rail pathRail( Centre const &centre, Heading const &heading, double const length, double const side )
{
	rail_clatter::Rail rail;
	auto const count { static_cast<int>( std::ceil( length / 0.25 ) ) };
	for (int i = 0; i <= count; ++i) {
		auto const distance { length * i / count };
		auto const direction { heading( distance ) };
		rail.points.push_back( centre( distance ) + glm::dvec2 { -direction.y, direction.x } * side );
		rail.distances.push_back( distance );
	}
	return rail;
}

rail_clatter::Rail straightRail( double const angle, double const from, double const length, double const side )
{
	glm::dvec2 const direction { std::cos( angle ), std::sin( angle ) };
	return pathRail(
	    [ direction, from ]( double const s ) { return direction * ( from + s ); },
	    [ direction ]( double ) { return direction; },
	    length, side );
}

// a path turning left from the origin along a circle of the Radius
rail_clatter::Rail curvedRail( double const radius, double const length, double const side )
{
	return pathRail(
	    [ radius ]( double const s ) { return glm::dvec2 { radius * std::sin( s / radius ), radius * ( 1.0 - std::cos( s / radius ) ) }; },
	    [ radius ]( double const s ) { return glm::dvec2 { std::cos( s / radius ), std::sin( s / radius ) }; },
	    length, side );
}

} // namespace

TEST_CASE("wheel clatter: a 1:9 switch has one gap, at its frog, and none at its toe")
{
	// a switch 1:9 with the diverging path of radius 190 m: the rail of the straight path on the side of the turn is crossed where
	// x^2 = (R + g/2)^2 - (R - g/2)^2, 23.35 m from the toe
	constexpr double radius { 190.0 };
	constexpr double length { 33.0 };
	std::array const straight { straightRail( 0.0, 0.0, length, -halfGauge ), straightRail( 0.0, 0.0, length, halfGauge ) };
	std::array const diverging { curvedRail( radius, length, -halfGauge ), curvedRail( radius, length, halfGauge ) };
	auto const frog { std::sqrt( 4.0 * radius * halfGauge ) };

	auto const alongStraight { rail_clatter::PathGaps( straight, diverging ) };
	REQUIRE( alongStraight.size() == 1 );
	CHECK( alongStraight.front() == doctest::Approx( frog ).epsilon( 0.01 ) );

	auto const alongDiverging { rail_clatter::PathGaps( diverging, straight ) };
	REQUIRE( alongDiverging.size() == 1 );
	CHECK( alongDiverging.front() > 20.0 );
	CHECK( alongDiverging.front() < 25.0 );
}

TEST_CASE("wheel clatter: rails running together leave no gap")
{
	// two paths laid one over the other, as the two of a switch at its common end
	std::array const ours { straightRail( 0.0, 0.0, 10.0, -halfGauge ), straightRail( 0.0, 0.0, 10.0, halfGauge ) };
	std::array const theirs { straightRail( 0.005, 0.0, 10.0, -halfGauge ), straightRail( 0.005, 0.0, 10.0, halfGauge ) };
	CHECK( rail_clatter::PathGaps( ours, theirs ).empty() );
}

TEST_CASE("wheel clatter: a track joined at a slight angle leaves no gap at the join")
{
	// the end of the curve of a part of a double slip and the short track after it, whose own curve is laid straight: 0.0137 rad between them
	constexpr double kink { 0.0137 };
	std::array const ours { straightRail( 0.0, -8.0, 8.0, -halfGauge ), straightRail( 0.0, -8.0, 8.0, halfGauge ) };
	std::array theirs { straightRail( kink, 0.0, 5.0, -halfGauge ), straightRail( kink, 0.0, 5.0, halfGauge ) };
	REQUIRE( rail_clatter::PathGaps( ours, theirs ).size() == 1 );
	for (auto &rail : theirs) {
		rail_clatter::CutJoinedEnd( rail, 0 );
	}
	CHECK( rail_clatter::PathGaps( ours, theirs ).empty() );

	// the same the other way round, where the end of the other track is joined to the start of ours
	std::array before { straightRail( 0.0, -8.0, 8.0, -halfGauge ), straightRail( 0.0, -8.0, 8.0, halfGauge ) };
	std::array const after { straightRail( kink, 0.0, 5.0, -halfGauge ), straightRail( kink, 0.0, 5.0, halfGauge ) };
	REQUIRE( rail_clatter::PathGaps( after, before ).size() == 1 );
	for (auto &rail : before) {
		rail_clatter::CutJoinedEnd( rail, 1 );
	}
	CHECK( rail_clatter::PathGaps( after, before ).empty() );
}

TEST_CASE("wheel clatter: a crossing of two tracks at 1:9 has its acute frogs and one gap between the obtuse ones")
{
	// the rails of the other track cross ours at +-(h + h / cos a) / tan a, the acute frogs about 12.9 m from the middle, and at
	// +-(h / cos a - h) / tan a, the obtuse crossings 4 cm from it, run over as one
	auto const angle { std::atan( 1.0 / 9.0 ) };
	std::array const ours { straightRail( 0.0, -20.0, 40.0, -halfGauge ), straightRail( 0.0, -20.0, 40.0, halfGauge ) };
	std::array const theirs { straightRail( angle, -20.0, 40.0, -halfGauge ), straightRail( angle, -20.0, 40.0, halfGauge ) };
	auto const acute { ( halfGauge + halfGauge / std::cos( angle ) ) / std::tan( angle ) };

	auto const gaps { rail_clatter::PathGaps( ours, theirs ) };
	REQUIRE( gaps.size() == 3 );
	CHECK( gaps[ 0 ] == doctest::Approx( 20.0 - acute ).epsilon( 0.01 ) );
	CHECK( gaps[ 1 ] == doctest::Approx( 20.0 ).epsilon( 0.01 ) );
	CHECK( gaps[ 2 ] == doctest::Approx( 20.0 + acute ).epsilon( 0.01 ) );
}

TEST_CASE("wheel clatter: a double slip has the same representative whichever of its tracks it was looked for from")
{
	// the tracks of a slip as found from its part a and from its part b: the plain tracks between and before the parts unnamed
	struct Member {
		std::string name;
		bool part;
	};
	std::array const tracks { Member { "x_a", true }, Member { "", false }, Member { "x_b", true }, Member { "", false },
							  Member { "x_c", true }, Member { "x_d", true }, Member { "none", false } };
	std::vector const fromA { &tracks[ 0 ], &tracks[ 1 ], &tracks[ 6 ], &tracks[ 2 ], &tracks[ 4 ], &tracks[ 3 ], &tracks[ 5 ] };
	std::vector const fromB { &tracks[ 2 ], &tracks[ 3 ], &tracks[ 0 ], &tracks[ 5 ], &tracks[ 1 ], &tracks[ 6 ], &tracks[ 4 ] };
	auto const isPart { []( Member const *member ) { return member->part; } };
	auto const name { []( Member const *member ) { return member->name; } };
	auto const ofA { rail_clatter::Representative( std::span<Member const *const>( fromA ), isPart, name ) };
	auto const ofB { rail_clatter::Representative( std::span<Member const *const>( fromB ), isPart, name ) };
	CHECK( ofA == &tracks[ 0 ] );
	CHECK( ofB == ofA );
	// a group without parts falls back to the member of the least name
	std::vector const alone { &tracks[ 6 ] };
	CHECK( rail_clatter::Representative( std::span<Member const *const>( alone ), isPart, name ) == &tracks[ 6 ] );
}

TEST_CASE("wheel clatter: a double slip whose parts are joined through short plain tracks is walked whole from each of its tracks")
{
	// as sceneries lay it: each part has a short lead outside, and its two inner ends meet plain tracks that end at two other parts.
	// Beyond the lead of part a is a short track that leads to another slip. Each track with the tracks joined to it that may belong to
	// a slip
	enum class Track { a, b, c, d, leadA, leadB, leadC, leadD, ad, bd, ac, bc, beyond };
	using enum Track;
	std::vector<std::vector<Track>> const joined {
		{ leadA, ac, ad }, { leadB, bc, bd }, { leadC, ac, bc }, { leadD, ad, bd },
		{ a, beyond }, { b }, { c }, { d },
		{ a, d }, { b, d }, { a, c }, { b, c },
		{ leadA } };
	auto const neighbours { [ &joined ]( Track const track ) { return joined[ static_cast<std::size_t>( track ) ]; } };
	auto const isPart { []( Track const track ) { return track <= d; } };
	std::vector const slip { a, b, c, d, leadA, leadB, leadC, leadD, ad, bd, ac, bc };
	for( auto const track : slip ) {
		CAPTURE( track );
		// a plain track is looked up from the part at its end
		auto const part { isPart( track ) ? track : joined[ static_cast<std::size_t>( track ) ].front() };
		auto group { rail_clatter::SlipWalk( part, 16, neighbours, isPart ) };
		std::ranges::sort( group );
		CHECK( group == slip );
	}
}

TEST_CASE("wheel clatter: a double slip laid by the editor is walked whole from each of its tracks")
{
	// the editor lays the parts from the outer ends, with no leads: a straight plain track joins a with b and c with d, and an arc joins
	// a with d and c with b
	enum class Track { a, b, c, d, ab, cd, ad, cb };
	using enum Track;
	std::vector<std::vector<Track>> const joined {
		{ ab, ad }, { ab, cb }, { cd, cb }, { cd, ad },
		{ a, b }, { c, d }, { a, d }, { c, b } };
	auto const neighbours { [ &joined ]( Track const track ) { return joined[ static_cast<std::size_t>( track ) ]; } };
	auto const isPart { []( Track const track ) { return track <= d; } };
	std::vector const slip { a, b, c, d, ab, cd, ad, cb };
	for( auto const track : slip ) {
		CAPTURE( track );
		auto const part { isPart( track ) ? track : joined[ static_cast<std::size_t>( track ) ].front() };
		auto group { rail_clatter::SlipWalk( part, 16, neighbours, isPart ) };
		std::ranges::sort( group );
		CHECK( group == slip );
	}
}

TEST_CASE("wheel clatter: a gap is run over going either way, and not on a step short of it")
{
	std::vector const gaps { 5.0, 12.0 };
	CHECK( rail_clatter::PassesAny( gaps, 4.0, 6.0 ) );
	CHECK( rail_clatter::PassesAny( gaps, 13.0, 11.0 ) );
	CHECK_FALSE( rail_clatter::PassesAny( gaps, 6.0, 11.0 ) );
	CHECK_FALSE( rail_clatter::PassesAny( gaps, 5.5, 5.5 ) );
}

TEST_CASE("wheel clatter: an axle ahead of its follower counts the rails from the end of the switch, as the one behind it")
{
	// 1.5 m and 26.5 m past the switch on rails of 25 m; going back the count runs down from the length of a rail
	CHECK( rail_clatter::CountedPast( 1.5, 25.0, true ) == doctest::Approx( 1.5 ) );
	CHECK( rail_clatter::CountedPast( 26.5, 25.0, true ) == doctest::Approx( 1.5 ) );
	CHECK( rail_clatter::CountedPast( 1.5, 25.0, false ) == doctest::Approx( 23.5 ) );
}

TEST_CASE("wheel clatter: the trim of the clatter heard inside keeps the power of all the axles together")
{
	// the axles of an EU07 heard from its front cab, with the reference distance of a clatter of range 55 m behind the cab's soundproofing
	std::vector const distances { 2.77, 5.0, 10.2, 13.2 };
	auto const reference { 55.0 / 16.0 * std::sqrt( 0.2 ) };
	auto const trim { rail_clatter::PowerTrim( distances, reference, 1.75, 0.2 ) };
	auto outside { 0.0 };
	auto inside { 0.0 };
	for (auto const distance : distances) {
		outside += std::pow( rail_clatter::Fade( distance, reference, 1.75 ), 2.0 );
		inside += std::pow( trim * rail_clatter::Fade( distance, reference, 0.2 ), 2.0 );
	}
	CHECK( inside == doctest::Approx( outside ).epsilon( 1e-9 ) );
	// laid out more evenly: the farthest axle louder against the nearest one than with the outside fading
	auto const before { rail_clatter::Fade( 13.2, reference, 1.75 ) / rail_clatter::Fade( 2.77, reference, 1.75 ) };
	auto const after { rail_clatter::Fade( 13.2, reference, 0.2 ) / rail_clatter::Fade( 2.77, reference, 0.2 ) };
	CHECK( after > 2.0 * before );
	// with the same fading the trim changes nothing
	CHECK( rail_clatter::PowerTrim( distances, reference, 1.75, 1.75 ) == doctest::Approx( 1.0 ) );
}

namespace {

// tracks laid out for an axle to run over: a switch with its points at the end of the approach, its straight path 30 m long on to the main
// track and its diverging one 31 m long on to the branch; and two tracks joined by a short one between them
enum class Rails { none, approach, points, main, branch, before, shortOne, after };

struct RailsPath {
	double length;
	Rails start;
	Rails end;
};

struct RailsLayout {
	std::vector<std::vector<RailsPath>> tracks {
		{},
		{ { 50.0, Rails::none, Rails::points } },
		{ { 30.0, Rails::approach, Rails::main }, { 31.0, Rails::approach, Rails::branch } },
		{ { 100.0, Rails::points, Rails::none } },
		{ { 100.0, Rails::points, Rails::none } },
		{ { 100.0, Rails::none, Rails::shortOne } },
		{ { 0.5, Rails::before, Rails::after } },
		{ { 100.0, Rails::shortOne, Rails::none } } };
	int set { 0 }; // the path the switch is set to

	RailsPath const &at( Rails const track, int const path ) const { return tracks[ static_cast<std::size_t>( track ) ][ static_cast<std::size_t>( path ) ]; }
	int paths( Rails const track ) const { return static_cast<int>( tracks[ static_cast<std::size_t>( track ) ].size() ); }
	int setPath( Rails const track ) const { return track == Rails::points ? set : 0; }
	double length( Rails const track, int const path ) const { return at( track, path ).length; }
	Rails neighbour( Rails const track, int const path, int const end ) const { return end == 0 ? at( track, path ).start : at( track, path ).end; }
};

using RailsPlace = rail_clatter::Place<Rails>;

} // namespace

TEST_CASE("wheel clatter: a wheel set trailing onto a switch set the other way runs onto the path joined to its track")
{
	using enum Rails;
	RailsLayout const layout;
	// half a metre past the start of the branch, which the switch, set straight, doesn't lead to
	auto const place { rail_clatter::PlaceAt( layout, branch, 0, -0.5, RailsPlace { branch, 0, 0.3 } ) };
	CHECK( place.track == points );
	CHECK( place.path == 1 );
	CHECK( place.along == doctest::Approx( 30.5 ) );
	// the joint at the end of the diverging path, and the stretch of it run over
	auto const route { rail_clatter::Route( layout, RailsPlace { branch, 0, 0.3 }, place, 0.8 ) };
	REQUIRE( route.size() == 2 );
	CHECK( route[ 0 ].to == doctest::Approx( 0.0 ) );
	CHECK( route[ 1 ].path == 1 );
	CHECK( route[ 1 ].from == doctest::Approx( 31.0 ) );
	CHECK( route[ 1 ].to == doctest::Approx( 30.5 ) );
}

TEST_CASE("wheel clatter: a wheel set at the points keeps the path it is on when the switch is thrown, and takes the one set when it runs on")
{
	using enum Rails;
	RailsLayout layout;
	layout.set = 1;
	// on the straight path before the throw
	auto const kept { rail_clatter::PlaceAt( layout, approach, 0, 50.5, RailsPlace { points, 0, 0.2 } ) };
	CHECK( kept.track == points );
	CHECK( kept.path == 0 );
	CHECK( kept.along == doctest::Approx( 0.5 ) );
	// running onto it now
	auto const entered { rail_clatter::PlaceAt( layout, approach, 0, 50.5, RailsPlace { approach, 0, 49.9 } ) };
	CHECK( entered.path == 1 );
	// and off its far end, on the path it is on
	CHECK( rail_clatter::PlaceAt( layout, points, 1, 31.5, entered ).track == branch );
	CHECK( rail_clatter::PlaceAt( layout, points, 0, 30.5, kept ).track == main );
}

TEST_CASE("wheel clatter: a track shorter than the step of an axle is run over, and a vehicle moved runs over nothing")
{
	using enum Rails;
	RailsLayout const layout;
	auto const route { rail_clatter::Route( layout, RailsPlace { before, 0, 99.8 }, RailsPlace { after, 0, 0.4 }, 1.1 ) };
	REQUIRE( route.size() == 3 );
	CHECK( route[ 0 ].from == doctest::Approx( 99.8 ) );
	CHECK( route[ 0 ].to == doctest::Approx( 100.0 ) );
	CHECK( route[ 1 ].track == shortOne );
	CHECK( route[ 1 ].from == doctest::Approx( 0.0 ) );
	CHECK( route[ 1 ].to == doctest::Approx( 0.5 ) );
	CHECK( route[ 2 ].from == doctest::Approx( 0.0 ) );
	CHECK( route[ 2 ].to == doctest::Approx( 0.4 ) );
	// through a switch between, on the path joined to both, though it is set the other way
	auto const across { rail_clatter::Route( layout, RailsPlace { approach, 0, 49.9 }, RailsPlace { branch, 0, 0.2 }, 31.3 ) };
	REQUIRE( across.size() == 3 );
	CHECK( across[ 1 ].track == points );
	CHECK( across[ 1 ].path == 1 );
	CHECK( across[ 1 ].to == doctest::Approx( 31.0 ) );
	// the same track: the stretch along it
	CHECK( rail_clatter::Route( layout, RailsPlace { main, 0, 3.0 }, RailsPlace { main, 0, 3.5 }, 0.5 ).size() == 1 );
	// tracks not joined, nor through tracks between
	CHECK( rail_clatter::Route( layout, RailsPlace { main, 0, 3.0 }, RailsPlace { after, 0, 3.0 }, 1000.0 ).empty() );
	// past an end with nothing joined
	CHECK( rail_clatter::PlaceAt( layout, main, 0, 100.5, RailsPlace {} ).track == none );
}

TEST_CASE("wheel clatter: an axle further from its follower than a short track is long is placed on the track beyond it")
{
	using enum Rails;
	RailsLayout const layout;
	// 1.2 m past the end of the track before: over the 0.5 m track and 0.7 m into the one after it
	auto const ahead { rail_clatter::PlaceAt( layout, before, 0, 101.2, RailsPlace {} ) };
	CHECK( ahead.track == after );
	CHECK( ahead.along == doctest::Approx( 0.7 ) );
	// and the other way
	auto const behind { rail_clatter::PlaceAt( layout, after, 0, -1.2, RailsPlace {} ) };
	CHECK( behind.track == before );
	CHECK( behind.along == doctest::Approx( 99.3 ) );
	// with the follower on the short track
	CHECK( rail_clatter::PlaceAt( layout, shortOne, 0, 1.7, RailsPlace {} ).track == after );
}

namespace {

// a row of tracks numbered from 1: the first and the last 100 m long, the ones between 0.48 m; 0 is no track
struct ChainLayout {
	int last { 12 };

	int paths( int ) const { return 1; }
	int setPath( int ) const { return 0; }
	double length( int const track, int ) const { return track == 1 || track == last ? 100.0 : 0.48; }
	int neighbour( int const track, int, int const end ) const {
		auto const other { end == 0 ? track - 1 : track + 1 };
		return other > last ? 0 : other;
	}
};

using ChainPlace = rail_clatter::Place<int>;

} // namespace

TEST_CASE("wheel clatter: an axle is placed over a row of short tracks, and no place is given past the last one it can reach")
{
	ChainLayout const layout;
	// 3 m past the end of the first track: over six 0.48 m tracks and 0.12 m into the seventh
	auto const landed { rail_clatter::PlaceAt( layout, 1, 0, 103.0, ChainPlace {} ) };
	CHECK( landed.track == 8 );
	CHECK( landed.along == doctest::Approx( 0.12 ) );
	// 4 m past it would need more tracks than are walked: no place rather than one past the end of a track
	CHECK( rail_clatter::PlaceAt( layout, 1, 0, 104.0, ChainPlace {} ).track == 0 );
}

TEST_CASE("wheel clatter: a step over several short tracks runs over each of them")
{
	ChainLayout const layout;
	// over the three 0.48 m tracks 2, 3 and 4 in one step
	auto const route { rail_clatter::Route( layout, ChainPlace { 1, 0, 99.9 }, ChainPlace { 5, 0, 0.1 }, 1.64 ) };
	REQUIRE( route.size() == 5 );
	CHECK( route[ 0 ].from == doctest::Approx( 99.9 ) );
	CHECK( route[ 0 ].to == doctest::Approx( 100.0 ) );
	CHECK( route[ 2 ].track == 3 );
	CHECK( route[ 2 ].from == doctest::Approx( 0.0 ) );
	CHECK( route[ 2 ].to == doctest::Approx( 0.48 ) );
	CHECK( route[ 4 ].track == 5 );
	CHECK( route[ 4 ].to == doctest::Approx( 0.1 ) );
	// and backwards
	auto const back { rail_clatter::Route( layout, ChainPlace { 5, 0, 0.1 }, ChainPlace { 1, 0, 99.9 }, 1.64 ) };
	REQUIRE( back.size() == 5 );
	CHECK( back[ 1 ].track == 4 );
	CHECK( back[ 1 ].from == doctest::Approx( 0.48 ) );
	CHECK( back[ 1 ].to == doctest::Approx( 0.0 ) );
	// more tracks between than a step can run over: nothing
	CHECK( rail_clatter::Route( layout, ChainPlace { 1, 0, 99.9 }, ChainPlace { 6, 0, 0.1 }, 2.12 ).empty() );
}

TEST_CASE("wheel clatter: a step onto the track joined next takes that join, not a way round through other short tracks")
{
	// four short tracks in a ring, numbered from 1: track 2 is joined to the end of track 1, and through 4 and 3 to its start too
	struct RingLayout {
		int paths( int ) const { return 1; }
		int setPath( int ) const { return 0; }
		double length( int, int ) const { return 0.48; }
		int neighbour( int const track, int, int const end ) const {
			if( end == 0 ) { return track == 1 ? 4 : track - 1; }
			return track == 4 ? 1 : track + 1;
		}
	};
	RingLayout const layout;
	// a step long enough for the way round too
	auto const route { rail_clatter::Route( layout, ChainPlace { 1, 0, 0.4 }, ChainPlace { 2, 0, 0.1 }, 1.0 ) };
	REQUIRE( route.size() == 2 );
	CHECK( route[ 0 ].to == doctest::Approx( 0.48 ) );
	CHECK( route[ 1 ].track == 2 );
}

TEST_CASE("wheel clatter: a vehicle moved farther than its step past tracks between runs over nothing")
{
	using enum Rails;
	RailsLayout const layout;
	// the 0.5 m track between is longer than the step
	CHECK( rail_clatter::Route( layout, RailsPlace { before, 0, 99.8 }, RailsPlace { after, 0, 0.4 }, 0.3 ).empty() );
	// through the 31 m path of the switch on a step of a metre
	CHECK( rail_clatter::Route( layout, RailsPlace { approach, 0, 49.9 }, RailsPlace { branch, 0, 0.2 }, 1.0 ).empty() );
}

TEST_CASE("wheel clatter: a step through a switch whose paths both lead to the next track takes the path it is set to")
{
	// track 2 is a switch between tracks 1 and 3 with both of its paths, set to the second
	struct LoopLayout {
		int paths( int const track ) const { return track == 2 ? 2 : 1; }
		int setPath( int const track ) const { return track == 2 ? 1 : 0; }
		double length( int const track, int const path ) const { return track == 2 ? 10.0 + path : 100.0; }
		int neighbour( int const track, int, int const end ) const {
			if( track == 2 ) { return end == 0 ? 1 : 3; }
			// the far end of track 1 and the near end of track 3 are joined to the switch
			if( ( track == 1 ) == ( end == 1 ) ) { return 2; }
			return 0;
		}
	};
	LoopLayout const layout;
	auto const route { rail_clatter::Route( layout, ChainPlace { 1, 0, 99.9 }, ChainPlace { 3, 0, 0.1 }, 12.0 ) };
	REQUIRE( route.size() == 3 );
	CHECK( route[ 1 ].path == 1 );
	// as an axle placed there runs onto it
	CHECK( rail_clatter::PlaceAt( layout, 1, 0, 105.0, ChainPlace {} ).path == 1 );
}

TEST_CASE("wheel clatter: a double slip has no joint where the short track leading to it meets its part")
{
	// two parts of a double slip: one with a short track of the slip between it and the line, the other with the line right at its start
	enum class Slip { none, line, lead, partBehindLead, partAtLine };
	struct SlipLayout {
		Slip without { Slip::none }; // the track without clatter

		Slip neighbour( Slip const track, int, int const end ) const
		{
			if (track == Slip::lead) {
				return end == 0 ? Slip::line : Slip::partBehindLead;
			}
			if (end != 0) {
				return Slip::none;
			}
			if (track == Slip::partBehindLead) {
				return Slip::lead;
			}
			return track == Slip::partAtLine ? Slip::line : Slip::none;
		}
		bool leadsToSlip( Slip const track ) const { return track == Slip::lead; }
		bool silent( Slip const track ) const { return track == without; }
	};
	SlipLayout layout;
	CHECK( rail_clatter::SlipGoesOn( layout, Slip::partBehindLead, 0 ) );
	// the joint at the line is the slip's own, as are those at the ends of the blades
	CHECK_FALSE( rail_clatter::SlipGoesOn( layout, Slip::partAtLine, 0 ) );
	CHECK_FALSE( rail_clatter::SlipGoesOn( layout, Slip::partBehindLead, 4 ) );
	// beside a track without clatter the joint at the far end of the short track can be missed, so the one at the part stays
	layout.without = Slip::line;
	CHECK_FALSE( rail_clatter::SlipGoesOn( layout, Slip::partBehindLead, 0 ) );
	layout.without = Slip::lead;
	CHECK_FALSE( rail_clatter::SlipGoesOn( layout, Slip::partBehindLead, 0 ) );
}

namespace {

// the straight route through a double slip 1:9: a short track, a part, a plain track, a part laid the other way round and a short track again.
// The blades of the parts end 7.4 m from their starts, 1.4 m from the plain track between them
struct SlipRoute {
	static constexpr std::array lengths { 0.0, 6.1, 8.8, 3.4, 8.8, 6.1 };
	static constexpr int partBefore { 2 };
	static constexpr int partPast { 4 };
	static constexpr double heel { 7.4 };
	std::array<char, 6> tracks {}; // only told apart, never looked into

	static int paths( int ) { return 1; }
	static int setPath( int ) { return 0; }
	static double length( int const track, int ) { return lengths[ static_cast<std::size_t>( track ) ]; }
	// the part past the middle runs the other way: its end is joined to the plain track
	static int neighbour( int const track, int, int const end )
	{
		auto const forward { ( end == 1 ) != ( track == partPast ) };
		auto const other { forward ? track + 1 : track - 1 };
		return other == 6 ? 0 : other;
	}
	// as TTrack::joint_of_switch(): on a part the nearest of its joints, on a plain track those at the ends of the parts joined to it
	SwitchJoint joint( rail_clatter::Place<int> const &place ) const
	{
		auto const *part { static_cast<TTrack const *>( static_cast<void const *>( &tracks[ static_cast<std::size_t>( place.track ) ] ) ) };
		if (place.track != partBefore && place.track != partPast) {
			return {};
		}
		if (auto const past { lengths[ partBefore ] - place.along }; past < std::abs( place.along - heel )) {
			return { part, 1, past, true };
		}
		return place.along < 0.5 * heel ? SwitchJoint { part, 0, place.along } : SwitchJoint { part, 4, place.along - heel };
	}
};

// how many ends of the blades an axle passes, ahead of the middle of its bogie, which runs from the first short track to the last one or back
int bladeEndsPassed( SlipRoute const &route, bool const back, double const ahead )
{
	SwitchJoint last;
	auto passed { 0 };
	// 5 cm on each step
	for (int step = 0; step <= 520; ++step) {
		auto const run { back ? 29.0 - 0.05 * step : 3.0 + 0.05 * step };
		auto const bogie { rail_clatter::PlaceAt( route, 1, 0, run, rail_clatter::Place<int> {} ) };
		auto const forward { bogie.track == SlipRoute::partPast ? -1.0 : 1.0 };
		auto const joint { rail_clatter::JointUnder( route, bogie.track, bogie.path, bogie.along + forward * ahead, rail_clatter::Place<int> {} ) };
		if (joint.end == 4 && joint.PassedSince( last )) {
			++passed;
		}
		last = joint;
	}
	return passed;
}

} // namespace

TEST_CASE("wheel clatter: each axle of a bogie passes the ends of the blades on both sides of the middle of a double slip")
{
	SlipRoute const route;
	for (auto const back : { false, true }) {
		CHECK( bladeEndsPassed( route, back, 1.525 ) == 2 );
		CHECK( bladeEndsPassed( route, back, -1.525 ) == 2 );
	}
}
