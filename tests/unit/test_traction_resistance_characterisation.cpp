#include "stdafx.h"
#include "doctest.h"

#include <cstdint>
#include <format>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include "world/Traction.h"
#include "world/TractionPower.h"

// characterisation of TTraction::ResistanceCalc (world/Traction.cpp): the equivalent resistance of the spans of the old catenary
// from the spans which are fed, and the power source and the colour of every span it reaches. Spans linked at random (some ends to
// nothing, some to the same span again, rings and spans which already have a source), the calls made at random with and without a
// source and a direction; the state of all the spans after them is read into a text, kept as a hash taken from a copy of the old code

namespace {

constexpr std::size_t kSources { 3 };

struct graph {
    std::vector<std::unique_ptr<TTractionPowerSource>> sources;
    std::vector<std::unique_ptr<TTraction>> spans;
};

graph make_graph( std::mt19937 &Generator ) { // NOSONAR(cpp:S2245) seeded on purpose, the test draws the same inputs every run; nothing secret is drawn
    auto const pick = [ & ]( unsigned const Bound ) { return static_cast<unsigned>( Generator() % Bound ); };
    graph result;
    scene::node_data const data;
    for( std::size_t index = 0; index < kSources; ++index ) { result.sources.push_back( std::make_unique<TTractionPowerSource>( data ) ); }
    auto const count { 1 + pick( 12 ) };
    for( unsigned index = 0; index < count; ++index ) {
        auto span { std::make_unique<TTraction>( data ) };
        span->fResistivity = static_cast<float>( pick( 4 ) ) * 0.0001f;
        span->vParametric = { static_cast<double>( pick( 60 ) ), static_cast<double>( pick( 3 ) ), 0.0 };
        span->PowerState = static_cast<int>( pick( 5 ) );
        for( int end = 0; end < 2; ++end ) {
            span->iNext[ end ] = static_cast<int>( pick( 2 ) );
            span->fResistance[ end ] = pick( 3 ) == 0 ? 0.f : -1.f;
        }
        result.spans.push_back( std::move( span ) );
    }
    for( auto const &span : result.spans ) {
        for( int end = 0; end < 2; ++end ) {
            // a span of the list or none; the ones which have a source on an end are the minority
            auto const link { pick( count + 3 ) };
            span->hvNext[ end ] = link < count ? result.spans[ link ].get() : nullptr;
            if( pick( 6 ) == 0 ) { span->psPower[ end ] = result.sources[ pick( kSources ) ].get(); }
        }
        if( pick( 5 ) == 0 ) { span->psPowered = result.sources[ pick( kSources ) ].get(); }
    }
    return result;
}

std::string describe( graph const &Graph ) {
    auto const source_of = [ & ]( TTractionPowerSource const *Source ) -> std::string {
        for( std::size_t index = 0; index < Graph.sources.size(); ++index ) {
            if( Graph.sources[ index ].get() == Source ) { return std::to_string( index ); }
        }
        return "-";
    };
    std::string out;
    for( auto const &span : Graph.spans ) {
        out += std::format( "span {}{} {} {:.5g} {:.5g}\n", source_of( span->psPower[ 0 ] ), source_of( span->psPower[ 1 ] ), span->PowerState, static_cast<double>( span->fResistance[ 0 ] ), static_cast<double>( span->fResistance[ 1 ] ) );
    }
    return out;
}

std::uint64_t fnv( std::string const &Text, std::uint64_t Hash ) {
    for( auto const c : Text ) {
        Hash ^= static_cast<unsigned char>( c );
        Hash *= 1099511628211ULL;
    }
    return Hash;
}

// the ends of a span which have no source get the one of the call, as far as the walk would not go round a ring for ever
void give_source( TTraction &Span, TTractionPowerSource *Source, int const Direction, bool const Sourced ) {
    for( int end = 0; end < 2; ++end ) {
        if( Span.psPower[ end ] == nullptr && ( Direction < 0 || ( Direction ^ 1 ) == end ) && false == ( Sourced && Direction >= 0 ) ) { Span.psPower[ end ] = Source; }
    }
}

} // namespace

TEST_CASE( "traction: the resistance of the spans from the ones which are fed is worked out as it was" ) {
    std::uint64_t hash { 14695981039346656037ULL };
    std::size_t colours { 0 };
    for( unsigned round = 0; round < 6000; ++round ) {
        std::mt19937 first { round + 11u }; // NOSONAR(cpp:S2245) seeded on purpose, the test draws the same inputs every run; nothing secret is drawn
        auto now { make_graph( first ) };
        std::mt19937 calls { round * 7u + 3u }; // NOSONAR(cpp:S2245) seeded on purpose, the test draws the same inputs every run; nothing secret is drawn
        for( auto call = 1 + calls() % 4; call > 0; --call ) {
            auto const which { calls() % now.spans.size() };
            auto const direction { static_cast<int>( calls() % 3 ) - 1 };
            auto const resistance { static_cast<double>( calls() % 5 ) * 0.01 };
            auto const source { calls() % kSources };
            // a walk with no source to give the spans would go round a ring for ever (the comment in the function says so): the end it
            // walks away from has one, or the call brings it
            auto const sourced { calls() % 2 == 0 };
            give_source( *now.spans[ which ], now.sources[ source ].get(), direction, sourced );
            now.spans[ which ]->ResistanceCalc( direction, resistance, sourced ? now.sources[ source ].get() : nullptr );
        }
        auto const text { describe( now ) };
        hash = fnv( text, hash );
        for( auto const &span : now.spans ) { colours += static_cast<std::size_t>( span->PowerState == 1 || span->PowerState == 2 || span->PowerState == 3 ); }
    }
    CHECK( colours > 2000 );
    CHECK( hash == 9663437262558432676ULL );
}

// the catenary makes some of its spans anew while the scenery loads: the ones let go of leave empty places in the table
TEST_CASE( "traction: the pieces are joined past the empty places of the table" ) {
    traction_table table;
    std::vector<TTraction *> spans;
    for( auto const *name : { "a", "b", "c" } ) {
        scene::node_data data;
        data.name = name;
        auto span { std::make_unique<TTraction>( data ) };
        span->m_catenary = true;
        spans.push_back( span.get() );
        table.insert( span.release() );
    }
    auto const check = [ & ]( std::size_t const First ) {
        table.InitTraction( First );
        CHECK( table.sequence()[ 1 ] == nullptr );
        CHECK( table.find( "a" ) == spans[ 0 ] );
        CHECK( table.find( "c" ) == spans[ 2 ] );
    };
    table.purge( spans[ 1 ] );
    // the ends joined already: no region of the scene to look for a piece in here
    for( auto const end : { 0, 1 } ) {
        spans[ 0 ]->hvNext[ end ] = spans[ 2 ];
        spans[ 2 ]->hvNext[ end ] = spans[ 0 ];
    }
    // the whole scenery, then a region added to it: from the empty place on
    check( 0 );
    check( 1 );
}
