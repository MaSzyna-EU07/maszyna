#include "stdafx.h"
#include "doctest.h"

#include <cstdint>
#include <cstdio>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include "world/Traction.h"
#include "world/TractionPower.h"

// characterisation of TTraction::ResistanceCalc (world/Traction.cpp): the equivalent resistance of the spans of the old catenary
// from the spans which are fed, and the power source and the colour of every span it reaches. Spans linked at random (some ends to
// nothing, some to the same span again, rings and spans which already have a source), the calls made at random with and without a
// source and a direction; the state of all the spans after them is read into a text, kept as a hash

namespace legacy {

void resistance_calc(TTraction &Self, int d, double r, TTractionPowerSource *ps)
{
    if (d >= 0)
    { // podążanie we wskazanym kierunku
        TTraction *t = Self.hvNext[d];
        TTraction const *p;
        if (ps)
            Self.psPower[d ^ 1] = ps; // podłączenie podanego
        else
            ps = Self.psPower[d ^ 1]; // zasilacz od przeciwnej strony niż idzie analiza
        d = Self.iNext[d]; // kierunek
        Self.PowerState = 4;
        while( t != nullptr
            && t->psPower[d] == nullptr ) // jeśli jest jakiś kolejny i nie ma ustalonego zasilacza
        { // ustawienie zasilacza i policzenie rezystancji zastępczej
            if( t->PowerState != 4 ) {
                // przęsła zasilającego nie modyfikować
                if( t->psPowered != nullptr ) {

                    t->PowerState = 4;
                }
                else {
                    // kolor zależny od strony, z której jest zasilanie
                    t->PowerState |= d ? 2 : 1;
                }
            }
            t->psPower[d] = ps; // skopiowanie wskaźnika zasilacza od danej strony
            t->fResistance[d] = static_cast<float>(r); // wpisanie rezystancji w kierunku tego zasilacza
            r += t->fResistivity * glm::length(t->vParametric); // doliczenie oporu kolejnego odcinka
            p = t; // zapamiętanie dotychczasowego
            t = p->hvNext[d ^ 1]; // podążanie w tę samą stronę
            d = p->iNext[d ^ 1];
            // w przypadku zapętlenia sieci może się zawiesić?
        }
    }
    else
    { // podążanie w obu kierunkach, można by rekurencją, ale szkoda zasobów
        r = 0.5 * Self.fResistivity * glm::length(Self.vParametric); // powiedzmy, że w zasilanym przęśle jest połowa
        if (Self.fResistance[0] == 0.0)
            resistance_calc(Self, 0, r, nullptr); // do tyłu (w stronę Point1)
        if (Self.fResistance[1] == 0.0)
            resistance_calc(Self, 1, r, nullptr); // do przodu (w stronę Point2)
    }
}

} // namespace legacy

namespace {

constexpr std::size_t kSources { 3 };

struct graph {
    std::vector<std::unique_ptr<TTractionPowerSource>> sources;
    std::vector<std::unique_ptr<TTraction>> spans;
};

graph make_graph( std::mt19937 &Generator ) {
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
    for( auto &span : result.spans ) {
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
    char buffer[ 64 ];
    for( auto const &span : Graph.spans ) {
        std::snprintf( buffer, sizeof buffer, " %.5g %.5g", static_cast<double>( span->fResistance[ 0 ] ), static_cast<double>( span->fResistance[ 1 ] ) );
        out += "span " + source_of( span->psPower[ 0 ] ) + source_of( span->psPower[ 1 ] ) + " " + std::to_string( span->PowerState ) + buffer + "\n";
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

} // namespace

TEST_CASE( "traction: the resistance of the spans from the ones which are fed is worked out as it was" ) {
    std::uint64_t hash { 14695981039346656037ULL };
    std::size_t colours { 0 };
    for( unsigned round = 0; round < 6000; ++round ) {
        // the same network twice, from the same draw
        std::mt19937 first { round + 11u };
        std::mt19937 second { round + 11u };
        auto now { make_graph( first ) };
        auto before { make_graph( second ) };
        std::mt19937 calls { round * 7u + 3u };
        for( auto call = 1 + calls() % 4; call > 0; --call ) {
            auto const which { calls() % now.spans.size() };
            auto const direction { static_cast<int>( calls() % 3 ) - 1 };
            auto const resistance { static_cast<double>( calls() % 5 ) * 0.01 };
            auto const source { calls() % kSources };
            // a walk with no source to give the spans would go round a ring for ever (the comment in the function says so): the end it
            // walks away from has one, or the call brings it
            auto const sourced { calls() % 2 == 0 };
            for( auto *side : { &now, &before } ) {
                auto &span { *side->spans[ which ] };
                for( int end = 0; end < 2; ++end ) {
                    if( span.psPower[ end ] == nullptr && ( direction < 0 || ( direction ^ 1 ) == end ) && false == ( sourced && direction >= 0 ) ) { span.psPower[ end ] = side->sources[ source ].get(); }
                }
            }
            now.spans[ which ]->ResistanceCalc( direction, resistance, sourced ? now.sources[ source ].get() : nullptr );
            legacy::resistance_calc( *before.spans[ which ], direction, resistance, sourced ? before.sources[ source ].get() : nullptr );
        }
        auto const text { describe( now ) };
        CHECK( text == describe( before ) );
        hash = fnv( text, hash );
        for( auto const &span : now.spans ) { colours += static_cast<std::size_t>( span->PowerState == 1 || span->PowerState == 2 || span->PowerState == 3 ); }
    }
    CHECK( colours > 2000 );
    CHECK( hash == 9663437262558432676ULL );
}
