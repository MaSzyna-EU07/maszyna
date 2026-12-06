/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "world/catenary_catalog.h"
#include "world/catenary_cantilever.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>

namespace catenary {

bool catalog_family::fits( bool const Curve, bool const Toward, int const Card ) const {
    if( curve >= 0 && ( curve == 1 ) != Curve ) { return false; }
    if( toward == 0 || toward == 1 ) { return ( toward == 1 ) == Toward; }
    if( toward == 2 ) { return ( Card % 2 == 1 ) == Toward; }
    return true;
}

bool structure_catalog::load( std::string const &Filename, std::vector<std::string> &Errors ) {
    std::ifstream file { Filename };
    if( false == file.is_open() ) { return false; }
    std::vector<std::string> lines;
    std::string line;
    while( std::getline( file, line ) ) {
        if( false == line.empty() && line.back() == '\r' ) { line.pop_back(); }
        lines.push_back( line );
    }
    parse( lines, Filename, Errors );
    return true;
}

namespace {

std::string trimmed( std::string const &Text ) {
    auto const first { Text.find_first_not_of( " \t" ) };
    if( first == std::string::npos ) { return {}; }
    auto const last { Text.find_last_not_of( " \t" ) };
    return Text.substr( first, last - first + 1 );
}

// karty: "1110-1119" (zakres) albo "0111"
bool cards_of( std::string const &Word, std::vector<int> &Cards ) {
    auto const dash { Word.find( '-' ) };
    try {
        if( dash == std::string::npos ) { Cards.push_back( std::stoi( Word ) ); return true; }
        auto const from { std::stoi( Word.substr( 0, dash ) ) };
        auto const to { std::stoi( Word.substr( dash + 1 ) ) };
        if( to < from || to - from > 100 ) { return false; }
        for( int card = from; card <= to; ++card ) { Cards.push_back( card ); }
        return true;
    }
    catch( ... ) { return false; }
}

// odsuw rodziny: do słupa, od słupa albo według numeru karty
int towardOf( std::string const &value ) {
    if( value == "yes" ) { return 1; }
    if( value == "no" ) { return 0; }
    return 2;
}

// wpisy katalogu, do których dopisuje czytanie pliku
struct CatalogEntries {
    std::vector<catalog_category> &categories;
    std::vector<catalog_group> &groups;
    std::vector<catalog_family> &families;
    std::vector<catalog_polegroup> &polegroups;
};

// czytanie pliku katalogu linia po linii
class CatalogReader {
public:
    CatalogReader( CatalogEntries const &Entries, std::string const &Source, std::vector<std::string> &Errors )
        : entries( Entries ), source( Source ), errors( Errors ) {}

    void read( std::string const &Text, std::size_t const Number ) {
        auto line { Text };
        if( auto const comment { line.find( "//" ) }; comment != std::string::npos ) { line.erase( comment ); }
        line = trimmed( line );
        if( line.empty() ) { return; }
        number = Number;
        // słowa przed " : " i tytuł za nim
        std::string head { line };
        std::string title;
        if( auto const colon { line.find( " : " ) }; colon != std::string::npos ) {
            head = line.substr( 0, colon );
            title = trimmed( line.substr( colon + 3 ) );
        }
        std::istringstream stream { head };
        std::vector<std::string> words;
        for( std::string word; stream >> word; ) { words.push_back( word ); }
        // a line of white space other than spaces and tabs (\v, \f, \r) is as empty
        if( words.empty() ) { return; }
        auto const &keyword { words.front() };
        if( keyword == "text" ) { readText( line ); }
        else if( keyword == "exec" ) { readExec( words, title ); }
        else if( words.size() < 2 ) { report( "\"" + keyword + "\" without an id" ); }
        else if( keyword == "category" ) { readCategory( words[ 1 ], title ); }
        else if( keyword == "group" ) { readGroup( words, title ); }
        else if( keyword == "family" ) { readFamily( words, title ); }
        else if( keyword == "polegroup" ) { readPolegroup( words, title ); }
        else {
            report( "unknown keyword \"" + keyword + "\"" );
            text = nullptr;
        }
    }

private:
    void report( std::string const &Reason ) const {
        errors.push_back( "Catenary: file \"" + source + "\" line " + std::to_string( number + 1 ) + ": " + Reason );
    }

    void readText( std::string const &line ) {
        auto const body { trimmed( line.substr( 4 ) ) };
        if( text == nullptr ) { report( "\"text\" before any entry" ); return; }
        *text += ( text->empty() ? "" : " " ) + body;
    }

    void readExec( std::vector<std::string> const &words, std::string const &title ) {
        if( lastgroup == nullptr || words.size() < 2 ) { report( "\"exec\" needs a number and a group before it" ); return; }
        try { lastgroup->executions.emplace_back( std::stoi( words[ 1 ] ), title ); }
        catch( ... ) { report( "bad execution number" ); }
    }

    void readCategory( std::string const &id, std::string const &title ) {
        entries.categories.push_back( { id, title, {} } );
        text = &entries.categories.back().text;
        lastgroup = nullptr;
    }

    void readGroup( std::vector<std::string> const &words, std::string const &title ) {
        auto const &id { words[ 1 ] };
        if( words.size() < 3 ) { report( "group \"" + id + "\" needs its category" ); return; }
        catalog_group group;
        group.id = id;
        group.category = words[ 2 ];
        group.title = title;
        for( std::size_t k = 3; k + 1 < words.size(); k += 2 ) {
            if( words[ k ] == "execution" ) { group.execution_user = ( words[ k + 1 ] != "reach" ); }
            else { report( "group \"" + id + "\": unknown keyword \"" + words[ k ] + "\"" ); }
        }
        if( std::none_of( entries.categories.begin(), entries.categories.end(), [ & ]( catalog_category const &C ) { return C.id == group.category; } ) ) {
            report( "group \"" + id + "\" is in category \"" + group.category + "\" which isn't defined before it" );
        }
        entries.groups.push_back( group );
        lastgroup = &entries.groups.back();
        text = &lastgroup->text;
    }

    void readFamily( std::vector<std::string> const &words, std::string const &title ) {
        auto const &id { words[ 1 ] };
        if( words.size() < 3 ) { report( "family \"" + id + "\" needs its group" ); return; }
        catalog_family family;
        family.id = id;
        family.group = words[ 2 ];
        family.title = title;
        if( false == familyKeys( words, family ) ) { text = nullptr; return; }
        if( family.cards.empty() ) { report( "family \"" + id + "\" has no cards" ); text = nullptr; return; }
        if( std::ranges::none_of( entries.groups, [ &family ]( catalog_group const &Group ) { return Group.id == family.group; } ) ) {
            report( "family \"" + id + "\" is in group \"" + family.group + "\" which isn't defined before it" );
        }
        entries.families.push_back( family );
        text = &entries.families.back().text;
    }

    // słowa wpisu rodziny za jej grupą; false po słowie, którego nie da się przyjąć
    bool familyKeys( std::vector<std::string> const &words, catalog_family &family ) const {
        auto const &id { words[ 1 ] };
        auto good { true };
        for( std::size_t k = 3; k < words.size() && good; ) {
            auto const &key { words[ k++ ] };
            if( key == "cards" ) { good = familyCards( words, k, family ); }
            else if( key == "curve" && k < words.size() ) { family.curve = ( words[ k++ ] == "yes" ? 1 : 0 ); }
            else if( key == "toward" && k < words.size() ) { family.toward = towardOf( words[ k++ ] ); }
            else if( key == "image" && k < words.size() ) { family.image = words[ k++ ]; }
            else { report( "family \"" + id + "\": unknown keyword \"" + key + "\"" ); good = false; }
        }
        return good;
    }

    // karty rodziny: słowa zaczynające się od cyfry, od słowa K; false, gdy któregoś nie da się odczytać
    bool familyCards( std::vector<std::string> const &words, std::size_t &k, catalog_family &family ) const {
        auto const &id { words[ 1 ] };
        auto good { true };
        while( k < words.size() && false == words[ k ].empty() && std::isdigit( static_cast<unsigned char>( words[ k ][ 0 ] ) ) ) {
            if( false == cards_of( words[ k++ ], family.cards ) ) { report( "family \"" + id + "\": bad card \"" + words[ k - 1 ] + "\"" ); good = false; }
        }
        return good;
    }

    void readPolegroup( std::vector<std::string> const &words, std::string const &title ) {
        auto const &id { words[ 1 ] };
        catalog_polegroup polegroup;
        polegroup.id = id;
        polegroup.title = title;
        for( std::size_t k = 2; k < words.size(); ) {
            auto const &key { words[ k++ ] };
            if( key == "foundation" && k < words.size() ) { polegroup.foundation = words[ k++ ]; }
            else if( key == "site" && k < words.size() ) { polegroup.site = words[ k++ ]; }
            else if( key == "no_switch" ) { polegroup.no_switch = true; }
            else if( key == "poles" ) { while( k < words.size() ) { polegroup.poles.push_back( words[ k++ ] ); } }
            else { report( "polegroup \"" + id + "\": unknown keyword \"" + key + "\"" ); break; }
        }
        entries.polegroups.push_back( polegroup );
        text = &entries.polegroups.back().text;
        lastgroup = nullptr;
    }

    CatalogEntries entries;
    std::string const &source;
    std::vector<std::string> &errors;
    std::size_t number { 0 };
    // do którego wpisu dopisuje się "text"
    std::string *text { nullptr };
    catalog_group *lastgroup { nullptr };
};

} // namespace

void structure_catalog::parse( std::vector<std::string> const &Lines, std::string const &Source, std::vector<std::string> &Errors ) {
    CatalogReader reader { { m_categories, m_groups, m_families, m_polegroups }, Source, Errors };
    for( std::size_t number = 0; number < Lines.size(); ++number ) { reader.read( Lines[ number ], number ); }
}

catalog_group const *structure_catalog::group( std::string const &Id ) const {
    for( auto const &group : m_groups ) { if( group.id == Id ) { return &group; } }
    return nullptr;
}

catalog_family const *structure_catalog::family( std::string const &Id ) const {
    for( auto const &family : m_families ) { if( family.id == Id ) { return &family; } }
    return nullptr;
}

catalog_family const *structure_catalog::family_of( int const Card ) const {
    for( auto const &family : m_families ) {
        if( std::find( family.cards.begin(), family.cards.end(), Card ) != family.cards.end() ) { return &family; }
    }
    return nullptr;
}

catalog_polegroup const *structure_catalog::polegroup_of( std::string const &Pole ) const {
    for( auto const &polegroup : m_polegroups ) {
        if( std::find( polegroup.poles.begin(), polegroup.poles.end(), Pole ) != polegroup.poles.end() ) { return &polegroup; }
    }
    return nullptr;
}

namespace {

// pasmo A: od dolnej granicy włącznie do górnej wyłącznie (jak w kartach: 1,45-1,75 i 1,75-2,05 nie zachodzą na siebie)
bool inBand( cantilever_scheme const &Scheme, double const Reach ) {
    // karta z jednym A (peronowe: 4,70 / 5,00 / 5,30) - A w odległości do 0,15 m
    if( Scheme.reach_max - Scheme.reach_min < 1e-6 ) { return std::abs( Reach - Scheme.reach_min ) <= 0.15; }
    return Reach >= Scheme.reach_min && Reach < Scheme.reach_max;
}

// czego szuka dobór karty
struct PickRequest {
    cantilever_catalog const &cantilevers;
    std::string const &family;
    int card;
    bool curve;
    bool toward;
    int execution;
    double reach;
    bool executionUser;
};

// schemat karty Card z pasmem A obejmującym odległość: w wybranym wykonaniu, a gdy takiego nie ma - w innym
bool pickScheme( int const card, catalog_family const &Candidate, PickRequest const &Request, catalog_pick &Pick ) {
    cantilever_scheme const *other { nullptr };
    for( auto const &entry : Request.cantilevers.schemes() ) {
        if( entry.first.first != card || false == inBand( entry.second, Request.reach ) ) { continue; }
        if( false == Request.executionUser || entry.second.execution == Request.execution ) {
            Pick.family = &Candidate;
            Pick.scheme = &entry.second;
            return true;
        }
        if( other == nullptr ) { other = &entry.second; }
    }
    if( other != nullptr ) {
        Pick.family = &Candidate;
        Pick.scheme = other;
        Pick.execution_changed = true;
        return true;
    }
    return false;
}

// pierwsza karta rodziny, która pasuje do położenia i ma schemat z pasmem A obejmującym odległość
bool pickWithin( catalog_family const &Candidate, PickRequest const &Request, catalog_pick &Pick ) {
    for( auto const card : Candidate.cards ) {
        if( Request.card > 0 && card != Request.card ) { continue; }
        if( Request.family.empty() && Request.card <= 0 && false == Candidate.fits( Request.curve, Request.toward, card ) ) { continue; }
        if( pickScheme( card, Candidate, Request, Pick ) ) { return true; }
    }
    return false;
}

// dlaczego żadna karta grupy nie pasuje
std::string noCardProblem( PickRequest const &Request ) {
    char text[ 32 ];
    std::snprintf( text, sizeof( text ), "%.2f", Request.reach );
    return std::string( "no card of the group covers A = " ) + text + " m" + ( Request.family.empty() ? std::string( Request.curve ? " on a curve" : " on a straight" ) + ( Request.toward ? ", wires towards the pole" : ", wires away from the pole" ) : std::string() );
}

} // namespace

catalog_pick pick_card( structure_catalog const &Catalog, cantilever_catalog const &Cantilevers, std::string const &Group, std::string const &Family,
    int const Card, bool const Curve, bool const Toward, int const Execution, double const Reach ) {

    catalog_pick result;
    auto const *group { Catalog.group( Group ) };
    if( group == nullptr ) { result.problem = "no group \"" + Group + "\" in the catalogue"; return result; }
    PickRequest const request { Cantilevers, Family, Card, Curve, Toward, Execution, Reach, group->execution_user };
    // rodziny grupy: najpierw te, które dają wybrane wykonanie
    catalog_pick fallback;
    auto anyfamily { false };
    for( auto const &family : Catalog.families() ) {
        if( family.group != Group ) { continue; }
        if( false == Family.empty() && family.id != Family ) { continue; }
        anyfamily = true;
        catalog_pick pick;
        if( false == pickWithin( family, request, pick ) ) { continue; }
        if( false == pick.execution_changed ) { return pick; }
        if( fallback.scheme == nullptr ) { fallback = pick; }
    }
    if( fallback.scheme != nullptr ) { return fallback; }
    if( false == anyfamily ) { result.problem = "no family of the group fits"; }
    else { result.problem = noCardProblem( request ); }
    return result;
}

} // namespace catenary
