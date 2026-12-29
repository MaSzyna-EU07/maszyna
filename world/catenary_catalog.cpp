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
#include <fstream>
#include <format>
#include <limits>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string_view>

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

std::string trimmed( std::string_view Text ) {
    auto const first { Text.find_first_not_of( " \t\r\n\v\f" ) };
    if( first == std::string::npos ) { return {}; }
    auto const last { Text.find_last_not_of( " \t\r\n\v\f" ) };
    return std::string( Text.substr( first, last - first + 1 ) );
}

// number at the start of a word, the rest of the word doesn't count ("12abc" is 12); none when the word doesn't start with a number or it is too large
std::optional<int> integer_of( std::string const &Word ) {
    try { return std::stoi( Word ); }
    catch( std::invalid_argument const & ) { return std::nullopt; }
    catch( std::out_of_range const & ) { return std::nullopt; }
}

std::optional<double> real_of( std::string const &Word ) {
    try { return std::stod( Word ); }
    catch( std::invalid_argument const & ) { return std::nullopt; }
    catch( std::out_of_range const & ) { return std::nullopt; }
}

// cards: "1110-1119" (range) or "0111"
bool cards_of( std::string_view const Word, std::vector<int> &Cards ) {
    auto const dash { Word.find( '-' ) };
    auto const from { integer_of( std::string { Word.substr( 0, dash ) } ) };
    if( false == from.has_value() ) { return false; }
    if( dash == std::string_view::npos ) { Cards.push_back( *from ); return true; }
    auto const to { integer_of( std::string { Word.substr( dash + 1 ) } ) };
    if( false == to.has_value() || *to < *from || *to - *from > 100 ) { return false; }
    for( int card = *from; card <= *to; ++card ) { Cards.push_back( card ); }
    return true;
}

// entries of the catalogue which the files are read into
struct catalog_entries {
    std::vector<catalog_category> &categories;
    std::vector<catalog_group> &groups;
    std::vector<catalog_family> &families;
    std::vector<catalog_polegroup> &polegroups;
    std::map<std::string, int, std::less<>> &arms;
};

// reads the entries of a single file of the catalogue, line by line
class catalog_reader {
public:
    catalog_reader( catalog_entries const &Entries, std::string const &Source, std::vector<std::string> &Errors ) : entries( Entries ), source( Source ), errors( Errors ) {}

    void read( std::string_view const Line, std::size_t const Number ) {
        number = Number;
        line = Line;
        if( auto const comment { line.find( "//" ) }; comment != std::string::npos ) { line.erase( comment ); }
        line = trimmed( line );
        if( line.empty() ) { return; }
        split();
        if( words.empty() ) { return; } // only \v, \f, \r are an empty line as well
        auto const &keyword { words.front() };
        if( keyword == "text" ) { read_text(); return; }
        if( keyword == "exec" ) { read_execution(); return; }
        if( keyword == "arms" ) { read_arms(); return; }
        if( words.size() < 2 ) { report( "\"" + keyword + "\" without an id" ); return; }
        if( keyword == "category" ) { read_category( words[ 1 ] ); return; }
        if( keyword == "group" ) { read_group( words[ 1 ] ); return; }
        if( keyword == "family" ) { read_family( words[ 1 ] ); return; }
        if( keyword == "polegroup" ) { read_polegroup( words[ 1 ] ); return; }
        report( "unknown keyword \"" + keyword + "\"" );
        text = nullptr;
    }

private:
    void report( std::string const &Reason ) {
        errors.push_back( std::format( "Catenary: file \"{}\" line {}: {}", source, number + 1, Reason ) );
    }
    // words before " : " and the title after it
    void split() {
        std::string head { line };
        title.clear();
        if( auto const colon { line.find( " : " ) }; colon != std::string::npos ) {
            head = line.substr( 0, colon );
            title = trimmed( std::string_view( line ).substr( colon + 3 ) );
        }
        std::istringstream stream { head };
        words.clear();
        for( std::string word; stream >> word; ) { words.push_back( word ); }
    }
    void read_text() {
        auto const body { trimmed( std::string_view( line ).substr( 4 ) ) };
        if( text == nullptr ) { report( "\"text\" before any entry" ); return; }
        *text += ( text->empty() ? "" : " " ) + body;
    }
    void read_execution() {
        if( lastgroup == nullptr || words.size() < 2 ) { report( "\"exec\" needs a number and a group before it" ); return; }
        if( auto const execution { integer_of( words[ 1 ] ) }; execution.has_value() ) { lastgroup->executions.emplace_back( *execution, title ); }
        else { report( "bad execution number" ); }
    }
    // arms <number of the contact wires> <set of arms> [<set> ...]
    void read_arms() {
        auto const contacts { words.size() >= 3 ? integer_of( words[ 1 ] ).value_or( 0 ) : 0 };
        if( contacts < 1 || contacts > 2 ) { report( "\"arms\" needs the number of contact wires (1 or 2) and the arm sets" ); return; }
        for( std::size_t k = 2; k < words.size(); ++k ) { entries.arms[ words[ k ] ] = contacts; }
    }
    void read_category( std::string const &id ) {
        entries.categories.push_back( { id, title, {} } );
        text = &entries.categories.back().text;
        lastgroup = nullptr;
    }
    void read_group( std::string const &id ) {
        if( words.size() < 3 ) { report( "group \"" + id + "\" needs its category" ); return; }
        catalog_group group;
        group.id = id;
        group.category = words[ 2 ];
        group.title = title;
        for( std::size_t k = 3; k + 1 < words.size(); k += 2 ) { read_group_option( words[ k ], words[ k + 1 ], group ); }
        if( std::ranges::none_of( entries.categories, [ & ]( catalog_category const &C ) { return C.id == group.category; } ) ) {
            report( "group \"" + id + "\" is in category \"" + group.category + "\" which isn't defined before it" );
        }
        entries.groups.push_back( group );
        lastgroup = &entries.groups.back();
        text = &lastgroup->text;
    }
    void read_group_option( std::string const &Key, std::string const &Value, catalog_group &group ) {
        if( Key == "execution" ) { group.execution_user = ( Value != "reach" ); }
        else if( Key == "stagger" ) {
            if( auto const stagger { real_of( Value ) }; stagger.has_value() ) { group.stagger = *stagger; }
            else { report( "group \"" + group.id + "\": stagger \"" + Value + "\" isn't a number" ); }
        }
        else { report( "group \"" + group.id + "\": unknown keyword \"" + Key + "\"" ); }
    }
    void read_family( std::string const &id ) {
        if( words.size() < 3 ) { report( "family \"" + id + "\" needs its group" ); return; }
        catalog_family family;
        family.id = id;
        family.group = words[ 2 ];
        family.title = title;
        std::size_t k { 3 };
        while( k < words.size() ) {
            if( false == read_family_option( k, family ) ) { text = nullptr; return; }
        }
        if( family.cards.empty() ) { report( "family \"" + id + "\" has no cards" ); text = nullptr; return; }
        if( false == has_group( family.group ) ) { report( "family \"" + id + "\" is in group \"" + family.group + "\" which isn't defined before it" ); }
        entries.families.push_back( family );
        text = &entries.families.back().text;
    }
    bool has_group( std::string const &Id ) const { return std::ranges::any_of( entries.groups, [ &Id ]( catalog_group const &G ) { return G.id == Id; } ); }
    // entry of a family from the word K and its values; false when it is wrong
    bool read_family_option( std::size_t &k, catalog_family &family ) {
        auto const &key { words[ k++ ] };
        if( key == "cards" ) { return read_cards( k, family, family.cards ); }
        if( key == "executions" ) { return read_cards( k, family, family.executions ); }
        if( key == "curve" && k < words.size() ) { family.curve = ( words[ k++ ] == "yes" ? 1 : 0 ); return true; }
        if( key == "toward" && k < words.size() ) { family.toward = toward_of( words[ k++ ] ); return true; }
        if( key == "image" && k < words.size() ) { family.image = words[ k++ ]; return true; }
        if( key == "stagger" && k < words.size() ) {
            auto const &value { words[ k++ ] };
            if( auto const stagger { real_of( value ) }; stagger.has_value() ) { family.stagger = *stagger; return true; }
            report( "family \"" + family.id + "\": stagger \"" + value + "\" isn't a number" );
            return false;
        }
        report( "family \"" + family.id + "\": unknown keyword \"" + key + "\"" );
        return false;
    }
    // cards (or executions) of a family: the consecutive words which begin with a digit
    bool read_cards( std::size_t &k, catalog_family const &family, std::vector<int> &numbers ) {
        while( k < words.size() && false == words[ k ].empty() && std::isdigit( static_cast<unsigned char>( words[ k ][ 0 ] ) ) ) {
            if( false == cards_of( words[ k++ ], numbers ) ) { report( "family \"" + family.id + "\": bad card \"" + words[ k - 1 ] + "\"" ); return false; }
        }
        return true;
    }
    static int toward_of( std::string_view const Value ) {
        if( Value == "yes" ) { return 1; }
        return ( Value == "no" ? 0 : 2 );
    }
    void read_polegroup( std::string const &id ) {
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

    catalog_entries entries;
    std::string const &source;
    std::vector<std::string> &errors;
    // the entry which "text" is added to
    std::string *text { nullptr };
    catalog_group *lastgroup { nullptr };
    // line being read
    std::size_t number { 0 };
    std::string line;
    std::vector<std::string> words;
    std::string title;
};

} // namespace

void structure_catalog::parse( std::vector<std::string> const &Lines, std::string const &Source, std::vector<std::string> &Errors ) {
    catalog_reader reader { { m_categories, m_groups, m_families, m_polegroups, m_arms }, Source, Errors };
    for( std::size_t number = 0; number < Lines.size(); ++number ) { reader.read( Lines[ number ], number ); }
}

catalog_group const *structure_catalog::group( std::string_view Id ) const {
    for( auto const &group : m_groups ) { if( group.id == Id ) { return &group; } }
    return nullptr;
}

catalog_family const *structure_catalog::family( std::string_view Id ) const {
    for( auto const &family : m_families ) { if( family.id == Id ) { return &family; } }
    return nullptr;
}

catalog_family const *structure_catalog::family_of( int const Card ) const {
    for( auto const &family : m_families ) {
        if( std::ranges::find( family.cards, Card ) != family.cards.end() ) { return &family; }
    }
    return nullptr;
}

catalog_family const *structure_catalog::family_of( int const Card, int const Execution ) const {
    auto const found { std::ranges::find_if( m_families, [ this, Card, Execution ]( catalog_family const &Family ) { return FamilyTakes( Family, Card, Execution ); } ) };
    return found != m_families.end() ? std::to_address( found ) : family_of( Card );
}

bool structure_catalog::FamilyTakes( catalog_family const &Family, int const Card, int const Execution ) const {
    if( std::ranges::find( Family.cards, Card ) == Family.cards.end() ) { return false; }
    if( false == Family.executions.empty() ) { return std::ranges::find( Family.executions, Execution ) != Family.executions.end(); }
    return std::ranges::none_of( m_families, [ Card, Execution ]( catalog_family const &Other ) {
        return std::ranges::find( Other.executions, Execution ) != Other.executions.end() && std::ranges::find( Other.cards, Card ) != Other.cards.end();
    } );
}

catalog_polegroup const *structure_catalog::polegroup_of( std::string const &Pole ) const {
    for( auto const &polegroup : m_polegroups ) {
        if( std::ranges::find( polegroup.poles, Pole ) != polegroup.poles.end() ) { return &polegroup; }
    }
    return nullptr;
}

int structure_catalog::arms_contacts( std::string const &Part ) const {
    auto const found { m_arms.find( Part ) };
    return found != m_arms.end() ? found->second : 0;
}

int structure_catalog::contacts_of( cantilever_scheme const &Scheme ) const {
    auto const arms { Scheme.roles.find( "arms" ) };
    return arms != Scheme.roles.end() ? arms_contacts( arms->second ) : 0;
}

namespace {

// choice of a card in the families of a group
class card_search {
public:
    // requirements: the card and the version chosen by the user, the position of the mast and the catenary
    struct wanted {
        int card;
        bool anyfamily;         // the family is chosen from the position, not given
        bool curve;
        bool toward;
        int execution;
        double reach;
        int contacts;
    };

    card_search( structure_catalog const &Catalog, cantilever_catalog const &Cantilevers, catalog_group const &Group, wanted const &Wanted )
        : catalog( Catalog ), cantilevers( Cantilevers ), group( Group ), want( Wanted ) {}

    // the first card of a family whose range A covers the position
    bool within( catalog_family const &Candidate, catalog_pick &Pick ) const {
        for( auto const card : Candidate.cards ) {
            if( want.card > 0 && card != want.card ) { continue; }
            if( want.anyfamily && want.card <= 0 && false == Candidate.fits( want.curve, want.toward, card ) ) { continue; }
            if( false == execution_of( Candidate, card, Pick ) ) { continue; }
            Pick.family = &Candidate;
            return true;
        }
        return false;
    }

private:
    // version of the card: the chosen one, and when there is none, the first other one with this range A
    bool execution_of( catalog_family const &Candidate, int const Card, catalog_pick &Pick ) const {
        cantilever_scheme const *other { nullptr };
        for( auto const &[ id, scheme ] : cantilevers.schemes() ) {
            if( id.first != Card || false == in_band( scheme ) || false == holds_wires( scheme ) || false == catalog.FamilyTakes( Candidate, Card, id.second ) ) { continue; }
            if( false == group.execution_user || scheme.execution == want.execution ) {
                Pick.scheme = &scheme;
                return true;
            }
            if( other == nullptr ) { other = &scheme; }
        }
        if( other == nullptr ) { return false; }
        Pick.scheme = other;
        Pick.execution_changed = true;
        return true;
    }
    // range A: from the lower limit inclusive to the upper one exclusive (as on the cards: 1.45-1.75 and 1.75-2.05 don't overlap)
    bool in_band( cantilever_scheme const &Scheme ) const {
        // card with a single A (platform ones: 4.70 / 5.00 / 5.30) - A at a distance of up to 0.15 m
        if( Scheme.reach_max - Scheme.reach_min < 1e-6 ) { return std::abs( want.reach - Scheme.reach_min ) <= 0.15; }
        return want.reach >= Scheme.reach_min && want.reach < Scheme.reach_max;
    }
    // arms for another number of contact wires than the catenary has: this version is out of the question
    bool holds_wires( cantilever_scheme const &Scheme ) const {
        if( want.contacts <= 0 ) { return true; }
        auto const holds { catalog.contacts_of( Scheme ) };
        return holds <= 0 || holds == want.contacts;
    }

    structure_catalog const &catalog;
    cantilever_catalog const &cantilevers;
    catalog_group const &group;
    wanted want;
};

// position in the message on a missing card
std::string place_text( bool const Curve, bool const Toward ) {
    return std::string( Curve ? " on a curve" : " on a straight" ) + ( Toward ? ", wires towards the pole" : ", wires away from the pole" );
}

} // namespace

catalog_pick pick_card( structure_catalog const &Catalog, cantilever_catalog const &Cantilevers, std::string const &Group, std::string const &Family,
    int const Card, bool const Curve, bool const Toward, int const Execution, double const Reach, int const Contacts ) {

    catalog_pick result;
    auto const *group { Catalog.group( Group ) };
    if( group == nullptr ) { result.problem = "no group \"" + Group + "\" in the catalogue"; return result; }
    card_search const search { Catalog, Cantilevers, *group, { Card, Family.empty(), Curve, Toward, Execution, Reach, Contacts } };
    // families of the group: first those which give the chosen version
    catalog_pick fallback;
    auto anyfamily { false };
    for( auto const &family : Catalog.families() ) {
        if( family.group != Group || ( false == Family.empty() && family.id != Family ) ) { continue; }
        anyfamily = true;
        catalog_pick pick;
        if( false == search.within( family, pick ) ) { continue; }
        if( false == pick.execution_changed ) { return pick; }
        if( fallback.scheme == nullptr ) { fallback = pick; }
    }
    if( fallback.scheme != nullptr ) { return fallback; }
    if( false == anyfamily ) { result.problem = "no family of the group fits"; return result; }
    result.problem = std::format( "no card of the group covers A = {:.2f} m{}", Reach, Family.empty() ? place_text( Curve, Toward ) : std::string() );
    // without the filter of the number of wires there would be a card: only a version with arms for as many wires as the catenary has is missing
    if( Contacts > 0 && pick_card( Catalog, Cantilevers, Group, Family, Card, Curve, Toward, Execution, Reach, 0 ).scheme != nullptr ) {
        result.problem = std::string( "no execution of the card holds " ) + ( Contacts == 1 ? "one contact wire" : "two contact wires" ) + " (the network of the chain has that many)";
    }
    return result;
}

catalog_pick CardByHand( structure_catalog const &Catalog, cantilever_catalog const &Cantilevers, std::string const &Group, int const Card, int const Execution,
    double const Reach, int const Contacts ) {

    catalog_pick result;
    auto const *group { Catalog.group( Group ) };
    auto const *family { Catalog.family_of( Card, Execution ) };
    if( group == nullptr || family == nullptr || family->group != Group ) { return result; }
    auto best { std::numeric_limits<double>::max() };
    for( auto const &[ id, scheme ] : Cantilevers.schemes() ) {
        if( id.first != Card || false == Catalog.FamilyTakes( *family, Card, id.second ) ) { continue; }
        if( auto const holds { Catalog.contacts_of( scheme ) }; Contacts > 0 && holds > 0 && holds != Contacts ) { continue; }
        auto const changed { group->execution_user && scheme.execution != Execution };
        auto const off { std::max( { 0.0, scheme.reach_min - Reach, Reach - scheme.reach_max } ) };
        // the chosen version before the others, then the nearest range
        if( result.scheme != nullptr && ( changed != result.execution_changed ? changed : off >= best ) ) { continue; }
        best = off;
        result.scheme = &scheme;
        result.family = family;
        result.execution_changed = changed;
    }
    return result;
}

} // namespace catenary
