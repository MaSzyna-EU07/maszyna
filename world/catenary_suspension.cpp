#include <format>
#include <cmath>
#include "world/catenary_suspension.h"

#include <array>
#include <charconv>
#include <algorithm>
#include <cctype>
#include <fstream>
#include <locale>
#include <set>
#include <sstream>
#include <stdexcept>

namespace catenary {

namespace {

bool to_number( std::string const &Text, double &Value ) {
    std::istringstream stream { Text };
    stream.imbue( std::locale::classic() );
    stream >> Value;
    return false == stream.fail() && stream.eof();
}

std::string trim( std::string_view Text ) {
    auto const first { Text.find_first_not_of( " \t\r\n" ) };
    if( first == std::string::npos ) { return {}; }
    auto const last { Text.find_last_not_of( " \t\r\n" ) };
    return std::string( Text.substr( first, last - first + 1 ) );
}

// path of a model in the form for comparisons: lower case, the slashes one way
std::string normalize_path( std::string Path ) {
    std::ranges::transform( Path, Path.begin(), []( unsigned char const Character ) { return static_cast<char>( Character == '\\' ? '/' : std::tolower( Character ) ); } );
    return Path;
}

std::string_view constexpr guy_error { "\"guy\" needs six values: direction in degrees, distance in metres (2 to 15), foundation height in metres (-3 to 3), load 22 or 35, insulated 0 or 1, point on the pole 0 to 4; a pole takes up to 4 guys" };

// keywords inside the entry of a suspension
bool is_keyword( std::string const &Token ) {
    static std::set<std::string, std::less<>> const keywords { "support", "scheme", "messenger", "contact", "insulators", "override", "skin", "pole_skin", "at", "attach", "rope", "pole", "umbrella", "spread", "shared_pole", "above_pole", "no_y", "clamp_only", "stay_shift", "strut_shift", "turn_by_hand", "lean", "pull_from", "stay_gap", "arms_spread", "rope_shift", "cord_shift", "cord_band", "stay_hole", "arrester", "arrester_away", "arrester_earth_at", "arrester_lead_at", "dismantled", "dismantled_steady", "dismantled_insulators", "dismantled_turn", "dismantled_tilt", "sign", "sign2", "pole_lift", "guy", "foundation", "foundation_lift", "number", "endsuspension" };
    return keywords.contains( Token );
}

// reading of the file of the catenary: the words, the place in them and the list of the errors
struct entry_reader {
    std::vector<std::string> const &tokens;
    std::string const &source;
    std::vector<std::string> &errors;
    std::size_t const count { tokens.size() };
    std::size_t index { 0 };

    void report( std::string const &Entry, std::string const &Reason ) const {
        errors.push_back( "Bad catenary file \"" + source + "\"" + ( Entry.empty() ? "" : ", suspension \"" + Entry + "\"" ) + ": " + Reason );
    }
    // values of a keyword: the consecutive words up to the next keyword
    std::vector<std::string> values() {
        std::vector<std::string> list;
        while( index < count && false == is_keyword( tokens[ index ] ) && tokens[ index ] != "node" ) { list.push_back( tokens[ index++ ] ); }
        return list;
    }
    // up to Most consecutive words, before the end End of the entry or the next entry
    std::vector<std::string> take( std::size_t const Most, std::string_view const End ) {
        std::vector<std::string> list;
        while( index < count && list.size() < Most && tokens[ index ] != End && tokens[ index ] != "node" ) { list.push_back( tokens[ index++ ] ); }
        return list;
    }
    // the next word of the content of the entry to Key; false at the end of the entry (End: Closed) and before the next entry, which is left to be read
    bool next_key( std::string_view const End, std::string &Key, bool &Closed ) {
        if( index >= count ) { return false; }
        Key = tokens[ index++ ];
        if( Key == End ) { Closed = true; return false; }
        if( Key == "node" ) { --index; return false; }
        return true;
    }
};

// keyword of the content of an entry and what reads its values
template <typename Reader>
struct key_reader {
    std::string_view name;
    void ( *read )( Reader & );
};

// values of the word Key by the table; false for a word which isn't in it
template <typename Reader, std::size_t Size>
bool read_listed_key( std::array<key_reader<Reader>, Size> const &Keys, std::string const &Key, Reader &Context ) {
    auto const found { std::ranges::find( Keys, std::string_view { Key }, &key_reader<Reader>::name ) };
    if( found == Keys.end() ) { return false; }
    found->read( Context );
    return true;
}

// chain: keywords with values up to endchain
struct chain_reader {
    entry_reader &reader;
    chain &line;
    bool &good;
    std::string key;

    void fail( std::string const &Reason ) {
        reader.report( line.name, Reason );
        good = false;
    }
    bool one( std::string &Value ) {
        if( reader.index < reader.count && reader.tokens[ reader.index ] != "endchain" ) { Value = reader.tokens[ reader.index++ ]; return true; }
        fail( "\"" + key + "\" needs a value" ); return false;
    }
    void number( double &Value ) {
        std::string text;
        if( one( text ) && false == to_number( text, Value ) ) { fail( "\"" + key + "\" needs a number" ); }
    }
    // the word Word after the values: skipped and true if it is there
    bool optional( std::string_view const Word ) {
        if( reader.index < reader.count && reader.tokens[ reader.index ] == Word ) { ++reader.index; return true; }
        return false;
    }
};

void chain_state( chain_reader &Chain ) {
    double value { 0.0 };
    Chain.number( value );
    Chain.line.state = static_cast<int>( value );
}

void chain_dismantled( chain_reader &Chain ) {
    std::string value;
    if( false == Chain.one( value ) ) { return; }
    auto const state { dismantled_of( value ) };
    if( state >= 0 ) { Chain.line.dismantled = state; }
    else { Chain.fail( "\"dismantled\" needs one of: intact, wires, looted, poles, construction, messenger_only, bare" ); }
}

void chain_shared( chain_reader &Chain ) {
    std::string after;
    std::string value;
    if( false == ( Chain.one( after ) && Chain.one( value ) ) ) { return; }
    if( value != "on" && value != "off" ) { Chain.fail( R"("shared" needs a suspension (or "start") and "on" or "off")" ); }
    else { Chain.line.shared.emplace_back( after, value == "on" ); }
}

void chain_isolated( chain_reader &Chain ) {
    std::string end;
    if( false == Chain.one( end ) ) { return; }
    auto const which { end == "end" ? 1 : 0 };
    Chain.line.isolated[ which ] = true;
    if( Chain.optional( "at" ) ) { Chain.number( Chain.line.isolated_at[ which ] ); }
    if( Chain.optional( "hidden" ) ) { Chain.line.isolated_hidden[ which ] = true; }
}

void chain_middle_height( chain_reader &Chain ) {
    Chain.number( Chain.line.middle_heights[ 0 ] );
    Chain.number( Chain.line.middle_heights[ 1 ] );
}

// one side of middle_ground: false with a wrong number of samples (the further sides are not read); Ok = false with a wrong height too
bool middle_ground_side( chain_reader &Chain, std::vector<double> &Side, bool &Ok ) {
    Side.clear();
    double count { 0.0 };
    Chain.number( count );
    if( count < 0.0 || count > static_cast<double>( kMiddleGroundMax ) || count != std::floor( count ) ) { Ok = false; return false; }
    for( int k = 0; k < static_cast<int>( count ); ++k ) {
        double height { 0.0 };
        Chain.number( height );
        if( std::abs( height ) > 10.0 ) { Ok = false; }
        Side.push_back( height );
    }
    return true;
}

void chain_middle_ground( chain_reader &Chain ) {
    // for each side: the number of samples and the heights (over the rail head, up to 10 m)
    auto ok { true };
    for( auto &side : Chain.line.middle_ground ) {
        if( false == middle_ground_side( Chain, side, ok ) ) { break; }
    }
    if( false == ok ) {
        Chain.fail( "\"middle_ground\" takes for each side (before and after the middle) a count of samples (0 to 60) and as many heights over the rail heads, up to 10 m" );
        for( auto &side : Chain.line.middle_ground ) { side.clear(); }
    }
}

void chain_dismantled_hangers( chain_reader &Chain ) {
    std::string value;
    if( Chain.one( value ) && ( value == "on" || value == "off" ) ) { Chain.line.dismantled_hangers = value == "on"; }
    else { Chain.fail( "\"dismantled_hangers\" takes on or off" ); }
}

void chain_middle_dismantled( chain_reader &Chain ) {
    std::string value;
    if( false == Chain.one( value ) ) { return; }
    Chain.line.middle_dismantled = anchor_wreck_of( value );
    if( Chain.line.middle_dismantled < 0 ) { Chain.fail( "\"middle_dismantled\" takes intact, cut, looted, gone or construction" ); }
}

void chain_second_net( chain_reader &Chain ) {
    std::string listed;
    if( Chain.one( listed ) ) { Chain.line.second_net.push_back( listed ); }
}

void chain_connection( chain_reader &Chain ) {
    chain::connection connection;
    if( false == ( Chain.one( connection.after ) && Chain.one( connection.card ) && Chain.one( connection.other ) ) ) { return; }
    if( connection.card != "0642" && connection.card != "0648" && connection.card != "0650" && connection.card != "0652" ) { Chain.fail( "connection card \"" + connection.card + "\" isn't 0642, 0648, 0650 or 0652" ); }
    if( Chain.optional( "at" ) ) { Chain.number( connection.at ); }
    Chain.line.connections.push_back( connection );
}

void chain_messenger_from( chain_reader &Chain ) {
    std::string listed;
    std::string holder;
    if( Chain.one( listed ) && Chain.one( holder ) ) { Chain.line.messenger_from.emplace_back( listed, holder ); }
}

void chain_free( chain_reader &Chain ) {
    std::string listed;
    std::string wire;
    if( false == Chain.one( listed ) || false == Chain.one( wire ) ) { return; }
    if( wire != "messenger" && wire != "contact" ) { Chain.fail( std::format( R"("free" takes messenger or contact, not "{}")", wire ) ); return; }
    Chain.line.free_wires.emplace_back( listed, wire == "messenger" );
}

void chain_pair( chain_reader &Chain ) {
    chain::wire_pair pair;
    std::string number;
    std::string side;
    if( false == Chain.one( number ) || false == Chain.one( side ) || false == Chain.one( pair.from ) ) { return; }
    if( ( number != "1" && number != "2" ) || ( side != "start" && side != "end" ) ) { Chain.fail( R"("pair" takes 1 or 2, start or end and a suspension)" ); return; }
    pair.number = number == "2" ? 2 : 1;
    pair.end = side == "end";
    Chain.line.pairs.push_back( pair );
}

void chain_section_break( chain_reader &Chain ) {
    std::string side;
    chain::break_end met;
    if( false == Chain.one( side ) || false == Chain.one( met.pole ) || false == Chain.one( met.other ) ) { return; }
    if( side != "start" && side != "end" ) { Chain.fail( std::format( R"("section_break" takes start or end, not "{}")", side ) ); return; }
    Chain.line.section_break[ side == "end" ? 1 : 0 ] = met;
}

void chain_insulator( chain_reader &Chain ) {
    chain::section_insulator insulator;
    std::string power;
    if( false == ( Chain.one( insulator.after ) && Chain.one( insulator.kind ) && Chain.one( power ) ) ) { return; }
    if( insulator.kind != "resin" && insulator.kind != "ceramic" ) { Chain.fail( R"(insulator kind ")" + insulator.kind + R"(" isn't "resin" or "ceramic")" ); }
    insulator.power = ( power == "-" ? std::string() : power );
    if( Chain.optional( "at" ) ) { Chain.number( insulator.at ); }
    if( Chain.optional( "skin" ) ) { Chain.one( insulator.skin ); }
    if( Chain.optional( "name" ) ) { Chain.one( insulator.name ); }
    Chain.line.insulators.push_back( insulator );
}

bool is_chain_key( std::string const &Token );

// names up to the end of the entry. A chain without a power supply is wrong, so as long as there was none a keyword ends the list: "power" may stand after it.
// Once there is a power supply each word is a name, even if it sounds like a keyword
void chain_suspensions( chain_reader &Chain ) {
    auto &reader { Chain.reader };
    while( reader.index < reader.count && reader.tokens[ reader.index ] != "endchain" && reader.tokens[ reader.index ] != "node" ) {
        if( Chain.line.power.empty() && is_chain_key( reader.tokens[ reader.index ] ) ) { return; }
        Chain.line.suspensions.push_back( reader.tokens[ reader.index++ ] );
    }
}

constexpr auto kChainKeys { std::to_array<key_reader<chain_reader>>( {
    { "power", []( chain_reader &Chain ) { Chain.one( Chain.line.power ); } },
    { "voltage", []( chain_reader &Chain ) { Chain.number( Chain.line.voltage ); } },
    { "current", []( chain_reader &Chain ) { Chain.number( Chain.line.current ); } },
    { "resistivity", []( chain_reader &Chain ) { Chain.number( Chain.line.resistivity ); } },
    { "material", []( chain_reader &Chain ) { Chain.one( Chain.line.material ); } },
    { "thickness", []( chain_reader &Chain ) { Chain.number( Chain.line.thickness ); } },
    { "state", chain_state },
    { "type", []( chain_reader &Chain ) { Chain.one( Chain.line.type ); } },
    { "parallel", []( chain_reader &Chain ) { Chain.one( Chain.line.parallel ); } },
    { "anchor_start", []( chain_reader &Chain ) { Chain.one( Chain.line.anchor_start ); } },
    { "anchor_end", []( chain_reader &Chain ) { Chain.one( Chain.line.anchor_end ); } },
    { "anchor_start_contact", []( chain_reader &Chain ) { Chain.one( Chain.line.anchor_start_contact ); } },
    { "anchor_end_contact", []( chain_reader &Chain ) { Chain.one( Chain.line.anchor_end_contact ); } },
    { "middle", []( chain_reader &Chain ) { Chain.one( Chain.line.middle ); } },
    { "dismantled", chain_dismantled },
    { "shared", chain_shared },
    { "isolated", chain_isolated },
    { "middle_device", []( chain_reader &Chain ) { Chain.one( Chain.line.middle_device ); } },
    { "middle_height", chain_middle_height },
    { "middle_skin", []( chain_reader &Chain ) { Chain.one( Chain.line.middle_skin ); } },
    { "middle_ground", chain_middle_ground },
    { "dismantled_hangers", chain_dismantled_hangers },
    { "middle_dismantled", chain_middle_dismantled },
    { "second_net", chain_second_net },
    { "connection", chain_connection },
    { "messenger_from", chain_messenger_from },
    { "free", chain_free },
    { "pair", chain_pair },
    { "section_break", chain_section_break },
    { "insulator", chain_insulator },
    { "hangers", []( chain_reader &Chain ) { for( auto &value : Chain.line.hangers ) { Chain.number( value ); } } },
    { "suspensions", chain_suspensions },
} ) };

bool is_chain_key( std::string const &Token ) {
    return std::ranges::find( kChainKeys, std::string_view { Token }, &key_reader<chain_reader>::name ) != kChainKeys.end();
}

void parse_chain( entry_reader &Reader, suspension const &Entry, bool Good, suspension_file &Output ) {
    // chain: keywords with values up to endchain
    chain line;
    line.name = ( Entry.name == "none" ? std::string() : Entry.name );
    line.range_max = Entry.range_max;
    line.range_min = Entry.range_min;
    chain_reader context { Reader, line, Good };
    auto closed { false };
    while( Reader.next_key( "endchain", context.key, closed ) ) {
        if( false == read_listed_key( kChainKeys, context.key, context ) ) { context.fail( "unexpected token \"" + context.key + "\" in a chain" ); }
    }
    if( false == closed ) { context.fail( "missing \"endchain\"" ); }
    if( line.power.empty() ) { context.fail( "the chain has no \"power\"" ); }
    if( line.too_short() ) { context.fail( "a chain needs at least two suspensions" ); }
    if( Good ) { Output.chains.push_back( line ); }
}

// "number <km> <consecutive> [manual]": two values and the word manual when it stands right after them
template <typename Reader>
void read_pole_number( Reader &Context, pole_number &Number ) {
    std::vector<std::string> list;
    for( int k = 0; k < 2; ++k ) { list.push_back( Context.one() ); }
    if( auto &reader { Context.reader }; reader.index < reader.count && reader.tokens[ reader.index ] == "manual" ) { list.push_back( reader.tokens[ reader.index++ ] ); }
    if( false == parse_pole_number( list, Number ) ) { Context.fail( R"("number" needs the km of the line (0-9999) and the number of the support on it (1-999), then optionally "manual")" ); }
}

// portal: keywords with values up to endgantry
struct gantry_reader {
    entry_reader &reader;
    gantry &line;
    bool &good;
    std::string key;
    int masts { 0 };

    void fail( std::string const &Reason ) {
        reader.report( line.name, Reason );
        good = false;
    }
    std::string one() {
        if( reader.index < reader.count && reader.tokens[ reader.index ] != "endgantry" ) { return reader.tokens[ reader.index++ ]; }
        fail( "\"" + key + "\" needs a value" ); return {};
    }
};

// false: the content of the portal isn't read further
bool gantry_mast( gantry_reader &Gantry ) {
    if( Gantry.masts >= 2 ) { Gantry.fail( "a gantry has two masts" ); return false; }
    Gantry.line.masts[ Gantry.masts ] = Gantry.one();
    for( auto &coordinate : Gantry.line.points[ Gantry.masts ] ) {
        if( false == to_number( Gantry.one(), coordinate ) ) { Gantry.fail( "\"mast\" needs a type and three numbers" ); break; }
    }
    ++Gantry.masts;
    return true;
}

// false: the content of the portal isn't read further
bool gantry_tip( gantry_reader &Gantry ) {
    // single element of a beam on a single mast: the end of the cantilever beam in place of the second mast
    if( Gantry.masts != 1 ) { Gantry.fail( "\"tip\" goes after the one mast of a single beam element" ); return false; }
    Gantry.line.masts[ 1 ].clear();
    for( auto &coordinate : Gantry.line.points[ 1 ] ) {
        if( false == to_number( Gantry.one(), coordinate ) ) { Gantry.fail( "\"tip\" needs three numbers" ); break; }
    }
    ++Gantry.masts;
    return true;
}

void gantry_guy( gantry_reader &Gantry ) {
    // stay of a leg: the number of the mast and six numbers as in a suspension
    auto const which { Gantry.one() };
    auto const list { Gantry.reader.take( 6, "endgantry" ) };
    auto mast { -1 };
    if( which == "1" ) { mast = 0; }
    else if( which == "2" ) { mast = 1; }
    auto &guys { Gantry.line.guys[ mast == 1 ? 1 : 0 ] };
    if( pole_guy guy; mast >= 0 && guys.size() < kGuysMax && parse_guy( list, guy ) ) { guys.push_back( guy ); }
    else { Gantry.fail( "\"guy\" of a gantry needs the mast (1 or 2) and then six values: direction in degrees, distance in metres (2 to 15), foundation height in metres (-3 to 3), load 22 or 35, insulated 0 or 1, point on the pole 0 to 4; a mast takes up to 4 guys" ); }
}

// false: the content of the portal isn't read further
bool gantry_key( gantry_reader &Gantry ) {
    if( auto const &key { Gantry.key }; key == "beam" ) { Gantry.line.beam = Gantry.one(); }
    else if( key == "level" ) { Gantry.line.high = ( Gantry.one() == "high" ); }
    else if( key == "side" ) { Gantry.line.side = ( Gantry.one() == "-1" ? -1 : 1 ); }
    else if( key == "reversed" ) { Gantry.line.reversed = true; }
    else if( key == "skin" ) { Gantry.line.skin = Gantry.one(); }
    else if( key == "mast" ) { return gantry_mast( Gantry ); }
    else if( key == "tip" ) { return gantry_tip( Gantry ); }
    else if( key == "guy" ) { gantry_guy( Gantry ); }
    else if( key == "number" ) { read_pole_number( Gantry, Gantry.line.number ); }
    else { Gantry.fail( "unexpected token \"" + key + "\" in a gantry" ); }
    return true;
}

void parse_gantry( entry_reader &Reader, suspension const &Entry, bool Good, suspension_file &Output ) {
    gantry line;
    line.name = ( Entry.name == "none" ? std::string() : Entry.name );
    line.range_max = Entry.range_max;
    line.range_min = Entry.range_min;
    gantry_reader context { Reader, line, Good };
    auto closed { false };
    while( Reader.next_key( "endgantry", context.key, closed ) ) {
        if( false == gantry_key( context ) ) { break; }
    }
    if( false == closed ) { context.fail( "missing \"endgantry\"" ); }
    if( context.masts != 2 || line.beam.empty() ) { context.fail( "a gantry needs a beam and two masts (or one mast and the tip of a single beam element)" ); }
    if( Good ) { Output.gantries.push_back( line ); }
}

// disconnector: keywords with values up to enddisconnector
struct disconnector_reader {
    entry_reader &reader;
    disconnector &line;
    bool &good;
    std::string key;

    void fail( std::string const &Reason ) {
        reader.report( line.name, Reason );
        good = false;
    }
    std::string const &next() { return reader.tokens[ reader.index++ ]; }
};

void disconnector_state( disconnector_reader &Disconnector ) {
    auto const &value { Disconnector.next() };
    if( value == "closed" ) { Disconnector.line.state = 0; }
    else if( value == "open" ) { Disconnector.line.state = 1; }
    else if( value == "earthed" ) { Disconnector.line.state = 2; }
    else { Disconnector.fail( "unknown state \"" + value + "\" of a disconnector (closed, open or earthed)" ); }
}

void disconnector_height( disconnector_reader &Disconnector ) {
    std::istringstream stream { Disconnector.next() };
    stream.imbue( std::locale::classic() );
    stream >> Disconnector.line.height;
}

void disconnector_at( disconnector_reader &Disconnector ) {
    auto &at { Disconnector.key == "from_at" ? Disconnector.line.from_at : Disconnector.line.to_at };
    if( false == to_number( Disconnector.next(), at ) || std::abs( at ) > 200.0 ) {
        Disconnector.reader.report( Disconnector.line.name, "\"" + Disconnector.key + "\" needs a number of metres from the pole, up to a span either way" ); at = 1.5; Disconnector.good = false;
    }
}

void disconnector_end( disconnector_reader &Disconnector ) {
    ( Disconnector.key == "from" ? Disconnector.line.from_chain : Disconnector.line.to_chain ) = Disconnector.next();
    ( Disconnector.key == "from" ? Disconnector.line.from_point : Disconnector.line.to_point ) = Disconnector.next();
}

void disconnector_key( disconnector_reader &Disconnector ) {
    auto const &key { Disconnector.key };
    auto const &reader { Disconnector.reader };
    if( key == "number" && reader.index < reader.count ) { Disconnector.line.number = Disconnector.next(); }
    else if( key == "state" && reader.index < reader.count ) { disconnector_state( Disconnector ); }
    else if( key == "card" && reader.index < reader.count ) { Disconnector.line.card = Disconnector.next(); }
    else if( key == "on" && reader.index < reader.count ) { Disconnector.line.on = Disconnector.next(); }
    else if( key == "height" && reader.index < reader.count ) { disconnector_height( Disconnector ); }
    else if( key == "other_side" ) { Disconnector.line.other_side = true; }
    else if( key == "drive" && reader.index < reader.count ) { Disconnector.line.drive = Disconnector.next(); }
    else if( ( key == "from_at" || key == "to_at" ) && reader.index < reader.count ) { disconnector_at( Disconnector ); }
    else if( ( key == "from" || key == "to" ) && reader.index + 1 < reader.count ) { disconnector_end( Disconnector ); }
    else { Disconnector.fail( "unexpected token \"" + key + "\" in a disconnector" ); }
}

void parse_disconnector( entry_reader &Reader, suspension const &Entry, bool Good, suspension_file &Output ) {
    disconnector line;
    line.name = ( Entry.name == "none" ? std::string() : Entry.name );
    line.range_max = Entry.range_max;
    line.range_min = Entry.range_min;
    disconnector_reader context { Reader, line, Good };
    auto closed { false };
    while( Reader.next_key( "enddisconnector", context.key, closed ) ) { disconnector_key( context ); }
    if( false == closed ) { context.fail( "missing \"enddisconnector\"" ); }
    if( line.name.empty() ) { context.fail( "a disconnector needs a name (events switch it by the name)" ); }
    if( line.from_chain.empty() || line.to_chain.empty() ) { context.fail( R"(a disconnector needs "from <chain> <suspension>" and "to <chain> <suspension>")" ); }
    if( Good ) { Output.disconnectors.push_back( line ); }
}

// substation: keywords with values up to endsubstation
struct substation_reader {
    entry_reader &reader;
    substation &line;
    bool &good;
    std::string key;
    bool placed { false };

    void fail( std::string const &Reason ) {
        reader.report( line.name, Reason );
        good = false;
    }
    bool real( double &Value ) {
        if( reader.index >= reader.count ) { return false; }
        std::istringstream stream { reader.tokens[ reader.index++ ] };
        stream.imbue( std::locale::classic() );
        return static_cast<bool>( stream >> Value );
    }
};

// setting of the breaker of an outlet (trip, reclose, lockout, repeat); false with a wrong number
bool outlet_setting( substation_reader &Substation, substation_outlet &Outlet, std::string const &Item ) {
    ++Substation.reader.index;
    double value { 0.0 };
    if( false == Substation.real( value ) ) { Substation.fail( "bad \"" + Item + "\" of outlet " + Outlet.name ); return false; }
    if( Item == "trip" ) { Outlet.trip = value; }
    else if( Item == "reclose" ) { Outlet.reclose = value; }
    else if( Item == "lockout" ) { Outlet.lockout = value; }
    else { Outlet.repeat = static_cast<int>( value ); }
    return true;
}

// false: the end of the description of the outlet
bool outlet_item( substation_reader &Substation, substation_outlet &Outlet ) {
    auto &reader { Substation.reader };
    auto const &item { reader.tokens[ reader.index ] };
    if( item == "disconnector" && reader.index + 1 < reader.count ) { Outlet.disconnector = reader.tokens[ reader.index + 1 ]; reader.index += 2; return true; }
    if( item == "partner" && reader.index + 1 < reader.count ) { Outlet.partner = reader.tokens[ reader.index + 1 ]; reader.index += 2; return true; }
    if( item == "trip" || item == "reclose" || item == "lockout" || item == "repeat" ) { return outlet_setting( Substation, Outlet, item ); }
    return false;
}

void substation_outlet_entry( substation_reader &Substation ) {
    auto &reader { Substation.reader };
    substation_outlet outlet;
    outlet.name = reader.tokens[ reader.index++ ];
    while( reader.index < reader.count ) {
        if( false == outlet_item( Substation, outlet ) ) { break; }
    }
    Substation.line.outlets.push_back( outlet );
}

void substation_key( substation_reader &Substation ) {
    auto const &key { Substation.key };
    auto &line { Substation.line };
    if( key == "cabin" ) { line.cabin = true; }
    else if( key == "recuperation" ) { line.recuperation = true; }
    else if( key == "at" ) { Substation.placed = Substation.real( line.at[ 0 ] ) && Substation.real( line.at[ 1 ] ) && Substation.real( line.at[ 2 ] ); if( false == Substation.placed ) { Substation.fail( "\"at\" needs three numbers" ); } }
    else if( key == "voltage" ) { if( false == Substation.real( line.voltage ) ) { Substation.fail( "bad \"voltage\"" ); } }
    else if( key == "internal" ) { if( false == Substation.real( line.internal ) || line.internal <= 0.0 ) { Substation.fail( "bad \"internal\"" ); } }
    else if( key == "outlet" && Substation.reader.index < Substation.reader.count ) { substation_outlet_entry( Substation ); }
    else { Substation.fail( "unexpected token \"" + key + "\" in a substation" ); }
}

void parse_substation( entry_reader &Reader, suspension const &Entry, bool Good, suspension_file &Output ) {
    substation line;
    line.name = ( Entry.name == "none" ? std::string() : Entry.name );
    line.range_max = Entry.range_max;
    line.range_min = Entry.range_min;
    substation_reader context { Reader, line, Good };
    auto closed { false };
    while( Reader.next_key( "endsubstation", context.key, closed ) ) { substation_key( context ); }
    if( false == closed ) { context.fail( "missing \"endsubstation\"" ); }
    if( line.name.empty() ) { context.fail( "a substation needs a name (the chains name it as their power source)" ); }
    if( false == context.placed ) { context.fail( "a substation needs \"at <x> <y> <z>\"" ); }
    if( Good ) { Output.substations.push_back( line ); }
}

// earthing: keywords with values up to endearthing
struct earthing_reader {
    entry_reader &reader;
    earthing &line;
    bool &good;
    std::string key;

    void fail( std::string const &Reason ) {
        reader.report( line.name, Reason );
        good = false;
    }
    std::string const &next() { return reader.tokens[ reader.index++ ]; }
};

void earthing_end( earthing_reader &Earthing ) {
    auto const &key { Earthing.key };
    auto const &value { Earthing.next() };
    if( key == "from" ) { Earthing.line.from = value; }
    else if( key == "to" ) { Earthing.line.to = value; }
    else if( value == "anchor" || value == "plain" || value == "split" || value == "none" ) { ( key == "start" ? Earthing.line.start : Earthing.line.end ) = ( value == "none" ? std::string() : value ); }
    else { Earthing.fail( "unknown end \"" + value + "\" of an earthing (anchor, plain, split or none)" ); }
}

void earthing_poles( earthing_reader &Earthing ) {
    auto &reader { Earthing.reader };
    auto const &tokens { reader.tokens };
    while( reader.index < reader.count && tokens[ reader.index ] != "endearthing" && tokens[ reader.index ] != "node" && tokens[ reader.index ] != "skin" && tokens[ reader.index ] != "holder" && tokens[ reader.index ] != "line" && tokens[ reader.index ] != "wires" ) { Earthing.line.poles.push_back( tokens[ reader.index++ ] ); }
}

// flags of a holder without values
constexpr std::array<std::pair<std::string_view, bool earthing_holder::*>, 6> kHolderFlags { {
    { "arm", &earthing_holder::arm },
    { "long", &earthing_holder::longer },
    { "away", &earthing_holder::away },
    { "nojumper", &earthing_holder::nojumper },
    { "bare", &earthing_holder::bare },
    { "new", &earthing_holder::fresh },
} };

// number after the word Flag of a holder (Clamped: to -1..1); a wrong one - a message, the value unchanged
void holder_number( earthing_reader &Earthing, earthing_holder const &Holder, std::string const &Flag, double &Value, bool const Clamped ) {
    auto &reader { Earthing.reader };
    try {
        if( Clamped ) { Value = std::clamp( std::stod( reader.tokens[ reader.index + 1 ] ), -1.0, 1.0 ); }
        else { Value = std::stod( reader.tokens[ reader.index + 1 ] ); }
    }
    catch( std::invalid_argument const & ) { Earthing.fail( "bad \"" + Flag + "\" value \"" + reader.tokens[ reader.index + 1 ] + "\" of holder " + Holder.pole ); }
    catch( std::out_of_range const & ) { Earthing.fail( "bad \"" + Flag + "\" value \"" + reader.tokens[ reader.index + 1 ] + "\" of holder " + Holder.pole ); }
    reader.index += 2;
}

// word with a value after it (to Value); false if it isn't Name or the value is missing
bool holder_text( entry_reader &Reader, std::string const &Flag, std::string_view const Name, std::string &Value ) {
    if( Flag != Name || Reader.index + 1 >= Reader.count ) { return false; }
    Value = Reader.tokens[ Reader.index + 1 ];
    Reader.index += 2;
    return true;
}

// false: this word doesn't belong to the holder, its description ends
bool holder_item( earthing_reader &Earthing, earthing_holder &Holder ) {
    auto &reader { Earthing.reader };
    auto const &flag { reader.tokens[ reader.index ] };
    if( auto const found { std::ranges::find( kHolderFlags, std::string_view { flag }, &std::pair<std::string_view, bool earthing_holder::*>::first ) }; found != kHolderFlags.end() ) {
        Holder.*( found->second ) = true;
        ++reader.index;
        return true;
    }
    if( flag == "limiter" && reader.index + 1 < reader.count && ( reader.tokens[ reader.index + 1 ] == "near" || reader.tokens[ reader.index + 1 ] == "far" ) ) {
        Holder.limiter = ( reader.tokens[ reader.index + 1 ] == "near" ? 1 : 2 );
        reader.index += 2;
        return true;
    }
    if( holder_text( reader, flag, "feeder_arm", Holder.feeder_arm ) || holder_text( reader, flag, "lpn_model", Holder.lpn_model ) || holder_text( reader, flag, "holder_skin", Holder.skin ) ) { return true; }
    if( flag == "jumper_shift" && reader.index + 1 < reader.count ) { holder_number( Earthing, Holder, flag, Holder.jumper_shift, true ); return true; }
    if( ( flag == "raise" || flag == "shift" ) && reader.index + 1 < reader.count ) { holder_number( Earthing, Holder, flag, ( flag == "raise" ? Holder.raise : Holder.shift ), false ); return true; }
    return false;
}

void earthing_holder_entry( earthing_reader &Earthing ) {
    auto const &reader { Earthing.reader };
    auto &line { Earthing.line };
    earthing_holder holder;
    holder.pole = Earthing.next();
    while( reader.index < reader.count ) {
        if( false == holder_item( Earthing, holder ) ) { break; }
    }
    // section: the masts are known only after the chains are loaded, not checked here
    if( line.poles.empty() || std::ranges::find( line.poles, holder.pole ) != line.poles.end() ) { line.set_holder( holder ); }
    else { reader.report( line.name, "holder of pole \"" + holder.pole + "\", which isn't on the earthing" ); }
}

void earthing_wires( earthing_reader &Earthing ) {
    auto const &value { Earthing.next() };
    Earthing.line.wires = earthing_wires_state( value );
    if( Earthing.line.wires < 0 ) { Earthing.fail( "unknown state of the wires \"" + value + "\" (new, worn, black or tarnished)" ); }
}

void earthing_key( earthing_reader &Earthing ) {
    auto const &key { Earthing.key };
    auto const &reader { Earthing.reader };
    if( ( key == "from" || key == "to" || key == "start" || key == "end" ) && reader.index < reader.count ) { earthing_end( Earthing ); }
    else if( key == "poles" ) { earthing_poles( Earthing ); }
    else if( key == "holder" && reader.index < reader.count ) { earthing_holder_entry( Earthing ); }
    else if( key == "skin" && reader.index < reader.count ) { Earthing.line.skin = Earthing.next(); }
    else if( key == "line" && reader.index < reader.count ) { Earthing.line.line = Earthing.next(); }
    else if( key == "wires" && reader.index < reader.count ) { earthing_wires( Earthing ); }
    else { Earthing.fail( "unexpected token \"" + key + "\" in an earthing" ); }
}

void parse_earthing( entry_reader &Reader, suspension const &Entry, bool Good, suspension_file &Output ) {
    earthing line;
    line.name = ( Entry.name == "none" ? std::string() : Entry.name );
    line.range_max = Entry.range_max;
    line.range_min = Entry.range_min;
    earthing_reader context { Reader, line, Good };
    auto closed { false };
    while( Reader.next_key( "endearthing", context.key, closed ) ) { earthing_key( context ); }
    if( false == closed ) { context.fail( "missing \"endearthing\"" ); }
    if( line.section() ) { if( false == line.poles.empty() ) { context.fail( R"(an earthing gives either "from ... to" or "poles", not both)" ); } }
    else if( false == line.from.empty() || false == line.to.empty() ) { context.fail( R"(an earthing section needs both "from" and "to")" ); }
    else if( line.poles.size() < 2 ) { context.fail( "an earthing needs at least two poles" ); }
    if( Good ) { Output.earthings.push_back( line ); }
}

// anchoring: keywords with values up to endanchor
struct anchor_reader {
    entry_reader &reader;
    anchor &line;
    bool &good;
    std::string key;
    bool haspole { false };
    bool hastoward { false };

    void fail( std::string const &Reason ) {
        reader.report( line.name, Reason );
        good = false;
    }
    std::string one() {
        if( reader.index < reader.count && reader.tokens[ reader.index ] != "endanchor" ) { return reader.tokens[ reader.index++ ]; }
        fail( "\"" + key + "\" needs a value" ); return {};
    }
    void number( double &Value ) {
        if( false == to_number( one(), Value ) ) { fail( "\"" + key + "\" needs a number" ); }
    }
    void point( std::array<double, 3> &Point ) {
        for( int k = 0; k < 3; ++k ) { number( Point[ k ] ); }
    }
};

void anchor_pole( anchor_reader &Anchor ) {
    Anchor.line.pole_type = Anchor.one();
    Anchor.point( Anchor.line.pole );
    Anchor.haspole = true;
}

void anchor_toward( anchor_reader &Anchor ) {
    Anchor.point( Anchor.line.toward );
    Anchor.hastoward = true;
}

void anchor_gantry( anchor_reader &Anchor ) {
    Anchor.line.gantry = Anchor.one();
    double value { 1.0 };
    Anchor.number( value );
    Anchor.line.mast = value > 1.5 ? 1 : 0;
}

void anchor_missing( anchor_reader &Anchor ) {
    double value { 0.0 };
    Anchor.number( value );
    Anchor.line.missing = static_cast<int>( value );
}

void anchor_insulators( anchor_reader &Anchor ) {
    auto &line { Anchor.line };
    line.insulators = Anchor.one();
    if( line.insulators != "new" && line.insulators != "old" && line.insulators != "messenger" && line.insulators != "contact" ) {
        Anchor.fail( "\"insulators\" takes new, old, messenger or contact" );
    }
}

void anchor_guide( anchor_reader &Anchor ) {
    auto const value { Anchor.one() };
    if( value == "old" ) { Anchor.line.old_guide = true; }
    else if( value == "new" ) { Anchor.line.old_guide = false; }
    else { Anchor.fail( "\"guide\" takes new or old" ); }
}

void anchor_dismantled( anchor_reader &Anchor ) {
    Anchor.line.dismantled = anchor_wreck_of( Anchor.one() );
    if( Anchor.line.dismantled < 0 ) { Anchor.fail( "\"dismantled\" takes intact, cut, looted, gone, construction or working" ); }
}

void anchor_dismantled_weights( anchor_reader &Anchor ) {
    auto const value { Anchor.one() };
    if( value == "guide" || value == "scattered" || value == "scrapped" ) {
        if( value == "scrapped" ) { Anchor.line.dismantled_weights = 2; }
        else if( value == "scattered" ) { Anchor.line.dismantled_weights = 1; }
        else { Anchor.line.dismantled_weights = 0; }
    }
    else { Anchor.fail( "\"dismantled_weights\" takes guide, scattered or scrapped" ); }
}

void anchor_dismantled_lift( anchor_reader &Anchor ) {
    Anchor.number( Anchor.line.dismantled_lift );
    Anchor.line.dismantled_lift = std::clamp( Anchor.line.dismantled_lift, -1.0, 1.0 );
}

void anchor_pole_lift( anchor_reader &Anchor ) {
    Anchor.number( Anchor.line.pole_lift );
    if( std::abs( Anchor.line.pole_lift ) > kPoleLiftMax ) { Anchor.reader.report( Anchor.line.name, "\"pole_lift\" goes up to 3 m either way" ); Anchor.line.pole_lift = 0.0; Anchor.good = false; }
}

void anchor_foundation( anchor_reader &Anchor ) {
    auto const list { Anchor.reader.take( 2, "endanchor" ) };
    if( false == parse_foundation( list, Anchor.line.foundation_variant, Anchor.line.foundation_skin ) ) {
        Anchor.fail( "\"foundation\" needs two whole numbers 0-4: the execution and the texture of the cast foundation (0 - as the pole has it)" );
    }
}

void anchor_foundation_lift( anchor_reader &Anchor ) {
    Anchor.number( Anchor.line.foundation_lift );
    if( std::abs( Anchor.line.foundation_lift ) > kPoleLiftMax ) { Anchor.line.foundation_lift = 0.0; Anchor.fail( "\"foundation_lift\" goes up to 3 m either way" ); }
}

void anchor_guy( anchor_reader &Anchor ) {
    auto const list { Anchor.reader.take( 6, "endanchor" ) };
    if( pole_guy guy; Anchor.line.guys.size() < kGuysMax && parse_guy( list, guy ) ) { Anchor.line.guys.push_back( guy ); }
    else { Anchor.fail( std::string( guy_error ) ); }
}

constexpr auto kAnchorKeys { std::to_array<key_reader<anchor_reader>>( {
    { "device", []( anchor_reader &Anchor ) { Anchor.line.device = Anchor.one(); } },
    { "network", []( anchor_reader &Anchor ) { Anchor.line.network = Anchor.one(); } },
    { "pole", anchor_pole },
    { "toward", anchor_toward },
    { "on", []( anchor_reader &Anchor ) { Anchor.line.on = Anchor.one(); } },
    { "gantry", anchor_gantry },
    { "file", []( anchor_reader &Anchor ) { Anchor.line.file = Anchor.one(); } },
    { "distance", []( anchor_reader &Anchor ) { Anchor.number( Anchor.line.distance ); } },
    { "color", []( anchor_reader &Anchor ) { Anchor.line.color = Anchor.one(); } },
    { "top_color", []( anchor_reader &Anchor ) { Anchor.line.top_color = Anchor.one(); } },
    { "elongation", []( anchor_reader &Anchor ) { Anchor.number( Anchor.line.elongation ); } },
    { "missing", anchor_missing },
    { "ground", []( anchor_reader &Anchor ) { Anchor.number( Anchor.line.ground ); } },
    { "height", []( anchor_reader &Anchor ) { Anchor.number( Anchor.line.height ); } },
    { "rope_height", []( anchor_reader &Anchor ) { Anchor.number( Anchor.line.rope_height ); } },
    { "shift", []( anchor_reader &Anchor ) { Anchor.number( Anchor.line.shift ); } },
    { "insulators", anchor_insulators },
    { "guide", anchor_guide },
    { "safety", []( anchor_reader &Anchor ) {
        auto const value { Anchor.one() };
        Anchor.line.safety_up = ( value == "up" );
        if( value != "up" && value != "down" ) { Anchor.fail( "\"safety\" takes up or down: the way the arms 4600 of the device go" ); }
    } },
    { "limiter", []( anchor_reader &Anchor ) {
        Anchor.line.limiter = Anchor.one();
        if( Anchor.line.limiter != "messenger" && Anchor.line.limiter != "contact" && Anchor.line.limiter != "both" ) {
            Anchor.fail( "\"limiter\" takes messenger, contact or both: the devices with the safety device 4600 of two arms" );
        }
    } },
    { "dismantled", anchor_dismantled },
    { "dismantled_weights", anchor_dismantled_weights },
    { "dismantled_lift", anchor_dismantled_lift },
    { "skin", []( anchor_reader &Anchor ) { Anchor.line.skin = Anchor.one(); } },
    { "pole_lift", anchor_pole_lift },
    { "foundation", anchor_foundation },
    { "foundation_lift", anchor_foundation_lift },
    { "guy", anchor_guy },
    { "number", []( anchor_reader &Anchor ) { read_pole_number( Anchor, Anchor.line.number ); } },
} ) };

void parse_anchor( entry_reader &Reader, suspension const &Entry, bool Good, suspension_file &Output ) {
    anchor line;
    line.name = ( Entry.name == "none" ? std::string() : Entry.name );
    line.range_max = Entry.range_max;
    line.range_min = Entry.range_min;
    anchor_reader context { Reader, line, Good };
    auto closed { false };
    while( Reader.next_key( "endanchor", context.key, closed ) ) {
        if( false == read_listed_key( kAnchorKeys, context.key, context ) ) { context.fail( "unexpected token \"" + context.key + "\" in an anchor" ); }
    }
    if( false == closed ) { context.fail( "missing \"endanchor\"" ); }
    if( false == context.haspole || false == context.hastoward ) { context.fail( R"(an anchor needs "pole" and "toward")" ); }
    if( Good ) { Output.anchors.push_back( line ); }
}

// suspension: keywords with values up to endsuspension
struct suspension_reader {
    entry_reader &reader;
    suspension &entry;
    bool &good;
    std::string key;
    std::vector<std::string> list;

    void fail( std::string const &Reason ) {
        reader.report( entry.name, Reason );
        good = false;
    }
};

// a single name (of a node, of a texture); another number of values - a message
void suspension_name( suspension_reader &Suspension, std::string &Value, std::string const &Reason ) {
    if( Suspension.list.size() == 1 ) { Value = Suspension.list.front(); }
    else { Suspension.fail( Reason ); }
}

// flag without a value
void suspension_flag( suspension_reader &Suspension, bool &Flag, std::string const &Reason ) {
    if( Suspension.list.empty() ) { Flag = true; }
    else { Suspension.fail( Reason ); }
}

// a single number accepted by Valid; otherwise a message and Fallback
template<typename Validator>
bool suspension_number( suspension_reader &Suspension, double &Value, Validator const &Valid, std::string const &Reason, double const Fallback ) {
    if( Suspension.list.size() == 1 && to_number( Suspension.list[ 0 ], Value ) && Valid( Value ) ) { return true; }
    Suspension.reader.report( Suspension.entry.name, Reason );
    Value = Fallback;
    Suspension.good = false;
    return false;
}

void suspension_scheme( suspension_reader &Suspension ) {
    auto const &list { Suspension.list };
    double card { 0.0 };
    double execution { 0.0 };
    if( list.size() == 2 && to_number( list[ 0 ], card ) && to_number( list[ 1 ], execution ) ) {
        Suspension.entry.card = static_cast<int>( card );
        Suspension.entry.execution = static_cast<int>( execution );
    }
    else { Suspension.fail( "\"scheme\" needs two numbers: catalogue card and variant" ); }
}

void suspension_override( suspension_reader &Suspension ) {
    if( Suspension.list.size() == 2 ) { Suspension.entry.overrides.emplace_back( Suspension.list[ 0 ], Suspension.list[ 1 ] ); }
    else { Suspension.fail( "\"override\" needs a role and a part" ); }
}

void suspension_point( suspension_reader &Suspension ) {
    auto &entry { Suspension.entry };
    auto const &key { Suspension.key };
    auto const &list { Suspension.list };
    auto *point { &entry.rope };
    if( key == "at" ) { point = &entry.at; }
    else if( key == "attach" ) { point = &entry.attach; }
    if( list.size() == 3 && to_number( list[ 0 ], ( *point )[ 0 ] ) && to_number( list[ 1 ], ( *point )[ 1 ] ) && to_number( list[ 2 ], ( *point )[ 2 ] ) ) {
        if( key == "at" ) { entry.has_at = true; }
        else if( key == "attach" ) { entry.has_attach = true; }
        else { entry.has_rope = true; }
    }
    else { Suspension.fail( "\"" + key + "\" needs three numbers: a point in scenery coordinates" ); }
}

void suspension_arrester( suspension_reader &Suspension ) {
    if( suspension_number( Suspension, Suspension.entry.arrester_drop, []( double const Value ) { return Value >= 0.0 && Value <= 5.0; }, "\"arrester\" needs one number: metres below the default place, 0-5", 0.0 ) ) { Suspension.entry.arrester = true; }
}

void suspension_dismantled( suspension_reader &Suspension ) {
    auto const state { Suspension.list.size() == 1 ? dismantled_of( Suspension.list[ 0 ] ) : -1 };
    if( state >= 0 ) { Suspension.entry.dismantled = state; }
    else { Suspension.fail( "\"dismantled\" needs one of: intact, wires, looted, poles, construction, messenger_only, bare" ); }
}

void suspension_dismantled_steady( suspension_reader &Suspension ) {
    auto const &list { Suspension.list };
    if( list.size() == 1 && ( list[ 0 ] == "hang" || list[ 0 ] == "off" ) ) { Suspension.entry.dismantled_steady = list[ 0 ] == "off" ? 1 : 0; }
    else { Suspension.fail( R"("dismantled_steady" needs "hang" or "off")" ); }
}

void suspension_dismantled_insulators( suspension_reader &Suspension ) {
    auto const &list { Suspension.list };
    if( list.size() == 1 && ( list[ 0 ] == "strut" || list[ 0 ] == "stay" || list[ 0 ] == "both" ) ) {
        if( list[ 0 ] == "strut" ) { Suspension.entry.dismantled_insulators = 1; }
        else if( list[ 0 ] == "stay" ) { Suspension.entry.dismantled_insulators = 2; }
        else { Suspension.entry.dismantled_insulators = 3; }
    }
    else { Suspension.fail( R"("dismantled_insulators" needs "strut", "stay" or "both")" ); }
}

void suspension_dismantled_turn( suspension_reader &Suspension ) {
    if( suspension_number( Suspension, Suspension.entry.dismantled_turn, []( double const Value ) { return std::abs( Value ) <= 75.0; }, "\"dismantled_turn\" needs one number of degrees, -75 to 75", 0.0 ) ) { Suspension.entry.has_dismantled_turn = true; }
}

void suspension_dismantled_tilt( suspension_reader &Suspension ) {
    if( suspension_number( Suspension, Suspension.entry.dismantled_tilt, []( double const Value ) { return std::abs( Value ) <= 75.0; }, "\"dismantled_tilt\" needs one number of degrees, -75 to 75", 30.0 ) ) { Suspension.entry.has_dismantled_tilt = true; }
}

void suspension_sign( suspension_reader &Suspension ) {
    auto &entry { Suspension.entry };
    auto const &list { Suspension.list };
    auto const *kind { list.empty() ? nullptr : sign_named( list[ 0 ] ) };
    auto good_sign { kind != nullptr && list.size() <= 4 };
    entry.sign_skin = 1;
    entry.sign_back = false;
    entry.sign_above = false;
    for( std::size_t k = 1; k < list.size(); ++k ) {
        if( false == good_sign ) { break; }
        if( list[ k ] == "back" && false == entry.sign_back ) { entry.sign_back = true; }
        else if( list[ k ] == "above" && false == entry.sign_above ) { entry.sign_above = true; }
        else if( k == 1 && list[ k ].size() == 1 && list[ k ][ 0 ] >= '1' && list[ k ][ 0 ] - '0' <= sign_skins( *kind ) ) { entry.sign_skin = list[ k ][ 0 ] - '0'; }
        else { good_sign = false; }
    }
    if( good_sign ) { entry.sign = list[ 0 ]; }
    else { Suspension.reader.report( entry.name, R"("sign" needs an indicator (we1, we2a, we3a, we4a-c, we8a-c, we9a-b), then optionally the texture variant, "back" and "above")" ); entry.sign.clear(); Suspension.good = false; }
}

// second sign: as "sign", without "back" (its face always the other way than of the first one)
void suspension_sign2( suspension_reader &Suspension ) {
    auto &entry { Suspension.entry };
    auto const &list { Suspension.list };
    auto const *kind { list.empty() ? nullptr : sign_named( list[ 0 ] ) };
    auto good_sign { kind != nullptr && list.size() <= 3 };
    entry.sign2_skin = 1;
    entry.sign2_above = false;
    std::size_t k { 1 };
    while( good_sign && k < list.size() ) {
        if( list[ k ] == "above" && false == entry.sign2_above ) { entry.sign2_above = true; }
        else if( k == 1 && list[ k ].size() == 1 && list[ k ][ 0 ] >= '1' && list[ k ][ 0 ] - '0' <= sign_skins( *kind ) ) { entry.sign2_skin = list[ k ][ 0 ] - '0'; }
        else { good_sign = false; }
        ++k;
    }
    if( good_sign ) { entry.sign2 = list[ 0 ]; }
    else { Suspension.reader.report( entry.name, R"("sign2" needs an indicator (we1, we2a, we3a, we4a-c, we8a-c, we9a-b), then optionally the texture variant and "above")" ); entry.sign2.clear(); Suspension.good = false; }
}

void suspension_arrester_lead_at( suspension_reader &Suspension ) {
    auto &entry { Suspension.entry };
    auto const &list { Suspension.list };
    if( list.size() != 1 || false == to_number( list[ 0 ], entry.arrester_lead_at ) || std::abs( entry.arrester_lead_at ) < 0.3 || std::abs( entry.arrester_lead_at ) > 10.0 ) {
        Suspension.reader.report( entry.name, "\"arrester_lead_at\" needs one number: metres from the pole to the clamp on the messenger, 0.3-10, negative - in the span on the other side of the pole" );
        entry.arrester_lead_at = 1.0;
        Suspension.good = false;
    }
}

void suspension_arrester_earth_at( suspension_reader &Suspension ) {
    if( suspension_number( Suspension, Suspension.entry.arrester_earth_at, []( double const Value ) { return Value >= 0.1 && Value <= 5.0; }, "\"arrester_earth_at\" needs one number: metres from the pole along the earthing rope, 0.1-5", 0.30 ) ) { Suspension.entry.arrester_earth = true; }
}

void suspension_foundation( suspension_reader &Suspension ) {
    if( false == parse_foundation( Suspension.list, Suspension.entry.foundation_variant, Suspension.entry.foundation_skin ) ) {
        Suspension.fail( "\"foundation\" needs two whole numbers 0-4: the execution and the texture of the cast foundation (0 - as the pole has it)" );
    }
}

void suspension_guy( suspension_reader &Suspension ) {
    if( pole_guy guy; Suspension.entry.guys.size() < kGuysMax && parse_guy( Suspension.list, guy ) ) { Suspension.entry.guys.push_back( guy ); }
    else { Suspension.fail( std::string( guy_error ) ); }
}

void suspension_stay_hole( suspension_reader &Suspension ) {
    auto const &list { Suspension.list };
    double hole { 0.0 };
    if( list.size() == 1 && to_number( list[ 0 ], hole ) && hole >= 0.0 && hole <= 50.0 ) { Suspension.entry.stay_hole = static_cast<int>( hole ); }
    else { Suspension.reader.report( Suspension.entry.name, "\"stay_hole\" needs one number: the hole of the stay end the pin goes through, from the eye, from 1" ); Suspension.entry.stay_hole = 0; Suspension.good = false; }
}

void suspension_cord_band( suspension_reader &Suspension ) {
    auto &entry { Suspension.entry };
    auto const &list { Suspension.list };
    if( list.size() == 2 && to_number( list[ 1 ], entry.cord_band_at ) && std::abs( entry.cord_band_at ) <= 3.0 + 1e-9 ) { entry.cord_band = list[ 0 ]; }
    else { Suspension.reader.report( entry.name, "\"cord_band\" needs a part and a number from -3 to 3: the band on the strut the cord goes to and its distance from the head clamp (+ towards the pole), metres" ); entry.cord_band.clear(); Suspension.good = false; }
}

void suspension_spread( suspension_reader &Suspension ) {
    auto &entry { Suspension.entry };
    auto const &list { Suspension.list };
    if( list.size() == 3 && to_number( list[ 0 ], entry.spread[ 0 ] ) && to_number( list[ 1 ], entry.spread[ 1 ] ) && to_number( list[ 2 ], entry.spread[ 2 ] ) ) { entry.has_spread = true; }
    else { Suspension.fail( "\"spread\" needs three numbers: the point on the console in the plane of the cantilever" ); }
}

void suspension_pole( suspension_reader &Suspension ) {
    auto &entry { Suspension.entry };
    auto const &list { Suspension.list };
    if( list.size() == 4 && to_number( list[ 1 ], entry.pole[ 0 ] ) && to_number( list[ 2 ], entry.pole[ 1 ] ) && to_number( list[ 3 ], entry.pole[ 2 ] ) ) {
        entry.pole_type = list[ 0 ];
        entry.has_pole = true;
    }
    else { Suspension.fail( "\"pole\" needs a pole type and three numbers: the pole axis at the rail head in scenery coordinates" ); }
}

constexpr auto kSuspensionKeys { std::to_array<key_reader<suspension_reader>>( {
    { "support", []( suspension_reader &Suspension ) { suspension_name( Suspension, Suspension.entry.support, "\"support\" needs exactly one node name" ); } },
    { "scheme", suspension_scheme },
    { "messenger", []( suspension_reader &Suspension ) { Suspension.entry.messenger.insert( Suspension.entry.messenger.end(), Suspension.list.begin(), Suspension.list.end() ); } },
    { "contact", []( suspension_reader &Suspension ) { Suspension.entry.contact.insert( Suspension.entry.contact.end(), Suspension.list.begin(), Suspension.list.end() ); } },
    { "insulators", []( suspension_reader &Suspension ) { suspension_name( Suspension, Suspension.entry.insulators, "\"insulators\" needs exactly one set name" ); } },
    { "override", suspension_override },
    { "skin", []( suspension_reader &Suspension ) { suspension_name( Suspension, Suspension.entry.skin, "\"skin\" needs exactly one texture name" ); } },
    { "pole_skin", []( suspension_reader &Suspension ) { suspension_name( Suspension, Suspension.entry.pole_skin, "\"pole_skin\" needs exactly one texture name" ); } },
    { "at", suspension_point },
    { "attach", suspension_point },
    { "rope", suspension_point },
    { "shared_pole", []( suspension_reader &Suspension ) { suspension_flag( Suspension, Suspension.entry.shared_pole, "\"shared_pole\" takes no values" ); } },
    { "above_pole", []( suspension_reader &Suspension ) { suspension_flag( Suspension, Suspension.entry.above_pole, "\"above_pole\" takes no values" ); } },
    { "no_y", []( suspension_reader &Suspension ) { suspension_flag( Suspension, Suspension.entry.no_y, "\"no_y\" takes no values" ); } },
    { "clamp_only", []( suspension_reader &Suspension ) { suspension_flag( Suspension, Suspension.entry.clamp_only, "\"clamp_only\" takes no values" ); } },
    { "arrester", suspension_arrester },
    { "dismantled", suspension_dismantled },
    { "dismantled_steady", suspension_dismantled_steady },
    { "dismantled_insulators", suspension_dismantled_insulators },
    { "dismantled_turn", suspension_dismantled_turn },
    { "dismantled_tilt", suspension_dismantled_tilt },
    { "sign", suspension_sign },
    { "sign2", suspension_sign2 },
    { "arrester_lead_at", suspension_arrester_lead_at },
    { "arrester_earth_at", suspension_arrester_earth_at },
    { "arrester_away", []( suspension_reader &Suspension ) { suspension_flag( Suspension, Suspension.entry.arrester_away, "\"arrester_away\" takes no values" ); } },
    { "lean", []( suspension_reader &Suspension ) { suspension_number( Suspension, Suspension.entry.lean, []( double const Value ) { return std::abs( Value ) <= 10.0; }, "\"lean\" needs one number of degrees, up to 10", 0.0 ); } },
    { "pole_lift", []( suspension_reader &Suspension ) { suspension_number( Suspension, Suspension.entry.pole_lift, []( double const Value ) { return std::abs( Value ) <= kPoleLiftMax; }, "\"pole_lift\" needs one number of metres, up to 3: the pole raised (+) or lowered (-) against the rail head", 0.0 ); } },
    { "foundation", suspension_foundation },
    { "foundation_lift", []( suspension_reader &Suspension ) { suspension_number( Suspension, Suspension.entry.foundation_lift, []( double const Value ) { return std::abs( Value ) <= kPoleLiftMax; }, "\"foundation_lift\" needs one number of metres, up to 3: the cast foundation raised (+) or lowered (-) against the pole", 0.0 ); } },
    { "number", []( suspension_reader &Suspension ) { if( false == parse_pole_number( Suspension.list, Suspension.entry.number ) ) { Suspension.fail( R"("number" needs the km of the line (0-9999) and the number of the support on it (1-999), then optionally "manual")" ); } } },
    { "guy", suspension_guy },
    { "pull_from", []( suspension_reader &Suspension ) { suspension_name( Suspension, Suspension.entry.pull_from, "\"pull_from\" needs exactly one name: the pull-off on the next track this one goes on from" ); } },
    { "stay_shift", []( suspension_reader &Suspension ) { suspension_number( Suspension, Suspension.entry.stay_shift, []( double const Value ) { return std::abs( Value ) <= 2.5 + 1e-9; }, "\"stay_shift\" needs one number from -2.5 to 2.5: the top mount moved up (+) or down (-), metres", 0.0 ); } },
    { "strut_shift", []( suspension_reader &Suspension ) { suspension_number( Suspension, Suspension.entry.strut_shift, []( double const Value ) { return std::abs( Value ) <= 2.5 + 1e-9; }, "\"strut_shift\" needs one number from -2.5 to 2.5: the bottom (strut) mount moved up (+) or down (-), metres", 0.0 ); } },
    { "stay_gap", []( suspension_reader &Suspension ) { suspension_number( Suspension, Suspension.entry.stay_gap, []( double const Value ) { return Value >= 0.0 && Value <= 2.5 + 1e-9; }, "\"stay_gap\" needs one number from 0 to 2.5: the stay clamp from the head clamp along the strut, metres", 0.0 ); } },
    { "arms_spread", []( suspension_reader &Suspension ) { suspension_number( Suspension, Suspension.entry.arms_spread, []( double const Value ) { return Value >= 0.0 && Value <= 2.5 + 1e-9; }, "\"arms_spread\" needs one number from 0 to 2.5: half the spacing of the arms of the set along the track, metres", 0.0 ); } },
    { "stay_hole", suspension_stay_hole },
    { "cord_band", suspension_cord_band },
    { "cord_shift", []( suspension_reader &Suspension ) { suspension_number( Suspension, Suspension.entry.cord_shift, []( double const Value ) { return std::abs( Value ) <= 2.5 + 1e-9; }, "\"cord_shift\" needs one number from -2.5 to 2.5: the cord clamp moved along the steady arm tube, towards the pole (+), metres", 0.0 ); } },
    { "rope_shift", []( suspension_reader &Suspension ) { suspension_number( Suspension, Suspension.entry.rope_shift, []( double const Value ) { return std::abs( Value ) <= 2.5 + 1e-9; }, "\"rope_shift\" needs one number from -2.5 to 2.5: the messenger moved along the cantilever, towards the pole (+), metres", 0.0 ); } },
    { "turn_by_hand", []( suspension_reader &Suspension ) { suspension_number( Suspension, Suspension.entry.turn_by_hand, []( double const Value ) { return std::abs( Value ) <= 30.0 + 1e-9; }, "\"turn_by_hand\" needs one number of degrees, up to 30: the cantilever turned on its hinge", 0.0 ); } },
    { "spread", suspension_spread },
    { "umbrella", []( suspension_reader &Suspension ) { suspension_name( Suspension, Suspension.entry.umbrella, "\"umbrella\" needs exactly one name" ); } },
    { "pole", suspension_pole },
} ) };

// entry with its points given directly: the support and the spans are not needed, but the points have to be complete
void check_explicit_points( suspension_reader &Suspension ) {
    auto const &entry { Suspension.entry };
    if( entry.clamp_only ) {
        if( false == entry.has_at || entry.has_attach || entry.has_pole || entry.card != 0 ) { Suspension.fail( R"("clamp_only" needs "at", without "attach", "pole" and "scheme")" ); }
        return;
    }
    if( false == entry.has_at || false == ( entry.has_attach || entry.has_pole ) ) { Suspension.fail( R"(explicit points need "at" and either "attach" or "pole")" ); }
    if( entry.has_attach && entry.has_pole ) { Suspension.fail( R"("attach" and "pole" can't be used together)" ); }
    if( entry.card == 0 ) { Suspension.fail( "explicit points need a \"scheme\"" ); }
    if( false == entry.umbrella.empty() && false == entry.has_pole ) { Suspension.fail( R"("umbrella" needs a "pole")" ); }
    if( entry.shared_pole && false == entry.has_pole ) { Suspension.fail( R"("shared_pole" needs a "pole")" ); }
    if( entry.has_spread && false == entry.has_pole ) { Suspension.fail( R"("spread" needs a "pole")" ); }
}

void check_suspension( suspension_reader &Suspension, std::set<std::string, std::less<>> &Names ) {
    auto &entry { Suspension.entry };
    if( entry.has_at || entry.has_attach || entry.has_rope || entry.has_pole || entry.clamp_only ) { check_explicit_points( Suspension ); }
    else {
        if( entry.support.empty() ) { Suspension.fail( "missing \"support\"" ); }
        if( entry.messenger.empty() && entry.contact.empty() ) { Suspension.fail( R"(no spans listed under "messenger" or "contact")" ); }
    }
    if( entry.messenger.size() > 2 ) { Suspension.fail( "more than two spans listed under \"messenger\"" ); }
    if( entry.name.empty() || entry.name == "none" ) { entry.name.clear(); }
    else if( false == Names.insert( entry.name ).second ) { Suspension.fail( "duplicate suspension name" ); }
}

void parse_suspension( entry_reader &Reader, suspension &Entry, bool Good, std::set<std::string, std::less<>> &Names, suspension_file &Output ) {
    // content of an entry up to endsuspension; without endsuspension this entry is lost, and the next one is read as usual
    suspension_reader context { Reader, Entry, Good };
    bool closed { false };
    while( Reader.next_key( "endsuspension", context.key, closed ) ) {
        if( false == is_keyword( context.key ) ) {
            context.fail( "unexpected token \"" + context.key + "\"" );
            continue;
        }
        context.list = Reader.values();
        read_listed_key( kSuspensionKeys, context.key, context );
    }
    if( false == closed ) { context.fail( "missing \"endsuspension\"" ); }
    if( Good ) { check_suspension( context, Names ); }
    if( Good ) { Output.entries.push_back( Entry ); }
}

// entry "node <range> <range> <name> <kind> ...", read after the word node
void parse_node( entry_reader &Reader, std::set<std::string, std::less<>> &Names, suspension_file &Output ) {
    auto const &tokens { Reader.tokens };
    auto const index { Reader.index };
    suspension entry;
    auto const good { to_number( tokens[ index ], entry.range_max ) && to_number( tokens[ index + 1 ], entry.range_min ) };
    entry.name = tokens[ index + 2 ];
    auto const &type { tokens[ index + 3 ] };
    Reader.index += 4;
    if( false == good ) { Reader.report( entry.name, "visibility range isn't a number" ); }
    if( type == "chain" ) { parse_chain( Reader, entry, good, Output ); }
    else if( type == "gantry" ) { parse_gantry( Reader, entry, good, Output ); }
    else if( type == "disconnector" ) { parse_disconnector( Reader, entry, good, Output ); }
    else if( type == "substation" ) { parse_substation( Reader, entry, good, Output ); }
    else if( type == "earthing" ) { parse_earthing( Reader, entry, good, Output ); }
    else if( type == "anchor" ) { parse_anchor( Reader, entry, good, Output ); }
    else if( type != "suspension" ) {
        // another kind of entry: a single message and all of its content skipped, up to the next entry
        Reader.report( entry.name, "node type \"" + type + "\" isn't supported in a catenary file" );
        while( Reader.index < Reader.count && tokens[ Reader.index ] != "node" ) { ++Reader.index; }
    }
    else { parse_suspension( Reader, entry, good, Names, Output ); }
}

} // namespace

void parse_suspensions( std::vector<std::string> const &Tokens, std::string const &Source, suspension_file &Output, std::vector<std::string> &Errors, bool const References ) {

    entry_reader reader { Tokens, Source, Errors };
    std::set<std::string, std::less<>> names;
    while( reader.index < reader.count ) {
        auto const &token { Tokens[ reader.index++ ] };
        if( token == "skin" ) {
            // default texture for the whole file
            if( reader.index < reader.count ) { Output.skin = Tokens[ reader.index++ ]; }
            else { reader.report( "", "\"skin\" without a texture name" ); }
            continue;
        }
        if( token != "node" ) {
            reader.report( "", "unexpected token \"" + token + "\"" );
            continue;
        }
        if( reader.index + 4 > reader.count ) { reader.report( "", "incomplete \"node\" entry at the end of the file" ); break; }
        parse_node( reader, names, Output );
    }
    if( References ) { check_chain_references( Output, Source, Errors ); }
}

// the chains name suspensions of the same file: missing names are an error of the whole chain
void check_chain_references( suspension_file &File, std::string const &Source, std::vector<std::string> &Errors ) {
    for( auto chain { File.chains.begin() }; chain != File.chains.end(); ) {
        std::string missing;
        for( auto const &name : chain->suspensions ) {
            if( std::ranges::none_of( File.entries, [ &name ]( suspension const &Entry ) { return Entry.name == name; } ) ) { missing = name; break; }
        }
        if( missing.empty() ) { ++chain; continue; }
        Errors.push_back( "Bad catenary file \"" + Source + "\", suspension \"" + chain->name + "\": chain refers to suspension \"" + missing + "\" which isn't in the file; the chain is left out" );
        chain = File.chains.erase( chain );
    }
}

namespace {

// number with Precision digits after the point
std::string fixed_number( double const Value, int const Precision ) {
    std::ostringstream stream;
    stream.imbue( std::locale::classic() );
    stream.setf( std::ios::fixed );
    stream.precision( Precision );
    stream << Value;
    return stream.str();
}

// number in the default form of a stream, with a point
std::string plain_number( double const Value ) {
    std::ostringstream stream;
    stream.imbue( std::locale::classic() );
    stream << Value;
    return stream.str();
}

std::string fixed_point( std::array<double, 3> const &Point ) { return fixed_number( Point[ 0 ], 3 ) + " " + fixed_number( Point[ 1 ], 3 ) + " " + fixed_number( Point[ 2 ], 3 ); }

std::string joined_names( std::vector<std::string> const &Names ) { std::string list; for( auto const &name : Names ) { list += " " + name; } return list; }

// structure of a suspension: support, card, spans, insulators, parts and textures
std::string written_suspension_parts( suspension const &Entry ) {
    std::string text;
    if( false == Entry.support.empty() ) { text += " support " + Entry.support; }
    if( Entry.card != 0 ) { text += std::format( " scheme {} {}", Entry.card, Entry.execution ); }
    if( false == Entry.messenger.empty() ) { text += " messenger" + joined_names( Entry.messenger ); }
    if( false == Entry.contact.empty() ) { text += " contact" + joined_names( Entry.contact ); }
    if( false == Entry.insulators.empty() ) { text += " insulators " + Entry.insulators; }
    for( auto const &[ overrideRole, overridePart ] : Entry.overrides ) { text += " override " + overrideRole + " " + overridePart; }
    if( false == Entry.skin.empty() ) { text += " skin " + Entry.skin; }
    if( false == Entry.pole_skin.empty() ) { text += " pole_skin " + Entry.pole_skin; }
    return text;
}

// points given directly, the mast and its variants
std::string written_suspension_points( suspension const &Entry ) {
    std::string text;
    if( Entry.has_at ) { text += " at " + fixed_point( Entry.at ); }
    if( Entry.has_rope ) { text += " rope " + fixed_point( Entry.rope ); }
    if( Entry.has_attach ) { text += " attach " + fixed_point( Entry.attach ); }
    if( Entry.has_pole ) { text += " pole " + Entry.pole_type + " " + fixed_point( Entry.pole ); }
    if( false == Entry.umbrella.empty() ) { text += " umbrella " + Entry.umbrella; }
    if( Entry.has_spread ) { text += " spread " + fixed_point( Entry.spread ); }
    if( Entry.shared_pole ) { text += " shared_pole"; }
    if( Entry.above_pole ) { text += " above_pole"; }
    if( Entry.no_y ) { text += " no_y"; }
    return text;
}

// shifts of the mountings, rotation, lean and lift of the mast
std::string written_suspension_shifts( suspension const &Entry ) {
    std::string text;
    if( Entry.stay_shift != 0.0 ) { text += " stay_shift " + fixed_number( Entry.stay_shift, 3 ); }
    if( Entry.strut_shift != 0.0 ) { text += " strut_shift " + fixed_number( Entry.strut_shift, 3 ); }
    if( Entry.turn_by_hand != 0.0 ) { text += " turn_by_hand " + fixed_number( Entry.turn_by_hand, 2 ); }
    if( Entry.lean != 0.0 ) { text += " lean " + fixed_number( Entry.lean, 2 ); }
    if( Entry.pole_lift != 0.0 ) { text += " pole_lift " + fixed_number( Entry.pole_lift, 3 ); }
    text += write_pole_number( Entry.number );
    return text;
}

std::string written_suspension_arrester( suspension const &Entry ) {
    if( false == Entry.arrester ) { return {}; }
    std::string text { " arrester " + fixed_number( Entry.arrester_drop, 2 ) + ( Entry.arrester_away ? " arrester_away" : "" ) };
    if( Entry.arrester_earth ) { text += " arrester_earth_at " + fixed_number( Entry.arrester_earth_at, 2 ); }
    if( Entry.arrester_lead_at != 1.0 ) { text += " arrester_lead_at " + fixed_number( Entry.arrester_lead_at, 2 ); }
    return text;
}

// state of the dismantling
std::string written_suspension_dismantled( suspension const &Entry ) {
    std::string text;
    if( Entry.dismantled >= 0 ) { text += std::string( " dismantled " ) + dismantled_name( Entry.dismantled ); }
    if( Entry.dismantled_steady >= 0 ) { text += Entry.dismantled_steady == 1 ? " dismantled_steady off" : " dismantled_steady hang"; }
    if( Entry.dismantled_insulators > 0 ) {
        if( Entry.dismantled_insulators == 1 ) { text += " dismantled_insulators strut"; }
        else if( Entry.dismantled_insulators == 2 ) { text += " dismantled_insulators stay"; }
        else { text += " dismantled_insulators both"; }
    }
    if( Entry.has_dismantled_turn ) { text += " dismantled_turn " + fixed_number( Entry.dismantled_turn, 1 ); }
    if( Entry.has_dismantled_tilt ) { text += " dismantled_tilt " + fixed_number( Entry.dismantled_tilt, 1 ); }
    return text;
}

// adjustment of the parts of the cantilever, the next stay and the sign
std::string written_suspension_fitting( suspension const &Entry ) {
    std::string text;
    if( Entry.stay_gap != 0.0 ) { text += " stay_gap " + fixed_number( Entry.stay_gap, 3 ); }
    if( Entry.arms_spread != 0.0 ) { text += " arms_spread " + fixed_number( Entry.arms_spread, 3 ); }
    if( Entry.rope_shift != 0.0 ) { text += " rope_shift " + fixed_number( Entry.rope_shift, 3 ); }
    if( Entry.cord_shift != 0.0 ) { text += " cord_shift " + fixed_number( Entry.cord_shift, 3 ); }
    if( Entry.stay_hole != 0 ) { text += std::format( " stay_hole {}", Entry.stay_hole ); }
    if( false == Entry.cord_band.empty() ) { text += " cord_band " + Entry.cord_band + " " + fixed_number( Entry.cord_band_at, 3 ); }
    if( false == Entry.pull_from.empty() ) { text += " pull_from " + Entry.pull_from; }
    if( false == Entry.sign.empty() ) {
        text += std::format( " sign {}", Entry.sign );
        if( Entry.sign_skin > 1 ) { text += std::format( " {}", Entry.sign_skin ); }
        if( Entry.sign_back ) { text += " back"; }
        if( Entry.sign_above ) { text += " above"; }
    }
    if( false == Entry.sign2.empty() ) {
        text += std::format( " sign2 {}", Entry.sign2 );
        if( Entry.sign2_skin > 1 ) { text += std::format( " {}", Entry.sign2_skin ); }
        if( Entry.sign2_above ) { text += " above"; }
    }
    return text;
}

} // namespace

std::string write_suspension( suspension const &Entry ) {

    std::string text { "node " + fixed_number( Entry.range_max, 0 ) + " " + fixed_number( Entry.range_min, 0 ) + " " + ( Entry.name.empty() ? std::string( "none" ) : Entry.name ) + " suspension" };
    text += written_suspension_parts( Entry );
    text += written_suspension_points( Entry );
    text += written_suspension_shifts( Entry );
    text += write_guys( Entry.guys );
    text += write_foundation( Entry.foundation_variant, Entry.foundation_skin );
    if( Entry.foundation_lift != 0.0 ) { text += " foundation_lift " + fixed_number( Entry.foundation_lift, 3 ); }
    text += written_suspension_arrester( Entry );
    text += written_suspension_dismantled( Entry );
    text += written_suspension_fitting( Entry );
    if( Entry.clamp_only ) { text += " clamp_only"; }
    return text + " endsuspension";
}

std::string const &messenger_holder( chain const &Chain, std::string const &Listed ) {
    for( auto const &[ wireName, holderName ] : Chain.messenger_from ) {
        if( wireName == Listed && false == holderName.empty() ) { return holderName; }
    }
    return Listed;
}

namespace {

// midpoint anchoring of a chain: device, heights, state, texture and the ground under the remaining rope
std::string written_chain_middle( chain const &Entry ) {
    if( Entry.middle.empty() ) { return {}; }
    std::string text { " middle " + Entry.middle + ( Entry.middle_device != "0406" ? " middle_device " + Entry.middle_device : std::string() ) };
    if( Entry.middle_heights[ 0 ] > 0.0 || Entry.middle_heights[ 1 ] > 0.0 ) { text += " middle_height " + plain_number( Entry.middle_heights[ 0 ] ) + " " + plain_number( Entry.middle_heights[ 1 ] ); }
    if( Entry.middle_dismantled >= 0 ) { text += " middle_dismantled " + anchor_wreck_name( Entry.middle_dismantled ); }
    if( false == Entry.middle_skin.empty() ) { text += " middle_skin " + Entry.middle_skin; }
    if( Entry.middle_ground[ 0 ].empty() && Entry.middle_ground[ 1 ].empty() ) { return text; }
    text += " middle_ground";
    for( auto const &side : Entry.middle_ground ) {
        text += std::format( " {}", side.size() );
        for( auto const height : side ) { text += " " + plain_number( height ); }
    }
    return text;
}

// insulated sections at the ends of a chain
std::string written_chain_isolated( chain const &Entry ) {
    std::string text;
    for( auto const end : { 0, 1 } ) {
        if( false == Entry.isolated[ end ] ) { continue; }
        text += end == 0 ? " isolated start" : " isolated end";
        if( Entry.isolated_at[ end ] >= 0.0 ) { text += " at " + plain_number( std::round( Entry.isolated_at[ end ] * 100.0 ) / 100.0 ); }
        if( Entry.isolated_hidden[ end ] ) { text += " hidden"; }
    }
    return text;
}

std::string written_chain_insulators( chain const &Entry ) {
    std::string text;
    for( auto const &insulator : Entry.insulators ) {
        text += " insulator " + insulator.after + " " + insulator.kind + " " + ( insulator.power.empty() ? std::string( "-" ) : insulator.power );
        if( insulator.at >= 0.0 ) { text += " at " + plain_number( std::round( insulator.at * 100.0 ) / 100.0 ); }
        if( false == insulator.skin.empty() ) { text += " skin " + insulator.skin; }
        if( false == insulator.name.empty() ) { text += " name " + insulator.name; }
    }
    return text;
}

std::string written_chain_wires( chain const &Entry ) {
    std::string text;
    for( auto const &[ listed, messenger ] : Entry.free_wires ) { text += std::format( " free {} {}", listed, messenger ? "messenger" : "contact" ); }
    for( auto const &pair : Entry.pairs ) { text += std::format( " pair {} {} {}", pair.number, pair.end ? "end" : "start", pair.from ); }
    for( std::size_t end = 0; end < 2; ++end ) {
        if( auto const &met { Entry.section_break[ end ] }; false == met.pole.empty() ) { text += std::format( " section_break {} {} {}", end == 0 ? "start" : "end", met.pole, met.other ); }
    }
    return text;
}

std::string written_chain_connections( chain const &Entry ) {
    std::string text;
    for( auto const &connection : Entry.connections ) {
        text += " connection " + connection.after + " " + connection.card + " " + connection.other;
        if( connection.at >= 0.0 ) { text += " at " + plain_number( std::round( connection.at * 100.0 ) / 100.0 ); }
    }
    return text;
}

} // namespace

std::string write_chain( chain const &Entry ) {

    std::string text { "node " + plain_number( Entry.range_max ) + " " + plain_number( Entry.range_min ) + " " + ( Entry.name.empty() ? std::string( "none" ) : Entry.name ) + " chain" };
    text += " power " + Entry.power + " voltage " + plain_number( Entry.voltage ) + " current " + plain_number( Entry.current ) + " resistivity " + plain_number( Entry.resistivity );
    text += std::format( " material {} thickness {} state {}", Entry.material, plain_number( Entry.thickness ), Entry.state );
    if( false == Entry.type.empty() ) { text += " type " + Entry.type; }
    text += " hangers " + plain_number( Entry.hangers[ 0 ] ) + " " + plain_number( Entry.hangers[ 1 ] ) + " " + plain_number( Entry.hangers[ 2 ] ) + " " + plain_number( Entry.hangers[ 3 ] );
    if( false == Entry.parallel.empty() ) { text += " parallel " + Entry.parallel; }
    if( false == Entry.anchor_start.empty() ) { text += " anchor_start " + Entry.anchor_start; }
    if( false == Entry.anchor_end.empty() ) { text += " anchor_end " + Entry.anchor_end; }
    if( false == Entry.anchor_start_contact.empty() ) { text += " anchor_start_contact " + Entry.anchor_start_contact; }
    if( false == Entry.anchor_end_contact.empty() ) { text += " anchor_end_contact " + Entry.anchor_end_contact; }
    if( Entry.dismantled > 0 ) { text += std::string( " dismantled " ) + dismantled_name( Entry.dismantled ); }
    if( Entry.dismantled == 5 && false == Entry.dismantled_hangers ) { text += " dismantled_hangers off"; }
    text += written_chain_middle( Entry );
    for( auto const &[ wireName, holderName ] : Entry.messenger_from ) { text += " messenger_from " + wireName + " " + holderName; }
    for( auto const &listed : Entry.second_net ) { text += " second_net " + listed; }
    text += written_chain_isolated( Entry );
    for( auto const &[ name, on ] : Entry.shared ) { text += std::format( " shared {}{}", name, on ? " on" : " off" ); }
    text += written_chain_insulators( Entry );
    text += written_chain_connections( Entry );
    text += written_chain_wires( Entry );
    text += " suspensions";
    for( auto const &name : Entry.suspensions ) { text += " " + name; }
    return text + " endchain";
}

char const *dismantled_name( int const State ) {
    switch( State ) {
    case 1: return "wires";
    case 2: return "looted";
    case 3: return "poles";
    case 4: return "construction";
    case 5: return "messenger_only";
    case 6: return "bare";
    default: return "intact";
    }
}

int dismantled_of( std::string_view const Name ) {
    if( Name == "intact" ) { return 0; }
    if( Name == "wires" ) { return 1; }
    if( Name == "looted" ) { return 2; }
    if( Name == "construction" ) { return 4; }
    if( Name == "messenger_only" ) { return 5; }
    if( Name == "bare" ) { return 6; }
    return Name == "poles" ? 3 : -1;
}

namespace {
constexpr std::array<char const *, 6> kAnchorWrecks { "intact", "cut", "looted", "gone", "construction", "working" };
}

std::string anchor_wreck_name( int const State ) {
    return ( State >= 0 && State < static_cast<int>( kAnchorWrecks.size() ) ) ? kAnchorWrecks[ State ] : kAnchorWrecks[ 0 ];
}

int anchor_wreck_of( std::string const &Name ) {
    auto const found { std::ranges::find( kAnchorWrecks, Name ) };
    return found == kAnchorWrecks.end() ? -1 : static_cast<int>( found - kAnchorWrecks.begin() );
}

char const *disconnector_state_name( int const State ) {
    switch( State ) {
        case 1: return "open";
        case 2: return "earthed";
        default: return "closed";
    }
}

std::string write_disconnector( disconnector const &Entry ) {
    auto const number = []( double const Value ) {
        std::ostringstream stream;
        stream.imbue( std::locale::classic() );
        stream << Value;
        return stream.str();
    };
    std::string text { "node " + number( Entry.range_max ) + " " + number( Entry.range_min ) + " " + ( Entry.name.empty() ? std::string( "none" ) : Entry.name ) + " disconnector" };
    if( false == Entry.number.empty() ) { text += " number " + Entry.number; }
    text += std::string( " state " ) + disconnector_state_name( Entry.state );
    text += " from " + Entry.from_chain + " " + Entry.from_point + " to " + Entry.to_chain + " " + Entry.to_point;
    if( false == Entry.card.empty() ) { text += " card " + Entry.card; }
    if( false == Entry.on.empty() ) { text += " on " + Entry.on; }
    if( Entry.height > 0.0 ) { text += " height " + number( Entry.height ); }
    if( Entry.from_at != 1.5 ) { text += " from_at " + number( Entry.from_at ); }
    if( Entry.to_at != 1.5 ) { text += " to_at " + number( Entry.to_at ); }
    if( Entry.other_side ) { text += " other_side"; }
    if( false == Entry.drive.empty() ) { text += " drive " + Entry.drive; }
    return text + " enddisconnector";
}

std::string write_substation( substation const &Entry ) {
    auto const number = []( double const Value ) {
        std::ostringstream stream;
        stream.imbue( std::locale::classic() );
        stream << Value;
        return stream.str();
    };
    std::string text { "node " + number( Entry.range_max ) + " " + number( Entry.range_min ) + " " + ( Entry.name.empty() ? std::string( "none" ) : Entry.name ) + " substation" };
    if( Entry.cabin ) { text += " cabin"; }
    text += " at " + fixed_point( Entry.at );
    if( false == Entry.cabin ) {
        text += " voltage " + number( Entry.voltage ) + " internal " + number( Entry.internal );
        if( Entry.recuperation ) { text += " recuperation"; }
    }
    for( auto const &outlet : Entry.outlets ) {
        text += " outlet " + outlet.name;
        if( false == outlet.disconnector.empty() ) { text += " disconnector " + outlet.disconnector; }
        if( outlet.trip > 0.0 ) { text += " trip " + number( outlet.trip ); }
        if( outlet.reclose != 1.0 ) { text += " reclose " + number( outlet.reclose ); }
        if( outlet.repeat != 3 ) { text += std::format( " repeat {}", outlet.repeat ); }
        if( outlet.lockout != 60.0 ) { text += " lockout " + number( outlet.lockout ); }
        if( false == outlet.partner.empty() ) { text += " partner " + outlet.partner; }
    }
    return text + " endsubstation";
}

namespace {

// settings of a holder of the earthing other than the default ones
std::string written_holder( earthing_holder const &Holder ) {
    std::string text { " holder " + Holder.pole };
    if( Holder.arm ) { text += " arm"; }
    if( Holder.longer ) { text += " long"; }
    if( Holder.away ) { text += " away"; }
    if( Holder.raise != 0.0 ) { text += " raise " + plain_number( std::round( Holder.raise * 1000.0 ) / 1000.0 ); }
    if( Holder.shift != 0.0 ) { text += " shift " + plain_number( std::round( Holder.shift * 1000.0 ) / 1000.0 ); }
    if( Holder.nojumper ) { text += " nojumper"; }
    if( Holder.bare ) { text += " bare"; }
    if( Holder.jumper_shift != 0.0 ) { text += " jumper_shift " + plain_number( std::round( Holder.jumper_shift * 1000.0 ) / 1000.0 ); }
    if( Holder.limiter != 0 ) { text += Holder.limiter == 1 ? " limiter near" : " limiter far"; }
    if( false == Holder.feeder_arm.empty() ) { text += " feeder_arm " + Holder.feeder_arm; }
    if( false == Holder.lpn_model.empty() ) { text += " lpn_model " + Holder.lpn_model; }
    if( false == Holder.skin.empty() ) { text += " holder_skin " + Holder.skin; }
    if( Holder.fresh ) { text += " new"; }
    return text;
}

} // namespace

std::string write_earthing( earthing const &Entry ) {

    std::string text { "node " + plain_number( Entry.range_max ) + " " + plain_number( Entry.range_min ) + " " + ( Entry.name.empty() ? std::string( "none" ) : Entry.name ) + " earthing" };
    if( false == Entry.skin.empty() ) { text += " skin " + Entry.skin; }
    if( false == Entry.line.empty() ) { text += " line " + Entry.line; }
    if( Entry.wires >= 0 && Entry.wires < 4 ) { text += std::string { " wires " } + kEarthingWires[ static_cast<std::size_t>( Entry.wires ) ]; }
    if( Entry.section() ) {
        text += " from " + Entry.from + " to " + Entry.to;
        if( false == Entry.start.empty() ) { text += " start " + Entry.start; }
        if( false == Entry.end.empty() ) { text += " end " + Entry.end; }
    }
    else {
        text += " poles";
        for( auto const &name : Entry.poles ) { text += " " + name; }
    }
    for( auto const &holder : Entry.holders ) {
        if( holder.plain() ) { continue; }
        text += written_holder( holder );
    }
    return text + " endearthing";
}

std::string write_gantry( gantry const &Entry ) {

    auto const number = []( double const Value, int const Precision ) {
        std::ostringstream stream;
        stream.imbue( std::locale::classic() );
        stream.setf( std::ios::fixed );
        stream.precision( Precision );
        stream << Value;
        return stream.str();
    };
    std::string text { "node " + number( Entry.range_max, 0 ) + " " + number( Entry.range_min, 0 ) + " " + ( Entry.name.empty() ? std::string( "none" ) : Entry.name ) + " gantry" };
    text += std::format( " beam {} level {} side {}", Entry.beam, Entry.high ? "high" : "low", Entry.side );
    if( Entry.reversed ) { text += " reversed"; }
    if( false == Entry.skin.empty() ) { text += " skin " + Entry.skin; }
    for( int mast = 0; mast < 2; ++mast ) {
        // single element of a beam: the end of the cantilever beam in place of the second mast
        text += ( Entry.masts[ mast ].empty() ? std::string( " tip" ) : " mast " + Entry.masts[ mast ] ) + " " + number( Entry.points[ mast ][ 0 ], 3 ) + " " + number( Entry.points[ mast ][ 1 ], 3 ) + " " + number( Entry.points[ mast ][ 2 ], 3 );
    }
    // stays of the legs: " guy <h> ..." from write_guys with the number of the mast put after the word
    for( int mast = 0; mast < 2; ++mast ) {
        if( Entry.masts[ mast ].empty() ) { continue; }
        for( auto const &guy : Entry.guys[ static_cast<std::size_t>( mast ) ] ) {
            text += std::format( " guy {}{}", mast + 1, write_guys( { guy } ).substr( 4 ) );
        }
    }
    text += write_pole_number( Entry.number );
    return text + " endgantry";
}

namespace {

// what the anchor is put on: another pole or the mast of a gantry, and the file they are in
std::string write_anchor_hold( anchor const &Entry ) {
    std::string text;
    if( false == Entry.on.empty() ) { text += " on " + Entry.on; }
    if( false == Entry.gantry.empty() ) { text += std::format( " gantry {} {}", Entry.gantry, Entry.mast + 1 ); }
    if( false == Entry.file.empty() && false == text.empty() ) { text += " file " + Entry.file; }
    return text;
}

} // namespace

std::string write_anchor( anchor const &Entry ) {

    auto const number = []( double const Value, int const Precision ) {
        std::ostringstream stream;
        stream.imbue( std::locale::classic() );
        stream.setf( std::ios::fixed );
        stream.precision( Precision );
        stream << Value;
        return stream.str();
    };
    auto const point = [ & ]( std::array<double, 3> const &Point ) {
        return number( Point[ 0 ], 3 ) + " " + number( Point[ 1 ], 3 ) + " " + number( Point[ 2 ], 3 );
    };
    std::string text { "node " + number( Entry.range_max, 0 ) + " " + number( Entry.range_min, 0 ) + " " + ( Entry.name.empty() ? std::string( "none" ) : Entry.name ) + " anchor" };
    text += " device " + Entry.device;
    if( false == Entry.network.empty() ) { text += " network " + Entry.network; }
    text += " pole " + Entry.pole_type + " " + point( Entry.pole ) + write_anchor_hold( Entry );
    text += " toward " + point( Entry.toward ) + " distance " + number( Entry.distance, 1 );
    if( false == Entry.color.empty() ) { text += " color " + Entry.color; }
    if( false == Entry.top_color.empty() ) { text += " top_color " + Entry.top_color; }
    if( Entry.elongation != 0.0 ) { text += " elongation " + number( Entry.elongation, 3 ); }
    if( Entry.missing != 0 ) { text += std::format( " missing {}", Entry.missing ); }
    if( Entry.ground != -0.50 ) { text += " ground " + number( Entry.ground, 2 ); }
    if( Entry.height > 0.0 ) { text += " height " + number( Entry.height, 3 ); }
    if( Entry.rope_height > 0.0 ) { text += " rope_height " + number( Entry.rope_height, 3 ); }
    if( Entry.shift != 0.0 ) { text += " shift " + number( Entry.shift, 3 ); }
    if( false == Entry.insulators.empty() ) { text += " insulators " + Entry.insulators; }
    if( Entry.old_guide ) { text += " guide old"; }
    if( Entry.safety_up ) { text += " safety up"; }
    if( Entry.dismantled >= 0 ) { text += " dismantled " + anchor_wreck_name( Entry.dismantled ); }
    if( Entry.dismantled_weights == 1 ) { text += " dismantled_weights scattered"; }
    if( Entry.dismantled_weights == 2 ) { text += " dismantled_weights scrapped"; }
    if( Entry.dismantled_lift != 0.0 ) { text += " dismantled_lift " + number( Entry.dismantled_lift, 3 ); }
    if( false == Entry.skin.empty() ) { text += " skin " + Entry.skin; }
    if( Entry.pole_lift != 0.0 ) { text += " pole_lift " + number( Entry.pole_lift, 3 ); }
    text += write_pole_number( Entry.number );
    text += write_guys( Entry.guys );
    text += write_foundation( Entry.foundation_variant, Entry.foundation_skin );
    if( Entry.foundation_lift != 0.0 ) { text += " foundation_lift " + number( Entry.foundation_lift, 3 ); }
    if( false == Entry.limiter.empty() ) { text += " limiter " + Entry.limiter; }
    return text + " endanchor";
}

double support_data::half_width( double const Height ) const {
    if( height <= 0.0 ) { return 0.5 * width_base; }
    auto const t { std::clamp( Height / height, 0.0, 1.0 ) };
    return 0.5 * ( width_base + ( width_top - width_base ) * t );
}

namespace {

// "support <path of the model> {"; false if the line doesn't begin so
bool support_opening( std::string const &Line, std::string &Model ) {
    std::istringstream stream { Line };
    std::string keyword;
    std::string brace;
    stream >> keyword >> Model >> brace;
    if( keyword != "support" || Model.empty() || brace != "{" ) { return false; }
    return true;
}

// what a closed entry of a support lacks; empty - nothing
std::string support_problem( std::string const &Model, support_data const &Data ) {
    if( Data.type.empty() ) { return "support \"" + Model + R"(" has no "type")"; }
    if( Data.height <= 0.0 || Data.width_base <= 0.0 || Data.width_top <= 0.0 ) { return "support \"" + Model + "\" needs positive height, width_base and width_top"; }
    return {};
}

// "<key>: <value>" of an entry of a support; returns the message of an error, empty - the value accepted
std::string support_value( std::string const &Key, std::string const &Value, support_data &Data ) {
    if( Key == "type" ) { Data.type = Value; return {}; }
    if( Key != "height" && Key != "width_base" && Key != "width_top" ) { return "unknown key \"" + Key + "\""; }
    double number { 0.0 };
    if( false == to_number( Value, number ) ) { return "\"" + Key + "\" isn't a number"; }
    if( Key == "height" ) { Data.height = number; }
    else if( Key == "width_base" ) { Data.width_base = number; }
    else { Data.width_top = number; }
    return {};
}

} // namespace

bool support_registry::load( std::string const &Filename, std::vector<std::string> &Errors ) {

    std::ifstream file { Filename };
    if( !file ) { return false; }
    std::string line;
    std::string model;
    support_data data;
    bool inside { false };
    int linenumber { 0 };
    auto const report = [ & ]( std::string const &Reason ) {
        Errors.push_back( std::format( "Bad support registry \"{}\" (line {}): {}", Filename, linenumber, Reason ) );
    };
    while( std::getline( file, line ) ) {
        ++linenumber;
        if( auto const comment { line.find( "//" ) }; comment != std::string::npos ) { line.erase( comment ); }
        line = trim( line );
        if( line.empty() ) { continue; }
        if( false == inside ) {
            // support <path of the model> {
            if( false == support_opening( line, model ) ) { report( "expected: support <model path> {" ); continue; }
            data = support_data();
            inside = true;
            continue;
        }
        if( line == "}" ) {
            if( auto const problem { support_problem( model, data ) }; false == problem.empty() ) { report( problem ); }
            else { m_supports[ normalize_path( model ) ] = data; }
            inside = false;
            continue;
        }
        auto const colon { line.find( ':' ) };
        if( colon == std::string::npos ) { report( "expected: <key>: <value>" ); continue; }
        auto const key { trim( std::string_view( line ).substr( 0, colon ) ) };
        auto const value { trim( std::string_view( line ).substr( colon + 1 ) ) };
        if( auto const problem { support_value( key, value, data ) }; false == problem.empty() ) { report( problem ); }
    }
    if( inside ) { report( "support \"" + model + R"(" isn't closed with "}")" ); }
    return true;
}

support_data const *support_registry::find( std::string const &Model ) const {
    auto const lookup { m_supports.find( normalize_path( Model ) ) };
    return ( lookup != m_supports.end() ? &lookup->second : nullptr );
}

void
shift_suspensions( suspension_file &File, double const *Offset, double const Sign ) {
    if( Offset == nullptr ) { return; }
    auto const shift = [ & ]( std::array<double, 3> &Point ) { for( int i = 0; i < 3; ++i ) { Point[ i ] += Sign * Offset[ i ]; } };
    for( auto &entry : File.entries ) {
        shift( entry.at ); shift( entry.attach ); shift( entry.rope ); shift( entry.pole ); shift( entry.spread );
    }
    for( auto &anchor : File.anchors ) { shift( anchor.pole ); shift( anchor.toward ); }
    for( auto &gantry : File.gantries ) { shift( gantry.points[ 0 ] ); shift( gantry.points[ 1 ] ); }
    for( auto &station : File.substations ) { shift( station.at ); }
}

bool parse_pole_number( std::vector<std::string> const &List, pole_number &Number ) {
    if( List.size() < 2 || List.size() > 3 || ( List.size() == 3 && List[ 2 ] != "manual" ) ) { return false; }
    pole_number read;
    for( std::size_t k = 0; k < 2; ++k ) {
        auto const &text { List[ k ] };
        int value { 0 };
        auto const [ end, error ] { std::from_chars( text.data(), text.data() + text.size(), value ) };
        if( error != std::errc{} || end != text.data() + text.size() ) { return false; }
        ( k == 0 ? read.km : read.sequence ) = value;
    }
    if( read.km < 0 || read.km > kPoleNumberKmMax || read.sequence < 1 || read.sequence > kPoleNumberMax ) { return false; }
    read.manual = ( List.size() == 3 );
    Number = read;
    return true;
}

std::string write_pole_number( pole_number const &Number ) {
    if( false == Number.set() ) { return {}; }
    return std::format( " number {} {}{}", Number.km, Number.sequence, Number.manual ? " manual" : "" );
}

bool parse_guy( std::vector<std::string> const &Values, pole_guy &Guy ) {
    if( Values.size() != 6 ) { return false; }
    pole_guy guy;
    double load { 0.0 };
    double insulated { 0.0 };
    double point { 0.0 };
    if( false == to_number( Values[ 0 ], guy.heading ) || false == to_number( Values[ 1 ], guy.distance ) || false == to_number( Values[ 2 ], guy.height )
        || false == to_number( Values[ 3 ], load ) || false == to_number( Values[ 4 ], insulated ) || false == to_number( Values[ 5 ], point ) ) {
        return false;
    }
    if( guy.distance < 2.0 || guy.distance > 15.0 || std::abs( guy.height ) > kPoleLiftMax ) { return false; }
    if( load != 22.0 && load != 35.0 ) { return false; }
    if( insulated != 0.0 && insulated != 1.0 ) { return false; }
    if( point < 0.0 || point > 4.0 || point != std::floor( point ) ) { return false; }
    guy.heading = std::fmod( std::fmod( guy.heading, 360.0 ) + 360.0, 360.0 );
    guy.load = static_cast<int>( load );
    guy.insulated = ( insulated == 1.0 );
    guy.point = static_cast<int>( point );
    Guy = guy;
    return true;
}

bool parse_foundation( std::vector<std::string> const &Values, int &Variant, int &Skin ) {
    double variant { 0.0 };
    double skin { 0.0 };
    if( auto const whole = []( double const Value ) { return Value >= 0.0 && Value <= kFoundationVariants && std::abs( Value - std::round( Value ) ) < 1e-9; };
        Values.size() != 2 || false == to_number( Values[ 0 ], variant ) || false == to_number( Values[ 1 ], skin ) || false == whole( variant ) || false == whole( skin ) ) {
        Variant = 0;
        Skin = 0;
        return false;
    }
    Variant = static_cast<int>( std::lround( variant ) );
    Skin = static_cast<int>( std::lround( skin ) );
    return true;
}

std::string write_foundation( int const Variant, int const Skin ) {
    if( Variant == 0 && Skin == 0 ) { return {}; }
    return std::format( " foundation {} {}", Variant, Skin );
}

std::string write_guys( std::vector<pole_guy> const &Guys ) {
    auto const number = []( double const Value, int const Precision ) {
        std::ostringstream stream;
        stream.imbue( std::locale::classic() );
        stream.setf( std::ios::fixed );
        stream.precision( Precision );
        stream << Value;
        return stream.str();
    };
    std::string text;
    for( auto const &guy : Guys ) {
        text += std::format( " guy {} {} {} {}{}{}", number( guy.heading, 2 ), number( guy.distance, 3 ), number( guy.height, 3 ), guy.load, guy.insulated ? " 1 " : " 0 ", guy.point );
    }
    return text;
}

} // namespace catenary
