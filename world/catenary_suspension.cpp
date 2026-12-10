#include "world/catenary_suspension.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <format>
#include <fstream>
#include <locale>
#include <set>
#include <span>
#include <sstream>
#include <string_view>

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

// ścieżka modelu w postaci do porównań: małe litery, ukośniki w jedną stronę
std::string normalize_path( std::string Path ) {
    std::ranges::transform( Path, Path.begin(), []( unsigned char const Character ) { return static_cast<char>( Character == '\\' ? '/' : std::tolower( Character ) ); } );
    return Path;
}

// słowa kluczowe wewnątrz wpisu podwieszenia
bool is_keyword( std::string const &Token ) {
    static std::set<std::string, std::less<>> const keywords { "support", "scheme", "messenger", "contact", "insulators", "override", "skin", "at", "attach", "rope", "pole", "umbrella", "spread", "shared_pole", "endsuspension" };
    return keywords.contains( Token );
}

// słowa pliku podwieszeń czytane po kolei i błędy czytania
struct TokenReader {
    std::vector<std::string> const &tokens;
    std::string const &source;
    std::vector<std::string> &errors;
    std::size_t index { 0 };

    bool more() const { return index < tokens.size(); }
    void report( std::string_view const entry, std::string_view const reason ) const {
        auto const where { entry.empty() ? std::string {} : std::format( ", suspension \"{}\"", entry ) };
        errors.push_back( std::format( "Bad catenary file \"{}\"{}: {}", source, where, reason ) );
    }
    // wartości słowa kluczowego: kolejne słowa do następnego słowa kluczowego
    std::vector<std::string> values() {
        std::vector<std::string> list;
        while( more() && false == is_keyword( tokens[ index ] ) && tokens[ index ] != "node" ) { list.push_back( tokens[ index++ ] ); }
        return list;
    }
};

// treść jednego wpisu: słowa kluczowe z wartościami, do słowa kończącego wpis
struct EntryReader {
    TokenReader &reader;
    std::string const &name;    // nazwa wpisu do komunikatów
    std::string_view end;
    bool good;
    bool closed { false };
    std::string key;

    void bad( std::string_view const reason ) {
        reader.report( name, reason );
        good = false;
    }
    // następne słowo kluczowe wpisu; false na jego końcu (closed) albo na początku następnego wpisu: brak słowa kończącego,
    // ten wpis przepada, a następny czytany jest normalnie
    bool nextKey() {
        if( false == reader.more() ) { return false; }
        key = reader.tokens[ reader.index++ ];
        if( key == end ) { closed = true; return false; }
        if( key == "node" ) { --reader.index; return false; }
        return true;
    }
    bool hasValue() const { return reader.more() && reader.tokens[ reader.index ] != end; }
    // wartość słowa kluczowego do value; bez niej błąd, a value zostaje
    bool take( std::string &value ) {
        if( hasValue() ) { value = reader.tokens[ reader.index++ ]; return true; }
        bad( "\"" + key + "\" needs a value" );
        return false;
    }
    // wartość słowa kluczowego; bez niej błąd i pusta
    std::string one() {
        if( hasValue() ) { return reader.tokens[ reader.index++ ]; }
        bad( "\"" + key + "\" needs a value" );
        return {};
    }
    // liczba; bez wartości tylko błąd jej braku, a value zostaje
    void numberIfGiven( double &value ) {
        std::string text;
        if( take( text ) && false == to_number( text, value ) ) { bad( "\"" + key + "\" needs a number" ); }
    }
    void number( double &value ) {
        if( false == to_number( one(), value ) ) { bad( "\"" + key + "\" needs a number" ); }
    }
};

// wpis łańcucha, bramki albo kotwienia z nagłówka "node": nazwa "none" to brak nazwy
template <typename Line>
Line lineOf( suspension const &head ) {
    Line line;
    line.name = ( head.name == "none" ? std::string() : head.name );
    line.range_max = head.range_max;
    line.range_min = head.range_min;
    return line;
}

struct ChainName {
    std::string_view word;
    std::string chain::*field;
};
constexpr std::array chainNames {
    ChainName { "power", &chain::power },
    ChainName { "material", &chain::material },
    ChainName { "type", &chain::type },
    ChainName { "parallel", &chain::parallel },
    ChainName { "anchor_start", &chain::anchor_start },
    ChainName { "anchor_end", &chain::anchor_end },
    ChainName { "anchor_start_contact", &chain::anchor_start_contact },
    ChainName { "anchor_end_contact", &chain::anchor_end_contact },
    ChainName { "middle", &chain::middle },
    ChainName { "middle_device", &chain::middle_device },
};

struct ChainNumber {
    std::string_view word;
    double chain::*field;
};
constexpr std::array chainNumbers {
    ChainNumber { "voltage", &chain::voltage },
    ChainNumber { "current", &chain::current },
    ChainNumber { "resistivity", &chain::resistivity },
    ChainNumber { "thickness", &chain::thickness },
};

// słowo kluczowe łańcucha z jedną wartością: nazwą albo liczbą; false, gdy to inne słowo
bool readChainValue( EntryReader &entry, chain &line ) {
    if( auto const found { std::ranges::find( chainNames, entry.key, &ChainName::word ) }; found != chainNames.end() ) {
        entry.take( line.*( found->field ) );
        return true;
    }
    if( auto const found { std::ranges::find( chainNumbers, entry.key, &ChainNumber::word ) }; found != chainNumbers.end() ) {
        entry.numberIfGiven( line.*( found->field ) );
        return true;
    }
    return false;
}

void readChainKey( EntryReader &entry, chain &line ) {
    if( readChainValue( entry, line ) ) { return; }
    auto const &key { entry.key };
    auto &reader { entry.reader };
    if( key == "state" ) { double value { 0.0 }; entry.numberIfGiven( value ); line.state = static_cast<int>( value ); }
    else if( key == "middle_height" ) { entry.numberIfGiven( line.middle_heights[ 0 ] ); entry.numberIfGiven( line.middle_heights[ 1 ] ); }
    else if( key == "messenger_from" ) {
        std::string listed;
        std::string holder;
        if( entry.take( listed ) && entry.take( holder ) ) { line.messenger_from.emplace_back( listed, holder ); }
    }
    else if( key == "hangers" ) { for( auto &value : line.hangers ) { entry.numberIfGiven( value ); } }
    else if( key == "suspensions" ) {
        while( reader.more() && reader.tokens[ reader.index ] != "endchain" && reader.tokens[ reader.index ] != "node" ) { line.suspensions.push_back( reader.tokens[ reader.index++ ] ); }
    }
    else { entry.bad( "unexpected token \"" + key + "\" in a chain" ); }
}

// łańcuch: słowa kluczowe z wartościami do endchain
void readChain( TokenReader &reader, suspension const &head, bool const good, suspension_file &output ) {
    auto line { lineOf<chain>( head ) };
    EntryReader entry { reader, line.name, "endchain", good };
    while( entry.nextKey() ) { readChainKey( entry, line ); }
    if( false == entry.closed ) { entry.bad( "missing \"endchain\"" ); }
    if( line.power.empty() ) { entry.bad( "the chain has no \"power\"" ); }
    if( line.suspensions.size() < 2 ) { entry.bad( "a chain needs at least two suspensions" ); }
    if( entry.good ) { output.chains.push_back( line ); }
}

// trzy liczby punktu bramki, do pierwszej złej
void readGantryPoint( EntryReader &entry, std::span<double, 3> const point, std::string_view const reason ) {
    for( auto &coordinate : point ) {
        if( false == to_number( entry.one(), coordinate ) ) { entry.bad( reason ); break; }
    }
}

// słowo kluczowe bramki; false, gdy dalszej treści wpisu nie da się czytać
bool readGantryKey( EntryReader &entry, gantry &line, int &masts ) {
    if( auto const &key { entry.key }; key == "beam" ) { line.beam = entry.one(); }
    else if( key == "level" ) { line.high = ( entry.one() == "high" ); }
    else if( key == "side" ) { line.side = ( entry.one() == "-1" ? -1 : 1 ); }
    else if( key == "skin" ) { line.skin = entry.one(); }
    else if( key == "mast" ) {
        if( masts >= 2 ) { entry.bad( "a gantry has two masts" ); return false; }
        line.masts[ masts ] = entry.one();
        readGantryPoint( entry, line.points[ masts ], "\"mast\" needs a type and three numbers" );
        ++masts;
    }
    else if( key == "tip" ) {
        // pojedynczy element dźwigara na jednym słupie: koniec wspornika zamiast drugiego słupa
        if( masts != 1 ) { entry.bad( "\"tip\" goes after the one mast of a single beam element" ); return false; }
        line.masts[ 1 ].clear();
        readGantryPoint( entry, line.points[ 1 ], "\"tip\" needs three numbers" );
        ++masts;
    }
    else { entry.bad( "unexpected token \"" + key + "\" in a gantry" ); }
    return true;
}

void readGantry( TokenReader &reader, suspension const &head, bool const good, suspension_file &output ) {
    auto line { lineOf<gantry>( head ) };
    EntryReader entry { reader, line.name, "endgantry", good };
    int masts { 0 };
    auto readable { true };
    while( readable && entry.nextKey() ) { readable = readGantryKey( entry, line, masts ); }
    if( false == entry.closed ) { entry.bad( "missing \"endgantry\"" ); }
    if( masts != 2 || line.beam.empty() ) { entry.bad( "a gantry needs a beam and two masts (or one mast and the tip of a single beam element)" ); }
    if( entry.good ) { output.gantries.push_back( line ); }
}

struct AnchorName {
    std::string_view word;
    std::string anchor::*field;
};
constexpr std::array anchorNames {
    AnchorName { "device", &anchor::device },
    AnchorName { "network", &anchor::network },
    AnchorName { "on", &anchor::on },
    AnchorName { "color", &anchor::color },
    AnchorName { "top_color", &anchor::top_color },
    AnchorName { "skin", &anchor::skin },
};

struct AnchorNumber {
    std::string_view word;
    double anchor::*field;
};
constexpr std::array anchorNumbers {
    AnchorNumber { "distance", &anchor::distance },
    AnchorNumber { "elongation", &anchor::elongation },
    AnchorNumber { "ground", &anchor::ground },
    AnchorNumber { "height", &anchor::height },
    AnchorNumber { "rope_height", &anchor::rope_height },
};

// słowo kluczowe kotwienia z jedną wartością: nazwą albo liczbą; false, gdy to inne słowo
bool readAnchorValue( EntryReader &entry, anchor &line ) {
    if( auto const found { std::ranges::find( anchorNames, entry.key, &AnchorName::word ) }; found != anchorNames.end() ) {
        line.*( found->field ) = entry.one();
        return true;
    }
    if( auto const found { std::ranges::find( anchorNumbers, entry.key, &AnchorNumber::word ) }; found != anchorNumbers.end() ) {
        entry.number( line.*( found->field ) );
        return true;
    }
    return false;
}

// które z wymaganych punktów kotwienia były we wpisie
struct AnchorPoints {
    bool pole { false };
    bool toward { false };
};

void readAnchorPoint( EntryReader &entry, std::span<double, 3> const point ) {
    for( auto &coordinate : point ) { entry.number( coordinate ); }
}

void readAnchorKey( EntryReader &entry, anchor &line, AnchorPoints &given ) {
    if( readAnchorValue( entry, line ) ) { return; }
    auto const &key { entry.key };
    if( key == "pole" ) { line.pole_type = entry.one(); readAnchorPoint( entry, line.pole ); given.pole = true; }
    else if( key == "toward" ) { readAnchorPoint( entry, line.toward ); given.toward = true; }
    else if( key == "missing" ) { double value { 0.0 }; entry.number( value ); line.missing = static_cast<int>( value ); }
    else if( key == "insulators" ) {
        line.insulators = entry.one();
        if( line.insulators != "new" && line.insulators != "old" && line.insulators != "messenger" && line.insulators != "contact" ) {
            entry.bad( "\"insulators\" takes new, old, messenger or contact" );
        }
    }
    else { entry.bad( "unexpected token \"" + key + "\" in an anchor" ); }
}

void readAnchor( TokenReader &reader, suspension const &head, bool const good, suspension_file &output ) {
    auto line { lineOf<anchor>( head ) };
    EntryReader entry { reader, line.name, "endanchor", good };
    AnchorPoints given;
    while( entry.nextKey() ) { readAnchorKey( entry, line, given ); }
    if( false == entry.closed ) { entry.bad( "missing \"endanchor\"" ); }
    if( false == given.pole || false == given.toward ) { entry.bad( R"(an anchor needs "pole" and "toward")" ); }
    if( entry.good ) { output.anchors.push_back( line ); }
}

using Values = std::vector<std::string>;

struct SuspensionName {
    std::string_view word;
    std::string suspension::*field;
    std::string_view reason;
};
constexpr std::array suspensionNames {
    SuspensionName { "support", &suspension::support, "\"support\" needs exactly one node name" },
    SuspensionName { "insulators", &suspension::insulators, "\"insulators\" needs exactly one set name" },
    SuspensionName { "skin", &suspension::skin, "\"skin\" needs exactly one texture name" },
    SuspensionName { "umbrella", &suspension::umbrella, "\"umbrella\" needs exactly one name" },
};

// trzy liczby punktu; false, gdy wartości to nie trzy liczby (pierwsze mogły już trafić do punktu)
bool readPoint( Values const &list, double *point ) {
    return list.size() == 3 && to_number( list[ 0 ], point[ 0 ] ) && to_number( list[ 1 ], point[ 1 ] ) && to_number( list[ 2 ], point[ 2 ] );
}

// punkt podany wprost, we współrzędnych scenerii
void readGivenPoint( EntryReader &entry, Values const &list, double *point, bool &given ) {
    if( readPoint( list, point ) ) { given = true; }
    else { entry.bad( "\"" + entry.key + "\" needs three numbers: a point in scenery coordinates" ); }
}

// słowo kluczowe podwieszenia z jedną nazwą albo z punktem; false, gdy to inne słowo
bool readSuspensionValue( EntryReader &entry, Values const &list, suspension &line ) {
    auto const &key { entry.key };
    if( auto const found { std::ranges::find( suspensionNames, key, &SuspensionName::word ) }; found != suspensionNames.end() ) {
        if( list.size() == 1 ) { line.*( found->field ) = list.front(); }
        else { entry.bad( found->reason ); }
        return true;
    }
    if( key == "at" ) { readGivenPoint( entry, list, line.at, line.has_at ); return true; }
    if( key == "attach" ) { readGivenPoint( entry, list, line.attach, line.has_attach ); return true; }
    if( key == "rope" ) { readGivenPoint( entry, list, line.rope, line.has_rope ); return true; }
    return false;
}

void readScheme( EntryReader &entry, Values const &list, suspension &line ) {
    double card { 0.0 };
    double execution { 0.0 };
    if( list.size() == 2 && to_number( list[ 0 ], card ) && to_number( list[ 1 ], execution ) ) {
        line.card = static_cast<int>( card );
        line.execution = static_cast<int>( execution );
    }
    else { entry.bad( "\"scheme\" needs two numbers: catalogue card and variant" ); }
}

void readPole( EntryReader &entry, Values const &list, suspension &line ) {
    if( list.size() == 4 && to_number( list[ 1 ], line.pole[ 0 ] ) && to_number( list[ 2 ], line.pole[ 1 ] ) && to_number( list[ 3 ], line.pole[ 2 ] ) ) {
        line.pole_type = list[ 0 ];
        line.has_pole = true;
    }
    else { entry.bad( "\"pole\" needs a pole type and three numbers: the pole axis at the rail head in scenery coordinates" ); }
}

void readSuspensionKey( EntryReader &entry, Values const &list, suspension &line ) {
    if( readSuspensionValue( entry, list, line ) ) { return; }
    auto const &key { entry.key };
    if( key == "scheme" ) { readScheme( entry, list, line ); }
    else if( key == "messenger" ) {
        line.messenger.insert( line.messenger.end(), list.begin(), list.end() );
    }
    else if( key == "contact" ) {
        line.contact.insert( line.contact.end(), list.begin(), list.end() );
    }
    else if( key == "override" ) {
        if( list.size() == 2 ) { line.overrides.emplace_back( list[ 0 ], list[ 1 ] ); }
        else { entry.bad( "\"override\" needs a role and a part" ); }
    }
    else if( key == "shared_pole" ) {
        if( list.empty() ) { line.shared_pole = true; }
        else { entry.bad( "\"shared_pole\" takes no values" ); }
    }
    else if( key == "spread" ) {
        if( readPoint( list, line.spread.data() ) ) { line.has_spread = true; }
        else { entry.bad( "\"spread\" needs three numbers: the point on the console in the plane of the cantilever" ); }
    }
    else if( key == "pole" ) { readPole( entry, list, line ); }
}

// wpis z punktami podanymi wprost: konstrukcja i przęsła nie są potrzebne, ale punkty muszą być w komplecie
void checkPoints( EntryReader &entry, suspension const &line ) {
    if( false == line.has_at || false == ( line.has_attach || line.has_pole ) ) { entry.bad( R"(explicit points need "at" and either "attach" or "pole")" ); }
    if( line.has_attach && line.has_pole ) { entry.bad( R"("attach" and "pole" can't be used together)" ); }
    if( line.card == 0 ) { entry.bad( "explicit points need a \"scheme\"" ); }
    if( false == line.umbrella.empty() && false == line.has_pole ) { entry.bad( R"("umbrella" needs a "pole")" ); }
    if( line.shared_pole && false == line.has_pole ) { entry.bad( R"("shared_pole" needs a "pole")" ); }
    if( line.has_spread && false == line.has_pole ) { entry.bad( R"("spread" needs a "pole")" ); }
}

void checkSuspension( EntryReader &entry, suspension &line, std::set<std::string, std::less<>> &names ) {
    if( line.has_at || line.has_attach || line.has_rope || line.has_pole ) { checkPoints( entry, line ); }
    else {
        if( line.support.empty() ) { entry.bad( "missing \"support\"" ); }
        if( line.messenger.empty() && line.contact.empty() ) { entry.bad( R"(no spans listed under "messenger" or "contact")" ); }
    }
    if( line.messenger.size() > 2 ) { entry.bad( "more than two spans listed under \"messenger\"" ); }
    if( line.name.empty() || line.name == "none" ) { line.name.clear(); }
    else if( false == names.insert( line.name ).second ) { entry.bad( "duplicate suspension name" ); }
}

// treść wpisu do endsuspension
void readSuspension( TokenReader &reader, suspension &line, bool const good, std::set<std::string, std::less<>> &names, suspension_file &output ) {
    EntryReader entry { reader, line.name, "endsuspension", good };
    while( entry.nextKey() ) {
        if( false == is_keyword( entry.key ) ) {
            entry.bad( "unexpected token \"" + entry.key + "\"" );
            continue;
        }
        auto const list { reader.values() };
        readSuspensionKey( entry, list, line );
    }
    if( false == entry.closed ) { entry.bad( "missing \"endsuspension\"" ); }
    if( entry.good ) { checkSuspension( entry, line, names ); }
    if( entry.good ) { output.entries.push_back( line ); }
}

// wpis "node <max> <min> <nazwa> <rodzaj> ...", od słowa za "node"
void readNode( TokenReader &reader, std::set<std::string, std::less<>> &names, suspension_file &output ) {
    auto const &tokens { reader.tokens };
    auto &index { reader.index };
    suspension entry;
    auto const good { to_number( tokens[ index ], entry.range_max ) && to_number( tokens[ index + 1 ], entry.range_min ) };
    entry.name = tokens[ index + 2 ];
    auto const &type { tokens[ index + 3 ] };
    index += 4;
    if( false == good ) { reader.report( entry.name, "visibility range isn't a number" ); }
    if( type == "chain" ) { readChain( reader, entry, good, output ); }
    else if( type == "gantry" ) { readGantry( reader, entry, good, output ); }
    else if( type == "anchor" ) { readAnchor( reader, entry, good, output ); }
    else if( type == "suspension" ) { readSuspension( reader, entry, good, names, output ); }
    else {
        // inny rodzaj wpisu: jeden komunikat i pominięcie całej jego treści, do następnego wpisu
        reader.report( entry.name, "node type \"" + type + "\" isn't supported in a catenary file" );
        while( reader.more() && tokens[ index ] != "node" ) { ++index; }
    }
}

// pierwsze podwieszenie łańcucha, którego nie ma wśród wpisów; puste, gdy są wszystkie
std::string missingSuspension( chain const &line, std::vector<suspension> const &entries ) {
    for( auto const &name : line.suspensions ) {
        if( std::ranges::none_of( entries, [ &name ]( suspension const &entry ) { return entry.name == name; } ) ) { return name; }
    }
    return {};
}

} // namespace

void parse_suspensions( std::vector<std::string> const &Tokens, std::string const &Source, suspension_file &Output, std::vector<std::string> &Errors ) {

    TokenReader reader { Tokens, Source, Errors };
    std::set<std::string, std::less<>> names;
    auto complete { true };

    while( complete && reader.more() ) {
        auto const &token { Tokens[ reader.index++ ] };
        if( token == "skin" ) {
            // domyślna tekstura dla całego pliku
            if( reader.more() ) { Output.skin = Tokens[ reader.index++ ]; }
            else { reader.report( "", "\"skin\" without a texture name" ); }
        }
        else if( token != "node" ) {
            reader.report( "", "unexpected token \"" + token + "\"" );
        }
        else if( reader.index + 4 > Tokens.size() ) {
            reader.report( "", "incomplete \"node\" entry at the end of the file" );
            complete = false;
        }
        else { readNode( reader, names, Output ); }
    }
    // łańcuchy wskazują podwieszenia z tego samego pliku: brakujące nazwy to błąd całego łańcucha
    auto line { Output.chains.begin() };
    while( line != Output.chains.end() ) {
        auto const missing { missingSuspension( *line, Output.entries ) };
        if( missing.empty() ) { ++line; continue; }
        reader.report( line->name, "chain refers to suspension \"" + missing + "\" which isn't in the file; the chain is left out" );
        line = Output.chains.erase( line );
    }
}

std::string write_suspension( suspension const &Entry ) {

    auto const number = []( double const Value, int const Precision ) {
        std::ostringstream stream;
        stream.imbue( std::locale::classic() );
        stream.setf( std::ios::fixed );
        stream.precision( Precision );
        stream << Value;
        return stream.str();
    };
    auto const point = [ & ]( double const *Point ) { return number( Point[ 0 ], 3 ) + " " + number( Point[ 1 ], 3 ) + " " + number( Point[ 2 ], 3 ); };
    auto const join = []( std::vector<std::string> const &Names ) { std::string list; for( auto const &name : Names ) { list += " " + name; } return list; };
    std::string text { "node " + number( Entry.range_max, 0 ) + " " + number( Entry.range_min, 0 ) + " " + ( Entry.name.empty() ? std::string( "none" ) : Entry.name ) + " suspension" };
    if( false == Entry.support.empty() ) { text += " support " + Entry.support; }
    if( Entry.card != 0 ) { text += std::format( " scheme {} {}", Entry.card, Entry.execution ); }
    if( false == Entry.messenger.empty() ) { text += " messenger" + join( Entry.messenger ); }
    if( false == Entry.contact.empty() ) { text += " contact" + join( Entry.contact ); }
    if( false == Entry.insulators.empty() ) { text += " insulators " + Entry.insulators; }
    for( auto const &[ overrideRole, overridePart ] : Entry.overrides ) { text += " override " + overrideRole + " " + overridePart; }
    if( false == Entry.skin.empty() ) { text += " skin " + Entry.skin; }
    if( Entry.has_at ) { text += " at " + point( Entry.at ); }
    if( Entry.has_rope ) { text += " rope " + point( Entry.rope ); }
    if( Entry.has_attach ) { text += " attach " + point( Entry.attach ); }
    if( Entry.has_pole ) { text += " pole " + Entry.pole_type + " " + point( Entry.pole ); }
    if( false == Entry.umbrella.empty() ) { text += " umbrella " + Entry.umbrella; }
    if( Entry.has_spread ) { text += " spread " + point( Entry.spread.data() ); }
    if( Entry.shared_pole ) { text += " shared_pole"; }
    return text + " endsuspension";
}

std::string const &messenger_holder( chain const &Chain, std::string const &Listed ) {
    for( auto const &[ wireName, holderName ] : Chain.messenger_from ) {
        if( wireName == Listed && false == holderName.empty() ) { return holderName; }
    }
    return Listed;
}

std::string write_chain( chain const &Entry ) {

    auto const number = []( double const Value ) {
        std::ostringstream stream;
        stream.imbue( std::locale::classic() );
        stream << Value;
        return stream.str();
    };
    std::string text { "node " + number( Entry.range_max ) + " " + number( Entry.range_min ) + " " + ( Entry.name.empty() ? std::string( "none" ) : Entry.name ) + " chain" };
    text += " power " + Entry.power + " voltage " + number( Entry.voltage ) + " current " + number( Entry.current ) + " resistivity " + number( Entry.resistivity );
    text += std::format( " material {} thickness {} state {}", Entry.material, number( Entry.thickness ), Entry.state );
    if( false == Entry.type.empty() ) { text += " type " + Entry.type; }
    text += " hangers " + number( Entry.hangers[ 0 ] ) + " " + number( Entry.hangers[ 1 ] ) + " " + number( Entry.hangers[ 2 ] ) + " " + number( Entry.hangers[ 3 ] );
    if( false == Entry.parallel.empty() ) { text += " parallel " + Entry.parallel; }
    if( false == Entry.anchor_start.empty() ) { text += " anchor_start " + Entry.anchor_start; }
    if( false == Entry.anchor_end.empty() ) { text += " anchor_end " + Entry.anchor_end; }
    if( false == Entry.anchor_start_contact.empty() ) { text += " anchor_start_contact " + Entry.anchor_start_contact; }
    if( false == Entry.anchor_end_contact.empty() ) { text += " anchor_end_contact " + Entry.anchor_end_contact; }
    if( false == Entry.middle.empty() ) {
        text += " middle " + Entry.middle + ( Entry.middle_device != "0406" ? " middle_device " + Entry.middle_device : std::string() );
        if( Entry.middle_heights[ 0 ] > 0.0 || Entry.middle_heights[ 1 ] > 0.0 ) { text += " middle_height " + number( Entry.middle_heights[ 0 ] ) + " " + number( Entry.middle_heights[ 1 ] ); }
    }
    for( auto const &[ wireName, holderName ] : Entry.messenger_from ) { text += " messenger_from " + wireName + " " + holderName; }
    text += " suspensions";
    for( auto const &name : Entry.suspensions ) { text += " " + name; }
    return text + " endchain";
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
    if( false == Entry.skin.empty() ) { text += " skin " + Entry.skin; }
    for( int mast = 0; mast < 2; ++mast ) {
        // pojedynczy element dźwigara: zamiast drugiego słupa koniec wspornika
        text += ( Entry.masts[ mast ].empty() ? std::string( " tip" ) : " mast " + Entry.masts[ mast ] ) + " " + number( Entry.points[ mast ][ 0 ], 3 ) + " " + number( Entry.points[ mast ][ 1 ], 3 ) + " " + number( Entry.points[ mast ][ 2 ], 3 );
    }
    return text + " endgantry";
}

std::string write_anchor( anchor const &Entry ) {

    auto const number = []( double const Value, int const Precision ) {
        std::ostringstream stream;
        stream.imbue( std::locale::classic() );
        stream.setf( std::ios::fixed );
        stream.precision( Precision );
        stream << Value;
        return stream.str();
    };
    auto const point = [ & ]( double const *Point ) {
        return number( Point[ 0 ], 3 ) + " " + number( Point[ 1 ], 3 ) + " " + number( Point[ 2 ], 3 );
    };
    std::string text { "node " + number( Entry.range_max, 0 ) + " " + number( Entry.range_min, 0 ) + " " + ( Entry.name.empty() ? std::string( "none" ) : Entry.name ) + " anchor" };
    text += " device " + Entry.device;
    if( false == Entry.network.empty() ) { text += " network " + Entry.network; }
    text += " pole " + Entry.pole_type + " " + point( Entry.pole );
    if( false == Entry.on.empty() ) { text += " on " + Entry.on; }
    text += " toward " + point( Entry.toward.data() ) + " distance " + number( Entry.distance, 1 );
    if( false == Entry.color.empty() ) { text += " color " + Entry.color; }
    if( false == Entry.top_color.empty() ) { text += " top_color " + Entry.top_color; }
    if( Entry.elongation != 0.0 ) { text += " elongation " + number( Entry.elongation, 3 ); }
    if( Entry.missing != 0 ) { text += std::format( " missing {}", Entry.missing ); }
    if( Entry.ground != -0.50 ) { text += " ground " + number( Entry.ground, 2 ); }
    if( Entry.height > 0.0 ) { text += " height " + number( Entry.height, 3 ); }
    if( Entry.rope_height > 0.0 ) { text += " rope_height " + number( Entry.rope_height, 3 ); }
    if( false == Entry.insulators.empty() ) { text += " insulators " + Entry.insulators; }
    if( false == Entry.skin.empty() ) { text += " skin " + Entry.skin; }
    return text + " endanchor";
}

double support_data::half_width( double const Height ) const {
    if( height <= 0.0 ) { return 0.5 * width_base; }
    auto const t { std::clamp( Height / height, 0.0, 1.0 ) };
    return 0.5 * ( width_base + ( width_top - width_base ) * t );
}

namespace {

// plik rejestru konstrukcji czytany wiersz po wierszu
struct RegistryReader {
    std::string const &filename;
    std::vector<std::string> &errors;
    std::map<std::string, support_data, std::less<>> &supports;
    std::string model;
    support_data data;
    bool inside { false };
    int linenumber { 0 };

    void report( std::string_view const reason ) const {
        errors.push_back( std::format( "Bad support registry \"{}\" (line {}): {}", filename, linenumber, reason ) );
    }
    // support <ścieżka modelu> {
    void open( std::string const &line ) {
        std::istringstream stream { line };
        std::string keyword;
        std::string brace;
        stream >> keyword >> model >> brace;
        if( keyword != "support" || model.empty() || brace != "{" ) { report( "expected: support <model path> {" ); return; }
        data = support_data();
        inside = true;
    }
    void close() {
        if( data.type.empty() ) { report( "support \"" + model + R"(" has no "type")" ); }
        else if( data.height <= 0.0 || data.width_base <= 0.0 || data.width_top <= 0.0 ) { report( "support \"" + model + "\" needs positive height, width_base and width_top" ); }
        else { supports[ normalize_path( model ) ] = data; }
        inside = false;
    }
    // <klucz>: <wartość>
    void set( std::string_view line ) {
        auto const colon { line.find( ':' ) };
        if( colon == std::string::npos ) { report( "expected: <key>: <value>" ); return; }
        auto const key { trim( line.substr( 0, colon ) ) };
        auto const value { trim( line.substr( colon + 1 ) ) };
        if( key == "type" ) { data.type = value; return; }
        if( key != "height" && key != "width_base" && key != "width_top" ) { report( "unknown key \"" + key + "\"" ); return; }
        double number { 0.0 };
        if( false == to_number( value, number ) ) { report( "\"" + key + "\" isn't a number" ); return; }
        if( key == "height" ) { data.height = number; }
        else if( key == "width_base" ) { data.width_base = number; }
        else { data.width_top = number; }
    }
    void read( std::string line ) {
        ++linenumber;
        if( auto const comment { line.find( "//" ) }; comment != std::string::npos ) { line.erase( comment ); }
        line = trim( line );
        if( line.empty() ) { return; }
        if( false == inside ) { open( line ); }
        else if( line == "}" ) { close(); }
        else { set( line ); }
    }
};

} // namespace

bool support_registry::load( std::string const &Filename, std::vector<std::string> &Errors ) {

    std::ifstream file { Filename };
    if( !file ) { return false; }
    RegistryReader reader { Filename, Errors, m_supports };
    std::string line;
    while( std::getline( file, line ) ) { reader.read( line ); }
    if( reader.inside ) { reader.report( "support \"" + reader.model + R"(" isn't closed with "}")" ); }
    return true;
}

support_data const *support_registry::find( std::string const &Model ) const {
    auto const lookup { m_supports.find( normalize_path( Model ) ) };
    return ( lookup != m_supports.end() ? &lookup->second : nullptr );
}

} // namespace catenary
