#include <format>
#include <cmath>
#include "world/catenary_suspension.h"

#include <array>
#include <algorithm>
#include <cctype>
#include <fstream>
#include <locale>
#include <set>
#include <sstream>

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

std::string_view constexpr guy_error { "\"guy\" needs six values: direction in degrees, distance in metres (2 to 15), foundation height in metres (-3 to 3), load 22 or 35, insulated 0 or 1, point on the pole 0 to 4; a pole takes up to 4 guys" };

// słowa kluczowe wewnątrz wpisu podwieszenia
bool is_keyword( std::string const &Token ) {
    static std::set<std::string, std::less<>> const keywords { "support", "scheme", "messenger", "contact", "insulators", "override", "skin", "pole_skin", "at", "attach", "rope", "pole", "umbrella", "spread", "shared_pole", "above_pole", "no_y", "stay_shift", "strut_shift", "turn_by_hand", "lean", "pull_from", "stay_gap", "arms_spread", "rope_shift", "cord_shift", "cord_band", "stay_hole", "arrester", "arrester_away", "arrester_earth_at", "arrester_lead_at", "dismantled", "dismantled_steady", "dismantled_insulators", "dismantled_turn", "dismantled_tilt", "sign", "pole_lift", "guy", "foundation", "endsuspension" };
    return keywords.contains( Token );
}

} // namespace

void parse_suspensions( std::vector<std::string> const &Tokens, std::string const &Source, suspension_file &Output, std::vector<std::string> &Errors, bool const References ) {

    auto const count { Tokens.size() };
    std::size_t index { 0 };
    std::set<std::string, std::less<>> names;
    auto const report = [ & ]( std::string const &Entry, std::string const &Reason ) {
        Errors.push_back( "Bad catenary file \"" + Source + "\"" + ( Entry.empty() ? "" : ", suspension \"" + Entry + "\"" ) + ": " + Reason );
    };
    // wartości słowa kluczowego: kolejne słowa do następnego słowa kluczowego
    auto const values = [ & ]() {
        std::vector<std::string> list;
        while( index < count && false == is_keyword( Tokens[ index ] ) && Tokens[ index ] != "node" ) { list.push_back( Tokens[ index++ ] ); }
        return list;
    };

    while( index < count ) {
        auto const &token { Tokens[ index++ ] };
        if( token == "skin" ) {
            // domyślna tekstura dla całego pliku
            if( index < count ) { Output.skin = Tokens[ index++ ]; }
            else { report( "", "\"skin\" without a texture name" ); }
            continue;
        }
        if( token != "node" ) {
            report( "", "unexpected token \"" + token + "\"" );
            continue;
        }
        if( index + 4 > count ) { report( "", "incomplete \"node\" entry at the end of the file" ); break; }
        suspension entry;
        auto good { to_number( Tokens[ index ], entry.range_max ) && to_number( Tokens[ index + 1 ], entry.range_min ) };
        entry.name = Tokens[ index + 2 ];
        auto const type { Tokens[ index + 3 ] };
        index += 4;
        if( false == good ) { report( entry.name, "visibility range isn't a number" ); }
        if( type == "chain" ) {
            // łańcuch: słowa kluczowe z wartościami do endchain
            chain line;
            line.name = ( entry.name == "none" ? std::string() : entry.name );
            line.range_max = entry.range_max;
            line.range_min = entry.range_min;
            auto closed { false };
            while( index < count ) {
                auto const key { Tokens[ index++ ] };
                if( key == "endchain" ) { closed = true; break; }
                if( key == "node" ) { --index; break; }
                auto const one = [ & ]( std::string &Value ) {
                    if( index < count && Tokens[ index ] != "endchain" ) { Value = Tokens[ index++ ]; return true; }
                    report( line.name, "\"" + key + "\" needs a value" ); good = false; return false; };
                auto const number = [ & ]( double &Value ) {
                    std::string text;
                    if( one( text ) && false == to_number( text, Value ) ) { report( line.name, "\"" + key + "\" needs a number" ); good = false; } };
                if( key == "power" ) { one( line.power ); }
                else if( key == "voltage" ) { number( line.voltage ); }
                else if( key == "current" ) { number( line.current ); }
                else if( key == "resistivity" ) { number( line.resistivity ); }
                else if( key == "material" ) { one( line.material ); }
                else if( key == "thickness" ) { number( line.thickness ); }
                else if( key == "state" ) { double value { 0.0 }; number( value ); line.state = static_cast<int>( value ); }
                else if( key == "type" ) { one( line.type ); }
                else if( key == "parallel" ) { one( line.parallel ); }
                else if( key == "anchor_start" ) { one( line.anchor_start ); }
                else if( key == "anchor_end" ) { one( line.anchor_end ); }
                else if( key == "anchor_start_contact" ) { one( line.anchor_start_contact ); }
                else if( key == "anchor_end_contact" ) { one( line.anchor_end_contact ); }
                else if( key == "middle" ) { one( line.middle ); }
                else if( key == "dismantled" ) {
                    std::string value;
                    if( one( value ) ) {
                        auto const state { dismantled_of( value ) };
                        if( state >= 0 ) { line.dismantled = state; }
                        else { report( line.name, "\"dismantled\" needs one of: intact, wires, looted, poles, construction, messenger_only" ); good = false; }
                    }
                }
                else if( key == "shared" ) {
                    std::string after, value;
                    if( one( after ) && one( value ) ) {
                        if( value != "on" && value != "off" ) { report( line.name, "\"shared\" needs a suspension (or \"start\") and \"on\" or \"off\"" ); good = false; }
                        else { line.shared.emplace_back( after, value == "on" ); }
                    }
                }
                else if( key == "isolated" ) {
                    std::string end;
                    if( one( end ) ) {
                        auto const which { end == "end" ? 1 : 0 };
                        line.isolated[ which ] = true;
                        if( index < count && Tokens[ index ] == "at" ) { ++index; number( line.isolated_at[ which ] ); }
                        if( index < count && Tokens[ index ] == "hidden" ) { ++index; line.isolated_hidden[ which ] = true; }
                    }
                }
                else if( key == "middle_device" ) { one( line.middle_device ); }
                else if( key == "middle_height" ) { number( line.middle_heights[ 0 ] ); number( line.middle_heights[ 1 ] ); }
                else if( key == "middle_skin" ) { one( line.middle_skin ); }
                else if( key == "middle_ground" ) {
                    // dla każdej strony: liczba próbek i wysokości (nad główką szyny, do 10 m)
                    auto ok { true };
                    for( auto &side : line.middle_ground ) {
                        side.clear();
                        double count { 0.0 };
                        number( count );
                        if( count < 0.0 || count > static_cast<double>( kMiddleGroundMax ) || count != std::floor( count ) ) { ok = false; break; }
                        for( int k = 0; k < static_cast<int>( count ); ++k ) {
                            double height { 0.0 };
                            number( height );
                            if( std::abs( height ) > 10.0 ) { ok = false; }
                            side.push_back( height );
                        }
                    }
                    if( false == ok ) {
                        report( line.name, "\"middle_ground\" takes for each side (before and after the middle) a count of samples (0 to 60) and as many heights over the rail heads, up to 10 m" );
                        good = false;
                        for( auto &side : line.middle_ground ) { side.clear(); }
                    }
                }
                else if( key == "dismantled_hangers" ) {
                    std::string value;
                    if( one( value ) && ( value == "on" || value == "off" ) ) { line.dismantled_hangers = value == "on"; }
                    else { report( line.name, "\"dismantled_hangers\" takes on or off" ); good = false; }
                }
                else if( key == "middle_dismantled" ) {
                    std::string value;
                    if( one( value ) ) {
                        line.middle_dismantled = anchor_wreck_of( value );
                        if( line.middle_dismantled < 0 ) { report( line.name, "\"middle_dismantled\" takes intact, cut, looted, gone or construction" ); good = false; }
                    }
                }
                else if( key == "second_net" ) {
                    std::string listed;
                    if( one( listed ) ) { line.second_net.push_back( listed ); }
                }
                else if( key == "connection" ) {
                    chain::connection connection;
                    if( one( connection.after ) && one( connection.card ) && one( connection.other ) ) {
                        if( connection.card != "0642" && connection.card != "0648" && connection.card != "0650" && connection.card != "0652" ) { report( line.name, "connection card \"" + connection.card + "\" isn't 0642, 0648, 0650 or 0652" ); good = false; }
                        if( index < count && Tokens[ index ] == "at" ) { ++index; number( connection.at ); }
                        line.connections.push_back( connection );
                    }
                }
                else if( key == "messenger_from" ) {
                    std::string listed;
                    std::string holder;
                    if( one( listed ) && one( holder ) ) { line.messenger_from.emplace_back( listed, holder ); }
                }
                else if( key == "insulator" ) {
                    chain::section_insulator insulator;
                    std::string power;
                    if( one( insulator.after ) && one( insulator.kind ) && one( power ) ) {
                        if( insulator.kind != "resin" && insulator.kind != "ceramic" ) { report( line.name, "insulator kind \"" + insulator.kind + "\" isn't \"resin\" or \"ceramic\"" ); good = false; }
                        insulator.power = ( power == "-" ? std::string() : power );
                        if( index < count && Tokens[ index ] == "at" ) { ++index; number( insulator.at ); }
                        if( index < count && Tokens[ index ] == "skin" ) { ++index; one( insulator.skin ); }
                        if( index < count && Tokens[ index ] == "name" ) { ++index; one( insulator.name ); }
                        line.insulators.push_back( insulator );
                    }
                }
                else if( key == "hangers" ) { for( auto &value : line.hangers ) { number( value ); } }
                else if( key == "suspensions" ) {
                    while( index < count && Tokens[ index ] != "endchain" && Tokens[ index ] != "node" ) { line.suspensions.push_back( Tokens[ index++ ] ); }
                }
                else { report( line.name, "unexpected token \"" + key + "\" in a chain" ); good = false; }
            }
            if( false == closed ) { report( line.name, "missing \"endchain\"" ); good = false; }
            if( line.power.empty() ) { report( line.name, "the chain has no \"power\"" ); good = false; }
            if( line.too_short() ) { report( line.name, "a chain needs at least two suspensions" ); good = false; }
            if( good ) { Output.chains.push_back( line ); }
            continue;
        }
        if( type == "gantry" ) {
            gantry line;
            line.name = ( entry.name == "none" ? std::string() : entry.name );
            line.range_max = entry.range_max;
            line.range_min = entry.range_min;
            auto closed { false };
            int masts { 0 };
            while( index < count ) {
                auto const key { Tokens[ index++ ] };
                if( key == "endgantry" ) { closed = true; break; }
                if( key == "node" ) { --index; break; }
                auto const one = [ & ]() -> std::string {
                    if( index < count && Tokens[ index ] != "endgantry" ) { return Tokens[ index++ ]; }
                    report( line.name, "\"" + key + "\" needs a value" ); good = false; return {}; };
                if( key == "beam" ) { line.beam = one(); }
                else if( key == "level" ) { line.high = ( one() == "high" ); }
                else if( key == "side" ) { line.side = ( one() == "-1" ? -1 : 1 ); }
                else if( key == "skin" ) { line.skin = one(); }
                else if( key == "mast" ) {
                    if( masts >= 2 ) { report( line.name, "a gantry has two masts" ); good = false; break; }
                    line.masts[ masts ] = one();
                    for( auto &coordinate : line.points[ masts ] ) {
                        if( false == to_number( one(), coordinate ) ) { report( line.name, "\"mast\" needs a type and three numbers" ); good = false; break; }
                    }
                    ++masts;
                }
                else if( key == "tip" ) {
                    // pojedynczy element dźwigara na jednym słupie: koniec wspornika zamiast drugiego słupa
                    if( masts != 1 ) { report( line.name, "\"tip\" goes after the one mast of a single beam element" ); good = false; break; }
                    line.masts[ 1 ].clear();
                    for( auto &coordinate : line.points[ 1 ] ) {
                        if( false == to_number( one(), coordinate ) ) { report( line.name, "\"tip\" needs three numbers" ); good = false; break; }
                    }
                    ++masts;
                }
                else if( key == "guy" ) {
                    // odciąg nogi: numer słupa i sześć liczb jak w podwieszeniu
                    auto const which { one() };
                    std::vector<std::string> list;
                    while( index < count && list.size() < 6 && Tokens[ index ] != "endgantry" && Tokens[ index ] != "node" ) { list.push_back( Tokens[ index++ ] ); }
                    auto const mast { which == "1" ? 0 : ( which == "2" ? 1 : -1 ) };
                    auto &guys { line.guys[ mast == 1 ? 1 : 0 ] };
                    if( pole_guy guy; mast >= 0 && guys.size() < kGuysMax && parse_guy( list, guy ) ) { guys.push_back( guy ); }
                    else { report( line.name, "\"guy\" of a gantry needs the mast (1 or 2) and then six values: direction in degrees, distance in metres (2 to 15), foundation height in metres (-3 to 3), load 22 or 35, insulated 0 or 1, point on the pole 0 to 4; a mast takes up to 4 guys" ); good = false; }
                }
                else { report( line.name, "unexpected token \"" + key + "\" in a gantry" ); good = false; }
            }
            if( false == closed ) { report( line.name, "missing \"endgantry\"" ); good = false; }
            if( masts != 2 || line.beam.empty() ) { report( line.name, "a gantry needs a beam and two masts (or one mast and the tip of a single beam element)" ); good = false; }
            if( good ) { Output.gantries.push_back( line ); }
            continue;
        }
        if( type == "disconnector" ) {
            disconnector line;
            line.name = ( entry.name == "none" ? std::string() : entry.name );
            line.range_max = entry.range_max;
            line.range_min = entry.range_min;
            auto closed { false };
            while( index < count ) {
                auto const key { Tokens[ index++ ] };
                if( key == "enddisconnector" ) { closed = true; break; }
                if( key == "node" ) { --index; break; }
                if( key == "number" && index < count ) { line.number = Tokens[ index++ ]; }
                else if( key == "state" && index < count ) {
                    auto const &value { Tokens[ index++ ] };
                    if( value == "closed" ) { line.state = 0; }
                    else if( value == "open" ) { line.state = 1; }
                    else if( value == "earthed" ) { line.state = 2; }
                    else { report( line.name, "unknown state \"" + value + "\" of a disconnector (closed, open or earthed)" ); good = false; }
                }
                else if( key == "card" && index < count ) { line.card = Tokens[ index++ ]; }
                else if( key == "on" && index < count ) { line.on = Tokens[ index++ ]; }
                else if( key == "height" && index < count ) {
                    std::istringstream stream { Tokens[ index++ ] };
                    stream.imbue( std::locale::classic() );
                    stream >> line.height;
                }
                else if( key == "other_side" ) { line.other_side = true; }
                else if( ( key == "from_at" || key == "to_at" ) && index < count ) {
                    auto &at { key == "from_at" ? line.from_at : line.to_at };
                    if( false == to_number( Tokens[ index++ ], at ) || std::abs( at ) > 200.0 ) {
                        report( line.name, "\"" + key + "\" needs a number of metres from the pole, up to a span either way" ); at = 1.5; good = false;
                    }
                }
                else if( ( key == "from" || key == "to" ) && index + 1 < count ) {
                    ( key == "from" ? line.from_chain : line.to_chain ) = Tokens[ index++ ];
                    ( key == "from" ? line.from_point : line.to_point ) = Tokens[ index++ ];
                }
                else { report( line.name, "unexpected token \"" + key + "\" in a disconnector" ); good = false; }
            }
            if( false == closed ) { report( line.name, "missing \"enddisconnector\"" ); good = false; }
            if( line.name.empty() ) { report( line.name, "a disconnector needs a name (events switch it by the name)" ); good = false; }
            if( line.from_chain.empty() || line.to_chain.empty() ) { report( line.name, "a disconnector needs \"from <chain> <suspension>\" and \"to <chain> <suspension>\"" ); good = false; }
            if( good ) { Output.disconnectors.push_back( line ); }
            continue;
        }
        if( type == "substation" ) {
            substation line;
            line.name = ( entry.name == "none" ? std::string() : entry.name );
            line.range_max = entry.range_max;
            line.range_min = entry.range_min;
            auto closed { false };
            auto placed { false };
            auto const real = [ & ]( double &Value ) {
                if( index >= count ) { return false; }
                std::istringstream stream { Tokens[ index++ ] };
                stream.imbue( std::locale::classic() );
                return static_cast<bool>( stream >> Value );
            };
            while( index < count ) {
                auto const key { Tokens[ index++ ] };
                if( key == "endsubstation" ) { closed = true; break; }
                if( key == "node" ) { --index; break; }
                if( key == "cabin" ) { line.cabin = true; }
                else if( key == "recuperation" ) { line.recuperation = true; }
                else if( key == "at" ) { placed = real( line.at[ 0 ] ) && real( line.at[ 1 ] ) && real( line.at[ 2 ] ); if( false == placed ) { report( line.name, "\"at\" needs three numbers" ); good = false; } }
                else if( key == "voltage" ) { if( false == real( line.voltage ) ) { report( line.name, "bad \"voltage\"" ); good = false; } }
                else if( key == "internal" ) { if( false == real( line.internal ) || line.internal <= 0.0 ) { report( line.name, "bad \"internal\"" ); good = false; } }
                else if( key == "outlet" && index < count ) {
                    substation_outlet outlet;
                    outlet.name = Tokens[ index++ ];
                    while( index < count ) {
                        auto const &item { Tokens[ index ] };
                        if( item == "disconnector" && index + 1 < count ) { outlet.disconnector = Tokens[ index + 1 ]; index += 2; }
                        else if( item == "partner" && index + 1 < count ) { outlet.partner = Tokens[ index + 1 ]; index += 2; }
                        else if( item == "trip" || item == "reclose" || item == "lockout" || item == "repeat" ) {
                            ++index;
                            double value { 0.0 };
                            if( false == real( value ) ) { report( line.name, "bad \"" + item + "\" of outlet " + outlet.name ); good = false; break; }
                            if( item == "trip" ) { outlet.trip = value; }
                            else if( item == "reclose" ) { outlet.reclose = value; }
                            else if( item == "lockout" ) { outlet.lockout = value; }
                            else { outlet.repeat = static_cast<int>( value ); }
                        }
                        else { break; }
                    }
                    line.outlets.push_back( outlet );
                }
                else { report( line.name, "unexpected token \"" + key + "\" in a substation" ); good = false; }
            }
            if( false == closed ) { report( line.name, "missing \"endsubstation\"" ); good = false; }
            if( line.name.empty() ) { report( line.name, "a substation needs a name (the chains name it as their power source)" ); good = false; }
            if( false == placed ) { report( line.name, "a substation needs \"at <x> <y> <z>\"" ); good = false; }
            if( good ) { Output.substations.push_back( line ); }
            continue;
        }
        if( type == "earthing" ) {
            earthing line;
            line.name = ( entry.name == "none" ? std::string() : entry.name );
            line.range_max = entry.range_max;
            line.range_min = entry.range_min;
            auto closed { false };
            while( index < count ) {
                auto const key { Tokens[ index++ ] };
                if( key == "endearthing" ) { closed = true; break; }
                if( key == "node" ) { --index; break; }
                if( ( key == "from" || key == "to" || key == "start" || key == "end" ) && index < count ) {
                    auto const &value { Tokens[ index++ ] };
                    if( key == "from" ) { line.from = value; }
                    else if( key == "to" ) { line.to = value; }
                    else if( value == "anchor" || value == "plain" || value == "split" || value == "none" ) { ( key == "start" ? line.start : line.end ) = ( value == "none" ? std::string() : value ); }
                    else { report( line.name, "unknown end \"" + value + "\" of an earthing (anchor, plain, split or none)" ); good = false; }
                }
                else if( key == "poles" ) {
                    while( index < count && Tokens[ index ] != "endearthing" && Tokens[ index ] != "node" && Tokens[ index ] != "skin" && Tokens[ index ] != "holder" && Tokens[ index ] != "line" && Tokens[ index ] != "wires" ) { line.poles.push_back( Tokens[ index++ ] ); }
                }
                else if( key == "holder" && index < count ) {
                    earthing_holder holder;
                    holder.pole = Tokens[ index++ ];
                    while( index < count ) {
                        auto const &flag { Tokens[ index ] };
                        if( flag == "arm" ) { holder.arm = true; ++index; }
                        else if( flag == "long" ) { holder.longer = true; ++index; }
                        else if( flag == "away" ) { holder.away = true; ++index; }
                        else if( flag == "nojumper" ) { holder.nojumper = true; ++index; }
                        else if( flag == "bare" ) { holder.bare = true; ++index; }
                        else if( flag == "limiter" && index + 1 < count && ( Tokens[ index + 1 ] == "near" || Tokens[ index + 1 ] == "far" ) ) {
                            holder.limiter = ( Tokens[ index + 1 ] == "near" ? 1 : 2 );
                            index += 2;
                        }
                        else if( flag == "new" ) { holder.fresh = true; ++index; }
                        else if( flag == "feeder_arm" && index + 1 < count ) { holder.feeder_arm = Tokens[ index + 1 ]; index += 2; }
                        else if( flag == "lpn_model" && index + 1 < count ) { holder.lpn_model = Tokens[ index + 1 ]; index += 2; }
                        else if( flag == "holder_skin" && index + 1 < count ) { holder.skin = Tokens[ index + 1 ]; index += 2; }
                        else if( flag == "jumper_shift" && index + 1 < count ) {
                            try { holder.jumper_shift = std::clamp( std::stod( Tokens[ index + 1 ] ), -1.0, 1.0 ); }
                            catch( ... ) { report( line.name, "bad \"" + flag + "\" value \"" + Tokens[ index + 1 ] + "\" of holder " + holder.pole ); good = false; }
                            index += 2;
                        }
                        else if( ( flag == "raise" || flag == "shift" ) && index + 1 < count ) {
                            try { ( flag == "raise" ? holder.raise : holder.shift ) = std::stod( Tokens[ index + 1 ] ); }
                            catch( ... ) { report( line.name, "bad \"" + flag + "\" value \"" + Tokens[ index + 1 ] + "\" of holder " + holder.pole ); good = false; }
                            index += 2;
                        }
                        else { break; }
                    }
                    // sekcja: słupy znane dopiero po wczytaniu łańcuchów, nie sprawdzane tutaj
                    if( line.poles.empty() || std::find( line.poles.begin(), line.poles.end(), holder.pole ) != line.poles.end() ) { line.set_holder( holder ); }
                    else { report( line.name, "holder of pole \"" + holder.pole + "\", which isn't on the earthing" ); }
                }
                else if( key == "skin" && index < count ) { line.skin = Tokens[ index++ ]; }
                else if( key == "line" && index < count ) { line.line = Tokens[ index++ ]; }
                else if( key == "wires" && index < count ) {
                    auto const &value { Tokens[ index++ ] };
                    line.wires = earthing_wires_state( value );
                    if( line.wires < 0 ) { report( line.name, "unknown state of the wires \"" + value + "\" (new, worn, black or tarnished)" ); good = false; }
                }
                else { report( line.name, "unexpected token \"" + key + "\" in an earthing" ); good = false; }
            }
            if( false == closed ) { report( line.name, "missing \"endearthing\"" ); good = false; }
            if( line.section() ) { if( false == line.poles.empty() ) { report( line.name, "an earthing gives either \"from ... to\" or \"poles\", not both" ); good = false; } }
            else if( false == line.from.empty() || false == line.to.empty() ) { report( line.name, "an earthing section needs both \"from\" and \"to\"" ); good = false; }
            else if( line.poles.size() < 2 ) { report( line.name, "an earthing needs at least two poles" ); good = false; }
            if( good ) { Output.earthings.push_back( line ); }
            continue;
        }
        if( type == "anchor" ) {
            anchor line;
            line.name = ( entry.name == "none" ? std::string() : entry.name );
            line.range_max = entry.range_max;
            line.range_min = entry.range_min;
            auto closed { false };
            auto haspole { false };
            auto hastoward { false };
            while( index < count ) {
                auto const key { Tokens[ index++ ] };
                if( key == "endanchor" ) { closed = true; break; }
                if( key == "node" ) { --index; break; }
                auto const one = [ & ]() -> std::string {
                    if( index < count && Tokens[ index ] != "endanchor" ) { return Tokens[ index++ ]; }
                    report( line.name, "\"" + key + "\" needs a value" ); good = false; return {}; };
                auto const number = [ & ]( double &Value ) {
                    if( false == to_number( one(), Value ) ) { report( line.name, "\"" + key + "\" needs a number" ); good = false; } };
                auto const point = [ & ]( double *Point ) {
                    for( int k = 0; k < 3; ++k ) { number( Point[ k ] ); } };
                if( key == "device" ) { line.device = one(); }
                else if( key == "network" ) { line.network = one(); }
                else if( key == "pole" ) { line.pole_type = one(); point( line.pole ); haspole = true; }
                else if( key == "toward" ) { point( line.toward.data() ); hastoward = true; }
                else if( key == "on" ) { line.on = one(); }
                else if( key == "gantry" ) {
                    line.gantry = one();
                    double value { 1.0 };
                    number( value );
                    line.mast = value > 1.5 ? 1 : 0;
                }
                else if( key == "distance" ) { number( line.distance ); }
                else if( key == "color" ) { line.color = one(); }
                else if( key == "top_color" ) { line.top_color = one(); }
                else if( key == "elongation" ) { number( line.elongation ); }
                else if( key == "missing" ) { double value { 0.0 }; number( value ); line.missing = static_cast<int>( value ); }
                else if( key == "ground" ) { number( line.ground ); }
                else if( key == "height" ) { number( line.height ); }
                else if( key == "rope_height" ) { number( line.rope_height ); }
                else if( key == "insulators" ) {
                    line.insulators = one();
                    if( line.insulators != "new" && line.insulators != "old" && line.insulators != "messenger" && line.insulators != "contact" ) {
                        report( line.name, "\"insulators\" takes new, old, messenger or contact" ); good = false;
                    }
                }
                else if( key == "guide" ) {
                    auto const value { one() };
                    if( value == "old" ) { line.old_guide = true; }
                    else if( value == "new" ) { line.old_guide = false; }
                    else { report( line.name, "\"guide\" takes new or old" ); good = false; }
                }
                else if( key == "dismantled" ) {
                    line.dismantled = anchor_wreck_of( one() );
                    if( line.dismantled < 0 ) { report( line.name, "\"dismantled\" takes intact, cut, looted, gone, construction or working" ); good = false; }
                }
                else if( key == "dismantled_weights" ) {
                    auto const value { one() };
                    if( value == "guide" || value == "scattered" || value == "scrapped" ) { line.dismantled_weights = ( value == "scrapped" ? 2 : value == "scattered" ? 1 : 0 ); }
                    else { report( line.name, "\"dismantled_weights\" takes guide, scattered or scrapped" ); good = false; }
                }
                else if( key == "dismantled_lift" ) {
                    number( line.dismantled_lift );
                    line.dismantled_lift = std::clamp( line.dismantled_lift, -1.0, 1.0 );
                }
                else if( key == "skin" ) { line.skin = one(); }
                else if( key == "pole_lift" ) {
                    number( line.pole_lift );
                    if( std::abs( line.pole_lift ) > kPoleLiftMax ) { report( line.name, "\"pole_lift\" goes up to 3 m either way" ); line.pole_lift = 0.0; good = false; }
                }
                else if( key == "foundation" ) {
                    std::vector<std::string> list;
                    while( index < count && list.size() < 2 && Tokens[ index ] != "endanchor" && Tokens[ index ] != "node" ) { list.push_back( Tokens[ index++ ] ); }
                    if( false == parse_foundation( list, line.foundation_variant, line.foundation_skin ) ) {
                        report( line.name, "\"foundation\" needs two whole numbers 0-4: the execution and the texture of the cast foundation (0 - as the pole has it)" ); good = false;
                    }
                }
                else if( key == "guy" ) {
                    std::vector<std::string> list;
                    while( index < count && list.size() < 6 && Tokens[ index ] != "endanchor" && Tokens[ index ] != "node" ) { list.push_back( Tokens[ index++ ] ); }
                    if( pole_guy guy; line.guys.size() < kGuysMax && parse_guy( list, guy ) ) { line.guys.push_back( guy ); }
                    else { report( line.name, std::string( guy_error ) ); good = false; }
                }
                else { report( line.name, "unexpected token \"" + key + "\" in an anchor" ); good = false; }
            }
            if( false == closed ) { report( line.name, "missing \"endanchor\"" ); good = false; }
            if( false == haspole || false == hastoward ) { report( line.name, R"(an anchor needs "pole" and "toward")" ); good = false; }
            if( good ) { Output.anchors.push_back( line ); }
            continue;
        }
        if( type != "suspension" ) {
            // inny rodzaj wpisu: jeden komunikat i pominięcie całej jego treści, do następnego wpisu
            report( entry.name, "node type \"" + type + "\" isn't supported in a catenary file" );
            while( index < count && Tokens[ index ] != "node" ) { ++index; }
            continue;
        }
        // treść wpisu do endsuspension
        bool closed { false };
        while( index < count ) {
            auto const key { Tokens[ index++ ] };
            if( key == "endsuspension" ) { closed = true; break; }
            if( key == "node" ) {
                // brak endsuspension: ten wpis przepada, a następny czytany jest normalnie
                --index;
                break;
            }
            if( false == is_keyword( key ) ) {
                report( entry.name, "unexpected token \"" + key + "\"" );
                good = false;
                continue;
            }
            auto const list { values() };
            if( key == "support" ) {
                if( list.size() == 1 ) { entry.support = list.front(); }
                else { report( entry.name, "\"support\" needs exactly one node name" ); good = false; }
            }
            else if( key == "scheme" ) {
                double card { 0.0 };
                double execution { 0.0 };
                if( list.size() == 2 && to_number( list[ 0 ], card ) && to_number( list[ 1 ], execution ) ) {
                    entry.card = static_cast<int>( card );
                    entry.execution = static_cast<int>( execution );
                }
                else { report( entry.name, "\"scheme\" needs two numbers: catalogue card and variant" ); good = false; }
            }
            else if( key == "messenger" ) {
                entry.messenger.insert( entry.messenger.end(), list.begin(), list.end() );
            }
            else if( key == "contact" ) {
                entry.contact.insert( entry.contact.end(), list.begin(), list.end() );
            }
            else if( key == "insulators" ) {
                if( list.size() == 1 ) { entry.insulators = list.front(); }
                else { report( entry.name, "\"insulators\" needs exactly one set name" ); good = false; }
            }
            else if( key == "override" ) {
                if( list.size() == 2 ) { entry.overrides.emplace_back( list[ 0 ], list[ 1 ] ); }
                else { report( entry.name, "\"override\" needs a role and a part" ); good = false; }
            }
            else if( key == "skin" ) {
                if( list.size() == 1 ) { entry.skin = list.front(); }
                else { report( entry.name, "\"skin\" needs exactly one texture name" ); good = false; }
            }
            else if( key == "pole_skin" ) {
                if( list.size() == 1 ) { entry.pole_skin = list.front(); }
                else { report( entry.name, "\"pole_skin\" needs exactly one texture name" ); good = false; }
            }
            else if( key == "at" || key == "attach" || key == "rope" ) {
                auto *point { key == "at" ? entry.at : key == "attach" ? entry.attach : entry.rope };
                if( list.size() == 3 && to_number( list[ 0 ], point[ 0 ] ) && to_number( list[ 1 ], point[ 1 ] ) && to_number( list[ 2 ], point[ 2 ] ) ) {
                    ( key == "at" ? entry.has_at : key == "attach" ? entry.has_attach : entry.has_rope ) = true;
                }
                else { report( entry.name, "\"" + key + "\" needs three numbers: a point in scenery coordinates" ); good = false; }
            }
            else if( key == "shared_pole" ) {
                if( list.empty() ) { entry.shared_pole = true; }
                else { report( entry.name, "\"shared_pole\" takes no values" ); good = false; }
            }
            else if( key == "above_pole" ) {
                if( list.empty() ) { entry.above_pole = true; }
                else { report( entry.name, "\"above_pole\" takes no values" ); good = false; }
            }
            else if( key == "no_y" ) {
                if( list.empty() ) { entry.no_y = true; }
                else { report( entry.name, "\"no_y\" takes no values" ); good = false; }
            }
            else if( key == "arrester" ) {
                if( list.size() == 1 && to_number( list[ 0 ], entry.arrester_drop ) && entry.arrester_drop >= 0.0 && entry.arrester_drop <= 5.0 ) { entry.arrester = true; }
                else { report( entry.name, "\"arrester\" needs one number: metres below the default place, 0-5" ); entry.arrester_drop = 0.0; good = false; }
            }
            else if( key == "dismantled" ) {
                auto const state { list.size() == 1 ? dismantled_of( list[ 0 ] ) : -1 };
                if( state >= 0 ) { entry.dismantled = state; }
                else { report( entry.name, "\"dismantled\" needs one of: intact, wires, looted, poles, construction, messenger_only" ); good = false; }
            }
            else if( key == "dismantled_steady" ) {
                if( list.size() == 1 && ( list[ 0 ] == "hang" || list[ 0 ] == "off" ) ) { entry.dismantled_steady = list[ 0 ] == "off" ? 1 : 0; }
                else { report( entry.name, "\"dismantled_steady\" needs \"hang\" or \"off\"" ); good = false; }
            }
            else if( key == "dismantled_insulators" ) {
                if( list.size() == 1 && ( list[ 0 ] == "strut" || list[ 0 ] == "stay" || list[ 0 ] == "both" ) ) { entry.dismantled_insulators = list[ 0 ] == "strut" ? 1 : list[ 0 ] == "stay" ? 2 : 3; }
                else { report( entry.name, "\"dismantled_insulators\" needs \"strut\", \"stay\" or \"both\"" ); good = false; }
            }
            else if( key == "dismantled_turn" ) {
                if( list.size() == 1 && to_number( list[ 0 ], entry.dismantled_turn ) && std::abs( entry.dismantled_turn ) <= 75.0 ) { entry.has_dismantled_turn = true; }
                else { report( entry.name, "\"dismantled_turn\" needs one number of degrees, -75 to 75" ); entry.dismantled_turn = 0.0; good = false; }
            }
            else if( key == "dismantled_tilt" ) {
                if( list.size() == 1 && to_number( list[ 0 ], entry.dismantled_tilt ) && std::abs( entry.dismantled_tilt ) <= 75.0 ) { entry.has_dismantled_tilt = true; }
                else { report( entry.name, "\"dismantled_tilt\" needs one number of degrees, -75 to 75" ); entry.dismantled_tilt = 30.0; good = false; }
            }
            else if( key == "sign" ) {
                auto const *kind { list.empty() ? nullptr : sign_named( list[ 0 ] ) };
                auto good_sign { kind != nullptr && list.size() <= 4 };
                entry.sign_skin = 1;
                entry.sign_back = false;
                entry.sign_above = false;
                for( std::size_t k = 1; good_sign && k < list.size(); ++k ) {
                    if( list[ k ] == "back" && false == entry.sign_back ) { entry.sign_back = true; }
                    else if( list[ k ] == "above" && false == entry.sign_above ) { entry.sign_above = true; }
                    else if( k == 1 && list[ k ].size() == 1 && list[ k ][ 0 ] >= '1' && list[ k ][ 0 ] - '0' <= sign_skins( *kind ) ) { entry.sign_skin = list[ k ][ 0 ] - '0'; }
                    else { good_sign = false; }
                }
                if( good_sign ) { entry.sign = list[ 0 ]; }
                else { report( entry.name, "\"sign\" needs an indicator (we1, we2a, we3a, we4a-c, we8a-c, we9a-b), then optionally the texture variant, \"back\" and \"above\"" ); entry.sign.clear(); good = false; }
            }
            else if( key == "arrester_lead_at" ) {
                if( list.size() != 1 || false == to_number( list[ 0 ], entry.arrester_lead_at ) || std::abs( entry.arrester_lead_at ) < 0.3 || std::abs( entry.arrester_lead_at ) > 10.0 ) {
                    report( entry.name, "\"arrester_lead_at\" needs one number: metres from the pole to the clamp on the messenger, 0.3-10, negative - in the span on the other side of the pole" );
                    entry.arrester_lead_at = 1.0;
                    good = false;
                }
            }
            else if( key == "arrester_earth_at" ) {
                if( list.size() == 1 && to_number( list[ 0 ], entry.arrester_earth_at ) && entry.arrester_earth_at >= 0.1 && entry.arrester_earth_at <= 5.0 ) { entry.arrester_earth = true; }
                else { report( entry.name, "\"arrester_earth_at\" needs one number: metres from the pole along the earthing rope, 0.1-5" ); entry.arrester_earth_at = 0.30; good = false; }
            }
            else if( key == "arrester_away" ) {
                if( list.empty() ) { entry.arrester_away = true; }
                else { report( entry.name, "\"arrester_away\" takes no values" ); good = false; }
            }
            else if( key == "lean" ) {
                if( list.size() == 1 && to_number( list[ 0 ], entry.lean ) && std::abs( entry.lean ) <= 10.0 ) {}
                else { report( entry.name, "\"lean\" needs one number of degrees, up to 10" ); entry.lean = 0.0; good = false; }
            }
            else if( key == "pole_lift" ) {
                if( list.size() == 1 && to_number( list[ 0 ], entry.pole_lift ) && std::abs( entry.pole_lift ) <= kPoleLiftMax ) {}
                else { report( entry.name, "\"pole_lift\" needs one number of metres, up to 3: the pole raised (+) or lowered (-) against the rail head" ); entry.pole_lift = 0.0; good = false; }
            }
            else if( key == "foundation" ) {
                if( false == parse_foundation( list, entry.foundation_variant, entry.foundation_skin ) ) {
                    report( entry.name, "\"foundation\" needs two whole numbers 0-4: the execution and the texture of the cast foundation (0 - as the pole has it)" ); good = false;
                }
            }
            else if( key == "guy" ) {
                if( pole_guy guy; entry.guys.size() < kGuysMax && parse_guy( list, guy ) ) { entry.guys.push_back( guy ); }
                else { report( entry.name, std::string( guy_error ) ); good = false; }
            }
            else if( key == "pull_from" ) {
                if( list.size() == 1 ) { entry.pull_from = list.front(); }
                else { report( entry.name, "\"pull_from\" needs exactly one name: the pull-off on the next track this one goes on from" ); good = false; }
            }
            else if( key == "stay_shift" ) {
                if( list.size() == 1 && to_number( list[ 0 ], entry.stay_shift ) && std::abs( entry.stay_shift ) <= 2.5 + 1e-9 ) {}
                else { report( entry.name, "\"stay_shift\" needs one number from -2.5 to 2.5: the top mount moved up (+) or down (-), metres" ); entry.stay_shift = 0.0; good = false; }
            }
            else if( key == "strut_shift" ) {
                if( list.size() == 1 && to_number( list[ 0 ], entry.strut_shift ) && std::abs( entry.strut_shift ) <= 2.5 + 1e-9 ) {}
                else { report( entry.name, "\"strut_shift\" needs one number from -2.5 to 2.5: the bottom (strut) mount moved up (+) or down (-), metres" ); entry.strut_shift = 0.0; good = false; }
            }
            else if( key == "stay_gap" ) {
                if( list.size() == 1 && to_number( list[ 0 ], entry.stay_gap ) && entry.stay_gap >= 0.0 && entry.stay_gap <= 2.5 + 1e-9 ) {}
                else { report( entry.name, "\"stay_gap\" needs one number from 0 to 2.5: the stay clamp from the head clamp along the strut, metres" ); entry.stay_gap = 0.0; good = false; }
            }
            else if( key == "arms_spread" ) {
                if( list.size() == 1 && to_number( list[ 0 ], entry.arms_spread ) && entry.arms_spread >= 0.0 && entry.arms_spread <= 2.5 + 1e-9 ) {}
                else { report( entry.name, "\"arms_spread\" needs one number from 0 to 2.5: half the spacing of the arms of the set along the track, metres" ); entry.arms_spread = 0.0; good = false; }
            }
            else if( key == "stay_hole" ) {
                double hole { 0.0 };
                if( list.size() == 1 && to_number( list[ 0 ], hole ) && hole >= 0.0 && hole <= 50.0 ) { entry.stay_hole = static_cast<int>( hole ); }
                else { report( entry.name, "\"stay_hole\" needs one number: the hole of the stay end the pin goes through, from the eye, from 1" ); entry.stay_hole = 0; good = false; }
            }
            else if( key == "cord_band" ) {
                if( list.size() == 2 && to_number( list[ 1 ], entry.cord_band_at ) && std::abs( entry.cord_band_at ) <= 3.0 + 1e-9 ) { entry.cord_band = list[ 0 ]; }
                else { report( entry.name, "\"cord_band\" needs a part and a number from -3 to 3: the band on the strut the cord goes to and its distance from the head clamp (+ towards the pole), metres" ); entry.cord_band.clear(); good = false; }
            }
            else if( key == "cord_shift" ) {
                if( list.size() == 1 && to_number( list[ 0 ], entry.cord_shift ) && std::abs( entry.cord_shift ) <= 2.5 + 1e-9 ) {}
                else { report( entry.name, "\"cord_shift\" needs one number from -2.5 to 2.5: the cord clamp moved along the steady arm tube, towards the pole (+), metres" ); entry.cord_shift = 0.0; good = false; }
            }
            else if( key == "rope_shift" ) {
                if( list.size() == 1 && to_number( list[ 0 ], entry.rope_shift ) && std::abs( entry.rope_shift ) <= 2.5 + 1e-9 ) {}
                else { report( entry.name, "\"rope_shift\" needs one number from -2.5 to 2.5: the messenger moved along the cantilever, towards the pole (+), metres" ); entry.rope_shift = 0.0; good = false; }
            }
            else if( key == "turn_by_hand" ) {
                if( list.size() == 1 && to_number( list[ 0 ], entry.turn_by_hand ) && std::abs( entry.turn_by_hand ) <= 30.0 + 1e-9 ) {}
                else { report( entry.name, "\"turn_by_hand\" needs one number of degrees, up to 30: the cantilever turned on its hinge" ); entry.turn_by_hand = 0.0; good = false; }
            }
            else if( key == "spread" ) {
                if( list.size() == 3 && to_number( list[ 0 ], entry.spread[ 0 ] ) && to_number( list[ 1 ], entry.spread[ 1 ] ) && to_number( list[ 2 ], entry.spread[ 2 ] ) ) { entry.has_spread = true; }
                else { report( entry.name, "\"spread\" needs three numbers: the point on the console in the plane of the cantilever" ); good = false; }
            }
            else if( key == "umbrella" ) {
                if( list.size() == 1 ) { entry.umbrella = list.front(); }
                else { report( entry.name, "\"umbrella\" needs exactly one name" ); good = false; }
            }
            else if( key == "pole" ) {
                if( list.size() == 4 && to_number( list[ 1 ], entry.pole[ 0 ] ) && to_number( list[ 2 ], entry.pole[ 1 ] ) && to_number( list[ 3 ], entry.pole[ 2 ] ) ) {
                    entry.pole_type = list[ 0 ];
                    entry.has_pole = true;
                }
                else { report( entry.name, "\"pole\" needs a pole type and three numbers: the pole axis at the rail head in scenery coordinates" ); good = false; }
            }
        }
        if( false == closed ) { report( entry.name, "missing \"endsuspension\"" ); good = false; }
        if( good ) {
            if( entry.has_at || entry.has_attach || entry.has_rope || entry.has_pole ) {
                // wpis z punktami podanymi wprost: konstrukcja i przęsła nie są potrzebne, ale punkty muszą być w komplecie
                if( false == entry.has_at || false == ( entry.has_attach || entry.has_pole ) ) { report( entry.name, R"(explicit points need "at" and either "attach" or "pole")" ); good = false; }
                if( entry.has_attach && entry.has_pole ) { report( entry.name, R"("attach" and "pole" can't be used together)" ); good = false; }
                if( entry.card == 0 ) { report( entry.name, "explicit points need a \"scheme\"" ); good = false; }
                if( false == entry.umbrella.empty() && false == entry.has_pole ) { report( entry.name, R"("umbrella" needs a "pole")" ); good = false; }
                if( entry.shared_pole && false == entry.has_pole ) { report( entry.name, R"("shared_pole" needs a "pole")" ); good = false; }
                if( entry.has_spread && false == entry.has_pole ) { report( entry.name, R"("spread" needs a "pole")" ); good = false; }
            }
            else {
                if( entry.support.empty() ) { report( entry.name, "missing \"support\"" ); good = false; }
                if( entry.messenger.empty() && entry.contact.empty() ) { report( entry.name, R"(no spans listed under "messenger" or "contact")" ); good = false; }
            }
            if( entry.messenger.size() > 2 ) { report( entry.name, "more than two spans listed under \"messenger\"" ); good = false; }
            if( entry.name.empty() || entry.name == "none" ) { entry.name.clear(); }
            else if( false == names.insert( entry.name ).second ) { report( entry.name, "duplicate suspension name" ); good = false; }
        }
        if( good ) { Output.entries.push_back( entry ); }
    }
    if( References ) { check_chain_references( Output, Source, Errors ); }
}

// łańcuchy wskazują podwieszenia z tego samego pliku: brakujące nazwy to błąd całego łańcucha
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
    if( false == Entry.pole_skin.empty() ) { text += " pole_skin " + Entry.pole_skin; }
    if( Entry.has_at ) { text += " at " + point( Entry.at ); }
    if( Entry.has_rope ) { text += " rope " + point( Entry.rope ); }
    if( Entry.has_attach ) { text += " attach " + point( Entry.attach ); }
    if( Entry.has_pole ) { text += " pole " + Entry.pole_type + " " + point( Entry.pole ); }
    if( false == Entry.umbrella.empty() ) { text += " umbrella " + Entry.umbrella; }
    if( Entry.has_spread ) { text += " spread " + point( Entry.spread.data() ); }
    if( Entry.shared_pole ) { text += " shared_pole"; }
    if( Entry.above_pole ) { text += " above_pole"; }
    if( Entry.no_y ) { text += " no_y"; }
    if( Entry.stay_shift != 0.0 ) { text += " stay_shift " + number( Entry.stay_shift, 3 ); }
    if( Entry.strut_shift != 0.0 ) { text += " strut_shift " + number( Entry.strut_shift, 3 ); }
    if( Entry.turn_by_hand != 0.0 ) { text += " turn_by_hand " + number( Entry.turn_by_hand, 2 ); }
    if( Entry.lean != 0.0 ) { text += " lean " + number( Entry.lean, 2 ); }
    if( Entry.pole_lift != 0.0 ) { text += " pole_lift " + number( Entry.pole_lift, 3 ); }
    text += write_guys( Entry.guys );
    text += write_foundation( Entry.foundation_variant, Entry.foundation_skin );
    if( Entry.arrester ) {
        text += " arrester " + number( Entry.arrester_drop, 2 ) + ( Entry.arrester_away ? " arrester_away" : "" );
        if( Entry.arrester_earth ) { text += " arrester_earth_at " + number( Entry.arrester_earth_at, 2 ); }
        if( Entry.arrester_lead_at != 1.0 ) { text += " arrester_lead_at " + number( Entry.arrester_lead_at, 2 ); }
    }
    if( Entry.dismantled >= 0 ) { text += std::string( " dismantled " ) + dismantled_name( Entry.dismantled ); }
    if( Entry.dismantled_steady >= 0 ) { text += Entry.dismantled_steady == 1 ? " dismantled_steady off" : " dismantled_steady hang"; }
    if( Entry.dismantled_insulators > 0 ) {
        text += Entry.dismantled_insulators == 1 ? " dismantled_insulators strut" : Entry.dismantled_insulators == 2 ? " dismantled_insulators stay" : " dismantled_insulators both";
    }
    if( Entry.has_dismantled_turn ) { text += " dismantled_turn " + number( Entry.dismantled_turn, 1 ); }
    if( Entry.has_dismantled_tilt ) { text += " dismantled_tilt " + number( Entry.dismantled_tilt, 1 ); }
    if( Entry.stay_gap != 0.0 ) { text += " stay_gap " + number( Entry.stay_gap, 3 ); }
    if( Entry.arms_spread != 0.0 ) { text += " arms_spread " + number( Entry.arms_spread, 3 ); }
    if( Entry.rope_shift != 0.0 ) { text += " rope_shift " + number( Entry.rope_shift, 3 ); }
    if( Entry.cord_shift != 0.0 ) { text += " cord_shift " + number( Entry.cord_shift, 3 ); }
    if( Entry.stay_hole != 0 ) { text += " stay_hole " + std::to_string( Entry.stay_hole ); }
    if( false == Entry.cord_band.empty() ) { text += " cord_band " + Entry.cord_band + " " + number( Entry.cord_band_at, 3 ); }
    if( false == Entry.pull_from.empty() ) { text += " pull_from " + Entry.pull_from; }
    if( false == Entry.sign.empty() ) { text += " sign " + Entry.sign + ( Entry.sign_skin > 1 ? " " + std::to_string( Entry.sign_skin ) : std::string() ) + ( Entry.sign_back ? " back" : "" ) + ( Entry.sign_above ? " above" : "" ); }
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
    if( Entry.dismantled > 0 ) { text += std::string( " dismantled " ) + dismantled_name( Entry.dismantled ); }
    if( Entry.dismantled == 5 && false == Entry.dismantled_hangers ) { text += " dismantled_hangers off"; }
    if( false == Entry.middle.empty() ) {
        text += " middle " + Entry.middle + ( Entry.middle_device != "0406" ? " middle_device " + Entry.middle_device : std::string() );
        if( Entry.middle_heights[ 0 ] > 0.0 || Entry.middle_heights[ 1 ] > 0.0 ) { text += " middle_height " + number( Entry.middle_heights[ 0 ] ) + " " + number( Entry.middle_heights[ 1 ] ); }
        if( Entry.middle_dismantled >= 0 ) { text += " middle_dismantled " + anchor_wreck_name( Entry.middle_dismantled ); }
        if( false == Entry.middle_skin.empty() ) { text += " middle_skin " + Entry.middle_skin; }
        if( false == Entry.middle_ground[ 0 ].empty() || false == Entry.middle_ground[ 1 ].empty() ) {
            text += " middle_ground";
            for( auto const &side : Entry.middle_ground ) {
                text += " " + std::to_string( side.size() );
                for( auto const height : side ) { text += " " + number( height ); }
            }
        }
    }
    for( auto const &[ wireName, holderName ] : Entry.messenger_from ) { text += " messenger_from " + wireName + " " + holderName; }
    for( auto const &listed : Entry.second_net ) { text += " second_net " + listed; }
    for( auto const end : { 0, 1 } ) {
        if( false == Entry.isolated[ end ] ) { continue; }
        text += end == 0 ? " isolated start" : " isolated end";
        if( Entry.isolated_at[ end ] >= 0.0 ) { text += " at " + number( std::round( Entry.isolated_at[ end ] * 100.0 ) / 100.0 ); }
        if( Entry.isolated_hidden[ end ] ) { text += " hidden"; }
    }
    for( auto const &shared : Entry.shared ) { text += " shared " + shared.first + ( shared.second ? " on" : " off" ); }
    for( auto const &insulator : Entry.insulators ) {
        text += " insulator " + insulator.after + " " + insulator.kind + " " + ( insulator.power.empty() ? std::string( "-" ) : insulator.power );
        if( insulator.at >= 0.0 ) { text += " at " + number( std::round( insulator.at * 100.0 ) / 100.0 ); }
        if( false == insulator.skin.empty() ) { text += " skin " + insulator.skin; }
        if( false == insulator.name.empty() ) { text += " name " + insulator.name; }
    }
    for( auto const &connection : Entry.connections ) {
        text += " connection " + connection.after + " " + connection.card + " " + connection.other;
        if( connection.at >= 0.0 ) { text += " at " + number( std::round( connection.at * 100.0 ) / 100.0 ); }
    }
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
    default: return "intact";
    }
}

int dismantled_of( std::string_view const Name ) {
    if( Name == "intact" ) { return 0; }
    if( Name == "wires" ) { return 1; }
    if( Name == "looted" ) { return 2; }
    if( Name == "construction" ) { return 4; }
    if( Name == "messenger_only" ) { return 5; }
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
    text += " at " + number( Entry.at[ 0 ] ) + " " + number( Entry.at[ 1 ] ) + " " + number( Entry.at[ 2 ] );
    if( false == Entry.cabin ) {
        text += " voltage " + number( Entry.voltage ) + " internal " + number( Entry.internal );
        if( Entry.recuperation ) { text += " recuperation"; }
    }
    for( auto const &outlet : Entry.outlets ) {
        text += " outlet " + outlet.name;
        if( false == outlet.disconnector.empty() ) { text += " disconnector " + outlet.disconnector; }
        if( outlet.trip > 0.0 ) { text += " trip " + number( outlet.trip ); }
        if( outlet.reclose != 1.0 ) { text += " reclose " + number( outlet.reclose ); }
        if( outlet.repeat != 3 ) { text += " repeat " + std::to_string( outlet.repeat ); }
        if( outlet.lockout != 60.0 ) { text += " lockout " + number( outlet.lockout ); }
        if( false == outlet.partner.empty() ) { text += " partner " + outlet.partner; }
    }
    return text + " endsubstation";
}

std::string write_earthing( earthing const &Entry ) {

    auto const number = []( double const Value ) {
        std::ostringstream stream;
        stream.imbue( std::locale::classic() );
        stream << Value;
        return stream.str();
    };
    std::string text { "node " + number( Entry.range_max ) + " " + number( Entry.range_min ) + " " + ( Entry.name.empty() ? std::string( "none" ) : Entry.name ) + " earthing" };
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
        text += " holder " + holder.pole;
        if( holder.arm ) { text += " arm"; }
        if( holder.longer ) { text += " long"; }
        if( holder.away ) { text += " away"; }
        if( holder.raise != 0.0 ) { text += " raise " + number( std::round( holder.raise * 1000.0 ) / 1000.0 ); }
        if( holder.shift != 0.0 ) { text += " shift " + number( std::round( holder.shift * 1000.0 ) / 1000.0 ); }
        if( holder.nojumper ) { text += " nojumper"; }
        if( holder.bare ) { text += " bare"; }
        if( holder.jumper_shift != 0.0 ) { text += " jumper_shift " + number( std::round( holder.jumper_shift * 1000.0 ) / 1000.0 ); }
        if( holder.limiter != 0 ) { text += holder.limiter == 1 ? " limiter near" : " limiter far"; }
        if( false == holder.feeder_arm.empty() ) { text += " feeder_arm " + holder.feeder_arm; }
        if( false == holder.lpn_model.empty() ) { text += " lpn_model " + holder.lpn_model; }
        if( false == holder.skin.empty() ) { text += " holder_skin " + holder.skin; }
        if( holder.fresh ) { text += " new"; }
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
    if( false == Entry.skin.empty() ) { text += " skin " + Entry.skin; }
    for( int mast = 0; mast < 2; ++mast ) {
        // pojedynczy element dźwigara: zamiast drugiego słupa koniec wspornika
        text += ( Entry.masts[ mast ].empty() ? std::string( " tip" ) : " mast " + Entry.masts[ mast ] ) + " " + number( Entry.points[ mast ][ 0 ], 3 ) + " " + number( Entry.points[ mast ][ 1 ], 3 ) + " " + number( Entry.points[ mast ][ 2 ], 3 );
    }
    // odciągi nóg: " guy <h> ..." z write_guys z numerem słupa wstawionym za słowem
    for( int mast = 0; mast < 2; ++mast ) {
        if( Entry.masts[ mast ].empty() ) { continue; }
        for( auto const &guy : Entry.guys[ static_cast<std::size_t>( mast ) ] ) {
            text += " guy " + std::to_string( mast + 1 ) + write_guys( { guy } ).substr( 4 );
        }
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
    if( false == Entry.gantry.empty() ) { text += " gantry " + Entry.gantry + " " + std::to_string( Entry.mast + 1 ); }
    text += " toward " + point( Entry.toward.data() ) + " distance " + number( Entry.distance, 1 );
    if( false == Entry.color.empty() ) { text += " color " + Entry.color; }
    if( false == Entry.top_color.empty() ) { text += " top_color " + Entry.top_color; }
    if( Entry.elongation != 0.0 ) { text += " elongation " + number( Entry.elongation, 3 ); }
    if( Entry.missing != 0 ) { text += std::format( " missing {}", Entry.missing ); }
    if( Entry.ground != -0.50 ) { text += " ground " + number( Entry.ground, 2 ); }
    if( Entry.height > 0.0 ) { text += " height " + number( Entry.height, 3 ); }
    if( Entry.rope_height > 0.0 ) { text += " rope_height " + number( Entry.rope_height, 3 ); }
    if( false == Entry.insulators.empty() ) { text += " insulators " + Entry.insulators; }
    if( Entry.old_guide ) { text += " guide old"; }
    if( Entry.dismantled >= 0 ) { text += " dismantled " + anchor_wreck_name( Entry.dismantled ); }
    if( Entry.dismantled_weights == 1 ) { text += " dismantled_weights scattered"; }
    if( Entry.dismantled_weights == 2 ) { text += " dismantled_weights scrapped"; }
    if( Entry.dismantled_lift != 0.0 ) { text += " dismantled_lift " + number( Entry.dismantled_lift, 3 ); }
    if( false == Entry.skin.empty() ) { text += " skin " + Entry.skin; }
    if( Entry.pole_lift != 0.0 ) { text += " pole_lift " + number( Entry.pole_lift, 3 ); }
    text += write_guys( Entry.guys );
    text += write_foundation( Entry.foundation_variant, Entry.foundation_skin );
    return text + " endanchor";
}

double support_data::half_width( double const Height ) const {
    if( height <= 0.0 ) { return 0.5 * width_base; }
    auto const t { std::clamp( Height / height, 0.0, 1.0 ) };
    return 0.5 * ( width_base + ( width_top - width_base ) * t );
}

bool support_registry::load( std::string const &Filename, std::vector<std::string> &Errors ) {

    std::ifstream file { Filename };
    if( !file ) { return false; }
    std::string line;
    std::string model;
    support_data data;
    bool inside { false };
    int linenumber { 0 };
    auto const report = [ & ]( std::string const &Reason ) {
        Errors.push_back( "Bad support registry \"" + Filename + "\" (line " + std::to_string( linenumber ) + "): " + Reason );
    };
    while( std::getline( file, line ) ) {
        ++linenumber;
        if( auto const comment { line.find( "//" ) }; comment != std::string::npos ) { line.erase( comment ); }
        line = trim( line );
        if( line.empty() ) { continue; }
        if( false == inside ) {
            // support <ścieżka modelu> {
            std::istringstream stream { line };
            std::string keyword;
            std::string brace;
            stream >> keyword >> model >> brace;
            if( keyword != "support" || model.empty() || brace != "{" ) { report( "expected: support <model path> {" ); continue; }
            data = support_data();
            inside = true;
            continue;
        }
        if( line == "}" ) {
            if( data.type.empty() ) { report( "support \"" + model + R"(" has no "type")" ); }
            else if( data.height <= 0.0 || data.width_base <= 0.0 || data.width_top <= 0.0 ) { report( "support \"" + model + "\" needs positive height, width_base and width_top" ); }
            else { m_supports[ normalize_path( model ) ] = data; }
            inside = false;
            continue;
        }
        auto const colon { line.find( ':' ) };
        if( colon == std::string::npos ) { report( "expected: <key>: <value>" ); continue; }
        auto const key { trim( line.substr( 0, colon ) ) };
        auto const value { trim( line.substr( colon + 1 ) ) };
        if( key == "type" ) { data.type = value; }
        else if( key == "height" || key == "width_base" || key == "width_top" ) {
            double number { 0.0 };
            if( false == to_number( value, number ) ) { report( "\"" + key + "\" isn't a number" ); continue; }
            if( key == "height" ) { data.height = number; }
            else if( key == "width_base" ) { data.width_base = number; }
            else { data.width_top = number; }
        }
        else { report( "unknown key \"" + key + "\"" ); }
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
    auto const shift = [ & ]( double *Point ) { for( int i = 0; i < 3; ++i ) { Point[ i ] += Sign * Offset[ i ]; } };
    for( auto &entry : File.entries ) {
        shift( entry.at ); shift( entry.attach ); shift( entry.rope ); shift( entry.pole ); shift( entry.spread.data() );
    }
    for( auto &anchor : File.anchors ) { shift( anchor.pole ); shift( anchor.toward.data() ); }
    for( auto &gantry : File.gantries ) { shift( gantry.points[ 0 ] ); shift( gantry.points[ 1 ] ); }
    for( auto &station : File.substations ) { shift( station.at ); }
}

bool parse_guy( std::vector<std::string> const &Values, pole_guy &Guy ) {
    if( Values.size() != 6 ) { return false; }
    pole_guy guy;
    double load { 0.0 }, insulated { 0.0 }, point { 0.0 };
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
    auto const whole = []( double const Value ) { return Value >= 0.0 && Value <= kFoundationVariants && std::abs( Value - std::round( Value ) ) < 1e-9; };
    if( Values.size() != 2 || false == to_number( Values[ 0 ], variant ) || false == to_number( Values[ 1 ], skin ) || false == whole( variant ) || false == whole( skin ) ) {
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
    return " foundation " + std::to_string( Variant ) + " " + std::to_string( Skin );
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
        text += " guy " + number( guy.heading, 2 ) + " " + number( guy.distance, 3 ) + " " + number( guy.height, 3 ) + " " + std::to_string( guy.load )
            + ( guy.insulated ? " 1 " : " 0 " ) + std::to_string( guy.point );
    }
    return text;
}

} // namespace catenary
