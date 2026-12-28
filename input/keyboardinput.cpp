/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "utilities/stringhash.h"
#include <algorithm>
#include <filesystem>
#include <fstream>
#include <system_error>
#include "input/keyboardinput.h"
#include "input/movementaxis.h"
#include "utilities/globalsession.h"
#include "utilities/Logs.h"
#include "utilities/parser.h"
#include "utilities/utilities.h"

namespace input {

std::array<char, GLFW_KEY_LAST + 1> keys { GLFW_RELEASE };
bool key_alt;
bool key_ctrl;
bool key_shift;

}

std::unordered_map<int, std::string> keyboard_input::keytonamemap =
{
    { GLFW_KEY_0, "0" },
    { GLFW_KEY_1, "1" },
    { GLFW_KEY_2, "2" },
    { GLFW_KEY_3, "3" },
    { GLFW_KEY_4, "4" },
    { GLFW_KEY_5, "5" },
    { GLFW_KEY_6, "6" },
    { GLFW_KEY_7, "7" },
    { GLFW_KEY_8, "8" },
    { GLFW_KEY_9, "9" },
    { GLFW_KEY_MINUS, "-" },
    { GLFW_KEY_EQUAL, "=" },
    { GLFW_KEY_A, "a" },
    { GLFW_KEY_B, "b" },
    { GLFW_KEY_C, "c" },
    { GLFW_KEY_D, "d" },
    { GLFW_KEY_E, "e" },
    { GLFW_KEY_F, "f" },
    { GLFW_KEY_G, "g" },
    { GLFW_KEY_H, "h" },
    { GLFW_KEY_I, "i" },
    { GLFW_KEY_J, "j" },
    { GLFW_KEY_K, "k" },
    { GLFW_KEY_L, "l" },
    { GLFW_KEY_M, "m" },
    { GLFW_KEY_N, "n" },
    { GLFW_KEY_O, "o" },
    { GLFW_KEY_P, "p" },
    { GLFW_KEY_Q, "q" },
    { GLFW_KEY_R, "r" },
    { GLFW_KEY_S, "s" },
    { GLFW_KEY_T, "t" },
    { GLFW_KEY_U, "u" },
    { GLFW_KEY_V, "v" },
    { GLFW_KEY_W, "w" },
    { GLFW_KEY_X, "x" },
    { GLFW_KEY_Y, "y" },
    { GLFW_KEY_Z, "z" },
    { GLFW_KEY_MINUS, "-" },
    { GLFW_KEY_EQUAL, "=" },
    { GLFW_KEY_BACKSPACE, "backspace" },
    { GLFW_KEY_LEFT_BRACKET, "[" },
    { GLFW_KEY_RIGHT_BRACKET, "]" },
    { GLFW_KEY_BACKSLASH, "\\" },
    { GLFW_KEY_SEMICOLON, ";" },
    { GLFW_KEY_APOSTROPHE, "'" },
    { GLFW_KEY_ENTER, "enter" },
    { GLFW_KEY_COMMA, "," },
    { GLFW_KEY_PERIOD, "." },
    { GLFW_KEY_SLASH, "/" },
    { GLFW_KEY_SPACE, "space" },
    { GLFW_KEY_PAUSE, "pause" },
    { GLFW_KEY_INSERT, "insert" },
    { GLFW_KEY_DELETE, "delete" },
    { GLFW_KEY_HOME, "home" },
    { GLFW_KEY_END, "end" },
    { GLFW_KEY_KP_DIVIDE, "num_/" },
    { GLFW_KEY_KP_MULTIPLY, "num_*" },
    { GLFW_KEY_KP_SUBTRACT, "num_-" },
    { GLFW_KEY_KP_7, "num_7" },
    { GLFW_KEY_KP_8, "num_8" },
    { GLFW_KEY_KP_9, "num_9" },
    { GLFW_KEY_KP_ADD, "num_+" },
    { GLFW_KEY_KP_4, "num_4" },
    { GLFW_KEY_KP_5, "num_5" },
    { GLFW_KEY_KP_6, "num_6" },
    { GLFW_KEY_KP_1, "num_1" },
    { GLFW_KEY_KP_2, "num_2" },
    { GLFW_KEY_KP_3, "num_3" },
    { GLFW_KEY_KP_ENTER, "num_enter" },
    { GLFW_KEY_KP_0, "num_0" },
    { GLFW_KEY_KP_DECIMAL, "num_." },
    { GLFW_KEY_F1, "f1" },
    { GLFW_KEY_F2, "f2" },
    { GLFW_KEY_F3, "f3" },
    { GLFW_KEY_F4, "f4" },
    { GLFW_KEY_F5, "f5" },
    { GLFW_KEY_F6, "f6" },
    { GLFW_KEY_F7, "f7" },
    { GLFW_KEY_F8, "f8" },
    { GLFW_KEY_F9, "f9" },
    { GLFW_KEY_F10, "f10" },
    { GLFW_KEY_F11, "f11" },
    { GLFW_KEY_F12, "f12" },
    { GLFW_KEY_TAB, "tab" },
    { GLFW_KEY_ESCAPE, "esc" },
    { GLFW_KEY_LEFT, "left" },
    { GLFW_KEY_RIGHT, "right" },
    { GLFW_KEY_UP, "up" },
    { GLFW_KEY_DOWN, "down" },
    { GLFW_KEY_PAGE_UP, "page_up" },
    { GLFW_KEY_PAGE_DOWN, "page_down" },
};
namespace fs = std::filesystem;

namespace {

// the file of the user's profile, or the one of the game folder when the profile has none
std::string bindingsPath() {

    if( auto const iniPath { user_config_path( "eu07_input-keyboard.ini" ) }; !iniPath.empty() && fs::exists( iniPath ) ) {
        return iniPath.string();
    }
    return "eu07_input-keyboard.ini";
}

} // namespace

// the key code after one word of an entry: a modifier is added, "none" clears it all, a key replaces the one before it and keeps
// the modifiers, one the game doesn't know is logged
int keyboard_input::key_word( std::string const &Word, int Keycode, key_names const &Keys ) {

    if( Word == "shift" ) { return Keycode | keymodifier::shift; }
    if( Word == "ctrl" )  { return Keycode | keymodifier::control; }
    if( Word == "none" )  { return 0; }
    // regular key, convert it to glfw key code
    auto const keylookup = Keys.find( Word );
    if( keylookup == Keys.end() ) {

        WriteLog( "Keyboard binding included unrecognized key, \"" + Word + "\"" );
        return Keycode;
    }
    // replace any existing binding, preserve modifiers
    // (protection from cases where there's more than one key listed in the entry)
    return keylookup->second | Keycode & 0xffff0000;
}

bool
keyboard_input::recall_bindings() {

    return recall_bindings( bindingsPath() );
}

bool
keyboard_input::recall_bindings( std::string_view const path ) {

	bindingsFile = path; // the bindings are saved where they were read from, so that the changes are read back
	cParser bindingparser(bindingsFile, cParser::buffer_FILE);

	bindingparser.skipComments = false;
    if( false == bindingparser.ok() ) {
        return false;
    }

    // build helper translation tables
    std::unordered_map<std::string, user_command, string_hash, std::equal_to<>> nametocommandmap;
    std::size_t commandid = 0;
    for( auto const &description : simulation::Commands_descriptions ) {
        nametocommandmap.try_emplace(
            description.name,
            static_cast<user_command>( commandid ) );
        ++commandid;
    }
	key_names nametokeymap;

	for (auto const &[keycode, keyname] : keytonamemap) {
		nametokeymap.try_emplace(keyname, keycode);
	}

    // NOTE: to simplify things we expect one entry per line, and whole entry in one line
    while( true == bindingparser.getTokens( 1, true, "\n\r" ) ) {

        std::string bindingentry;
        bindingparser >> bindingentry;
        cParser entryparser( bindingentry );
        entryparser.skipComments = false;
        if( true == entryparser.getTokens( 1, true, "\n\r\t " ) ) {

            std::string commandname;
            entryparser >> commandname;

            auto const lookup = nametocommandmap.find( commandname );
            if( lookup == nametocommandmap.end() ) {

                WriteLog( "Keyboard binding defined for unknown command, \"" + commandname + "\"" );
            }
            else {
                recall_entry( entryparser, lookup->second, nametokeymap );
            }
        }
    }

    return true;
}

// the words of one entry after the name of its command: the modifiers and the key, then the description after "//"; the binding
// is set after each word, with what the entry had until then
void keyboard_input::recall_entry( cParser &Entry, user_command const Command, key_names const &Keys ) {

    int keycode = 0;
    std::string description = "";
    bool descriptionStarted = false;
    while( Entry.getTokens( 1, true, "\n\r\t " ) ) {

        std::string bindingkeyname;
        Entry >> bindingkeyname;

        // Parse command description, starting with "//".
        // GE#622: At some point, rewind this and add translation keys instead for multilingual support.
        // This can't be done now as by default this would destroy all command descriptions,
        // which are used by Starter.
        // Do this when szczawik's Starter becomes deprecated or implements command descriptions in some other way.
        if (descriptionStarted) {
            if (description.size() > 0) {
                description += " ";
            }
            description += bindingkeyname;
        } else if (bindingkeyname == "//") {
            descriptionStarted = true;
        } else {
            keycode = key_word( bindingkeyname, keycode, Keys );
        }

        std::tuple<int, std::string> binding{keycode, description};
        m_bindingsetups.insert_or_assign(Command, binding);
        m_recalled.insert( Command );
    }
}

void keyboard_input::yield_default( user_command const Command ) {

    auto const own { m_bindingsetups.find( Command ) };
    if( own == m_bindingsetups.end() || m_recalled.contains( Command ) ) {
        // no default to yield, or the file binds the command itself: the choice of the player
        return;
    }
    auto const key { std::get<int>( own->second ) };
    if( key == 0 ) {
        return;
    }
    auto const taken { std::ranges::find_if( m_bindingsetups, [this, Command, key]( auto const &Setup ) {
        return Setup.first != Command && std::get<int>( Setup.second ) == key && m_recalled.contains( Setup.first ); } ) };
    if( taken == m_bindingsetups.end() ) {
        return;
    }
    WriteLog(
        "Keyboard binding: \"" + simulation::Commands_descriptions[ static_cast<std::size_t>( Command ) ].name + "\" is left without a key, its default one is bound to \""
        + simulation::Commands_descriptions[ static_cast<std::size_t>( taken->first ) ].name + "\" in " + fs::path( bindingsFile ).filename().string() );
    std::get<int>( own->second ) = 0;
}

void keyboard_input::dump_bindings() const
{
	// written beside the file and moved over it, so that a failed write leaves the old bindings in place
	std::filesystem::path const temporaryFile { bindingsFile + ".tmp" };
	std::ofstream stream(temporaryFile, std::ios_base::binary | std::ios_base::trunc);

	if (!stream.is_open()) {
		ErrorLog("failed to save keyboard config");
		return;
	}

	for (auto const &[boundcommand, setup] : m_bindingsetups) {
		stream << simulation::Commands_descriptions[static_cast<std::size_t>(boundcommand)].name << ' ';

		int keycode = std::get<int>(setup);
		if (auto it = keytonamemap.find(keycode & 0xFFFF); it != keytonamemap.end()) {
			if (keycode & keymodifier::control)
				stream << "ctrl ";
			if (keycode & keymodifier::shift)
				stream << "shift ";

			stream << it->second;
		} else {
			stream << "none";
		}

        if (std::string description = std::get<std::string>(setup); description.size() > 0)
            stream << " // " << description;
        stream << "\r\n";
	}

	stream.close();
	std::error_code error;
	if (!stream.fail()) {
		fs::rename(temporaryFile, bindingsFile, error);
	}
	if (stream.fail() || error) {
		ErrorLog("failed to save keyboard config");
		fs::remove(temporaryFile, error);
	}
}

bool
keyboard_input::key( int const Key, int const Action ) {

    bool modifier( false );

    if( Key == GLFW_KEY_LEFT_SHIFT || Key == GLFW_KEY_RIGHT_SHIFT) {
        // update internal state, but don't bother passing these
        input::key_shift =
            Action == GLFW_RELEASE ? false : true;
        modifier = true;
        // whenever shift key is used it may affect currently pressed movement keys, so check and update these
    }
    if( Key == GLFW_KEY_LEFT_CONTROL || Key == GLFW_KEY_RIGHT_CONTROL) {
        // update internal state, but don't bother passing these
        input::key_ctrl =
            Action == GLFW_RELEASE ? false : true;
        modifier = true;
    }
    if( Key == GLFW_KEY_LEFT_ALT || Key == GLFW_KEY_RIGHT_ALT) {
        // update internal state, but don't bother passing these
        input::key_alt =
            Action == GLFW_RELEASE ? false : true;
    }

    if( Key == -1 ) { return false; }

    // store key state
    input::keys[ Key ] = static_cast<char>( Action );

    if( true == movement_key( Key, Action ) ) {
        // if the received key was one of movement keys, it's been handled and we don't need to bother further
        return true;
    }

    // include active modifiers for currently pressed key, except if the key is a modifier itself
    auto key =
        Key
        | ( ( false == modifier && input::key_shift ) ? keymodifier::shift : 0 )
        | ( ( false == modifier && input::key_ctrl ) ? keymodifier::control : 0 );

    if( Action == GLFW_RELEASE ) {
        if( auto const stored = m_modsforkeys.find( Key ); stored != m_modsforkeys.end() ) {
            key = stored->second;
        }
        m_modsforkeys.erase( Key );
    } else {
        m_modsforkeys[ Key ] = key;
    }

    auto const lookup = m_bindings.find( key );
    if( lookup == m_bindings.end() ) {
        // no binding for this key
        return false;
    }

    // NOTE: basic keyboard controls don't have any parameters
    // as we haven't yet implemented either item id system or multiplayer, the 'local' controlled vehicle and entity have temporary ids of 0
	m_relay.post( lookup->second, 0, 0, Action, 0 );
    m_command = Action == GLFW_RELEASE ? user_command::none : lookup->second;

    return true;
}

int
keyboard_input::key( int const Key ) const {

    return input::keys[ Key ];
}

void
keyboard_input::bind() {
	using enum user_command;
	m_bindings.clear();

    for( auto const &[setupcommand, setupbinding] : m_bindingsetups ) {

        m_bindings[ std::get<int>(setupbinding) ] = setupcommand;
    }

    // cache movement key bindings
    m_bindingscache.forward = binding( moveforward );
    m_bindingscache.back = binding( moveback );
    m_bindingscache.left = binding( moveleft );
    m_bindingscache.right = binding( moveright );
    m_bindingscache.up = binding( moveup );
    m_bindingscache.down = binding( movedown );
    m_movementsheld.clear();
}

int
keyboard_input::binding( user_command const Command ) const {

    for( auto const &[bindingkey, bindingcommand] : m_bindings ) {
        if( bindingcommand == Command ) {
            return bindingkey;
        }
    }
    return -1;
}

int
keyboard_input::movement_binding( int const Key ) const {

    auto const ismovement { [ this ]( int const Binding ) {
        return Binding == m_bindingscache.forward || Binding == m_bindingscache.back || Binding == m_bindingscache.left || Binding == m_bindingscache.right || Binding == m_bindingscache.up || Binding == m_bindingscache.down; } };

    if( auto const modified {
            Key
            | ( input::key_shift ? keymodifier::shift : 0 )
            | ( input::key_ctrl ? keymodifier::control : 0 ) };
        ismovement( modified ) ) {
        return modified;
    }
    // a command of its own bound with these modifiers doesn't take the key away from the movement bound without any
    return ismovement( Key ) ? Key : -1;
}

bool
keyboard_input::movement_key( int const Key, int const Action ) {

    if( Action == GLFW_PRESS ) {
        // a new press, also of a key whose release never came
        m_movementsheld.erase( Key );
    }
    else if( auto const held { m_movementsheld.find( Key ) }; held != m_movementsheld.end() ) {
        // until it's let go it stays the movement it was pressed as, whatever happens to the modifiers meanwhile
        if( Action == GLFW_RELEASE ) {
            m_movementsheld.erase( held );
        }
        return true;
    }
    else if( m_modsforkeys.contains( Key ) ) {
        // pressed as a command already: it stays one
        return false;
    }
    auto const binding { movement_binding( Key ) };
    if( binding == -1 ) { return false; }
    if( Action != GLFW_RELEASE ) {
        m_movementsheld[ Key ] = binding;
    }
    return true;
}

bool
keyboard_input::is_movement_held( int const Binding ) const {
    // a movement left without a key has -1 here, one bound to none has 0
    if( Binding <= 0 ) { return false; }

    auto const key { Binding & ~( keymodifier::shift | keymodifier::control ) };
    if( input::keys[ key ] == GLFW_RELEASE ) { return false; }

    if( auto const held { m_movementsheld.find( key ) }; held != m_movementsheld.end() ) {
        return held->second == Binding;
    }
    // held since before this keyboard was in use
    return key == Binding && false == m_modsforkeys.contains( key );
}

bool
keyboard_input::speeds_up( int const Modifier, std::initializer_list<int> const Movements ) const {

    if( false == ( Modifier == keymodifier::shift ? Global.shiftState : Global.ctrlState ) ) { return false; }

    return std::ranges::none_of( Movements, [ this, Modifier ]( int const Binding ) {
        return ( Binding & Modifier ) != 0 && is_movement_held( Binding ); } );
}

void
keyboard_input::poll() {

    auto const isheld { [ this ]( int const Binding ) { return is_movement_held( Binding ); } };
    std::initializer_list<int> const horizontal { m_bindingscache.forward, m_bindingscache.back, m_bindingscache.left, m_bindingscache.right };
    auto const horizontalrate { speeds_up( keymodifier::shift, horizontal ) ? 1.f : 2.0f / 3.0f };

    glm::vec2 const movementhorizontal {
        // x-axis
        horizontalrate *
        input::movement_axis( isheld, m_bindingscache.left, -1.f, m_bindingscache.right, 1.f ),
        // z-axis
        horizontalrate *
        input::movement_axis( isheld, m_bindingscache.forward, 1.f, m_bindingscache.back, -1.f ) };

    if( movementhorizontal.x != 0.f || movementhorizontal.y != 0.f
     || m_movementhorizontal.x != 0.f || m_movementhorizontal.y != 0.f ) {
        m_relay.post(
            speeds_up( keymodifier::control, horizontal ) ? user_command::movehorizontalfast : user_command::movehorizontal,
            movementhorizontal.x,
            movementhorizontal.y,
            GLFW_PRESS,
		    0 );
    }

    m_movementhorizontal = movementhorizontal;

    std::initializer_list<int> const vertical { m_bindingscache.up, m_bindingscache.down };
    float const movementvertical {
        // y-axis
        ( speeds_up( keymodifier::shift, vertical ) ? 1.f : 2.0f / 3.0f ) *
        input::movement_axis( isheld, m_bindingscache.up, 1.f, m_bindingscache.down, -1.f ) };

    if( movementvertical != 0.f
     || m_movementvertical != 0.f ) {
        m_relay.post(
            speeds_up( keymodifier::control, vertical ) ? user_command::moveverticalfast : user_command::movevertical,
            movementvertical,
            0,
            GLFW_PRESS,
		    0 );
    }

    m_movementvertical = movementvertical;
}

std::unordered_map<int, std::string> const keytonamemap = {
    { GLFW_KEY_0, "0" }, { GLFW_KEY_1, "1" }, { GLFW_KEY_2, "2" }, { GLFW_KEY_3, "3" }, { GLFW_KEY_4, "4" },
    { GLFW_KEY_5, "5" }, { GLFW_KEY_6, "6" }, { GLFW_KEY_7, "7" }, { GLFW_KEY_8, "8" }, { GLFW_KEY_9, "9" },
    { GLFW_KEY_MINUS, "-" }, { GLFW_KEY_EQUAL, "=" },
    { GLFW_KEY_A, "A" }, { GLFW_KEY_B, "B" }, { GLFW_KEY_C, "C" }, { GLFW_KEY_D, "D" }, { GLFW_KEY_E, "E" },
    { GLFW_KEY_F, "F" }, { GLFW_KEY_G, "G" }, { GLFW_KEY_H, "H" }, { GLFW_KEY_I, "I" }, { GLFW_KEY_J, "J" },
    { GLFW_KEY_K, "K" }, { GLFW_KEY_L, "L" }, { GLFW_KEY_M, "M" }, { GLFW_KEY_N, "N" }, { GLFW_KEY_O, "O" },
    { GLFW_KEY_P, "P" }, { GLFW_KEY_Q, "Q" }, { GLFW_KEY_R, "R" }, { GLFW_KEY_S, "S" }, { GLFW_KEY_T, "T" },
    { GLFW_KEY_U, "U" }, { GLFW_KEY_V, "V" }, { GLFW_KEY_W, "W" }, { GLFW_KEY_X, "X" }, { GLFW_KEY_Y, "Y" }, { GLFW_KEY_Z, "Z" },
    { GLFW_KEY_BACKSPACE, "BACKSPACE" },
    { GLFW_KEY_LEFT_BRACKET, "[" }, { GLFW_KEY_RIGHT_BRACKET, "]" }, { GLFW_KEY_BACKSLASH, "\\" },
    { GLFW_KEY_SEMICOLON, ";" }, { GLFW_KEY_APOSTROPHE, "'" }, { GLFW_KEY_ENTER, "ENTER" },
    { GLFW_KEY_COMMA, "<" }, { GLFW_KEY_PERIOD, ">" }, { GLFW_KEY_SLASH, "/" },
    { GLFW_KEY_SPACE, "SPACE" },
    { GLFW_KEY_PAUSE, "PAUSE" }, { GLFW_KEY_INSERT, "INSERT" }, { GLFW_KEY_DELETE, "DELETE" }, { GLFW_KEY_HOME, "HOME" }, { GLFW_KEY_END, "END" },
    // numpad block
    { GLFW_KEY_KP_DIVIDE, "NUM /" }, { GLFW_KEY_KP_MULTIPLY, "NUM *" }, { GLFW_KEY_KP_SUBTRACT, "NUM -" },
    { GLFW_KEY_KP_7, "NUM 7" }, { GLFW_KEY_KP_8, "NUM 8" }, { GLFW_KEY_KP_9, "NUM 9" }, { GLFW_KEY_KP_ADD, "NUM +" },
    { GLFW_KEY_KP_4, "NUM 4" }, { GLFW_KEY_KP_5, "NUM 5" }, { GLFW_KEY_KP_6, "NUM 6" },
    { GLFW_KEY_KP_1, "NUM 1" }, { GLFW_KEY_KP_2, "NUM 2" }, { GLFW_KEY_KP_3, "NUM 3" }, { GLFW_KEY_KP_ENTER, "NUM ENTER" },
    { GLFW_KEY_KP_0, "NUM 0" }, { GLFW_KEY_KP_DECIMAL, "NUM ." }
};

std::string
keyboard_input::binding_hint( user_command const Command ) const {

    if( Command == user_command::none ) { return ""; }

    auto const binding { this->binding( Command ) };
    if( binding == -1 ) { return ""; }

    auto const lookup { keytonamemap.find( binding & 0xffff ) };
    if( lookup == keytonamemap.end() ) { return ""; }

    std::string hint;
    if( ( binding & keymodifier::shift ) != 0 ) {
        hint += "SHIFT ";
    }
    if( ( binding & keymodifier::control ) != 0 ) {
        hint += "CTRL ";
    }
    hint += lookup->second;

    return hint;
}

//---------------------------------------------------------------------------
