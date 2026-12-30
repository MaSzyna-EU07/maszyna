/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <map>
#include <set>
#include <unordered_map>
#include <array>
#include <initializer_list>
#include <string>
#include <string_view>
#include "input/command.h"
#include "utilities/stringhash.h"

namespace input {

extern std::array<char, GLFW_KEY_LAST + 1> keys;
extern bool key_alt;
extern bool key_ctrl;
extern bool key_shift;

}

namespace ui {
class keymapper_panel;
}

class cParser;

class keyboard_input {
    friend class ui::keymapper_panel;

public:
// types
    using bindingsetup_sequence = std::map<user_command, std::tuple<int, std::string>>;

	// bits added to the code of a key
	struct keymodifier {

		static constexpr int shift { 0x10000 };
		static constexpr int control { 0x20000 };
	};

// constructors
    keyboard_input() = default;

// destructor
    virtual ~keyboard_input() = default;

// methods
    virtual
    bool
        init() { return true; }
    bool
        key( int const Key, int const Action );
    int
        key( int const Key ) const;
    void
        poll();
    inline
    user_command
        command() const {
            return m_command; }
    bindingsetup_sequence&
        bindings() {
            return m_bindingsetups; }
    int
        binding( user_command const Command ) const;
    std::string
        binding_hint( user_command const Command ) const;
    void
        dump_bindings() const;

// members
	static std::unordered_map<int, std::string> keytonamemap;

protected:
// methods
    virtual
    void
        default_bindings() = 0;
    bool
        recall_bindings();
    bool
        recall_bindings( std::string_view path );
    using key_names = std::unordered_map<std::string, int, string_hash, std::equal_to<>>;
    void
        recall_entry( cParser &Entry, user_command Command, key_names const &Keys );
    static int
        key_word( std::string const &Word, int Keycode, key_names const &Keys );
    // a command added after the players wrote their bindings: where their file doesn't list it and gives the key of its default
    // to another command, the command is left without a key, so that the one of the file goes on working. bind() gives a key
    // two commands share to the one later in user_command, which a new command always is
    void
        yield_default( user_command const Command );
    void
        bind();
    // the camera is moved by the movement of the Binding: its key is held, and was pressed with the modifiers it's bound with
    bool
        is_movement_held( int const Binding ) const;
    // the Modifier held makes the Movements faster: it doesn't when one of them is held which is bound with it, as it's a part of the
    // key then
    bool
        speeds_up( int const Modifier, std::initializer_list<int> Movements ) const;

    // the commands the file of the bindings lists
    std::set<user_command> &
        recalled() {
            return m_recalled; }
    // where the bindings were read from, and are saved to
    std::string const &
        bindings_file() const {
            return bindingsFile; }

private:
// types
    using usercommand_map = std::unordered_map<int, user_command>;

    struct bindings_cache {

        int forward { -1 };
        int back { -1 };
        int left { -1 };
        int right { -1 };
        int up { -1 };
        int down { -1 };
    };

// methods
    // the movement the key pressed with the modifiers held stands for, as it's bound: the one bound with these modifiers, else the
    // one bound without any, which Shift and Ctrl only make faster. returns: -1 if there's none
    int
        movement_binding( int const Key ) const;
    // a movement key is taken before the commands. returns: false if it isn't one, with the modifiers held
    bool
        movement_key( int const Key, int const Action );

// members
    bindingsetup_sequence m_bindingsetups;
    std::set<user_command> m_recalled; // recalled()
    std::string bindingsFile { "eu07_input-keyboard.ini" }; // bindings_file()
    user_command m_command { user_command::none }; // last, if any, issued command
    usercommand_map m_bindings;
    std::unordered_map<int, int> m_modsforkeys; // modifiers that were used with the active keys
    [[no_unique_address]] command_relay m_relay;
    bindings_cache m_bindingscache;
    std::unordered_map<int, int> m_movementsheld; // the keys pressed as a movement, with the binding of each until it's let go
    glm::vec2 m_movementhorizontal { 0.f };
    float m_movementvertical { 0.f };
};

//---------------------------------------------------------------------------
