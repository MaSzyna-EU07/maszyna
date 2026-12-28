/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "input/editorkeyboardinput.h"
#include "editor/editorSettings.hpp"
#include "utilities/Logs.h"
#include "utilities/utilities.h"

#include <filesystem>
#include <format>

namespace {

constexpr std::string_view filename { "eu07_input-editor.ini" };

// the keys the editor has a use of its own for, ahead of the camera (its table of commands) or after it (editor_mode::on_key())
bool is_taken( int const Key ) {

    return ( Key >= GLFW_KEY_F1 && Key <= GLFW_KEY_F12 )
        || Key == GLFW_KEY_ESCAPE || Key == GLFW_KEY_TAB || Key == GLFW_KEY_BACKSPACE || Key == GLFW_KEY_DELETE
        || Key == GLFW_KEY_ENTER || Key == GLFW_KEY_KP_ENTER;
}

} // namespace

bool
editorkeyboard_input::init() {

    rebind();

    return true;
}

void
editorkeyboard_input::apply_scheme() {

    rebind();
}

void
editorkeyboard_input::rebind() {

    default_bindings();
    // the file of the user's profile, or the one of the game folder when the profile has none; it's fine to have neither
    auto path { user_config_path( std::string { filename } ) };
    if( path.empty() || false == std::filesystem::exists( path ) ) {
        path = filename;
    }
    if( std::filesystem::exists( path ) ) {
        recall_camera_keys( path.string() );
    }
    bind();
}

void
editorkeyboard_input::recall_camera_keys( std::string_view const Path ) {

    auto const defaults { m_bindingsetups };
    m_recalled.clear();
    if( false == recall_bindings( Path ) ) {
        return;
    }
    std::erase_if( m_bindingsetups, [ this, &defaults ]( auto const &Setup ) {
        auto const foreign { false == defaults.contains( Setup.first ) };
        if( foreign ) {
            WriteLog( std::format( "Editor keyboard binding for \"{}\" passed over, only the movement of the camera can be bound there", simulation::Commands_descriptions[ static_cast<std::size_t>( Setup.first ) ].name ) );
            m_recalled.erase( Setup.first );
        }
        return foreign; } );
    for( auto &[command, setup] : m_bindingsetups ) {
        // Shift and Ctrl speed the camera up, so they can't be a part of its keys
        auto &key { std::get<int>( setup ) };
        key &= 0xffff;
        if( is_taken( key ) ) {
            WriteLog( std::format( "Editor keyboard binding for \"{}\" passed over, the editor has a use of its own for that key", simulation::Commands_descriptions[ static_cast<std::size_t>( command ) ].name ) );
            key = std::get<int>( defaults.at( command ) );
            m_recalled.erase( command );
        }
    }
    for( auto const &[command, setup] : defaults ) {
        yield_default( command );
    }
}

void
editorkeyboard_input::default_bindings() {
    using enum user_command;

    if (EditorSettings.movement() == editorSettings::movement_scheme::legacy) {
        m_bindingsetups = {
            { moveleft, {GLFW_KEY_LEFT, "Move left"} },
            { moveright, {GLFW_KEY_RIGHT, "Move right"} },
            { moveforward, {GLFW_KEY_UP, "Move forwards"} },
            { moveback, {GLFW_KEY_DOWN, "Move backwards"} },
            { moveup, {GLFW_KEY_PAGE_UP, "Move up"} },
            { movedown, {GLFW_KEY_PAGE_DOWN, "Move down"} },
        };
    }
    else {
        m_bindingsetups = {
            { moveleft, {GLFW_KEY_A, "Move left"} },
            { moveright, {GLFW_KEY_D, "Move right"} },
            { moveforward, {GLFW_KEY_W, "Move forwards"} },
            { moveback, {GLFW_KEY_S, "Move backwards"} },
            { moveup, {GLFW_KEY_E, "Move up"} },
            { movedown, {GLFW_KEY_Q, "Move down"} },
        };
    }
}

//---------------------------------------------------------------------------
