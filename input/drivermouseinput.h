/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <optional>
#include <unordered_map>
#include "input/command.h"
#include "input/knorrbrakedetent.h"
#include "vehicle/universaldrag.h"
#include "vehicle/cabblind.h"
#include "utilities/transparenthash.h"

class TSubModel;

// virtual slider; value determined by position of the mouse
class mouse_slider {

public:
// constructors
    mouse_slider() = default;
// methods
    void
        bind( user_command const &Command );
    // binds the slider to universal control Index, which the mouse drags in the Drag direction from its Position
    // to any position between its ends (MaSzyna-EU07/maszyna#62)
    void
        bind_universal( int const Index, universal_drag::direction const Drag, float const Position );
    // binds the slider to a control which the mouse drags in the Drag direction from its Position to any position between its
    // ends, posting Command with the position (the handles on the drives of the wipers, the knobs of their reducers)
    void
        BindDrag( user_command const Command, universal_drag::direction const Drag, float const Position );
    // binds the slider to the blind of the cab with the number Blind, dragged along itself
    void
        BindBlind( int Blind, cab_blinds::Drag const &Drag );
    void
        release();
    // returns whether the value changed
    bool
        on_move( double const Mousex, double const Mousey );
    inline
    user_command
        command() const {
            return m_command; }
    double
        value() const {
            return m_value; }
    // the number of the blind dragged, which goes with the command; 0 for any other control
    int
        blind() const {
            return m_blind; }
    // the universal control the slider drags, if any, and whether letting it go now is a click rather than a drag
    std::optional<int>
        universal() const {
            return m_universal; }
    bool
        is_click() const {
            return m_universaldrag && m_universaldrag->is_click(); }

private:
// members
    user_command m_command { user_command::none };
    std::optional<int> m_universal; // the universal control dragged, if any
    std::optional<universal_drag::drag> m_universaldrag;
    std::optional<knorr_brake::MouseDetent> knorrBrakeDetent;
    std::optional<cab_blinds::Drag> m_blinddrag;
    int m_blind { 0 };
    double m_value { 0.0 };
    double m_valuerange { 0.0 };
    bool m_analogue { false };
    bool m_invertrange { false };
    glm::dvec2 m_cursorposition { 0.0 };
};

class drivermouse_input {

public:
// constructors
    drivermouse_input() = default;

// methods
    bool
        init();
    bool
        recall_bindings();
    void
        button( int const Button, int const Action );
    int
        button( int const Button ) const;
    void
        move( double const Horizontal, double const Vertical );
    void
        scroll( double const Xoffset, double const Yoffset );
    void
        poll();
    user_command
        command() const;
    // returns pair of bindings associated with specified cab control
    static std::pair<user_command, user_command>
        bindings( std::string const &Control );
    // works the cab control with the label as a click of the left button does, pressed and let go at once. does nothing for one the
    // mouse drags, or without a command, and returns false
    static bool
        Click( std::string const &Control );

private:
// types
    struct button_bindings {

        user_command left;
        user_command right;
    };

    struct wheel_bindings {
        
        user_command up;
        user_command down;
    };

    using buttonbindings_map = std::unordered_map<std::string, button_bindings, transparent_string_hash, std::equal_to<>>;

// methods
    static buttonbindings_map const &
        default_bindings();
    // potentially replaces supplied command with a more relevant one
    user_command
        adjust_command( user_command Command ) const;
    // the universal control a command toggles, if it toggles one
    static std::optional<int>
        universal_index( user_command const Command );
    // toggles universal control Index, as a click on it does
    void
        toggle_universal( int const Index ) const;
    // the parts of button(): a button in the freefly mode; in the cab a button let go, and a control found under the cursor for one
    // pressed. Mousecommand: the command of the button
    void
        pressFreeFly( int const Button, int const Action );
    void
        releaseControl( int const Button, int const Action, user_command &Mousecommand );
    void
        pickControl( int const Button, int const Action, user_command &Mousecommand, TSubModel const *Control, glm::vec2 const Position );
    // the controls the left button drags rather than holds, Pickwaiting: the button is still pressed; false if Mousecommand is none of
    // them, or doesn't drag
    bool
        dragUniversal( user_command &Mousecommand, bool const Pickwaiting );
    bool
        dragWiperHandle( user_command &Mousecommand, bool const Pickwaiting );
    bool
        dragWiperReducer( user_command &Mousecommand, bool const Pickwaiting );
    // the blind found under the cursor dragged, or rolled up for as long as its cord is held
    bool
        takeBlind( user_command &Mousecommand, bool Pickwaiting, TSubModel const *Control );
    void
        releaseBlindCord();

// members
    [[no_unique_address]] command_relay m_relay;
    mouse_slider m_slider; // virtual control, when active translates intercepted mouse position to a value
    wheel_bindings m_wheelbindings { user_command::mastercontrollerincrease, user_command::mastercontrollerdecrease }; // commands bound to the scroll wheel
#ifdef __APPLE__
    double scrollGathered { 0.0 }; // the scrolling of one direction not yet turned into a command (input::ScrollStep())
#endif
    user_command m_mousecommandleft { user_command::none }; // last if any command issued with left mouse button
    user_command m_mousecommandright { user_command::none }; // last if any command issued with right mouse button
    double m_updaterate { 0.075 };
    double m_updateaccumulator { 0.0 };
    bool m_pickmodepanning { false }; // indicates mouse is in view panning mode
    glm::dvec2 m_cursorposition; // stored last cursor position, used for panning
    bool m_varyingpollrate { false }; // indicates rate of command repeats is affected by the cursor position
    glm::dvec2 m_varyingpollrateorigin; // helper, cursor position when the command was initiated
    std::array<int, GLFW_MOUSE_BUTTON_LAST + 1> m_buttons {}; // GLFW_RELEASE until pressed
    bool m_pickwaiting { false };
    std::optional<int> m_blindcord; // the blind whose cord is held
};

//---------------------------------------------------------------------------
