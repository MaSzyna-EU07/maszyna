/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "input/gamepadinput.h"
#include "utilities/Logs.h"
#include "utilities/Timer.h"
#include "utilities/utilities.h"
#include "utilities/parser.h"

#include <utility>

glm::vec2 circle_to_square( glm::vec2 const &Point, int const Roundness = 0 ) {

    // Determine the theta angle
    auto angle = std::atan2( Point.x, Point.y ) + std::numbers::pi;

    auto constexpr eighth { std::numbers::pi / 4.0 }; // of the full turn
    glm::vec2 squared;
    // Scale according to which wall we're clamping to
    // X+ wall
    if( angle <= eighth || angle > 7 * eighth )
        squared = Point * (float)( 1.0 / std::cos( angle ) );
    // Y+ wall
    else if( angle > eighth && angle <= 3 * eighth )
        squared = Point * (float)( 1.0 / std::sin( angle ) );
    // X- wall
    else if( angle > 3 * eighth && angle <= 5 * eighth )
        squared = Point * (float)( -1.0 / std::cos( angle ) );
    // Y- wall
    else if( angle > 5 * eighth && angle <= 7 * eighth )
        squared = Point * (float)( -1.0 / std::sin( angle ) );

    // Early-out for a perfect square output
    if( Roundness == 0 )
        return squared;

    // Find the inner-roundness scaling factor and LERP
    auto const length = glm::length( Point );
    auto const factor = std::pow( length, Roundness );
    return glm::mix( Point, squared, (float)factor );
}

bool
gamepad_input::init() {

    m_inputaxes.clear();
    m_inputbuttons.clear();
    // NOTE: we're only checking for joystick_1 and rely for it to stay connected throughout.
    // not exactly flexible, but for quick hack it'll do
    if( auto const name = glfwGetJoystickName( GLFW_JOYSTICK_1 ); name != nullptr ) {
        WriteLog( "Connected gamepad: " + std::string( name ) );
        m_deviceid = GLFW_JOYSTICK_1;
    }
    else {
        // no joystick, 
        WriteLog( "No gamepad detected" );
        return false;
    }

    int count;

    glfwGetJoystickAxes( m_deviceid, &count );
    m_inputaxes.assign( count, { 0.0f, 0.0f, {} } );

    glfwGetJoystickButtons( m_deviceid, &count );
    m_inputbuttons.assign( count, { GLFW_RELEASE, -1, user_command::none } );

    recall_bindings();

    return true;
}

// checks state of the controls and sends issued commands
void
gamepad_input::poll() {

    if( m_deviceid == -1 ) {
        // if there's no gamepad we can skip the rest
        return;
    }

    int count;
    std::size_t idx = 0;
    // NOTE: the gamepad may have been pulled out, or another one plugged in in its place. the buttons and the axes which aren't
    // there are taken as let go
    // poll button state
    auto const buttons = glfwGetJoystickButtons( m_deviceid, &count );
    for( auto &button : m_inputbuttons ) {

        unsigned char const state = ( std::cmp_less( idx, count ) ? buttons[ idx ] : GLFW_RELEASE );
        if( button.state != state ) {
            // button pressed or released, both are important
            on_button(
                static_cast<int>(idx),
                state == 1 ? GLFW_PRESS : GLFW_RELEASE);
        }
        else {
            // otherwise we only pass info about button being held down
            if( button.state == GLFW_PRESS ) {

                on_button(
                    static_cast<int>(idx),
                    GLFW_REPEAT );
            }
        }
        button.state = state;
        ++idx;
    }
    changeMode( heldMode() );

    // poll axes state
    idx = 0;
    auto const axes = glfwGetJoystickAxes( m_deviceid, &count );
    for( auto &axis : m_inputaxes ) {
        axis.missing = false == std::cmp_less( idx, count );
        axis.state = ( axis.missing ? 0.0f : axes[ idx ] );
        ++idx;
    }
    process_axes();
}

void
gamepad_input::bind( std::vector< std::reference_wrapper<user_command> > const &Targets, cParser &Input, std::unordered_map<std::string, user_command, string_hash, std::equal_to<>> const &Translator, std::string const &Point ) const {

    for( auto const &bindingtarget : Targets ) {
        // grab command(s) associated with the input pin
        auto const bindingcommandname{ Input.getToken<std::string>() };
        if( true == bindingcommandname.empty() ) {
            // no tokens left, may as well complain...
            WriteLog( "Gamepad binding for " + Point + " didn't specify associated command(s)" );
            // ...can't quit outright though, as provided references are likely to be unitialized
            bindingtarget.get() = user_command::none;
            continue;
        }
        auto const commandlookup = Translator.find( bindingcommandname );
        if( commandlookup == Translator.end() ) {
            WriteLog( "Gamepad binding for " + Point + " specified unknown command, \"" + bindingcommandname + "\"" );
            bindingtarget.get() = user_command::none;
        }
        else {
            bindingtarget.get() = commandlookup->second;
        }
    }
}

namespace fs = std::filesystem;

namespace {

// the commands by their names
std::unordered_map<std::string, user_command, string_hash, std::equal_to<>>
commandsByName() {

    std::unordered_map<std::string, user_command, string_hash, std::equal_to<>> nametocommandmap;
    std::size_t commandid = 0;
    for( auto const &description : simulation::Commands_descriptions ) {
        nametocommandmap.try_emplace(
            description.name,
            static_cast<user_command>( commandid ) );
        ++commandid;
    }
    return nametocommandmap;
}

} // namespace

bool
gamepad_input::recall_bindings() {
	std::string filePath = "eu07_input-gamepad.ini";

	if (fs::path const appPath = user_config_path("eu07_input-gamepad.ini"); !appPath.empty() && fs::exists(appPath))
		filePath = appPath.string();

	// bindingparser tworzony zawsze, z wybran� �cie�k�
	cParser bindingparser(filePath, cParser::buffer_FILE);

    if( false == bindingparser.ok() ) {
        return false;
    }

    m_deadzone = DefaultDeadzone;

    // build helper translation table
    auto const nametocommandmap { commandsByName() };

    // NOTE: to simplify things we expect one entry per line, and whole entry in one line
    while( true == bindingparser.getTokens( 1, true, "\n\r" ) ) {

        std::string bindingentry;
        bindingparser >> bindingentry;
        cParser entryparser( bindingentry );

        recallBinding( entryparser, nametocommandmap );
    }

    return true;
}

void
gamepad_input::recallDeadzone( cParser &Entry ) {

    auto const deadzone { Entry.getToken<float>() };
    if( deadzone >= 0.f && deadzone <= 0.9f ) {
        m_deadzone = deadzone;
    }
    else {
        WriteLog( "Gamepad dead zone has to be a number from 0 to 0.9" );
    }
}

// takes the binding of an axis or of a button from its line, if the line holds one of a point the gamepad has
void
gamepad_input::recallBinding( cParser &Entry, std::unordered_map<std::string, user_command, string_hash, std::equal_to<>> const &Translator ) {

    if( false == Entry.getTokens( 1, true, "\n\r\t " ) ) { return; }

    std::string bindingpoint {};
    Entry >> bindingpoint;
    if( bindingpoint == "deadzone" ) {
        recallDeadzone( Entry );
        return;
    }
    auto const [pointtype, pointindex]{ split_string_and_number( bindingpoint ) };

    // sanity checks, connected gamepad isn't guaranteed to have that many axes or buttons
    if( pointtype == "axis" ) {
        if( pointindex < m_inputaxes.size() ) {
            bindAxis( m_inputaxes[ pointindex ], Entry, Translator, bindingpoint );
        }
    }
    else if( pointtype == "button" && pointindex < m_inputbuttons.size() ) {
        bindButton( m_inputbuttons[ pointindex ], Entry, Translator, bindingpoint );
    }
}

void
gamepad_input::bindAxis( input_axis &Axis, cParser &Entry, std::unordered_map<std::string, user_command, string_hash, std::equal_to<>> const &Translator, std::string const &Point ) const {
    // one or more sets of: [modeIDX] [sensitivity X] input type, parameters
    // [optional] modeIDX associates the set with control mode IDX
    // [optional] sensitivity X multiplies what the axis does in the sets after it, until the next modeIDX
    // input types:
    // -- range commandname IDX; axis value is passed as paramIDX of commandname
    // -- 3state commandname commandname; positive axis value issues first commandname, negative value issues second commandname

    int controlmode { -1 }; // unless stated otherwise the set will be associated with the default control mode
    float sensitivity { 1.f };

    while( true == Entry.getTokens( 1, true, "\n\r\t " ) ) {

        std::string key {};
        Entry >> key;
        // check for potential mode indicator
        if( auto const [ prefix, index ] { split_string_and_number( key ) }; prefix == "mode" ) {
            // indicate we'll be processing specified mode
            controlmode = index;
            sensitivity = 1.f;
            continue;
        }
        if( key == "sensitivity" ) {
            if( auto const multiplier { Entry.getToken<float>() }; multiplier > 0.f && multiplier <= 100.f ) {
                sensitivity = multiplier;
            }
            else {
                WriteLog( "Gamepad binding for " + Point + " specified sensitivity which isn't a number above 0, up to 100" );
            }
            continue;
        }
        // if we're still here handle the original key as binding type
        using enum gamepad_input::input_type;
        if( key == "3state" ) {
            // retrieve regular commands associated with the axis and mode
            auto &binding { Axis.bindings[ controlmode ] };
            binding.type = threestate;
            binding.sensitivity = sensitivity;
            bind( { std::ref( binding.command1 ), std::ref( binding.command2 ) }, Entry, Translator, Point );
        }
        else if( key == "value" || key == "value_invert" ) {
            auto &binding { Axis.bindings[ controlmode ] };
            binding.type = ( key == "value" ? value : value_invert );
            binding.sensitivity = sensitivity;
            bind( { std::ref( binding.command1 ) }, Entry, Translator, Point );
            // handle remaining input type-specific parameter
            auto const paramidxname { Entry.getToken<std::string>() };
            // human-readable param index starts with 1, anything else than the second one is the first one
            auto const paramidx { paramidxname == "y" || paramidxname == "2" ? 1 : 0 };
            binding.command2 = static_cast<user_command>( paramidx );
        }
        else {
            WriteLog( "Gamepad binding for " + Point + " specified unknown control type, \"" + key + "\"" );
        }
    }
}

void
gamepad_input::bindButton( input_button &Button, cParser &Entry, std::unordered_map<std::string, user_command, string_hash, std::equal_to<>> const &Translator, std::string const &Point ) const {

    if( auto const bindingtype { Entry.getToken<std::string>() }; bindingtype != "mode" ) {
        // regular button, single bound command
        bind( { std::ref( Button.binding ) }, Entry, Translator, Point );
        return;
    }
    // special case, mode selector
    if( true == Entry.getTokens( 1, true, "\n\r\t " ) ) {
        Entry >> Button.mode;
    }
    else {
        WriteLog( "Gamepad binding for " + Point + " didn't specify mode index" );
    }
}

int
gamepad_input::heldMode() const {

    auto mode { -1 };
    for( auto const &button : m_inputbuttons ) {
        if( button.state == GLFW_PRESS && button.mode >= 0 ) {
            mode = button.mode;
        }
    }
    return mode;
}

void
gamepad_input::changeMode( int const Mode ) {

    if( Mode == m_mode ) { return; }

    for( auto &axis : m_inputaxes ) {
        // process_axes() sees only the bindings of the present mode: a command held by the stick in the one before would never end
        if( auto const lookup { axis.bindings.find( m_mode ) }; lookup != axis.bindings.end() && lookup->second.type == input_type::threestate ) {
            auto const held { axis.accumulator < 0.0f ? lookup->second.command2 : lookup->second.command1 };
            if( axis.accumulator != 0.0f && held != user_command::none ) {
                postSimple( held, GLFW_RELEASE );
            }
        }
        axis.accumulator = 0.0f;
    }
    m_mode = Mode;
}

void
gamepad_input::on_button( int const Button, int const Action ) const {

    auto const &button { m_inputbuttons[ Button ] };

    if( button.binding != user_command::none ) {

        m_relay.post(
            button.binding,
            0,
            0,
            Action,
            // as we haven't yet implemented either item id system or multiplayer, the 'local' controlled vehicle and entity have temporary ids of 0
            0 );
    }
}

namespace {

// whether the value of an axis at rest is nothing for the command, and not the middle of its range
bool
restsAtZero( user_command const Command ) {

    using enum user_command;
    return Command == viewturn || Command == movehorizontal || Command == movehorizontalfast;
}

// the value of an axis passed with a command, scaled according to the type of the command
double
commandValue( float const State, float const Deadzone, float const Sensitivity, bool const Invert, user_command const Command ) {

    double param { State };
    if( std::abs( param ) < Deadzone ) {
        param = 0.0;
    }
    else {
        param = param > 0.0 ? (param - Deadzone) / (1.0 - Deadzone) : (param + Deadzone) / (1.0 - Deadzone);
    }
    if( param != 0.0 && Invert ) {
        param *= -1.0;
    }
    param *= Sensitivity;
    switch( Command ) {
        using enum user_command;
        case viewturn: {
            return param * ( 10.0 * ( Timer::GetDeltaRenderTime() * 60.0 ) );
        }
        case movehorizontal:
        case movehorizontalfast: {
            // these expect value in -1:1 range
            return std::clamp( param, -1.0, 1.0 );
        }
        default: {
            // commands generally expect their parameter to be in 0:1 range
            return std::clamp( param, -1.0, 1.0 ) * 0.5 + 0.5;
        }
    }
}

} // namespace

void
gamepad_input::process_axes() {

    // since some commands can potentially collect values from two different axes we can't post them directly
    // instead, we use a small scratchpad to first put these commands together, then post them in their completed state
    std::unordered_map<user_command, std::tuple< double, double, int > > commands;
    // HACK: generate movement reset, it'll be either overridden by actual movement command, or issued if another control mode was activated
    commands[ user_command::movehorizontal ] = { 0.0, 0.0, GLFW_PRESS };

    for( auto &axis : m_inputaxes ) {

        auto const lookup { axis.bindings.find( m_mode ) };
        if( lookup == axis.bindings.end() ) { continue; }

        auto const &[ inputtype, boundcommand1, boundcommand2, sensitivity ] { lookup->second };

        switch( inputtype ) {
            using enum gamepad_input::input_type;
            case threestate: {
                auto const deltatime { Timer::GetDeltaTime() * 15.0 * sensitivity };
                if( axis.state >= 0.0f ) {
                    pushForward( axis, boundcommand1, boundcommand2, deltatime );
                }
                else {
                    pushBack( axis, boundcommand1, boundcommand2, deltatime );
                }
                break;
            }
            case value:
            case value_invert: {
                // a lever stays where it was left, as the middle of its range is no rest for it
                if( axis.missing && false == restsAtZero( boundcommand1 ) ) { break; }
                auto &[ param1, param2, action ] { commands[ boundcommand1 ] };
                action = GLFW_PRESS;
                // for this type boundcommand2 stores param index
                auto &param { static_cast<int>( boundcommand2 ) == 0 ? param1 : param2 };
                param = commandValue( axis.state, m_deadzone, sensitivity, inputtype == value_invert, boundcommand1 );
                break;
            }
            default: {
                break;
            }
        }
    }
    // issue remaining, assembled commands
    for( auto const &[commandid, commandparams] : commands ) {
        auto const param1 { std::get<0>( commandparams ) };
        auto const param2 { std::get<1>( commandparams ) };
        auto &lastparams { m_lastcommandparams[ commandid ] };
        if( param1 != 0.0 || std::get<0>(lastparams) != 0.0
         || param2 != 0.0 || std::get<1>(lastparams) != 0.0 ) {
            m_relay.post(
                commandid,
                param1,
                param2,
                std::get<2>( commandparams ),
                // as we haven't yet implemented either item id system or multiplayer, the 'local' controlled vehicle and entity have temporary ids of 0
                0 );
            lastparams = std::tie( param1, param2 );
        }
    }
}

void
gamepad_input::postSimple( user_command const Command, int const Action ) const {

    m_relay.post(
        Command,
        0, 0,
        Action,
        0 );
}

// the commands of an axis of three states at rest or past it on the side of its first command
void
gamepad_input::pushForward( input_axis &Axis, user_command const Forward, user_command const Back, double const Deltatime ) const {
    // we were issuing the other command, post notification that's no longer the case
    if( Axis.accumulator < 0.0f && Back != user_command::none ) {
        postSimple( Back, GLFW_RELEASE );
        Axis.accumulator = 0.0f;
    }
    if( Forward == user_command::none ) { return; }

    if( Axis.state > m_deadzone ) {
        Axis.accumulator += static_cast<float>(( Axis.state - m_deadzone ) / ( 1.0 - m_deadzone ) * Deltatime);
        // we're making sure there's always a positive charge left in the accumulator,
        // to more reliably decect when the stick goes from active to dead zone, below
        while( Axis.accumulator > 1.0f ) {
            // send commands if the accumulator(s) was filled
            postSimple( Forward, GLFW_PRESS );
            Axis.accumulator -= 1.0f;
        }
    }
    else {
        // if the accumulator isn't empty it's an indicator the stick moved from active to neutral zone
        // indicate it with proper RELEASE command
        postSimple( Forward, GLFW_RELEASE );
        Axis.accumulator = 0.0f;
    }
}

// the same on the side of the second command
void
gamepad_input::pushBack( input_axis &Axis, user_command const Forward, user_command const Back, double const Deltatime ) const {

    if( Forward == user_command::none ) { return; }
    // we were issuing the other command, post notification that's no longer the case
    if( Axis.accumulator > 0.0f ) {
        postSimple( Forward, GLFW_RELEASE );
        Axis.accumulator = 0.0f;
    }
    if( Axis.state < -m_deadzone ) {
        Axis.accumulator += static_cast<float>(( Axis.state + m_deadzone ) / ( 1.0 - m_deadzone ) * Deltatime);
        while( Axis.accumulator < -1.0f ) {
            // send commands if the accumulator(s) was filled
            postSimple( Back, GLFW_PRESS );
            Axis.accumulator += 1.0f;
        }
    }
    else {
        postSimple( Back, GLFW_RELEASE );
        Axis.accumulator = 0.0f;
    }
}

//---------------------------------------------------------------------------
