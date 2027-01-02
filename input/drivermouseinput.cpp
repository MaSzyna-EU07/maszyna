/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "input/drivermouseinput.h"
#include "input/heldcontrols.h"
#ifdef __APPLE__
#include "input/scrollstep.h"
#endif

#include "utilities/globalgraphics.h"
#include "application/application.h"
#include "utilities/Timer.h"
#include "simulation/simulation.h"
#include "scene/scene.h"
#include "vehicle/Train.h"
#include "model/AnimModel.h"
#include "world/catenary_scene.h"
#include "rendering/renderer.h"
#include "application/uilayer.h"
#include "utilities/Logs.h"
#include "utilities/utilities.h"
#include "physics/vehicle.h"
#include "vehicle/DynObj.h"
#include "utilities/transparenthash.h"

auto const EU07_CONTROLLER_MOUSESLIDERSIZE{ 0.6 };

void
mouse_slider::bind( user_command const &Command ) {

    m_command = Command;
    m_universal.reset();
    m_universaldrag.reset();
    knorrBrakeDetent.reset();

    auto const *train { simulation::Train };
    physics::Vehicle const *vehicle { nullptr };
    switch( m_command ) {
        using enum user_command;
        case jointcontrollerset:
        case mastercontrollerset:
        case secondcontrollerset: {
            vehicle = train ? train->Controlled() : nullptr;
            break;
        }
        case trainbrakeset:
        case independentbrakeset: {
            vehicle = train ? train->Occupied() : nullptr;
            break;
        }
        default: {
            break;
        }
    }
    if( vehicle == nullptr ) { return; }

    // calculate initial value and accepted range
    switch( m_command ) {
        case user_command::jointcontrollerset: {
            // NOTE: special case, merges two separate controls
            auto const *occupied { train ? train->Occupied() : nullptr };
            if( occupied == nullptr ) { return; }

            auto const powerrange { static_cast<double>(
                vehicle->CoupledCtrl ?
                    vehicle->MainCtrlPosNo + vehicle->ScndCtrlPosNo() :
                    vehicle->MainCtrlPosNo ) };
            // for simplicity upper half of the range controls power, lower controls brakes

            m_valuerange = 1.0;
            m_value =
                0.5
                + 0.5 * ( vehicle->CoupledCtrl ?
                        vehicle->MainCtrlPos() + vehicle->ScndCtrlPos() :
                        vehicle->MainCtrlPos() ) / powerrange
                - 0.5 * occupied->brakes.IndependentPosition();
            m_analogue = true;
            m_invertrange = false;
            break;
        }
        case user_command::mastercontrollerset: {
            m_valuerange = vehicle->CoupledCtrl ? vehicle->MainCtrlPosNo + vehicle->ScndCtrlPosNo() : vehicle->MainCtrlPosNo;
            m_value = vehicle->CoupledCtrl ? vehicle->MainCtrlPos() + vehicle->ScndCtrlPos() : vehicle->MainCtrlPos();
            m_analogue = false;
            m_invertrange = false;
            break;
        }
        case user_command::secondcontrollerset: {
            m_valuerange = vehicle->ScndCtrlPosNo();
            m_value = vehicle->ScndCtrlPos();
            m_analogue = false;
            m_invertrange = true;
            break;
        }
        case user_command::trainbrakeset: {
            m_valuerange = 1.0;
            m_value = ( vehicle->brakes.HandlePositionSmooth() - vehicle->brakes.driverValve->GetPos( bh_MIN ) ) / ( vehicle->brakes.driverValve->GetPos( bh_MAX ) - vehicle->brakes.driverValve->GetPos( bh_MIN ) );
            m_analogue = true;
            m_invertrange = true;
            break;
        }
        case user_command::independentbrakeset: {
            m_valuerange = 1.0;
            m_value = vehicle->brakes.IndependentPosition();
            if (vehicle->brakes.config.independentValveType == TBrakeHandle::Knorr) {
                knorrBrakeDetent.emplace(m_value);
            }
            m_analogue = true;
            m_invertrange = true;
            break;
        }
        default: {
            m_valuerange = 1;
            break;
        }
    }
    // hide the cursor and place it in accordance with current slider value
    m_cursorposition = glm::dvec2(Global.cursor_pos);
    Application.set_cursor( GLFW_CURSOR_DISABLED );

    auto const controlsize { Global.window_size.y * EU07_CONTROLLER_MOUSESLIDERSIZE };
    auto const controledge { Global.window_size.y * 0.5 + controlsize * 0.5 };
    auto const stepsize { controlsize / m_valuerange };

    if( m_invertrange ) {
        m_value = ( m_analogue ? 1.0 : m_valuerange ) - m_value;
    }

    Application.set_cursor_pos(
        Global.window_size.y,
        m_analogue ? controledge - m_value * controlsize : controledge - m_value * stepsize - 0.5 * stepsize );
}

void
mouse_slider::bind_universal( int const Index, universal_drag::direction const Drag, float const Position ) {

    m_command = static_cast<user_command>( static_cast<int>( user_command::genericset0 ) + Index );
    m_universal = Index;
    m_universaldrag.emplace( Drag, Position );
    m_value = m_universaldrag->position();
    m_valuerange = 1.0;
    m_analogue = true;
    m_invertrange = false;
    // the cursor is hidden for the drag and put back where it was when the drag ends; the drag follows its moves
    // from wherever it is, so it isn't placed anywhere
    m_cursorposition = glm::dvec2( Global.cursor_pos );
    Application.set_cursor( GLFW_CURSOR_DISABLED );
}

void
mouse_slider::BindDrag( user_command const Command, universal_drag::direction const Drag, float const Position ) {

    m_command = Command;
    m_universal.reset();
    m_universaldrag.emplace( Drag, Position );
    m_value = m_universaldrag->position();
    m_valuerange = 1.0;
    m_analogue = true;
    m_invertrange = false;
    // as for a universal: the cursor is hidden for the drag and put back where it was when the drag ends
    m_cursorposition = glm::dvec2( Global.cursor_pos );
    Application.set_cursor( GLFW_CURSOR_DISABLED );
}

void
mouse_slider::BindBlind( int const Blind, cab_blinds::Drag const &Drag ) {

    m_command = user_command::blindset;
    m_universal.reset();
    m_universaldrag.reset();
    m_blind = Blind;
    m_blinddrag = Drag;
    m_value = Drag.Position();
    // as for a universal: the cursor is hidden for the drag and put back where it was when the drag ends
    m_cursorposition = glm::dvec2( Global.cursor_pos );
    Application.set_cursor( GLFW_CURSOR_DISABLED );
}

void
mouse_slider::release() {

    m_command = user_command::none;
    m_universal.reset();
    m_universaldrag.reset();
    knorrBrakeDetent.reset();
    m_blinddrag.reset();
    m_blind = 0;
    Application.set_cursor_pos( m_cursorposition.x, m_cursorposition.y );
    Application.set_cursor( GLFW_CURSOR_NORMAL );
}

bool
mouse_slider::on_move( double const Mousex, double const Mousey ) {

    if( m_blinddrag ) {
        if( false == m_blinddrag->Move( { Mousex, Mousey } ) ) {
            return false;
        }
        m_value = m_blinddrag->Position();
        return true;
    }

    auto const controlsize { Global.window_size.y * EU07_CONTROLLER_MOUSESLIDERSIZE };

    if( m_universaldrag ) {
        // a universal control, dragged the same way as the controllers: the move of the cursor over the size of the
        // slider takes it from one end to the other
        if( false == m_universaldrag->move( Mousex, Mousey, controlsize ) ) {
            return false;
        }
        m_value = m_universaldrag->position();
        return true;
    }

    auto const controledge { Global.window_size.y * 0.5 + controlsize * 0.5 };
    auto const stepsize { controlsize / m_valuerange };

    auto mousey = std::clamp( Mousey, controledge - controlsize, controledge );
    m_value = m_analogue ? (controledge - mousey) / controlsize : std::floor((controledge - mousey) / stepsize);
    if( m_invertrange ) {
        m_value = ( m_analogue ? 1.0 : m_valuerange ) - m_value; }
    if (knorrBrakeDetent) {
        m_value = knorrBrakeDetent->Move(m_value);
    }
    return true;
}



bool
drivermouse_input::init() {

#ifdef _WIN32
    DWORD systemkeyboardspeed;
    ::SystemParametersInfo( SPI_GETKEYBOARDSPEED, 0, &systemkeyboardspeed, 0 );
    m_updaterate = std::lerp( 0.5, 0.04, systemkeyboardspeed / 31.0 );
#endif

    recall_bindings();

    return true;
}
namespace fs = std::filesystem;

bool
drivermouse_input::recall_bindings() {

    std::string filePath = "eu07_input-mouse.ini";

	if (fs::path appPath = user_config_path("eu07_input-mouse.ini"); !appPath.empty() && fs::exists(appPath))
		filePath = appPath.string();

    cParser bindingparser(filePath, cParser::buffer_FILE);

    if (false == bindingparser.ok()) {
        return false;
    }

    // build helper translation tables
    std::unordered_map<std::string, user_command, transparent_string_hash, std::equal_to<>> nametocommandmap;
    std::size_t commandid = 0;
    for( auto const &description : simulation::Commands_descriptions ) {
        nametocommandmap.try_emplace(
            description.name,
            static_cast<user_command>( commandid ) );
        ++commandid;
    }

    // NOTE: to simplify things we expect one entry per line, and whole entry in one line
    while( true == bindingparser.getTokens( 1, true, "\n\r" ) ) {

        std::string bindingentry;
        bindingparser >> bindingentry;
        cParser entryparser( bindingentry );

        if( false == entryparser.getTokens( 1, true, "\n\r\t " ) ) { continue; }

        std::string bindingpoint {};
        entryparser >> bindingpoint;

        std::vector< std::reference_wrapper<user_command> > bindingtargets;

        if( bindingpoint == "wheel" ) {
            bindingtargets.emplace_back( std::ref( m_wheelbindings.up ) );
            bindingtargets.emplace_back( std::ref( m_wheelbindings.down ) );
        }
        // TODO: binding targets for mouse buttons

        for( auto const &bindingtarget : bindingtargets ) {
            // grab command(s) associated with the input pin
            auto const bindingcommandname{ entryparser.getToken<std::string>() };
            if( true == bindingcommandname.empty() ) {
                // no tokens left, may as well complain then call it a day
                WriteLog( "Mouse binding for " + bindingpoint + " didn't specify associated command(s)" );
                break;
            }
            auto const commandlookup = nametocommandmap.find( bindingcommandname );
            if( commandlookup == nametocommandmap.end() ) {
                WriteLog( "Mouse binding for " + bindingpoint + " specified unknown command, \"" + bindingcommandname + "\"" );
            }
            else {
                bindingtarget.get() = commandlookup->second;
            }
        }
    }

    return true;
}

void
drivermouse_input::move( double Mousex, double Mousey ) {

    if( false == Global.ControlPicking ) {
        // default control mode
        m_relay.post(
            user_command::viewturn,
            Mousex,
            Mousey,
            GLFW_PRESS,
		    0 );
    }
    else {
        // control picking mode
        if( m_slider.command() != user_command::none
         && true == m_slider.on_move( Mousex, Mousey ) ) {
            m_relay.post(
                m_slider.command(),
                m_slider.value(),
                m_slider.blind(),
                GLFW_PRESS,
			    0 );
        }

        if( false == m_pickmodepanning ) {
            // even if the view panning isn't active we capture the cursor position in case it does get activated
            m_cursorposition.x = Mousex;
            m_cursorposition.y = Mousey;
            return;
        }
        glm::dvec2 cursorposition { Mousex, Mousey };
        auto const viewoffset = cursorposition - m_cursorposition;
        m_relay.post(
            user_command::viewturn,
            viewoffset.x,
            viewoffset.y,
            GLFW_PRESS,
		    0 );
        m_cursorposition = cursorposition;
    }
}

void
drivermouse_input::scroll( double const /*Xoffset*/, double const Yoffset ) {

#ifdef __APPLE__
    // a trackpad scrolls by many small steps (GLFW gives a tenth of its precise deltas, ref/glfw/src/cocoa_window.m): one
    // command per whole notch of them, 0 until then
    auto const step { input::ScrollStep( scrollGathered, Yoffset, Global.ctrlState ) };
#else
    auto const step { Yoffset > 0.0 ? 1 : -1 };
#endif
    if( Global.ctrlState ) {
        // ctrl + scroll wheel adjusts fov
		Global.FieldOfView = std::clamp( static_cast<float>( Global.FieldOfView - Yoffset * 20.0 / Timer::subsystem.mainloop_total.average() ), 15.0f, 75.0f );
    }
    else {
        if( step == 0 ) {
            return;
        }
        // scroll adjusts master controller
        // TODO: allow configurable scroll commands
        auto command {
            adjust_command(
                step > 0 ?
                    m_wheelbindings.up :
                    m_wheelbindings.down ) };

        // no release follows a notch: a control which springs back when let go is told so
        m_relay.post(
            command,
            0,
            input::NotchParam2( command ),
            GLFW_PRESS,
            // TODO: pass correct entity id once the missing systems are in place
            0 );
    }
}

namespace {

// the variant of a command launched with the shift modifier, for those which have a 'fast' one
user_command
fastVariant( user_command const Command ) {

    using enum user_command;

    switch( Command ) {
        case mastercontrollerincrease: return mastercontrollerincreasefast;
        case mastercontrollerdecrease: return mastercontrollerdecreasefast;
        case secondcontrollerincrease: return secondcontrollerincreasefast;
        case secondcontrollerdecrease: return secondcontrollerdecreasefast;
        case independentbrakeincrease: return independentbrakeincreasefast;
        case independentbrakedecrease: return independentbrakedecreasefast;
        default: return Command;
    }
}

} // namespace

void
drivermouse_input::button( int const Button, int const Action ) {

    // store key state
    if( Button >= 0 ) {
        m_buttons[ Button ] = Action;
    }
    // let go in whatever mode the mouse is by now, or the blind would go on rolling up
    if( Button == GLFW_MOUSE_BUTTON_LEFT && Action == GLFW_RELEASE ) {
        releaseBlindCord();
    }

    if( false == Global.ControlPicking ) { return; }

    if( true == FreeFlyModeFlag ) {
        pressFreeFly( Button, Action );
    }
    else {
        // cab controls mode
        user_command &mousecommand = Button == GLFW_MOUSE_BUTTON_LEFT ? m_mousecommandleft : m_mousecommandright;

        if( Action == GLFW_RELEASE ) {
            releaseControl( Button, Action, mousecommand );
        }
        else {
            // if not release then it's press
            m_pickwaiting = true;
            GfxRenderer->Pick_Control_Callback(
                [this, Button, Action, &mousecommand](TSubModel const *controlsubmodel, const glm::vec2 pos) {
                    pickControl( Button, Action, mousecommand, controlsubmodel, pos ); } );
        }
    }
}

// freefly mode
void
drivermouse_input::pressFreeFly( int const Button, int const Action ) {

    // left mouse button launches on_click event associated with to the node
    if (Button == GLFW_MOUSE_BUTTON_LEFT && Action == GLFW_PRESS) {
        GfxRenderer->Pick_Node_Callback(
            [](scene::basic_node const *node) {
                if( node == nullptr
                 || typeid(*node) != typeid(TAnimModel) )
                    return;
                // odłącznik sieci trakcyjnej (części z danych sieci): przełączenie do następnego stanu, inaczej event modelu
                if( catenary_disconnector_click( static_cast<TAnimModel const *>( node ) ) ) { return; }
                simulation::Region->on_click( static_cast<TAnimModel const *>( node ) ); } );
    }
    // right button controls panning
    if( Button == GLFW_MOUSE_BUTTON_RIGHT ) {
        m_pickmodepanning = Action == GLFW_PRESS;
    }
}

void
drivermouse_input::releaseControl( int const Button, int const Action, user_command &Mousecommand ) {

    if( Mousecommand != user_command::none ) {
        // NOTE: basic keyboard controls don't have any parameters
        // as we haven't yet implemented either item id system or multiplayer, the 'local' controlled vehicle and entity have temporary ids of 0
        // TODO: pass correct entity id once the missing systems are in place
		m_relay.post( Mousecommand, 0, 0, Action, 0 );
        Mousecommand = user_command::none;
    }
    else {
        m_pickwaiting = false;
        if (Button == GLFW_MOUSE_BUTTON_LEFT && m_slider.command() != user_command::none) {
            if( auto const universal { m_slider.universal() };
                universal.has_value() && m_slider.is_click() ) {
                // a universal control clicked rather than dragged goes to its end, as a click on any universal does
                toggle_universal( *universal );
            }
            else {
                m_relay.post( m_slider.command(), 0, 0, Action, 0 );
            }
            m_slider.release();
        }
        // if it's the right mouse button that got released and we had no command active, we were potentially in view panning mode; stop it
        if( Button == GLFW_MOUSE_BUTTON_RIGHT ) {
            m_pickmodepanning = false;
        }
    }
    // if we were in varying command repeat rate, we can stop that now. done without any conditions, to catch some unforeseen edge cases
    m_varyingpollrate = false;
}

void
drivermouse_input::pickControl( int const Button, int const Action, user_command &Mousecommand, TSubModel const *Control, glm::vec2 const Position ) {

    using enum user_command;

    bool pickwaiting = m_pickwaiting;
    m_pickwaiting = false;

    // click on python screen
    if (Button == GLFW_MOUSE_BUTTON_LEFT
            && Control && Control->screen_touch_list) {

        Control->screen_touch_list->emplace_back(Position);
    }

    auto const [leftbinding, rightbinding]{ bindings( simulation::Train->GetLabel( Control ) ) };
    // if the recognized element under the cursor has a command associated with the pressed button, notify the recipient
    Mousecommand = Button == GLFW_MOUSE_BUTTON_LEFT ? leftbinding : rightbinding;

    if( Mousecommand == none ) {
        // if we don't have any recognized element under the cursor and the right button was pressed, enter view panning mode
        if( Button == GLFW_MOUSE_BUTTON_RIGHT ) {
            m_pickmodepanning = true;
        }
        return;
    }
    // check manually for commands which have 'fast' variants launched with shift modifier
    if( Global.shiftState ) {
        Mousecommand = fastVariant( Mousecommand );
    }
    if( Button == GLFW_MOUSE_BUTTON_LEFT
     && ( dragUniversal( Mousecommand, pickwaiting )
       || dragWiperHandle( Mousecommand, pickwaiting )
       || dragWiperReducer( Mousecommand, pickwaiting )
       || takeBlind( Mousecommand, pickwaiting, Control ) ) ) {
        return;
    }

	switch( Mousecommand ) {
	    case mastercontrollerincrease:
	    case mastercontrollerdecrease:
	    case secondcontrollerincrease:
	    case secondcontrollerdecrease:
	    case trainbrakeincrease:
	    case trainbrakedecrease:
	    case independentbrakeincrease:
	    case independentbrakedecrease: {
		    // these commands trigger varying repeat rate mode,
		    // which scales the rate based on the distance of the cursor from its point when the command was first issued
		    m_varyingpollrateorigin = m_cursorposition;
			m_varyingpollrate = true;
			break;
	    }
	    case jointcontrollerset:
	    case mastercontrollerset:
	    case secondcontrollerset:
	    case trainbrakeset:
	    case independentbrakeset: {
		    // the button let go before the control was found under the cursor: nothing to drag, else the control would follow
		    // the mouse with no button held until the next click
		    if( pickwaiting ) {
			    m_slider.bind( Mousecommand );
		    }
			Mousecommand = none;
			return;
	    }
	    default: {
		    break;
	    }
	}
	// NOTE: basic keyboard controls don't have any parameters
	// NOTE: as we haven't yet implemented either item id system or multiplayer, the 'local' controlled vehicle and entity have temporary ids of 0
	// TODO: pass correct entity id once the missing systems are in place
	m_relay.post( Mousecommand, 0, 0, Action, 0 );
	if (!pickwaiting) // already depressed
		m_relay.post( Mousecommand, 0, 0, GLFW_RELEASE, 0 );
	m_updateaccumulator = -0.25; // prevent potential command repeat right after issuing one
}

// a universal control with drag: in its definition is dragged to any position between its ends,
// and a click without dragging toggles it as before (MaSzyna-EU07/maszyna#62)
bool
drivermouse_input::dragUniversal( user_command &Mousecommand, bool const Pickwaiting ) {

    auto const universal { universal_index( Mousecommand ) };
    if( auto const drag {
            universal ?
                simulation::Train->universal_drag_direction( *universal ) :
                universal_drag::direction::none };
        drag != universal_drag::direction::none ) {
        Mousecommand = user_command::none;
        if( false == Pickwaiting ) {
            // the button was let go before the control was found under the cursor: a click
            toggle_universal( *universal );
            return true;
        }
        m_slider.bind_universal( *universal, drag, simulation::Train->universal_position( *universal ) );
        return true;
    }
    return false;
}

// the handle on the drive of a wiper with drag: in its definition is dragged to any position of the
// wiper, and stays there; without it, it is held as before
bool
drivermouse_input::dragWiperHandle( user_command &Mousecommand, bool const Pickwaiting ) {

    using enum user_command;

    if( Mousecommand < wiper1handle || Mousecommand > wiper4handle ) { return false; }

    auto const wiper { static_cast<int>( Mousecommand ) - static_cast<int>( wiper1handle ) };
    if( auto const handledrag { simulation::Train->WiperHandleDragDirection( wiper ) };
        handledrag != universal_drag::direction::none ) {
        Mousecommand = none;
        if( false == Pickwaiting ) {
            // the button was let go before the handle was found under the cursor: nothing to drag
            return true;
        }
        m_slider.BindDrag(
            static_cast<user_command>( static_cast<int>( wiper1handleset ) + wiper ),
            handledrag,
            simulation::Train->WiperHandlePosition( wiper ) );
        return true;
    }
    return false;
}

// the knob of the reducer of a wiper with drag: is dragged to any setting, else turned while held
bool
drivermouse_input::dragWiperReducer( user_command &Mousecommand, bool const Pickwaiting ) {

    using enum user_command;

    if( Mousecommand < wiper1reducerincrease || Mousecommand > wiper4reducerincrease ) { return false; }

    auto const wiper { static_cast<int>( Mousecommand ) - static_cast<int>( wiper1reducerincrease ) };
    if( auto const knobdrag { simulation::Train->WiperReducerDragDirection( wiper ) };
        knobdrag != universal_drag::direction::none ) {
        Mousecommand = none;
        if( false == Pickwaiting ) {
            return true;
        }
        m_slider.BindDrag(
            static_cast<user_command>( static_cast<int>( wiper1reducerset ) + wiper ),
            knobdrag,
            simulation::Train->WiperReducerSetting( wiper ) );
        return true;
    }
    return false;
}

bool
drivermouse_input::takeBlind( user_command &Mousecommand, bool const Pickwaiting, TSubModel const *Control ) {

    if( Mousecommand != user_command::blindset && Mousecommand != user_command::blindroll ) { return false; }

    Mousecommand = user_command::none;
    auto const grip { simulation::Train->BlindAt( Control ) };
    if( false == Pickwaiting || false == grip.has_value() ) {
        // the button was let go before the blind was found under the cursor: nothing to hold
        return true;
    }
    if( grip->cord ) {
        m_blindcord = grip->blind;
        m_relay.post( user_command::blindroll, 0, grip->blind, GLFW_PRESS, 0 );
    }
    else {
        m_slider.BindBlind( grip->blind, simulation::Train->DragBlind( grip->blind ) );
    }
    return true;
}

void
drivermouse_input::releaseBlindCord() {

    if( m_blindcord ) {
        m_relay.post( user_command::blindroll, 0, *m_blindcord, GLFW_RELEASE, 0 );
        m_blindcord.reset();
    }
}

int
drivermouse_input::button( int const Button ) const {

    return m_buttons[ Button ];
}

void
drivermouse_input::poll() {

    m_updateaccumulator += Timer::GetDeltaRenderTime();

    auto updaterate { m_updaterate };
    if( m_varyingpollrate ) {
        updaterate /= std::max( 0.15, 2.0 * glm::length( m_cursorposition - m_varyingpollrateorigin ) / std::max( 1, Global.window_size.y ) );
    }

    while( m_updateaccumulator > updaterate ) {

        if( m_mousecommandleft != user_command::none ) {
            // NOTE: basic keyboard controls don't have any parameters
            // as we haven't yet implemented either item id system or multiplayer, the 'local' controlled vehicle and entity have temporary ids of 0
            // TODO: pass correct entity id once the missing systems are in place
			m_relay.post( m_mousecommandleft, 0, 0, GLFW_REPEAT, 0 );
        }
        if( m_mousecommandright != user_command::none ) {
            // NOTE: basic keyboard controls don't have any parameters
            // as we haven't yet implemented either item id system or multiplayer, the 'local' controlled vehicle and entity have temporary ids of 0
            // TODO: pass correct entity id once the missing systems are in place
			m_relay.post( m_mousecommandright, 0, 0, GLFW_REPEAT, 0 );
        }
        m_updateaccumulator -= updaterate;
    }
}

user_command
drivermouse_input::command() const {

    if( m_slider.command() != user_command::none ) {
        return m_slider.command();
    }
    return m_mousecommandleft != user_command::none ? m_mousecommandleft : m_mousecommandright;
}

// returns pair of bindings associated with specified cab control
std::pair<user_command, user_command>
drivermouse_input::bindings( std::string const &Control ) {

    auto const &table{ default_bindings() };
    auto const lookup{ table.find( Control ) };

    if( lookup != table.end() )
        return { lookup->second.left, lookup->second.right };
    else {
        return { user_command::none, user_command::none };
    }
}

bool
drivermouse_input::Click( std::string const &Control ) {

    using enum user_command;

    auto const command { bindings( Control ).first };
    switch( command ) {
        case none:
        case jointcontrollerset:
        case mastercontrollerset:
        case secondcontrollerset:
        case dynamicbrakecontrollerset:
        case trainbrakeset:
        case independentbrakeset:
        case blindset:
        case blindroll: {
            return false;
        }
        default: {
            break;
        }
    }
    command_relay const relay;
    relay.post( command, 0, 0, GLFW_PRESS, 0 );
    relay.post( command, 0, 0, GLFW_RELEASE, 0 );
    return true;
}

drivermouse_input::buttonbindings_map const &
drivermouse_input::default_bindings() {
    using enum user_command;
    // pierwsza komenda jest od zwiekszania a druga od zmniejszania - ewentualnie kolejno lewy i prawy przycisk
    static buttonbindings_map const table {
        { "jointctrl:", {
            jointcontrollerset,
            none } },
        { "mainctrl:", {
            mastercontrollerset,
            none } },
    	{ "dynamicbrakectrl:", {
    		dynamicbrakecontrollerset,
			none } },
        { "scndctrl:", {
            secondcontrollerset,
            none } },
        { "shuntmodepower:", {
            secondcontrollerincrease,
            secondcontrollerdecrease } },
        { "tempomat_sw:", {
            tempomattoggle,
            none } },
        { "tempomatoff_sw:", {
            tempomatdisable,
            none } },
        { "dirkey:", {
            reverserincrease,
            reverserdecrease } },
        { "dirforward_bt:", {
            reverserforward,
            none } },
        { "dirneutral_bt:", {
            reverserneutral,
            none } },
        { "dirbackward_bt:", {
            reverserbackward,
            none } },
        { "brakectrl:", {
            trainbrakeset,
            none } },
        { "localbrake:", {
            independentbrakeset,
            none } },
        { "manualbrake:", {
            manualbrakeincrease,
            manualbrakedecrease } },
        { "alarmchain:", {
            alarmchaintoggle,
            none } },
        { "alarmchainon:", {
            alarmchainenable,
            none} },
        { "alarmchainoff:", {
            alarmchainenable,
            none} },
        { "brakeprofile_sw:", {
            brakeactingspeedincrease,
            brakeactingspeeddecrease } },
        // TODO: dedicated methods for braking speed switches
        { "brakeprofileg_sw:", {
            brakeactingspeedsetcargo,
            brakeactingspeedsetpassenger } },
        { "brakeprofiler_sw:", {
            brakeactingspeedsetrapid,
            brakeactingspeedsetpassenger } },
        { "brakeopmode_sw:", {
            trainbrakeoperationmodeincrease,
            trainbrakeoperationmodedecrease } },
        { "maxcurrent_sw:", {
            motoroverloadrelaythresholdtoggle,
            none } },
        { "emergencymotors_sw:", {
            emergencymotorstoggle,
            none } },
        { "emergencyexcitation_sw:", {
            emergencyexcitationtoggle,
            none } },
        { "coolingauto_sw:", {
            coolingautomatictoggle,
            none } },
        { "watershutters_sw:", {
            watershutterstoggle,
            none } },
        { "oilshutters_sw:", {
            oilshutterstoggle,
            none } },
        { "radiatorfan_sw:", {
            radiatorfantoggle,
            none } },
        { "autorelay_sw:", {
            notchingrelaytoggle,
            none } },
        { "waterpumpbreaker_sw:", {
            waterpumpbreakertoggle,
            none } },
        { "waterpump_sw:", {
            waterpumptoggle,
            none } },
        { "waterheaterbreaker_sw:", {
            waterheaterbreakertoggle,
            none } },
        { "waterheater_sw:", {
            waterheatertoggle,
            none } },
        { "fuelpump_sw:", {
            fuelpumptoggle,
            none } },
        { "oilpump_sw:", {
            oilpumptoggle,
            none } },
        { "oilfuelpump_sw:", {
            oilfuelpumptoggle,
            none } },
        { "tractionmode_sw:", {
            tractionmodetoggle,
            none } },
        { "genset_sw:", {
            gensettoggle,
            none } },
        { "genset_on_bt:", {
            gensetenable,
            none } },
        { "genset_off_bt:", {
            gensetdisable,
            none } },
        { "motorblowersfront_sw:", {
            motorblowerstogglefront,
            none } },
        { "motorblowersrear_sw:", {
            motorblowerstogglerear,
            none } },
        { "motorblowersalloff_sw:", {
            motorblowersdisableall,
            none } },
        { "coolingfans_sw:", {
            coolingfanstoggle,
            none } },
        { "main_off_bt:", {
            linebreakeropen,
            none } },
        { "main_on_bt:",{
            linebreakerclose,
            none } },
        { "mainb_off_bt:", {
            linebreakeropenb,
            none } },
        { "mainb_on_bt:", {
            linebreakercloseb,
            none } },
        { "mainc_off_bt:", {
            linebreakeropenc,
            none } },
        { "mainc_on_bt:", {
            linebreakerclosec,
            none } },
        { "security_reset_bt:", {
            alerteracknowledge,
            none } },
        { "shp_reset_bt:", {
            cabsignalacknowledge,
            none } },
        { "releaser_bt:", {
            independentbrakebailoff,
            none } },
		{ "springbraketoggle_bt:",{
			springbraketoggle,
			none } },
		{ "springbrakeon_bt:",{
			springbrakeenable,
			none } },
		{ "springbrakeoff_bt:",{
			springbrakedisable,
			none } },
		{ "universalbrake1_bt:",{
			universalbrakebutton1,
			none } },
		{ "universalbrake2_bt:",{
			universalbrakebutton2,
			none } },
		{ "universalbrake3_bt:",{
			universalbrakebutton3,
			none } },
		{ "epbrake_bt:",{
			epbrakecontroltoggle,
			none } },
		{ "epbrakeon_bt:",{
			epbrakecontrolenable,
			none } },
		{ "epbrakeoff_bt:",{
			epbrakecontroldisable,
			none } },
        { "sand_bt:", {
            sandboxactivate,
            none } },
        { "antislip_bt:", {
            wheelspinbrakeactivate,
            none } },
        { "horn_bt:", {
            hornhighactivate,
            hornlowactivate } },
        { "hornlow_bt:", {
            hornlowactivate,
            none } },
        { "hornhigh_bt:", {
            hornhighactivate,
            none } },
        { "whistle_bt:", {
            whistleactivate,
            none } },
        { "fuse_bt:", {
            motoroverloadrelayreset,
            none } },
        { "converterfuse_bt:", {
            converteroverloadrelayreset,
            none } },
        { "relayreset1_bt:", {
            universalrelayreset1,
            none } },
        { "relayreset2_bt:", {
            universalrelayreset2,
            none } },
        { "relayreset3_bt:", {
            universalrelayreset3,
            none } },
        { "stlinoff_bt:", {
            motorconnectorsopen,
            none } },
        { "doorleftpermit_sw:", {
            doorpermitleft,
            none } },
        { "doorrightpermit_sw:", {
            doorpermitright,
            none } },
        { "doorpermitpreset_sw:", {
            doorpermitpresetactivatenext,
            doorpermitpresetactivateprevious } },
        { "door_left_sw:", {
            doortoggleleft,
            none } },
        { "door_right_sw:", {
            doortoggleright,
            none } },
        { "doorlefton_sw:", {
            dooropenleft,
            none } },
        { "doorrighton_sw:", {
            dooropenright,
            none } },
        { "doorleftoff_sw:", {
            doorcloseleft,
            none } },
        { "doorrightoff_sw:", {
            doorcloseright,
            none } },
        { "doorallon_sw:", {
            dooropenall,
            none } },
        { "dooralloff_sw:", {
            doorcloseall,
            none } },
        { "doorstep_sw:", {
            doorsteptoggle,
            none } },
        { "doormode_sw:", {
            doormodetoggle,
            none } },
		{ "mirrors_sw:", {
			mirrorstoggle,
			none } },
        { "departure_signal_bt:", {
            departureannounce,
            none } },
        { "upperlight_sw:", {
            headlighttoggleupper,
            none } },
        { "leftlight_sw:", {
            headlighttoggleleft,
            none } },
        { "rightlight_sw:", {
            headlighttoggleright,
            none } },
        { "dimheadlights_sw:", {
            headlightsdimtoggle,
            none } },
	    {"moderndimmer_sw:", {
            modernlightdimmerincrease, 
            modernlightdimmerdecrease } },
        { "leftend_sw:", {
            redmarkertoggleleft,
            none } },
        { "rightend_sw:", {
            redmarkertoggleright,
            none } },
        { "lights_sw:", {
            lightspresetactivatenext,
            lightspresetactivateprevious } },
        { "rearupperlight_sw:", {
            headlighttogglerearupper,
            none } },
        { "rearleftlight_sw:", {
            headlighttogglerearleft,
            none } },
        { "rearrightlight_sw:", {
            headlighttogglerearright,
            none } },
        { "rearleftend_sw:", {
            redmarkertogglerearleft,
            none } },
        { "rearrightend_sw:", {
            redmarkertogglerearright,
            none } },
        { "compressor_sw:", {
            compressortoggle,
            none } },
        { "compressorlocal_sw:", {
            compressortogglelocal,
            none } },
		{ "compressorlist_sw:", {
			compressorpresetactivatenext,
			compressorpresetactivateprevious } },
        { "converter_sw:", {
            convertertoggle,
            none } },
        { "converterlocal_sw:", {
            convertertogglelocal,
            none } },
        { "converteroff_sw:", {
            converterdisable,
            none } },
        { "main_sw:", {
            linebreakertoggle,
            none } },
        { "mainb_sw:", {
            linebreakertoggleb,
            none } },
        { "mainc_sw:", {
            linebreakertogglec,
            none } },
        { "radio_sw:", {
            radiotoggle,
            none } },
        { "radioon_sw:", {
            radioenable,
            none } },
        { "radiooff_sw:", {
            radiodisable,
            none } },
        { "radiofuse_sw:", {
            radiofusetoggle,
            none } },
        { "radiofuseon_sw:", {
            radiofuseenable,
            none } },
        { "radiofuseoff_sw:", {
            radiofusedisable,
            none } },
        { "radiochannel_sw:", {
            radiochannelincrease,
            radiochanneldecrease } },
        { "radiochannelprev_sw:", {
            radiochanneldecrease,
            none } },
        { "radiochannelnext_sw:", {
            radiochannelincrease,
            none } },
        { "radiostop_sw:", {
            radiostopsend,
            none } },
        { "radiostopon_sw:", {
            radiostopenable,
            none } },
        { "radiostopoff_sw:", {
            radiostopdisable,
            none } },
        { "radiotest_sw:", {
            radiostoptest,
            none } },
		{ "radiocall1_sw:", {
			radiocall1send,
			none } },
        { "radiocall3_sw:", {
            radiocall3send,
            none } },
		{ "radiovolume_sw:",{
			radiovolumeincrease,
			radiovolumedecrease } },
		{ "radiovolumeprev_sw:",{
			radiovolumedecrease,
			none } },
		{ "radiovolumenext_sw:",{
			radiovolumeincrease,
			none } },
		{ "fmradio_sw:",{
			fmradiotoggle,
			none } },
		{ "fmradiovolume_sw:",{
			fmradiovolumeincrease,
			fmradiovolumedecrease } },
		{ "fmradiotune_sw:",{
			fmradiotuneincrease,
			fmradiotunedecrease } },
        { "pantfront_sw:", {
            pantographtogglefront,
            none } },
        { "pantrear_sw:", {
            pantographtogglerear,
            none } },
        { "pantfrontoff_sw:", {
            pantographlowerfront,
            none } },
        { "pantrearoff_sw:", {
            pantographlowerrear,
            none } },
        { "pantalloff_sw:", {
            pantographlowerall,
            none } },
        { "pantselected_sw:", {
            pantographtoggleselected,
            none } }, // TBD: bind lowerselected in case of toggle switch
        { "pantselectedoff_sw:", {
            pantographlowerselected,
            none } },
        { "pantselect_sw:", {
            pantographselectnext,
            pantographselectprevious } },
        { "pantvalves_sw:", {
            pantographvalvesupdate,
            pantographvalvesoff } },
        { "pantvalvesupdate_bt:", {
	         pantographvalvesupdate, 
             none}},
        { "pantvalvesoff_bt:", {
	         pantographvalvesoff, 
             none}},
        { "pantcompressor_sw:", {
            pantographcompressoractivate,
            none } },
        { "pantcompressorvalve_sw:", {
            pantographcompressorvalvetoggle,
            none } },
        { "trainheating_sw:", {
            heatingtoggle,
            none } },
        { "signalling_sw:", {
            mubrakingindicatortoggle,
            none } },
        { "door_signalling_sw:", {
            doorlocktoggle,
            none } },
        { "nextcurrent_sw:", {
            mucurrentindicatorothersourceactivate,
            none } },
        { "distancecounter_sw:", {
            distancecounteractivate,
            none } },
        { "instrumentlight_sw:", {
            instrumentlighttoggle,
            none } },
        { "dashboardlight_sw:", {
            dashboardlighttoggle,
            none } },
        { "dashboardlighton_sw:", {
            dashboardlightenable,
            none } },
        { "dashboardlightoff_sw:", {
            dashboardlightdisable,
            none } },
        { "timetablelight_sw:", {
            timetablelighttoggle,
            none } },
        { "timetablelighton_sw:", {
            timetablelightenable,
            none } },
        { "timetablelightoff_sw:", {
            timetablelightdisable,
            none } },
        { "cablight_sw:", {
            interiorlighttoggle,
            none } },
        { "cablightdim_sw:", {
            interiorlightdimtoggle,
            none } },
        { "compartmentlights_sw:", {
            compartmentlightstoggle,
            none } },
        { "compartmentlightson_sw:", {
            compartmentlightsenable,
            none } },
        { "compartmentlightsoff_sw:", {
            compartmentlightsdisable,
            none } },
        { "battery_sw:", {
            batterytoggle,
            none } },
        { "batteryon_sw:", {
            batteryenable,
            none } },
        { "batteryoff_sw:", {
            batterydisable,
            none } },
		{ "cabactivation_sw:", {
			cabactivationtoggle,
			none } },
        { "couplingdisconnect_sw:",{
			occupiedcarcouplingdisconnect,
			none } },
		{ "couplingdisconnectback_sw:",{
			occupiedcarcouplingdisconnectback,
			none } },
	    {"universal0:", {generictoggle0, none}},
	    {"universal1:", {generictoggle1, none}},
	    {"universal2:", {generictoggle2, none}},
	    {"universal3:", {generictoggle3, none}},
	    {"universal4:", {generictoggle4, none}},
	    {"universal5:", {generictoggle5, none}},
	    {"universal6:", {generictoggle6, none}},
	    {"universal7:", {generictoggle7, none}},
	    {"universal8:", {generictoggle8, none}},
	    {"universal9:", {generictoggle9, none}},
	    {"universal10:", {generictoggle10, none}},
	    {"universal11:", {generictoggle11, none}},
	    {"universal12:", {generictoggle12, none}},
	    {"universal13:", {generictoggle13, none}},
	    {"universal14:", {generictoggle14, none}},
	    {"universal15:", {generictoggle15, none}},
	    {"universal16:", {generictoggle16, none}},
	    {"universal17:", {generictoggle17, none}},
	    {"universal18:", {generictoggle18, none}},
	    {"universal19:", {generictoggle19, none}},
	    {"universal20:", {generictoggle20, none}},
	    {"universal21:", {generictoggle21, none}},
	    {"universal22:", {generictoggle22, none}},
	    {"universal23:", {generictoggle23, none}},
	    {"universal24:", {generictoggle24, none}},
	    {"universal25:", {generictoggle25, none}},
	    {"universal26:", {generictoggle26, none}},
	    {"universal27:", {generictoggle27, none}},
	    {"universal28:", {generictoggle28, none}},
	    {"universal29:", {generictoggle29, none}},
		{ "speedinc_bt:",{
			speedcontrolincrease,
			none } },
		{ "speeddec_bt:",{
			speedcontroldecrease,
			none } },
		{ "speedctrlpowerinc_bt:",{
			speedcontrolpowerincrease,
			none } },
		{ "speedctrlpowerdec_bt:",{
			speedcontrolpowerdecrease,
			none } },
		{ "speedbutton0:",{
			speedcontrolbutton0,
			none } },
		{ "speedbutton1:",{
			speedcontrolbutton1,
			none } },
		{ "speedbutton2:",{
			speedcontrolbutton2,
			none } },
		{ "speedbutton3:",{
			speedcontrolbutton3,
			none } },
		{ "speedbutton4:",{
			speedcontrolbutton4,
			none } },
		{ "speedbutton5:",{
			speedcontrolbutton5,
			none } },
		{ "speedbutton6:",{
			speedcontrolbutton6,
			none } },
		{ "speedbutton7:",{
			speedcontrolbutton7,
			none } },
		{ "speedbutton8:",{
			speedcontrolbutton8,
			none } },
		{ "speedbutton9:",{
			speedcontrolbutton9,
			none } },
		{ "inverterenable1_bt:",{
			inverterenable1,
			none } },
		{ "inverterenable2_bt:",{
			inverterenable2,
			none } },
		{ "inverterenable3_bt:",{
			inverterenable3,
			none } },
		{ "inverterenable4_bt:",{
			inverterenable4,
			none } },
		{ "inverterenable5_bt:",{
			inverterenable5,
			none } },
		{ "inverterenable6_bt:",{
			inverterenable6,
			none } },
		{ "inverterenable7_bt:",{
			inverterenable7,
			none } },
		{ "inverterenable8_bt:",{
			inverterenable8,
			none } },
		{ "inverterenable9_bt:",{
			inverterenable9,
			none } },
		{ "inverterenable10_bt:",{
			inverterenable10,
			none } },
		{ "inverterenable11_bt:",{
			inverterenable11,
			none } },
		{ "inverterenable12_bt:",{
			inverterenable12,
			none } },
		{ "inverterdisable1_bt:",{
			inverterdisable1,
			none } },
		{ "inverterdisable2_bt:",{
			inverterdisable2,
			none } },
		{ "inverterdisable3_bt:",{
			inverterdisable3,
			none } },
		{ "inverterdisable4_bt:",{
			inverterdisable4,
			none } },
		{ "inverterdisable5_bt:",{
			inverterdisable5,
			none } },
		{ "inverterdisable6_bt:",{
			inverterdisable6,
			none } },
		{ "inverterdisable7_bt:",{
			inverterdisable7,
			none } },
		{ "inverterdisable8_bt:",{
			inverterdisable8,
			none } },
		{ "inverterdisable9_bt:",{
			inverterdisable9,
			none } },
		{ "inverterdisable10_bt:",{
			inverterdisable10,
			none } },
		{ "inverterdisable11_bt:",{
			inverterdisable11,
			none } },
		{ "inverterdisable12_bt:",{
			inverterdisable12,
			none } },
		{ "invertertoggle1_bt:",{
			invertertoggle1,
			none } },
		{ "invertertoggle2_bt:",{
			invertertoggle2,
			none } },
		{ "invertertoggle3_bt:",{
			invertertoggle3,
			none } },
		{ "invertertoggle4_bt:",{
			invertertoggle4,
			none } },
		{ "invertertoggle5_bt:",{
			invertertoggle5,
			none } },
		{ "invertertoggle6_bt:",{
			invertertoggle6,
			none } },
		{ "invertertoggle7_bt:",{
			invertertoggle7,
			none } },
		{ "invertertoggle8_bt:",{
			invertertoggle8,
			none } },
		{ "invertertoggle9_bt:",{
			invertertoggle9,
			none } },
		{ "invertertoggle10_bt:",{
			invertertoggle10,
			none } },
		{ "invertertoggle11_bt:",{
			invertertoggle11,
			none } },
		{ "invertertoggle12_bt:",{
			invertertoggle12,
			none } },
        { "wipers_sw:",{
			wiperswitchincrease,
			wiperswitchdecrease
         } },
        { "wiper1_sw:",{
			wiper1switchincrease,
			wiper1switchdecrease } },
        { "wiper1cutoff_sw:",{
			wiper1cutofftoggle,
			none } },
        { "wiper1drive:",{
			wiper1handle,
			none } },
        { "wiper2_sw:",{
			wiper2switchincrease,
			wiper2switchdecrease } },
        { "wiper2cutoff_sw:",{
			wiper2cutofftoggle,
			none } },
        { "wiper2drive:",{
			wiper2handle,
			none } },
        { "wiper3_sw:",{
			wiper3switchincrease,
			wiper3switchdecrease } },
        { "wiper3cutoff_sw:",{
			wiper3cutofftoggle,
			none } },
        { "wiper3drive:",{
			wiper3handle,
			none } },
        { "wiper4_sw:",{
			wiper4switchincrease,
			wiper4switchdecrease } },
        { "wiper4cutoff_sw:",{
			wiper4cutofftoggle,
			none } },
        { "wiper4drive:",{
			wiper4handle,
			none } },
        { "wiper1reducer:",{
			wiper1reducerincrease,
			wiper1reducerdecrease } },
        { "wiper2reducer:",{
			wiper2reducerincrease,
			wiper2reducerdecrease } },
        { "wiper3reducer:",{
			wiper3reducerincrease,
			wiper3reducerdecrease } },
        { "blind:", {
            blindset,
            none } },
        { "blindcord:", {
            blindroll,
            none } },
        { "wiper4reducer:",{
			wiper4reducerincrease,
			wiper4reducerdecrease } },

    };
    return table;
}

user_command
drivermouse_input::adjust_command( user_command Command ) const {
    using enum user_command;

    if( true == Global.shiftState
     && Command != none ) {
        switch( Command ) {
            case mastercontrollerincrease: { Command = mastercontrollerincreasefast; break; }
            case mastercontrollerdecrease: { Command = mastercontrollerdecreasefast; break; }
            case secondcontrollerincrease: { Command = secondcontrollerincreasefast; break; }
            case secondcontrollerdecrease: { Command = secondcontrollerdecreasefast; break; }
            case independentbrakeincrease: { Command = independentbrakeincreasefast; break; }
            case independentbrakedecrease: { Command = independentbrakedecreasefast; break; }
            default: { break; }
        }
    }

    return Command;
}

std::optional<int>
drivermouse_input::universal_index( user_command const Command ) {
    using enum user_command;

    auto const index { static_cast<int>( Command ) - static_cast<int>( generictoggle0 ) };
    if( index < 0
     || index > static_cast<int>( generictoggle29 ) - static_cast<int>( generictoggle0 ) ) {
        return std::nullopt;
    }
    return index;
}

void
drivermouse_input::toggle_universal( int const Index ) const {

    auto const toggle { static_cast<user_command>( static_cast<int>( user_command::generictoggle0 ) + Index ) };
    m_relay.post( toggle, 0, 0, GLFW_PRESS, 0 );
    m_relay.post( toggle, 0, 0, GLFW_RELEASE, 0 );
}

//---------------------------------------------------------------------------
