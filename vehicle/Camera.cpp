/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "vehicle/Camera.h"

#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/utilities.h"
#include "utilities/glmHelpers.h"
#include "Console/Console.h"
#include "utilities/Timer.h"
#include "vehicle/Driver.h"
#include "vehicle/DynObj.h"
#include "physics/vehicle.h"
#include "world/worldgeometry.h"

//---------------------------------------------------------------------------

void TCamera::Init(glm::dvec3 const &NPos, glm::dvec3 const &NAngle /*, TCameraType const NType*/, TDynamicObject *Owner)
{

    vUp = { 0, 1, 0 };
    Velocity = { 0, 0, 0 };
    Angle = NAngle;
    Pos = NPos;

    m_owner = Owner;
};

void TCamera::Reset() {

    Angle = {};
    m_rotationoffsets = {};
};


void TCamera::OnCursorMove(double x, double y) {
    m_rotationoffsets.x += static_cast<float>(y);
    m_rotationoffsets.y += static_cast<float>(x);
}

static double ComputeAxisSpeed(double param, double walkspeed, double maxspeed, double threshold) {
    double absval = std::abs(param);
    // 2/3rd of the stick range lerps walk speed, past that we lerp between max walk and run speed
    double walk = walkspeed * std::min(absval / threshold, 1.0);
    double run  = std::max(0.0, absval - threshold) / (1.0 - threshold) * std::max(0.0, maxspeed - walkspeed);
    return (param >= 0.0 ? 1.0 : -1.0) * (walk + run);
}


// the flashlight of the player, switched as the key goes up. it is this player's alone: the command is an entity one, so it
// reaches only the camera of the machine it was given on, never the other players of a network game.
// the flashlight is one of the local lights, which go through the light clusters: with gfx.lights.clustered off it lights
// nothing, and the log says so to the player who turns it on
static void toggle_flashlight( int const Action ) {

    if( Action != GLFW_RELEASE ) {
        return;
    }
    Global.flashlight = !Global.flashlight;
    if( Global.flashlight && false == Global.gfx_lights_clustered ) {
        WriteLog( "The flashlight is on, but it lights nothing while gfx.lights.clustered is off in eu07.ini" );
    }
}

bool
TCamera::OnCommand( command_data const &Command ) {

    auto const walkspeed { 1.0 };
    auto const runspeed { 10.0 };

	// threshold position on stick between walk lerp and walk/run lerp
	auto const stickthreshold = 2.0 / 3.0;

    // the free camera of the editor as fast as its View menu sets it, Ctrl by the multiplier set there, in the top view by how far it reaches
    auto editorscale { 1.0 };
    auto editorfast { -1.0 };
    if( Global.EditorCameraOn && m_owner == nullptr ) {
        editorscale = Global.EditorCameraSpeed;
        if( Global.EditorOrtho && Global.EditorCameraZoomed ) {
            editorscale *= std::clamp( static_cast<double>( Global.EditorOrthoExtent ) / 150.0, 0.02, 200.0 );
        }
        editorfast = Global.EditorCameraFast;
    }
    // how many times faster the fast command of a move makes it: the editor's own, or the free fly's (Default) and the cab's (Cab)
    auto const fastness = [&]( bool const Fast, double const Editor, double const Default, double const Cab ) {
        if( false == Fast ) {
            return 1.0;
        }
        if( editorfast > 0.0 ) {
            return Editor;
        }
        if( false == FreeFlyModeFlag ) {
            return 1.0;
        }
        return m_owner == nullptr ? Default : Cab;
    };

    bool iscameracommand { true };
    switch( Command.command ) {

        case user_command::viewturn: {

            OnCursorMove(
                Command.param1 *  0.005 * Global.fMouseXScale / Global.ZoomFactor,
                Command.param2 *  0.01  * Global.fMouseYScale / Global.ZoomFactor );
            break;
        }

        case user_command::movehorizontal:
        case user_command::movehorizontalfast: {

            auto movespeed = 0.0; // vehicle external
            if( m_owner == nullptr ) { movespeed = runspeed; } // free roam
            else if( false == FreeFlyModeFlag ) { movespeed = walkspeed; } // vehicle cab

//            if( movespeed == 0.0 ) { break; } // enable to fix external cameras in place

            auto const speedmultiplier = editorscale * fastness( Command.command == user_command::movehorizontalfast, editorfast, 30.0, 5.0 );

            // left-right
            m_moverate.x = ComputeAxisSpeed(Command.param1, walkspeed, movespeed, stickthreshold) * speedmultiplier;
            // forward-back
            m_moverate.z = -ComputeAxisSpeed(Command.param2, walkspeed, movespeed, stickthreshold) * speedmultiplier;

            break;
        }

        case user_command::movevertical:
        case user_command::moveverticalfast: {

            auto movespeed = 0.0; // vehicle external
            if( m_owner == nullptr ) { movespeed = runspeed * 0.5; } // free roam
            else if( false == FreeFlyModeFlag ) { movespeed = walkspeed; } // vehicle cab

//            if( movespeed == 0.0 ) { break; } // enable to fix external cameras in place

            auto const speedmultiplier = editorscale * fastness( Command.command == user_command::moveverticalfast, std::max( 1.0, editorfast / 3.0 ), 10.0, 3.0 );
            // up-down
            m_moverate.y = ComputeAxisSpeed(Command.param1, walkspeed, movespeed, stickthreshold) * speedmultiplier;

            break;
        }

        case user_command::flashlighttoggle: {
            toggle_flashlight( Command.action );
            break;
        }

        default: {

            iscameracommand = false;
            break;
        }
    } // switch

    return iscameracommand;
}

static void UpdateVelocityAxis(double& velocity, double moverate, double deltatime)
{
    velocity = std::clamp(velocity + moverate * 10.0 * deltatime, -std::abs(moverate), std::abs(moverate));
}


void TCamera::Update()
{
    // check for sent user commands
    // NOTE: this is a temporary arrangement, for the transition period from old command setup to the new one
    // ultimately we'll need to track position of camera/driver for all human entities present in the scenario
    command_data command;
    // NOTE: currently we're only storing commands for local entity and there's no id system in place,
    // so we're supplying 'default' entity id of 0
	while( simulation::Commands.pop( command, static_cast<std::size_t>( command_target::entity ) | 0 ) ) {

        OnCommand( command );
    }

    auto const deltatime { Timer::GetDeltaRenderTime() }; // time without the pause

    // update rotation
    auto const rotationfactor { std::min( 1.0, 20 * deltatime ) };

    Angle.y -= static_cast<float>(m_rotationoffsets.y * rotationfactor);
    m_rotationoffsets.y *= static_cast<float>(1.0 - rotationfactor);
    Angle.y = static_cast<float>(std::remainder(Angle.y, 2.0 * std::numbers::pi));

    // Limit the camera pitch to +/- 90°.
    Angle.x = static_cast<float>(std::clamp(Angle.x - m_rotationoffsets.x * rotationfactor, -0.5 * std::numbers::pi, 0.5 * std::numbers::pi));
    m_rotationoffsets.x *= static_cast<float>(1.0 - rotationfactor);

    // update position
    if( m_owner == nullptr
     || true == FreeFlyModeFlag
     || false == Global.ctrlState
     || true == DebugCameraFlag ) {
        // ctrl is used for mirror view, so we ignore the controls when in vehicle if ctrl is pressed
        // McZapkie-170402: moving and looking around in free works the same as in follow
        UpdateVelocityAxis(Velocity.x, m_moverate.x, deltatime);
        UpdateVelocityAxis(Velocity.y, m_moverate.y, deltatime);
        UpdateVelocityAxis(Velocity.z, m_moverate.z, deltatime);
    }
    if( m_owner == nullptr
     || true == DebugCameraFlag ) {
        // free movement position update
        auto movement { Velocity };
		movement = RotateY(movement, (double)Angle.y);
        // the angles of the free camera are taken in the local axes of the body at the camera; on the plane they're the world's
        if( auto const &body { world_geometry::current_body() }; body.curved() ) {
            movement = glm::transpose( world_geometry::local_frame( body, Pos ) ) * movement;
        }
        Pos += movement * 5.0 * deltatime;
    }
    else {
        // attached movement position update
        auto movement { Velocity * -2.0 };
        movement.y = -movement.y;
        if( auto const *owner { ( m_owner->Mechanik ? m_owner->Mechanik : m_owner->ctOwner ) }; owner && owner->Occupied()
         && owner->Occupied()->CabOccupied() < 0 ) { 
            movement *= -1.f;
            movement.y = -movement.y;
        }
		movement = RotateY(movement, (double)Angle.y);

        m_owneroffset += movement * deltatime;
    }
}

bool TCamera::SetMatrix( glm::dmat4 &Matrix ) const {

    // the roll (z) is multiplied in first, so it acts last, about the line of sight: the sway of the cab tilts the view
    // the same way wherever the head is turned, as it did in 26.05. the order matters only with a roll (the cab shake,
    // or the angles of a camera entry of the scenery)
    Matrix = glm::rotate(Matrix, -(double)Angle.z, glm::dvec3(0, 0, 1)); // without this the vehicle turns, but the scenery doesn't
    Matrix = glm::rotate(Matrix, -(double)Angle.x, glm::dvec3(1, 0, 0));
	Matrix = glm::rotate(Matrix, -(double)Angle.y, glm::dvec3(0, 1, 0)); // in an external view: the direction of looking

    if( m_owner != nullptr && false == DebugCameraFlag ) {

        Matrix *= glm::lookAt(Pos, LookAt, glm::dvec3{ vUp } );
    }
    else {
        // the angles of the free camera are in the local axes of the body at the camera (x to the west, y up, z to the north), so
        // on a curved body the world is turned into them first; on the plane they're the world's and nothing is turned
        if( auto const &body { world_geometry::current_body() }; body.curved() ) {
            Matrix *= glm::dmat4 { world_geometry::local_frame( body, Pos ) };
        }
        Matrix = glm::translate( Matrix, -Pos ); // doesn't change the direction of looking
    }

    return true;
}

void TCamera::RaLook()
{ // change of the direction of looking - computes the yaw
    auto where = LookAt - Pos /*+ Math3D::vector3(0, 3, 0)*/; // a little up from the rails
    // the angles are of the free camera, so on a curved body they're in the local axes of the body at the camera (SetMatrix())
    if( auto const &body { world_geometry::current_body() }; body.curved() ) {
        where = world_geometry::local_frame( body, Pos ) * where;
    }
    if( where.x != 0.0 || where.z != 0.0 ) {
        Angle.y = static_cast<float>(atan2( -where.x, -where.z )); // horizontal angle
        m_rotationoffsets.y = 0.0;
    }
    double l = glm::length(where);
    if( l > 0.0 ) {
        Angle.x = static_cast<float>(asin( where.y / l )); // vertical angle
        m_rotationoffsets.x = 0.0;
    }
};
