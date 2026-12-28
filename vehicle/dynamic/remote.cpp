/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the vehicles of the other players of a multiplayer session (network/mp_client.*): placed, moved and set by what their players
// send, their physics doesn't run here

#include "stdafx.h"
#include "vehicle/DynObj.h"
#include "network/mp_protocol.h"
#include "physics/vehicle.h"
#include "simulation/fixedstep.h"
#include "utilities/glmHelpers.h"
#include "utilities/utilities.h"

#include <algorithm>

void TDynamicObject::SetRemoteTransform(glm::dvec3 const &pos, glm::dvec3 const &front, glm::dvec3 const &up, glm::dvec3 const &left)
{
    if (!network::IsFiniteVec3(pos))
    {
        return;
    }
    glm::dvec3 f = front;
    glm::dvec3 u = up;
    glm::dvec3 l = left;
    if (!network::OrthonormalizeBasis(f, u, l))
    {
        return;
    }
    // for the temporal anti-aliasing, which otherwise takes the moving vehicle for a standing one; none for a jump
    SetDrawnMovement(simulation::fixed_step::drawn_movement(vPosition, pos));
    vPosition = pos;
    vFront = f;
    vUp = u;
    vLeft = l;

    mMatrix = BasisChange(vLeft, vUp, vFront);
    mMatrix = glm::inverse(mMatrix);

    double const half_len = (physics ? physics->Dim.L * 0.5 : 8.0);
    vCoulpler[VehicleEnd::front] = vPosition + vFront * half_len;
    vCoulpler[VehicleEnd::rear] = vPosition - vFront * half_len;
    double const halfAxle = fAxleDist * 0.5;
    Axle0.pPosition = vPosition + vFront * halfAxle;
    Axle1.pPosition = vPosition - vFront * halfAxle;
    // the gaps between the couplers and the searches for neighbours go by it
    if (physics)
    {
        physics->SetLoc({-vPosition.x, vPosition.z, vPosition.y});
    }
}

void TDynamicObject::ApplyRemoteState(network::RemoteVehicleState const &st)
{
    if (!physics)
    {
        return;
    }
    physics::RemoteState state;
    state.speed = st.vel / 3.6;
    state.pantographs[VehicleEnd::front] = st.pantFront;
    state.pantographs[VehicleEnd::rear] = st.pantRear;
    state.lights[VehicleEnd::front] = st.lightsFront;
    state.lights[VehicleEnd::rear] = st.lightsRear;
    state.activeCab = st.cabActive;
    state.compartmentLights = st.compartmentLights;
    state.doors[VehicleSide::left] = {st.doorLeft, st.doorLeftOpening, st.doorLeftClosing};
    state.doors[VehicleSide::right] = {st.doorRight, st.doorRightOpening, st.doorRightClosing};
    state.doorsLocked = st.doorLocked;
    state.horns = st.horn;
    state.converter = st.converter;
    state.compressor = st.compressor;
    state.pantographCompressor = st.pantComp;
    state.resistorFans = st.brVent;
    physics->FollowRemote(state);

    HighBeamLights = st.highBeam;
    DimHeadlights = st.dimHeadlights;
    HeadlightsAoff = st.headlightsAOff;
    HeadlightsBoff = st.headlightsBOff;
    InteriorLightLevel = st.interiorLight;
}

// the arms of the pantograph of another player's vehicle, up or down as it was sent, and the sound when that changes
void TDynamicObject::MoveRemotePantograph(TAnimPant &Pantograph, VehicleEnd const End, double const dt)
{
    bool const active = physics->pantographs[End].is_active;
    double k = Pantograph.fAngleL;
    if (active)
    {
        if (double const difference = 2.0 - Pantograph.PantWys; difference > 0.001)
        {
            k += std::min(0.075 * dt, 0.55 * difference);
        }
    }
    else if (k > Pantograph.fAngleL0)
    {
        k = std::max(Pantograph.fAngleL0, k - 0.15 * dt);
    }
    if (k != Pantograph.fAngleL)
    {
        Pantograph.SetLowerArm(k);
    }
    if (m_pantographsoundstate[End] == active)
    {
        return;
    }
    m_pantographsoundstate[End] = active;
    for (auto &sounds : m_pantographsounds)
    {
        double const offset = sounds.sPantUp.offset().z;
        if (End == VehicleEnd::front ? offset > 0 : offset < 0)
        {
            (active ? sounds.sPantUp : sounds.sPantDown).play(sound_flags::exclusive);
        }
    }
}

void TDynamicObject::UpdateRemote(double dt)
{
    if (!bEnabled || !physics)
    {
        return;
    }

    // Ensure auxiliary power/air flags allow horns & pantographs to function on remote consists
    physics->KeepRemoteSupplied();

    if (dt > 0.0)
    {
        double const vMs = physics->V();
        double const deg_per_m_l = 114.59155902616464 / std::max(0.1, static_cast<double>(physics->WheelDiameterL));
        double const deg_per_m_t = 114.59155902616464 / std::max(0.1, static_cast<double>(physics->WheelDiameterT));
        dWheelAngle[0] = clamp_circular(dWheelAngle[0] + deg_per_m_l * vMs * dt);
        dWheelAngle[1] = clamp_circular(dWheelAngle[1] + deg_per_m_l * vMs * dt);
        dWheelAngle[2] = clamp_circular(dWheelAngle[2] + deg_per_m_t * vMs * dt);
    }

    if (pants != nullptr && dt > 0.0)
    {
        for (int i = 0; i < std::min(iAnimType[ANIM_PANTS], 2); ++i)
        {
            if (TAnimPant *pantograph = pants[i].fParamPants; pantograph != nullptr && pantograph->PantWys >= 0.0)
            {
                MoveRemotePantograph(*pantograph, i == 0 ? VehicleEnd::front : VehicleEnd::rear, dt);
            }
        }
    }

    SetLightDimmings();
    if (SectionLightsActive != physics->CompartmentLights.is_active)
    {
        toggle_lights();
    }
    // the sounds are played by TTrack::RenderDynSounds() with those of the other vehicles on the track
}

void TDynamicObject::StopRemoteSounds()
{
    sHorn1.stop();
    sHorn2.stop();
    sHorn3.stop();
    sConverter.stop();
    sBRVent.stop();
    sCompressor.stop();
    sCompressorIdle.stop();
    sSmallCompressor.stop();
#ifdef EU07_SOUND_BOGIESOUNDS
    for (auto &bogiesound : m_bogiesounds)
    {
        bogiesound.stop();
    }
#else
    m_outernoise.stop();
#endif
    for (auto &door : m_doorsounds)
    {
        door.rsDoorOpen.stop();
        door.rsDoorClose.stop();
        door.step_open.stop();
        door.step_close.stop();
    }
}
