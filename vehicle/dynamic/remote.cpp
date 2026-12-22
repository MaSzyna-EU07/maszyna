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
#include "utilities/glmHelpers.h"
#include "utilities/utilities.h"
#include "world/Track.h"

#include <algorithm>

void TDynamicObject::set_remote_transform(glm::dvec3 const &pos, glm::dvec3 const &front, glm::dvec3 const &up, glm::dvec3 const &left)
{
    if (!network::is_finite_vec3(pos))
    {
        return;
    }
    glm::dvec3 f = front;
    glm::dvec3 u = up;
    glm::dvec3 l = left;
    if (!network::orthonormalize_basis(f, u, l))
    {
        return;
    }
    vPosition = pos;
    vFront = f;
    vUp = u;
    vLeft = l;

    mMatrix = BasisChange(vLeft, vUp, vFront);
    mMatrix = glm::inverse(mMatrix);

    double const half_len = (physics ? physics->Dim.L * 0.5 : 8.0);
    vCoulpler[VehicleEnd::front] = vPosition + vFront * half_len;
    vCoulpler[VehicleEnd::rear] = vPosition - vFront * half_len;
    double const half_axle = fAxleDist * 0.5;
    Axle0.pPosition = vPosition + vFront * half_axle;
    Axle1.pPosition = vPosition - vFront * half_axle;
}

void TDynamicObject::apply_remote_state(network::remote_vehicle_state const &st)
{
    if (!physics)
    {
        return;
    }
    physics::RemoteState state;
    state.speed = st.vel / 3.6;
    state.pantographs[VehicleEnd::front] = st.pant_front;
    state.pantographs[VehicleEnd::rear] = st.pant_rear;
    state.lights[VehicleEnd::front] = st.lights_front;
    state.lights[VehicleEnd::rear] = st.lights_rear;
    state.activeCab = st.cab_active;
    state.compartmentLights = st.compartment_lights;
    state.doors[VehicleSide::left] = {st.door_left, st.door_left_opening, st.door_left_closing};
    state.doors[VehicleSide::right] = {st.door_right, st.door_right_opening, st.door_right_closing};
    state.doorsLocked = st.door_locked;
    state.horns = st.horn;
    state.converter = st.converter;
    state.compressor = st.compressor;
    state.pantographCompressor = st.pant_comp;
    state.resistorFans = st.br_vent;
    physics->FollowRemote(state);

    HighBeamLights = st.high_beam;
    DimHeadlights = st.dim_headlights;
    HeadlightsAoff = st.headlights_a_off;
    HeadlightsBoff = st.headlights_b_off;
    set_interior_light_level(st.interior_light);
}

void TDynamicObject::update_remote_track(TTrack *target_track)
{
    if (!target_track || target_track == MyTrack)
    {
        return;
    }
    int const axles = std::max(2, iNumAxles);
    // Increment new track first so shared isolated sections do not briefly drop to zero
    target_track->AxleCounter(+axles, this);
    if (MyTrack != nullptr)
    {
        MyTrack->AxleCounter(-axles, this);
        if (MyTrack->CheckDynamicObject(this))
        {
            MyTrack->RemoveDynamicObject(this);
        }
    }
    MyTrack = nullptr;
    target_track->AddDynamicObject(this);
}

void TDynamicObject::reset_remote_axles()
{
    if (TTrack *t0 = Axle0.GetTrack(); t0 != nullptr)
    {
        t0->AxleCounter(-1, this);
    }
    if (TTrack *t1 = Axle1.GetTrack(); t1 != nullptr)
    {
        t1->AxleCounter(-1, this);
    }
    Axle0.Reset();
    Axle1.Reset();
    if (MyTrack != nullptr)
    {
        if (is_remote_mp)
        {
            MyTrack->AxleCounter(-std::max(2, iNumAxles), this);
        }
        if (MyTrack->CheckDynamicObject(this))
        {
            MyTrack->RemoveDynamicObject(this);
        }
        MyTrack = nullptr;
    }
}

// the arms of the pantograph of another player's vehicle, up or down as it was sent, and the sound when that changes
void TDynamicObject::move_remote_pantograph(TAnimPant &Pantograph, VehicleEnd const End, double const dt)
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

void TDynamicObject::update_remote(double dt)
{
    if (!bEnabled || !physics)
    {
        return;
    }

    // Ensure auxiliary power/air flags allow horns & pantographs to function on remote consists
    physics->KeepRemoteSupplied();

    if (dt > 0.0)
    {
        double const v_ms = physics->V();
        double const deg_per_m_l = 114.59155902616464 / std::max(0.1, static_cast<double>(physics->WheelDiameterL));
        double const deg_per_m_t = 114.59155902616464 / std::max(0.1, static_cast<double>(physics->WheelDiameterT));
        dWheelAngle[0] = clamp_circular(dWheelAngle[0] + deg_per_m_l * v_ms * dt);
        dWheelAngle[1] = clamp_circular(dWheelAngle[1] + deg_per_m_l * v_ms * dt);
        dWheelAngle[2] = clamp_circular(dWheelAngle[2] + deg_per_m_t * v_ms * dt);
    }

    if (pants != nullptr && dt > 0.0)
    {
        for (int i = 0; i < std::min(iAnimType[ANIM_PANTS], 2); ++i)
        {
            if (TAnimPant *pantograph = pants[i].fParamPants; pantograph != nullptr && pantograph->PantWys >= 0.0)
            {
                move_remote_pantograph(*pantograph, i == 0 ? VehicleEnd::front : VehicleEnd::rear, dt);
            }
        }
    }

    SetLightDimmings();
    if (SectionLightsActive != physics->CompartmentLights.is_active)
    {
        toggle_lights();
    }
    RenderSounds();
}

void TDynamicObject::stop_remote_sounds()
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
