/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// a vehicle put on its tracks at given places of its axles, and taken off them: the vehicles of the other players of a
// multiplayer session, and the vehicles of the scenery they stand in for while they do

#include "stdafx.h"
#include "vehicle/DynObj.h"
#include "physics/vehicle.h"
#include "world/Track.h"

#include <algorithm>
#include <cmath>

namespace {

// takes the vehicle off the list of the track it's on, if it's on it
void leave_track_list(TDynamicObject &Vehicle)
{
    if (Vehicle.MyTrack != nullptr && Vehicle.MyTrack->CheckDynamicObject(&Vehicle))
    {
        Vehicle.MyTrack->RemoveDynamicObject(&Vehicle);
    }
    Vehicle.MyTrack = nullptr;
}

} // namespace

bool TDynamicObject::PlaceAxles(std::array<AxlePlace, 2> const &Places)
{
    if (false == Axle0.Place(Places[0]) || false == Axle1.Place(Places[1]))
    {
        LiftAxles();
        return false;
    }
    // the antennas of the train protection follow the axles
    ReplaceAtpAntennas();
    // the vehicle is on the list of the track its leading axle is on, as ABuCheckMyTrack() keeps it
    if (auto *track{iAxleFirst != 0 ? Axle1.GetTrack() : Axle0.GetTrack()}; track != MyTrack)
    {
        leave_track_list(*this);
        track->AddDynamicObject(this);
    }
    // the body goes with the axles; that of another player's vehicle is where its player says (set_remote_transform()), and one off the
    // track lies on the ground
    if (false == is_remote_mp && false == physics->OffTrack.active())
    {
        place_by_axles();
    }
    // the gaps between the couplers and the searches for neighbours go by it
    physics->SetLoc({-vPosition.x, vPosition.z, vPosition.y});
    return true;
}

bool TDynamicObject::PlaceInside(TTrack &Track, double const Distance)
{
    auto const length{Track.Length()};
    // half the distance of the axles, less on a track shorter than it
    auto const half{0.5 * std::min(static_cast<double>(fAxleDist), length)};
    auto const middle{std::clamp(Distance, half, length - half)};
    auto const direction{iDirection != 0 ? 1.0 : -1.0};
    Axle0.Belong(this);
    Axle1.Belong(this);
    return PlaceAxles({AxlePlace{&Track, 0, middle + direction * half, direction, 0, 0}, AxlePlace{&Track, 0, middle - direction * half, direction, 0, 0}});
}

TDynamicObject::PlacesFit TDynamicObject::FitOf(std::array<AxlePlace, 2> const &Places, glm::dvec3 const &Position, glm::dvec3 const &Front)
{
    using enum PlacesFit;
    constexpr double nearest{1.0}; // [m]
    // probes aren't counted on the tracks they are put on
    std::array<TTrackFollower, 2> axles;
    for (std::size_t index = 0; index < axles.size(); ++index)
    {
        axles[index].MakeProbe(nullptr, nullptr);
        if (false == axles[index].Place(Places[index]))
        {
            return elsewhere;
        }
    }
    glm::dvec3 const between{axles[0].pPosition - axles[1].pPosition};
    auto const distance{glm::length(between)};
    glm::dvec3 const apart{Position - 0.5 * (axles[0].pPosition + axles[1].pPosition)};
    if (distance < 0.1 || distance > 40.0 || false == (glm::length(apart) <= placesReach))
    {
        return elsewhere;
    }
    glm::dvec3 const along{between / distance};
    return (glm::length(apart) <= nearest && glm::dot(Front, along) >= 0.998) ? exact : beside;
}

void TDynamicObject::LiftAxles()
{
    Axle0.Lift();
    Axle1.Lift();
    leave_track_list(*this);
}

void TDynamicObject::Hide()
{
    if (hidden)
    {
        return;
    }
    hiddenPlaces = AxlePlaces();
    LiftAxles();
    hidden = true;
    bEnabled = false;
}

bool TDynamicObject::Show()
{
    if (false == hidden)
    {
        return true;
    }
    hidden = false;
    if (hiddenPlaces[0].track == nullptr || hiddenPlaces[1].track == nullptr || false == PlaceAxles(hiddenPlaces))
    {
        // nowhere to put it back: it goes as any vehicle off the tracks does
        bDynamicRemove = true;
        return false;
    }
    bEnabled = true;
    return true;
}

bool TDynamicObject::ShowAt(std::array<AxlePlace, 2> const &Places)
{
    hiddenPlaces = Places;
    if (hidden && false == is_remote_mp)
    {
        // it stands there, on the track: neither its speed nor its way off the track is from that place
        physics->SetV(0.0);
        physics->Vel = 0.0;
        physics->OffTrack.reset();
        m_offtrackplaced = false;
    }
    return Show();
}
