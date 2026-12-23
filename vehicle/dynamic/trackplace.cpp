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
    // the gaps between the couplers and the searches for neighbours go by it
    physics->SetLoc({-vPosition.x, vPosition.z, vPosition.y});
    return true;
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
