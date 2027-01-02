/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the driver going over to another vehicle of the train. apart from the rest of the consist, for the tests

#include "stdafx.h"
#include "vehicle/Driver.h"

#include "simulation/simulation.h"
#include "utilities/utilities.h"
#include "vehicle/DynObj.h"

namespace {

// the vehicles in the charge of the driver about to be deleted are the other one's from now on. they're looked for among all
// vehicles, not along the couplers: a train parted by a broken coupler is still in the charge of its driver
void hand_over_vehicles( TController const *From, TController *To ) {
    for( auto *vehicle : simulation::Vehicles.sequence() ) {
        if( vehicle->ctOwner == From ) {
            vehicle->ctOwner = To;
        }
    }
}

} // namespace

void TController::MoveTo(TDynamicObject *to)
{ // przesunięcie AI do innego pojazdu (przy zmianie kabiny)
    if( to->Mechanik != nullptr
     && to->Mechanik != this ) {
        // ai controller thunderdome, there can be only one
        if( to->Mechanik->aiControlled ) {
            if( false == aiControlled
             && false == primary()
             && to->Mechanik->primary() ) {
                // the player comes to the driver in charge of the train. that one knows its timetable and orders and the player's own
                // driver has none, so the player goes on with it, as after getting straight into its cab and taking the controls
                auto *leader { to->Mechanik };
                hand_over_vehicles( this, leader );
                leader->TakeControl( false );
                pVehicle->Mechanik = nullptr;
                delete this;
                return;
            }
            if( to->Mechanik->primary() ) {
                // take over boss duties
                primary( true );
            }
            hand_over_vehicles( to->Mechanik, this );
            SafeDelete( to->Mechanik );
        }
        else {
            // can't quite delete a human
            if( aiControlled ) {
                delete this;
            }
            return;
        }
    }
    pVehicle->Mechanik = nullptr;
    settle_in( to );
    pVehicle->Mechanik = this;

}

void TController::settle_in( TDynamicObject *Vehicle ) {

    pVehicle = Vehicle;
    ControllingSet(); // utworzenie połączenia do sterowanego pojazdu
}
