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

void TController::MoveTo(TDynamicObject *to)
{ // przesunięcie AI do innego pojazdu (przy zmianie kabiny)
    if( to->Mechanik != nullptr
     && to->Mechanik != this ) {
        // ai controller thunderdome, there can be only one
        if( to->Mechanik->aiControlled ) {
            if( to->Mechanik->primary() ) {
                // take over boss duties
                primary( true );
            }
            // the vehicles in the charge of the driver deleted here are this one's from now on. they're looked for among all
            // vehicles, not along the couplers: a train parted by a broken coupler is still in the charge of its driver
            for( auto *vehicle : simulation::Vehicles.sequence() ) {
                if( vehicle->ctOwner == to->Mechanik ) {
                    vehicle->ctOwner = this;
                }
            }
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
    pVehicle = to;
    ControllingSet(); // utworzenie połączenia do sterowanego pojazdu
    pVehicle->Mechanik = this;

}
