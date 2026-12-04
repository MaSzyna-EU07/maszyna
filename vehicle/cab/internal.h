/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/
/*
    MaSzyna EU07 locomotive simulator
    Copyright (C) 2001-2004  Marcin Wozniak, Maciej Czapkiewicz and others

*/

// the constants and helpers the files of the cab share: only they include this header

#pragma once

#include "vehicle/Train.h"
#include "vehicle/horn.h"
#include "vehicle/linebreaker.h"
#include "vehicle/holdcoillever.h"
#include "vehicle/compartmentlightsswitch.h"
#include "vehicle/odometer.h"
#include "vehicle/mainctrlact.h"
#include "utilities/Globals.h"
#include "simulation/simulation.h"
#include "simulation/blackboxrecorder.h"
#include "world/Event.h"
#include "simulation/simulationtime.h"
#include "vehicle/Camera.h"
#include "utilities/Logs.h"
#include "model/MdlMngr.h"
#include "model/Model3d.h"
#include "utilities/Timer.h"
#include "vehicle/Driver.h"
#include "vehicle/DynObj.h"
#include "world/mtable.h"
#include "Console.h"
#include "application/application.h"
#include "rendering/renderer.h"
#include "physics/vehicle.h"
#include <future>
#include <thread>
#include <cmath>
#include <algorithm>
#include <format>

/*
namespace input {

extern user_command command;

}
*/


auto const EU07_CONTROLLER_BASERETURNDELAY{0.5f};

// what the split parts of TTrain share, kept out of the global namespace
namespace vehicle_cab
{

bool is_hold_coil_lever(TGauge const &Button);
// the state of the ETCS on board for the screens of the cab (etcs_* keys), vehicle/cab/etcsstate.cpp
void InsertEtcsState(dictionary_source &Dict, physics::Atp const &Atp);

} // namespace vehicle_cab

