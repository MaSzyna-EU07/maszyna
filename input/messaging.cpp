/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "input/messaging.h"
#include "input/commandframe.h"

#include "utilities/globalsession.h"
#include "application/application.h"
#include "simulation/simulation.h"
#include "world/Track.h"
#include "simulation/simulationtime.h"
#include "simulation/signals.h"
#include "world/Event.h"
#include "vehicle/DynObj.h"
#include "vehicle/Driver.h"
#include "vehicle/Train.h"
#include "world/mtable.h"
#include "utilities/Logs.h"
#include "physics/vehicle.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <format>
#include <optional>
#include <string_view>

#ifdef _WIN32
extern "C"
{
    GLFWAPI HWND glfwGetWin32Window( GLFWwindow* window );
}
#endif

namespace multiplayer {

std::uint32_t const EU07_MESSAGEHEADER { MAKE_ID4( 'E','U','0','7' ) };

#ifdef _WIN32
namespace {

// puts Text into the Room bytes at Destination with its terminating zero, cut to fit if it is longer; the length put
std::size_t
put_string( char *Destination, std::size_t const Room, std::string_view const Text ) {

    auto const length { std::min( Text.size(), Room - 1 ) };
    std::memcpy( Destination, Text.data(), length );
    Destination[ length ] = '\0';
    return length;
}

// puts Text into a field of Room bytes of a record zeroed before, cut to fit: a text which fills the field goes without the
// terminating zero, as the field is read whole (a name of 16 characters arrives whole, as it did before the cut)
void
put_field( char *Destination, std::size_t const Room, std::string const &Text ) {

    std::memcpy( Destination, Text.data(), std::min( Text.size(), Room ) );
}

} // namespace
#endif

void
Navigate([[maybe_unused]] std::string const &ClassName, [[maybe_unused]] UINT Msg, [[maybe_unused]] WPARAM wParam, [[maybe_unused]] LPARAM lParam) {
#ifdef _WIN32
    // send a message to the controlling program
    HWND h = FindWindow(ClassName.c_str(), 0); // could be remembered
    if (h == 0)
        h = FindWindow(0, ClassName.c_str()); // could be remembered
    SendMessage(h, Msg, wParam, lParam);
#endif
}

namespace {

// the text at Offset of the Content of a message with the command Command; none, with a line in the log, if it goes beyond the content
std::optional<std::string>
received_text( int const Command, std::span<char const> const Content, std::size_t const Offset ) {

    auto text { ReadCommandText( Content, Offset ) };
    if( false == text.has_value() ) {
        ErrorLog( std::format( "Bad message: command {} ignored, its text goes beyond the {} bytes received", Command, commandHeaderSize + Content.size() ) );
    }
    return text;
}

// the vehicle a message names, "*" is the one of the user; nullptr if there is none
TDynamicObject *
named_vehicle( std::string const &Name ) {

    if( false == Name.starts_with( '*' ) ) {
        return simulation::Vehicles.find( Name );
    }
    return simulation::Train != nullptr ? simulation::Train->Dynamic() : nullptr;
}

// the commands of OnCommandGet() with more to do than an answer: Frame as it came, Content where their texts are read from

// command 2: an event queued
void
queueEvent( MessageFrame const &Frame, std::span<char const> const Content ) {

    auto const name { received_text( Frame.iComm, Content, 0 ) };
    if( false == name.has_value() ) { return; }
    CommLog(std::format("{} {} {} rcvd", Now(), Frame.iComm, *name));

    if( Global.iMultiplayer ) {
        auto const *foundevent = simulation::Events.FindEvent( *name );
        if (foundevent != nullptr && (typeid(*foundevent) == typeid(multi_event)
             || typeid(*foundevent) == typeid(lights_event)
             || typeid(*foundevent) == typeid(simulation::SignalEvent)
             || foundevent->m_sibling != nullptr)) {
            // only an explicit or implicit Multiple
				command_relay commandrelay;
				commandrelay.post(user_command::queueevent, 0.0, 0.0, GLFW_PRESS, 0, glm::vec3(0.0f), &foundevent->name());
        }
    }
}

// command 3: an order for the driver of a vehicle
void
orderDriver( MessageFrame const &Frame, std::span<char const> const Content ) {

    auto const order { received_text( Frame.iComm, Content, 8 ) }; // first string (two floats before it)
    if( false == order.has_value() ) { return; }
    // the name of the vehicle is the second one
    auto const name { received_text( Frame.iComm, Content, 10 + order->size() ) };
    if( false == name.has_value() ) { return; }
    CommLog(std::format("{} {} {} rcvd", Now(), Frame.iComm, *name));
    auto *vehicle = simulation::Vehicles.find( *name );
    if( vehicle != nullptr
     && vehicle->Mechanik != nullptr ) {
        vehicle->Mechanik->PutCommand(
            *order,
            Frame.fPar[0], Frame.fPar[1],
            nullptr,
            TStopReason::stopExt ); // the floats are in front
        WriteLog("AI command: " + *order);
    }
}

// command 4: whether a track is free
void
reportFreeTrack( MessageFrame const &Frame, std::span<char const> const Content ) {

    auto const name { received_text( Frame.iComm, Content, 0 ) };
    if( false == name.has_value() ) { return; }
	CommLog(std::format("{} {} {} rcvd", Now(), Frame.iComm, *name));

    auto const *track = simulation::Paths.find( *name );
    if( track != nullptr
     && track->IsEmpty() ) {
        WyslijWolny( track->name() );
    }
}

// command 5: the time and the pause set
void
setParameters( MessageFrame const &Frame ) {

	CommLog(std::format("{} {} params {} rcvd", Now(), Frame.iComm, Frame.iPar[0]));
    if ((Frame.iPar[0] & 1) && Global.ClockLocked)
    {
        // the live weather keeps the clock of the system (weather.live.locktime), as for the setdatetime command
        WriteLog("Time: not set, the live weather keeps the clock of the system (weather.live.locktime)");
    }
    else if ((Frame.iPar[0] & 1) && std::isfinite(Frame.fPar[1])) // set the time
    {
        // fPar[1]: the time of the day as a fraction of it. whole days, if given, are no date the clock
        // could take (they used to go to the day of the month, which became 0), so the date stays as it is,
        // and the day of the year (Global.fMoveLight) with it
        auto const t = Frame.fPar[1];
        auto const second{static_cast<int>(std::floor((t - std::floor(t)) * 24.0 * 60.0 * 60.0))};
        auto &time{simulation::Time.data()};
        time.wHour = static_cast<uint16_t>(second / 3600);
        time.wMinute = static_cast<uint16_t>(second / 60 % 60);
        time.wSecond = static_cast<uint16_t>(second % 60);
    }
    if (Frame.iPar[0] & 2)
    { // set the pause flags
        Global.iPause = static_cast<int>(Frame.fPar[2]); // assumes that the sender knows what it does
    }
}

// command 6: the state of a vehicle, or the names of all of them for no name
void
reportVehicle( MessageFrame const &Frame, std::span<char const> const Content ) {

    // 2014-12: this has to work for vehicles without a crew too
    auto const name { received_text( Frame.iComm, Content, 0 ) };
    if( false == name.has_value() ) { return; }
    CommLog(std::format("{} {} {} rcvd", Now(), Frame.iComm, *name));
    if( false == name->empty() ) {
        // a name was given: find the first vehicle with this name and send its parameters back in frame #7
        auto const *vehicle = named_vehicle( *name );
        if( vehicle != nullptr ) {
            WyslijNamiary( vehicle ); // send the information on the vehicle
        }
    }
    else {
        // no name was given: send frames 6 with the names of the AI vehicles (if all are needed, recognise e.g. "*")
        simulation::Vehicles.DynamicList();
    }
}

// command 10: whether an isolated section is occupied
void
reportIsolated( MessageFrame const &Frame, std::span<char const> const Content ) {

    auto const name { received_text( Frame.iComm, Content, 0 ) };
    if( false == name.has_value() ) { return; }
	CommLog(std::format("{} {} {} rcvd", Now(), Frame.iComm, *name));
    simulation::Paths.IsolatedBusy( *name );
}

// command 13: the damage of the vehicles of a consist
void
damageConsist( MessageFrame const &Frame, std::span<char const> const Content ) {

    auto const name { received_text( Frame.iComm, Content, 1 ) };
    if( false == name.has_value() ) { return; }
    // the byte of the flags is taken for the length of the text logged, as it always was, but for no more than what came
    auto const logged { std::string_view( Content.data(), Content.size() ).substr( 1, static_cast<unsigned char>( Frame.cString[0] ) ) };
	CommLog(std::format("{} {} {} rcvd", Now(), Frame.iComm, logged));
    if( false == name->empty() ) // if a name was given
    { // find the first vehicle with this name and send its parameters back in frame #13
        auto *lookup = named_vehicle( *name );
        if( lookup == nullptr ) { return; } // nothing found, nothing to do
        auto *d { lookup };
        while( d != nullptr ) {
            d->Damage( Frame.cString[ 0 ] );
            d = d->Next(); // the remaining ones too
        }
        d = lookup->Prev();
        while( d != nullptr ) {
            d->Damage( Frame.cString[ 0 ] );
            d = d->Prev(); // the other way too
        }
        WyslijUszkodzenia( lookup->asName, static_cast<char>(lookup->physics->equipmentFaults.Bits()) ); // send back the information on the vehicle
    }
}

} // namespace

void
OnCommandGet(std::span<char const> const Message)
{ // takes a message from the server
    auto const frame { ReadCommandFrame( Message ) };
    if( false == frame.has_value() ) {
        ErrorLog( std::format( "Bad message: ignored, {} bytes received are less than its header", Message.size() ) );
        return;
    }
    auto const *received { &*frame };
    auto const content { Message.subspan( commandHeaderSize ) }; // the texts are read from here, as far as they came
    if (received->iSignature == EU07_MESSAGEHEADER )
        switch (received->iComm)
        {
        case 0: // send back the version
			CommLog(std::format("{} {} version rcvd", Now(), received->iComm));
            WyslijString(Global.asVersion, 0); // introduce itself
            break;
        case 1: // send back the name of the scenery
			CommLog(std::format("{} {} scenery rcvd", Now(), received->iComm));
            WyslijString(Global.SceneryFile, 1); // name of the scenery
            break;
        case 2: // event
            queueEvent( *received, content );
            break;
        case 3: // order for the AI
            if (Global.iMultiplayer)
            {
                orderDriver( *received, content );
            }
            break;
        case 4: // check if a track is occupied
            reportFreeTrack( *received, content );
            break;
        case 5: // set parameters
            setParameters( *received );
            break;
        case 6: // get the parameters of the motion of a vehicle
            if (Global.iMultiplayer) {
                reportVehicle( *received, content );
            }
            break;
        case 8: // send the information on the occupied tracks again
			CommLog(std::format("{} {} all busy track rcvd", Now(), received->iComm));
            simulation::Paths.TrackBusyList();
            break;
        case 9: // send the information on the occupied isolated sections again
			CommLog(std::format("{} {} all busy isolated rcvd", Now(), received->iComm));
            simulation::Paths.IsolatedBusyList();
            break;
        case 10: // check if a single isolated section is occupied
            reportIsolated( *received, content );
            break;
        case 11: // set the parameters of the motion of a vehicle
            break;
		case 12: // short frame with the parameters of the AI vehicles (all of them!!)
			CommLog(std::format("{} {} obsadzone rcvd", Now(), received->iComm));
            WyslijObsadzone();
			break;
		case 13: // frame with the damage and other states of a vehicle, e.g. turning off the vigilance system, turning on the manual control etc.
            damageConsist( *received, content );
			break;
        default:
            break;
		}
}

void
WyslijEvent([[maybe_unused]] std::string_view const e, [[maybe_unused]] std::string_view const d)
{ // still to be cleaned up
#ifdef _WIN32
    MessageFrame r;
    r.iSignature = EU07_MESSAGEHEADER;
    r.iComm = 2; // 2 - event
    // the name of the event, then the one of the activator, each with its length before it and a zero after it
    auto const i { put_string( r.cString.data() + 1, r.cString.size() - 3, e ) }; // room left for the second length and zero
    r.cString[0] = char(i);
    auto const j { put_string( r.cString.data() + 3 + i, r.cString.size() - 3 - i, d ) };
    r.cString[i + 2] = char(j); // counter after the closing zero
    COPYDATASTRUCT cData;
    cData.dwData = EU07_MESSAGEHEADER; // signature
    cData.cbData = (DWORD)(12 + i + j); // 8 + two counters and two closing zeros
    cData.lpData = &r;
    Navigate( "TEU07SRK", WM_COPYDATA, (WPARAM)glfwGetWin32Window( Application.window() ), (LPARAM)&cData );
	CommLog( std::format( "{} {} {} sent", Now(), r.iComm, e ) );
#endif
}

void
WyslijUszkodzenia([[maybe_unused]] std::string_view const t, [[maybe_unused]] char fl)
{ // sends information as a single text
#ifdef _WIN32
    MessageFrame r;
    r.iSignature = EU07_MESSAGEHEADER;
	r.iComm = 13; // number of the message
	r.cString[0] = char(fl);
	auto const i { put_string( r.cString.data() + 2, r.cString.size() - 2, t ) }; // with the closing zero
	r.cString[1] = char(i);
	COPYDATASTRUCT cData;
    cData.dwData = EU07_MESSAGEHEADER; // signature
	cData.cbData = (DWORD)(11 + i); // 8 + the flag, the counter and the closing zero
	cData.lpData = &r;
    Navigate( "TEU07SRK", WM_COPYDATA, (WPARAM)glfwGetWin32Window( Application.window() ), (LPARAM)&cData );
	CommLog( std::format( "{} {} {} sent", Now(), r.iComm, t ) );
#endif
}

void
WyslijString([[maybe_unused]] std::string_view const t, [[maybe_unused]] int n)
{ // sends information as a single text
#ifdef _WIN32
    MessageFrame r;
    r.iSignature = EU07_MESSAGEHEADER;
    r.iComm = n; // number of the message
    auto const i { put_string( r.cString.data() + 1, r.cString.size() - 1, t ) }; // with the closing zero
    r.cString[0] = char(i);
    COPYDATASTRUCT cData;
    cData.dwData = EU07_MESSAGEHEADER; // signature
    cData.cbData = (DWORD)(10 + i); // 8 + the counter and the closing zero
    cData.lpData = &r;
    Navigate( "TEU07SRK", WM_COPYDATA, (WPARAM)glfwGetWin32Window( Application.window() ), (LPARAM)&cData );
	CommLog( std::format( "{} {} {} sent", Now(), r.iComm, t ) );
#endif
}

void
WyslijWolny(std::string_view const t)
{ // still to be cleaned up
    WyslijString(t, 4); // the track is free
}

void
WyslijNamiary([[maybe_unused]] TDynamicObject const *Vehicle)
{ // sends the information on a vehicle - (float), the frame will get longer as needed
#ifdef _WIN32
    MessageFrame r;
    r.iSignature = EU07_MESSAGEHEADER;
    r.iComm = 7; // 7 - data of a vehicle
	int i = 32;
    r.iPar[0] = i; // number of the numeric values
    r.fPar[1] = Global.fTimeAngleDeg / 360.0; // present time (1.0 = a day)
    r.fPar[2] = Vehicle->physics->Loc().X; // position X
    r.fPar[3] = Vehicle->physics->Loc().Y; // position Y
    r.fPar[4] = Vehicle->physics->Loc().Z; // position Z
    r.fPar[5] = Vehicle->physics->V(); // speed X
    r.fPar[6] = Vehicle->physics->nrot() * std::numbers::pi *
                Vehicle->physics->WheelDiameter(); // rotational speed of the wheels
    r.fPar[7] = 0; // speed Z
    r.fPar[8] = Vehicle->physics->AccS(); // acceleration X
    r.fPar[9] = Vehicle->physics->AccN(); // acceleration Y
    r.fPar[10] = Vehicle->physics->AccVert(); // acceleration Z
    r.fPar[11] = Vehicle->physics->DistCounter(); // distance travelled in km
    r.fPar[12] = Vehicle->physics->brakePipe.Pressure(); // pressure in the brake pipe
    r.fPar[13] = Vehicle->physics->mainPipe.Pressure(); // pressure in the main reservoir pipe
    r.fPar[14] = Vehicle->physics->brakes.cylinderPressure; // pressure in the brake cylinder
    r.fPar[15] = Vehicle->physics->air.MainReservoirPressure(); // pressure in the main reservoir
    r.fPar[16] = Vehicle->physics->Itot; // total current
    r.iPar[17] = Vehicle->physics->MainCtrlPos(); // position of the main controller
    r.iPar[18] = Vehicle->physics->ScndCtrlPos(); // position of the shunt controller
    r.iPar[19] = Vehicle->physics->MainCtrlActualPos; // actual running position
    r.iPar[20] = Vehicle->physics->ScndCtrlActualPos; // actual shunting position
    r.iPar[21] = Vehicle->physics->ScndCtrlActualPos; // actual shunting position
    r.iPar[22] = Vehicle->physics->ResistorsFlag * 1
                + Vehicle->physics->converter.IsRunning() * 2
                + Vehicle->physics->air.compressor.IsRunning() * 4
                + Vehicle->physics->lineBreaker.IsClosed() * 8
#ifdef EU07_USEOLDDOORCODE
                + Vehicle->physics->DoorLeftOpened * 16
                + Vehicle->physics->DoorRightOpened * 32
#else
                + ( false == Vehicle->physics->Doors.instances[VehicleSide::left].is_closed ) * 16
                + ( false == Vehicle->physics->Doors.instances[VehicleSide::right].is_closed ) * 32
#endif
                + Vehicle->physics->FuseFlag * 64
                + Vehicle->physics->DepartureSignal() * 128;
    for (int p = 0; p < 4; p++)
    {
        if (p < Vehicle->iAnimType[ANIM_PANTS])
        {
            r.fPar[23 + p] = Vehicle->pants[p].fParamPants->PantWys; // state of the 4 pantographs
        }
        else
        {
            r.fPar[23 + p] = -2;
        }
    }
    for (int p = 0; p < 3; p++)
        r.fPar[27 + p] =
            Vehicle->physics->ShowCurrent(p + 1); // ammeters of the following groups
    r.iPar[30] = Vehicle->physics->WarningSignal(); // horn
    r.fPar[31] = Vehicle->physics->pantographCircuit.SupplyVoltage(); // high voltage
    i <<= 2; // number of bytes
    // the name at the end, to identify the vehicle somehow
    auto const j { put_string( r.cString.data() + i + 1, r.cString.size() - static_cast<std::size_t>( i ) - 1, Vehicle->asName ) }; // closed with a zero
    r.cString[i] = char(j);
    COPYDATASTRUCT cData;
    cData.dwData = EU07_MESSAGEHEADER; // signature
    cData.cbData = (DWORD)(10 + i + j); // 8 + the counter and the closing zero
    cData.lpData = &r;
    Navigate( "TEU07SRK", WM_COPYDATA, (WPARAM)glfwGetWin32Window( Application.window() ), (LPARAM)&cData );
	CommLog( Now() + " " + std::to_string(r.iComm) + " " + Vehicle->asName + " sent");
#endif
}

void
WyslijObsadzone()
{   // sends the information on the vehicles with a crew
#ifdef _WIN32
    LongMessageFrame r;
    r.iSignature = EU07_MESSAGEHEADER;
	r.iComm = 12;   // code 12
	for (int i=0; i<1984; ++i) r.cString[i] = 0;

    // TODO: clean this up, we shouldn't be relying on direct list access
    auto &vehiclelist = simulation::Vehicles.sequence();

	int i = 0;
    for( auto *vehicle : vehiclelist ) {
        if( vehicle->Mechanik ) {
            // the names in fields of 16 bytes, between the floats of the record
            put_field( r.cString.data() + 64 * i, 16, vehicle->asName );
            r.fPar[ 16 * i + 4 ] = vehicle->GetPosition().x;
            r.fPar[ 16 * i + 5 ] = vehicle->GetPosition().y;
            r.fPar[ 16 * i + 6 ] = vehicle->GetPosition().z;
            r.iPar[ 16 * i + 7 ] = static_cast<int>( vehicle->Mechanik->action() );
            // a vehicle gone from the simulation is off the tracks once the region of its last track is let go of (world.regions)
            auto *track { vehicle->GetTrack() };
            put_field( r.cString.data() + 64 * i + 32, 16, ( track != nullptr ? track->RemoteIsolatedName() : std::string {} ) );
            put_field( r.cString.data() + 64 * i + 48, 16, vehicle->Mechanik->TrainName() );
            i++;
            if( i > 30 ) break;
        }
    }
	while (i <= 30)
	{
		strcpy(r.cString.data() + 64 * i, "none");
		r.fPar[16 * i + 4] = 1;
		r.fPar[16 * i + 5] = 2;
		r.fPar[16 * i + 6] = 3;
		r.iPar[16 * i + 7] = 0;
		strcpy(r.cString.data() + 64 * i + 32, "none");
		strcpy(r.cString.data() + 64 * i + 48, "none");
		i++;
	}

	COPYDATASTRUCT cData;
    cData.dwData = EU07_MESSAGEHEADER;     // signature
	cData.cbData = 8 + 1984; // 8 + the text
	cData.lpData = &r;
    Navigate( "TEU07SRK", WM_COPYDATA, (WPARAM)glfwGetWin32Window( Application.window() ), (LPARAM)&cData );
	CommLog( Now() + " " + std::to_string(r.iComm) + " obsadzone" + " sent");
#endif
}

void
WyslijParam([[maybe_unused]] int nr, [[maybe_unused]] int fl)
{ // sends the parameters of the simulation in the frame (nr) with the flags (fl)
#ifdef _WIN32
    MessageFrame r;
    r.iSignature = EU07_MESSAGEHEADER;
    r.iComm = nr; // usually 5
    r.iPar[0] = fl; // flags which tell which of the following parameters matter
    int i = 0; // no data by default
    switch (nr)
    { // various sets of parameters can be sent this way
    case 5: // time and pause
        r.fPar[1] = Global.fTimeAngleDeg / 360.0; // present time (1.0 = a day)
        r.iPar[2] = Global.iPause; // state of the pause
        i = 8; // two parameters of 4 bytes each
        break;
    }
    COPYDATASTRUCT cData;
    cData.dwData = EU07_MESSAGEHEADER; // signature
    cData.cbData = 12 + i; // 12 + the size of the data
    cData.lpData = &r;
    Navigate( "TEU07SRK", WM_COPYDATA, (WPARAM)glfwGetWin32Window( Application.window() ), (LPARAM)&cData );
#endif
}

} // multiplayer

//---------------------------------------------------------------------------
