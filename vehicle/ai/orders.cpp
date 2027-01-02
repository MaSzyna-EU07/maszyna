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

// the orders of the driver and the commands it gets from the scenery

#include "stdafx.h"
#include "vehicle/Driver.h"
#include "editor/editorFormat.hpp"
#include "physics/vehicle.h"
#include "utilities/globalsimulation.h"
#include "utilities/translation.h"
#include "utilities/Logs.h"
#include "utilities/physicslog.h"
#include "vehicle/Train.h"
#include "vehicle/brakereleaser.h"
#include "vehicle/brakesetting.h"
#include "vehicle/brakingcurve.h"
#include "vehicle/consistwalk.h"
#include "vehicle/fieldshunting.h"
#include "vehicle/handover.h"
#include "vehicle/signalpassing.h"
#include "vehicle/timetableservice.h"
#include "world/mtable.h"
#include "world/stationnames.h"
#include "vehicle/DynObj.h"
#include "world/Event.h"
#include "world/MemCell.h"
#include "world/RoadOrder.h"
#include "simulation/simulation.h"
#include "simulation/blackboxrecorder.h"
#include "simulation/simulationtime.h"
#include "simulation/simulationtest.h"
#include "world/Track.h"
#include "world/station.h"
#include "world/worldgeometry.h"
#include "input/keyboardinput.h"
#include <algorithm>
#include <format>
#include <ranges>
#include "vehicle/ai/internal.h"


// zamiana kodu rozkazu na opis
std::string TController::Order2Str(DriverOrders Order) const {
    using enum DriverOrder;

    if( Order.HasAny(changeDirection)
     && Order != changeDirection ) {
        // może być nałożona na inną i wtedy ma priorytet
        return
            Order2Str( changeDirection )
            + " + "
            + Order2Str( Order.Without(changeDirection) );
    }
    switch( SingleOrder( Order ) ) {
        case waitForOrders:     return "Wait_for_orders";
        case prepareEngine:      return "Prepare_engine";
        case releaseEngine:      return "Release_engine";
        case changeDirection:    return "Change_direction";
        case connect:             return "Connect";
        case disconnect:          return "Disconnect";
        case shunt:               return "Shunt";
        case looseShunt:         return "Loose_shunt";
        case obeyTrain:          return "Obey_train";
        case bank:                return "Bank";
        case jumpToFirstOrder: return "Jump_to_first_order";
        default:                  return "Undefined";
    }
}

std::string TController::OrderCurrent() const
{ // pobranie aktualnego rozkazu celem wyświetlenia
    using enum DriverOrder;
    auto const order { OrderCurrentGet() };
    // generally prioritize direction change...
    if( order & changeDirection && false == drivingFlags.connect ) {
        // ...but not in the middle of coupling operation
		return STR("Change direction");
	}

    switch( SingleOrder( order.Without(changeDirection) ) ) {
        case waitForOrders: { return STR("Wait for orders"); }
        case prepareEngine: { return STR("Start the engine"); }
        case releaseEngine: { return STR("Shut down the engine"); }
        case changeDirection: { return STR("Change direction"); }
        case connect: { return STR("Couple to consist ahead"); }
        case disconnect: {
            if( iVehicleCount < 0 ) {
                // done with uncoupling, order should update shortly
				return STR("Wait for orders");
            }
            // try to provide some task details
            auto const count { iVehicleCount };
            auto const vehicles { count == 0 ?
                STR("the engine") :
                format( STR_P("the engine plus the next vehicle", "the engine plus %d next vehicles", count), count ) };
            return format( STR_C("Uncouple %s"), vehicles.c_str() );
        }
	    case shunt: { return STR("Shunt according to signals"); }
	    case looseShunt: { return STR("Loose shunt according to signals"); }
	    case obeyTrain: { return STR("Drive according to signals and timetable"); }
	    case bank: { return STR("Bank consist ahead"); }
        default: { return{}; }
    }
};

void TController::OrdersClear()
{ // czyszczenie tabeli rozkazów na starcie albo po dojściu do końca
    OrderPos = 0;
    OrderTop = 1; // szczyt stosu rozkazów
    std::ranges::fill(OrderList, DriverOrder::waitForOrders);
#if LOGORDERS
    OrdersDump("OrdersClear", false);
#endif
};

void TController::RecognizeCommand()
{ // odczytuje i wykonuje komendę przekazaną lokomotywie
    TCommand *c = &occupied->CommandIn;
    PutCommand(c->Text, c->Value1, c->Value2, c->Location, TStopReason::stopComm);
    c->Command = VehicleCommand::none;
    c->Argument.clear();
    c->Text = ""; // usunięcie obsłużonej komendy
}

void TController::PutCommand(std::string const &NewCommand, double NewValue1, double NewValue2, const TLocation &NewLocation, TStopReason reason)
{ // wysłanie komendy przez event PutValues, jak pojazd ma obsadę, to wysyła tutaj, a nie do pojazdu bezpośrednio
    // zamiana na współrzędne scenerii
    glm::dvec3 sl { -NewLocation.X, NewLocation.Z, NewLocation.Y };
    if (!PutCommand(NewCommand, NewValue1, NewValue2, &sl, reason))
        occupied->PutCommand(NewCommand, NewValue1, NewValue2, NewLocation);
}

// the first stop of a timetable just loaded, and the guard's departure signal of the train
void TController::startTimetable( std::string &newCommand ) {
    using enum VehicleSide;
    // HACK: clear the potentially set door state flag to ensure door get opened if applicable
    if( true == aiControlled ) {
        // simplified door closing procedure, to sync actual door state with the door state flag
        // NOTE: this may result in visually ugly quick switch between closing and opening the doors, but eh
        if( pVehicle->physics->Doors.close_control == control_t::driver
         || pVehicle->physics->Doors.close_control == control_t::mixed ) {
            pVehicle->physics->OperateDoors( right, false );
            pVehicle->physics->OperateDoors( left, false );
        }
        if( pVehicle->physics->Doors.permit_needed ) {
            pVehicle->physics->PermitDoors( right, false );
            pVehicle->physics->PermitDoors( left, false );
        }
    }
    drivingFlags.doorOpened = false;

    TrainParams.UpdateMTable( simulation::Time, TrainParams.NextStationName );
    TrainParams.StationIndexInc(); // przejście do następnej
    TrainParams.StationStart = TrainParams.StationIndex;
    asNextStop = TrainParams.NextStop();
    // the flags of the first station until the train stops there
    m_stopflags = TrainParams.stop_flags();
    m_lastannouncement = announcement_t::idle;
    drivingFlags.primary = true; // skoro dostał rozkład, to jest teraz głównym
    if( auto lookup =
        DataFileExists(
            { Global.asCurrentSceneryPath + newCommand, paths::sounds + newCommand },
            { ".ogg", ".flac", ".wav" } ); false == lookup.first.empty() ) {
        //  wczytanie dźwięku odjazdu podawanego bezpośrenido
        tsGuardSignal = sound_source( sound_placement::external, 75.f ).deserialize( lookup.first + lookup.second, sound_type::single );
        iGuardRadio = 0; // nie przez radio
    }
    else {
        newCommand += "radio";
        lookup =
            DataFileExists(
                { Global.asCurrentSceneryPath + newCommand, paths::sounds + newCommand },
                { ".ogg", ".flac", ".wav" } );
        if( false == lookup.first.empty() ) {
            //  wczytanie dźwięku odjazdu w wersji radiowej (słychać tylko w kabinie)
            tsGuardSignal = sound_source( sound_placement::internal, EU07_SOUND_HANDHELDRADIORANGE ).deserialize( lookup.first + lookup.second, sound_type::single );
            iGuardRadio = iRadioChannel;
        }
    }
    newCommand = TrainParams.Relation2; // relacja docelowa z rozkładu
}

// command Timetable: a new timetable for the train, also for one driven by the user
void TController::putCommandTimetable( std::string &newCommand, double const newValue1, double const newValue2, glm::dvec3 const *newLocation ) {
    newCommand.erase(0, 10); // zostanie nazwa pliku z rozkładem
#if LOGSTOPS
    WriteLog("New timetable for " + pVehicle->asName + ": " + newCommand); // informacja
#endif
    TrainParams = Mtable::TTrainParameters(newCommand); // rozkład jazdy
    clearTimetableState();
    if (newCommand != "none")
    {
        if (false == TrainParams.LoadTTfile(
                std::string(Global.asCurrentSceneryPath.c_str()), static_cast<int>(floor(newValue2 + 0.5)),
                newValue1)) // pierwszy parametr to przesunięcie rozkładu w czasie
        {
            if (ConversionError == -8)
                ErrorLog("Missed timetable: " + newCommand);
            WriteLog(std::format("Cannot load timetable file {}\r\nError {} in position {}", newCommand, ConversionError, TrainParams.StationCount));
            newCommand = ""; // puste, dla wymiennej tekstury
        }
        else
        { // inicjacja pierwszego przystanku i pobranie jego nazwy
            startTimetable( newCommand );
        }
        // jeszcze poustawiać tekstury na wyświetlaczach
        setDestinationSigns(newCommand);
    }
    if (newLocation) // jeśli podane współrzędne eventu/komórki ustawiającej rozkład (trainset
    // nie podaje)
    {
        auto v = *newLocation - pVehicle->GetPosition(); // wektor do punktu sterującego
        auto d = pVehicle->VectorFront(); // wektor wskazujący przód
        iDirectionOrder = world_geometry::plan_dot(v, d) * newValue1 > 0 ?
                              1 :
                              -1; // do przodu, gdy iloczyn skalarny i prędkość dodatnie
        if (aiControlled) // jeśli prowadzi komputer
            Activation(); // umieszczenie obsługi we właściwym członie, ustawienie nawrotnika w
        // przód
    }
    // jeśli wysyłane z Trainset, to wszystko jest już odpowiednio ustawione
    // if (!NewLocation) //jeśli wysyłane z Trainset
    // if (occupied->CabActive*occupied->V()*NewValue1<0) //jeśli zadana prędkość niezgodna z
    // aktualnym kierunkiem jazdy
    //  DirectionForward(false); //jedziemy do tyłu (nawrotnik do tyłu)
    // CheckVehicles(); //sprawdzenie składu, AI zapali światła
    TableClear(); // wyczyszczenie tabelki prędkości, bo na nowo trzeba określić kierunek i
    // sprawdzić przystanki
    OrdersInit(fabs(newValue1)); // ustalenie tabelki komend wg rozkładu oraz prędkości początkowej
    // if (NewValue1!=0.0) if (!AIControllFlag) DirectionForward(NewValue1>0.0); //ustawienie
    // nawrotnika użytkownikowi (propaguje się do członów)
    // if (NewValue1>0)
    // TrainNumber=floor(NewValue1); //i co potem ???
}

std::string TController::PutTimetableText( std::string_view const text, double const speed, int const shift ) {
    // read aside: a text which can't be read leaves the driver the timetable they have
    Mtable::TTrainParameters params { "" };
    if( auto const conversionError { params.LoadTTtext( text, shift ) }; conversionError != 0 ) {
        return std::format( "the timetable can't be read: error {} in position {}", conversionError, params.StationCount );
    }
    TrainParams = std::move( params );
    clearTimetableState();
    // the name the departure sound of the train is looked for by, as by the name of the file of the timetable; the
    // destination of the timetable after startTimetable()
    std::string destination { TrainParams.TrainName };
    startTimetable( destination );
    setDestinationSigns( destination );
    if( aiControlled ) {
        // the driver goes on the way they drive, or without a direction yet the way of the cab they sit in, and sits in the
        // cab of that direction: in a trainset placed with a speed they can still sit in the other one
        iDirectionOrder = iDirection != 0 ? iDirection : occupied->CabOccupied();
        if( iDirectionOrder != 0 ) {
            Activation();
        }
    }
    TableClear();
    OrdersInit( std::abs( speed ) );
    return {};
}

// the guard and the stops of the timetable being replaced
void TController::clearTimetableState() {
    tsGuardSignal = sound_source { sound_placement::internal, 2 * EU07_SOUND_CABCONTROLSCUTOFFRANGE }; // wywalenie kierownika
    drivingFlags.shuntPastStop = false; // the stops are those of the new timetable
    m_lastexchangestop.clear();
    m_stopflags = {};
}

// the destination of the timetable on the signs of the vehicles of the train
void TController::setDestinationSigns( std::string const &destination ) {
    TDynamicObject *p = pVehicles[VehicleEnd::front];
    while (p)
    {
        p->DestinationSet(destination, TrainParams.TrainName); // relacja docelowa
        p = p->Next(); // pojazd podłączony od tyłu (licząc od czoła)
    }
}

// command SetVelocity
void TController::putCommandSetVelocity( double const newValue1, double const newValue2, glm::dvec3 const *newLocation, TStopReason const reason ) {
    if (newLocation)
        vCommandLocation = *newLocation;
    if (newValue1 != 0.0 && OrderCurrentGet() != DriverOrder::obeyTrain)
    { // o ile jazda
        if( false == iEngineActive ) {
            // trzeba odpalić silnik najpierw, światła ustawi
            OrderNext( DriverOrder::prepareEngine );
        }
        OrderNext(DriverOrder::obeyTrain); // to uruchomić jazdę pociągową (od razu albo po odpaleniu silnika
        OrderCheck(); // jeśli jazda pociągowa teraz, to wykonać niezbędne operacje
    }
    if (newValue1 != 0.0) // jeśli jechać
        drivingFlags.stopHere = false; // podjeżanie do semaforów zezwolone
    else
        drivingFlags.stopHere = true; // stać do momentu podania komendy jazdy
    SetVelocity(newValue1, newValue2, reason); // bylo: nic nie rob bo SetVelocity zewnetrznie
    // jest wywolywane przez dynobj.cpp
}

// command ShuntVelocity
void TController::putCommandShuntVelocity( double const newValue1, double const newValue2, glm::dvec3 const *newLocation, TStopReason const reason ) {
    if (newLocation)
        vCommandLocation = *newLocation;
    if (false == iEngineActive)
        OrderNext(DriverOrder::prepareEngine); // trzeba odpalić silnik najpierw
    OrderNext(DriverOrder::shunt); // zamieniamy w aktualnej pozycji, albo dodajey za odpaleniem silnika
    if (newValue1 != 0.0)
    {
        iVehicleCount = -2; // wartość neutralna
        CheckVehicles(); // zabrać to do OrderCheck()
    }
    // dla prędkości ujemnej przestawić nawrotnik do tyłu? ale -1=brak ograniczenia !!!!
    drivingFlags.press = false; // bez dociskania
    SetVelocity(newValue1, newValue2, reason);
    if (newValue1 != 0.0)
        drivingFlags.stopHere = false; // podjeżanie do semaforów zezwolone
    else
        drivingFlags.stopHere = true; // ma stać w miejscu
    drivingFlags.shuntHold = ( newValue1 == 0.0 ); // a moving one is to stop, too
    if (fabs(newValue1) > 2.0) // o ile wartość jest sensowna (-1 nie jest konkretną wartością)
        fShuntVelocity = fabs(newValue1); // zapamiętanie obowiązującej prędkości dla manewrów
}

// command Wait_for_orders
void TController::putCommandWaitForOrders( double const newValue1 ) {
    if (newValue1 > 0.0 ? newValue1 > fStopTime : false)
        fStopTime = newValue1; // Ra: włączenie czekania bez zmiany komendy
    else
        OrderCurrentSet( DriverOrder::waitForOrders ); // czekanie na komendę (albo dać OrderPos=0)
}

// command Change_direction
void TController::putCommandChangeDirection( double const newValue1, glm::dvec3 const *newLocation ) {
    DriverOrders o = OrderCurrentGet(); // co robił przed zmianą kierunku
    drivingFlags.shuntHold = false; // it stops to turn round anyway, and goes on as it did before
    if (false == iEngineActive)
        OrderNext(DriverOrder::prepareEngine); // trzeba odpalić silnik najpierw
    if (newValue1 == 0.0)
        iDirectionOrder = -iDirection; // zmiana na przeciwny niż obecny
    else if (newLocation) // jeśli podane współrzędne eventu/komórki ustawiającej rozkład
    // (trainset nie podaje)
    {
        auto v = *newLocation - pVehicle->GetPosition(); // wektor do punktu sterującego
        auto d = pVehicle->VectorFront(); // wektor wskazujący przód
        iDirectionOrder = world_geometry::plan_dot(v, d) * newValue1 > 0 ?
                              1 :
                              -1; // do przodu, gdy iloczyn skalarny i prędkość dodatnie
    }
    if (

        iDirectionOrder != iDirection)
        OrderNext(DriverOrder::changeDirection); // zadanie komendy do wykonania
    if (o.HasAny(movingOrders)) // jeśli jazda manewrowa albo pociągowa
        OrderNext(o); // to samo robić po zmianie
    else if (!o) // jeśli wcześniej było czekanie
        OrderNext(DriverOrder::shunt); // to dalej jazda manewrowa
    if (occupied->Vel >= EU07_AI_MOVEMENT) // jeśli jedzie
        drivingFlags.startHorn = false; // to bez trąbienia po ruszeniu z zatrzymania
    // Change_direction wykona się samo i następnie przejdzie do kolejnej komendy
}

// commands Shunt and Loose_shunt with a coupling given: the orders to couple, and to uncouple afterwards
void TController::putCommandShuntCouple( std::string_view const newCommand, double const newValue1, double const newValue2 ) {
    using enum DriverOrder;
    iCoupler = CouplingSet::FromBits( static_cast<int>( std::floor( std::abs( newValue2 ) ) ) ); // jakim sprzęgiem
    OrderNext(connect); // najpierw połącz pojazdy
    if (newValue1 >= 0.0) // jeśli ilość wagonów inna niż wszystkie
    { // to po podpięciu należy się odczepić
        iDirectionOrder = -iDirection; // zmiana na ciągnięcie
        OrderPush(changeDirection); // najpierw zmień kierunek, bo odczepiamy z tyłu
        OrderPush(disconnect); // a odczep już po zmianie kierunku
        if( newValue2 > 0.0
         && newCommand == "Loose_shunt" ) {
            // after decoupling continue pushing in the original direction
            // NOTE: for backward compatibility this option isn't supported for basic shunting mode
            iDirectionOrder = iDirection; // back to pushing
            OrderPush( changeDirection );
        }
    }
    else if (newValue2 < 0.0) // jeśli wszystkie, a sprzęg ujemny, to tylko zmiana kierunku po podczepieniu
    { // np. Shunt -1 -3
        iDirectionOrder = -iDirection; // jak się podczepi, to jazda w przeciwną stronę
        OrderNext(changeDirection);
    }
    WaitingTime = 0.0; // nie ma co dalej czekać, można zatrąbić i jechać, chyba że już jedzie
}

// commands Shunt and Loose_shunt with no coupling and a number of vehicles given: the orders to uncouple
void TController::putCommandShuntUncouple() {
    using enum VehicleEnd;
    // jeśli ilość wagonów inna niż wszystkie będzie odczepianie,
    // ale jeśli wagony są z przodu, to trzeba najpierw zmienić kierunek
    if( occupied->Couplers[occupied->DirAbsolute > 0 ? rear : front].Connected == nullptr // z tyłu nic
     && occupied->Couplers[occupied->DirAbsolute > 0 ? front : rear].Connected != nullptr ) { // a z przodu skład
        iDirectionOrder = -iDirection; // zmiana na ciągnięcie
        OrderNext( DriverOrder::changeDirection ); // najpierw zmień kierunek (zastąpi Disconnect)
        OrderPush( DriverOrder::disconnect ); // a odczep już po zmianie kierunku
    }
    else if( occupied->Couplers[ occupied->DirAbsolute > 0 ? rear : front ].Connected != nullptr ) { // z tyłu coś
        OrderNext( DriverOrder::disconnect ); // jak ciągnie, to tylko odczep (NewValue1) wagonów
    }
    else {
        // both couplers empty
        // NOTE: this condition implements legacy behavior (mis)used by some scenarios to keep vehicle idling without moving
        SetVelocity( 0, 0, TStopReason::stopJoin );
        drivingFlags.stopHere = true; // nie podjeżdżać do semafora, jeśli droga nie jest wolna
    }
    WaitingTime = 0.0; // nie ma co dalej czekać, można zatrąbić i jechać, chyba że już jedzie
}

// commands Shunt and Loose_shunt
void TController::putCommandShunt( std::string_view const newCommand, double const newValue1, double const newValue2 ) {
    using enum DriverOrder;

    // the W4 of the next stop would turn the shunting driver into one of a train, at every scan of the table while they stand there.
    // it doesn't count for a train told to shunt where it stands at it, nor for an engine told to leave its vehicles, wherever that is:
    // it isn't the train of the timetable without them. a train on its way to its first station by shunting still becomes one there.
    // a driver not driving yet (preparing the engine) doesn't look at the W4, so the table tells whether they stand at it
    auto const isdriving { OrderCurrentGet().HasAny( shunt | looseShunt | obeyTrain | bank ) };
    auto const isatstop { occupied->Vel < EU07_AI_MOVEMENT && ( isdriving ? IsAtPassengerStop : TableStandsAtStopPoint() ) };
    if( auto const leavesvehicles { newValue1 >= 0.0 && newValue2 == 0.0 && pVehicles[ VehicleEnd::front ] != pVehicles[ VehicleEnd::rear ] };
        ( isatstop || leavesvehicles ) && TrainParams.StationIndex < TrainParams.StationCount ) {
        drivingFlags.shuntPastStop = true;
    }
    drivingFlags.shuntHold = false;
    drivingFlags.stopHere = false; // podjeżanie do semaforów zezwolone
    if( false == iEngineActive ) {
        OrderNext( prepareEngine ); // trzeba odpalić silnik najpierw
    }
    if (newValue2 != 0) // jeśli podany jest sprzęg
    {
        putCommandShuntCouple( newCommand, newValue1, newValue2 );
    }
    else { // if (NewValue2==0.0) //zerowy sprzęg
        if( newValue1 >= 0.0 ) {
            putCommandShuntUncouple();
        }
    }
    if (newValue1 == -1.0) {
        drivingFlags.stopHere = false; // ma jechać
        WaitingTime = 0.0; // nie ma co dalej czekać, można zatrąbić i jechać
    }
    if( newValue1 < -1.5 ) { // jeśli -2/-3, czyli czekanie z ruszeniem na sygnał
        drivingFlags.stopHere = true; // nie podjeżdżać do semafora, jeśli droga nie jest wolna
    }
    // (nie dotyczy Connect)
    if( newValue1 < -2.5 ) { // jeśli -3 to potem jazda pociągowa
        OrderNext( newCommand == "Shunt" ? obeyTrain : bank );
    }
    else { // otherwise continue shunting
        OrderNext( newCommand == "Shunt" ? shunt : looseShunt );
    }
    CheckVehicles(); // sprawdzić światła
    iVehicleCount = static_cast<int>( std::floor( newValue1 ) );
}

// command Jump_to_order
void TController::putCommandJumpToOrder( double const newValue1 ) {
    if( newValue1 == -1.0 ) {
        JumpToNextOrder();
    }
    else if (newValue1 >= 0 && newValue1 < maxorders)
    {
        OrderPos = static_cast<int>(floor(newValue1));
        if( !OrderPos ) {
            // zgodność wstecz: dopiero pierwsza uruchamia
            OrderPos = 1;
        }
#if LOGORDERS
        OrdersDump("Jump_to_order");
#endif
    }
}

// command Warning_signal
void TController::putCommandWarningSignal( double const newValue1, double const newValue2, glm::dvec3 const *newLocation ) {
    if( newValue1 > 0 && newValue2 > 0 ) {
        fWarningDuration = newValue1; // czas trąbienia
        cue_action( driver_hint::hornon, static_cast<float>( newValue2 ) ); // horn combination flag
        simulation::Blackbox.horn_requested(
            pVehicles[ VehicleEnd::front ], newValue1, newValue2, newLocation != nullptr ? *newLocation : pVehicles[ VehicleEnd::front ]->GetPosition() );
    }
}

// command Radio_channel
void TController::putCommandRadioChannel( double const newValue1 ) {
    // wybór kanału radiowego (którego powinien używać AI, ręczny maszynista musi go ustawić sam)
    if (newValue1 >= 0) {
        // wartości ujemne są zarezerwowane, -1 = nie zmieniać kanału
        if( aiControlled ) {
            iRadioChannel = static_cast<int>(newValue1);
        }
        if( iGuardRadio ) {
            // kierownikowi też zmienić
            iGuardRadio = static_cast<int>(newValue1);
        }
    }
    // NewValue2 może zawierać dodatkowo oczekiwany kod odpowiedzi, np. dla W29 "nawiązać
    // łączność radiową z dyżurnym ruchu odcinkowym"
}

// command SetSignal
void TController::putCommandSetSignal( double const newValue1, double const newValue2 ) {
    auto const signal{std::lrint(newValue1)};

    drivingFlags.signalPc6 = false;
    drivingFlags.signalA1 = false;

    if (newValue2 > 0.5)
    {
        // another number set the bit of a driving flag of that number before
        drivingFlags.signalPc6 = signal == Signal_Pc6;
        drivingFlags.signalA1 = signal == Signal_A1;
    }
    else
        CheckVehicles(); // restore light state
}

// the commands which PutCommand() doesn't take itself. returns false for one it doesn't know
bool TController::putOrderCommand( std::string_view const newCommand, double const newValue1, double const newValue2, glm::dvec3 const *newLocation ) {
    if (newCommand == "Obey_train") {
        if( false == iEngineActive ) {
            OrderNext( DriverOrder::prepareEngine ); // trzeba odpalić silnik najpierw
        }
        OrderNext( DriverOrder::obeyTrain );
        OrderCheck(); // jeśli jazda pociągowa teraz, to wykonać niezbędne operacje

        return true;
    }

    if (newCommand == "Bank") {
        if( false == iEngineActive ) {
            OrderNext( DriverOrder::prepareEngine ); // trzeba odpalić silnik najpierw
        }
        OrderNext( DriverOrder::bank );
        OrderCheck(); // jeśli jazda pociągowa teraz, to wykonać niezbędne operacje
        CheckVehicles(); // in a train another driver leads the engine is prepared as a bank engine already

        return true;
    }

    if( newCommand == "Shunt" || newCommand == "Loose_shunt" )
    { // NewValue1 - ilość wagonów (-1=wszystkie); NewValue2: 0=odczep, 1..63=dołącz, -1=bez zmian
        //-3,-y - podłączyć do całego stojącego składu (sprzęgiem y>=1), zmienić kierunek i czekać w trybie pociągowym
        //-2,-y - podłączyć do całego stojącego składu (sprzęgiem y>=1), zmienić kierunek i czekać
        //-2, y - podłączyć do całego stojącego składu (sprzęgiem y>=1) i czekać
        //-1,-y - podłączyć do całego stojącego składu (sprzęgiem y>=1) i jechać w powrotną stronę
        //-1, y - podłączyć do całego stojącego składu (sprzęgiem y>=1) i jechać dalej
        //-1, 0 - tryb manewrowy bez zmian (odczepianie z pozostawieniem wagonów nie ma sensu)
        // 0, 0 - odczepienie lokomotywy
        // x,-y - podłączyć się do składu (sprzęgiem y>=1), a następnie odczepić i zabrać (x) wagonów
        // 1, 0 - odczepienie lokomotywy z jednym wagonem
        putCommandShunt( newCommand, newValue1, newValue2 );

        return true;
    }

    if( newCommand == "Jump_to_first_order" ) {
        JumpToFirstOrder();
        return true;
    }

    if (newCommand == "Jump_to_order")
    {
        putCommandJumpToOrder( newValue1 );
        return true;
    }

    if (newCommand == "Warning_signal")
    {
        putCommandWarningSignal( newValue1, newValue2, newLocation );
        return true;
    }

    if (newCommand == "Radio_channel") {
        putCommandRadioChannel( newValue1 );
        return true;
    }

    if( newCommand == "SetLights" ) {
        // set consist lights pattern hints
        m_lighthints[ VehicleEnd::front ] = static_cast<int>( newValue1 );
        m_lighthints[ VehicleEnd::rear ] = static_cast<int>( newValue2 );
        if( true == OrderCurrentGet().HasAll(DriverOrder::obeyTrain) ) {
            // light hints only apply in the obey_train mode
            CheckVehicles();
        }
        return true;
    }

    return false; // nierozpoznana - wysłać bezpośrednio do pojazdu
}

bool TController::PutCommand( std::string NewCommand, double NewValue1, double NewValue2, glm::dvec3 const *NewLocation, TStopReason reason )
{ // analiza komendy
    if (NewCommand == "CabSignal")
    { // SHP wyzwalane jest przez człon z obsadą, ale obsługiwane przez silnikowy
        // nie jest to najlepiej zrobione, ale bez symulacji obwodów lepiej nie będzie
        // Ra 2014-04: jednak przeniosłem do rozrządczego
        occupied->PutCommand(NewCommand, NewValue1, NewValue2, occupied->Loc());
        occupied->RunInternalCommand(); // rozpoznaj komende bo lokomotywa jej nie rozpoznaje
        return true; // załatwione
    }

    if (NewCommand == "Overhead")
    { // informacja o stanie sieci trakcyjnej
        fOverhead1 = NewValue1; // informacja o napięciu w sieci trakcyjnej (0=brak drutu, zatrzymaj!)
        fOverhead2 = NewValue2; // informacja o sposobie jazdy (-1=normalnie, 0=bez prądu, >0=z
        // opuszczonym i ograniczeniem prędkości)
        return true; // załatwione
    }

    if (NewCommand == "Emergency_brake") // wymuszenie zatrzymania, niezależnie kto prowadzi
    { // Ra: no nadal nie jest zbyt pięknie
//        SetVelocity(0, 0, reason);
        occupied->PutCommand("Emergency_brake", 1.0, 1.0, occupied->Loc());
        return true; // załatwione
    }

    if (NewCommand.compare(0, 10, "Timetable:") == 0)
    { // przypisanie nowego rozkładu jazdy, również prowadzonemu przez użytkownika
        putCommandTimetable( NewCommand, NewValue1, NewValue2, NewLocation );
        return true; // załatwione
    }

    if (NewCommand == "SetVelocity")
    {
        putCommandSetVelocity( NewValue1, NewValue2, NewLocation, reason );
        return true;
    }

    if( NewCommand == "PointVelocity" ) {
        // read by the speed table scan only; when the cell's event runs, there is nothing to do
        return true;
    }

    if (NewCommand == "SetProximityVelocity")
    {
        return true;
    }

    if (NewCommand == "ShuntVelocity")
    { // uruchomienie jazdy manewrowej bądź zmiana prędkości
        putCommandShuntVelocity( NewValue1, NewValue2, NewLocation, reason );

        return true;
    }

    if (NewCommand == "Wait_for_orders")
    { // oczekiwanie; NewValue1 - czas oczekiwania, -1 = na inną komendę
        putCommandWaitForOrders( NewValue1 );

        return true;
    }

    if (NewCommand == "Prepare_engine")
    { // włączenie albo wyłączenie silnika (w szerokim sensie)
        OrdersClear(); // czyszczenie tabelki rozkazów, aby nic dalej nie robił
        if (NewValue1 == 0.0)
            OrderNext(DriverOrder::releaseEngine); // wyłączyć silnik (przygotować pojazd do jazdy)
        else if (NewValue1 > 0.0)
            OrderNext(DriverOrder::prepareEngine); // odpalić silnik (wyłączyć wszystko, co się da)
        // po załączeniu przejdzie do kolejnej komendy, po wyłączeniu na Wait_for_orders
        return true;
    }

    if (NewCommand == "Change_direction")
    {
        putCommandChangeDirection( NewValue1, NewLocation );
        return true;
    }

    if (NewCommand == "SetSignal")
    { // the driver's own: not handed on to the vehicle, which doesn't know it
        putCommandSetSignal( NewValue1, NewValue2 );
        return true;
    }

    return putOrderCommand( NewCommand, NewValue1, NewValue2, NewLocation );
};

void TController::JumpToNextOrder( bool const Ignoremergedchangedirection )
{ // wykonanie kolejnej komendy z tablicy rozkazów
    using enum DriverOrder;
    if (auto const currentorder { OrderCurrentGet() }; currentorder != waitForOrders)
    {
        if( currentorder.HasAny(changeDirection) // jeśli zmiana kierunku
		    && currentorder != changeDirection && false == Ignoremergedchangedirection ) { // ale nałożona na coś

			// usunięcie zmiany kierunku z innej komendy
			OrderCurrentSet( currentorder.Without(changeDirection) );
			OrderCheck();
			return;
		}
        if (OrderPos < maxorders - 1)
            ++OrderPos;
        else
            OrderPos = 0;
    }
    OrderCheck();
#if LOGORDERS
    OrdersDump("JumpToNextOrder"); // normalnie nie ma po co tego wypisywać
#endif
};

void TController::JumpToFirstOrder()
{ // taki relikt
    OrderPos = 1;
    if (OrderTop == 0)
        OrderTop = 1;
    OrderCheck();
#if LOGORDERS
    OrdersDump("JumpToFirstOrder"); // normalnie nie ma po co tego wypisywać
#endif
};

void TController::OrderCheck()
{ // reakcja na zmianę rozkazu
    using enum DriverOrder;

    if( OrderCurrentGet() != obeyTrain ) {
        // reset light hints
        m_lighthints[ VehicleEnd::rear ] = -1;
        m_lighthints[ VehicleEnd::front ] = -1;
    }
    if( OrderCurrentGet() & ( shunt | looseShunt | connect | obeyTrain | bank ) ) {
        CheckVehicles(); // sprawdzić światła
    }
    if( OrderCurrentGet() & ( shunt | looseShunt | connect ) ) {
        // HACK: ensure consist doors will be closed on departure
        drivingFlags.doorOpened = true;
    }
    auto const currentorder { OrderCurrentGet() };
    if (currentorder & changeDirection) // może być nałożona na inną i wtedy ma priorytet
        iDirectionOrder = -iDirection; // trzeba zmienić jawnie, bo się nie domyśli
    else if (currentorder == obeyTrain)
        drivingFlags.stopPoint = true; // W4 są widziane
    else if (currentorder == disconnect)
        iVehicleCount = iVehicleCount < 0 ? 0 : iVehicleCount; // odczepianie lokomotywy
    else if (currentorder == connect)
        drivingFlags.stopPoint = false; // podczas jazdy na połączenie nie zwracać uwagi na W4
    else if (currentorder == waitForOrders)
        OrdersClear(); // czyszczenie rozkazów i przeskok do zerowej pozycji
}

void TController::OrderNext(DriverOrders NewOrder)
{ // ustawienie rozkazu do wykonania jako następny
    if (OrderCurrentGet() == NewOrder)
        return; // jeśli robi to, co trzeba, to koniec
    if (!OrderPos)
        OrderPos = 1; // na pozycji zerowej pozostaje czekanie
    OrderTop = OrderPos; // ale może jest czymś zajęty na razie
    if (NewOrder.HasAny(movingOrders)) // jeśli ma jechać
    { // ale może być zajęty chwilowymi operacjami
        while (OrderTop >= 0 && OrderTop < maxorders - 1
            && OrderList[OrderTop] != DriverOrder::waitForOrders && false == OrderList[OrderTop].HasAny(movingOrders)) // jeśli coś robi
            ++OrderTop; // pomijamy wszystkie tymczasowe prace
    }
    else
    { // jeśli ma ustawioną jazdę, to wyłączamy na rzecz operacji
        while (OrderTop >= 0 && OrderTop < maxorders - 1
            && OrderList[OrderTop] != DriverOrder::waitForOrders && false == OrderList[OrderTop].HasAny(movingOrders) && OrderList[OrderTop] != NewOrder) // jeśli coś robi
            ++OrderTop; // pomijamy wszystkie tymczasowe prace
    }
    if (OrderTop < 0 || OrderTop >= maxorders)
    {
        ErrorLog("Commands overflow: order \"" + Order2Str(NewOrder) + "\" dropped");
        return;
    }
    OrderList[OrderTop++] = NewOrder; // dodanie rozkazu jako następnego
#if LOGORDERS
    OrdersDump( "OrderNext" ); // normalnie nie ma po co tego wypisywać
#endif
}

void TController::OrderPush(DriverOrders NewOrder)
{ // zapisanie na stosie kolejnego rozkazu do wykonania
    if (OrderPos == OrderTop && false == OrderCurrentGet().HasAny(movingOrders)) // jeśli miałby być zapis na aktalnej pozycji
	                                                         // ale nie jedzie
		++OrderTop;
	// niektóre operacje muszą zostać najpierw dokończone => zapis na kolejnej
    if (OrderTop < 0 || OrderTop >= maxorders)
    {
        ErrorLog("Commands overflow: order \"" + Order2Str(NewOrder) + "\" dropped");
        return;
    }
    if (OrderList[OrderTop] != NewOrder) // jeśli jest to samo, to nie dodajemy
        OrderList[OrderTop++] = NewOrder; // dodanie rozkazu na stos
#if LOGORDERS
    OrdersDump( "OrderPush: [" + Order2Str( NewOrder ) + "]" ); // normalnie nie ma po co tego wypisywać
#endif
}

void TController::OrdersDump( std::string const &Neworder, bool const Verbose ) const
{ // wypisanie kolejnych rozkazów do logu
    WriteLog( "New order for [" + pVehicle->asName + "]: " + Neworder );
    if( false == Verbose ) { return; }
    for (int b = 0; b < maxorders; ++b)
    {
        WriteLog( std::format( "{}{}: {}", OrderPos == b ? ">" : " ", b, Order2Str(OrderList[b]) ) );
        if (b && OrderList[b] == DriverOrder::waitForOrders) // z wyjątkiem pierwszej pozycji
		                                          // jeśli końcowa komenda
			break;
		// dalej nie trzeba
    }
};

// the order a train with a timetable starts with
void TController::ordersInitTimetableStart( double const velocity ) {
    using enum DriverOrder;
    if (velocity > 0.0 && velocity < 0.02)
        OrderPush(shunt); // dla prędkości 0.01 włączamy jazdę manewrową
    else if (TrainParams.DirectionChange() //  jeśli obrót na pierwszym przystanku
             && drivingFlags.pushPull // SZT również! SN61 zależnie od wagonów...
             && TrainParams.TimeTable[1].StationName == TrainParams.Relation1)
        OrderPush(shunt); // a teraz start będzie w manewrowym, a tryb pociągowy włączy W4
    else
        // jeśli start z pierwszej stacji i jednocześnie jest na niej zmiana kierunku, to EZT ma mieć Shunt
        OrderPush(obeyTrain); // dla starych scenerii start w trybie pociagowym
}

// the orders for the stations of the timetable where the train changes its direction
void TController::ordersInitTimetableStops() {
    using enum DriverOrder;
    Mtable::TMTableLine const *t;
    for (int i = 0; i <= TrainParams.StationCount; ++i)
    {
        t = TrainParams.TimeTable.data() + i;
        if (DebugModeFlag) {
            // normalnie nie ma po co tego wypisywa?
            WriteLog( std::format( "{} {}:{:f}, {}:{:f} {}", t->StationName, t->Ah, t->Am, t->Dh, t->Dm, t->StationWare ) );
        }
        if ( contains( t->StationWare, '@' ) )
        { // zmiana kierunku i dalsza jazda wg rozk?adu
            if (drivingFlags.pushPull) // SZT również! SN61 zależnie od wagonów...
            { // jeśli skład zespolony, wystarczy zmienić kierunek jazdy
                OrderPush(changeDirection); // zmiana kierunku
            }
            else
            { // dla zwykłego składu wagonowego odczepiamy lokomotywę
                OrderPush(disconnect); // odczepienie lokomotywy
                OrderPush(shunt); // a dalej manewry
            }
            if (i < TrainParams.StationCount) // jak nie ostatnia stacja
                OrderPush(obeyTrain); // to dalej wg rozkładu
        }
    }
}

void TController::OrdersInit(double fVel)
{ // wypełnianie tabelki rozkazów na podstawie rozkładu
    // ustawienie kolejności komend, niezależnie kto prowadzi
    OrdersClear(); // usunięcie poprzedniej tabeli
    OrderPush(DriverOrder::prepareEngine); // najpierw odpalenie silnika
    if (TrainParams.StationCount == 0)
    { // brak rozkładu to jazda manewrowa
//        if (fVel > 0.05) // typowo 0.1 oznacza gotowość do jazdy, 0.01 tylko załączenie silnika
            OrderPush(DriverOrder::shunt); // jeśli nie ma rozkładu, to manewruje
    }
    else
    { // jeśli z rozkładem, to jedzie na szlak
        ordersInitTimetableStart( fVel );
        if (DebugModeFlag) // normalnie nie ma po co tego wypisywać
            WriteLog("/* Timetable: " + TrainParams.ShowRelation());
        ordersInitTimetableStops();
        if( DebugModeFlag ) {
            // normalnie nie ma po co tego wypisywać
            WriteLog( "*/" );
        }
        OrderPush(DriverOrder::shunt); // po wykonaniu rozkładu przełączy się na manewry
    }
    // McZapkie-100302 - to ma byc wyzwalane ze scenerii
    if( fVel == 0.0 ) {
        // jeśli nie ma prędkości początkowej, to śpi
        SetVelocity( 0, 0, TStopReason::stopSleep );
    }
    else {
        // jeśli podana niezerowa prędkość
        if( fVel >= 1.0
         || fVel < 0.02 ) {
            // jeśli ma jechać - dla 0.01 ma podjechać manewrowo po podaniu sygnału
            // to do następnego W4 ma podjechać blisko
            drivingFlags.stopHere = false;
            drivingFlags.stopCloser = true;
        }
        else {
            // czekać na sygnał
            drivingFlags.stopHere = true;
        }
        JumpToFirstOrder();
        if (fVel >= 1.0) // jeśli ma jechać
            SetVelocity(fVel, -1); // ma ustawić żądaną prędkość
        else
            SetVelocity(0, 0, TStopReason::stopSleep); // prędkość w przedziale (0;1) oznacza, że ma stać
    }
#if LOGORDERS
    OrdersDump( "OrdersInit", DebugModeFlag ); // wypisanie kontrolne tabelki rozkazów
#endif
    // McZapkie! - zeby w ogole AI ruszyl to musi wykonac powyzsze rozkazy
    // Ale mozna by je zapodac ze scenerii
};

//----------------------------------------------------------------------------------------------------------------------
// McZapkie: skanowanie semaforów
// Ra: stare funkcje skanujące, używane podczas manewrów do szukania sygnalizatora z tyłu
//- nie reagują na PutValues, bo nie ma takiej potrzeby
//- rozpoznają tylko zerową prędkość (jako koniec toru i brak podstaw do dalszego skanowania)
//----------------------------------------------------------------------------------------------------------------------

// whether a vehicle on the track is of another consist and stands on the scanned part of the track
bool TController::isOtherConsistInTheWay( TDynamicObject const *dynamic, TTrack const *track, double const distance ) const {
    if( dynamic->ctOwner != this ) {
        // jeśli jest jakiś cudzy to tor jest zajęty i skanowanie nie obowiązuje
        if( distance == 0 ) {
            return true;
        }
        else {
            // based on provided position of scanning vehicle and scan direction, filter out vehicles on irrelevant end
            auto const scandirection { distance > 0 ? 1 : -1 }; // positive value means scan towards point2 end of the track
            auto const obstaclelocation { scandirection > 0 ? track->Length() - dynamic->RaTranslationGet() : dynamic->RaTranslationGet() };
            // if detected vehicle is closer to the end of the track in scanned direction than we are, it means it's blocking our way
            if( obstaclelocation < std::abs( distance ) ) {
                return true;
            }
        }
    }
    return false;
}

bool TController::IsOccupiedByAnotherConsist( TTrack const *Track, double const Distance ) const
{ // najpierw sprawdzamy, czy na danym torze są pojazdy z innego składu
    if( false == Track->Dynamics.empty() ) {
        for( auto dynamic : Track->Dynamics ) {
            if( isOtherConsistInTheWay( dynamic, Track, Distance ) ) { return true; }
        }
    }
    return false; // wolny
};

void
TController::UpdateChangeDirection() {
    using enum DriverOrder;
    if( false == OrderCurrentGet().HasAll(changeDirection) ) { return; }

    if( true == aiControlled && occupied->Vel < EU07_AI_NOMOVEMENT ) {
        // sprobuj zmienic kierunek (może być zmieszane z jeszcze jakąś komendą)
		// jeśli się zatrzymał, to zmieniamy kierunek jazdy, a nawet kabinę/człon
		Activation(); // ustawienie zadanego wcześniej kierunku i ewentualne przemieszczenie AI
		// Change_direction (tylko dla AI)
    }
    else if( iEngineActive
     && occupied->Vel < EU07_AI_NOMOVEMENT
     && iDirection != iDirectionOrder ) {
        // the human driver changes the direction, or the cab, by themselves. with the engine off the hints of its start come first
        cue_action( driver_hint::mastercontrollersetreverserunlock );
        cue_action( driver_hint::directionother );
    }
    // shared part of the routine, implement if direction matches what was requested
    if( occupied->Vel < EU07_AI_NOMOVEMENT
     && iDirection == iDirectionOrder ) {
        // NOTE: we can't be sure there's a visible signal within scan range after direction change
        // which would normally overwrite the old limit, so we reset signal value manually here
        VelSignal = -1;
        VelSignalNext = -1;
        // the same with the vehicle ahead: until the next scan it is the one now left behind, and with it for an obstacle
        // the driver would take the new way for closed, too, and turn back at once (check_route_behind())
        Obstacle = neighbour_data();
        PrepareEngine();
        JumpToNextOrder(); // następnie robimy, co jest do zrobienia (Shunt albo Obey_train)
        if( OrderCurrentGet() & (shunt | looseShunt | connect) && false == drivingFlags.stopHere ) {
            // jeśli dalej mamy manewry
			// o ile nie ma stać w miejscu,
			// jechać od razu w przeciwną stronę i nie trąbić z tego tytułu:
			drivingFlags.startHorn = false;
			SetVelocity(fShuntVelocity, fShuntVelocity);
		}
    }
}

void
TController::UpdateLooseShunt() {
    using enum VehicleEnd;
    // when loose shunting try to detect situations where engaged brakes in a consist to be pushed prevent movement
    // the ai releases them, the human driver is told to
    isPushedConsistBraked = false;
    if( Obstacle.distance < 1.0
     && AccDesired > 0.1
     && occupied->Vel < 1.0 ) {

        auto *vehicle { Obstacle.vehicle };
        auto const direction { ( vehicle->Prev() != nullptr ? front : rear ) };
        while( vehicle != nullptr ) {
            if( auto const braked { vehicle->physics->brakes.cylinderPressure > 0.2 }; braked && aiControlled ) {
                vehicle->physics->BrakeLevelSet( 0 ); // hamulec na zero, aby nie hamował
                vehicle->physics->BrakeReleaser( 1 ); // wyluzuj pojazd, aby dało się dopychać
            }
            else if( braked ) {
                isPushedConsistBraked = true;
            }
            // NOTE: we trust the consist to be arranged in a valid chain
            // TBD, GE#665: traversal direction validation?
            vehicle = direction == front ? vehicle->Prev() : vehicle->Next();
        }
    }
    if( isPushedConsistBraked ) {
        cue_action( driver_hint::pushedconsistrelease );
    }
}

void
TController::UpdateObeyTrain() {

    UpdateNextStop();

    if( drivingFlags.guardSignal
     && VelDesired > 0.0 ) {
        // komunikat od kierownika tu, bo musi być wolna droga i odczekany czas stania
        drivingFlags.guardSignal = false; // tylko raz nadać
		drivingFlags.guardOpenDoor = false; // nie trzeba już otwierać drzwi
        if( false == tsGuardSignal.empty() ) {
            tsGuardSignal.stop();
            // w zasadzie to powinien mieć flagę, czy jest dźwiękiem radiowym, czy bezpośrednim
            // albo trzeba zrobić dwa dźwięki, jeden bezpośredni, słyszalny w
            // pobliżu, a drugi radiowy, słyszalny w innych lokomotywach
            // na razie zakładam, że to nie jest dźwięk radiowy, bo trzeba by zrobić
            // obsługę kanałów radiowych itd.
            if( iGuardRadio == 0 ) {
                // jeśli nie przez radio
                tsGuardSignal.owner( pVehicle );
                // place virtual conductor some distance away
                tsGuardSignal.offset( { pVehicle->physics->Dim.W * -0.75f, 1.7f, std::min( -20.0, -0.2 * fLength ) } );
                tsGuardSignal.play( sound_flags::exclusive );
                // NOTE: we can't rely on is_playing() check as sound playback is based on distance from local camera
                fActionTime = -5.0; // niech trochę potrzyma
            }
            else {
                // radio message
                tsGuardSignal.owner( pVehicle );
                simulation::radio_message( &tsGuardSignal, iGuardRadio );
                // NOTE: we can't rely on is_playing() check as sound playback is based on distance from local camera
                fActionTime = -5.0; // niech trochę potrzyma
            }
        }
    }
}

// tries to couple the vehicle with its neighbour; where their couplers differ asks for the coupler adapter first
void TController::updateConnectAttach( physics::Vehicle *vehicleParameters, int const couplingEnd, neighbour_data const &neighbour ) {
    if( neighbour.vehicle != nullptr && neighbour.distance < 10 ) {
        // check whether we need to attach coupler adapter
        auto coupleriscompatible{true};
        if (auto const &coupler{vehicleParameters->Couplers[couplingEnd]}; coupler.type() != TCouplerType::Automatic)
        {
            auto const &othercoupler = neighbour.vehicle->physics->Couplers[neighbour.vehicle_end != 2 ? neighbour.vehicle_end : coupler.ConnectedNr];
            if (othercoupler.type() == TCouplerType::Automatic)
            {
                coupleriscompatible = false;
                cue_action(driver_hint::couplingadapterattach, static_cast<float>(couplingEnd));
            }
        }
        // próba podczepienia
        if ((aiControlled || Global.AITrainman) && coupleriscompatible && neighbour.distance < 2)
        {
            vehicleParameters->Attach(couplingEnd, neighbour.vehicle_end, neighbour.vehicle->physics, iCoupler);
        }
    }
}

void
TController::UpdateConnect() {
    using enum VehicleEnd;
    // podłączanie do składu
    if (drivingFlags.connect) {
        // sprzęgi sprawdzamy w pierwszej kolejności, bo jak połączony, to koniec
        auto *vehicle { iCouplingVehicle.value().first };
        auto const couplingend { iCouplingVehicle.value().second };
        auto *vehicleparameters { vehicle->physics };
        auto const &neighbour { vehicleparameters->Neighbours[ couplingend ] };
        // vehicles which can't share their control get coupled without the control connection (eu07/maszyna#520)
        auto expectedcoupling { iCoupler };
        if( neighbour.vehicle != nullptr ) {
            auto const neighbourend { neighbour.vehicle_end != 2 ? neighbour.vehicle_end : vehicleparameters->Couplers[ couplingend ].ConnectedNr };
            expectedcoupling = vehicleparameters->CompatibleCoupling( EndOf( couplingend ), *neighbour.vehicle->physics, EndOf( neighbourend ), iCoupler );
        }
        if( vehicleparameters->Couplers[ couplingend ].CouplingFlag != expectedcoupling ) {
            updateConnectAttach( vehicleparameters, couplingend, neighbour );
        }
        // NOTE: no else as the preceding block can potentially establish expected connection
        if( vehicleparameters->Couplers[ couplingend ].CouplingFlag == expectedcoupling ) {
            // jeżeli został podłączony
            CheckVehicles( DriverOrder::connect ); // sprawdzić światła nowego składu

            iCoupler = {}; // dalsza jazda manewrowa już bez łączenia
            iCouplingVehicle.reset();
            drivingFlags.connect = false; // zdjęcie flagi doczepiania
            JumpToNextOrder( true ); // wykonanie następnej komendy
        }
    } // moveConnect
    else {
        // początek podczepiania, z wyłączeniem sprawdzania fTrackBlock
        if( Obstacle.distance <= 20.0 && !iCouplingVehicle ) {
			// write down which vehicle should be coupled with the target consist,
			// so we don't lose track of it if the user does something unexpected
			iCouplingVehicle = {pVehicles[front], NumberOf(pVehicles[front]->DirectionGet() > 0 ? front : rear)};
			drivingFlags.connect = true;
		}
    }
}

int
TController::unit_count( int const Threshold ) const {

    // by the couplers and not by Next(): vehicles which caught again while being uncoupled don't have a common order yet
    return consist_walk::CountUnits(
        pVehicle,
        NumberOf( pVehicle->DirectionGet() > 0 ? // numer sprzęgu od strony końca składu
            VehicleEnd::rear :
            VehicleEnd::front ),
        []( TDynamicObject *vehicle, int &end ) {
            return vehicle->Neighbour( end ); },
        // jeżeli sprzęg zablokowany to liczymy człony jako jeden
        []( TDynamicObject const *vehicle, int const end ) {
            return false == vehicle->physics->Couplers[ end ].CouplingFlag.HasAny( Coupling::permanent ); },
        Threshold );
}

// finds the vehicle to uncouple and releases the brakes of the vehicles on the way to it; decoupledEnd gets its end
// to uncouple. returns nullptr when there's none
TDynamicObject *TController::findVehicleToUncouple( int &decoupledEnd ) const {
    auto *decoupledvehicle { pVehicle }; // pojazd do odczepienia, w (pVehicle) siedzi AI
    auto vehiclecount { iVehicleCount }; // ile wagonów ma zostać
    // szukanie pojazdu do odczepienia
    do {
        decoupledEnd = NumberOf( decoupledvehicle->DirectionGet() > 0 ? // numer sprzęgu od strony czoła składu
            VehicleEnd::front :
            VehicleEnd::rear );
        // jeżeli sprzęg zablokowany to liczymy człony jako jeden
        if( decoupledvehicle->physics->Couplers[ decoupledEnd ].CouplingFlag & Coupling::permanent ) {
            ++vehiclecount;
        }
        if( decoupledvehicle != pVehicle ) {
            decoupledvehicle->physics->BrakeReleaser( 1 ); // wyluzuj pojazd, aby dało się dopychać
        }
        if( vehiclecount ) { // jeśli jeszcze nie koniec
            decoupledvehicle = decoupledvehicle->Prev(); // kolejny w stronę czoła składu (licząc od tyłu), bo dociskamy
            if( decoupledvehicle == nullptr ) {
                vehiclecount = 0; // nie ma co dalej sprawdzać, odczepianie zakończone
            }
        }
    } while( vehiclecount-- );
    return decoupledvehicle;
}

// uncouples the vehicle, and wraps the uncoupling up once its coupler is free
void TController::uncoupleVehicle( TDynamicObject *decoupledVehicle, int const decoupledEnd ) {
    if( aiControlled || Global.AITrainman ) {
        decoupledVehicle->Dettach( decoupledEnd );
    }
    // tylko jeśli odepnie
    if( decoupledVehicle->physics->Couplers[ decoupledEnd ].CouplingFlag == Coupling::none ) {
        WriteLog( "Uncoupling [" + occupied->Name + "]: uncoupled" );
        iVehicleCount = -2;
        // update trainset state
        CheckVehicles( DriverOrder::disconnect );
        // potentially remove coupler adapter
        if( pVehicles[ VehicleEnd::front ]->physics->Couplers[ decoupledEnd ].has_adapter() ) {
            cue_action( driver_hint::couplingadapterremove, static_cast<float>( decoupledEnd ) );
        }
    }
}

// 3rd stage of the uncoupling: the buffers compressed and the vehicle uncoupled
void TController::updateDisconnectUncouple() {
    // UpdateDisconnect() calls it only while iVehicleCount >= 0, which changes after the uncoupling
    WriteLog( "Uncoupling [" + occupied->Name + "]: actuating and compressing buffers..." );
    cue_action( driver_hint::independentbrakerelease );
    cue_action( driver_hint::bufferscompress );

    WriteLog( "Uncoupling [" + occupied->Name + "]: from " + ( occupied->DirAbsolute > 0 ? "front" : "rear" ) );
    int decoupledend; // numer sprzęgu, który sprawdzamy albo odczepiamy
    auto *decoupledvehicle { findVehicleToUncouple( decoupledend ) };
    if( decoupledvehicle == nullptr ) {
        // no target, or already just virtual coupling
        WriteLog( "Uncoupling [" + occupied->Name + "]: didn't find anything to disconnect" );
        iVehicleCount = -2; // odczepiono, co było do odczepienia
    }
    else {
        uncoupleVehicle( decoupledvehicle, decoupledend );
    } // a jak nie, to dociskać dalej
}

// 2nd stage of the uncoupling: the consist braked, then its direction changed
void TController::updateDisconnectBrake() {
    // store initial consist direction
    if( !iDirectionBackup.has_value() ) {
        iDirectionBackup = iDirection;
    }
    if( false == IsConsistBraked ) {
        WriteLog( "Uncoupling [" + occupied->Name + "]: applying consist brakes..." );
        cue_action( driver_hint::trainbrakeapply );
    }
    // jeśli w miarę został zahamowany (ciśnienie mniejsze niż podane na pozycji 3, zwyle 0.37)
    else {
        WriteLog( "Uncoupling [" + occupied->Name + "]: direction change" );
        // TODO: check whether the electro-pneumatic brake has to be released here before the direction change
        iDirectionOrder = -iDirection; // zmiana kierunku jazdy na przeciwny (dociskanie)
        drivingFlags.press = true; // następnie będzie dociskanie
    }
}

// 4th and 5th stage of the uncoupling: the direction from before it restored, then the next order
void TController::updateDisconnectFinish() {
    // 4th stage: restore initial direction
    if( iDirectionBackup.has_value() ) {
        iDirectionOrder = iDirectionBackup.value();
        iDirectionBackup.reset();
    }
    if( iDirection != iDirectionOrder ) {
        WriteLog( "Uncoupling [" + occupied->Name + "]: second direction change" );
        cue_action( driver_hint::mastercontrollersetreverserunlock );
        cue_action( driver_hint::directionother ); // zmiana kierunku jazdy na właściwy
    }
    // 5th stage: clean up and move on to next order
    if( iDirection == iDirectionOrder ) {
        drivingFlags.press = false; // koniec dociskania
        JumpToNextOrder( true ); // zmieni światła
        TableClear(); // skanowanie od nowa
        drivingFlags.startHorn = false; // bez trąbienia przed ruszeniem
    }
}

void
TController::UpdateDisconnect() {

    if( iVehicleCount >= 0 ) {
        // early test for human drivers, who might disregard the proper procedure, or perform it before they receive the order to
        if( false == aiControlled && unit_count(iVehicleCount + 2) <= iVehicleCount + 1 ) {
            // iVehicleCount = 0 means the consist should be reduced to (1) leading unit, thus we increase our test values by 1
			iVehicleCount = -2; // odczepiono, co było do odczepienia
			return; // we'll wrap up the procedure on the next update beat
		}
        // regular uncoupling procedure, performed by ai and naively expected from the human drivers
        // 3rd stage: change direction, compress buffers and uncouple
        if( iDirection != iDirectionOrder ) {
            cue_action( driver_hint::mastercontrollersetreverserunlock );
            cue_action( driver_hint::directionother );
        }
        if( drivingFlags.press && iDirection == iDirectionOrder ) {
            updateDisconnectUncouple();
        }
        // 2nd stage: apply consist brakes and change direction
        if( false == drivingFlags.press ) {
            updateDisconnectBrake();
        }
    } // odczepianie
    if( iVehicleCount < 0 ) {
        updateDisconnectFinish();
    }
}

void
TController::handle_engine() {
    using enum DriverOrder;
    // HACK: activate route scanning if an idling vehicle is activated by a human user
    if( OrderCurrentGet() == waitForOrders
     && false == iEngineActive
     && true == occupied->lowVoltage.Is24vAvailable() ) {
        OrderNext( prepareEngine );
    }
    // basic engine preparation
    if( OrderCurrentGet() == prepareEngine && PrepareEngine() ) {
		// gotowy do drogi?
		JumpToNextOrder();
	}
    // engine state can potentially deteriorate in one of usual driving modes
    if( OrderCurrentGet() & (changeDirection | connect | disconnect | shunt | looseShunt | obeyTrain | bank)
     && false == iEngineActive ) {
        // jeśli coś ma robić to niech odpala do skutku
        PrepareEngine();
    }
}

void
TController::handle_orders() {

    switch (SingleOrder(OrderCurrentGet()))
    {
    case DriverOrder::releaseEngine: {
        if( ReleaseEngine() ) { // zdana maszyna?
            JumpToNextOrder();
        }
        break;
    }
    case DriverOrder::obeyTrain: {
        UpdateObeyTrain();
        break;
    }
    case DriverOrder::looseShunt: {
        UpdateLooseShunt();
        break;
    }
    case DriverOrder::connect: {
        UpdateConnect();
        break;
    }
    case DriverOrder::disconnect: {
        UpdateDisconnect();
        break;
    }
    case DriverOrder::jumpToFirstOrder: {
        if( OrderPos > 1 ) {
            OrderPos = 1; // w zerowym zawsze jest czekanie
        }
        else {
            ++OrderPos;
        }
#if LOGORDERS
        OrdersDump("Jump_to_first_order");
#endif
        break;
    }
    default: {
        // special case, change_direction potentially received during partially completed coupling operation
        // this is unlikely to happen for the AI, but can happen for a (slower) human user
        if( drivingFlags.connect ) {
            UpdateConnect();
        }
        break;
    }
    } // switch OrderList[OrderPos]
    UpdateChangeDirection();
}
