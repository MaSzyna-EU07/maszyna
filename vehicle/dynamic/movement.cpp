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

// moving a vehicle along its track, its axles and its bogies

#include "stdafx.h"
#include "vehicle/DynObj.h"
#include "physics/vehicle.h"
#include "vehicle/lightsprogrammer.h"
#include "simulation/simulation.h"
#include "simulation/blackboxrecorder.h"
#include "rendering/lightarray.h"
#include "vehicle/Camera.h"
#include "vehicle/Train.h"
#include "vehicle/odometer.h"
#include "world/worldgeometry.h"
#include "vehicle/pulleemode.h"
#include "world/MemCell.h"
#include "utilities/utilities.h"
#include "vehicle/Driver.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <format>
#include <random>
#include <iterator>
#include <numbers>
#include <optional>
#include <string_view>
#include <unordered_set>
#include <utility>
#include <vector>
#include "utilities/Globals.h"
#include "utilities/Timer.h"
#include "utilities/workerpool.h"
#include "utilities/Logs.h"
#include "utilities/glmHelpers.h"
#include "Console.h"
#include "world/Traction.h"
#include "audio/sound.h"
#include "model/MdlMngr.h"
#include "model/Model3d.h"
#include "vehicle/doorwings.h"
#include "rendering/renderer.h"
#include "editor/editorTerrainStreamer.hpp"
#include "application/uitranscripts.h"
#include "input/messaging.h"
#include "application/application.h"
#include "vehicle/Driver.h"
#include "vehicle/dynamic/internal.h"
#include "world/TrackPoint.h"
#include "vehicle/etcstrackside.h"
#include "utilities/Timer.h"


void TDynamicObject::FastMove(double fDistance)
{
    physics->SetMoveLength(physics->MoveLength() + fDistance);
}

void TDynamicObject::Move(double fDistance)
{
    if( physics->OffTrack.active() ) {
        // physics.derailment new: off the track it goes on the ground
        move_off_track( fDistance );
        return;
    }
    move_axles( fDistance );
    // a switch thrown under the train: did the axles that ran onto it take the way of those ahead of them
    watch_fork_entries( fDistance );
    if( fDistance != 0.0 || m_offtrackplaced ) // nie liczyć ponownie, jeśli stoi
    { // liczenie pozycji pojazdu tutaj, bo jest używane w wielu miejscach
        // (also once the vehicle off the track is back on the rails)
        m_offtrackplaced = false;
        place_by_axles();
        // the vehicle running forked, with its place and heading known
        update_forks();
    }
}

void TDynamicObject::pickEventAxle()
{
    // Ra: wartość prędkości 2km/h ma ograniczyć aktywację eventów w przypadku
    // drgań
    if (Axle0.GetTrack() == Axle1.GetTrack()) // przed przesunięciem
    { // powiązanie pojazdu z osią można zmienić tylko wtedy, gdy skrajne osie są
        // na tym samym torze
        if (physics->Vel >
            2) //|[km/h]| nie ma sensu zmiana osi, jesli pojazd drga na postoju
            iAxleFirst = physics->V() >= 0.0 ?
                             1 :
                             0; //[m/s] ?1:0 - aktywna druga oś w kierunku jazdy
        // aktualnie eventy aktywuje druga oś, żeby AI nie wyłączało sobie semafora
        // za szybko
    }
}

void TDynamicObject::move_axles(double fDistance)
{ // przesuwanie pojazdu po
    // trajektorii polega na
    // przesuwaniu poszczególnych osi
    pickEventAxle();
    if (fDistance > 0.0)
    { // gdy ruch w stronę sprzęgu 0, doliczyć korektę do osi 1
        bEnabled &= Axle0.Move(fDistance, iAxleFirst == 0); // oś z przodu pojazdu
        bEnabled &= Axle1.Move(fDistance /*-fAdjustment*/, iAxleFirst != 0); // oś z tyłu pojazdu
    }
    else if (fDistance < 0.0)
    { // gdy ruch w stronę sprzęgu 1, doliczyć korektę do osi 0
        bEnabled &= Axle1.Move(fDistance, iAxleFirst != 0); // oś z tyłu pojazdu prusza się pierwsza
        bEnabled &= Axle0.Move(fDistance /*-fAdjustment*/, iAxleFirst == 0); // oś z przodu pojazdu
    }
    else // gf: bez wywolania Move na postoju nie ma event0
    {
        bEnabled &= Axle1.Move(fDistance, iAxleFirst != 0); // oś z tyłu pojazdu prusza się pierwsza
        bEnabled &= Axle0.Move(fDistance, iAxleFirst == 0); // oś z przodu pojazdu
    }
    moveAtpAntennas(fDistance);
}

void TDynamicObject::moveAtpAntennas(double const Distance)
{
    if (false == simulation::TrackPoints.Active() || false == physics->atp.Equipped())
    {
        // nothing to read, or nothing to read it with
        atpPlaced = false;
        return;
    }
    if (false == atpPlaced)
    {
        // placed where the axles are now, after their move
        placeAtpAntennas();
        return;
    }
    for (auto &antenna : atpAntennas)
        antenna.Move(Distance, false);
    readAtpPoints();
    updateEtcsRadio();
}

void TDynamicObject::placeAtpAntennas()
{
    auto *track{Axle0.GetTrack()};
    if (track == nullptr)
        return;
    // the front axle is half the distance of the axles ahead of the middle of the vehicle, the antennas are the place of the
    // magnet in from its ends
    auto const reach{std::max(0.0, 0.5 * physics->Dim.L - physics->atp.config.antennaLocation)};
    auto const axle{0.5 * fAxleDist};
    for (std::size_t end = 0; end < atpAntennas.size(); ++end)
    {
        auto &antenna{atpAntennas[end]};
        antenna.MakeProbe(this, &atpPassages[end]);
        if (false == antenna.Place(track, Axle0.Path(), Axle0.GetTranslation(), Axle0.GetDirection(), 0, 0))
            return;
        antenna.Move((end == 0 ? reach : -reach) - axle, false);
        // the way to the place isn't run over
        atpPassages[end].clear();
    }
    atpPlaced = true;
}

namespace {

// the point lies on the stretch of its track the antenna ran along: the place reached in the move counts, the one it started from
// was counted with the move before
bool passed(TTrackFollower::Passage const &Passage, double const Offset)
{
    return Passage.to > Passage.from ?
        ( Offset > Passage.from && Offset <= Passage.to ) :
        ( Offset < Passage.from && Offset >= Passage.to );
}

} // namespace

bool TDynamicObject::readAtpPoint(TrackPoint const &Point, bool const Along)
{
    auto telegram{Point.Telegram(Along)};
    // a balise group of the ETCS tells what the route set ahead of it allows, and the variant of its data its cell selects
    if (telegram.system == physics::AtpSystem::etcs)
        telegram.etcs = etcstrackside::BaliseMessage(Point.Definition(), etcsRouteRequest(), Point.Variant());
    auto const read{physics->AtpRead(telegram)};
    if (Global.iWriteLogEnabled & 8)
        WriteLog(std::format("ATP: {} ran over the track point {} ({}){}", name(), Point.name(), physics::AtpSystemName(Point.Definition().system), read ? "" : ", not read"));
    return read;
}

void TDynamicObject::readAtpPoints()
{
    // the antenna of the cab driven from reads, the other one only goes along
    auto const cab{physics->CabOccupied()};
    auto const &passages{atpPassages[cab < 0 ? 1 : 0]};
    for (auto const &passage : passages)
    {
        auto const *points{simulation::TrackPoints.On(passage.track)};
        if (cab == 0 || points == nullptr || passage.from == passage.to)
            continue;
        auto const along{passage.to > passage.from};
        for (auto const *point : *points)
        {
            if (false == passed(passage, point->Offset()))
                continue;
            auto const read{point->ReadBy(along) && readAtpPoint(*point, along)};
            // the events of the point run for the train whatever its facing, unless they're only for a train which read it
            point->RunEvents(along, read, this);
        }
    }
    for (auto &entries : atpPassages)
        entries.clear();
}

etcstrackside::RouteRequest TDynamicObject::etcsRouteRequest() const
{
    etcstrackside::RouteRequest request;
    auto const cab{physics->CabOccupied()};
    if (cab == 0 || false == atpPlaced)
        return request;
    // the antenna runs the way the vehicle faces with its follower, the cab at the rear the other way
    auto const &antenna{atpAntennas[cab < 0 ? 1 : 0]};
    auto *track{antenna.GetTrack()};
    if (track == nullptr)
        return request;
    request.place.track = track;
    request.place.path = track->eType == tt_Switch ? antenna.GetPath() : -1;
    request.place.offset = antenna.GetTranslation();
    request.place.way = (antenna.GetDirection() > 0.0 ? 1 : -1) * (cab < 0 ? -1 : 1);
    request.ahead = physics->atp.config.antennaLocation;
    return request;
}

void TDynamicObject::updateEtcsRadio()
{
    double constexpr period{2.0}; // [s] between the messages of the radio block centre
    if (physics->atp.EtcsEquipped() && (Global.iWriteLogEnabled & 8))
    {
        auto const &etcs{physics->atp.Etcs()};
        auto const now{std::format("{} level {}", physics::EtcsModeName(etcs.Mode()), physics::EtcsLevelName(etcs.Level()))};
        if (now != etcsLogged)
        {
            WriteLog(std::format("ETCS: {} {}", name(), now));
            etcsLogged = now;
        }
    }
    if (false == physics->atp.Etcs().RadioSession())
    {
        etcsRadioNext = 0.0;
        return;
    }
    // by the clock of the simulation: the axles move several times a frame, in the steps of the physics. a time far ahead is one
    // from before the clock was set back (a loaded snapshot)
    auto const now{Timer::GetTime()};
    if (now < etcsRadioNext && etcsRadioNext - now <= period)
        return;
    etcsRadioNext = now + period;
    auto request{etcsRouteRequest()};
    if (request.place.track == nullptr)
        return;
    // the radio block centre as the scenery has it: the cell etcs_rbc_<number>, if there is one, off for a centre out of order
    // (no messages: the train loses the contact), stop for the emergency stop of all its trains (Ir-1b 18, 20)
    if (auto const *cell{simulation::Memory.find(std::format("etcs_rbc_{}", physics->atp.Etcs().RadioBlockCentre()))}; cell != nullptr)
    {
        auto const state{ToLower(cell->Text())};
        if (state == "off")
            return;
        if (state == "stop")
        {
            physics::EtcsMessage stop;
            stop.emergencyStop = true;
            physics->AtpRadio(stop);
            return;
        }
    }
    // the interlocking ahead as the radio block centre knows it: many blocks, many kilometres, past a signal at stop which
    // lets the train on after it stopped in on sight
    request.reach = 8000.0;
    request.signals = 8;
    request.radio = true;
    physics->AtpRadio(etcstrackside::RouteAhead(request));
}

TDynamicObject::TrackMove TDynamicObject::trackMoveAhead( UpdateStage const Stage ) const
{
    using enum TrackMove;
    if( Stage == UpdateStage::settling
     || physics->OffTrack.active()
     || physics->leaves_track() ) {
        // Move( 0.0 ) of finishUpdate() off the track, or Move() of moveByPhysics() off it or leaving it: move_off_track() meets
        // the vehicles next to it and pulls them off the rails
        return derailing;
    }
    if( Stage != UpdateStage::moving ) {
        return still;
    }
    // what Move() of moveByPhysics() goes by, from the vehicle itself only
    if( m_forkends[ VehicleEnd::front ].Switch != nullptr
     || m_forkends[ VehicleEnd::rear ].Switch != nullptr ) {
        // watching the coupled vehicle for forked running (update_forks())
        return neighbours;
    }
    auto const distance { stagedMove };
    if( Axle0.LeavesPath( distance ) || Axle1.LeavesPath( distance ) ) {
        // an axle runs onto the next track, maybe onto a switch from its points (watch_fork_entries())
        return neighbours;
    }
    if( false == bEnabled
     || m_offtrackplaced
     || false == Axle0.StaysOnPath( distance )
     || false == Axle1.StaysOnPath( distance )
     || ( simulation::TrackPoints.Active() && physics->atp.Equipped() ) ) {
        // the antennas of the train protection moved with the axles read the points of the tracks and run their events
        // (moveAtpAntennas())
        return own;
    }
    return alone;
}

// on the thread of the group of the vehicle (vehicle_table::move_ahead()): it writes nothing outside the vehicle only because the
// values of the tracks it reads which are settled lazily are settled already. ComputatePosition() -> RaPositionGet() on an uneven
// path reads uneven_at(), which can settle the stray of a switch group (settle_switch_stray()) or a rail run (settle_rail_run()).
// today these are settled before the movement: the stage before it of the vehicle itself reads the same values (UnevenBend()),
// or takes the shape read ahead (TakeTrackShapeAhead()) only when that found all of them settled already, and nothing in that
// stage changes the layout (s_layoutstamp: the instant events only add to memory cells or run Lua, which has no call for the
// tracks). should that change, two groups could settle the same switch group or rail run at once
void TDynamicObject::moveAhead()
{
    // Move() of moveByPhysics(), on the track, for axles staying on their paths: move_axles() and place_by_axles(); what follows
    // them (the switches run onto, forked running) is left to moveByPhysics(), it may look at the vehicles next to this one
#ifndef NDEBUG
    // the check of the above: a lazy value of the tracks found unsettled here would have been settled on this thread
    TTrack::read_only_scope const readonly;
#endif
    aheadFrom = vPosition;
    auto const distance { stagedMove };
    pickEventAxle();
    Axle0.MoveOnPath( distance );
    Axle1.MoveOnPath( distance );
    // as move_axles(): with nothing to read, or nothing to read it with (trackMoveAhead()), it only marks the antennas not placed
    moveAtpAntennas( distance );
    if( distance != 0.0 ) {
        place_by_axles();
    }
    assert( false == readonly.unsettled() );
    movedAhead = true;
}

void TDynamicObject::place_by_axles()
{ // liczenie pozycji pojazdu tutaj, bo jest używane w wielu miejscach
        vPosition = 0.5 * (Axle1.pPosition + Axle0.pPosition); //środek między skrajnymi osiami
        vFront = Axle0.pPosition - Axle1.pPosition; // wektor pomiędzy skrajnymi osiami
        // Ra 2F1J: to nie jest stabilne (powoduje rzucanie taborem) i wymaga
        // dopracowania
        fAdjustment = glm::length(vFront) - fAxleDist; // na łuku będzie ujemny
        // if (fabs(fAdjustment)>0.02) //jeśli jest zbyt dużo, to rozłożyć na kilka przeliczeń (wygasza drgania?)
        //{//parę centymetrów trzeba by już skorygować; te błędy mogą się też
        // generować na ostrych łukach
        // fAdjustment*=0.5; //w jednym kroku korygowany jest ułamek błędu
        //}
        // else
        // fAdjustment=0.0;
        vFront = glm::normalize(vFront); // kierunek ustawienia pojazdu (wektor jednostkowy)
		// the vertical of the body at the vehicle: (0, 1, 0) on the plane, as vWorldUp always was
		auto const &body{world_geometry::current_body()};
		vLeft = glm::normalize(glm::cross(body.up(vPosition), vFront)); // wektor poziomy w lewo,
        // normalizacja potrzebna z powodu pochylenia (vFront)
        vUp = glm::cross(vFront, vLeft); // wektor w górę, będzie jednostkowy
        modelRot.z = atan2(-vFront.x, vFront.z); // kąt obrotu pojazdu [rad]; z ABuBogies()
        auto const roll { Roll() }; // suma przechyłek
        if (roll != 0.0)
        { // wyznaczanie przechylenia tylko jeśli jest przechyłka
            // można by pobrać wektory normalne z toru...
			mMatrix = glm::rotate(glm::dmat4(1.0), roll * 0.5, vFront); // ta macierz jest potrzebna głównie do wyświetlania // obrót wzdłuż osi o przechyłkę
			vUp = glm::dvec3(mMatrix * glm::dvec4(vUp, 0.0)); // wektor w górę pojazdu (przekręcenie na przechyłce)
            // vLeft=mMatrix*DynamicObject->vLeft;
            // vUp=CrossProduct(vFront,vLeft); //wektor w górę
            // vLeft=Normalize(CrossProduct(vWorldUp,vFront)); //wektor w lewo
            vLeft = glm::normalize(glm::cross(vUp, vFront)); // wektor w lewo
            // vUp=CrossProduct(vFront,vLeft); //wektor w górę
        }
		mMatrix = BasisChange(vLeft, vUp, vFront); // to też można by od razu policzyć, ale potrzebne jest do wyświetlania // przesuwanie jest jednak rzadziej niż renderowanie
        mMatrix = glm::inverse(mMatrix); // wyliczenie macierzy dla pojazdu (potrzebna tylko do wyświetlania?)
        // if (physics->CategoryFlag&2)
        { // przesunięcia są używane po wyrzuceniu pociągu z toru
            if (body.curved())
            {
                // across and up against the vertical of the body
                vPosition += physics->OffsetTrackH() * vLeft + physics->OffsetTrackV() * body.up(vPosition);
            }
            else
            {
                vPosition.x += physics->OffsetTrackH() * vLeft.x; // dodanie przesunięcia w bok
                vPosition.z += physics->OffsetTrackH() * vLeft.z; // vLeft jest wektorem poprzecznym
                // if () na przechyłce będzie dodatkowo zmiana wysokości samochodu
                vPosition.y += physics->OffsetTrackV(); // te offsety są liczone przez the physics
            }
        }
        // obliczanie pozycji sprzęgów do liczenia zderzeń
        auto dir = 0.5 * physics->Dim.L * vFront; // wektor sprzęgu
        vCoulpler[VehicleEnd::front] = vPosition + dir; // współrzędne sprzęgu na początku
        vCoulpler[VehicleEnd::rear] = vPosition - dir; // współrzędne sprzęgu na końcu
        // bCameraNear=
        // if (bCameraNear) //jeśli istotne są szczegóły (blisko kamery)
        { // przeliczenie cienia
            TTrack *t0 = Axle0.GetTrack(); // już po przesunięciu
            TTrack *t1 = Axle1.GetTrack();
            if (t0->eEnvironment == e_flat && t1->eEnvironment == e_flat) // może być e_bridge...
                fShade = 0.0; // standardowe oświetlenie
            else
            { // jeżeli te tory mają niestandardowy stopień zacienienia
                // (e_canyon, e_tunnel)
                if (t0->eEnvironment == t1->eEnvironment)
                {
                    switch (t0->eEnvironment)
                    { // typ zmiany oświetlenia
                    case e_canyon:
                        fShade = 0.65f;
                        break; // zacienienie w kanionie
                    case e_tunnel:
                        fShade = 0.20f;
                        break; // zacienienie w tunelu
                    }
                }
                else // dwa różne
                { // liczymy proporcję
                    double d = Axle0.GetTranslation(); // aktualne położenie na torze
                    if (Axle0.GetDirection() < 0)
                        d = t0->Length() - d; // od drugiej strony liczona długość
                    d /= fAxleDist; // rozsataw osi procentowe znajdowanie się na torze

                    float shadefrom = 1.0f, shadeto = 1.0f;
                    // NOTE, TODO: calculating brightness level is used enough times to warrant encapsulation into a function
                    switch( t0->eEnvironment ) {
                        case e_canyon: { shadeto = 0.65f; break; }
                        case e_tunnel: { shadeto = 0.2f; break; }
                        default: {break; }
                    }
                    switch( t1->eEnvironment ) {
                        case e_canyon: { shadefrom = 0.65f; break; }
                        case e_tunnel: { shadefrom = 0.2f; break; }
                        default: {break; }
                    }
                    fShade = std::lerp( shadefrom, shadeto, static_cast<float>( d ) );
/*
                    switch (t0->eEnvironment)
                    { // typ zmiany oświetlenia - zakładam, że
                    // drugi tor ma e_flat
                    case e_canyon:
                        fShade = (d * 0.65) + (1.0 - d);
                        break; // zacienienie w kanionie
                    case e_tunnel:
                        fShade = (d * 0.20) + (1.0 - d);
                        break; // zacienienie w tunelu
                    }
                    switch (t1->eEnvironment)
                    { // typ zmiany oświetlenia - zakładam, że
                    // pierwszy tor ma e_flat
                    case e_canyon:
                        fShade = d + (1.0 - d) * 0.65;
                        break; // zacienienie w kanionie
                    case e_tunnel:
                        fShade = d + (1.0 - d) * 0.20;
                        break; // zacienienie w tunelu
                    }
*/
                }
            }
        }
}

bool TDynamicObject::UpdateForce(double dt)
{
    if (!bEnabled)
        return false;
    if( dt > 0 ) {
        // wywalenie WS zależy od ustawienia kierunku
        physics->ComputeTotalForce( dt );
    }
    return true;
}

glm::dvec3 TDynamicObject::get_future_movement() const
{
	return m_future_movement;
}

void TDynamicObject::SetDrawnMovement(glm::dvec3 const &Movement)
{
	m_future_movement = Movement;
}

void TDynamicObject::move_set(double distance)
{
	TDynamicObject *d = this;
	while( d ) {
		d->Move( distance * d->DirectionGet() );
		d = d->Next(); // pozostałe też
	    }
	d = Prev();
	while( d ) {
		d->Move( distance * d->DirectionGet() );
		d = d->Prev(); // w drugą stronę też
	}
}

bool TDynamicObject::FastUpdate(double dt)
{
    if (dt == 0.0)
        return true; // Ra: pauza
    double dDOMoveLen;
    if (!physics->PhysicActivation())
        return true; // McZapkie: wylaczanie fizyki gdy nie potrzeba

    if (!bEnabled)
        return false;

    // NOTE: coordinate system swap
    // TODO: replace with regular glm vectors
    TLocation const l {
        -vPosition.x,
         vPosition.z,
         vPosition.y };
    TRotation const r {
        0.0,
        0.0,
        modelRot.z };
    // McZapkie: parametry powinny byc pobierane z toru
    // ts.R=MyTrack->fRadius;
    // ts.Len= std::max(physics->BDist(),physics->ADist());
    // ts.dHtrack=Axle1.pPosition.y-Axle0.pPosition.y;
    // ts.dHrail=((Axle1.GetRoll())+(Axle0.GetRoll()))*0.5f;
    // tp.Width=MyTrack->fTrackWidth;
    // McZapkie-250202
    // tp.friction= MyTrack->fFriction;
    // tp.CategoryFlag= MyTrack->iCategoryFlag&15;
    // tp.DamageFlag=MyTrack->iDamageFlag;
    // tp.QualityFlag=MyTrack->iQualityFlag;
    dDOMoveLen = physics->FastComputeMovement(dt, ts, tp, l, r); // ,ts,tp,tmpTraction);
    // Move(dDOMoveLen);
    // ResetdMoveLen();
    FastMove(dDOMoveLen);

    if( physics->LoadStatus() ) {
        LoadUpdate(); // zmiana modelu ładunku
    }
    update_exchange( dt );

    return true; // Ra: chyba tak?
}

// calculates distance between event-starting axle and front of the vehicle
double
TDynamicObject::tracing_offset() const {

    auto const axletoend{ ( GetLength() - fAxleDist ) * 0.5 };
    return iAxleFirst ? axletoend : axletoend + iDirection * fAxleDist;
}

// TODO: compute and cache radius during vehicle initialization
double
TDynamicObject::radius() const {

    glm::vec3 diagonal(
        static_cast<float>( physics->Dim.L ),
        static_cast<float>( physics->Dim.H ),
        static_cast<float>( physics->Dim.W ) );
    return glm::length( diagonal ) * 0.5f;
}

TTrackFollower const *TDynamicObject::coupled_axle( VehicleEnd const End ) const {

    auto const &coupler { physics->Couplers[ End ] };
    auto const *other { physics->Neighbours[ End ].vehicle };
    if( other == nullptr
     || coupler.Connected != other->physics
     || false == coupler.CouplingFlag.HasAll( Coupling::coupler ) ) {
        return nullptr;
    }
    return ( coupler.ConnectedEnd() == VehicleEnd::front ? &other->Axle0 : &other->Axle1 );
}

namespace {

// the axle ran onto the Switch from its points; the way the axle ahead of it took over the switch: its own way if it is
// on the switch, the one it remembers if it is past it
std::optional<int> path_ahead( TTrackFollower const &Ahead, TTrack const *Switch ) {

    return ( Ahead.GetTrack() == Switch ? std::optional<int>{ Ahead.GetPath() } : Ahead.PathOf( Switch ) );
}

std::string switch_name( TTrack const *Switch ) {

    return ( Switch != nullptr ? Switch->name() : std::string{ "(none)" } );
}

} // namespace

bool vehicle_dynamic::same_way( TTrackFollower const &One, TTrackFollower const &Other ) {

    return One.GetTrack() == Other.GetTrack() && One.GetPath() == Other.GetPath();
}

void TDynamicObject::watch_fork_entries( double const Distance ) {

    auto *const frontentry { Axle0.TakeFacingEntry() };
    auto *const rearentry { Axle1.TakeFacingEntry() };
    if( Distance == 0.0
     || ( frontentry == nullptr && rearentry == nullptr ) ) {
        return;
    }
    // moving towards coupler 0 the front axle leads, and the vehicle coupled there is ahead of it
    auto const forwards { Distance > 0.0 };
    auto const &leading { forwards ? Axle0 : Axle1 };
    auto const &trailing { forwards ? Axle1 : Axle0 };
    auto *const leadingentry { forwards ? frontentry : rearentry };
    auto *const trailingentry { forwards ? rearentry : frontentry };
    if( leadingentry != nullptr
     && leadingentry->run_through() ) {
        split_at( *leadingentry );
    }
    if( trailingentry != nullptr ) {
        auto const ahead { path_ahead( leading, trailingentry ) };
        if( switch_fork::forked( trailing.GetPath(), ahead ) ) {
            m_forkbogies = { trailingentry, false };
            WriteLog(
                "Switch \"" + switch_name( trailingentry ) + ( trailingentry->run_through() ? "\", run through before, under " : "\" thrown under " ) + physics->Name
                + ": running forked, its " + ( forwards ? "rear" : "front" ) + " bogie took way " + std::to_string( trailing.GetPath() )
                + ", the " + ( forwards ? "front" : "rear" ) + " one way " + std::to_string( *ahead ) );
        }
    }
    if( leadingentry != nullptr ) {
        auto const end { forwards ? VehicleEnd::front : VehicleEnd::rear };
        if( auto const *other { coupled_axle( end ) }; other != nullptr ) {
            auto const ahead { path_ahead( *other, leadingentry ) };
            if( switch_fork::forked( leading.GetPath(), ahead ) ) {
                m_forkends[ end ] = { leadingentry, false };
                WriteLog(
                    "Switch \"" + switch_name( leadingentry ) + ( leadingentry->run_through() ? "\", run through before, under " : "\" thrown under " ) + physics->Name
                    + ": running forked, it took way " + std::to_string( leading.GetPath() )
                    + ", " + physics->Neighbours[ end ].vehicle->physics->Name + " coupled at its " + ( end == VehicleEnd::front ? "front" : "rear" )
                    + " way " + std::to_string( *ahead ) );
            }
        }
    }
}

void TDynamicObject::update_forks() {

    if( m_forkbogies.Switch == nullptr
     && m_forkends[ VehicleEnd::front ].Switch == nullptr
     && m_forkends[ VehicleEnd::rear ].Switch == nullptr ) {
        return;
    }
    auto const sideof = [ this ]( glm::dvec3 const &Vector ) {
        return ( glm::dot( Vector, vLeft ) >= 0.0 ? 1 : -1 ); };
    // the bogies on the two ways: the body between them turns them under it
    if( m_forkbogies.Switch != nullptr ) {
        if( vehicle_dynamic::same_way( Axle0, Axle1 ) ) {
            m_forkbogies = {};
        }
        else if( false == m_forkbogies.told ) {
            auto const front { switch_fork::turn( Axle0.vAngles.z, modelRot.z ) };
            auto const rear { switch_fork::turn( Axle1.vAngles.z, modelRot.z ) };
            // the tightest curve the vehicle is built for, by its definition
            auto const tightest { physics->Rmin() > 0.0 ? physics->Rmin() : switch_fork::minimum_curve };
            auto const state { switch_fork::bogies( front, rear, fAxleDist, tightest ) };
            if( state.past() ) {
                // the side the bogie turned farther heads to, along the way of the vehicle
                auto const frontfarther { std::abs( front ) >= std::abs( rear ) };
                auto const heading { frontfarther ? Axle0.vAngles.z : Axle1.vAngles.z };
                glm::dvec3 track { -std::sin( heading ), 0.0, std::cos( heading ) };
                if( glm::dot( track, vFront ) < 0.0 ) {
                    track = -track;
                }
                fork_past(
                    m_forkbogies, sideof( track ),
                    std::format(
                        "its bogies on the two ways of switch \"{}\": the {} one turned {:.1f} deg under the body, more than the {:.1f} deg of bogies {:.1f} m apart"
                        " in a {:.0f} m curve (the other bogie {:.2f} m off the line of its track), at {:.0f} km/h",
                        switch_name( m_forkbogies.Switch ), frontfarther ? "front" : "rear",
                        glm::degrees( state.value ), glm::degrees( state.limit ), fAxleDist, tightest,
                        fAxleDist * std::sin( state.value ), physics->Vel ) );
            }
        }
    }
    // the coupled vehicles on the two ways: their ends part sideways
    for( auto const end : VehicleEnds ) {
        auto &watch { m_forkends[ end ] };
        if( watch.Switch == nullptr ) {
            continue;
        }
        auto const *otheraxle { coupled_axle( end ) };
        auto const &ownaxle { end == VehicleEnd::front ? Axle0 : Axle1 };
        if( otheraxle == nullptr
         || vehicle_dynamic::same_way( ownaxle, *otheraxle ) ) {
            watch = {};
            continue;
        }
        if( watch.told ) {
            continue;
        }
        auto const *other { physics->Neighbours[ end ].vehicle };
        auto const otherend { physics->Couplers[ end ].ConnectedEnd() };
        auto const &own { vCoulpler[ end ] };
        auto const &theirs { other->vCoulpler[ otherend ] };
        auto const state { switch_fork::coupling( switch_fork::end_offset( own.x, own.z, modelRot.z, theirs.x, theirs.z, other->modelRot.z ) ) };
        if( state.past() ) {
            fork_past(
                watch, sideof( own - theirs ),
                std::format(
                    "it and {} coupled at its {} end on the two ways of switch \"{}\": the ends {:.2f} m apart sideways, more than the {:.2f} m of the buffer heads,"
                    " at {:.0f} km/h",
                    other->physics->Name, end == VehicleEnd::front ? "front" : "rear", switch_name( watch.Switch ), state.value, state.limit, physics->Vel ) );
        }
    }
}

void TDynamicObject::split_at( TTrack &Switch ) {

    if( physics->DamageFlag.HasAll( VehicleDamage::derailed )
     || false == TestFlag( physics->CategoryFlag, 1 )
     || ( Switch.iCategoryFlag & 1 ) == 0
     || DebugModeFlag ) {
        return;
    }
    auto const rules { switch_fork::configured_rules() };
    auto const set { Switch.SwitchExtension->CurrentIndex & 1 };
    if( rules.tells_damage
     && false == Switch.SwitchExtension->m_splittold ) {
        // once for a switch, not for each vehicle of each train running onto it
        Switch.SwitchExtension->m_splittold = true;
        WriteLog(
            "derailment monitor: " + physics->Name + " ran onto switch \"" + switch_name( &Switch ) + "\" from its points, run through before:"
            " physics.derailment new pushes its loose blades over to way " + std::to_string( switch_fork::pushed_over( set ) )
            + " under it, its axles after the first one run forked" );
    }
    if( false == rules.splits ) {
        return;
    }
    // the flange of its leading wheel pushes the loose blades over: the axles after it take the other way, as at a switch
    // thrown under the vehicle, and running forked derails it (update_forks())
    WriteLog(
        "Switch \"" + switch_name( &Switch ) + "\", run through before, gave way under " + physics->Name
        + " running onto it from its points: its blades pushed over to way " + std::to_string( switch_fork::pushed_over( set ) ) );
    Switch.Switch( switch_fork::pushed_over( set ) );
}

void TDynamicObject::fork_past( fork_watch &Watch, int const Side, std::string const &Why ) {

    if( physics->DamageFlag.HasAll( VehicleDamage::derailed )
     || false == TestFlag( physics->CategoryFlag, 1 )
     || DebugModeFlag ) {
        return;
    }
    switch( Global.derailment ) {
        case global_settings::derailment_model::physical: {
            Watch.told = true;
            if( Watch.Switch->run_through()
             && switch_fork::configured_rules().splits ) {
                // the loose blades of a switch run through before put it on the two ways: split by the switch
                physics->derail_at_switch( Side, derailment::reason::split_switch, "running forked on a switch run through before, " + Why );
            }
            else {
                physics->derail_forked( Side, Why );
            }
            break;
        }
        case global_settings::derailment_model::monitor: {
            // the vehicle runs on forked, as it did before; the log tells what physics.derailment new does
            Watch.told = true;
            WriteLog( "derailment monitor: " + physics->Name + " derailed running forked, " + Why );
            break;
        }
        default: {
            // old, off: forked running as it is
            break;
        }
    }
}
