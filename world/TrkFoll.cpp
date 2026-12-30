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
    Copyright (C) 2001-2004  Marcin Wozniak and others

*/

#include "stdafx.h"
#include "world/TrkFoll.h"

#include "simulation/simulation.h"
#include "world/Event.h"
#include "world/Track.h"
#include "world/trackrunoff.h"
#include "vehicle/DynObj.h"
#include "vehicle/Driver.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"

#include <algorithm>
#include <cstdlib>
#include <optional>
#include "physics/vehicle.h"
#include "world/worldgeometry.h"

namespace {

// how far the start of a way across a crossroads can be from the end of the path an axle leaves, to be where the axle gets on
constexpr double cross_reach { 1.0 };

// number of the ways across a crossroads; each can be taken either way
int cross_count( TTrack const &Cross ) {

    return Cross.SwitchExtension->iRoads == 4 ? 6 : 3;
}

// where the way of specified code starts, and the direction it leads in there. the code is the number of the way, 1..6,
// negative if the way is taken against its points
bool cross_start( TTrack const &Cross, int const Code, glm::dvec3 &Point, glm::dvec3 &Direction ) {

    if( Code == 0 || std::abs( Code ) > cross_count( Cross ) ) { return false; }
    auto const &segment { Cross.SwitchExtension->Segments[ std::abs( Code ) - 1 ] };
    if( segment == nullptr ) { return false; }
    Point = ( Code > 0 ? segment->FastGetPoint_0() : segment->FastGetPoint_1() );
    Direction = ( Code > 0 ? segment->FastGetPoint( 0.05 ) : segment->FastGetPoint( 0.95 ) ) - Point;
    return true;
}

// whether the way of specified code starts where an axle gets on the crossroads, at the Joint
bool cross_starts_at( TTrack const &Cross, int const Code, glm::dvec3 const &Joint ) {

    glm::dvec3 point;
    glm::dvec3 direction;
    return cross_start( Cross, Code, point, direction ) && glm::distance( point, Joint ) < cross_reach;
}

// how far from the Joint the nearest of the ways starts, cross_reach if it's farther than that
double cross_nearest( TTrack const &Cross, glm::dvec3 const &Joint ) {

    auto nearest { cross_reach };
    for( int way = 1; way <= cross_count( Cross ); ++way ) {
        for( auto const code : { way, -way } ) {
            glm::dvec3 point;
            glm::dvec3 direction;
            if( cross_start( Cross, code, point, direction ) ) {
                nearest = std::min( nearest, glm::distance( point, Joint ) );
            }
        }
    }
    return nearest;
}

// the code of the way leading the most straight on for an axle which gets on at the Joint going the Incoming way, of the ways
// which start there, about as close to it as the Nearest one
std::optional<int> cross_straightest( TTrack const &Cross, glm::dvec3 const &Joint, glm::dvec3 const &Incoming, double const Nearest ) {

    std::optional<int> result;
    auto straightest { -2.0 };
    for( int way = 1; way <= cross_count( Cross ); ++way ) {
        for( auto const code : { way, -way } ) {
            glm::dvec3 point;
            glm::dvec3 direction;
            if( false == cross_start( Cross, code, point, direction )
             || glm::distance( point, Joint ) > Nearest + 0.05 ) {
                continue;
            }
            auto const straight {
                glm::length2( Incoming ) > 0.0 && glm::length2( direction ) > 0.0 ?
                    glm::dot( glm::normalize( Incoming ), glm::normalize( direction ) ) :
                    -1.0 };
            if( straight > straightest ) {
                straightest = straight;
                result = code;
            }
        }
    }
    return result;
}

} // namespace

TTrackFollower::~TTrackFollower() = default;

bool TTrackFollower::Init(TTrack *pTrack, TDynamicObject *NewOwner, double fDir)
{
    fDirection = fDir;
    Owner = NewOwner;
    // the axle is put on the track, it doesn't come from the one it was on before
    pCurrentSegment = nullptr;
    SetCurrentTrack(pTrack, 0);
    iEventFlag = 3; // na torze startowym również wykonać eventy 1/2
    iEventallFlag = 3;
    if (pCurrentSegment) // && (pCurrentSegment->GetLength()<fFirstDistance))
        return false;
    return true;
}

void TTrackFollower::Detach()
{
    pCurrentTrack = nullptr;
    m_countedin = false;
    pCurrentSegment = nullptr;
    iSegment = 0;
    iPath = -1;
    m_paths.clear();
    m_facingentry = nullptr;
}

void TTrackFollower::Reset()
{
	fCurrentDistance = 0.0;
	fDirection = 1.0;
}

void TTrackFollower::CountOut()
{
    if( pCurrentTrack != nullptr && m_countedin ) {
        pCurrentTrack->AxleCounter( -1, Owner );
    }
    m_countedin = false;
}

TTrack *TTrackFollower::TakeFacingEntry()
{
    auto *const entry { m_facingentry };
    m_facingentry = nullptr;
    return entry;
}

int TTrackFollower::LeavingPath() const
{
    if( pCurrentTrack == nullptr || pCurrentTrack->eType != tt_Switch || pCurrentTrack->SwitchExtension == nullptr ) {
        return -1;
    }
    return switch_fork::leaving_path( iPath, pCurrentTrack->SwitchExtension->CurrentIndex );
}

int TTrackFollower::JoinedEnd(int const End) const
{
    // the axle is on a track here (SetCurrentTrack() leaves it)
    auto const &track { *pCurrentTrack };
    if( track.eType == tt_Switch && track.SwitchExtension != nullptr ) {
        if( auto const path { switch_fork::leaving_path( iPath, track.SwitchExtension->CurrentIndex ) }; path >= 0 ) {
            // the switch was thrown under the axle: the end of its own way is joined to the next track
            return End ? track.SwitchExtension->iNextDirection[ path ] : track.SwitchExtension->iPrevDirection[ path ];
        }
    }
    return End ? track.iNextDirection : track.iPrevDirection;
}

TTrackFollower::SwitchEntry TTrackFollower::EnterSwitch( TTrack &Switch, int const End )
{
    if( pCurrentTrack == nullptr ) { return {}; }

    int const i = JoinedEnd( End );
    if( i > 0 && probe ) { return { false, i >> 1 }; }
    if( i > 0 ) { // jeżeli wjazd z ostrza
        Switch.SwitchForced( i >> 1, Owner ); // to przełożenie zwrotnicy - rozprucie!
        return {};
    }
    return { true, -1 }; // from the points: the way the switch is set to
}

void TTrackFollower::EnterCross( TTrack &Cross, int const End )
{
    iSegment = Owner->RouteWish(&Cross); // nr segmentu został ustalony podczas skanowania
    // Ra 2014-08: aby ustalić dalszą trasę, należy zapytać AI - trasa jest ustalana podczas
    // skanowania
    // Ra 15-01: zapytanie AI nie wybiera segmentu - kolejny skanujący może przestawić
    // pTrack->CrossSegment(end?pCurrentTrack->iNextDirection:pCurrentTrack->iPrevDirection,i);
    // //ustawienie właściwego wskaźnika
    // powinno zwracać kierunek do zapamiętania, bo segmenty mogą mieć różny kierunek
    // if fDirection=(iSegment>0)?1.0:-1.0; //kierunek na tym segmencie jest ustalany
    // bezpośrednio
    if (iSegment == 0)
    { // to jest błędna sytuacja - generuje pętle zawracające za skrzyżowaniem - ustalić,
        // kiedy powstaje!
        iSegment = 1; // doraźna poprawka
    }
    // the way has to start where the axle gets on. the one the driver picked may not: the driver may have looked
    // again since the other axle got on, the vehicle may have no driver of its own, or it may be going backwards
    iSegment = CrossEntry( Cross, iSegment, End );
    if ((End ? iSegment : -iSegment) < 0)
        fDirection = -fDirection; // wtórna zmiana
    if( false == probe )
        Cross.SwitchForced(abs(iSegment) - 1, nullptr); // wybór zapamiętanego segmentu
}

void TTrackFollower::KeepWay( SwitchEntry const &Entry )
{
    if( probe && pCurrentTrack != nullptr && pCurrentTrack->SwitchExtension != nullptr ) {
        // a probe goes the way an axle would, without the track thrown for it
        auto const way { pCurrentTrack->eType == tt_Cross ? std::abs( iSegment ) - 1 : Entry.trailed };
        if( way >= 0 && way < 6 && pCurrentTrack->SwitchExtension->Segments[ way ] != nullptr ) {
            pCurrentSegment = pCurrentTrack->SwitchExtension->Segments[ way ];
        }
    }
    // on a switch the axle keeps to the way it ran onto: a throw under it doesn't move it to the other one
    iPath = -1;
    if( pCurrentTrack != nullptr && pCurrentTrack->eType == tt_Switch && pCurrentTrack->SwitchExtension != nullptr ) {
        iPath = ( Entry.trailed >= 0 ? ( Entry.trailed & 1 ) : ( pCurrentTrack->SwitchExtension->CurrentIndex & 1 ) );
        m_paths.record( pCurrentTrack, iPath );
        if( Entry.facing ) {
            m_facingentry = pCurrentTrack;
        }
    }
}

TTrack * TTrackFollower::SetCurrentTrack(TTrack *pTrack, int end)
{ // przejechanie na inny odcinkek toru, z ewentualnym rozpruciem
    if( pTrack == nullptr && probe ) {
        // where its tracks end, a probe stops
        return nullptr;
    }
    SwitchEntry entry;
    if( pTrack != nullptr && pTrack->eType == tt_Switch ) { // jeśli zwrotnica, to przekładamy ją, aby uzyskać dobry segment
        entry = EnterSwitch( *pTrack, end );
    }
    else if( pTrack != nullptr && pTrack->eType == tt_Cross ) { // skrzyżowanie trzeba tymczasowo przełączyć, aby wjechać na właściwy tor
        EnterCross( *pTrack, end );
    }
    if (!pTrack) {
        // gdy nie ma toru w kierunku jazdy tworzenie toru wykolejącego na przedłużeniu pCurrentTrack
        pTrack = pCurrentTrack->NullCreate(end);
        if (!end) // jeśli dodana od strony zero, to zmiana kierunku
            fDirection = -fDirection; // wtórna zmiana
    }
    else if( false == probe )
    { // najpierw +1, później -1, aby odcinek izolowany wspólny dla tych torów nie wykrył zera
        pTrack->AxleCounter(+1, Owner); // zajęcie nowego toru
        CountOut(); // opuszczenie tamtego toru
        m_countedin = true;
    }
    pCurrentTrack = pTrack;
    pCurrentSegment = pCurrentTrack != nullptr ? pCurrentTrack->CurrentSegment() : nullptr;
    KeepWay( entry );
    if (!pCurrentTrack)
        Error(Owner->physics->Name + " at NULL track");
    return pCurrentTrack;
};

// the way (its code) another axle of the vehicle, or of a vehicle coupled to it, took across the crossroads (Cross), if it starts
// where the axle gets on it, at the Joint; 0 if there's none
int TTrackFollower::CrossingWay( TTrack const &Cross, glm::dvec3 const &Joint ) const {

    for( auto const *vehicle : { Owner, Owner->Prev(), Owner->Next() } ) {
        if( vehicle == nullptr ) { continue; }
        for( auto const *axle : { &vehicle->Axle0, &vehicle->Axle1 } ) {
            if( axle == this || axle->pCurrentTrack != &Cross || axle->iSegment == 0 ) { continue; }
            if( cross_starts_at( Cross, axle->iSegment, Joint ) ) { return axle->iSegment; }
            // a vehicle going back over the crossroads gets on the way at its other end
            if( cross_starts_at( Cross, -axle->iSegment, Joint ) ) { return -axle->iSegment; }
        }
    }
    return 0;
}

// picks the way across the crossroads (Cross) for the axle which gets on it by specified end of the path it's on. it's the way
// taken by another axle of the vehicle, or of a vehicle coupled to it, which is on the crossroads already; or the one the driver
// picked (Wish); or, if neither starts where the axle gets on, the one leading the most straight on of the ways which start there
int TTrackFollower::CrossEntry( TTrack const &Cross, int const Wish, int const End ) const {

    if( pCurrentSegment == nullptr || Cross.SwitchExtension == nullptr ) { return Wish; }

    auto const joint { End ? pCurrentSegment->FastGetPoint_1() : pCurrentSegment->FastGetPoint_0() };

    if( Owner != nullptr ) {
        if( auto const way { CrossingWay( Cross, joint ) }; way != 0 ) { return way; }
    }
    if( cross_starts_at( Cross, Wish, joint ) ) { return Wish; }

    auto const incoming { joint - ( End ? pCurrentSegment->FastGetPoint( 0.95 ) : pCurrentSegment->FastGetPoint( 0.05 ) ) };
    auto const nearest { cross_nearest( Cross, joint ) };
    if( nearest >= cross_reach ) {
        // no way starts there, the crossroads isn't joined with the path; it's left the way it was
        return Wish;
    }
    return cross_straightest( Cross, joint, incoming, nearest ).value_or( Wish );
}

// tylko dla jednego członu: true if the vehicle carries the driver of its consist
bool TTrackFollower::CarriesDriver() const {

    return Owner->Mechanik != nullptr
        && Owner->Mechanik->primary();
}

// which of the events of type 1/2 the axle going by the Distance along its track sets off: these of the start of the track (below 0),
// of its end (above 0) or none (0). only moving vehicles activate events type 1/2
int TTrackFollower::EventFilter( double const Distance, bool const Primary ) const {

    if( false == Primary ) { return 0; } // only primary axle activates events type 1/2
    if( Owner->ctOwner == nullptr ) {
        // loose vehicle has no means to determine 'intended' direction so the filter does effectively nothing in such case
        return Distance > 0 ? 1 : -1;
    }
    return ( fDirection > 0 ? 1 : -1 ) * Owner->ctOwner->Direction() * ( Owner->ctOwner->Vehicle()->DirectionGet() == Owner->DirectionGet() ? 1 : -1 );
}

// queues the events of the Kind (1, 2) of the current track, unless the axle set them off already
void TTrackFollower::QueuePassingEvents( int const Kind ) {

    // zawsze zeruje flagę sprawdzenia, jak mechanik dosiądzie, to się nie wykona
    if( SetFlag( iEventFlag, -Kind ) && CarriesDriver() ) {
        // McZapkie-280503: wyzwalanie event tylko dla pojazdow z obsada
        pCurrentTrack->QueueEvents( Kind == 1 ? pCurrentTrack->m_events1 : pCurrentTrack->m_events2, Owner );
    }
    // sprawdza i zeruje na przyszłość, true jeśli zmieni z 2 na 0
    if( SetFlag( iEventallFlag, -Kind ) ) {
        // McZapkie-280503: wyzwalanie eventall dla wszystkich pojazdow
        pCurrentTrack->QueueEvents( Kind == 1 ? pCurrentTrack->m_events1all : pCurrentTrack->m_events2all, Owner );
    }
}

// queues the events of the current track the axle going by the Distance along it sets off
// TODO: refactor following block as track method
void TTrackFollower::QueueTrackEvents( double const Distance, bool const Moving, bool const Primary ) {

    if( false == Moving ) {
        //McZapkie-140602: wyzwalanie zdarzenia gdy pojazd stoi
        if( CarriesDriver() ) {
            pCurrentTrack->QueueEvents( pCurrentTrack->m_events0, Owner );
        }
        pCurrentTrack->QueueEvents( pCurrentTrack->m_events0all, Owner );
        return;
    }

    int const eventfilter { EventFilter( Distance, Primary ) };

    if( Distance < 0 && eventfilter < 0 ) {
        QueuePassingEvents( 1 ); // event1, eventall1
    }
    else if( Distance > 0 && eventfilter > 0 ) {
        QueuePassingEvents( 2 ); // event2, eventall2
    }
}

// puts the axle at the Distance along the track it stays on
bool TTrackFollower::StayOnTrack( double const Distance, bool const Primary ) {

    if( Primary )
    { // tylko gdy początkowe ustawienie, dodajemy eventy stania do kolejki
        if (Owner->physics->CabOccupied() != 0) {

            pCurrentTrack->QueueEvents( pCurrentTrack->m_events1, Owner, -1.0 );
            pCurrentTrack->QueueEvents( pCurrentTrack->m_events2, Owner, -1.0 );
        }
        pCurrentTrack->QueueEvents( pCurrentTrack->m_events1all, Owner, -1.0 );
        pCurrentTrack->QueueEvents( pCurrentTrack->m_events2all, Owner, -1.0 );
    }
    fCurrentDistance = Distance;
    return ComputatePosition(); // przeliczenie XYZ, true o ile nie wyjechał na NULL
}

// takes the axle over the End (0, 1) of its path onto the next track. Distance: how far past the end the axle goes, along the path
// it leaves; how far it goes along the new one after the call
// returns: false if there's no such track, or it takes the vehicle off the tracks
bool TTrackFollower::ChangeTrack( double &Distance, int const End, bool const Primary ) {

    if( track_run_off::last( *pCurrentTrack ) && End != 0 ) {
        // ran away far past the end of the tracks: nothing more is made for it, the vehicle goes off the scenery
        return false;
    }
    auto const handover { Primary && pCurrentTrack->CheckDynamicObject( Owner ) }; // czy przemieścić pojazd na inny tor
    if( handover ) {
        // tylko główna oś przenosi pojazd do innego toru
        // zdejmujemy pojazd z dotychczasowego toru
        Owner->MyTrack->RemoveDynamicObject( Owner );
    }
    auto const direction { fDirection }; // zapamiętany kierunek do sprawdzenia, czy się zmienił
    auto const side { End != 0 ? 1 : -1 };
    // ustawia fDirection
    if( auto *const next {
            pCurrentTrack->eType == tt_Cross ?
                // by the end the axle goes over: one going back leaves the crossroads by the end it got on it, against its way
                pCurrentTrack->Connected( side * std::abs( iSegment ), fDirection ) :
                pCurrentTrack->Connected( side, fDirection, LeavingPath() ) };
        SetCurrentTrack( next, End ) == nullptr ) { return false; } // wyjście z błędem

    auto const turned { direction != fDirection }; // gdy zmiana kierunku toru (Point1->Point1, Point2->Point2)
    if( turned ) {
        Distance = -Distance;
    }
    fCurrentDistance = ( turned == ( End != 0 ) ) ? pCurrentSegment->GetLength() : 0;
    if( false == handover ) { return true; }

    // jak główna oś, to dodanie pojazdu do nowego toru
    pCurrentTrack->AddDynamicObject( Owner );
    if( track_run_off::last( *pCurrentTrack ) ) {
        ErrorLog( "Bad driving: " + Owner->name() + " ran away past the end of the tracks and is taken off the scenery" );
    }
    iEventFlag = 3; // McZapkie-020602: umozliwienie uruchamiania event1,2 po zmianie toru
    iEventallFlag = 3; // McZapkie-280503: jw, dla eventall1,2
    return Owner->MyTrack != nullptr;
}

bool TTrackFollower::Move(double fDistance, bool bPrimary)
{ // przesuwanie wózka po torach o odległość (fDistance), z wyzwoleniem eventów
    // bPrimary=true - jest pierwszą osią w pojeździe, czyli generuje eventy i przepisuje pojazd
    // Ra: zwraca false, jeśli pojazd ma być usunięty
    auto const ismoving { /* ( std::abs( fDistance ) > 0.01 ) && */ ( Owner->GetVelocity() > 0.01 ) };
    fDistance *= fDirection; // dystans mnożnony przez kierunek
    while( pCurrentTrack != nullptr ) // pętla wychodzi, gdy przesunięcie wyjdzie zerowe
    { // pętla przesuwająca wózek przez kolejne tory, aż do trafienia w jakiś
        if( pCurrentTrack->m_events && false == probe ) { // sumaryczna informacja o eventach
            // omijamy cały ten blok, gdy tor nie ma on żadnych eventów (większość nie ma)
            QueueTrackEvents( fDistance, ismoving, bPrimary );
        }
        if (!pCurrentSegment) // jeżeli nie ma powiązanego segmentu toru?
            return false;
        double const s { fCurrentDistance + fDistance }; // doliczenie przesunięcia
        if( passages != nullptr ) {
            passages->push_back( { pCurrentTrack, fCurrentDistance, std::clamp( s, 0.0, pCurrentSegment->GetLength() ) } );
        }
        // Ra: W Point2 toru może znajdować się "dziura", która zamieni energię kinetyczną
        // ruchu wzdłużnego na energię potencjalną, zamieniającą się potem na energię
        // sprężystości na amortyzatorach. Należałoby we wpisie toru umieścić współczynnik
        // podziału energii kinetycznej.
        // Współczynnik normalnie 1, z dziurą np. 0.99, a -1 będzie oznaczało 100% odbicia (kozioł).
        // Albo w postaci kąta: normalnie 0°, a 180° oznacza 100% odbicia (cosinus powyższego).
        if (s < 0)
        { // jeśli przekroczenie toru od strony Point1
            fDistance = s;
            if( false == ChangeTrack( fDistance, 0, bPrimary ) )
                return false;
        }
        else if (s > pCurrentSegment->GetLength())
        { // jeśli przekroczenie toru od strony Point2
            fDistance = s - pCurrentSegment->GetLength();
            if( false == ChangeTrack( fDistance, 1, bPrimary ) )
                return false;
        }
        else
        { // gdy zostaje na tym samym torze (przesuwanie już nie zmienia toru)
            return StayOnTrack( s, bPrimary );
        }
    }
    return false; // nie ma toru, to nie ma przesuwania
};

path_move::Axle TTrackFollower::PathState( bool const Events ) const {

    path_move::Axle state;
    state.track = ( pCurrentTrack != nullptr );
    state.segment = ( pCurrentSegment != nullptr );
    state.facingEntry = ( m_facingentry != nullptr );
    // the events are looked up only when they count (path_move::Stays())
    state.events = Events && state.track && state.segment && ( false == state.facingEntry ) && pCurrentTrack->has_events();
    state.distance = fCurrentDistance;
    state.direction = fDirection;
    state.length = state.segment ? pCurrentSegment->GetLength() : 0.0;
    return state;
}

bool TTrackFollower::StaysOnPath( double const Distance ) const {

    return path_move::Stays( PathState( true ), Distance );
}

bool TTrackFollower::LeavesPath( double const Distance ) const {

    return path_move::Leaves( PathState( false ), Distance );
}

void TTrackFollower::MoveOnPath( double const Distance ) {

    // Move() with no events to queue and no track to change: the place on the path, and in the world
    fCurrentDistance = path_move::End( fCurrentDistance, Distance, fDirection );
    ComputatePosition();
}

int TTrackFollower::Path() const {

    if( pCurrentTrack == nullptr || pCurrentTrack->SwitchExtension == nullptr ) { return 0; }
    if( pCurrentTrack->eType == tt_Cross ) { return iSegment; }
    if( pCurrentTrack->eType == tt_Switch ) { return pCurrentSegment == pCurrentTrack->SwitchExtension->Segments[ 1 ] ? 1 : 0; }
    return 0;
}

bool TTrackFollower::Place( TTrack *Track, int const Path, double const Distance, double const Direction, int const Eventflags, int const Eventallflags ) {

    if( Track == nullptr ) { return false; }
    // the path of a switch the axle stands on may be other than the one the switch is set to, a crossing has several
    auto segment { Track->CurrentSegment() };
    auto crossingsegment { 0 };
    if( Track->SwitchExtension != nullptr && ( Track->eType == tt_Switch || Track->eType == tt_Cross ) ) {
        auto const index { Track->eType == tt_Switch ? ( Path & 1 ) : std::abs( Path ) - 1 };
        if( index >= 0 && index < 6 && Track->SwitchExtension->Segments[ index ] != nullptr ) {
            segment = Track->SwitchExtension->Segments[ index ];
            crossingsegment = ( Track->eType == tt_Cross ? Path : 0 );
        }
    }
    if( segment == nullptr ) { return false; }

    if( false == probe && ( Track != pCurrentTrack || false == m_countedin ) ) {
        // najpierw +1, później -1, as in SetCurrentTrack()
        Track->AxleCounter( +1, Owner );
        CountOut();
        m_countedin = true;
    }
    pCurrentTrack = Track;
    pCurrentSegment = segment;
    iSegment = crossingsegment;
    // the way of a switch the axle keeps whichever way it's thrown, as SetCurrentTrack() sets it: the one it stands on.
    // it ran onto no switch from its points that its vehicle has yet to look at
    iPath = -1;
    if( Track->eType == tt_Switch && Track->SwitchExtension != nullptr ) {
        iPath = ( segment == Track->SwitchExtension->Segments[ 1 ] ? 1 : 0 );
    }
    m_facingentry = nullptr;
    fDirection = ( Direction < 0.0 ? -1.0 : 1.0 );
    fCurrentDistance = std::clamp( Distance, 0.0, pCurrentSegment->GetLength() );
    iEventFlag = Eventflags;
    iEventallFlag = Eventallflags;
    return ComputatePosition();
}

double TTrackFollower::RailPhase( double const Offset ) const {

    return pCurrentTrack != nullptr ? pCurrentTrack->joint_phase( fCurrentDistance + fDirection * Offset ) : -1.0;
}

glm::dvec3 TTrackFollower::UnevenBend() {

    if( pCurrentSegment == nullptr || false == pCurrentSegment->uneven() ) { return glm::dvec3 { 0.0 }; }
    // most vehicles of a scenery stand. the editor changes the tracks in ways of its own, but there's none in a test run; the threads of
    // physics.parallelupdate may read a value not settled yet (TTrack::read_only_scope), and a view changes what is read
    if( false == Global.test.enabled || Global.physics_parallelupdate || world_geometry::current_view() != nullptr ) {
        return pCurrentSegment->uneven_bend( fCurrentDistance );
    }
    if( std::array<std::uint64_t, 4> const stamp { static_cast<std::uint64_t>( TTrack::layout_stamp() ), TTrack::change_stamp(), basic_event::runs(), TSegment::revision() };
        m_bend.segment != pCurrentSegment.get() || m_bend.distance != fCurrentDistance || m_bend.stamp != stamp ) {
        m_bend = { pCurrentSegment.get(), fCurrentDistance, stamp, pCurrentSegment->uneven_bend( fCurrentDistance ) };
    }
    return m_bend.value;
}

double TTrackFollower::BuckleCurvature( double const Base ) const {

    return pCurrentTrack != nullptr ? pCurrentTrack->buckle_curvature( fCurrentDistance, Base ) : 0.0;
}

glm::dvec3 TTrackFollower::PathDirection( double const Reach ) const {

    if( pCurrentSegment == nullptr ) {
        return glm::dvec3 { 0.0 };
    }
    auto const length { pCurrentSegment->GetLength() };
    glm::dvec3 ahead;
    glm::dvec3 behind;
    glm::vec3 rotation;
    pCurrentSegment->RaPositionGet( std::clamp( fCurrentDistance + Reach, 0.0, length ), ahead, rotation );
    pCurrentSegment->RaPositionGet( std::clamp( fCurrentDistance - Reach, 0.0, length ), behind, rotation );
    if( auto const &body { world_geometry::current_body() }; body.curved() ) {
        // level against the vertical at the axle: a track along the y of the world has no direction in its (x, z)
        auto const up { body.up( pPosition ) };
        auto level { ( ahead - behind ) * fDirection };
        level -= glm::dot( level, up ) * up;
        auto const size { glm::length( level ) };
        return size > 1e-6 ? level / size : glm::dvec3 { 0.0 };
    }
    glm::dvec3 const direction { ( ahead.x - behind.x ) * fDirection, 0.0, ( ahead.z - behind.z ) * fDirection };
    auto const size { glm::length( direction ) };
    return size > 1e-6 ? direction / size : glm::dvec3 { 0.0 };
}

bool TTrackFollower::ComputatePosition()
{ // ustalenie współrzędnych XYZ
    if (pCurrentSegment) // o ile jest tor
    {
        pCurrentSegment->RaPositionGet(fCurrentDistance, pPosition, vAngles);
        if (fDirection < 0) // kąty zależą jeszcze od zwrotu na torze
        { // kąty są w przedziale <-π;π>
            vAngles.x = -vAngles.x; // przechyłka jest w przecinwą stronę
            vAngles.y = -vAngles.y; // pochylenie jest w przecinwą stronę
            vAngles.z = static_cast<float>(
                vAngles.z + ( vAngles.z >= std::numbers::pi ? -std::numbers::pi : std::numbers::pi ) ); // ale kierunek w planie jest obrócony o 180°
        }
        if (fOffsetH != 0.0)
        { // jeśli przesunięcie względem osi toru, to je doliczyć
        }
        return true;
    }
    return false;
}
