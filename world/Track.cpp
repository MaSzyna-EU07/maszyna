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

#include "vehicle/dynamic/sceneryground.h"
#include "world/Track.h"
#include "world/crossways.h"
#include "world/trackrunoff.h"
#include "world/roadendloop.h"
#include <algorithm>
#include <iterator>
#include "world/worldgeometry.h"
#include "world/TrackRails.h"
#include "world/TrackCheck.h"
#include "world/TrackReading.h"
#include "world/RailProfileFile.h"
#include "world/SunkenTrackBed.h"
#include "world/SunkenTrackRoads.h"
#include "world/RoadCrossing.h"
#include "world/SleeperWorker.h"
#include "world/switchjoints.h"
#include "world/switchside.h"
#include "simulation/simulation.h"
#include "simulation/simulationenvironment.h"
#include "scene/scene.h"
#include "utilities/Globals.h"
#include "world/Event.h"
#include "world/MemCell.h"
#include "input/messaging.h"
#include "vehicle/DynObj.h"
#include "vehicle/Driver.h"
#include "model/AnimModel.h"
#include "model/MdlMngr.h"
#include "model/Model3d.h"
#include "utilities/Timer.h"
#include "utilities/Logs.h"
#include "rendering/renderer.h"
#include "world/worldview.h"
#include <array>
#include "physics/vehicle.h"

#include <format>
#include <string_view>

// 101206 Ra: trapezoidalne drogi i tory
// 110720 Ra: rozprucie zwrotnicy i odcinki izolowane

static float const fMaxOffset = 0.1f; // double(0.1f)==0.100000001490116
std::array<int, 4> const iLewo4 = {5, 3, 4, 6}; // segmenty (1..6) do skręcania w lewo
std::array<int, 4> const iPrawo4 = {-4, -6, -3, -5}; // segmenty (1..6) do skręcania w prawo
std::array<int, 4> const iProsto4 = {1, -1, 2, -2}; // segmenty (1..6) do jazdy prosto
std::array<int, 4> const iLewo3 = {1, 3, 2, 1}; // segmenty do skręcania w lewo
std::array<int, 4> const iPrawo3 = {-2, -1, -3, -2}; // segmenty do skręcania w prawo
std::array<int, 4> const iProsto3 = {1, -1, 2, 1}; // segmenty do jazdy prosto
TIsolated *TIsolated::pRoot = nullptr;

namespace {

using world_geometry::raise;

// a part of a switch path, shaped like the path itself: heights on the rail heads, straights made of their own points
void init_switch_piece( TSegment &Segment, segment_data const &Piece, bool const Rail ) {

    auto p1 { Piece.points[ segment_data::point::start ] };
    auto cp1 { Piece.points[ segment_data::point::control1 ] };
    auto cp2 { Piece.points[ segment_data::point::control2 ] };
    auto p2 { Piece.points[ segment_data::point::end ] };
    if( Rail ) {
        raise( p1, 0.18 );
        raise( p2, 0.18 );
    }
    // one with its radius given is a curve however gently it bends, as a short path bent with the curve it's laid into
    if( Piece.radius == 0.f
     && ( glm::length2( ( p1 + p1 + p2 ) / 3.0 - p1 - cp1 ) < sq( 0.02 )
       || glm::length2( ( p1 + p2 + p2 ) / 3.0 - p2 - cp2 ) < sq( 0.02 ) ) ) {
        cp2 = glm::dvec3( 0, 0, 0 );
        cp1 = cp2;
    }
    auto const straight { cp1 == glm::dvec3() && cp2 == glm::dvec3() };
    auto segsize { 10.0 };
    if( Piece.radius != 0.f ) {
        segsize = std::clamp( std::abs( Piece.radius ) * ( 0.02 / Global.SplineFidelity ), 2.0 / Global.SplineFidelity, 10.0 / Global.SplineFidelity );
    }
    else if( false == straight ) {
        segsize = std::clamp( glm::length( p1 - p2 ) * 0.1, 2.0 / Global.SplineFidelity, 10.0 / Global.SplineFidelity );
    }
    if( straight ) {
        Segment.Init( p1, p2, segsize, Piece.rolls[ 0 ], Piece.rolls[ 1 ] );
    }
    else {
        Segment.Init( p1, p1 + cp1, p2 + cp2, p2, segsize, Piece.rolls[ 0 ], Piece.rolls[ 1 ] );
    }
}

// a path of the switch made of the pieces given for it, where they join its ends and one another; the path as given where they don't
void chain_switch_pieces( TTrack &Track, std::size_t const Index ) {

    auto const &pieces { Track.m_paths[ Index ].pieces };
    if( pieces.empty() ) {
        return;
    }
    auto joined {
        glm::distance( pieces.front().points[ segment_data::point::start ], Track.m_paths[ Index ].points[ segment_data::point::start ] ) < 0.02
     && glm::distance( pieces.back().points[ segment_data::point::end ], Track.m_paths[ Index ].points[ segment_data::point::end ] ) < 0.02 };
    for( std::size_t piece = 1; piece < pieces.size(); ++piece ) {
        joined = joined && glm::distance( pieces[ piece - 1 ].points[ segment_data::point::end ], pieces[ piece ].points[ segment_data::point::start ] ) < 0.02;
    }
    if( false == joined ) {
        ErrorLog( std::format( "Bad track: pieces of path {} of switch \"{}\" don't join its ends, the path is used instead", Index + 1, Track.m_name ) );
        return;
    }
    auto const texheight { Track.fTexHeight1 };
    auto const texheightoffset { Track.fTexHeightOffset };
    std::vector<std::shared_ptr<TSegment>> chain;
    for( auto const &piece : pieces ) {
        chain.emplace_back( std::make_shared<TSegment>( &Track ) );
        init_switch_piece( *chain.back(), piece, ( Track.iCategoryFlag & 1 ) != 0 );
    }
    Track.fTexHeight1 = texheight;
    Track.fTexHeightOffset = texheightoffset;
    Track.SwitchExtension->Segments[ Index ]->InitChain( std::move( chain ) );
}

// the word of the scenery for the surroundings of a track
char const *environment_word( TEnvironmentType const Environment ) {

    switch( Environment ) {
        case e_flat: return "flat";
        case e_bridge: return "bridge";
        case e_tunnel: return "tunnel";
        case e_bank: return "bank";
        case e_canyon: return "canyon";
        case e_mountains: return "mountains";
        default: return "none";
    }
}

} // namespace

TTrack::profiles_array TTrack::m_profiles;
TTrack::profiles_map TTrack::m_profilesmap;
bool TTrack::m_anycoverable { false };
bool TTrack::m_anysunken { false };
int TTrack::s_layoutstamp { 0 };
std::uint64_t TTrack::s_changestamp { 0 };

TSwitchExtension::TSwitchExtension(TTrack *owner, int const what)
{ // na początku wszystko puste
    pNexts[0] = nullptr; // wskaźniki do kolejnych odcinków ruchu
    pNexts[1] = nullptr;
    pPrevs[0] = nullptr;
    pPrevs[1] = nullptr;
    fDesiredOffset = -fOffsetDelay;
    fOffset = fDesiredOffset;
    fOffset1 = fOffset; // położenie zasadnicze
    fOffset2 = 0.f; // w zasadniczym wewnętrzna iglica dolega
    Segments[0] = std::make_shared<TSegment>(owner); // z punktu 1 do 2
    Segments[1] = std::make_shared<TSegment>(owner); // z punktu 3 do 4 (1=3 dla zwrotnic; odwrócony dla skrzyżowań, ewentualnie 1=4)
    Segments[2] = what >= 3 ?
                      std::make_shared<TSegment>(owner) :
                      nullptr; // z punktu 2 do 4       skrzyżowanie od góry:      wersja "-1":
    Segments[3] = what >= 4 ?
                      std::make_shared<TSegment>(owner) :
					  nullptr; // z punktu 4 do 1              1       1=4 0 0=3
    Segments[4] = what >= 5 ?
                      std::make_shared<TSegment>(owner) :
					  nullptr; // z punktu 1 do 3            4 x 3   3 3 x 2   2
    Segments[5] = what >= 6 ?
                      std::make_shared<TSegment>(owner) :
                      nullptr; // z punktu 3 do 2              2       2            1       1
}
TSwitchExtension::~TSwitchExtension() = default;
TIsolated::TIsolated(std::string const &n, TIsolated *i) :
                                asName( n ),   pNext( i )
{
    // utworznie obwodu izolowanego. nothing to do here.
};

void TIsolated::DeleteAll() {

    while( pRoot ) {
        std::unique_ptr<TIsolated> const removed { pRoot };
        pRoot = removed->Next();
    }
}

TIsolated * TIsolated::Find(std::string const &n)
{ // znalezienie obiektu albo utworzenie nowego
    TIsolated *p = pRoot;
    while (p)
    { // jeśli się znajdzie, to podać wskaźnik
        if (p->asName == n)
            return p;
        p = p->pNext;
    }
    pRoot = new TIsolated(n, pRoot); // BUG: source of a memory leak
    return pRoot;
};

void
TIsolated::AssignEvents() {

    evBusy = simulation::Events.FindEvent( asName + ":busy" );
    evFree = simulation::Events.FindEvent( asName + ":free" );
    evInc = simulation::Events.FindEvent( asName + ":inc" );
    evDec = simulation::Events.FindEvent( asName + ":dec" );
}

namespace {

// no axle is left in the isolated section: its event, the word to the network and its memory cell
void section_freed( TIsolated const &section, TDynamicObject const *vehicle ) {

    // jeśli po zmianie nie ma żadnej osi na odcinku izolowanym
    if( section.evFree != nullptr ) {
        // a section left in the step it was entered in (a fast train, a consist going kinematically with physics.lod):
        // its busy event, which may have a delay, still waits in the queue. the free one goes behind it, so that a script
        // sees the section taken and then freed, not freed and then taken for good
        auto const queued { ( section.evBusy != nullptr ) && ( section.evBusy->m_inqueue > 0 ) };
        simulation::Events.AddToQuery( section.evFree, vehicle, queued ? QueueDelayBehind( section.evBusy->m_launchtime, Timer::GetTime() ) : 0.0 ); // dodanie zwolnienia do kolejki
    }
    if( Global.iMultiplayer ) // jeśli multiplayer
        multiplayer::WyslijString( section.asName, 10 ); // wysłanie pakietu o zwolnieniu
    if( section.pMemCell ) // w powiązanej komórce
        section.pMemCell->UpdateValues( "", 0, int( section.pMemCell->Value2() ) & ~0xFF,
        basic_event::flags::value2 ); //"zerujemy" ostatnią wartość
}

// the first axle came into the isolated section: its event, the word to the network and its memory cell
void section_taken( TIsolated const &section, TDynamicObject const *vehicle ) {

    if( section.evBusy )
        simulation::Events.AddToQuery( section.evBusy, vehicle ); // dodanie zajętości do kolejki
    if( Global.iMultiplayer ) // jeśli multiplayer
    {
        auto const *owner = vehicle->Mechanik != nullptr && vehicle->Mechanik->primary() ? vehicle->Mechanik : vehicle->ctOwner;
        std::string textline;
        if( owner != nullptr && Global.bIsolatedTrainName ) {
            if( auto const trainname { Bezogonkow( owner->TrainName(), true ) }; trainname != "none" ) {
                textline = ":" + trainname;
            }
        }
        multiplayer::WyslijString( section.asName + textline, 11 ); // wysłanie pakietu o zajęciu
    }
    if( section.pMemCell ) // w powiązanej komórce
        section.pMemCell->UpdateValues( "", 0, int( section.pMemCell->Value2() ) | 1, basic_event::flags::value2 ); // zmieniamy ostatnią wartość na nieparzystą
}

} // namespace

void TIsolated::Modify(int i, TDynamicObject *o)
{ // dodanie lub odjęcie osi
    if (iAxles)
    { // grupa zajęta
        iAxles += i;
        if (!iAxles)
            section_freed( *this, o );
    }
    else
    { // grupa była wolna
        iAxles += i;
        if (iAxles)
            section_taken( *this, o );
    }

	if (i > 0 && evInc)
		simulation::Events.AddToQuery(evInc, o);
	if (i < 0 && evDec)
		simulation::Events.AddToQuery(evDec, o);

    // pass the event to the parent
    if( pParent != nullptr ) {
        pParent->Modify( i, o );
    }
};

// tworzenie nowego odcinka ruchu
TTrack::TTrack( scene::node_data const &Nodedata ) : basic_node( Nodedata ) {
    // what's kept of the rails around goes once the track comes into the scenery with its rails (scene::basic_cell::insert())
}

TTrack::~TTrack()
{ // likwidacja odcinka
    // nothing is kept of a road or a river, but for the blades of a switch: they come and go with the scenery streamed
    if( ( iCategoryFlag & 15 ) == 1 || eType == tt_Switch ) {
        track_rails::forget();
    }
}

void TTrack::Init()
{ // tworzenie pomocniczych danych
    switch (eType)
    {
    case tt_Switch:
		SwitchExtension = std::make_shared<TSwitchExtension>( this, 2 ); // na wprost i na bok
        break;
    case tt_Cross: // tylko dla skrzyżowania dróg
		SwitchExtension = std::make_shared<TSwitchExtension>( this, 6 ); // 6 po³¹czeñ
        SwitchExtension->bPoints = false; // tablica punktów nie wypełniona
        SwitchExtension->iRoads = 4; // domyślnie 4
        break;
    case tt_Normal:
		Segment = std::make_shared<TSegment>( this );
        break;
    case tt_Table: // oba potrzebne
		SwitchExtension = std::make_shared<TSwitchExtension>( this, 1 ); // kopia oryginalnego toru
        Segment = std::make_shared<TSegment>(this);
        break;
    default:
        break;
    }
}

bool
TTrack::sort_by_material( TTrack const *Left, TTrack const *Right ) {

    return std::tie( Left->m_material1, Left->m_material2 ) < std::tie( Right->m_material1, Right->m_material2 );
}

namespace {

// the straight pieces of the Path near the End of a road (in the plan), on its level, added to the Rails: in the way of its loop
void add_rails( std::vector<road_end_loop::Rail> &Rails, TSegment const &Path, glm::dvec3 const &End ) {

    constexpr auto reach { road_end_loop::Fullreach + 3.0 * road_end_loop::Clearance }; // the loop goes aside too
    constexpr auto level { 4.0 }; // rails farther above or below go over or under the road
    auto const length { Path.GetLength() };
    auto start { world_geometry::plan_point( Path.FastGetPoint_0() ) };
    if( glm::distance( start, End ) > reach + length ) { return; }
    auto const pieces { std::max( 1, static_cast<int>( std::ceil( length / 10.0 ) ) ) };
    for( int i = 1; i <= pieces; ++i ) {
        auto const end { world_geometry::plan_point( i == pieces ? Path.FastGetPoint_1() : Path.FastGetPoint( static_cast<double>( i ) / pieces ) ) };
        if( std::abs( 0.5 * ( start.y + end.y ) - End.y ) < level ) {
            Rails.push_back( { { start.x, start.z }, { end.x, end.z } } );
        }
        start = end;
    }
}

// the same of all the ways of a Track, a switch has several
void add_rails( std::vector<road_end_loop::Rail> &Rails, TTrack const &Track, glm::dvec3 const &End ) {

    if( Track.eType == tt_Switch && Track.SwitchExtension != nullptr ) {
        for( auto const &path : Track.SwitchExtension->Segments ) {
            if( path != nullptr ) { add_rails( Rails, *path, End ); }
        }
    }
    else if( auto const path { Track.CurrentSegment() }; path != nullptr ) {
        add_rails( Rails, *path, End );
    }
}

// how far the loop at the End of a road going along Forward there may go, short of the rails (world/roadendloop.h)
double loop_reach( glm::dvec3 const &End, glm::dvec3 const &Forward ) {

    auto const end { world_geometry::plan_point( End ) };
    auto const way { world_geometry::plan_vector( Forward ) };
    glm::dvec2 const level { way.x, way.z };
    if( glm::length( level ) < 1e-6 ) { return road_end_loop::Fullreach; }
    std::vector<road_end_loop::Rail> rails;
    for( auto const *track : simulation::Paths.sequence() ) {
        // the rails of the scenery, not those made past the end of a track
        if( track != nullptr && ( track->iCategoryFlag & ( 15 | 0x80 ) ) == 1 ) { add_rails( rails, *track, end ); }
    }
    return road_end_loop::Reach( { end.x, end.z }, glm::normalize( level ), rails );
}

} // namespace

TTrack * TTrack::NullCreate(int dir)
{ // tworzenie toru wykolejającego od strony (dir), albo pętli dla samochodów
    TTrack *trk { nullptr };
    TTrack *trk2 { nullptr };
    scene::node_data nodedata;
    nodedata.name = "auto_null"; // track isn't visible so only name is needed
    trk = new TTrack( nodedata );
    trk->m_visible = false; // nie potrzeba pokazywać, zresztą i tak nie ma tekstur
    trk->iCategoryFlag = iCategoryFlag & 15 | 0x80; // taki sam typ plus informacja, że dodatkowy
    float r1;
    float r2;
    Segment->GetRolls(r1, r2); // pobranie przechyłek na początku toru
	glm::dvec3 p1;
	glm::dvec3 cv1;
	glm::dvec3 cv2;
	glm::dvec3 p2; // będziem tworzyć trajektorię lotu
    if (iCategoryFlag & 1)
    { // tylko dla kolei
        trk->iCategoryFlag = track_run_off::flags_past( *this ); // the last one in a row takes the vehicle away
        trk->iDamageFlag = 128; // wykolejenie
        trk->fVelocity = 0.0; // koniec jazdy
        trk->Init(); // utworzenie segmentu
        switch (dir)
        { //łączenie z nowym torem
        case 0:
            p1 = Segment->FastGetPoint_0();
			p2 = p1 - 450.0 * glm::normalize(Segment->GetDirection1());
            // bo prosty, kontrolne wyliczane przy zmiennej przechyłce
			trk->Segment->Init(p1, p2, 5, -glm::degrees(r1), 70.0);
            ConnectPrevPrev(trk, 0);
            break;
        case 1:
            p1 = Segment->FastGetPoint_1();
            p2 = p1 - 450.0 * glm::normalize(Segment->GetDirection2());
            // bo prosty, kontrolne wyliczane przy zmiennej przechyłce
			trk->Segment->Init(p1, p2, 5, glm::degrees(r2), 70.0);
            ConnectNextPrev(trk, 0);
            break;
        case 3: // na razie nie możliwe
            p1 = SwitchExtension->Segments[1]->FastGetPoint_1(); // koniec toru drugiego zwrotnicy
			p2 = p1 - 450.0 * glm::normalize(SwitchExtension->Segments[1]->GetDirection2()); // przedłużenie na wprost
			trk->Segment->Init(p1, p2, 5, glm::degrees(r2), 70.0); // bo prosty, kontrolne wyliczane przy zmiennej przechyłce
            ConnectNextPrev(trk, 0);
            SetConnections(1); // skopiowanie połączeń
            Switch(1); // bo się przełączy na 0, a to coś chce się przecież wykoleić na bok
            break; // do drugiego zwrotnicy... nie zadziała?
        default:
            break;
        }
    }
    else
    { // tworznie pętelki dla samochodów
        // 40 m ahead of the end of the road, less where the rails are in the way
        auto const forward { -glm::normalize( dir == 0 ? Segment->GetDirection1() : Segment->GetDirection2() ) };
        auto const reach { loop_reach( dir == 0 ? Segment->FastGetPoint_0() : Segment->FastGetPoint_1(), forward ) };
        trk->fVelocity = road_end_loop::Speed( reach ); // zawracanie powoli
        trk->fRadius = 0.5 * reach; // promień, aby się dodawało do tabelki prędkości i liczyło narastająco
        trk->Init(); // utworzenie segmentu
        trk2 = new TTrack( nodedata );
        trk2->iCategoryFlag =
            iCategoryFlag & 15 | 0x80; // taki sam typ plus informacja, że dodatkowy
        trk2->m_visible = false;
        trk2->fVelocity = trk->fVelocity; // zawracanie powoli
        trk2->fRadius = trk->fRadius; // promień, aby się dodawało do tabelki prędkości i liczyło narastająco
        trk2->Init(); // utworzenie segmentu
        trk->m_name = m_name + ":loopstart";
        trk2->m_name = m_name + ":loopfinish";
        switch (dir)
        { //łączenie z nowym torem
        case 0:
            p1 = Segment->FastGetPoint_0();
            cv1 = 0.5 * reach * forward; // pierwszy wektor kontrolny
            p2 = p1 + cv1 + cv1;
            // bo prosty, kontrolne wyliczane przy zmiennej przechyłce
			trk->Segment->Init(p1, p1 + cv1, p2 + world_geometry::quarter_turn(world_geometry::current_body(), p1, cv1, 1), p2, 2, -glm::degrees(r1), 0.0);
            ConnectPrevPrev(trk, 0);
            // bo prosty, kontrolne wyliczane przy zmiennej przechyłce
			trk2->Segment->Init(p1, p1 + cv1, p2 + world_geometry::quarter_turn(world_geometry::current_body(), p1, cv1, -1), p2, 2, -glm::degrees(r1), 0.0);
            trk2->iPrevDirection = 0; // zwrotnie do tego samego odcinka
            break;
        case 1:
            p1 = Segment->FastGetPoint_1();
            cv1 = 0.5 * reach * forward; // pierwszy wektor kontrolny
            p2 = p1 + cv1 + cv1;
            // bo prosty, kontrolne wyliczane przy zmiennej przechyłce
			trk->Segment->Init(p1, p1 + cv1, p2 + world_geometry::quarter_turn(world_geometry::current_body(), p1, cv1, 1), p2, 2, glm::degrees(r2), 0.0);
            ConnectNextPrev(trk, 0);
            // bo prosty, kontrolne wyliczane przy zmiennej przechyłce
			trk2->Segment->Init(p1, p1 + cv1, p2 + world_geometry::quarter_turn(world_geometry::current_body(), p1, cv1, -1), p2, 2, glm::degrees(r2), 0.0);
            trk2->iPrevDirection = 1; // zwrotnie do tego samego odcinka
            break;
        default:
            break;
        }
        trk2->trPrev = this;
        trk->ConnectNextNext(trk2, 1); // połączenie dwóch dodatkowych odcinków punktami 2
    }
    // trzeba jeszcze dodać do odpowiedniego segmentu, aby się renderowały z niego pojazdy
    trk->location( glm::dvec3{ 0.5 * ( p1 + p2 ) } ); //środek, aby się mogło wyświetlić
    // made on the run, not loaded with the scenery: no birth, so the tracks of a region loading later don't shift
    simulation::Paths.insert_unborn( trk );
    simulation::Region->insert( trk );
    if( trk2 ) {
        trk2->location( trk->location() ); // ten sam środek jest
        simulation::Paths.insert_unborn( trk2 );
        simulation::Region->insert( trk2 );
    }
    return trk;
};

void TTrack::ConnectPrevPrev(TTrack *pTrack, int typ)
{ //łączenie torów - Point1 własny do Point1 cudzego
    if (pTrack)
    { //(pTrack) może być zwrotnicą, a (this) tylko zwykłym odcinkiem
        ++s_layoutstamp;
        trPrev = pTrack;
        iPrevDirection = pTrack->eType == tt_Switch ? 0 : typ & 2;
        pTrack->trPrev = this;
        pTrack->iPrevDirection = 0;
    }
}
void TTrack::ConnectPrevNext(TTrack *pTrack, int typ)
{ //łaczenie torów - Point1 własny do Point2 cudzego
    if (pTrack)
    {
        ++s_layoutstamp;
        trPrev = pTrack;
        iPrevDirection = typ | 1; // 1:zwykły lub pierwszy zwrotnicy, 3:drugi zwrotnicy
        pTrack->trNext = this;
        pTrack->iNextDirection = 0;
        if (m_visible && pTrack->m_visible &&
            eType == tt_Normal && pTrack->eType == tt_Normal && // jeśli łączone są dwa normalne
            (fTrackWidth != pTrack->fTrackWidth || // Ra: jeśli kolejny ma inne wymiary
             fTexHeight1 != pTrack->fTexHeight1 ||
             fTexWidth != pTrack->fTexWidth || fTexSlope != pTrack->fTexSlope))
            pTrack->iTrapezoid |= 2; // to rysujemy potworka
    }
}
void TTrack::ConnectNextPrev(TTrack *pTrack, int typ)
{ //łaczenie torów - Point2 własny do Point1 cudzego
    if (pTrack)
    {
        ++s_layoutstamp;
        trNext = pTrack;
        iNextDirection = pTrack->eType == tt_Switch ? 0 : typ & 2;
        pTrack->trPrev = this;
        pTrack->iPrevDirection = 1;
        if (m_visible && pTrack->m_visible &&
            eType == tt_Normal && pTrack->eType == tt_Normal && // jeśli łączone są dwa normalne
            (fTrackWidth != pTrack->fTrackWidth || // Ra: jeśli kolejny ma inne wymiary
             fTexHeight1 != pTrack->fTexHeight1 ||
             fTexWidth != pTrack->fTexWidth || fTexSlope != pTrack->fTexSlope))
            iTrapezoid |= 2; // to rysujemy potworka
    }
}
void TTrack::ConnectNextNext(TTrack *pTrack, int typ)
{ //łaczenie torów - Point2 własny do Point2 cudzego
    if (pTrack)
    {
        ++s_layoutstamp;
        trNext = pTrack;
        iNextDirection = typ | 1; // 1:zwykły lub pierwszy zwrotnicy, 3:drugi zwrotnicy
        pTrack->trNext = this;
        pTrack->iNextDirection = 1;
    }
}

namespace {

TEnvironmentType environmentOf( std::string const &name ) {

    if( name == "flat" ) {
        return e_flat;
    }
    if( name == "mountains" || name == "mountain" ) {
        return e_mountains;
    }
    if( name == "canyon" ) {
        return e_canyon;
    }
    if( name == "tunnel" ) {
        return e_tunnel;
    }
    if( name == "bridge" ) {
        return e_bridge;
    }
    if( name == "bank" ) {
        return e_bank;
    }
    Error( "Unknown track environment: \"" + name + "\"" );
    return e_unknown;
}

// the material of the name, none for the word none. kept: the name, for the export
material_handle fetchMaterial( std::string name, std::string &kept ) {

    replace_slashes( name );
    kept = name != "none" ? name : std::string{};
    return name != "none" ? GfxRenderer->Fetch_Material( name ) : null_handle;
}

// the events an attribute adds to, null where it isn't one of an event
TTrack::event_sequence *eventsOf( TTrack &track, std::string_view const keyword ) {

    if( keyword == "event0" ) {
        return &track.m_events0;
    }
    if( keyword == "event1" ) {
        return &track.m_events1;
    }
    if( keyword == "event2" ) {
        return &track.m_events2;
    }
    if( keyword == "eventall0" ) {
        return &track.m_events0all;
    }
    if( keyword == "eventall1" ) {
        return &track.m_events1all;
    }
    if( keyword == "eventall2" ) {
        return &track.m_events2all;
    }
    return nullptr;
}

} // namespace

// the type of the track by the keyword of its kind
void TTrack::loadKind( track_reading::Statement const &statement ) {

    auto const &str { statement.kind }; // typ toru
    if (str == "normal")
    {
        eType = tt_Normal;
        iCategoryFlag = 1;
    }
    else if (str == "switch")
    {
        eType = tt_Switch;
        iCategoryFlag = 1;
    }
    else if (str == "turn" || str == "table")
    { // Ra: "turn" to jest obrotnica, "table" obrotnica, przesuwnica albo wywrotnica
        eType = tt_Table;
        iCategoryFlag = 1;
    }
    else if (str == "road")
    {
        eType = tt_Normal;
        iCategoryFlag = 2;
    }
    else if (str == "cross")
    { // Ra: to będzie skrzyżowanie dróg
        eType = tt_Cross;
        iCategoryFlag = 2;
    }
    else if (str == "river")
    {
        eType = tt_Normal;
        iCategoryFlag = 4;
    }
    else if (str == "tributary")
    {
        // dopływ: no path of it was ever made, the simulator falling over it as it loaded. a river of its first path now, the
        // second one kept and written back
        ErrorLog(std::format(R"(Bad track: tributary "{}" in file "{}" (line {}) is drawn and run on as a river of its first path)", m_name, statement.file, statement.line));
        eType = tt_Normal;
        iCategoryFlag = 4;
        m_tributary = true;
    }
    else
        eType = tt_Unknown; // left out by the loader
}

void TTrack::loadMaterials( track_reading::Statement const &statement ) {

    m_material1 = fetchMaterial( statement.material1, materialNames[0] ); // railtex
    fTexLength = statement.textureLength; // tex tile length
    if (fTexLength < 0.01)
        fTexLength = 4; // Ra: zabezpiecznie przed zawieszeniem
    m_material2 = fetchMaterial( statement.material2, materialNames[1] ); // sub || railtex
    fTexHeight1 = statement.textureHeight;
    fTexWidth = statement.textureWidth;
    fTexSlope = statement.textureSlope;

    if (iCategoryFlag & 4)
        fTexHeight1 = -fTexHeight1; // rzeki mają wysokość odwrotnie niż drogi
}

// the limit of the main path of a switch, world/switchspeed.h
void TTrack::loadStraightVelocity( track_reading::Attribute const &attribute ) {

    auto const velocity { attribute.single };
    if( SwitchExtension && eType == tt_Switch ) {
        SwitchExtension->straightVelocity = velocity >= 1.f ? velocity : -1.f;
    }
    else {
        ErrorLog( std::format( R"(Bad track: "{}" defined for track "{}" which isn't a switch)", attribute.keyword, m_name ) );
    }
}

// the attributes of the running over the track. false where it's none of them, as from the others below
bool TTrack::loadRunningAttribute( track_reading::Attribute const &attribute ) {

    auto const &str { attribute.keyword };
    if( auto *events { eventsOf( *this, str ) }; events != nullptr )
    {
        events->emplace_back( attribute.word, nullptr );
    }
    else if (str == "velocity")
    {
        fVelocity = attribute.number; //*0.28; McZapkie-010602
        if (SwitchExtension && std::abs(fVelocity) >= 1.0) // jeśli tor ruchomy, żeby zero nie ograniczało dożywotnio
            // zapamiętanie głównego ograniczenia; a np. -40 ogranicza tylko na bok
            SwitchExtension->fVelocity = static_cast<float>(fVelocity);
    }
    else if (str == "velocitystraight")
    {
        loadStraightVelocity( attribute );
    }
    else if (str == "isolated")
    { // obwód izolowany, do którego tor należy
        Isolated.push_back(TIsolated::Find(attribute.word));
    }
    else if (str == "angle1" || str == "angle2" || str == "fouling1" || str == "fouling2")
    { // kąt ścięcia końca, wskazanie modelu ukresu w kierunku 1 albo 2
        // NOTE: not used/implemented
    }
    else if (str == "overhead")
    { // informacja o stanie sieci: 0-jazda bezprądowa, >0-z opuszczonym i ograniczeniem prędkości
        fOverhead = attribute.single;
        if (fOverhead > 0.0)
            iAction |= 0x40; // flaga opuszczenia pantografu (tor uwzględniany w skanowaniu jako
        // ograniczenie dla pantografujących)
    }
    else if( str == "vradius" ) {
        // y-axis track radius
        // NOTE: not used/implemented
        fVerticalRadius = attribute.single;
    }
    else if( str == "friction" ) {
        // memory cell holding friction value modifiers
        m_friction.first = attribute.word;
    }
    else {
        return false;
    }
    return true;
}

// the attributes of a switch alone, passed over on another track
bool TTrack::loadSwitchAttribute( track_reading::Attribute const &attribute ) {

    if( auto const &str { attribute.keyword }; str == "trackbed" ) {
        // switch trackbed texture
        if( eType == tt_Switch ) {
            SwitchExtension->m_material3 = fetchMaterial( attribute.word, materialNames[ 2 ] );
        }
    }
    else if( str == "frogs" ) {
        // frog and check rails made from the rails of the switch
        if( eType == tt_Switch ) {
            SwitchExtension->m_frogs = true;
        }
    }
    else if( str == "movablenose" ) {
        // the frog of the switch with a movable nose
        if( eType == tt_Switch ) {
            SwitchExtension->m_movablenose = true;
        }
    }
    else if( str == "blades" ) {
        // blades <heel> <throw>: where the moving blades of the switch end and how far their tips move over, 0: from the shape of the switch
        if( eType == tt_Switch ) {
            SwitchExtension->m_bladeheel = std::max( 0.0, attribute.number );
            SwitchExtension->m_bladethrow = std::max( 0.0, attribute.number2 );
        }
    }
    else {
        return false;
    }
    return true;
}

// the attributes of the rails and their state
bool TTrack::loadRailAttribute( track_reading::Attribute const &attribute ) {

    if( auto const &str { attribute.keyword }; str == "railprofile" ) {
        // rail profile
        if( iCategoryFlag == 1 ) {
            m_profile1 = fetch_track_rail_profile( attribute.word );
        }
    }
    else if( str == "uneven" ) {
        // uneven <mm>[;<mm>...]: see TrackUneven.h. The semicolons stay in the token
        if( ( eType == tt_Normal || eType == tt_Switch ) && iCategoryFlag == 1 ) {
            m_uneven = track_uneven::read_attribute( attribute.word, eType == tt_Switch );
        }
    }
    else if( str == "sunken" ) {
        // sunken <between>[;<left>;<right>[;<patches>[;<rough>]]]: the ground up over the sleepers and along the rails, see SunkenTrackBed.h
        if( ( eType == tt_Normal || eType == tt_Switch ) && iCategoryFlag == 1 ) {
            sunken( track_bed::ReadSunken( attribute.word ) );
        }
    }
    else if( str == "buckle" ) {
        // buckle <mm>;<m>;<m>[;<side>]: the track buckled by the heat, see TrackBuckle.h
        if( eType == tt_Normal && iCategoryFlag == 1 ) {
            m_buckledeclared = track_buckle::read_buckle( attribute.word );
        }
    }
    else if( str == "cwr" ) {
        // cwr <C>;<grade>[;<worked>]: the welded rail, for the buckling by the temperature
        if( eType == tt_Normal && iCategoryFlag == 1 ) {
            m_cwr = track_buckle::read_cwr( attribute.word );
        }
    }
    else if( str == "bufferstop1" || str == "bufferstop2" ) {
        // bufferstop<n> <kind>[;<a>[;<b>[;<setback>]]]: a buffer stop at the end n of the track, see physics/bufferstop.h.
        // checked once the tracks are joined (path_table::InitBufferStops()); the semicolons stay in the token
        m_bufferstopattributes[ str.back() - '1' ] = attribute.word;
    }
    else {
        return false;
    }
    return true;
}

// the attributes of the timbers, the sleepers and the blends, and the parts of the paths
bool TTrack::loadMakeupAttribute( track_reading::Attribute const &attribute, glm::dvec3 const &origin ) {

    if( auto const &str { attribute.keyword }; str == "timbermodel" ) {
        // timbermodel <model> <skin>: the model of the timbers under the switch or the crossing the track is part of, put together
        // from its submodels begin, main and end, or drawn whole; skin none: the textures of the model
        auto modelpath { attribute.word };
        replace_slashes( modelpath );
        m_timber_model_name = modelpath;
        m_timber_skin_name = ( attribute.skin == "none" ? std::string{} : attribute.skin );
    }
    else if( str == "blendrails" || str == "blendballast" || str == "blend" ) {
        loadBlend( attribute );
    }
    else if( str == "sleepermodel" ) {
        loadSleeperModel( attribute );
    }
    else if( str == "pieces1" || str == "pieces2" ) {
        loadPieces( attribute, origin );
    }
    else {
        return false;
    }
    return true;
}

void TTrack::loadBlend( track_reading::Attribute const &attribute ) {

    auto const &str { attribute.keyword };
    // blendrails/blendballast <end> <length>: how far from the end 1 (p1), 2 (p2) or 3 (p4 of a switch) the rails or the ballast
    // blend into those of the track joined there, where their textures differ; 0: not at all. blend: both of them
    auto const end { attribute.whole };
    auto const length { static_cast<float>( std::max( 0.0, attribute.number2 ) ) };
    if( end >= 1 && end <= static_cast<int>( m_blend[ 0 ].size() ) ) {
        if( str != "blendballast" ) {
            m_blend[ static_cast<int>( track_blend::kind::rails ) ][ end - 1 ] = length;
        }
        if( str != "blendrails" ) {
            m_blend[ static_cast<int>( track_blend::kind::ballast ) ][ end - 1 ] = length;
        }
    }
    else {
        ErrorLog(std::format("Bad track: {} at end {} of track \"{}\" which has no such end", str, end, m_name));
    }
}

void TTrack::loadSleeperModel( track_reading::Attribute const &attribute ) {

    // sleepermodel <frequency> <model> <skin> <offsetX> <offsetY> <offsetZ> <ballastZ>
    // - frequency: meters between consecutive sleeper instances (must be > 0)
    // - model:     path to the .e3d sleeper model
    // - skin:      replacable skin path, or "none" for the model's defaults
    // - offset:    local-space offset applied per-instance (x=left/right, y=forward/back, z=up/down)
    // - ballastZ:  vertical shift applied to the auto-generated trackbed (ballast). negative pushes ballast down.
    auto const frequency { attribute.sleeper[ 0 ] };
    auto modelpath { attribute.word };

    if( frequency <= 0.01f ) {
        ErrorLog( std::format( R"(Bad track: invalid sleepermodel frequency ({:f}) for track "{}")", frequency, m_name ) );
    }
    else {
        replace_slashes( modelpath );
        m_sleeper_enabled = true;
        m_sleeper_frequency = frequency;
        m_sleeper_model_name = modelpath;
        m_sleeper_skin_name = attribute.skin;
        m_sleeper_offset = glm::vec3( attribute.sleeper[ 1 ], attribute.sleeper[ 2 ], attribute.sleeper[ 3 ] );
        m_sleeper_ballast_z = attribute.sleeper[ 4 ];
        // model and skin are resolved (and instance transforms baked) in build_sleeper_transforms,
        // called after segment initialisation so the path geometry is final.
    }
}

void TTrack::loadPieces( track_reading::Attribute const &attribute, glm::dvec3 const &origin ) {

    auto const &str { attribute.keyword };
    // consecutive parts of a path, kept after the path itself for versions which know only the path
    auto const index { static_cast<std::size_t>( str.back() - '1' ) };
    std::vector<segment_data> pieces;
    for( auto const &piece : attribute.pieces ) {
        pieces.emplace_back();
        pieces.back().place( piece, origin );
    }
    if( index < m_paths.size() ) {
        m_paths[ index ].pieces = std::move( pieces );
    }
    else {
        ErrorLog( "Bad track: \"" + str + "\" defined for track \"" + m_name + "\" which has no such path" );
    }
}

void TTrack::Load(cParser *parser, glm::dvec3 const &pOrigin)
{ // pobranie obiektu trajektorii ruchu
    // the words of the statement, read as the check of the records of the world source reads them (world/TrackReading.h), then the
    // track made of them
    track_reading::Statement statement;
    static_cast<void>( track_reading::Read( *parser, statement ) );
    Load( statement, pOrigin );
}

void TTrack::Load(track_reading::Statement const &statement, glm::dvec3 const &pOrigin)
{
    loadKind( statement );
    if (Global.iWriteLogEnabled & 4)
        WriteLog(statement.kind);
    fTrackWidth = statement.width;
    fFriction = statement.friction;
    fSoundDistance = statement.soundDistance;
	// with the joints of the rails in place a switch clatters by its entry
	if (eType == tt_Switch && false == Global.gfx_rail_joints)
	{
		fSoundDistance = 10.0f;
	}
    fTrackWidth2 = fTrackWidth; // rozstaw/szerokość w punkcie 2, na razie taka sama
    iQualityFlag = statement.quality;
    iDamageFlag = statement.damage;
    if (iDamageFlag & 128)
        iAction |= 0x80; // flaga wykolejania z powodu uszkodzenia
    eEnvironment = environmentOf( statement.environment ); // environment
    m_visible = statement.visible; // visible
    if (m_visible)
    {
        loadMaterials( statement );
    }
    else if (Global.iWriteLogEnabled & 4)
        WriteLog("unvis");
    Init(); // ustawia SwitchExtension
    // path data: all subtypes contain at least one path, a switch, a crossing and a tributary (kept to be written back) two
    for( auto const &path : statement.paths ) {
        m_paths.emplace_back();
        m_paths.back().place( path, pOrigin );
    }

    // optional attributes
    for( auto const &attribute : statement.attributes )
    {
        if( false == ( loadRunningAttribute( attribute )
                    || loadSwitchAttribute( attribute )
                    || loadRailAttribute( attribute )
                    || loadMakeupAttribute( attribute, pOrigin ) ) ) {
            ErrorLog("Bad track: unknown property: \"" + attribute.keyword + "\" defined for track \"" + m_name + "\"");
        }
    }

    // a switch made sets itself straight with Switch(0), which overwrites fVelocity from SwitchExtension->fVelocity; the velocity read
    // from the scenery is put back after it
    auto const velocity { fVelocity };
    init_segments( true );
    // the buckle goes along the path made
    if( Global.track_buckling != global_settings::track_buckling_mode::off && track_buckle::given( m_buckledeclared ) ) {
        m_buckle = resolve_buckle( m_buckledeclared, 0 );
        if( false == is_buckled() ) {
            ErrorLog( "Bad track: \"" + m_name + "\" too short for its buckle" );
        }
    }
    // made with no unevenness, which is read with the attributes and goes onto them by making them again
    if( is_uneven() || is_buckled() ) {
        init_segments( false );
    }
    if( SwitchExtension ) {
        fVelocity = velocity;
    }
    // alternatywny zapis nazwy odcinka izolowanego - po znaku "@" w nazwie toru
    if( auto const i { m_name.find("@") }; i != std::string::npos && i < m_name.length() )
    {
        Isolated.push_back(TIsolated::Find(m_name.substr(i + 1, m_name.length())));
        m_name = m_name.substr(0, i); // usunięcie z nazwy
    }

    if( CurrentSegment() == nullptr ) {
        // of an unknown type, no path of it is made
        return;
    }
    update_location();
    // sleeper transforms are baked later in create_geometry(), once the owning cell has
    // assigned this track its m_origin (otherwise the local-space matrices would be relative
    // to a stale origin and the renderer would draw sleepers in the wrong place).
}

void TTrack::update_location() {

    location( (
        CurrentSegment()->FastGetPoint_0()
        + CurrentSegment()->FastGetPoint( 0.5 )
        + CurrentSegment()->FastGetPoint_1() )
        / 3.0 );
}

// "prostowanie" prostych z kontrolnymi, dokładność 2cm: a path is a straight where its first control vector lies along the chord, whatever
// the second one does, as the sceneries are made for. Length2 is better than length for comparing because it does not require sqrt
bool TTrack::straightened( glm::dvec3 const &P1, glm::dvec3 const &Cp1, glm::dvec3 const &P2 ) {

    return glm::length2( ( P1 + P1 + P2 ) / 3.0 - P1 - Cp1 ) < sq( 0.02 )
        || glm::length2( ( P1 + P2 + P2 ) / 3.0 - P2 + Cp1 ) < sq( 0.02 );
}

namespace {

// a path as its segment is made of: its ends, the control vectors leading out of them and the rolls there
struct PathShape {
    glm::dvec3 p1;
    glm::dvec3 cp1;
    glm::dvec3 cp2;
    glm::dvec3 p2;
    double r1;
    double r2;
};

PathShape shapeOf( segment_data const &path, bool const rail ) {

    PathShape shape {
        path.points[ segment_data::point::start ],
        // pobranie współrzędnych punktów kontrolnych
        path.points[ segment_data::point::control1 ],
        path.points[ segment_data::point::control2 ],
        // pobranie współrzędnych P2
        path.points[ segment_data::point::end ],
        path.rolls[ 0 ],
        path.rolls[ 1 ] };
    if( rail )
    { // zero na główce szyny
      // TODO: delay these calculations unti rail profile and thus height is known
        auto const railheight { 0.18 };
        raise( shape.p1, railheight );
        raise( shape.p2, railheight );
        // na przechyłce doliczyć jeszcze pół przechyłki
    }
    return shape;
}

// "prostowanie" prostych z kontrolnymi, dokładność 2cm
void straighten( PathShape &shape ) {

    if( TTrack::straightened( shape.p1, shape.cp1, shape.p2 ) ) {
        shape.cp2 = glm::dvec3(0, 0, 0);
        shape.cp1 = shape.cp2;
    }
}

// HACK: crude check whether claimed straight is an actual straight piece
bool isStraight( PathShape const &shape ) {

    return shape.cp1 == glm::dvec3() && shape.cp2 == glm::dvec3();
}

// długość odcinka segmentowania. Ra: łuki segmentowane co 5m albo 314-kątem foremnym
double segmentSize( PathShape const &shape, double const radius ) {

    if( radius != 0 ) {
        // gdy podany promień
        return
            std::clamp(
                std::abs( radius ) * ( 0.02 / Global.SplineFidelity ),
                2.0 / Global.SplineFidelity,
                10.0 / Global.SplineFidelity );
    }
    if( isStraight( shape ) ) {
        return 10.0; // for straights, 10m per segment works good enough
    }
    // HACK: divide roughly in 10 segments.
    return
        std::clamp(
            glm::length( shape.p1 - shape.p2 ) * 0.1,
            2.0 / Global.SplineFidelity,
            10.0 / Global.SplineFidelity );
}

void initSegment( TSegment &segment, PathShape const &shape, double const segsize ) {

    if( isStraight( shape ) ) {
        // Ra: hm, czasem dla prostego są podane...
        // gdy prosty, kontrolne wyliczane przy zmiennej przechyłce
        segment.Init( shape.p1, shape.p2, segsize, shape.r1, shape.r2 );
    }
    else {
        // gdy łuk (ustawia bCurve=true)
        segment.Init( shape.p1, shape.cp1 + shape.p1, shape.cp2 + shape.p2, shape.p2, segsize, shape.r1, shape.r2 );
    }
}

// Ra 2014-07: dla skrzyżowań będą dodatkowe segmenty
void initCrossroadsSegments( TSwitchExtension &extension, PathShape const &first, PathShape const &second, double const segsize ) {

    extension.Segments[2]->Init(first.p2, first.cp2 + first.p2, second.cp2 + second.p2, second.p2, segsize, first.r2, second.r2); // z punktu 2 do 4
    auto p1p3 = second.p1 - first.p1;
    if (glm::length2(p1p3) < 0.01) // gdy mniej niż 10cm, to mamy skrzyżowanie trzech dróg
        extension.iRoads = 3;
    else // dla 4 dróg będą dodatkowe 3 segmenty
    {
        extension.Segments[3]->Init(second.p2, second.p2 + second.cp2, first.p1 + first.cp1, first.p1, segsize, second.r2, first.r1); // z punktu 4 do 1
        extension.Segments[4]->Init(first.p1, first.p1 + first.cp1, second.p1 + second.cp1, second.p1, segsize, first.r1, second.r1); // z punktu 1 do 3
        extension.Segments[5]->Init(second.p1, second.p1 + second.cp1, first.p2 + first.cp2, first.p2, segsize, second.r1, first.r2); // z punktu 3 do 2
    }
}

// dla drogi trzeba ustalić proporcje boków nawierzchni
void setTextureRatios( TTrack &track ) {

    if( auto const &texture1 { GfxRenderer->Texture( GfxRenderer->Material( track.m_material1 )->GetTexture(0) ) }; texture1.get_height() > 0 ) {
        track.fTexRatio1 = static_cast<float>( texture1.get_width() ) / static_cast<float>( texture1.get_height() ); // proporcja boków
    }
    if( auto const &texture2 { GfxRenderer->Texture( GfxRenderer->Material( track.m_material2 )->GetTexture(0) ) }; texture2.get_height() > 0 ) {
        track.fTexRatio2 = static_cast<float>( texture2.get_width() ) / static_cast<float>( texture2.get_height() ); // proporcja boków
    }
}

} // namespace

void TTrack::init_segments( bool const Initial ) {

    fTexHeight1 -= fTexHeightOffset;
    fTexHeightOffset = 0.f;
    iTrapezoid = 0;
    ++s_layoutstamp;
    if( eType == tt_Switch && SwitchExtension ) {
        SwitchExtension->Segments[ 0 ]->set_uneven( is_uneven() );
        SwitchExtension->Segments[ 1 ]->set_uneven( is_uneven(), 1 );
    }
    else if( Segment ) {
        Segment->set_uneven( is_uneven() );
        Segment->set_buckled( is_buckled() );
    }

    switch (eType) {
    case tt_Table:
        // obrotnica jest prawie jak zwykły tor
        iAction |= 2; // flaga zmiany położenia typu obrotnica
        initPlainSegment();
        break;
    case tt_Normal:
        initPlainSegment();
        break;
    case tt_Cross: // skrzyżowanie dróg - 4 punkty z wektorami kontrolnymi
    case tt_Tributary: // dopływ
    case tt_Switch: // zwrotnica
        initSwitchSegments( Initial );
        break;
    default:
        break;
    }
}

void TTrack::initPlainSegment() {

    auto const &path { m_paths[ 0 ] };
    fRadius = std::abs( path.radius ); // we wpisie może być ujemny
    auto shape { shapeOf( path, ( iCategoryFlag & 1 ) != 0 ) };
    straighten( shape );
    auto const segsize { segmentSize( shape, fRadius ) };
    initSegment( *Segment, shape, segsize );

    if (shape.r1 != 0 || shape.r2 != 0)
        iTrapezoid = 1; // są przechyłki do uwzględniania w rysowaniu

    if (eType == tt_Table) // obrotnica ma doklejkę
    { // SwitchExtension=new TSwitchExtension(this,1); //dodatkowe zmienne dla obrotnicy
        SwitchExtension->Segments[0]->Init(shape.p1, shape.p2, segsize, shape.r1, shape.r2 ); // kopia oryginalnego toru
    }
    else if ((iCategoryFlag & 2) && m_material1 && fTexLength != 0.f)
    {
        setTextureRatios( *this );
    }
}

void TTrack::initSwitchSegments( bool const initial ) {

    iAction |= 1; // flaga zmiany położenia typu zwrotnica lub skrzyżowanie dróg
    // problemy z animacją iglic powstaje, gdzy odcinek prosty ma zmienną przechyłkę
    // wtedy dzieli się na dodatkowe odcinki (po 0.2m, bo R=0) i animację diabli biorą
    // Ra: na razie nie podejmuję się przerabiania iglic

    // SwitchExtension=new TSwitchExtension(this,eType==tt_Cross?6:2); //zwrotnica ma doklejkę
    auto const rail { ( iCategoryFlag & 1 ) != 0 };
    auto const &path { m_paths[ 0 ] };
    fRadiusTable[0] = std::abs( path.radius ); // we wpisie może być ujemny
    auto first { shapeOf( path, rail ) };
    // dla skrzyżowań muszą być podane kontrolne
    if( eType != tt_Cross ) {
        straighten( first );
    }
    initSegment( *SwitchExtension->Segments[ 0 ], first, segmentSize( first, fRadiusTable[ 0 ] ) );

    auto const &path2 { m_paths[ 1 ] };
    fRadiusTable[1] = std::abs( path2.radius ); // we wpisie może być ujemny
    auto second { shapeOf( path2, rail ) };
    if( eType != tt_Cross ) {
        straighten( second );
    }
    auto const segsize { segmentSize( second, fRadiusTable[ 1 ] ) };
    if( eType == tt_Cross && false == isStraight( second ) ) {
        // dla skrzyżowania dróg dać odwrotnie końce, żeby brzegi generować lewym
        SwitchExtension->Segments[ 1 ]->Init( second.p2, second.p2 + second.cp2, second.p1 + second.cp1, second.p1, segsize, second.r2, second.r1 ); // odwrócony
    }
    else {
        initSegment( *SwitchExtension->Segments[ 1 ], second, segsize );
    }

    if (eType == tt_Cross)
    {
        initCrossroadsSegments( *SwitchExtension, first, second, segsize );
    }

    if( eType == tt_Switch ) {
        for( std::size_t index = 0; index < 2; ++index ) {
            chain_switch_pieces( *this, index );
        }
        // the profiles of the switch are made at the mean of the rolls of its paths; lofted, they're turned from it to the roll of
        // each path along it, so a switch on a cant ramp follows the ramp to its ends
        float mean1 { 0.f };
        float mean2 { 0.f };
        profile_rolls( mean1, mean2 );
        for( std::size_t index = 0; index < 2; ++index ) {
            SwitchExtension->Segments[ index ]->set_baked_roll( mean1 );
        }
    }

    if( initial ) {
        Switch(0);
    } // na stałe w położeniu 0 - nie ma początkowego stanu zwrotnicy we wpisie

    if( eType == tt_Switch ) {
        // on a curved body in the local axes at the start of the switch, as the plane has them in the world
        auto const &straight { *SwitchExtension->Segments[ 0 ] };
        auto const &diverging { *SwitchExtension->Segments[ 1 ] };
        SwitchExtension->RightSwitch = switch_side::TurnsRight(
            straight.FastGetPoint_0(),
            straight.FastGetPoint_1() - straight.FastGetPoint_0(),
            diverging.FastGetPoint_1() - diverging.FastGetPoint_0() );
    }
}

bool TTrack::AssignEvents() {

    bool lookupfail { false };

    std::vector< std::pair< std::string, event_sequence * > > const eventsequences {
        { "event0", &m_events0 }, { "eventall0", &m_events0all },
        { "event1", &m_events1 }, { "eventall1", &m_events1all },
        { "event2", &m_events2 }, { "eventall2", &m_events2all } };

    for( auto &[keyword, sequence] : eventsequences ) {
        for( auto &[eventname, event] : *sequence ) {
            event = simulation::Events.FindEvent( eventname );
            if( event != nullptr ) {
                m_events = true;
            }
            else {
                ErrorLog( "Bad track: " + ( m_name.empty() ? "unnamed track" : "\"" + m_name + "\"" ) + " can't find assigned event \"" + eventname + "\"" );
                lookupfail = true;
            }
        }
    }


    if (auto const trackname { name() }; Global.iHiddenEvents & 1
     && false == trackname.empty() ) {
        // jeśli podana jest nazwa torów, można szukać eventów skojarzonych przez nazwę
        for( auto &[keyword, sequence] : eventsequences ) {
            auto *event = simulation::Events.FindEvent( trackname + ':' + keyword );
            if( event != nullptr ) {
                // HACK: auto-associated events come with empty lookup string, to avoid including them in the text format export
                sequence->emplace_back( "", event );
                m_events = true;
            }
        }
    }

    return lookupfail == false;
}

bool TTrack::AssignForcedEvents(basic_event *NewEventPlus, basic_event *NewEventMinus) const
{ // ustawienie eventów sygnalizacji rozprucia
    if (SwitchExtension)
    {
        if (NewEventPlus)
            SwitchExtension->evPlus = NewEventPlus;
        if (NewEventMinus)
            SwitchExtension->evMinus = NewEventMinus;
        return true;
    }
    return false;
};

void TTrack::QueueEvents( event_sequence const &Events, TDynamicObject const *Owner ) const {

    for( auto const &[eventname, event] : Events ) {
        if( event != nullptr ) {
            simulation::Events.AddToQuery( event, Owner );
        }
    }
}

void TTrack::QueueEvents( event_sequence const &Events, TDynamicObject const *Owner, double const Delaylimit ) const {

    for( auto const &[eventname, event] : Events ) {
        if( event != nullptr
         && event->m_delay <= Delaylimit ) {
            simulation::Events.AddToQuery( event, Owner );
        }
    }
}

bool TTrack::has_events() const {

    if( m_events ) {
        return true;
    }
    auto const bound = []( event_sequence const &Events ) {
        return std::ranges::any_of( Events, []( auto const &Event ) { return Event.second != nullptr; } ); };
    return bound( m_events0 ) || bound( m_events1 ) || bound( m_events2 )
        || bound( m_events0all ) || bound( m_events1all ) || bound( m_events2all );
}

std::string TTrack::RemoteIsolatedName() const
{ // podaje nazwę odcinka izolowanego, jesli nie ma on jeszcze przypisanych zdarzeń
    for (const TIsolated *iso : Isolated)
        if (!iso->evBusy && !iso->evFree)
            return iso->asName;
    return "";
};

// ABu: przeniesione z Path.h i poprawione!!!
bool TTrack::AddDynamicObject(TDynamicObject *Dynamic)
{ // dodanie pojazdu do trajektorii
    // Ra: tymczasowo wysyłanie informacji o zajętości konkretnego toru
    // Ra: usunąć po upowszechnieniu się odcinków izolowanych
    if (iCategoryFlag & 0x100) // jeśli usuwaczek
    {
        Dynamic->MyTrack = nullptr; // trzeba by to uzależnić od kierunku ruchu...
        return true;
    }
    if( Global.iMultiplayer // jeśli multiplayer
     && true == Dynamics.empty() // pierwszy zajmujący
     && m_name != "none" ) {
        // przekazanie informacji o zajętości toru
        multiplayer::WyslijString( m_name, 8 );
    }
    if( Dynamics.empty() ) {
        // a train comes onto the track, which can buckle under it in the heat
        buckle_pass_enter( *Dynamic );
    }
    Dynamics.emplace_back( Dynamic );
    Dynamic->MyTrack = this; // ABu: na ktorym torze jesteśmy
    if( Dynamic->iOverheadMask ) {
        // jeśli ma pantografy
        Dynamic->OverheadTrack( fOverhead ); // przekazanie informacji o jeździe bezprądowej na tym odcinku toru
    }
    return true;
};

const int numPts = 4;

bool TTrack::CheckDynamicObject(TDynamicObject const *Dynamic) const
{ // sprawdzenie, czy pojazd jest przypisany do toru
    return std::ranges::any_of( Dynamics, [ Dynamic ]( TDynamicObject const *dynamic ) { return dynamic == Dynamic; } );
};

bool TTrack::RemoveDynamicObject(TDynamicObject const *Dynamic)
{ // usunięcie pojazdu z listy przypisanych do toru
    bool result = false;
    if( *Dynamics.begin() == Dynamic ) {
        // most likely the object getting removed is at the front...
        Dynamics.pop_front();
        result = true;
    }
    else if( *--Dynamics.end() == Dynamic ) {
        // ...or the back of the queue...
        Dynamics.pop_back();
        result = true;
    }
    else {
        // ... if these fail, check all objects one by one
        for( auto idx = Dynamics.begin(); idx != Dynamics.end(); /*iterator advancement is inside the loop*/ ) {
            if( *idx == Dynamic ) {
                idx = Dynamics.erase( idx );
                result = true;
                break; // object are unique, so we can bail out here.
            }
            else {
                ++idx;
            }
        }
    }
    if( result ) {
        // the head of a train leaving the track the pass was drawn to buckle
        buckle_pass_leave();
    }
    if( Global.iMultiplayer // jeśli multiplayer
     && true == Dynamics.empty() // jeśli już nie ma żadnego
     && m_name != "none" ) {
        // przekazanie informacji o zwolnieniu toru
        multiplayer::WyslijString( m_name, 9 );
    }
    
    return result;
}

bool TTrack::InMovement() const
{ // tory animowane (zwrotnica, obrotnica) mają SwitchExtension
    if (SwitchExtension)
    {
        if (eType == tt_Switch)
            return SwitchExtension->bMovement; // ze zwrotnicą łatwiej
        if (eType == tt_Table && SwitchExtension->pModel)
        {
            if (!SwitchExtension->CurrentIndex)
                return false; // 0=zablokowana się nie animuje
            // trzeba każdorazowo porównywać z kątem modelu
            auto ac = SwitchExtension->pModel ? SwitchExtension->pModel->GetContainer() : nullptr;
            return ac ?
                       ac->AngleGet() != SwitchExtension->fOffset ||
                           !(ac->TransGet() == SwitchExtension->vTrans) :
                       false;
        }
    }
    return false;
};

void TTrack::RaAssign( TAnimModel *am, basic_event *done, basic_event *joined ) const
{ // Ra: wiązanie toru z modelem obrotnicy
    if (eType == tt_Table)
    {
        SwitchExtension->pModel = am;
        SwitchExtension->evMinus = done; // event zakończenia animacji (zadanie nowej przedłuża)
        SwitchExtension->evPlus = joined; // event potwierdzenia połączenia (gdy nie znajdzie, to się nie połączy)
        if( am != nullptr && am->GetContainer() ) {// może nie być?
            am->GetContainer()->EventAssign( done ); // zdarzenie zakończenia animacji
        }
    }
};

void TTrack::create_map_geometry(std::vector<gfx::basic_vertex> &Bank, const gfx::geometrybank_handle Extra)
{
    if (iCategoryFlag != 1)
        return; // only tracks for now
	gfx::userdata_array empty_userdata{};

	switch (eType)
	{
	case tt_Normal: {
		std::vector<gfx::basic_vertex> vertices;
		Segment->render_lines(vertices, 0.5f);

        std::ranges::copy(vertices, std::back_inserter(Bank));
        extra_map_geometry = GfxRenderer->Insert(vertices, empty_userdata, Extra, GL_LINES);

		break;
	}
	case tt_Switch: {
		std::vector<gfx::basic_vertex> vertices;

		SwitchExtension->Segments[0]->render_lines(vertices, 0.5f);
        std::ranges::copy(vertices, std::back_inserter(Bank));
        SwitchExtension->map_geometry[0] = GfxRenderer->Insert(vertices, empty_userdata, Extra, GL_LINES);

		vertices.clear();
		SwitchExtension->Segments[1]->render_lines(vertices, 0.5f);
        std::ranges::copy(vertices, std::back_inserter(Bank));
        SwitchExtension->map_geometry[1] = GfxRenderer->Insert(vertices, empty_userdata, Extra, GL_LINES);
		break;
	}
	default:
		break;
	}
}

TTrack *TTrack::Next(TTrack const *visitor) {
	if (eType == tt_Normal) {
		if (trNext != visitor)
			return trNext;
		else
			return trPrev;
	} else if (eType == tt_Switch) {
		int state = GetSwitchState();

		if (SwitchExtension->pPrevs[0] == visitor
		        || SwitchExtension->pPrevs[1] == visitor)
		{
			// we came from 'previous' side
			return SwitchExtension->pNexts[state];
		}

		if (SwitchExtension->pNexts[0] == visitor
		        || SwitchExtension->pNexts[1] == visitor)
		{
			// we came from 'next' side
			return SwitchExtension->pPrevs[state];
		}
	}
	return nullptr;
}

double TTrack::ActiveLength() const {
	if (eType == tt_Normal) {
		return Segment->GetLength();
	} else if (eType == tt_Switch) {
		if (GetSwitchState() == 0)
			return SwitchExtension->Segments[0]->GetLength();
		else
			return SwitchExtension->Segments[1]->GetLength();
	}
	return 1.0f;
}

void TTrack::get_map_active_paths(map_colored_paths &handles) const
{
	if (iCategoryFlag != 1)
		return;

	if (eType == tt_Switch) {
		if (GetSwitchState() == 0)
			handles.switches.push_back(SwitchExtension->map_geometry[0]);
		else
			handles.switches.push_back(SwitchExtension->map_geometry[1]);
	}
}

void TTrack::get_map_paths_for_state(map_colored_paths &handles, int state) const
{
    if (iCategoryFlag != 1 || eType != tt_Switch)
        return;

    handles.highlighted.push_back(SwitchExtension->map_geometry[state]);
}

void TTrack::get_map_future_paths(map_colored_paths &handles) {
	if (iCategoryFlag != 1)
		return;

	if (!Dynamics.empty()) {
		if (eType == tt_Switch) {
			if (GetSwitchState() == 0)
				handles.occupied.push_back(SwitchExtension->map_geometry[0]);
			else
				handles.occupied.push_back(SwitchExtension->map_geometry[1]);
		} else if (eType == tt_Normal) {
			handles.occupied.push_back(extra_map_geometry);
		}

		static int stamp = 0;
		stamp++;

		float distance = Global.map_highlight_distance;
		TTrack *track = trPrev;
		TTrack const *visitor = this;

		while (distance > 0.0f && track && track->iterate_stamp != stamp) {
			handles.future.push_back(track->extra_map_geometry);
			track->iterate_stamp = stamp;
			distance = static_cast<float>( distance - ( track->ActiveLength() ) );

			TTrack const *tmp = track;
			track = track->Next(visitor);
			visitor = tmp;
		}

		distance = Global.map_highlight_distance;
		stamp++;
		track = trNext;
		visitor = this;

		while (distance > 0.0f && track && track->iterate_stamp != stamp) {
			handles.future.push_back(track->extra_map_geometry);
			track->iterate_stamp = stamp;
			distance = static_cast<float>( distance - ( track->ActiveLength() ) );

			TTrack const *tmp = track;
			track = track->Next(visitor);
			visitor = tmp;
		}
	}
}

glm::vec3 TTrack::get_nearest_point(const glm::dvec3 &point) const
{
	if (eType == tt_Normal) {
		return Segment->get_nearest_point(point);
	}
	else if (eType == tt_Switch) {
		glm::vec3 nearest;
		float min = std::numeric_limits<float>::max();

		for (size_t i = 0; i < 2; i++) {
			glm::dvec3 p = SwitchExtension->Segments[i]->get_nearest_point(point);
			auto dist2 = static_cast<float>( glm::distance2(p, point) );
			if  (dist2 < min) {
				nearest = p;
				min = dist2;
			}
		}

		return nearest;
	}

	return glm::vec3(NAN);
}

namespace {

// each path of the switch with a material of its own, the first one first, handed on with its material
template <typename Lay_>
void for_each_railed_path( TTrack const &Track, Lay_ const &Lay ) {

    for( int path = 0; path < 2; ++path ) {
        auto const material { path ? Track.m_material2 : Track.m_material1 };
        if( material == 0 ) {
            continue;
        }
        Lay( path, material );
    }
}

} // namespace

// wypełnianie tablic VBO
void TTrack::rebuild_geometry( gfx::geometrybank_handle const &Bank ) {

    m_drawnrun = {};
    m_joints.clear();
    GeometryJoints.clear();

    track_rails::forget();
    auto const erase = [ this ]( gfx::geometry_handle const &Chunk ) {
        if( SwitchExtension
         && std::ranges::any_of( SwitchExtension->m_nosechunks, [ &Chunk ]( auto const &Pooled ) { return Pooled.handle == Chunk; } ) ) {
            return;
        }
        GfxRenderer->Erase( Chunk );
    };
    for( std::size_t path = 0; path < GeometryFar.size(); ++path ) {
        // the chunks drawn near the camera too go with those below
        std::ranges::for_each( GeometryFar[ path ], [ &erase, &nearby = path ? Geometry2 : Geometry1 ]( gfx::geometry_handle const &Chunk ) {
            if( std::ranges::find( nearby, Chunk ) == nearby.end() ) {
                erase( Chunk );
            } } );
        GeometryFar[ path ].clear();
    }
    for( auto const *geometry : { &Geometry1, &Geometry2, &GeometryCut1, &GeometryCut2 } ) {
        std::ranges::for_each( *geometry, erase );
    }
    for( auto const &cover : GeometryCovers ) {
        erase( cover.geometry );
    }
    GeometryCovers.clear();
    std::ranges::for_each( GeometryFringes, erase );
    GeometryFringes.clear();
    for( auto const &piece : GeometryBed ) {
        for( auto const &level : piece.levels ) {
            erase( level.bed );
            erase( level.fringe );
            erase( level.cover );
        }
    }
    GeometryBed.clear();
    erase( GeometryCover );
    GeometryCover = gfx::geometry_handle {};
    for( auto const &tread : GeometryTreads ) {
        std::ranges::for_each( tread.geometry, erase );
        std::ranges::for_each( tread.cuts, erase );
    }
    Geometry1.clear();
    Geometry2.clear();
    GeometryCut1.clear();
    GeometryCut2.clear();
    GeometryTreads.clear();
    if( SwitchExtension ) {
        erase( SwitchExtension->Geometry3 );
        for( auto const &pushed : SwitchExtension->m_pushedground ) {
            erase( pushed.geometry );
        }
        for( auto const &blanket : SwitchExtension->m_blankets ) {
            erase( blanket.geometry );
        }
        SwitchExtension->m_pushedground.clear();
        SwitchExtension->m_blankets.clear();
        SwitchExtension->Geometry3 = gfx::geometry_handle{};
    }
    m_sleeper_local_transforms.clear();
    // the sleepers of this track and of the tracks around depend on where it runs
    m_sleepers3d.dirty = true;
    track_sleepers::unsettle_around( *this );

    if( Bank == null_handle ) { return; }

    create_geometry( Bank );
}

TTrack::geometryhandle_sequence &TTrack::DrawnGeometry( bool const Second, bool const Far ) {

    if( auto &uncut { GeometryFar[ Second ? 1 : 0 ] }; Far && false == uncut.empty() ) {
        return uncut;
    }
    return Second ? Geometry2 : Geometry1;
}

// what the meshes of the track are made with in create_geometry()
struct TTrack::GeometryJob {
    gfx::geometrybank_handle const &bank;
    gfx::userdata_array &userdata; // empty, for the chunks with none of their own
    track_blend::blending const &railsblend;
    track_blend::blending const &ballastblend;
};

// the same for its rails
struct TTrack::RailJob {
    GeometryJob const &job;
    gfx::vertex_array const &right; // profiles of the rails
    gfx::vertex_array const &left;
    rail_drawing const &drawing;
    track_rails::rail_layout const &layout;
};

namespace {

// positive jointlength: the switch is typically used along the main track, negative: along the diverging track
// TODO: determine this from names of textures assigned to the tracks
// auto const jointlength { static_cast<int>( std::ceil( SwitchExtension->Segments[ 0 ]->RaSegCount() * 0.15 ) ) };
int constexpr jointLength { 0 }; // temporary until implementation of the above

// the rails and the ballast blended into those of the tracks joined at the ends, where their textures differ. the weights go with
// the geometry as it's made, so the materials change only with it
void setupBlends( TTrack &track, track_blend::blending &railsblend, track_blend::blending &ballastblend ) {

    using enum track_blend::kind;
    if( track.Geometry1.empty() ) {
        railsblend = track_blend::setup( track, rails );
        track.m_blendmaterial1 = railsblend.material;
    }
    if( track.eType == tt_Switch ) {
        ballastblend = track_blend::setup( track, ballast );
        track.m_blendmaterial3 = ballastblend.material;
    }
    else if( track.Geometry2.empty() ) {
        ballastblend = track_blend::setup( track, ballast );
        track.m_blendmaterial2 = ballastblend.material;
    }
}

} // namespace

void TTrack::create_geometry( gfx::geometrybank_handle const &Bank ) {
    // on a curved body the meshes are made in the local axes at the origin of the track, as on the plane, and turned back into the
    // world as they go to the renderer (world_geometry::view_scope)
    world_geometry::view_scope const view { m_origin };
	gfx::userdata_array empty_userdata;
    // the rails of a frog with a movable nose are laid again as it moves over, in the same chunks
    auto const movable { eType == tt_Switch && SwitchExtension && SwitchExtension->m_movablenose };
    track_rails::reused_chunks const reuse { movable ? &SwitchExtension->m_nosechunks : nullptr };
    if( eType == tt_Switch && SwitchExtension ) {
        SwitchExtension->m_nosethrow = ( Bank != null_handle ? nose_throw() : -1.0 );
    }
    share_joints();
    m_sleepers3d.active = track_sleepers::lays( *this );
    m_sleepers3d.lowered = track_sleepers::bed_lowering( *this );
    if( joint_phase( 0.0 ) >= 0.0 ) {
        m_drawnrun = m_railrun;
    }
    // bake per-instance sleeper transforms now that the owning cell has assigned m_origin.
    // safe to call here even if the track has no sleepermodel (early-outs internally).
    // a track laying the 3D sleepers draws its sleeper model with them, the transforms of the model alone wouldn't be drawn
    if( m_sleeper_enabled && false == m_sleepers3d.active && m_sleeper_local_transforms.empty() ) {
        build_sleeper_transforms();
    }
    // not blended where the chunks are laid again as a movable nose moves
    track_blend::blending railsblend;
    track_blend::blending ballastblend;
    if( Bank != null_handle && false == movable ) {
        setupBlends( *this, railsblend, ballastblend );
    }
    GeometryJob const job { Bank, empty_userdata, railsblend, ballastblend };
    switch (iCategoryFlag & 15)
    {
    case 1: // tor
        createTrackGeometry( job );
        break;
    case 2: // McZapkie-260302 - droga - rendering
        if( eType == tt_Normal ) { // drogi proste, bo skrzyżowania osobno
            createRoadGeometry( job );
        }
        else if( eType == tt_Cross ) { // skrzyżowanie dróg rysujemy inaczej
            createCrossroadsGeometry( job );
        }
        break;
    case 4: // Ra: rzeki na razie jak drogi, przechyłki na pewno nie mają
        if( eType == tt_Normal ) { // drogi proste, bo skrzyżowania osobno
            createRiverGeometry( job );
        }
        break;
    default:
        break;
    }
}

void TTrack::createTrackGeometry( GeometryJob const &job ) {

    // zwykla szyna: //Ra: czemu główki są asymetryczne na wysokości 0.140?
    gfx::vertex_array rpts1;
    gfx::vertex_array rpts2;
    create_track_rail_profile( rpts1, rpts2 );
    auto const drawing { make_rail_drawing( job.bank ) };
    m_materialcut1 = track_rails::cut_material( m_material1 );
    auto const layout { plan_rails( job.bank != 0 ) };
    if( job.bank != 0 ) {
        keepRailLayout( layout );
    }
    RailJob const rails { job, rpts1, rpts2, drawing, layout };
    switch (eType) // dalej zależnie od typu
    {
    case tt_Table: // obrotnica jak zwykły tor, tylko animacja dochodzi
    case tt_Normal:
        if (m_material2 && ( Global.Sleepers3DBed || false == m_sleepers3d.active ) )
        { // podsypka z podkładami jest tylko dla zwykłego toru
            createBallastGeometry( job );
        }
        if (m_material1)
        { // szyny - generujemy dwie, najwyżej rysować się będzie jedną
            createPlainRails( rails );
            dropUselessFar();
        }
        break;
    case tt_Switch: // dla zwrotnicy dwa razy szyny
        if( m_material1 || m_material2 ) {
            createSwitchRails( rails );
            dropUselessFar();
        }
        // auto-generated switch trackbed
        if( true == Global.CreateSwitchTrackbeds ) {
            gfx::vertex_array vertices;
            track_bed::Sunk laid;
            std::vector<track_bed::BedPiece> pieces;
            create_switch_trackbed( vertices, laid, pieces );
            track_blend::weighing const weighing { &job.ballastblend };
            layPieces( pieces, job.bank );
            SwitchExtension->Geometry3 = track_rails::insert_chunk(vertices, job.userdata, job.bank, GL_TRIANGLE_STRIP);
            lay_fringe( laid, job.bank );
            if( false == SwitchExtension->m_pushedground.empty() ) {
                SwitchExtension->m_pushedblend = std::make_shared<track_blend::blending const>( job.ballastblend );
                for( auto &pushed : SwitchExtension->m_pushedground ) {
                    auto ground { pushed.ground.Mesh( *SwitchExtension->m_sweeps[ pushed.blade ] ) };
                    pushed.geometry = track_rails::insert_chunk( ground, job.userdata, job.bank, GL_TRIANGLE_STRIP );
                }
                for( auto &blanket : SwitchExtension->m_blankets ) {
                    auto ground { blanket.ground.Mesh( *SwitchExtension->m_sweeps[ blanket.blade ] ) };
                    auto marks { blanket.ground.Marks( *SwitchExtension->m_sweeps[ blanket.blade ] ) };
                    blanket.geometry = track_rails::insert_chunk( ground, marks, job.bank, GL_TRIANGLE_STRIP );
                }
            }
            for( auto &cover : laid.covers ) {
                GeometryCovers.push_back( { track_rails::insert_chunk( cover.vertices, job.userdata, job.bank, GL_TRIANGLE_STRIP ), cover.from, cover.to } );
            }
            vertices.clear();
        }
        break;
    default:
        break;
    }
}

// what the rails of the track were found to cross as they're made
void TTrack::keepRailLayout( track_rails::rail_layout const &layout ) {

    m_crossings = layout.crossed;
    for( int path = 0; path < 2; ++path ) {
        for( int side = 0; side < 2; ++side ) {
            m_railplans[ path ][ side ] = layout.plans[ path ][ side ];
            m_railguards[ path ][ side ].clear();
            for( auto const &guard : layout.guards[ path ][ side ] ) {
                m_railguards[ path ][ side ].emplace_back( guard.from, guard.to );
            }
        }
    }
    track_sleepers::forget_rails( *this );
}

// whether the stones of its ballast thin out over the ground at its foot: not on a bridge, with no ground there
bool TTrack::scatters_ballast() const {

    return Global.ballastScatter && iCategoryFlag == 1 && eEnvironment != e_bridge && eEnvironment != e_tunnel;
}

void TTrack::lay_fringe( track_bed::Sunk &Laid, gfx::geometrybank_handle const &Bank ) {

    if( false == Laid.fringe.empty() ) {
        GeometryFringes.push_back( track_rails::insert_chunk( Laid.fringe, Laid.marks, Bank, GL_TRIANGLE_STRIP ) );
    }
}

namespace {

// the axes of the sunk tracks leaving the switches this track leaves, along it, in the plan of its mesh
std::vector<std::vector<glm::vec2>> tracksBeside( TTrack const &Track ) {

    std::vector<std::vector<glm::vec2>> lines;
    for( int end = 0; end < 2; ++end ) {
        auto const turnout { track_blend::ballast_at( Track, end ) };
        if( turnout.track == nullptr || turnout.track->eType != tt_Switch || turnout.end < 1 ) {
            continue;
        }
        auto const other { track_blend::ballast_at( *turnout.track, 3 - turnout.end ) };
        if( other.track == nullptr || other.track == &Track || other.track->eType != tt_Normal || false == other.track->is_sunken() ) {
            continue;
        }
        gfx::vertex_array const axis { { glm::vec3 { 0.f }, glm::vec3 { 0.f, 1.f, 0.f }, glm::vec2 { 0.f } } };
        gfx::vertex_array points; // the two ends of each piece
        other.track->CurrentSegment()->RenderLoft( points, Track.m_origin, axis, false, 1.0 );
        std::vector<glm::vec2> line;
        for( auto const &point : points ) {
            if( line.empty() || glm::distance( line.back(), { point.position.x, point.position.z } ) > 0.01f ) {
                line.emplace_back( point.position.x, point.position.z );
            }
        }
        if( line.size() > 1 ) {
            lines.push_back( std::move( line ) );
        }
    }
    return lines;
}

} // namespace

void TTrack::layPieces( std::vector<track_bed::BedPiece> &Pieces, gfx::geometrybank_handle const &Bank ) {

    gfx::userdata_array none;
    auto const chunk = [ &Bank ]( gfx::vertex_array &Vertices, gfx::userdata_array &Marks ) {
        return Vertices.empty() ? gfx::geometry_handle {} : track_rails::insert_chunk( Vertices, Marks, Bank, GL_TRIANGLE_STRIP ); };
    for( auto &piece : Pieces ) {
        bed_piece laid {
            .middle = world_geometry::world_point( m_origin + glm::dvec3 { piece.middle } ),
            .radius = piece.radius,
            .from = piece.from,
            .to = piece.to };
        for( std::size_t level = 0; level < track_bed::bedLevels; ++level ) {
            auto &from { piece.levels[ level ] };
            laid.levels[ level ] = { chunk( from.strip, none ), chunk( from.fringe, from.marks ), chunk( from.cover, none ) };
        }
        GeometryBed.push_back( laid );
    }
}

void TTrack::createBallastGeometry( GeometryJob const &job ) {

    gfx::vertex_array bpts1;
    create_track_bed_profile( bpts1, trPrev, trNext );
    // optional vertical shift of the auto-generated ballast (sleepermodel ballastZ).
    // positive value raises the trackbed, negative pushes it down so a custom
    // sleeper model placed on top can sit flush with the ballast surface.
    if( m_sleeper_enabled && m_sleeper_ballast_z != 0.f ) {
        for( auto &v : bpts1 ) {
            v.position.y += m_sleeper_ballast_z;
        }
    }
    auto const texturelength { texture_length( m_material2 ) };
    gfx::vertex_array vertices;
    Segment->RenderLoft(vertices, m_origin, bpts1, iTrapezoid > 0, texturelength);
    if( job.bank != 0 && true == Geometry2.empty() ) {
        auto const limit { 0.5 * Segment->GetLength() };
        track_bed::LayRamp( vertices, ballast_ramp( 0, limit ), false );
        track_bed::LayRamp( vertices, ballast_ramp( 1, limit ), true );
        track_bed::Sunk sunk;
        std::vector<track_bed::BedPiece> pieces;
        if( is_sunken() ) {
            auto how { sinking( 0 ) };
            how.ground = ground_beside();
            how.neighbours = tracksBeside( *this );
            sunk = track_bed::Sink( vertices, how, &pieces );
        }
        else if( scatters_ballast() ) {
            sunk = track_bed::Scatter( vertices );
        }
        track_blend::weighing const weighing { &job.ballastblend };
        Geometry2.emplace_back(track_rails::insert_chunk(vertices, job.userdata, job.bank, GL_TRIANGLE_STRIP));
        lay_fringe( sunk, job.bank );
        layPieces( pieces, job.bank );
        if( false == sunk.cover.empty() ) {
            GeometryCover = track_rails::insert_chunk( sunk.cover, job.userdata, job.bank, GL_TRIANGLE_STRIP );
        }
        for( auto &cover : sunk.covers ) {
            GeometryCovers.push_back( { track_rails::insert_chunk( cover.vertices, job.userdata, job.bank, GL_TRIANGLE_STRIP ), cover.from, cover.to } );
        }
    }
    if( job.bank == 0 && false == Geometry2.empty() ) {
        // special variant, replace existing data for a turntable track
		world_geometry::replace_in_world(vertices, job.userdata, Geometry2[0], GL_TRIANGLE_STRIP);
    }
}

void TTrack::createPlainRails( RailJob const &rails ) {

    auto const &job { rails.job };
    auto const texturelength { texture_length( m_material1 ) };
    gfx::vertex_array vertices;
    if( job.bank != 0 && true == Geometry1.empty() ) {
        track_blend::weighing const weighing { &job.railsblend };
        for( auto const side : { 1, -1 } ) {
            createPlainRail( rails, side, texturelength, vertices );
        }
    }
    if( job.bank == 0 && false == Geometry1.empty() ) {
        // special variant, replace existing data for a turntable track
        Segment->RenderLoft( vertices, m_origin, rails.right, iTrapezoid > 0, texturelength );
		world_geometry::replace_in_world(vertices, job.userdata, Geometry1[0], GL_TRIANGLE_STRIP);
        vertices.clear(); // reuse the scratchpad
        Segment->RenderLoft( vertices, m_origin, rails.left, iTrapezoid > 0, texturelength );
		world_geometry::replace_in_world(vertices, job.userdata, Geometry1[1], GL_TRIANGLE_STRIP);
    }
}

// a rail left whole, or the one drawn from afar in place of a cut one
void TTrack::keepRail( int const path, bool const cut, gfx::geometry_handle const &chunk ) {

    if( false == cut ) {
        ( path ? Geometry2 : Geometry1 ).emplace_back( chunk );
    }
    GeometryFar[ path ].emplace_back( chunk );
}

// the rails drawn from afar are kept only where they differ from the ones drawn near the camera
void TTrack::dropUselessFar() {

    for( std::size_t path = 0; path < GeometryFar.size(); ++path ) {
        if( false == track_rails::cut_rails( *this ) || std::ranges::equal( GeometryFar[ path ], path ? Geometry2 : Geometry1 ) ) {
            GeometryFar[ path ].clear();
        }
    }
}

void TTrack::createPlainRail( RailJob const &rails, int const side, float const texturelength, gfx::vertex_array &vertices ) {

    auto const &job { rails.job };
    auto const nnumPts { track_rail_profile( m_profile1.second ).size() / 2 };
    auto const open { eType == tt_Normal && ( trPrev == nullptr || trNext == nullptr ) };
    auto const &profile { side > 0 ? rails.right : rails.left };
    auto const cut { eType == tt_Normal && iTrapezoid == 0 && lay_rail( rails.layout, rails.drawing, profile, { .path = 0, .side = side, .texturelength = texturelength, .from = track_rails::blade_runon( *this, side ), .openstart = ( trPrev == nullptr ), .openend = ( trNext == nullptr ) }, Geometry1, GeometryCut1 ) };
    if( cut && false == track_rails::cut_rails( *this ) ) {
        return;
    }
    vertices.clear(); // reuse the scratchpad
    // the rail starts behind the heel of a blade running on into the track from the switch before it
    if( auto const runon { eType == tt_Normal && iTrapezoid == 0 ? track_rails::blade_runon( *this, side ) : 0.0 }; runon > 0.0 ) {
        Segment->RenderLoftSpan( vertices, m_origin, profile, { .side = side, .halfwidth = 0.5f * std::abs( fTrackWidth ), .texturelength = texturelength, .from = runon, .to = Segment->GetLength() } );
    }
    else {
        Segment->RenderLoft( vertices, m_origin, profile, iTrapezoid > 0, texturelength );
    }
    if( false == cut ) {
        cut_rail_joints( vertices, nnumPts, texturelength, eType == tt_Normal && iTrapezoid == 0 ? track_rails::blade_runon( *this, side ) : 0.0, side );
    }
    if( open && false == cut ) {
        // no wheel runs over the open ends of a track, they aren't worn
        track_rails::cut_faces( vertices, nnumPts, trPrev == nullptr, trNext == nullptr, job.bank, GeometryCut1, false );
    }
    keepRail( 0, cut, track_rails::insert_chunk( vertices, job.userdata, job.bank, GL_TRIANGLE_STRIP ) );
}

void TTrack::createSwitchRails( RailJob const &rails ) {

    // iglice liczone tylko dla zwrotnic
    gfx::vertex_array rpts3;
    gfx::vertex_array rpts4;
    create_track_blade_profile( rpts3, rpts4 );
    // TODO, TBD: change all track geometry to triangles, to allow packing data in less, larger buffers
    auto const nnumPts { track_rail_profile( m_profile1.second ).size() / 2 };
    auto const dense { std::max( blade( 0 ).valid ? blade( 0 ).heel : 0.0, blade( 1 ).valid ? blade( 1 ).heel : 0.0 ) };
    SwitchExtension->Segments[ 0 ]->set_dense( dense );
    SwitchExtension->Segments[ 1 ]->set_dense( dense );
    m_materialcut2 = track_rails::cut_material( m_material2 );
    gfx::vertex_array vertices;
    // the blades
    for_each_railed_path( *this, [ this, &rails, &rpts3, &rpts4, &vertices, nnumPts ]( int const Path, material_handle const Material ) {
        auto const &job { rails.job };
        auto const side { blade_side( Path ) };
        loft_blade( Path, side > 0 ? rails.right : rails.left, side > 0 ? rpts3 : rpts4, texture_length( Material ), vertices );
        // no wheel runs over the tips of the blades, they aren't worn
        track_rails::cut_faces( vertices, nnumPts, true, false, job.bank, Path ? GeometryCut2 : GeometryCut1, false );
        keepRail( Path, false, track_rails::insert_chunk( vertices, job.userdata, job.bank, GL_TRIANGLE_STRIP ) );
        vertices.clear(); } );
    for_each_railed_path( *this, [ this, &rails, &vertices ]( int const Path, material_handle const Material ) {
        auto const texturelength { texture_length( Material ) };
        auto const side { blade_side( Path ) };
        auto const &rail { side > 0 ? rails.right : rails.left };
        // fixed parts
        // szyna za iglicą
        createFixedRail( rails, Path, rail, side, texturelength );
        createJointRail( rails.job, Path, rail, texturelength, vertices );
        // other rail, full length; on the diverging path potentially minus part touched by wheels of vehicle going straight
        createWholeRail( rails, Path, side > 0 ? rails.left : rails.right, -side, texturelength ); } );
}

// rail behind the blade
void TTrack::createFixedRail( RailJob const &rails, int const path, gfx::vertex_array const &profile, int const side, float const texturelength ) {

    auto const &job { rails.job };
    auto const cut { lay_rail( rails.layout, rails.drawing, profile, { .path = path, .side = side, .texturelength = texturelength, .from = track_rails::blade_length( *this, path ) }, path ? Geometry2 : Geometry1, path ? GeometryCut2 : GeometryCut1 ) };
    if( cut && false == track_rails::cut_rails( *this ) ) {
        return;
    }
    gfx::vertex_array vertices;
    if( auto const &shape { blade( path ) }; shape.valid ) {
        SwitchExtension->Segments[ path ]->RenderLoftSpan( vertices, m_origin, profile, { .side = side, .halfwidth = 0.5f * std::abs( fTrackWidth ), .texturelength = texturelength, .from = shape.heel, .to = SwitchExtension->Segments[ path ]->GetLength() } );
    }
    else {
        SwitchExtension->Segments[ path ]->RenderLoft( vertices, m_origin, profile, false, texturelength, 1.0, track_rails::blade_steps( *this, path ) );
    }
    if( false == cut ) {
        cut_switch_joints( vertices, track_rail_profile( m_profile1.second ).size() / 2, texturelength, track_rails::blade_length( *this, path ), path, side );
    }
    keepRail( path, cut, track_rails::insert_chunk( vertices, job.userdata, job.bank, GL_TRIANGLE_STRIP ) );
}

// rail along the whole path
void TTrack::createWholeRail( RailJob const &rails, int const path, gfx::vertex_array const &profile, int const side, float const texturelength ) {

    auto const &job { rails.job };
    auto const cut { lay_rail( rails.layout, rails.drawing, profile, { .path = path, .side = side, .texturelength = texturelength, .from = 0.0 }, path ? Geometry2 : Geometry1, path ? GeometryCut2 : GeometryCut1 ) };
    if( cut && false == track_rails::cut_rails( *this ) ) {
        return;
    }
    gfx::vertex_array vertices;
    SwitchExtension->Segments[ path ]->RenderLoft( vertices, m_origin, profile, false, texturelength, 1.0, jointLength );
    if( false == cut ) {
        cut_switch_joints( vertices, track_rail_profile( m_profile1.second ).size() / 2, texturelength, 0.0, path, side );
    }
    keepRail( path, cut, track_rails::insert_chunk( vertices, job.userdata, job.bank, GL_TRIANGLE_STRIP ) );
}

// part of the diverging rail touched by wheels of vehicle going straight, laid with the first path
void TTrack::createJointRail( GeometryJob const &job, int const path, gfx::vertex_array const &rail, float const texturelength, gfx::vertex_array &vertices ) {

    if( path == 0 && jointLength > 0 ) {
        SwitchExtension->Segments[ 1 ]->RenderLoft( vertices, m_origin, rail, false, texturelength, 1.0, 0, jointLength );
        ( path ? Geometry2 : Geometry1 ).emplace_back( track_rails::insert_chunk( vertices, job.userdata, job.bank, GL_TRIANGLE_STRIP ) );
        vertices.clear();
    }
}

// a profile of a road or a river along the track
void TTrack::loftStrip( GeometryJob const &job, gfx::vertex_array const &profile, float const texturelength, geometryhandle_sequence &geometry ) const {

    gfx::vertex_array vertices;
    Segment->RenderLoft( vertices, m_origin, profile, iTrapezoid > 0, texturelength );
    geometry.emplace_back( world_geometry::insert_in_world( vertices, job.userdata, job.bank, GL_TRIANGLE_STRIP ) );
}

void TTrack::createRoadGeometry( GeometryJob const &job ) {

    gfx::vertex_array bpts1; // punkty głównej płaszczyzny przydają się do robienia boków
    if (m_material1 || m_material2) {
        // punkty się przydadzą, nawet jeśli nawierzchni nie ma
        create_road_profile( bpts1 );
    }
    if (m_material1) // jeśli podana była tekstura, generujemy trójkąty
    { // tworzenie trójkątów nawierzchni szosy
        loftStrip( job, bpts1, texture_length( m_material1 ), Geometry1 );
    }
    if (m_material2)
    { // pobocze drogi - poziome przy przechyłce (a może krawężnik i chodnik zrobić jak w Midtown Madness 2?)
        auto const side{ std::abs( fTexWidth ) }; // szerokść podsypki na zewnątrz szyny albo pobocza
        auto const slop{ std::abs( fTexSlope ) }; // brzeg zewnętrzny
        auto const texturelength { texture_length( m_material2 ) };
        gfx::vertex_array rpts1;
        gfx::vertex_array rpts2; // współrzędne przekroju i mapowania dla prawej i lewej strony
        create_road_side_profile( rpts1, rpts2, bpts1 );
        if( fTexHeight1 >= 0.0 || slop != 0.0 ) {
            // tylko jeśli jest z prawej
            loftStrip( job, rpts1, texturelength, Geometry2 );
        }
        if( fTexHeight1 >= 0.0 || side != 0.0 ) {
            // tylko jeśli jest z lewej
            loftStrip( job, rpts2, texturelength, Geometry2 );
        }
    }
}

void TTrack::createCrossroadsGeometry( GeometryJob const &job ) {

    // ustalenie współrzędnych środka - przecięcie Point1-Point2 z CV4-Point4
    std::array<double, 4> a; // kąty osi ulic wchodzących
	std::array<glm::dvec3, 4> p; // punkty się przydadzą do obliczeń
    // na razie połowa odległości pomiędzy Point1 i Point2, potem się dopracuje
    a[1] = 0.5;
    a[0] = a[1]; // parametr do poszukiwania przecięcia łuków
    // modyfikować a[0] i a[1] tak, aby trafić na przecięcie odcinka 34
    p[0] = SwitchExtension->Segments[0]->FastGetPoint(a[0]); // współrzędne środka pierwszego odcinka
    p[1] = SwitchExtension->Segments[1]->FastGetPoint(a[1]); //-//- drugiego
	glm::dvec3 oxz = p[0]; // punkt mapowania środka tekstury skrzyżowania
    p[0] = SwitchExtension->Segments[0]->GetDirection1(); // Point1 - pobranie wektorów kontrolnych
    p[1] = SwitchExtension->Segments[1]->GetDirection2(); // Point3 (bo zamienione)
    p[2] = SwitchExtension->Segments[0]->GetDirection2(); // Point2
    p[3] = SwitchExtension->Segments[1]->GetDirection1(); // Point4 (bo zamienione)
    a[0] = atan2(-p[0].x, p[0].z); // kąty stycznych osi dróg
    a[1] = atan2(-p[1].x, p[1].z);
    a[2] = atan2(-p[2].x, p[2].z);
    a[3] = atan2(-p[3].x, p[3].z);
    p[0] = SwitchExtension->Segments[0]->FastGetPoint_0(); // Point1 - pobranie współrzędnych końców
    p[1] = SwitchExtension->Segments[1]->FastGetPoint_1(); // Point3
    p[2] = SwitchExtension->Segments[0]->FastGetPoint_1(); // Point2
    p[3] = SwitchExtension->Segments[1]->FastGetPoint_0(); // Point4 - przy trzech drogach pokrywa się z Point1
    // 2014-07: na początek rysować brzegi jak dla łuków
    // punkty brzegu nawierzchni uzyskujemy podczas renderowania boków (bez sensu, ale najszybciej było zrobić)
    int pointcount;
    if( SwitchExtension->iRoads == 3 ) {
        // mogą być tylko 3 drogi zamiast 4
        pointcount =
            SwitchExtension->Segments[ 0 ]->RaSegCount()
            + SwitchExtension->Segments[ 1 ]->RaSegCount()
            + SwitchExtension->Segments[ 2 ]->RaSegCount();
    }
    else {
        pointcount =
            SwitchExtension->Segments[ 2 ]->RaSegCount()
            + SwitchExtension->Segments[ 3 ]->RaSegCount()
            + SwitchExtension->Segments[ 4 ]->RaSegCount()
            + SwitchExtension->Segments[ 5 ]->RaSegCount();
    }
    if (SwitchExtension->vPoints.empty())
    { // jeśli tablica punktów nie jest jeszcze utworzona, zliczamy punkty i tworzymy ją
        // we'll need to add couple extra points for the complete fan we'll build
        SwitchExtension->vPoints.resize(pointcount + SwitchExtension->iRoads);
    }
    glm::vec3 *b =
        SwitchExtension->bPoints ?
            nullptr :
            SwitchExtension->vPoints.data(); // zmienna robocza, NULL gdy tablica punktów już jest wypełniona
    gfx::vertex_array bpts1; // punkty głównej płaszczyzny przydają się do robienia boków
    if (m_material1 || m_material2) { // punkty się przydadzą, nawet jeśli nawierzchni nie ma
        create_road_profile( bpts1, true );
    }
    // najpierw renderowanie poboczy i zapamiętywanie punktów
    // problem ze skrzyżowaniami jest taki, że teren chce się pogrupować wg tekstur, ale zaczyna od nawierzchni
    // sama nawierzchnia nie wypełni tablicy punktów, bo potrzebne są pobocza
    // ale pobocza renderują się później, więc nawierzchnia nie załapuje się na renderowanie w swoim czasie
    if( m_material2 ) {
        createCrossroadsVerges( job, bpts1, b );
    }
    // renderowanie nawierzchni na końcu
    double sina0 = sin(a[0]);
    double cosa0 = cos(a[0]);
    if( false == SwitchExtension->bPoints // jeśli tablica nie wypełniona
     && b != nullptr ) {
        SwitchExtension->bPoints = true; // tablica punktów została wypełniona
    }

    if( m_material1 ) {
        createCrossroadsSurface( job, oxz, sina0, cosa0, pointcount );
    }
}

// pobocze drogi - poziome przy przechyłce (a może krawężnik i chodnik zrobić jak w Midtown Madness 2?)
void TTrack::createCrossroadsVerges( GeometryJob const &job, gfx::vertex_array const &road, glm::vec3 *&points ) {

    gfx::vertex_array rpts1;
    gfx::vertex_array rpts2; // współrzędne przekroju i mapowania dla prawej i lewej strony
    create_road_side_profile( rpts1, rpts2, road, true );
    // Ra 2014-07: trzeba to przerobić na pętlę i pobierać profile (przynajmniej 2..4) z sąsiednich dróg
    auto const side{ std::abs( fTexWidth ) }; // szerokść podsypki na zewnątrz szyny albo pobocza
    auto const texturelength{ texture_length( m_material2 ) };
    if( false == ( fTexHeight1 >= 0.0 || side != 0.0 ) ) {
        return;
    }
    if (SwitchExtension->iRoads == 4)
    { // pobocza do trapezowatej nawierzchni - dodatkowe punkty z drugiej strony odcinka
        for( auto const index : { 2, 3, 4, 5 } ) {
            loftCrossroadsVerge( job, index, rpts2, texturelength, points );
        }
    }
    else {
        // punkt 3 pokrywa się z punktem 1, jak w zwrotnicy; połączenie 1->2 nie musi być prostoliniowe
        // z P2 do P4, z P4 do P3=P1 (odwrócony), z P1 do P2
        for( auto const index : { 2, 1, 0 } ) {
            loftCrossroadsVerge( job, index, rpts2, texturelength, points );
        }
    }
}

void TTrack::loftCrossroadsVerge( GeometryJob const &job, int const index, gfx::vertex_array const &profile, float const texturelength, glm::vec3 *&points ) {

    bool const render { m_material2 != 0 }; // renderować nie trzeba, ale trzeba wyznaczyć punkty brzegowe nawierzchni
    gfx::vertex_array vertices;
    SwitchExtension->Segments[ index ]->RenderLoft( vertices, m_origin, profile, true, texturelength, 1.0, 0, 0, {}, &points, render );
    if( true == render ) {
        Geometry2.emplace_back( world_geometry::insert_in_world( vertices, job.userdata, job.bank, GL_TRIANGLE_STRIP ) );
    }
}

void TTrack::createCrossroadsSurface( GeometryJob const &job, glm::dvec3 const &oxz, double const sina0, double const cosa0, int const pointcount ) {

    double u;
    double v;
    auto const texturelength { texture_length( m_material1 ) };
    gfx::vertex_array vertices;
    // jeśli podana tekstura nawierzchni
    // we start with a vertex in the middle...
    vertices.emplace_back(
        glm::vec3{
            oxz.x - m_origin.x,
            oxz.y - m_origin.y,
            oxz.z - m_origin.z },
        glm::vec3{ 0.0f, 1.0f, 0.0f },
        glm::vec2{ 0.5f, 0.5f } );
    // ...and add one extra vertex to close the fan...
    u = ( SwitchExtension->vPoints[ 0 ].x - oxz.x + m_origin.x ) / texturelength;
    v = ( SwitchExtension->vPoints[ 0 ].z - oxz.z + m_origin.z ) / ( fTexRatio1 * texturelength );
    vertices.emplace_back(
        glm::vec3 {
            SwitchExtension->vPoints[ 0 ].x,
            SwitchExtension->vPoints[ 0 ].y,
            SwitchExtension->vPoints[ 0 ].z },
        glm::vec3{ 0.0f, 1.0f, 0.0f },
        // mapowanie we współrzędnych scenerii
        glm::vec2{
             cosa0 * u + sina0 * v + 0.5,
            -sina0 * u + cosa0 * v + 0.5 } );
    // ...then draw the precalculated rest
    for (int i = pointcount + SwitchExtension->iRoads - 1; i >= 0; --i) {
        // mapowanie we współrzędnych scenerii
        u = ( SwitchExtension->vPoints[ i ].x - oxz.x + m_origin.x ) / texturelength;
        v = ( SwitchExtension->vPoints[ i ].z - oxz.z + m_origin.z ) / ( fTexRatio1 * texturelength );
        vertices.emplace_back(
            glm::vec3 {
                SwitchExtension->vPoints[ i ].x,
                SwitchExtension->vPoints[ i ].y,
                SwitchExtension->vPoints[ i ].z },
            glm::vec3{ 0.0f, 1.0f, 0.0f },
            // mapowanie we współrzędnych scenerii
            glm::vec2{
                 cosa0 * u + sina0 * v + 0.5,
                -sina0 * u + cosa0 * v + 0.5 } );
    }
    Geometry1.emplace_back(world_geometry::insert_in_world(vertices, job.userdata, job.bank, GL_TRIANGLE_FAN));
}

void TTrack::createRiverGeometry( GeometryJob const &job ) {

    gfx::vertex_array bpts1; // punkty głównej płaszczyzny przydają się do robienia boków
    if (m_material1 || m_material2) { // punkty się przydadzą, nawet jeśli nawierzchni nie ma
        create_road_profile( bpts1 );
    }
    if (m_material1) // jeśli podana była tekstura, generujemy trójkąty
    { // tworzenie trójkątów nawierzchni szosy
        loftStrip( job, bpts1, fTexLength, Geometry1 );
    }
    if (m_material2)
    { // pobocze drogi - poziome przy przechyłce (a może krawężnik i chodnik zrobić jak w Midtown Madness 2?)
        gfx::vertex_array rpts1;
        gfx::vertex_array rpts2; // współrzędne przekroju i mapowania dla prawej i lewej strony
        create_road_side_profile( rpts1, rpts2, bpts1 );
        loftStrip( job, rpts1, fTexLength, Geometry2 );
        loftStrip( job, rpts2, fTexLength, Geometry2 );
    }
}

void TTrack::RenderDynSounds() const
{ // odtwarzanie dźwięków pojazdów jest niezależne od ich wyświetlania
    for( auto dynamic : Dynamics ) {
        dynamic->RenderSounds();
    }
};
//---------------------------------------------------------------------------
bool TTrack::SetConnections(int i)
{ // przepisanie aktualnych połączeń toru do odpowiedniego segmentu
    if (SwitchExtension)
    {
        SwitchExtension->pNexts[i] = trNext;
        SwitchExtension->pPrevs[i] = trPrev;
        SwitchExtension->iNextDirection[i] = iNextDirection;
        SwitchExtension->iPrevDirection[i] = iPrevDirection;
        if (eType == tt_Switch)
        { // zwrotnica jest wyłącznie w punkcie 1, więc tor od strony Prev jest zawsze ten sam
            SwitchExtension->pPrevs[i ^ 1] = trPrev;
            SwitchExtension->iPrevDirection[i ^ 1] = iPrevDirection;
        }
        if (i)
            Switch(0); // po przypisaniu w punkcie 4 włączyć stan zasadniczy
        return true;
    }
    Error("Cannot set connections");
    return false;
}

namespace {

using switch_joints::JoinedEndCode;
using switch_joints::BindSwitch;

// the code of an end of a path of the switch, as the switch joined there has it: 0 the start, 1 the end of the first path, 3 of the second one
int own_end_code( int const Path, int const End ) {

    if( End == 0 ) {
        return 0;
    }
    return ( Path ? 3 : 1 );
}

// the free end of a path of the switch joined to the end of another switch in the same point, and that one joined back to it; the
// other switch, none: not joined
TTrack const *join_switch_end( TTrack &Switch, int const Path, int const End ) {

    auto &own { *Switch.SwitchExtension };
    if( ( End ? own.pNexts[ Path ] : own.pPrevs[ Path ] ) != nullptr || own.Segments[ Path ] == nullptr ) {
        return nullptr;
    }
    auto const point { End ? own.Segments[ Path ]->FastGetPoint_1() : own.Segments[ Path ]->FastGetPoint_0() };
    auto const [ other, endpoint ] { simulation::Region->find_path( point, &Switch ) };
    if( other == nullptr || other == &Switch || other->eType != tt_Switch || other->SwitchExtension == nullptr || endpoint < 2 || endpoint > 5 ) {
        return nullptr;
    }
    auto &theirs { *other->SwitchExtension };
    if( End == 0 ) {
        own.pPrevs[ 0 ] = other;
        own.pPrevs[ 1 ] = other;
        own.iPrevDirection[ 0 ] = JoinedEndCode( endpoint );
        own.iPrevDirection[ 1 ] = own.iPrevDirection[ 0 ];
    }
    else {
        own.pNexts[ Path ] = other;
        own.iNextDirection[ Path ] = JoinedEndCode( endpoint );
    }
    switch_joints::AttachAtSwitch( theirs, endpoint, &Switch, own_end_code( Path, End ) );
    BindSwitch( *other );
    return other;
}

} // namespace

std::vector<TTrack const *> TTrack::join_switches()
{
    std::vector<TTrack const *> joined;
    if( eType != tt_Switch || SwitchExtension == nullptr || simulation::Region == nullptr ) {
        return joined;
    }
    for( int path = 0; path < 2; ++path ) {
        for( int end = 0; end < 2; ++end ) {
            if( auto const *other { join_switch_end( *this, path, end ) }; other != nullptr ) {
                joined.push_back( other );
            }
        }
    }
    BindSwitch( *this );
    return joined;
}

void TTrack::JointsChanged() {

    ++s_layoutstamp;
}

namespace {

// rozłączenie toru sąsiedniego od obrotnicy, jeśli jest; Direction: 0 - dołączony Point1, 1 - dołączony Point2
void detachNeighbour( TTrack *Neighbour, int const Direction ) {

    if( Neighbour == nullptr ) { return; }
    if( Direction != 0 ) {
        Neighbour->trNext = nullptr; // rozłączamy od Point2
    }
    else {
        Neighbour->trPrev = nullptr; // rozłączamy od Point1
    }
}

} // namespace

// przekładanie zwrotnicy
void TTrack::throw_switch( int const Path, float const Speed, float const Delay )
{
    if (Speed > 0.f) // prędkość liniowa ruchu iglic
        SwitchExtension->fOffsetSpeed = Speed; // prędkość łatwiej zgrać z animacją modelu
    if (Delay >= 0.f) // dodatkowy ruch drugiej iglicy (zamknięcie nastawnicze)
        SwitchExtension->fOffsetDelay = Delay;
    int const i = Path & 1; // ograniczenie błędów !!!!
    SwitchExtension->fDesiredOffset =
        i ? fMaxOffset + SwitchExtension->fOffsetDelay : -SwitchExtension->fOffsetDelay;
    SwitchExtension->CurrentIndex = i;
    Segment = SwitchExtension->Segments[i]; // wybranie aktywnej drogi - potrzebne to?
    trNext = SwitchExtension->pNexts[i]; // przełączenie końców
    trPrev = SwitchExtension->pPrevs[i];
    iNextDirection = SwitchExtension->iNextDirection[i];
    iPrevDirection = SwitchExtension->iPrevDirection[i];
    fRadius = fRadiusTable[i]; // McZapkie: wybor promienia toru
    //-1 oznacza maksymalną prędkość, a dalsze ujemne to ograniczenie na bok
    fVelocity = switch_speed::PathLimit( SwitchExtension->Speeds(), i );
    if (SwitchExtension->pOwner ? SwitchExtension->pOwner->RaTrackAnimAdd(this) :
                                  true) // jeśli nie dodane do animacji
    { // nie ma się co bawić
        SwitchExtension->fOffset = SwitchExtension->fDesiredOffset;
        // przeliczenie położenia iglic; czy zadziała na niewyświetlanym sektorze w VBO?
        RaAnimate();
    }
}

// blokowanie (0, szukanie torów) lub odblokowanie (1, rozłączenie) obrotnicy
void TTrack::set_turntable( int const State )
{
    // the thread laying out the sleepers reads the directories of the cells and the links of the tracks with no lock
    track_sleepers::settle_background();
    // 1 releases the turntable to turn and 0 locks it, as the comment above says: the state is kept in CurrentIndex, which
    // RaAnimate() and InMovement() take as 0 locked (not animated), 1 turning
    if (State)
    { // 1: rozłączenie sąsiednich torów od obrotnicy
        detachNeighbour( trPrev, iPrevDirection ); // tor od Point1 obrotnicy
        detachNeighbour( trNext, iNextDirection ); // tor od Point2 obrotnicy
        trPrev = nullptr;
        trNext = trPrev; // na końcu rozłączamy obrotnicę (wkaźniki do sąsiadów już niepotrzebne)
        fVelocity = 0.0; // AI, nie ruszaj się!
        // the ends leave the lookup directories of their cells before they move, as they're registered there
        node_ends::TableReleased( *simulation::Region, this );
        if (SwitchExtension->pOwner)
            SwitchExtension->pOwner->RaTrackAnimAdd(this); // dodanie do listy animacyjnej
    }
    else
    { // 0: ustalenie finalnego położenia (gdy nie było animacji)
        RaAnimate(); // ostatni etap animowania
        // zablokowanie pozycji i połączenie do sąsiednich torów
        // the ends go into the lookup directories of the cells they're locked in
        node_ends::TableLocked( *simulation::Region, this );
        simulation::Region->TrackJoin( this );
        if (trNext || trPrev)
        {
            fVelocity = 6.0; // jazda dozwolona
            if( trPrev
             && trPrev->fVelocity == 0.0 ) {
                // ustawienie 0 da możliwość zatrzymania AI na obrotnicy
                trPrev->VelocitySet( 6.0 ); // odblokowanie dołączonego toru do jazdy
            }
            if( trNext
             && trNext->fVelocity == 0.0 ) {
                trNext->VelocitySet( 6.0 );
            }
            if( SwitchExtension->evPlus ) { // w starych sceneriach może nie być
                // potwierdzenie wykonania (np. odpala WZ)
                simulation::Events.AddToQuery( SwitchExtension->evPlus, nullptr );
            }
        }
    }
    SwitchExtension->CurrentIndex = State; // zapamiętanie stanu zablokowania
}

bool TTrack::Switch(int i, float const t, float const d)
{ // przełączenie torów z uruchomieniem animacji
    if (SwitchExtension) { // tory przełączalne mają doklejkę
        if (eType == tt_Switch)
        {
            throw_switch( i, t, d );
            return true;
        }
        else if (eType == tt_Table)
        {
            set_turntable( i );
            return true;
        }
        else if (eType == tt_Cross)
        { // to jest przydatne tylko do łączenia odcinków
            i &= 1;
            SwitchExtension->CurrentIndex = i;
            Segment = SwitchExtension->Segments[i]; // wybranie aktywnej drogi - potrzebne to?
            trNext = SwitchExtension->pNexts[i]; // przełączenie końców
            trPrev = SwitchExtension->pPrevs[i];
            iNextDirection = SwitchExtension->iNextDirection[i];
            iPrevDirection = SwitchExtension->iPrevDirection[i];
            return true;
        }
    }
    if (iCategoryFlag == 1)
        iDamageFlag = (iDamageFlag & 127) + 128 * (i & 1); // przełączanie wykolejenia
    else
        Error("Cannot switch normal track");
    return false;
};

int TTrack::nose_set() const {

    return ( SwitchExtension->fOffset > 0.5f * fMaxOffset ? 1 : 0 );
}

double TTrack::nose_throw() const {

    return ( fMaxOffset > 0.f ? std::clamp( static_cast<double>( SwitchExtension->fOffset / fMaxOffset ), 0.0, 1.0 ) : nose_set() );
}

namespace {

// the vehicle (o) ran through the switch, its blades pushed over already: the switch is damaged, the log and the scenery
// told, and a vehicle that did it too fast derails (physics.derailment new)
void mark_run_through( TTrack const &Track, TDynamicObject &o ) {

    auto const speed { o.GetVelocity() };
    Track.SwitchExtension->m_runthrough = true;
    WriteLog( switch_fork::run_through_text( Track.name(), o.name(), speed ) );
    simulation::State.report_run_through( Track, o, speed );
    if( false == switch_fork::run_through_derails( speed )
     || o.physics->DamageFlag.HasAll( VehicleDamage::derailed )
     || DebugModeFlag ) {
        return;
    }
    auto const rules { switch_fork::configured_rules() };
    auto const why { std::format(
        "running through switch \"{}\" set the other way at {:.0f} km/h, more than the {:.0f} km/h its blades and lock are taken to stand",
        Track.name(), speed, switch_fork::run_through_speed ) };
    if( rules.derails ) {
        o.physics->derail_at_switch( 0, derailment::reason::run_through, why );
    }
    else if( rules.tells_derail ) {
        WriteLog( "derailment monitor: " + o.name() + " derailed " + why );
    }
}

// the switch run through against the way it's set: the event of that queued, the blades pushed over, a vehicle derailed at a movable nose
void trail_switch( TTrack &Track, int const i, TDynamicObject *o ) {

    if( i == Track.SwitchExtension->CurrentIndex ) {
        return;
    }
    // a vehicle running on the rails of the scenery: not one laid onto the tracks as the scenery loads, nor one at a stand
    auto const runsthrough {
        o != nullptr
     && simulation::is_ready
     && ( Track.iCategoryFlag & 1 ) != 0
     && TestFlag( o->physics->CategoryFlag, 1 )
     && o->GetVelocity() > 0.01
     && switch_fork::runs_through( i, Track.SwitchExtension->CurrentIndex ) };
    switch (i)
    {
    case 0:
        if (Track.SwitchExtension->evPlus)
            simulation::Events.AddToQuery(Track.SwitchExtension->evPlus, o); // dodanie do kolejki
        break;
    case 1:
        if (Track.SwitchExtension->evMinus)
            simulation::Events.AddToQuery(Track.SwitchExtension->evMinus, o); // dodanie do kolejki
        break;
    default:
        // a switch has no other paths
        break;
    }
    Track.Switch(i); // jeśli się tu nie przełączy, to każdy pojazd powtórzy event rozrprucia
    if( Track.SwitchExtension->m_movablenose && o != nullptr ) {
        // the wheels can't push the nose of the frog over, the vehicle runs off the rails at it
        o->physics->Derail( TRAILED_SWITCH );
    }
    if( runsthrough ) {
        mark_run_through( Track, *o );
    }
}

} // namespace

bool TTrack::run_through() const {

    return eType == tt_Switch && SwitchExtension != nullptr && SwitchExtension->m_runthrough;
}

bool TTrack::throw_refused( int const State ) const {

    if( false == run_through()
     || ( State & 1 ) == SwitchExtension->CurrentIndex ) {
        return false;
    }
    auto const rules { switch_fork::configured_rules() };
    if( false == SwitchExtension->m_throwrefusaltold ) {
        if( rules.refuses_throws ) {
            SwitchExtension->m_throwrefusaltold = true;
            WriteLog( "switch " + name() + " was run through: out of use until checked, its throws refused" );
        }
        else if( rules.tells_damage ) {
            SwitchExtension->m_throwrefusaltold = true;
            WriteLog( "derailment monitor: switch " + name() + " was run through, physics.derailment new refuses its throws" );
        }
    }
    return rules.refuses_throws;
}

bool TTrack::SwitchForced(int i, TDynamicObject *o)
{ // rozprucie rozjazdu
    ++s_changestamp;
    if (SwitchExtension) {
        if (eType == tt_Switch)
        { //
            trail_switch( *this, i, o );
        }
        else if (eType == tt_Cross)
        { // ustawienie wskaźnika na wskazany segment
            Segment = SwitchExtension->Segments[i];
        }
    }
    return true;
};

// picks one of the routes through a crossroads for a driver heading for it
int TTrack::RouteDraw() const {

    auto const count { std::min( RouteCount(), static_cast<int>( m_routeweights.size() ) ) };
    auto total { 0.0 };
    for( int route = 0; route < count; ++route ) {
        total += std::max( 0.f, m_routeweights[ route ] );
    }
    if( total <= 0.0 ) {
        // even odds, the way it's always been for the crossroads of the scenery
        return 1 + static_cast<int>( std::floor( Random( static_cast<double>( RouteCount() ) - 0.001 ) ) );
    }
    auto draw { Random( total ) };
    auto last { 1 };
    for( int route = 0; route < count; ++route ) {
        if( m_routeweights[ route ] <= 0.f ) { continue; }
        last = route + 1;
        draw -= m_routeweights[ route ];
        if( draw < 0.0 ) { break; }
    }
    return last;
}

int TTrack::CrossSegment(int from, int into)
{ // ustawienie wskaźnika na segement w pożądanym kierunku (into) od strony (from)
    // zwraca kod segmentu, z kierunkiem jazdy jako znakiem ±
    int i = 0;
    switch (into)
    {
    case 0: // stop
        break;
    case 1: // left
        i = SwitchExtension->iRoads == 4 ? iLewo4[from] : iLewo3[from];
        break;
    case 2: // right
        i = SwitchExtension->iRoads == 4 ? iPrawo4[from] : iPrawo3[from];
        break;
    case 3: // stright
        i = SwitchExtension->iRoads == 4 ? iProsto4[from] : iProsto3[from];
        break;
    default:
        break;
    }
    if (i)
    {
        Segment = SwitchExtension->Segments[abs(i) - 1];
    }
    return i;
};

void TTrack::RaAnimListAdd(TTrack *t) const
{ // dodanie toru do listy animacyjnej
    if (t != nullptr && SwitchExtension != nullptr)
    {
        if (t == this)
            return; // siebie nie dodajemy drugi raz do listy
        if (!t->SwitchExtension)
            return; // nie podlega animacji
        if (SwitchExtension->pNextAnim)
        {
            if (SwitchExtension->pNextAnim == t)
                return; // gdy już taki jest
            else
                SwitchExtension->pNextAnim->RaAnimListAdd(t);
        }
        else
        {
            SwitchExtension->pNextAnim = t;
            t->SwitchExtension->pNextAnim = nullptr; // nowo dodawany nie może mieć ogona
        }
    }
};

int TTrack::blade_side( int const Path ) const {

    return ( SwitchExtension->RightSwitch == ( Path == 0 ) ? 1 : -1 );
}

float TTrack::blade_opening_most() const {

    return blade( 0 ).valid || blade( 1 ).valid ? static_cast<float>( blades_throw() ) : fMaxOffset;
}

float TTrack::blade_opening( int const Path ) const {

    auto const opening { Path == 0 ? SwitchExtension->fOffset2 : fMaxOffset - SwitchExtension->fOffset1 };
    if( false == blade( Path ).valid ) {
        return opening;
    }
    return static_cast<float>( blades_throw() * std::clamp( static_cast<double>( opening ) / ( fMaxOffset + SwitchExtension->fOffsetDelay ), 0.0, 1.0 ) );
}

void TTrack::push_ground() {

    if( SwitchExtension->m_pushedground.empty() ) {
        return;
    }
    for( auto &pushed : SwitchExtension->m_pushedground ) {
        auto &sweep { SwitchExtension->m_sweeps[ pushed.blade ] };
        auto const opening { blade_opening( pushed.blade ) };
        track_bed::Sweep now { opening, opening, opening };
        if( simulation::is_ready && sweep.has_value() ) {
            now = { std::min( sweep->least, opening ), std::max( sweep->most, opening ), sweep->start };
        }
        // before the simulation goes the blades only come to where the scenery has them, and the ground lies as they stand
        if( sweep == now ) {
            continue;
        }
        sweep = now;
        if( simulation::is_ready ) {
            // for the snapshot
            m_sweptground.Clear( 0.0, blade_reach(), 1.0 );
        }
        relay_ground( pushed.blade );
    }
}

void TTrack::relay_ground( int const Blade ) {

    auto const &sweep { *SwitchExtension->m_sweeps[ Blade ] };
    track_blend::weighing const weighing { SwitchExtension->m_pushedblend.get() };
    auto const replace = []( gfx::vertex_array &&Vertices, gfx::userdata_array &&Userdata, gfx::geometry_handle const &Geometry ) {
        if( auto const *blending { track_blend::weighed() }; blending != nullptr ) {
            blending->weigh( Vertices, Userdata );
        }
        world_geometry::replace_in_world( Vertices, Userdata, Geometry, GL_TRIANGLE_STRIP ); };
    for( auto const &pushed : SwitchExtension->m_pushedground ) {
        if( pushed.blade == Blade ) { replace( pushed.ground.Mesh( sweep ), {}, pushed.geometry ); }
    }
    for( auto const &blanket : SwitchExtension->m_blankets ) {
        if( blanket.blade == Blade ) { replace( blanket.ground.Mesh( sweep ), blanket.ground.Marks( sweep ), blanket.geometry ); }
    }
}

void TTrack::swept_ground( DrawnSnow const &Stretches ) {

    m_sweptground = Stretches;
    if( eType != tt_Switch || Stretches.Stretches().empty() ) {
        return;
    }
    // the way the blades went isn't kept but that they did, so it's taken as the whole of it
    world_geometry::view_scope const view { m_origin };
    for( int blade = 0; blade < 2; ++blade ) {
        if( auto &sweep { SwitchExtension->m_sweeps[ blade ] }; sweep.has_value() ) {
            sweep = track_bed::Sweep { 0.f, std::max( blade_opening_most(), blade_opening( blade ) ), 0.f };
            relay_ground( blade );
        }
    }
}

void TTrack::loft_blade( int const Path, gfx::vertex_array const &Rail, gfx::vertex_array const &Blade, float const Texturelength, gfx::vertex_array &Vertices ) const {

    auto const opening { Path == 0 ? SwitchExtension->fOffset2 : fMaxOffset - SwitchExtension->fOffset1 };
    auto const offset { blade_side( Path ) * opening };
    if( auto const &shape { blade( Path ) }; shape.valid ) {
        auto const thrown { blades_throw() * std::clamp( static_cast<double>( opening ) / ( fMaxOffset + SwitchExtension->fOffsetDelay ), 0.0, 1.0 ) };
        std::vector<glm::dvec2> offsets;
        for( auto const &bend : shape.bends ) {
            offsets.emplace_back( bend.x, -thrown * bend.y );
        }
        auto const size { rail_dimensions() };
        auto const rise { track_sleepers::blade_rise( *this ) };
        auto const length { SwitchExtension->Segments[ Path ]->GetLength() };
        SwitchExtension->Segments[ Path ]->RenderLoftSpan( Vertices, m_origin, Rail, { .side = blade_side( Path ), .halfwidth = 0.5f * std::abs( fTrackWidth ), .texturelength = Texturelength, .from = shape.tip, .to = std::min( shape.heel, length ), .offsets = offsets, .extents = shape.extents, .walls = true, .drops = shape.drops, .head = { size.neck, size.crest }, .rise = rise } );
        // the blade running on past the end of the path goes on along the plain track joined there, whose rail starts behind the heel
        if( auto const *next { track_rails::runon_track( *this, Path ) }; next != nullptr && shape.heel > length + 1e-3 ) {
            auto const along = [&]( std::vector<glm::dvec2> const &Knots ) {
                std::vector<glm::dvec2> result;
                for( auto const &knot : Knots ) {
                    result.emplace_back( knot.x - length, knot.y );
                }
                return result; };
            next->Segment->RenderLoftSpan( Vertices, m_origin, Rail, { .side = blade_side( Path ), .halfwidth = 0.5f * std::abs( fTrackWidth ), .texturelength = Texturelength, .from = 0.0, .to = shape.heel - length, .offsets = along( offsets ), .extents = along( shape.extents ), .walls = true, .drops = along( shape.drops ), .head = { size.neck, size.crest }, .rise = rise } );
        }
        return;
    }
    auto const bladelength { track_rails::blade_steps( *this, Path ) };
    // composed from two parts: transition from blade to regular rail, and regular rail
    SwitchExtension->Segments[ Path ]->RenderLoft( Vertices, m_origin, Blade, true, Texturelength, 1.0, 0, bladelength / 2, { offset, offset / 2 } );
    SwitchExtension->Segments[ Path ]->RenderLoft( Vertices, m_origin, Rail, false, Texturelength, 1.0, bladelength / 2, bladelength, { offset / 2, 0.f } );
}

// lays the blades of the switch again, where they moved over to
void TTrack::relay_blades() const
{
    gfx::userdata_array empty_userdata;
    // iglice liczone tylko dla zwrotnic
    gfx::vertex_array rpts1;
    gfx::vertex_array rpts2;
    create_track_rail_profile( rpts1, rpts2 );
    gfx::vertex_array rpts3;
    gfx::vertex_array rpts4;
    create_track_blade_profile( rpts3, rpts4 );
    gfx::vertex_array vertices;
    auto const nnumPts { track_rail_profile( m_profile1.second ).size() / 2 };
    auto const replace_blade = [ &vertices, &empty_userdata, nnumPts ]( geometryhandle_sequence const &Geometry, geometryhandle_sequence const &Cuts ) {
        if( false == Cuts.empty() ) {
            gfx::vertex_array triangles;
            track_rails::cap_loft( vertices, nnumPts, true, false, triangles );
            auto userdata { track_rails::worn_userdata( triangles.size(), false ) };
            world_geometry::replace_in_world( triangles, userdata, Cuts[ 0 ], GL_TRIANGLES );
        }
        world_geometry::replace_in_world( vertices, empty_userdata, Geometry[ 0 ], GL_TRIANGLE_STRIP );
        vertices.clear(); };
    for_each_railed_path( *this, [ this, &rpts1, &rpts2, &rpts3, &rpts4, &vertices, &replace_blade ]( int const Path, material_handle const Material ) {
        auto const side { blade_side( Path ) };
        loft_blade( Path, side > 0 ? rpts1 : rpts2, side > 0 ? rpts3 : rpts4, texture_length( Material ), vertices );
        replace_blade( Path ? Geometry2 : Geometry1, Path ? GeometryCut2 : GeometryCut1 ); } );
}

// RaAnimate() for a switch, returns: whether the animation goes on
bool TTrack::animate_switch()
{
    bool m = true; // animacja trwa
    auto const v = SwitchExtension->fDesiredOffset - SwitchExtension->fOffset; // kierunek
    SwitchExtension->fOffset = static_cast<float>( SwitchExtension->fOffset + ( sign(v) * Timer::GetDeltaTime() * SwitchExtension->fOffsetSpeed ) );
    // Ra: trzeba dać to do klasy...
    SwitchExtension->fOffset1 = SwitchExtension->fOffset;
    SwitchExtension->fOffset2 = SwitchExtension->fOffset;
    if (SwitchExtension->fOffset1 > fMaxOffset)
        SwitchExtension->fOffset1 = fMaxOffset; // ograniczenie animacji zewnętrznej iglicy
    if (SwitchExtension->fOffset2 < 0.f)
        SwitchExtension->fOffset2 = 0.f; // ograniczenie animacji wewnętrznej iglicy
    if (v < 0.f)
    { // jak na pierwszy z torów
        if (SwitchExtension->fOffset <= SwitchExtension->fDesiredOffset)
        {
            SwitchExtension->fOffset = SwitchExtension->fDesiredOffset;
            m = false; // koniec animacji
        }
    }
    else
    { // jak na drugi z torów
        if (SwitchExtension->fOffset >= SwitchExtension->fDesiredOffset)
        {
            SwitchExtension->fOffset = SwitchExtension->fDesiredOffset;
            m = false; // koniec animacji
        }
    }
    // the blades are made in the local axes at the origin of the track, as in create_geometry()
    world_geometry::view_scope const view { m_origin };
    if( auto const nosethrow { SwitchExtension->m_movablenose ? nose_throw() : 0.0 };
        SwitchExtension->m_movablenose
     && SwitchExtension->m_nosethrow >= 0.0
     && ( std::abs( nosethrow - SwitchExtension->m_nosethrow ) >= 0.05
       || ( false == m && nosethrow != SwitchExtension->m_nosethrow ) )
     && false == Geometry1.empty() ) {
        // the nose of the frog goes over to the wing rail of the other track along with the blades, laid again in steps
        gfx::geometrybank_handle const bank { Geometry1.front().bank, 0 };
        GeometryFar = {};
        Geometry1.clear();
        Geometry2.clear();
        GeometryCut1.clear();
        GeometryCut2.clear();
        GeometryTreads.clear();
        GeometryCovers.clear();
        GeometryFringes.clear();
        GeometryBed.clear();
        SwitchExtension->m_pushedground.clear();
        SwitchExtension->m_blankets.clear();
        SwitchExtension->Geometry3 = gfx::geometry_handle{};
        create_geometry( bank );
    }
    // skip the geometry update if no geometry for this track was generated yet
    if( ( m_material1 != 0
       || m_material2 != 0 )
     && ( false == Geometry1.empty()
       || false == Geometry2.empty() ) ) {
        relay_blades();
        push_ground();
    }
    return m;
}

void TTrack::lay_turntable( float const Angle, glm::dvec3 const &Shift )
{
    SwitchExtension->fOffset = Angle;
    SwitchExtension->vTrans = Shift;
    double const hlen = 0.5 * SwitchExtension->Segments[ 0 ]->GetLength(); // połowa długości
    double const sina = -hlen * std::sin( glm::radians( Angle ) );
    double const cosa = -hlen * std::cos( glm::radians( Angle ) );
    // the angle and the shift of the model are in the local axes at the turntable: on a curved body the ends are worked
    // out in the view there and taken back into the world, the new segment is made outside it
    std::array<glm::dvec3, 2> ends;
    {
        world_geometry::view_scope const view{location()};
        auto const middle{location() + Shift}; // SwitchExtension->Segments[0]->FastGetPoint(0.5);
        ends[0] = world_geometry::world_point(middle + glm::dvec3(sina, 0.0, cosa));
        ends[1] = world_geometry::world_point(middle - glm::dvec3(sina, 0.0, cosa));
    }
    Segment->Init(ends[0], ends[1], 10.0); // nowy odcinek
    for( auto dynamic : Dynamics ) {
        // minimalny ruch, aby przeliczyć pozycję
        dynamic->Move( 0.000001 );
    }
    // NOTE: passing empty handle is a bit of a hack here. could be refactored into something more elegant
    create_geometry( {} );
}

void TTrack::restore_turntable( bool const Locked, float const Angle, glm::dvec3 const &Shift )
{
    set_turntable( 1 );
    if( Angle != SwitchExtension->fOffset || Shift != SwitchExtension->vTrans ) {
        lay_turntable( Angle, Shift );
    }
    if( Locked ) {
        // locked where it lies, not where its model says
        SwitchExtension->CurrentIndex = 0;
        set_turntable( 0 );
    }
}

// RaAnimate() for a turntable, returns: whether the animation goes on
bool TTrack::animate_turntable()
{
    // dla obrotnicy - szyny i podsypka
    if (SwitchExtension->pModel &&
        SwitchExtension->CurrentIndex) // 0=zablokowana się nie animuje
    { // trzeba każdorazowo porównywać z kątem modelu
        // //pobranie kąta z modelu
		auto ac = SwitchExtension->pModel ? SwitchExtension->pModel->GetContainer() : // pobranie głównego submodelu
		                                    nullptr;
        if( ac
         && ( ac->AngleGet() != SwitchExtension->fOffset
           || !( ac->TransGet() == SwitchExtension->vTrans ) ) ) { // czy przemieściło się od ostatniego sprawdzania

            lay_turntable(
                static_cast<float>( SwitchExtension->pModel->Angles().y // take into account orientation of the model
                + ac->AngleGet() ), // pobranie kąta z submodelu
                ac->TransGet() );
        } // animacja trwa nadal
    }
    else
        return false; // koniec animacji albo w ogóle nie połączone z modelem
    return true;
}

TTrack * TTrack::RaAnimate()
{ // wykonanie rekurencyjne animacji, wywoływane przed wyświetleniem sektora
    // zwraca wskaźnik toru wymagającego dalszej animacji
    if( SwitchExtension->pNextAnim )
        SwitchExtension->pNextAnim = SwitchExtension->pNextAnim->RaAnimate();
    bool m = true; // animacja trwa
    if (eType == tt_Switch) // dla zwrotnicy tylko szyny
        m = animate_switch();
    else if (eType == tt_Table)
        m = animate_turntable();
    return m ? this : SwitchExtension->pNextAnim; // zwraca obiekt do dalszej animacji
};
//---------------------------------------------------------------------------
void TTrack::RadioStop() const
{ // przekazanie pojazdom rozkazu zatrzymania
    for( auto dynamic : Dynamics ) {
        dynamic->RadioStop();
    }
};

double TTrack::WidthTotal() const
{ // szerokość z poboczem
    if ((iCategoryFlag & 2) // jesli droga
        && fTexHeight1 >= 0.0) // i ma boki zagięte w dół (chodnik jest w górę)
        return 2.0 * fabs(fTexWidth) +
               0.5 * fabs(fTrackWidth + fTrackWidth2); // dodajemy pobocze
    return 0.5 * fabs(fTrackWidth + fTrackWidth2); // a tak tylko zwykła średnia szerokość
};

bool Equal(const glm::dvec3 v1, const glm::dvec3 *v2)
{ // sprawdzenie odległości punktów
    // Ra: powinno być do 100cm wzdłuż toru i ze 2cm w poprzek (na prostej może nie być długiego
    // kawałka)
    // Ra: z automatycznie dodawanym stukiem, jeśli dziura jest większa niż 2mm.
    if (fabs(v1.x - v2->x) > 0.02)
        return false; // sześcian zamiast kuli
    if (fabs(v1.z - v2->z) > 0.02)
        return false;
    if (fabs(v1.y - v2->y) > 0.02)
        return false;
    return true;
};

namespace {

// the code of the end of a switch lying in the point with no track joined to it, -1 for none; see TTrack::TestPoint()
int switch_end_at( TTrack &track, glm::dvec3 const *Point ) {

    int state = track.GetSwitchState(); // po co?
    // GE#716, Ra: jak się zmieni na bezpośrednie odwołania do segmentow zwrotnicy,
    // to się wykoleja, ponieważ track.trNext zależy od przełożenia
    // the throws also set the velocity of the switch to the limit of its path: after the load it holds the entry of the scenery as
    // written until the first of them, so reading the ends of the segments alone would change it
    track.Switch(0);
    if (track.trPrev == nullptr && Equal(track.Segment->FastGetPoint_0(), Point))
    {
        track.Switch(state);
        return 2;
    }
    if (track.trNext == nullptr && Equal(track.Segment->FastGetPoint_1(), Point))
    {
        track.Switch(state);
        return 3;
    }
    track.Switch(1); // można by się pozbyć tego przełączania
    // Ra: z tym chyba nie potrzeba łączyć
    if (track.trPrev == nullptr && Equal(track.Segment->FastGetPoint_0(), Point))
    {
        track.Switch(state);
        return 4;
    }
    // GE#716: to zależy od przełożenia zwrotnicy
    if (track.trNext == nullptr && Equal(track.Segment->FastGetPoint_1(), Point))
    {
        track.Switch(state);
        return 5;
    }
    track.Switch(state);
    return -1;
}

} // namespace

int TTrack::TestPoint(const glm::dvec3 *Point)
{ // sprawdzanie, czy tory można połączyć
    switch (eType)
    {
    case tt_Normal: // zwykły odcinek
        if (trPrev == nullptr && Equal(Segment->FastGetPoint_0(), Point))
            return 0;
        if (trNext == nullptr && Equal(Segment->FastGetPoint_1(), Point))
            return 1;
        break;
    case tt_Switch: // zwrotnica
        return switch_end_at( *this, Point );
    case tt_Cross: // skrzyżowanie dróg
        // if (trPrev==nullptr)
        if (Equal(SwitchExtension->Segments[0]->FastGetPoint_0(), Point))
            return 2;
        // if (trNext==nullptr)
        if (Equal(SwitchExtension->Segments[0]->FastGetPoint_1(), Point))
            return 3;
        // if (trPrev==nullptr)
        if (Equal(SwitchExtension->Segments[1]->FastGetPoint_0(), Point))
            return 4;
        // if (trNext==nullptr)
        if (Equal(SwitchExtension->Segments[1]->FastGetPoint_1(), Point))
            return 5;
        break;
    default:
        break;
    }
    return -1;
};

// retrieves list of the track's end points
std::vector<glm::dvec3>
TTrack::endpoints() const {

    switch( eType ) {
        case tt_Normal:
        case tt_Table: {
            return {
                glm::dvec3{ Segment->FastGetPoint_0() },
                glm::dvec3{ Segment->FastGetPoint_1() } };
        }
        case tt_Switch:
        case tt_Cross: {
            return {
                glm::dvec3{ SwitchExtension->Segments[ 0 ]->FastGetPoint_0() },
                glm::dvec3{ SwitchExtension->Segments[ 0 ]->FastGetPoint_1() },
                glm::dvec3{ SwitchExtension->Segments[ 1 ]->FastGetPoint_0() },
                glm::dvec3{ SwitchExtension->Segments[ 1 ]->FastGetPoint_1() } };
        }
        default: {
            return{};
        }
    }
}

// radius() subclass details, calculates node's bounding radius
float
TTrack::radius_() const {

    auto const points { endpoints() };
    auto radius { 0.f };
    for( auto &point : points ) {
        radius = std::max(
            radius,
            static_cast<float>( glm::length( m_area.center - point ) ) ); // extra margin to prevent driven vehicle from flicking
    }
    return radius;
}

// the keyword the track is written with, by its type and for a plain one by what runs on it
char const *
TTrack::type_keyword() const {

    if( eType == tt_Normal && m_tributary ) {
        return "tributary";
    }
    if( eType == tt_Normal ) {
        switch( iCategoryFlag & 15 ) {
            case 1: { return "normal"; }
            case 2: { return "road"; }
            case 4: { return "river"; }
            default: { return "none"; }
        }
    }
    switch( eType ) {
        case tt_Switch: { return "switch"; }
        case tt_Cross: { return "cross"; }
        case tt_Table: { return "turn"; }
        case tt_Tributary: { return "tributary"; }
        default: { return "none"; }
    }
}

namespace {

// a piece of a path as the scenery file has it: its points, the roll at its start after the first one, the roll at its end and its radius
void export_piece_as_text( std::ostream &Output, segment_data const &Piece ) {

    for( auto const point : { segment_data::point::start, segment_data::point::control1, segment_data::point::control2, segment_data::point::end } ) {
        Output
            << Piece.points[ point ].x << ' '
            << Piece.points[ point ].y << ' '
            << Piece.points[ point ].z << ' ';
        if( point == segment_data::point::start ) {
            Output << Piece.rolls[ 0 ] << ' ';
        }
    }
    Output
        << Piece.rolls[ 1 ] << ' '
        << Piece.radius << ' ';
}

// a texture of the track as the scenery file has it: the name it was given (Name), and for one with none, taken from the track
// beside, the name of the material without the textures folder
std::string exportedMaterial( material_handle const Material, std::string const &Name ) {

    if( false == Name.empty() ) {
        return Name;
    }
    if( Material == null_handle ) {
        return "none";
    }
    auto name { GfxRenderer->Material( Material )->GetName() };
    if( name.starts_with( paths::textures ) ) {
        // don't include 'textures/' in the path
        name.erase( 0, std::string_view{ paths::textures }.size() );
    }
    return name;
}

// the events bound to the track, as the scenery file has them
void export_events( std::ostream &output, TTrack const &track ) {

    std::vector< std::pair< std::string, TTrack::event_sequence const * > > const eventsequences {
        { "event0", &track.m_events0 }, { "eventall0", &track.m_events0all },
        { "event1", &track.m_events1 }, { "eventall1", &track.m_events1all },
        { "event2", &track.m_events2 }, { "eventall2", &track.m_events2all } };

    for( auto &[keyword, sequence] : eventsequences ) {
        for( auto &[eventname, event] : *sequence ) {
            if( eventname.empty() && event != nullptr && event->m_name == track.name() + ':' + keyword ) {
                // bound by the name of the track (TTrack::AssignEvents()), and it will be again when the scenery is read:
                // written out it'd be bound twice
                continue;
            }
            // NOTE: actual event name can be potentially different from its cached name, if it was renamed in the editor
            // therefore on export we pull the name from the event itself, if the binding isn't broken
            output
                << keyword << ' '
                << ( event != nullptr ?
                        event->m_name :
                        eventname )
                << ' ';
        }
    }
}

// the speed limits: the ones of the switch if it has any, else the one of the track
void export_velocities( std::ostream &output, TSwitchExtension const *extension, double const velocity ) {

    if( extension
     && ( extension->fVelocity != -1.0 || extension->straightVelocity != -1.f ) ) {
        if( extension->fVelocity != -1.0 ) {
            output << "velocity " << extension->fVelocity << ' ';
        }
        if( extension->straightVelocity != -1.f ) {
            output << "velocitystraight " << extension->straightVelocity << ' ';
        }
    }
    else {
        if( velocity != -1.0 ) {
            output << "velocity " << velocity << ' ';
        }
    }
}

// the paths which are made of pieces
void export_pieces( std::ostream &output, std::vector<segment_data> const &trackpaths ) {

    for( std::size_t index = 0; index < trackpaths.size(); ++index ) {
        auto const &pieces { trackpaths[ index ].pieces };
        if( pieces.empty() ) {
            continue;
        }
        auto const piecesprecision { output.precision( std::numeric_limits<double>::digits10 ) };
        output << "pieces" << index + 1 << ' ' << pieces.size() << ' ';
        for( auto const &piece : pieces ) {
            export_piece_as_text( output, piece );
        }
        output.precision( piecesprecision );
    }
}

// what only a switch has: its trackbed, frogs and blades
void export_switch_attributes( std::ostream &output, TTrack const &track ) {

    if( track.eType != tt_Switch ) {
        return;
    }
    auto const &extension { *track.SwitchExtension };
    if( auto const trackbed { exportedMaterial( extension.m_material3, track.materialNames[ 2 ] ) }; trackbed != "none" ) {
        output << "trackbed " << trackbed << ' ';
    }
    if( extension.m_frogs ) {
        output << "frogs ";
    }
    if( extension.m_movablenose ) {
        output << "movablenose ";
    }
    if( extension.m_bladeheel > 0.0 || extension.m_bladethrow > 0.0 ) {
        output << "blades " << extension.m_bladeheel << ' ' << extension.m_bladethrow << ' ';
    }
}

// the models of the sleepers and of the timbers
void export_sleeper_models( std::ostream &output, TTrack const &track ) {

    if( track.m_sleeper_enabled && false == track.m_sleeper_model_name.empty() ) {
        output
            << "sleepermodel "
            << track.m_sleeper_frequency << ' '
            << track.m_sleeper_model_name << ' '
            << ( track.m_sleeper_skin_name.empty() ? std::string{ "none" } : track.m_sleeper_skin_name ) << ' '
            << track.m_sleeper_offset.x << ' '
            << track.m_sleeper_offset.y << ' '
            << track.m_sleeper_offset.z << ' '
            << track.m_sleeper_ballast_z << ' ';
    }
    if( false == track.m_timber_model_name.empty() ) {
        output
            << "timbermodel "
            << track.m_timber_model_name << ' '
            << ( track.m_timber_skin_name.empty() ? std::string{ "none" } : track.m_timber_skin_name ) << ' ';
    }
}

// how far the rails and the ballast blend into those of the tracks joined, where it isn't the usual length
void export_blends( std::ostream &output, std::array<std::array<float, 3>, 2> const &blend ) {

    using enum track_blend::kind;
    for( auto const kind : { rails, ballast } ) {
        auto const &lengths { blend[ static_cast<int>( kind ) ] };
        for( std::size_t end = 0; end < lengths.size(); ++end ) {
            if( lengths[ end ] != track_blend::default_length ) {
                output << ( kind == rails ? "blendrails " : "blendballast " ) << end + 1 << ' ' << lengths[ end ] << ' ';
            }
        }
    }
}

} // namespace

// export() subclass details, sends basic content of the class in legacy (text) format to provided stream
void
TTrack::export_as_text_( std::ostream &Output ) const {
    // header
    Output << "track ";
    // type
    Output << type_keyword() << ' ';
    // basic attributes
    Output
        << Length() << ' '
        << fTrackWidth << ' '
        << fFriction << ' '
        << fSoundDistance << ' '
        << iQualityFlag << ' '
        << iDamageFlag << ' ';
    // environment
    Output << environment_word( eEnvironment ) << ' ';
    // visibility
    // NOTE: 'invis' would be less wrong than 'unvis', but potentially incompatible with old 3rd party tools
    Output << ( m_visible ? "vis" : "unvis" ) << ' ';
    if( m_visible ) {
        // texture parameters are supplied only if the path is set as visible
        Output
            << exportedMaterial( m_material1, materialNames[ 0 ] ) << ' '
            << fTexLength << ' '
            << exportedMaterial( m_material2, materialNames[ 1 ] ) << ' ';

        Output
            << (fTexHeight1 - fTexHeightOffset ) * ( iCategoryFlag & 4 ? -1 : 1 ) << ' '
            << fTexWidth << ' '
            << fTexSlope << ' ';
    }
    // path data
    auto const precision { Output.precision( std::numeric_limits<double>::digits10 ) };
    for( auto const &path : m_paths ) {
        Output
            << path.points[ segment_data::point::start ].x << ' '
            << path.points[ segment_data::point::start ].y << ' '
            << path.points[ segment_data::point::start ].z << ' '
            << path.rolls[ 0 ] << ' '

            << path.points[ segment_data::point::control1 ].x << ' '
            << path.points[ segment_data::point::control1 ].y << ' '
            << path.points[ segment_data::point::control1 ].z << ' '

            << path.points[ segment_data::point::control2 ].x << ' '
            << path.points[ segment_data::point::control2 ].y << ' '
            << path.points[ segment_data::point::control2 ].z << ' '

            << path.points[ segment_data::point::end ].x << ' '
            << path.points[ segment_data::point::end ].y << ' '
            << path.points[ segment_data::point::end ].z << ' '
            << path.rolls[ 1 ] << ' '

            << path.radius << ' ';
    }
    Output.precision( precision );
    // optional attributes
    export_events( Output, *this );
    export_velocities( Output, SwitchExtension.get(), fVelocity );
    for( const TIsolated *iso : Isolated ) {
        Output << "isolated " << iso->asName << ' ';
    }
    if( fOverhead != -1.0 ) {
        Output << "overhead " << fOverhead << ' ';
    }
    if( fVerticalRadius != 0.f ) {
        Output << "vradius " << fVerticalRadius << ' ';
    }
    export_pieces( Output, m_paths );
    export_switch_attributes( Output, *this );
    if( iCategoryFlag == 1
     && false == m_profile1.first.empty() ) {
        Output << "railprofile " << m_profile1.first << ' ';
    }
    Output << track_uneven::write_attribute( m_uneven, eType == tt_Switch );
    if( eType == tt_Normal && iCategoryFlag == 1 ) {
        Output << track_buckle::write_buckle( m_buckledeclared ) << track_buckle::write_cwr( m_cwr );
    }
    for( std::size_t end = 0; end < m_bufferstopattributes.size(); ++end ) {
        if( false == m_bufferstopattributes[ end ].empty() ) {
            Output << "bufferstop" << end + 1 << ' ' << m_bufferstopattributes[ end ] << ' ';
        }
    }
    if( false == m_friction.first.empty() ) {
        Output << "friction " << m_friction.first << ' ';
    }
    export_sleeper_models( Output, *this );
    export_blends( Output, m_blend );
    if( m_sunken.any() ) {
        // the last one, where the record of the track in the binary form gives it back
        Output << "sunken " << track_bed::WriteSunken( m_sunken ) << ' ';
    }
    // footer
    Output
        << "endtrack"
        << "\n";
}

// Returns the tooltip of this Track, which may contain a list of isolations if the track belongs to any.
std::string TTrack::tooltip() const
{
	std::string tooltip = this->name();
	if (!Isolated.empty())
	{
		tooltip += "\nIsolated:";
		for (const auto isolation : Isolated)
			tooltip += " " + isolation->asName;
	}
	return tooltip;
}

// locates specified profile in the profile database, potentially loading it from a file
// returns: pair <profile name, profile handle>
void
TTrack::rail_profile( std::string const &Name ) {

    m_profile1 = ( Name.empty() ? std::pair<std::string, int>{} : fetch_track_rail_profile( Name ) );
}

std::pair<std::string, int>
TTrack::fetch_track_rail_profile( std::string const &Profile ) {

    auto const railkeyprefix { std::string( "rail_" ) };

    if( m_profiles.empty() ) {
        // ensure the default profile is always first in the database
        fetch_default_profiles();
    }
    // try to locate specified rail profile...
    if( auto const lookup { m_profilesmap.find( railkeyprefix + Profile ) }; lookup != m_profilesmap.end() ) {
        // ...if it works, we're done...
        return { Profile, lookup->second };
    }
    // ... and if it fails try to add the profile to the database from a data file
    auto profilehandle { 0 }; // fallback link to default profile if loading it fails
    if( auto profiledata { deserialize_profile( Profile ) }; false == profiledata.empty() ) {
        // if we get the profile data add it to the database and calculate a link to it
        profilehandle = static_cast<int>( m_profiles.size() );
        m_profiles.emplace_back( profiledata );
    }
    m_profilesmap.try_emplace( railkeyprefix + Profile, profilehandle );
    return { Profile, profilehandle };
}

void
TTrack::fetch_default_profiles() {

    if( false == m_profiles.empty() ) { return; }

    auto const railkeyprefix { std::string( "rail_" ) };

    m_profiles.emplace_back( deserialize_profile( "default" ) );
        if( m_profiles.back().empty() ) {
            // fallback to prevent utter start failure, supply legacy track profile
            m_profiles.back() = {
// szyna - vextor6(x,y,mapowanie tekstury,xn,yn,zn)
// tę wersję opracował Tolein (bez pochylenia)
    {{ 0.111f, -0.180f, 0.f}, { 1.000f,  0.000f, 0.f}, {0.00f, 0.f}},
    {{ 0.046f, -0.150f, 0.f}, { 0.707f,  0.707f, 0.f}, {0.15f, 0.f}},
    {{ 0.044f, -0.050f, 0.f}, { 0.707f, -0.707f, 0.f}, {0.25f, 0.f}},
    {{ 0.073f, -0.038f, 0.f}, { 0.707f, -0.707f, 0.f}, {0.35f, 0.f}},
    {{ 0.072f, -0.010f, 0.f}, { 0.707f,  0.707f, 0.f}, {0.40f, 0.f}},
    {{ 0.052f, -0.000f, 0.f}, { 0.000f,  1.000f, 0.f}, {0.45f, 0.f}},
    {{ 0.020f, -0.000f, 0.f}, { 0.000f,  1.000f, 0.f}, {0.55f, 0.f}},
    {{ 0.000f, -0.010f, 0.f}, {-0.707f,  0.707f, 0.f}, {0.60f, 0.f}},
    {{-0.001f, -0.038f, 0.f}, {-0.707f, -0.707f, 0.f}, {0.65f, 0.f}},
    {{ 0.028f, -0.050f, 0.f}, {-0.707f, -0.707f, 0.f}, {0.75f, 0.f}},
    {{ 0.026f, -0.150f, 0.f}, {-0.707f,  0.707f, 0.f}, {0.85f, 0.f}},
    {{-0.039f, -0.180f, 0.f}, {-1.000f,  0.000f, 0.f}, {1.00f, 0.f}},
// iglica - vextor3(x,y,mapowanie tekstury)
// 1 mm więcej, żeby nie nachodziły tekstury?
    {{ 0.010f, -0.180f, 0.f}, { 1.000f, 0.000f, 0.f}, {0.00f, 0.f}},
    {{ 0.010f, -0.155f, 0.f}, { 1.000f, 0.000f, 0.f}, {0.15f, 0.f}},
    {{ 0.010f, -0.070f, 0.f}, { 1.000f, 0.000f, 0.f}, {0.25f, 0.f}},
    {{ 0.010f, -0.040f, 0.f}, { 1.000f, 0.000f, 0.f}, {0.35f, 0.f}},
    {{ 0.010f, -0.010f, 0.f}, { 1.000f, 0.000f, 0.f}, {0.40f, 0.f}},
    {{ 0.010f, -0.000f, 0.f}, { 0.707f, 0.707f, 0.f}, {0.45f, 0.f}},
    {{ 0.000f, -0.000f, 0.f}, { 0.707f, 0.707f, 0.f}, {0.55f, 0.f}},
    {{ 0.000f, -0.010f, 0.f}, {-1.000f, 0.000f, 0.f}, {0.60f, 0.f}},
    {{ 0.000f, -0.040f, 0.f}, {-1.000f, 0.000f, 0.f}, {0.65f, 0.f}},
    {{ 0.000f, -0.070f, 0.f}, {-1.000f, 0.000f, 0.f}, {0.75f, 0.f}},
    {{ 0.000f, -0.155f, 0.f}, {-0.707f, 0.707f, 0.f}, {0.85f, 0.f}},
    {{-0.040f, -0.180f, 0.f}, {-1.000f, 0.000f, 0.f}, {1.00f, 0.f}} };
        }
    m_profilesmap.try_emplace( railkeyprefix + "default", 0 );
}

gfx::vertex_array
TTrack::deserialize_profile( std::string const &Profile ) {

    gfx::vertex_array profiledata;

    // the text of the profile; where it isn't there, its file of the binary form the compiler of the world source stored
    cParser input { std::string( paths::models ) + "tory/railprofile_" + Profile + ".txt", cParser::buffer_FILE };
    auto points { rail_profile::ReadText( input ) };
    if( false == points.empty() ) {
        rail_profile::Note( Profile, points );
    }
    else {
        static_cast<void>( rail_profile::ReadStoredProfile( Profile, points ) );
    }
    for( auto const &point : points ) {
        gfx::basic_vertex vertex;
        vertex.position.x = point.x;
        vertex.position.y = point.y;
        vertex.normal.x = point.normalX;
        vertex.normal.y = point.normalY;
        vertex.texture.s = point.u;
        profiledata.emplace_back( vertex );
    }

    return profiledata;
}

gfx::vertex_array const &
TTrack::track_rail_profile( int const Profile ) {

    return m_profiles[ Profile ];
}

track_rails::rail_size
TTrack::rail_dimensions() const {

    if( m_profiles.empty() ) {
        return {};
    }
    return track_rails::measure_rail( track_rail_profile( m_profile1.second ) );
}

float
TTrack::texture_length( material_handle const Material ) const {

    if( Material == null_handle ) {
        return fTexLength;
    }
    auto const texturelength { GfxRenderer->Material( Material )->GetSize().y };
    return texturelength < 0.f ? fTexLength : texturelength;
}

float
TTrack::rail_height() const {

    // the same height the ballast is laid at, under the rail profile
    return std::abs( track_rail_profile( m_profile1.second ).front().position.y );
}

void TTrack::MovedUp1(float const dh)
{ // poprawienie przechyłki wymaga wydłużenia podsypki
    fTexHeight1 += dh;
    fTexHeightOffset += dh;
};

// ustawienie prędkości z ograniczeniem do pierwotnej wartości (zapisanej w scenerii)
void TTrack::VelocitySet(float v) {
    // TBD, TODO: add a variable to preserve potential speed limit set by the track configuration on basic track pieces
    if( SwitchExtension
     && ( SwitchExtension->fVelocity != -1 || SwitchExtension->straightVelocity != -1 ) ) {
        // zwrotnica może mieć odgórne ograniczenie, nieprzeskakiwalne eventem
        fVelocity = min_speed<float>( v, switch_speed::EventCap( SwitchExtension->Speeds(), SwitchExtension->CurrentIndex ) );
    }
    else {
        fVelocity = v; // nie ma ograniczenia
    }
};

double TTrack::VelocityGet() const
{ // pobranie dozwolonej prędkości podczas skanowania
    return iDamageFlag & 128 ? 0.0 : fVelocity; // tor uszkodzony = prędkość zerowa
};

namespace {

// a passage over a track goes on while its vehicles keep coming over it within this many seconds
double constexpr SNOW_PASSAGE_GAP { 30.0 };
// how much higher than on the open ground the snow gets on a track the wind fills up (sunk in the snow around, in a cutting)
double constexpr SNOW_TRACK_DRIFT { 1.5 };

// the snow lying on a track cleared when so much had been Brought, m: what came since, no more than lies around it
double snow_since( double const Brought ) {

    auto const &snow { simulation::Environment.weather().snow() };
    auto const around { static_cast<double>( snow.depth() ) * ( 1.0 + SNOW_TRACK_DRIFT * static_cast<double>( snow.drift() ) ) };
    return std::clamp( snow.brought() - Brought, 0.0, around );
}

} // namespace

double TTrack::snow_at( double const Distance, double const Slack ) const {

    if( false == Global.physics_snow ) { return 0.0; }
    auto const cleared {
        ( m_snow.from <= m_snow.to )
     && ( Distance >= m_snow.from - Slack )
     && ( Distance <= m_snow.to + Slack ) };
    return snow_since( cleared ? m_snow.now : m_snow.before );
}

double TTrack::snow_drawn( double const Distance ) const {

    if( false == Global.physics_snow ) { return 0.0; }
    auto const snow { snow_since( m_snowdrawn.BroughtAt( Distance ) ) };
    if( false == is_sunken() ) { return snow; }
    // told from the sleepers, while on a sunk track it lies on the ground over them. none where the wheels have just cleared it
    double constexpr whole { 0.05 };
    return snow + std::clamp( snow / whole, 0.0, 1.0 ) * m_sunken.between * sunken_room();
}

void TTrack::snow_driven( double const First, double const Last ) {

    if( m_snowdrawn.Clear( std::min( First, Last ), std::max( First, Last ), simulation::Environment.weather().snow().brought() ) ) {
        m_snowdrive = ++m_snowdrives;
    }
}

void TTrack::snow_cleared( double const Distance ) {

    if( false == Global.physics_snow ) { return; }
    auto const brought { simulation::Environment.weather().snow().brought() };
    auto const time { Timer::GetTime() };
    if( ( m_snow.from > m_snow.to ) || ( time - m_snow.touched > SNOW_PASSAGE_GAP ) ) {
        // a passage begins: what an earlier one cleared of the track and didn't go all along it, the snow has taken back
        m_snow.from = Distance;
        m_snow.to = Distance;
    }
    else {
        m_snow.from = std::min( m_snow.from, Distance );
        m_snow.to = std::max( m_snow.to, Distance );
    }
    m_snow.now = brought;
    m_snow.touched = time;
    if( ( Segment != nullptr ) && ( m_snow.from <= 1.0 ) && ( m_snow.to >= Segment->GetLength() - 1.0 ) ) {
        // gone along all of it: the whole track is cleared
        m_snow.before = brought;
        m_snow.from = 1.0;
        m_snow.to = 0.0;
    }
}

void TTrack::wheels_passed( double const Distance ) {

    auto const time { Timer::GetTime() };
    if( ( m_wheels.from > m_wheels.to ) || ( time - m_wheels.touched > SNOW_PASSAGE_GAP ) ) {
        // a passage begins
        m_wheels.from = Distance;
        m_wheels.to = Distance;
    }
    else {
        m_wheels.from = std::min( m_wheels.from, Distance );
        m_wheels.to = std::max( m_wheels.to, Distance );
    }
    m_wheels.touched = time;
    if( ( Segment != nullptr ) && ( m_wheels.from <= 1.0 ) && ( m_wheels.to >= Segment->GetLength() - 1.0 ) ) {
        // gone along all of it
        m_wheels.whole = time;
        m_wheels.from = 1.0;
        m_wheels.to = 0.0;
    }
}

double TTrack::since_wheels( double const Distance ) const {

    auto const inside {
        ( m_wheels.from <= m_wheels.to )
     && ( Distance >= m_wheels.from - 1.0 )
     && ( Distance <= m_wheels.to + 1.0 ) };
    // the stretch of the passage going on, else the last one which went all along the track
    auto const when { inside ? std::max( m_wheels.touched, m_wheels.whole ) : m_wheels.whole };
    if( when < 0.0 ) { return -1.0; }
    return std::max( 0.0, Timer::GetTime() - when );
}

float TTrack::Friction() const {

    if( m_friction.second == nullptr ) {
        return fFriction;
    }
    else {
        return static_cast<float>( std::clamp( fFriction * m_friction.second->Value1() + m_friction.second->Value2(), 0.0, 1.0 ) );
    }
}

bool
TTrack::DoubleSlip() const {

    // crude way to discern part of double slip switch:
    // a switch with name ending in _a or _b or _c or _d
    return iCategoryFlag == 1 && eType == tt_Switch && m_name.size() > 2 && m_name.back() >= 'a' && m_name.back() <= 'd' &&
	       (m_name[m_name.size() - 2] == '_' || m_name.rfind('_') != std::string::npos);
}


namespace {

// the track joined at the end of a path of the switch in the direction (s) gives, turning (d) where it runs the other way
TTrack *switch_path_neighbour( TSwitchExtension const &Extension, int const s, double &d, int const Path ) {

    auto *const t { s > 0 ? Extension.pNexts[ Path ] : Extension.pPrevs[ Path ] };
    if( t != nullptr && t->eType != tt_Cross && ( s > 0 ? Extension.iNextDirection[ Path ] : !Extension.iPrevDirection[ Path ] ) ) {
        d = -d;
    }
    return t;
}

// the track joined at the end of the crossroads left in the direction (s) gives, turning (d) where it runs the other way
TTrack *crossroads_neighbour( TSwitchExtension const &Extension, int const s, double &d ) {

    switch (cross_ways::End(Extension.iRoads, s)) // numer końca 0..3, -1 to błąd
    { // zjazd ze skrzyżowania
    case 0:
        if (Extension.pPrevs[0] && (s > 0) == Extension.iPrevDirection[0])
            d = -d;
        return Extension.pPrevs[0];
    case 1:
        if (Extension.pNexts[0] && (s > 0) == Extension.iNextDirection[0])
            d = -d;
        return Extension.pNexts[0];
    case 2:
        if (Extension.pPrevs[1] && (s > 0) == Extension.iPrevDirection[1])
            d = -d;
        return Extension.pPrevs[1];
    case 3:
        if (Extension.pNexts[1] && (s > 0) == Extension.iNextDirection[1])
            d = -d;
        return Extension.pNexts[1];
    default:
        // no such end
        break;
    }
    return nullptr;
}

} // namespace

TTrack * TTrack::Connected(int s, double &d, int const Path) const
{ // zwraca wskaźnik na sąsiedni tor, w kierunku określonym znakiem (s), odwraca (d) w razie
    // niezgodności kierunku torów
    TTrack *t; // nie zmieniamy kierunku (d), jeśli nie ma toru dalej
    if( eType == tt_Switch && Path >= 0 && Path < 2 ) {
        // the neighbour of the path given, not of the one the switch is set to
        return switch_path_neighbour( *SwitchExtension, s, d, Path );
    }
    if (eType != tt_Cross)
    { // jeszcze trzeba sprawdzić zgodność
        t = s > 0 ? trNext : trPrev;
        // o ile jest na co przejść, zmieniamy znak kierunku na nowym torze
        // jeśli wjazd na skrzyżowanie, trzeba ustalić segment, bo od tego zależy zmiana kierunku (d)
        // if (r) //gdy nie podano (r), to nie zmieniać (d)
        // if (s*t->CrossSegment(((s>0)?iNextDirection:iPrevDirection),r)<0)
        //  d=-d;
        if (t && t->eType != tt_Cross && (s > 0 ? iNextDirection : !iPrevDirection))
        {
            d = -d; // następuje zmiana kierunku wózka albo kierunku skanowania
            // s=((s>0)?iNextDirection:iPrevDirection)?-1:1; //kierunek toru po zmianie
        }
        return t; // zwrotnica ma odpowiednio ustawione (trNext)
    }
    return crossroads_neighbour( *SwitchExtension, s, d );
};

// creates rail profile data for current track
void
TTrack::create_track_rail_profile( gfx::vertex_array &Right, gfx::vertex_array &Left, gfx::vertex_array const *Shape ) const {

    auto const fHTW { 0.5f * std::abs( fTrackWidth ) };
	float const fHTW2{((iTrapezoid & 2) != 0 ? // ten bit oznacza, że istnieje odpowiednie pNext
	                       0.5f * std::fabs(trNext->fTrackWidth) : // połowa rozstawu/nawierzchni
	                       fHTW)};
    float roll1{ 0.f };
    float roll2{ 0.f };

    profile_rolls( roll1, roll2 );

    float const sin1 { std::sin( roll1 ) };
    float const cos1 { std::cos( roll1 ) };
    float const sin2 { std::sin( roll2 ) };
    float const cos2 { std::cos( roll2 ) };

    auto const &railprofile { Shape != nullptr ? *Shape : track_rail_profile( m_profile1.second ) };
    // NOTE: rail profile defines both regular rail and switch blade profiles, so we halve total point count
    auto const pointcount { Shape != nullptr ? railprofile.size() : railprofile.size() / 2 };
    Right.resize( pointcount * ( iTrapezoid == 0 ? 1 : 2 ) );
    Left.resize(  pointcount * ( iTrapezoid == 0 ? 1 : 2 ) );

    auto const *szyna { railprofile.data() };

    for( int i = 0; i < pointcount; ++i ) {

        Right[ i ] = {
            // position
            {( fHTW + szyna[ i ].position.x ) * cos1 + szyna[ i ].position.y * sin1,
            -( fHTW + szyna[ i ].position.x ) * sin1 + szyna[ i ].position.y * cos1,
                      szyna[ i ].position.z},
            // normal
            { szyna[ i ].normal.x * cos1 + szyna[ i ].normal.y * sin1,
             -szyna[ i ].normal.x * sin1 + szyna[ i ].normal.y * cos1,
              szyna[ i ].normal.z },
            // texture
            { szyna[ i ].texture.s,
              szyna[ i ].texture.t } };

        Left[ pointcount - 1 - i ] = {
            // position
            {(-fHTW - szyna[ i ].position.x ) * cos1 + szyna[ i ].position.y * sin1,
            -(-fHTW - szyna[ i ].position.x ) * sin1 + szyna[ i ].position.y * cos1,
                      szyna[ i ].position.z},
            // normal
            {-szyna[ i ].normal.x * cos1 + szyna[ i ].normal.y * sin1,
              szyna[ i ].normal.x * sin1 + szyna[ i ].normal.y * cos1,
              szyna[ i ].normal.z },
            // texture
            { szyna[ i ].texture.s,
              szyna[ i ].texture.t } };

        if( iTrapezoid == 0 ) { continue; }

        // trapez albo przechyłki, to oddzielne punkty na końcu
        Right[ pointcount + i ] = {
            // position
            {( fHTW2 + szyna[ i ].position.x ) * cos2 + szyna[ i ].position.y * sin2,
            -( fHTW2 + szyna[ i ].position.x ) * sin2 + szyna[ i ].position.y * cos2,
                      szyna[ i ].position.z},
            // normal
            { szyna[ i ].normal.x * cos2 + szyna[ i ].normal.y * sin2,
             -szyna[ i ].normal.x * sin2 + szyna[ i ].normal.y * cos2,
              szyna[ i ].normal.z },
            // texture
            { szyna[ i ].texture.s,
              szyna[ i ].texture.t } };

        Left[ pointcount * 2 - 1 - i ] = {
            // position
            {(-fHTW2 - szyna[ i ].position.x ) * cos2 + szyna[ i ].position.y * sin2,
            -(-fHTW2 - szyna[ i ].position.x ) * sin2 + szyna[ i ].position.y * cos2,
                      szyna[ i ].position.z},
            // normal
            {-szyna[ i ].normal.x * cos2 + szyna[ i ].normal.y * sin2,
              szyna[ i ].normal.x * sin2 + szyna[ i ].normal.y * cos2,
              szyna[ i ].normal.z },
            // texture
            { szyna[ i ].texture.s,
              szyna[ i ].texture.t } };
    }
}

void
TTrack::profile_rolls( float &Roll1, float &Roll2 ) const {

    Roll1 = 0.f;
    Roll2 = 0.f;
    if( eType == tt_Switch && SwitchExtension ) {
        auto sum { 0.f };
        for( int path = 0; path < 2; ++path ) {
            float roll1 { 0.f };
            float roll2 { 0.f };
            SwitchExtension->Segments[ path ]->GetRolls( roll1, roll2 );
            sum += roll1 + roll2;
        }
        Roll1 = 0.25f * sum;
        Roll2 = Roll1;
        return;
    }
    if( Segment ) {
        Segment->GetRolls( Roll1, Roll2 );
    }
}

// creates switch blades profile data for current track
void
TTrack::create_track_blade_profile( gfx::vertex_array &Right, gfx::vertex_array &Left ) const {

    auto const fHTW { 0.5f * std::abs( fTrackWidth ) };
    float const fHTW2 { (
        ( iTrapezoid & 2 ) != 0 ? // ten bit oznacza, że istnieje odpowiednie pNext
            0.5f * std::fabs( trNext->fTrackWidth ) : // połowa rozstawu/nawierzchni
            fHTW ) };

    float roll1 { 0.f };
    float roll2 { 0.f };

    profile_rolls( roll1, roll2 );

    float const sin1 { std::sin( roll1 ) };
    float const cos1 { std::cos( roll1 ) };
    float const sin2 { std::sin( roll2 ) };
    float const cos2 { std::cos( roll2 ) };

    auto const &railprofile { track_rail_profile( m_profile1.second ) };
    // NOTE: rail profile defines both regular rail and switch blade profiles, so we halve total point count
    auto const pointcount { railprofile.size() / 2 };

    Right.resize( pointcount * 2 );
    Left.resize( pointcount * 2 );

    auto const *szyna { railprofile.data() };
    auto const *iglica { szyna + pointcount };

    glm::vec3 const flipxvalue { -1, 1, 1 };
    for( int i = 0; i < pointcount; ++i ) {

        Right[ i ] = {
            {+( fHTW + iglica[ i ].position.x ) * cos1 + iglica[ i ].position.y * sin1,
             -( fHTW + iglica[ i ].position.x ) * sin1 + iglica[ i ].position.y * cos1,
             0.f},
             {iglica[ i ].normal},
             {iglica[ i ].texture.s, 0.f} };
        Right[ i + pointcount ] = {
            {+( fHTW2 + szyna[ i ].position.x ) * cos2 + szyna[ i ].position.y * sin2,
             -( fHTW2 + szyna[ i ].position.x ) * sin2 + szyna[ i ].position.y * cos2,
             0.f},
             {szyna[ i ].normal},
             {szyna[ i ].texture.s, 0.f} };
        Left[ pointcount - 1 - i ] = {
            { ( -fHTW - iglica[ i ].position.x ) * cos1 + iglica[ i ].position.y * sin1,
             -( -fHTW - iglica[ i ].position.x ) * sin1 + iglica[ i ].position.y * cos1,
             0.f},
             {iglica[ i ].normal * flipxvalue},
             {iglica[ i ].texture.s, 0.f} };
        Left[ pointcount * 2 - 1 - i ] = {
            { ( -fHTW2 - szyna[ i ].position.x ) * cos2 + szyna[ i ].position.y * sin2,
             -( -fHTW2 - szyna[ i ].position.x ) * sin2 + szyna[ i ].position.y * cos2,
             0.f},
             {szyna[ i ].normal * flipxvalue},
             {szyna[ i ].texture.s, 0.f} };
    }
}

namespace {

// dimensions of a section of the trackbed
struct trackbed_section {
    float halfwidth; // połowa rozstawu/nawierzchni
    float side; // szerokść podsypki na zewnątrz szyny albo pobocza
    float edge; // brzeg zewnętrzny
    float texheight;
    float hypot; // rozmiar pochylenia do liczenia normalnych
    glm::vec3 normal; // wektor normalny
};

// the section the trackbed of the source has under a track of the width
trackbed_section trackbed_section_of( float const trackwidth, TTrack const &source ) {

    trackbed_section result {};
    result.halfwidth = 0.5f * std::abs( trackwidth );
    result.side = std::abs( source.fTexWidth );
    auto const slope { std::abs( source.fTexSlope ) };
    result.edge = result.halfwidth + result.side + slope;
    result.texheight = source.fTexHeight1;
    result.hypot = std::hypot( slope, result.texheight );
    if( result.hypot == 0.f )
        result.hypot = 1.f;
    result.normal = { result.texheight / result.hypot, source.fTexSlope / result.hypot, 0.f };
    if( glm::length( result.normal ) == 0.f ) {
        // fix normal for vertical surfaces
        result.normal = glm::vec3 { 1.f, 0.f, 0.f };
    }
    return result;
}

// the track the trackbed takes its dimensions from: for a switch a plain track joined to it, if there's any
TTrack const &trackbed_source( TTrack const &track, TTrack const *previous, TTrack const *next ) {

    if( track.eType == tt_Switch ) {
        if( previous && previous->eType != tt_Switch ) { return *previous; }
        if( next && next->eType != tt_Switch ) { return *next; }
    }
    return track;
}

// what part of the texture of the given width the length takes up, or the given value if the texture has no width
float texture_share( float const length, float const texturewidth, float const otherwise ) {

    return texturewidth > 0.f ? length / texturewidth : otherwise;
}

} // namespace

bool TTrack::is_sunken() const {

    return m_sunken.any() && ( eType == tt_Normal || eType == tt_Switch );
}

void TTrack::sunken( track_bed::Sunken const &Values ) {

    m_sunken = Values;
    m_anysunken = m_anysunken || is_sunken();
    m_anycoverable = m_anycoverable || coverable();
}

float TTrack::blade_reach() const {

    return static_cast<float>( std::max( track_rails::blade_length( *this, 0 ), track_rails::blade_length( *this, 1 ) ) );
}

bool TTrack::coverable() const {


    auto const deepest { std::max( { m_sunken.between, m_sunken.left, m_sunken.right } ) };
    if( eType == tt_Switch ) {
        return deepest > track_bed::mostUngrooved;
    }
    return eType == tt_Normal && deepest > 0.f && deepest + 0.5f * m_sunken.patches > 1.f;
}

void TTrack::uncover( double const First, double const Last ) {

    if( coverable() ) {
        m_uncovered.Clear( std::min( First, Last ), std::max( First, Last ), 1.0 );
    }
}

namespace {

// whether the rails of other tracks cross those of the track, or come near enough to its ends. found from the paths alone, so it's the
// same before the geometry of the track is made and after it, whichever of two joined tracks is laid first
bool isCrossed( TTrack const &Track ) {

    return Track.eType == tt_Normal && false == Track.rail_crossings().empty();
}

} // namespace

track_bed::Levels TTrack::sunken_levels( int const End ) const {

    auto const room { sunken_room() };
    if( false == is_sunken() ) {
        return { room, room, room };
    }
    // as sinking() lays it. a switch comes up at its ends to what covers it
    return track_bed::LevelsOf( isCrossed( *this ) ? track_bed::Capped( m_sunken, track_bed::mostUngrooved ) : m_sunken, room );
}

// how the bed along a path of the track is sunk
namespace {

// the ground of the scenery beside the track, for the sides of its bed. none on a curved body, whose plan isn't the axes of the track
std::function<std::optional<float>( glm::vec3 const & )> groundBeside( TTrack const &Track, glm::dvec3 const &Origin, float const Room ) {

    if( world_geometry::current_body().curved() ) {
        return {};
    }
    double constexpr margin { 6.0 };
    auto const reach { static_cast<double>( Track.radius() ) + margin };
    glm::dvec2 const least { Track.location().x - reach, Track.location().z - reach };
    glm::dvec2 const most { Track.location().x + reach, Track.location().z + reach };
    auto const triangles { vehicle_dynamic::SceneryGround( least, most ) };
    if( triangles.empty() ) {
        return {};
    }
    // not that of a bridge over the track
    auto const over { static_cast<double>( Room ) + 1.0 };
    return [ ground = std::make_shared<derail_motion::mesh_ground const>( triangles, least, most ), Origin, over ]( glm::vec3 const &Place ) -> std::optional<float> {
        auto const point { Origin + glm::dvec3 { Place } };
        auto const height { ground->height( point.x, point.z, point.y + over ) };
        return height.has_value() ? std::optional { static_cast<float>( *height - Origin.y ) } : std::nullopt; };
}

} // namespace

track_bed::Sinking TTrack::sinking( int const Path ) const {

    auto const turnout { eType == tt_Switch };
    auto const size { rail_dimensions() };
    // no grooves where the wheels go more than one way: in a switch, and where another track crosses this one
    auto const grooves { false == turnout && false == isCrossed( *this ) };
    track_bed::Sinking result {
        .origin = m_origin,
        .room = sunken_room(),
        .values = grooves ? m_sunken : track_bed::Capped( m_sunken, track_bed::mostUngrooved ),
        .gauge = std::abs( fTrackWidth ),
        .head = static_cast<float>( size.head ) };
    if( turnout ) {
        // what lies between the two paths is one ground
        auto const one = [ this, Path ]( track_bed::Sunken &Values ) {
            ( SwitchExtension->RightSwitch == ( Path == 0 ) ? Values.right : Values.left ) = Values.between; };
        one( result.values );
        if( coverable() ) {
            result.covered = m_sunken;
            one( *result.covered );
        }
        // the blade of the other path moves beside the stock rail, on the side away from that path
        result.swept = track_bed::SweptZone {
            .from = static_cast<float>( std::min( blade( 0 ).tip, blade( 1 ).tip ) ) - 0.3f,
            .to = blade_reach(),
            .side = SwitchExtension->RightSwitch == ( Path == 0 ) ? -1.f : 1.f,
            .depth = rail_height() - 0.01f,
            .bends = {} };
        for( auto const &bend : blade( 1 - Path ).bends ) {
            result.swept->bends.emplace_back( static_cast<float>( bend.x ), static_cast<float>( bend.y ) );
        }
    }
    if( grooves ) {
        // the room the structure gauge leaves the wheel, 58 mm wide down to 38 mm, in a groove as wide at the top as those of the roads. a
        // grooved rail has its own, and the ground ends at its lip
        float constexpr wall { 0.015f };
        auto const radius { m_paths.empty() ? 0.0 : static_cast<double>( m_paths.front().radius ) };
        result.grooveTop = size.grooved ?
            static_cast<float>( std::max( 0.02, -size.rim ) ) :
            static_cast<float>( road_crossing::flangeway_width( radius ) ) + wall * 0.35f;
        result.grooveBottom = size.grooved ? result.grooveTop - 0.001f : result.grooveTop - wall;
    }
    for( int end = 0; end < 2; ++end ) {
        auto const number { end == 1 && Path == 1 ? 2 : end };
        auto const joined { track_blend::ballast_at( *this, number ) };
        if( joined.track == nullptr ) {
            continue;
        }
        auto levels { joined.track->sunken_levels( joined.end ) };
        if( ( end == 0 ) == ( joined.end == 0 ) ) {
            // it runs the other way
            std::swap( levels.left, levels.right );
        }
        result.joined[ end ] = levels;
    }
    if( auto const deepest { std::max( { m_sunken.between, m_sunken.left, m_sunken.right } ) }; deepest + 0.5f * m_sunken.patches > 0.6f && false == turnout ) {
        std::ranges::copy( RoadsOver( *this ), std::back_inserter( result.clear ) );
    }
    return result;
}

std::function<std::optional<float>( glm::vec3 const & )> TTrack::ground_beside() const {

    return groundBeside( *this, m_origin, sunken_room() );
}

float TTrack::sunken_room() const {

    // the bed lies at the foot of the rails, or lower under the sleepers laid on it or by the shift set for them
    auto const shift { eType == tt_Normal && m_sleeper_enabled ? m_sleeper_ballast_z : 0.f };
    return std::abs( track_rail_profile( m_profile1.second ).front().position.y ) + static_cast<float>( track_sleepers::bed_lowering( *this ) ) - shift;
}

// creates trackbed profile data for current track
void
TTrack::create_track_bed_profile( gfx::vertex_array &Output, TTrack const *Previous, TTrack const *Next, bool const Level ) {
    // geometry parameters
    auto const start { trackbed_section_of( fTrackWidth, trackbed_source( *this, Previous, Next ) ) };
    auto const joinsnext {
        Next != nullptr
     && Next->eType != tt_Switch
     && ( iTrapezoid & 2 // ten bit oznacza, że istnieje odpowiednie pNext
       || eType == tt_Switch ) };
    // gdy nie ma następnego albo jest nieodpowiednim końcem podpięty, przekrój końcowy jest taki jak początkowy
    auto const end { joinsnext ? trackbed_section_of( Next->fTrackWidth, *Next ) : start };

    auto const &[ fHTW, side, rozp, texheight1, hypot1, normal1 ] { start };
    auto const &[ fHTW2, side2, rozp2, fTexHeight2, hypot2, normal2 ] { end };

    float roll1{ 0.f };
    float roll2{ 0.f };

    if( false == Level ) {
        profile_rolls( roll1, roll2 );
    }

    float const sin1 { std::sin( roll1 ) };
    float const cos1 { std::cos( roll1 ) };
    float const sin2 { std::sin( roll2 ) };
    float const cos2 { std::cos( roll2 ) };

    // profile
    auto const transition { iTrapezoid != 0 || eType == tt_Switch };
    auto const pointcount { transition ? 10 : 5 };
    Output.resize( pointcount );
    // potentially retrieve texture length override from the assigned material
    auto const texturelength { texture_length( copy_adjacent_trackbed_material() ) };
    auto const railheight { std::abs( track_rail_profile( m_profile1.second ).front().position.y ) };
    if( texturelength == 4.f ) {
        // stare mapowanie z różną gęstością pikseli i oddzielnymi teksturami na każdy profil
        auto const normalx = std::cos( glm::radians( 75.f ) );
        auto const normaly = std::sin( glm::radians( 75.f ) );
        if( transition ) {
            // trapez albo przechyłki
            // ewentualnie poprawić mapowanie, żeby środek mapował się na 1.435/4.671 ((0.3464,0.6536)
            // bo się tekstury podsypki rozjeżdżają po zmianie proporcji profilu
            Output[ 0 ] = {
                {rozp, -texheight1 - railheight, 0.f},
                {normalx, normaly, 0.f},
                {0.00f, 0.f} }; // lewy brzeg
            Output[ 1 ] = {
                {( fHTW + side ) * cos1, -( fHTW + side ) * sin1 - railheight, 0.f},
                {normalx, normaly, 0.f},
                {0.33f, 0.f} }; // krawędź załamania
            Output[ 2 ] = {
                {0.f, -railheight + 0.01f, 0.f},
                {0.f, 1.f, 0.f},
                {0.5f, 0.f} }; // middle
            Output[ 3 ] = {
                {-Output[ 1 ].position.x, +( fHTW + side ) * sin1 - railheight, 0.f},
                {-normalx, normaly, 0.f},
                {0.67f, 0.f} }; // prawy brzeg początku symetrycznie
            Output[ 4 ] = {
                {-rozp, -texheight1 - railheight, 0.f},
                {-normalx, normaly, 0.f},
                {1.f, 0.f} }; // prawy skos
            // końcowy przekrój
            Output[ 5 ] = {
                {rozp2, -fTexHeight2 - railheight, 0.f},
                {normalx, normaly, 0.f},
                {0.00f, 0.f} }; // lewy brzeg
            Output[ 6 ] = {
                {( fHTW2 + side2 ) * cos2, -( fHTW2 + side2 ) * sin2 - railheight, 0.f},
                {normalx, normaly, 0.f},
                {0.33f, 0.f} }; // krawędź załamania
            Output[ 7 ] = {
                {0.f, -railheight + 0.01f, 0.f},
                {0.f, 1.f, 0.f},
                {0.5f, 0.f} }; // middle
            Output[ 8 ] = {
                {-Output[ 6 ].position.x, +( fHTW2 + side2 ) * sin2 - railheight, 0.f},
                {-normalx, normaly, 0.f},
                {0.67f, 0.f} }; // prawy brzeg początku symetrycznie
            Output[ 9 ] = {
                {-rozp2, -fTexHeight2 - railheight, 0.f},
                {-normalx, normaly, 0.f},
                {1.00f, 0.f} }; // prawy skos
        }
        else {
            Output[ 0 ] = {
                {rozp, -texheight1 - railheight, 0.f},
                {normalx, normaly, 0.f},
                {0.00f, 0.f} }; // lewy brzeg
            Output[ 1 ] = {
                {fHTW + side, -railheight, 0.f},
                {normalx, normaly, 0.f},
                {0.33f, 0.f} }; // krawędź załamania
            Output[ 2 ] = {
                {0.f, -railheight + 0.01f, 0.f},
                {0.f, 1.f, 0.f},
                {0.5f, 0.f} }; // middle
            Output[ 3 ] = {
                {-fHTW - side, -railheight, 0.f},
                {-normalx, normaly, 0.f},
                {0.67f, 0.f} }; // druga
            Output[ 4 ] = {
                {-rozp, -texheight1 - railheight, 0.f},
                {-normalx, normaly, 0.f},
                {1.00f, 0.f} }; // prawy skos
        }
    }
    else {
        // mapowanie proporcjonalne do powierzchni, rozmiar w poprzek określa fTexLength
        auto const max = fTexRatio2 * texturelength; // szerokość proporcjonalna do długości
        auto const map11 = texture_share( fHTW + side, max, 0.25f ); // załamanie od strony 1
        auto const map12 = texture_share( fHTW + side + hypot1, max, 0.5f ); // brzeg od strony 1
        if (transition) {
            // trapez albo przechyłki
            auto const map21 = texture_share( fHTW2 + side2, max, 0.25f ); // załamanie od strony 2
            auto const map22 = texture_share( fHTW2 + side2 + hypot2, max, 0.5f ); // brzeg od strony 2
            // ewentualnie poprawić mapowanie, żeby środek mapował się na 1.435/4.671
            // ((0.3464,0.6536)
            // bo się tekstury podsypki rozjeżdżają po zmianie proporcji profilu
            Output[ 0 ] = {
                {rozp, -texheight1 - railheight, 0.f},
                {normal1.x, normal1.y, 0.f},
                {0.5f - map12, 0.f} }; // lewy brzeg
            Output[ 1 ] = {
                {( fHTW + side ) * cos1, -( fHTW + side ) * sin1 - railheight, 0.f},
                {normal1.x, normal1.y, 0.f},
                {0.5f - map11 , 0.f} }; // krawędź załamania
            Output[ 2 ] = {
                {0.f, -railheight + 0.01f, 0.f},
                {0.f, 1.f, 0.f},
                {0.5f, 0.f} }; // middle
            Output[ 3 ] = {
                {-Output[ 1 ].position.x, +( fHTW + side ) * sin1 - railheight, 0.f},
                {-normal1.x, normal1.y, 0.f},
                {0.5 + map11, 0.f} }; // prawy brzeg początku symetrycznie
            Output[ 4 ] = {
                {-rozp, -texheight1 - railheight, 0.f},
                {-normal1.x, normal1.y, 0.f},
                {0.5f + map12, 0.f} }; // prawy skos
            // przekrój końcowy
            Output[ 5 ] = {
                {rozp2, -fTexHeight2 - railheight, 0.f},
                {normal2.x, normal2.y, 0.f},
                {0.5f - map22, 0.f} }; // lewy brzeg
            Output[ 6 ] = {
                {( fHTW2 + side2 ) * cos2, -( fHTW2 + side2 ) * sin2 - railheight, 0.f},
                {normal2.x, normal2.y, 0.f},
                {0.5f - map21 , 0.f} }; // krawędź załamania
            Output[ 7 ] = {
                {0.f, -railheight + 0.01f, 0.f},
                {0.f, 1.f, 0.f},
                {0.5f, 0.f} }; // middle
            Output[ 8 ] = {
                {-Output[ 6 ].position.x, +( fHTW2 + side2 ) * sin2 - railheight, 0.f},
                {-normal2.x, normal2.y, 0.f},
                {0.5f + map21, 0.f} }; // prawy brzeg początku symetrycznie
            Output[ 9 ] = {
                {-rozp2, -fTexHeight2 - railheight, 0.f},
                {-normal2.x, normal2.y, 0.f},
                {0.5f + map22, 0.f} }; // prawy skos
        }
        else
        {
            Output[ 0 ] = {
                {rozp, -texheight1 - railheight, 0.f},
                {+normal1.x, normal1.y, 0.f},
                {0.5f - map12, 0.f} }; // lewy brzeg
            Output[ 1 ] = {
                {fHTW + side, - railheight, 0.f},
                {+normal1.x, normal1.y, 0.f},
                {0.5f - map11, 0.f} }; // krawędź załamania
            Output[ 2 ] = {
                {0.f, -railheight + 0.01f, 0.f},
                {0.f, 1.f, 0.f},
                {0.5f, 0.f} }; // middle
            Output[ 3 ] = {
                {-fHTW - side, - railheight, 0.f},
                {-normal1.x, normal1.y, 0.f},
                {0.5f + map11, 0.f} }; // druga
            Output[ 4 ] = {
                {-rozp, -texheight1 - railheight, 0.f},
                {-normal1.x, normal1.y, 0.f},
                {0.5f + map12, 0.f} }; // prawy skos
        }
    }
    // asked anew: the profile is also taken by a track joined to this one, before this one is laid itself
    auto const lowering { track_sleepers::bed_lowering( *this ) };
    if( lowering != 0.0 ) {
        // the ballast lowered under the sleepers laid on it, so they stick out of it; the ballast under the sleepers of
        // the model of the track itself is moved by its own trackbed shift, and only as deep as the timbers need over it
        for( auto &point : Output ) {
            point.position.y -= static_cast<float>( lowering );
        }
    }
}

// creates road profile data for current path
void
TTrack::create_road_profile( gfx::vertex_array &Output, bool const Forcetransition ) const {

    auto const fHTW { 0.5f * std::abs( fTrackWidth ) };
    float const fHTW2 { (
        ( iTrapezoid & 2 ) != 0 ? // ten bit oznacza, że istnieje odpowiednie pNext
            0.5f * std::fabs( trNext->fTrackWidth ) : // połowa rozstawu/nawierzchni
            fHTW ) };

    glm::vec3 const normalup { 0.f, 1.f, 0.f };

    auto const texturelength { texture_length( m_material1 ) };
    auto const max = fTexRatio1 * texturelength; // test: szerokość proporcjonalna do długości
    auto const map1 = max > 0.f ? fHTW / max : 0.5f; // obcięcie tekstury od strony 1
    auto const map2 = max > 0.f ? fHTW2 / max : 0.5f; // obcięcie tekstury od strony 2

    auto const transition { true == Forcetransition || iTrapezoid != 0 };

    auto const pointcount{ transition ? 4 : 2 };
    Output.resize( pointcount );

    if( transition ) {
        // trapez albo przechyłki
        float roll1 { 0.f };
        float roll2 { 0.f };

        if( Segment ) {
            Segment->GetRolls( roll1, roll2 );
        }

        Output[ 0 ] = {
            {fHTW * std::cos( roll1 ), -fHTW * std::sin( roll1 ), 0.f},
            normalup,
            {0.5f - map1, 0.f} }; // lewy brzeg początku
        Output[ 1 ] = {
            {-Output[ 0 ].position.x, -Output[ 0 ].position.y, 0.f},
            normalup,
            {0.5f + map1, 0.f} }; // prawy brzeg początku symetrycznie
        Output[ 2 ] = {
            {fHTW2 * std::cos( roll2 ), -fHTW2 * std::sin( roll2 ), 0.f},
            normalup,
            {0.5f - map2, 0.f} }; // lewy brzeg końca
        Output[ 3 ] = {
            {-Output[ 2 ].position.x, -Output[ 2 ].position.y, 0.f},
            normalup,
            {0.5f + map2, 0.f} }; // prawy brzeg początku symetrycznie
    }
    else {
        Output[ 0 ] = {
            {fHTW, 0.f, 0.f},
            normalup,
            {0.5f - map1, 0.f} };
        Output[ 1 ] = {
            {-fHTW, 0.f, 0.f},
            normalup,
            {0.5f + map1, 0.f} };
    }
}

namespace {

// height of the top of a pavement over the road: 0 if it's too narrow to have any beside its kerb
float pavement_height( float const width, float const kerbwidth, float const texheight ) {

    return width > kerbwidth ? -texheight : 0.f;
}

} // namespace

void
TTrack::create_road_side_profile( gfx::vertex_array &Right, gfx::vertex_array &Left, gfx::vertex_array const &Road, bool const Forcetransition ) const {

    auto const fHTW{ 0.5f * std::abs( fTrackWidth ) };
    auto const side{ std::abs( fTexWidth ) }; // szerokść podsypki na zewnątrz szyny albo pobocza
    auto const slop{ std::abs( fTexSlope ) }; // brzeg zewnętrzny
    auto const rozp{ fHTW + side + slop }; // brzeg zewnętrzny

    float fHTW2;
    float side2;
    float slop2;
    float rozp2;
    float fTexHeight2;
    if( iTrapezoid & 2 ) {
        // ten bit oznacza, że istnieje odpowiednie pNext
        // Ra: jest OK
        fHTW2 = 0.5f * std::fabs( trNext->fTrackWidth ); // połowa rozstawu/nawierzchni
        side2 = std::fabs( trNext->fTexWidth );
        slop2 = std::fabs( trNext->fTexSlope ); // nie jest używane później
        rozp2 = fHTW2 + side2 + slop2;
        fTexHeight2 = trNext->fTexHeight1;
    }
    else {
        // gdy nie ma następnego albo jest nieodpowiednim końcem podpięty
        side2 = side;
        slop2 = slop;
        rozp2 = rozp;
        fTexHeight2 = fTexHeight1;
    }

    glm::vec3 const normalup{ 0.f, 1.f, 0.f };

    auto const texturelength{ texture_length( m_material2 ) };

    auto const transition { true == Forcetransition || iTrapezoid != 0 };

    auto const pointcount{ transition ? 6 : 3 };
    Right.resize( pointcount );
    Left.resize( pointcount );


    if( fTexHeight1 >= 0.f ) { // standardowo: od zewnątrz pochylenie, a od wewnątrz poziomo
        Right[ 0 ] = {
            {rozp, -fTexHeight1, 0.f},
            { 1.f, 0.f, 0.f },
            {0.f, 0.f} }; // lewy brzeg podstawy
        Right[ 1 ] = {
            {Road[ 0 ].position.x + side, Road[ 0 ].position.y, 0.f},
            normalup,
            {0.5, 0.f} }; // lewa krawędź załamania
        Right[ 2 ] = {
            {Road[ 0 ].position.x, Road[ 0 ].position.y, 0.f},
            normalup,
            {1.f, 0.f} }; // lewy brzeg pobocza (mapowanie może być inne
        Left[ 0 ] = {
            {Road[ 1 ].position.x, Road[ 1 ].position.y, 0.f},
            normalup,
            {1.f, 0.f} }; // prawy brzeg pobocza
        Left[ 1 ] = {
            {Road[ 1 ].position.x - side, Road[ 1 ].position.y, 0.f},
            normalup,
            {0.5f, 0.f} }; // prawa krawędź załamania
        Left[ 2 ] = {
            {-rozp, -fTexHeight1, 0.f},
            { -1.f, 0.f, 0.f },
            {0.f, 0.f} }; // prawy brzeg podstawy
        if( transition ) {
            // pobocza do trapezowatej nawierzchni - dodatkowe punkty z drugiej strony odcinka
            Right[ 3 ] = {
                {rozp2, -fTexHeight2, 0.f},
                { 1.f, 0.f, 0.f },
                {0.f, 0.f} }; // lewy brzeg lewego pobocza
            Right[ 4 ] = {
                {Road[ 2 ].position.x + side2, Road[ 2 ].position.y, 0.f},
                normalup,
                {0.5f, 0.f} }; // krawędź załamania
            Right[ 5 ] = {
                {Road[ 2 ].position.x, Road[ 2 ].position.y, 0.f},
                normalup,
                {1.f, 0.f} }; // brzeg pobocza
            Left[ 3 ] = {
                {Road[ 3 ].position.x, Road[ 3 ].position.y, 0.f},
                normalup,
                {1.f, 0.f} };
            Left[ 4 ] = {
                {Road[ 3 ].position.x - side2, Road[ 3 ].position.y, 0.f},
                normalup,
                {0.5f, 0.f} };
            Left[ 5 ] = {
                {-rozp2, -fTexHeight2, 0.f},
                { -1.f, 0.f, 0.f },
                {0.f, 0.f} }; // prawy brzeg prawego pobocza
        }
    }
    else { // wersja dla chodnika: skos 1:3.75, każdy chodnik innej szerokości
        // mapowanie propocjonalne do szerokości chodnika
        // krawężnik jest mapowany od 31/64 do 32/64 lewy i od 32/64 do 33/64 prawy
        auto const d = -fTexHeight1 / 3.75f; // krawężnik o wysokości 150mm jest pochylony 40mm
        auto const max = fTexRatio2 * texturelength; // test: szerokość proporcjonalna do długości
        auto const map1l = texture_share( side, max, 0.484375f ); // obcięcie tekstury od lewej strony punktu 1
        auto const map1r = texture_share( slop, max, 0.484375f ); // obcięcie tekstury od prawej strony punktu 1
        auto const h1r = pavement_height( slop, d, fTexHeight1 );
        auto const h1l = pavement_height( side, d, fTexHeight1 );

        Right[ 0 ] = {
            {Road[ 0 ].position.x + slop, Road[ 0 ].position.y + h1r, 0.f},
            normalup,
            {0.515625f + map1r, 0.f} }; // prawy brzeg prawego chodnika
        Right[ 1 ] = {
            {Road[ 0 ].position.x + d, Road[ 0 ].position.y + h1r, 0.f},
            normalup,
            {0.515625f, 0.f} }; // prawy krawężnik u góry
        Right[ 2 ] = {
            {Road[ 0 ].position.x, Road[ 0 ].position.y, 0.f},
            { -1.f, 0.f, 0.f },
            {0.515625f - d / 2.56f, 0.f} }; // prawy krawężnik u dołu
        Left[ 0 ] = {
            {Road[ 1 ].position.x, Road[ 1 ].position.y, 0.f},
            { 1.f, 0.f, 0.f },
            {0.484375f + d / 2.56f, 0.f} }; // lewy krawężnik u dołu
        Left[ 1 ] = {
            {Road[ 1 ].position.x - d, Road[ 1 ].position.y + h1l, 0.f},
            normalup,
            {0.484375f, 0.f} }; // lewy krawężnik u góry
        Left[ 2 ] = {
            {Road[ 1 ].position.x - side, Road[ 1 ].position.y + h1l, 0.f},
            normalup,
            {0.484375f - map1l, 0.f} }; // lewy brzeg lewego chodnika

        if( transition ) {
            // pobocza do trapezowatej nawierzchni - dodatkowe punkty z drugiej strony odcinka
            slop2 = std::fabs(iTrapezoid & 2 ? slop2 : slop); // szerokość chodnika po prawej
            auto const map2l = texture_share( side2, max, 0.484375f ); // obcięcie tekstury od lewej strony punktu 2
            auto const map2r = texture_share( slop2, max, 0.484375f ); // obcięcie tekstury od prawej strony punktu 2
            auto const h2r = pavement_height( slop2, d, fTexHeight2 );
            auto const h2l = pavement_height( side2, d, fTexHeight2 );

            Right[ 3 ] = {
                {Road[ 2 ].position.x + slop2, Road[ 2 ].position.y + h2r, 0.f},
                normalup,
                {0.515625f + map2r, 0.f} }; // prawy brzeg prawego chodnika
            Right[ 4 ] = {
                {Road[ 2 ].position.x + d, Road[ 2 ].position.y + h2r, 0.f},
                normalup,
                {0.515625f, 0.f} }; // prawy krawężnik u góry
            Right[ 5 ] = {
                {Road[ 2 ].position.x, Road[ 2 ].position.y, 0.f},
                { -1.f, 0.f, 0.f },
                {0.515625f - d / 2.56f, 0.f} }; // prawy krawężnik u dołu
            Left[ 3 ] = {
                {Road[ 3 ].position.x, Road[ 3 ].position.y, 0.f},
                { 1.f, 0.f, 0.f },
                {0.484375f + d / 2.56f, 0.f} }; // lewy krawężnik u dołu
            Left[ 4 ] = {
                {Road[ 3 ].position.x - d, Road[ 3 ].position.y + h2l, 0.f},
                normalup,
                {0.484375f, 0.f} }; // lewy krawężnik u góry
            Left[ 5 ] = {
                {Road[ 3 ].position.x - side2, Road[ 3 ].position.y + h2l, 0.f},
                normalup,
                {0.484375f - map2l, 0.f} }; // lewy brzeg lewego chodnika
        }
    }
}

void
TTrack::settle_switch_trackbed_material() {
    // try to get trackbed material from a regular track connected to the primary path
    if( SwitchExtension->m_material3 == null_handle && trPrev != nullptr
     && trPrev->eType == tt_Normal ) {
        SwitchExtension->m_material3 = trPrev->m_material2;
    }
    if( SwitchExtension->m_material3 == null_handle && trNext != nullptr
     && trNext->eType == tt_Normal ) {
        SwitchExtension->m_material3 = trNext->m_material2;
    }
}

track_bed::Section
TTrack::ballast_section( int const End ) {

    gfx::vertex_array profile;
    auto shift { 0.f };
    if( eType == tt_Switch ) {
        settle_switch_trackbed_material();
        auto const path { End == 2 ? 1 : 0 };
        create_track_bed_profile( profile, SwitchExtension->pPrevs[ path ], SwitchExtension->pNexts[ path ], true );
    }
    else {
        create_track_bed_profile( profile, trPrev, trNext, true );
        shift = ( m_sleeper_enabled ? m_sleeper_ballast_z : 0.f );
    }
    // the section of the further end follows the one of the nearer end, where they differ
    auto const first { End != 0 && profile.size() > track_bed::ringSize ? track_bed::ringSize : 0 };
    track_bed::Section section;
    for( std::size_t point = 0; point < section.size(); ++point ) {
        auto const &position { profile[ first + point ].position };
        section[ point ] = { position.x, position.y + shift };
    }
    return section;
}

track_bed::Ramp
TTrack::ballast_ramp( int const End, double const Limit ) {

    auto const joined { track_blend::ballast_at( *this, End ) };
    if( joined.track == nullptr ) {
        return {};
    }
    return track_bed::MeetHalfway( ballast_section( End ), joined.track->ballast_section( joined.end ), ( End == 0 ) == ( joined.end == 0 ), Limit );
}

void
TTrack::create_switch_trackbed( gfx::vertex_array &Output, track_bed::Sunk &Laid, std::vector<track_bed::BedPiece> &Pieces ) {
    settle_switch_trackbed_material();
    // without material don't bother, nor when the ballast isn't laid under the 3D sleepers
    if( SwitchExtension->m_material3 == null_handle || ( m_sleepers3d.active && false == Global.Sleepers3DBed ) ) { return; }
    // generate trackbed for each path of the switch...
    auto const texturelength { texture_length( SwitchExtension->m_material3 ) };
    gfx::vertex_array trackbedprofile;
    gfx::vertex_array trackbedvertices1;
    gfx::vertex_array trackbedvertices2;
    // main trackbed
    create_track_bed_profile( trackbedprofile, SwitchExtension->pPrevs[ 0 ], SwitchExtension->pNexts[ 0 ] );
    SwitchExtension->Segments[ 0 ]->RenderLoft( trackbedvertices1, m_origin, trackbedprofile, true, texturelength );
    // side trackbed
    create_track_bed_profile( trackbedprofile, SwitchExtension->pPrevs[ 1 ], SwitchExtension->pNexts[ 1 ] );
    SwitchExtension->Segments[ 1 ]->RenderLoft( trackbedvertices2, m_origin, trackbedprofile, true, texturelength );
    if( trackbedvertices1.size() != trackbedvertices2.size() ) {
        // a path made of several curves has more pieces than the other one, and the two are combined piece by piece,
        // so both are lofted again in the same number of equal pieces, else the trackbed would end where the shorter count does
        auto const steps { std::max( SwitchExtension->Segments[ 0 ]->RaSegCount(), SwitchExtension->Segments[ 1 ]->RaSegCount() ) };
        trackbedvertices1.clear();
        trackbedvertices2.clear();
        create_track_bed_profile( trackbedprofile, SwitchExtension->pPrevs[ 0 ], SwitchExtension->pNexts[ 0 ] );
        SwitchExtension->Segments[ 0 ]->RenderLoftSteps( trackbedvertices1, m_origin, trackbedprofile, texturelength, steps );
        create_track_bed_profile( trackbedprofile, SwitchExtension->pPrevs[ 1 ], SwitchExtension->pNexts[ 1 ] );
        SwitchExtension->Segments[ 1 ]->RenderLoftSteps( trackbedvertices2, m_origin, trackbedprofile, texturelength, steps );
    }
    // led into the ballast of the tracks joined to the switch. the ramps at the ends of the two paths are of one length, as both
    // paths have to keep the same number of pieces
    auto const limit { 0.5 * std::min( SwitchExtension->Segments[ 0 ]->GetLength(), SwitchExtension->Segments[ 1 ]->GetLength() ) };
    auto const startramp { ballast_ramp( 0, limit ) };
    auto endramp1 { ballast_ramp( 1, limit ) };
    auto endramp2 { ballast_ramp( 2, limit ) };
    endramp1.length = std::max( endramp1.length, endramp2.length );
    endramp2.length = endramp1.length;
    track_bed::LayRamp( trackbedvertices1, startramp, false );
    track_bed::LayRamp( trackbedvertices2, startramp, false );
    track_bed::LayRamp( trackbedvertices1, endramp1, true );
    track_bed::LayRamp( trackbedvertices2, endramp2, true );
    if( is_sunken() && false == trackbedvertices1.empty() && false == trackbedvertices2.empty() ) {
        // the ground stays down along the blades of both paths, and the two strips are kept apart by themselves
        auto const main { trackbedvertices1 };
        auto const side { trackbedvertices2 };
        auto const ground { ground_beside() };
        auto how { sinking( 0 ) };
        how.ground = ground;
        how.beside = &side;
        Laid = track_bed::Sink( trackbedvertices1, how, &Pieces );
        how = sinking( 1 );
        how.ground = ground;
        how.beside = &main;
        auto laid2 { track_bed::Sink( trackbedvertices2, how, &Pieces ) };
        Output = std::move( trackbedvertices1 );
        track_bed::Append( Output, trackbedvertices2 );
        track_bed::AppendFringe( Laid, laid2 );
        // each path has the stock rail the blade of the other one goes by
        SwitchExtension->m_pushedground.clear();
        SwitchExtension->m_blankets.clear();
        for( auto const blade : { 1, 0 } ) {
            for( auto &blanket : ( blade == 1 ? Laid : laid2 ).blankets ) {
                if( blanket.bladed() ) {
                    SwitchExtension->m_blankets.push_back( { std::move( blanket ), {}, blade } );
                }
                else {
                    Laid.covers.push_back( { blanket.from, blanket.to, blanket.Mesh() } );
                }
            }
            auto &ground { blade == 1 ? Laid.pushed : laid2.pushed };
            if( ground.has_value() ) {
                SwitchExtension->m_pushedground.push_back( { std::move( *ground ), {}, blade } );
            }
            if( auto &sweep { SwitchExtension->m_sweeps[ blade ] }; false == sweep.has_value() ) {
                auto const opening { blade_opening( blade ) };
                // after a snapshot of a switch thrown before it the whole way of the blades is swept
                sweep = m_sweptground.Stretches().empty() ? track_bed::Sweep { opening, opening, opening } : track_bed::Sweep { 0.f, std::max( blade_opening_most(), opening ), 0.f };
            }
        }
        return;
    }
    if( scatters_ballast() ) {
        Laid = track_bed::Scatter( trackbedvertices1 );
        auto const other { track_bed::Scatter( trackbedvertices2 ) };
        track_bed::AppendFringe( Laid, other );
    }
    // ...then combine them into a single geometry sequence
    auto const segmentsize { 10 };
    auto const segmentcount { std::min( trackbedvertices1.size(), trackbedvertices2.size() ) / segmentsize };
    auto *sampler1 { trackbedvertices1.data() };
    auto *sampler2 { trackbedvertices2.data() };
    auto const isright { SwitchExtension->RightSwitch };
    auto const isleft { false == isright };
    auto const samplersoffset { isright ? 2 : 0 };
    auto const geometryoffset { 0.025f };
    for( int segment = 0; segment < segmentcount; ++segment ) {
        // main trackbed
        // lower outer edge to avoid z-fighting
        if( isright ) {
            ( sampler1 + samplersoffset + 0 )->position.y -= geometryoffset;
            ( sampler1 + samplersoffset + 1 )->position.y -= geometryoffset;
        }
        if( isleft ) {
            ( sampler1 + samplersoffset + 6 )->position.y -= geometryoffset;
            ( sampler1 + samplersoffset + 7 )->position.y -= geometryoffset;
        }
        // copy the data
        for( auto pointidx = 0; pointidx < segmentsize; ++pointidx ) {
            Output.emplace_back( *( sampler1 + pointidx ) );
        }
        // side trackbed
        // lower outer edge to avoid z-fighting
        if( isleft ) {
            ( sampler2 - samplersoffset + 2 )->position.y -= geometryoffset;
            ( sampler2 - samplersoffset + 3 )->position.y -= geometryoffset;
        }
        if( isright ) {
            ( sampler2 - samplersoffset + 8 )->position.y -= geometryoffset;
            ( sampler2 - samplersoffset + 9 )->position.y -= geometryoffset;
        }
        // copy the data
        for( auto pointidx = 0; pointidx < segmentsize; ++pointidx ) {
            Output.emplace_back( *( sampler2 + pointidx ) );
        }
        // switch to next segment data
        sampler1 += segmentsize;
        sampler2 += segmentsize;
    }
}

material_handle
TTrack::copy_adjacent_trackbed_material( TTrack const *Exclude ) {

    if( iCategoryFlag != 1 ) { return null_handle; } // tracks only

    auto &material { eType == tt_Switch ? SwitchExtension->m_material3 : m_material2 };

    if( material != null_handle ) { return material; } // already has material

    std::vector<TTrack *> adjacents;
    switch( eType ) {
        case tt_Normal: {
            // for regular tracks don't set the trackbed texture if we aren't sitting next to a part of a double slip
            if( auto const hasadjacentswitch {
                    ( trPrev && trPrev->eType == tt_Switch )
                 || ( trNext && trNext->eType == tt_Switch ) };
                true == hasadjacentswitch ) {
                adjacents.emplace_back( trPrev );
                adjacents.emplace_back( trNext );
            }
            break;
        }
        case tt_Switch: {
            // only check the neighbours of the main track
            adjacents.emplace_back( SwitchExtension->pPrevs[ 0 ] );
            adjacents.emplace_back( SwitchExtension->pNexts[ 0 ] );
            break;
        }
        default: {
            break;
        }
    }

    for( auto *adjacent : adjacents ) {
        if( adjacent != nullptr && adjacent != Exclude ) {
            material = adjacent->copy_adjacent_trackbed_material( this );
            if( material != null_handle ) { break; } // got what we wanted
        }
    }

    return material;
}



path_table::~path_table() {

    TIsolated::DeleteAll();
}

// binds the isolated section with its events and its memory cell, made when the scenery has none of its name
void
path_table::init_isolated( TIsolated *isolated ) {

    isolated->AssignEvents();

    auto *memorycell = simulation::Memory.find( isolated->asName ); // czy jest komóka o odpowiedniej nazwie
    if( memorycell == nullptr ) {
        // utworzenie automatycznej komórki
        // TODO: determine suitable location for this one, create and add world reference node
        scene::node_data nodedata;
        nodedata.name = isolated->asName;
        auto made { std::make_unique<TMemCell>( nodedata ) }; // to nie musi mieć nazwy, nazwa w wyszukiwarce wystarczy
        // NOTE: autogenerated cells aren't exported; they'll be autogenerated anew when exported file is loaded
        made->is_exportable = false;
        memorycell = made.release();
        simulation::Memory.insert( memorycell );
    }
    // przypisanie powiązanej komórki
    isolated->pMemCell = memorycell;
}

namespace {

// the start of a plain track joined to the track found at it, as the load of the whole scenery joins it
void join_plain_start( TTrack &Track, TTrack *Matching, int const Connection ) {

    switch( Connection ) {
        case -1: // Ra: pierwsza koncepcja zawijania samochodów i statków
            // if ((Track->iCategoryFlag&1)==0) //jeśli nie jest torem szynowym
            // Track->ConnectPrevPrev(Track,0); //łączenie końca odcinka do samego siebie
            break;
        case 0:
            Track.ConnectPrevPrev( Matching, 0 );
            break;
        case 1:
            Track.ConnectPrevNext( Matching, 1 );
            break;
        case 2:
            Track.ConnectPrevPrev( Matching, 0 ); // do Point1 pierwszego
            Matching->SetConnections( 0 ); // zapamiętanie ustawień w Segmencie
            break;
        case 3:
            Track.ConnectPrevNext( Matching, 1 ); // do Point2 pierwszego
            Matching->SetConnections( 0 ); // zapamiętanie ustawień w Segmencie
            break;
        case 4:
            Matching->Switch( 1 );
            Track.ConnectPrevPrev( Matching, 2 ); // do Point1 drugiego
            Matching->SetConnections( 1 ); // robi też Switch(0)
            Matching->Switch( 0 );
            break;
        case 5:
            Matching->Switch( 1 );
            Track.ConnectPrevNext( Matching, 3 ); // do Point2 drugiego
            Matching->SetConnections( 1 ); // robi też Switch(0)
            Matching->Switch( 0 );
            break;
        default:
            break;
    }
}

// the end of a plain track joined to the track found at it, as the load of the whole scenery joins it
void join_plain_finish( TTrack &Track, TTrack *Matching, int const Connection ) {

    switch( Connection ) {
        case -1: // Ra: pierwsza koncepcja zawijania samochodów i statków
            // if ((Track->iCategoryFlag&1)==0) //jeśli nie jest torem szynowym
            // Track->ConnectNextNext(Track,1); //łączenie końca odcinka do samego siebie
            break;
        case 0:
            Track.ConnectNextPrev( Matching, 0 );
            break;
        case 1:
            Track.ConnectNextNext( Matching, 1 );
            break;
        case 2:
            Track.ConnectNextPrev( Matching, 0 );
            Matching->SetConnections( 0 ); // zapamiętanie ustawień w Segmencie
            break;
        case 3:
            Track.ConnectNextNext( Matching, 1 );
            Matching->SetConnections( 0 ); // zapamiętanie ustawień w Segmencie
            break;
        case 4:
            Matching->Switch( 1 );
            Track.ConnectNextPrev( Matching, 2 );
            Matching->SetConnections( 1 ); // robi też Switch(0)
            break;
        case 5:
            Matching->Switch( 1 );
            Track.ConnectNextNext( Matching, 3 );
            Matching->SetConnections( 1 ); // robi też Switch(0)
            break;
        default:
            break;
    }
}

// an end of a plain track (0 its start, 1 its end) joined to the end of a switch which was there before, and may be in use: into the slots
// of the switch, which stays set as it was (switch_joints::JoinSetSwitch())
void join_set_switch( TTrack &Track, int const End, TTrack &Switch, int const Endpoint ) {

    switch_joints::JoinSetSwitch( Track, End, Switch, Endpoint );
    TTrack::JointsChanged();
}

// whether the end of a track found is that of a switch which was there before the region of the logic being joined: Added holds the
// tracks of that region, none at the load of the whole scenery
bool earlier_switch( TTrack const *Matching, int const Connection, std::unordered_set<TTrack const *> const *Added ) {

    return Added != nullptr
        && Connection >= 2 && Connection <= 5
        && Matching->eType == tt_Switch && Matching->SwitchExtension != nullptr
        && false == Added->contains( Matching );
}

// the free end of a plain track (0 its start, 1 its end) joined to the track found at it
void join_plain_end( TTrack &Track, int const End, std::unordered_set<TTrack const *> const *Added ) {

    auto const point { End == 0 ? Track.CurrentSegment()->FastGetPoint_0() : Track.CurrentSegment()->FastGetPoint_1() };
    auto const [ matching, connection ] { simulation::Region->find_path( point, &Track ) };
    if( earlier_switch( matching, connection, Added ) ) {
        join_set_switch( Track, End, *matching, connection );
        return;
    }
    if( End == 0 ) {
        join_plain_start( Track, matching, connection );
    }
    else {
        join_plain_finish( Track, matching, connection );
    }
}

// the free ends of a switch of a region of the logic loaded late joined to the plain tracks which were there before: a plain track
// joins a switch, and these were joined when the switch wasn't there. Into the slots of the switch, as it's set
void join_earlier_plain_tracks( TTrack &Switch, std::unordered_set<TTrack const *> const &Added, std::vector<TTrack *> &Joined ) {

    auto const &extension { *Switch.SwitchExtension };
    for( auto const endpoint : { 2, 3, 4, 5 } ) {
        auto const path { endpoint < 4 ? 0 : 1 };
        auto const start { endpoint % 2 == 0 };
        auto const &segment { extension.Segments[ path ] };
        if( segment == nullptr || ( start ? extension.pPrevs[ path ] : extension.pNexts[ path ] ) != nullptr ) {
            continue;
        }
        auto const point { start ? segment->FastGetPoint_0() : segment->FastGetPoint_1() };
        auto const [ other, end ] { simulation::Region->find_path( point, &Switch ) };
        if( other == nullptr || other->eType != tt_Normal || end < 0 || end > 1 || Added.contains( other ) ) {
            continue;
        }
        join_set_switch( *other, end, Switch, endpoint );
        Joined.push_back( other );
    }
}

// the track and the tracks joined to it, those of both paths of a switch
void add_with_neighbours( TTrack *Track, std::vector<TTrack *> &Tracks ) {

    Tracks.push_back( Track );
    std::vector neighbours { Track->trPrev, Track->trNext };
    if( Track->eType == tt_Switch && Track->SwitchExtension != nullptr ) {
        auto const &extension { *Track->SwitchExtension };
        neighbours.insert( neighbours.end(), { extension.pPrevs[ 0 ], extension.pPrevs[ 1 ], extension.pNexts[ 0 ], extension.pNexts[ 1 ] } );
    }
    std::ranges::copy_if( neighbours, std::back_inserter( Tracks ), []( TTrack const *Neighbour ) { return Neighbour != nullptr; } );
}

// the portal flag of a track named *..., as init_track() sets it, for a track loaded earlier whose joints changed: a portal only while
// its start is free and its end joined
void refresh_portal( TTrack &Track ) {

    if( false == Track.name().starts_with( '*' ) ) {
        return;
    }
    if( switch_joints::IsPortal( Track.name(), Track.CurrentPrev() != nullptr, Track.CurrentNext() != nullptr ) ) {
        Track.iCategoryFlag |= 0x100;
    }
    else {
        Track.iCategoryFlag &= ~0x100;
    }
}

} // namespace

// legacy method, initializes tracks after deserialization from scenario file
// joins the track to the tracks around it and binds it to what it refers to by name: the loop body of InitTracks()
void
path_table::init_track( TTrack *track, std::unordered_set<TTrack const *> const *Added ) const {

    track->AssignEvents();

    auto const &trackname { track->name() };

    switch (track->eType) {

    case tt_Table: {
        // obrotnicę też łączymy na starcie z innymi torami
        // szukamy modelu o tej samej nazwie
        auto *instance = simulation::Instances.find( trackname );
        // wiązanie toru z modelem obrotnicy
        track->RaAssign(
            instance,
            simulation::Events.FindEvent( trackname + ":done" ),
            simulation::Events.FindEvent( trackname + ":joined" ) );
        if( instance == nullptr ) {
            // jak nie ma modelu to pewnie jest wykolejnica, a ta jest domyślnie zamknięta i wykoleja
            break;
        }
        // no break on purpose:
        // "jak coś pójdzie źle, to robimy z tego normalny tor"
    }
    case tt_Normal: {
        // tylko proste są podłączane do rozjazdów, stąd dwa rozjazdy się nie połączą ze sobą
        if( track->CurrentPrev() == nullptr ) {
            // tylko jeśli jeszcze nie podłączony
            join_plain_end( *track, 0, Added );
        }
        if( track->CurrentNext() == nullptr ) {
            // tylko jeśli jeszcze nie podłączony
            join_plain_end( *track, 1, Added );
        }
        break;
    }
    case tt_Switch: {
        // dla rozjazdów szukamy eventów sygnalizacji rozprucia
        track->AssignForcedEvents(
            simulation::Events.FindEvent( trackname + ":forced+" ),
            simulation::Events.FindEvent( trackname + ":forced-" ) );
        break;
    }
    default: {
        break;
    }
    } // switch

    if( trackname[0] == '*'
     && !track->CurrentPrev() && track->CurrentNext() ) {
        // możliwy portal, jeśli nie podłączony od strony 1
        // ustawienie flagi portalu
        track->iCategoryFlag |= 0x100;
    }

    {
        auto const inputcellname { track->m_friction.first };

        if( false == inputcellname.empty() ) {
            track->m_friction.second = simulation::Memory.find( inputcellname );
            if( track->m_friction.second == nullptr ) {
                ErrorLog( "Bad track: " + ( trackname.empty() ? "unnamed track" : "\"" + trackname + "\"" ) + " can't find assigned memory cell \"" + inputcellname + "\"" );
            }
        }
    }
}

void
path_table::InitTracks() {

#ifdef EU07_IGNORE_LEGACYPROCESSINGORDER
    for( auto *track : m_items ) {
#else
    // NOTE: legacy code peformed item operations last-to-first due to way the items were added to the list
    // this had impact in situations like two possible connection candidates, where only the first one would be used
    for( auto first = std::rbegin(m_items); first != std::rend(m_items); ++first ) {
        auto *track = *first;
#endif
        init_track( track );
    }

    // the plain tracks are joined to the switches above, a switch right after another one only here, once they are. Such joints were
    // left open before, so each one is told in the log, with both switches
    auto switchjoints { 0 };
    for( auto *track : m_items ) {
        if( track->eType != tt_Switch ) {
            continue;
        }
        for( auto const *other : track->join_switches() ) {
            ++switchjoints;
            auto const &location { track->location() };
            WriteLog( std::format( R"(Switch "{}" at {:.1f} {:.1f} joined directly to switch "{}")", track->name(), location.x, location.z, other->name() ) );
        }
    }
    if( switchjoints > 0 ) {
        WriteLog( std::format( "Switches joined directly to other switches: {} joints, left open before", switchjoints ) );
    }

    if( Global.CreateSwitchTrackbeds ) {
        // do this after all connections are established, otherwise missing switch connections
        // may prevent us from obtaining texture data for basic track from 'across' a switch
        for( auto *track : m_items ) {
            // try to assign missing trackbed materials for switches and tracks neighbouring switches
            switch( track->eType ) {

            case tt_Normal:
            case tt_Switch: {
                track->copy_adjacent_trackbed_material();
                break;
            }
            default: {
                break;
            }
            } // switch
        }
    }

    auto *isolated = TIsolated::Root();
    while( isolated ) {
        init_isolated( isolated );
        isolated = isolated->Next();
    }

    // the physics goes by the cant at the joints too, and comes before any geometry is made
    for( auto *track : m_items ) {
        track->share_joints();
    }

    TTrack::fetch_default_profiles();
}

// initializes the tracks added from the index on, as InitTracks() does all of them, for a region of the logic loaded during the
// simulation: the joins to the tracks around them, older ones among them, the switches joined to switches, and the cant shared at
// the joints of the new tracks and of those they were joined to. The switches loaded before may be in use: they are joined as they
// are set, not thrown over, and a new switch is joined to the plain tracks loaded before, which aren't run again
void
path_table::InitTracks( std::size_t const First ) {

    std::unordered_set<TTrack const *> const added { std::next( m_items.begin(), static_cast<std::ptrdiff_t>( First ) ), m_items.end() };
    for( auto index { m_items.size() }; index > First; --index ) {
        init_track( m_items[ index - 1 ], &added );
    }
    // the isolated sections the new tracks made: those without their memory cell yet
    for( auto *isolated { TIsolated::Root() }; isolated != nullptr; isolated = isolated->Next() ) {
        if( isolated->pMemCell == nullptr ) {
            init_isolated( isolated );
        }
    }
    std::vector<TTrack *> joined;
    for( auto index { First }; index < m_items.size(); ++index ) {
        auto *track { m_items[ index ] };
        if( track->eType == tt_Switch && track->SwitchExtension != nullptr ) {
            track->join_switches();
            join_earlier_plain_tracks( *track, added, joined );
        }
        add_with_neighbours( track, joined );
    }
    std::ranges::sort( joined );
    auto const [ last, end ] { std::ranges::unique( joined ) };
    joined.erase( last, end );
    for( auto *track : joined ) {
        if( false == added.contains( track ) ) {
            refresh_portal( *track );
        }
        track->share_joints();
    }
}

void
path_table::forget( TAnimModel const *Model ) const {

    for( auto const *track : m_items ) {
        // the model shares its place with the fields of the switches and of the crossroads
        if( track != nullptr
         && track->eType == tt_Table
         && track->SwitchExtension != nullptr
         && track->SwitchExtension->pModel == Model ) {
            track->SwitchExtension->pModel = nullptr;
        }
    }
}

std::vector<TTrack *>
path_table::release( std::unordered_set<TTrack const *> const &Released ) {

    auto const drop = [ &Released ]( TTrack *&Link ) {
        if( Link == nullptr || false == Released.contains( Link ) ) {
            return false;
        }
        Link = nullptr;
        return true; };
    std::vector<TTrack *> touched;
    for( auto *track : m_items ) {
        if( track == nullptr || Released.contains( track ) ) {
            continue;
        }
        auto changed { drop( track->trPrev ) };
        if( drop( track->trNext ) ) {
            // nothing to narrow or widen to any more: the drawing of the track takes the next one for there with this bit
            track->iTrapezoid &= ~2;
            changed = true;
        }
        if( track->SwitchExtension != nullptr ) {
            for( auto &link : track->SwitchExtension->pPrevs ) {
                changed = drop( link ) || changed;
            }
            for( auto &link : track->SwitchExtension->pNexts ) {
                changed = drop( link ) || changed;
            }
        }
        if( changed ) {
            touched.push_back( track );
        }
    }
    for( auto *track : touched ) {
        refresh_portal( *track );
        track->share_joints();
    }
    return take_out( [ &Released ]( TTrack const *Track ) { return Released.contains( Track ); } );
}

namespace {

// the tightest radius of the curve of a path in the plan [m], from the circles through its design points about 5 m apart
// (without the unevenness, whose short waves would bend it): the curve the axles of a vehicle follow, whether the track
// gives the radius or only its control points. 0 for a straight one; a radius over 15 km is taken for one, as
// TDynamicObject::Update() takes it
double tightest_radius(TSegment const &Segment) {

    auto const length { Segment.GetLength() };
    if( length < 0.5 ) {
        return 0.0;
    }
    auto const intervals { std::max( 2, static_cast<int>( std::ceil( length / 5.0 ) ) ) };
    std::vector<glm::dvec3> points;
    points.reserve( static_cast<std::size_t>( intervals ) + 1 );
    for( int index = 0; index <= intervals; ++index ) {
        points.emplace_back( Segment.FastGetPoint( static_cast<double>( index ) / intervals ) );
    }
    // the plan seen along the vertical of the body: on a curved one the y of the world isn't up
    return world_geometry::tightest_plan_radius( world_geometry::current_body(), points );
}

} // namespace

double
TTrack::TightestRadius() const {
    return Segment != nullptr ? tightest_radius( *Segment ) : 0.0;
}

road_turn::Way
TTrack::CrossingWay( int const Route ) const {

    return SwitchExtension != nullptr ? road_turn::Through( SwitchExtension->Segments, Route ) : road_turn::Way {};
}

void
path_table::CheckTracks() const {

    std::vector<track_check::track> tracks;
    for( auto const *path : sequence() ) {
        if( path == nullptr || ( path->iCategoryFlag & 1 ) == 0 || path->Segment == nullptr ) {
            continue;
        }
        track_check::track track;
        track.name = path->name();
        track.velocity = path->VelocityGet();
        track.plain = ( path->eType == tt_Normal );
        track.radius = track.plain ? tightest_radius( *path->Segment ) : 0.0;
        float roll1 { 0.f };
        float roll2 { 0.f };
        path->Segment->GetRolls( roll1, roll2 );
        track.gauge = path->fTrackWidth;
        auto const spacing { 1000.0 * derailment::contact_spacing( track.gauge ) };
        track.cant = { spacing * std::sin( roll1 ), spacing * std::sin( roll2 ) };
        track.damage = path->iDamageFlag;
        track.uneven = path->m_uneven;
        tracks.emplace_back( std::move( track ) );
    }
    track_check::scan( tracks, []( std::string const &Line ) { WriteLog( Line ); } );
}

// legacy method, sends list of occupied paths over network
void
path_table::TrackBusyList() const {
    // wysłanie informacji o wszystkich zajętych odcinkach
    for( auto const *path : m_items ) {
        if( false == path->name().empty() // musi być nazwa
         && false == path->Dynamics.empty() ) {
            // zajęty
            multiplayer::WyslijString( path->name(), 8 );
        }
    }
}

// legacy method, sends list of occupied path sections over network
void
path_table::IsolatedBusyList() const {
    // wysłanie informacji o wszystkich odcinkach izolowanych
    for( auto *Current = TIsolated::Root(); Current != nullptr; Current = Current->Next() ) {

        if( Current->Busy() ) { multiplayer::WyslijString( Current->asName, 11 ); }
        else                  { multiplayer::WyslijString( Current->asName, 10 ); }
    }
    multiplayer::WyslijString( "none", 10 ); // informacja o końcu listy
}

// legacy method, sends state of specified path section over network
void
path_table::IsolatedBusy( std::string const &Name ) const {
    // wysłanie informacji o odcinku izolowanym (t)
    // Ra 2014-06: do wyszukania użyć drzewka nazw
    for( auto *Current = TIsolated::Root(); Current != nullptr; Current = Current->Next() ) {
        if( Current->asName == Name ) {
            if( Current->Busy() ) { multiplayer::WyslijString( Current->asName, 11 ); }
            else                  { multiplayer::WyslijString( Current->asName, 10 ); }
            // nie sprawdzaj dalszych
            return;
        }
    }
    multiplayer::WyslijString( Name, 10 ); // wolny (technically not found but, eh)
}

namespace {

// adds the first segments of the switch extension of the track, up to the count, if it has one; skipempty: without the zero-length ones
void add_switch_segments( TTrack const &track, int const count, bool const skipempty, std::vector<TSegment *> &segments )
{
    if( track.SwitchExtension == nullptr ) { return; }
    for( int i = 0; i < count; ++i ) {
        auto *seg = track.SwitchExtension->Segments[ i ].get();
        if( seg == nullptr )    { continue; }
        if( skipempty && seg->GetLength() <= 0.0 ) { continue; }
        segments.push_back( seg );
    }
}

// Returns the list of segments to walk when laying out sleepers for a given track.
// For plain tracks/turntables we just use the active Segment. For switches, crossings
// and tributaries we use every initialised sub-path so the user gets sleepers covering
// the full footprint of the junction (not just the currently-selected route).
std::vector<TSegment *> sleeper_segments_for( TTrack const &Track )
{
    std::vector<TSegment *> out;
    switch( Track.eType ) {
    case tt_Switch:
    case tt_Tributary: {
        // both main + diverging branches
        add_switch_segments( Track, 2, false, out );
        break;
    }
    case tt_Cross: {
        // a road crossing potentially holds up to 6 connection segments; iterate them all,
        // skipping zero-length / null entries.
        add_switch_segments( Track, 6, true, out );
        break;
    }
    case tt_Normal:
    case tt_Table:
    default: {
        if( Track.Segment ) { out.push_back( Track.Segment.get() ); }
        break;
    }
    }
    return out;
}

// Local-space transform (relative to Origin) of the sleeper at distance S along the Segment,
// or none at a degenerate spot (e.g. zero-length sub-segment) where no tangent can be taken.
// Eps is the half-span of the central difference used to extract the tangent.
std::optional<glm::mat4> sleeper_transform( TSegment const &Segment, double const S, double const Eps, glm::dvec3 const &Origin, glm::vec3 const &Offset )
{
    glm::dvec3 pos;
    glm::vec3 angles;
    Segment.RaPositionGet( S, pos, angles );

    // tangent direction via central difference (clamped to the segment endpoints)
    glm::dvec3 p_back;
    glm::dvec3 p_fwd;
    glm::vec3 dummy;
    Segment.RaPositionGet( std::max( 0.0, S - Eps ), p_back, dummy );
    Segment.RaPositionGet( std::min( Segment.GetLength(), S + Eps ), p_fwd, dummy );
    auto tangent = glm::vec3( p_fwd - p_back );
    if( glm::length2( tangent ) < 1e-8f ) {
        // skip this position rather than emit a junk transform with NaN normals.
        return std::nullopt;
    }
    tangent = glm::normalize( tangent );

    // build an orthonormal basis around the tangent. world up is the reference; if the
    // track is almost vertical we fall back to world X so cross() doesn't collapse.
    glm::vec3 up_ref { 0.f, 1.f, 0.f };
    if( std::abs( glm::dot( tangent, up_ref ) ) > 0.999f ) { up_ref = glm::vec3( 1.f, 0.f, 0.f ); }
    glm::vec3 side = glm::normalize( glm::cross( up_ref, tangent ) );
    glm::vec3 up   = glm::cross( tangent, side );

    // apply track roll (banking) around the tangent / forward axis.
    if( float const roll = angles.x; roll != 0.f ) {
        auto const roll_mat = glm::rotate( glm::mat4( 1.f ), roll, tangent );
        side = glm::vec3( roll_mat * glm::vec4( side, 0.f ) );
        up   = glm::vec3( roll_mat * glm::vec4( up,   0.f ) );
    }

    // assemble local transform: columns are (right, up, forward, translation).
    // a sleeper modelled with X = sideways, Y = up, Z = along-track now ends up
    // correctly oriented along the path tangent regardless of curve direction.
    auto const localpos = glm::vec3( pos - Origin );
    glm::mat4 m { 1.f };
    m[ 0 ] = glm::vec4( side,    0.f );
    m[ 1 ] = glm::vec4( up,      0.f );
    m[ 2 ] = glm::vec4( tangent, 0.f );
    m[ 3 ] = glm::vec4( localpos, 1.f );

    if( Offset != glm::vec3( 0.f ) ) {
        m = glm::translate( m, Offset );
    }
    return m;
}
} // anonymous namespace

// Resolves the sleeper model + (optional) replacable skin via the global model/material
// managers, then walks every active sub-segment at the configured spacing and bakes a
// local-space transform matrix (relative to m_origin) for every instance. The renderer
// turns these into final camera-space modelview matrices at draw time.
//
// Per-instance orientation is built from an explicit tangent-based basis (right, up, forward)
// rather than RPY-decomposed angles, so curves and switches stay aligned with the path
// regardless of where they live in the parameter space.
void TTrack::settle_sleepers()
{
    if( false == m_sleeper_enabled || m_sleeper_model_name.empty() || ( Geometry1.empty() && Geometry2.empty() ) ) { return; }

    auto const lays { track_sleepers::lays( *this ) };
    if( lays == m_sleepers3d.active ) { return; }

    m_sleepers3d.active = lays;
    m_sleepers3d.dirty = true;
    if( false == lays && m_sleeper_local_transforms.empty() ) {
        build_sleeper_transforms();
    }
}

void TTrack::build_sleeper_transforms()
{
    m_sleeper_local_transforms.clear();
    m_sleeper_model = nullptr;
    m_sleeper_skin = 0;
    // made in the local axes at the origin of the track and turned back into the world, as the meshes of create_geometry()
    world_geometry::view_scope const view { m_origin };

    if( false == m_sleeper_enabled )   { return; }
    if( m_sleeper_model_name.empty() ) { return; }
    if( m_sleeper_frequency <= 0.01f ) { return; }

    auto const segments = sleeper_segments_for( *this );
    if( segments.empty() ) { return; }

    // resolve model
    m_sleeper_model = TModelsManager::GetModel( m_sleeper_model_name, false );
    if( m_sleeper_model == nullptr ) {
        ErrorLog( "Bad track: sleepermodel model \"" + m_sleeper_model_name + "\" failed to load for track \"" + m_name + "\"" );
        m_sleeper_enabled = false;
        return;
    }
    // resolve replacable skin (optional)
    if( false == m_sleeper_skin_name.empty() && m_sleeper_skin_name != "none" ) {
        auto skinpath { m_sleeper_skin_name };
        replace_slashes( skinpath );
        m_sleeper_skin = GfxRenderer->Fetch_Material( skinpath );
    }

    auto const spacing = static_cast<double>( m_sleeper_frequency );
    // small finite-difference epsilon used to extract the tangent from RaPositionGet.
    // RaPositionGet's reported angles are correct in principle but for curves they're
    // derived from the polynomial first derivative, which is sensitive to numerical noise
    // at the segment endpoints. Sampling positions directly is robust for both straight
    // segments and bezier curves, and it costs us two extra evaluations per sleeper.
    double const eps = std::min( 0.1, spacing * 0.25 );

    // user offset is (left/right, forward/back, up/down) in the local frame established by
    // the basis below (x=right, y=up, z=forward). swap y<->z to match the documented axes.
    glm::vec3 const local_offset { m_sleeper_offset.x, m_sleeper_offset.z, m_sleeper_offset.y };

    for( auto const *segment : segments ) {
        auto const length = segment->GetLength();
        if( length <= 0.0 ) { continue; }
        // start half a frequency in so the first sleeper doesn't sit on the joint.
        auto const start = std::min( spacing * 0.5, length * 0.5 );
        auto const expected = static_cast<std::size_t>( std::max( 0.0, ( length - start ) / spacing ) ) + 1u;
        m_sleeper_local_transforms.reserve( m_sleeper_local_transforms.size() + expected );

        for( std::size_t sleeperidx = 0;; ++sleeperidx ) {
            auto const s = start + static_cast<double>( sleeperidx ) * spacing;
            if( s >= length ) { break; }
            if( auto const transform = sleeper_transform( *segment, s, eps, m_origin, local_offset ) ) {
                m_sleeper_local_transforms.emplace_back( world_geometry::transform_to_world( *transform ) );
            }
        }
    }
}
