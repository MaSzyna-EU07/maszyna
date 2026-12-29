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

// the vehicles near a vehicle on its track, found for the couplings and the collisions

#include "stdafx.h"
#include "vehicle/DynObj.h"
#include "physics/vehicle.h"
#include "vehicle/lightsprogrammer.h"
#include "simulation/simulation.h"
#include "world/Track.h"
#include "simulation/blackboxrecorder.h"
#include "rendering/lightarray.h"
#include "vehicle/Camera.h"
#include "vehicle/Train.h"
#include "vehicle/odometer.h"
#include "vehicle/pulleemode.h"
#include "vehicle/vehicleowner.h"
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
#include "utilities/globalsimulation.h"
#include "utilities/Timer.h"
#include "utilities/workerpool.h"
#include "utilities/Logs.h"
#include "utilities/glmHelpers.h"
#include "Console/Console.h"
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
#include "vehicle/dynamic/internal.h"
#include "vehicle/flankcontact.h"
#include "world/crossways.h"

namespace {

// the track a scan goes on to past the end of the given one, none past a free end; the direction of the scan turns over
// where the next track is joined the other way round
TTrack *
nextTrackScanned( TTrack *track, double &scanDir ) {

    if (scanDir > 0) // do przodu
    {
        if (track->iNextDirection) // NOSONAR
        {
            track = track->CurrentNext();
            scanDir = -scanDir;
        }
        else
            track = track->CurrentNext();
    }
    else // do tyłu
    {
        if (track->iPrevDirection) // NOSONAR
            track = track->CurrentPrev();
        else
        {
            track = track->CurrentPrev();
            scanDir = -scanDir;
        }
    }
    return track;
}

// pozycja szukającego na torze
double
searchOrigin( TDynamicObject const &vehicle, TTrack const *track, int const direction, double const trackLength ) {

    if( vehicle.MyTrack == track ) {
        // gdy szukanie na tym samym torze
        return vehicle.RaTranslationGet(); // położenie wózka względem Point1 toru
    }
    // gdy szukanie na innym torze
    if( direction > 0 ) {
        // szukanie w kierunku Point2 (od zera) - jesteśmy w Point1
        return 0;
    }
    // szukanie w kierunku Point1 (do zera) - jesteśmy w Point2
    return trackLength;
}

// physics.derailment new: one of the two off the track beside the other one, they don't meet
bool
offTrackBeside( TDynamicObject const &vehicle, TDynamicObject const &other ) {

    return ( vehicle.physics->OffTrack.active() || other.physics->OffTrack.active() ) && false == vehicle.in_line_with( other );
}

// odległogłość tamtego od szukającego along the track, in the direction of the search
double
distanceAhead( TDynamicObject const &other, int const direction, double const myposition ) {

    if( direction > 0 ) {
        // jeśli szukanie w kierunku Point2
        return other.RaTranslationGet() - myposition; // odległogłość tamtego od szukającego
    }
    return myposition - other.RaTranslationGet(); //???-przesunięcie wózka względem Point1 toru
}

// the number of the coupler of the found vehicle on the side of the searching one
int
couplerFacing( TDynamicObject const &other, int const direction ) {

    if( direction > 0 ) {
        return other.RaDirectionGet() > 0 ? 1 : 0; // to, bo (ScanDir>=0)
    }
    return other.RaDirectionGet() > 0 ? 0 : 1; // odwrotnie, bo (ScanDir<0)
}

// the other vehicle as the search meets it
struct Met
{
    double distance; // [m] ahead along the track, below 0 behind
    int coupler; // the number of its coupler on the side of the searching one
};

// Way: on a crossroads, the code of the way the search goes by, Length its length. the other vehicle may be on another way of it,
// which may run against this one and starts elsewhere: it's placed on this one by the end the two have in common
Met
meet( TDynamicObject const &other, TTrack const &track, int const direction, double const myposition, int const way, double const length ) {

    if( track.eType == tt_Cross && way != 0 ) {
        auto const &axle { other.iAxleFirst ? other.Axle1 : other.Axle0 };
        if( auto const otherway { axle.GetTrack() == &track ? axle.Path() : 0 }; otherway != 0 ) {
            auto const place {
                cross_ways::PlaceOn(
                    track.SwitchExtension->iRoads, way, length,
                    otherway, other.RaTranslationGet(), vehicle_dynamic::WayLength( track, otherway ) ) };
            if( place.has_value() ) {
                return {
                    place->along - ( direction > 0 ? myposition : length - myposition ),
                    other.RaDirectionGet() * place->sense > 0 ? 1 : 0 };
            }
        }
    }
    return { distanceAhead( other, direction, myposition ), couplerFacing( other, direction ) };
}

// trajektoria innego typu niż tor kolejowy
// dla torów nie ma sensu tego sprawdzać, rzadko co jedzie po jednej szynie i się mija
// Ra: mijanie samochodów wcale nie jest proste
// Przesuniecie wzgledne pojazdow. Wyznaczane, zeby sprawdzic,
// czy pojazdy faktycznie sie zderzaja (moga byc przesuniete
// w/m siebie tak, ze nie zachodza na siebie i wtedy sie mijaja).
bool
passOnRoad( physics::Vehicle const &vehicle, physics::Vehicle const &other, bool const sameDirection ) {

    double relativeoffset; // wzajemna odległość poprzeczna
    if( sameDirection ) {
        // facing the same direction
        relativeoffset = std::abs( vehicle.OffsetTrackH() - other.OffsetTrackH() );
    }
    else {
        relativeoffset = std::abs( vehicle.OffsetTrackH() + other.OffsetTrackH() );
    }
    // odległość większa od połowy sumy szerokości - kolizji nie będzie
    return relativeoffset + relativeoffset > vehicle.Dim.W + other.Dim.W;
}

} // namespace

// ABu 29.01.05 koniec przeklejenia *************************************

TDynamicObject * TDynamicObject::ABuFindNearestObject(glm::vec3 pos, TTrack const *Track, TDynamicObject const *MyPointer, int &CouplNr)
{
	// zwraca wskaznik do obiektu znajdujacego sie na torze (Track), którego sprzęg jest najblizszy punktowi
    // służy np. do łączenia i rozpinania sprzęgów
    // WE: Track      - tor, na ktorym odbywa sie poszukiwanie
    //    MyPointer  - wskaznik do obiektu szukajacego
    // WY: CouplNr    - który sprzęg znalezionego obiektu jest bliższy kamerze

    // Uwaga! Jesli CouplNr==-2 to szukamy njblizszego obiektu, a nie sprzegu!!!
    // the vehicles of the other trains are left out then
    auto const incharge = []( TDynamicObject const &Vehicle ) {
        return Vehicle.ctOwner != nullptr ? Vehicle.ctOwner : Vehicle.Mechanik; };
    for( auto dynamic : Track->Dynamics ) {

        if( CouplNr == -2 ) {
            // wektor [kamera-obiekt] - poszukiwanie obiektu
			// length2 is better than length for comparing because it does not require sqrt function
			if (glm::length2(glm::dvec3(pos) - dynamic->vPosition) < sq(10.0)
			 && false == vehicle_owner::IsOtherTrain(incharge(*dynamic), incharge(*MyPointer)))
			{
                // 10 metrów
                return dynamic;
            }
        }
        else {
            // jeśli (CouplNr) inne niz -2, szukamy sprzęgu
			// length2 is better than length for comparing because it does not require sqrt function
			if (glm::length2(glm::dvec3(pos) - dynamic->vCoulpler[0]) < sq(5.0)) {
                // 5 metrów
                CouplNr = 0;
                return dynamic;
            }
			// length2 is better than length for comparing because it does not require sqrt function
			if (glm::length2(glm::dvec3(pos) - dynamic->vCoulpler[1]) < sq(5.0)) {
                // 5 metrów
                CouplNr = 1;
                return dynamic;
            }
        }
    }
    // empty track or nothing found
    return nullptr;
}

TDynamicObject * TDynamicObject::ABuScanNearestObject(glm::vec3 pos, TTrack *Track, double ScanDir, double ScanDist, int &CouplNr)
{ // skanowanie toru w poszukiwaniu obiektu najblizszego punktowi
    if (ABuGetDirection() < 0)
        ScanDir = -ScanDir;
    TDynamicObject *FoundedObj;
    FoundedObj =
	    ABuFindNearestObject(pos, Track, this, CouplNr); // zwraca numer sprzęgu znalezionego pojazdu
    if (FoundedObj == nullptr && Track != nullptr)
    {
        double ActDist; // Przeskanowana odleglosc.
        double CurrDist = 0; // Aktualna dlugosc toru.
        if (ScanDir >= 0)
            ActDist =
                Track->Length() - RaTranslationGet(); //???-przesunięcie wózka względem Point1 toru
        else
            ActDist = RaTranslationGet(); // przesunięcie wózka względem Point1 toru
        while (ActDist < ScanDist)
        {
            ActDist += CurrDist;
            Track = nextTrackScanned( Track, ScanDir );
            if (Track == nullptr) // Jesli nie ma, to wychodzimy.
                break;
            // jesli jest kolejny odcinek toru
            CurrDist = Track->Length();
            FoundedObj = ABuFindNearestObject(pos, Track, this, CouplNr);
            if (FoundedObj != nullptr)
                ActDist = ScanDist;
        }
    } // Koniec szukania najblizszego toru z jakims obiektem.
    return FoundedObj;
}

// ABu 06.05.04 poczatek wyliczania obrotow wozkow **********************

void TDynamicObject::ABuBogies()
{ // Obracanie wozkow na zakretach. Na razie
    // uwzględnia tylko zakręty,
    // bez zadnych gorek i innych przeszkod.
    if( smBogie[ 0 ] != nullptr && smBogie[ 1 ] != nullptr && physics->OffTrack.active() ) {
        // off the track the bogies stay straight under the body, they don't follow the track any more
        bogieRot[ 0 ] = glm::vec3 { 0.f };
        bogieRot[ 1 ] = glm::vec3 { 0.f };
        smBogie[ 0 ]->SetRotateXYZ( bogieRot[ 0 ] );
        smBogie[ 1 ]->SetRotateXYZ( bogieRot[ 1 ] );
        return;
    }
    if (smBogie[0] != nullptr && smBogie[1] != nullptr)
    {
        bogieRot[0].z = Axle0.vAngles.z;
		bogieRot[0] = glm::degrees(modelRot - bogieRot[0]); // mnożenie wektora przez stałą
        smBogie[0]->SetRotateXYZ(bogieRot[0]);
        bogieRot[1].z = Axle1.vAngles.z;
		bogieRot[1] = glm::degrees(modelRot - bogieRot[1]);
        smBogie[1]->SetRotateXYZ(bogieRot[1]);
    }
};
// ABu 06.05.04 koniec wyliczania obrotow wozkow ************************

// ABu 16.03.03 sledzenie toru przed obiektem: **************************
void TDynamicObject::ABuCheckMyTrack()
{ // Funkcja przypisujaca obiekt
    // prawidlowej tablicy Dynamics,
    // bo gdzies jest jakis blad i wszystkie obiekty z danego
    // pociagu na poczatku stawiane sa na jednym torze i wpisywane
    // do jednej tablicy. Wykonuje sie tylko raz - po to 'ABuChecked'
    TTrack *OldTrack = MyTrack;
    if( TTrack *NewTrack = Axle0.GetTrack(); NewTrack != OldTrack ) {
        if( OldTrack ) {
            OldTrack->RemoveDynamicObject( this );
        }
        NewTrack->AddDynamicObject(this);
    }
    iAxleFirst = 0; // pojazd powiązany z przednią osią - Axle0
}

// Ra: w poniższej funkcji jest problem ze sprzęgami
TDynamicObject *
TDynamicObject::ABuFindObject( int &Foundcoupler, double &Distance, TTrack const *Track, int const Direction, int const Mycoupler, bool const InLine, int const Path ) const
{ // Zwraca wskaźnik najbliższego obiektu znajdującego się
    // na torze w określonym kierunku, ale tylko wtedy, kiedy
    // obiekty mogą się zderzyć, tzn. nie mijają się.
    // WE:
    //    Track     - tor, na ktorym odbywa sie poszukiwanie,
    //    Direction - kierunek szukania na torze (+1:w stronę Point2, -1:w stronę Point1)
    //    Mycoupler - nr sprzegu obiektu szukajacego;
    // WY:
    //    wskaznik do znalezionego obiektu.
    //    Foundcoupler - nr sprzegu znalezionego obiektu
    //    Distance - distance to found object

    auto const length { vehicle_dynamic::WayLength( *Track, Path ) };
    if( true == Track->Dynamics.empty() ) {
        // sens szukania na tym torze jest tylko, gdy są na nim pojazdy
        Distance += length; // doliczenie długości odcinka do przeskanowanej odległości
        return nullptr; // nie ma pojazdów na torze, to jest NULL
    }

    double distance = length; // najmniejsza znaleziona odleglość (zaczynamy od długości toru)
    TDynamicObject *foundobject = nullptr;
    double const myposition { searchOrigin( *this, Track, Direction, distance ) }; // pozycja szukającego na torze

    // physics.collisions new: on a switch the vehicles on its other way beside this one are left to the flank contacts
    auto const byway { InLine && Path >= 0 && Track->eType == tt_Switch && Global.collisions == GlobalSimulation::collision_model::physical && Global.collisions_flank };
    for( auto dynamic : Track->Dynamics ) {

        if( dynamic == this ) { continue; } // szukający się nie liczy
        // physics.derailment new: one of the two off the track beside the other one, they don't meet
        if( InLine && offTrackBeside( *this, *dynamic ) ) {
            continue;
        }
        if( byway && passes_by( *dynamic, Path, dynamic->path_on( Track ) ) ) {
            continue;
        }
        auto const [ objectposition, coupler ] { meet( *dynamic, *Track, Direction, myposition, Path, length ) }; // odległość od kolejnych pojazdów na danym odcinku
        if( false == ( objectposition > 0
                    && objectposition < distance ) ) {
            // tylko gdy jest po właściwej stronie i bliżej niż jakiś wcześniejszy
            continue;
        }
        if( ( Track->iCategoryFlag & 254 )
         && passOnRoad( *physics, *dynamic->physics, coupler != Mycoupler ) ) {
            // jeśli zahaczenie jest niewielkie, a jest miejsce na poboczu, to zjechać na pobocze
            continue;
        }
        foundobject = dynamic; // potencjalna kolizja
        Foundcoupler = coupler; // the coupler of the vehicle found, not of one passed by on the road
        distance = objectposition; // odleglość pomiędzy aktywnymi osiami pojazdów
    }

    Distance += distance; // doliczenie odległości przeszkody albo długości odcinka do przeskanowanej odległości
    return foundobject;
}

bool
TDynamicObject::TakesBay( TTrack const &Fork ) const {

    if( LeadingAxle().GetTrack() == &Fork ) {
        return std::abs( LeadingAxle().GetCrossWay() ) == Fork.m_busroute;
    }
    auto const *driver { Mechanik != nullptr ? Mechanik : ctOwner };
    return driver != nullptr && std::abs( driver->CrossRoute( &Fork ) ) == Fork.m_busroute;
}

double
TDynamicObject::FrontOverhang() const {

    return 0.5 * ( physics->Dim.L + ( iAxleFirst ? fAxleDist : -fAxleDist ) );
}

namespace {

// the way of a fork the axle on it takes: the place of its segment
std::size_t way_of( TTrackFollower const &Axle ) {

    return static_cast<std::size_t>( std::max( 1, std::abs( Axle.GetCrossWay() ) ) - 1 );
}

// the part of a way of a fork a search goes over: where it starts on the way, and how far it is from there to the end [m]
struct fork_search {
    double origin;
    double range;
};

// for a way of Length searched in the Direction, from Along on it, or all of it if the vehicle isn't on the fork
fork_search search_of_way( double const Length, int const Direction, std::optional<double> const &Along ) {

    if( Along.has_value() ) {
        return { *Along, Direction > 0 ? Length - *Along : *Along };
    }
    return { Direction > 0 ? 0.0 : Length, Length };
}

} // namespace

TDynamicObject::ForkPlace
TDynamicObject::PlaceOnFork( TTrackFollower const &Axle, TTrack const &Fork ) {

    auto const &segment { *Fork.SwitchExtension->Segments[ way_of( Axle ) ] };
    auto const length { segment.GetLength() };
    auto const &start { Fork.m_paths.front().points[ segment_data::point::start ] };
    auto const against { glm::distance( segment.FastGetPoint_0(), start ) > glm::distance( segment.FastGetPoint_1(), start ) };
    return {
        against ? length - Axle.GetTranslation() : Axle.GetTranslation(),
        length,
        against ? -Axle.GetDirection() : Axle.GetDirection() };
}

bool
TDynamicObject::ClearOfForkWay( TTrack const &Fork, std::size_t const Way, int const Coupler, double const Width ) const {

    constexpr double margin { 0.2 }; // m between the sides of the two
    auto const &segment { *Fork.SwitchExtension->Segments[ Way ] };
    auto const end { GetPosition() + glm::dvec3{ VectorFront() } * ( Coupler == 0 ? 0.5 : -0.5 ) * physics->Dim.L };
    auto const nearest { segment.FastGetPoint( segment.find_nearest_point( end ) ) };
    return glm::distance( glm::dvec2{ end.x, end.z }, glm::dvec2{ nearest.x, nearest.z } ) > 0.5 * ( Width + physics->Dim.W ) + margin;
}

TDynamicObject *
TDynamicObject::FindOnFork( int &Foundcoupler, double &Distance, TTrack const &Fork, bool const Intobay, int const Direction, int const Mycoupler, bool const InLine ) const {

    auto const &extension { *Fork.SwitchExtension };
    auto const wayindex { static_cast<std::size_t>( Intobay ? Fork.m_busroute - 1 : 0 ) };
    auto const along { LeadingAxle().GetTrack() == &Fork ? std::optional { PlaceOnFork( LeadingAxle(), Fork ).along } : std::nullopt };
    auto const search { search_of_way( extension.Segments[ wayindex ]->GetLength(), Direction, along ) };
    auto const origin { search.origin };
    auto nearest { search.range };
    TDynamicObject *found { nullptr };
    auto const consider = [ this, &Fork, &Foundcoupler, &nearest, &found, origin, wayindex, Direction, Mycoupler, InLine ]( TDynamicObject *Other, TTrackFollower const &Axle ) {
        // physics.derailment new: one of the two off the track beside the other one, they don't meet
        if( Other == this || ( InLine && offTrackBeside( *this, *Other ) ) ) {
            return;
        }
        auto const place { PlaceOnFork( Axle, Fork ) };
        auto const distance { ( place.along - origin ) * Direction };
        auto const coupler { NumberOf( place.direction * Direction > 0.0 ? VehicleEnd::rear : VehicleEnd::front ) };
        if( distance <= 0.0 || distance >= nearest || passOnRoad( *physics, *Other->physics, coupler != Mycoupler ) ) {
            return;
        }
        // one on the other way is passed by where the two are far enough apart
        if( way_of( Axle ) != wayindex && Other->ClearOfForkWay( Fork, wayindex, coupler, physics->Dim.W ) ) {
            return;
        }
        found = Other;
        Foundcoupler = coupler;
        nearest = distance;
    };
    for( auto *other : Fork.Dynamics ) {
        consider( other, other->LeadingAxle() );
    }
    if( Direction > 0 ) {
        // the ones which took the other way, but have their rear on the fork still
        auto const *otherway { Intobay ? extension.pNexts[ 0 ] : extension.pPrevs[ 1 ] };
        for( auto *other : otherway->Dynamics ) {
            if( other->TrailingAxle().GetTrack() == &Fork ) {
                consider( other, other->TrailingAxle() );
            }
        }
    }
    Distance += nearest;
    return found;
}

int
TDynamicObject::path_on( TTrack const *Switch ) const {

    auto path { -1 };
    for( auto const *axle : { &Axle0, &Axle1 } ) {
        if( axle->GetTrack() != Switch || axle->GetPath() < 0 ) { continue; }
        if( path >= 0 && path != axle->GetPath() ) {
            // forked: on both ways
            return -1;
        }
        path = axle->GetPath();
    }
    return path;
}

bool
TDynamicObject::passes_by( TDynamicObject const &Other, int const Path, int const OtherPath ) const {

    auto const placed = []( TDynamicObject const &Vehicle ) {
        return flank::Placed { Vehicle.vPosition, Vehicle.VectorFront(), Vehicle.physics->Dim.L, Vehicle.physics->Dim.W > 0.5 ? Vehicle.physics->Dim.W : 3.0 }; };
    return flank::PassesBy( Path, OtherPath, placed( *this ), placed( Other ) );
}
