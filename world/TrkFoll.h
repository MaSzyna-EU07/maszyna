/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "utilities/Classes.h"
#include "world/Segment.h"
#include "world/switchfork.h"
#include "world/pathmove.h"

#include <vector>

// where an axle stands, as TTrackFollower::Place() puts it there: the track, the way of a switch or a crossing (Path()), the
// distance along the path, the direction it faces on it, and the events of the track it has yet to set off
struct AxlePlace {
    TTrack *track { nullptr };
    int path { 0 };
    double distance { 0.0 };
    double direction { 1.0 };
    int eventFlags { 0 };
    int eventallFlags { 0 };
};

// oś poruszająca się po torze
class TTrackFollower {

public:
// types
    // a stretch of a track a probe ran along with a move: from and to are distances from the start of the path of the track
    struct Passage {
        TTrack *track { nullptr };
        double from { 0.0 };
        double to { 0.0 };
    };
// constructors
    TTrackFollower() = default;
// destructor
    ~TTrackFollower();
// methods
    TTrack * SetCurrentTrack(TTrack *pTrack, int end);
    bool Move(double fDistance, bool bPrimary);
    // Move() by the Distance keeps the axle on the path it is on, over a track with no events, with no switch it ran onto from
    // the points to look at: it changes nothing but the axle then (its place on the path and in the world), whoever moves it
    bool StaysOnPath( double const Distance ) const;
    // Move() by the Distance of an axle that StaysOnPath() for it, the same thing done
    void MoveOnPath( double const Distance );
    // Move() by the Distance takes the axle off the path it is on, onto the next track, or there is a switch it ran onto from the
    // points for its vehicle to look at (TakeFacingEntry())
    bool LeavesPath( double const Distance ) const;
    // what of the axle and its track the move looks at (world/pathmove.h), the events of the track only with Events
    path_move::Axle PathState( bool const Events ) const;
    inline TTrack * GetTrack() const {
        return pCurrentTrack; };
    // przechyłka policzona przy ustalaniu pozycji
    inline double GetRoll() const {
        return vAngles.x; };
    //{return pCurrentSegment->GetRoll(fCurrentDistance)*fDirection;}; //zamiast liczyć można pobrać
    // zwrot na torze
    inline double GetDirection() const {
        return fDirection; };
    // ABu-030403
    inline double GetTranslation() const {
        return fCurrentDistance; };
    inline glm::dvec3 UnevenBend() const {
        return pCurrentSegment ? pCurrentSegment->uneven_bend( fCurrentDistance ) : glm::dvec3 { 0.0 }; };
    // TTrack::joint_phase of the point Offset ahead of the axle along the vehicle
    double RailPhase( double const Offset ) const;
    // TTrack::buckle_curvature at the axle, averaged over Base around it
    double BuckleCurvature( double const Base ) const;
    // on a switch: the way the axle ran onto, which it keeps whichever way the switch is thrown under it (-1 off a switch)
    inline int GetPath() const {
        return iPath; };
    // the way the axle ran over the switch the last time it did, none if it isn't remembered
    inline std::optional<int> PathOf( TTrack const *Switch ) const {
        return m_paths.path_of( Switch ); };
    // the switch the axle ran onto from its points since the last call, none: the vehicle looks whether the axle ahead
    // of it took the same way (switch_fork::forked())
    TTrack *TakeFacingEntry();
    // the level direction of the path the axle runs on, with its buckle and its uneven track, over Reach [m] behind and
    // ahead of it, the way the axle goes forwards; none without a path
    glm::dvec3 PathDirection( double const Reach = 1.0 ) const;
    bool Init(TTrack *pTrack, TDynamicObject *NewOwner, double fDir);
    // takes the axle off the tracks for good: it's on no track and remembers none. it doesn't count itself out of the sections of the
    // track it was on, CountOut() has done it as the vehicle went. for a vehicle gone from the simulation whose tracks are let go of
    // (world.regions); Init() puts it on a track again
    void Detach();
    // makes the follower a probe of the vehicle, which only goes along the tracks: it sets off no events, counts on no track,
    // throws no switch it trails and makes no track to derail on, where its tracks end it stops. with each move Passages, if
    // given, gets the stretches of the tracks it ran along (the antennas of the train protection, TDynamicObject). it's put on
    // the track by Place()
    void MakeProbe( TDynamicObject *Vehicle, std::vector<Passage> *Passages ) {
        Owner = Vehicle;
        probe = true;
        passages = Passages; }
    // for a simulation snapshot: which path of a switch (0, 1) or a crossing (its segment number) the axle runs on, 0 on other tracks,
    // and which of the events of its track it has yet to set off
    int Path() const;
    int EventFlags() const {
        return iEventFlag; }
    int EventallFlags() const {
        return iEventallFlag; }
    // puts the axle where a saved simulation had it: counted in on the track and out of the one it was on, with no event
    // set off and no switch thrown under it. on a switch it keeps to the way of the Path, as if it ran onto that one.
    // returns: false if there's no such place
    bool Place( TTrack *Track, int const Path, double const Distance, double const Direction, int const Eventflags, int const Eventallflags );
    bool Place( AxlePlace const &Where ) {
        return Place( Where.track, Where.path, Where.distance, Where.direction, Where.eventFlags, Where.eventallFlags ); }
    // the vehicle a new axle is of, for Place() to put it on its first track where Init() isn't used
    void Belong( TDynamicObject *Vehicle ) {
        Owner = Vehicle; }
    // where the axle stands now, for Place() to put it back
    AxlePlace Where() const {
        return { pCurrentTrack, Path(), fCurrentDistance, fDirection, iEventFlag, iEventallFlag }; }
    // takes the axle off its track, counted out of the sections of the track, unlike Detach(); Place() puts it on a track again
    void Lift();
    // for a simulation snapshot: the ways of the switches the axle ran over last, and to put them back (Place() leaves them)
    switch_fork::path_memory const &Paths() const {
        return m_paths; }
    void SetPaths( switch_fork::path_memory const &Paths ) {
        m_paths = Paths; }
    // counts the axle out of the isolated sections of its track, once: its vehicle is taken off the tracks where it is
    void CountOut();
	void Reset();
    void Render(float fNr);
// members
    double fOffsetH = 0.0; // Ra: odległość środka osi od osi toru (dla samochodów) - użyć do wężykowania
	glm::dvec3 pPosition; // współrzędne XYZ w układzie scenerii
	glm::vec3 vAngles; // x:przechyłka, y:pochylenie, z:kierunek w planie (w radianach)
  private:
// types
    // how the axle got onto a switch
    struct SwitchEntry {
        bool facing { false }; // onto a switch from its points
        int trailed { -1 }; // a probe onto a switch from its heel: the way it goes, which it doesn't throw
    };
// methods
    // the steps of SetCurrentTrack(): onto a Switch or a crossroads (Cross) by the End of the current path, the way thrown for the
    // axle where it needs it, and the way of the track it's on now
    SwitchEntry EnterSwitch( TTrack &Switch, int const End );
    void EnterCross( TTrack &Cross, int const End );
    void KeepWay( SwitchEntry const &Entry );
    // the steps of Move()
    bool CarriesDriver() const;
    int EventFilter( double const Distance, bool const Primary ) const;
    void QueuePassingEvents( int const Kind );
    void QueueTrackEvents( double const Distance, bool const Moving, bool const Primary );
    bool StayOnTrack( double const Distance, bool const Primary );
    bool ChangeTrack( double &Distance, int const End, bool const Primary );
    bool ComputatePosition(); // przeliczenie pozycji na torze
    // the code of the end of the next track joined to the End of the current one: on a switch thrown since the axle ran
    // onto it, of the end of the way the axle is on
    int JoinedEnd( int const End ) const;
    // the way to leave the current switch by, -1 as it is set (switch_fork::leaving_path())
    int LeavingPath() const;
    int CrossEntry( TTrack const &Cross, int const Wish, int const End ) const;
    int CrossingWay( TTrack const &Cross, glm::dvec3 const &Joint ) const;
// members
    TTrack *pCurrentTrack = nullptr; // na którym torze siê znajduje
	std::shared_ptr<TSegment> pCurrentSegment; // zwrotnice mog¹ mieæ dwa segmenty
	double fCurrentDistance = 0.0; // przesuniêcie wzglêdem Point1 w stronê Point2
    double fDirection = 1.0; // ustawienie wzglêdem toru: -1.0 albo 1.0, mno¿one przez dystans // jest przodem do Point2
    TDynamicObject *Owner = nullptr; // pojazd posiadający
    bool m_countedin = false; // whether the isolated sections of the current track count the axle, see CountOut()
    int iEventFlag = 0; // McZapkie-020602: informacja o tym czy wyzwalac zdarzenie: 0,1,2,3
    int iEventallFlag = 0;
    int iSegment = 0; // który segment toru jest używany (żeby nie przeskakiwało po przestawieniu zwrotnicy pod taborem)
    int iPath = -1; // the way of the switch the axle ran onto, -1 off a switch
    switch_fork::path_memory m_paths; // the ways of the switches it ran over last
    TTrack *m_facingentry = nullptr; // the switch it ran onto from the points, until the vehicle takes it
    bool probe = false; // see MakeProbe()
    std::vector<Passage> *passages = nullptr;
};
//---------------------------------------------------------------------------
