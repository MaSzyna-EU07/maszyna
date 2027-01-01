/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <algorithm>
#include <string>
#include <vector>
#include <deque>
#include <array>
#include <unordered_set>
#include <memory>

#include <glm/glm.hpp>
#include <glm/mat4x4.hpp>

#include "utilities/Classes.h"
#include "utilities/transparenthash.h"
#include "world/Segment.h"
#include "world/RailLayout.h"
#include "world/RailJoints.h"
#include "world/SwitchJoint.h"
#include "world/TrackSleepers.h"
#include "world/SunkenTrackBed.h"
#include "world/TrackBedJoint.h"
#include "world/TrackBlend.h"
#include "world/TrackBuckle.h"
#include "world/TrackUneven.h"
#include "world/trackpassages.h"
#include "world/drawnsnow.h"
#include "model/material.h"
#include "scene/scenenode.h"
#include "utilities/Names.h"
#include "world/roadturn.h"
#include "world/switchfork.h"
#include "world/switchspeed.h"

namespace scene {
class basic_cell;
}
namespace bufferstop {
struct installation;
}
namespace track_reading {
struct Attribute;
struct Statement;
}

enum TTrackType {
    tt_Unknown,
    tt_Normal,
    tt_Switch,
    tt_Table,
    tt_Cross,
    tt_Tributary
};
// McZapkie-100502

enum TEnvironmentType {
    e_unknown = -1,
    e_flat = 0,
    e_mountains,
    e_canyon,
    e_tunnel,
    e_bridge,
    e_bank
};
// Ra: opracować alternatywny system cieni/świateł z definiowaniem koloru oświetlenia w halach

class basic_event;
class TTrack;
class TGroundNode;
class TSubRect;
class TTraction;

// a chunk of the geometry of a track kept to be laid again in, for the rails changing with the state of a switch
struct pooled_chunk {
    int type { 0 };
    gfx::geometry_handle handle;
    bool used { false };
};
using chunk_pool = std::vector<pooled_chunk>;

class TSwitchExtension
{ // dodatkowe dane do toru, który jest zwrotnicą
  public:
    TSwitchExtension(TTrack *owner, int const what);
    ~TSwitchExtension();
    std::array<std::shared_ptr<TSegment>, 6> Segments; // dwa tory od punktu 1, pozosta³e dwa od 2? Ra 140101: 6 po³¹czeñ dla skrzy¿owañ
    std::array<TTrack *, 2> pNexts; // tory do³¹czone do punktów 2 i 4
    std::array<TTrack *, 2> pPrevs; // tory do³¹czone do punktów 1 i 3
    std::array<int, 2> iNextDirection; // to te¿ z [2]+[2] przerobiæ na [4]
    std::array<int, 2> iPrevDirection;
    int CurrentIndex = 0; // dla zwrotnicy
    float fOffset{ 0.f };
    float fDesiredOffset{ 0.f }; // aktualne i docelowe położenie napędu iglic
    float fOffsetSpeed = 0.1f; // prędkość liniowa ruchu iglic
    float fOffsetDelay = 0.05f; // opóźnienie ruchu drugiej iglicy względem pierwszej // dodatkowy ruch drugiej iglicy po zablokowaniu pierwszej na opornicy
    union
    {
        struct
        { // zmienne potrzebne tylko dla zwrotnicy
            float fOffset1;
            float fOffset2; // przesunięcia iglic - 0=na wprost
            bool RightSwitch; // czy zwrotnica w prawo
        };
        struct
        { // zmienne potrzebne tylko dla obrotnicy/przesuwnicy
          // TAnimContainer *pAnim; //animator modelu dla obrotnicy
            TAnimModel *pModel; // na razie model
        };
        struct
        { // zmienne dla skrzyżowania
            int iRoads; // ile dróg się spotyka?
        };
    };
    std::vector<glm::vec3> vPoints; // skrzyżowanie: tablica wierzchołków nawierzchni, generowana przez pobocze
    bool bPoints { false }; // skrzyżowanie: czy utworzone?
    bool bMovement = false; // czy w trakcie animacji
    scene::basic_cell *pOwner = nullptr; // GE#715: convert this to observer pattern
    TTrack *pNextAnim = nullptr; // następny tor do animowania
    basic_event *evPlus = nullptr;
    basic_event *evMinus = nullptr; // zdarzenia sygnalizacji rozprucia
    bool m_runthrough { false }; // run through by a vehicle: damaged for the rest of the run (world/switchfork.h)
    bool m_throwrefusaltold { false }; // the log told a throw of it was (or, monitor, would be) refused
    bool m_splittold { false }; // monitor: the log told a vehicle running onto it from its points would split on it
    float fVelocity = -1.0; // maksymalne ograniczenie prędkości (ustawianej eventem)
    float straightVelocity { -1.f }; // "velocitystraight": the limit of the main path over what fVelocity says of it, -1: none
    // the speed entries of the switch, world/switchspeed.h
    switch_speed::Entries Speeds() const {
        return { fVelocity, straightVelocity }; }
	glm::dvec3 vTrans; // docelowa translacja przesuwnicy
    material_handle m_material3 = 0; // texture of auto generated switch trackbed
    gfx::geometry_handle Geometry3; // geometry of auto generated switch trackbed
    // the ground its blades push aside (track_bed::PushedGround) of a sunk switch, by the blade, with the blending of the ballast it's
    // drawn with; and how the blades have gone, none before the first geometry
    struct pushed_ground {
        track_bed::PushedGround ground;
        gfx::geometry_handle geometry;
        int blade { 0 };
    };
    std::vector<pushed_ground> m_pushedground;
    // the ground lying over its blades, of a covered switch: drawn blended, as it crumbles where they push it
    struct blade_blanket {
        track_bed::Blanket ground;
        gfx::geometry_handle geometry;
        int blade { 0 };
    };
    std::vector<blade_blanket> m_blankets;
    std::shared_ptr<track_blend::blending const> m_pushedblend;
    std::array<std::optional<track_bed::Sweep>, 2> m_sweeps;
    bool m_frogs { false }; // the key frogs: the blades are shaped with frogs no in eu07.ini too; the frog and check rails need no key
    bool m_movablenose { false }; // the nose of the frog moves over to the rail of the track set, closing its flangeway; no check rails
    double m_bladeheel { 0.0 }; // where the moving blades end along the paths, as the template of the switch gives it; 0: as long as the flangeway needs
    double m_bladethrow { 0.0 }; // how far the tips of the blades move over; 0: the usual throw
    double m_nosethrow { -1.0 }; // how far over to the second path the movable nose was laid, -1: no geometry yet
    chunk_pool m_nosechunks; // the geometry of the switch, laid again in the same chunks as the nose moves over

	std::array<gfx::geometrybank_handle, 6> map_geometry; // geometry for map visualisation
};

class TIsolated
{ // obiekt zbierający zajętości z kilku odcinków
public:
    // constructors
    TIsolated(const std::string &n, TIsolated *i);
    // methods
    static void DeleteAll();
    static TIsolated * Find(const std::string &n); // znalezienie obiektu albo utworzenie nowego
    void AssignEvents();
    void Modify(int i, TDynamicObject *o); // dodanie lub odjęcie osi
    // the axles counted in, for a simulation snapshot: read, and set without a word to the events or the cell
    int axles() const {
        return iAxles; }
    void axles( int const Count ) {
        iAxles = Count; }
    inline
    bool
        Busy() const {
            return iAxles > 0; };
    inline
    static TIsolated *
        Root() {
            return pRoot; };
    inline
    TIsolated *
        Next() {
            return pNext; };
    inline
    void
        parent( TIsolated *Parent ) {
            pParent = Parent; }
    inline
    TIsolated *
        parent() const {
            return pParent; }
    // members
    std::string asName; // nazwa obiektu, baza do nazw eventów
    basic_event *evBusy { nullptr }; // zdarzenie wyzwalane po zajęciu grupy
    basic_event *evFree { nullptr }; // zdarzenie wyzwalane po całkowitym zwolnieniu zajętości grupy
	basic_event *evInc { nullptr }; // wyzwalane po wjeździe na grupę
	basic_event *evDec { nullptr }; // wyzwalane po zjazdu z grupy
    TMemCell *pMemCell { nullptr }; // automatyczna komórka pamięci, która współpracuje z odcinkiem izolowanym
private:
    // members
    int iAxles { 0 }; // ilość osi na odcinkach obsługiwanych przez obiekt
    TIsolated *pNext { nullptr }; // odcinki izolowane są trzymane w postaci listy jednikierunkowej
    TIsolated *pParent { nullptr }; // optional parent piece, receiving data from its children
    static TIsolated *pRoot; // początek listy
};

// trajektoria ruchu - opakowanie
class TTrack : public scene::basic_node
{
    friend opengl46_renderer;
    // NOTE: temporary arrangement
    friend itemproperties_panel;
    friend class editor_track;

public:
    std::vector<TIsolated*> Isolated; // obwód izolowany obsługujący zajęcia/zwolnienia grupy torów
	std::shared_ptr<TSwitchExtension> SwitchExtension; // dodatkowe dane do toru, który jest zwrotnicą
    std::shared_ptr<TSegment> Segment;
    TTrack * trNext = nullptr; // odcinek od strony punktu 2 - to powinno być w segmencie
    TTrack * trPrev = nullptr; // odcinek od strony punktu 1

    // McZapkie-070402: dodalem zmienne opisujace rozmiary tekstur
    int iTrapezoid = 0; // 0-standard, 1-przechyłka, 2-trapez, 3-oba
    std::array<double, 2> fRadiusTable = { 0.0, 0.0 }; // dwa promienie, drugi dla zwrotnicy
    float fVerticalRadius { 0.f }; // y-axis track radius (currently not supported)
    float fTexLength = 4.0f; // długość powtarzania tekstury w metrach
    float fTexRatio1 = 1.0f; // proporcja boków tekstury nawierzchni (żeby zaoszczędzić na rozmiarach tekstur...)
    float fTexRatio2 = 1.0f; // proporcja boków tekstury chodnika (żeby zaoszczędzić na rozmiarach tekstur...)
    float fTexHeight1 = 0.6f; // wysokość brzegu względem trajektorii
    float fTexHeightOffset = 0.f; // potential adjustment to account for the path roll
    float fTexWidth = 0.9f; // szerokość boku
    float fTexSlope = 0.9f;

    glm::dvec3 m_origin;
    material_handle m_material1 = 0; // tekstura szyn albo nawierzchni
    material_handle m_material2 = 0; // tekstura automatycznej podsypki albo pobocza
    // the names the scenery or the editor gave materials 1 and 2 and the trackbed of a switch, for the export to write them back as
    // they were: the name of a loaded material has no traits in it, and one which couldn't be loaded has no name. empty for none, and
    // for a trackbed taken from the track beside
    std::array<std::string, 3> materialNames;
    std::pair<std::string, int> m_profile1 {}; // profile of geometry chunks textured with texture 1
    // sets the rail profile by its name, as railprofile does; empty: none, the default shape
    void rail_profile( std::string const &Name );
    using geometryhandle_sequence = std::vector<gfx::geometry_handle>;
    geometryhandle_sequence Geometry1; // geometry chunks textured with texture 1
    geometryhandle_sequence Geometry2; // geometry chunks textured with texture 2
    material_handle m_materialcut1 = 0; // matte variant of texture 1, for the cut faces of rails
    material_handle m_materialcut2 = 0; // matte variant of texture 2, for the cut faces of rails of the other switch path
    geometryhandle_sequence GeometryJoints; // of the rail joints near the camera (has_joint_geometry())
    geometryhandle_sequence GeometryCut1; // cut faces of rails textured with texture 1, the blade tip first for a switch
    geometryhandle_sequence GeometryCut2; // cut faces of rails textured with texture 2, the blade tip first
    struct tread_geometry {
        material_handle material { 0 };
        material_handle matte { 0 };
        geometryhandle_sequence geometry;
        geometryhandle_sequence cuts;
    };
    std::vector<tread_geometry> GeometryTreads;
    // the rails of each texture left uncut, drawn far from the camera in place of the ones cut at the crossings, which take several times
    // the vertices; with the chunks of Geometry1 and Geometry2 cut nowhere among them. empty where none of the rails is cut
    std::array<geometryhandle_sequence, 2> GeometryFar;
    // what's drawn with texture 1, or 2
    geometryhandle_sequence &DrawnGeometry( bool const Second, bool const Far );

    std::vector<segment_data> m_paths; // source data for owned paths
    bool m_editorremoved { false };
    bool m_tributary { false }; // loaded as a tributary: a river of its first path, the second one kept to be written back
    std::vector<TTrack *> m_crossings; // tracks whose rails cross the rails of this one, found when its geometry was made
    std::array<std::array<track_rails::rail_plan, 2>, 2> m_railplans; // the cuts of its rails, by path and right side, as its geometry was made
    std::array<std::array<std::vector<glm::dvec2>, 2>, 2> m_railguards; // the guard rails inside its rails at the crossings at wide angles, from and to along the path, as its geometry was made
    scene::basic_node *m_road { nullptr }; // road or road junction which generated this path. such path is one-way, and isn't saved nor edited on its own
    std::array<float, 3> m_routeweights { 0.f, 0.f, 0.f }; // odds of each route through a crossroads being picked by a driver, by the number of the route. all zero: even odds
    int m_busroute { 0 }; // of a fork of a lane beside a bay for the buses: the number of the route into the bay, which only the buses take; its path is the one of that number too, counted from 1, see road_node::create_fork(). 0: not such a fork
	int iterate_stamp = 0;

    // sleepermodel optional parameter -------------------------------------------------
    // Repeats a model along the path at fixed intervals (typically rail sleepers).
    // Defined in scenery file as:
    //   sleepermodel <frequency> <model> <skin> <offsetX> <offsetY> <offsetZ> <ballastZ>
    // The renderer draws the model instances via GPU instancing and skips them entirely
    // once the camera-to-track distance exceeds Global.SleeperDistance.
    bool m_sleeper_enabled { false };
    float m_sleeper_frequency { 0.6f }; // spacing along the path, in meters
    std::string m_sleeper_model_name; // path to the e3d sleeper model (as written in the .scn)
    std::string m_sleeper_skin_name;  // replacable skin path, or "none" for default
    glm::vec3 m_sleeper_offset { 0.f, 0.f, 0.f }; // local offset from track centerline (x: left/right, y: forward/back, z: up/down)
    float m_sleeper_ballast_z { 0.f }; // vertical offset applied to the trackbed (ballast) profile
    // sunken optional parameter: how deep a plain track or a switch has sunk into the ground (world/SunkenTrackBed.h)
    track_bed::Sunken m_sunken;
    bool is_sunken() const;
    void sunken( track_bed::Sunken const &Values );
    // whether there's any such track
    static bool any_sunken() {
        return m_anysunken; }
    float sunken_room() const; // m from the top of its bed, not sunk, to the top of the rails
    track_bed::Sinking sinking( int const Path ) const;
    // the levels of the ground at an end of it (0 p1, 1 p2, 2 p4 of a switch), as a track going the way of this one sees them
    track_bed::Levels sunken_levels( int const End ) const;
    // the ground over its rails, in pieces along the track which go as wheels go over them
    struct ground_cover {
        gfx::geometry_handle geometry;
        double from { 0.0 };
        double to { 0.0 };
    };
    std::vector<ground_cover> GeometryCovers;
    // the bed of a sunk track in stretches, for the fine geometry only near the camera: Geometry2, or Geometry3 of a switch, and
    // GeometryFringes are coarse then, as is GeometryCover, all of the ground over the rails of a plain track
    struct bed_piece {
        glm::dvec3 middle { 0.0 };
        double radius { 0.0 };
        double from { 0.0 }; // along the track
        double to { 0.0 };
        struct level {
            gfx::geometry_handle bed;
            gfx::geometry_handle fringe;
            gfx::geometry_handle cover; // of the finest one none, GeometryCovers being drawn with it
        };
        std::array<level, track_bed::bedLevels> levels;
    };
    std::vector<bed_piece> GeometryBed;
    gfx::geometry_handle GeometryCover;
    // the edges of its bed breaking up into the ground, drawn blended with the material of the bed (bed_material())
    std::vector<gfx::geometry_handle> GeometryFringes;
    material_handle bed_material() const {
        return eType == tt_Switch ?
            ( m_blendmaterial3 != null_handle ? m_blendmaterial3 : SwitchExtension->m_material3 ) :
            ( m_blendmaterial2 != null_handle ? m_blendmaterial2 : m_material2 ); }
    bool cover_drawn( ground_cover const &Cover ) const {
        return m_uncovered.Stretches().empty() || m_uncovered.BroughtAt( 0.5 * ( Cover.from + Cover.to ) ) <= 0.0; }
    // whether no wheels took any of it off between the distances
    bool covers_whole( double const From, double const To ) const {
        return std::ranges::none_of( m_uncovered.Stretches(), [ From, To ]( auto const &Stretch ) { return Stretch.from < To && Stretch.to > From; } ); }
    // whether the ground may lie over its rails somewhere, and whether there's any such track
    bool coverable() const;
    float blade_reach() const; // m from the start of a switch to where its blades no longer move
    static bool any_coverable() {
        return m_anycoverable; }
    // wheels went over the track from First to Last: the ground lying over its rails there is gone
    void uncover( double const First, double const Last );
    // where they did
    DrawnSnow const &uncovered() const {
        return m_uncovered; }
    void uncovered( DrawnSnow const &Stretches ) {
        m_uncovered = Stretches; }
    // the same of the ground the blades of a switch pushed aside
    DrawnSnow const &swept_ground() const {
        return m_sweptground; }
    void swept_ground( DrawnSnow const &Stretches );
    // timbermodel optional parameter: the model of the timbers laid under the track where it's part of a switch or a crossing,
    // in place of the one set with sleepers3d in eu07.ini. Defined in scenery file as:
    //   timbermodel <model> <skin>
    std::string m_timber_model_name;
    std::string m_timber_skin_name; // replacable skin, empty for the textures of the model
    // how far from its ends p1, p2 (and p4 of a switch) the rails and the ballast blend into those of the tracks joined there
    // (blendrails, blendballast), by the kind (track_blend::kind)
    std::array<std::array<float, 3>, 2> m_blend { {
        { track_blend::default_length, track_blend::default_length, track_blend::default_length },
        { track_blend::default_length, track_blend::default_length, track_blend::default_length } } };
    // the materials the blending is drawn with, null where nothing's blended: the rails of a plain track, its ballast, the trackbed of a switch
    material_handle m_blendmaterial1 { null_handle };
    material_handle m_blendmaterial2 { null_handle };
    material_handle m_blendmaterial3 { null_handle };
    TModel3d *m_sleeper_model { nullptr }; // resolved on init; nullptr means no model / failed to load
    material_handle m_sleeper_skin { 0 }; // resolved replacable skin handle, 0 = use model defaults
    // precomputed local-space transforms (relative to m_origin) for every sleeper instance along the path.
    // Each matrix is translate(world_pos - m_origin) * rotate(direction, roll) * translate(local_offset).
    // The renderer composes this with (view * translate(m_origin - camera_pos)) per draw.
    std::vector<glm::mat4> m_sleeper_local_transforms;
    // sleepers and switch timbers made of the model set with sleepers3d in eu07.ini, laid where the simulator makes the ballast
    track_sleepers::laid m_sleepers3d;

    using dynamics_sequence = std::deque<TDynamicObject *>;
    using event_sequence = std::vector<std::pair<std::string, basic_event *> >;

    dynamics_sequence Dynamics;
    event_sequence m_events0all;
    event_sequence m_events1all;
    event_sequence m_events2all;
    event_sequence m_events0;
    event_sequence m_events1;
    event_sequence m_events2;
    bool m_events { false }; // Ra: flaga informująca o obecności eventów
    std::pair<std::string, TMemCell *> m_friction { "", nullptr };

    int iNextDirection = 0; // 0:Point1, 1:Point2, 3:do odchylonego na zwrotnicy
    int iPrevDirection = 0; // domyślnie wirtualne odcinki dołączamy stroną od Point1
    TTrackType eType = tt_Normal; // domyślnie zwykły
    int iCategoryFlag = 1; // 0x100 - usuwanie pojazów // 1-tor, 2-droga, 4-rzeka, 8-samolot?
    float fTrackWidth = 1.435f; // szerokość w punkcie 1 // rozstaw toru, szerokość nawierzchni
    float fTrackWidth2 = 0.0f; // szerokość w punkcie 2 (głównie drogi i rzeki)
    float fFriction = 0.15f; // współczynnik tarcia
    float fSoundDistance = -1.0f;
    int iQualityFlag = 20;
    int iDamageFlag = 0;
    TEnvironmentType eEnvironment = e_flat; // dźwięk i oświetlenie
    int iAction = 0; // czy modyfikowany eventami (specjalna obsługa przy skanowaniu)
    float fOverhead = -1.0; // można normalnie pobierać prąd (0 dla jazdy bezprądowej po danym odcinku, >0-z opuszczonym i ograniczeniem prędkości)
    track_uneven::attribute m_uneven; // plain tracks and switches
    track_buckle::declared m_buckledeclared; // the buckle entered in the scenery; plain rail tracks
    track_buckle::cwr m_cwr; // the welded rail, for the buckling by the temperature
    // the values of the attributes bufferstop1 and bufferstop2 as the scenery gives them (physics/bufferstop.h), kept to be
    // written back; empty for none
    std::array<std::string, 2> m_bufferstopattributes;
private:
    double fVelocity = -1.0; // ograniczenie prędkości // prędkość dla AI (powyżej rośnie prawdopowobieństwo wykolejenia)
public:
    // McZapkie-100502:
    double fRadius = 0.0; // promień, dla zwrotnicy kopiowany z tabeli
    bool ScannedFlag = false; // McZapkie: do zaznaczania kolorem torów skanowanych przez AI
    std::array<TGroundNode *, 2> nFouling = { nullptr, nullptr }; // współrzędne ukresu albo oporu kozła

    explicit TTrack( scene::node_data const &Nodedata );
    TTrack( TTrack const & ) = delete;
    TTrack &operator=( TTrack const & ) = delete;
    virtual ~TTrack();

    void Init();
    static bool sort_by_material( TTrack const *Left, TTrack const *Right );
    TTrack * NullCreate(int dir);
    inline bool IsEmpty() const {
        return Dynamics.empty(); };
    void ConnectPrevPrev(TTrack *pNewPrev, int typ);
    void ConnectPrevNext(TTrack *pNewPrev, int typ);
    void ConnectNextPrev(TTrack *pNewNext, int typ);
    void ConnectNextNext(TTrack *pNewNext, int typ);
    material_handle copy_adjacent_trackbed_material( TTrack const *Exclude = nullptr );
    inline double Length() const {
        return Segment->GetLength(); };
    // how far below the top of the rails their feet are, by the rail profile of the track
    float rail_height() const;
	inline std::shared_ptr<TSegment> CurrentSegment() const {
        return Segment; };
    inline TTrack *CurrentNext() const {
        return trNext; };
    inline TTrack *CurrentPrev() const {
        return trPrev; };
    TTrack *Connected(int s, double &d, int const Path = -1) const; // Path: of a switch, the one to leave by whichever way it is set
    int nose_set() const; // the path the movable nose of the frog lies for, following the blades
    double nose_throw() const; // how far the movable nose of the frog went over to the second path, following the blades
    material_handle rail_material( int const Path ) const;
    glm::vec2 tread_band() const;
    bool SetConnections(int i);
    // joins the free ends of the switch to the free ends of other switches in the same points, which the plain tracks joined to switches
    // leave out: a switch right after another one, at the end of either path of it, two facing at their starts or meeting at their ends
    std::vector<TTrack const *> join_switches(); // the switches the free ends were joined to, one for each joint
    // tracks joined otherwise than by the Connect...() above, as a region of the logic loaded late joins them: what was worked out along
    // the joined tracks is worked out again
    static void JointsChanged();
    // puts a turntable as a saved game has it, wherever its model is now: lying there, locked and joined to the tracks at its ends, or let go of
    void restore_turntable( bool const Locked, float const Angle, glm::dvec3 const &Shift );
    bool Switch(int i, float const t = -1.f, float const d = -1.f);
    bool SwitchForced(int i, TDynamicObject *o);
    // a switch run through by a vehicle (world/switchfork.h), damaged
    bool run_through() const;
    // a throw of the switch to the State by an event: physics.derailment new with physics.derailment.runthrough yes
    // refuses it at a switch run through, monitor with it tells it would. true when it's refused, the log told once
    // for the switch
    bool throw_refused( int State ) const;
    int CrossSegment(int from, int into);
    inline int GetSwitchState() const {
        return SwitchExtension ? SwitchExtension->CurrentIndex : -1; };
    // returns number of different routes possible to take from given point
    inline
    int
        RouteCount() const {
        return SwitchExtension != nullptr ? SwitchExtension->iRoads - 1 : 1; }
    // picks one of the routes through a crossroads for a driver heading for it. the routes are numbered from 1
    int RouteDraw() const;
    void Load(cParser *parser, glm::dvec3 const &pOrigin);
    // the track made of the words of its statement as read (track_reading::Read()), from the text or from its record alike
    void Load(track_reading::Statement const &statement, glm::dvec3 const &pOrigin);
    void init_segments( bool const Initial );
    // whether a path is drawn as a straight, told by its first control vector alone
    static bool straightened( glm::dvec3 const &P1, glm::dvec3 const &Cp1, glm::dvec3 const &P2 );
    track_rails::switch_frog frog() const;
    track_rails::switch_blade const &blade( int const Path ) const;
    double blades_throw() const; // how far the tips of the blades move over between the two paths
    std::vector<track_rails::rail_crossing> rail_crossings( bool const Joined = true ) const;
    track_rails::rail_size rail_dimensions() const;
    // the check rails beside the rails of each path, kept clear of the blades and the rails of other paths running inside them
    track_rails::check_rail_set check_rails( std::vector<track_rails::rail_crossing> const &Crossings ) const;
    // Carve: the parts of the rails at crossings carved out of what lies around them, false: only their design
    track_rails::rail_layout plan_rails( bool const Crossings, bool const Carve = true );
    void update_location();
    bool AssignEvents();
    bool AssignForcedEvents(basic_event *NewEventPlus, basic_event *NewEventMinus) const;
    void QueueEvents( event_sequence const &Events, TDynamicObject const *Owner ) const;
    void QueueEvents( event_sequence const &Events, TDynamicObject const *Owner, double const Delaylimit ) const;
    // an axle over the track can set off an event of it: the track is marked with events (m_events), or one of its sequences
    // has an event bound
    bool has_events() const;
    bool CheckDynamicObject(TDynamicObject const *Dynamic) const;
    bool AddDynamicObject(TDynamicObject *Dynamic);
    bool RemoveDynamicObject(TDynamicObject const *Dynamic);

    // set origin point
    void
        origin( glm::dvec3 Origin ) {
            m_origin = Origin; }
    // retrieves list of the track's end points
    std::vector<glm::dvec3>
        endpoints() const;

	gfx::geometrybank_handle extra_map_geometry; // handle for map highlighting

	TTrack *Next(TTrack const *visitor);
	double ActiveLength() const;

	void create_geometry( gfx::geometrybank_handle const &Bank ); // wypełnianie VBO
	void rebuild_geometry( gfx::geometrybank_handle const &Bank );
    // whether the sleepers of the model of the track are laid with the timbers of a switch beside it, told anew after a track about it
    // changed; only for a track with its geometry made, the others tell it as it's made
    void settle_sleepers();
	void create_map_geometry(std::vector<gfx::basic_vertex> &Bank, const gfx::geometrybank_handle Extra);
	void get_map_active_paths(map_colored_paths &handles) const;
    void get_map_paths_for_state(map_colored_paths &handles, int state) const;
	void get_map_future_paths(map_colored_paths &handles);
	glm::vec3 get_nearest_point(const glm::dvec3 &point) const;
    void RenderDynSounds() const; // odtwarzanie dźwięków pojazdów jest niezależne od ich wyświetlania

    void RaOwnerSet( scene::basic_cell *o ) const {
        if( SwitchExtension ) { SwitchExtension->pOwner = o; } };
    bool InMovement() const; // czy w trakcie animacji?
    void RaAssign( TAnimModel *am, basic_event *done, basic_event *joined ) const;
    void RaAnimListAdd(TTrack *t) const;
    TTrack * RaAnimate();

    void RadioStop() const;
    void AxleCounter(int i, TDynamicObject *o) const {
        for (TIsolated *iso : Isolated)
            iso->Modify(i, o); }; // dodanie lub odjęcie osi
    std::string RemoteIsolatedName() const;
    void AddIsolated(TIsolated *iso) {
        Isolated.push_back(iso);
    }
    double WidthTotal() const;
	int TestPoint(const glm::dvec3 *Point);
    void MovedUp1(float const dh);
    void VelocitySet(float v);
    double VelocityGet() const;
    // the tightest radius of the curve of the track in the plan [m], as physics.trackcheck takes it; 0 for a straight one
    double TightestRadius() const;
    // the way through crossroads by the segment of the number CrossSegment() gave, its sign the direction; none for a segment they don't have
    road_turn::Way CrossingWay( int Route ) const;
    // the speed limit as the track keeps it, which VelocityGet() doesn't give for a damaged track, and setting it
    // past what VelocitySet() makes of it on a switch: for a simulation snapshot, which puts back what it read
    double velocity_limit() const {
        return fVelocity; }
    void velocity_limit( double const Velocity ) {
        fVelocity = Velocity; }
    float Friction() const;
    // the snow lying on the track at Distance from its start, m over the ground (environment/snowcover.h): what the weather
    // brought since a vehicle last went over that place, no more than lies around it. 0 with physics.snow off
    // Slack: m around the stretch a passage cleared which counts as cleared too (the axles of the physics step over it)
    double snow_at( double const Distance, double const Slack = 1.0 ) const;
    // a vehicle goes over the place at Distance: it pushes the snow lying there away
    void snow_cleared( double const Distance );
    // the same snow as it is drawn: gone where the wheels went, which stand before and behind the axles of the physics (the pivots of
    // the bogies), until more comes
    double snow_drawn( double const Distance ) const;
    // wheels went over the track from First to Last
    void snow_driven( double const First, double const Last );
    DrawnSnow const &drawn_snow() const {
        return m_snowdrawn; }
    void drawn_snow( DrawnSnow const &Snow ) {
        m_snowdrawn = Snow; }
    // whether wheels cleared something of the snow drawn on the track since snow_drives() was Drives
    bool snow_driven_since( std::uint32_t const Drives ) const {
        return m_snowdrive > Drives; }
    // goes up each time wheels cleared something of the snow drawn on any of the tracks
    static std::uint32_t snow_drives() {
        return m_snowdrives; }
    // the wheels of a vehicle go over the place at Distance: they take off a part of what lies on the heads of the rails
    // (physics/weatherphysics.h)
    void wheels_passed( double const Distance );
    // seconds since wheels last went over the place at Distance, negative when none did since the start
    double since_wheels( double const Distance ) const;
    // what the passages left on the track, for a simulation snapshot
    track_snow const &snow_passages() const {
        return m_snow; }
    void snow_passages( track_snow const &Snow ) {
        m_snow = Snow;
        m_snowdrawn.Restore( Snow ); }
    track_wheels const &wheel_passages() const {
        return m_wheels; }
    void wheel_passages( track_wheels const &Wheels ) {
        m_wheels = Wheels; }
    // a switch has two paths, any other track the one
    int path_count() const;
    TSegment *path_segment( int const Path ) const;
    TTrack *path_neighbour( int const Path, int const End ) const;
    // the unevenness the track declares, on a path of a switch
    track_uneven::amounts uneven_declared( int const Path = 0 ) const;
    bool is_uneven() const;
    // the unevenness along what the vehicles take now: the path set on a switch, with what the switches joined and the tracks by them allow
    track_uneven::amounts uneven_underway();
    // the unevenness at a distance along a path, meeting the tracks joined at its ends
    track_uneven::amounts uneven_at( double const Distance, int const Path = 0 );
    // how much of the displacement a point of the profile at the depth takes
    double uneven_bed_share( double const Depth ) const;
    // the buckle the track has now (see TrackBuckle.h): none with physics.trackbuckling off
    track_buckle::shape const &buckle() const {
        return m_buckle; }
    bool is_buckled() const {
        return track_buckle::active( m_buckle ); }
    // the buffer stop at the end of the track (0 at its point 1, 1 at its point 2), nullptr for none (physics.bufferstops,
    // see path_table::InitBufferStops())
    std::shared_ptr<bufferstop::installation> const &bufferstop( int const End ) const {
        return m_bufferstops[ End & 1 ]; }
    void bufferstop( int const End, std::shared_ptr<bufferstop::installation> Stop ) {
        m_bufferstops[ End & 1 ] = std::move( Stop ); }
    // buckles the track during the game as the values say, or with none straightens it, and makes its geometry again. Cause goes to the log
    bool buckle_now( track_buckle::declared const &Values, std::string const &Cause );
    // whether the track was buckled or straightened during the game, and has another buckle now than the scenery gives it
    bool buckle_changed() const;
    // gives the track a buckle it had in a saved game, or none, and makes its geometry again if it had another one. With
    // physics.trackbuckling off it stays straight. returns: false if the track can't have it
    bool restore_buckle( track_buckle::shape const &Shape );
    // the buckling of the tracks by the temperature of the rails, physics.trackbuckling auto; once a minute
    static void update_buckling( double const Deltatime );
    // forgets the tracks found for the buckling by the heat, so that the next update looks for them in the scenery loaded then; at the
    // start of loading a scenery
    static void reset_buckling();
    // the radius of the path in the plan at the distance, 0 straight, and the side away from its centre: -1 left, 1 right, 0 straight
    double plan_radius( double const Distance, int &Outward ) const;
    // the curvature the buckle adds at the distance, averaged over Base around it, 1/m: positive bending with the curve, on a straight
    // track to the right of the path
    double buckle_curvature( double const Distance, double const Base ) const;
    // closes the gaps and steps of cant between the ends of joined paths
    void share_joints();
    double joint_depth() const; // mm
    double joint_dip( double const Distance ); // m
    // distance from the rail joint behind; negative: the track has no joints that dip
    double rail_phase( double const Distance );
    // the same for a track whose joints are drawn too (gfx.railjoints), dipping or not
    double joint_phase( double const Distance );
    // whether the track is a jointed one with its joints drawn: a plain rail track whose sound distance is a length of rails
    bool has_rail_joints() const;
    // the volume of the clatter over the joints by their gap of the moment, as a factor; 1 on a track without joints drawn
    double joint_clatter() const;
    // whether the track is a switch with joints of its own (SwitchJoint)
    bool has_switch_joints() const;
    // the nearest of them along the Path of the switch, or at the ends of the switches the track is joined to, for the place at the distance along the track
    SwitchJoint joint_of_switch( double const Distance, int const Path = 0 ) const;
    // whether the meshes of the joints near the camera, in texture 1, were kept for the track in the last update
    bool has_joint_geometry() const;
    // makes the meshes of the rail joints near the camera, by the temperature of the rails now: a part of them at a time, the
    // nearest first
    static void update_rail_joints( glm::dvec3 const &Camera );
    // whether the rail joints are elsewhere than the geometry of the track has them
    bool rail_joints_moved();
    // a reading of the tracks on a thread of its own (the shape of the track under the vehicles taken ahead, see
    // TDynamicObject::TakeTrackShapeAhead()): while one is on in the thread, a lazy value of the tracks found unsettled (the paths
    // of a switch group, the run of the rail joints) is left as it is, read as it is and told by unsettled(), so that the reading
    // writes nothing and the value is settled where the serial update settles it. one at a time in a thread
    class read_only_scope {
    public:
        read_only_scope();
        ~read_only_scope();
        read_only_scope( read_only_scope const & ) = delete;
        read_only_scope &operator=( read_only_scope const & ) = delete;
        // a lazy value was found unsettled since the scope began
        bool unsettled() const;
    };
    // what changed the tracks since the start, for what is read of them ahead: the joins and the geometry (s_layoutstamp), and
    // the switches run through by the axles (SwitchForced()). the events, which throw the switches and the turntables otherwise,
    // are counted by basic_event::runs()
    static int layout_stamp() {
        return s_layoutstamp; }
    static std::uint64_t change_stamp() {
        return s_changestamp; }
    // the uneven tracks whose values go by the switches among the given: all the switches joined to those, and the tracks they meet
    static std::vector<TTrack *> switch_followers( std::vector<TTrack *> const &Tracks );
    bool DoubleSlip() const;
    // the switch or double slip the track is part of, for the clatter of the wheels: one of its tracks standing for all of them;
    // nullptr for a plain track on its own. Its rail joints are where it meets other tracks, none within a double slip
    TTrack const *ClatterGroup();
    // where along the path the wheels run over a gap in the rails: the frog of a switch, the frogs and crossings of a double slip
    std::vector<double> const &ClatterGaps( int const path );
    static void fetch_default_profiles();
	std::string tooltip() const override;

private:
// types
    using profiles_array = std::vector<gfx::vertex_array>;
    using profiles_map = std::unordered_map<std::string, int, transparent_string_hash, std::equal_to<>>;
    track_snow m_snow;
    DrawnSnow m_uncovered; // the stretches of the ground over its rails the wheels took off
    DrawnSnow m_sweptground; // of a switch: along its blades, once they went over, for the snapshot
    static bool m_anycoverable;
    static bool m_anysunken;
    DrawnSnow m_snowdrawn;
    std::uint32_t m_snowdrive { 0 }; // snow_drives() as wheels last cleared something of it
    inline static std::uint32_t m_snowdrives { 0 };
    track_wheels m_wheels;
// methods
    // radius() subclass details, calculates node's bounding radius
    float radius_() const override;
    // export() subclass details, sends basic content of the class in legacy (text) format to provided stream
    void export_as_text_( std::ostream &Output ) const override;
    // the parts of Load(): the kind of the track, its materials and its attributes by what they're of
    void loadKind( track_reading::Statement const &statement );
    void loadMaterials( track_reading::Statement const &statement );
    void loadStraightVelocity( track_reading::Attribute const &attribute );
    bool loadRunningAttribute( track_reading::Attribute const &attribute );
    bool loadSwitchAttribute( track_reading::Attribute const &attribute );
    bool loadRailAttribute( track_reading::Attribute const &attribute );
    bool loadMakeupAttribute( track_reading::Attribute const &attribute, glm::dvec3 const &origin );
    void loadBlend( track_reading::Attribute const &attribute );
    void loadSleeperModel( track_reading::Attribute const &attribute );
    void loadPieces( track_reading::Attribute const &attribute, glm::dvec3 const &origin );
    // init_segments() for a plain track or a turntable, and for a switch or a crossroads
    void initPlainSegment();
    void initSwitchSegments( bool const initial );
    // the keyword the track is written with, by its type and for a plain one by what runs on it
    char const *type_keyword() const;
    // Switch() for a switch, for a turntable: State 0 locks it and joins the tracks it stands at, 1 releases it to turn
    void throw_switch( int const Path, float const Speed, float const Delay );
    void set_turntable( int const State );
    // lays the track of a turntable turned by Angle in degrees and shifted by Shift, with the vehicles on it
    void lay_turntable( float const Angle, glm::dvec3 const &Shift );
    // RaAnimate() for a switch and for a turntable, returns: whether the animation goes on
    bool animate_switch();
    bool animate_turntable();
    // lays the blades of the switch again, where they moved over to
    void relay_blades() const;
    // locates specified profile in the profile database, potentially loading it from a file
    static std::pair<std::string, int> fetch_track_rail_profile( std::string const &Profile );
    // loads content of specified file and converts it into a vertex array: the profile of the name: its text, or where that isn't there its file of the binary form (world/RailProfileFile.h)
    static gfx::vertex_array deserialize_profile( std::string const &Profile );
    // provides direct access to vertex data of specified profile
    static gfx::vertex_array const & track_rail_profile( int const Profile );
    // returns texture length for specified material
    float texture_length( material_handle const Material ) const;
    // creates profile for a part of current path
    void create_switch_trackbed( gfx::vertex_array &Output, track_bed::Sunk &Laid, std::vector<track_bed::BedPiece> &Pieces );
    void create_track_rail_profile( gfx::vertex_array &Right, gfx::vertex_array &Left, gfx::vertex_array const *Shape = nullptr ) const;
    void create_track_blade_profile( gfx::vertex_array &Right, gfx::vertex_array &Left ) const;
    void profile_rolls( float &Roll1, float &Roll2 ) const;
    // Level: without the cant of the path
    void create_track_bed_profile( gfx::vertex_array &Output, TTrack const *Previous, TTrack const *Next, bool const Level = false );
    // the trackbed material of a switch without its own, taken from the plain tracks joined to it
    void settle_switch_trackbed_material();
    // the ballast where the track ends (0: p1, 1: p2, 2: p4 of a switch), without the cant
    track_bed::Section ballast_section( int const End );
    // how the ballast is led at the end into that of the track joined there, over no more than Limit
    track_bed::Ramp ballast_ramp( int const End, double const Limit );
    // rail joints run on across joined tracks, however the line is cut into them, so the clatter keeps its rhythm
    struct rail_run {
        double origin { 0.0 }; // position along the run of Point1
        double way { 1.0 }; // direction of the path along the run
        int stamp { -1 };
    };
    void settle_rail_run();
    // the place on the run of the rails, settled first
    double run_phase( double const Distance );
    // whether the rails run on into the track joined
    bool same_rail_run( TTrack const &Other ) const;
    // cuts the strip of a rail at its joints and keeps where they are, for a rail whose strip starts at the distance From
    // cuts the strip of a rigid rail of the path of a switch: one starting where the blade of the path ends there, From, and both rails of
    // the path at every sound distance past it
    void cut_switch_joints( gfx::vertex_array &Strip, std::size_t const Ring, double const Texturelength, double const From, int const Path, int const Side );
    void cut_rail_joints( gfx::vertex_array &Strip, std::size_t const Ring, double const Texturelength, double const From, int const Side );
    // a joint of a rail as it's drawn
    struct laid_joint {
        rail_joints::site site;
        bool mirrored { false }; // of the left rail
        glm::dvec3 place { 0.0 }; // in the world
        std::size_t slot { 0 }; // its mesh among those shared by the joints, from 1; 0: none
        double gap { 0.0 }; // the mesh was made with
    };
    struct joint_updater;
    // the ends of the rails and the fishplates
    gfx::vertex_array joint_mesh( laid_joint const &Joint, double const Gap ) const;
    std::vector<glm::vec2> rail_outline( std::size_t const Points ) const;
    std::vector<laid_joint> m_joints;
    unsigned int m_jointstamp { 0 }; // the update the meshes of the joints were last kept by
    rail_run m_railrun;
    rail_run m_drawnrun; // as the geometry has it; stamp -1: it has no joints that dip
    // the value along each path of a switch: the lowest of that path in the switches joined, 0 next to a track with none.
    // And at the ends of the paths, by what meets there: the other path at the common end, the path of a switch joined
    struct switch_stray {
        std::array<track_uneven::amounts, 2> paths;
        std::array<std::array<track_uneven::amounts, 2>, 2> ends;
        int stamp { -1 };
    };
    switch_stray m_switchstray;
    // ClatterGroup and ClatterGaps, worked out once per layout
    struct ClatterLayout {
        TTrack const *group { nullptr };
        std::array<std::vector<double>, 2> gaps;
        int stamp { -1 };
    };
    ClatterLayout clatter;
    void settleClatter();
    track_buckle::shape m_buckle;
    std::array<std::shared_ptr<bufferstop::installation>, 2> m_bufferstops;
    // the buckling by the temperature: the passes of the trains over the track, and the pass which will buckle it as its head leaves
    std::uint32_t m_buckle_passes { 0 };
    bool m_buckle_armed { false };
    // gives the track the buckle and makes its geometry again. Cause goes to the log
    void lay_buckle( track_buckle::shape const &Shape, std::string const &Cause );
    // the buckle of the values on this track, its place and side drawn with the seed where not given
    track_buckle::shape resolve_buckle( track_buckle::declared const &Values, std::uint32_t const Seed ) const;
    // the draws for this track: by its name, by where it is for one with none
    std::uint64_t buckle_key() const;
    // whether the temperature can buckle the track, and the rise of the rails above its neutral temperature it does it at
    bool buckles_by_heat() const;
    track_buckle::limits buckle_limits() const;
    // a train coming onto the track and its head leaving it, for the buckling under a train
    void buckle_pass_enter( TDynamicObject const &Dynamic );
    void buckle_pass_leave();
    void buckle_under_train();
    switch_stray const &switch_uneven();
    void settle_switch_stray();
    void settle_switch_ends();
    // the lowest value of the paths ending at the point
    track_uneven::amounts switch_paths_at( glm::dvec3 const &Point ) const;
    // what a plain track comes to at its end, where it meets the other one
    track_uneven::amounts uneven_met( TTrack *Other, glm::dvec3 const &Point ) const;
    // the value of a switch where a track joined to it meets it
    track_uneven::amounts switch_uneven_at( glm::dvec3 const &Point );
    static int s_layoutstamp; // bumped when tracks are joined or changed, invalidates the two above. Once per change: a run is walked again after each
    static std::uint64_t s_changestamp; // bumped when an axle runs through a switch (SwitchForced()), see change_stamp()
    // in a read_only_scope: the lazy value isn't settled, the scope is told. false out of one
    static bool left_unsettled();
    void create_road_profile( gfx::vertex_array &Output, bool const Forcetransition = false ) const;
    void create_road_side_profile( gfx::vertex_array &Right, gfx::vertex_array &Left, gfx::vertex_array const &Road, bool const Forcetransition = false ) const;
    /// <summary>
    /// resolves the sleeper model/skin via the model and material managers, and fills
    /// m_sleeper_local_transforms by walking the active segment(s) at m_sleeper_frequency.
    /// Safe to call multiple times; clears any previously cached transforms first.
    /// </summary>
    void build_sleeper_transforms();
    struct rail_drawing {
        gfx::geometrybank_handle bank;
        track_rails::rail_size size;
        float halfwidth { 0.f };
        std::array<gfx::vertex_array, 2> checkshapes;
        std::array<gfx::vertex_array, 2> plates;
        std::array<gfx::vertex_array, 2> fillers;
        float platetexture { 0.f };
    };
    rail_drawing make_rail_drawing( gfx::geometrybank_handle const &Bank ) const;
    // a rail along a path from a distance on, in parts where other rails cross it, and the check rails beside it. false: no crossing, the rail is laid whole as before
    bool lay_rail( track_rails::rail_layout const &Layout, rail_drawing const &Drawing, gfx::vertex_array const &Profile, track_rails::rail_course const &Course, geometryhandle_sequence &Geometry, geometryhandle_sequence &Cuts );
    class rail_layer;
    class rail_planner;
    int blade_side( int const Path ) const;
    material_handle shared_tread( int const Path, TTrack const &Other, int const Otherpath ) const;
    void loft_blade( int const Path, gfx::vertex_array const &Rail, gfx::vertex_array const &Blade, float const Texturelength, gfx::vertex_array &Vertices ) const;
    // the meshes of create_geometry(), by what runs on the track and by their parts
    struct GeometryJob;
    struct RailJob;
    void createTrackGeometry( GeometryJob const &job );
    void keepRailLayout( track_rails::rail_layout const &layout );
    void createBallastGeometry( GeometryJob const &job );
    bool scatters_ballast() const;
    float blade_opening_most() const;
    float blade_opening( int const Path ) const; // m the tip of the blade of the path stands off its stock rail
    void push_ground(); // by the blades as they stand now
    void relay_ground( int const Blade ); // the ground about the blade of the path, as it has swept it
    std::function<std::optional<float>( glm::vec3 const & )> ground_beside() const; // for the sides of its bed
    void lay_fringe( track_bed::Sunk &Laid, gfx::geometrybank_handle const &Bank );
    void layPieces( std::vector<track_bed::BedPiece> &Pieces, gfx::geometrybank_handle const &Bank );
    void createPlainRails( RailJob const &rails );
    void keepRail( int const path, bool const cut, gfx::geometry_handle const &chunk );
    void dropUselessFar();
    void createPlainRail( RailJob const &rails, int const side, float const texturelength, gfx::vertex_array &vertices );
    void createSwitchRails( RailJob const &rails );
    void createFixedRail( RailJob const &rails, int const path, gfx::vertex_array const &profile, int const side, float const texturelength );
    void createWholeRail( RailJob const &rails, int const path, gfx::vertex_array const &profile, int const side, float const texturelength );
    void createJointRail( GeometryJob const &job, int const path, gfx::vertex_array const &rail, float const texturelength, gfx::vertex_array &vertices );
    void loftStrip( GeometryJob const &job, gfx::vertex_array const &profile, float const texturelength, geometryhandle_sequence &geometry ) const;
    void createRoadGeometry( GeometryJob const &job );
    void createCrossroadsGeometry( GeometryJob const &job );
    // points: where the edge of the surface goes on being written to, null where it's known
    void createCrossroadsVerges( GeometryJob const &job, gfx::vertex_array const &road, glm::vec3 *&points );
    void loftCrossroadsVerge( GeometryJob const &job, int const index, gfx::vertex_array const &profile, float const texturelength, glm::vec3 *&points );
    void createCrossroadsSurface( GeometryJob const &job, glm::dvec3 const &oxz, double const sina0, double const cosa0, int const pointcount );
    void createRiverGeometry( GeometryJob const &job );
// members
    static profiles_array m_profiles; // shared database of path element profiles
    static profiles_map m_profilesmap;
};



// collection of virtual tracks and roads present in the scene
class path_table : public basic_table<TTrack> {

public:
    ~path_table();
    // legacy method, initializes tracks after deserialization from scenario file
    void
        InitTracks();
    // initializes the tracks added from the index on, for a region of the logic loaded during the simulation
    void
        InitTracks( std::size_t First );
    // world.regions: takes the tracks of a region of the logic let go of out of the table, the reverse of InitTracks( First ): the
    // tracks left lose their joins to them, as they were before the region loaded, and InitTracks( First ) joins them again when it
    // loads anew. the tracks are the caller's to delete. returns: them
    std::vector<TTrack *>
        release( std::unordered_set<TTrack const *> const &Released );
    // no turntable turns with the model any more, which is about to be destroyed (one deleted in the editor)
    void
        forget( TAnimModel const *Model ) const;
    // world.regions: binds the isolated section with its events and its memory cell again, once the region of the logic which held
    // them loaded anew
    static
    void
        BindIsolated( TIsolated *Isolated ) {
            init_isolated( Isolated ); }
    // physics.trackcheck: logs the geometry of the rail tracks the checks of world/TrackCheck.h find suspicious
    void
        CheckTracks() const;
    // physics.bufferstops: makes the buffer stops at the free ends of the rail tracks, of the attributes bufferstop1 and
    // bufferstop2 of the tracks, and with auto of the models of the stops placed at the ends (world/bufferstops.cpp)
    void
        InitBufferStops();
    // how many there are: none, the vehicles don't look for them
    std::size_t
        buffer_stops() const {
            return m_bufferstopcount; }
    // legacy method, sends list of occupied paths over network
    void
        TrackBusyList() const;
    // legacy method, sends list of occupied path sections over network
    void
        IsolatedBusyList() const;
    // legacy method, sends state of specified path section over network
    void
        IsolatedBusy( std::string const &Name ) const;

private:
    // joins the track to the tracks around it and binds it to what it refers to by name
    // Added: the tracks of a region of the logic loaded late, the others were loaded before and are in use; none at the load of the
    // whole scenery
    void
        init_track( TTrack *track, std::unordered_set<TTrack const *> const *Added = nullptr ) const;
    // binds the isolated section with its events and its memory cell, made when the scenery has none of its name
    static
    void
        init_isolated( TIsolated *isolated );
    std::size_t m_bufferstopcount { 0 };
};

//---------------------------------------------------------------------------
