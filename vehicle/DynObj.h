/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <functional>
#include <optional>

#include "utilities/Classes.h"
#include "utilities/transparenthash.h"
#include "interfaces/IMaterial.h"
#include "model/materialdata.h"
#include "model/partposes.h"
#include "physics/vehicletypes.h"
#include "physics/derailment.h"
#include "physics/consistbraking.h"
#include "physics/components/hosetrains.h"
#include "vehicle/derailmotion.h"
#include "vehicle/dynamic/trackmoves.h"
#include "world/TrkFoll.h"
#include "world/SwitchJoint.h"
#include "vehicle/Button.h"
#include "vehicle/AirCoupler.h"
#include "interfaces/ITexture.h"
#include "audio/sound.h"
#include "world/Spring.h"
#include "vehicle/mirrors.h"
#include "vehicle/doorwings.h"
#include "vehicle/pantographclip.h"
#include "vehicle/snowahead.h"
#include "vehicle/consistwalk.h"
#include "scripting/scriptscreenrules.h"

#include <array>
#include <limits>
#include <map>
#include <vector>
#include <memory>
#include <optional>

// the snow the vehicles throw up hanging in the air over the tracks (vehicle/snowwake.h)
namespace snow_wake { class Haze; }

class script_screen; // scripting/scriptscreens.h
namespace simulation::snapshot {
class record; // simulation/simulationsnapshot.h
}
namespace driver_figure { struct cab_place; } // vehicle/driverfigure.h
namespace etcstrackside { struct RouteRequest; } // vehicle/etcstrackside.h
enum class script_language; // scripting/scriptscreens.h

//---------------------------------------------------------------------------
//---------------------------------------------------------------------------
//---------------------------------------------------------------------------
int const ANIM_WHEELS = 0; // koła
int const ANIM_DOORS = 1; // drzwi
int const ANIM_LEVERS = 2; // elementy obracane (wycieraczki, koła skrętne, przestawiacze, klocki ham.)
int const ANIM_BUFFERS = 3; // elementy przesuwane (zderzaki)
int const ANIM_BOOGIES = 4; // wózki (są skręcane w dwóch osiach)
int const ANIM_PANTS = 5; // pantografy
int const ANIM_STEAMS = 6; // napęd parowozu
int const ANIM_DOORSTEPS = 7;
int const ANIM_MIRRORS = 8;
int const ANIM_WIPERS = 9;
int const ANIM_TYPES = 10; // Ra: ilość typów animacji

class TAnim;
using TUpdate = std::function<void(TAnim *)>; // __closure is Borland-specific extension

// McZapkie-250202
int const MaxAxles = 16; // ABu 280105: zmienione z 8 na 16
// const MaxAnimatedAxles=16; //i to tez.
// const MaxAnimatedDoors=16;  //NBMX  wrzesien 2003
/*
Ra: Utworzyć klasę wyposażenia opcjonalnego, z której będą dziedziczyć klasy drzwi,
pantografów, napędu parowozu i innych ruchomych części pojazdów. Klasy powinny być
pseudo-wirtualne, bo wirtualne mogą obniżać wydajnosść.
Przy wczytywaniu MMD utworzyć tabelę wskaźnikow na te dodatki. Przy wyświetlaniu
pojazdu wykonywać Update() na kolejnych obiektach wyposażenia.
Rozważyć użycie oddzielnych modeli dla niektórych pojazdów (np. lokomotywy), co
zaoszczędziło by czas ustawiania animacji na modelu wspólnym dla kilku pojazdów,
szczególnie dla pojazdów w danej chwili nieruchomych (przy dużym zagęszczeniu
modeli na stacjach na ogół przewaga jest tych nieruchomych).
*/
class TAnimPant
{ // współczynniki do animacji pantografu
  public:
    glm::dvec3 vPos; // Ra: współrzędne punktu zerowego pantografu (X dodatnie dla przedniego)
    double fLenL1; // długość dolnego ramienia 1, odczytana z modelu
    double fLenU1; // długość górnego ramienia 1, odczytana z modelu
    double fLenL2; // długość dolnego ramienia 2, odczytana z modelu
    double fLenU2; // długość górnego ramienia 2, odczytana z modelu
    double fHoriz; // przesunięcie ślizgu w długości pojazdu względem osi obrotu dolnego ramienia
    double fHeight; // wysokość ślizgu ponad oś obrotu, odejmowana od wysokości drutu
    double fWidth; // połowa szerokości roboczej ślizgu, do wykrycia ześlizgnięcia się drutu
    double fAngleL0; // Ra: początkowy kąt dolnego ramienia (odejmowany przy animacji)
    double fAngleU0; // Ra: początkowy kąt górnego ramienia (odejmowany przy animacji)
    double PantTraction; // Winger 170204: wysokość drutu ponad punktem na wysokości vPos.y p.g.s.
    double PantWys; // Ra: aktualna wysokość uniesienia ślizgu do porównania z wysokością drutu
    double fAngleL; // Winger 160204: aktualny kąt ramienia dolnego
    double fAngleU; // Ra: aktualny kąt ramienia górnego
    double NoVoltTime; // czas od utraty kontaktu z drutem
    TTraction *hvPowerWire; // aktualnie podczepione druty, na razie tu
    // iskrzenie (catenary_arcing): ślizg był w styku pod prądem w poprzednim kroku, i ten prąd
    bool ArcContact { false };
    bool ArcKnown { false }; // stan styku już znany (pierwszy krok po wczytaniu nie daje błysku dotknięcia)
    double ArcCurrent { 0.0 };
    float fWidthExtra; // dodatkowy rozmiar poziomy poza część roboczą (fWidth)
    std::array<float, 5> fHeightExtra; //łamana symulująca kształt nabieżnika
    // the ice on the wire (physics.weather.pantographs): seconds left of a break of the contact, and a break having been there
    // since the contact last held (the contact coming back after it isn't the pantograph coming up to the wire)
    double contact_break{0.0};
    bool contact_broken{false};
    // the arc a break under a current strikes (physics.weather.arcs): how strong it is now, 0..1, and where, world space (the head of
    // the pantograph at the wire)
    float arc{0.f};
    glm::dvec3 arc_position{0.0};

    // factory ktore mozna nadpisac z fiza
	float rd1rf{1.f}; // mnoznik obrotu ramienia dolnego 1
	float rd2rf{1.f}; // mnoznik obrotu ramienia dolnego 2
	float rg1rf{1.f}; // mnoznik obrotu ramienia gornego 1
	float rg2rf{1.f}; // mnoznik obrotu ramienia gornego 2
	float slizgrf{1.f}; // mnoznik obrotu slizgacza
	// the clip of the model which shows the pantograph in place of its arms (animpantclipprefix: of the .mmd), when it has one
	std::optional<PantographClip> clip;
	void common_pantograph_settings();
	// the height of the strip with the arms folded
	double RestHeight() const;
	// the lower arm at the Angle, the upper one and the height of the strip (PantWys) following it, unless the arms would go past
	// the most they open
	void SetLowerArm(double Angle);
	// the arms moved till the strip touches the wire at PantTraction, as the air brings them to over the steps of their motion
	// (TDynamicObject::updatePantographMotion()), or as far as they open
	void ReachWire();
	void AKP_4E();
	void WBL85();
	void DSAx();
	void EC160_200();
};

class TAnim
{ // klasa animowanej części pojazdu (koła, drzwi, pantografy, burty, napęd parowozu, siłowniki
    // itd.)
public:
// constructor
    TAnim() = default;
// destructor
    ~TAnim();
// methods
	int TypeSet(int i, physics::Vehicle const &currentPhysics); // ustawienie typu
	    // members
    union
    {
        TSubModel *smAnimated; // animowany submodel (jeśli tylko jeden, np. oś)
        TSubModel **smElement; // jeśli animowanych elementów jest więcej (pantograf, napęd
        // parowozu)
        int iShift; // przesunięcie przed przydzieleniem wskaźnika
    };
    union
    { // parametry animacji
        TAnimPant *fParamPants; // różne parametry dla animacji
        int dWheelAngle; // wskaźnik na kąt obrotu osi
    };
    union
    { // wskaźnik na obiekt odniesienia
        double *fDoubleBase; // jakiś double w fizyce
        float *fFloatBase; // jakiś float w fizyce
        int *iIntBase; // jakiś int w fizyce
    };
    int iFlags{ 0 }; // flagi animacji
    float fMaxDist; // do jakiej odległości wykonywana jest animacja NOTE: square of actual distance
    float fSpeed; // parametr szybkości animacji
    int iNumber; // numer kolejny obiektu
    // door wings only: the submodel of the same name in the low poly interior, if it has one, posed along with
    // smAnimated, so the inside of the door can be part of the interior and lit with it
    TSubModel *smInterior { nullptr };

    TUpdate yUpdate; // metoda TDynamicObject aktualizująca animację
};

//---------------------------------------------------------------------------

enum class announcement_t : int {
    idle = 0,
    approaching,
    current,
    next,
    destination,
    chime,
    end
};

// physics.lod: whether the brakes of a running consist let it go kinematically: released, the most applied brake cylinder at most
// MostApplied [bar] as its driver counts it (TController::BrakesReleaseLevel()), and settled. the kinematic step keeps the brakes
// as they are, so a consist going kinematically with its brakes still applied (releasing after a running brake test, say) would run
// braked the whole way and hand its driver back a brake it took for released
inline bool KinematicBrakesReleased( double const MostApplied, bool const Settled ) {
    return Settled && ( MostApplied <= 0.4 );
}

// physics.lod: whether a consist going kinematically brakes for the stop Distance [m] ahead kinematically: nearer than it would brake
// to it late (LateDistance), or braking so since its last tick (Latched) with the stop still nearer than it would go by its forces
// again for (StopDistance). a stop farther, as when a signal ahead clears and another at stop lies beyond it, isn't braked for so
inline bool KinematicLateStop( bool const Latched, double const Distance, double const LateDistance, double const StopDistance ) {
    return ( Latched && ( Distance < StopDistance ) ) || ( Distance <= LateDistance );
}

// physics.lod: whether a running consist has the power to go kinematically. a consist without it goes by its forces: its compressors
// stand, and each release of its brakes takes air which doesn't come back, so its driver has to see the air run out and stop
// (engineless_braking), while the kinematic step uses no air. Engine: its driver has the engine working; Deadtime [s]: how long its
// raised pantographs have had no voltage (TDynamicObject::KinematicDeadTime()), as the kinematic step leaves the line breaker
// closed. the sections without voltage a train coasts through are passed kinematically
inline bool KinematicPowered( bool const Engine, double const Deadtime ) {
    double constexpr longest { 10.0 }; // [s]
    return Engine && ( Deadtime < longest );
}

// parameters for the material object, as currently used by various simulator models
class TDynamicObject { // klasa pojazdu

    friend opengl46_renderer;
    friend class vehicle_table;

public:
    static bool bDynamicRemove; // moved from ground

    glm::dvec3 vPosition; // Ra: pozycja pojazdu liczona zaraz po przesunięciu
	ByEnd<glm::dvec3> vCoulpler; // współrzędne sprzęgów do liczenia zderzeń czołowych
	glm::dvec3 vUp { 0.0, 1.0, 0.0 };
	glm::dvec3 vFront { 0.0, 0.0, 1.0 };
	glm::dvec3 vLeft { 1.0, 0.0, 0.0 }; // wektory jednostkowe ustawienia pojazdu
    int iDirection { 1 }; // kierunek pojazdu względem czoła składu (1=zgodny,0=przeciwny)
    TTrackShape ts; // parametry toru przekazywane do fizyki
    TTrackParam tp; // parametry toru przekazywane do fizyki
    TTrackFollower Axle0; // oś z przodu (od sprzęgu 0)
    TTrackFollower Axle1; // oś z tyłu (od sprzęgu 1)
    int iAxleFirst { 0 }; // numer pierwszej osi w kierunku ruchu (oś wiążąca pojazd z torem i wyzwalająca eventy)
    float fAxleDist; // rozstaw wózków albo osi do liczenia proporcji zacienienia
	glm::vec3 modelRot { 0.f, 0.f, 0.f }; // obrot pudła względem świata - do przeanalizowania, czy potrzebne!!!
    TDynamicObject * ABuFindNearestObject(glm::vec3 pos, TTrack const *Track, TDynamicObject const *MyPointer, int &CouplNr );
    
    glm::dvec3 m_future_movement;
    glm::dvec3 m_future_wheels_angle;

    // parametry położenia pojazdu dostępne publicznie
    std::string asTrack; // nazwa toru początkowego; wywalić?
    std::string asDestination { "none" }; // dokąd pojazd ma być kierowany "(stacja):(tor)"
	glm::dmat4 mMatrix; // macierz przekształcenia do renderowania modeli
    physics::Vehicle *physics { nullptr }; // parametry fizyki ruchu oraz przeliczanie
    TDynamicObject *NextConnected(); // pojazd podłączony od strony sprzęgu 1 (kabina -1)
    TDynamicObject *PrevConnected(); // pojazd podłączony od strony sprzęgu 0 (kabina 1)
    TDynamicObject *NextConnected() const; // pojazd podłączony od strony sprzęgu 1 (kabina -1)
    TDynamicObject *PrevConnected() const; // pojazd podłączony od strony sprzęgu 0 (kabina 1)
    int NextConnectedNo() const;
    int PrevConnectedNo() const;


    // modele składowe pojazdu
    TModel3d *mdModel { nullptr }; // model pudła
    TModel3d *mdLoad { nullptr }; // model zmiennego ładunku
    TModel3d *mdKabina { nullptr }; // model kabiny dla użytkownika; McZapkie-030303: to z train.h
    TModel3d *mdLowPolyInt { nullptr }; // ABu 010305: wnetrze lowpoly
    std::array<TSubModel *, 3> LowPolyIntCabs {}; // pointers to low fidelity version of individual driver cabs
    bool JointCabs{ false }; // flag for vehicles with multiple virtual 'cabs' sharing location and 3d model(s)
    bool SingleDesk{ false }; // the joint cabs 1 and 2 are one desk: same model, same driver seat (driver figures, eu07/maszyna#535)
    std::vector<TModel3d *> mdAttachments; // additional models attached to main body
    struct destination_data {
        TSubModel *sign { nullptr }; // submodel mapped with replacable texture -4
        bool has_light { false }; // the submodel was originally configured with self-illumination attribute
        std::optional<bool> electronic; // the kind of the sign, when the .mmd gives it (destinationsigntype:)
        material_handle destination { null_handle }; // most recently assigned non-blank destination texture
        material_handle destination_off { null_handle }; // blank destination sign
        std::string background; // potential default background texture override
        std::string script; // potential python script used to generate texture data
        std::string instancing; // potential method to generate more than one texture per timetable
        std::string parameters; // potential extra parameters supplied by mmd file
        script_screens::screen_config lua; // potential Lua sign (luadestinationsign:), used in place of the python one while the Lua screens are on
        script_screens::screen_config wasm; // potential WebAssembly sign (wasmdestinationsign:), likewise, when there's no Lua one
        std::shared_ptr<script_screen> script_sign; // the script screen drawing the current destination
        std::string script_request; // its input: the key=value pairs a python sign gets for its texture
        std::shared_ptr<script_screen> background_sign; // the script screen which drew the blank sign, when a script draws it
    // methods
        void deserialize( cParser &Input );
        // an electronic sign goes blank without power. without the kind in the .mmd a sign with a light of its own is one
        bool is_electronic() const { return electronic.value_or( has_light ); }
    private:
        bool deserialize_mapping( cParser &Input );
    };
    destination_data DestinationSign;
    float fShade { 0.0 }; // zacienienie: 0:normalnie, -1:w ciemności, +1:dodatkowe światło (brak koloru?)
    float LoadOffset { 0.f };
    std::unordered_map<std::string, std::string, transparent_string_hash, std::equal_to<>> LoadModelOverrides; // potential overrides of default load visualization models
    glm::vec3 InteriorLight { 0.9f * 255.f / 255.f, 0.9f * 216.f / 255.f, 0.9f * 176.f / 255.f }; // tungsten light
    float InteriorLightLevel { 0.0f }; // current level of interior lighting
    struct vehicle_section {
        TSubModel *compartment;
        TSubModel *load;
        int load_chunks_visible;
        float light_level;
    };
    std::vector<vehicle_section> Sections; // table of recognized vehicle sections
    bool SectionLightsActive { false }; // flag indicating whether section lights were set.
    std::vector<vehicle_section *> SectionLoadOrder; // helper, activation/deactivation load chunk sequence
    // a piece of a load lying on a row of wagons, such as long rails (continuousload.h)
    struct ContinuousLoadPart {
        TSubModel *submodel { nullptr };
        glm::mat4 parents { 1.f }; // the transforms of the submodels above it, from the root of the load model down
    };
    std::vector<ContinuousLoadPart> continuousLoadPieces;
    std::vector<ContinuousLoadPart> continuousLoadFarPieces; // their versions seen from afar, one for each piece, null where there's none

private:
    // zmienne i metody do animacji submodeli; Ra: sprzatam animacje w pojeździe
    material_data m_materialdata;

public:
    inline
    material_data const
        *Material() const {
            return &m_materialdata; }
    // tymczasowo udostępnione do wyszukiwania drutu
    std::array<int, ANIM_TYPES> iAnimType{ 0 }; // 0-osie,1-drzwi,2-obracane,3-zderzaki,4-wózki,5-pantografy,6-tłoki
private:
    int iAnimations { 0 }; // liczba obiektów animujących
    std::vector<TAnim> pAnimations;
    std::vector<TSubModel *> pAnimated; // lista animowanych submodeli (może być ich więcej niż obiektów animujących)
    std::array<double, 3> dWheelAngle; // kąty obrotu kół: 0=przednie toczne, 1=napędzające i wiązary, 2=tylne toczne
    void UpdateAxle(TAnim *pAnim); // animacja osi
    void UpdateDoorTranslate(TAnim const *pAnim) const; // animacja drzwi - przesuw
    void UpdateDoorRotate(TAnim const *pAnim) const; // animacja drzwi - obrót
    void UpdateDoorFold(TAnim const *pAnim) const; // animacja drzwi - składanie
	void UpdateDoorPlug(TAnim const *pAnim) const;      // animacja drzwi - odskokowo-przesuwne
    // a wing with its own kind of animation, given in the .mmd (animdoor:), in place of the one of the .fiz
    void UpdateDoorWing( TAnim const *pAnim, door_wings::wing_spec const &Spec ) const;
    // sets the update of a door wing animation, for its own kind if the .mmd gives one, otherwise for the .fiz
    void bind_door_animation( TAnim &Animation );
    // door wings animated in their own way, from the .mmd (eu07/maszyna#70)
    std::vector<door_wings::wing_spec> m_doorwings;
	void UpdatePant(TAnim *pAnim); // animacja pantografu
    void UpdatePlatformTranslate(TAnim *pAnim); // doorstep animation, shift
    void UpdatePlatformRotate(TAnim *pAnim); // doorstep animation, rotate
    void UpdateMirror(TAnim *pAnim) const; // mirror animation
	void UpdateWiper(TAnim const *pAnim) const; // wiper animation
    void toggle_lights(); // switch light levels for registered interior sections
    // Ra: ciąg dalszy animacji, dopiero do ogarnięcia
    // ABuWozki 060504
    std::array<glm::vec3, 2> bogieRot; // Obroty wozkow w/m korpusu
    std::array<TSubModel *, 2> smBogie; // Wyszukiwanie max 2 wozkow
    std::array<TSubModel *, 4> smWahacze; // wahacze (np. nogi, dźwignia w drezynie)
    TSubModel *smBrakeMode { nullptr }; // Ra 15-01: nastawa hamulca też
    TSubModel *smLoadMode { nullptr }; // Ra 15-01: nastawa próżny/ładowny
    TSubModel *sm_winter_variant {}; // submodel zimowego wariantu
    TSubModel *sm_spring_variant {}; // submodel wiosennego wariantu
    TSubModel *sm_summer_variant {}; // submodel letniego wariantu
    TSubModel *sm_autumn_variant {}; // submodel jesiennego wariantu
    double fWahaczeAmp { 0 };
    // levers with a slot, turned by a pin on the coupling rod sliding in the slot (e.g. speedometer drive of 401Da)
    struct slottedlever_data {
        TSubModel *submodel { nullptr }; // lever, turned around its local X axis like the wheels
        int axle { 0 }; // index of the axle animation, whose crank drives the coupling rod
        glm::dvec2 pin { 0.0 }; // pin position relative to the lever axis for wheel angle 0, in local (Y, Z) plane [m]
        glm::dvec2 crank { 0.0 }; // crank vector for wheel angle 0, in local (Y, Z) plane [m]
    };
    std::vector<slottedlever_data> m_slottedlevers;
    static double slottedlever_angle( slottedlever_data const &Lever, double const Wheelangle );
    void update_slottedlevers();
    // Winger 160204 - pantografy
    double pantspeedfactor;
    // animacje typu przesuw
    std::array<TSubModel *, 2> smBuforLewy;
    std::array<TSubModel *, 2> smBuforPrawy;
	glm::dvec3 vFloor; // podłoga dla ładunku
  public:
    TAnim *wipers; // wycieraczki
	// the rubbers of the blades of the wipers (<prefix>N_guma of animwiperprefix:, children of the arms), null where the model has
	// none: the glasses of the cab work their masks out from them (gfx::wiper_rubber) instead of reading the texture of the mask
	std::vector<TSubModel *> wiperRubbers;
	// the wipers of the vehicle (physics/components/wipers.h) as their last step left them, for the renderers: where each is
	// (0 parked .. 1 at the far end) and whether it goes back
	std::vector<double> dWiperPos;
	std::vector<bool> wiperDirection;
	// the cab the masks of the glasses are read in (1 the front one, -1 the rear one, 0 none): the one the vehicle is driven from,
	// or with CabWipers the one the crew is in, the cab drawn
	int WiperMaskCab() const;
	// the wiper each channel of the masks follows (R, G, B, A), -1 none, read in Cab (Wipers::MaskChannelWiper())
	std::array<int, 4> WiperMaskChannels( int const Cab ) const;
	// the sweep of wiper Wiper, degrees at the far end (the arm turns around its local y by it; Wipers::Angle())
	double WiperAngle( int const Wiper ) const;
    double NoVoltTime { 0 }; // czas od utraty zasilania
    double dMirrorMoveL{ 0.0 };
    double dMirrorMoveR{ 0.0 };
    TSubModel *smBrakeSet { nullptr }; // nastawa hamulca (wajcha)
    TSubModel *smLoadSet { nullptr }; // nastawa ładunku (wajcha)
    TSubModel *smWiper { nullptr }; // wycieraczka (poniekąd też wajcha)
    // Ra: koneic animacji do ogarnięcia

//private:
// types
    struct exchange_data {
        float unload_count { 0.f }; // amount to unload
        float load_count { 0.f }; // amount to load
        int platforms { 0 }; // platforms which may take part in the exchange
        float time { 0.f }; // time spent on the operation
    };

    struct coupleradapter_data {
        glm::vec2 position; // adapter placement; offset from vehicle end and height
        std::string model; // 3d model of the adapter
    };

    struct coupler_sounds {
        // TBD: change to an array with index-based access for easier initialization?
        sound_source attach_coupler { sound_placement::external };
        sound_source attach_brakehose { sound_placement::external };
        sound_source attach_mainhose { sound_placement::external };
        sound_source attach_control { sound_placement::external };
        sound_source attach_gangway { sound_placement::external };
        sound_source attach_heating { sound_placement::external };
        sound_source detach_coupler { sound_placement::external };
        sound_source detach_brakehose { sound_placement::external };
        sound_source detach_mainhose { sound_placement::external };
        sound_source detach_control { sound_placement::external };
        sound_source detach_gangway { sound_placement::external };
        sound_source detach_heating { sound_placement::external };
        sound_source dsbCouplerStretch { sound_placement::external }; // moved from cab
        sound_source dsbCouplerStretch_loud { sound_placement::external };
        sound_source dsbBufferClamp { sound_placement::external }; // moved from cab
        sound_source dsbBufferClamp_loud { sound_placement::external };
        sound_source dsbAdapterAttach { sound_placement::external };
        sound_source dsbAdapterRemove { sound_placement::external };
    };

    struct pantograph_sounds {
        sound_source sPantUp { sound_placement::external };
        sound_source sPantDown { sound_placement::external };
        // the crackle of an arc at a break of the contact ("pantographarc:" of the .mmd, else made by the simulator)
        sound_source arc { sound_placement::external, 250.f };
        // the end whose pantograph it sounds for, by the number of it and not by its place; none for one the model doesn't have
        std::optional<VehicleEnd> heard_at;
    };

    struct door_sounds {
        sound_source rsDoorOpen { sound_placement::general }; // Ra: przeniesione z kabiny
        sound_source rsDoorClose { sound_placement::general };
        sound_source lock { sound_placement::general };
        sound_source unlock { sound_placement::general };
        sound_source step_open { sound_placement::general };
        sound_source step_close { sound_placement::general };
        sound_source permit_granted { sound_placement::general };
        VehicleSide placement {};
    };

    struct mirror_sounds {
        sound_source unfold { sound_placement::general };
        sound_source fold { sound_placement::general };
        VehicleSide placement {};
        VehicleEnd end {}; // of the vehicle, the mirror moves with the cab at this end occupied
    };

    struct exchange_sounds {
        sound_source loading { sound_placement::general };
        sound_source unloading { sound_placement::general };
    };

    struct axle_sounds {
        double distance; // distance to rail joint
        double offset; // axle offset from centre of the vehicle
        sound_source clatter; // clatter emitter
        bool atjoints { false }; // distance comes from TTrack::rail_phase
        TTrack const *rails { nullptr }; // under the axle at the last look, for comparing alone
        bool inswitch { false }; // those rails are of a switch
        SwitchJoint switchjoint; // the joint at the end of a switch near it then
        TTrack *under { nullptr }; // the track right under the axle, which may be past an end of that of the follower
        int path { 0 }; // the path of that track the axle runs on
        double along { 0.0 }; // the place of the axle along that track
        double railLength { 0.0 }; // the length of the rails under the axle, 0: none to count, as on a switch or a jointless track
        double sinceSwitch { -1.0 }; // how far the axle has run past the end of a switch while it goes by the joints of its follower's track, -1: it hasn't
    };
    // whether the axle has just passed a rail joint. On a track with dipping joints it goes by them, elsewhere the axle counts a rail off itself
    bool axle_passed_joint( axle_sounds &Axle, double const Move, int const Direction ) const;
    // whether it has just passed the joint at an end of a switch. With slipAsOne not where a double slip goes on past the end of its part
    bool axle_passed_switch_end( axle_sounds &Axle, bool const slipAsOne ) const;
    // sound.switchclatter: the axle counts the rails of the plain track under itself, and clatters on the joints where a switch or a double slip
    // meets other tracks and on the gaps of their frogs and crossings
    static bool axlePassedRails( axle_sounds &axle, TTrackFollower const &follower, double const offset, double const move, int const direction );
    // whether the axle, Offset ahead of the Follower, has just run over a joint at an end of a switch or a double slip, or over a gap in it
    static bool passedSwitchFeature( axle_sounds &axle, TTrackFollower const &follower, double const offset, double const step );
    // the same for an axle going by the joints of its track, over which axlePassedRails() doesn't look at the switches
    bool axlePassedGap( axle_sounds &axle, double const move ) const;

    // the sounds coming from each of the bogies. GE#682: the brakes and the squeal in curves still come from one place of the vehicle,
    // from every bogie they would be heard otherwise
    class bogie_sounds {
    public:
        // adds a bogie, Offset [m] along the vehicle from its centre, negative ahead of it
        void AddBogie( float const Offset );
        // gives every bogie the noise of running; with no bogies placed the vehicle has one, where the noise is
        void SetNoise( sound_source const &Noise );
        bool Empty() const { return noise.empty(); }
        // the noise of the first one: all of them have the same settings
        sound_source const &Noise() const { return noise.front(); }
        void PlayNoise( float const Pitch, float const Gain );
        void StopNoise( bool const Skipend = false );

    private:
        std::vector<sound_source> noise;
    };

    struct powertrain_sounds {
        sound_source inverter { sound_placement::engine };
        std::vector<sound_source> motorblowers;
        std::vector<sound_source> motors; // generic traction motor sounds
        std::vector<sound_source> acmotors; // inverter-specific traction motor sounds
//        bool dcmotors { true }; // traction dc motor(s)
        double motor_volume { 0.0 }; // MC: pomocnicze zeby gladziej silnik buczal
        float motor_momentum { 0.f }; // recent change in motor revolutions
        sound_source motor_relay { sound_placement::engine };
        sound_source dsbWejscie_na_bezoporow { sound_placement::engine }; // moved from cab
        sound_source motor_parallel { sound_placement::engine }; // moved from cab
        sound_source motor_shuntfield { sound_placement::engine };
        sound_source linebreaker_close { sound_placement::engine };
        sound_source linebreaker_open { sound_placement::engine };
        sound_source rsWentylator { sound_placement::engine }; // McZapkie-030302
        sound_source engine { sound_placement::engine }; // generally diesel engine
		sound_source fake_engine { sound_placement::engine };
        sound_source engine_ignition { sound_placement::engine }; // moved from cab
        sound_source engine_shutdown { sound_placement::engine };
        bool engine_state_last { false }; // helper, cached previous state of the engine
        double engine_volume { 0.0 }; // MC: pomocnicze zeby gladziej silnik buczal
        sound_source engine_revving { sound_placement::engine }; // youBy
        float engine_revs_last { -1.f }; // helper, cached rpm of the engine
        float engine_revs_change { 0.f }; // recent change in engine revolutions
        sound_source engine_turbo { sound_placement::engine };
        double engine_turbo_pitch { 1.0 };
        sound_source oil_pump { sound_placement::engine };
        sound_source fuel_pump { sound_placement::engine };
        sound_source water_pump { sound_placement::engine };
        sound_source water_heater { sound_placement::engine };
        sound_source radiator_fan { sound_placement::engine };
        sound_source radiator_fan_aux { sound_placement::engine };
        sound_source transmission { sound_placement::engine };
        sound_source rsEngageSlippery { sound_placement::engine }; // moved from cab
		sound_source retarder { sound_placement::engine };
        // the genset of a dual-mode vehicle, beside the sounds of its electric part
        sound_source genset_engine { sound_placement::engine }; // genset: running, mixed by its revolutions
        sound_source genset_revving { sound_placement::engine }; // gensetinc: its revolutions rising
        sound_source genset_ignition { sound_placement::engine }; // gensetignition: the starter
        sound_source genset_shutdown { sound_placement::engine }; // gensetshutdown: stopped
        bool genset_cranking_last { false }; // helpers, the state of the genset in the previous update
        bool genset_running_last { false };
        double genset_volume { 0.0 };
        float genset_revs_last { -1.f }; // [rpm]
        float genset_revs_change { 0.f };

        void position( glm::vec3 const Location );
		void render( physics::Vehicle const &Vehicle, double const Deltatime );
    private:
        // the parts of render(), by subsystem
        void renderPumpSounds( physics::Vehicle const &Vehicle );
        void renderIgnitionSounds( physics::Vehicle const &Vehicle );
        void renderEngineSounds( physics::Vehicle const &Vehicle, double const Deltatime );
        void renderTurboSound( physics::Vehicle const &Vehicle, double const Deltatime );
        void renderClutchSound( physics::Vehicle const &Vehicle );
        void renderRetarderSound( physics::Vehicle const &Vehicle );
        void renderTractionMotorSounds( physics::Vehicle const &Vehicle, double const Deltatime );
        void renderMotorBlowerSounds( physics::Vehicle const &Vehicle );
        void renderInverterSound( physics::Vehicle const &Vehicle );
        void renderFanSounds( physics::Vehicle const &Vehicle );
        void renderRelaySounds( physics::Vehicle const &Vehicle );
        void renderTransmissionSound( physics::Vehicle const &Vehicle );
        void renderGensetSounds( physics::Vehicle const &Vehicle, double const Deltatime );
    };
    // single source per door (pair) on the centreline
    struct doorspeaker_sounds {
        glm::vec3 offset;
        sound_source departure_signal;
    };
    // single source per vehicle
    struct pasystem_sounds {
        std::array<sound_source, static_cast<int>( announcement_t::end )> announcements;
        std::optional< std::array<float, 6> > soundproofing; 
        sound_source announcement;
        std::deque<sound_source> announcement_queue; // fifo queue
    };
    struct springbrake_sounds {
        sound_source activate { sound_placement::external };
        sound_source release { sound_placement::external };
        bool state { false };
    };


// methods
    void ABuLittleUpdate(double ObjSqrDist);
    // the steps of ABuLittleUpdate()
    void show_parts( double ObjSqrDist );
    void show_near_parts();
    void show_hoses();
    void show_hoses_by_owner();
    void move_buffers() const;
    void show_end_signals( VehicleEnd End, TButton &Both, TButton &Left, TButton &Right, bool Off );
    void show_driver_figure();
    void show_headlights();
    void update_section_lights() const;
    void update_load_chunks() const;
    void update_cab_visibility() const;
    void ABuBogies();
    void on_season_update();
    void TurnOff();
    // update state of load exchange operation
    void update_exchange( double const Deltatime );

// members
    AirCoupler btCoupler1; // sprzegi
    AirCoupler btCoupler2;
    ByEnd<TModel3d *> m_coupleradapters = { nullptr, nullptr };
    AirCoupler btCPneumatic1; // sprzegi powietrzne //yB - zmienione z Button na AirCoupler - krzyzyki
    AirCoupler btCPneumatic2;
    AirCoupler btCPneumatic1r; // ABu: to zeby nie bylo problemow przy laczeniu wagonow,
    AirCoupler btCPneumatic2r; //     jesli beda polaczone sprzegami 1<->1 lub 0<->0
    AirCoupler btPneumatic1; // ABu: sprzegi powietrzne zolte
    AirCoupler btPneumatic2;
    AirCoupler btPneumatic1r; // ABu: analogicznie jak 4 linijki wyzej
    AirCoupler btPneumatic2r;

    TButton btCCtrl1; // sprzegi sterowania
    TButton btCCtrl2;
    TButton btCPass1; // mostki przejsciowe
    TButton btCPass2;
    char cp1 { 0 };
    char sp1 { 0 };
    char cp2 { 0 };
    char sp2 { 0 }; // ustawienia węży

    TButton m_endsignal12; // sygnalu konca pociagu
    TButton m_endsignal13;
    TButton m_endsignal22;
    TButton m_endsignal23;
    TButton m_endsignals1; // zeby bylo kompatybilne ze starymi modelami...
    TButton m_endsignals2;
    TButton m_endtab1; // sygnaly konca pociagu (blachy)
    TButton m_endtab2;
    AirCoupler m_headlamp11; // oswietlenie czolowe - przod
    AirCoupler m_headlamp12;
    AirCoupler m_headlamp13;
	AirCoupler m_highbeam11;    // dlugie
	AirCoupler m_highbeam12;
	AirCoupler m_highbeam13;    
    AirCoupler m_headlamp21; // oswietlenie czolowe - tyl
    AirCoupler m_headlamp22;
    AirCoupler m_headlamp23;
	AirCoupler m_highbeam21;
	AirCoupler m_highbeam22;
	AirCoupler m_highbeam23;
    AirCoupler m_headsignal12;
    AirCoupler m_headsignal13;
    AirCoupler m_headsignal22;
    AirCoupler m_headsignal23;
    TButton btExteriorOnly;
    TButton btMechanik1;
	TButton btMechanik2;
    TButton btShutters1; // cooling shutters for primary water circuit
    TButton btShutters2; // cooling shutters for auxiliary water circuit

    // engine sounds
    powertrain_sounds m_powertrainsounds;
    sound_source sDirectionRelayD { sound_placement::engine }; // przekaznik kierunkowy do przodu
    sound_source sDirectionRelayN { sound_placement::engine }; // przekaznik kierunkowy neutral
    sound_source sDirectionRelayR { sound_placement::engine }; // przekaznik kierunkowy wstecz
    sound_source sConverter { sound_placement::engine };
	sound_source sBRVent {sound_placement::engine};
    sound_source sCompressor { sound_placement::engine }; // NBMX wrzesien 2003
    sound_source sCompressorIdle { sound_placement::engine };
    sound_source sSmallCompressor { sound_placement::engine };
    sound_source sHeater { sound_placement::engine };
    sound_source m_batterysound { sound_placement::engine };
    // braking sounds
    sound_source dsbPneumaticRelay { sound_placement::external };
    sound_source rsBrake { sound_placement::external, EU07_SOUND_BRAKINGCUTOFFRANGE }; // moved from cab
    sound_source sBrakeAcc { sound_placement::external };
    bool bBrakeAcc { false };
    sound_source rsPisk { sound_placement::external, EU07_SOUND_BRAKINGCUTOFFRANGE }; // McZapkie-260302
    sound_source rsUnbrake { sound_placement::external }; // yB - odglos luzowania
    sound_source m_brakecylinderpistonadvance { sound_placement::external };
    sound_source m_brakecylinderpistonrecede { sound_placement::external };
    float m_lastbrakepressure { -1.f }; // helper, cached level of pressure in the brake cylinder
    float m_brakepressurechange { 0.f }; // recent change of pressure in the brake cylinder
	sound_source m_epbrakepressureincrease{ sound_placement::external };
	sound_source m_epbrakepressuredecrease{ sound_placement::external };
	float m_lastepbrakepressure{ -1.f }; // helper, cached level of pressure in the brake cylinder
	float m_epbrakepressurechange{ 0.f }; // recent change of pressure in the brake cylinder
	float m_epbrakepressurechangeinctimer{ 0.f }; // last time of change of pressure in the brake cylinder - increase
	float m_epbrakepressurechangedectimer{ 0.f }; // last time of change of pressure in the brake cylinder - decrease
    sound_source m_emergencybrake { sound_placement::engine };
    double m_emergencybrakeflow{ 0.f };
    sound_source sReleaser { sound_placement::external };
    springbrake_sounds m_springbrakesounds;
    sound_source rsSlippery { sound_placement::external, EU07_SOUND_BRAKINGCUTOFFRANGE }; // moved from cab
    sound_source sSand { sound_placement::external };
    sound_source sWiperToPark { sound_placement::internal };
	bool sWiperToParkPlayed{false};
    sound_source sWiperFromPark { sound_placement::internal };
	bool sWiperFromParkPlayed{false};
	sound_source wiperAirSound { sound_placement::internal }; // wiperair: the air of pneumatic wipers, while it moves them

    // moving part and other external sounds
    sound_source m_startjolt { sound_placement::general }; // movement start jolt, played once on initial acceleration at slow enough speed
    bool m_startjoltplayed { false };
    TTrackFollower m_wheelprobe; // goes over the tracks the wheels of a bogie went over, clear_drawn_snow()
    std::vector<TTrackFollower::Passage> m_wheelpassages;
    bool m_snowwake { false }; // it's among the vehicles throwing up a cloud of snow (gfx.snow.wake), particle_manager::insert_snow_wake()
    double m_snowahead { 0.0 }; // m, the snow lying on the track just before the vehicle, not yet cleared by its axles
    std::array<snow_ahead::Axle, 2> m_axlesnow; // the snow Axle0 and Axle1 run into, meet_snow()
    double m_snowlifted { 0.0 }; // m, the snow it throws up: before it, or beside the track behind a vehicle which cleared it (snow_wake::Lifted())
    float m_snowthrown { 0.f }; // 0..1, how much of a cloud it makes of that at its speed, in the snow as it lies now (snow_wake::Strength())
    ByEnd<coupler_sounds> m_couplersounds; // always front and rear
    std::vector<pantograph_sounds> m_pantographsounds; // typically 2 but can be less (or more?)
    std::vector<door_sounds> m_doorsounds; // can expect symmetrical arrangement, but don't count on it
    bool m_doorlocks { false }; // sound helper, current state of door locks
    std::vector<mirror_sounds> m_mirrorsounds;
    BySide<mirror_moves::motion> m_mirrormotion; // indexed by side: right, left
    sound_source sHorn1 { sound_placement::external, 5 * EU07_SOUND_RUNNINGNOISECUTOFFRANGE };
    sound_source sHorn2 { sound_placement::external, 5 * EU07_SOUND_RUNNINGNOISECUTOFFRANGE };
    sound_source sHorn3 { sound_placement::external, 5 * EU07_SOUND_RUNNINGNOISECUTOFFRANGE };
    bogie_sounds m_bogiesounds;
    sound_source m_wheelflat { sound_placement::external, EU07_SOUND_RUNNINGNOISECUTOFFRANGE };
    sound_source rscurve { sound_placement::external, EU07_SOUND_RUNNINGNOISECUTOFFRANGE }; // youBy
    sound_source rsDerailment { sound_placement::external, 2 * EU07_SOUND_RUNNINGNOISECUTOFFRANGE }; // McZapkie-051202

    exchange_sounds m_exchangesounds; // sounds associated with the load exchange

    std::vector<doorspeaker_sounds> m_doorspeakers;
    pasystem_sounds m_pasystem;

    std::array<
        std::array<float, 6> // listener: rear cab, engine, front cab, window, attached camera, free camera
        , 5> m_soundproofing = {{
            {{ EU07_SOUNDPROOFING_NONE, EU07_SOUNDPROOFING_STRONG, EU07_SOUNDPROOFING_NONE, EU07_SOUNDPROOFING_SOME, EU07_SOUNDPROOFING_STRONG, EU07_SOUNDPROOFING_STRONG }}, // internal sounds
            {{ EU07_SOUNDPROOFING_STRONG, EU07_SOUNDPROOFING_NONE, EU07_SOUNDPROOFING_STRONG, EU07_SOUNDPROOFING_SOME, EU07_SOUNDPROOFING_SOME, EU07_SOUNDPROOFING_SOME }}, // engine sounds
            {{ EU07_SOUNDPROOFING_STRONG, EU07_SOUNDPROOFING_STRONG, EU07_SOUNDPROOFING_STRONG, EU07_SOUNDPROOFING_SOME, EU07_SOUNDPROOFING_SOME, EU07_SOUNDPROOFING_NONE }}, // external sound
            {{ EU07_SOUNDPROOFING_VERYSTRONG, EU07_SOUNDPROOFING_VERYSTRONG, EU07_SOUNDPROOFING_VERYSTRONG, EU07_SOUNDPROOFING_STRONG, EU07_SOUNDPROOFING_STRONG, EU07_SOUNDPROOFING_NONE }}, // external ambient sound
            {{ EU07_SOUNDPROOFING_NONE, EU07_SOUNDPROOFING_NONE, EU07_SOUNDPROOFING_NONE, EU07_SOUNDPROOFING_NONE, EU07_SOUNDPROOFING_NONE, EU07_SOUNDPROOFING_NONE }}, // custom sounds
        }};

    coupleradapter_data m_coupleradapter;

    bool renderme; // yB - czy renderowac
    float ModCamRot;
    ByEnd<int> iInventory { 0, 0 }; // flagi bitowe posiadanych submodeli (np. świateł)
	bool btnOn { false }; // ABu: czy byly uzywane buttony, jesli tak, to po renderingu wylacz
                // bo ten sam model moze byc jeszcze wykorzystany przez inny obiekt!

    int iHornWarning { 1 }; // numer syreny do użycia po otrzymaniu sygnału do jazdy
    bool bEnabled { true }; // Ra: wyjechał na portal i ma być usunięty
    int contact_breaks{0}; // breaks of the contact of its pantographs by the ice on the wires (physics.weather.pantographs)
  protected:
    int iNumAxles { 0 }; // ilość osi
    std::string asModel;

  private:
    // the place of an axle on the fork of a lane beside a bay for the buses, along the way of the traffic
    struct ForkPlace {
        double along; // m from the start of the fork
        double length; // m of the way the axle is on
        double direction; // 1 facing the way of the traffic, -1 the other way
    };
    static ForkPlace PlaceOnFork( TTrackFollower const &Axle, TTrack const &Fork );
  public:
    // m the axle the vehicle is counted by has to the end of the way through the fork of a lane beside a bay for the buses; the axle has
    // to be on the fork
    double LeftOfFork( TTrack const &Fork ) const {
        auto const place { PlaceOnFork( LeadingAxle(), Fork ) };
        return place.length - place.along; }
    // m from the axle the vehicle is counted by to its front end: on the move that's the rear axle, the front one of a vehicle which was
    // just put on the road (pickEventAxle())
    double FrontOverhang() const;
  private:
    // the axle the vehicle is counted by, and the other one
    TTrackFollower const &LeadingAxle() const { return iAxleFirst ? Axle1 : Axle0; }
    TTrackFollower const &TrailingAxle() const { return iAxleFirst ? Axle0 : Axle1; }
    // a search of find_vehicle() along the tracks
    struct VehicleSearch;
    // whether the end of the vehicle at specified coupler is clear of the way of the fork for a vehicle of specified width
    bool ClearOfForkWay( TTrack const &Fork, std::size_t const Way, int const Coupler, double const Width ) const;
    // ABuFindObject() for such a fork, over the way of it into the bay or the one of the lane: Direction 1 looks the way of the
    // traffic, -1 back
    TDynamicObject *FindOnFork( int &Foundcoupler, double &Distance, TTrack const &Fork, bool const Intobay, int const Direction, int const Mycoupler, bool const InLine ) const;
    // Path: on a switch, the way of it the search goes over (-1 not known, or not a switch): physics.collisions new, a vehicle
    // on the other way beside this one isn't ahead of it (vehicle/flankcontact.h). on a crossroads, the code of the way the
    // search goes by (world/crossways.h)
    TDynamicObject *ABuFindObject( int &Foundcoupler, double &Distance, TTrack const *Track, int const Direction, int const Mycoupler, bool const InLine = false, int const Path = -1 ) const;
    // the way of the switch an axle of the vehicle is on, -1 off it or with its axles on both ways of it
    int path_on( TTrack const *Switch ) const;
    void ABuCheckMyTrack();
    // the snow lying on the track before each axle (m_axlesnow), before any of it is pushed away in this update
    void meet_snow();
    // the snow the vehicle runs into into Track (the more of its two axles: the leading one meets it), the places the moving
    // vehicle goes over pushed clear of it (TTrack::snow_cleared(), physics.snow)
    void snow_on_track( TTrackParam &Track );
    // the snow drawn on the tracks gone where the wheels went as the vehicle moved by Distance (TTrack::snow_drawn())
    void clear_drawn_snow( double const Distance );
    // the friction of the heads of the rails under the vehicle, as the weather (physics/weatherphysics.h) and the wheels gone over
    // them left them; the wheels of a moving vehicle go over them now
    void rails_on_track( TTrackParam &Track );
    // the weather the vehicle runs in (physics::Vehicle::RunningWeather()): what falls, the snow around, the wind, the air; worked
    // out from the scenery around the vehicle and handed to its physics
    void weather_on_vehicle( TTrackParam const &Track );
    TWeatherParam weather_around( TTrackParam const &Track ) const;
    // whether the ice on the wire breaks the contact of a pantograph in this step (physics.weather.pantographs)
    bool wire_ice_break( TAnimPant &Pantograph, int const Index, int const Activepantographs, double const Current, double const Deltatime );
  public:
    // where the strip of a pantograph meets the wire, world space
    glm::dvec3 pantograph_head( TAnimPant const &Pantograph ) const;
    // how much snow it throws up now, 0..1 (snow_wake::Strength()): none without the snow on the tracks in the physics
    float snow_thrown() const {
        return m_snowthrown; }
    // the vehicle stirs the air over its track in an update of Timedelta seconds: the slices of the haze of the snow under it,
    // from buffer to buffer, take what it throws up (snow_wake::Haze, gfx.snow.wake)
    void stir_snow_haze( snow_wake::Haze &Into, double const Timedelta ) const;
  private:
    // forked running (world/switchfork.h): a switch thrown under the train put two axles following each other on its
    // two ways. the vehicle whose axle came to the points after the throw keeps watch: of its two bogies, or of its end
    // and the vehicle coupled there. none while they run on one way
    struct fork_watch {
        TTrack const *Switch { nullptr };
        bool told { false }; // past what the vehicle takes: derailed, or told in the log
    };
    fork_watch m_forkbogies;
    ByEnd<fork_watch> m_forkends;
    // the axle of the vehicle coupled at the End that is nearest to this vehicle, none without one
    TTrackFollower const *coupled_axle( VehicleEnd const End ) const;
    // the axles that ran onto a switch from its points in the move by the Distance [m]: did the one ahead of each take
    // the same way
    void watch_fork_entries( double const Distance );
    // the vehicle running forked: how far the bogies turned under the body, or the coupled ends are apart sideways
    void update_forks();
    // running forked past what the vehicle takes, as physics.derailment has it
    void fork_past( fork_watch &Watch, int const Side, std::string const &Why );
    int fork_side( glm::dvec3 const &Vector ) const;
    void update_fork_bogies();
    void update_fork_end( VehicleEnd const end, fork_watch &watch );
    // the leading axle ran onto the Switch, run through before, from its points: its flange pushes the loose blades over,
    // the axles after it run forked (physics.derailment new), or the log tells they would (monitor)
    void split_at( TTrack &Switch );

    std::string rTypeName; // nazwa typu pojazdu
	std::string rReplacableSkin; // nazwa tekstury pojazdu

  public:
    bool DimHeadlights{ false }; // status of the headlight dimming toggle. NOTE: single toggle for all lights is a simplification. GE#651: separate per-light switches
	bool HighBeamLights { false }; // status of the highbeam toggle
	bool HeadlightsAoff{false}; // wygaszone swiatelki A
	bool HeadlightsBoff{false}; // wygaszone swiatelki B
    // checks whether there's unbroken connection of specified type to specified vehicle
    bool is_connected( TDynamicObject const *Vehicle, CouplingSet const couplings = Coupling::coupler ) const;
	TDynamicObject * PrevAny() const;
	// the vehicle before this one, or after it, in the order of the consist, coupled with any of the couplings given. none where
	// that one has this one on the same side: vehicles just coupled don't have a common order till TController::CheckVehicles()
	TDynamicObject * Prev(CouplingSet couplings = CouplingSet::All()) const;
	TDynamicObject * Next(CouplingSet couplings = CouplingSet::All()) const;
    void ResetdMoveLen();
    double GetdMoveLen() const;

    int GetPneumatic(bool front, bool red) const;
    void SetPneumatic(bool front, bool red);
    std::string asName;
	const std::string &name() const {
		return asName; }
    // seed for texture variants of materials used by this vehicle and its load
    std::uint32_t m_variantseed { 0 };
    std::uint32_t variant_seed() const {
        return m_variantseed; }
    // a test run without the assets: the part of the seeds of its engines which is the vehicle's own (vehicle_table::update())
    std::uint32_t draw_key() const {
        return m_drawkey; }
    std::string asBaseDir;


	TDynamicObject * ABuScanNearestObject(glm::vec3 pos, TTrack *Track, double ScanDir, double ScanDist,
	                                                int &CouplNr);
    TDynamicObject * GetFirstDynamic(VehicleEnd cpl_type, CouplingSet cf = Coupling::coupler);
	void ABuSetModelShake(glm::dvec3 mShake);

    // place in vehicle_table::m_items, set by its update for the groups of the physics steps on many threads
    std::uint32_t m_tableindex { 0 };
    // McZapkie-010302
    TController *Mechanik { nullptr };
    TController *ctOwner { nullptr }; // wskażnik na obiekt zarządzający składem
    bool MechInside { false };
    // McZapkie-270202
    bool Controller;
    bool bDisplayCab { false }; // czy wyswietlac kabine w train.cpp
    int iCabs { 0 }; // maski bitowe modeli kabin
    TTrack *MyTrack { nullptr }; // McZapkie-030303: tor na ktorym stoi, ABu
    // what Update() reads of every vehicle in every frame, kept here with MyTrack and the drivers: each was alone on a line
    // of the cache between the sounds and the buttons of the model, which nothing else of the frame reads
    TAnim *pants; // indeks obiektu animującego dla pantografu 0
  private:
    double dRailLength { 0.0 };
    exchange_data m_exchange; // state of active load exchange procedure, if any
    std::vector<axle_sounds> m_axlesounds;
  public:
    int iOverheadMask { 0 }; // maska przydzielana przez AI pojazdom posiadającym pantograf, aby wymuszały jazdę bezprądową
    TTractionParam tmpTraction;
    double fAdjustment { 0.0 }; // korekcja - docelowo przenieść do TrkFoll.cpp wraz z odległością od poprzedniego

	// the track the vehicle was put on. the load reads the track itself; later only its name is used, as the track may be gone
	// with its region of the logic (world.regions) and is found again by the name when the region is back
	TTrack *initial_track = nullptr;
	std::string initial_track_name;

    TDynamicObject();
    ~TDynamicObject();
	void place_on_track(TTrack *Track, double fDist, bool Reversed);
	// the axles were put somewhere else: the antennas of the train protection are placed by them anew with the next move
	void ReplaceAtpAntennas() { atpPlaced = false; }
    // zwraca długość pojazdu albo 0, jeśli błąd
    double Init(
        std::string const &Name, std::string const &BaseDir, std::string asReplacableSkin, std::string const &Type_Name,
        TTrack *Track, double fDist, std::string DriverType, double fVel, std::string_view TrainName,
        float Load, std::string const &LoadType, bool Reversed, std::string const &);
    int init_sections( TModel3d const *Model, std::string const &Nameprefix, bool const Overrideselfillum );
    bool init_destination( TModel3d *Model );
    // pairs the animated door wings with their namesakes in the low poly interior
    void init_interior_doors();
    void create_controller( std::string_view const Type, bool const Trainset );
    void AttachNext(TDynamicObject *Object, int iType = 1);
    bool UpdateForce(double dt);
    // initiates load change by specified amounts, with a platform on specified side
    void LoadExchange( int const Disembark, int const Embark, int const Platforms );
    // calculates time needed to complete current load change, using specified platforms
    float LoadExchangeTime( int const Platforms );
    // calculates time needed to complete current load change, using previously specified platforms
    float LoadExchangeTime() const;
    // calculates current load exchange factor, where 1 = nominal rate, higher = faster
    float LoadExchangeSpeed() const;
    void LoadUpdate();
    void update_load_sections();
    void update_load_visibility();
    // the coupled wagons carrying the same load lying on more than one of them, this one among them, in the order they are coupled
    std::vector<TDynamicObject *> continuousLoadRow();
    // sets the pieces of such a load this wagon draws along the row, before the load is drawn
    void updateContinuousLoad();
    void findContinuousLoadPieces();
    bool continuousLoadShort { false }; // the load model has too few pieces for the wagon, said in the log
    void update_load_offset();
    void shuffle_load_order();
    void update_destinations();
    // feeds the script destination sign with fresh data, when it is shown and due
    void update_script_destination();
    bool Update(double dt, double dt1);
    // Update() in its three stages, which vehicle_table::update() with physics.parallelupdate makes for all the vehicles one
    // stage after another: what comes before the movement of the physics (the driver among it), the movement
    // (physics::Vehicle::ComputeMovement(), which acts on the vehicle and those coupled with it or next to it only), and what
    // follows it (the move along the tracks with its events, the pantographs, the load)
    enum class UpdateStage : std::uint8_t {
        finished, // Update() returns true
        failed, // Update() returns false
        settling, // the physics off, a vehicle off the track still settling on the ground
        moving // the movement and what follows it to do
    };
    UpdateStage UpdateBeforeMovement( double dt1 );
    void UpdateMovement( double dt, double dt1 );
    bool UpdateAfterMovement( double dt, double dt1, UpdateStage Stage );
    // physics.parallelupdate: the shape of the track under the vehicle (ts) of its stage before the movement, taken ahead of that
    // stage on a thread of vehicle_table::update_staged(). it reads the vehicle's own axles and place and the tracks only, and
    // writes nothing but what it keeps aside; the stage of the same update takes it in place of its own when the tracks didn't
    // change since, see updateTrackParameters()
    void TakeTrackShapeAhead();
    // physics.lod: the step of a vehicle of a consist going kinematically, far from everyone (vehicle_table::update()): its driver,
    // the distance and the stops, without the forces, the clatter, the wheels and the current collectors. its axles are moved along
    // the tracks, and the vehicle is placed by them after the steps of all the vehicles, by PlaceKinematic()
    void UpdateKinematic(double Deltatime);
    // physics.lod: the vehicle placed by its axles after its kinematic step: its position, its axes and its matrix, which depend
    // on nothing but the vehicle, so the vehicles of the ticks are placed on many threads at once. true if it runs onto a switch
    // forked, which UpdateKinematicForks() then looks at, on the main thread
    bool PlaceKinematic();
    void UpdateKinematicForks() { update_forks(); }
    // physics.lod: the vehicle goes kinematically, and the time of its last tick [s]
    bool IsKinematic() const { return kinematic.active; }
    // physics.lod: its consist goes by its forces again (vehicle_table::updateKinematicConsists())
    void EndKinematic();
    double KinematicTickTime() const { return kinematic.time; }
    // physics.lod: after a tick, the voltage of the wires over the raised pantographs looked at, once a second. on the main thread:
    // reading the voltage of a wire loads its power source
    void WatchKinematicSupply();
    // physics.lod: how long the raised pantographs of the vehicle have had no voltage since it goes kinematically [s]. going by its
    // forces, for good when they have none now: a line breaker may stay closed without it (PantRequiresMain, an EP05), so that the
    // driver has the engine working. nothing for a vehicle with none raised, or not needing the wire
    std::optional<double> KinematicDeadTime() const;
private:
    // whether the masks of the glasses follow the wipers of the cab the crew is in (CabWipers), not those of the activated one
    bool wiperMaskByCab() const;
    // what the move of the vehicle along the tracks in the stage after the movement (UpdateAfterMovement()) touches, when the
    // stage before it ended with Stage: so that vehicle_table::update_movement() can make it ahead of that stage, on the thread
    // of the group of the vehicle
    using TrackMove = track_moves::Kind;
    TrackMove trackMoveAhead( UpdateStage Stage ) const;
    // the move along the tracks of the stage after the movement made now, for a vehicle whose trackMoveAhead() is alone: the axles
    // moved along their paths by the distance of the movement, the vehicle placed on them. the stage after the movement finds it
    // done (moveByPhysics()). the same as making it in that stage, as long as no other vehicle looks at this one before then
    void moveAhead();
    // what changed the tracks, the switches and anything the events do: TTrack::layout_stamp(), TTrack::change_stamp(),
    // basic_event::runs()
    using tracks_stamp = std::array<std::uint64_t, 3>;
    static tracks_stamp tracksStamp();
    // the shape of the track under the vehicle, from its axles and its track
    void computeTrackShape( TTrackShape &Shape );
    // the shape taken by TakeTrackShapeAhead(), with the stamp of the tracks then, until the next UpdateBeforeMovement() takes it
    struct track_shape_ahead {
        TTrackShape shape;
        tracks_stamp stamp {};
        bool taken { false };
    };
    track_shape_ahead m_trackahead;
    // a stage of the update of a vehicle off the track, timed: its time added to offTrackTook (vehicle/dynamic/update.cpp)
    class off_track_watch;
    // the stages of the update of the vehicle are timed, off the track at UpdateBeforeMovement(), and the time of them all
    bool offTrackTimed { false };
    double offTrackTook { 0.0 };
    // a warning in the log when the stages of the update of the vehicle off the track took long, once a second at most
    void reportOffTrackTime( double frame );
    // what follows the movement in Update(), without telling the time of the stages
    bool finishUpdate( double dt, double dt1, UpdateStage Stage );
    // the distance of the movement of the physics, from UpdateMovement() to what follows it
    double stagedMove { 0.0 };
    // the move along the tracks made ahead (moveAhead()), and where the vehicle was before it, for moveByPhysics()
    bool movedAhead { false };
    glm::dvec3 aheadFrom { 0.0 };
    // physics.lod (vehicle_table::updateKinematicConsists()): a vehicle of a consist going kinematically, stepped only in the
    // ticks of its consist; the parts marked "head" are kept by the vehicle of the consist's driver
    struct KinematicState {
        bool active { false };
        int phase { -1 }; // of the steps between the ticks, the one of the ticks of its consist (head)
        std::uint64_t ticked { 0 }; // the step of the table of its last tick
        std::size_t vehicles { 0 }; // in its consist at the last tick (head)
        double pending { 0.0 }; // the time its consist has gone since the last tick [s] (head)
        double time { 0.0 }; // the time the vehicle goes in the tick [s]
        double standingsince { -1.0 }; // the time its consist stands by its forces with its driver not wanting to go since, or -1 (head)
        bool waiting { false }; // its consist went kinematically standing (head)
        double braking { 0.0 }; // what its brakes slow its consist down with [m/s2], 0 or negative, as they release (head)
        bool stopping { false }; // its consist brakes kinematically for a stop which came up too near, till it stands (head)
        bool stood { false }; // its consist stood so, and its driver's valve still brakes (head)
        double handle { 0.0 }; // the position of the driver's brake valve its consist went kinematically standing with (head)
        double independent { 0.0 }; // and of the independent brake (head)
        bool resumed { false }; // its consist went by its forces again, and Update() has yet to bring its pantographs to the wire
        std::optional<double> deadtime; // see KinematicDeadTime()
        double unwatched { 0.0 }; // the time since its wires were looked at [s]
    };
    KinematicState kinematic;
    // physics.lod: the raised pantographs brought to the wire over them, when the consist goes by its forces again
    void resumePantographs();
    // whether the pantograph is raised and whole
    bool pantographUp( int Index ) const;
    // whether the vehicle takes its power from the wire, with a pantograph raised
    bool wirePowered() const;
    // physics.lod: the highest voltage of the wires over the raised pantographs, 0 with no wire
    double wireVoltage() const;
    // whether the air raises the arms of the pantographs and the low voltage lets it
    bool pantographArmsDriven() const;
    // the steps of Update() (vehicle/dynamic/update.cpp)
    // Ahead: the shape of the track taken ahead in this update, see TakeTrackShapeAhead()
    void updateTrackParameters( bool Ahead );
    // the track without rails the vehicle runs off: that of the axle it is tied to (MyTrack, the trailing one in the direction
    // of travel), or the one under either outer axle where the rails are missing (derailment::rails_missing(), a derailer
    // closed); nullptr on the rails
    TTrack const *track_without_rails() const;
    void updateCouplingState();
    void updateTractionVoltage( double dt1 );
    void updateDriver( double dt1 );
    // physics.roadsimple: whether the vehicle may go by the light model of physics/roadmotion.h: a road vehicle going alone, the AI
    // driving it with nobody in it, on the road and whole. checked in every update, after its driver
    bool roadSimpleEligible() const;
    void distributeInductionBraking( double dt1 );
    void switchOffMainsWithoutBattery();
    void moveByPhysics( double moveLength, double dt1 );
    double clatterVolume() const;
    void updateAxleClatter( double dDOMoveLen );
    // the clatter of the axles on the step; false where it isn't followed
    bool followAxleClatter( double dDOMoveLen );
    // the counts of the axles on a change of the rail length under the centre of the vehicle
    void resetAxleCounts();
    // the rails the axles count from, as the vehicle is placed on the Track
    void placeAxleRails( TTrack const &track );
    // sound.clatterinside: how fast the clatter of the vehicle's own wheels fades with the distance heard inside it. As recordings in the
    // cars and at the open window of a coach have it: the second axle of a bogie about 3 dB quieter than the first, the far bogie about 5 dB
    static constexpr float clatterRolloffInside { 0.2f };
    // the volume trim of the clatter heard inside, so that all the axles together are as loud as they were heard before, where the listener is
    void trimClatterInside();
    float clatterTrim { 1.f }; // the last trim passed on to the clatter of the axles
    // forgets where the axles were, when the clatter isn't followed: the next step takes them from where they are then
    void forgetAxlePlaces();
    void applyJointJolt( int axleindex );
    void updateWheelAngles( double dt1 );
    void updateCurrentCollectors( double dt1 );
    void updatePantograph( int i, int activepantographs, double fPantCurrent, double &fCurrent, double dt1 );
    void drawFromWire( TAnimPant &Pantograph, bool const front, double const fPantCurrent, double &fCurrent );
    void updatePantographVoltage( int i, TAnimPant *p, double PantDiff, bool icebreak, double fPantCurrent, double &fCurrent, double dt1 );
    void playPantographContactSounds( VehicleEnd End );
    void updatePantographMotion( int i, TAnimPant *p, double PantDiff, double dt1 );
    void playPantographDropSounds();
    void playPantographDropSounds( VehicleEnd End );
    void updateWipers( double dt1 );
    void updateMirrors( double dt1 );
public:
    bool FastUpdate(double dt);
    void Move(double fDistance);
    void FastMove(double fDistance);
    // the vehicle's part of a simulation snapshot (simulation/simulationsnapshotvehicle.cpp): its place, consist, physics and
    // what else it keeps, written to an entry of the snapshot
    void snapshot_save( simulation::snapshot::record &Entry ) const;
    // what the vehicle is, for a snapshot: the folder and the name of its definition, "dynamic/pkp/sm42_v1/6d"
    std::string snapshot_type() const;
    // puts the vehicle where the entry has it, or takes it out of the simulation if it was gone by then. returns: false if it can't be done
    // (a track which isn't there, or a place more than a metre from the one in the world the entry gives); the vehicle stays where the scenery put it then
    bool snapshot_place( simulation::snapshot::record const &Entry );
    // sets the rest of the vehicle as the entry has it; after the vehicles are placed and coupled
    void snapshot_load( simulation::snapshot::record const &Entry );
    // physics.derailment new, the vehicle off the track (vehicle/derailmotion.h): the offset of its body from the axis of
    // the track at the place nearest to it, to the left of its front positive [m]; 0 while it's on the track
    double off_track_offset() const;
    // the vehicle derailed since the last look, by any model: what the scenery and the test mode are told, once each
    // time it leaves the rails; nothing otherwise. put back on the rails it's forgotten
    derailment::notice const *new_derailment();
    // whether new_derailment() has anything to do: the vehicle derailed since the last look, or it's back on the rails
    bool DerailmentUntold() const;
    // its derailment while it's off the rails, nothing on them
    derailment::notice const *derailment_notice() const { return m_derailment ? &*m_derailment : nullptr; }
private:
    // what the vehicle keeps of its machinery beside its physics in its entry of a snapshot: the pantographs as they stand,
    // the passengers getting on and off, the rail joints under it, the lights of its compartments
    void snapshot_save_machinery( simulation::snapshot::record &Entry ) const;
    void snapshot_load_machinery( simulation::snapshot::record const &Entry );
    // the axles moved along their tracks by the distance
    void move_axles( double Distance );
    // the axle which sets off the events, the second one in the way of the vehicle, picked again while both are on one track
    void pickEventAxle();
    // the antennas of the train protection moved with the axles. they're kept while the scenery has points of the train
    // protection and the vehicle carries a system of it, placed by the front axle; the one of the cab driven from reads them
    void moveAtpAntennas( double const Distance );
    void placeAtpAntennas();
    void readAtpPoints();
    // the point handed to the train protection of the vehicle. returns: true if it read it
    bool readAtpPoint( TrackPoint const &Point, bool const Along );
    // the radio block centre of the ETCS sends the train what the route ahead allows, every few seconds of a session; in level 1
    // the infill ahead of a signal does, as the train comes to its end of authority
    void updateEtcsRadio();
    // the route ahead of the antenna of the cab driven from, for the track side of the ETCS
    etcstrackside::RouteRequest etcsRouteRequest() const;
    // at the place of the magnet (MagnetLocation) from the ends of the vehicle: by the front (coupler 0), by the rear
    std::array<TTrackFollower, 2> atpAntennas;
    std::array<std::vector<TTrackFollower::Passage>, 2> atpPassages;
    bool atpPlaced { false };
    double etcsRadioNext { 0.0 }; // [s] the time of the simulation of the next message of the radio block centre
    std::string etcsLogged; // the mode and the level of the ETCS the log told of last
    // the vehicle placed on the track by its axles
    void place_by_axles();
    // the vehicle leaves the track: its motion on the ground begun, with the terrain around it
    void begin_off_track();
    // the vehicle off the track moved on the ground, by the distance along its heading, in the time of the frame
    void move_off_track( double Distance );
    // the terrain of the scenery around the vehicle off the track, as far as it may slide, for the ground under it: the
    // one gathered for another vehicle where it covers that, gathered anew where it doesn't
    void gather_off_track_terrain();
    // at rest it keeps only the terrain under it, the rest of what was gathered (shared with others, perhaps) let go
    void crop_off_track_terrain();
    // the bed of the track at the axles, the level direction of the track there, and the side the derailment throws the
    // vehicle to (1 the left of the front, -1 the right, 0 none): out of the curve of the track as designed, into it
    // where a buckle bends the line the other way more (physics/derailment.h); on a straight track out of the turn of
    // the path as it lies, a buckle on it
    derail_motion::formation track_bed() const;
    glm::dvec3 track_front() const;
    // the bogies running forked on the two ways of a switch: the axle leading by the way the vehicle goes, whose track
    // is the line of the bed. none while the axles run on one way, the bed then between them
    TTrackFollower const *forked_leading_axle() const;
    int outward_side() const;
    // the couplings of this vehicle off the track pull the vehicles coupled to it off the rails sideways, over the step
    // of the time [s]
    void pull_neighbours( double Time );
    // the scraping of the vehicle off the track, until it stops, and its state to the log every second
    void update_off_track( double Deltatime );

    std::shared_ptr<derail_motion::mesh_ground const> m_offtrackterrain; // none in a scenery without terrain
    glm::dvec2 m_offtrackmin { 0.0 }; // what the terrain was gathered for
    glm::dvec2 m_offtrackmax { 0.0 };
    bool m_offtrackcropped { false }; // the terrain cut down to the one under it at rest
    derail_motion::site m_offtracksite;
    double m_offtracktime { 0.0 }; // of the frame, for the motion
    double m_offtracklogdue { 0.0 };
    double m_offtracktotal { 0.0 }; // the time off the track [s]
    double m_offtrackgathered { 0.0 }; // the time the terrain was gathered at [s]
    double m_offtrackslowdue { 0.0 }; // till another warning of a slow frame [s]
    double m_offtrackupdatedue { 0.0 }; // and of a slow update
    double m_offtrackaxles { 0.0 }; // the move along the track the axles didn't make yet [m]
    glm::dvec3 m_offtrackfrom { 0.0 }; // where the body was when its move went into the axles last
    bool m_offtrackscraping { false }; // the scraping of the vehicle off the track plays, looped
    // the most triangles of terrain taken around the vehicle off the track
    static constexpr std::size_t off_track_triangles { 400000 };
    bool m_offtrackplaced { false }; // placed off the track: placed on it again once it's back on the rails
    // physics.lod: the kinematic step moved the axles, and PlaceKinematic() has yet to place the vehicle by them; where it was
    // before and the time of the step, for its movement
    bool m_placedue { false };
    glm::dvec3 m_placefrom {};
    double m_placetime { 0.0 };
    ByEnd<derailment::stretch> m_pulledoff; // the distance the coupling of an end pulled the vehicle coupled there over the climbing limit
    derailment::stretch m_struck; // on the rails: the distance a body off the track pushed it sideways over the climbing limit
    std::optional<derailment::notice> m_derailment; // of new_derailment(), while the vehicle is off the rails
    // the model, the axes and the coupling points placed by the motion off the track
    void place_off_track();
public:
    void RenderSounds();
private:
    // the parts of RenderSounds(), by subsystem
    void renderAuxiliarySounds();
    void renderBrakeCylinderSounds( double const brakepressureratio );
    void renderEpBrakeSounds( double const dt );
    void renderEmergencyBrakeSound();
    void renderAirReleaseSounds( double const dt, double const brakepressureratio );
    void renderSlipAndSandSounds();
    double renderBrakeFrictionSounds( double const dt );
    void renderSpringBrakeSounds();
    void renderLoadExchangeSounds();
    void renderDepartureSignalSounds();
    void renderAnnouncementSounds();
    void renderDoorSounds();
    void renderHornSounds();
    void renderRunningNoise( double const brakeforceratio );
    void renderWheelFlatSound();
    void renderCurveSound();
    void renderStartJoltSound();
    void renderPhysicsEventSounds();
    void renderCouplerSounds();
    void renderDerailmentSounds();
public:
    // plays the sounds of the mirrors on the Side, of the occupied cab, starting the Event
    void play_mirror_sounds( VehicleSide const Side, mirror_moves::event const Event );
    inline glm::dvec3 GetPosition() const {
        return vPosition; };
    // converts location from vehicle coordinates frame to world frame
    inline glm::dvec3 GetWorldPosition( glm::dvec3 const &Location ) const {
        return vPosition + glm::dvec3(mMatrix * glm::dvec4(Location, 1.0)); }
    // pobranie współrzędnych czoła
    inline glm::dvec3 HeadPosition() const {
        return vCoulpler[iDirection ^ 1]; };
    // pobranie współrzędnych tyłu
    inline glm::dvec3 RearPosition() const {
        return vCoulpler[iDirection]; };
    inline glm::dvec3 CouplerPosition( VehicleEnd const End ) const {
        return vCoulpler[ End ]; }
    inline glm::dvec3 AxlePositionGet() const {
        return iAxleFirst ?
            Axle1.pPosition :
            Axle0.pPosition; };
    inline double Roll() const {
        return Axle1.GetRoll() + Axle0.GetRoll(); }
    inline glm::dvec3 VectorFront() const {
        return vFront; };
    inline glm::dvec3 VectorUp() const {
        return vUp; };
    inline glm::dvec3 VectorLeft() const {
        return vLeft; };
    inline double const * Matrix() const {
        return glm::value_ptr(mMatrix); };
    inline double * Matrix() {
        return glm::value_ptr(mMatrix); };
    double GetVelocity() const;
    double GetLength() const;
    double GetWidth() const;
    // what the renderer reads of the physics of the vehicle (vehicle/dynamic/lights.cpp), so that it doesn't reach into it
    TDimension const &Dimensions() const;
    double Speed() const; // along the vehicle, signed [m/s]
    int ActiveCab() const; // the cab the vehicle is driven from: 1 the front one, -1 the rear one, 0 none
    int OccupiedCab() const; // the cab the crew is in: 1 the front one, -1 the rear one, 0 none
    float CompartmentLightIntensity() const;
    double CouplerAdapterHeight( VehicleEnd End ) const;
    double CouplerAdapterLength( VehicleEnd End ) const;
    // the shares of the launch velocity and of the opacity of the smoke of the engine's exhaust, from the engine
    void ExhaustScales( float &Velocity, float &Opacity ) const;
    // the low voltage circuits have their power, for the lights
    bool LowVoltagePowered() const;
    // the lights switched on at an end, as the bits of light::
    int LightsSwitchedOn( VehicleEnd End ) const;
    // the factor of the intensity of the headlights by the dimming and the high beam switches (DimHeadlights, HighBeamLights)
    double HeadlightsMultiplier() const;
    // the colour of the headlights, 0..1
    glm::vec3 HeadlightsColor() const;
    double radius() const;
    inline TTrack * GetTrack() {
        return iAxleFirst ? Axle1.GetTrack() : Axle0.GetTrack(); };

    // McZapkie-260202
    void LoadMMediaFile(std::string const &TypeName, std::string const &ReplacableSkin);
    // the parts of LoadMMediaFile (vehicle/dynamic/mmd.cpp): the sections of the .mmd file, their groups of keywords and the end of loading
private:
    // the steps of Init()
    void setStartingBrakes( bool const driveractive, int const Cab, bool const manned, double const fVel );
    void wearBrakes();
    void readBrakeParameters( std::string const &ActPar );
    void readWheelParameters( std::string ActPar );
    void readTemperatureParameters( std::string ActPar );
    void readLoadParameters( std::string ActPar );
    void readParameters( std::string MoreParams );
    void placeOnRoad( TTrack const *Track, bool const driveractive, double &fDist );
    void findCouplingsAndLights();
    void findInteriorSections();
    void findBuffers();
    bool loadDefinition( std::string const &BaseDir, std::string const &Type_Name );
    void findSections();
    void placeAxleSounds( TTrack const &Track, bool const Reversed, double const Dist );
    void placeAxles( TTrack *Track, double const Dist );
    void findBogiesAndVariants();
    void loadModelsSection( cParser &parser, std::string &token, std::string &asAnimName, std::string const &asFileName, std::string const &ReplacableSkin );
    void loadModelsKeyword( cParser &parser, std::string &token, std::string &asAnimName, std::string const &asFileName );
    bool loadModelsGeneralKeyword( cParser &parser, std::string &token, std::string &asAnimName );
    bool loadModelsWheelKeyword( cParser &parser, std::string &token, std::string &asAnimName );
    bool loadModelsPantographLowerKeyword( cParser &parser, std::string &token, std::string &asAnimName, std::string const &asFileName );
    bool loadModelsPantographUpperKeyword( cParser &parser, std::string &token, std::string &asAnimName, std::string const &asFileName );
    bool loadModelsPantographClipKeyword( cParser &parser, std::string_view token, std::string const &fileName );
    bool loadModelsLinkageKeyword( cParser &parser, std::string &token, std::string &asAnimName, std::string const &asFileName );
    bool loadModelsDoorKeyword( cParser &parser, std::string &token, std::string &asAnimName, std::string const &asFileName );
    void loadModelsMirrorWiperKeyword( cParser &parser, std::string &token, std::string &asAnimName );
    // what the keywords of the models: and locations: sections read
    void loadAnimationCounts( cParser &parser );
    void loadLowPolyInterior( cParser &parser );
    void loadAttachments( cParser &parser, std::string &token );
    void loadLoadModels( cParser &parser, std::string &token );
    void loadFirstLowerArms( cParser &parser, std::string &token, std::string &asAnimName, std::string const &asFileName );
    void measurePantograph( TSubModel *sm, TAnimPant &Pantograph ) const;
    void loadSecondLowerArms( cParser &parser, std::string &token, std::string &asAnimName, std::string const &asFileName );
    void findPantographParts( int const Part, std::string_view const Prefix, std::string &asAnimName, std::string const &asFileName );
    void bindPantographs();
    void loadPantographFactors( cParser &parser );
    void loadAnimatedDoors( cParser &parser, std::string &token, std::string &asAnimName );
    void loadDoorWing( cParser &parser, std::string const &asFileName );
    void loadAnimatedDoorSteps( cParser &parser, std::string &token, std::string &asAnimName );
    void loadDoorLocations( cParser &parser, std::string &token );
    void loadMirrorLocations( cParser &parser, std::string &token );
    void loadMotorLocations( cParser &parser, std::string &token );
    void loadBogieLocations( cParser &parser, std::string &token );
    void loadWiperPrefix( cParser &parser, std::string &token, std::string &asAnimName );
    void loadWiperNames( cParser &parser, std::string &token );
    void fitWipers();
    void bindWiperArm( int wiper, std::array<std::string, 3> const &names );
    void loadSoundsSection( cParser &parser, std::string &token );
    void loadSoundsKeyword( cParser &parser, std::string &token );
    bool loadSoundsEngineKeyword( cParser &parser, std::string &token );
    bool loadSoundsMotorKeyword( cParser &parser, std::string_view token );
    bool loadSoundsBrakeKeyword( cParser &parser, std::string_view token );
    bool loadSoundsDeviceKeyword( cParser &parser, std::string_view token );
    bool loadSoundsDoorKeyword( cParser &parser, std::string_view token );
    bool loadSoundsOtherKeyword( cParser &parser, std::string_view token );
    void loadSoundsAnnouncementKeyword( cParser &parser, std::string &token );
    void loadLocationsSection( cParser &parser, std::string &token );
    void loadInternalDataSection( cParser &parser, std::string &token );
    // cabplaces: what the section says of the cabs 1 and 2, for the driver figures
    void loadInternalDataKeyword( cParser &parser, std::string &token, std::array<driver_figure::cab_place, 2> &cabplaces );
    bool loadInternalDataDeviceKeyword( cParser &parser, std::string &token, std::array<driver_figure::cab_place, 2> &cabplaces );
    bool loadInternalDataCouplerKeyword( cParser &parser, std::string_view token );
    bool loadInternalDataBufferKeyword( cParser &parser, std::string_view token );
    void loadInternalDataCabKeyword( cParser &parser, std::string_view token, std::array<driver_figure::cab_place, 2> &cabplaces );
    void finishLoadingMMediaFile( std::string const &asFileName, std::string_view const ReplacableSkin );
    void assignDefaultMMediaSounds();
    void initMMediaModels();
    void positionMMediaSoundEmitters();
public:
    TModel3d *LoadMMediaFile_mdload( std::string const &Name ) const;

    inline double ABuGetDirection() const { // ABu.
        return Axle1.GetTrack() == MyTrack ? Axle1.GetDirection() : Axle0.GetDirection(); };
    // zwraca kierunek pojazdu na torze z aktywną osą
    inline double RaDirectionGet() const {
        return iAxleFirst ?
            Axle1.GetDirection() :
            Axle0.GetDirection(); };
    // zwraca przesunięcie wózka względem Point1 toru z aktywną osią
    inline double RaTranslationGet() const {
        return iAxleFirst ?
            Axle1.GetTranslation() :
            Axle0.GetTranslation(); };
    // zwraca tor z aktywną osią
    inline TTrack const * RaTrackGet() const {
        return iAxleFirst ?
            Axle1.GetTrack() :
            Axle0.GetTrack(); };

    void couple( VehicleEnd const Side );
    int uncouple( VehicleEnd const Side );
    bool attach_coupler_adapter( VehicleEnd const Side, bool const Enforce = false );
    bool remove_coupler_adapter( VehicleEnd const Side );
    void RadioStop();
	void Damage(char flag);
	void pants_up();
    void SetLights();
    void SetLightDimmings();
    void RaLightsSet(int head, int rear);
    int LightList( VehicleEnd const Side ) const { return iInventory[ Side ]; }
    // the hold of the editor on parts of the vehicle (the EU07M model window): the lamps, the coupler hooks and the hoses shown in
    // a state of its choice, and the pantographs held up or down, whatever the vehicle does with them. nothing is held at first
    enum class part_hold : std::uint8_t { none, off, on, xon };
    enum class pantograph_hold : std::uint8_t { none, down, up };
    static constexpr std::size_t held_part_total{ 26 };
    // the name of the part, as its submodels are named in the model (headlamp11 for headlamp11_on and the like)
    static char const *held_part_name( std::size_t Part );
    // whether the model of the vehicle has the part
    bool held_part_present( std::size_t Part ) const;
    part_hold held_part( std::size_t Part ) const { return m_heldparts[ Part ]; }
    void hold_part( std::size_t Part, part_hold Hold ) { m_heldparts[ Part ] = Hold; }
    // the part the submodel is, or is in; held_part_total when it's none of them
    std::size_t part_of( TSubModel const *Submodel ) const;
    // the parts of the body its lamps show when lit: the head lamps, the high beams, the head signals and the end signals (the editor
    // hangs light sources on them)
    void LampParts( std::vector<TSubModel const *> &Parts ) const;
    int pantograph_count() const;
    pantograph_hold held_pantograph( int Pantograph ) const { return m_heldpantographs[ Pantograph ]; }
    // held up or down, the pantograph goes there at its own pace, to the wire above it if there's one
    void hold_pantograph( int Pantograph, pantograph_hold Hold );
    // moves the held pantographs on by the time, where the simulation stands still (the editor)
    void step_held_pantographs( double Timedelta );
    // the pantograph the submodel is an arm of, or is in; -1 when it's none
    int pantograph_of( TSubModel const *Submodel ) const;
    // every hold let go of: the parts and the pantographs are the vehicle's own again (the editor closed, another vehicle picked)
    void release_holds();
    // the parts of the models of the vehicle (its body, its cab) the editor shows moving, set after the animations of the vehicle
    // each time it's drawn (ABuLittleUpdate())
    part_poses &EditorPoses() { return editorPoses; }
    // the same set on the cab model when it's drawn (Render_cab()): the cab is drawn apart from the vehicle, after the gauges of the
    // cab have set its levers
    void ApplyEditorPoses() const { editorPoses.Apply(); }
  private:
    mutable part_poses editorPoses; // see EditorPoses(); changed by the drawing, which sees the vehicle const // NOSONAR: set and read on the thread drawing alone, as the animations of the vehicle are
    struct held_part_entry {
        char const *name;
        AirCoupler TDynamicObject::*part;
    };
    static std::array<held_part_entry, held_part_total> const &held_part_table();
    // the parts held by the editor shown as it holds them, after the vehicle has set them; true when any is held
    bool apply_held_parts();
    static void move_pantograph( TAnimPant &Pantograph, bool Up, double Timedelta );
    std::array<part_hold, held_part_total> m_heldparts {};
    std::array<pantograph_hold, 2> m_heldpantographs {};
    std::uint32_t m_drawkey { 0 }; // own_draw_key() of the name, set with it in Init()
  public:
    bool has_signal_pc1_on() const;
    bool has_signal_pc2_on() const;
    bool has_signal_pc5_on() const;
    bool has_signal_on( VehicleEnd const Side, int const Pattern ) const;
    void set_cab_lights( int const Cab, float const Level );
    TDynamicObject * FirstFind(int &coupler_nr, CouplingSet cf = Coupling::coupler);
    float GetEPP(); // wyliczanie sredniego cisnienia w PG
    int DirectionSet(int d); // ustawienie kierunku w składzie
    // odczyt kierunku w składzie; returns 1 if true, -1 otherwise
    int DirectionGet() const {
        return iDirection + iDirection - 1; };
    int DettachStatus(int dir);
    int Dettach(int dir);
    // the vehicle coupled at the end dir with any of the couplings given, whatever the order of the consist; dir becomes the end
    // of that one to go on out of
    TDynamicObject * Neighbour(int &dir, CouplingSet couplings = CouplingSet::All());
    // updates potential collision sources
    void update_neighbours();
    // physics.bufferstops: finds the buffer stops ahead of the ends of the vehicle, past the neighbours there, and tells
    // the scenery of a hit of the frame before (vehicle/dynamic/bufferstop.cpp)
    void update_track_ends();
    // whether it has a hit of the frame before to tell the scenery of
    bool HasTrackEndNotice() const;
    // the stops ahead of its ends alone, without telling of anything: it reads the tracks and changes the vehicle only
    void FindTrackEnds();
    // physics.derailment new: the vehicle and the other one, one of them off the track, are in line, close enough
    // across to run into each other
    bool in_line_with( TDynamicObject const &Other ) const;
    // physics.collisions new: on a switch the vehicle and the other one, on two ways of it, are beside each other, not
    // one ahead of the other (vehicle/flankcontact.h, flank::PassesBy())
    bool passes_by( TDynamicObject const &Other, int const Path, int const OtherPath ) const;
    // locates potential collision source within specified range, scanning its route in specified direction. InLine:
    // physics.derailment new, the scan goes on past a vehicle off the track beside the line (or beside this one off it)
    auto find_vehicle( int const Direction, double const Range, bool const InLine = false ) const -> std::tuple<TDynamicObject *, int, double, bool>;
    // the AI of a road vehicle at the level crossings of the road collisions (vehicle/crossingyield.h): how far [m] its end at
    // the coupler Direction is short of the room of the rails at the nearest crossing on its way within Range that a train keeps
    // closed, less than 0 when it is already in it. none where there is no such crossing, or without the road collisions acting
    // (physics.collisions new, physics.collisions.road) or with physics.collisions.road.yield no
    std::optional<double> FindClosedCrossing( int const Direction, double const Range ) const;
    // locates potential vehicle connected with specific coupling type and satisfying supplied predicate
    template <typename Predicate_>
    auto find_vehicle( CouplingSet const couplings, Predicate_ const Predicate ) -> TDynamicObject *;
    TDynamicObject * FindPowered();
    TDynamicObject * FindPantographCarrier();
    template <typename UnaryFunction_>
    void for_each( CouplingSet const couplings, UnaryFunction_ const Function );
    // zapytanie do AI, po którym segmencie skrzyżowania jechać
    int RouteWish(TTrack const *tr) const;
    // whether the vehicle, on the fork of a lane beside a bay for the buses or heading for it, turns into the bay
    bool TakesBay( TTrack const &Fork ) const;
    void DestinationSet(std::string const &to, std::string const &numer);
    // blanks electronic destination sign at the end of the service; physical signs stay until changed
    void DestinationClear();
    material_handle DestinationFind( std::string Destination ) const;
    // the name of a generated destination sign texture: the script, the timetable, the instancing and the parameters
    std::string destination_request( std::string const &Script, std::string const &Instancing, std::string const &Parameters ) const;
    // the script sign of the vehicle the game can run: the Lua one, else the WebAssembly one; nullptr for none
    script_screens::screen_config const *script_destination( script_language &Language ) const;
    // makes the destination sign a script screen, when the vehicle has one the game can run. returns true when it did
    bool destination_set_script( std::string_view Numer );
    // draws a texture named make:<script>.lua?<parameters> (or .wasm) once with its script; nullptr for other textures
    std::shared_ptr<script_screen> draw_script_texture( std::string const &Name, material_handle Material ) const;
    void OverheadTrack(float o);
    glm::dvec3 get_future_movement() const;
    // the vehicle drawn Movement metres from where it was drawn in the frame before (physics.fixedstep, simulation/renderposes.h): the
    // movement the velocities of the frame take, for the motion blur and the temporal anti-aliasing
    void SetDrawnMovement(glm::dvec3 const &Movement);
	void move_set(double distance);
    // playes specified announcement, potentially preceding it with a chime
    void announce( announcement_t const Announcement, bool const Chime = true );
    // returns soundproofing for specified sound type and listener location
    float soundproofing( int const Placement, int const Listener ) const {
        return m_soundproofing[ Placement - 1 ][ Listener + 1 ]; }

    // the blending of the ED and EP brakes of the consist this vehicle leads, with induction motors
    physics::ConsistBrakeBlending brakeBlending;
    // the state of each pantograph the sounds last followed, up or down
    ByEnd<bool> m_pantographsoundstate{ false, false };

// vehicle shaking calculations
// TBD, GE#628: make an object out of it
// methods
    // iskrzenie pantografu Index (łuk i iskry przy styku z przewodem), wołane z pętli pantografów
    void pantograph_arcing( TAnimPant &Pantograph, int const Index, double const Difference, bool const Icebreak, double const Current, double const Timedelta );
    void update_shake( double const Timedelta );
    std::pair<double, double> shake_angles() const;
// members
    struct baseshake_config {
        glm::vec3 angle_scale { 0.05, 0.0, 0.1 }; // roll, yaw, pitch
		glm::vec3 jolt_scale{0.2, 0.2, 0.1};
        double jolt_limit { 2.0f };
    };
    baseshake_config BaseShake;
    struct engineshake_config {
        float scale { 2.f };
        float fadein_offset { 1.5f }; // 90 rpm
        float fadein_factor { 0.3f };
        float fadeout_offset { 10.f }; // 600 rpm
        float fadeout_factor { 0.5f };
    };
    engineshake_config EngineShake;
    struct huntingshake_config {
        float scale { 1.f };
        float frequency { 1.f };
        float fadein_begin { 0.f }; // effect start speed in km/h
        float fadein_end { 0.f }; // full effect speed in km/h
    };
    huntingshake_config HuntingShake;
    float HuntingAngle { 0.f }; // crude approximation of hunting oscillation; current angle of sine wave
    bool IsHunting { false };
    TSpring ShakeSpring;
    struct shake_state {
		glm::dvec3 velocity{}; // current shaking vector
		glm::dvec3 offset{}; // overall shake-driven offset from base position
    };
    shake_state ShakeState;
    shake_state ShakeStateBefore; // the state before the last step of update_shake
    // the shake between the last two steps of update_shake: 0 the state before the last step, 1 the state after it.
    // the steps are fixed and the frames aren't, so the camera takes the state at its own moment between the two
    shake_state shake_between( double const Fraction ) const;
    std::pair<double, double> shake_angles( shake_state const &State ) const;

	glm::dvec3 modelShake { 0, 0, 0 };
};



class flank_zones; // vehicle/dynamic/flankzones.h
class RoadZones; // vehicle/dynamic/roadzones.h
struct LevelCrossing; // vehicle/dynamic/roadzones.h
namespace roadcontact {
struct Share; // vehicle/roadcontact.h
}

class vehicle_table : public basic_table<TDynamicObject> {

public:
    // legacy method, calculates changes in simulation state over specified time
    void
        update( double dt, int iter );
    // legacy method, checks for presence and height of traction wire for specified vehicle
    void
        update_traction( TDynamicObject *Vehicle ) const;
    // the steps of the physics of update() on up to Threads threads, see the definition. false: they can't be split, nothing done
    bool
        update_steps_parallel( double const Deltatime, int const Iterationcount, std::vector<std::uint8_t> const &Coarse, std::size_t const Threads );
    void
        share_groups();
    void
        update_group( std::vector<std::uint32_t> const &Members, double const Deltatime, int const Iterationcount, std::vector<std::uint8_t> const &Coarse, std::uint32_t const Seed );
    // the update of the vehicles in its stages, the movement of the physics on the threads (physics.parallelupdate), see the definition
    void
        update_staged( double const Deltatime, double const Totaltime, std::vector<std::uint8_t> const &Coarse, bool const Timed );
    // legacy method, sends list of vehicles over network
    void
        DynamicList( bool const Onlycontrolled = false ) const;
    // records the odometer states of the vehicles and saves them for the next sessions
    void
        save_odometers();
    // physics.derailment new: the terrain gathered for a vehicle off the track which covers the rectangle from Min to Max
    // (x, z), shared by the vehicles which slide over it; none where no vehicle has one. it lives as long as one of them
    // keeps it
    std::shared_ptr<derail_motion::mesh_ground const>
        off_track_terrain( glm::dvec2 const &Min, glm::dvec2 const &Max );
    void
        share_off_track_terrain( std::shared_ptr<derail_motion::mesh_ground const> const &Terrain );
    // the positions of the vehicles by their places in the table, as the last update left them: for what picks the vehicles by
    // where they are without reading each of them. a vehicle moved outside the update is seen there after the next update
    std::vector<glm::dvec3> const &
        positions() const { return m_positions; }
    // physics.collisions new: the fouling zones and the flank contacts going on of update_flank_contacts(), for the snapshots
    // (simulation/simulationsnapshot.h, flank_contact). none before the first update looked for them; the one which isn't
    // const makes them, without the zones, which the next update builds
    flank_zones const *
        flank_state() const { return m_flankzones.get(); }
    flank_zones &
        flank_state();
    // the editor changed the rail tracks in place (moved, reshaped, connected or retired one): the fouling zones of the flank
    // contacts and the crossing zones of the road collisions are made anew at the next update
    void
        tracks_changed() const;
    // the level crossings of the road collisions, none before the first update made them or without the road collisions
    RoadZones const *
        CrossingZones() const;
    // whether the rail vehicles near the level crossing keep it closed to the road traffic (crossing_yield::Closed()): looked at
    // again at most once a second of the simulation, for the drivers of the cars, which are updated one after another
    bool
        CrossingClosed( LevelCrossing const &Crossing ) const;
    // for a simulation snapshot: what CrossingClosed() found and still goes by, at the crossing with that point. without it a
    // driver of the loaded simulation looks at another moment than the one of the run which went on, and stops or goes later
    struct CrossingFinding {
        glm::dvec3 point { 0.0 };
        double checkedAt { 0.0 }; // [s] by Timer::GetTime()
        bool closed { false };
    };
    std::vector<CrossingFinding>
        CrossingFindings() const;
    // returns: false if no crossing is there
    bool
        RestoreCrossingFinding( CrossingFinding const &Finding );
    // a test run without the assets: the frames of the engines of the vehicles' draws count from the start of the test
    void
        restart_draws() { m_drawframe = 0; }

private:
    // what the loops of update() and update_steps_parallel() over all the vehicles go by, of each vehicle by its place in
    // the table: taken on the threads of worker_pool along with the neighbours, so that those loops read a short array in
    // place of the objects of a thousand vehicles. read where they were read before, with nothing changing them between
    struct vehicle_facts {
        static constexpr std::uint32_t nowhere { std::numeric_limits<std::uint32_t>::max() }; // no vehicle at that end
        static constexpr std::uint32_t unseen { nowhere - 1 }; // coupled with one it doesn't see next to it, or one not in the table
        std::array<std::uint32_t, 2> neighbours { nowhere, nowhere }; // the places of the vehicles at its ends
        bool active { false }; // its physics on, or the user in it
        bool loading { false }; // exchanging its load, or about to by a command waiting
        bool stopnotice { false }; // physics.parallelchecks: a hit on a buffer stop to tell the scenery of
    };

    // maintenance; removes from tracks consists with vehicles marked as disabled
    bool
        erase_disabled();
    // the constants of the physics of the vehicles, the vehicles next to them and then their facts, on the threads of worker_pool
    void
        update_neighbours_and_facts( std::vector<std::uint8_t> const &Coarse );
    // the facts of the vehicle at Index in the table, once the places of all of them are set
    void
        take_facts( std::size_t const Index );
    // the facts of all the vehicles but those left alone in Coarse (physics.lod), on the threads of worker_pool
    void
        take_all_facts( std::vector<std::uint8_t> const &Coarse );
    // the groups of the vehicles which act on nothing outside them, from vehicle_facts. false: they can't be made, see the definition
    bool
        make_groups( std::vector<std::uint8_t> const &Coarse );
    // the shapes of the track under the vehicles of update_staged(), taken ahead of its stage before the movement on the threads
    void
        take_track_shapes_ahead( std::vector<std::uint8_t> const &Coarse );
    // the movement of the physics of update_staged(), by the groups on the threads of worker_pool
    void
        update_movement( double const Deltatime, double const Totaltime, std::vector<std::uint8_t> const &Coarse );
    // the moves along the tracks which touch the vehicle alone, made ahead for the members of a group in update_movement()
    void
        move_ahead( std::vector<std::uint32_t> const &Members );
    // the time of the vehicle at Index in update_staged(), null when it isn't timed
    float *
        update_time( std::size_t const Index );
    // working space of update_steps_parallel() and update_staged(), kept between the updates: the groups of the vehicles (joined
    // by union find), the group of each root, the groups done on the threads and in the main thread, the groups with a vehicle
    // to move, the stage of the update of each vehicle and its time in all the stages in milliseconds (when timed)
    std::vector<std::uint32_t> m_groupparent;
    std::vector<std::uint32_t> m_groupof;
    std::vector<std::vector<std::uint32_t>> m_groups;
    std::size_t m_groupcount { 0 };
    std::vector<std::uint32_t> m_movinggroups;
    std::vector<TDynamicObject::UpdateStage> m_stages;
    std::vector<TDynamicObject::TrackMove> m_trackmoves; // what the move along the tracks of each vehicle touches, see move_ahead()
    std::vector<float> m_updatetimes;
    std::vector<std::uint32_t> m_threadgroups;
    std::vector<std::uint32_t> m_maingroups;
    std::vector<vehicle_facts> m_facts; // by the place of the vehicle in the table, refilled at each update()

    // marks the vehicles the physical coupler model covers (couplerphysics yes in eu07.ini): the player's train and
    // the trains it closes in on
    void
        update_coupler_physics() const;
    // physics.lod: marks in Coarse the vehicles of the consists far from everyone, which go kinematically: 2 those of the consists
    // which have their tick in this update, and get their speed for the time since the last one; 3 the others, left alone
    void
        updateKinematicConsists( double const Deltatime, std::vector<std::uint8_t> &Coarse );
    // what the tick of a consist decides, worked out on the threads of worker_pool (decideKinematicConsist(), which changes
    // nothing) and done after all of them, in the order of the drivers (updateKinematicConsist())
    struct KinematicDecision {
        TDynamicObject *head { nullptr };
        TController const *controller { nullptr };
        std::vector<TDynamicObject *> train;
        physics::Vehicle *occupied { nullptr }; // the vehicle the driver sits in
        double standingsince { -1.0 };
        bool ending { false }; // the driver no longer leads the consist kinematically: its last tick
        bool stopping { false }; // braking kinematically for a stop which came up too near, till the consist stands
        bool stood { false }; // standing after it, the driver's valve still braking
        bool eligible { false };
        double time { 0.0 }; // the time the consist goes in the tick [s]
        double braking { 0.0 };
        double speed { 0.0 };
        double acceleration { 0.0 };
        // the places of the vehicles of the train, and whether its couplings join none but them, so that the ticks applied at
        // once touch none of the vehicles of each other
        std::vector<std::uint32_t> places;
        bool separate { false };
    };
    KinematicDecision
        decideKinematicConsist( TDynamicObject &Head, TController const &Driver, bool const Enabled, std::vector<glm::dvec3> const &Observers, double const Deltatime ) const;
    void
        updateKinematicConsist( KinematicDecision const &Decision );
    void
        findKinematicDrivers();
    void
        queueKinematicTick( TDynamicObject &Vehicle, bool Enabled, double Deltatime );
    void
        markKinematicVehicles( std::vector<std::uint8_t> &Coarse );
    std::vector<KinematicDecision> m_kinematicdecisions; // of the ticks of a step, kept for the memory
    // the vehicles of the ticks of the update placed by their axles after the steps of all of them, see
    // TDynamicObject::PlaceKinematic()
    void
        placeKinematicVehicles();
    std::vector<std::uint32_t> m_placed; // the places of the vehicles of the ticks of the update
    std::vector<std::uint8_t> m_forked; // of each of them, whether it runs onto a switch forked
    std::uint64_t m_kinematicstep { 0 }; // the steps of updateKinematicConsists()
    int m_kinematicphases { 0 }; // the phases given out to the consists, for the next one
    unsigned int m_kinematiccount { 0 }; // the vehicles going kinematically after the last step
    // gives the vehicles added to the table since the last update their places (TDynamicObject::m_tableindex) and room in the
    // arrays kept by the places. the table only grows, a vehicle keeps its place
    void
        indexNewVehicles();
    std::size_t m_indexed { 0 }; // the vehicles given their places
    // physics.lod, by the places of the vehicles: the step of the last tick of each and whether it goes kinematically, as in
    // TDynamicObject::kinematic, so that the updates go past the vehicles left alone without reading them
    std::vector<std::uint64_t> m_kinematicticked;
    std::vector<std::uint8_t> m_kinematicactive;
    std::vector<std::uint64_t> m_kinematicapplied; // the step whose tick touched each vehicle, to find the trains which share one
    // whether the ticks of the step touch none of the vehicles of each other, so that they are applied at once
    bool
        kinematicTicksSeparate();
    // the places of the vehicles with a driver, gathered anew every kinematic period and when vehicles come
    std::vector<std::uint32_t> m_kinematicdrivers;
    int m_kinematicdriversdue { 0 }; // the steps till they are gathered anew
    // the air exchange through the brake and main reservoir hoses of the vehicles which stepped their physics, after all of them did.
    // Coarse: as in update()
    void
        update_brake_pipes( double const Deltatime, std::vector<std::uint8_t> const &Coarse );
    // an update of the table, with its marks of the vehicles (vehicle/dynamic/vehicletable.cpp)
    struct update_frame;
    // the parts of update()
    void
        mark_vehicles( update_frame const &Frame, bool const Roadlod );
    void
        count_kinematic_drivers() const;
    void
        update_tractions( std::vector<std::uint8_t> const &Coarse );
    std::size_t
        count_steps( std::vector<std::uint8_t> const &Coarse, int const Steps ) const;
    void
        update_steps_in_order( update_frame const &Frame );
    void
        update_in_order( update_frame const &Frame );
    // the vehicle goes into m_brakepipes if its step of the physics left the air of its hoses to exchange
    void
        collect_brake_pipes( TDynamicObject const *Vehicle );
    // the exchange of update_brake_pipes() for the vehicles in m_brakepipes
    void
        exchange_brake_pipes( double const Deltatime );
    // the vehicles which derailed in the update, after all of them moved: told to the scenery and the test mode
    void
        report_derailments( std::vector<std::uint8_t> const &Coarse );
    // the buffer stops ahead of the ends of the vehicles (TDynamicObject::update_track_ends())
    void
        updateTrackEnds( std::vector<std::uint8_t> const &Coarse );
    std::vector<std::uint32_t> m_flagged; // the places of the vehicles a check of physics.parallelchecks found, kept for the memory
    std::vector<glm::dvec3> m_positions; // of positions()
    // physics.derailment new: the bodies of the vehicles off the track and those near them run into each other instead
    // of into one another: the impulses of the hits, the bodies moved apart, a vehicle on the rails pushed off them;
    // what the bodies overlap by goes to the log every second
    void
        update_off_track_contacts( double const Deltatime );
    // physics.collisions new: the bodies of the vehicles on the rails at the switches, up to their fouling points, run into
    // each other from the side (vehicle/flankcontact.h): the force of the contact along their rails and across them, the
    // wheels of a vehicle pushed over the rail off it. looked at only for a vehicle moving with an axle in a fouling zone
    // with physics.collisions monitor the log tells of the contacts and they don't act; with physics.trackcheck the vehicles
    // standing foul of a switch at the start go to the log, whatever the collisions
    void
        update_flank_contacts( double const Deltatime );
    // the fouling zones, made if they aren't, or made anew if the tracks changed
    void
        prepare_flank_zones();
    // physics.trackcheck: the vehicles with a corner of the body in the room of the other way of a switch, closer to its axis
    // than half the spacing of the axes at the fouling point (trackcheck: <vehicle>: stands foul of the switch ...)
    void
        log_foul_vehicles() const;
    // the vehicle and those on the other way of the switch of a zone it is in, added to Pairs: the pairs of update_flank_contacts()
    void
        gather_flank_pairs( TDynamicObject *Vehicle, std::vector<std::pair<TDynamicObject *, TDynamicObject *>> &Pairs ) const;
    // one pair of them in the update; not Acting (physics.collisions monitor) the log tells of it only
    void
        flank_contact( TDynamicObject &First, TDynamicObject &Second, double const Deltatime, bool const Acting ) const;
    // physics.collisions.road: the road vehicles and the trains meet at the level crossings, the road vehicles at the junctions
    // (vehicle/roadcontact.h): looked at only for a vehicle moving with an axle on a track of a crossing zone
    // (vehicle/dynamic/roadzones.h). the zones are made at the first update, and again when the tracks changed
    void
        makeRoadZones();
    void
        updateRoadContacts( double const deltaTime );
    // the vehicle and those on the tracks of the zones it is in, added to pairs: the pairs of updateRoadContacts()
    void
        gatherRoadPairs( TDynamicObject *vehicle, std::vector<std::pair<TDynamicObject *, TDynamicObject *>> &pairs ) const;
    // one pair of them in the update; not Acting (physics.collisions monitor) the log tells of it only
    void
        roadContact( TDynamicObject &first, TDynamicObject &second, bool const acting );
    static void
        pushOnRails( TDynamicObject const &Vehicle, derail_motion::contact_body const &Body, TDynamicObject &Other, derail_motion::contact_body const &Otherbody, glm::dvec3 const &Impulse, derail_motion::contact const &Hit, double const Deltatime );
    static void
        offTrackContact( TDynamicObject &vehicle, derail_motion::footprint const &print, TDynamicObject &other, double const Deltatime, std::pair<double, std::string> &deepest );
    void
        log_overlaps( double const Deltatime, double const deepest, std::string_view const deepestpair, bool const resting );
    static void
        pushOffTrack( TDynamicObject &vehicle, std::pair<glm::dvec3, double> const &change, bool const struck, glm::dvec3 const &shift, bool const shifted );
    // a contact of update_off_track_contacts() of a vehicle off the track with a road vehicle on its lane
    // (vehicle_dynamic::RoadWreckMeets()), the footprints in the plan: the hit by the rules of the road collisions, not by those
    // of a vehicle on the rails, the road vehicle a wreck as it would be on its lane; then the one off the track moved out
    static void
        roadWreckContact( TDynamicObject &loose, derail_motion::footprint const &loosePrint, TDynamicObject &car, derail_motion::footprint const &carPrint, derail_motion::contact const &hit );
    // the share of a road hit the vehicle takes; a wreck leaves its lane thrown by the hit, which the motion off the track
    // (vehicle/derailmotion.h) takes on
    static void
        takeRoadShare( TDynamicObject &vehicle, roadcontact::Share const &share, std::string_view const why );

    double m_odometersavetimer { 0.0 }; // simulation time since the odometers were last saved
    // the most the bodies overlapped by, of the vehicles of update_off_track_contacts(), since it was logged last [m], and
    // which ones; till the next line in the log [s]; once all of them came to rest it is logged no more
    double m_overlapmost { 0.0 };
    std::string m_overlappair;
    double m_overlapdue { 1.0 };
    bool m_overlaplogged { false };
    std::vector<physics::Vehicle *> m_brakepipes; // the vehicles of update_brake_pipes(), kept for the memory
    // a test run without the assets (test.noassets), and world.regions (global_settings::own_draws()): each vehicle, or group of the
    // steps of the physics, draws from an engine seeded by the frame and its name, not by the run's engine, so the trains draw the same
    // whatever else the scenery has (the road vehicles, the vehicles of the regions not loaded)
    bool m_owndraws { false };
    std::uint64_t m_drawframe { 0 }; // the frame of the update, for the seeds of the engines
    // the trains of the hoses of m_brakepipes, which change seldom: kept from one step to the next while they stay
    physics::hose_trains_cache m_hosetrains;
    std::vector<std::weak_ptr<derail_motion::mesh_ground const>> m_offtrackterrains; // of off_track_terrain()
    // the fouling zones of the switches and the contacts going on, of update_flank_contacts(); the pairs of an update
    std::shared_ptr<flank_zones> m_flankzones;
    std::vector<std::pair<TDynamicObject *, TDynamicObject *>> m_flankpairs;
    bool m_foulchecked { false }; // the vehicles standing foul went to the log (physics.trackcheck)
    // the crossing zones of updateRoadContacts(); the pairs of an update
    std::shared_ptr<RoadZones> roadZones;
    std::vector<std::pair<TDynamicObject *, TDynamicObject *>> roadPairs;
    // two vehicles in a road contact: what the log tells when they part
    struct RoadMeeting {
        std::string names; // "<first> and <second>"
        double depth { 0.0 }; // the most they overlapped by [m]
        bool seen { false }; // in the contact in this update
    };
    // by the pair, the places of the vehicles in the table, the earlier first: told in the same order in every run
    std::map<std::pair<std::uint32_t, std::uint32_t>, RoadMeeting> roadMeetings;
};


template <typename Predicate_>
auto
TDynamicObject::find_vehicle( CouplingSet const couplings, Predicate_ const Predicate ) -> TDynamicObject * {

    // first towards the rear, then in the other direction. by the couplers, as it's also asked of vehicles just coupled, which
    // don't have a common order yet
    return consist_walk::Find(
        this, iDirection,
        [ couplings ]( TDynamicObject *vehicle, int &end ) {
            return vehicle->Neighbour( end, couplings ); },
        Predicate );
}

template <typename UnaryFunction_>
void
TDynamicObject::for_each( CouplingSet const couplings, UnaryFunction_ const Function ) {

    // in the order of find_vehicle(), stopping at none
    find_vehicle( couplings, [ &Function ]( TDynamicObject *vehicle ) {
        Function( vehicle );
        return false; } );
}

//---------------------------------------------------------------------------
