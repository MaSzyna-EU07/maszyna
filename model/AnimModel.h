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

#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <string_view>
#include <vector>
#include "utilities/Classes.h"
#include "utilities/Float3d.h"
#include "model/Model3d.h"
#include "model/modelwords.h"
#include "model/materialdata.h"
#include "model/partmotion.h"
#include "model/partposes.h"
#include "utilities/Names.h"
#include "scene/scenenode.h"


const int iMaxNumLights = 8;
float const DefaultDarkThresholdLevel { 0.325f };

// typy stanu świateł
enum class TLightState
{
	ls_Off = 0, // zgaszone
	ls_On = 1, // zapalone
	ls_Blink = 2, // migające
	ls_Dark = 3, // Ra: zapalajce się automatycznie, gdy zrobi się ciemno
	ls_Home = 4, // like ls_dark but off late at night
	ls_winter = 5 // turned on when its winter
};

class TAnimVocaloidFrame
{ // ramka animacji typu Vocaloid Motion Data z programu MikuMikuDance
  public:
    std::array<char, 15> cBone; // nazwa kości, może być po japońsku
    int iFrame; // numer ramki
    float3 f3Vector; // przemieszczenie
    float4 qAngle; // kwaternion obrotu
    std::array<char, 64> cBezier; // krzywe Béziera do interpolacji dla x,y,z i obrotu
};

class basic_event;

class TAnimContainer : public std::enable_shared_from_this<TAnimContainer>
{ // opakowanie submodelu, określające animację egzemplarza - obsługiwane jako lista
    friend TAnimModel;

  private:
	glm::vec3 vRotateAngles{0.0f, 0.0f, 0.0f}; // dla obrotów Eulera
	glm::vec3 vDesiredAngles{0.0f, 0.0f, 0.0f};
    double fRotateSpeed{0.0};
	glm::dvec3 vTranslation{0.0, 0.0, 0.0};
	glm::dvec3 vTranslateTo{0.0, 0.0, 0.0};
    double fTranslateSpeed{0.0}; // może tu dać wektor?
    float4 qCurrent; // aktualny interpolowany
    float4 qStart; // pozycja początkowa (0 dla interpolacji)
    float4 qDesired; // pozycja końcowa (1 dla interpolacji)
    float fAngleCurrent; // parametr interpolacyjny: 0=start, 1=docelowy
    float fAngleSpeed{0.0f}; // zmiana parametru interpolacji w sekundach
  public:
    TSubModel *pSubModel{nullptr};

  private:
	std::shared_ptr<float4x4> mAnim; // macierz do animacji kwaternionowych
    // dla kinematyki odwróconej używane są kwaterniony
    int iAnim{0}; // animacja: +1-obrót Eulera, +2-przesuw, +4-obrót kwaternionem, +8-IK
    //+0x80000000: animacja z eventem, wykonywana poza wyświetlaniem
    //+0x100: pierwszy stopień IK - obrócić w stronę pierwszego potomnego (dziecka)
    //+0x200: drugi stopień IK - dostosować do pozycji potomnego potomnego (wnuka)
    int restKinds{0}; // the kinds (+1 the rotation, +2 the shift) back at rest since the submodel was set last (PrepareModel())
    basic_event *evDone{nullptr}; // ewent wykonywany po zakończeniu animacji, np. zapór, obrotnicy
    // the shift and the turn of UpdateModel(), the turn by a quaternion of PrepareModel()
    void shiftStep();
    void turnStep();
    void quaternionStep();
    // a part with an event at the end of its animation moves on while its model isn't drawn as well: puts it on the list of those
    void moveUndrawn();
    // the time of the simulation the part was last moved on at. one without an event moves only as its model is drawn, and catches
    // up with the time it was out of sight: a barrier closed meanwhile is seen closed, not beginning to close
    double lastMove{0.0};
    double missedTime() const;
    void catchUp();
    void startMove();
    // where the part is and where it goes as of the last time it was moved on
    part_motion currentMotion() const;
  public:
    // wyświetlania
	TAnimContainer();
    bool Init(TSubModel *pNewSubModel);
    inline
    std::string NameGet() const {
        return pSubModel ? pSubModel->pName : ""; };
    void SetRotateAnim( glm::vec3 vNewRotateAngles, double fNewRotateSpeed);
    void SetTranslateAnim( glm::dvec3 vNewTranslate, double fNewSpeed);
    // the rotation and the shift set brought to their ends at once, for the editor which shows them with the time stopped
    void Finish();
    void PrepareModel();
    void UpdateModel();
    bool InMovement() const; // czy w trakcie animacji?
    // the part came to its end out of sight: InMovement() goes on until the model is drawn, but it won't move any more. never one with
    // an event at the end, which is moved on in every frame
    bool ArrivedUnseen() const;
    // the angle and the shift of a turntable for its track, by now: the time its model wasn't drawn counted in, as in Motion()
    double AngleGet() const {
        return Motion().angles.z; } // jednak ostatnia, T3D ma inny układ
    glm::dvec3 TransGet() const {
        auto const shift { Motion().shift };
        return { -shift.x, shift.z, shift.y }; } // zmiana, bo T3D ma inny układ
    inline
    void WillBeAnimated() {
        if (pSubModel)
            pSubModel->WillBeAnimated(); };
    void EventAssign(basic_event *ev);
    inline
    basic_event * Event() {
        return evDone; };
    // where the rotation and the shift are, and which of them the part has (+1 the rotation, +2 the shift), for world.regions: a model
    // let go of with its region of the logic gets them back when it loads anew
    glm::vec3 const &RotateAngles() const { return vRotateAngles; }
    glm::dvec3 const &Translation() const { return vTranslation; }
    int PoseKinds() const { return iAnim & 3; }
    // puts the rotation and the shift of the kinds given there at once, with no animation, as Finish() does
    void SetPose(glm::vec3 const &Angles, glm::dvec3 const &Translation, int Kinds);
    // the whole of the animation, one under way included, for the snapshots of the simulation: a part given the motion of another
    // moves on from there as that one would have, to the event at its end
    part_motion Motion() const;
    void Motion(part_motion const &Motion);
};

class TAnimModel;

// the instances whose parts events animate or whose skins they change: a model puts itself on the list the first time that happens and
// leaves it as it's deleted, so a saved game needn't go through all the models of the scenery, some three million in the largest.
// the list has no storage of its own, as the models of the scenery are deleted at the very end of the program
class altered_model {

public:
	explicit altered_model(TAnimModel const *Model) : m_model{Model}, m_next{s_first}
	{
		if (m_next != nullptr)
			m_next->m_previous = this;
		s_first = this;
	}
	~altered_model()
	{
		if (m_next != nullptr)
			m_next->m_previous = m_previous;
		(m_previous != nullptr ? m_previous->m_next : s_first) = m_next;
	}
	altered_model(altered_model const &) = delete;
	altered_model &operator=(altered_model const &) = delete;

	static altered_model const *first() { return s_first; }
	altered_model const *next() const { return m_next; }
	TAnimModel const *model() const { return m_model; }

private:
	inline static altered_model *s_first{nullptr};
	TAnimModel const *m_model;
	altered_model *m_previous{nullptr};
	altered_model *m_next;
};

// opakowanie modelu, określające stan egzemplarza
class TAnimModel : public scene::basic_node {

    friend opengl46_renderer;
    friend itemproperties_panel;

public:
// constructors
    explicit TAnimModel( scene::node_data const &Nodedata );
// methods
    static void AnimUpdate( double dt );
    bool Init(std::string const &asName, std::string const &asReplacableTexture);
    bool Load(cParser *parser, bool ter = false);
    // sets up the instance from the values of a definition which was already taken apart, the way Load(cParser *) does it
    // from the text. Name, Texture: as that method gets them ready, lower case model name and forward slashes in both.
    // Twin: instance set up for the same model and texture, to take them after instead of locating them again; can be nullptr.
    // Angles, Scale: content of the optional blocks of the definition, nullptr for a block which isn't there
    void Load( std::string const &Name, std::string const &Texture, TAnimModel const *Twin, glm::vec3 const *Angles, glm::vec3 const *Scale, bool const Transition );
    // sets up the instance from the values of a record (model_words::record_values) the way Load(cParser *) does from the words.
    // Place: where the record is, for the log
    void Load( model_words::record_values const &Values, std::function<std::string()> const &Place );
    // what a record of a tile of the surroundings keeps of the instance (scene/scenerychunks.h): the model file and the skin the way
    // Load() takes them, and the ranges. nothing if the instance holds more than a record does: lights, a skin it can't name
    struct surroundings_appearance {
        std::string model;
        std::string skin;
        float range_max { 0.f };
        float range_min { 0.f };
    };
    std::optional<surroundings_appearance> surroundings() const;
    bool transition() const { return m_transition; }
	std::shared_ptr<TAnimContainer> AddContainer(std::string const &Name);
    // the instance drawn on its own from now on, not with the others of its model: one the game moves (the deer at the tracks),
    // whose place the renderer takes anew in every frame
    void draw_alone();
	std::shared_ptr<TAnimContainer> GetContainer(std::string const &Name = "");
	void LightSet( int const n, float const v );
	// for the editor, where the time stands still and a lamp would never fade to its state: the lamps take their states at once
	// the next time the instance is drawn
	void LightsAtOnce() { m_lightsanimated = false; }
	// the light sources of the lamps shine however close the camera is; those of signals don't, closer than their MinDistance (the
	// model shown in the model window of the editor, whose lamps are looked at from up close)
	void LightsUpClose(bool const Close) { m_lightsupclose = Close; }
	bool LightsUpClose() const { return m_lightsupclose; }
    void SkinSet( int const Index, material_handle const Material );
    // whether the replacable skin (1 to 4) was changed by SkinSet() since the instance got its model
    bool SkinChanged( int const Index ) const {
        return ( Index >= 1 ) && ( Index <= static_cast<int>( m_skinschanged.size() ) ) && m_skinschanged[ Index - 1 ]; }
	std::optional<std::tuple<float, float, std::optional<glm::vec3> > > LightGet( int const n );
    int TerrainCount() const;
    TSubModel * TerrainSquare(int n);
    int Flags() const;
	void on_season_update();
    inline
    material_data const *
        Material() const {
            return &m_materialdata; }
    // the parts of the model its events animate
    std::list<std::shared_ptr<TAnimContainer>> const &
        Animations() const {
            return m_animlist; }
    inline
    TModel3d *
        Model() const {
            return pModel; }
    // when the textures of the instance were read ahead last, or kept (gfx::textures_due(), rendering/common/modeltextures.h)
    std::uint32_t
        textures_prefetched() const {
            return m_texturesprefetched; }
    void
        textures_prefetched( std::uint32_t const Now ) {
            m_texturesprefetched = Now; }
    inline
    void
        Angles( glm::vec3 const &Angles ) {
            vAngle = Angles; }
    inline
    glm::vec3
        Angles() const {
            return vAngle; }
    // per-axis scale, applied between rotation and the submodel-local transform chain.
    // (1,1,1) = unchanged. Set by the `scale`/`endscale` scenario directives or the
    // optional `scale <factor>` / `scale <x> <y> <z>` token inside a `node model` block.
    // Per-axis values let you stretch a model along a single dimension; uniform input
    // (single float) broadcasts to all three axes.
    // NOTE: the bounding radius goes with the scale, so a radius worked out before is dropped, to be worked out anew when it's
    // asked for. the cell holding the instance isn't stretched by this: the instance is taken out of the region and put back
    // for that (scene::basic_editor::scale())
    inline
    void
        Scale( glm::vec3 const &Factor ) {
            glm::vec3 const scale {
                Factor.x > 0.0f ? Factor.x : 1.0f,
                Factor.y > 0.0f ? Factor.y : 1.0f,
                Factor.z > 0.0f ? Factor.z : 1.0f };
            if( scale != m_scale ) {
                m_scale = scale;
                m_area.radius = -1.f;
                tell_model_scale(); } }
    inline
    void
        Scale( float const Factor ) {
            Scale( glm::vec3( Factor ) ); }
    inline
    glm::vec3 const &
        Scale() const {
            return m_scale; }
    // the axes of the scenery at the instance, in the world: the turn put before its angles when a scenery is put onto a curved
    // body as it's read (world.planet, world_geometry::scenery_placement::frame). none on the plane: the angles turn about the axes
    // of the world, as always
    void
        basis( glm::dmat3 const &Basis ) {
            m_basis = Basis;
            m_hasbasis = true;
            m_rotationscalevalid = false; }
    bool
        has_basis() const {
            return m_hasbasis; }
    glm::dmat3 const &
        basis() const {
            return m_basis; }
// members
	std::list<std::shared_ptr<TAnimContainer>> m_animlist;

	// lista animacji z eventem, które muszą być przeliczane również bez wyświetlania
	static std::list<std::weak_ptr<TAnimContainer>> acAnimList;

// methods
    // lets the model know how large it is placed (TModel3d::largest_scale())
    void tell_model_scale() const {
        if( pModel != nullptr ) { pModel->placed_at_scale( std::max( { m_scale.x, m_scale.y, m_scale.z } ) ); } }
    void RaPrepare(); // ustawienie animacji egzemplarza na wzorcu
    void prepareLight( int const Light ) const;
    // RaPrepare() for the instanced draws of a model with lights (gfx.instancedlights): both parts of every light shown, the
    // shaders hide what each instance doesn't show by instance_light_bits()
    void RaPrepareInstanced();
    // the light state of the instance for its matrix in the instanced draws: the bits 0x40000000 when the model has numbered
    // lights, bits 0-7 the lit parts of the slots shown, bits 8-15 their dark parts, as RaPrepare() shows them. 0 without lights
    std::uint32_t instance_light_bits() const;
    bool has_lights() const {
        return iNumLights > 0; }
    // the parts its lamps show when lit (the editor hangs light sources on them)
    void LampParts( std::vector<TSubModel const *> &Parts ) const;
    // rotation and scale of the instance as a matrix: rotate y * rotate x * rotate z * scale
    glm::mat4 const &rotation_scale();
    void RaAnimate( unsigned int const Framestamp ); // przeliczenie animacji egzemplarza
    std::pair<float, float> lightPeriod( TLightState const Mode, float const Fraction ) const;
    // Elapsed: the time since the timers were last brought up to date, longer than the one of the frame if the model wasn't drawn
    void animateLight( int const Light, double const Timedelta, double const Elapsed, bool const Transition );
    // the lights blinking since the scenery was loaded start each instance at another moment of their period
    void spreadLights();
    // starts the animation clip of the model (EU07M) with the name at From seconds of it (its beginning by default), at Speed times its
    // pace; a clip already playing starts over. with the time stopped (the editor) it holds the pose of From. From is counted only for
    // a positive Speed: 0 holds the clip at its start, a negative Speed runs it backwards. false when the model has no clip of the name
    bool play_clip( std::string_view Name, float Speed = 1.f, float From = 0.f );
    // stops the clips playing: each is held at the moment it was stopped, so the nodes stay where they were put, till a clip
    // started on them or an animation event of the scenery moves them
    void stop_clips();
    // sets the channel of the model (EU07M) with the name to Value, kept within its range; the joints and the clips it's bound to
    // follow the next time the instance is drawn. false when the model has no channel of the name
    bool set_channel( std::string_view Name, float Value );
    // the parts of the model the editor shows moving on this instance (the field of work of the models), set after the
    // animations of the instance each time it's drawn. a part posed keeps the instance drawn on its own
    part_poses &EditorPoses() {
        return editorPoses; }

    // radius() subclass details, calculates node's bounding radius
    float radius_() const override;
    // export() subclass details, sends basic content of the class in legacy (text) format to provided stream
    void export_as_text_( std::ostream &Output ) const override;
    std::string exportedModel() const;
    std::string exportedSkin() const;
    void exportLights( std::ostream &Output ) const;
    void keepMissingLight( std::string_view Block, int Index, std::string_view Word );

// members
	std::shared_ptr<TAnimContainer> pRoot; // pojemniki sterujące, tylko dla aniomowanych submodeli
    TModel3d *pModel { nullptr };
    std::string m_deferredmodel; // a test run without the assets (test.noassets): the model, read once an event animates its part
    std::string m_missingmodel; // the model of the definition where it couldn't be read, kept for the export
    std::string m_missinglights; // the lights and lightcolors of such a definition, as written in it
    glm::vec3 vAngle; // bazowe obroty egzemplarza względem osi
    glm::vec3 m_scale { 1.0f, 1.0f, 1.0f }; // per-axis scale (see Scale() accessors above)
    glm::dmat3 m_basis { 1.0 }; // see basis()
    bool m_hasbasis { false };
    // rotation and scale part of the instance transform, cached for the instanced render path.
    // rebuilt by rotation_scale() whenever the angles or the scale differ from the ones it was built from
    glm::mat4 m_rotationscale { 1.0f };
    glm::vec3 m_rotationscaleangles { 0.0f, 0.0f, 0.0f };
    glm::vec3 m_rotationscalescale { 1.0f, 1.0f, 1.0f };
    bool m_rotationscalevalid { false };
    std::uint32_t m_texturesprefetched { 0 }; // when the renderer had its textures read ahead last, or kept (gfx::textures_due())
    material_data m_materialdata;
    std::array<bool, 4> m_skinschanged {}; // see SkinChanged()
    // where the instance was put in the table of them, see instance_table::place_of()
    static constexpr std::uint32_t no_place { std::numeric_limits<std::uint32_t>::max() };
    std::uint32_t m_tableplace { no_place };
    // puts the instance on the list of those changed since they were read (altered_model)
    void mark_altered() {
        if( m_altered == nullptr ) {
            m_altered = std::make_unique<altered_model>( this ); } }
    std::unique_ptr<altered_model> m_altered;
    part_poses editorPoses; // see EditorPoses()

    std::string asText; // tekst dla wyświetlacza znakowego
    std::string m_skintoken; // replacable skin the way the definition of the node gave it, kept for the export
    // GE#615: wrap into a light state struct, remove fixed element count
    int iNumLights { 0 };
    std::array<TSubModel *, iMaxNumLights> LightsOn {}; // Ra: te wskaźniki powinny być w ramach TModel3d
    std::array<TSubModel *, iMaxNumLights> LightsOff {};
	TSubModel *sm_winter_variant {}; // submodel zimowego wariantu
	TSubModel *sm_spring_variant {}; // submodel wiosennego wariantu
	TSubModel *sm_summer_variant {}; // submodel letniego wariantu
	TSubModel *sm_autumn_variant {}; // submodel jesiennego wariantu
    std::array<float, iMaxNumLights> lsLights {}; // ls_Off
    std::array<glm::vec3, iMaxNumLights> m_lightcolors; // -1 in constructor
    // where a light is in its period, s, as of the time m_lightclock
    std::array<float, iMaxNumLights> m_lighttimers {};
    std::array<bool, iMaxNumLights> m_lightsswitched {}; // the light was switched to blinking after the definition was read
    double m_lightclock { 0.0 }; // the time of lightClock() the timers were last brought to
    std::array<float, iMaxNumLights> m_lightopacities; // {1} in constructor
    float fOnTime { 1.f / 2 };// { 60.f / 45.f / 2 };
    float fOffTime { 1.f / 2 };// { 60.f / 45.f / 2 }; // były stałymi, teraz mogą być zmienne dla każdego egzemplarza
    bool m_transition { true }; // smooth transition between light states
    bool m_lightsanimated { false }; // the lights were brought to their state at least once
    bool m_lightsupclose { false }; // LightsUpClose()
    unsigned int m_framestamp { 0 }; // id of last rendered gfx frame
    // the animation clips of the model playing on the instance: the clip, the simulation time it started at and its pace
    struct clip_playing {
        std::size_t clip { 0 };
        double start { 0.0 };
        float speed { 1.f };
        std::optional<double> held; // stopped (stop_clips()): the time into the clip it stays at
    };
    std::vector<clip_playing> m_clips;
    bool m_autoplaystarted { false }; // the clips of the model to play on their own were started
    // the transforms of the nodes moved by the clips playing, set on the submodels for the instance drawn (RaPrepare())
    void apply_clips();
    // the values of the channels of the model on the instance, their initial values till one is set
    std::vector<float> m_channels;
    // the joints and the clips bound to the channels set on the submodels for the instance drawn (RaPrepare())
    void apply_channels();

    // true if this instance is eligible for the batched/instanced render path:
    // no lights, no submodel animations, no replacable skins, no seasonal variants.
    // computed once at end of Load() so the renderer can simply test the flag.
    bool m_instanceable { false };
    // true if the walk of the submodel tree gives the same submodel-local transforms whatever modelview it starts from
    // (no billboards turned to the camera): an instance drawn on its own can then be culled on the gpu like the instanced
    // ones, its tree walked from the origin of the instance, which the culling places in view
    bool m_cameraindependent { false };
    // height of the rails (world y) at the pole a part of the catenary stands on (the zero of the pole), set by
    // world/catenary_scene.cpp when it places the part: the dust of the shaders (world/catenary_dust.h) is laid by the height
    // above it. the renderer hands it to the shaders in the bottom row of the matrix of the instance (instanced draws only)
    double m_dustrail { 0.0 };
    bool m_hasdustrail { false };
    // helper: evaluates current state and updates m_instanceable accordingly.
    void update_instanceable_flag();
    // whether the lit and the dark part of the light are shown now, as RaPrepare() sets them
    void light_parts_shown( int Light, bool &Lit, bool &Dark ) const;
    // helper: assigns the model and the replacable skin to the instance, and binds light and variant submodels of the model
    void assign_model( std::string &name, std::string const &texture, bool const ter );

    // diagnostic counters (process-wide). Updated inside update_instanceable_flag()
    // so the renderer can surface load-time classification stats in the debug overlay.
    static int s_instanceable_total;       // count of TAnimModel*'s classified instanceable
    // bumped whenever an instance loses its instanceable status after it was put in a scene cell (an event adds
    // an animation container, or changes a skin); the cells rebuild their lists of instances drawn one by one then
    static unsigned int s_instanceable_revoked;
    static int s_classified_total;         // count of TAnimModel*'s that ran through the classifier
    static int s_rejected_no_pmodel;
    static int s_rejected_lights;
    static int s_rejected_animlist;
    static int s_rejected_animated_submodel;
};



class instance_table : public basic_table<TAnimModel> {

public:
	bool insert(TAnimModel *Item)
	{
		Item->m_tableplace = static_cast<std::uint32_t>(m_items.size());
		return basic_table::insert(Item);
	}
	// they would leave the instance without its place
	bool insert(TAnimModel *Item, std::string Name) = delete;
	bool insert_unborn(TAnimModel *Item) = delete;
	// the place of the instance in the table, or the size of the table for one which isn't there. the instances keep it themselves: a
	// map of all of them would take over a hundred megabytes in the largest sceneries
	std::size_t place_of(TAnimModel const *Item);
	// the instances of the table whose parts events animate or whose skins they changed, in the order of the table
	std::vector<TAnimModel const *> altered();
};

//---------------------------------------------------------------------------
