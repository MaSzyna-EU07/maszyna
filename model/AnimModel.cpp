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
#include "model/AnimModel.h"
#include "scene/exactplaces.h"
#include "model/modelwords.h"
#include <cmath>
#include <limits>

#include <algorithm>
#include <cctype>
#include <format>
#include <functional>
#include <span>
#include <string_view>
#include <utility>

#include "rendering/renderer.h"
#include "model/MdlMngr.h"
#include "model/TreeGenXModels.h"
#include "simulation/simulation.h"
#include "simulation/simulationtime.h"
#include "world/Event.h"
#include "utilities/datanumber.h"
#include "utilities/Globals.h"
#include "utilities/Timer.h"
#include "utilities/Logs.h"
#include "utilities/stringhash.h"

std::list<std::weak_ptr<TAnimContainer>> TAnimModel::acAnimList;

namespace {

// how much time has to be missing for a part or a light to catch up with it, seconds: more than the frames of a model on screen are
// ever off by, so that it moves by the steps of the frames as it always did
constexpr double missedTimeMin { 0.1 };

} // namespace

TAnimContainer::TAnimContainer() = default;

bool TAnimContainer::Init(TSubModel *pNewSubModel)
{
    fRotateSpeed = 0.0f;
    pSubModel = pNewSubModel;
    return pSubModel != nullptr;
}

void TAnimContainer::SetRotateAnim(glm::vec3 vNewRotateAngles, double fNewRotateSpeed)
{
    startMove();
    vDesiredAngles = vNewRotateAngles;
    fRotateSpeed = fNewRotateSpeed;
    iAnim |= 1;
    /* Ra 2014-07: jeśli model nie jest renderowany, to obliczyć czas animacji i dodać event
     wewnętrzny
     można by też ustawić czas początku animacji zamiast pobierać czas ramki i liczyć różnicę
    */
    moveUndrawn();
}

void TAnimContainer::SetTranslateAnim(glm::dvec3 vNewTranslate, double fNewSpeed)
{
    startMove();
    vTranslateTo = vNewTranslate;
    fTranslateSpeed = fNewSpeed;
    iAnim |= 2;
    /* Ra 2014-07: jeśli model nie jest renderowany, to obliczyć czas animacji i dodać event
     wewnętrzny
     można by też ustawić czas początku animacji zamiast pobierać czas ramki i liczyć różnicę
    */
    moveUndrawn();
}

void TAnimContainer::moveUndrawn()
{
    if (evDone && iAnim >= 0)
    { // dołączyć model do listy aniomowania, żeby animacje były przeliczane również bez
        // wyświetlania, jeśli nie jest jeszcze na liście animacyjnej
        TAnimModel::acAnimList.push_back(shared_from_this());
        iAnim |= 0x80000000; // dodany do listy
    }
}

double TAnimContainer::missedTime() const
{
    if (evDone)
        return 0.0; // moved on in every frame (moveUndrawn())
    auto const missed{Timer::GetTime() - lastMove - Timer::GetDeltaTime()};
    return missed > missedTimeMin ? missed : 0.0;
}

void TAnimContainer::catchUp()
{
    if (false == InMovement())
        return;
    if (auto const missed{missedTime()}; missed > 0.0)
    {
        auto const moved{MovedOn(currentMotion(), missed)};
        vRotateAngles = moved.angles;
        vTranslation = moved.shift;
    }
}

void TAnimContainer::startMove()
{
    // from where it'd be by now, had it been in sight all the time
    catchUp();
    lastMove = Timer::GetTime();
}

void TAnimContainer::Finish()
{
    // the next UpdateModel() finds them there and ends the animation as it would have
    if (fRotateSpeed != 0.0)
        vRotateAngles = vDesiredAngles;
    if (fTranslateSpeed != 0.0)
        vTranslation = vTranslateTo;
    // and the submodel takes them now: one brought back to its rest is no longer prepared, it'd keep the angles of the jump
    // before, where the frames of a run leave it a step short of the rest only
    if (pSubModel) {
        if (iAnim & 1)
            pSubModel->SetRotateXYZ(vRotateAngles);
        if (iAnim & 2)
            pSubModel->SetTranslate(vTranslation);
    }
}

// przesunięcie o krok w stronę docelowego
void TAnimContainer::shiftStep() {

    auto const dif = vTranslateTo - vTranslation; // wektor w kierunku docelowym
    // długość wektora potrzebnego przemieszczenia
    if (double const l2 = glm::length2(dif); l2 >= sq(0.01))
    { // jeśli do przemieszczenia jest ponad 1cm
        // jednostkowy wektor kierunku; długość wektora nie jest równa 0, sprawdzane wcześniej, więc wektor normalny będzie zawsze prawidłowy.
        // przemieszczenie w podanym czasie z daną prędkością
        if (auto const s = glm::normalize(dif) * (fTranslateSpeed * Timer::GetDeltaTime()); glm::length2(s) < l2) //żeby nie jechało na drugą stronę
            vTranslation += s;
        else
            vTranslation = vTranslateTo; // koniec animacji, "koniec animowania" uruchomi się w następnej klatce
        return;
    }
    // koniec animowania
    vTranslation = vTranslateTo;
    fTranslateSpeed = 0.0; // wyłączenie przeliczania wektora
    if (glm::length2(vTranslation) <= sq(0.01)) // jeśli jest w punkcie początkowym
    {
        iAnim &= ~2; // wyłączyć zmianę pozycji submodelu
        restKinds |= 2;
    }
    if( evDone ) {
        // wykonanie eventu informującego o zakończeniu
        simulation::Events.AddToQuery( evDone, nullptr );
    }
}

namespace {

// brings the angle closer to the desired one by the step. returns: true if there's more to go
bool approachAngle( float &Angle, float const Desired, double const Step ) {

    auto const dif { Desired - Angle };
    if( Step >= std::fabs( dif ) ) {
        Angle = Desired;
        return false;
    }
    Angle = static_cast<float>( Angle + Step * sign( dif ) );
    return true;
}

// the angle without its whole turns
void dropTurns( float &Angle ) {

    while( Angle >= 360 )
        Angle -= 360;
    while( Angle <= -360 )
        Angle += 360;
}

} // namespace

// obrót o krok w stronę docelowego
void TAnimContainer::turnStep() {

    auto const step { std::abs( fRotateSpeed ) * Timer::GetDeltaTime() };
    bool anim { approachAngle( vRotateAngles.x, vDesiredAngles.x, step ) };
    anim |= approachAngle( vRotateAngles.y, vDesiredAngles.y, step );
    anim |= approachAngle( vRotateAngles.z, vDesiredAngles.z, step );
    // HACK: negative speed allows to work around legacy behaviour, where desired angle > 360 meant permanent rotation
    if( fRotateSpeed > 0.0 ) {
        dropTurns( vRotateAngles.x );
        dropTurns( vRotateAngles.y );
        dropTurns( vRotateAngles.z );
    }

    if( vRotateAngles.x == 0.0
     && vRotateAngles.y == 0.0
     && vRotateAngles.z == 0.0 ) {
        iAnim &= ~1; // kąty są zerowe
        restKinds |= 1;
    }
    if (!anim)
    { // nie potrzeba przeliczać już
        fRotateSpeed = 0.0;
        if( evDone ) {
            // wykonanie eventu informującego o zakończeniu
            simulation::Events.AddToQuery( evDone, nullptr );
        }
    }
}

// przeliczanie animacji wykonać tylko raz na model
void TAnimContainer::UpdateModel() {

    if( pSubModel == nullptr ) { return; } // pozbyć się tego - sprawdzać wcześniej

    // the frames the model wasn't drawn in, then the step of this one
    catchUp();
    lastMove = Timer::GetTime();
    if( fTranslateSpeed != 0.0 ) {
        shiftStep();
    }
    if( fRotateSpeed != 0.0 ) {
        turnStep();
    }
    if( fAngleSpeed != 0.f ) {
        // NOTE: this is angle- not quaternion-based rotation TBD, TODO: switch to quaternion rotations?
        fAngleCurrent = static_cast<float>(fAngleCurrent + fAngleSpeed * Timer::GetDeltaTime()); // aktualny parametr interpolacji
    }
}

void TAnimContainer::PrepareModel()
{ // tutaj zostawić tylko ustawienie submodelu, przeliczanie ma być w UpdateModel()
    if (pSubModel) // pozbyć się tego - sprawdzać wcześniej
    {
        // nanoszenie animacji na wzorzec
        // a part back at its rest hands it over once: the submodel would keep the pose it was drawn in last. the shift goes first,
        // as the kind of the animation set last is the one the submodel is drawn with
        if ((restKinds & 2) && !(iAnim & 2))
            pSubModel->SetTranslate(vTranslation);
        if ((iAnim | restKinds) & 1) // zmieniona pozycja względem początkowej
            pSubModel->SetRotateXYZ(vRotateAngles); // ustawia typ animacji
        if (iAnim & 2) // zmieniona pozycja względem początkowej
            pSubModel->SetTranslate(vTranslation);
        restKinds = 0;
        if (iAnim & 4) // zmieniona pozycja względem początkowej
        {
            quaternionStep();
            mAnim->Quaternion(&qCurrent); // wypełnienie macierzy (wymaga normalizacji?)
            pSubModel->mAnimMatrix = mAnim; // użyczenie do submodelu (na czas renderowania!)
        }
    }
}

// kolejny krok obrotu do kwaternionu docelowego
void TAnimContainer::quaternionStep()
{
    if (false == (fAngleSpeed > 0.0f))
        return;

    if (fAngleCurrent >= 1.0f)
    { // interpolacja zakończona, ustawienie na pozycję końcową
        qCurrent = qDesired;
        fAngleSpeed = 0.0; // wyłączenie przeliczania wektora
        if( evDone ) {
            // wykonanie eventu informującego o zakończeniu
            simulation::Events.AddToQuery( evDone, nullptr );
        }
    }
    else
    { // obliczanie pozycji pośredniej
        // normalizacja jest wymagana do interpolacji w następnej animacji
        qCurrent = Normalize(
            Slerp(qStart, qDesired, fAngleCurrent)); // interpolacja sferyczna kąta
        // qCurrent=Slerp(qStart,qDesired,fAngleCurrent); //interpolacja sferyczna kąta
        if (qCurrent.w ==
            1.0) // rozpoznać brak obrotu i wyłączyć w iAnim w takim przypadku
            iAnim &= ~4; // kąty są zerowe
    }
}

void TAnimContainer::SetPose(glm::vec3 const &Angles, glm::dvec3 const &Translation, int const Kinds)
{
	iAnim |= Kinds & 3;
	if (Kinds & 1)
	{
		vRotateAngles = Angles;
		vDesiredAngles = Angles;
		if (pSubModel)
			pSubModel->SetRotateXYZ(vRotateAngles);
	}
	if (Kinds & 2)
	{
		vTranslation = Translation;
		vTranslateTo = Translation;
		if (pSubModel)
			pSubModel->SetTranslate(vTranslation);
	}
}

part_motion TAnimContainer::Motion() const
{
	return MovedOn(currentMotion(), missedTime());
}

part_motion TAnimContainer::currentMotion() const
{
	return {PoseKinds(), vRotateAngles, vDesiredAngles, fRotateSpeed, vTranslation, vTranslateTo, fTranslateSpeed};
}

void TAnimContainer::Motion(part_motion const &Motion)
{
	// the submodel gets them the next time the instance is drawn (PrepareModel())
	restKinds |= iAnim & ~Motion.kinds & 3;
	iAnim = (iAnim & ~3) | (Motion.kinds & 3);
	vRotateAngles = Motion.angles;
	vDesiredAngles = Motion.angles_to;
	fRotateSpeed = Motion.turn_speed;
	vTranslation = Motion.shift;
	vTranslateTo = Motion.shift_to;
	fTranslateSpeed = Motion.shift_speed;
	lastMove = Timer::GetTime();
	if (InMovement())
		moveUndrawn();
}

bool TAnimContainer::InMovement() const
{ // czy trwa animacja - informacja dla obrotnicy
    return fRotateSpeed != 0.0 || fTranslateSpeed != 0.0;
}

bool TAnimContainer::ArrivedUnseen() const
{
	if (missedTime() <= 0.0)
		return false;
	auto const motion{Motion()};
	return (motion.turn_speed == 0.0 || motion.angles == motion.angles_to) && (motion.shift_speed == 0.0 || motion.shift == motion.shift_to);
}

void TAnimContainer::EventAssign(basic_event *ev)
{ // przypisanie eventu wykonywanego po zakończeniu animacji
    evDone = ev;
};

//------------------------------------------------------------------------------
//------------------------------------------------------------------------------
//------------------------------------------------------------------------------

TAnimModel::TAnimModel( scene::node_data const &Nodedata ) : basic_node( Nodedata ) {

    m_lightcolors.fill( glm::vec3{ -1.f } );
    m_lightopacities.fill( 1.f );
}

bool TAnimModel::Init(std::string const &asName, std::string const &asReplacableTexture)
{
    m_skintoken = asReplacableTexture;
    if( asReplacableTexture.starts_with( '*' ) ) {
        // od gwiazdki zaczynają się teksty na wyświetlaczach
        asText = asReplacableTexture.substr( 1, asReplacableTexture.length() - 1 ); // zapamiętanie tekstu
    }
    else if( asReplacableTexture != "none" ) {
        // the same skin is typically shared by lots of instances, and locating its files takes a couple dozen disk lookups.
        // NOTE: only located skins are kept here. A missing one is searched for again, but TextureTest() keeps its misses for the
        // scenario, so that search is cheap and no negative cache is needed on top of it
        static std::unordered_map<std::string, material_data, string_hash, std::equal_to<>> skins;
        auto const skinkey { Global.asCurrentTexturePath + '|' + asReplacableTexture };
        auto const lookup { skins.find( skinkey ) };
        if( lookup != skins.end() ) {
            m_materialdata = lookup->second;
        }
        else {
            m_materialdata.assign( asReplacableTexture );
            if( m_materialdata.replacable_skins[ 1 ] != null_handle ) {
                skins.try_emplace( skinkey, m_materialdata );
            }
        }
    }

    // the geometry of a scenery model may be streamed (modelstreaming)
    pModel = TModelsManager::GetModel( asName, false, true, 0, true );
    return pModel != nullptr;
}

namespace {

// tells of a model which couldn't be read, unless it wasn't meant to be; the name of a terrain model is changed to the binary one
void report_unread_model( std::string &Name, bool const Terrain ) {

    if( Name == "notload" ) { return; }
    // gdy brak modelu
    if( false == Terrain ) {
        ErrorLog("Missed file: " + Name);
        return;
    }
    // jeśli teren
    if( Name.ends_with(".t3d") ) {
        Name[ Name.length() - 3 ] = 'e';
    }
#ifdef EU07_USE_OLD_TERRAINCODE
    Global.asTerrainModel = Name;
    WriteLog("Terrain model \"" + Name + "\" will be created.");
#endif
}

} // namespace

// assigns the model and the replacable skin to the instance, and binds light and variant submodels of the model
void TAnimModel::assign_model( std::string &name, std::string const &texture, bool const ter )
{
    // an instance given another model (a power pole made anew) keeps none of the clips, lights and variants of the one before
    m_clips.clear();
    m_channels.clear();
    m_autoplaystarted = false;
    LightsOn = {};
    LightsOff = {};
    sm_winter_variant = nullptr;
    sm_spring_variant = nullptr;
    sm_summer_variant = nullptr;
    sm_autumn_variant = nullptr;
    iNumLights = 0;
    m_skinschanged = {};
    m_missingmodel.clear();
    m_missinglights.clear();
    if( true == Global.test.skip_assets() && false == ter ) {
        // a test run without the assets (test.noassets) reads no model of the scenery, nor looks for its skin: of the model
        // the simulation needs only the parts which events animate (a turntable, the events done when an animation ends),
        // and the model is read for them when the first of these events gets its part (AddContainer()). with no light
        // submodels known the lights events change nothing, there's nothing they'd be seen on
        m_skintoken = texture;
        m_deferredmodel = name;
        return;
    }
    if (!Init( name, texture ))
    {
        m_missingmodel = name;
        report_unread_model( name, ter );
    }
    else
    { // wiązanie świateł, o ile model wczytany
        // the submodels are located once for the model and shared by its instances
        auto const &submodels { pModel->instance_parts() };
        LightsOn = submodels.lights_on;
        LightsOff = submodels.lights_off;
        sm_winter_variant = submodels.variants[ 0 ];
        sm_spring_variant = submodels.variants[ 1 ];
        sm_summer_variant = submodels.variants[ 2 ];
        sm_autumn_variant = submodels.variants[ 3 ];
    }
    for (int i = 0; i < iMaxNumLights; ++i)
        if (LightsOn[i] || LightsOff[i]) // Ra: zlikwidowałem wymóg istnienia obu
            iNumLights = i + 1;
}

namespace {

// the colour of a light of lightcolors, written as hex digits RRGGBB; a word which isn't one is logged and the light
// keeps the Colour it had
// Where: where the word is, for the log
template <typename Where_>
glm::vec3 light_colour( std::string const &Token, glm::vec3 const &Colour, Where_ const &Where ) {
    auto const colour { data_number::to_int( Token, 16 ) };
    if( false == colour.has_value() ) {
        ErrorLog( std::format( R"(Bad data: the colour of a light "{}" in {} isn't a number, the light keeps its colour)", Token, Where() ), logtype::model );
        return Colour;
    }
    return {
        ( *colour >> 16 & 0xff ) / 255.f,
        ( *colour >> 8  & 0xff ) / 255.f,
        ( *colour       & 0xff ) / 255.f };
}

} // namespace

// keeps a value of the Block (lights or lightcolors) of a model which couldn't be read. which lights it has isn't known, so
// the words go out as they came in
void TAnimModel::keepMissingLight( std::string_view const Block, int const Index, std::string_view const Word )
{
    if( m_missingmodel.empty() ) { return; }
    if( Index == 0 ) {
        m_missinglights.append( Block ).append( " " );
    }
    m_missinglights.append( Word ).append( " " );
}

bool TAnimModel::Load(cParser *parser, bool ter)
{ // rozpoznanie wpisu modelu i ustawienie świateł
    // what Load() does with each of the words of the definition, as they are read
    struct definition_options {
        TAnimModel &model;
        cParser const &parser;
        bool const terrain;

        void Model( std::string name, std::string texture ) const {
            replace_slashes( name );
            replace_slashes( texture );
            model.assign_model( name, texture, terrain );
        }
        void Light( int const Index, std::string const &Word ) const {
            model.keepMissingLight( "lights", Index, Word );
            if( Index < model.iNumLights ) {
                // stan światła jest liczbą z ułamkiem
                // not LightSet(), which takes it for a light switched on just now
                model.lsLights[ Index ] = data_number::read_from<float>( Word, model.lsLights[ Index ], "the state of a light", parser, logtype::model );
            }
        }
        void LightColour( int const Index, std::string const &Word ) const {
            model.keepMissingLight( "lightcolors", Index, Word );
            if( Index < model.iNumLights
             && Word != "-1" ) { // -1 leaves the default color intact
                model.m_lightcolors[ Index ] = light_colour( Word, model.m_lightcolors[ Index ], [ this ]() { return data_number::where( parser ); } );
            }
        }
        glm::vec3 &Angles() const {
            return model.vAngle;
        }
        void Scale( glm::vec3 const &Factor ) const {
            // Per-node scale: `scale <x> <y> <z>` (always three tokens, mirroring
            // the `angles` syntax). For uniform scaling, write the same value
            // three times (e.g. `scale 2 2 2`). Combines multiplicatively with
            // any active scale block from the scenariostateserializer (which is
            // applied at deserialize_model time before Load() is called, so
            // m_scale already reflects the outer block when we arrive here).
            if( Factor.x > 0.0f && Factor.y > 0.0f && Factor.z > 0.0f ) {
                model.m_scale *= Factor;
            }
        }
        void NoTransition() const {
            model.m_transition = false;
        }
    };
    definition_options options{ *this, *parser, ter };
    model_words::Read( *parser, options );

    update_instanceable_flag();
    return true;
}

void TAnimModel::Load( model_words::record_values const &Values, std::function<std::string()> const &Place )
{
    auto name { Values.model };
    auto skin { Values.skin };
    replace_slashes( name );
    replace_slashes( skin );
    assign_model( name, skin, false );
    for( int index = 0; index < static_cast<int>( Values.lights.size() ); ++index ) {
        keepMissingLight( "lights", index, Values.lights[ index ] );
    }
    for( int index = 0; index < static_cast<int>( Values.colours.size() ); ++index ) {
        keepMissingLight( "lightcolors", index, Values.colours[ index ] );
    }
    for( int index = 0; index < static_cast<int>( Values.lights.size() ) && index < iNumLights; ++index ) {
        // stan światła jest liczbą z ułamkiem
        LightSet( index, data_number::read_or<float>( Values.lights[ index ], lsLights[ index ], "the state of a light", Place(), logtype::model ) );
    }
    for( int index = 0; index < static_cast<int>( Values.colours.size() ) && index < iNumLights; ++index ) {
        if( Values.colours[ index ] != "-1" ) { // -1 leaves the default color intact
            m_lightcolors[ index ] = light_colour( Values.colours[ index ], m_lightcolors[ index ], Place );
        }
    }
    if( Values.angles.has_value() ) {
        vAngle = *Values.angles;
    }
    if( Values.scale.has_value()
     && Values.scale->x > 0.0f && Values.scale->y > 0.0f && Values.scale->z > 0.0f ) {
        m_scale *= *Values.scale;
    }
    if( false == Values.transition ) {
        m_transition = false;
    }
    update_instanceable_flag();
}

// sets up the instance from the values of a definition which was already taken apart, the way Load() does it from the text
void TAnimModel::Load( std::string const &Name, std::string const &Texture, TAnimModel const *Twin, glm::vec3 const *Angles, glm::vec3 const *Scale, bool const Transition )
{
    if( Twin != nullptr
     && Twin->pModel != nullptr
     && ( Twin->m_materialdata.replacable_skins[ 1 ] != null_handle || Texture == "none" ) ) {
        // the same model with the same skin was located for the twin already.
        // NOTE: a model or a skin which couldn't be located is searched for and reported for each instance, like it always was
        m_skintoken = Twin->m_skintoken;
        m_materialdata = Twin->m_materialdata;
        pModel = Twin->pModel;
        LightsOn = Twin->LightsOn;
        LightsOff = Twin->LightsOff;
        sm_winter_variant = Twin->sm_winter_variant;
        sm_spring_variant = Twin->sm_spring_variant;
        sm_summer_variant = Twin->sm_summer_variant;
        sm_autumn_variant = Twin->sm_autumn_variant;
        iNumLights = Twin->iNumLights;
    }
    else {
        auto name { Name };
        assign_model( name, Texture, false );
    }
    // the optional blocks, each with the effect it has in Load()
    if( Angles != nullptr ) {
        vAngle = *Angles;
    }
    if( Scale != nullptr
     && Scale->x > 0.0f && Scale->y > 0.0f && Scale->z > 0.0f ) {
        m_scale.x *= Scale->x;
        m_scale.y *= Scale->y;
        m_scale.z *= Scale->z;
    }
    if( false == Transition ) {
        m_transition = false;
    }

    update_instanceable_flag();
}

namespace {
// returns true if this animation type mutates per-instance state on the shared
// TSubModel tree, which would make batched rendering unsafe. Most animations
// loaded from .t3d files are global functions of time (clocks, wind, sky) and
// only transform the local modelview matrix — those are safe to share. Camera-
// relative billboards are not: they're computed on the cpu from the modelview of
// the drawn instance, which in a batch is only the submodel-local chain.
// The runtime SetRotate/SetTranslate animations (at_Rotate / at_RotateXYZ /
// at_Translate) are tied to per-instance iAnimOwner and are unsafe to share.
// at_Undefined is the type assigned to .t3d submodels declared with `anim: true`
// (a generic "this submodel is animatable" hint) and to anything else that
// doesn't match a recognised animation keyword — these are driven by event-
// triggered SetRotate/SetTranslate at runtime, which would silently break if
// the model were batched.
bool anim_type_unsafe_for_instancing( TAnimType a ) {
    using enum TAnimType;
    switch( a ) {
    case at_Rotate:
    case at_RotateXYZ:
    case at_Translate:
    case at_DigiClk:    // mutates child submodels via SetRotate
    case at_Undefined:  // `anim: true` / unknown — driven by events
        return true;
    default:
        return false;
    }
}

// returns true if this animation type depends only on global state (simulation
// time, wind, sky) and so gives every instance of the model the same local
// transform. The batch evaluates it once and the per-instance placement comes
// from the instance matrix, the result is the same as with per-instance drawing.
bool anim_type_shared_by_instances( TAnimType a ) {
    using enum TAnimType;
    switch( a ) {
    case at_SecondsJump:
    case at_MinutesJump:
    case at_HoursJump:
    case at_Hours24Jump:
    case at_Seconds:
    case at_Minutes:
    case at_Hours:
    case at_Hours24:
    case at_Wind:
    case at_Sky:
        return true;
    default:
        return false;
    }
}

// recursively walks a submodel tree and returns true if any submodel declares
// an animation type that's unsafe to batch, OR carries the runtime "needs
// animation matrix" flag (iFlags bit 0x4000) for anything else than an animation
// shared by all instances. The flag is set whenever the submodel was tagged as
// animatable in the .t3d file (any `anim:` other than `false`) or had
// WillBeAnimated() called on it during model load. Such a submodel may receive
// per-instance event-driven animation commands at runtime, which the GPU-
// instanced path (one shared submodel tree across all instances) cannot serve.
bool submodel_tree_blocks_instancing( TSubModel const *Sub ) {
    if( Sub == nullptr ) { return false; }
    // a text display shows the text of its instance, a tree shared by all instances can't do that
    if( Sub->eType == TP_TEXT ) { return true; }
    if( anim_type_unsafe_for_instancing( Sub->b_Anim ) ) { return true; }
    // a light point gets the flag at load for its glare, not for an animation of its own. it's drawn only in the translucent pass,
    // by each instance on its own (Render_Alpha()), so with the instanced lights (gfx.instancedlights) it doesn't keep the model out
    if(auto const lightpoint { ( Sub->eType == TP_FREESPOTLIGHT ) && Global.gfx_instancedlights && ( Sub->b_Anim == TAnimType::at_None ) }; ( ( Sub->iFlags & 0x4000 ) != 0 ) && ( false == anim_type_shared_by_instances( Sub->b_Anim ) ) && ( false == lightpoint ) ) { return true; }
    if( submodel_tree_blocks_instancing( Sub->Child ) ) { return true; }
    if( submodel_tree_blocks_instancing( Sub->Next ) ) { return true; }
    return false;
}

// returns true if any submodel of the tree turns to the camera: a billboard is placed from the modelview of the drawn
// instance, which a walk started from the origin of the instance doesn't have
bool submodel_tree_faces_camera( TSubModel const *Sub ) {
    if( Sub == nullptr ) { return false; }
    if( ( Sub->b_Anim == TAnimType::at_Billboard ) || ( Sub->b_aAnim == TAnimType::at_Billboard ) ) { return true; }
    if( submodel_tree_faces_camera( Sub->Child ) ) { return true; }
    if( submodel_tree_faces_camera( Sub->Next ) ) { return true; }
    return false;
}
} // anonymous namespace

int TAnimModel::s_instanceable_total = 0;
unsigned int TAnimModel::s_instanceable_revoked = 0;
int TAnimModel::s_classified_total = 0;
int TAnimModel::s_rejected_no_pmodel = 0;
int TAnimModel::s_rejected_lights = 0;
int TAnimModel::s_rejected_animlist = 0;
int TAnimModel::s_rejected_animated_submodel = 0;

void TAnimModel::update_instanceable_flag() {
    // The instanceable path skips RaAnimate() entirely and only calls RaPrepare()
    // once per bucket. The conditions below ensure that's safe:
    //   - no lights:        per-instance light state machines must not exist
    //   - no anim list:     per-instance submodel animations must not exist
    //   - no animated submodels in the shared TModel3d
    // Replacable skins, seasonal variants, and submodel replacable-skin material
    // refs are intentionally allowed — they're either passed per-instance via
    // Material() or share global state (season) across all instances.
    m_instanceable = false;
    m_cameraindependent = ( pModel != nullptr ) && ( false == submodel_tree_faces_camera( pModel->Root ) );
    ++s_classified_total;
    if( pModel == nullptr ) { ++s_rejected_no_pmodel; return; }
    // gfx.instancedlights: the lights go with the matrix of each instance (instance_light_bits()), and the instanced walk
    // animates each instance (RaAnimate) and prepares the model with all the parts of the lights shown (RaPrepareInstanced)
    if( ( iNumLights != 0 ) && ( false == Global.gfx_instancedlights ) ) { ++s_rejected_lights; return; }
    // light colours of its own (lightcolors of the node) go onto the shared submodels as the instance is prepared (RaPrepare),
    // which the instances of a bucket don't each get: such an instance is drawn on its own
    if( std::ranges::any_of( m_lightcolors, []( glm::vec3 const &Colour ) { return Colour.r >= 0.f; } ) ) { ++s_rejected_lights; return; }
    if( !m_animlist.empty() ) { ++s_rejected_animlist; return; }
    if( submodel_tree_blocks_instancing( pModel->Root ) ) { ++s_rejected_animated_submodel; return; }
    m_instanceable = true;
    ++s_instanceable_total;
}

void TAnimModel::draw_alone() {

    if( m_instanceable ) {
        ++s_instanceable_revoked;
        m_instanceable = false;
        ++scene::node_state_version;
    }
}

std::shared_ptr<TAnimContainer> TAnimModel::AddContainer(std::string const &Name)
{ // dodanie sterowania submodelem dla egzemplarza
    if( ( pModel == nullptr ) && ( false == m_deferredmodel.empty() ) ) {
        // the model of a test run without the assets, read now for its part an event animates (its layout only, see
        // TModel3d::LoadFromBinFile())
        pModel = TModelsManager::GetModel( std::exchange( m_deferredmodel, std::string{} ) );
    }
    if (!pModel)
		return nullptr;
    if (TSubModel *tsb = pModel->GetFromName(Name); tsb)
    {
		auto tmp = std::make_shared<TAnimContainer>();
        tmp->Init(tsb);
		m_animlist.push_back(tmp);
		mark_altered();
		// containers are added by events after the instance was loaded and bucketed;
		// the instanced path skips RaAnimate(), so this instance has to be drawn on its own
		if( m_instanceable ) { ++s_instanceable_revoked; }
		m_instanceable = false;
		++scene::node_state_version;
		return tmp;
    }
	return nullptr;
}

std::shared_ptr<TAnimContainer> TAnimModel::GetContainer(std::string const &Name)
{ // szukanie/dodanie sterowania submodelem dla egzemplarza
	if (true == Name.empty())
		return !m_animlist.empty() ? m_animlist.front() : nullptr; // pobranie pierwszego (dla obrotnicy)

	for (auto entry : m_animlist) {
		if (entry->NameGet() == Name)
			return entry;
	}

	return AddContainer(Name);
}

namespace {

// the time the lights blink by. in the editor the time of the simulation stands still: they go by the time of the frames drawn
double lightClock() {

    return Global.editor_open ? Timer::GetRenderTime() : Timer::GetTime();
}

// whether a light in the state goes on and off by itself
bool blinks( float const State ) {

    using enum TLightState;
    float modeintegral;
    float const modefractional = std::modf( std::abs( State ), &modeintegral );
    auto const mode = static_cast<TLightState>( modeintegral );
    if( mode == ls_Dark || mode == ls_Home ) { return false; } // light threshold modes don't use timers
    return ( mode != ls_Off && mode != ls_On ) || modefractional >= 0.01f;
}

} // namespace

// how long a light of the mode is on and off in each of its periods
// interpretacja ułamka zależnie od typu
// case ls_Off: ustalenie czasu migotania, t<1s (f>1Hz), np. 0.1 => t=0.1 (f=10Hz)
// case ls_On: ustalenie wypełnienia ułamkiem, np. 1.25 => zapalony przez 1/4 okresu
// case ls_Blink: ustalenie częstotliwości migotania, f<1Hz (t>1s), np. 2.2 => f=0.2Hz (t=5s)
std::pair<float, float> TAnimModel::lightPeriod( TLightState const Mode, float const Fraction ) const {

    if( Fraction < 0.01f ) {
        return { fOnTime, fOffTime };
    }
    using enum TLightState;
    switch( Mode ) {
        case ls_Off: {
            return { Fraction * 0.5f, Fraction * 0.5f };
        }
        case ls_On: {
            return { Fraction * ( fOnTime + fOffTime ), ( 1 - Fraction ) * ( fOnTime + fOffTime ) };
        }
        case ls_Blink: {
            return { 0.5f / Fraction, 0.5f / Fraction };
        }
        default: {
            return { fOnTime, fOffTime };
        }
    }
}

// moves the timer of a light by the time gone by, and its brightness by the time of the frame
void TAnimModel::animateLight( int const Light, double const Timedelta, double const Elapsed, bool const Transition ) {

    using enum TLightState;
    float modeintegral;
    float const modefractional = std::modf( std::abs( lsLights[ Light ] ), &modeintegral );
    auto const mode = static_cast<TLightState>( modeintegral );
    if( mode == ls_Dark || mode == ls_Home ) { return; } // light threshold modes don't use timers

    auto const [ ontime, offtime ] { lightPeriod( mode, modefractional ) };
    // Determine whether the light is currently on and update the timers
    bool on { mode == ls_On };
    if( blinks( lsLights[ Light ] ) ) {
        float &timer { m_lighttimers[ Light ] };
        timer = static_cast<float>( fmod( timer + Elapsed, ontime + offtime ) ); // 0..(ontime+offtime)
        auto const time = static_cast<float>( fmod( timer + ( lsLights[ Light ] > 0.f ? 0.f : 0.5f ), ontime + offtime ) ); // time with correction for phase shift for negative light values
        on = time < ontime;
    }
    // Update the light brightness
    float &opacity { m_lightopacities[ Light ] };
    if( on ) {
        float const transitionontime = std::min( 0.25f, std::min( ontime, offtime ) * 0.95f );
        opacity = static_cast<float>( opacity + ( Transition ? Timedelta / transitionontime : 1.0 ) ); // increase to max value
    }
    else {
        float const transitionofftime = std::min( 0.45f, std::min( ontime, offtime ) * 0.95f );
        opacity = static_cast<float>( opacity - ( Transition ? Timedelta / transitionofftime : 1.0 ) ); // reduce to zero
    }
    // Clamp the opacity
    opacity = std::clamp( opacity, 0.f, 1.f );
}

void TAnimModel::spreadLights() {

    // the same place gives the same moment in every run, and the lights of one instance keep theirs against each other
    auto const &place { location() };
    auto const spread { place.x * 0.6180339887 + place.z * 0.7548776662 };
    auto const share { spread - std::floor( spread ) };
    for( int idx = 0; idx < iNumLights; ++idx ) {
        // the lights of a level crossing are switched on by events, all at once, and blink together
        if( m_lightsswitched[ idx ] || false == blinks( lsLights[ idx ] ) ) { continue; }
        float modeintegral;
        float const modefractional = std::modf( std::abs( lsLights[ idx ] ), &modeintegral );
        auto const [ ontime, offtime ] { lightPeriod( static_cast<TLightState>( modeintegral ), modefractional ) };
        m_lighttimers[ idx ] = static_cast<float>( share * ( ontime + offtime ) );
    }
}

// przeliczenie animacji - jednorazowo na klatkę
void TAnimModel::RaAnimate( unsigned int const Framestamp ) {
    
    if( Framestamp == m_framestamp ) { return; }

    // in the editor the time of the simulation stands still: the lamps blink and fade by the time of the frames drawn
    auto const timedelta { Global.editor_open ? Timer::GetDeltaRenderTime() : Timer::GetDeltaTime() };
    // the opacities change step by step from where they are, and they start at 1. the first time the instance is
    // drawn its lights take their current state at once, whether it came from the definition or from an event since:
    // a fade from 1 showed a light that is off as lit for a moment, the first time it came into view
    bool const transition { m_transition && m_lightsanimated };
    if( false == m_lightsanimated ) {
        spreadLights();
    }
    // the timers catch up with the frames the model wasn't drawn in: lights switched on together blink together, whichever of
    // them the player had in sight
    auto const now { lightClock() };
    auto const elapsed { std::max( 0.0, now - m_lightclock ) };
    m_lightclock = now;
    // so do the opacities, or a light switched over out of sight would show its old state for a moment as it comes into view
    auto const fading { elapsed - timedelta > missedTimeMin ? elapsed : timedelta };

    for( int idx = 0; idx < iNumLights; ++idx ) {
        animateLight( idx, fading, elapsed, transition );
    }
    m_lightsanimated = true;

    // Ra 2F1I: to by można pomijać dla modeli bez animacji, których jest większość
	for (const auto entry : m_animlist) {
		if (!entry->evDone) // jeśli jest bez eventu
			entry->UpdateModel(); // przeliczenie animacji każdego submodelu
	}

    m_framestamp = Framestamp;
}

// aktualizujemy submodele w zaleznosci od aktualnej porty roku
void TAnimModel::on_season_update() {
	if (this->sm_winter_variant != nullptr) // pokazujemy wariant zimowy
		this->sm_winter_variant->SetVisibilityLevel(Global.SeasonShown() == "winter:" ? 1 : 0, true, false);
	if (this->sm_spring_variant != nullptr) // pokazujemy wariant wiosenny
		this->sm_spring_variant->SetVisibilityLevel(Global.SeasonShown() == "spring:" ? 1 : 0, true, false);
	if (this->sm_summer_variant != nullptr) // pokazujemy wariant letni
		this->sm_summer_variant->SetVisibilityLevel(Global.SeasonShown() == "summer:" ? 1 : 0, true, false);
	if (this->sm_autumn_variant != nullptr) // pokazujemy wariant jesienny
		this->sm_autumn_variant->SetVisibilityLevel(Global.SeasonShown() == "autumn:" ? 1 : 0, true, false);
}

namespace {

// whether it's dark enough for a light of a threshold mode, with the threshold in the fraction of its state
bool darkEnough( float const State, TLightState const Mode ) {

    auto const base { static_cast<float>( Mode ) };
    return Global.fLuminance - std::max( 0.f, Global.Overcast - 1.f ) <= ( State == base ? DefaultDarkThresholdLevel : State - base );
}

// shows the lit and the dark part of a light faded to its opacity, those there are
void showFaded( TSubModel *Lit, TSubModel *Dark, float const Opacity ) {

    if( Lit != nullptr ) {
        Lit->iVisible = Opacity > 0.f;
        Lit->SetVisibilityLevel( Opacity, true, false );
    }
    if( Dark != nullptr ) {
        Dark->iVisible = Opacity < 1.f;
        Dark->SetVisibilityLevel( 1.f, true, false );
    }
}

} // namespace

// shows the parts of a light in the state it's in
void TAnimModel::prepareLight( int const Light ) const {

    auto *const lit { LightsOn[ Light ] };
    auto *const dark { LightsOff[ Light ] };
    using enum TLightState;
    if( auto const lightmode { static_cast<TLightState>( static_cast<int>( std::abs( lsLights[ Light ] ) ) ) }; lightmode < ls_Dark ) {
        showFaded( lit, dark, m_lightopacities[ Light ] );
    }
    else {
        bool state { false }; // stan światła
        if( lightmode == ls_Dark ) {
            // zapalone, gdy ciemno
            state = darkEnough( lsLights[ Light ], ls_Dark );
        }
        else if( lightmode == ls_Home ) {
            // like ls_dark but off late at night
            // force the lights off between 1-5am
            auto const simulationhour { simulation::Time.data().wHour };
            state = darkEnough( lsLights[ Light ], ls_Home ) && ( simulationhour < 1 || simulationhour >= 5 );
        }
        // whole, with the parts of the light: the submodels are shared, and another instance may have left them faded. the opacity
        // isn't used, as these modes don't move it and it stays where the mode before left it, at none after a light switched off
        showFaded( lit, dark, state ? 1.f : 0.f );
    }
    // potentially modify freespot colors
    if( lit != nullptr ) {
        lit->SetDiffuseOverride( m_lightcolors[ Light ], true );
    }
}

void TAnimModel::RaPrepare()
{ // ustawia światła i animacje we wzorcu modelu przed renderowaniem egzemplarza
	if ((pModel != nullptr) && ((iNumLights > 0) || (false == m_animlist.empty()) || (false == editorPoses.Empty())))
	{
		// the lights and animations of this instance are set in the submodels the other instances share
		pModel->StateSet();
	}
	if (Global.UpdateMaterials)
	    on_season_update();
    for (int i = 0; i < iNumLights; ++i)
    {
        prepareLight( i );
    }
    TSubModel::iInstance = reinterpret_cast<std::uintptr_t>( this ); //żeby nie robić cudzych animacji
    // NOTE: scenery models don't pick texture variants of their own, so we clear the seed left by the
    // last rendered vehicle. instanced draws share a single material bind anyway, which would make
    // per instance variants inconsistent between batched and individually drawn models
    TSubModel::iVariantSeed = 0;
    TSubModel::pasText = &asText; // przekazanie tekstu do wyświetlacza (!!!! do przemyślenia)

	// the clips first, then the channels, as they may set the same nodes; an animation event of the scenery on a node (rotate,
	// translate...) takes over from both, a clip which ended or was stopped included, as the later one set on the submodel counts
	apply_clips();
	if( ( pModel != nullptr ) && ( false == pModel->channels().empty() ) ) {
		apply_channels();
	}
	for (auto entry : m_animlist) {
		entry->PrepareModel();
	}
	// the parts the editor shows moving, over what animates them
	editorPoses.Apply();
}

// the state of the lit and the dark part of a numbered light, as RaPrepare() shows them
void TAnimModel::light_parts_shown( int const Light, bool &Lit, bool &Dark ) const {

    using enum TLightState;
    auto const lightmode { static_cast<TLightState>( static_cast<int>( std::abs( lsLights[ Light ] ) ) ) };
    switch( lightmode ) {
        case ls_On:
        case ls_Off:
        case ls_Blink: {
            // RaPrepare() fades the lit part in over the dark one; an instance shows one part or the other, whole, so the two
            // switch over at half the fade. both opaque at once, the order of the draws would pick the one seen
            Lit = m_lightopacities[ Light ] >= 0.5f;
            Dark = false == Lit;
            return;
        }
        case ls_Dark:
        case ls_Home: {
            auto const base { static_cast<float>( lightmode ) };
            auto state {
                Global.fLuminance - std::max( 0.f, Global.Overcast - 1.f ) <= ( lsLights[ Light ] == base ? DefaultDarkThresholdLevel : lsLights[ Light ] - base ) };
            if( lightmode == ls_Home ) {
                // like ls_dark but off late at night
                auto const simulationhour { simulation::Time.data().wHour };
                state = state && ( simulationhour < 1 || simulationhour >= 5 );
            }
            Lit = state;
            Dark = false == state;
            return;
        }
        default: {
            // the modes past home leave the light dark (RaPrepare())
            Lit = false;
            Dark = true;
            return;
        }
    }
}

bool TAnimModel::play_clip( std::string_view const Name, float const Speed, float const From ) {

    if( pModel == nullptr ) { return false; }
    auto const &clips { pModel->clips() };
    // the name regardless of case, as the submodels are found by theirs
    auto const same { [ Name ]( animation::clip const &Clip ) {
        return std::ranges::equal( Clip.name, Name, []( char const Left, char const Right ) {
            return std::tolower( static_cast<unsigned char>( Left ) ) == std::tolower( static_cast<unsigned char>( Right ) ); } ); } };
    auto const found { std::ranges::find_if( clips, same ) };
    if( found == clips.end() ) { return false; }
    auto const index { static_cast<std::size_t>( std::distance( clips.begin(), found ) ) };
    std::erase_if( m_clips, [ index ]( clip_playing const &Playing ) { return Playing.clip == index; } );
    // started as long before now as From takes at the pace; a pace of 0 holds the clip at its start and a negative one runs it
    // backwards, as before, From counted only for a clip going forwards
    auto const ahead { Speed > 0.f ? static_cast<double>( From / Speed ) : 0.0 };
    m_clips.emplace_back(index, Timer::GetTime() - ahead, Speed);
    m_autoplaystarted = true;
    return true;
}

void TAnimModel::stop_clips() {

    // the clips are held where they are, not dropped: the pose lives in the submodels the instances of the model share, so the
    // nodes of this instance are set again for each of its draws (apply_clips()), or another instance playing a clip would leave
    // them at rest
    auto const now { Timer::GetTime() };
    for( auto &playing : m_clips ) {
        if( false == playing.held.has_value() ) {
            playing.held = ( now - playing.start ) * playing.speed;
        }
    }
    m_autoplaystarted = true;
}

bool TAnimModel::set_channel( std::string_view const Name, float const Value ) {

    if( pModel == nullptr ) { return false; }
    auto const &channels { pModel->channels() };
    // the name regardless of case, as the submodels are found by theirs
    auto const same { [ Name ]( animation::channel const &Channel ) {
        return std::ranges::equal( Channel.name, Name, []( char const Left, char const Right ) {
            return std::tolower( static_cast<unsigned char>( Left ) ) == std::tolower( static_cast<unsigned char>( Right ) ); } ); } };
    auto const found { std::ranges::find_if( channels, same ) };
    if( found == channels.end() ) { return false; }
    if( m_channels.size() != channels.size() ) {
        m_channels.resize( channels.size() );
        std::ranges::transform( channels, m_channels.begin(), &animation::channel::initial );
    }
    auto const index { static_cast<std::size_t>( std::distance( channels.begin(), found ) ) };
    m_channels[ index ] = animation::channel_value( *found, Value );
    return true;
}

namespace {

// sets the submodel of the joint for the value of its binding; one the model doesn't have is left out
void apply_joint( TSubModel *Root, int const Count, animation::joint_binding const &Joint, float const Target ) {

    if( ( Joint.node >= 0 ) && ( Joint.node < Count ) ) {
        Root[ Joint.node ].SetClipTransform( animation::joint_transform( Joint, Target ) );
    }
}

// sets the submodels of the clip as they are at the share of its duration
void apply_clip_share( TSubModel *Root, int const Count, animation::clip const &Clip, float const Share ) {

    auto const time { std::clamp( Share, 0.f, 1.f ) * Clip.duration };
    for( auto const &node : Clip.nodes ) {
        if( ( node.node >= 0 ) && ( node.node < Count ) ) {
            Root[ node.node ].SetClipTransform( animation::local_transform( Clip, node, time ) );
        }
    }
}

} // namespace

void TAnimModel::apply_channels() {

    auto const &channels { pModel->channels() };
    auto const &clips { pModel->clips() };
    auto *root { pModel->GetSMRoot() };
    auto const count { pModel->submodel_count() };
    for( std::size_t idx = 0; idx < channels.size(); ++idx ) {
        auto const &channel { channels[ idx ] };
        auto const value { idx < m_channels.size() ? m_channels[ idx ] : channel.initial };
        for( auto const &binding : channel.bindings ) {
            auto const target { value * binding.scale + binding.offset };
            if( binding.target == animation::binding_target::joint ) {
                apply_joint( root, count, binding.joint, target );
            }
            else if( binding.clip < clips.size() ) {
                apply_clip_share( root, count, clips[ binding.clip ], target );
            }
        }
    }
}

void TAnimModel::apply_clips() {

    if( ( pModel == nullptr ) || pModel->clips().empty() ) { return; }
    auto const &clips { pModel->clips() };
    auto const now { Timer::GetTime() };
    if( false == m_autoplaystarted ) {
        // the clips to play on their own start with the first time the instance is drawn, all at the same time
        m_autoplaystarted = true;
        for( std::size_t idx = 0; idx < clips.size(); ++idx ) {
            if( clips[ idx ].autoplay ) {
                m_clips.emplace_back(idx, now, 1.f);
            }
        }
    }
    auto *root { pModel->GetSMRoot() };
    auto const count { pModel->submodel_count() };
    for( auto const &playing : m_clips ) {
        if( playing.clip >= clips.size() ) { continue; }
        auto const &clip { clips[ playing.clip ] };
        auto const time { animation::clip_time( clip, playing.held.value_or( ( now - playing.start ) * playing.speed ) ) };
        for( auto const &node : clip.nodes ) {
            if( ( node.node < 0 ) || ( node.node >= count ) ) { continue; }
            root[ node.node ].SetClipTransform( animation::local_transform( clip, node, time ) );
        }
    }
}

std::uint32_t TAnimModel::instance_light_bits() const {

    if( iNumLights == 0 ) { return 0; }
    // bits 0-7 the lit parts shown, bits 8-15 the dark parts, in the mantissa of a float of exponent 128 (0x40000000, a value
    // between 2 and 4): a normal number, which the culling of the gpu carries through its matrix products whole, where one of
    // these bits alone would be a denormal it may flush to zero (shaders, instance_hides_part())
    std::uint32_t bits { 0x40000000u };
    for( int idx = 0; idx < std::min( iNumLights, iMaxNumLights ); ++idx ) {
        bool lit { false };
        bool dark { false };
        light_parts_shown( idx, lit, dark );
        bits |= ( lit ? 1u << idx : 0u ) | ( dark ? 1u << ( 8 + idx ) : 0u );
    }
    return bits;
}

void TAnimModel::RaPrepareInstanced() {
    // as RaPrepare(), with both parts of every light shown and opaque: the shaders hide the ones each instance doesn't show
    RaPrepare();
    for( int idx = 0; idx < iNumLights; ++idx ) {
        for( auto *part : { LightsOn[ idx ], LightsOff[ idx ] } ) {
            if( part == nullptr ) { continue; }
            part->iVisible = 1;
            part->SetVisibilityLevel( 1.f, true, false );
        }
    }
}

glm::mat4 const &TAnimModel::rotation_scale() {

    if( ( false == m_rotationscalevalid ) || ( vAngle != m_rotationscaleangles ) || ( m_scale != m_rotationscalescale ) ) {
        // same order as the per-instance render path, after the axes of the scenery where it was put on a curved body
        glm::mat4 transform( 1.0f );
        if( m_hasbasis ) { transform = glm::mat4( glm::mat3( m_basis ) ); }
        if( vAngle.y != 0.0f ) { transform = glm::rotate( transform, glm::radians( vAngle.y ), glm::vec3( 0.f, 1.f, 0.f ) ); }
        if( vAngle.x != 0.0f ) { transform = glm::rotate( transform, glm::radians( vAngle.x ), glm::vec3( 1.f, 0.f, 0.f ) ); }
        if( vAngle.z != 0.0f ) { transform = glm::rotate( transform, glm::radians( vAngle.z ), glm::vec3( 0.f, 0.f, 1.f ) ); }
        if( m_scale != glm::vec3( 1.0f ) ) { transform = glm::scale( transform, m_scale ); }
        m_rotationscale = transform;
        m_rotationscaleangles = vAngle;
        m_rotationscalescale = m_scale;
        m_rotationscalevalid = true;
    }
    return m_rotationscale;
}

int TAnimModel::Flags() const
{ // informacja dla TGround, czy ma być w Render, RenderAlpha, czy RenderMixed
    int i = pModel ? pModel->Flags() : 0; // pobranie flag całego modelu
    if( m_materialdata.replacable_skins[ 1 ] > 0 ) // jeśli ma wymienną teksturę 0
        i |= (i & 0x01010001) * (m_materialdata.textures_alpha & 1 ? 0x20 : 0x10);
    return i;
}

//---------------------------------------------------------------------------

int TAnimModel::TerrainCount() const
{ // zliczanie kwadratów kilometrowych (główna linia po Next) do tworznia tablicy
    return pModel ? pModel->TerrainCount() : 0;
}

TSubModel * TAnimModel::TerrainSquare(int n)
{ // pobieranie wskaźników do pierwszego submodelu
    return pModel ? pModel->TerrainSquare(n) : nullptr;
}

//---------------------------------------------------------------------------
void TAnimModel::LightSet(int const n, float const v)
{ // ustawienie światła (n) na wartość (v)
    if( ( n < 0 ) || ( n >= iMaxNumLights ) ) {
        return; // przekroczony zakres
    }
    if( blinks( v ) && false == blinks( lsLights[ n ] ) ) {
        // the period starts now, though the timer is moved on only when the model is drawn
        m_lighttimers[ n ] = static_cast<float>( m_lightclock - lightClock() );
        m_lightsswitched[ n ] = true;
    }
    lsLights[ n ] = v;
}

void TAnimModel::LampParts( std::vector<TSubModel const *> &Parts ) const {
    for( int idx = 0; idx < iNumLights; ++idx ) {
        if( LightsOn[ idx ] != nullptr ) {
            Parts.emplace_back( LightsOn[ idx ] );
        }
    }
}

std::optional<std::tuple<float, float, std::optional<glm::vec3>> > TAnimModel::LightGet(const int n)
{
	if (n < 0 || n >= iMaxNumLights)
		return std::nullopt;
	if (!LightsOn[n] && !LightsOff[n])
		return std::nullopt;

	std::optional<glm::vec3> color;

	if (m_lightcolors[n].r >= 0.0f)
		color.emplace(m_lightcolors[n]);

	if (!color && LightsOn[n])
		color = LightsOn[n]->GetDiffuse();

	return std::make_tuple(lsLights[n], m_lightopacities[n], color);
}

std::size_t instance_table::place_of(TAnimModel const *Item)
{
	auto const stands{[this](TAnimModel const *Model) { return Model->m_tableplace < m_items.size() && m_items[Model->m_tableplace] == Model; }};
	// one which was never put in the table
	if (Item->m_tableplace == TAnimModel::no_place)
		return m_items.size();
	if (false == stands(Item))
	{
		// the places changed since, as a region of the logic was let go of or loaded again (world.regions)
		for (std::uint32_t place{0}; auto *model : m_items)
		{
			if (model != nullptr)
				model->m_tableplace = place;
			++place;
		}
	}
	return stands(Item) ? Item->m_tableplace : m_items.size();
}

std::vector<TAnimModel const *> instance_table::altered()
{
	std::vector<std::pair<std::size_t, TAnimModel const *>> found;
	for (auto const *entry{altered_model::first()}; entry != nullptr; entry = entry->next())
	{
		if (auto const place{place_of(entry->model())}; place < m_items.size())
			found.emplace_back(place, entry->model());
	}
	std::ranges::sort(found);
	std::vector<TAnimModel const *> models;
	models.reserve(found.size());
	std::ranges::transform(found, std::back_inserter(models), [](auto const &Entry) { return Entry.second; });
	return models;
}

void TAnimModel::SkinSet( int const Index, material_handle const Material ) {

    auto const skin { std::clamp( Index, 1, 4 ) };
    m_materialdata.replacable_skins[ skin ] = Material;
    m_skinschanged[ skin - 1 ] = true;
    mark_altered();
    // the instance stays in the bucket of its old skin set, where it would get the textures of the batch
    if( m_instanceable ) { ++s_instanceable_revoked; }
    m_instanceable = false;
    ++scene::node_state_version;
}

void TAnimModel::AnimUpdate(double)
{ // wykonanie zakolejkowanych animacji, nawet gdy modele nie są aktualnie wyświetlane
	acAnimList.remove_if([](std::weak_ptr<TAnimContainer> ptr)
	{
		std::shared_ptr<TAnimContainer> container = ptr.lock();
		if (!container)
			return true;

		container->UpdateModel(); // na razie bez usuwania z listy, bo głównie obrotnica na nią wchodzi
		return false;
	});
}

// radius() subclass details, calculates node's bounding radius.
// For non-uniform scale we use the largest axis factor so the bounding sphere
// fully contains the scaled model — undersizing would cause incorrect culling.
float
TAnimModel::radius_() const {

    if( pModel == nullptr ) { return 0.f; }
    float const max_scale = std::max( { m_scale.x, m_scale.y, m_scale.z } );
    // what the wind can take a tree of TreeGenX beyond its bounds isn't scaled with the node
    return pModel->bounding_radius() * max_scale + pModel->sway_reach();
}

// serialize() subclass details, sends content of the subclass to provided stream
void
TAnimModel::serialize_( std::ostream &Output ) const {

    // TODO: implement
}
// deserialize() subclass details, restores content of the subclass from provided stream
void
TAnimModel::deserialize_( std::istream &Input ) {

    // TODO: implement
}

// export() subclass details, sends basic content of the class in legacy (text) format to provided stream.
// Smart export: omit fields that match defaults so reloaded scenarios stay clean.
//   - if X and Z rotation are zero, fold Y rotation into the 4th token slot
//     (the legacy `node ... model X Y Z <rotation.y> ...` format) and skip the
//     `angles` block entirely
//   - if any axis of rotation needs all three components, emit `angles X Y Z`
//   - emit `scale X Y Z` only when m_scale isn't (1,1,1)
std::optional<TAnimModel::surroundings_appearance>
TAnimModel::surroundings() const {

    // lights and their states, or a skin given some other way than by the definition, are more than a record keeps
    if( pModel == nullptr || iNumLights != 0 ) { return std::nullopt; }
    if( m_skintoken.empty() && m_materialdata.replacable_skins[ 1 ] != null_handle ) { return std::nullopt; }
    if( m_rangesquaredmax >= std::numeric_limits<double>::max() ) { return std::nullopt; }
    surroundings_appearance result;
    // the model file as the export writes it, which Load() takes back
    result.model = pModel->NameGet() + ".t3d";
    if( result.model.find( paths::models ) == 0 ) {
        result.model.erase( 0, std::string{ paths::models }.size() );
    }
    result.skin = ( m_skintoken.empty() ? std::string { "none" } : m_skintoken );
    result.range_max = static_cast<float>( std::sqrt( m_rangesquaredmax ) );
    result.range_min = static_cast<float>( std::sqrt( m_rangesquaredmin ) );
    return result;
}

// the file of the 3d shape the way the definition of the node names it
std::string
TAnimModel::exportedModel() const {

    if( pModel == nullptr ) {
        // a model which couldn't be read goes out as it came in, so the scenery finds it once its file is there
        return m_missingmodel.empty() ? "none" : m_missingmodel;
    }
    // a tree of TreeGenX goes out as its variant, not as the model made for the time of the year it was loaded at
    if( auto const variant { treegenx::variant_of( ToLower( pModel->NameGet() ) ) }; false == variant.empty() ) {
        return variant + ".t3d";
    }
    auto modelfile { pModel->NameGet() + ".t3d" }; // rainsted requires model file names to include an extension
    if( modelfile.starts_with( paths::models ) ) {
        // don't include 'models/' in the path
        modelfile.erase( 0, std::string_view{ paths::models }.size() );
    }
    return modelfile;
}

// the skin goes out the way it came in. the materials it was turned into can't give it back: they don't tell
// a set of skins from a single one, a text for a display from no skin at all, or what a texture was to be generated from
std::string
TAnimModel::exportedSkin() const {

    if( false == m_skintoken.empty() ) { return m_skintoken; }
    if( m_materialdata.replacable_skins[ 1 ] == null_handle ) { return "none"; }

    auto texturefile { GfxRenderer->Material( m_materialdata.replacable_skins[ 1 ] )->GetName() };
    if( texturefile.starts_with( paths::textures ) ) {
        // don't include 'textures/' in the path
        texturefile.erase( 0, std::string_view{ paths::textures }.size() );
    }
    return texturefile;
}

// the states of the lights and the colors given to them, the way they're read
void
TAnimModel::exportLights( std::ostream &Output ) const {

    // those of a model which couldn't be read, the way they came in
    Output << m_missinglights;
    // light submodels activation configuration
    if( iNumLights > 0 ) {
        Output << "lights ";
        for( int lightidx = 0; lightidx < iNumLights; ++lightidx ) {
            Output << lsLights[ lightidx ] << ' ';
        }
    }
    // colors given to the lights; goes right after the lights, the way it's read
    std::span const colors { m_lightcolors.data(), static_cast<std::size_t>( iNumLights ) };
    if( std::ranges::none_of( colors, []( glm::vec3 const &Color ) { return Color.r >= 0.f; } ) ) { return; }

    Output << "lightcolors ";
    for( auto const &color : colors ) {
        if( color.r < 0.f ) {
            // the light was left with the color the model gives it
            Output << "-1 ";
            continue;
        }
        auto const component = []( float const Value ) { return std::clamp( static_cast<int>( std::lround( Value * 255.f ) ), 0, 255 ); };
        Output << std::format( "{:06x} ", component( color.r ) << 16 | component( color.g ) << 8 | component( color.b ) );
    }
}

void
TAnimModel::export_as_text_( std::ostream &Output ) const {

    // the three decimals are for the model alone, what is written after it has its own
    scene::exact_places const format { Output };
    // header
    Output << "model ";

    // location and rotation. The 4th token after location is a legacy
    // shorthand for the Y rotation. We use it (and skip the angles block)
    // whenever the rotation is purely around Y, which is the common case.
    bool const xz_rotation_zero = vAngle.x == 0.0f && vAngle.z == 0.0f;
    Output << std::fixed << std::setprecision( 3 )
        << location().x << ' '
        << location().y << ' '
        << location().z << ' '
        << ( xz_rotation_zero ? vAngle.y : 0.0f ) << ' ';

    // 3d shape
    Output << exportedModel() << ' ';
    // texture
    if( auto const texturefile { exportedSkin() }; contains( texturefile, ' ' ) ) {
        Output << "\"" << texturefile << "\"" << ' ';
    }
    else {
        Output << texturefile << ' ';
    }
    exportLights( Output );
    // potential light transition switch
    if( false == m_transition ) {
        Output << "notransition" << ' ';
    }
    // angles directive only when X or Z are rotated — otherwise the Y angle
    // already lives in the 4th token slot above.
    if( false == xz_rotation_zero ) {
        Output << "angles "
            << vAngle.x << ' '
            << vAngle.y << ' '
            << vAngle.z << ' ';
    }
    // scale directive only when actually scaled — keeps default-scale models
    // from being polluted with redundant `scale 1 1 1` entries on every save.
    if( m_scale.x != 1.0f || m_scale.y != 1.0f || m_scale.z != 1.0f ) {
        Output << "scale "
            << m_scale.x << ' '
            << m_scale.y << ' '
            << m_scale.z << ' ';
    }
    // footer
    Output
        << "endmodel"
        << "\n";
}

//---------------------------------------------------------------------------
