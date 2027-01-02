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
    Copyright (C) 2001-2004  Marcin Wozniak

*/

#include "stdafx.h"
#include "vehicle/Gauge.h"
#include "utilities/utilities.h"
#include "utilities/datanumber.h"
#include "vehicle/gaugepositions.h"
#include "vehicle/gaugeduplicates.h"
#include "vehicle/gaugewrap.h"
#include "utilities/parser.h"
#include "model/Model3d.h"
#include "vehicle/DynObj.h"
#include "utilities/Timer.h"
#include "utilities/Logs.h"
#include "rendering/renderer.h"
#include <format>

namespace {

// base part of the definition of a control, the same in the config of fixed size and of block type
struct gauge_config {
    std::string submodelname;
    std::string gaugetypename;
    float scale { 1.f };
    float offset { 0.f };
    float friction { 0.f };
    float endvalue { -1.f };
    float endscale { -1.f };
    bool interpolatescale { false };
};

// all of the base part but the name of the submodel
void read_motion( cParser &Parser, gauge_config &Config ) {

    Config.gaugetypename = Parser.getToken<std::string>( true );
    Parser.getTokens( 3, false );
    Parser
        >> Config.scale
        >> Config.offset
        >> Config.friction;
    if( Config.gaugetypename == "rotvar"
     || Config.gaugetypename == "movvar" ) {
        Config.interpolatescale = true;
        Parser.getTokens( 2, false );
        Parser
            >> Config.endvalue
            >> Config.endscale;
    }
}

TGaugeAnimation animation_type( std::string const &Name ) {

    using enum TGaugeAnimation;
    std::map<std::string, TGaugeAnimation, std::less<>> const gaugetypes {
        { "rot", gt_Rotate },
        { "rotvar", gt_Rotate },
        { "mov", gt_Move },
        { "movvar", gt_Move },
        { "wip", gt_Wiper },
        { "dgt", gt_Digital }
    };
    auto const lookup = gaugetypes.find( Name );
    return lookup != gaugetypes.end() ? lookup->second : gt_Unknown;
}

// the submodel of the first of the names found in the first of the models which has any, with that model
std::pair<TSubModel *, TModel3d const *> find_submodel( std::array<TModel3d *, 2> const &Sources, std::vector<std::string> const &Names ) {

    for( auto const *source : Sources ) {
        if( source == nullptr ) {
            continue;
        }
        for( auto const &name : Names ) {
            if( auto *submodel { source->GetFromName( name ) }; submodel != nullptr ) {
                // got what we wanted, bail out
                return { submodel, source };
            }
        }
    }
    return { nullptr, nullptr };
}

// the submodels showing the digits won't be optimized away
void animate_digits( TSubModel *Submodel ) {

    auto *sm { ( Submodel ? Submodel->ChildGet() : nullptr ) };
    while( sm != nullptr ) {
        // pętla po submodelach potomnych i obracanie ich o kąt zależy od cyfry w (fValue)
        if( sm->pName.size() // musi mieć niepustą nazwę
         && std::isdigit(sm->pName[0]) ) {
            sm->WillBeAnimated(); // wyłączenie optymalizacji
        }
        sm = sm->NextGet();
    }
}

// custom soundproofing in format [ p1, p2, p3, p4, p5, p6 ]
std::array<float, 6> read_soundproofing( cParser &Input ) {

    Input.getTokens( 6, false, "\n\r\t ,;[]" );
    std::array<float, 6> soundproofing {};
    Input
        >> soundproofing[ 0 ]
        >> soundproofing[ 1 ]
        >> soundproofing[ 2 ]
        >> soundproofing[ 3 ]
        >> soundproofing[ 4 ]
        >> soundproofing[ 5 ];
    return soundproofing;
}

// the mouse drags the control to any position between its ends, moving in the given direction to open it
// (MaSzyna-EU07/maszyna#62)
universal_drag::direction read_drag( cParser &Input ) {

    auto const value { Input.getToken<std::string>( true, "\n\r\t  ,;" ) };
    auto const drag { universal_drag::parse( value ) };
    if( false == drag.has_value() ) {
        ErrorLog( "Bad model: unknown drag direction \"" + value + "\" of a cab control, it takes up, down, left, right, yes or no", logtype::model );
    }
    return drag.value_or( universal_drag::direction::none );
}

} // namespace

TGauge::TGauge( sound_source const &Soundtemplate ) :
    m_soundtemplate( Soundtemplate )
{
    m_soundfxincrease = m_soundtemplate;
    m_soundfxdecrease = m_soundtemplate;
    m_soundfxon = m_soundtemplate;
    m_soundfxoff = m_soundtemplate;
}

void TGauge::Init(TSubModel *Submodel, TSubModel *Submodelon, TGaugeAnimation Type, float Scale, float Offset, float Friction, float Value, float const Endvalue, float const Endscale, bool const Interpolatescale )
{ // ustawienie parametrów animacji submodelu
    SubModel = Submodel;
    SubModelOn = Submodelon;
    m_value = Value;
    m_animation = Type;
    m_scale = Scale;
    m_offset = Offset;
    m_friction = Friction;
    m_interpolatescale = Interpolatescale;
    m_endvalue = Endvalue;
    m_endscale = Endscale;

    if( m_animation == TGaugeAnimation::gt_Digital ) {

        animate_digits( SubModel );
        // do the same for the active version
        animate_digits( SubModelOn );
    }
    else {
        // wyłączenie ignowania jedynkowego transformu
        // a banan może być z optymalizacją?
        if( SubModel   != nullptr ) { SubModel->WillBeAnimated(); }
        if( SubModelOn != nullptr ) { SubModelOn->WillBeAnimated(); }
    }
    // pass submodel location to defined sounds
    auto const nulloffset { glm::vec3{} };
    auto const offset { model_offset() };
    for( auto *soundfx : sounds() ) {
        if( soundfx->offset() == nulloffset ) {
            soundfx->offset( offset );
        }
    }
};

std::vector<sound_source *>
TGauge::sounds() {

    std::vector soundfxs = {
        &m_soundfxincrease,
        &m_soundfxdecrease,
        &m_soundfxon,
        &m_soundfxoff
    };
    for( auto &[soundfxkey, soundfxsource] : m_soundfxvalues ) {
        soundfxs.push_back( &soundfxsource );
    }
    return soundfxs;
}

void TGauge::Load( cParser &Parser, TDynamicObject const *Owner, double const mul ) {

    gauge_config config;

    // the control as defined so far in this cab, which a definition marked as its duplicate adds a copy to
    // rather than replacing it (eu07/maszyna#527)
    std::optional<TGauge> original;
    if( gauge_duplicates::adds_copy<TModel3d>( true, m_sourcemodel, Owner->mdKabina, Owner->mdLowPolyInt ) ) {
        original = *this;
    }
    scratch_data scratchpad;

    Parser.getTokens();
    if( Parser.peek() != "{" ) {
        // old fixed size config
        // it has no scaletable: nor drag:, drop the ones of an earlier definition of the same control
        m_scaletable.clear();
        m_drag = universal_drag::direction::none;
        Parser >> config.submodelname;
        read_motion( Parser, config );
    }
    else {
        // new, block type config
        // GE#687: rework the base part into yaml-compatible flow style mapping
        config.submodelname = Parser.getToken<std::string>( false );
        read_motion( Parser, config );
        // new, variable length section
        Load_block( Parser, scratchpad, mul );
    }

    // bind defined sounds with the button owner
    for( auto *soundfx : sounds() ) {
        soundfx->owner( Owner );
    }

	config.scale *= static_cast<float>(mul);
    if( config.interpolatescale ) {
        config.endscale *= static_cast<float>(mul);
    }
    std::array<TModel3d *, 2> const sources { Owner->mdKabina, Owner->mdLowPolyInt };
    // there's a possibility the default submodel was named with _off suffix
    auto const [submodel, source] { find_submodel( sources, { config.submodelname, config.submodelname + "_off" } ) };
    m_sourcemodel = source;
    if( submodel == nullptr ) {
        ErrorLog( "Bad model: failed to locate sub-model \"" + config.submodelname + "\" in 3d model(s) of \"" + Owner->name() + "\"", logtype::model );
    }
    // see if we can locate optional submodel for active state, with _on suffix
    auto *submodelon { find_submodel( sources, { config.submodelname + "_on" } ).first };

    Init( submodel, submodelon, animation_type( config.gaugetypename ), config.scale, config.offset, config.friction, 0, config.endvalue, config.endscale, config.interpolatescale );

    if( scratchpad.duplicate && original ) {
        // a duplicate submodel of the control already defined: the control stays as it was, with one more copy
        // animated along with it. the duplicate's own sounds, if any, are left out so the control isn't heard twice
        auto duplicate { MirrorCopy() };
        *this = std::move( *original );
        m_mirrors.emplace_back( std::move( duplicate ) );
    }

};

void
TGauge::Load_block( cParser &Input, TGauge::scratch_data &Scratchpad, double const Multiplier ) {

    while( true == Load_mapping( Input, Scratchpad ) ) {
        // all work done by while()
    }
    // the values of the table are in the units the config uses for the scale, which the multiplier converts the gauge's value to
    for( auto &point : Scratchpad.scaletable ) {
        point.value = static_cast<float>( point.value / Multiplier );
    }
    gauge_scale::sort( Scratchpad.scaletable );
    m_scaletable = std::move( Scratchpad.scaletable );
    m_drag = Scratchpad.drag;
    // post-deserialization cleanup
    // the volume of the sounds doesn't change as the control moves, so it's enough to set it once
    for( auto *soundfx : sounds() ) {
        soundfx->gain( ( soundfx->m_amplitudeoffset + soundfx->m_amplitudefactor ) * Scratchpad.volume );
    }
    // set provided custom soundproofing to assigned sounds (for sounds without their own custom soundproofing)
    if( false == Scratchpad.soundproofing.has_value() ) { return; }
    for( auto *soundfx : sounds() ) {
        if( !soundfx->soundproofing() ) {
            soundfx->soundproofing() = Scratchpad.soundproofing;
        }
    }
}

void
TGauge::Load_type( cParser &Input ) {

    using enum TGaugeType;
    static std::map<std::string, TGaugeType, std::less<>> const gaugetypes {
        { "push", push },
        { "impulse", push },
        { "return", push },
        { "delayed", push_delayed },
        { "pushtoggle", pushtoggle }
    };
    auto const lookup { gaugetypes.find( Input.getToken<std::string>( true, "\n\r\t  ,;" ) ) };
    m_type = lookup != gaugetypes.end() ? lookup->second : toggle; // "toggle" and default
    m_typedeclared = true;
}

void
TGauge::Load_sound( cParser &Input, std::string_view const Key ) {

    using enum sound_type;
    if( Key == "soundinc:" ) {
        m_soundfxincrease.deserialize( Input, single );
    }
    else if( Key == "sounddec:" ) {
        m_soundfxdecrease.deserialize( Input, single );
    }
    else if( Key == "soundon:" ) {
        m_soundfxon.deserialize( Input, single );
    }
    else if( Key == "soundoff:" ) {
        m_soundfxoff.deserialize( Input, single );
    }
    else if( Key.starts_with("sound") ) {
        // sounds assigned to specific gauge values, defined by key soundX: where X = value
        auto const indexstart { Key.find_first_of( "-1234567890" ) };
        auto const indexend { Key.find_first_not_of( "-1234567890", indexstart ) };
        if( indexstart != std::string_view::npos ) {
            m_soundfxvalues.try_emplace(
                std::stoi( std::string { Key.substr( indexstart, indexend - indexstart ) } ),
                sound_source( m_soundtemplate ).deserialize( Input, single ) );
        }
    }
}

bool
TGauge::Load_mapping( cParser &Input, TGauge::scratch_data &Scratchpad ) {

    // token can be a key or block end
    auto const key { Input.getToken<std::string>( true, "\n\r\t  ,;" ) };
    if( true == key.empty() || key == "}" ) { return false; }
    // if not block end then the key is followed by assigned value or sub-block
    if( key == "duplicate:" ) {
        // the definition is another submodel of the control defined before it, rather than its replacement
        auto const duplicate { Input.getToken<std::string>( true, "\n\r\t  ,;" ) };
        Scratchpad.duplicate = gauge_duplicates::is_duplicate( duplicate );
    }
    else if( key == "type:" ) {
        Load_type( Input );
    }
    else if( key == "soundproofing:" ) {
        Scratchpad.soundproofing = read_soundproofing( Input );
    }
    else if( key == "amplitudefactor:" ) {
        auto const volume { Input.getToken<std::string>( true, "\n\r\t  ,;" ) };
        Scratchpad.volume = data_number::read_from( volume, 1.f, "amplitudefactor of a cab control", Input, logtype::sound );
    }
    else if( key == "drag:" ) {
        Scratchpad.drag = read_drag( Input );
    }
    else if( key == "scaletable:" ) {
        // non-uniform scale in format [ value1 scaled1, value2 scaled2, ... ]
        return Load_scaletable( Input, Scratchpad );
    }
    else {
        Load_sound( Input, key );
    }
    return true; // return value marks a key: value pair was extracted, nothing about whether it's recognized
}

// imports the optional non-uniform scale (MaSzyna-EU07/maszyna#74); returns false if it ran into the end of the block
bool
TGauge::Load_scaletable( cParser &Input, TGauge::scratch_data &Scratchpad ) {

    auto table { gauge_scale::read( Input ) };
    if( table.malformed || false == table.closed || table.points.size() < 2 ) {
        ErrorLog( "Bad model: malformed scaletable of a gauge, it needs [ value scaled, value scaled, ... ] with at least two pairs", logtype::model );
    }
    if( table.points.size() >= 2 ) {
        Scratchpad.scaletable = std::move( table.points );
    }
    return false == table.block_end;
}

// ustawienie wartości docelowej. plays provided fallback sound, if no sound was defined in the control itself
bool
TGauge::UpdateValue( float fNewDesired, std::optional<sound_source> &Fallbacksound ) {

    if (false == UpdateValue( fNewDesired ) && Fallbacksound) {
        Fallbacksound->play( m_soundtype );
        return true;
    }
    return false;
}

bool
TGauge::UpdateValue( float fNewDesired ) {

    auto const desiredtimes100 = static_cast<int>( std::round( 100.0 * fNewDesired ) );
    auto const previoustimes100 = static_cast<int>( std::round( 100.0 * m_targetvalue ) );
    if( desiredtimes100 == previoustimes100 ) {
        return true;
    }
    m_targetvalue = fNewDesired;
    if( desiredtimes100 % 100 != 0 ) {
        // toggle the control to continous range/exclusive sound mode from now on
        m_soundtype = sound_flags::exclusive;
    }
    // if there's any sound associated with a position reached on the way to the new requested value, play it
    // check value-specific table first...
    if( auto const reached = gauge_positions::last_reached( m_soundfxvalues, previoustimes100, desiredtimes100 );
        reached != m_soundfxvalues.end() ) {
        reached->second.play();
        return true;
    }
    // ...and if there isn't any, fall back on the basic set...
    // HACK: crude way to discern controls with continuous and quantized value range
    auto const currentvalue = GetValue();
    if( currentvalue < fNewDesired && false == m_soundfxincrease.empty() ) {
        // shift up
        m_soundfxincrease.play( m_soundtype );
        return true;
    }
    if( currentvalue > fNewDesired && false == m_soundfxdecrease.empty() ) {
        // shift down
        m_soundfxdecrease.play( m_soundtype );
        return true;
    }
    return false; // no suitable sound was found
}

void
TGauge::UpdateValueWrapped( float const fNewDesired, bool const Forward, int const Positions, std::optional<sound_source> &Fallbacksound ) {

    if( auto const turn { (
            m_animation == TGaugeAnimation::gt_Rotate && false == m_interpolatescale && m_scaletable.empty() ?
                gauge_wrap::full_turn( m_scale, Positions ) :
                std::nullopt ) };
        turn.has_value() ) {
        // the knob stands the same one turn earlier (later), from there it turns on to the new position
        // rather than all the way back, sounding the position it reaches
        m_value = gauge_wrap::turned_round( m_value, *turn, Forward );
        m_targetvalue = gauge_wrap::turned_round( m_targetvalue, *turn, Forward );
        UpdateValue( fNewDesired, Fallbacksound );
        return;
    }
    // a switch that doesn't turn all the way round jumps to the new position, which still sounds
    UpdateValue( fNewDesired, Fallbacksound );
    m_value = m_targetvalue;
}

void TGauge::PutValue(float fNewDesired)
{ // McZapkie-281102: natychmiastowe wpisanie wartosci
    m_targetvalue = fNewDesired;
    m_value = m_targetvalue;
};

float TGauge::GetValue() const {
    // we feed value in range 0-1 so we should be getting it reported in the same range
    return m_value;
}

float TGauge::GetDesiredValue() const {
    // we feed value in range 0-1 so we should be getting it reported in the same range
    return m_targetvalue;
}

void TGauge::Update( bool const Power ) {
    // update value
    // GE#611: remove passing manually power state when LD is in place
    if( m_value != m_targetvalue ) {
        auto dt = static_cast<float>(Timer::GetDeltaTime());
        if( m_friction > 0 && dt < 0.5 * m_friction ) {
            // McZapkie-281102: zabezpieczenie przed oscylacjami dla dlugich czasow
            m_value += dt * ( m_targetvalue - m_value ) / m_friction;
            if( std::abs( m_targetvalue - m_value ) <= 0.0001 ) {
                // close enough, we can stop updating the model
                m_value = m_targetvalue; // set it exactly as requested just in case it matters
            }
        }
        else {
            m_value = m_targetvalue;
        }
    }
    // update submodel visibility
    auto const state { Power && ( m_stateinput ? *m_stateinput : false ) };
    if( state != m_state ) {
        // on state change play assigned sound
        if( true == state ) { m_soundfxon.play(); }
        else                { m_soundfxoff.play(); }
    }
    m_state = state;
    UpdateVisibility();
    // update submodel animations
    UpdateAnimation( SubModel );
    UpdateAnimation( SubModelOn );
    // the copies follow the control's value and state, each with its own animation
    for( auto &mirror : m_mirrors ) {
        mirror.m_value = m_value;
        mirror.m_targetvalue = m_targetvalue;
        mirror.m_state = m_state;
        mirror.UpdateVisibility();
        mirror.UpdateAnimation( mirror.SubModel );
        mirror.UpdateAnimation( mirror.SubModelOn );
    }
};

void TGauge::UpdateVisibility() const {
    // toggle submodel visibility only if the active state submodel is present,
    // keep the default model always visible otherwise
    if( SubModelOn != nullptr ) {
        SubModelOn->iVisible = m_state;
        if( SubModel != nullptr ) {
            SubModel->iVisible = !m_state;
        }
    }
}

TGauge TGauge::MirrorCopy() const {

    TGauge mirror;
    mirror.SubModel = SubModel;
    mirror.SubModelOn = SubModelOn;
    mirror.m_animation = m_animation;
    mirror.m_friction = m_friction;
    mirror.m_targetvalue = m_targetvalue;
    mirror.m_value = m_value;
    mirror.m_offset = m_offset;
    mirror.m_scale = m_scale;
    mirror.m_endscale = m_endscale;
    mirror.m_endvalue = m_endvalue;
    mirror.m_interpolatescale = m_interpolatescale;
    mirror.m_scaletable = m_scaletable;
    mirror.m_state = m_state;
    mirror.m_sourcemodel = m_sourcemodel;
    return mirror;
}

void TGauge::AssignFloat(float const *fValue)
{
    m_datatype = 'f';
    fData = fValue;
};

void TGauge::AssignDouble(double const *dValue)
{
    m_datatype = 'd';
    dData = dValue;
};

void TGauge::AssignInt(int const *iValue)
{
    m_datatype = 'i';
    iData = iValue;
};

void TGauge::AssignBool(bool const *bValue)
{
    m_datatype = 'b';
    bData = bValue;
};

void TGauge::UpdateValue()
{ // ustawienie wartości docelowej z parametru
    switch (m_datatype)
    { // to nie jest zbyt optymalne, można by zrobić osobne funkcje
        case 'f': {
            UpdateValue( *fData );
            break;
        }
        case 'd': {
            UpdateValue( static_cast<float>(*dData) );
            break;
        }
        case 'i': {
            UpdateValue( static_cast<float>(*iData) );
            break;
        }
        case 'b': {
            UpdateValue( *bData ? 1.f : 0.f );
            break;
        }
        default: {
            break;
        }
    }
};

void TGauge::AssignState( bool const *State ) {

    m_stateinput = State;
}

float TGauge::ScaledValue( float const Value ) const {

    if( false == m_scaletable.empty() ) {
        return gauge_scale::interpolate( m_scaletable, Value );
    }
    return false == m_interpolatescale ? Value * m_scale + m_offset : Value * std::lerp(m_scale, m_endscale, std::clamp(Value / m_endvalue, 0.f, 1.f)) + m_offset;
}

void
TGauge::UpdateAnimation( TSubModel *Submodel ) const {

    if( Submodel == nullptr ) { return; }

    switch (m_animation) {
        case TGaugeAnimation::gt_Rotate: {
            Submodel->SetRotate( float3( 0, 1, 0 ), static_cast<float>(ScaledValue( m_value ) * 360.0) );
            break;
        }
        case TGaugeAnimation::gt_Move: {
            Submodel->SetTranslate( float3( 0, 0, ScaledValue( m_value ) ) );
            break;
        }
        case TGaugeAnimation::gt_Wiper: {
            auto const scaledvalue { ScaledValue( m_value ) };
            Submodel->SetRotate( float3( 0, 1, 0 ), static_cast<float>(scaledvalue * 360.0) );
            if( auto *sm = Submodel->ChildGet(); sm ) {
                sm->SetRotate( float3( 0, 1, 0 ), static_cast<float>(scaledvalue * 360.0) );
                sm = sm->ChildGet();
                if( sm )
                    sm->SetRotate( float3( 0, 1, 0 ), static_cast<float>(scaledvalue * 360.0) );
            }
            break;
        }
        case TGaugeAnimation::gt_Digital: {
            // Ra 2014-07: licznik cyfrowy
            auto *sm = Submodel->ChildGet();
/*  			std::string n = FormatFloat( "0000000000", floor( fValue ) );  na razie tak trochę bez sensu
*/	    		std::string n( std::format( "000000000{}", static_cast<int>( std::floor( ScaledValue( m_value ) ) ) ) );
            if( n.length() > 10 ) { n.erase( 0, n.length() - 10 ); } // also dumb but should work for now
            while( sm != nullptr ) { // pętla po submodelach potomnych i obracanie ich o kąt zależy od cyfry w (fValue)
                if( sm->pName.size()
                 && std::isdigit(sm->pName[0]) ) {
                    sm->SetRotate(
                        float3( 0, 1, 0 ),
                        static_cast<float>(-36.0 * ( n[ '0' + 9 - sm->pName[ 0 ] ] - '0' )) );
                }
                sm = sm->NextGet();
            }
            break;
        }
        default: {
            break;
        }
    }
}

// returns offset of submodel associated with the button from the model centre
glm::vec3
TGauge::model_offset() const {

    return SubModel != nullptr ? SubModel->offset(1.f) : glm::vec3();
}

TGaugeType
TGauge::type() const {
    return m_type;
}
//---------------------------------------------------------------------------
