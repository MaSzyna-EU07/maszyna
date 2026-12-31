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
#include "audio/sound.h"
#include "vehicle/gaugescale.h"
#include "vehicle/universaldrag.h"

#include <string_view>

enum class TGaugeAnimation {
    // type of the motion
    gt_Unknown, // not known yet
    gt_Rotate, // rotation
    gt_Move, // parallel shift
    gt_Wiper, // rotation of three following submodels by the same angle (e.g. a wiper, a folding door)
    gt_Digital // digital counter, e.g. of kilometres
};

enum class TGaugeType : int {
    toggle = 1 << 0,
    push = 1 << 1,
    delayed = 1 << 2,
    pushtoggle = toggle | push,
    push_delayed = push | delayed,
    pushtoggle_delayed = toggle | push | delayed
};

// an animated gauge which can take many positions in between
class TGauge { 

public:
// methods
    TGauge() = default;
    explicit TGauge( sound_source const &Soundtemplate );
    // sound_source declares its destructor, so it has no move of its own and is copied: say the move can't throw
    TGauge( TGauge const & ) = default;
    TGauge &operator=( TGauge const & ) = default;
    TGauge( TGauge && ) noexcept = default;
    TGauge &operator=( TGauge && ) noexcept = default;
    ~TGauge() = default;

    inline
    void Clear() {
        *this = TGauge(); }
    void Init(TSubModel *Submodel, TSubModel *Submodelon, TGaugeAnimation Type, float Scale = 1, float Offset = 0, float Friction = 0, float Value = 0, float const Endvalue = -1.0, float const Endscale = -1.0, bool const Interpolate = false );
    void Load(cParser &Parser, TDynamicObject const *Owner, double const mul = 1.0);
    bool UpdateValue( float fNewDesired );
    bool UpdateValue( float fNewDesired, std::optional<sound_source> &Fallbacksound );
    // sets a multi-position switch of Positions positions, turned on past its last position to the first one (Forward)
    // or back past the first one to the last, to the position at fNewDesired. A knob which turns all the way round
    // turns on the same way, others jump there; either way the position reached sounds
    void UpdateValueWrapped( float fNewDesired, bool Forward, int Positions, std::optional<sound_source> &Fallbacksound );
    void PutValue(float fNewDesired);
    float GetValue() const;
    float GetDesiredValue() const;
    void Update( bool const Power = true );
    void AssignFloat(float const *fValue);
    void AssignDouble(double const *dValue);
    void AssignInt(int const *iValue);
    void AssignBool(bool const *bValue);
    void UpdateValue();
    void AssignState( bool const *State );
    // copies of the control animated along with it, from its definitions marked duplicate: yes
    std::vector<TGauge> const &mirrors() const {
        return m_mirrors; }
    // the value shown is value * scale + offset. the copies of the control (mirrors()) show the same value, so they
    // get the same offset
    float offset() const {
        return m_offset; }
    void offset( float const Offset ) {
        m_offset = Offset;
        for( auto &mirror : m_mirrors ) {
            mirror.m_offset = Offset; } }
    float scale() const {
        return m_scale; }
    // what the control shows for Value: turns about the y axis of its submodel (turns()), or metres along the z axis (slides())
    float ScaledValue( float Value ) const;
    bool turns() const {
        return m_animation == TGaugeAnimation::gt_Rotate; }
    bool slides() const {
        return m_animation == TGaugeAnimation::gt_Move; }
    // returns offset of submodel associated with the button from the model centre
    glm::vec3 model_offset() const;
    TGaugeType type() const;
    // whether the definition of the control declared its type, rather than left it at the default
    bool type_declared() const {
        return m_typedeclared; }
    inline
    bool is_push() const {
        return ( static_cast<int>( type() ) & static_cast<int>( TGaugeType::push ) ) != 0; }
    inline
    bool is_toggle() const {
        return ( static_cast<int>( type() ) & static_cast<int>( TGaugeType::toggle ) ) != 0; }
    bool is_delayed() const {
        return ( static_cast<int>( type() ) & static_cast<int>( TGaugeType::delayed ) ) != 0; }
    // whether the submodel is moved by the value, rather than given a scale of 0
    bool moves() const {
        return ( m_scale != 0.f ) || has_scaletable() || ( m_interpolatescale && ( m_endscale != 0.f ) ); }
    // true if the gauge was given a non-uniform scale (scaletable:)
    bool has_scaletable() const {
        return false == m_scaletable.empty(); }
    // the direction the mouse drags the control in to any position between its ends (drag:, MaSzyna-EU07/maszyna#62),
    // none for a control set only to its ends. a push control springs back, so it isn't dragged
    universal_drag::direction drag() const {
        return universal_drag::effective( m_drag, is_push() ); }
// members
    TSubModel *SubModel { nullptr }; // McZapkie-310302: to be able to check if it was initialised properly
    TSubModel *SubModelOn { nullptr }; // optional submodel visible when the state input is set

private:
// types
    struct scratch_data {
        std::optional< std::array<float, 6> > soundproofing;
        float volume { 1.f }; // applied to the sounds of the control on top of their own volume, amplitudefactor:
        bool duplicate { false }; // the definition is a duplicate submodel of the control defined before
        std::vector<gauge_scale::point> scaletable; // as read, in the units of the config
        universal_drag::direction drag { universal_drag::direction::none };
    };
// methods
    // the sounds of the control, the basic ones first and then those of the values
    std::vector<sound_source *>
        sounds();
    // the part of the block type config after the base one
    void
        Load_block( cParser &Input, TGauge::scratch_data &Scratchpad, double const Multiplier );
    void
        Load_type( cParser &Input );
    // imports the sound the key stands for, if it does
    void
        Load_sound( cParser &Input, std::string_view const Key );
    // imports member data pair from the config file
    bool
        Load_mapping( cParser &Input, TGauge::scratch_data &Scratchpad );
    static bool
        Load_scaletable( cParser &Input, TGauge::scratch_data &Scratchpad );
    void
        UpdateAnimation( TSubModel *Submodel ) const;
    // shows the default or the active state submodel as the state says
    void
        UpdateVisibility() const;
    // the copy of this control's submodels and animation, without its sounds and bindings
    TGauge
        MirrorCopy() const;

// members
    TGaugeAnimation m_animation { TGaugeAnimation::gt_Unknown }; // type of the motion
    TGaugeType m_type { TGaugeType::toggle }; // switch type
    bool m_typedeclared { false }; // the type was given with type: in the definition
    float m_friction { 0.f }; // slowing down when close to the target value
    float m_targetvalue { 0.f }; // target value
    float m_value { 0.f }; // present value
    float m_offset { 0.f }; // initial value ("0")
    float m_scale { 1.f }; // scale applied to the value at the start of accepted value range
    float m_endscale { -1.f }; // scale applied to the value at the end of accepted value range
    float m_endvalue { -1.f }; // end value of accepted value range
    bool m_interpolatescale { false };
    std::vector<gauge_scale::point> m_scaletable; // optional non-uniform scale, sorted by value; replaces scale and offset
    universal_drag::direction m_drag { universal_drag::direction::none }; // the mouse drags the control smoothly, drag:

    char m_datatype { '\0' }; // typ zmiennej parametru: f-float, d-double, i-int, b-bool; none until one is assigned
    union {
        // the parameter shown by the animation
        float const *fData;
        double const *dData { nullptr };
        int const *iData;
        bool const *bData;
    };
    bool m_state { false }; // visibility of the control's submodel(s); false : default, true: active
    bool const *m_stateinput { nullptr }; // bound variable determining visibility of the control's submodel(s)
    int m_soundtype { 0 }; // toggle between exclusive and multiple sound generation
    sound_source m_soundtemplate { sound_placement::internal, EU07_SOUND_CABCONTROLSCUTOFFRANGE }; // shared properties for control's sounds
    sound_source m_soundfxon { m_soundtemplate }; // sound associated with switching the control to active state
    sound_source m_soundfxoff { m_soundtemplate }; // sound associated with switching the control to default state
    sound_source m_soundfxincrease { m_soundtemplate }; // sound associated with increasing control's value
    sound_source m_soundfxdecrease { m_soundtemplate }; // sound associated with decreasing control's value
    std::map<int, sound_source> m_soundfxvalues; // sounds associated with specific values
    TModel3d const *m_sourcemodel { nullptr }; // the 3d model the submodel was found in by Load()
    std::vector<TGauge> m_mirrors; // duplicate submodels of the control (duplicate: yes), animated along with it

};

//---------------------------------------------------------------------------
