/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <string>

#include "utilities/Classes.h"
#include "scene/scenenode.h"

namespace launcher_words {
struct Definition;
}

// radio-transmitted event launch messages
enum radio_message {
    call3 = -3,
    call1 = -1
};

class TEventLauncher : public scene::basic_node {

public:
// constructor
    explicit TEventLauncher( scene::node_data const &Nodedata ) : basic_node( Nodedata ) {}

// methods
    bool Load( cParser *parser );
    // the launcher made of its words, read from its text or its record of version 8 (world/worldloadlogic.cpp)
    void Load( launcher_words::Definition const &Definition );
	bool check_activation_key() const;
    bool check_activation();
    // checks conditions associated with the event. returns: true if the conditions are met
    bool check_conditions() const;
    inline
    auto key() const {
        return iKey; }
    bool IsGlobal() const;
    bool IsRadioActivated() const;
    // what check_activation() counts the time with, kept and put back by a simulation snapshot
    double timer() const {
        return UpdatedTime; }
    void timer( double const Time ) {
        UpdatedTime = Time; }
// members
    std::string asEvent1Name;
    std::string asEvent2Name;
    std::string asMemCellName;
    basic_event *Event1 { nullptr };
    basic_event *Event2 { nullptr };
    TMemCell *MemCell { nullptr };
    int iCheckMask { 0 };
    double dRadius { 0.0 };
    bool train_triggered { false };

private:
// methods
    // Load() details: the condition of the definition, each of its values, and the time the launcher goes by
    void load_condition( launcher_words::Definition const &Definition );
    double load_condition_value( std::string const &Word, int const Flag );
    void set_activation_time();
    // radius() subclass details, calculates node's bounding radius
    float radius_() const override;
    // serialize() subclass details, sends content of the subclass to provided stream
    void serialize_( std::ostream &Output ) const override;
    // deserialize() subclass details, restores content of the subclass from provided stream
    void deserialize_( std::istream &Input ) override;
    // export() subclass details, sends basic content of the class in legacy (text) format to provided stream
    void export_as_text_( std::ostream &Output ) const override;

// members
    int iKey { 0 };
    double DeltaTime { -1.0 };
    double UpdatedTime { 0.0 };
    double fVal1 { 0.0 };
    double fVal2 { 0.0 };
    std::string szText;
    int iHour { -1 };
    int iMinute { -1 }; // minuta uruchomienia
};

//---------------------------------------------------------------------------
