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
enum class radio_message : int {
    call3 = -3,
    call1 = -1
};

// what a launcher checks of its memory cell before it goes off
struct launcher_condition {
    std::string cell; // the name of the memory cell, empty where there's no condition
    std::string text;
    double value1 { 0.0 };
    double value2 { 0.0 };
    int mask { 0 }; // which of them are checked, by basic_event::flags
};

class TEventLauncher : public scene::basic_node {

public:
// constructor
    using basic_node::basic_node;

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
    // the events it launches: the names of the definition, "none" where there isn't one, and the events bound to them
    std::string const &first_event_name() const {
        return m_first.name; }
    std::string const &second_event_name() const {
        return m_second.name; }
    basic_event *first_event() const {
        return m_first.event; }
    void first_event( basic_event *Event ) {
        m_first.event = Event; }
    basic_event *second_event() const {
        return m_second.event; }
    void second_event( basic_event *Event ) {
        m_second.event = Event; }
    // the condition of the definition, and the memory cell bound to it
    launcher_condition const &condition() const {
        return m_condition; }
    TMemCell *memory_cell() const {
        return m_cell; }
    void memory_cell( TMemCell *Cell ) {
        m_cell = Cell; }
    // the square of the range it goes off in; one below 0 stands for no limit
    double range_squared() const {
        return m_range; }
    // leaves it no range to go off in
    void disable() {
        m_range = 0.0; }
    // whether the range is of the train of the player, and not of the camera
    bool is_train_triggered() const {
        return m_traintriggered; }

private:
// types
    struct launched_event {
        std::string name;
        basic_event *event { nullptr };
    };

// methods
    // Load() details: the condition of the definition, each of its values, and the time the launcher goes by
    void load_condition( launcher_words::Definition const &Definition );
    double load_condition_value( std::string const &Word, int const Flag );
    void set_activation_time();
    // radius() subclass details, calculates node's bounding radius
    float radius_() const override;
    // export() subclass details, sends basic content of the class in legacy (text) format to provided stream
    void export_as_text_( std::ostream &Output ) const override;

// members
    int iKey { 0 };
    double DeltaTime { -1.0 };
    double UpdatedTime { 0.0 };
    launched_event m_first;
    launched_event m_second;
    launcher_condition m_condition;
    TMemCell *m_cell { nullptr };
    double m_range { 0.0 };
    bool m_traintriggered { false };
    int iHour { -1 };
    int iMinute { -1 }; // minuta uruchomienia
};

//---------------------------------------------------------------------------
