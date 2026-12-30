/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <string_view>

#include "utilities/Classes.h"
#include "scene/scene.h"
#include "utilities/Names.h"
#include "world/EvLaunch.h"
#include "world/TrackBuckle.h"
#include "utilities/Logs.h"
#include "input/command.h"
#include "utilities/comparison.h"
#include "utilities/functionref.h"
#include "utilities/transparenthash.h"
#include "world/whoismode.h"
#include "world/eventnames.h"

#include <algorithm>
#include <functional>
#include <map>
#include <optional>
#include <span>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#ifdef WITH_LUA
#include "scripting/lua.h"
#endif

// common event interface
class basic_event {

public:
// types
    struct flags {
        // shared values
        static constexpr int text { 1 << 0 };
        static constexpr int value1 { 1 << 1 };
        static constexpr int value2 { 1 << 2 };
        // update values
        static constexpr int mode_add { 1 << 3 };
        // whois, see world/whoismode.h
        static constexpr int mode_alt { whois::alternative };
        static constexpr int whois_load { whois::load };
        static constexpr int whois_name { whois::name };
        // condition values
        static constexpr int track_busy { 1 << 3 };
        static constexpr int track_free { 1 << 4 };
        static constexpr int probability { 1 << 5 };
    };
// constructors
    basic_event() = default;
    basic_event( basic_event const & ) = delete;
    basic_event &operator=( basic_event const & ) = delete;
// destructor
    virtual ~basic_event();
// types
    // what an event refers to by name, for a load by regions: the nodes and sounds it acts on, reads or tests (the tracks of its
    // condition too), by their addresses (of the scene::basic_node of a node), with their names, and the events it sets off
    struct references {
        std::vector<void const *> nodes;
        std::vector<std::string> names;
        std::vector<basic_event const *> events;
    };
    // what every event has after its type, as the text of its statement or its record of version 8 (world/worldloadlogic.cpp)
    // gives it. either is made into the event by the same calls: LoadHead(), then Load() of its kind with the values of the kind,
    // then LoadOptions()
    struct Head {
        double delay { 0.0 };
        // the names of the targets, split at | and ,
        std::vector<std::string> targets;
    };
    // an option after the values of the kind, randomdelay or departuredelay, with its value
    struct Option {
        bool departure { false };
        double value { 0.0 };
    };
    // a test of the conditions of updatevalues, addvalues and multiple as written, before it is made sense of
    struct ConditionTest {
        enum class Kind { trackOccupied, trackFree, withChance, memCompare, memCompareEx, unknown };
        Kind kind { Kind::unknown };
        // of withChance
        float probability { 0.f };
        // of memcompareex: how the comparisons go together
        std::string pass;
        // of memcompare and memcompareex: what the cell's text and values are compared to, none where one isn't (*), and of
        // memcompareex the operator of each
        std::optional<std::string> text;
        std::optional<double> value1;
        std::optional<double> value2;
        std::string textOperator;
        std::string value1Operator;
        std::string value2Operator;
        // of an unknown word: the word, which goes to the log
        std::string word;
    };
// methods
    void LoadHead( Head const &Read );
    void LoadOptions( std::span<Option const> Read );
    std::vector<scene::basic_node *> target_nodes() const;
    // a node which is about to be destroyed isn't a target any more: the event runs without it, as with a target not found
    void forget( scene::basic_node const *Node );
    // the names the event refers to as its statement gives them, before init() resolves them: its targets, and what each kind adds
    // (the events a multiple sets off, the cell a copyvalues copies from)
    virtual
    void
        collect_names( std::vector<std::string> &Names ) const;
    // adds what the event refers to, as resolved by init(): its target nodes, and what each kind adds to them
    virtual
    void
        collect_references( references &References ) const;
    // restores event data from provided stream
    virtual
    void
        deserialize( cParser &Input, scene::scratch_data &Scratchpad );
    // prepares event for use
    virtual
    void
        init() = 0;
    // executes event
    virtual
    void
        run();
    // how many times an event ran since the start: what is read ahead of the serial update is taken again after one ran, see
    // TDynamicObject::TakeTrackShapeAhead()
    static
    std::uint64_t
        runs() { return s_runs; }
    // sends basic content of the class in legacy (text) format to provided stream
    virtual
    void
        export_as_text( std::ostream &Output ) const;
    // the first event of a repeated name leads the events of the name: it doesn't run, the events appended to it do
    // (event_manager::insert()). an event of an earlier statement loading later takes the lead from it
    virtual
    void
        LeadRepeatedName( bool Lead );
    bool
        LeadsRepeatedName() const {
            return leadsName; }
    // the place of its statement in the scenery file, which puts the events of a repeated name in order (repeated_names)
    std::uint64_t
        StatementOrder() const {
            return statementOrder; }
    // returns: true for an event which doesn't run, for its faults or as the lead of a repeated name
    virtual
    bool
        Ignored() const {
            return m_ignored || leadsName; }
    // returns: true if the event should be executed immediately
    virtual
    bool
        is_instant() const;
    // sends content of associated data cell to specified vehicle controller
    virtual
    void
        send_command( TController &Controller );
    // returns: true if associated data cell contains a command for vehicle controller
    virtual
    bool
        is_command() const;
    // input data access
    virtual std::string input_text() const;
    virtual TCommandType input_command() const;
    virtual double input_value( int Index ) const;
    virtual glm::dvec3 input_location() const;
    // the memory cell the data comes from, null if the event doesn't read one
    virtual TMemCell const *input_cell() const;
    void group( scene::group_handle Group );
    scene::group_handle group() const;
	std::string const &name() const { return m_name; }
// members
    basic_event *m_next { nullptr }; // następny w kolejce // GE#674: replace with event list in the manager
    basic_event *m_sibling { nullptr }; // kolejny event z tą samą nazwą - od wersji 378
    std::string m_name;
    bool m_ignored { false }; // replacement for tp_ignored
    bool m_exportable { true }; // export helper; the events a signal makes for itself aren't exported
    bool m_passive { false }; // false gdy ma nie być dodawany do kolejki (skanowanie sygnałów)
    int m_inqueue { 0 }; // ile razy dodany do kolejki
    bool m_lostcalllogged { false }; // a lost call was already logged during the current stay in the queue
    TDynamicObject const *m_activator { nullptr };
    double m_launchtime { 0.0 };
    double m_delay { 0.0 };
    double m_delayrandom { 0.0 }; // zakres dodatkowego opóźnienia // standardowo nie będzie dodatkowego losowego opóźnienia
    double m_delaydeparture { std::numeric_limits<double>::quiet_NaN() }; // departure-based event delay

private:
    inline static std::uint64_t s_runs { 0 }; // see runs()

protected:
// types
    using basic_node = std::tuple<std::string, scene::basic_node *>;
    using node_sequence = std::vector<basic_node>;

    struct event_conditions {
        unsigned int flags { 0 };
        float chance { 0.0 }; // used by conditional_probability
        double memcompare_value1 { 0.0 }; // used by conditional_memcompare
        double memcompare_value2 { 0.0 }; // used by conditional_memcompare
        std::string memcompare_text; // used by conditional_memcompare
        comparison_operator memcompare_value1_operator { comparison_operator::equal }; // used by conditional_memcompare
        comparison_operator memcompare_value2_operator { comparison_operator::equal }; // used by conditional_memcompare
        comparison_operator memcompare_text_operator { comparison_operator::equal }; // used by conditional_memcompare
        comparison_pass memcompare_pass { comparison_pass::all }; // used by conditional_memcompare
        basic_event::node_sequence *memcompare_cells; // used by conditional_memcompare
        std::vector<TTrack *> tracks; // used by conditional_track
        bool has_else { false };

        // the tests of the condition, read up to the next keyword of the event
        static std::vector<ConditionTest> Read( cParser &Input );
        // the event name only goes to the log, for the faults found in the condition
        void Load( std::span<ConditionTest const> Tests, std::string_view Eventname );
        // Read() and Load() together
        void deserialize( cParser &Input, std::string_view Eventname );
        // the values a memcompare or a memcompareex compares, with the operators and the pass of a memcompareex
        void loadMemCompare( ConditionTest const &Test );
        void bind( basic_event::node_sequence *Nodes );
        void init( std::string_view Eventname );
        // adds the tracks the condition tests (trackfree, trackoccupied) which init() found
        void collect_tracks( references &References ) const;
        // verifies whether event meets execution condition(s)
        bool test() const;
        // sends basic content of the class in legacy (text) format to provided stream
        void export_as_text( std::ostream &Output ) const;
    };
// methods
    template <class TableType_>
    void init_targets( TableType_ &Repository, std::string const &Targettype, bool const Logerrors = true );
    // the target model instances, as init_targets() finds them, but for one the streaming makes later or lets go of
    // (simulation::kept_models::Expected()): it isn't missing, and is looked up as the event runs (model_target())
    void init_model_targets();
    // the model instance of the target, nullptr if it isn't made now: one the streaming makes is looked up by its name, as it may have
    // been made or let go of since the event was set up
    static TAnimModel *model_target( basic_node const &Target );
    // returns true if provided token is a an event desription keyword, false otherwise
    static bool is_keyword( std::string_view Token );

// members
    node_sequence m_targets; // targets of operation performed when this event is executed

private:
// methods
    // event type string
    virtual std::string type() const = 0;
    // the targets named, none among them, made the targets of the event
    virtual void setTargets( std::vector<std::string> const &Names );
    // deserialize() subclass details
    virtual void deserialize_( cParser &Input, scene::scratch_data &Scratchpad ) = 0;
    // run() subclass details
    virtual void run_() = 0;
    // export_as_text() subclass details
    virtual void export_as_text_( std::ostream &Output ) const = 0;
    // export_as_text() helper, the names of the targets
    virtual std::vector<std::string> target_names() const;
// members
    scene::group_handle m_group { null_handle }; // group this event belongs to, if any
    std::uint64_t statementOrder { 0 }; // see StatementOrder(), given by event_manager::insert()
    bool leadsName { false }; // see LeadRepeatedName()

    friend class event_manager;
    // the unit tests, which compare the event made of a text with the one made of its record field by field
    friend struct EventFieldsForTest;
};



// specialized event, sends received input to its target(s)
// TBD: replace the generic module with specialized mixins
class input_event : public basic_event {

    friend basic_event * MakeEvent( std::string_view Type, std::string const &Name );

protected:
// types
    struct input_data {
        unsigned int flags { 0 };
        std::string data_text;
        double data_value_1 { 0.0 };
        double data_value_2 { 0.0 };
        basic_node data_source { "", nullptr };
        glm::dvec3 location { 0.0 };
        TCommandType command_type { TCommandType::cm_Unknown };

        TMemCell const * data_cell() const;
        TMemCell * data_cell();
    };

// methods
    // writes the input data to the target memory cells, with an entry in the log, and sends the content of the cells
    // to the drivers of the vehicles on the tracks of the cells
    void write_targets( std::string_view Type );

// members
    input_data m_input;

public:
    void collect_references( references &References ) const override;
    friend struct EventFieldsForTest;
};



class updatevalues_event : public input_event {

public:
// types
    // the values after the targets: the text and the values written into the cells, none where one isn't (*), and the tests of
    // the condition
    struct Values {
        std::optional<std::string> text;
        std::optional<double> value1;
        std::optional<double> value2;
        std::vector<ConditionTest> conditions;
    };
// methods
    // makes the event of the values, read from its text or its record
    void Load( Values const &Read );
    // prepares event for use
    void init() override;
    // returns: true if the event should be executed immediately
    bool is_instant() const override;
    void collect_references( references &References ) const override;

private:
// methods
    // event type string
    std::string type() const override;
    // deserialize() subclass details
    void deserialize_( cParser &Input, scene::scratch_data &Scratchpad ) override;
    // run() subclass details
    void run_() override;
    // export_as_text() subclass details
    void export_as_text_( std::ostream &Output ) const override;
// members
    event_conditions m_conditions;
    friend struct EventFieldsForTest;
};



class copyvalues_event : public input_event {

public:
// types
    // the values after the targets, each where it is written: the cell copied from, and the mask of what is copied
    struct Values {
        std::optional<std::string> source;
        std::optional<int> mask;
    };
// methods
    // makes the event of the values, read from its text or its record
    void Load( Values const &Read );
    // prepares event for use
    void init() override;
    void collect_names( std::vector<std::string> &Names ) const override;

private:
// methods
    // event type string
    std::string type() const override;
    // deserialize() subclass details
    void deserialize_( cParser &Input, scene::scratch_data &Scratchpad ) override;
    // run() subclass details
    void run_() override;
    // export_as_text() subclass details
    void export_as_text_( std::ostream &Output ) const override;
    friend struct EventFieldsForTest;
};



class getvalues_event : public input_event {

public:
// methods
    // prepares event for use
    void init() override;
    // sends content of associated data cell to specified vehicle controller
    void send_command( TController &Controller ) override;
    // returns: true if associated data cell contains a command for vehicle controller
    bool is_command() const override;
    // input data access
    std::string input_text() const override;
    TCommandType input_command() const override;
    double input_value( int Index ) const override;
    glm::dvec3 input_location() const override;
    TMemCell const *input_cell() const override;

private:
// methods
    // event type string
    std::string type() const override;
    // deserialize() subclass details
    void deserialize_( cParser &Input, scene::scratch_data &Scratchpad ) override;
    // run() subclass details
    void run_() override;
    // export_as_text() subclass details
    void export_as_text_( std::ostream &Output ) const override;
    friend struct EventFieldsForTest;
};



class putvalues_event : public input_event {

public:
// types
    // the values after the targets: where the command is sent from, the command as written, and its values, none where one isn't
    struct Values {
        glm::dvec3 location { 0.0 };
        std::string command;
        std::optional<double> value1;
        std::optional<double> value2;
    };
// methods
    // makes the event of the values, read from its text or its record
    void Load( Values const &Read, scene::scratch_data &Scratchpad, std::string_view File );
    // prepares event for use
    void init() override;
    // input data access
    std::string input_text() const override;
    TCommandType input_command() const override;
    double input_value( int Index ) const override;
    glm::dvec3 input_location() const override;

private:
// methods
    // event type string
    std::string type() const override;
    // deserialize() subclass details
    void deserialize_( cParser &Input, scene::scratch_data &Scratchpad ) override;
    // run() subclass details
    void run_() override;
    // export_as_text() subclass details
    void export_as_text_( std::ostream &Output ) const override;
    //determines whether provided input should be passed to consist owner
    bool is_command_for_owner( input_data const &Input ) const;
    friend struct EventFieldsForTest;
};



class whois_event : public input_event {

public:
// types
    // the value after the targets, where it is written: what the event writes into the cells
    struct Values {
        std::optional<int> mask;
    };
// methods
    // makes the event of the values, read from its text or its record
    void Load( Values const &Read );
    // prepares event for use
    void init() override;

private:
// methods
    // event type string
    std::string type() const override;
    // deserialize() subclass details
    void deserialize_( cParser &Input, scene::scratch_data &Scratchpad ) override;
    // run() subclass details
    void run_() override;
    // export_as_text() subclass details
    void export_as_text_( std::ostream &Output ) const override;
    friend struct EventFieldsForTest;
};



class logvalues_event : public basic_event {

public:
// methods
    // prepares event for use
    void init() override;

private:
// methods
    // event type string
    std::string type() const override;
    // deserialize() subclass details
    void deserialize_( cParser &Input, scene::scratch_data &Scratchpad ) override;
    // run() subclass details
    void run_() override;
    // export_as_text() subclass details
    void export_as_text_( std::ostream &Output ) const override;
    friend struct EventFieldsForTest;
};



class multi_event : public basic_event {

public:
// types
    // the values after the targets: the events set off, each with whether it is set off when the conditions fail (after an odd
    // number of the words else), whether the event runs when they fail (the words else read in all), and the tests of the condition
    struct Child {
        std::string name;
        bool otherwise { false };
    };
    struct Values {
        std::vector<Child> children;
        bool otherwise { false };
        std::vector<ConditionTest> conditions;
    };
// methods
    // makes the event of the values, read from its text or its record
    void Load( Values const &Read );
    // prepares event for use
    void init() override;

	std::vector<std::string> dump_children_names() const;
	void collect_names( std::vector<std::string> &Names ) const override;
	std::vector<basic_event *> children() const;
	// the events it sets off, each with whether it's one of those set off when its condition isn't met
	std::vector<std::pair<basic_event *, bool>> branches() const;
	void collect_references( references &References ) const override;
	// binds the events it sets off which weren't there when it was initialized (in a region of the logic loaded later)
	void rebind_children();
	// legacy compatibility behaviour: the lead of a repeated name runs, with its comparison of the memory cells off instead
	void LeadRepeatedName( bool Lead ) override;
	bool Ignored() const override {
	    return m_ignored; }

private:
// types
    // wrapper for binding between editor-supplied name, event, and execution conditional flag
    using conditional_event = std::tuple<std::string, basic_event *, bool>;
// methods
    // event type string
    std::string type() const override;
    // deserialize() subclass details
    void deserialize_( cParser &Input, scene::scratch_data &Scratchpad ) override;
    // run() subclass details
    void run_() override;
    // export_as_text() subclass details
    void export_as_text_( std::ostream &Output ) const override;
// members
    std::vector<conditional_event> m_children; // events which are placed in the query when this event is executed
    event_conditions m_conditions;
    unsigned int leadComparison { 0 }; // the comparison flags off while it leads, given back when it no longer does
    friend struct EventFieldsForTest;
};



class sound_event : public basic_event {

public:
// types
    // the values after the targets: the mode, and the radio channel where it is written
    struct Values {
        int mode { 0 };
        std::optional<int> channel;
    };
// methods
    // makes the event of the values, read from its text or its record
    void Load( Values const &Read );
    // prepares event for use
    void init() override;
    void collect_references( references &References ) const override;
    void collect_names( std::vector<std::string> &Names ) const override;

private:
// types
    // wrapper for binding between editor-supplied name and sound object
    using basic_sound = std::tuple<std::string, sound_source *>;
// methods
    // event type string
    std::string type() const override;
    // the targets named, none among them, made the sounds of the event
    void setTargets( std::vector<std::string> const &Names ) override;
    // deserialize() subclass details
    void deserialize_( cParser &Input, scene::scratch_data &Scratchpad ) override;
    // run() subclass details
    void run_() override;
    // export_as_text() subclass details
    void export_as_text_( std::ostream &Output ) const override;
    // export_as_text() helper, the sounds aren't among the targets of basic_event
    std::vector<std::string> target_names() const override;
// members
    std::vector<basic_sound> m_sounds;
    int m_soundmode{ 0 };
    int m_soundradiochannel{ 0 };
    friend struct EventFieldsForTest;
};



// assigns a texture as specified replacable skin to a list of specified scene model nodes
// skin filename is built dynamically using specified expression and list of parameters from optional specified memory cell
class texture_event : public basic_event {

public:
// types
    // the values after the targets: the skin replaced, the texture put on and the cell its parameters come from (none for none)
    struct Values {
        int skinIndex { 0 };
        std::string skin;
        std::string cell;
    };
// methods
    // makes the event of the values, read from its text or its record
    void Load( Values const &Read );
    // prepares event for use
    void init() override;
    void collect_references( references &References ) const override;
    void collect_names( std::vector<std::string> &Names ) const override;

private:
// types
    struct input_data {
        basic_node data_source { "", nullptr };

        TMemCell const * data_cell() const;
        TMemCell * data_cell();
    };
// methods
    // event type string
    std::string type() const override;
    // deserialize() subclass details
    void deserialize_( cParser &Input, scene::scratch_data &Scratchpad ) override;
    // run() subclass details
    void run_() override;
    // export_as_text() subclass details
    void export_as_text_( std::ostream &Output ) const override;
// members
    int m_skinindex { 0 }; // index of target replacable skin
    std::string m_skin; // expression defining skin filename
    input_data m_input; // optional source of expression parameters
    friend struct EventFieldsForTest;
};



class animation_event : public basic_event {

public:
// types
    // the values after the targets: the kind as written (rotate, translate, digital, clip, channel, or the file of a .vmd), the
    // submodel (the clip, the channel) and the parameters, of which a clip and a channel have the first only, where it is written
    struct Values {
        std::string kind;
        std::string submodel;
        std::array<double, 4> parameters { 0.0 };
        bool first { true };
    };
// methods
    // makes the event of the values, read from its text or its record
    void Load( Values const &Read );
    // prepares event for use
    void init() override;
    // the animation it set brought to its end at once, for the editor which shows it with the time stopped
    void finish() const;
    // it turns or moves a part of its models (rotate, translate): what a model the streaming makes later keeps of it
    bool MovesParts() const {
        return m_animationtype == 1 || m_animationtype == 2; }
    // the form "clip <name> <pace>": an animation clip of the model (EU07M) started, or the clips stopped with a pace of 0
    static constexpr int clip_animation{ 16 };
    // the form "channel <name> <value>": a channel of the model (EU07M) set, which moves the joints and the clips bound to it
    static constexpr int channel_animation{ 32 };

private:
// methods
    // event type string
    std::string type() const override;
    // deserialize() subclass details
    void deserialize_( cParser &Input, scene::scratch_data &Scratchpad ) override;
    // run() subclass details
    void run_() override;
    void run_clips() const;
    void run_streamed() const;
    // the animation of a .vmd file, in the folder of the models
    void loadFile( std::string_view File );
    // export_as_text() subclass details
    void export_as_text_( std::ostream &Output ) const override;
// members
    int m_animationtype{ 0 };
    std::array<double, 4> m_animationparams{ 0.0 };
    std::string m_animationsubmodel;
	std::list<std::weak_ptr<TAnimContainer>> m_animationcontainers;
    std::string m_animationfilename;
    std::vector<char> m_animationfiledata;
    friend struct EventFieldsForTest;
};



class lights_event : public basic_event {

public:
// types
    // the values after the targets: the state of each light, as many as written
    struct Values {
        std::vector<float> states;
    };
// methods
    // makes the event of the values, read from its text or its record
    void Load( Values const &Read );
    // prepares event for use
    void init() override;

private:
// methods
    // event type string
    std::string type() const override;
    // deserialize() subclass details
    void deserialize_( cParser &Input, scene::scratch_data &Scratchpad ) override;
    // run() subclass details
    void run_() override;
    // export_as_text() subclass details
    void export_as_text_( std::ostream &Output ) const override;
// members
    std::vector<float> m_lights;
    friend struct EventFieldsForTest;
};



class switch_event : public basic_event {

public:
// types
    // the values after the targets: the state, and the rate and the delay of the move, each where it is written
    struct Values {
        int state { 0 };
        std::optional<float> rate;
        std::optional<float> delay;
    };
// methods
    // makes the event of the values, read from its text or its record
    void Load( Values const &Read );
    // prepares event for use
    void init() override;

private:
// methods
    // event type string
    std::string type() const override;
    // deserialize() subclass details
    void deserialize_( cParser &Input, scene::scratch_data &Scratchpad ) override;
    // run() subclass details
    void run_() override;
    // export_as_text() subclass details
    void export_as_text_( std::ostream &Output ) const override;
// members
    int m_switchstate{ 0 };
    float m_switchmoverate{ -1.f };
    float m_switchmovedelay{ -1.f };
    friend struct EventFieldsForTest;
};



class track_event : public basic_event {

public:
// types
    struct Values {
        float velocity { 0.f };
    };
// methods
    // makes the event of the values, read from its text or its record
    void Load( Values const &Read );
    // prepares event for use
    void init() override;

private:
// methods
    // event type string
    std::string type() const override;
    // deserialize() subclass details
    void deserialize_( cParser &Input, scene::scratch_data &Scratchpad ) override;
    // run() subclass details
    void run_() override;
    // export_as_text() subclass details
    void export_as_text_( std::ostream &Output ) const override;
// members
    float m_velocity{ 0.f };
    friend struct EventFieldsForTest;
};



// odłącznik nowej sieci trakcyjnej (wpis "disconnector" w pliku sieci): "event <nazwa> disconnector <opóźnienie> <odłącznik> closed|open|earthed endevent"
class disconnector_event : public basic_event {

public:
// types
    // the value after the targets: the state as written
    struct Values {
        std::string state;
    };
// methods
    // makes the event of the values, read from its text or its record
    void Load( Values const &Read );
    // prepares event for use
    void init() override;

private:
// methods
    // event type string
    std::string type() const override;
    // deserialize() subclass details
    void deserialize_( cParser &Input, scene::scratch_data &Scratchpad ) override;
    // run() subclass details
    void run_() override;
    // export_as_text() subclass details
    void export_as_text_( std::ostream &Output ) const override;
// members
    int m_state { 0 }; // 0 zamknięty, 1 otwarty, 2 uszyniony
    friend struct EventFieldsForTest;
};



// trackbuckle <amplitude mm> [<length of the main lobe m> [<centre m> [<side>]]]: the target tracks buckle in the heat as the entry
// "buckle" of a track says (see world/TrackBuckle.h), amplitude 0 straightens them
class buckle_event : public basic_event {

public:
// types
    // the values after the targets: the amplitude, and the length, the centre and the side, each where it is written
    struct Values {
        float amplitude { 0.f };
        std::optional<float> length;
        std::optional<float> centre;
        std::optional<float> side;
    };
// methods
    // makes the event of the values, read from its text or its record
    void Load( Values const &Read );
    // prepares event for use
    void init() override;

private:
// methods
    // event type string
    std::string type() const override;
    // deserialize() subclass details
    void deserialize_( cParser &Input, scene::scratch_data &Scratchpad ) override;
    // run() subclass details
    void run_() override;
    // export_as_text() subclass details
    void export_as_text_( std::ostream &Output ) const override;
// members
    track_buckle::declared m_buckle;
    friend struct EventFieldsForTest;
};



class voltage_event : public basic_event {

public:
// types
    struct Values {
        float voltage { 0.f };
    };
// methods
    // makes the event of the values, read from its text or its record
    void Load( Values const &Read );
    // prepares event for use
    void init() override;

private:
// methods
    // event type string
    std::string type() const override;
    // deserialize() subclass details
    void deserialize_( cParser &Input, scene::scratch_data &Scratchpad ) override;
    // run() subclass details
    void run_() override;
    // export_as_text() subclass details
    void export_as_text_( std::ostream &Output ) const override;
// members
    float m_voltage{ -1.f };
    friend struct EventFieldsForTest;
};



class visible_event : public basic_event {

public:
// types
    struct Values {
        bool visible { false };
    };
// methods
    // makes the event of the values, read from its text or its record
    void Load( Values const &Read );
    // prepares event for use
    void init() override;

private:
// methods
    // event type string
    std::string type() const override;
    // deserialize() subclass details
    void deserialize_( cParser &Input, scene::scratch_data &Scratchpad ) override;
    // run() subclass details
    void run_() override;
    // export_as_text() subclass details
    void export_as_text_( std::ostream &Output ) const override;
// members
    bool m_visible{ true };
    friend struct EventFieldsForTest;
};



class friction_event : public basic_event {

public:
// types
    struct Values {
        float friction { 0.f };
    };
// methods
    // makes the event of the values, read from its text or its record
    void Load( Values const &Read );
    // prepares event for use
    void init() override;

private:
// methods
    // event type string
    std::string type() const override;
    // deserialize() subclass details
    void deserialize_( cParser &Input, scene::scratch_data &Scratchpad ) override;
    // run() subclass details
    void run_() override;
    // export_as_text() subclass details
    void export_as_text_( std::ostream &Output ) const override;
// members
    float m_friction{ -1.f };
    friend struct EventFieldsForTest;
};

#ifdef WITH_LUA
class lua_event : public basic_event {
public:
	lua_event(lua_State *L, int ref);
	~lua_event() override;
	void init() override;

private:
	std::string type() const override;
	void deserialize_( cParser &Input, scene::scratch_data &Scratchpad ) override;
	void run_() override;
	void export_as_text_( std::ostream &Output ) const override;
	bool is_instant() const override;

	lua_State *lua_state = nullptr;
	int lua_func = LUA_NOREF;
};
#endif

class message_event : public basic_event {

public:
// types
    // the values after the targets: the words of the message
    struct Values {
        std::vector<std::string> words;
    };
// methods
    // makes the event of the values, read from its text or its record
    void Load( Values const &Read );
    // prepares event for use
    void init() override;

private:
// methods
    // event type string
    std::string type() const override;
    // deserialize() subclass details
    void deserialize_( cParser &Input, scene::scratch_data &Scratchpad ) override;
    // run() subclass details
    void run_() override;
    // export_as_text() subclass details
    void export_as_text_( std::ostream &Output ) const override;
// members
    std::string m_message;
    friend struct EventFieldsForTest;
};



basic_event *
make_event( cParser &Input, scene::scratch_data &Scratchpad );
// the event of the type (the word of its statement) and the name, with nothing read of it yet: what make_event() makes of the two words
// it reads, and the record of an event of version 8. nullptr, logged, for a type which isn't one
basic_event *
MakeEvent( std::string_view Type, std::string const &Name );

// the delay [s] for event_manager::AddToQuery() which puts an event added at Now behind one waiting in the queue to run at
// Launchtime, as AddToQuery() keeps events of an equal time in the order they came: 0 when that one is due already
inline double
QueueDelayBehind( double const Launchtime, double const Now ) {
    return std::max( 0.0, Launchtime - Now );
}



class event_manager {

public:
// constructors
    event_manager() = default;
// destructor
    ~event_manager();
// methods
    // adds specified event launcher to the list of global launchers
    void
        queue( TEventLauncher *Launcher );
    // inserts in the event query events assigned to event launchers capable of receiving specified radio message sent from specified location
    void
        queue_receivers( radio_message const Message, glm::dvec3 const &Location );
    // legacy method, updates event queues
    void
        update();
    // a test run without the assets: the frames of the engines of the events' draws count from the start of the test
    void
        restart_draws() {
            m_drawframe = 0; }
    // adds provided event to the collection. returns: true on success
    // TBD, GE#674: return handle to the event
    bool
        insert( basic_event *Event );
    inline
    bool
        insert( TEventLauncher *Launcher ) {
            return Launcher->IsRadioActivated() ? m_radiodrivenlaunchers.insert(Launcher) : m_inputdrivenlaunchers.insert(Launcher); }
    inline void purge (TEventLauncher *Launcher) {
		m_radiodrivenlaunchers.purge(Launcher);
		m_inputdrivenlaunchers.purge(Launcher); }
    // returns first event in the queue
    inline
    basic_event *
        begin() {
            return QueryRootEvent; }

	basic_event*
	    FindEventById(uint32_t id);
	uint32_t GetEventId(const basic_event *ev);
	uint32_t GetEventId(std::string const &Name);

    // legacy method, returns pointer to specified event, or null
    basic_event *
        FindEvent( std::string const &Name );
	inline TEventLauncher* FindEventlauncher(std::string const &Name) {
		auto ptr = m_inputdrivenlaunchers.find(Name);
		return ptr ? ptr : m_radiodrivenlaunchers.find(Name);
	}
    // legacy method, inserts specified event in the event query
    bool
        AddToQuery( basic_event *Event, TDynamicObject const *Owner, double delay = 0.0 );
    // legacy method, executes queued events
    bool
        CheckQuery();
    // legacy method, initializes events after deserialization from scenario file
    void
        InitEvents();
    // initializes the events added from the index on, for a region of the logic loaded during the simulation. those of regions let go
    // of which load anew (Reloaded) ran their negative delay when they loaded first, and don't go to the queue again
    void
        InitEvents( std::size_t First, std::unordered_set<basic_event const *> const &Reloaded = {} );
    // legacy method, initializes event launchers after deserialization from scenario file
    void
        InitLaunchers();
    // initializes the event launchers added from the indices on (of those driven by input, and of those driven by radio), for a region
    // of the logic loaded during the simulation
    void
        InitLaunchers( std::pair<std::size_t, std::size_t> First );
    // the events in regions of the logic not loaded yet which events of the whole package set off, each with its region; set for a load
    // by regions
    using deferred_events = std::unordered_map<std::string, std::uint64_t, transparent_string_hash, std::equal_to<>>;
    void
        defer( deferred_events Events ) {
            m_deferred = std::move( Events ); }
    // a load from the statements of the logic cache: the statement of the first event of each repeated name in the file, the one
    // which leads the name whatever order the events load in (repeated_names)
    void
        FirstOfRepeatedNames( std::vector<std::pair<std::string, std::uint64_t>> const &Firsts ) {
            for( auto const &[ name, order ] : Firsts ) {
                repeatedNames.FirstInFile( name, order ); } }
    // returns: true for an event in a region of the logic not loaded yet
    bool
        is_deferred( std::string const &Name ) const {
            return m_deferred.contains( Name ); }
    // keeps the launch of an event in a region of the logic not loaded yet until the region loads. returns: false for an event no region
    // holds
    bool
        launch_deferred( std::string const &Name, TDynamicObject const *Owner );
    // for the regions of the logic loaded: binds the events which set off their events and the launchers of the whole package which
    // launch them, then puts the launches kept for each region into the queue, region by region, in the order they came
    void
        release_deferred( std::span<std::uint64_t const> Regions );
    // world.regions: the events of a region of the logic let go of are deferred again, as before the region loaded
    void
        defer_region( std::vector<std::string> const &Names, std::uint64_t Region );
    // world.regions: takes the events Taken picks out of the collection, with the pointers of the launchers of the whole package
    // to them; the names lead to the rest as before. the events are the caller's to delete, and none of them may be in the queue.
    // returns: them, in their order
    std::vector<basic_event *>
        take_out( function_ref<bool( basic_event const * )> Taken );
    // world.regions: takes the launchers Taken picks out of the collections, and out of the queue of the global ones. the
    // launchers are the caller's to delete. returns: them
    std::vector<TEventLauncher *>
        take_out_launchers( std::function<bool( TEventLauncher const * )> const &Taken );
    // world.regions: the birth of the event of the place (table_births)
    std::uint64_t
        birth( std::size_t const Index ) const {
            return Index < m_eventbirths.size() ? m_eventbirths[ Index ] : 0; }
    // the place of each launcher of launchers() among all the launchers made in the order they came in (table_births): the place in
    // launchers() with nothing let go of
    std::vector<std::size_t>
        launcher_places() const;
    // world.regions: the launches kept for the regions of the logic not loaded (launch_deferred()), each with the name of the event and
    // of the vehicle which launched it, for a snapshot
    std::map<std::uint64_t, std::vector<std::pair<std::string, std::string>>> const &
        deferred_launches() const {
            return m_deferredlaunches; }
    // a launch kept for a region, as a snapshot has it
    void
        keep_launch( std::uint64_t const Region, std::string Event, std::string Owner ) {
            m_deferredlaunches[ Region ].emplace_back( std::move( Event ), std::move( Owner ) ); }
    // the launches kept give way to those of a snapshot
    void
        clear_deferred_launches() {
            m_deferredlaunches.clear(); }
    // world.regions: the births of the events and of the launchers (table_births), in their order; 0 for one not in the collection
    std::vector<std::uint64_t>
        births_of( std::span<basic_event * const> Events ) const;
    std::vector<std::uint64_t>
        births_of( std::span<TEventLauncher * const> Launchers ) const;
    // world.regions: the events and the launchers made anew in place of those let go of take their births, and the collections go back
    // into the order of the births (basic_table::settle())
    void
        settle( std::span<basic_event * const> Events, std::span<std::uint64_t const> Births );
    void
        settle( std::span<TEventLauncher * const> Launchers, std::span<std::uint64_t const> Births );
    // world.regions: while a region of the logic let go of loads again, its events named onstart don't go to the queue: they ran
    // when it loaded first
    void
        quiet_start( bool const Quiet ) {
            m_quietstart = Quiet; }
    // the numbers of event launchers driven by input and by radio
    std::pair<std::size_t, std::size_t>
        launcher_counts() const {
            return { m_inputdrivenlaunchers.sequence().size(), m_radiodrivenlaunchers.sequence().size() }; }
    // sends basic content of the class in legacy (text) format to provided stream
    void
        export_as_text( std::ostream &Output ) const;
	std::deque<basic_event *> const &
	    sequence() const {
	        return m_events; }
	// all event launchers, global ones included
	std::vector<TEventLauncher *>
	    launchers() const {
	        auto const &input { m_inputdrivenlaunchers.sequence() };
	        auto const &radio { m_radiodrivenlaunchers.sequence() };
	        std::vector<TEventLauncher *> result( input.begin(), input.end() );
	        result.insert( result.end(), radio.begin(), radio.end() );
	        return result; }
	// while suspended no event gets queued nor run, whoever asks for it: a simulation snapshot puts the vehicles and
	// the rest of a saved state back without the scenery reacting to that
	void
	    suspend( bool const Suspended ) {
	        m_suspended = Suspended; }
	// takes every event out of the queue
	void
	    clear_queue();
	// no event points to the node any more, which is about to be destroyed (a model deleted in the editor)
	void
	    forget( scene::basic_node const *Node ) const;
	// puts the event in the queue to run at the given time (Timer::GetTime()), with none of its delays added:
	// for an event taken from a saved queue. returns: false if the event is in the queue already
	bool
	    restore_queued( basic_event *Event, TDynamicObject const *Activator, double const Launchtime );

private:
    // the parts of AddToQuery()
    static void
        log_lost_call( basic_event &Event, TDynamicObject const *Owner );
    static double
        departure_delay( basic_event const &Event, TDynamicObject const &Owner );
    void
        insert_queued( basic_event *Event );
// types
    using event_sequence = std::deque<basic_event *>;
    using event_map = std::unordered_map<std::string, std::size_t, transparent_string_hash, std::equal_to<>>;
    using eventlauncher_sequence = std::vector<TEventLauncher *>;
// methods
    // a launcher of the whole package (global, or driven by radio) whose first event is in a region of the logic not loaded yet: the
    // launch of the event is kept until the region loads, as the launcher sets it off. nothing for any other launcher
    void
        update_deferred_launcher( TEventLauncher &Launcher );
    // binds the events missing from the events of the whole package and from its launchers, which the regions loaded may hold
    void
        rebind_deferred();
// members
    event_sequence m_events;
    // the birth of each event, and the latest one (table_births)
    std::vector<std::uint64_t> m_eventbirths;
    std::uint64_t m_lastbirth { 0 };
    // the latest order of a statement given to an event (insert()), and the events of the repeated names
    std::uint64_t lastOrder { 0 };
    repeated_names<basic_event> repeatedNames;
    bool m_quietstart { false }; // see quiet_start()
    // the events of the regions of the logic not loaded yet, by name, with their regions; and the launches kept for each region, the
    // name of the event and of the vehicle which launched it
    deferred_events m_deferred;
    std::map<std::uint64_t, std::vector<std::pair<std::string, std::string>>> m_deferredlaunches;
    // legacy version of the above
    basic_event *QueryRootEvent { nullptr };
    basic_event *m_workevent { nullptr };
    event_map m_eventmap;
    basic_table<TEventLauncher> m_inputdrivenlaunchers;
    basic_table<TEventLauncher> m_radiodrivenlaunchers;
    eventlauncher_sequence m_launcherqueue;
	[[no_unique_address]] command_relay m_relay;
	bool m_suspended { false }; // see suspend()
    // a test run without the assets (test.noassets): each run of an event, and each global launcher, draws from an engine seeded by
    // the frame and its name (and the number of the run of the event in the frame), not from the run's engine, so the trains draw
    // the same whatever else the scenery has (the events of the road vehicles)
    std::uint64_t m_drawframe { 0 };
    std::unordered_map<basic_event const *, std::uint32_t> m_drawruns; // the runs of the events in the frame
};



inline
void
basic_event::group( scene::group_handle Group ) {
    m_group = Group;
}

inline
scene::group_handle
basic_event::group() const {
    return m_group;
}

template <class TableType_>
void
basic_event::init_targets( TableType_ &Repository, std::string const &Targettype, bool const Logerrors ) {

    for( auto &target : m_targets ) {
        std::get<scene::basic_node *>( target ) = Repository.find( std::get<std::string>( target ) );
        if( std::get<scene::basic_node *>( target ) == nullptr ) {
            m_ignored = true; // deaktywacja
            if( Logerrors )
                ErrorLog( "Bad event: \"" + m_name + "\" (type: " + type() + ") can't find " + Targettype +" \"" + std::get<std::string>( target ) + "\"" );
        }
    }
}

//---------------------------------------------------------------------------
