/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <chrono>
#include <cstdint>
#include <string>
#include <vector>
#include "vehicle/DynObj.h"
#include "vehicle/Button.h"
#include "vehicle/Gauge.h"
#include "vehicle/cablever.h"
#include "vehicle/controlparts.h"
#include "vehicle/cabstate.h"
#include "vehicle/cabblind.h"
#include "physics/components/wipers.h"
#include "vehicle/enginestart.h"
#include "vehicle/linebreaker.h"
#include "audio/sound.h"
#include "scripting/PyInt.h"
#include "input/command.h"
#include "input/knorrbrakedetent.h"
#include "scripting/pythonscreenviewer.h"
#include "scripting/scriptscreens.h"
#include "utilities/dictionary.h"
#include "utilities/transparenthash.h"

#undef snprintf // pyint.h->python


class model_box;

const double fCzuwakBlink = 0.15;
const float fConverterPrzekaznik = 1.5f; // hunter-261211: do przekaznika nadmiarowego przetwornicy
const float fHaslerTime = 1.2f;

class TCab {

public:
// methods
    void Load(cParser &Parser);
    void Update( bool const Power );
    TGauge &Gauge( int n = -1 ); // pobranie adresu obiektu
    TButton &Button( int n = -1 ); // pobranie adresu obiektu
    // the submodel the lamp of the cab which follows the state shows when lit; none when no lamp follows it
    TSubModel const *LampFollowing( bool const *State ) const;
    // the submodels its lamps show when lit
    void LampParts( std::vector<TSubModel const *> &Parts ) const;
// members
	glm::vec3 CabPos1{0, 1, 1};
	glm::vec3 CabPos2{0, 1, -1};
    bool bEnabled { false };
    bool bOccupied { true };
    bool bLight { false }; // hunter-091012: czy swiatlo jest zapalone?
    bool bLightDim { false }; // hunter-091012: czy przyciemnienie kabiny jest zapalone?
    float LightLevel{ 0.f }; // last calculated interior light level
    std::vector<cab_blinds::Blind> blinds; // of this cab, while it's the one loaded

private:
// members
    std::deque<TGauge> ggList; // need a container which doesn't invalidate references
    std::vector<TButton> btList;
};

class control_mapper {
    control_parts::controls<TSubModel> m_controls;
    using stringset = std::unordered_set<std::string, transparent_string_hash, std::equal_to<>>;
    stringset m_names; // names of registered controls
    std::vector<std::pair<std::string, TGauge const *>> m_gauges; // the controls, with their labels
    std::unordered_map<std::string, TSubModel *, transparent_string_hash, std::equal_to<>> m_places; // the submodels of the controls, the gauges and the lamps
    // the submodels of the control and of its duplicates
    void
        insertNames( TGauge const &Gauge, std::string const &Label );
public:
    void
        clear();
    void
        insert( TGauge const &Gauge, std::string const &Label );
    // a submodel which is a control without a gauge
    void
        insertPart( TSubModel &Submodel, std::string const &Label );
    // the name of the control the submodel is, or is a part of
    std::string
        find( TSubModel const *Control ) const;
    bool
        contains( std::string const &Control ) const;
    std::vector<std::pair<std::string, TGauge const *>> const &
        gauges() const {
            return m_gauges; }
    // remembers the submodel of an element of the cab, the first one of its name
    void
        place( std::string const &Label, TSubModel *Submodel ) {
            if( Submodel != nullptr ) { m_places.try_emplace( Label, Submodel ); } }
    // the submodel of the element, none for an unknown name
    TSubModel *
        submodel( std::string_view Label ) const;
};

class TTrain {

    friend class drivingaid_panel;

  public:
// types
    struct state_t {
        std::uint8_t shp;
        std::uint8_t alerter;
        std::uint8_t radio_stop;
        std::uint8_t motor_resistors;
        std::uint8_t line_breaker;
        std::uint8_t ground_relay;
        std::uint8_t motor_overload;
        std::uint8_t motor_connectors;
        std::uint8_t wheelslip;
        std::uint8_t converter_overload;
        std::uint8_t converter_off;
        std::uint8_t compressor_overload;
        std::uint8_t ventilator_overload;
        std::uint8_t motor_overload_threshold;
        std::uint8_t train_heating;
        std::uint8_t cab;
        std::uint8_t recorder_braking;
        std::uint8_t recorder_power;
        std::uint8_t alerter_sound;
        std::uint8_t coupled_hv_voltage_relays;
        float velocity;
        float reservoir_pressure;
        float pipe_pressure;
        float brake_pressure;
        float pantograph_pressure;
        float hv_voltage;
        std::array<float, 3> hv_current;
        float engine_voltage;
        float lv_voltage;
		double distance;
		std::uint8_t radio_channel;
		std::uint8_t springbrake_active;
        std::uint8_t epbrake_enabled;
		std::uint8_t dir_forward;
		std::uint8_t dir_backward;
		std::uint8_t doorleftallowed;
		std::uint8_t doorleftopened;
		std::uint8_t doorrightallowed;
		std::uint8_t doorrightopened;
		std::uint8_t doorstepallowed;
		std::uint8_t battery;
		std::uint8_t emergencybrake;
		std::uint8_t lockpipe;
		bool radiomessageindicator;
		std::uint8_t pantograph_front;
		std::uint8_t pantograph_rear;
		// the lights switched on (light::) at the end of the cab the driver is in, and at the other one
		int lights_front;
		int lights_rear;
		int lights_position; // of the selector of the presets
		int dimmer_position;
		std::array<int, physics::Wipers::controlCount> wiper_positions;
		bool etcs; // fitted; the next ones mean something with it only
		std::uint8_t etcs_level; // physics::EtcsLevelNumber()
		std::uint8_t etcs_mode; // physics::EtcsModeNumber()
		bool etcs_acknowledgement; // one is asked for
		bool cruise; // fitted; the next ones mean something with it only
		bool cruise_active;
		float cruise_speed;
    };

    struct screen_entry {

        std::string script;
        std::string target;
		double updatetime = 0;
		double updatetimecounter = 0;
        std::shared_ptr<python_rt> rt;
        std::shared_ptr<python_screen_viewer> viewer;
        std::shared_ptr<std::vector<glm::vec2>> touch_list;

        dictionary_source parameters; // cached pre-processed optional per-screen parameters

        void deserialize( cParser &Input );
        bool deserialize_mapping( cParser &Input );
    };

	using screenentry_sequence = std::vector<screen_entry>;

	// a screen of the cab with an image of its own, python or drawn by a script, for showing it elsewhere
	struct SharedScreen {
		std::string name;
		std::shared_ptr<python_rt> python;
		std::shared_ptr<script_screen> script;
		// where the points touched go, as those of a click in the cab; made anew with every load of a cab
		std::shared_ptr<std::vector<glm::vec2>> touches;
		// the model of the cab and the material on it which shows the image
		TModel3d const *model{nullptr};
		int material{0};
		// the display of a radiotelephone
		bool radio{false};
	};

	// what is heard from the radio of the cab now: a message, or the signal of the radio-stop
	struct RadioSound {
		std::uint64_t id{0}; // of this playing of it
		std::vector<std::string> files; // played one after another
		bool loop{false}; // the last one goes round
		double played{0.0}; // s, since it began
		float volume{1.f};
	};

    // a screen of the cab drawn by a script (luascreen:, wasmscreen: in the .mmd)
    struct script_screen_entry {
        script_screens::screen_config config;
        dictionary_source parameters; // the config's parameters, pre-processed
        std::shared_ptr<void> kept_texture; // keeps the surface made as long as the cab is loaded (ITexture::keep())
        std::shared_ptr<script_screen> screen;
        std::shared_ptr<std::vector<glm::vec2>> touch_list;
    };

// methods
    bool CabChange(int iDirection);
    bool ShowNextCurrent{false}; // pokaz przd w podlaczonej lokomotywie (ET41)
    bool InitializeCab(int NewCabNo, std::string const &asFileName);
    TTrain();
	~TTrain();
    // McZapkie-010302
    bool Init(TDynamicObject *NewDynamicObject, bool e3d = false);

    inline glm::dvec3 GetDirection() const
	{
        return DynamicObject->VectorFront(); };
    inline glm::dvec3 GetUp() const
	{
        return DynamicObject->VectorUp(); };
    inline
    std::string GetLabel( TSubModel const *Control ) const {
        return m_controlmapper.find( Control ); }
    // the direction the mouse drags universal control Index in to any position between its ends, none if the control
    // is only set to its ends (MaSzyna-EU07/maszyna#62)
    universal_drag::direction universal_drag_direction( int const Index ) const;
    // the controls of the cab with their labels, each once: its copies are its mirrors()
    std::vector<std::pair<std::string, TGauge const *>> const &Controls() const {
        return m_controlmapper.gauges(); }
    // the submodel of an element of the present cab, by its name in the .mmd: a control, a gauge or a lamp
    TSubModel *Element( std::string_view const Label ) const {
        return m_controlmapper.submodel( Label ); }
    // the box around parts of the present cab in the space of its model, as they are now
    model_box ElementBox( std::vector<TSubModel *> const &Parts ) const;
    // the levers of the cab a hand can take (vr)
    std::vector<cab_lever> Levers() const;
    // the position universal control Index is set to, from 0 to 1
    float universal_position( int const Index ) const;
    // the direction the mouse drags the handle on the drive of Wiper in (drag: of its wiperNdrive:), none if the handle is
    // only held; and the position of the wiper the drag starts from, 0 parked .. 1 at the far end
    universal_drag::direction WiperHandleDragDirection( int const Wiper ) const;
    float WiperHandlePosition( int const Wiper ) const;
    // the direction the mouse drags the knob of the reducer of Wiper in (drag: of its wiperNreducer:), none if it is only
    // turned while held; and its setting, 0 closed .. 1 its full outlet
    universal_drag::direction WiperReducerDragDirection( int const Wiper ) const;
    float WiperReducerSetting( int const Wiper ) const;
    // a blind of the present cab and whether it's taken by its cord
    struct BlindGrip {
        int blind;
        bool cord;
    };
    // the blind the submodel is, or is a part of
    std::optional<BlindGrip> BlindAt( TSubModel const *Control ) const;
    // the mouse starts to drag the blind, from where it is and along it as seen now
    cab_blinds::Drag DragBlind( int Index ) const;
    void UpdateCab();
    bool Update( double const Deltatime );
    // the editor, where the train isn't updated (the lights of the model window, the keys of the game in the view of the cab): the
    // lights of the cab switched as their keys in the game switch them, and the cab shown so at once
    enum class cab_light : int { cab, cabDimmed, desk, instruments, timetable, compartments };
    static constexpr std::array<cab_light, 6> cab_lights { cab_light::cab, cab_light::cabDimmed, cab_light::desk, cab_light::instruments, cab_light::timetable, cab_light::compartments };
    // the command of the key which switches the light in the game
    static user_command CabLightCommand( cab_light Light );
    // whether the cab has the switch of the light, and whether it's on
    bool HasCabLight( cab_light Light ) const;
    bool CabLightOn( cab_light Light ) const;
    void ToggleCabLight( cab_light Light );
    // the lamps and the switches of the cab and its light brought in line with their states, each frame the editor shows the cab: a lamp
    // shows lit when its switch is on, also in a vehicle whose batteries are off, so that the light sources hung on it can be seen; so
    // do the lights of the instruments, the desk and the timetable
    void UpdateCabLightsForEditor();
    // the submodel of the cab model the lamp of the cab (i-cablight:) shows when it's lit; none when the cab has no such lamp
    TSubModel const *CabLightSubmodel() const;
    // the cab taken, by its index (cab_definitions::Index: 0 the engine room, 1 the front cab, 2 the rear one), and those the .mmd
    // defines
    int CabIndex() const { return iCabn; }
    std::array<bool, 3> DefinedCabs() const;
    // the model and the controls of the cab of the index loaded to be looked at, while the vehicle stays occupied, driven and set as
    // it was; false when the .mmd defines no such cab or it doesn't load, the cab loaded before staying then
    bool TakeCab( int Index );
    // the parts of the cab model its lamps show when lit, the lights of the desk, the instruments and the timetable too (the editor
    // hangs light sources on them)
    void LampParts( std::vector<TSubModel const *> &Parts ) const;
    // the parts of Update, in the order it calls them (vehicle/cab/update.cpp)
  private:
    void updateLineBreakerState( double const Deltatime );
    void updateTimers( double const Deltatime );
    void updateDoorAndDirectionStates();
    void processReceivedCommands();
    void returnMasterController( double const Deltatime );
    void updateTachometer( double const Deltatime );
    void updateVoltagesAndCurrents();
    void resetUnitStates();
    void updateUnitStates();
    void completeUnitStates( int const in );
    void updateFeedbackGauges() const;
    void updateConverterOverload( double const Deltatime );
    void updateSecondUnitGauges();
    void updateClock();
    void updateEngineGauges();
    void updateBasicLamps();
    void updateCircuitLamps( double const Deltatime );
    void updateTrainLamps();
    void turnOffLamps();
    void updateSecondUnitLamps( bool const lowvoltagepower );
    void updateMasterControllers( bool const lowvoltagepower );
    void updateBrakeControllers();
    void updateCabSwitches( bool const lowvoltagepower );
    void updateWiperGauges();
    // the knobs of the reducers of the wipers turned for as long as they are held (wiperNreducerincrease / decrease)
    void turnWiperReducers(double dt);
    void stepWiperSwitch(int wiper, int delta);
    void loadBlind( cParser &Parser );
    // once the model of the cab is ready: shows the blinds where they are, and tells of the ones which can't be used
    void startBlinds();
    // rolls up those whose cords are held, and shows all of them as far down as they are
    void updateBlinds( double Deltatime );
    void updateHeatingAndInstrumentLights();
    void updateButtons();
    void updateAuxiliaryButtons( bool const lowvoltagepower );
    void updateCabLightLevels();
  public:
	void UpdateDirectionRelays();
	void SetupDirectionRelays();
	bool prevBatState = false;
	int prevDirection = 0;
    void add_distance( double const Distance );
    // McZapkie-310302: ladowanie parametrow z pliku
    bool LoadMMediaFile(std::string const &asFileName);
    std::shared_ptr<dictionary_source> GetTrainState( dictionary_source const &Extraparameters );
    state_t get_state() const;
    // the voltage across the motors as its gauge shows it, for the cab without that gauge too
    double EngineVoltage() const;
    // the lights and the radio of the cab as the player set them, and set at once, with their controls: for a simulation snapshot
    cab_state CabState() const;
    void CabState( cab_state const &State );
    // the dimmer of the headlights put to the position, with its switch
    void Dimmer( int Position );
	inline float get_radiovolume() const { return m_radiovolume; }
    // basic_table interface
    inline
    std::string name() const {
        return Dynamic()->name(); }
	// the vehicle and the cab the driver is in. a command which names it (command_data::payload) is carried out only there: the driver may
	// have gone to another cab by the time the train gets to it
	std::string Place() const;
	bool Takes(command_data const &Command) const { return Command.payload.empty() || (false == pending_delete && Command.payload == Place()); }

  private:
// types
    using command_handler = void (*)( TTrain *Train, command_data const &Command );
    using commandhandler_map = std::unordered_map<user_command, command_handler>;
    struct RadioMessage {
        int channel{0};
        std::shared_ptr<sound_source> sound;
        std::uint64_t id{0};
        double started{0.0}; // the time of the audio renderer
    };
// methods
    // clears state of all cabin controls
    void clear_cab_controls();
    // sets cabin controls based on current state of the vehicle
    // NOTE: we can get rid of this function once we have per-cab persistent state
    void set_cab_controls( int const Cab );
    // the parts of set_cab_controls(), in their order
    void setLineBreakerControls();
    void setPantographControls();
    void setDriveControls();
    void setLightControls( int const Cab );
    void setDoorControls();
    void setHeatingAndBrakeControls();
    void setWiperControls();
    void setPumpControls();
    void setMotorFanControls();
    void setInverterControls();
    // sets the cab interior light as the selected light preset says, if it says anything (eu07/maszyna#529)
    void set_cab_light_from_lights_preset();
    // initializes a gauge matching provided label. returns: true if the label was found, false otherwise
    bool initialize_gauge(cParser &Parser, std::string const &Label, int const Cabindex);
    // the parts of initialize_gauge(), each with its own labels
    bool initializeMappedGauge(cParser &Parser, std::string const &Label);
    bool initializeStateGauge(cParser &Parser, std::string const &Label);
    bool initializeBoolGauge(cParser &Parser, std::string const &Label, int const Cabindex);
    bool initializeIntGauge(cParser &Parser, std::string const &Label, int const Cabindex);
    bool initializeFmRadioGauge(cParser &Parser, std::string const &Label, int const Cabindex);
    bool initializeDedicatedGauge(cParser &Parser, std::string const &Label);
    bool initializeTachometer(cParser &Parser, std::string const &Label, int const Cabindex);
    bool initializeFloatGauge(cParser &Parser, std::string const &Label, int const Cabindex);
    bool initializePressureGauge(cParser &Parser, std::string const &Label, int const Cabindex);
    bool initializeDoubleGauge(cParser &Parser, std::string const &Label, int const Cabindex);
    bool initializeSpecialGauge(cParser &Parser, std::string const &Label, int const Cabindex);
    // initializes a button matching provided label. returns: true if the label was found, false otherwise
    bool initialize_button(cParser &Parser, std::string const &Label, int const Cabindex);
    // helper, returns true for EMU with oerlikon brake
    bool is_eztoer() const;
    // helper, returns true if both horn tones are operated with the same lever, without separate low and high tone buttons
    bool has_single_horn_lever() const {
        return ggHornButton.SubModel != nullptr && ggHornLowButton.SubModel == nullptr && ggHornHighButton.SubModel == nullptr; }
    // locates nearest vehicle belonging to the consist
	TDynamicObject *find_nearest_consist_vehicle(bool freefly, glm::vec3 pos) const;
    // move the master controller to specified position
    void set_master_controller( double const Position );
    // moves train brake lever to specified position, potentially emits switch sound if conditions are met
    void set_train_brake( double const Position );
    // potentially moves train brake lever to neutral position
    void zero_charging_train_brake();
    // sets specified brake acting speed for specified vehicle, potentially updating state of cab controls to match
    void set_train_brake_speed( TDynamicObject *Vehicle, int const Speed );
    // sets the motor connector button in paired unit to specified state
    void set_paired_open_motor_connectors_button( bool const State );
    // helper, common part of pantograph selection methods
    void change_pantograph_selection( int const Change );
    // helper, common part of pantograh valves state update methods
    void update_pantograph_valves();
    // the Index-th other vehicle in multiple whose engine the cab starts with its own switches (0: mainb_*, 1: mainc_*)
    physics::Vehicle *remote_engine( std::size_t const Index ) const;
    // the switches starting the engines of the other vehicles in multiple, for Deltatime seconds
    void update_remote_linebreakers( double const Deltatime );
    // update function subroutines
    void update_sounds( double const Deltatime );
    void updateIndependentBrakeSounds( double const Deltatime );
    void updateFv4aSounds(double Deltatime);
    void updateDriverValveSounds(double Deltatime);
    void updateBlocksSound();
    void updateSpeedSounds();
    void updateRainSound();
    void updateHaslerSound();
    void updatePoweredSounds();
    void stopPoweredSounds();
    void switchAlerterBuzzer( bool const State );
    void update_sounds_runningnoise( sound_source &Sound );
    void update_sounds_resonancenoise( sound_source &Sound ) const;
    void update_sounds_radio();
    // the radio is on and tuned to the channel
    bool radioHeard( int const channel ) const;
    bool radioElsewhere() const;
    // the volume of a message on the channel in this cab now
    float radioVolumeHere( RadioMessage const &message, float volume ) const;
    void update_sounds_fmradio( double const Deltatime );
    // the sounds of the ETCS on board, for the state of its supervision and its messages
    void updateEtcsSounds();
    inline
    VehicleEnd cab_to_end( int const End ) const {
        return End == 2 ? VehicleEnd::rear : VehicleEnd::front; }
    inline
    VehicleEnd cab_to_end() const {
        return cab_to_end( iCabn ); }
	void update_screens(double dt);
	void update_script_screens();
	// finds the submodel and the texture a cab screen is drawn on. returns false when the screen is to be ignored
	bool find_screen_surface(std::string const &Target, std::string_view Kind, TSubModel *&Submodel, ITexture *&Texture) const;
	void load_script_screen(cParser &Parser, script_language Language);

    // command handlers
    // NOTE: we're currently using universal handlers and static handler map but it may be beneficial to have these implemented on individual class instance basis
    // TBD, TODO: consider this approach if we ever want to have customized consist behaviour to received commands, based on the consist/vehicle type or whatever
	static void OnCommand_lightsset(TTrain *Train, command_data const &Command);
	static void OnCommand_wiperswitchincrease(TTrain *Train, command_data const &Command);
	static void OnCommand_wiperswitchdecrease(TTrain *Train, command_data const &Command);
	static void OnCommand_wiperownswitchincrease(TTrain *Train, command_data const &Command);
	static void OnCommand_wiperownswitchdecrease(TTrain *Train, command_data const &Command);
	static void OnCommand_wipercutofftoggle(TTrain *Train, command_data const &Command);
	static void OnCommand_wiperhandle(TTrain *Train, command_data const &Command);
	static void OnCommand_wiperhandleset(TTrain *Train, command_data const &Command);
	static void OnCommand_wiperreducerincrease(TTrain *Train, command_data const &Command);
	static void OnCommand_wiperreducerdecrease(TTrain *Train, command_data const &Command);
	static void OnCommand_wiperreducerset(TTrain *Train, command_data const &Command);
	static void OnCommand_blindset(TTrain *Train, command_data const &Command);
	static void OnCommand_blindroll(TTrain *Train, command_data const &Command);
    static void OnCommand_aidriverenable( TTrain *Train, command_data const &Command );
    static void OnCommand_aidriverdisable( TTrain *Train, command_data const &Command );
    static void OnCommand_jointcontrollerset( TTrain *Train, command_data const &Command );

    static void OnCommand_mastercontrollerincrease( TTrain *Train, command_data const &Command );
    static void OnCommand_mastercontrollerincreasefast( TTrain *Train, command_data const &Command );
    static void OnCommand_mastercontrollerdecrease( TTrain *Train, command_data const &Command );
    static void OnCommand_mastercontrollerdecreasefast( TTrain *Train, command_data const &Command );
    static void OnCommand_mastercontrollerset( TTrain *Train, command_data const &Command );

	static void OnCommand_DynamicBrakeControllerIncrease( TTrain *Train, command_data const &Command );
	static void OnCommand_DynamicBrakeControllerIncreaseFast( TTrain *Train, command_data const &Command );
	static void OnCommand_DynamicBrakeControllerDecrease( TTrain *Train, command_data const &Command );
	static void OnCommand_DynamicBrakeControllerDecreaseFast( TTrain *Train, command_data const &Command );
	static void OnCommand_DynamicBrakeControllerSet( TTrain *Train, command_data const &Command );

    static void OnCommand_secondcontrollerincrease( TTrain *Train, command_data const &Command );
    static void OnCommand_secondcontrollerincreasefast( TTrain *Train, command_data const &Command );
    static void OnCommand_secondcontrollerdecrease( TTrain *Train, command_data const &Command );
    static void OnCommand_secondcontrollerdecreasefast( TTrain *Train, command_data const &Command );
    static void OnCommand_secondcontrollerset( TTrain *Train, command_data const &Command );
    static void OnCommand_notchingrelaytoggle( TTrain *Train, command_data const &Command );
    static void OnCommand_tempomattoggle( TTrain *Train, command_data const &Command );
    static void OnCommand_tempomatdisable( TTrain *Train, command_data const &Command );
    static void OnCommand_controllerpoweroff( TTrain *Train, command_data const &Command );
    static void OnCommand_mucurrentindicatorothersourceactivate( TTrain *Train, command_data const &Command );
    static void OnCommand_independentbrakeincrease( TTrain *Train, command_data const &Command );
    static void OnCommand_independentbrakeincreasefast( TTrain *Train, command_data const &Command );
    static void OnCommand_independentbrakedecrease( TTrain *Train, command_data const &Command );
    static void OnCommand_independentbrakedecreasefast( TTrain *Train, command_data const &Command );
    static void OnCommand_independentbrakeset( TTrain *Train, command_data const &Command );
    static void OnCommand_independentbrakebailoff( TTrain *Train, command_data const &Command );
	static void OnCommand_universalbrakebutton1(TTrain *Train, command_data const &Command);
	static void OnCommand_universalbrakebutton2(TTrain *Train, command_data const &Command);
	static void OnCommand_universalbrakebutton3(TTrain *Train, command_data const &Command);
    static void OnCommand_trainbrakeincrease( TTrain *Train, command_data const &Command );
    static void OnCommand_trainbrakedecrease( TTrain *Train, command_data const &Command );
    static void OnCommand_trainbrakeset( TTrain *Train, command_data const &Command );
    static void OnCommand_trainbrakecharging( TTrain *Train, command_data const &Command );
    static void OnCommand_trainbrakerelease( TTrain *Train, command_data const &Command );
    static void OnCommand_trainbrakefirstservice( TTrain *Train, command_data const &Command );
    static void OnCommand_trainbrakeservice( TTrain *Train, command_data const &Command );
    static void OnCommand_trainbrakefullservice( TTrain *Train, command_data const &Command );
    static void OnCommand_trainbrakehandleoff( TTrain *Train, command_data const &Command );
    static void OnCommand_trainbrakeemergency( TTrain *Train, command_data const &Command );
    static void OnCommand_trainbrakebasepressureincrease( TTrain *Train, command_data const &Command );
    static void OnCommand_trainbrakebasepressuredecrease( TTrain *Train, command_data const &Command );
    static void OnCommand_trainbrakebasepressurereset( TTrain *Train, command_data const &Command );
    static void OnCommand_trainbrakeoperationtoggle( TTrain *Train, command_data const &Command );
    static void OnCommand_manualbrakeincrease( TTrain *Train, command_data const &Command );
    static void OnCommand_manualbrakedecrease( TTrain *Train, command_data const &Command );
    static void OnCommand_alarmchaintoggle( TTrain *Train, command_data const &Command );
    static void OnCommand_alarmchainenable(TTrain *Train, command_data const &Command);
    static void OnCommand_alarmchaindisable(TTrain *Train, command_data const &Command);
    static void OnCommand_wheelspinbrakeactivate( TTrain *Train, command_data const &Command );
    static void OnCommand_sandboxactivate( TTrain *Train, command_data const &Command );
	static void OnCommand_autosandboxtoggle(TTrain *Train, command_data const &Command);
	static void OnCommand_autosandboxactivate(TTrain *Train, command_data const &Command);
	static void OnCommand_autosandboxdeactivate(TTrain *Train, command_data const &Command);
    static void OnCommand_epbrakecontroltoggle( TTrain *Train, command_data const &Command );
    static void OnCommand_epbrakecontrolenable( TTrain *Train, command_data const &Command );
    static void OnCommand_epbrakecontroldisable( TTrain *Train, command_data const &Command );
	static void OnCommand_trainbrakeoperationmodeincrease(TTrain *Train, command_data const &Command);
	static void OnCommand_trainbrakeoperationmodedecrease(TTrain *Train, command_data const &Command);
    static void OnCommand_brakeactingspeedincrease( TTrain *Train, command_data const &Command );
    static void OnCommand_brakeactingspeeddecrease( TTrain *Train, command_data const &Command );
    static void OnCommand_brakeactingspeedsetcargo( TTrain *Train, command_data const &Command );
    static void OnCommand_brakeactingspeedsetpassenger( TTrain *Train, command_data const &Command );
    static void OnCommand_brakeactingspeedsetrapid( TTrain *Train, command_data const &Command );
    static void OnCommand_brakeloadcompensationincrease( TTrain *Train, command_data const &Command );
    static void OnCommand_brakeloadcompensationdecrease( TTrain *Train, command_data const &Command );
    static void OnCommand_mubrakingindicatortoggle( TTrain *Train, command_data const &Command );
    static void OnCommand_reverserincrease( TTrain *Train, command_data const &Command );
    static void OnCommand_reverserdecrease( TTrain *Train, command_data const &Command );
    static void OnCommand_reverserforwardhigh( TTrain *Train, command_data const &Command );
    static void OnCommand_reverserforward( TTrain *Train, command_data const &Command );
    static void OnCommand_reverserneutral( TTrain *Train, command_data const &Command );
    static void OnCommand_reverserbackward( TTrain *Train, command_data const &Command );
    static void OnCommand_alerteracknowledge( TTrain *Train, command_data const &Command );
	static void OnCommand_cabsignalacknowledge( TTrain *Train, command_data const &Command );
	// etcsdmi;<request>;<value>: what the DMI of the ETCS hands over (physics::EtcsRequest)
	static void OnCommand_etcsdmi( TTrain *Train, command_data const &Command );
    static void OnCommand_batterytoggle( TTrain *Train, command_data const &Command );
    static void OnCommand_batteryenable( TTrain *Train, command_data const &Command );
    static void OnCommand_batterydisable( TTrain *Train, command_data const &Command );
	static void OnCommand_cabactivationtoggle(TTrain *Train, command_data const &Command);
	static void OnCommand_cabactivationenable(TTrain *Train, command_data const &Command);
	static void OnCommand_cabactivationdisable(TTrain *Train, command_data const &Command);
    static void OnCommand_pantographcompressorvalvetoggle( TTrain *Train, command_data const &Command );
    static void OnCommand_pantographcompressorvalveenable( TTrain *Train, command_data const &Command );
    static void OnCommand_pantographcompressorvalvedisable( TTrain *Train, command_data const &Command );
    static void OnCommand_pantographcompressoractivate( TTrain *Train, command_data const &Command );
    static void OnCommand_pantographtogglefront( TTrain *Train, command_data const &Command );
    static void OnCommand_pantographtogglerear( TTrain *Train, command_data const &Command );
    static void OnCommand_pantographraisefront( TTrain *Train, command_data const &Command );
    static void OnCommand_pantographraiserear( TTrain *Train, command_data const &Command );
    static void OnCommand_pantographlowerfront( TTrain *Train, command_data const &Command );
    static void OnCommand_pantographlowerrear( TTrain *Train, command_data const &Command );
    static void OnCommand_pantographlowerall( TTrain *Train, command_data const &Command );
    static void OnCommand_pantographselectnext( TTrain *Train, command_data const &Command );
    static void OnCommand_pantographselectprevious( TTrain *Train, command_data const &Command );
    static void OnCommand_pantographtoggleselected( TTrain *Train, command_data const &Command );
    static void OnCommand_pantographraiseselected( TTrain *Train, command_data const &Command );
    static void OnCommand_pantographlowerselected( TTrain *Train, command_data const &Command );
    static void OnCommand_pantographvalvesupdate( TTrain *Train, command_data const &Command );
    static void OnCommand_pantographvalvesoff( TTrain *Train, command_data const &Command );
    static void OnCommand_linebreakertoggle( TTrain *Train, command_data const &Command );
    static void OnCommand_linebreakeropen( TTrain *Train, command_data const &Command );
    static void OnCommand_linebreakerclose( TTrain *Train, command_data const &Command );
    static void OnCommand_linebreakertoggleremote( TTrain *Train, command_data const &Command );
    static void OnCommand_linebreakeropenremote( TTrain *Train, command_data const &Command );
    static void OnCommand_linebreakercloseremote( TTrain *Train, command_data const &Command );
    static void OnCommand_fuelpumptoggle( TTrain *Train, command_data const &Command );
    static void OnCommand_fuelpumpenable( TTrain *Train, command_data const &Command );
    static void OnCommand_fuelpumpdisable( TTrain *Train, command_data const &Command );
    static void OnCommand_oilpumptoggle( TTrain *Train, command_data const &Command );
    static void OnCommand_oilfuelpumptoggle( TTrain *Train, command_data const &Command );
    static void OnCommand_oilpumpenable( TTrain *Train, command_data const &Command );
    static void OnCommand_oilpumpdisable( TTrain *Train, command_data const &Command );
    static void OnCommand_tractionmodetoggle( TTrain *Train, command_data const &Command );
    static void OnCommand_tractionmodecatenary( TTrain *Train, command_data const &Command );
    static void OnCommand_tractionmodegenset( TTrain *Train, command_data const &Command );
    static void OnCommand_gensettoggle( TTrain *Train, command_data const &Command );
    static void OnCommand_gensetenable( TTrain *Train, command_data const &Command );
    static void OnCommand_gensetdisable( TTrain *Train, command_data const &Command );
    static void OnCommand_waterheaterbreakertoggle( TTrain *Train, command_data const &Command );
    static void OnCommand_waterheaterbreakerclose( TTrain *Train, command_data const &Command );
    static void OnCommand_waterheaterbreakeropen( TTrain *Train, command_data const &Command );
    static void OnCommand_waterheatertoggle( TTrain *Train, command_data const &Command );
    static void OnCommand_waterheaterenable( TTrain *Train, command_data const &Command );
    static void OnCommand_waterheaterdisable( TTrain *Train, command_data const &Command );
    static void OnCommand_waterpumpbreakertoggle( TTrain *Train, command_data const &Command );
    static void OnCommand_waterpumpbreakerclose( TTrain *Train, command_data const &Command );
    static void OnCommand_waterpumpbreakeropen( TTrain *Train, command_data const &Command );
    static void OnCommand_waterpumptoggle( TTrain *Train, command_data const &Command );
    static void OnCommand_waterpumpenable( TTrain *Train, command_data const &Command );
    static void OnCommand_waterpumpdisable( TTrain *Train, command_data const &Command );
    static void OnCommand_watercircuitslinktoggle( TTrain *Train, command_data const &Command );
    static void OnCommand_watercircuitslinkenable( TTrain *Train, command_data const &Command );
    static void OnCommand_watercircuitslinkdisable( TTrain *Train, command_data const &Command );
    static void OnCommand_convertertoggle( TTrain *Train, command_data const &Command );
    static void OnCommand_converterenable( TTrain *Train, command_data const &Command );
    static void OnCommand_converterdisable( TTrain *Train, command_data const &Command );
    static void OnCommand_convertertogglelocal( TTrain *Train, command_data const &Command );
    static void OnCommand_converteroverloadrelayreset( TTrain *Train, command_data const &Command );
    static void OnCommand_compressortoggle( TTrain *Train, command_data const &Command );
    static void OnCommand_compressorenable( TTrain *Train, command_data const &Command );
    static void OnCommand_compressordisable( TTrain *Train, command_data const &Command );
    static void OnCommand_compressortogglelocal( TTrain *Train, command_data const &Command );
	static void OnCommand_compressorpresetactivatenext( TTrain *Train, command_data const &Command );
	static void OnCommand_compressorpresetactivateprevious( TTrain *Train, command_data const &Command );
	static void OnCommand_compressorpresetactivatedefault(TTrain *Train, command_data const &Command);
    static void OnCommand_motorblowerstogglefront( TTrain *Train, command_data const &Command );
    static void OnCommand_motorblowersenablefront( TTrain *Train, command_data const &Command );
    static void OnCommand_motorblowersdisablefront( TTrain *Train, command_data const &Command );
    static void OnCommand_motorblowerstogglerear( TTrain *Train, command_data const &Command );
    static void OnCommand_motorblowersenablerear( TTrain *Train, command_data const &Command );
    static void OnCommand_motorblowersdisablerear( TTrain *Train, command_data const &Command );
    static void OnCommand_motorblowersdisableall( TTrain *Train, command_data const &Command );
    static void OnCommand_coolingfanstoggle( TTrain *Train, command_data const &Command );
    static void OnCommand_motorconnectorsopen( TTrain *Train, command_data const &Command );
    static void OnCommand_motorconnectorsclose( TTrain *Train, command_data const &Command );
    static void OnCommand_motordisconnect( TTrain *Train, command_data const &Command );
    static void OnCommand_motoroverloadrelaythresholdtoggle( TTrain *Train, command_data const &Command );
    static void OnCommand_emergencymotorstoggle( TTrain *Train, command_data const &Command );
    static void OnCommand_emergencyexcitationtoggle( TTrain *Train, command_data const &Command );
    static void OnCommand_coolingautomatictoggle( TTrain *Train, command_data const &Command );
    static void OnCommand_watershutterstoggle( TTrain *Train, command_data const &Command );
    static void OnCommand_oilshutterstoggle( TTrain *Train, command_data const &Command );
    static void OnCommand_radiatorfantoggle( TTrain *Train, command_data const &Command );
    static void OnCommand_motoroverloadrelaythresholdsetlow( TTrain *Train, command_data const &Command );
    static void OnCommand_motoroverloadrelaythresholdsethigh( TTrain *Train, command_data const &Command );
    static void OnCommand_motoroverloadrelayreset( TTrain *Train, command_data const &Command );
    static void OnCommand_universalrelayreset( TTrain *Train, command_data const &Command );
    static void OnCommand_heatingtoggle( TTrain *Train, command_data const &Command );
    static void OnCommand_heatingenable( TTrain *Train, command_data const &Command );
    static void OnCommand_heatingdisable( TTrain *Train, command_data const &Command );
    static void OnCommand_lightspresetactivatenext( TTrain *Train, command_data const &Command );
    static void OnCommand_lightspresetactivateprevious( TTrain *Train, command_data const &Command );
    static void OnCommand_headlighttoggleleft( TTrain *Train, command_data const &Command );
    static void OnCommand_headlightenableleft( TTrain *Train, command_data const &Command );
    static void OnCommand_headlightdisableleft( TTrain *Train, command_data const &Command );
    static void OnCommand_headlighttoggleright( TTrain *Train, command_data const &Command );
    static void OnCommand_headlightenableright( TTrain *Train, command_data const &Command );
    static void OnCommand_headlightdisableright( TTrain *Train, command_data const &Command );
    static void OnCommand_headlighttoggleupper( TTrain *Train, command_data const &Command );
    static void OnCommand_headlightenableupper( TTrain *Train, command_data const &Command );
    static void OnCommand_headlightdisableupper( TTrain *Train, command_data const &Command );
    static void OnCommand_redmarkertoggleleft( TTrain *Train, command_data const &Command );
    static void OnCommand_redmarkerenableleft( TTrain *Train, command_data const &Command );
    static void OnCommand_redmarkerdisableleft( TTrain *Train, command_data const &Command );
    static void OnCommand_redmarkertoggleright( TTrain *Train, command_data const &Command );
    static void OnCommand_redmarkerenableright( TTrain *Train, command_data const &Command );
    static void OnCommand_redmarkerdisableright( TTrain *Train, command_data const &Command );
    static void OnCommand_headlighttogglerearleft( TTrain *Train, command_data const &Command );
    static void OnCommand_headlightenablerearleft( TTrain *Train, command_data const &Command );
    static void OnCommand_headlightdisablerearleft( TTrain *Train, command_data const &Command );
    static void OnCommand_headlighttogglerearright( TTrain *Train, command_data const &Command );
    static void OnCommand_headlightenablerearright( TTrain *Train, command_data const &Command );
    static void OnCommand_headlightdisablerearright( TTrain *Train, command_data const &Command );
    static void OnCommand_headlighttogglerearupper( TTrain *Train, command_data const &Command );
    static void OnCommand_headlightenablerearupper( TTrain *Train, command_data const &Command );
    static void OnCommand_headlightdisablerearupper( TTrain *Train, command_data const &Command );
	static void OnCommand_modernlightdimmerincrease(TTrain *Train, command_data const &Command);
	static void OnCommand_modernlightdimmerdecrease(TTrain *Train, command_data const &Command);
    static void OnCommand_redmarkertogglerearleft( TTrain *Train, command_data const &Command );
    static void OnCommand_redmarkerenablerearleft( TTrain *Train, command_data const &Command );
    static void OnCommand_redmarkerdisablerearleft( TTrain *Train, command_data const &Command );
    static void OnCommand_redmarkertogglerearright( TTrain *Train, command_data const &Command );
    static void OnCommand_redmarkerenablerearright( TTrain *Train, command_data const &Command );
    static void OnCommand_redmarkerdisablerearright( TTrain *Train, command_data const &Command );
    static void OnCommand_redmarkerstoggle( TTrain *Train, command_data const &Command );
    static void OnCommand_endsignalstoggle( TTrain *Train, command_data const &Command );
    static void OnCommand_headlightsdimtoggle( TTrain *Train, command_data const &Command );
    static void OnCommand_headlightsdimenable( TTrain *Train, command_data const &Command );
    static void OnCommand_headlightsdimdisable( TTrain *Train, command_data const &Command );
    static void OnCommand_interiorlighttoggle( TTrain *Train, command_data const &Command );
    static void OnCommand_interiorlightenable( TTrain *Train, command_data const &Command );
    static void OnCommand_interiorlightdisable( TTrain *Train, command_data const &Command );
    static void OnCommand_interiorlightdimtoggle( TTrain *Train, command_data const &Command );
    static void OnCommand_interiorlightdimenable( TTrain *Train, command_data const &Command );
    static void OnCommand_interiorlightdimdisable( TTrain *Train, command_data const &Command );
    static void OnCommand_compartmentlightstoggle( TTrain *Train, command_data const &Command );
    static void OnCommand_compartmentlightsenable( TTrain *Train, command_data const &Command );
    static void OnCommand_compartmentlightsdisable( TTrain *Train, command_data const &Command );
    static void OnCommand_instrumentlighttoggle( TTrain *Train, command_data const &Command );
    static void OnCommand_instrumentlightenable( TTrain *Train, command_data const &Command );
    static void OnCommand_instrumentlightdisable( TTrain *Train, command_data const &Command );
    static void OnCommand_dashboardlighttoggle( TTrain *Train, command_data const &Command );
    static void OnCommand_dashboardlightenable( TTrain *Train, command_data const &Command );
    static void OnCommand_dashboardlightdisable( TTrain *Train, command_data const &Command );
    static void OnCommand_timetablelighttoggle( TTrain *Train, command_data const &Command );
    static void OnCommand_timetablelightenable( TTrain *Train, command_data const &Command );
    static void OnCommand_timetablelightdisable( TTrain *Train, command_data const &Command );
    static void OnCommand_doorlocktoggle( TTrain *Train, command_data const &Command );
    static void OnCommand_doortoggleleft( TTrain *Train, command_data const &Command );
    static void OnCommand_doortoggleright( TTrain *Train, command_data const &Command );
    static void OnCommand_doorpermitleft( TTrain *Train, command_data const &Command );
    static void OnCommand_doorpermitright( TTrain *Train, command_data const &Command );
    static void OnCommand_doorpermitpresetactivatenext( TTrain *Train, command_data const &Command );
    static void OnCommand_doorpermitpresetactivateprevious( TTrain *Train, command_data const &Command );
    static void OnCommand_dooropenleft( TTrain *Train, command_data const &Command );
    static void OnCommand_dooropenright( TTrain *Train, command_data const &Command );
    static void OnCommand_doorcloseleft( TTrain *Train, command_data const &Command );
    static void OnCommand_doorcloseright( TTrain *Train, command_data const &Command );
    static void OnCommand_dooropenall( TTrain *Train, command_data const &Command );
    static void OnCommand_doorcloseall( TTrain *Train, command_data const &Command );
    static void OnCommand_doorsteptoggle( TTrain *Train, command_data const &Command );
    static void OnCommand_doormodetoggle( TTrain *Train, command_data const &Command );
	static void OnCommand_mirrorstoggle( TTrain *Train, command_data const &Command );
    static void OnCommand_nearestcarcouplingincrease( TTrain *Train, command_data const &Command );
    static void OnCommand_nearestcarcouplingdisconnect( TTrain *Train, command_data const &Command );
    static void OnCommand_nearestcarcoupleradapterattach( TTrain *Train, command_data const &Command );
    static void OnCommand_nearestcarcoupleradapterremove( TTrain *Train, command_data const &Command );
    static void OnCommand_occupiedcarcouplingdisconnect( TTrain *Train, command_data const &Command );
	static void OnCommand_occupiedcarcouplingdisconnectback( TTrain *Train, command_data const &Command );
    static void OnCommand_departureannounce( TTrain *Train, command_data const &Command );
    static void OnCommand_hornlowactivate( TTrain *Train, command_data const &Command );
    static void OnCommand_hornhighactivate( TTrain *Train, command_data const &Command );
    static void OnCommand_whistleactivate( TTrain *Train, command_data const &Command );
    static void OnCommand_radiotoggle( TTrain *Train, command_data const &Command );
    static void OnCommand_radioenable( TTrain *Train, command_data const &Command );
    static void OnCommand_radiodisable( TTrain *Train, command_data const &Command );
    static void OnCommand_radiochannelincrease( TTrain *Train, command_data const &Command );
    static void OnCommand_radiochanneldecrease( TTrain *Train, command_data const &Command );
    static void OnCommand_radiochannelset( TTrain *Train, command_data const &Command );
    static void OnCommand_radiostopsend( TTrain *Train, command_data const &Command );
    static void OnCommand_radiostopenable( TTrain *Train, command_data const &Command );
    static void OnCommand_radiostopdisable( TTrain *Train, command_data const &Command );
    static void OnCommand_radiostoptest( TTrain *Train, command_data const &Command );
    static void OnCommand_radiocall1send( TTrain *Train, command_data const &Command );
    static void OnCommand_radiocall3send( TTrain *Train, command_data const &Command );
	static void OnCommand_radiovolumeincrease(TTrain *Train, command_data const &Command);
	static void OnCommand_radiovolumedecrease(TTrain *Train, command_data const &Command);
	static void OnCommand_radiovolumeset(TTrain *Train, command_data const &Command);
	static void OnCommand_fmradiotoggle(TTrain *Train, command_data const &Command);
	static void OnCommand_fmradiovolumeincrease(TTrain *Train, command_data const &Command);
	static void OnCommand_fmradiovolumedecrease(TTrain *Train, command_data const &Command);
	static void OnCommand_fmradiovolumeset(TTrain *Train, command_data const &Command);
	static void OnCommand_fmradiotuneincrease(TTrain *Train, command_data const &Command);
	static void OnCommand_fmradiotunedecrease(TTrain *Train, command_data const &Command);
	static void OnCommand_fmradiotuneset(TTrain *Train, command_data const &Command);
	static void OnCommand_radiofusetoggle(TTrain *Train, command_data const &Command);
	static void OnCommand_radiofuseenable(TTrain *Train, command_data const &Command);
	static void OnCommand_radiofusedisable(TTrain *Train, command_data const &Command);
    static void OnCommand_cabchangeforward( TTrain *Train, command_data const &Command );
    static void OnCommand_cabchangebackward( TTrain *Train, command_data const &Command );
    static void OnCommand_generictoggle( TTrain *Train, command_data const &Command );
    static void OnCommand_genericset( TTrain *Train, command_data const &Command );
	static void OnCommand_vehiclemoveforwards( TTrain *Train, command_data const &Command );
	static void OnCommand_vehiclemovebackwards( TTrain *Train, command_data const &Command );
	static void OnCommand_vehicleboost( TTrain *Train, command_data const &Command );
	static void OnCommand_springbraketoggle(TTrain *Train, command_data const &Command);
	static void OnCommand_springbrakeenable(TTrain *Train, command_data const &Command);
	static void OnCommand_springbrakedisable(TTrain *Train, command_data const &Command);
	static void OnCommand_springbrakeshutofftoggle(TTrain *Train, command_data const &Command);
	static void OnCommand_springbrakeshutoffenable(TTrain *Train, command_data const &Command);
	static void OnCommand_springbrakeshutoffdisable(TTrain *Train, command_data const &Command);
	static void OnCommand_springbrakerelease(TTrain *Train, command_data const &Command);
    static void OnCommand_distancecounteractivate( TTrain *Train, command_data const &Command );
	static void OnCommand_speedcontrolincrease(TTrain *Train, command_data const &Command);
	static void OnCommand_speedcontroldecrease(TTrain *Train, command_data const &Command);
	static void OnCommand_speedcontrolpowerincrease(TTrain *Train, command_data const &Command);
	static void OnCommand_speedcontrolpowerdecrease(TTrain *Train, command_data const &Command);
	static void OnCommand_speedcontrolbutton(TTrain *Train, command_data const &Command);
	static void OnCommand_inverterenable(TTrain *Train, command_data const &Command);
	static void OnCommand_inverterdisable(TTrain *Train, command_data const &Command);
	static void OnCommand_invertertoggle(TTrain *Train, command_data const &Command);


// members
    TDynamicObject *DynamicObject { nullptr }; // przestawia zmiana pojazdu [F5]
    physics::Vehicle *controlled { nullptr }; // człon, w którym sterujemy silnikiem
    physics::Vehicle *occupied { nullptr }; // człon, w którym sterujemy hamulcem
    physics::Vehicle *secondUnit { nullptr }; // drugi człon (ET40, ET41, ET42, ukrotnienia)
    physics::Vehicle *thirdUnit { nullptr }; // trzeci człon (SN61)
    physics::Vehicle *pantographUnit { nullptr }; // nearest pantograph equipped unit
    // helper variable, to prevent immediate switch between closing and opening line breaker circuit
    linebreaker::state m_linebreakerstate { linebreaker::state::open };
    static const commandhandler_map m_commandhandlers;
    control_mapper m_controlmapper;

public: // reszta może by?publiczna

    // McZapkie: definicje wskaźników
    // Ra 2014-08: częsciowo przeniesione do tablicy w TCab
    TGauge ggClockSInd;
    TGauge ggClockMInd;
    TGauge ggClockHInd;
    TGauge ggLVoltage;
    TGauge ggMainGearStatus;

    TGauge ggEngineVoltage;
    TGauge ggI1B; // drugi człon w postaci jawnej
    TGauge ggI2B;
    TGauge ggI3B;
    TGauge ggItotalB;

    TGauge ggOilPressB; // other unit oil pressure indicator
    TGauge ggWater1TempB;

    // McZapkie: definicje regulatorow
    TGauge ggJointCtrl;
    TGauge ggMainCtrl;
    TGauge ggMainCtrlAct;
    TGauge ggScndCtrl;
    TGauge ggScndCtrlButton;
    TGauge ggScndCtrlOffButton;
    TGauge ggDirKey;
    TGauge ggDirForwardButton;
    TGauge ggDirNeutralButton;
    TGauge ggDirBackwardButton;
    TGauge ggBrakeCtrl;
    TGauge ggLocalBrake;
    TGauge ggAlarmChain;
    TGauge ggBrakeProfileCtrl; // nastawiacz GPR - przelacznik obrotowy
    TGauge ggBrakeProfileG; // nastawiacz GP - hebelek towarowy
    TGauge ggBrakeProfileR; // nastawiacz PR - hamowanie dwustopniowe
	TGauge ggBrakeOperationModeCtrl; //przełącznik trybu pracy PS/PN/EP/MED

    TGauge ggWiperSw; // przelacznik wycieraczek
    std::array<TGauge, physics::Wipers::controlCount> wiperSwitchGauges; // wiperN_sw: the switches of the wipers of their own
    std::array<TGauge, physics::Wipers::controlCount> wiperCutOffGauges; // wiperNcutoff_sw: the cut-off valves of the wipers
    std::array<TGauge, physics::Wipers::controlCount> wiperReducerGauges; // wiperNreducer: the knobs of the reducer valves of pneumatic wipers
    std::array<TGauge, physics::Wipers::controlCount> wiperDriveGauges; // wiperNdrive: the handles on the drives of the wipers

    TGauge ggMaxCurrentCtrl;
    TGauge ggEmergencyMotorsSwitch; // running on part of the motors (PoweredAxlesEmergency)
    TGauge ggEmergencyExcitationSwitch; // the emergency excitation of the generator (DEExcitation)
    // the switches of the radiators (CoolingModel=HeatBalance): automatic, water and oil shutters and fan by hand
    TGauge ggCoolingAutoSwitch;
    TGauge ggWaterShuttersSwitch;
    TGauge ggOilShuttersSwitch;
    TGauge ggRadiatorFanSwitch;
    TGauge ggAutoRelayButton; // przełącznik AutoRelay: rozruch automatyczny, załączenie bocznikowania spalinowozu

    TGauge ggMainOffButton;
    TGauge ggMainOnButton;
    TGauge ggMainButton; // EZT
    // the line breaker / engine start switches of the second and the third vehicle in multiple (mainb_*, mainc_*)
    struct remote_linebreaker {
        TGauge main_switch; // mainb_sw:
        TGauge on_button; // mainb_on_bt:
        TGauge off_button; // mainb_off_bt:
        bool held_without_switch{ false }; // closed by a command, in a cab without a switch for it
        engine_start::remote_switch state;
    };
    std::array<remote_linebreaker, 2> m_remotelinebreakers;
    TGauge ggSecurityResetButton;
    TGauge ggSHPResetButton;
    TGauge ggReleaserButton;
	TGauge ggSpringBrakeOnButton;
	TGauge ggSpringBrakeOffButton;
	TGauge ggUniveralBrakeButton1;
	TGauge ggUniveralBrakeButton2;
	TGauge ggUniveralBrakeButton3;
    TGauge ggEPFuseButton;
    TGauge ggSandButton; // guzik piasecznicy
	TGauge ggAutoSandButton; // przełącznik piasecznicy
    TGauge ggAntiSlipButton;
    TGauge ggFuseButton;
    TGauge ggConverterFuseButton; // hunter-261211: przycisk odblokowania nadmiarowego przetwornic i ogrzewania
    TGauge ggStLinOffButton;
    TGauge ggRadioChannelSelector;
    TGauge ggRadioChannelPrevious;
    TGauge ggRadioChannelNext;
    TGauge ggRadioTest;
    TGauge ggRadioStop;
    TGauge ggRadioCall1;
    TGauge ggRadioCall3;
	TGauge ggRadioVolumeSelector;
	TGauge ggRadioVolumePrevious;
	TGauge ggRadioVolumeNext;
	TGauge ggRadioOnButton;
	TGauge ggRadioOffButton;
	TGauge ggRadioFuseOnButton;
	TGauge ggRadioFuseOffButton;
    TGauge ggUpperLightButton;
    TGauge ggLeftLightButton;
    TGauge ggRightLightButton;
    TGauge ggLeftEndLightButton;
    TGauge ggRightEndLightButton;
    TGauge ggLightsButton; // przelacznik reflektorow (wszystkich)
    TGauge ggDimHeadlightsButton; // headlights dimming switch
	TGauge ggModernLightDimSw; // modern lights dimmer

    // hunter-230112: przelacznik swiatel tylnich
    TGauge ggRearUpperLightButton;
    TGauge ggRearLeftLightButton;
    TGauge ggRearRightLightButton;
    TGauge ggRearLeftEndLightButton;
    TGauge ggRearRightEndLightButton;

    TGauge ggIgnitionKey;
    bool ignitionKeyByItself{false}; // the key turned after the engine, not by the player (vehicle/ignitionkey.h)

    TGauge ggCompressorButton;
    TGauge ggCompressorLocalButton; // controls only compressor of its own unit (et42-specific)
	TGauge ggCompressorListButton; // controls compressors with various settings
    TGauge ggConverterButton;
    TGauge ggConverterLocalButton; // controls only converter of its own unit (et42-specific)
    TGauge ggConverterOffButton;

    // ABu 090305 - syrena i prad nastepnego czlonu
    TGauge ggHornButton;
    TGauge ggHornLowButton;
    TGauge ggHornHighButton;
    TGauge ggWhistleButton;
	TGauge ggHelperButton;
    TGauge ggNextCurrentButton;

 	// yB 191005 - tempomat
	TGauge ggSpeedControlIncreaseButton;
	TGauge ggSpeedControlDecreaseButton;
	TGauge ggSpeedControlPowerIncreaseButton;
	TGauge ggSpeedControlPowerDecreaseButton;
	std::array<TGauge, 10> ggSpeedCtrlButtons; // NOTE: temporary arrangement until we have dynamically built control table

   std::array<TGauge, 30> ggUniversals; // NOTE: temporary arrangement until we have dynamically built control table
   std::array<TGauge, 3> ggRelayResetButtons; // NOTE: temporary arrangement until we have dynamically built control table
   std::array<TGauge, 12> ggInverterEnableButtons; // NOTE: temporary arrangement until we have dynamically built control table
   std::array<TGauge, 12> ggInverterDisableButtons; // NOTE: temporary arrangement until we have dynamically built control table
   std::array<TGauge, 12> ggInverterToggleButtons; // NOTE: temporary arrangement until we have dynamically built control table

    TGauge ggInstrumentLightButton;
    TGauge ggDashboardLightButton;
    TGauge ggTimetableLightButton;
//    TGauge ggCabLightButton; // hunter-091012: przelacznik oswietlania kabiny
    TGauge ggCabLightDimButton; // hunter-091012: przelacznik przyciemnienia
    // oswietlenia kabiny
    TGauge ggCompartmentLightsButton;
    TGauge ggCompartmentLightsOnButton;
    TGauge ggCompartmentLightsOffButton;
    TGauge ggBatteryButton; // Stele 161228 hebelek baterii
    TGauge ggBatteryOnButton;
    TGauge ggBatteryOffButton;
	TGauge ggCabActivationButton; // Stele 161228 hebelek baterii

    // NBMX wrzesien 2003 - obsluga drzwi
    TGauge ggDoorLeftPermitButton;
    TGauge ggDoorRightPermitButton;
    TGauge ggDoorPermitPresetButton;
    TGauge ggDoorLeftButton;
    TGauge ggDoorRightButton;
    TGauge ggDoorLeftOnButton;
    TGauge ggDoorRightOnButton;
    TGauge ggDoorLeftOffButton;
    TGauge ggDoorRightOffButton;
    TGauge ggDoorAllOnButton;
    TGauge ggDoorAllOffButton;
    TGauge ggDepartureSignalButton;
    TGauge ggDoorStepButton;

    // Winger 160204 - obsluga pantografow - ZROBIC
    TGauge ggPantAllDownButton;
    TGauge ggPantSelectedButton;
    TGauge ggPantSelectedDownButton;
    TGauge ggPantValvesButton;
    TGauge ggPantCompressorButton;
    TGauge ggPantCompressorValve;
	TGauge ggPantValvesUpdate;
	TGauge ggPantValvesOff;
    // Winger 020304 - wlacznik ogrzewania
    TGauge ggTrainHeatingButton;
    TGauge ggSignallingButton;
    TGauge ggDoorSignallingButton;

    TGauge ggWaterPumpBreakerButton; // water pump breaker switch
    TGauge ggWaterPumpButton; // water pump switch
    TGauge ggWaterHeaterBreakerButton; // water heater breaker switch
    TGauge ggWaterHeaterButton; // water heater switch
    TGauge ggWaterCircuitsLinkButton;
    TGauge ggFuelPumpButton; // fuel pump switch
    TGauge ggOilPumpButton; // oil pump switch
    TGauge ggOilFuelPumpButton; // joint oil and fuel pump switch
    TGauge ggTractionModeSwitch; // traction selector of a dual-mode vehicle (catenary/genset)
    TGauge ggGensetButton; // genset start switch of a dual-mode vehicle
    TGauge ggGensetOnButton; // genset start push button of a dual-mode vehicle
    TGauge ggGensetOffButton; // genset stop push button of a dual-mode vehicle
    TGauge ggMotorBlowersFrontButton; // front traction motor fan switch
    TGauge ggMotorBlowersRearButton; // rear traction motor fan switch
    TGauge ggMotorBlowersAllOffButton; // motor fans shutdown switch

    TGauge ggDistanceCounterButton; // distance meter activation button

    TButton btLampkaPoslizg;
    TButton btLampkaStyczn;
    TButton btLampkaNadmPrzetw;
    TButton btLampkaPrzetw;
    TButton btLampkaPrzetwOff;
    TButton btLampkaPrzetwAOff; // the converter of this very unit off, where the trainset shares its 110 V (ET42 section fans)
    TButton btLampkaPrzekRozn;
    TButton btLampkaPrzekRoznPom; // TODO: implement
    TButton btLampkaNadmSil;
    TButton btLampkaWylSzybki;
    TButton btLampkaWylSzybkiOff;
    TButton btLampkaMainBreakerReady;
    TButton btLampkaMainBreakerBlinkingIfReady;
    TButton btLampkaNadmWent;
    TButton btLampkaNadmSpr; // TODO: implement
    // yB: drugie lampki dla EP05 i ET42
    TButton btLampkaOporyB;
    TButton btLampkaStycznB;
    TButton btLampkaWylSzybkiB;
    TButton btLampkaWylSzybkiBOff;
    TButton btLampkaNadmPrzetwB;
    TButton btLampkaPrzetwB;
    TButton btLampkaPrzetwBOff;
    TButton btLampkaHVoltageB;
    // KURS90 lampki jazdy bezoporowej dla EU04
    TButton btLampkaBezoporowaB;
    TButton btLampkaBezoporowa;
    TButton btLampkaUkrotnienie;
    TButton btLampkaHamPosp;
    TButton btLampkaRadio;
	TButton btLampkaRadioMessage;
    TButton btLampkaRadioStop;
    TButton btLampkaHamowanie1zes;
    TButton btLampkaHamowanie2zes;
    TButton btLampkaOpory;
    TButton btLampkaWysRozr;
    std::array<TButton, 10> btUniversals; // NOTE: temporary arrangement until we have dynamically built control table
    TButton btInstrumentLight;
    TButton btDashboardLight;
    TButton btTimetableLight;
    int InstrumentLightType{ 0 }; // ABu 030405 - swiecenie uzaleznione od: 0-nic, 1-obw.gl, 2-przetw., 3-rozrzad, 4-external lights
    bool InstrumentLightActive{ false };
    bool DashboardLightActive{ false };
    bool TimetableLightActive{ false };
    TButton btLampkaWentZaluzje; // ET22 // TODO: implement
    TButton btLampkaOgrzewanieSkladu;
    TButton btLampkaSHP;
    TButton btLampkaCzuwaka; // McZapkie-141102
	TButton btLampkaCzuwakaSHP;
	TButton btLampkaRezerwa;
    // youBy - jakies dodatkowe lampki
    TButton btLampkaNapNastHam;
    TButton btLampkaSprezarka;
    TButton btLampkaSprezarkaB;
    TButton btLampkaSprezarkaOff;
    TButton btLampkaSprezarkaBOff;
    TButton btLampkaFuelPumpOff;
    TButton btLampkaOilPump;
    // the genset and the traction selector of a dual-mode vehicle
    TButton btLampkaGenset; // running
    TButton btLampkaGensetStart; // the starter turns it
    TButton btLampkaGensetB; // running, of the second unit
    TButton btLampkaGensetFuel; // fuel reserve
    TButton btLampkaTractionGenset; // the selector on the genset
    TButton btLampkaTractionCatenary; // the selector on the catenary
    TButton btLampkaBocznik1;
    TButton btLampkaBocznik2;
    TButton btLampkaBocznik3;
    TButton btLampkaBocznik4;
    TButton btLampkaGear1;
    TButton btLampkaGear2;
    TButton btLampkaHydroLockup;
    TButton btLampkaRadiotelefon; // TODO: implement
    TButton btLampkaHamienie;
    TButton btLampkaBrakingOff;
    TButton btLampkaED; // Stele 161228 hamowanie elektrodynamiczne
    TButton btLampkaBrakeProfileG; // cargo train brake acting speed
    TButton btLampkaBrakeProfileP; // passenger train brake acting speed
    TButton btLampkaBrakeProfileR; // rapid brake acting speed
	TButton btLampkaSpringBrakeActive;
	TButton btLampkaSpringBrakeInactive;
    // overheat indicator lamps
    TButton btLampkaOilOverheat;
    TButton btLampkaLoadOff; // the load taken off the engine (DEExcitation), steady; blinking, the slip relays picked up
    TButton btLampkaWaterOverheat;
    TButton btLampkaWaterAuxOverheat;
    TButton btLampkaEngineOverheat;
    // KURS90
    TButton btLampkaBoczniki;
    TButton btLampkaMaxSila;
    TButton btLampkaPrzekrMaxSila;
    TButton btLampkaDoorLeft;
    TButton btLampkaDoorRight;
    TButton btLampkaDepartureSignal;
    TButton btLampkaBlokadaDrzwi;
    TButton btLampkaDoorLockOff;
    TButton btLampkaHamulecReczny;
    TButton btLampkaForward; // Ra: lampki w przód i w ty?dla komputerowych kabin
	TButton btLampkaNeutral; // Kierunek neutralny
    TButton btLampkaBackward;
    // light indicators
    TButton btLampkaUpperLight;
    TButton btLampkaLeftLight;
    TButton btLampkaRightLight;
    TButton btLampkaLeftEndLight;
    TButton btLampkaRightEndLight;
    TButton btLampkaRearUpperLight;
    TButton btLampkaRearLeftLight;
    TButton btLampkaRearRightLight;
    TButton btLampkaRearLeftEndLight;
    TButton btLampkaRearRightEndLight;
	  TButton btCabActived;
	  TButton btAKLVents;
	  TButton btCompressors;  // lampka pracy jakiejkolwiek sprezarki
	  TButton btEDenabled; // czy wlaczony jest hamulec ED (czy dostepny)
    // other
    TButton btLampkaMalfunction;
    TButton btLampkaMalfunctionB;
    TButton btLampkaMotorBlowers;
    TButton btLampkaCoolingFans;
    TButton btLampkaLouvresClosed; // ET22, the pneumatic louvres of the motor fans not open yet
    TButton btLampkaTempomat;
    TButton btLampkaDistanceCounter;

//    TButton btCabLight; // hunter-171012: lampa oswietlajaca kabine
    // Ra 2013-12: wirtualne "lampki" do odbijania na haslerze w PoKeys
    TButton btHaslerBrakes; // ciśnienie w cylindrach
    TButton btHaslerCurrent; // prąd na silnikach

    std::optional<sound_source> dsbNastawnikJazdy;
    std::optional<sound_source> dsbNastawnikBocz;
    std::optional<sound_source> dsbReverserKey;
    std::optional<sound_source> dsbBuzzer;
    std::optional<sound_source> dsbBuzzerShp;
    // the sounds of the ETCS on board, as its DMI plays them (.mmd: etcsinfo:, etcsoverspeed:, etcswarning:, etcsclick:)
    std::optional<sound_source> etcsInfoSound; // S_info: a new message, a request of the driver refused
    std::optional<sound_source> etcsOverspeedSound; // S1: the permitted speed exceeded
    std::optional<sound_source> etcsWarningSound; // S2: the warning, as long as it lasts
    std::optional<sound_source> etcsClickSound; // a key of the DMI pressed
    int etcsInformation{-1}; // the events of the information sound played for, of the ETCS
    bool etcsOverspeed{false};
    std::optional<sound_source> m_radiostop;
    std::optional<sound_source> dsbSlipAlarm;
    std::optional<sound_source> m_distancecounterclear;
    std::optional<sound_source> dsbHasler;
    std::optional<sound_source> dsbSwitch;
    std::optional<sound_source> dsbPneumaticSwitch;
    std::optional<sound_source> rsHiss;
    std::optional<sound_source> rsHissU;
    std::optional<sound_source> rsHissE;
    std::optional<sound_source> rsHissX;
    std::optional<sound_source> rsHissT;
    std::optional<sound_source> rsSBHiss;
    std::optional<sound_source> rsSBHissU;
    std::optional<sound_source> rsBrake;
    std::optional<sound_source> rsFadeSound;
    std::optional<sound_source> rsRunningNoise;
    std::optional<sound_source> rsResonanceNoise;
    std::optional<sound_source> rsWindSound;
    std::optional<sound_source> rsHuntingNoise;
    std::optional<sound_source> m_rainsound;
    sound_source m_radiosound { sound_placement::internal, 2 * EU07_SOUND_CABCONTROLSCUTOFFRANGE }; // cached template for radio messages
    std::vector<RadioMessage> m_radiomessages; // list of currently played radio messages
    // of the last message or signal of the radio-stop
    std::uint64_t radioSoundId{0};
    // the signal of the radio-stop as it is heard now, its id 0 when it isn't
    std::uint64_t radioStopId{0};
    double radioStopStarted{0.0};
    // until then the radio is heard on a phone and is silent here
    std::chrono::steady_clock::time_point radioElsewhereUntil{};
	std::vector<std::pair<std::reference_wrapper<std::optional<sound_source>>, glm::vec3>> CabSoundLocations; // list of offsets for manually located sounds;
    float m_lastlocalbrakepressure { -1.f }; // helper, cached level of pressure in local brake cylinder
    float m_localbrakepressurechange { 0.f }; // recent change of pressure in local brake cylinder
    // McZapkie: opis kabiny - obszar poruszania sie mechanika oraz zajetosc
    std::array<TCab, 3> Cabine; // przedzial maszynowy, kabina 1 (A), kabina 2 (B)
    int iCabn { 0 }; // 0: mid, 1: front, 2: rear
    bool is_cab_initialized { false };
    // McZapkie: do poruszania sie po kabinie
	glm::dvec3 pMechSittingPosition{0.0}; // ABu 180404
	glm::dvec3 MirrorPosition(bool lewe);
	glm::dvec3 pMechOffset{0.0}; // base position of the driver in the cab
    glm::vec2 pMechViewAngle { 0.0, 0.0 }; // camera pitch and yaw values, preserved while in external view

private:
    // drops the cab loaded so far: its model, its controls and its screens
    void clearCab();
    // the parts of InitializeCab(): the definition of the cab in the .mmd and what follows from it
    void loadDriverPlace(cParser &parser, std::string &token, int const cabindex);
    void loadCabKeyword(cParser &parser, std::string &token, int const cabindex);
    void loadCabModel(cParser &parser, std::string &token, int const cabindex);
    void loadPythonScreen(cParser &parser);
    void loadFmRadioSpeaker(cParser &parser);
    void setScreenUpdateTimes();
    void placeCabSounds(int const cabindex);
    void moveIndependentBrake(float steps, bool increase, bool pressed);
    knorr_brake::KeyDetent knorrBrakeKeyDetent;
    // loads the cab of the given number, or another cab the .mmd defines where it has no such cab
    bool initializeCabOrFallback(int CabNo, std::string const &FileName);
    int missingCabIndex{-1}; // the occupied cab the .mmd has no definition for, while another cab is loaded in its place
    std::array<int, physics::Wipers::controlCount> wiperReducerChanges{}; // the way each knob is turned: 1 open, -1 close, 0 let go
    double fBlinkTimer{0.0};
    float fHaslerTimer{0.0f};
    float fConverterTimer{0.0f}; // how long the converter of the controlled vehicle runs [s], for its overload relay
    float fMainRelayTimer; // hunter-141211: zalaczanie WSa z opoznieniem
	float fBatteryTimer = {-1.f}; // Hirek: zalaczanie baterii z opoznieniem (tylko gdy zdefiniowano takie zachowanie w fiz)
	bool allowBatteryToggle = true; // Hirek: zabezpieczenie przed przelaczaniem bateri on/off
	bool batteryButtonFired{false}; // the battery button held down has switched the battery already, until it is let go
    int ScreenUpdateRate { 0 }; // vehicle specific python screen update rate override

    // McZapkie-240302 - przyda sie do tachometru
    float fTachoVelocity{ 0.0f };
    float fTachoVelocityJump{ 0.0f }; // ze skakaniem
    float fTachoTimer{ 0.0f };
    float fTachoCount{ 0.0f };
    float fHVoltage{ 0.0f }; // napi?cie dla dynamicznych ga?ek
    std::array<float, 4> fHCurrent = { 0.0f, 0.0f, 0.0f, 0.0f }; // pr?dy: suma i amperomierze 1,2,3
    std::array<float, 4> fEngine = { 0.0f, 0.0f, 0.0f, 0.0f }; // obroty te? trzeba pobra?
    int iCarNo;
    int iPowerNo;
    int iUnitNo; // liczba pojazdow, czlonow napednych i jednostek spiętych ze sobą
    std::array<std::array<bool, 5>, 20> bDoors; // drzwi dla wszystkich czlonow; left+right, left, right, step_left, step_right
    std::array<int, 20> iUnits; // numer jednostki
    std::array<int, 20> iDoorNo; // liczba drzwi
    std::array<char, 20> cCode; // kod pojazdu
	std::array<bool, 20> bSlip; // poślizg kół pojazdu
    std::array<std::string, 20> asCarName; // nazwa czlonu
    std::array<bool, 8> bMains; // WSy
    std::array<float, 8> fCntVol; // napiecie NN
    std::array<ByEnd<bool>, 8> bPants; // podniesienie pantografow
    std::array<bool, 8> bFuse; // nadmiarowe
    std::array<bool, 8> bBatt; // baterie
    std::array<bool, 8> bConv; // przetwornice
    std::array<std::array<bool, 2>, 8> bComp; // sprezarki
	std::vector<std::tuple<bool, bool, int>> bCompressors;
    std::array<bool, 8> bHeat; // grzanie
    // McZapkie: do syczenia
    float fPPress{0.0f};
    float fNPress{0.0f};
    bool m_mastercontrollerinuse { false };
    float m_mastercontrollerreturndelay { 0.f };
	screenentry_sequence m_screens;
	std::vector<script_screen_entry> m_scriptscreens;
	uint16_t vid { 0 }; // train network recipient id
    float m_distancecounter { -1.f }; // distance traveled since meter was activated or -1 if inactive
    double m_brakehandlecp{ 0.0 };
    bool m_doors{ false }; // helper, true if any door is open
	bool m_doorspermitleft{ false }; // helper, true if door is open, blinking if door is pemitted
	bool m_doorspermitright{ false }; // helper, true if door is open, blinking if door is pemitted
    bool m_dirforward{ false }; // helper, true if direction set to forward
    bool m_dirneutral{ false }; // helper, true if direction set to neutral
    bool m_dirbackward{ false }; // helper, true if direction set to backward
    bool m_doorpermits{ false }; // helper, true if any door permit is active
    BySide<float> m_doorpermittimers = { -1.f, -1.f };
	float trainLengthMeasureTimer = { -1.f };
    // ld substitute
    bool m_couplingdisconnect { false };
	bool m_couplingdisconnectback { false };
    float m_radiovolume { 0.f }; // the constructor takes it from the settings (DefaultRadioVolume)
    // broadcast radio receiver
    bool m_fmradiopresent { false }; // the cab is equipped with the receiver
    audio::fmradio_type m_fmradiotype { audio::fmradio_type::cheap };
    bool m_fmradiopower { false };
    bool m_fmradiotuned { false }; // helper, the tuning knob was set to its initial position
    float m_fmradiovolume { 0.5f }; // position of the volume knob, in range 0-1
    float m_fmradiodial { 50.f }; // position of the tuning knob, in range 0-100 covering the whole band. NOTE: gauges ignore changes of bound value smaller than 0.01, hence the wide range
    int m_fmradiovolumechange { 0 }; // direction in which the volume knob is being turned
    int m_fmradiotunechange { 0 }; // direction in which the tuning knob is being turned
    float m_fmradiotunetime { 0.f }; // how long the tuning knob is being turned, it gets faster with time
    sound_source m_fmradiosound { sound_placement::internal, 2 * EU07_SOUND_CABCONTROLSCUTOFFRANGE }; // provides location and soundproofing of the receiver

  public:
    std::array<std::array<float, 7>, 20> fPress; // cisnienia dla wszystkich czlonow
	std::array<std::array<bool, 2>, 20> bBrakes; // zalaczenie i dzialanie hamulcow
    static std::vector<std::string> const fPress_labels;
    std::array<std::array<float, 10>, 9> fEIMParams; // parametry dla silnikow asynchronicznych
	std::array<std::array<float, 10>, 9> fDieselParams; // parametry dla silnikow asynchronicznych
    // plays provided sound from position of the radio
	bool radio_message_played;
    void radio_message( sound_source const *Message, int const Channel );
    int RadioChannel() const;
    void SetRadioChannel( int const Channel );
    inline TDynamicObject *Dynamic() { return DynamicObject; };
    inline TDynamicObject const *Dynamic() const { return DynamicObject; };
    inline physics::Vehicle *Controlled() { return controlled; };
    inline physics::Vehicle const *Controlled() const { return controlled; };
    inline physics::Vehicle *Occupied() { return occupied; };
    inline physics::Vehicle const *Occupied() const { return occupied; };
    void DynamicSet(TDynamicObject *d);
    void MoveToVehicle( TDynamicObject *target );
    // checks whether specified point is within boundaries of the active cab
	bool point_inside(glm::dvec3 const Point) const;
	glm::dvec3 clamp_inside(glm::dvec3 const &Point) const;
    const screenentry_sequence & get_screens();
	// the screens of the occupied cab which draw something, in the order of the .mmd: the python ones first
	std::vector<SharedScreen> SharedScreens() const;
	// what is heard from the radio of the cab now, whether here or on a phone. without the sounds made of chunks, which only play here
	std::vector<RadioSound> RadioSounds() const;
	// the radio is heard on a phone: silent here for a second from now. to be called all the time, so that it comes back by itself
	void PlayRadioElsewhere();

	uint16_t id();
	bool pending_delete = false;
};

class train_table : public basic_table<TTrain> {
public:
    void update( double dt );
    void updateAsync( double dt );
    TTrain *find_id( std::uint16_t const Id ) const;
};

//---------------------------------------------------------------------------
