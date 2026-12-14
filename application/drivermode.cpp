/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/drivermode.h"
#include "application/driveruilayer.h"

#include "utilities/Globals.h"
#include "application/application.h"
#include "utilities/translation.h"
#include "simulation/simulation.h"
#include "simulation/scenerychunks.h"
#include "simulation/simulationtime.h"
#include "simulation/simulationenvironment.h"
#include "simulation/simulationtest.h"
#include "simulation/simulationsnapshotworld.h"
#include "simulation/blackboxrecorder.h"
#include "scene/scene.h"
#include "rendering/lightarray.h"
#include "rendering/particles.h"
#include "environment/snowcover.h"
#include "physics/weatherphysics.h"
#include "world/catenary_arcing.h"
#include "world/catenary_scene.h"
#include <format>
#include <typeinfo>
#include "model/AnimModel.h"
#include "vehicle/Train.h"
#include "vehicle/Driver.h"
#include "vehicle/DynObj.h"
#include "model/Model3d.h"
#include "world/Event.h"
#include "world/deer.h"
#include "input/messaging.h"
#include "utilities/Timer.h"
#include "rendering/renderer.h"
#include "utilities/Logs.h"
#include "physics/vehicle.h"
#include "simulation/fixedstep.h"
#include "simulation/renderposes.h"

#include <algorithm>
#include <format>

/*
namespace input {

user_command command; // currently issued control command, if any

}
*/
void driver_mode::drivermode_input::poll()
{
	if (telemetry)
		telemetry->update();
	keyboard.poll();
	if (true == Global.InputMouse)
	{
		mouse.poll();
	}
	if (true == Global.InputGamepad)
	{
		gamepad.poll();
	}
#ifdef WITH_UART
	if (uart != nullptr)
	{
		uart->poll();
	}
#endif
#ifdef WITH_ZMQ
	if (zmq != nullptr)
	{
		zmq->poll();
	}
#endif
	/*
	    // TBD, TODO: wrap current command in object, include other input sources?
	    input::command = (
	        mouse.command() != user_command::none ?
	            mouse.command() :
	            keyboard.command() );
	*/
}

bool driver_mode::drivermode_input::init()
{

	// initialize input devices
	auto result = keyboard.init() && mouse.init();
	if (true == Global.InputGamepad)
	{
		gamepad.init();
	}
#ifdef WITH_UART
	if (true == Global.uart_conf.enable)
	{
		uart = std::make_unique<uart_input>();
		uart->init();
	}
#endif
#ifdef WITH_ZMQ
	if (!Global.zmq_address.empty())
	{
		zmq = std::make_unique<zmq_input>();
	}
#endif
	if (Global.motiontelemetry_conf.enable)
		telemetry = std::make_unique<motiontelemetry>();

#ifdef _WIN32
	Console::On(); // włączenie konsoli
#endif

	return result;
}

std::string driver_mode::drivermode_input::binding_hints(std::pair<user_command, user_command> const &Commands) const
{

	auto const inputhintleft{keyboard.binding_hint(Commands.first)};
	auto const inputhintright{keyboard.binding_hint(Commands.second)};
	std::string inputhints = inputhintleft + (inputhintright.empty() ? "" : inputhintleft.empty() ? inputhintright : "] [" + inputhintright);

	return inputhints;
}

std::unordered_map<user_command, std::pair<user_command, user_command>> commandfallbacks = {
    {user_command::mastercontrollerset, {user_command::mastercontrollerincrease, user_command::mastercontrollerdecrease}},
    {user_command::secondcontrollerset, {user_command::secondcontrollerincrease, user_command::secondcontrollerdecrease}},
    {user_command::trainbrakeset, {user_command::trainbrakeincrease, user_command::trainbrakedecrease}},
    {user_command::independentbrakeset, {user_command::independentbrakeincrease, user_command::independentbrakedecrease}},
    {user_command::linebreakeropen, {user_command::linebreakertoggle, user_command::none}},
    {user_command::linebreakerclose, {user_command::linebreakertoggle, user_command::none}},
    {user_command::pantographlowerfront, {user_command::pantographtogglefront, user_command::none}},
    {user_command::pantographlowerrear, {user_command::pantographtogglerear, user_command::none}},
    {user_command::compartmentlightsenable, {user_command::compartmentlightstoggle, user_command::none}},
    {user_command::compartmentlightsdisable, {user_command::compartmentlightstoggle, user_command::none}},
    {user_command::batteryenable, {user_command::batterytoggle, user_command::none}},
    {user_command::batterydisable, {user_command::batterytoggle, user_command::none}},
};

std::pair<user_command, user_command> driver_mode::drivermode_input::command_fallback(user_command const Command) const
{

	if (Command == user_command::none)
	{
		return {user_command::none, user_command::none};
	}

	auto const lookup{commandfallbacks.find(Command)};

	if (lookup == commandfallbacks.end())
	{
		return {user_command::none, user_command::none};
	}

	return lookup->second;
}

driver_mode::driver_mode()
{

	m_userinterface = std::make_shared<driver_ui>();
}

// initializes internal data structures of the mode. returns: true on success, false otherwise
bool driver_mode::init()
{

	return m_input.init();
}

// mode-specific update of simulation data. returns: false on error, true otherwise
namespace {

// lód na drutach dla iskrzenia pantografów (catenary_arcing::wire_ice): ile go zrywa styk; -1 bez pogody w fizyce (physics.weather)
double arcing_wire_ice()
{
	auto const &settings{Global.physics_weather};
	if (false == settings.enabled)
		return -1.0;
	auto const &snow{simulation::Environment.weather().snow()};
	using enum snow_cover::ice_kind;
	return weather_physics::contact_ice(settings, snow.wire_ice(glaze), snow.wire_ice(rime_hard), snow.wire_ice(rime_soft), snow.wire_ice(wet_snow));
}

// the state name of a disconnector of the catenary (0 closed, 1 open, 2 earthed), translated
std::string disconnector_state_text(int const State)
{
	if (State == 2)
		return STR("earthed");
	return State == 1 ? STR("open") : STR("closed");
}

// a disconnector of the catenary under the cursor in the free camera (the user 2026-11-29): name, card, its state and the state a click
// switches it to; empty for any other node
std::string disconnector_tooltip(scene::basic_node const *Node)
{
	if (Node == nullptr || typeid(*Node) != typeid(TAnimModel))
		return {};
	std::string name;
	std::string card;
	int state{0};
	int next{0};
	if (false == catenary_disconnector_info(static_cast<TAnimModel const *>(Node), name, card, state, next))
		return {};
	auto const now{disconnector_state_text(state)};
	auto const then{disconnector_state_text(next)};
	return std::vformat(STR("Disconnector {} ({}): {} - LMB: {}"), std::make_format_args(name, card, now, then));
}

// the camera as the black box tells it: where it is and where it looks, as the heading of a vehicle
blackbox::camera_state blackbox_camera(TCamera const &Camera, std::uint8_t const Mode, int const View) {
	blackbox::camera_state state;
	state.mode = Mode;
	state.view = static_cast<std::uint8_t>(View);
	state.position = Camera.Pos;
	state.pitch = Camera.Angle.x;
	if (Camera.m_owner != nullptr && false == DebugCameraFlag) {
		// it looks at a point, then turns by its yaw from there
		auto const where{Camera.LookAt - Camera.Pos};
		state.heading = static_cast<float>(std::atan2(where.x, where.z)) + Camera.Angle.y;
	}
	else {
		// the yaw alone: 0 looks towards -z
		state.heading = static_cast<float>(std::atan2(-std::sin(Camera.Angle.y), -std::cos(Camera.Angle.y)));
	}
	state.heading = std::remainder(state.heading, 2.0f * glm::pi<float>());
	return state;
}

} // namespace

bool driver_mode::update()
{

	// with physics.fixedstep the time of the simulation goes by its frames, not by the frames drawn
	Timer::set_simulation_frames(fixed_step_on());
	Timer::UpdateTimers(Global.iPause != 0);
	Timer::subsystem.sim_total.start();

	double const deltatime = Timer::GetDeltaTime(); // 0.0 gdy pauza

	Timer::subsystem.sim_scripting.start();
	simulation::State.update_clocks();
	simulation::State.update_scripting_interface();
	Timer::subsystem.sim_scripting.stop();
	Timer::subsystem.sim_environment.start();
	simulation::Environment.update();
	Timer::subsystem.sim_environment.stop();

	if (fixed_step_on())
	{
		// the simulation in frames of its own, of fixed length, whatever the frames drawn. before it's ready it goes through once in
		// each drawn frame without time passing, so that where it starts doesn't depend on how long the first drawn frames were
		if (simulation::is_ready)
		{
			update_simulation_fixed(deltatime);
		}
		else
		{
			m_fixedstepaccumulator = 0.0;
			update_simulation(0.0);
		}
	}
	else if (deltatime != 0.0 || false == simulation::is_ready)
	{
		// nothing of a drawn frame is left over without fixed step, also after a snapshot taken with it was loaded
		simulation::snapshot::frame_leftover_now(0.0);
		update_simulation(deltatime);
	}

	// render time routines follow:

	auto const deltarealtime = Timer::GetDeltaRenderTime(); // nie uwzględnia pauzowania ani mnożenia czasu
	Timer::subsystem.sim_commands.start();
	simulation::State.process_commands();
	Timer::subsystem.sim_commands.stop();

	// fixed step render time routines

	fTime50Hz += deltarealtime; // w pauzie też trzeba zliczać czas, bo przy dużym FPS będzie problem z odczytem ramek
	bool runonce{false};
	Timer::subsystem.sim_ui.start();
	while (fTime50Hz >= 1.0 / 50.0)
	{
#ifdef _WIN32
		Console::Update(); // to i tak trzeba wywoływać
#endif
		ui::Transcripts.Update(); // obiekt obsługujący stenogramy dźwięków na ekranie
		m_userinterface->update();
		// decelerate camera
		Camera.Velocity *= 0.65;
		if (std::abs(Camera.Velocity.x) < 0.01)
		{
			Camera.Velocity.x = 0.0;
		}
		if (std::abs(Camera.Velocity.y) < 0.01)
		{
			Camera.Velocity.y = 0.0;
		}
		if (std::abs(Camera.Velocity.z) < 0.01)
		{
			Camera.Velocity.z = 0.0;
		}
		// decelerate debug camera too
		DebugCamera.Velocity *= 0.65;
		if (std::abs(DebugCamera.Velocity.x) < 0.01)
		{
			DebugCamera.Velocity.x = 0.0;
		}
		if (std::abs(DebugCamera.Velocity.y) < 0.01)
		{
			DebugCamera.Velocity.y = 0.0;
		}
		if (std::abs(DebugCamera.Velocity.z) < 0.01)
		{
			DebugCamera.Velocity.z = 0.0;
		}

		if (false == runonce)
		{
			// tooltip update
			set_tooltip("");
			auto const *train{simulation::Train};
			if (train != nullptr && false == FreeFlyModeFlag)
			{
				if (false == DebugModeFlag)
				{
					// in regular mode show control functions, for defined controls
					auto const controlname{train->GetLabel(GfxRenderer->Pick_Control())};
					if (false == controlname.empty())
					{
						auto const mousecommands{m_input.mouse.bindings(controlname)};
						auto inputhints{m_input.binding_hints(mousecommands)};
						// if the commands bound with the control don't have any assigned keys try potential fallbacks
						if (inputhints.empty())
						{
							inputhints = m_input.binding_hints(m_input.command_fallback(mousecommands.first));
						}
						if (inputhints.empty())
						{
							inputhints = m_input.binding_hints(m_input.command_fallback(mousecommands.second));
						}
						// ready or not, here we go
						if (inputhints.empty())
						{
							set_tooltip(Translations.label_cab_control(controlname));
						}
						else
						{
							set_tooltip(Translations.label_cab_control(controlname) + " [" + inputhints + "]");
						}
					}
				}
				else
				{
					// in debug mode show names of submodels, to help with cab setup and/or debugging
					auto const cabcontrol = GfxRenderer->Pick_Control();
					set_tooltip(cabcontrol ? cabcontrol->pName : "");
				}
			}
			if (Global.ControlPicking && FreeFlyModeFlag)
			{
				// a disconnector of the catenary under the cursor (the user 2026-11-29): its state and what a click does, also outside the debug
				// mode; otherwise, in the debug mode, the name of the node
				const auto sceneryNode = GfxRenderer->Pick_Node();
				const auto tip{disconnector_tooltip(sceneryNode)};
				if (false == tip.empty())
					set_tooltip(tip);
				else if (DebugModeFlag)
					set_tooltip(sceneryNode ? sceneryNode->tooltip() : "");
			}

			runonce = true;
		}

		fTime50Hz -= 1.0 / 50.0;
	}
	Timer::subsystem.sim_ui.stop();

	// variable step render time routines

	// the frame is drawn as of now, the frames of the simulation it ran taken into account: the camera shakes and the vehicles are
	// drawn by it
	m_drawnleftover = simulation::fixed_step::drawn_leftover(m_fixedstepaccumulator, Timer::GetSinceUpdate(), Global.iPause != 0 ? 0.0 : Global.fTimeSpeed);

	Timer::subsystem.sim_camera.start();
	update_camera(deltarealtime);
	Timer::subsystem.sim_camera.stop();

	Timer::subsystem.sim_precipitation.start();
	simulation::Environment.update_precipitation(); // has to be launched after camera step to work properly
	Timer::subsystem.sim_precipitation.stop();

	Timer::subsystem.sim_total.stop();
	// the parts of the vehicle update made in the frame, none when paused
	Timer::subsystem.commit_frame();
	Timer::subsystem.switching.update();

	Timer::subsystem.loop_audio.start();
	// the test mode has no sound: the sounds of the scenery and of the vehicles aren't gone through. they draw from the local
	// engine of Random() only (LocalRandom()), and clear the sound flags of the vehicles, which nothing else reads. nor do the rails sing
	if (false == Global.test.enabled)
	{
		simulation::Region->update_sounds();
		if (Global.RailSinging)
		{
			m_railsinging.update(deltarealtime);
		}
	}
	// with world.chunks: the instances of the tiles of the surroundings around the camera. the test mode draws nothing, so its tiles
	// stay unmade
	if (false == Global.test.enabled)
		simulation::update_chunks();
	audio::renderer.update(Global.iPause ? 0.0 : deltarealtime);
	Timer::subsystem.loop_audio.stop();

	// with physics.fixedstep the smoke comes from where the vehicles are drawn, around Render()
	if (false == fixed_step_on())
		update_particles();
	// iskrzenie pantografów: łuki gasną, iskry lecą (czas symulacji, 0 przy pauzie); lód na drutach z pogody w fizyce, gdy jest włączona
	catenary_arcing::wire_ice(arcing_wire_ice());
	catenary_arcing::update(Timer::GetDeltaTime());

	Timer::subsystem.loop_renderer_update.start();
	GfxRenderer->Update(deltarealtime);
	Timer::subsystem.loop_renderer_update.stop();

	simulation::is_ready = simulation::is_ready || (simulation::Train != nullptr && simulation::Train->is_cab_initialized) || Global.local_start_vehicle == "ghostview";

	if (m_editorpending)
	{
		// edit session starts in the editor. the switch is made after the initial update on purpose, so the
		// simulation state is set up the same way as when the editor is entered by hand right after the load
		m_editorpending = false;
		push_editor();
	}

	return true;
}

// maintenance method, called when the mode is activated
void driver_mode::enter()
{

	TDynamicObject *nPlayerTrain{(Global.local_start_vehicle != "ghostview" ? simulation::Vehicles.find(Global.local_start_vehicle) : nullptr)};

	Camera.Init(Global.FreeCameraInit[0], Global.FreeCameraInitAngle[0], nullptr);
	Global.pCamera = Camera;
	Global.pDebugCamera = DebugCamera;

	// the test mode has no sound, so the sound of the singing isn't made either
	if (Global.RailSinging && Global.bSoundEnabled && false == Global.test.enabled)
	{
		// the sound of the singing rails takes a while to make: on a thread of its own, from now on
		m_railsinging.begin();
	}

	FreeFlyModeFlag = true;
	DebugCamera = Camera;

	if (nPlayerTrain)
	{
		WriteLog("Trying to enter player train, \"" + Global.local_start_vehicle + "\"");

		m_relay.post(user_command::entervehicle, 0.0, 0.0, GLFW_PRESS, 0, nPlayerTrain->GetPosition(), &Global.local_start_vehicle);
		change_train = nPlayerTrain->name();
	}
	else if (Global.local_start_vehicle != "ghostview")
	{
		Global.local_start_vehicle = "ghostview";
		Error("Bad scenario: failed to locate player train, \"" + Global.local_start_vehicle + "\"");
	}

	// if (!Global.bMultiplayer) //na razie włączone
	{ // eventy aktywowane z klawiatury tylko dla jednego użytkownika
		KeyEvents[0] = simulation::Events.FindEvent("keyctrl00");
		KeyEvents[1] = simulation::Events.FindEvent("keyctrl01");
		KeyEvents[2] = simulation::Events.FindEvent("keyctrl02");
		KeyEvents[3] = simulation::Events.FindEvent("keyctrl03");
		KeyEvents[4] = simulation::Events.FindEvent("keyctrl04");
		KeyEvents[5] = simulation::Events.FindEvent("keyctrl05");
		KeyEvents[6] = simulation::Events.FindEvent("keyctrl06");
		KeyEvents[7] = simulation::Events.FindEvent("keyctrl07");
		KeyEvents[8] = simulation::Events.FindEvent("keyctrl08");
		KeyEvents[9] = simulation::Events.FindEvent("keyctrl09");
	}

	Timer::ResetTimers();

	// the scenery is loaded and nothing runs yet: the state saved in a snapshot goes over it (--load-snapshot)
	simulation::snapshot::start();

	if (Global.test.enabled)
	{
		// the test runs as fast as it can compute, in steps of fixed length, so that runs on different machines agree
		Timer::set_fixed_step(simulation::test_frame_step(Global.test.step));
		simulation::test().start();
	}

	set_picking(!Global.captureonstart);

	m_editorpending = Global.editor_session;
}

// maintenance method, called when the mode is deactivated
void driver_mode::exit()
{
	// the scenery may change in the other mode (the editor), so the singing lets go of the tracks it follows
	m_railsinging.stop();
	// the other modes keep the time of the simulation by the frames drawn
	Timer::set_simulation_frames(false);
}

void driver_mode::push_editor()
{
	m_railsinging.stop();
	Application.push_mode(eu07_application::mode::editor);
}

void driver_mode::on_key(int const Key, int const Scancode, int const Action, int const Mods)
{

#ifndef __unix__
	Global.shiftState = Mods & GLFW_MOD_SHIFT ? true : false;
	Global.ctrlState = Mods & GLFW_MOD_CONTROL ? true : false;
	Global.altState = Mods & GLFW_MOD_ALT ? true : false;
#endif

	bool anyModifier = Mods & (GLFW_MOD_SHIFT | GLFW_MOD_CONTROL | GLFW_MOD_ALT);

	// give the ui first shot at the input processing...
	if (!anyModifier && true == m_userinterface->on_key(Key, Action))
	{
		return;
	}
	if (Key == GLFW_KEY_F12 && Global.shiftState && Action == GLFW_PRESS)
	{
		m_userinterface->showDebugUI();
		return;
	}
	// ...if the input is left untouched, pass it on
	if (true == m_input.keyboard.key(Key, Action))
	{
		return;
	}

	if (true == Global.InputMouse && (Key == GLFW_KEY_LEFT_ALT || Key == GLFW_KEY_RIGHT_ALT))
	{
		// if the alt key was pressed toggle control picking mode and set matching cursor behaviour
		if (Action == GLFW_PRESS)
		{
			// toggle picking mode
			set_picking(Global.shiftState ? true : Global.ctrlState ? false : !Global.ControlPicking);
		}
	}

	if (Action != GLFW_RELEASE)
	{
		OnKeyDown(Key);
	}
}

void driver_mode::on_cursor_pos(double const Horizontal, double const Vertical)
{

	// give the ui first shot at the input processing...
	if (true == m_userinterface->on_cursor_pos(Horizontal, Vertical))
	{
		return;
	}

	if (false == Global.ControlPicking)
	{
		// in regular view mode keep cursor on screen
		Application.set_cursor_pos(0, 0);
	}
	// give the potential event recipient a shot at it, in the virtual z order
	m_input.mouse.move(Horizontal, Vertical);
}

void driver_mode::on_mouse_button(int const Button, int const Action, int const Mods)
{

	// give the ui first shot at the input processing...
	if (true == m_userinterface->on_mouse_button(Button, Action))
	{
		return;
	}

	// give the potential event recipient a shot at it, in the virtual z order
	m_input.mouse.button(Button, Action);
}

void driver_mode::on_scroll(double const Xoffset, double const Yoffset)
{

	m_input.mouse.scroll(Xoffset, Yoffset);
}

void driver_mode::on_event_poll()
{

	m_input.poll();
}

bool driver_mode::is_command_processor() const
{

	return true;
}

// the simulation of a frame of Deltatime seconds: the physics in steps of 10 ms, the cabs, the events, the lights and the rest of
// what runs in simulation time
void driver_mode::update_simulation(double const deltatime)
{
	// jak pauza, to nie ma po co tego przeliczać
	simulation::Time.update(deltatime);
	// with world.regions: the regions of the logic the vehicles came near load ahead of the step which may take them there
	simulation::State.update_regions(deltatime);

	// fixed step, simulation time based updates
	//  m_primaryupdateaccumulator += dt; // unused for the time being
	m_secondaryupdateaccumulator += deltatime;
	/*
	    // NOTE: until we have no physics state interpolation during render, we need to rely on the old code,
	    // as doing fixed step calculations but flexible step render results in ugly mini jitter
	    // core routines (physics)
	    int updatecount = 0;
	    while( ( m_primaryupdateaccumulator >= m_primaryupdaterate )
	         &&( updatecount < 20 ) ) {
	        // no more than 20 updates per single pass, to keep physics from hogging up all run time
	        Ground.Update( m_primaryupdaterate, 1 );
	        ++updatecount;
	        m_primaryupdateaccumulator -= m_primaryupdaterate;
	    }
	*/
	int updatecount = 1;
	if (deltatime > m_primaryupdaterate) // normalnie 0.01s
	{
		/*
		        // NOTE: experimentally disabled physics update cap
		        auto const iterations = std::ceil(dt / m_primaryupdaterate);
		        updatecount = std::min( 20, static_cast<int>( iterations ) );
		*/
		updatecount = std::ceil(deltatime / m_primaryupdaterate);
		/*
		        // NOTE: changing dt wrecks things further down the code. re-acquire proper value later or cleanup here
		        dt = dt / iterations; // Ra: fizykę lepiej by było przeliczać ze stałym krokiem
		*/
	}
	auto const stepdeltatime{deltatime / updatecount};
	// NOTE: updates are limited to 20, but dt is distributed over potentially many more iterations
	// this means at count > 20 simulation and render are going to desync. is that right?
	// NOTE: experimentally changing this to prevent the desync.
	// TODO: test what happens if we hit more than 20 * 0.01 sec slices, i.e. less than 5 fps
	Timer::subsystem.sim_dynamics.start();
	if (true == Global.FullPhysics)
	{
		// mixed calculation mode, steps calculated in ~0.05s chunks
		while (updatecount >= 5)
		{
			simulation::State.update(stepdeltatime, 5);
			updatecount -= 5;
		}
		if (updatecount)
		{
			simulation::State.update(stepdeltatime, updatecount);
		}
	}
	else
	{
		// simplified calculation mode; faster but can lead to errors
		simulation::State.update(stepdeltatime, updatecount);
	}
	Timer::subsystem.sim_dynamics.stop();

	// secondary fixed step simulation time routines
	Timer::subsystem.sim_secondary.start();
	while (m_secondaryupdateaccumulator >= m_secondaryupdaterate)
	{

		// awaria PoKeys mogła włączyć pauzę - przekazać informację
		if (Global.iMultiplayer) // dajemy znać do serwera o wykonaniu
			if (iPause != Global.iPause)
			{ // przesłanie informacji o pauzie do programu nadzorującego
				multiplayer::WyslijParam(5, 3); // ramka 5 z czasem i stanem zapauzowania
				iPause = Global.iPause;
			}

		// TODO: generic shake update pass for vehicles within view range
		if (Camera.m_owner != nullptr)
		{
			Camera.m_owner->update_shake(m_secondaryupdaterate);
		}

		m_secondaryupdateaccumulator -= m_secondaryupdaterate; // these should be inexpensive enough we have no cap
	}
	Timer::subsystem.sim_secondary.stop();

	// variable step simulation time routines

	if (false == Global.editor_enter_vehicle.empty())
	{
		auto const name{std::move(Global.editor_enter_vehicle)};
		Global.editor_enter_vehicle.clear();
		if (auto *dynamic{simulation::Vehicles.find(name)})
		{
			if (false == FreeFlyModeFlag)
				InOutKey();
			m_relay.post(user_command::entervehicle, 0.0, simulation::Train ? simulation::Train->id() : 0, GLFW_PRESS, 0, dynamic->GetPosition(), &dynamic->name());
			change_train = dynamic->name();
		}
	}

	if (!change_train.empty())
	{
		TTrain *train = simulation::Trains.find(change_train);
		if (train)
		{
			Global.local_start_vehicle = change_train;
			simulation::Train = train;
			InOutKey();
			m_relay.post(user_command::aidriverdisable, 0.0, 0.0, GLFW_PRESS, 0);
			change_train.clear();
		}
	}

	if (simulation::Train == nullptr && false == FreeFlyModeFlag)
	{
		// intercept cases when the driven train got removed after entering portal
		InOutKey();
	}

	if (!FreeFlyModeFlag && simulation::Train->Dynamic() != Camera.m_owner)
	{
		// fixup camera after vehicle switch
		CabView();
	}

	if (simulation::Train != nullptr)
		TSubModel::iInstance = reinterpret_cast<std::uintptr_t>(simulation::Train->Dynamic());
	else
		TSubModel::iInstance = 0;

	Timer::subsystem.sim_trains.start();
	if (Global.trainThreads > 0)
		simulation::Trains.updateAsync(deltatime);
	else
		simulation::Trains.update(deltatime);
	Timer::subsystem.sim_trains.stop();
	Timer::subsystem.sim_events.start();
	simulation::Events.update();
	simulation::Region->update_events();
	Timer::subsystem.sim_events.stop();
	Timer::subsystem.sim_lights.start();
	simulation::Lights.update();
	Timer::subsystem.sim_lights.stop();
	simulation::Deer.update(deltatime);
	{
		// where the user looks from, for the black box
		auto const &camera{DebugCameraFlag ? DebugCamera : Camera};
		auto const mode{DebugCameraFlag      ? blackbox::camera_modes::debug :
		                false == FreeFlyModeFlag ? blackbox::camera_modes::cab :
		                m_externalview       ? blackbox::camera_modes::external :
		                                       blackbox::camera_modes::free};
		simulation::Blackbox.camera(blackbox_camera(camera, mode, mode == blackbox::camera_modes::external ? m_externalviewmode : 0),
		    DebugCameraFlag ? nullptr : camera.m_owner);
	}
	simulation::Blackbox.update(deltatime);

	if (Global.test.enabled && simulation::is_ready)
	{
		simulation::test().update(deltatime);
	}
	// the frame is complete: the snapshots asked for at this time are taken (--snapshot-at)
	simulation::snapshot::update();
}

// with physics.fixedstep: the frames of the simulation, each simulation::fixed_step::frame long, the time of the drawn frame gives,
// with what the frames before left. the clocks go by these frames while they run. the poses of the vehicles before the last of them
// are kept, for the vehicles to be drawn between them and the poses after it
void driver_mode::update_simulation_fixed(double const Deltatime)
{
	// a run loaded from a snapshot goes on with the time the run it was taken in hadn't yet run in frames of the simulation
	if (auto const loaded{simulation::snapshot::take_loaded_frame_leftover()}; loaded.has_value())
		m_fixedstepaccumulator = *loaded;
	auto const plan{simulation::fixed_step::plan_frames(m_fixedstepaccumulator, Deltatime, Global.fTimeSpeed)};
	m_fixedstepaccumulator = plan.leftover;
	// the snapshots due are taken once the drawn frame has run all its frames of the simulation, not between them: a run loaded
	// from one starts with a drawn frame of its own, which would do once more what a drawn frame does once (the weather, the
	// number drawn for the sync of the network), and would run its frames at other times of the drawn frames
	simulation::snapshot::hold(true);
	for (int frame = 0; frame < plan.frames; ++frame)
	{
		auto const last{frame + 1 == plan.frames};
		if (last)
		{
			Timer::subsystem.sim_poses.start();
			simulation::RenderPoses().before_frame();
			Timer::subsystem.sim_poses.stop();
		}
		Timer::begin_simulation_frame(simulation::fixed_step::frame);
		update_simulation(simulation::fixed_step::frame);
		Timer::end_simulation_frame();
		if (last)
			simulation::RenderPoses().after_frame();
	}
	simulation::snapshot::hold(false);
	simulation::snapshot::frame_leftover_now(m_fixedstepaccumulator);
	simulation::snapshot::update();
}

// with physics.fixedstep: not in a network session, whose machines would step the same time in different ways when only some of them
// have it on in their eu07.ini
bool driver_mode::fixed_step_on()
{
	return Global.physics_fixedstep && Global.network_servers.empty() && (false == Global.network_client.has_value());
}

void driver_mode::update_particles()
{
	// NOTE: particle system runs on simulation time, but needs actual camera position to determine how to update each particle source
	// nor smoke in the test mode, which draws nothing: the particles draw from the local engine of Random() only
	Timer::subsystem.loop_particles.start();
	if (false == Global.test.enabled)
		simulation::Particles.update();
	Timer::subsystem.loop_particles.stop();
}

void driver_mode::begin_render()
{
	if (false == fixed_step_on())
		return;
	if (simulation::is_ready)
	{
		// the eye of the trackside view stands by the track: only where it looks goes with the vehicle
		auto const rides{false == (consist_view_active() && m_externalviewmode == view::trackside)};
		simulation::RenderPoses().apply(m_drawnleftover, Global.pCamera, rides);
	}
	update_particles();
}

void driver_mode::end_render()
{
	simulation::RenderPoses().restore(Global.pCamera);
}

double driver_mode::shake_fraction() const
{
	// with physics.fixedstep the steps of the shake come with the frames of the simulation, each of which leaves its accumulator
	// empty: the shake goes between them as the vehicles do
	if (fixed_step_on())
		return simulation::fixed_step::drawn_fraction(m_drawnleftover);
	// how far the simulation time has got from the last step of the shake towards the next one
	return std::clamp(m_secondaryupdateaccumulator / m_secondaryupdaterate, 0.0, 1.0);
}

void driver_mode::update_camera(double const Deltatime)
{

	if (Global.CameraTeleport)
	{
		auto const location{*Global.CameraTeleport};
		Global.CameraTeleport.reset();
		teleport_camera(location);
	}

	auto *controlled = simulation::Train ? simulation::Train->Dynamic() : nullptr;

	if (false == Global.ControlPicking)
	{

		if (m_input.mouse.button(GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS)
		{
			Camera.Reset(); // likwidacja obrotów - patrzy horyzontalnie na południe
			if (Camera.m_owner == nullptr)
			{
				if (controlled && glm::length2(controlled->GetPosition() - Camera.Pos) < sq(1500)) // length2 is better than length for comparing because it does not require sqrt function
				{
					// gdy bliżej niż 1.5km
					Camera.LookAt = controlled->GetPosition() + 0.4 * controlled->VectorUp() * controlled->physics->Dim.H;
				}
				else
				{
					TDynamicObject *d = std::get<TDynamicObject *>(simulation::Region->find_vehicle(Camera.Pos, 300, false, false));
					if (!d)
						d = std::get<TDynamicObject *>(simulation::Region->find_vehicle(Camera.Pos, 1000, false, false)); // dalej szukanie, jesli bliżej nie ma

					if (d && pDynamicNearest)
					{
						// jeśli jakiś jest znaleziony wcześniej
						if (sq(10.0) * glm::length2(d->GetPosition() - Camera.Pos) > glm::length2(pDynamicNearest->GetPosition() - Camera.Pos)) // length2 is better than length for comparing because it does not require sqrt function
						{
							d = pDynamicNearest; // jeśli najbliższy nie jest 10 razy bliżej niż
						}
					}
					// poprzedni najbliższy, zostaje poprzedni
					if (d)
						pDynamicNearest = d; // zmiana na nowy, jeśli coś znaleziony niepusty
					if (pDynamicNearest)
						Camera.LookAt = pDynamicNearest->GetPosition() + 0.4 * pDynamicNearest->VectorUp() * pDynamicNearest->physics->Dim.H;
				}
				Camera.RaLook(); // jednorazowe przestawienie kamery
			}
			else
			{
				if (false == FreeFlyModeFlag && simulation::Train)
				{
					// reset cached view angle in the cab
					simulation::Train->pMechViewAngle = {Camera.Angle.x, Camera.Angle.y};
				}
			}
		}
		else if (m_input.mouse.button(GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS)
		{
			CabView();
		}
	}

	if (m_input.mouse.button(GLFW_MOUSE_BUTTON_MIDDLE) == GLFW_PRESS)
	{
		// middle mouse button controls zoom.
		Global.ZoomFactor = std::min(4.5f, Global.ZoomFactor + 15.0f * static_cast<float>(Deltatime));
	}
	else if (m_input.mouse.button(GLFW_MOUSE_BUTTON_MIDDLE) != GLFW_PRESS)
	{
		// reset zoom level if the button is no longer held down.
		// NOTE: yes, this is terrible way to go about it. it'll do for now.
		Global.ZoomFactor = std::max(1.0f, Global.ZoomFactor - 15.0f * static_cast<float>(Deltatime));
	}

	// uwzględnienie ruchu wywołanego klawiszami
	if (false == DebugCameraFlag)
	{
		// regular camera
		if (simulation::Train != nullptr && false == FreeFlyModeFlag && false == Global.CabWindowOpen)
		{
			// if in cab potentially alter camera placement based on changes in train object
			Camera.m_owneroffset = simulation::Train->pMechOffset;
			Camera.Angle.x = simulation::Train->pMechViewAngle.x;
			Camera.Angle.y = simulation::Train->pMechViewAngle.y;
		}

		Camera.Update();

		if (simulation::Train != nullptr && false == FreeFlyModeFlag)
		{
			// keep the camera within cab boundaries
			Camera.m_owneroffset = simulation::Train->clamp_inside(Camera.m_owneroffset);
		}

		if (simulation::Train != nullptr && false == FreeFlyModeFlag && false == Global.CabWindowOpen)
		{
			// cache cab camera in case of view type switch
			simulation::Train->pMechViewAngle = {Camera.Angle.x, Camera.Angle.y};
			simulation::Train->pMechOffset = Camera.m_owneroffset;
		}

		if (true == FreeFlyModeFlag && Camera.m_owner != nullptr)
		{
			// cache external view config
			auto &externalviewconfig{m_externalviewconfigs[m_externalviewmode]};
			externalviewconfig.owner = Camera.m_owner;
			externalviewconfig.offset = Camera.m_owneroffset;
			externalviewconfig.angle = Camera.Angle;
		}
	}
	else
	{
		// debug camera
		DebugCamera.Update();
	}

	// reset window state, it'll be set again if applicable in a check below
	Global.CabWindowOpen = false;

	if (consist_view_active())
	{
		// the orbit, shunting, coupling and trackside views place the camera themselves
		update_consist_view(Deltatime);
	}
	else if (simulation::Train != nullptr && controlled != nullptr && Camera.m_owner != nullptr && false == DebugCameraFlag)
	{
		// jeśli jazda w kabinie, przeliczyć trzeba parametry kamery
		/*
		        auto tempangle = controlled->VectorFront() * ( controlled->physics->CabOccupied() == -1 ? -1 : 1 );
		        double modelrotate = atan2( -tempangle.x, tempangle.z );
		*/
		if (false == FreeFlyModeFlag && true == Global.ctrlState && (m_input.keyboard.key(GLFW_KEY_LEFT) != GLFW_RELEASE || m_input.keyboard.key(GLFW_KEY_RIGHT) != GLFW_RELEASE))
		{
			// jeśli lusterko lewe albo prawe (bez rzucania na razie)
			Global.CabWindowOpen = true;

			auto const lr{m_input.keyboard.key(GLFW_KEY_LEFT) != GLFW_RELEASE};
			// Camera.Yaw powinno być wyzerowane, aby po powrocie patrzeć do przodu
			Camera.Pos = controlled->GetPosition() + simulation::Train->MirrorPosition(lr); // pozycja lusterka // NOSONAR
			Camera.Angle.y = 0; // odchylenie na bok od Camera.LookAt
			if (simulation::Train->Occupied()->CabOccupied() == 0)
			{
				// gdy w korytarzu
				Camera.LookAt = Camera.Pos - simulation::Train->GetDirection();
			}
			else if (Global.shiftState)
			{
				// patrzenie w bok przez szybę
				Camera.LookAt = Camera.Pos - (lr ? -1.0 : 1.0) * controlled->VectorLeft() * (double)simulation::Train->Occupied()->CabOccupied();
			}
			else
			{ // patrzenie w kierunku osi pojazdu, z uwzględnieniem kabiny - jakby z lusterka,
				// ale bez odbicia
				Camera.LookAt = Camera.Pos - simulation::Train->GetDirection() * (double)simulation::Train->Occupied()->CabOccupied(); //-1 albo 1
			}
			auto const *dynamic{simulation::Train->Dynamic()};
			auto const shakeangles{dynamic->shake_angles(dynamic->shake_between(shake_fraction()))};
			Camera.Angle.x = 0.5 * shakeangles.second; // hustanie kamery przod tyl
			Camera.Angle.z = shakeangles.first; // hustanie kamery na boki
			/*
			            Camera.Roll = std::atan( simulation::Train->pMechShake.x * simulation::Train->BaseShake.angle_scale.x ); // hustanie kamery na boki
			            Camera.Pitch = 0.5 * std::atan( simulation::Train->vMechVelocity.z * simulation::Train->BaseShake.angle_scale.z ); // hustanie kamery przod tyl
			*/
			Camera.vUp = controlled->VectorUp();
		}
		else
		{
			// patrzenie standardowe
			if (false == FreeFlyModeFlag)
			{
				// potentially restore view angle after returning from external view
				// TODO: mirror view toggle as separate method
				Camera.Angle.x = simulation::Train->pMechViewAngle.x;
				Camera.Angle.y = simulation::Train->pMechViewAngle.y;
			}

			float const shakescale{FreeFlyModeFlag ? 5.0f : 1.0f};
			// the shake steps at a fixed rate, the frames come at their own: taken at the frame's moment between the steps, it moves as smoothly as the vehicle
			auto const shake{Camera.m_owner->shake_between(shake_fraction())};
			auto shakencamerapos{Camera.m_owneroffset + shakescale * glm::vec3(1.5 * shake.offset.x, 2.0 * shake.offset.y, 1.5 * shake.offset.z)};

			Camera.Pos = Camera.m_owner->GetWorldPosition(FreeFlyModeFlag ? glm::dvec3(shakencamerapos) : // TODO: vehicle collision box for the external vehicle camera
			                                                                simulation::Train->clamp_inside(shakencamerapos));

			if (!Global.iPause)
			{
				// podczas pauzy nie przeliczać kątów przypadkowymi wartościami
				auto const shakeangles{Camera.m_owner->shake_angles(shake)};
				Camera.Angle.x -= 0.5 * shakeangles.second; // hustanie kamery przod tyl
				Camera.Angle.z = shakeangles.first; // hustanie kamery na boki
				/*
				                Camera.Roll = std::atan( simulation::Train->vMechVelocity.x * simulation::Train->BaseShake.angle_scale.x ); // hustanie kamery na boki
				                Camera.Pitch -= 0.5 * atan( simulation::Train->vMechVelocity.z * simulation::Train->BaseShake.angle_scale.z ); // hustanie kamery przod tyl
				*/
			}
			/*
			            // ABu011104: rzucanie pudlem
			            vector3 temp;
			            if( abs( Train->pMechShake.y ) < 0.25 )
			                temp = vector3( 0, 0, 6 * Train->pMechShake.y );
			            else if( ( Train->pMechShake.y ) > 0 )
			                temp = vector3( 0, 0, 6 * 0.25 );
			            else
			                temp = vector3( 0, 0, -6 * 0.25 );
			            if( Controlled )
			                Controlled->ABuSetModelShake( temp );
			            // ABu: koniec rzucania
			*/
			if (simulation::Train->Occupied()->CabOccupied() == 0)
			{
				// gdy w korytarzu
				Camera.LookAt = Camera.m_owner->GetWorldPosition(Camera.m_owneroffset) + Camera.m_owner->VectorFront() * 5.0;
			}
			else
			{
				// patrzenie w kierunku osi pojazdu, z uwzględnieniem kabiny
				Camera.LookAt = Camera.m_owner->GetWorldPosition(Camera.m_owneroffset) + Camera.m_owner->VectorFront() * 5.0 * (double)simulation::Train->Occupied()->CabOccupied(); //-1 albo 1
			}
			Camera.vUp = simulation::Train->GetUp();
		}
	}
	// all done, update camera position to the new value
	Global.pCamera = Camera;
}

void driver_mode::OnKeyDown(int cKey)
{
	// dump keypress info in the log
	// podczas pauzy klawisze nie działają
	std::string keyinfo;
	auto keyname = glfwGetKeyName(cKey, 0);
	if (keyname != nullptr)
	{
		keyinfo += std::string(keyname);
	}
	else
	{
		switch (cKey)
		{

		case GLFW_KEY_SPACE:
		{
			keyinfo += "Space";
			break;
		}
		case GLFW_KEY_ENTER:
		{
			keyinfo += "Enter";
			break;
		}
		case GLFW_KEY_ESCAPE:
		{
			keyinfo += "Esc";
			break;
		}
		case GLFW_KEY_TAB:
		{
			keyinfo += "Tab";
			break;
		}
		case GLFW_KEY_INSERT:
		{
			keyinfo += "Insert";
			break;
		}
		case GLFW_KEY_DELETE:
		{
			keyinfo += "Delete";
			break;
		}
		case GLFW_KEY_HOME:
		{
			keyinfo += "Home";
			break;
		}
		case GLFW_KEY_END:
		{
			keyinfo += "End";
			break;
		}
		case GLFW_KEY_F1:
		{
			keyinfo += "F1";
			break;
		}
		case GLFW_KEY_F2:
		{
			keyinfo += "F2";
			break;
		}
		case GLFW_KEY_F3:
		{
			keyinfo += "F3";
			break;
		}
		case GLFW_KEY_F4:
		{
			keyinfo += "F4";
			break;
		}
		case GLFW_KEY_F5:
		{
			keyinfo += "F5";
			break;
		}
		case GLFW_KEY_F6:
		{
			keyinfo += "F6";
			break;
		}
		case GLFW_KEY_F7:
		{
			keyinfo += "F7";
			break;
		}
		case GLFW_KEY_F8:
		{
			keyinfo += "F8";
			break;
		}
		case GLFW_KEY_F9:
		{
			keyinfo += "F9";
			break;
		}
		case GLFW_KEY_F10:
		{
			keyinfo += "F10";
			break;
		}
		case GLFW_KEY_F11:
		{
			keyinfo += "F11";
			break;
		}
		case GLFW_KEY_F12:
		{
			keyinfo += "F12";
			break;
		}
		case GLFW_KEY_PAUSE:
		{
			keyinfo += "Pause";
			break;
		}
		}
	}
	if (keyinfo.empty() == false)
	{

		std::string keymodifiers;
		if (Global.shiftState)
			keymodifiers += "[Shift]+";
		if (Global.ctrlState)
			keymodifiers += "[Ctrl]+";

		WriteLog("Key pressed: " + keymodifiers + "[" + keyinfo + "]");
	}

	// actual key processing
	// TODO: redo the input system
	if (cKey >= GLFW_KEY_0 && cKey <= GLFW_KEY_9)
	{
		// klawisze cyfrowe
		int i = cKey - GLFW_KEY_0; // numer klawisza
		if (Global.shiftState)
		{
			// z [Shift] uruchomienie eventu
			if (Global.iPause == 0 // podczas pauzy klawisze nie działają
			    && KeyEvents[i] != nullptr)
			{
				m_relay.post(user_command::queueevent, 0.0, 0.0, GLFW_PRESS, 0, glm::vec3(0.0f), &KeyEvents[i]->name());
			}
		}
		else if (Global.ctrlState)
		{
			// zapamiętywanie kamery może działać podczas pauzy
			if (FreeFlyModeFlag)
			{
				// w trybie latania można przeskakiwać do ustawionych kamer
				if (Global.FreeCameraInit[i].x == 0.0 && Global.FreeCameraInit[i].y == 0.0 && Global.FreeCameraInit[i].z == 0.0)
				{
					// jeśli kamera jest w punkcie zerowym, zapamiętanie współrzędnych i kątów
					Global.FreeCameraInit[i] = Camera.Pos;
					Global.FreeCameraInitAngle[i] = Camera.Angle;
					// logowanie, żeby można było do scenerii przepisać
					WriteLog("camera " + std::to_string(Global.FreeCameraInit[i].x) + " " + std::to_string(Global.FreeCameraInit[i].y) + " " + std::to_string(Global.FreeCameraInit[i].z) + " " +
					         std::to_string(glm::degrees(Global.FreeCameraInitAngle[i].x)) + " " + std::to_string(glm::degrees(Global.FreeCameraInitAngle[i].y)) + " " +
					         std::to_string(glm::degrees(Global.FreeCameraInitAngle[i].z)) + " " + std::to_string(i) + " endcamera");
				}
				else // również przeskakiwanie
				{ // Ra: to z tą kamerą (Camera.Pos i Global.pCameraPosition) jest trochę bez sensu
					Global.pCamera.Pos = Global.FreeCameraInit[i]; // nowa pozycja dla generowania obiektów
					Camera.Init(Global.FreeCameraInit[i], Global.FreeCameraInitAngle[i], nullptr); // przestawienie
				}
			}
		}
		return;
	}

	switch (cKey)
	{

	case GLFW_KEY_F4:
	{
		if (Global.shiftState)
		{
			ExternalView();
		} // with Shift, cycle through external views
		else
		{
			InOutKey();
		} // without, step out of the cab or return to it
		break;
	}
	case GLFW_KEY_F5:
	{
		// przesiadka do innego pojazdu
		if (!FreeFlyModeFlag)
			// only available in free fly mode
			break;

		TDynamicObject *dynamic = std::get<TDynamicObject *>(simulation::Region->find_vehicle(Global.pCamera.Pos, 50, false, false));
		if (dynamic)
		{
			m_relay.post(user_command::entervehicle, Global.ctrlState ? GLFW_MOD_CONTROL : 0, simulation::Train ? simulation::Train->id() : 0, GLFW_PRESS, 0, dynamic->GetPosition(),
			             &dynamic->name());

			change_train = dynamic->name();
		}

		break;
	}
	case GLFW_KEY_F6:
	{
		// przyspieszenie symulacji do testowania scenerii... uwaga na FPS!
		if (DebugModeFlag && Global.ClockLocked)
		{
			// the live weather keeps the clock of the system (weather.live.locktime)
			ui::Transcripts.AddLine(STR("The time can't go faster with the live weather (weather.live.locktime)"), 0.0, 5.0, false);
		}
		else if (DebugModeFlag)
		{

			if (Global.ctrlState)
			{
				Global.fTimeSpeed = Global.shiftState ? 60.0 : 20.0;
			}
			else
			{
				Global.fTimeSpeed = Global.shiftState ? 5.0 : Global.default_timespeed;
			}
		}
		break;
	}
	case GLFW_KEY_F7:
	{
		// debug mode functions
		if (DebugModeFlag)
		{

			if (Global.ctrlState && Global.shiftState)
			{
				// shift + ctrl + f7 toggles between debug and regular camera
				DebugCameraFlag = !DebugCameraFlag;
			}
			else if (Global.ctrlState)
			{
				// ctrl + f7 toggles static daylight
				Global.FakeLight = !Global.FakeLight;
				simulation::Environment.on_daylight_change();
				break;
			}
			else if (Global.shiftState)
			{
				// shift + f7 is currently unused
			}
			else
			{
				// f7: wireframe toggle
				Global.bWireFrame = !Global.bWireFrame;
			}
		}
		break;
	}
	case GLFW_KEY_F11:
	{
		// editor mode
		if (false == Global.ctrlState && false == Global.shiftState)
		{
			push_editor();
		}
		break;
	}
	case GLFW_KEY_LEFT_BRACKET:
	case GLFW_KEY_RIGHT_BRACKET:
	{
		// in the orbit, shunting, coupling and trackside views: the vehicle (coupling) towards the front, or the rear,
		// of the train. [Ctrl] with them moves the train in the debug mode, bound in the keyboard settings
		if (false == Global.ctrlState && consist_view_active())
		{
			m_consistviews.select(cKey == GLFW_KEY_LEFT_BRACKET ? -1 : 1);
		}
		break;
	}
	default:
	{
		break;
	}
	}

	return; // nie są przekazywane do pojazdu wcale
}

bool driver_mode::consist_view_active() const
{
	return FreeFlyModeFlag && m_externalview && m_externalviewmode >= view::orbit && Camera.m_owner != nullptr && false == DebugCameraFlag;
}

void driver_mode::update_consist_view(double const Deltatime)
{
	auto *controlled{simulation::Train != nullptr ? simulation::Train->Dynamic() : nullptr};
	// the camera goes with the vehicle picked, or stays where it is once the train is gone
	Camera.m_owner = m_consistviews.update(Camera, controlled, Deltatime);
}

// places camera outside the controlled vehicle, or nearest if nothing is under control
// depending on provided switch the view is placed right outside, or at medium distance
void driver_mode::DistantView(bool const Near)
{

	TDynamicObject const *vehicle = {(simulation::Train != nullptr ? simulation::Train->Dynamic() : pDynamicNearest)};

	if (vehicle == nullptr)
	{
		return;
	}

	auto const cab = vehicle->physics->CabOccupied() == 0 ? 1 : vehicle->physics->CabOccupied();
	auto const left = vehicle->VectorLeft() * (double)cab;

	if (true == Near)
	{

		Camera.Pos = glm::dvec3(Camera.Pos.x, vehicle->GetPosition().y, Camera.Pos.z) + left * vehicle->GetWidth() + glm::dvec3(1.25 * left.x, 1.6, 1.25 * left.z);
	}
	else
	{

		Camera.Pos = vehicle->GetPosition() + vehicle->VectorFront() * (double)vehicle->physics->CabOccupied() * 50.0 + glm::dvec3(-10.0 * left.x, 1.6, -10.0 * left.z);
	}

	Camera.m_owner = nullptr;
	Camera.LookAt = vehicle->GetPosition();
	Camera.RaLook(); // jednorazowe przestawienie kamery
}

void driver_mode::ExternalView()
{

	auto *train{simulation::Train};
	if (train == nullptr)
	{
		return;
	}

	auto *vehicle{train->Dynamic()};

	// disable detailed cab in external view modes
	vehicle->bDisplayCab = false;

	if (true == m_externalview)
	{
		// we're already in some external view mode, so select next one on the list
		// the views of the train's vehicles come after the four older ones, unless they're turned off in eu07.ini
		m_externalviewmode = clamp_circular(++m_externalviewmode, static_cast<int>(Global.ConsistViews ? view::count_ : view::orbit));
	}

	FreeFlyModeFlag = true;
	m_externalview = true;

	Camera.Reset();
	// configure camera placement for the selected view mode
	switch (m_externalviewmode)
	{
	case view::consistfront:
	{
		// bind camera with the vehicle
		auto *owner{vehicle->Mechanik->Vehicle(VehicleEnd::front)};

		Camera.m_owner = owner;

		auto const &viewconfig{m_externalviewconfigs[m_externalviewmode]};
		if (owner == viewconfig.owner)
		{
			// restore view config for previous owner
			Camera.m_owneroffset = viewconfig.offset;
			Camera.Angle = viewconfig.angle;
		}
		else
		{
			// default view setup
			auto const offsetflip{(vehicle->physics->CabOccupied() == 0 ? 1 : vehicle->physics->CabOccupied()) *
			                      (vehicle->physics->DirActive == 0 ? 1 : vehicle->physics->DirActive)};

			Camera.m_owneroffset = {1.5 * owner->physics->Dim.W * offsetflip, std::max(5.0, 1.25 * owner->physics->Dim.H), -0.4 * owner->physics->Dim.L * offsetflip};

			Camera.Angle.y = glm::radians(vehicle->physics->DirActive < 0 ? 180.0 : 0.0);
		}
		auto const shakeangles{owner->shake_angles()};
		Camera.Angle.x -= 0.5 * shakeangles.second; // hustanie kamery przod tyl
		Camera.Angle.z = shakeangles.first; // hustanie kamery na boki

		break;
	}
	case view::consistrear:
	{
		// bind camera with the vehicle
		auto *owner{vehicle->Mechanik->Vehicle(VehicleEnd::rear)};

		Camera.m_owner = owner;

		auto const &viewconfig{m_externalviewconfigs[m_externalviewmode]};
		if (owner == viewconfig.owner)
		{
			// restore view config for previous owner
			Camera.m_owneroffset = viewconfig.offset;
			Camera.Angle = viewconfig.angle;
		}
		else
		{
			// default view setup
			auto const offsetflip{(vehicle->physics->CabOccupied() == 0 ? 1 : vehicle->physics->CabOccupied()) *
			                      (vehicle->physics->DirActive == 0 ? 1 : vehicle->physics->DirActive) * -1};

			Camera.m_owneroffset = {1.5 * owner->physics->Dim.W * offsetflip, std::max(5.0, 1.25 * owner->physics->Dim.H), 0.2 * owner->physics->Dim.L * offsetflip};

			Camera.Angle.y = glm::radians(vehicle->physics->DirActive < 0 ? 0.0 : 180.0);
		}
		auto const shakeangles{owner->shake_angles()};
		Camera.Angle.x -= 0.5 * shakeangles.second; // hustanie kamery przod tyl
		Camera.Angle.z = shakeangles.first; // hustanie kamery na boki
		break;
	}
	case view::bogie:
	{
		auto *owner{vehicle->Mechanik->Vehicle(VehicleEnd::front)};

		Camera.m_owner = owner;

		auto const &viewconfig{m_externalviewconfigs[m_externalviewmode]};
		if (owner == viewconfig.owner)
		{
			// restore view config for previous owner
			Camera.m_owneroffset = viewconfig.offset;
			Camera.Angle = viewconfig.angle;
		}
		else
		{
			// default view setup
			auto const offsetflip{(vehicle->physics->CabOccupied() == 0 ? 1 : vehicle->physics->CabOccupied()) *
			                      (vehicle->physics->DirActive == 0 ? 1 : vehicle->physics->DirActive)};

			Camera.m_owneroffset = {-0.65 * owner->physics->Dim.W * offsetflip, 0.90, 0.15 * owner->physics->Dim.L * offsetflip};

			Camera.Angle.y = glm::radians(vehicle->physics->DirActive < 0 ? 180.0 : 0.0);
		}
		auto const shakeangles{owner->shake_angles()};
		Camera.Angle.x -= 0.5 * shakeangles.second; // hustanie kamery przod tyl
		Camera.Angle.z = shakeangles.first; // hustanie kamery na boki

		break;
	}
	case view::driveby:
	{
		DistantView(false);
		break;
	}
	case view::orbit:
	case view::shunting:
	case view::coupling:
	case view::trackside:
	{
		// the camera goes with a vehicle of the train, placed by update_consist_view() from the next frame on
		auto const kind{static_cast<consist_views::kind>(m_externalviewmode - view::orbit)};
		Camera.m_owner = m_consistviews.enter(kind, vehicle);
		Camera.m_owneroffset = {};
		break;
	}
	default:
	{
		break;
	}
	}
}

// ustawienie śledzenia pojazdu
void driver_mode::CabView()
{

	// TODO: configure owner and camera placement depending on the view mode
	if (true == FreeFlyModeFlag)
	{
		return;
	}

	auto *train{simulation::Train};
	if (train == nullptr)
	{
		return;
	}

	m_externalview = false;

	// likwidacja obrotów - patrzy horyzontalnie na południe
	Camera.Reset();

	// bind camera with the vehicle
	Camera.m_owner = train->Dynamic();
	// potentially restore cached camera setup
	Camera.m_owneroffset = train->pMechSittingPosition;
	Camera.Angle.x = train->pMechViewAngle.x;
	Camera.Angle.y = train->pMechViewAngle.y;

	auto const shakeangles{Camera.m_owner->shake_angles()};
	Camera.Angle.x -= 0.5 * shakeangles.second; // hustanie kamery przod tyl
	Camera.Angle.z = shakeangles.first; // hustanie kamery na boki

	if (train->Occupied()->CabOccupied() == 0)
	{
		Camera.LookAt = Camera.m_owner->GetWorldPosition(Camera.m_owneroffset) + Camera.m_owner->VectorFront() * 5.0;
	}
	else
	{
		// patrz w strone wlasciwej kabiny
		Camera.LookAt = Camera.m_owner->GetWorldPosition(Camera.m_owneroffset) + Camera.m_owner->VectorFront() * 5.0 * (double)Camera.m_owner->physics->CabOccupied();
	}
	train->pMechOffset = Camera.m_owneroffset;
}

void driver_mode::InOutKey()
{ // przełączenie widoku z kabiny na zewnętrzny i odwrotnie
	FreeFlyModeFlag = !FreeFlyModeFlag; // zmiana widoku

	auto *train{simulation::Train};

	if (train == nullptr)
	{
		FreeFlyModeFlag = true; // nadal poza kabiną
		Camera.m_owner = nullptr; // detach camera from the vehicle
		return;
	}

	auto *vehicle{train->Dynamic()};

	if (FreeFlyModeFlag)
	{
		// jeżeli poza kabiną, przestawiamy w jej okolicę - OK
		// cache current cab position so there's no need to set it all over again after each out-in switch
		train->pMechSittingPosition = train->pMechOffset;

		vehicle->bDisplayCab = false;
		DistantView(true);

		DebugCamera = Camera;
	}
	else
	{
		// jazda w kabinie
		// zerowanie przesunięcia przed powrotem?
		vehicle->ABuSetModelShake({0, 0, 0});
		vehicle->bDisplayCab = true;
		CabView(); // na pozycję mecha
	}
	// update window title to reflect the situation
	Application.set_title(Global.AppName + " (" + (train != nullptr ? train->Occupied()->Name : "") + " @ " + Global.SceneryFile + ")");
}

void driver_mode::teleport_camera(glm::dvec3 const &Location)
{
	if (false == FreeFlyModeFlag)
	{
		InOutKey(); // out of the cab first
	}
	// detached from the vehicle, so neither the external views nor the consist views take it back
	Camera.Init(Location, Camera.Angle, nullptr);
	Global.pCamera = Camera;
	if (DebugCameraFlag)
	{
		// the view is of the debug camera then, so it goes too
		DebugCamera.Init(Location, DebugCamera.Angle, nullptr);
		Global.pDebugCamera = DebugCamera;
	}
	WriteLog(std::format("camera moved from the map to {:.1f} {:.1f} {:.1f}", Location.x, Location.y, Location.z));
}

void driver_mode::set_picking(bool const Picking)
{

	if (Picking)
	{
		// enter picking mode
		Application.set_cursor_pos(m_input.mouse_pickmodepos.x, m_input.mouse_pickmodepos.y);
		Application.set_cursor(GLFW_CURSOR_NORMAL);
	}
	else
	{
		// switch off
		m_input.mouse_pickmodepos = glm::dvec2(Global.cursor_pos);
		Application.set_cursor(GLFW_CURSOR_DISABLED);
		Application.set_cursor_pos(0, 0);
	}
	// actually toggle the mode
	Global.ControlPicking = Picking;
}
