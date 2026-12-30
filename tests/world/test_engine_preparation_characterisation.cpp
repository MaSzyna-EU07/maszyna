#include "stdafx.h"
#include "doctest.h"

#include "engine.h"
#include "golden_text.h"
#include "vehicles.h"
#include "physics/brakes.h"
#include "world/Traction.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <format>
#include <functional>
#include <initializer_list>
#include <map>
#include <memory>
#include <random>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

// characterisation of how the driver prepares a vehicle to run (TController::PrepareEngine(), vehicle/ai/engine.cpp): what is cued and
// in which order, and what the driver makes of it, for a cold start of an electric, a multiple unit and a diesel, with the converter,
// the compressor, the overload relays and the pantographs in the states they come in. the whole of it goes as text into
// data/engine_preparation_*.txt.
//
// the vehicles are the game's own physics. the rest of the driver (vehicle/ai/, application/driverhints.cpp) isn't linked here: the
// operations of its engine.cpp calls are stood in for below, and note the call. a cue does at once what the driver looks at afterwards,
// as the AI does it in the game, or, for a human driver, nothing

namespace {

constexpr std::array hint_names{
#define DRIVER_HINT_DEF(a, b) std::string_view{#a},
#include "application/driverhints_def.h" // NOSONAR(cpp:S954) the list of the hints, expanded in place by DRIVER_HINT_DEF
#undef DRIVER_HINT_DEF
};

// the kinds of vehicles prepared
enum class traction
{
	electric,
	multipleUnit,
	diesel
};

std::string_view name_of(traction const Kind)
{
	using enum traction;
	if (Kind == electric)
	{
		return "electric";
	}
	return Kind == multipleUnit ? "multiple unit" : "diesel";
}

// a wire for the pantographs to find: the driver looks only whether there is one, so there is no need to make it
union Wire
{
	Wire() {} // NOSONAR(cpp:S3490) the member isn't made
	~Wire() {} // NOSONAR(cpp:S3490) as above
	Wire(Wire const &) = delete;
	Wire &operator=(Wire const &) = delete;
	TTraction traction;
};

void warmUp(EngineHeat &Heat, float const Temperature)
{
	Heat.temperatura1 = Temperature;
	Heat.temperatura2 = Temperature;
	Heat.To = Temperature;
}

void stopCompressors(std::initializer_list<physics::Vehicle *> const Vehicles)
{
	for (auto *vehicle : Vehicles)
		vehicle->air.compressor.config.speed = 0.0;
}

} // namespace

// the driver lets a class of this name, one of the panels of the game, to what it keeps to itself; this one stands in for the panel. it
// is the train as well: the occupied cab, the engine, the vehicle with the pantographs and a coach, each on its own, so that a look at
// the wrong one shows
class scenario_panel
{
  public:
	struct state
	{
		std::string_view name;
		std::function<void(scenario_panel &)> set;
	};

	scenario_panel(traction Kind, bool IsRunning, bool IsAi);
	~scenario_panel();
	scenario_panel(scenario_panel const &) = delete;
	scenario_panel &operator=(scenario_panel const &) = delete;

	// one go of the driver: what is cued, and what comes of it
	std::string prepare();
	bool is_ready() const { return m_driver->iEngineActive; }
	// the driver of the train standing with the engine as told and told to wait, before the direction is known
	void stand(bool IsEngineOn, int Cab);
	// on the genset the driver has taken by itself: what is cued of the pantographs
	std::string const &pantographs_on_genset();
	int direction() const { return m_driver->iDirection; }
	std::string const &calls() const { return m_calls; }
	// a few seconds of the vehicles, as the devices switched on make them
	void elapse(double Seconds);
	// the states a train may be in, set over the ones it is made with
	static std::vector<state> const &states();

	// of the operations stood in for
	void note(std::string const &Call) { m_calls += (m_calls.empty() ? "" : ", ") + Call; }
	void cue(driver_hint Action, float Parameter);
	bool is_multiple_unit() const { return m_kind == traction::multipleUnit; }
	TDynamicObject *pantograph_carrier() { return m_hascarrier ? &m_wire.object() : nullptr; }

	static scenario_panel *current; // NOSONAR(cpp:S5421) the train of the test running, for the operations stood in for

  private:
	static void outfit(physics::Vehicle &Vehicle, traction Kind, bool IsRunning);
	void act(driver_hint Action);
	physics::Vehicle &cab() { return m_cab.physics(); }
	physics::Vehicle &engine() { return m_engine.physics(); }
	physics::Vehicle &wire() { return m_wire.physics(); }
	physics::Vehicle &coach() { return m_coach.physics(); }

	traction m_kind;
	bool m_isai;
	bool m_isworking{true}; // the devices do what the driver cues
	bool m_hascarrier{true};
	double m_voltage{3000.0}; // in the overhead wire, taken with a pantograph up
	std::string m_calls;
	Wire m_overhead;
	std::array<TAnimPant, 2> m_pantographs{};
	std::array<TAnim, 2> m_animations{};
	test::Car m_cab{"cab", 1};
	test::Car m_engine{"engine"};
	test::Car m_wire{"wire"};
	test::Car m_coach{"coach"};
	std::unique_ptr<TController> m_driver;
};

scenario_panel *scenario_panel::current{nullptr}; // NOSONAR(cpp:S5421) as above

// the rest of the driver -------------------------------------------------------------------------------------------------------

bool TController::is_emu() const { return scenario_panel::current->is_multiple_unit(); }
bool TController::has_diesel_engine() const { return mvControlling->EngineType == TEngineType::DieselElectric || mvControlling->EngineType == TEngineType::DieselEngine; }
void TController::cue_action(driver_hint const Action, float const Actionparameter) { scenario_panel::current->cue(Action, Actionparameter); } // NOSONAR(cpp:S5817) signature from vehicle/Driver.h
void TController::control_field_shunting() { scenario_panel::current->note("[field shunting]"); } // NOSONAR(cpp:S5817) as above
void TController::secure_standing_train() { scenario_panel::current->note("[train secured]"); } // NOSONAR(cpp:S5817) as above
void TController::apply_independent_brake_only() { scenario_panel::current->note("[independent brake]"); } // NOSONAR(cpp:S5817) as above
void TController::BrakeLevelSet(double const b) { scenario_panel::current->note(std::format("[brake level {}]", b)); } // NOSONAR(cpp:S5817) as above
void TController::switch_engine_heating(bool, bool) { scenario_panel::current->note("[engine heating]"); } // NOSONAR(cpp:S5817) as above
void TController::OrderNext(DriverOrders) { scenario_panel::current->note("[next order]"); } // NOSONAR(cpp:S5817) as above
void TController::TableClear() { scenario_panel::current->note("[table cleared]"); } // NOSONAR(cpp:S5817) as above
TDynamicObject *TDynamicObject::FindPantographCarrier() { return scenario_panel::current->pantograph_carrier(); } // NOSONAR(cpp:S5817) signature from vehicle/DynObj.h

// the train --------------------------------------------------------------------------------------------------------------------

scenario_panel::scenario_panel(traction const Kind, bool const IsRunning, bool const IsAi) : m_kind(Kind), m_isai(IsAi)
{
	test::reset_engine();
	current = this;
	outfit(cab(), Kind, IsRunning);
	outfit(engine(), Kind, IsRunning);
	outfit(wire(), Kind, IsRunning);
	coach().Vel = 0.0;
	// the coach first: a walk from the cab has to go both ways to meet everybody
	test::couple(m_coach, m_cab);
	test::couple(m_cab, m_engine);
	test::couple(m_engine, m_wire);
	for (std::size_t index{0}; index < m_pantographs.size(); ++index)
	{
		m_animations[index].fParamPants = &m_pantographs[index];
	}
	m_wire.object().pants = m_animations.data();
	m_wire.object().iAnimType[ANIM_PANTS] = static_cast<int>(m_animations.size());

	m_driver = std::make_unique<TController>(IsAi, &m_cab.object(), false, true);
	auto &driver{*m_driver};
	driver.aiControlled = IsAi;
	driver.occupied = &cab();
	driver.mvControlling = &engine();
	driver.pantographUnit = &wire();
	driver.iDirection = IsRunning ? 1 : 0;
	driver.LastReactionTime = 7.0;
	driver.ReactionTime = 7.0;
	driver.eAction = TAction::actSleep;
	driver.eStopReason = TStopReason::stopSleep;
	driver.IsAnyLineBreakerOpen = false == IsRunning;
	driver.IsAnyConverterOverloadRelayOpen = false;
	driver.IsAnyConverterPresent = Kind != traction::diesel;
	driver.IsAnyConverterEnabled = IsRunning && driver.IsAnyConverterPresent;
	driver.IsAnyCompressorPresent = true;
	driver.IsAnyCompressorEnabled = IsRunning;
}

scenario_panel::~scenario_panel()
{
	m_wire.object().pants = nullptr;
	test::uncouple_all();
	current = nullptr;
}

void scenario_panel::outfit(physics::Vehicle &Vehicle, traction const Kind, bool const IsRunning)
{
	auto const isdiesel{Kind == traction::diesel};
	Vehicle.Vel = 0.0;
	Vehicle.CabActive = 1;
	Vehicle.DirActive = IsRunning ? 1 : 0;
	Vehicle.EngineType = isdiesel ? TEngineType::DieselElectric : TEngineType::ElectricSeriesMotor;
	Vehicle.EnginePowerSource.SourceType = isdiesel ? TPowerSource::Accumulator : TPowerSource::CurrentCollector;
	Vehicle.EnginePowerSource.CollectorParameters.CollectorsNo = isdiesel ? 0 : 2;
	Vehicle.EnginePowerSource.CollectorParameters.MinV = 2000.0;
	Vehicle.lineBreaker.RestoreSnapshot({IsRunning, 0.0});
	Vehicle.pantographAir.RestoreSnapshot({.pressure = IsRunning ? 5.0 : 1.0, .connectedToMainReservoir = true});
	Vehicle.pantographs[VehicleEnd::front].is_active = false;
	Vehicle.pantographs[VehicleEnd::rear].is_active = IsRunning;
	Vehicle.pantographCircuit.SetSupplyVoltage(IsRunning && false == isdiesel ? 3000.0 : 0.0);
	Vehicle.mainPipe.SetPressure(IsRunning ? 7.0 : 0.0);
	Vehicle.air.config.mainReservoirVolume = 1000.0;
	Vehicle.air.compressor.config.speed = 0.1;
	Vehicle.air.compressor.config.supply = isdiesel ? physics::CompressorSupply::engine : physics::CompressorSupply::converterManual;
	Vehicle.brakes.config.driverValveType = TBrakeHandle::FV4a;
	Vehicle.brakes.driverValve = std::make_shared<TFV4aM>();
	Vehicle.brakes.config.pipeHighPressure = 5.0;
	Vehicle.brakes.SetHandlePositionSmooth(Vehicle.brakes.driverValve->GetPos(IsRunning ? bh_RP : bh_NP));
	Vehicle.brakes.spring.activate = false == IsRunning;
	Vehicle.WaterPump.start_type = start_t::manual;
	auto &heat{Vehicle.diesel.heat};
	heat.water.config.temp_min = 40.f;
	heat.water_aux.config.temp_min = 40.f;
	heat.oil.config.temp_min = 40.f;
	warmUp(heat, IsRunning ? 70.f : 10.f);
}

// what the driver does -----------------------------------------------------------------------------------------------------------

void scenario_panel::cue(driver_hint const Action, float const Parameter)
{
	auto const name{hint_names[static_cast<std::size_t>(Action)]};
	note(Parameter == 0.f ? std::string{name} : std::format("{} {}", name, Parameter));
	if (m_isai && m_isworking)
	{
		act(Action);
	}
}

// what the preparation looks at after a cue; the devices no one looks at stay as they are
void scenario_panel::act(driver_hint const Action)
{
	static std::map<driver_hint, void (*)(scenario_panel &)> const effects{
	    {driver_hint::pantographairsourcesetauxiliary, [](scenario_panel &Panel) { Panel.wire().pantographAir.ConnectToMainReservoir(false); }},
	    {driver_hint::pantographcompressoron, [](scenario_panel &Panel) { Panel.wire().pantographAir.SwitchCompressor(true); }},
	    {driver_hint::pantographcompressoroff, [](scenario_panel &Panel) { Panel.wire().pantographAir.SwitchCompressor(false); }},
	    {driver_hint::frontpantographvalveon, [](scenario_panel &Panel) { Panel.wire().pantographs[VehicleEnd::front].valve.is_active = true; }},
	    {driver_hint::rearpantographvalveon, [](scenario_panel &Panel) { Panel.wire().pantographs[VehicleEnd::rear].valve.is_active = true; }},
	    {driver_hint::directionforward, [](scenario_panel &Panel) { Panel.cab().DirActive = 1; }},
	    {driver_hint::directionbackward, [](scenario_panel &Panel) { Panel.cab().DirActive = -1; }},
	    {driver_hint::linebreakerclose, [](scenario_panel &Panel) { Panel.engine().lineBreaker.Close(); Panel.m_driver->IsAnyLineBreakerOpen = false; }},
	    {driver_hint::primaryconverteroverloadreset, [](scenario_panel &Panel) { Panel.m_driver->IsAnyConverterOverloadRelayOpen = false; }},
	    {driver_hint::converteron, [](scenario_panel &Panel) { Panel.m_driver->IsAnyConverterEnabled = true; }},
	    {driver_hint::converteroff, [](scenario_panel &Panel) { Panel.m_driver->IsAnyConverterEnabled = false; }},
	    {driver_hint::compressoron, [](scenario_panel &Panel) { Panel.m_driver->IsAnyCompressorEnabled = true; }},
	    {driver_hint::compressoroff, [](scenario_panel &Panel) { Panel.m_driver->IsAnyCompressorEnabled = false; }},
	    {driver_hint::waterpumpon, [](scenario_panel &Panel) { Panel.engine().WaterPump.is_active = true; }},
	    {driver_hint::waterheateron, [](scenario_panel &Panel) { Panel.engine().WaterHeater.is_active = true; }},
	    {driver_hint::waterheateroff, [](scenario_panel &Panel) { Panel.engine().WaterHeater.is_active = false; }},
	    {driver_hint::trainbrakerelease, [](scenario_panel &Panel) { Panel.cab().brakes.SetHandlePositionSmooth(Panel.cab().brakes.driverValve->GetPos(bh_RP)); }},
	    {driver_hint::springbrakeoff, [](scenario_panel &Panel) { Panel.cab().brakes.spring.activate = false; }},
	};
	if (auto const effect{effects.find(Action)}; effect != effects.end())
	{
		effect->second(*this);
	}
}

std::string scenario_panel::prepare()
{
	m_calls.clear();
	auto const isready{m_driver->PrepareEngine()};
	auto const &driver{*m_driver};
	return std::format("{}\n    -> {}, engine {}, reaction {}/{}, direction {}, action {}, stop {}, {}\n{}", m_calls, isready ? "ready" : "not ready", driver.iEngineActive ? "on" : "off", driver.LastReactionTime,
	                   driver.ReactionTime, driver.iDirection, static_cast<int>(driver.eAction), static_cast<int>(driver.eStopReason), driver.drivingFlags.active ? "awake" : "asleep", test::take_journal("    "));
}

void scenario_panel::stand(bool const IsEngineOn, int const Cab)
{
	cab().CabActive = Cab;
	m_driver->iEngineActive = IsEngineOn;
	m_driver->iDirection = 0;
	m_driver->fActionTime = -1.0;
}

std::string const &scenario_panel::pantographs_on_genset()
{
	m_calls.clear();
	m_driver->m_gensettakeover.Took();
	m_driver->control_pantographs_on_genset();
	return m_calls;
}

void scenario_panel::elapse(double const Seconds)
{
	m_driver->ElapsedTime += Seconds;
	if (auto &air{wire().pantographAir}; air.IsCompressorRunning())
	{
		auto kept{air.TakeSnapshot()};
		kept.pressure += 0.2 * Seconds;
		air.RestoreSnapshot(kept);
	}
	auto iscollecting{false};
	for (auto &pantograph : wire().pantographs)
	{
		pantograph.is_active = pantograph.valve.is_active && wire().pantographAir.Pressure() > 3.0 && (false == engine().lineBreaker.config.pantographsRequireIt || engine().lineBreaker.IsClosed());
		iscollecting |= pantograph.is_active;
	}
	engine().pantographCircuit.SetSupplyVoltage(iscollecting ? m_voltage : 0.0);
	if (m_driver->IsAnyCompressorEnabled)
	{
		engine().mainPipe.SetPressure(std::min(engine().mainPipe.Pressure() + 0.2 * Seconds, 8.0));
	}
	if (auto &heat{engine().diesel.heat}; engine().WaterHeater.is_active)
	{
		heat.temperatura1 += static_cast<float>(3.0 * Seconds);
		heat.temperatura2 += static_cast<float>(2.0 * Seconds);
		heat.To += static_cast<float>(2.5 * Seconds);
	}
}

std::vector<scenario_panel::state> const &scenario_panel::states()
{
	using panel = scenario_panel;
	static std::vector<state> const all{
	    {"nothing", [](panel &) { /* the train as it was made */ }},
	    // the driver
	    {"before the start", [](panel &p) { p.m_driver->fActionTime = -1.0; }},
	    {"direction back", [](panel &p) { p.m_driver->iDirection = -1; }},
	    {"direction ahead", [](panel &p) { p.m_driver->iDirection = 1; }},
	    {"no direction, rear cab", [](panel &p) { p.m_driver->iDirection = 0; p.cab().CabActive = -1; }},
	    {"stopped by a signal", [](panel &p) { p.m_driver->eStopReason = TStopReason::stopSem; }},
	    {"devices dead", [](panel &p) { p.m_isworking = false; }},
	    // the movement
	    {"creeping", [](panel &p) { p.cab().Vel = 0.5; }},
	    {"rolling back at 3", [](panel &p) { p.cab().Vel = 3.0; p.cab().SetV(-0.8); }},
	    {"running at 40", [](panel &p) { p.cab().Vel = 40.0; p.cab().SetV(11.0); }},
	    {"running before the start", [](panel &p) { p.cab().Vel = 40.0; p.m_driver->fActionTime = -1.0; }},
	    // the line breaker, the converter, the compressor and their relays
	    {"line breaker first", [](panel &p) { p.engine().lineBreaker.config.pantographsRequireIt = true; }},
	    {"a line breaker open", [](panel &p) { p.m_driver->IsAnyLineBreakerOpen = true; }},
	    {"every line breaker closed", [](panel &p) { p.m_driver->IsAnyLineBreakerOpen = false; }},
	    {"SN61", [](panel &p) { p.cab().EngineType = TEngineType::DieselEngine; }},
	    {"converter overloaded", [](panel &p) { p.m_driver->IsAnyConverterOverloadRelayOpen = true; }},
	    {"no converter", [](panel &p) { p.m_driver->IsAnyConverterPresent = false; p.m_driver->IsAnyConverterEnabled = false; }},
	    {"a converter off", [](panel &p) { p.m_driver->IsAnyConverterPresent = true; p.m_driver->IsAnyConverterEnabled = false; }},
	    {"a converter on", [](panel &p) { p.m_driver->IsAnyConverterPresent = true; p.m_driver->IsAnyConverterEnabled = true; }},
	    {"no compressor", [](panel &p) { p.m_driver->IsAnyCompressorPresent = false; p.m_driver->IsAnyCompressorEnabled = false; }},
	    {"compressor off", [](panel &p) { p.m_driver->IsAnyCompressorEnabled = false; }},
	    {"compressors of the main circuit", [](panel &p) {
		     for (auto *vehicle : {&p.cab(), &p.engine(), &p.wire()})
			     vehicle->air.compressor.config.supply = physics::CompressorSupply::mainCircuit;
	     }},
	    {"compressor of the last vehicle alone", [](panel &p) { stopCompressors({&p.cab(), &p.engine()}); }},
	    {"compressor of the coach alone", [](panel &p) {
		     stopCompressors({&p.cab(), &p.engine(), &p.wire()});
		     p.coach().air.compressor.config.speed = 0.1;
	     }},
	    {"no compressor fitted", [](panel &p) { stopCompressors({&p.cab(), &p.engine(), &p.wire()}); }},
	    {"main pipe at 4.5", [](panel &p) { p.engine().mainPipe.SetPressure(4.5); }},
	    {"main pipe at 4.4", [](panel &p) { p.engine().mainPipe.SetPressure(4.4); }},
	    {"no main reservoir", [](panel &p) { p.engine().mainPipe.SetPressure(0.0); p.engine().air.config.mainReservoirVolume = 0.0; }},
	    {"front blowers", [](panel &p) { p.cab().MotorBlowers[VehicleEnd::front].speed = 1.f; }},
	    {"rear blowers", [](panel &p) { p.cab().MotorBlowers[VehicleEnd::rear].speed = -1.f; }},
	    // the pantographs and their air
	    {"pantograph air 2.55", [](panel &p) { p.wire().pantographAir.SetForTest(2.55, false); }},
	    {"pantograph air 2.7", [](panel &p) { p.wire().pantographAir.SetForTest(2.7, false); }},
	    {"pantograph air 3.55", [](panel &p) { p.wire().pantographAir.SetForTest(3.55, false); }},
	    {"pantograph air 3.7", [](panel &p) { p.wire().pantographAir.SetForTest(3.7, false); }},
	    {"pantograph air above the main pipe", [](panel &p) { p.wire().pantographAir.SetForTest(4.0, false); p.wire().mainPipe.SetPressure(3.9); }},
	    {"pantograph air apart", [](panel &p) { p.wire().pantographAir.ConnectToMainReservoir(false); }},
	    {"pantograph compressor on", [](panel &p) { p.wire().pantographAir.SwitchCompressor(true); }},
	    {"pantograph air with a valve", [](panel &p) { p.wire().pantographAir.config.autoValve = true; }},
	    {"coasting", [](panel &p) { p.m_driver->fOverhead2 = 0.0; }},
	    {"pantographs told down", [](panel &p) { p.m_driver->iOverheadDown = 1; }},
	    {"no pantographs", [](panel &p) { p.wire().EnginePowerSource.CollectorParameters.CollectorsNo = 0; }},
	    {"engine not off the wire", [](panel &p) { p.engine().EnginePowerSource.SourceType = TPowerSource::Accumulator; }},
	    {"pantographs not off the wire", [](panel &p) { p.wire().EnginePowerSource.SourceType = TPowerSource::Accumulator; }},
	    {"no voltage", [](panel &p) { p.engine().pantographCircuit.SetSupplyVoltage(0.0); }},
	    {"voltage at the least", [](panel &p) { p.engine().pantographCircuit.SetSupplyVoltage(2000.0); }},
	    {"voltage just enough", [](panel &p) { p.engine().pantographCircuit.SetSupplyVoltage(2001.0); }},
	    {"wire switched off", [](panel &p) { p.m_voltage = 0.0; }},
	    {"wire above the front pantograph", [](panel &p) { p.m_pantographs[0].hvPowerWire = &p.m_overhead.traction; }},
	    {"wire above the rear pantograph", [](panel &p) { p.m_pantographs[1].hvPowerWire = &p.m_overhead.traction; }},
	    {"one pantograph drawn", [](panel &p) { p.m_wire.object().iAnimType[ANIM_PANTS] = 1; }},
	    {"no vehicle with pantographs", [](panel &p) { p.m_hascarrier = false; }},
	    // the diesel
	    {"engine cold", [](panel &p) { p.engine().diesel.heat.To = 10.f; }},
	    {"engine warm", [](panel &p) { warmUp(p.engine().diesel.heat, 70.f); }},
	    {"water pump running", [](panel &p) { p.engine().WaterPump.is_active = true; }},
	    // the brakes
	    {"valve filling", [](panel &p) { p.cab().brakes.SetHandlePositionSmooth(p.cab().brakes.driverValve->GetPos(bh_FS)); }},
	    {"valve shut off", [](panel &p) { p.cab().brakes.SetHandlePositionSmooth(p.cab().brakes.driverValve->GetPos(bh_NP)); }},
	    {"valve braking", [](panel &p) { p.cab().brakes.SetHandlePositionSmooth(3.4); }},
	    {"no driver's valve", [](panel &p) { p.cab().brakes.config.driverValveType = TBrakeHandle::NoHandle; }},
	    {"valve with a time chamber", [](panel &p) { p.cab().brakes.driverValve->Time = true; }},
	    {"valve with a time chamber, no control pressure asked", [](panel &p) { p.cab().brakes.driverValve->Time = true; p.cab().brakes.config.pipeHighPressure = 0.0; }},
	    {"spring brake on", [](panel &p) { p.cab().brakes.spring.activate = true; }},
	    {"spring brake off", [](panel &p) { p.cab().brakes.spring.activate = false; }},
	};
	return all;
}

// the tests ----------------------------------------------------------------------------------------------------------------------

namespace {

constexpr std::array tractions{traction::electric, traction::multipleUnit, traction::diesel};

scenario_panel::state const &state_named(std::string_view const Name)
{
	auto const &states{scenario_panel::states()};
	auto const found{std::ranges::find(states, Name, &scenario_panel::state::name)};
	REQUIRE(found != states.end());
	return *found;
}

// the train prepared go by go until it is ready, or the driver gives up; the goes alike are told of once
std::string start(std::string const &Title, traction const Kind, std::vector<std::string_view> const &States)
{
	scenario_panel train{Kind, false, true};
	for (auto const name : States)
	{
		state_named(name).set(train);
	}
	auto text{std::format("== {}, {}\n", name_of(Kind), Title)};
	std::string last;
	for (auto go{1}; go <= 40; ++go)
	{
		auto const done{train.prepare()};
		text += done == last ? std::string{} : std::format("{}: {}", go, done);
		last = done;
		if (train.is_ready())
		{
			return text;
		}
		train.elapse(2.0);
	}
	return text + "never ready\n";
}

} // namespace

namespace
{

// the trains of one traction in each of the states, got ready one after another
template <typename Traction_> std::string prepared_in_states(Traction_ const Kind, bool const Isrunning, bool const Isai)
{
	std::string text;
	for (auto const &[name, set] : scenario_panel::states())
	{
		scenario_panel train{Kind, Isrunning, Isai};
		set(train);
		text += std::format("== {}, {}, {}, {}\n{}", name_of(Kind), Isrunning ? "running" : "cold", Isai ? "AI" : "human", name, train.prepare());
	}
	return text;
}

} // namespace

TEST_CASE("the driver prepares a train in each of its states as it did")
{
	std::string text;
	for (auto const kind : tractions)
	{
		for (auto const isrunning : {false, true})
		{
			for (auto const isai : {true, false})
				text += prepared_in_states(kind, isrunning, isai);
		}
	}
	test::check_golden_text("engine_preparation_states", text);
}

TEST_CASE("the driver prepares a train in a few states at once as it did")
{
	std::string text;
	std::mt19937 random{7}; // NOSONAR(cpp:S2245) the same states in every run
	auto const &states{scenario_panel::states()};
	auto const pick{[&random](std::size_t const Count) { return static_cast<std::size_t>(random() % Count); }};
	for (auto run{0}; run < test::runs(300, 200000); ++run)
	{
		auto const kind{tractions[pick(tractions.size())]};
		auto const isrunning{pick(2) == 1};
		auto const isai{pick(4) != 0};
		scenario_panel train{kind, isrunning, isai};
		text += std::format("== {}, {}, {}", name_of(kind), isrunning ? "running" : "cold", isai ? "AI" : "human");
		for (auto left{2 + pick(5)}; left > 0; --left)
		{
			auto const &[name, set]{states[pick(states.size())]};
			set(train);
			text += std::format(", {}", name);
		}
		text += "\n" + train.prepare();
	}
	test::check_golden_text("engine_preparation_mixed", text);
}

TEST_CASE("the driver starts a cold train as it did")
{
	using enum traction;
	std::string text;
	for (auto const kind : tractions)
	{
		text += start("cold", kind, {});
		text += start("converter overloaded", kind, {"converter overloaded"});
		text += start("no converter", kind, {"no converter"});
		text += start("no compressor", kind, {"no compressor", "main pipe at 4.4"});
		text += start("no main reservoir", kind, {"no compressor", "no main reservoir"});
		text += start("rear cab, blowers", kind, {"no direction, rear cab", "front blowers", "rear blowers"});
		text += start("rolling", kind, {"running at 40"});
	}
	text += start("line breaker first", electric, {"line breaker first"});
	text += start("line breaker first, converter overloaded", electric, {"line breaker first", "converter overloaded"});
	text += start("past the end of the wire", electric, {"wire switched off"});
	text += start("under a wire switched off", electric, {"wire switched off", "wire above the front pantograph"});
	text += start("under a wire switched off, the rear pantograph", multipleUnit, {"wire switched off", "wire above the rear pantograph", "direction back"});
	text += start("no vehicle with pantographs", electric, {"wire switched off", "wire above the front pantograph", "no vehicle with pantographs"});
	text += start("pantograph air with a valve", multipleUnit, {"pantograph air with a valve"});
	text += start("devices dead", electric, {"devices dead"});
	text += start("engine warm", diesel, {"engine warm"});
	text += start("SN61", diesel, {"SN61", "engine warm"});
	test::check_golden_text("engine_preparation_starts", text);
}

TEST_CASE("the driver who gets a standing train with the engine on finds the direction, though told to wait")
{
	for (auto const cab : {1, -1})
	{
		CAPTURE(cab);
		scenario_panel train{traction::multipleUnit, true, true};
		train.stand(true, cab);

		train.prepare();

		CHECK(train.direction() == cab);
		CHECK(train.calls() == (cab > 0 ? "mastercontrollersetreverserunlock, directionforward" : "mastercontrollersetreverserunlock, directionbackward"));
	}
}

TEST_CASE("on the genset it has taken the driver lowers the pantographs, and leaves them to a player who has taken over")
{
	scenario_panel driven{traction::electric, true, true};
	CHECK(driven.pantographs_on_genset() == "rearpantographvalveoff");
	scenario_panel played{traction::electric, true, false};
	CHECK(played.pantographs_on_genset().empty());
}

TEST_CASE("the driver who gets a standing train with the engine off leaves everything alone while told to wait")
{
	scenario_panel train{traction::multipleUnit, false, true};
	train.stand(false, 1);

	train.prepare();

	CHECK(train.direction() == 0);
	CHECK(train.calls().empty());
}
