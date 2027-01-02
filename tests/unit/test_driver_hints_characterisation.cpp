#include "stdafx.h"
#include "doctest.h"

#include "consist.h"
#include "physics/brakes.h"
#include "simulation/simulationsnapshotmover.h"
#include "utilities/Globals.h"
#include "vehicle.h"
#include "vehicle/Driver.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <format>
#include <fstream>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

// characterisation of what the driver's hints do (TController::cue_action(), application/driverhints.cpp): for every
// driver_hint, what the AI does with the vehicles, which other hints it takes back, the parameter it is kept with, and in
// which states of the train it counts as done. the whole of it goes as text into data/driver_hints.txt; a difference fails
// the test. EU07_UNIT_TESTS_UPDATE_GOLDEN=1 writes the file anew.
//
// the vehicles are the game's own physics. the rest of the driver (vehicle/ai/) and the vehicles of the scenery
// (vehicle/dynamic/) aren't linked here: the few operations of theirs the hints call are stood in for below, and note the call

namespace {

namespace snapshot = simulation::snapshot;
using test::definition;

constexpr std::array hintNames{
#define DRIVER_HINT_DEF(a, b) std::string_view{#a},
#include "application/driverhints_def.h" // NOSONAR(cpp:S954) the list of the hints, expanded in place by DRIVER_HINT_DEF
#undef DRIVER_HINT_DEF
};

std::string_view nameOf(driver_hint const hint) {
	return hintNames[static_cast<std::size_t>(hint)];
}

// a value of a snapshot, short enough to be the same whatever the compiler
std::string rounded(std::string const &value) {
	char *end{nullptr};
	auto const number{std::strtod(value.c_str(), &end)};
	return end != value.c_str() && *end == '\0' ? std::format("{:.5g}", number + 0.0) : value;
}

void put(physics::Vehicle &vehicle, std::string_view const key, auto const value) {
	snapshot::record entry{"vehicle", vehicle.Name};
	entry.set(key, value);
	snapshot::apply_mover(vehicle, entry);
}

struct trainSetup {
	std::string name;
	std::vector<definition> vehicles;
	std::size_t controlling{0};
	std::size_t pantographs{0};
};

} // namespace

// the bench the hints are run on. TController lets a class of this name (a panel of the game, not linked here) at its state
class scenario_panel {
public:
	explicit scenario_panel(trainSetup const &setup);
	~scenario_panel() { current = nullptr; }
	scenario_panel(scenario_panel const &) = delete;
	scenario_panel &operator=(scenario_panel const &) = delete;

	struct state {
		std::string name;
		std::function<void(scenario_panel &)> set;
	};
	// what the state of the train is changed by, one at a time, from the state base() puts it in
	static std::vector<state> const &states();

	// everything the hints look at, set to "off" or "on"; whatever states() change is put back by it
	void base(bool isOn);
	// what the cue of the hint does: calls and changes, then the parameter of the hint left waiting, or "done"
	std::string effects(driver_hint hint, float parameter, bool isAi);
	// the other hints the cue takes back
	std::string takenBack(driver_hint hint, float parameter);
	bool isDone(driver_hint hint, float parameter);

	using keptHint = std::tuple<driver_hint, TController::hintpredicate, float>;
	std::vector<keptHint> keep(driver_hint hint, float parameter);

	void note(std::string const &call) { calls += call + ' '; }
	std::string name(TDynamicObject const *object) const;
	TDynamicObject *object(std::size_t const index) { return reinterpret_cast<TDynamicObject *>(objects[index].data()); } // NOSONAR see objects
	std::size_t size() const { return objects.size(); }
	void cue(driver_hint const hint, float const parameter) { driver->cue_action(hint, parameter); }
	std::size_t waiting() const { return driver->m_hints.size(); }
	float parameterWaiting() const { return std::get<float>(driver->m_hints.front()); }
	void update() { driver->update_hints(); }
	void brakedByConsist(bool const isBraked) { driver->IsConsistBraked = isBraked; }
	void holdByPushedConsist(bool const isBraked, DriverOrder const order) {
		driver->isPushedConsistBraked = isBraked;
		driver->OrderPos = 0;
		driver->OrderCurrentSet(order);
	}

	// the stand-ins for the operations of the driver, which are private to it
	bool brakeStep(std::string const &call);
	void moveBrakeHandle(TController &controller, double const change) const { controller.BrakeCtrlPosition += change; }

	static inline scenario_panel *current{nullptr}; // the one the stand-ins below work for

	// what the stand-ins for the vehicles of the scenery answer
	bool connected() const { return isConnected; }
	bool showsPc1() const { return isPc1; }
	bool showsPc2() const { return isPc2; }
	bool showsPc5() const { return isPc5; }
	bool isLit(TDynamicObject const *vehicle, VehicleEnd end, int pattern) const;

private:
	void baseVehicle(physics::Vehicle &vehicle, bool isOn) const;
	void baseDriver(bool isOn);
	std::map<std::string, std::string, std::less<>> capture();
	physics::Vehicle &front() { return *driver->pVehicles[VehicleEnd::front]->physics; }

	test::consist train;
	std::vector<physics::Vehicle *> vehicles;
	// the vehicles of the scenery, of which the hints take only the physics: storage never constructed, as in test::consist
	std::vector<std::vector<std::byte>> objects;
	std::unique_ptr<TController> driver;
	std::string calls;
	int brakeSteps{0}; // how many more steps of the brakes work
	bool isConnected{false};
	bool isPc1{false};
	bool isPc2{false};
	bool isPc5{false};
	std::map<std::pair<std::string, int>, int> lamps; // the pattern lit at the end of a vehicle
};

using bench = scenario_panel;

// the driver without the simulation around it ------------------------------------------------------------------------

Mtable::TTrainParameters::TTrainParameters(std::string const &NewTrainName) : TrainName(NewTrainName) {}

TController::TController(bool AI, TDynamicObject *NewControll, bool, bool) : aiControlled(AI), pVehicle(NewControll) {}
TController::~TController() = default;

bool TController::is_emu() const {
	return mvControlling->TrainType() == train_type::emu;
}

bool TController::CheckVehicles(DriverOrders) { // NOSONAR(cpp:S5817) signature from vehicle/Driver.h
	bench::current->note("CheckVehicles");
	return true;
}

void TController::ZeroSpeed(bool const Enforce) {
	bench::current->note(std::format("ZeroSpeed({})", Enforce));
	mvControlling->SetMainCtrlPos(0);
	mvControlling->SetScndCtrlPos(0);
}

bool TController::DecSpeed(bool force) {
	bench::current->note(std::format("DecSpeed({})", force));
	put(*mvControlling, "ft", 0.5 * mvControlling->Ft());
	return true;
}

bool TController::IncSpeed() {
	bench::current->note("IncSpeed");
	put(*mvControlling, "ft", mvControlling->Ft() + 10.0);
	return true;
}

bool TController::IncBrake() {
	put(*mvControlling, "fb", mvControlling->Fb() + 200.0);
	return bench::current->brakeStep("IncBrake");
}

bool TController::DecBrake() { // NOSONAR(cpp:S5817) signature from vehicle/Driver.h
	return bench::current->brakeStep("DecBrake");
}

bool TController::BrakeLevelAdd(double b) {
	bench::current->moveBrakeHandle(*this, b);
	return bench::current->brakeStep(std::format("BrakeLevelAdd({})", b));
}

void TController::BrakeLevelSet(double b) { // NOSONAR(cpp:S5817) signature from vehicle/Driver.h
	bench::current->note(std::format("BrakeLevelSet({})", b));
}

void TController::LapBrake() { // NOSONAR(cpp:S5817) signature from vehicle/Driver.h
	bench::current->note("LapBrake");
}

void TController::ZeroLocalBrake() { // NOSONAR(cpp:S5817) signature from vehicle/Driver.h
	bench::current->note("ZeroLocalBrake");
}

void TController::DirectionChange() { // NOSONAR(cpp:S5817) signature from vehicle/Driver.h
	bench::current->note("DirectionChange");
}

void TController::ZeroDirection() { // NOSONAR(cpp:S5817) signature from vehicle/Driver.h
	bench::current->note("ZeroDirection");
}

int TController::OrderDirectionChange(int newdir, physics::Vehicle *Vehicle) { // NOSONAR(cpp:S5817) signature from vehicle/Driver.h
	bench::current->note(std::format("OrderDirectionChange({},{})", newdir, Vehicle->Name));
	return 0;
}

void TController::Lights(int head, int rear) { // NOSONAR(cpp:S5817) signature from vehicle/Driver.h
	bench::current->note(std::format("Lights({},{})", head, rear));
}

// the vehicles of the scenery, stood in for --------------------------------------------------------------------------

// the vehicles behind the first one, and none in front of it, whatever couples them
TDynamicObject *TDynamicObject::Next(CouplingSet couplings) const {
	auto &train{*bench::current};
	train.note(std::format("Next({},{})", train.name(this), couplings.Bits()));
	for (std::size_t index{0}; index + 1 < train.size(); ++index) {
		if (train.object(index) == this) {
			return train.object(index + 1);
		}
	}
	return nullptr;
}

TDynamicObject *TDynamicObject::Prev(CouplingSet) const { // NOSONAR(cpp:S5817) signature from vehicle/DynObj.h
	return nullptr;
}

TDynamicObject *TDynamicObject::Neighbour(int &dir, CouplingSet const couplings) {
	auto const ahead = dir == iDirection;
	auto *const neighbour = ahead ? Next(couplings) : Prev(couplings);
	if (neighbour != nullptr) {
		dir = ahead ? neighbour->iDirection : 1 - neighbour->iDirection;
	}
	return neighbour;
}

bool TDynamicObject::is_connected(TDynamicObject const *Vehicle, CouplingSet const couplings) const {
	bench::current->note(std::format("is_connected({},{},{})", bench::current->name(this), bench::current->name(Vehicle), couplings.Bits()));
	return bench::current->connected();
}

bool TDynamicObject::attach_coupler_adapter(VehicleEnd const Side, bool const Enforce) { // NOSONAR(cpp:S5817) signature from vehicle/DynObj.h
	bench::current->note(std::format("attach_coupler_adapter({},{},{})", bench::current->name(this), NumberOf(Side), Enforce));
	return true;
}

bool TDynamicObject::remove_coupler_adapter(VehicleEnd const Side) { // NOSONAR(cpp:S5817) signature from vehicle/DynObj.h
	bench::current->note(std::format("remove_coupler_adapter({},{})", bench::current->name(this), NumberOf(Side)));
	return true;
}

void TDynamicObject::RaLightsSet(int head, int rear) { // NOSONAR(cpp:S5817) signature from vehicle/DynObj.h
	bench::current->note(std::format("RaLightsSet({},{},{})", bench::current->name(this), head, rear));
}

// the first vehicle shows the signals of the head of the train, the last one those of its end
bool TDynamicObject::has_signal_pc1_on() const {
	return bench::current->showsPc1() && bench::current->object(0) == this;
}

bool TDynamicObject::has_signal_pc2_on() const {
	return bench::current->showsPc2() && bench::current->object(0) == this;
}

bool TDynamicObject::has_signal_pc5_on() const {
	return bench::current->showsPc5() && bench::current->object(bench::current->size() - 1) == this;
}

bool TDynamicObject::has_signal_on(VehicleEnd const Side, int const Pattern) const {
	return bench::current->isLit(this, Side, Pattern);
}

// the bench ----------------------------------------------------------------------------------------------------------

scenario_panel::scenario_panel(trainSetup const &setup) {
	current = this;
	for (auto const &vehicleDefinition : setup.vehicles) {
		auto &physics{train.add(vehicleDefinition, vehicles.empty() ? 1 : 0).physics()};
		physics.Name = std::format("v{}", vehicles.size());
		vehicles.emplace_back(&physics);
		objects.emplace_back(sizeof(TDynamicObject)); // zeroed
		object(objects.size() - 1)->physics = &physics;
	}
	driver = std::make_unique<TController>(false, object(0), true);
	driver->occupied = vehicles[0];
	driver->mvControlling = vehicles[setup.controlling];
	driver->pantographUnit = vehicles[setup.pantographs];
	driver->pVehicles[VehicleEnd::front] = object(0);
	driver->pVehicles[VehicleEnd::rear] = object(objects.size() - 1);
}

std::string scenario_panel::name(TDynamicObject const *object) const {
	return object->physics->Name;
}

bool scenario_panel::isLit(TDynamicObject const *vehicle, VehicleEnd const end, int const pattern) const {
	auto const lamp{lamps.find({name(vehicle), NumberOf(end)})};
	return lamp != lamps.end() && lamp->second == pattern;
}

bool scenario_panel::brakeStep(std::string const &call) {
	note(call);
	if (brakeSteps == 0) {
		return false;
	}
	--brakeSteps;
	return true;
}

void scenario_panel::baseVehicle(physics::Vehicle &vehicle, bool const isOn) const {
	auto const device{[isOn](physics::basic_device &switched) {
		switched.start_type = start_t::manual;
		switched.is_enabled = isOn;
		switched.is_disabled = false == isOn;
		switched.is_active = isOn;
	}};
	device(vehicle.OilPump);
	device(vehicle.FuelPump);
	device(vehicle.WaterPump);
	device(vehicle.CompartmentLights);
	device(vehicle.MotorBlowers[VehicleEnd::front]);
	device(vehicle.MotorBlowers[VehicleEnd::rear]);
	vehicle.WaterPump.breaker = isOn;
	vehicle.WaterHeater.is_enabled = isOn;
	vehicle.WaterHeater.breaker = isOn;
	vehicle.diesel.heat.auxiliary_water_circuit = true;
	vehicle.WaterCircuitsLinkSwitch(isOn, range_t::local);

	vehicle.lowVoltage.config.batteryStart = start_t::manual;
	vehicle.lowVoltage.SetBatteryOnForTest(isOn);
	vehicle.lowVoltage.Set24vAvailableForTest(isOn);
	vehicle.lowVoltage.Set110vAvailableForTest(isOn);
	vehicle.AutomaticCabActivation = false;
	vehicle.SetRadio(isOn);
	vehicle.SetRadioFuse(isOn);
	vehicle.converter.config.overloadRelayStart = start_t::manual;
	vehicle.converter.config.start = start_t::manual;
	vehicle.protection.config.groundStart = start_t::manual;
	vehicle.FuseFlag = false == isOn;
	vehicle.lineContactors.config.interlock = line_contactors_interlock::none;

	vehicle.pantographAir.ConnectToMainReservoir(isOn);
	vehicle.pantographAir.SetForTest(isOn ? 5.0 : 2.0, false);
	vehicle.pantographAir.SwitchCompressor(isOn);
	vehicle.pantographAir.valve.is_active = isOn;
	vehicle.pantographs[VehicleEnd::front].valve.is_active = isOn;
	vehicle.pantographs[VehicleEnd::rear].valve.is_active = isOn;
	vehicle.air.config.mainReservoirVolume = 1000.0;

	vehicle.brakes.spring.activate = isOn;
	vehicle.brakes.config.localKind = TLocalBrake::ManualBrake;
	vehicle.brakes.config.hasHandBrake = true;
	vehicle.brakes.config.antiSlipType = 1;
	vehicle.brakes.config.pipeHighPressure = 50.0;
	vehicle.brakes.pipeLock.unlockHandlePosition = -1.0;
	vehicle.brakes.driverValve->Time = false;
	vehicle.brakes.distributor->Releaser(isOn ? 1 : 0);
	vehicle.brakes.distributor->SetBrakeStatus(isOn ? b_rls : 0);

	vehicle.EIMCtrlType = 0;
	vehicle.SetEimicReal(0.0);
	vehicle.ShuntMode = false;
	vehicle.Sand = 100.0;
	vehicle.Vel = 0.0;
	vehicle.SetWarningSignal(isOn ? 1 : 0);
	vehicle.trainHeating.Allow(isOn);

	vehicle.Doors.open_control = control_t::passenger;
	vehicle.Doors.has_lock = true;
	vehicle.Doors.lock_enabled = isOn;
	vehicle.Doors.has_warning = true;
	vehicle.Doors.has_autowarning = false;
	vehicle.Doors.step_enabled = isOn;
	for (auto const end : VehicleEnds) {
		vehicle.Couplers[end].CouplerType = isOn ? TCouplerType::Automatic : TCouplerType::Screw;
		vehicle.Couplers[end].adapter_type = TCouplerType::NoCoupler;
	}

	auto const notch{std::min(isOn ? 0 : 3, vehicle.MainCtrlPosNo)};
	for (auto &position : vehicle.RList) {
		position.Mn = 0;
		position.Bn = 2;
	}
	vehicle.RList[0].Bn = 1;
	vehicle.RList[4].Mn = 2;

	snapshot::record entry{"vehicle", vehicle.Name};
	entry.set("mains", isOn).set("converter", isOn).set("converterallow", isOn).set("converterallowlocal", false).set("convovld", false == isOn).set("groundrelay", isOn);
	entry.set("compressorallow", isOn).set("mainctrl", notch).set("scndctrl", isOn ? 0 : 1).set("diractive", 1).set("dirabsolute", 1);
	entry.set("caboccupied", 1).set("cabactive", isOn ? 1 : 0).set("cabmaster", isOn).set("departuresignal", isOn).set("sanddose", isOn).set("slipping", true);
	entry.set("ft", isOn ? 20.0 : 60000.0).set("fb", isOn ? 0.0 : 400.0).set("scndpipe", isOn ? 5.0 : 3.0).set("manualbrake", isOn ? ManualBrakePosNo : 0);
	entry.set("localbrake", isOn ? 0.0 : 0.5).set("brakectrlf", isOn ? vehicle.brakes.driverValve->GetPos(bh_RP) : 2.5);
	entry.set("door0in", isOn ? 1 : 0).set("door1in", isOn ? 1 : 0);
	// the vigilance device and the cab signalling: nothing to acknowledge, or both blinking
	entry.set("security", isOn ? "0,0,0,0,0,0,1,0,0,1,0,0,1" : "999,1,0,0,1,0,1,0,0,1,0,0,1");
	snapshot::apply_mover(vehicle, entry);
}

void scenario_panel::baseDriver(bool const isOn) {
	Global.fLuminance = isOn ? 1.0 : 0.1;
	Global.AITrainman = false;
	brakeSteps = isOn ? 0 : 3;
	isConnected = false;
	isPc1 = isOn;
	isPc2 = isOn;
	isPc5 = isOn;
	lamps.clear();
	if (isOn) {
		lamps[{"v0", 0}] = light::headlight_right;
		lamps[{vehicles.back()->Name, 1}] = light::headlight_left;
	}

	auto &controller{*driver};
	controller.aiControlled = false;
	controller.m_hints.clear();
	controller.iRadioChannel = isOn ? 5 : 1;
	controller.IsAnyConverterEnabled = isOn;
	controller.IsAnyConverterExplicitlyEnabled = isOn;
	controller.IsAnyLineBreakerOpen = false == isOn;
	controller.IsAnyLineBreakerClosed = isOn;
	controller.IsAnyCompressorEnabled = isOn;
	controller.IsAnyCompressorExplicitlyEnabled = isOn;
	controller.AccDesired = 1.0;
	controller.AbsAccS = 0.0;
	controller.Ready = true;
	controller.fReady = isOn ? 0.1 : 1.0;
	controller.OrderPos = 0;
	controller.OrderList[0] = DriverOrder::disconnect;
	controller.IsHeatingTemperatureTooLow = false == isOn;
	controller.IsConsistCharged = isOn;
	controller.IsConsistBraked = isOn;
	controller.ExchangeTime = isOn ? 0.f : 5.f;
	controller.IsAtPassengerStop = false == isOn;
	controller.BrakeCtrlPosition = isOn ? -1.0 : 2.0;
	controller.BrakeSystem = TBrakeSystem::Individual;
	controller.ForcePNBrake = false;
	controller.fBrakeTime = 0.0;
	controller.iDirection = 1;
	controller.iDirectionOrder = isOn ? 1 : -1;
	controller.fWarningDuration = 0.0;
	controller.ConsistShade = 1.0;
	for (auto const side : {VehicleSide::left, VehicleSide::right}) {
		controller.IsAnyDoorOpen[side] = isOn;
		controller.IsAnyDoorPermitActive[side] = isOn;
	}
}

void scenario_panel::base(bool const isOn) {
	for (auto *vehicle : vehicles) {
		baseVehicle(*vehicle, isOn);
	}
	baseDriver(isOn);
}

std::vector<scenario_panel::state> const &scenario_panel::states() {
	using controller = TController;
	// a state of the driver, and one of a vehicle it drives
	auto const own{[](std::string name, auto const set) { return state{std::move(name), [set](scenario_panel &panel) { set(*panel.driver); }}; }};
	auto const cab{[](std::string name, auto const set) { return state{"occupied." + std::move(name), [set](scenario_panel &panel) { set(*panel.driver->occupied); }}; }};
	auto const engine{[](std::string name, auto const set) { return state{"controlled." + std::move(name), [set](scenario_panel &panel) { set(*panel.driver->mvControlling); }}; }};
	auto const wire{[](std::string name, auto const set) { return state{"pantographs." + std::move(name), [set](scenario_panel &panel) { set(*panel.driver->pantographUnit); }}; }};
	using vehicle = physics::Vehicle;
	constexpr auto automatic{start_t::automatic};
	// a device allowed to run or not, told to stop or not, running or not
	auto const device{[](physics::basic_device &switched, bool const isEnabled, bool const isDisabled, bool const isActive) {
		switched.is_enabled = isEnabled;
		switched.is_disabled = isDisabled;
		switched.is_active = isActive;
	}};

	static std::vector<state> const all{
	    {"nothing", [](scenario_panel &) { /* the base alone */ }},
	    // the low voltage, the cab, the radio
	    cab("battery automatic", [](vehicle &v) { v.lowVoltage.config.batteryStart = automatic; }),
	    cab("24v on", [](vehicle &v) { v.lowVoltage.Set24vAvailableForTest(true); }),
	    cab("24v off", [](vehicle &v) { v.lowVoltage.Set24vAvailableForTest(false); }),
	    cab("cab automatic", [](vehicle &v) { v.AutomaticCabActivation = true; }),
	    cab("master, cab 0", [](vehicle &v) { put(v, "cabmaster", true); put(v, "cabactive", 0); }),
	    cab("master, cab 1", [](vehicle &v) { put(v, "cabmaster", true); put(v, "cabactive", 1); }),
	    cab("no master, cab 0", [](vehicle &v) { put(v, "cabmaster", false); put(v, "cabactive", 0); }),
	    cab("no master, cab 1", [](vehicle &v) { put(v, "cabmaster", false); put(v, "cabactive", 1); }),
	    cab("radio on", [](vehicle &v) { v.SetRadio(true); }),
	    cab("radio off", [](vehicle &v) { v.SetRadio(false); }),
	    cab("radio fuse on", [](vehicle &v) { v.SetRadioFuse(true); }),
	    cab("radio fuse off", [](vehicle &v) { v.SetRadioFuse(false); }),
	    own("channel 5", [](controller &c) { c.iRadioChannel = 5; }),
	    own("channel 7", [](controller &c) { c.iRadioChannel = 7; }),
	    // the pumps of the oil and the fuel, the line breakers
	    cab("oil pump automatic", [](vehicle &v) { v.OilPump.start_type = automatic; }),
	    cab("oil pump enabled", [device](vehicle &v) { put(v, "mains", false); device(v.OilPump, true, false, false); }),
	    cab("oil pump active", [device](vehicle &v) { put(v, "mains", false); device(v.OilPump, false, false, true); }),
	    cab("oil pump off", [device](vehicle &v) { put(v, "mains", false); device(v.OilPump, false, true, false); }),
	    cab("mains on", [](vehicle &v) { put(v, "mains", true); }),
	    cab("mains off", [](vehicle &v) { put(v, "mains", false); }),
	    engine("mains on", [](vehicle &v) { put(v, "mains", true); }),
	    engine("mains off", [](vehicle &v) { put(v, "mains", false); }),
	    own("every line breaker open", [](controller &c) { c.IsAnyLineBreakerOpen = true; c.IsAnyLineBreakerClosed = false; }),
	    own("every line breaker closed", [](controller &c) { c.IsAnyLineBreakerOpen = false; c.IsAnyLineBreakerClosed = true; }),
	    cab("fuel pump automatic", [](vehicle &v) { v.FuelPump.start_type = automatic; }),
	    cab("fuel pump enabled", [device](vehicle &v) { device(v.FuelPump, true, false, false); }),
	    cab("fuel pump active", [device](vehicle &v) { device(v.FuelPump, false, false, true); }),
	    cab("fuel pump off", [device](vehicle &v) { device(v.FuelPump, false, true, false); }),
	    // the pantographs
	    wire("air from the main reservoir", [](vehicle &v) { v.pantographAir.ConnectToMainReservoir(true); }),
	    wire("own air", [](vehicle &v) { v.pantographAir.ConnectToMainReservoir(false); }),
	    wire("compressor on", [](vehicle &v) { v.pantographAir.SwitchCompressor(true); }),
	    wire("compressor off", [](vehicle &v) { v.pantographAir.SwitchCompressor(false); }),
	    wire("valve on", [](vehicle &v) { v.pantographAir.valve.is_active = true; }),
	    wire("valve off", [](vehicle &v) { v.pantographAir.valve.is_active = false; }),
	    wire("front valve on", [](vehicle &v) { v.pantographs[VehicleEnd::front].valve.is_active = true; }),
	    wire("front valve off", [](vehicle &v) { v.pantographs[VehicleEnd::front].valve.is_active = false; }),
	    wire("rear valve on", [](vehicle &v) { v.pantographs[VehicleEnd::rear].valve.is_active = true; }),
	    wire("rear valve off", [](vehicle &v) { v.pantographs[VehicleEnd::rear].valve.is_active = false; }),
	    cab("4 km/h", [](vehicle &v) { v.Vel = 4.0; }),
	    cab("60 km/h", [](vehicle &v) { v.Vel = 60.0; }),
	    wire("air 2.5", [](vehicle &v) { v.pantographAir.SetForTest(2.5, false); }),
	    wire("air 2.7", [](vehicle &v) { v.pantographAir.SetForTest(2.7, false); }),
	    wire("air 4.3", [](vehicle &v) { v.pantographAir.SetForTest(4.3, false); }),
	    wire("air 4.3, locked", [](vehicle &v) { v.pantographAir.SetForTest(4.3, false); put(v, "pantlock", true); }),
	    wire("air 4.7, locked", [](vehicle &v) { v.pantographAir.SetForTest(4.7, false); put(v, "pantlock", true); }),
	    // the converter, the compressor, the relays, the blowers
	    own("a converter on", [](controller &c) { c.IsAnyConverterEnabled = true; }),
	    own("no converter on", [](controller &c) { c.IsAnyConverterEnabled = false; }),
	    own("a converter switched on", [](controller &c) { c.IsAnyConverterExplicitlyEnabled = true; }),
	    own("no converter switched on", [](controller &c) { c.IsAnyConverterExplicitlyEnabled = false; }),
	    own("a compressor on", [](controller &c) { c.IsAnyCompressorEnabled = true; }),
	    own("no compressor on", [](controller &c) { c.IsAnyCompressorEnabled = false; }),
	    own("a compressor switched on", [](controller &c) { c.IsAnyCompressorExplicitlyEnabled = true; }),
	    own("no compressor switched on", [](controller &c) { c.IsAnyCompressorExplicitlyEnabled = false; }),
	    cab("converter relay automatic", [](vehicle &v) { v.converter.config.overloadRelayStart = automatic; }),
	    cab("converter overloaded", [](vehicle &v) { put(v, "convovld", true); }),
	    cab("converter not overloaded", [](vehicle &v) { put(v, "convovld", false); }),
	    cab("ground relay automatic", [](vehicle &v) { v.protection.config.groundStart = automatic; }),
	    cab("ground relay holds", [](vehicle &v) { put(v, "groundrelay", true); }),
	    cab("ground relay dropped", [](vehicle &v) { put(v, "groundrelay", false); }),
	    cab("fuse blown", [](vehicle &v) { v.FuseFlag = true; }),
	    cab("fuse whole", [](vehicle &v) { v.FuseFlag = false; }),
	    cab("front blowers automatic", [](vehicle &v) { v.MotorBlowers[VehicleEnd::front].start_type = automatic; }),
	    cab("front blowers on", [device](vehicle &v) { device(v.MotorBlowers[VehicleEnd::front], true, false, false); }),
	    cab("front blowers on and off", [device](vehicle &v) { device(v.MotorBlowers[VehicleEnd::front], true, true, false); }),
	    cab("front blowers neither", [device](vehicle &v) { device(v.MotorBlowers[VehicleEnd::front], false, false, false); }),
	    cab("rear blowers automatic", [](vehicle &v) { v.MotorBlowers[VehicleEnd::rear].start_type = automatic; }),
	    cab("rear blowers on", [device](vehicle &v) { device(v.MotorBlowers[VehicleEnd::rear], true, false, false); }),
	    cab("rear blowers on and off", [device](vehicle &v) { device(v.MotorBlowers[VehicleEnd::rear], true, true, false); }),
	    cab("rear blowers neither", [device](vehicle &v) { device(v.MotorBlowers[VehicleEnd::rear], false, false, false); }),
	    // the brakes held by hand
	    cab("spring brake on", [](vehicle &v) { v.brakes.spring.activate = true; }),
	    cab("spring brake off", [](vehicle &v) { v.brakes.spring.activate = false; }),
	    cab("no manual brake", [](vehicle &v) { v.brakes.config.localKind = TLocalBrake::PneumaticBrake; }),
	    cab("no hand brake", [](vehicle &v) { v.brakes.config.hasHandBrake = false; }),
	    cab("hand brake 0", [](vehicle &v) { v.brakes.SetHandBrakePosition(0); }),
	    cab("hand brake 7", [](vehicle &v) { v.brakes.SetHandBrakePosition(7); }),
	    cab("hand brake 20", [](vehicle &v) { v.brakes.SetHandBrakePosition(ManualBrakePosNo); }),
	    // the controllers and the force
	    engine("notch 0, motors", [](vehicle &v) { v.SetMainCtrlPos(0); v.RList[0].Mn = 1; }),
	    engine("notch 1, series", [](vehicle &v) { v.SetMainCtrlPos(1); v.RList[1].Bn = 1; }),
	    engine("notch 1, parallel", [](vehicle &v) { v.SetMainCtrlPos(1); v.RList[1].Bn = 2; }),
	    engine("top notch, field 0", [](vehicle &v) { v.SetMainCtrlPos(v.MainCtrlPosNo); v.SetScndCtrlPos(0); }),
	    engine("top notch, top field", [](vehicle &v) { v.SetMainCtrlPos(v.MainCtrlPosNo); v.SetScndCtrlPos(v.ScndCtrlPosNo()); }),
	    engine("notch 0, field 1", [](vehicle &v) { v.SetMainCtrlPos(0); v.SetScndCtrlPos(1); }),
	    engine("notch 0, field 0", [](vehicle &v) { v.SetMainCtrlPos(0); v.SetScndCtrlPos(0); }),
	    engine("force 0", [](vehicle &v) { put(v, "ft", 0.0); }),
	    engine("force -40", [](vehicle &v) { put(v, "ft", -40.0); }),
	    own("no acceleration", [](controller &c) { c.AccDesired = EU07_AI_NOACCELERATION; }),
	    own("not ready", [](controller &c) { c.Ready = false; }),
	    {"not ready, shunt mode", [](scenario_panel &p) { p.driver->Ready = false; p.driver->occupied->ShuntMode = true; }},
	    own("accelerating enough", [](controller &c) { c.AbsAccS = 0.96; }),
	    {"joint controller 0.9", [](scenario_panel &p) { p.driver->occupied->EIMCtrlType = 1; p.driver->mvControlling->SetEimicReal(0.9); }},
	    {"joint controller 1", [](scenario_panel &p) { p.driver->occupied->EIMCtrlType = 1; p.driver->mvControlling->SetEimicReal(1.0); }},
	    own("train run", [](controller &c) { c.OrderList[0] = DriverOrder::obeyTrain; }),
	    // the water of the engine, what is waited for
	    engine("water pump automatic", [](vehicle &v) { v.WaterPump.start_type = automatic; }),
	    engine("water pump enabled", [device](vehicle &v) { device(v.WaterPump, true, false, false); }),
	    engine("water pump enabled and disabled", [device](vehicle &v) { device(v.WaterPump, true, true, false); }),
	    engine("water pump active", [device](vehicle &v) { device(v.WaterPump, false, true, true); }),
	    engine("water pump off", [device](vehicle &v) { device(v.WaterPump, false, false, false); }),
	    engine("water pump breaker on", [](vehicle &v) { v.WaterPump.breaker = true; }),
	    engine("water pump breaker off", [](vehicle &v) { v.WaterPump.breaker = false; }),
	    engine("water heater on", [](vehicle &v) { v.WaterHeater.is_enabled = true; }),
	    engine("water heater off", [](vehicle &v) { v.WaterHeater.is_enabled = false; }),
	    engine("water heater breaker on", [](vehicle &v) { v.WaterHeater.breaker = true; }),
	    engine("water heater breaker off", [](vehicle &v) { v.WaterHeater.breaker = false; }),
	    engine("one water circuit", [](vehicle &v) { v.diesel.heat.auxiliary_water_circuit = false; }),
	    engine("water circuits linked", [](vehicle &v) { v.WaterCircuitsLinkSwitch(true, range_t::local); }),
	    engine("water circuits apart", [](vehicle &v) { v.WaterCircuitsLinkSwitch(false, range_t::local); }),
	    own("engine cold", [](controller &c) { c.IsHeatingTemperatureTooLow = true; }),
	    own("engine warm", [](controller &c) { c.IsHeatingTemperatureTooLow = false; }),
	    engine("main pipe 4.4", [](vehicle &v) { v.mainPipe.SetPressure(4.4); }),
	    engine("main pipe 4.6", [](vehicle &v) { v.mainPipe.SetPressure(4.6); }),
	    engine("no main reservoir", [](vehicle &v) { v.air.config.mainReservoirVolume = 0.0; }),
	    own("brakes charged", [](controller &c) { c.IsConsistCharged = true; }),
	    own("brakes not charged", [](controller &c) { c.IsConsistCharged = false; }),
	    own("load exchanged", [](controller &c) { c.ExchangeTime = 0.f; }),
	    own("load exchange going on", [](controller &c) { c.ExchangeTime = 0.5f; }),
	    own("at a stop", [](controller &c) { c.IsAtPassengerStop = true; }),
	    own("not at a stop", [](controller &c) { c.IsAtPassengerStop = false; }),
	    // the train brake and the independent brake
	    cab("no pipe lock", [](vehicle &v) { v.brakes.pipeLock.unlockHandlePosition = -3.0; }),
	    own("handle -1", [](controller &c) { c.BrakeCtrlPosition = -1.0; }),
	    own("handle 0", [](controller &c) { c.BrakeCtrlPosition = 0.0; }),
	    cab("handle running", [](vehicle &v) { v.brakes.SetHandlePositionSmooth(v.brakes.driverValve->GetPos(bh_RP) + 0.1); }),
	    cab("handle almost running", [](vehicle &v) { v.brakes.SetHandlePositionSmooth(v.brakes.driverValve->GetPos(bh_RP) + 0.3); }),
	    cab("handle emergency", [](vehicle &v) { v.brakes.SetHandlePositionSmooth(v.brakes.driverValve->GetPos(bh_EB)); }),
	    cab("time chamber full", [](vehicle &v) { v.brakes.SetHandlePositionSmooth(2.5); v.brakes.driverValve->Time = true; v.brakes.config.pipeHighPressure = -1.0; }),
	    cab("time chamber not full", [](vehicle &v) { v.brakes.SetHandlePositionSmooth(2.5); v.brakes.driverValve->Time = true; }),
	    cab("full, no time chamber", [](vehicle &v) { v.brakes.SetHandlePositionSmooth(2.5); v.brakes.config.pipeHighPressure = -1.0; }),
	    own("braked", [](controller &c) { c.IsConsistBraked = true; }),
	    own("not braked", [](controller &c) { c.IsConsistBraked = false; }),
	    engine("braking force 0", [](vehicle &v) { put(v, "fb", 0.0); }),
	    engine("braking force -9", [](vehicle &v) { put(v, "fb", -9.0); }),
	    {"released, not ready", [](scenario_panel &p) { p.driver->fReady = 0.1; p.driver->Ready = false; }},
	    {"released, ready, running", [](scenario_panel &p) { p.driver->fReady = 0.1; p.driver->occupied->brakes.SetHandlePositionSmooth(p.driver->occupied->brakes.driverValve->GetPos(bh_RP)); }},
	    own("braked 0.4", [](controller &c) { c.fReady = 0.4; }),
	    cab("independent brake 0", [](vehicle &v) { v.brakes.SetIndependentPosition(0.0); }),
	    cab("independent brake 0.05", [](vehicle &v) { v.brakes.SetIndependentPosition(0.05); }),
	    cab("independent brake 0.9", [](vehicle &v) { v.brakes.SetIndependentPosition(0.9); }),
	    cab("independent brake 1", [](vehicle &v) { v.brakes.SetIndependentPosition(1.0); }),
	    own("ep brake", [](controller &c) { c.BrakeSystem = TBrakeSystem::ElectroPneumatic; }),
	    own("ep brake, pn forced", [](controller &c) { c.BrakeSystem = TBrakeSystem::ElectroPneumatic; c.ForcePNBrake = true; }),
	    // the reverser
	    cab("reverser forward, cab 1", [](vehicle &v) { v.DirActive = 1; v.CabActive = 1; }),
	    cab("reverser backward, cab 1", [](vehicle &v) { v.DirActive = -1; v.CabActive = 1; }),
	    cab("reverser backward, cab -1", [](vehicle &v) { v.DirActive = -1; v.CabActive = -1; }),
	    cab("reverser neutral", [](vehicle &v) { v.DirActive = 0; }),
	    own("direction as ordered", [](controller &c) { c.iDirectionOrder = c.iDirection; }),
	    own("direction not as ordered", [](controller &c) { c.iDirectionOrder = -c.iDirection; }),
	    // the sand and the slipping, the horn
	    engine("no sand", [](vehicle &v) { v.Sand = 0.0; }),
	    engine("sanding", [](vehicle &v) { put(v, "sanddose", true); }),
	    engine("not sanding", [](vehicle &v) { put(v, "sanddose", false); }),
	    engine("not slipping", [](vehicle &v) { put(v, "slipping", false); }),
	    engine("no anti-slip brake", [](vehicle &v) { v.brakes.config.antiSlipType = 0; }),
	    engine("anti-slip brake on", [](vehicle const &v) { v.brakes.distributor->SetBrakeStatus(b_asb); }),
	    cab("horn on", [](vehicle &v) { v.SetWarningSignal(2); }),
	    cab("horn off", [](vehicle &v) { v.SetWarningSignal(0); }),
	    own("horn long over", [](controller &c) { c.fWarningDuration = -4.96; }),
	    // the doors
	    cab("no door lock", [](vehicle &v) { v.Doors.has_lock = false; }),
	    cab("doors locked", [](vehicle &v) { v.Doors.lock_enabled = true; }),
	    cab("doors not locked", [](vehicle &v) { v.Doors.lock_enabled = false; }),
	    cab("no departure signal", [](vehicle &v) { v.Doors.has_warning = false; }),
	    cab("departure signal automatic", [](vehicle &v) { v.Doors.has_autowarning = true; }),
	    cab("departure signal on", [](vehicle &v) { put(v, "departuresignal", true); }),
	    cab("departure signal off", [](vehicle &v) { put(v, "departuresignal", false); }),
	    own("right doors open", [](controller &c) { c.IsAnyDoorOpen[VehicleSide::right] = true; }),
	    own("right doors closed", [](controller &c) { c.IsAnyDoorOpen[VehicleSide::right] = false; }),
	    own("left doors open", [](controller &c) { c.IsAnyDoorOpen[VehicleSide::left] = true; }),
	    own("left doors closed", [](controller &c) { c.IsAnyDoorOpen[VehicleSide::left] = false; }),
	    own("right doors permitted", [](controller &c) { c.IsAnyDoorPermitActive[VehicleSide::right] = true; }),
	    own("right doors not permitted", [](controller &c) { c.IsAnyDoorPermitActive[VehicleSide::right] = false; }),
	    own("left doors permitted", [](controller &c) { c.IsAnyDoorPermitActive[VehicleSide::left] = true; }),
	    own("left doors not permitted", [](controller &c) { c.IsAnyDoorPermitActive[VehicleSide::left] = false; }),
	    cab("doorsteps on", [](vehicle &v) { v.Doors.step_enabled = true; }),
	    cab("doorsteps off", [](vehicle &v) { v.Doors.step_enabled = false; }),
	    cab("conductor opens", [](vehicle &v) { v.Doors.open_control = control_t::conductor; }),
	    // the lights and the heating of the coaches
	    {"daylight", [](scenario_panel &) { Global.fLuminance = 0.41; }},
	    {"dusk", [](scenario_panel &) { Global.fLuminance = 0.37; }},
	    {"night", [](scenario_panel &) { Global.fLuminance = 0.3; }},
	    {"daylight in the shade", [](scenario_panel &p) { Global.fLuminance = 0.41; p.driver->ConsistShade = 0.5; }},
	    {"dusk, lights automatic", [](scenario_panel &p) { Global.fLuminance = 0.37; p.driver->occupied->CompartmentLights.start_type = automatic; }},
	    {"dusk, lights enabled", [device](scenario_panel &p) { Global.fLuminance = 0.37; device(p.driver->occupied->CompartmentLights, true, false, false); }},
	    {"dusk, lights enabled and disabled", [device](scenario_panel &p) { Global.fLuminance = 0.37; device(p.driver->occupied->CompartmentLights, true, true, false); }},
	    {"dusk, lights active", [device](scenario_panel &p) { Global.fLuminance = 0.37; device(p.driver->occupied->CompartmentLights, false, true, true); }},
	    {"dusk, lights off", [device](scenario_panel &p) { Global.fLuminance = 0.37; device(p.driver->occupied->CompartmentLights, false, false, false); }},
	    cab("heating on", [](vehicle &v) { v.trainHeating.Allow(true); }),
	    cab("heating off", [](vehicle &v) { v.trainHeating.Allow(false); }),
	    // the vigilance device and the cab signalling
	    cab("vigilance alone", [](vehicle &v) { put(v, "security", "999,1,0,0,0,0,1,0,0,1,0,0,1"); }),
	    cab("cab signal alone", [](vehicle &v) { put(v, "security", "0,1,0,0,1,0,1,0,0,1,0,0,1"); }),
	    cab("both, no alert yet", [](vehicle &v) { put(v, "security", "999,0,0,0,1,0,1,0,0,1,0,0,1"); }),
	    // the couplers
	    {"front coupler automatic", [](scenario_panel &p) { p.front().Couplers[VehicleEnd::front].CouplerType = TCouplerType::Automatic; }},
	    {"front coupler screw", [](scenario_panel &p) { p.front().Couplers[VehicleEnd::front].CouplerType = TCouplerType::Screw; }},
	    {"rear coupler screw", [](scenario_panel &p) { p.front().Couplers[VehicleEnd::rear].CouplerType = TCouplerType::Screw; }},
	    {"front adapter", [](scenario_panel &p) { p.front().Couplers[VehicleEnd::front].adapter_type = TCouplerType::Automatic; }},
	    {"rear adapter", [](scenario_panel &p) { p.front().Couplers[VehicleEnd::rear].adapter_type = TCouplerType::Automatic; }},
	    // the signals
	    {"pc1 alone", [](scenario_panel &p) { p.isPc1 = true; p.isPc2 = false; p.isPc5 = false; }},
	    {"pc2 alone", [](scenario_panel &p) { p.isPc1 = false; p.isPc2 = true; p.isPc5 = false; }},
	    {"pc5 alone", [](scenario_panel &p) { p.isPc1 = false; p.isPc2 = false; p.isPc5 = true; }},
	    {"tb1", [](scenario_panel &p) { p.lamps = {{{"v0", 0}, light::headlight_right}, {{p.vehicles.back()->Name, 1}, light::headlight_left}}; }},
	    {"tb1 at the front alone", [](scenario_panel &p) { p.lamps = {{{"v0", 0}, light::headlight_right}}; }},
	    {"tb1, rear cab", [](scenario_panel &p) { p.driver->occupied->CabActive = -1; p.lamps = {{{"v0", 1}, light::headlight_right}, {{p.vehicles.back()->Name, 0}, light::headlight_left}}; }},
	    {"tb1, backward", [](scenario_panel &p) { p.driver->occupied->DirActive = -1; p.lamps = {{{p.vehicles.back()->Name, 0}, light::headlight_right}, {{"v0", 1}, light::headlight_left}}; }},
	    {"dark", [](scenario_panel &p) { p.lamps = {{{"v0", 0}, 0}, {{p.vehicles.back()->Name, 1}, 0}}; }},
	    {"dark at the end alone", [](scenario_panel &p) { p.lamps = {{{p.vehicles.back()->Name, 1}, 0}}; }},
	    {"dark, backward", [](scenario_panel &p) { p.driver->occupied->DirActive = -1; p.lamps = {{{p.vehicles.back()->Name, 0}, 0}, {{"v0", 1}, 0}}; }},
	    // the releaser of the brakes
	    cab("releaser on", [](vehicle const &v) { v.brakes.distributor->Releaser(1); }),
	    cab("releaser off", [](vehicle const &v) { v.brakes.distributor->Releaser(0); }),
	    // the virtual assistant
	    {"trainman", [](scenario_panel &) { Global.AITrainman = true; }},
	    {"trainman, train in control", [](scenario_panel &p) { Global.AITrainman = true; p.isConnected = true; }},
	    // the vehicles whose line contactors wait for their own converter switch
	    {"line contactors interlocked", [](scenario_panel &p) { p.vehicles.back()->lineContactors.config.interlock = line_contactors_interlock::converter; }},
	};
	return all;
}

// the state of the vehicles and of the driver the hints may change
std::map<std::string, std::string, std::less<>> scenario_panel::capture() {
	std::map<std::string, std::string, std::less<>> values;
	for (auto const *vehicle : vehicles) {
		snapshot::record entry{"vehicle", vehicle->Name};
		snapshot::capture_mover(entry, *vehicle);
		for (auto const &[key, value] : entry.fields) {
			values[vehicle->Name + '.' + key] = rounded(value);
		}
		values[vehicle->Name + ".waterlink"] = std::to_string(vehicle->WaterCircuitsLink());
		values[vehicle->Name + ".springbrake"] = std::to_string(vehicle->brakes.spring.activate);
		values[vehicle->Name + ".doorlock"] = std::to_string(vehicle->Doors.lock_enabled);
		values[vehicle->Name + ".doorstep"] = std::to_string(vehicle->Doors.step_enabled);
		values[vehicle->Name + ".valvestatus"] = std::to_string(vehicle->brakes.distributor->GetBrakeStatus());
		values[vehicle->Name + ".releaser"] = std::to_string(vehicle->brakes.distributor->Releaser());
	}
	values["radiochannel"] = std::to_string(driver->iRadioChannel);
	values["brakehandle"] = std::format("{}", driver->BrakeCtrlPosition);
	values["braketime"] = std::format("{}", driver->fBrakeTime);
	return values;
}

std::string scenario_panel::effects(driver_hint const hint, float const parameter, bool const isAi) {
	driver->aiControlled = isAi;
	driver->m_hints.clear();
	calls.clear();
	auto const before{capture()};
	driver->cue_action(hint, parameter);
	auto const after{capture()};

	auto text{calls};
	for (auto const &[key, value] : after) {
		if (auto const old{before.find(key)}; old == before.end() || old->second != value) {
			text += std::format("{}:{}>{} ", key, old == before.end() ? "" : old->second, value);
		}
	}
	text += driver->m_hints.empty() ? "done" : std::format("waits {:.5g}", std::get<float>(driver->m_hints.front()));
	return text;
}

std::string scenario_panel::takenBack(driver_hint const hint, float const parameter) {
	driver->m_hints.clear();
	for (std::size_t index{0}; index < hintNames.size(); ++index) {
		if (auto const other{static_cast<driver_hint>(index)}; other != hint) {
			driver->m_hints.emplace_back(other, [](float) { return false; }, 0.f);
		}
	}
	driver->cue_action(hint, parameter);
	std::string text;
	for (std::size_t index{0}; index < hintNames.size(); ++index) {
		auto const other{static_cast<driver_hint>(index)};
		if (other != hint && std::ranges::none_of(driver->m_hints, [other](auto const &kept) { return std::get<driver_hint>(kept) == other; })) {
			text += std::format(" {}", nameOf(other));
		}
	}
	return text;
}

bool scenario_panel::isDone(driver_hint const hint, float const parameter) {
	driver->m_hints.clear();
	driver->cue_action(hint, parameter);
	return driver->m_hints.empty();
}

std::vector<scenario_panel::keptHint> scenario_panel::keep(driver_hint const hint, float const parameter) {
	driver->m_hints.clear();
	driver->cue_action(hint, parameter);
	return {driver->m_hints.begin(), driver->m_hints.end()};
}

namespace {

struct cueCase {
	driver_hint hint;
	float parameter;
	std::string text() const { return std::format("{}({})", nameOf(hint), parameter); }
};

// every hint, with the parameters that matter to it
std::vector<cueCase> const &cueCases() {
	static std::vector<cueCase> const all{[] {
		using enum driver_hint;
		std::map<driver_hint, std::vector<float>> const parameters{
		    {radiochannel, {5.f}},          {frontpantographvalveon, {0.f, 50.f}}, {rearpantographvalveon, {0.f, 50.f}}, {brakingforcedecrease, {0.f, 2.f}},
		    {brakingforceincrease, {0.f, 2.f}}, {hornon, {2.f}},                       {couplingadapterattach, {0.f, 1.f}},  {couplingadapterremove, {0.f, 1.f}}};
		std::vector<cueCase> cases;
		for (std::size_t index{0}; index < hintNames.size(); ++index) {
			auto const hint{static_cast<driver_hint>(index)};
			auto const own{parameters.find(hint)};
			for (auto const parameter : own != parameters.end() ? own->second : std::vector{0.f}) {
				cases.emplace_back(cueCase{hint, parameter});
			}
		}
		return cases;
	}()};
	return all;
}

// the cues whose effect depends on more than who drives, with the states it depends on
struct effectCase {
	std::string state;
	std::vector<driver_hint> hints;
};

std::vector<effectCase> const &effectCases() {
	using enum driver_hint;
	static std::vector<effectCase> const all{
	    {"occupied.24v off", {cabactivation}},
	    {"occupied.24v on", {cabactivation}},
	    {"line contactors interlocked", {converteron}},
	    {"controlled.notch 0, motors", {mastercontrollersetidle}},
	    {"controlled.notch 0, field 0", {mastercontrollersetidle, mastercontrollersetseriesmode, mastercontrollersetreverserunlock}},
	    {"controlled.notch 1, series", {mastercontrollersetseriesmode}},
	    {"controlled.notch 1, parallel", {mastercontrollersetseriesmode, mastercontrollersetreverserunlock}},
	    {"controlled.top notch, field 0", {mastercontrollersetseriesmode, mastercontrollersetreverserunlock}},
	    {"controlled.top notch, top field", {mastercontrollersetseriesmode, secondcontrollersetzero}},
	    {"controlled.force 0", {bufferscompress, tractiveforcedecrease, tractiveforceincrease}},
	    {"controlled.force -40", {bufferscompress, tractiveforcedecrease, tractiveforceincrease}},
	    {"controlled.braking force -9", {brakingforcedecrease, brakingforceincrease}},
	    {"occupied.no pipe lock", {trainbrakesetpipeunlock}},
	    {"handle 0", {trainbrakesetpipeunlock}},
	    {"handle -1", {trainbrakesetpipeunlock}},
	    {"ep brake", {trainbrakeapply}},
	    {"ep brake, pn forced", {trainbrakeapply}},
	    {"occupied.independent brake 0.9", {independentbrakeapply}},
	    {"occupied.independent brake 1", {independentbrakeapply}},
	    {"occupied.reverser neutral", {headcodetb1}},
	    {"occupied.reverser backward, cab 1", {headcodetb1, directionother}},
	    {"occupied.conductor opens", {doorrightopen, doorrightclose, doorleftopen, doorleftclose}},
	    {"occupied.vigilance alone", {securitysystemreset, shpsystemreset}},
	    {"occupied.cab signal alone", {securitysystemreset, shpsystemreset}},
	    {"occupied.both, no alert yet", {securitysystemreset, shpsystemreset}},
	    {"trainman", {couplingadapterattach, couplingadapterremove, headcodepc5}},
	    {"trainman, train in control", {headcodepc5}},
	};
	return all;
}

std::vector<trainSetup> trainSetups() {
	auto const wagon{definition::load("wagon")};
	auto const en57End{definition::fiz("en57_v1/5bgb")};
	return {
	    {"eu07", {definition::fiz("4e_v1/4e"), wagon}},
	    {"sm42", {definition::fiz("sm42_v1/6d1"), wagon}},
	    {"en57", {en57End, definition::fiz("en57_v1/6ba_840"), en57End}, 1, 1},
	    {"impuls", {definition::fiz("impuls_v1/31we-a_pr"), definition::fiz("impuls_v1/31we-b_pr"), definition::fiz("impuls_v1/31we-c_pr"), definition::fiz("impuls_v1/31we-d_pr")}, 1, 2},
	};
}

std::string_view onOff(bool const isOn) {
	return isOn ? "on" : "off";
}

void describeEffects(std::vector<std::string> &lines, bench &panel, std::string const &train) {
	for (auto const isOn : {false, true}) {
		for (auto const isAi : {true, false}) {
			for (auto const &cue : cueCases()) {
				panel.base(isOn);
				lines.emplace_back(std::format("{} {} {} {}: {}", train, onOff(isOn), isAi ? "ai" : "human", cue.text(), panel.effects(cue.hint, cue.parameter, isAi)));
			}
		}
	}
}

void describeEffectsInState(std::vector<std::string> &lines, bench &panel, std::string const &train, effectCase const &effect, bench::state const &state, bool const isOn, bool const isAi) {
	for (auto const &cue : cueCases()) {
		if (std::ranges::find(effect.hints, cue.hint) == effect.hints.end()) {
			continue;
		}
		panel.base(isOn);
		state.set(panel);
		lines.emplace_back(std::format("{} {}, {}, {} {}: {}", train, onOff(isOn), effect.state, isAi ? "ai" : "human", cue.text(), panel.effects(cue.hint, cue.parameter, isAi)));
	}
}

void describeEffectsInStates(std::vector<std::string> &lines, bench &panel, std::string const &train) {
	for (auto const &effect : effectCases()) {
		auto const state{std::ranges::find(bench::states(), effect.state, &bench::state::name)};
		REQUIRE(state != bench::states().end());
		for (auto const isOn : {false, true}) {
			for (auto const isAi : {true, false}) {
				describeEffectsInState(lines, panel, train, effect, *state, isOn, isAi);
			}
		}
	}
}

// whether a hint kept waiting counts as done: a digit, a dot when none was kept, a question mark when another one was
char keptDigit(std::vector<bench::keptHint> const &waiting, driver_hint const cued) {
	if (waiting.empty()) {
		return '.';
	}
	auto const &[hint, predicate, parameter]{waiting.front()};
	auto const done{predicate(parameter) ? '1' : '0'};
	return hint == cued ? done : '?';
}

// for each hint, in which states it is done: a digit for each of bench::states(). a hint kept waiting has to tell the
// same of a state the train comes into later as one given anew in it, unless its parameter is taken when it is given
void describeConditions(std::vector<std::string> &lines, bench &panel, std::string const &train) {
	for (auto const isOn : {false, true}) {
		std::vector<std::string> fresh(cueCases().size());
		std::vector<std::string> kept(cueCases().size());
		for (auto const &state : bench::states()) {
			panel.base(isOn);
			std::vector<std::vector<bench::keptHint>> waiting;
			std::ranges::transform(cueCases(), std::back_inserter(waiting), [&panel](auto const &cue) { return panel.keep(cue.hint, cue.parameter); });
			state.set(panel);
			for (std::size_t index{0}; index < cueCases().size(); ++index) {
				auto const &cue{cueCases()[index]};
				fresh[index] += panel.isDone(cue.hint, cue.parameter) ? '1' : '0';
				kept[index] += keptDigit(waiting[index], cue.hint);
			}
		}
		for (std::size_t index{0}; index < cueCases().size(); ++index) {
			lines.emplace_back(std::format("{} {} {} given: {}", train, onOff(isOn), cueCases()[index].text(), fresh[index]));
			lines.emplace_back(std::format("{} {} {} kept:  {}", train, onOff(isOn), cueCases()[index].text(), kept[index]));
		}
	}
}

std::vector<std::string> describe() {
	std::vector<std::string> lines;
	for (std::size_t index{0}; index < bench::states().size(); ++index) {
		lines.emplace_back(std::format("state {}: {}", index, bench::states()[index].name));
	}
	for (auto const &setup : trainSetups()) {
		bench panel{setup};
		if (setup.name == "eu07") {
			for (auto const &cue : cueCases()) {
				panel.base(false);
				lines.emplace_back(std::format("{} takes back:{}", cue.text(), panel.takenBack(cue.hint, cue.parameter)));
			}
		}
		describeEffects(lines, panel, setup.name);
		describeEffectsInStates(lines, panel, setup.name);
		describeConditions(lines, panel, setup.name);
	}
	return lines;
}

std::vector<std::string> readLines(std::string const &path) {
	std::ifstream file{path};
	std::vector<std::string> lines;
	for (std::string line; std::getline(file, line);) {
		if (line.ends_with('\r')) {
			line.pop_back();
		}
		lines.emplace_back(line);
	}
	return lines;
}

// the settings of the game the bench changes, put back at the end of a test
struct settingsKept {
	double luminance{Global.fLuminance};
	bool trainman{Global.AITrainman};
	settingsKept() = default;
	settingsKept(settingsKept const &) = delete;
	settingsKept &operator=(settingsKept const &) = delete;
	~settingsKept() {
		Global.fLuminance = luminance;
		Global.AITrainman = trainman;
	}
};

} // namespace

TEST_CASE("driver hints: what every hint does, takes back and waits for") {
	settingsKept const settings;
	std::string const path{EU07_UNIT_TESTS_DATA "/driver_hints.txt"};
	auto const lines{describe()};
	if (std::getenv("EU07_UNIT_TESTS_UPDATE_GOLDEN") != nullptr) {
		std::ofstream file{path, std::ios::binary};
		for (auto const &line : lines) {
			file << line << '\n';
		}
	}
	auto const expected{readLines(path)};
	CHECK(lines.size() == expected.size());
	auto const compared{std::min(lines.size(), expected.size())};
	auto differences{0};
	for (std::size_t index{0}; index < compared; ++index) {
		if (lines[index] != expected[index]) {
			++differences;
			FAIL_CHECK("line " << index + 1 << "\n  is  " << lines[index] << "\n  was " << expected[index]);
		}
		if (differences == 20) {
			break;
		}
	}
}

TEST_CASE("driver hints: a hint given again is kept once, with the parameter given last") {
	using enum driver_hint;
	settingsKept const settings;
	bench panel{trainSetups().front()};
	panel.base(false);
	panel.cue(radiochannel, 6.f);
	panel.cue(radiochannel, 7.f);
	REQUIRE(panel.waiting() == 1);
	CHECK(panel.parameterWaiting() == 7.f);
	panel.cue(radiofuseon, 0.f);
	CHECK(panel.waiting() == 2);
	// done meanwhile, it is taken off the list
	panel.base(true);
	panel.cue(radiochannel, 6.f);
	REQUIRE(panel.waiting() == 1);
	panel.update();
	CHECK(panel.waiting() == 1);
}

TEST_CASE("driver hints: a lower force is waited for until it is lower by 5%") {
	using enum driver_hint;
	settingsKept const settings;
	bench panel{trainSetups().front()};
	auto &engine{*panel.object(0)->physics};
	for (auto const &[hint, force] : {std::pair{tractiveforcedecrease, std::string_view{"ft"}}, std::pair{brakingforcedecrease, std::string_view{"fb"}}}) {
		CAPTURE(nameOf(hint));
		panel.base(true);
		put(engine, force, 60000.0);
		panel.cue(hint, 0.f);
		REQUIRE(panel.waiting() == 1);
		put(engine, force, 58000.0);
		panel.update();
		CHECK(panel.waiting() == 1);
		put(engine, force, 56900.0);
		panel.update();
		CHECK(panel.waiting() == 0);
	}
	// a few newtons are lowered to none
	panel.base(true);
	put(engine, "ft", 4.0);
	panel.cue(tractiveforcedecrease, 0.f);
	REQUIRE(panel.waiting() == 1);
	CHECK(panel.parameterWaiting() == 0.f);
}

TEST_CASE("driver hints: the force of the ep brake is to be held while it brakes, with a handle which has a position for it") {
	using enum driver_hint;
	settingsKept const settings;
	auto const setups{trainSetups()};
	auto const setupOf{[&setups](std::string_view const name) { return *std::ranges::find(setups, name, &trainSetup::name); }};
	{
		bench panel{setupOf("en57")};
		auto &cab{*panel.object(0)->physics};
		auto &valve{*cab.brakes.driverValve};
		REQUIRE(valve.TimeEP);
		panel.base(false);
		panel.brakedByConsist(true);
		cab.brakes.SetHandlePositionSmooth(valve.GetPos(bh_EPB));
		panel.cue(brakingforcelap, 0.f);
		REQUIRE(panel.waiting() == 1);
		panel.update();
		CHECK(panel.waiting() == 1);
		cab.brakes.SetHandlePositionSmooth(valve.GetPos(bh_EPN));
		panel.update();
		CHECK(panel.waiting() == 0);
		// the brake only just applied
		panel.brakedByConsist(false);
		cab.brakes.SetHandlePositionSmooth(valve.GetPos(bh_EPB));
		cab.EpForce = 1.0;
		panel.cue(brakingforcelap, 0.f);
		CHECK(panel.waiting() == 1);
		// let go of altogether, and in ordinary driving: nothing to hold
		cab.brakes.SetHandlePositionSmooth(valve.GetPos(bh_EPR));
		cab.EpForce = -1.0;
		panel.update();
		CHECK(panel.waiting() == 0);
		panel.cue(brakingforcelap, 0.f);
		CHECK(panel.waiting() == 0);
		// braked with the pipe: held where the handle is, the position which holds the ep brake would let it go
		panel.brakedByConsist(true);
		for (auto const position : {bh_MB, bh_FB, bh_EB}) {
			CAPTURE(position);
			cab.brakes.SetHandlePositionSmooth(valve.GetPos(position));
			panel.cue(brakingforcelap, 0.f);
			CHECK(panel.waiting() == 0);
		}
	}
	for (auto const *name : {"eu07", "impuls"}) {
		CAPTURE(name);
		bench panel{setupOf(name)};
		panel.base(false);
		panel.brakedByConsist(true);
		panel.cue(brakingforcelap, 0.f);
		CHECK(panel.waiting() == 0);
	}
}

TEST_CASE("driver hints: the independent brake is waited for with an emergency position of the controller too") {
	settingsKept const settings;
	bench panel{trainSetups().back()};
	auto &cab{*panel.object(0)->physics};
	REQUIRE(cab.EIMCtrlEmergency());
	panel.base(true);
	panel.cue(driver_hint::independentbrakeapply, 0.f);
	REQUIRE(panel.waiting() == 1);
	cab.brakes.SetIndependentPosition(0.8);
	panel.update();
	CHECK(panel.waiting() == 1);
	cab.brakes.SetIndependentPosition(0.9); // where the ai puts it
	panel.update();
	CHECK(panel.waiting() == 0);
}

TEST_CASE("driver hints: a driver isn't told to use the independent brake of an Elf, which does nothing") {
	using enum driver_hint;
	settingsKept const settings;
	bench panel{{"elf", {definition::fiz("elf_v1/21we-a"), definition::fiz("elf_v1/21we-b"), definition::fiz("elf_v1/21we-c")}, 0, 0}};
	auto &cab{*panel.object(0)->physics};
	panel.base(false);
	cab.EIMCtrlType = 2; // which base() takes away
	REQUIRE_FALSE(cab.IndependentBrakeActs());
	cab.brakes.SetIndependentPosition(0.0);
	panel.cue(independentbrakeapply, 0.f);
	CHECK(panel.waiting() == 0);
	cab.brakes.SetIndependentPosition(1.0);
	panel.cue(independentbrakerelease, 0.f);
	CHECK(panel.waiting() == 0);
	// the train brake's hints stay
	panel.cue(trainbrakeapply, 0.f);
	CHECK(panel.waiting() == 1);
}

TEST_CASE("driver hints: a coupling adapter is waited for at the end it was asked for") {
	using enum driver_hint;
	using enum TCouplerType;
	using enum VehicleEnd;
	settingsKept const settings;
	bench panel{trainSetups().front()};
	auto &couplers{panel.object(0)->physics->Couplers};
	panel.base(false); // screw couplers at both ends
	panel.cue(couplingadapterattach, 1.f);
	REQUIRE(panel.waiting() == 1);
	couplers[front].CouplerType = Automatic;
	panel.update();
	CHECK(panel.waiting() == 1);
	couplers[rear].CouplerType = Automatic;
	panel.update();
	CHECK(panel.waiting() == 0);
	couplers[rear].adapter_type = Automatic;
	panel.cue(couplingadapterremove, 1.f);
	REQUIRE(panel.waiting() == 1);
	couplers[rear].adapter_type = NoCoupler;
	panel.update();
	CHECK(panel.waiting() == 0);
}

TEST_CASE("driver hints: the vehicles to push are to be released while they hold the train in loose shunting") {
	using enum driver_hint;
	using enum DriverOrder;
	settingsKept const settings;
	bench panel{trainSetups().front()};
	panel.base(false);
	panel.holdByPushedConsist(true, looseShunt);
	panel.cue(pushedconsistrelease, 0.f);
	REQUIRE(panel.waiting() == 1);
	panel.update();
	CHECK(panel.waiting() == 1);
	panel.holdByPushedConsist(false, looseShunt); // released
	panel.update();
	CHECK(panel.waiting() == 0);
	panel.holdByPushedConsist(true, looseShunt);
	panel.cue(pushedconsistrelease, 0.f);
	REQUIRE(panel.waiting() == 1);
	panel.holdByPushedConsist(true, shunt); // another order came first
	panel.update();
	CHECK(panel.waiting() == 0);
}

TEST_CASE("driver hints: opening the line breakers waits for the last one of the consist") {
	using enum driver_hint;
	settingsKept const settings;
	bench panel{trainSetups().front()};
	auto const breakers{[&panel](std::string_view const state) { std::ranges::find(bench::states(), state, &bench::state::name)->set(panel); }};
	panel.base(true);
	panel.cue(linebreakeropen, 0.f);
	REQUIRE(panel.waiting() == 1);
	// the one of the controlled vehicle alone isn't enough
	put(*panel.object(0)->physics, "mains", false);
	panel.update();
	CHECK(panel.waiting() == 1);
	breakers("every line breaker open");
	panel.update();
	CHECK(panel.waiting() == 0);
}

TEST_CASE("driver hints: the air source of the pantographs is asked for one way at a time") {
	using enum driver_hint;
	settingsKept const settings;
	bench panel{trainSetups().front()};
	auto &pantographs{panel.object(0)->physics->pantographAir};
	panel.base(false);
	panel.cue(pantographairsourcesetmain, 0.f);
	REQUIRE(panel.waiting() == 1);
	pantographs.ConnectToMainReservoir(true);
	panel.cue(pantographairsourcesetauxiliary, 0.f);
	CHECK(panel.waiting() == 1);
}
