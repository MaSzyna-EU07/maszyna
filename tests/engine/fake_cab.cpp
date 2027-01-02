// stand-ins for the vehicles, the tracks under them, the drivers and the cab of the player (vehicle/, world/Track.cpp), whose files
// reach into the whole of the simulator

#include "stdafx.h"
#include "fake_cab.h"

#include "simulation/simulation.h"
#include "simulation/simulationsnapshot.h"
#include "world/mtable.h"

#include <format>
#include <stdexcept>

TTrain *simulation::Train{nullptr}; // NOSONAR(cpp:S5421) the engine's extern global, declared in the headers; it can't be const

namespace {

struct BadDefinition : public std::runtime_error
{
	using std::runtime_error::runtime_error;
};

struct Valve : public TDriverHandle
{
	double GetSound(int i) override { return loudness.at(i); }
	std::array<double, 5> loudness{};
};

// what the stand-ins of the classes, which have no operation to set it, make their objects of
struct Made
{
	double trainLength{0.0};
	test::CabState *cab{nullptr};
	command_data const *command{nullptr};
};

Made &made()
{
	static Made values;
	return values;
}

} // namespace

TTrain::state_t &test::trainState()
{
	static TTrain::state_t state{};
	return state;
}

std::uint16_t &test::trainId()
{
	static std::uint16_t id{0};
	return id;
}

std::string &test::controlUnderCursor()
{
	static std::string label;
	return label;
}

// the tracks ---------------------------------------------------------------------------------------------------------------

TTrack::TTrack(scene::node_data const &Nodedata) : basic_node(Nodedata) {}
TTrack::~TTrack() = default;
std::string TTrack::tooltip() const { return name(); }
float TTrack::radius_() const { return 0.f; }
void TTrack::export_as_text_(std::ostream &) const { /* never written here */ }
TTrackFollower::~TTrackFollower() = default;

// the vehicles and their drivers -------------------------------------------------------------------------------------------

AirCoupler::AirCoupler() = default;
AirCoupler::~AirCoupler() = default;
TAnim::~TAnim() = default;
TDynamicObject::TDynamicObject() = default;
TDynamicObject::~TDynamicObject() = default;
double TDynamicObject::GetVelocity() const { return physics->Vel; }

TController::TController(bool const, TDynamicObject *NewControll, bool const, bool const primary) : pVehicle{NewControll}
{
	drivingFlags.primary = primary;
	fLength = made().trainLength;
}
TController::~TController() = default;
Mtable::TTrainParameters::TTrainParameters(std::string const &) {}

// the cab ------------------------------------------------------------------------------------------------------------------

// the members its header gives no value
TTrain::TTrain() : fMainRelayTimer{0.f}, iCarNo{0}, iPowerNo{0}, iUnitNo{0}, radio_message_played{false} {} // NOSONAR(cpp:S3230) the class is vehicle/Train.h's, which leaves them to its own constructor
TTrain::~TTrain() = default;
std::string TTrain::Place() const
{
	return std::format("{} {}", name(), test::trainState().cab);
}

TTrain::state_t TTrain::get_state() const { return test::trainState(); }
int TTrain::RadioChannel() const { return 3; }
void TTrain::DynamicSet(TDynamicObject *d)
{
	DynamicObject = d;
	controlled = d->physics;
	occupied = controlled;
}
bool control_mapper::contains(std::string const &) const { return false; }
std::string control_mapper::find(TSubModel const *) const { return test::controlUnderCursor(); }
// no universal control and no wiper of the cab here is dragged with the mouse
universal_drag::direction TTrain::universal_drag_direction(int const) const { return universal_drag::direction::none; }
float TTrain::universal_position(int const) const { return 0.f; }
uint16_t TTrain::id() { return test::trainId(); }
universal_drag::direction TTrain::WiperHandleDragDirection(int const) const { return universal_drag::direction::none; }
float TTrain::WiperHandlePosition(int const) const { return 0.f; }
universal_drag::direction TTrain::WiperReducerDragDirection(int const) const { return universal_drag::direction::none; }
float TTrain::WiperReducerSetting(int const) const { return 0.f; }
// the blind under the cursor, half way down, or its cord: taken down by moving the mouse 200 pixels down
std::optional<TTrain::BlindGrip> TTrain::BlindAt(TSubModel const *) const { return BlindGrip{2, test::controlUnderCursor() == "blindcord:"}; }
cab_blinds::Drag TTrain::DragBlind(int const) const { return {glm::dvec2{0.0, 200.0}, 0.5f, false}; }
// of all the cab does in a frame only its sounds are left, or the one command it's given
bool TTrain::Update(double const Deltatime)
{
	if (auto const *command{made().command}; command != nullptr)
	{
		if (command->command == user_command::linebreakeropen)
		{
			OnCommand_linebreakeropen(this, *command);
		}
		else if (command->command == user_command::linebreakerclose)
		{
			OnCommand_linebreakerclose(this, *command);
		}
		return true;
	}
	auto &state{*made().cab};
	fTachoCount = state.tachoCount;
	fTachoVelocity = state.tachoVelocity;
	m_distancecounter = state.distance;
	m_radiovolume = state.radioVolume;
	update_sounds(Deltatime);
	state.distance = m_distancecounter;
	return true;
}

test::Cab::Cab(std::string const &Definition)
{
	if (false == Definition.empty() && (false == m_physics.LoadFIZ_Text(Definition) || false == m_physics.CheckLocomotiveParameters(false, 1)))
	{
		throw BadDefinition("the definition of the vehicle of the test isn't right");
	}
	m_physics.brakes.driverValve = std::make_shared<Valve>();
	m_vehicle.physics = &m_physics;
	m_vehicle.MyTrack = &m_track;
	m_train->DynamicSet(&m_vehicle);
	simulation::Train = m_train.get();
}

test::Cab::~Cab()
{
	simulation::Train = nullptr;
}

std::array<double, 5> &test::Cab::valve()
{
	return static_cast<Valve &>(*m_physics.brakes.driverValve).loudness;
}

void test::Cab::slip(bool const State)
{
	simulation::snapshot::record entry;
	m_physics.SnapshotSave(entry);
	entry.set("slipping", State);
	m_physics.SnapshotLoad(entry);
}

void test::Cab::drivenTrain(double const Length)
{
	made().trainLength = Length;
	m_driver = std::make_unique<TController>(true, &m_vehicle, false, true);
	m_vehicle.Mechanik = m_driver.get();
	m_vehicle.ctOwner = m_driver.get();
}

void test::Cab::command(user_command const Command, int const Action)
{
	command_data command{};
	command.command = Command;
	command.action = Action;
	made().command = &command;
	m_train->Update(0.0);
	made().command = nullptr;
}

void test::Cab::updateSounds(double const Deltatime)
{
	made().cab = &m_state;
	m_train->Update(Deltatime);
	made().cab = nullptr;
}
