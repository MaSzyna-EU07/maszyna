/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the vocabulary of the vehicles: their ends, sides, couplings, lights, sounds, types of drive and brake, the
// flags and the small structures the rest of the simulator passes around without needing the physics itself

#pragma once

#include <array>
#include <cstddef>
#include <map>
#include <numbers>
#include <optional>
#include <string>
#include <string_view>

#include "utilities/enumset.h"

#include "physics/vehiclecommand.h"

/// <summary>Global counter incremented when a string-to-numeric conversion fails during config parsing.</summary>
extern int ConversionError;

/// <summary>Static friction coefficient for steel-on-steel contact (used for adhesion at standstill).</summary>
const double Steel2Steel_friction = 0.15; // tarcie statyczne
/// <summary>Earth gravitational acceleration [m/s^2].</summary>
const double g = 9.81; // przyspieszenie ziemskie
/// <summary>Sand consumption rate when sanding is active [kg/s].</summary>
const double SandSpeed = 0.1; // ile kg/s}
/// <summary>2*pi shortcut.</summary>
const double Pirazy2 = 2.0 * std::numbers::pi;

//-- var, const, procedure ---------------------------------------------------
/// <summary>Truthy alias used by CheckLocomotiveParameters() to ignore a check failure.</summary>
static bool const Go = true;
/// <summary>Maximum number of resistor / scheme entries for electric motor traction.</summary>
static int const ResArraySize = 64; /*dla silnikow elektrycznych*/
/// <summary>Maximum number of motor-parameter table entries (gear stages).</summary>
static int const MotorParametersArraySize = 10;
/// <summary>Maximum number of pantograph current collectors per vehicle.</summary>
static int const maxcc = 4; /*max. ilosc odbierakow pradu*/
/// <summary>Number of positions on the manual (parking) brake handle.</summary>
static int const ManualBrakePosNo = 20; /*ilosc nastaw hamulca recznego*/
/// <summary>Number of positions on the lights selector switch.</summary>
static int const LightsSwitchPosNo = 16;
/// <summary>Maximum number of positions of the universal (auxiliary) controller.</summary>
static int const UniversalCtrlArraySize = 32; /*max liczba pozycji uniwersalnego nastawnika*/

/*uszkodzenia toru*/
/// <summary>Track damage flag: rail wear.</summary>
static int const dtrack_railwear = 2;
/// <summary>Track damage flag: free / loose rail.</summary>
static int const dtrack_freerail = 4;
/// <summary>Track damage flag: thin (worn-out) rail.</summary>
static int const dtrack_thinrail = 8;
/// <summary>Track damage flag: bent rail.</summary>
static int const dtrack_railbend = 16;
/// <summary>Track damage flag: vegetation overgrowth.</summary>
static int const dtrack_plants = 32;
/// <summary>Track damage flag: track impassable for movement.</summary>
static int const dtrack_nomove = 64;
/// <summary>Track damage flag: rails missing entirely.</summary>
static int const dtrack_norail = 128;

/// <summary>The damage of a vehicle, DamageFlag. A bit means one thing for a locomotive and another for a wagon,
/// where two values share it. The numbers are the ones of the SetDamage command of the scenery.</summary>
enum class VehicleDamage : unsigned
{
	thinWheel = 0x1, // a locomotive: a wheel worn thin
	loadShift = 0x1, // a wagon: the load shifted
	wheelWear = 0x2, // the wheels worn
	bearing = 0x4, // a bearing failed
	coupling = 0x8, // the coupling broken
	ventilator = 0x10, // an electric locomotive: a ventilator failed
	loadDamage = 0x10, // a wagon: the load damaged
	engine = 0x20, // a locomotive: the engine failed
	loadDestroyed = 0x20, // a wagon: the load destroyed
	axle = 0x40, // an axle broken
	derailed = 0x80, // off the rails
	pantograph = 0x100, // a pantograph broken
};
template <> struct IsEnumSetKind<VehicleDamage> : std::true_type
{
};
using DamageSet = EnumSet<VehicleDamage>;

// the faults of the equipment of a vehicle the scenery or the network sets (TDynamicObject::Damage()), in the numbers of
// the messages that carry them
enum class EquipmentFault : unsigned
{
	differentialRelay = 0x1, // the differential relay tripped: the line breaker opens and the fuse with it
	control = 0x2, // the control: the line contactors open and the start doesn't go on
	converter = 0x4, // the converter locked
	compressor = 0x8, // the compressor locked
	camshaft = 0x10, // the camshaft locked: the controller doesn't step
	emergencyBrake = 0x20, // an emergency brake application, which does nothing more yet
};
template <> struct IsEnumSetKind<EquipmentFault> : std::true_type
{
};
using EquipmentFaultSet = EnumSet<EquipmentFault>;

/// <summary>Reason for a derailment event.</summary>
enum DerailReason
{
	/// <summary>No derailment.</summary>
	NONE = 0,
	/// <summary>End of track reached.</summary>
	END_OF_TRACK = 1, // Ra: powód wykolejenia: brak szyn
	/// <summary>Speed too high for curve (overturn).</summary>
	TOO_HIGH_SPEED = 2, // Ra: powód wykolejenia: przewrócony na łuku
	/// <summary>Track gauge does not match wheelset gauge.</summary>
	GAUGE_MISMATCH = 3, // Ra: powód wykolejenia: za szeroki tor
	/// <summary>Track type incompatible with this vehicle.</summary>
	WRONG_TRACK_TYPE = 4, // Ra: powód wykolejenia: nieodpowiednia trajektoria
	/// <summary>Collision with another vehicle.</summary>
	COLLISION = 5, //     powód wykolejenia: zderzenie z innym pojazdem
	/// <summary>Trailing through a switch with a movable nose set the other way.</summary>
	TRAILED_SWITCH = 6, // powód wykolejenia: rozprucie rozjazdu z ruchomym dziobem
	/// <summary>Climbed onto the vehicle it hit, its end crushed (physics.collisions new).</summary>
	COLLISION_OVERRIDE = 7, // najechanie
	/// <summary>Pushed off the track by the force pressing its end (physics.collisions new).</summary>
	COLLISION_PUSHED_OFF = 8, // wyciśnięcie z toru
};

/*wagi prawdopodobienstwa dla funkcji FuzzyLogic*/
/// <summary>Fuzzy-logic probability weight: electric engine general problem.</summary>
#define p_elengproblem (1e-02)
/// <summary>Fuzzy-logic probability weight: electric engine damage.</summary>
#define p_elengdamage (1e-01)
/// <summary>Fuzzy-logic probability weight: coupler damage.</summary>
#define p_coupldmg (2e-03)
/// <summary>Fuzzy-logic probability weight: derailment.</summary>
#define p_derail (1e-03)
/// <summary>Fuzzy-logic probability weight: acceleration-related event.</summary>
#define p_accn (1e-01)
/// <summary>Fuzzy-logic probability weight: damage caused by wheel slip.</summary>
#define p_slippdmg (1e-03)

/// <summary>Vehicle ends — front or rear (mutually exclusive). The numbers are the ones of the formats (the
/// couplers of the .scn, the network) and the places in a <see cref="ByEnd"/>.</summary>
enum class VehicleEnd : int
{
	/// <summary>Front end.</summary>
	front = 0,
	/// <summary>Rear end.</summary>
	rear = 1
};

/// <summary>Vehicle sides — right or left (mutually exclusive), the places in a <see cref="BySide"/>.</summary>
enum class VehicleSide : int
{
	/// <summary>Right side.</summary>
	right = 0,
	/// <summary>Left side.</summary>
	left = 1
};

/// <summary>Both ends and both sides, to go through them.</summary>
constexpr std::array VehicleEnds{VehicleEnd::front, VehicleEnd::rear};
constexpr std::array VehicleSides{VehicleSide::right, VehicleSide::left};

/// <summary>The other end of the vehicle.</summary>
constexpr VehicleEnd Opposite(VehicleEnd const vehicleEnd)
{
	using enum VehicleEnd;
	return vehicleEnd == front ? rear : front;
}

/// <summary>The other side of the vehicle.</summary>
constexpr VehicleSide Opposite(VehicleSide const vehicleSide)
{
	using enum VehicleSide;
	return vehicleSide == right ? left : right;
}

/// <summary>The number of the end or the side, where a format or a count needs it.</summary>
constexpr int NumberOf(VehicleEnd const vehicleEnd)
{
	return static_cast<int>(vehicleEnd);
}

constexpr int NumberOf(VehicleSide const vehicleSide)
{
	return static_cast<int>(vehicleSide);
}

/// <summary>The end of the given number (0 front, 1 rear), as the formats have it; the number is kept as it is.</summary>
constexpr VehicleEnd EndOf(int const number)
{
	return static_cast<VehicleEnd>(number);
}

/// <summary>The side of the given number (0 right, 1 left); the number is kept as it is.</summary>
constexpr VehicleSide SideOf(int const number)
{
	return static_cast<VehicleSide>(number);
}

/// <summary>The end of the vehicle the cab of the given number is at (CabActive, CabOccupied): cab 1 at the front,
/// cab -1 at the rear; none for 0, no cab.</summary>
constexpr std::optional<VehicleEnd> CabEnd(int const cab)
{
	if (cab > 0)
	{
		return VehicleEnd::front;
	}
	if (cab < 0)
	{
		return VehicleEnd::rear;
	}
	return std::nullopt;
}

/// <summary>The end a pantograph of the model counts for, by its number among the pantograph animations: the even
/// ones the front (Pantographs[front], PantFrontVolt), the odd ones the rear.</summary>
constexpr VehicleEnd PantographEnd(int const index)
{
	return (index & 1) != 0 ? VehicleEnd::rear : VehicleEnd::front;
}

/// <summary>Two values, one for each end or side of a vehicle, indexed by the enum; by a number too, where a loop
/// counts them.</summary>
template <typename Key, typename Value>
struct EnumPair : std::array<Value, 2>
{
	using std::array<Value, 2>::operator[];
	constexpr Value &operator[](Key const key)
	{
		return std::array<Value, 2>::operator[](static_cast<std::size_t>(key));
	}
	constexpr Value const &operator[](Key const key) const
	{
		return std::array<Value, 2>::operator[](static_cast<std::size_t>(key));
	}
};

template <typename Value>
using ByEnd = EnumPair<VehicleEnd, Value>;
template <typename Value>
using BySide = EnumPair<VehicleSide, Value>;

/// <summary>The kinds of connection a coupling between two vehicles makes. The numbers are the ones of the scenery
/// files and the vehicle definitions (AllowedFlag, the coupling of a vehicle in a train), where they add up.</summary>
enum class Coupling : unsigned
{
	none = 0x0, // the vehicles only see each other (virtual)
	coupler = 0x1, // the mechanical coupler
	brakeHose = 0x2, // the brake pipe
	control = 0x4, // the control cable of the multiple unit
	highVoltage = 0x8, // the high voltage cable of the traction supply
	gangway = 0x10, // the gangway for the passengers
	mainHose = 0x20, // the main reservoir pipe (8 bar, yellow)
	heating = 0x40, // the high voltage cable of the train heating
	permanent = 0x80, // not parted by usual shunting (between the sections of a unit); negative in a definition
	power24v = 0x100, // the 24 V cable
	power110v = 0x200, // the 110 V cable
	power3x400v = 0x400, // the 3x400 V cable
};

/// <summary>A set of the kinds of connection of a coupling: what a coupling joins, what a vehicle allows, what a
/// command needs to pass.</summary>
template <> struct IsEnumSetKind<Coupling> : std::true_type
{
};
using CouplingSet = EnumSet<Coupling>;

/// <summary>Range of effect for a control command (mutually exclusive).</summary>
enum class range_t
{
	/// <summary>Affects only this vehicle.</summary>
	local,
	/// <summary>Affects this multiple-unit (vehicles permanently coupled into a unit).</summary>
	unit,
	/// <summary>Affects the entire consist.</summary>
	consist
};
/// <summary>State of the door closure signalling (SOD) of a vehicle or a consist, ordered from the least to the most
/// severe: the state of a consist is the most severe state of its vehicles.</summary>
enum class door_closure_t
{
	/// <summary>No doors worked by the crew: the vehicle doesn't take part in the signalling.</summary>
	none,
	/// <summary>All doors closed and locked: they can't be opened.</summary>
	locked,
	/// <summary>All doors closed, but released: a permit is given, or no lock holds them shut.</summary>
	released,
	/// <summary>A door is open, or not fully closed yet.</summary>
	open
};
/// <summary>Whether the door closure signalling lamp is lit: steadily for locked doors, in the lit phase of the
/// blinking for released ones, never with a door open or with no doors signalled.</summary>
bool door_closure_lamp(door_closure_t const State, bool const BlinkLit);
/// <summary>Possible settings for an enable/disable input pair (mutually exclusive).</summary>
enum class operation_t
{
	/// <summary>No input.</summary>
	none = 0,
	/// <summary>Enable input held active.</summary>
	enable,
	/// <summary>Disable input held active.</summary>
	disable,
	/// <summary>Enable button press transition (rising edge).</summary>
	enable_on,
	/// <summary>Enable button release transition.</summary>
	enable_off,
	/// <summary>Disable button press transition.</summary>
	disable_on,
	/// <summary>Disable button release transition.</summary>
	disable_off,
};
/// <summary>What else the line contactors of a vehicle need before they can close (LineContactorsInterlock in the Cntrl. section).</summary>
enum class line_contactors_interlock
{
	/// <summary>Nothing more, the legacy behaviour.</summary>
	none,
	/// <summary>The converter of the vehicle itself running, where it drives the traction motor fans (ET42).</summary>
	converter,
	/// <summary>The traction motor blowers of the vehicle running.</summary>
	motor_blowers
};
/// <summary>Auto-start method for ancillary devices (mutually exclusive).</summary>
enum class start_t
{
	/// <summary>Device cannot be started.</summary>
	disabled,
	/// <summary>Manual start only.</summary>
	manual,
	/// <summary>Starts automatically.</summary>
	automatic,
	/// <summary>Manual start with automatic fallback.</summary>
	manualwithautofallback,
	/// <summary>Driven by the converter state.</summary>
	converter,
	/// <summary>Driven by the battery state.</summary>
	battery,
	/// <summary>Driven by direction selector state.</summary>
	direction
};
/// <summary>Bit flags representing vehicle external lights (positions and types). Combinable.</summary>
struct light
{
	/// <summary>Headlight, left.</summary>
	static constexpr int headlight_left{1 << 0};
	/// <summary>Red marker, left.</summary>
	static constexpr int redmarker_left{1 << 1};
	/// <summary>Headlight, upper centre.</summary>
	static constexpr int headlight_upper{1 << 2};
	// TBD, GE#651: redmarker_upper support?
	/// <summary>Headlight, right.</summary>
	static constexpr int headlight_right{1 << 4};
	/// <summary>Red marker, right.</summary>
	static constexpr int redmarker_right{1 << 5};
	/// <summary>Rear-end markers (combined).</summary>
	static constexpr int rearendsignals{1 << 6};
	/// <summary>Auxiliary light, left (e.g. ditch light).</summary>
	static constexpr int auxiliary_left{1 << 7};
	/// <summary>Auxiliary light, right.</summary>
	static constexpr int auxiliary_right{1 << 8};
	/// <summary>High-beam headlight, left.</summary>
	static constexpr int highbeamlight_left{1 << 9};
	/// <summary>High-beam headlight, right.</summary>
	static constexpr int highbeamlight_right{1 << 10};
	/// <summary>High-beam headlight, upper centre.</summary>
	static constexpr int highbeamlight_upper{1 << 11};
};

/// <summary>The cab interior light a position of the light preset selector sets (eu07/maszyna#529).</summary>
struct lights_preset_cablight
{
	// bits of the optional third column of a LightsList row
	/// <summary>The cab light is on.</summary>
	static constexpr int light_on{1 << 0};
	/// <summary>The cab light is dimmed.</summary>
	static constexpr int light_dimmed{1 << 1};
	bool light{false};
	bool dim{false};
};

/// <summary>Door operation method (who controls them and how) — mutually exclusive.</summary>
enum class control_t
{
	/// <summary>Local; passengers operate manually, doors open/close for the duration of loading.</summary>
	passenger, // local, opened/closed for duration of loading
	/// <summary>Remote; driver-operated.</summary>
	driver, // remote, operated by the driver
	/// <summary>Local autonomous; close when the vehicle moves and/or after a timeout.</summary>
	autonomous, // local, closed when vehicle moves and/or after timeout
	/// <summary>Remote; conductor-operated.</summary>
	conductor, // remote, operated by the conductor
	/// <summary>Primarily manual but also responds to remote control.</summary>
	mixed // primary manual but answers also to remote control
};
/*typ hamulca elektrodynamicznego*/
/// <summary>Electrodynamic-brake type: no ED brake.</summary>
static int const dbrake_none = 0;
/// <summary>Electrodynamic-brake type: passive (always on while moving).</summary>
static int const dbrake_passive = 1;
/// <summary>Electrodynamic-brake type: switchable (driver toggles).</summary>
static int const dbrake_switch = 2;
/// <summary>Electrodynamic-brake type: reversal (engaged via reverser).</summary>
static int const dbrake_reversal = 4;
/// <summary>Electrodynamic-brake type: automatic (engages from main brake).</summary>
static int const dbrake_automatic = 8;

/*dzwieki*/
/// <summary>Bit flags identifying sound events emitted by a vehicle. Combinable.</summary>
struct sound
{
	/// <summary>No sound event.</summary>
	static constexpr int none{0};
	/// <summary>Generic "loud" event flag (e.g. impact / forced action).</summary>
	static constexpr int loud{1 << 0};
	/// <summary>Coupler stretching to its limit.</summary>
	static constexpr int couplerstretch{1 << 1};
	/// <summary>Buffer clash (vehicles colliding).</summary>
	static constexpr int bufferclash{1 << 2};
	/// <summary>Contactor / relay clicking.</summary>
	static constexpr int relay{1 << 3};
	/// <summary>Series-parallel switch operating.</summary>
	static constexpr int parallel{1 << 4};
	/// <summary>Field-shunt contactor operating.</summary>
	static constexpr int shuntfield{1 << 5};
	/// <summary>Generic pneumatic event.</summary>
	static constexpr int pneumatic{1 << 6};
	/// <summary>Coupling detached.</summary>
	static constexpr int detach{1 << 7};
	/// <summary>Mechanical coupler attached.</summary>
	static constexpr int attachcoupler{1 << 8};
	/// <summary>Brake hose attached.</summary>
	static constexpr int attachbrakehose{1 << 9};
	/// <summary>Main air hose attached.</summary>
	static constexpr int attachmainhose{1 << 10};
	/// <summary>Control cable attached.</summary>
	static constexpr int attachcontrol{1 << 11};
	/// <summary>Gangway attached.</summary>
	static constexpr int attachgangway{1 << 12};
	/// <summary>Heating cable attached.</summary>
	static constexpr int attachheating{1 << 13};
	/// <summary>Adapter piece attached to coupler.</summary>
	static constexpr int attachadapter{1 << 14};
	/// <summary>Adapter piece removed from coupler.</summary>
	static constexpr int removeadapter{1 << 15};
	/// <summary>Permission to open the doors of the left side granted.</summary>
	static constexpr int doorpermitleft{1 << 16};
	/// <summary>Permission to open the doors of the right side granted.</summary>
	static constexpr int doorpermitright{1 << 17};
};

/// <summary>Bit flags for the customizable reset button — which protective relay it resets. Combinable.</summary>
struct relay_t
{
	/// <summary>Main circuit ground-fault relay.</summary>
	static constexpr int maincircuitground{1 << 0};
	/// <summary>Auxiliary circuit ground-fault relay.</summary>
	static constexpr int auxiliarycircuitground{1 << 1};
	/// <summary>Traction motor overload relay.</summary>
	static constexpr int tractionnmotoroverload{1 << 2};
	/// <summary>Primary converter overload relay.</summary>
	static constexpr int primaryconverteroverload{1 << 3};
	/// <summary>Secondary converter overload relay.</summary>
	static constexpr int secondaryconverteroverload{1 << 4};
	/// <summary>Ventilator overload relay.</summary>
	static constexpr int ventillatoroverload{1 << 5};
	/// <summary>Heating overload relay.</summary>
	static constexpr int heatingoverload{1 << 6};
	/// <summary>Electrodynamic-brake overload relay.</summary>
	static constexpr int electrodynamicbrakesoverload{1 << 7};
};

/// <summary>Bit flags for actions triggered on cab activation / deactivation. Combinable.</summary>
struct activation
{
	/// <summary>Engage the emergency brake.</summary>
	static constexpr int emergencybrake{1 << 0};
	/// <summary>Operate cab mirrors.</summary>
	static constexpr int mirrors{1 << 1};
	/// <summary>Raise the pantographs.</summary>
	static constexpr int pantographsup{1 << 2};
	/// <summary>Switch on red end-of-train markers.</summary>
	static constexpr int redmarkers{1 << 3};
	/// <summary>Set door-open permit.</summary>
	static constexpr int doorpermition{1 << 4};
	/// <summary>Engage the spring brake.</summary>
	static constexpr int springbrakeon{1 << 5};
	/// <summary>Release the spring brake.</summary>
	static constexpr int springbrakeoff{1 << 6};
	/// <summary>Place the reverser in neutral.</summary>
	static constexpr int neutraldirection{1 << 7};
};

/// <summary>The vehicles the code handles in a way of their own, by the Type of the Param section of the .fiz
/// (TrainType). A vehicle is of one of them; a .fiz type not listed is generic.</summary>
enum class train_type
{
	/// <summary>No handling of its own.</summary>
	generic,
	/// <summary>Electric multiple unit (Type=EZT).</summary>
	emu,
	/// <summary>Diesel multiple unit (Type=DMU).</summary>
	dmu,
	/// <summary>ET22 locomotive (Type=ET22, since the Megapack).</summary>
	et22,
	/// <summary>ET40 locomotive.</summary>
	et40,
	/// <summary>ET41 locomotive.</summary>
	et41,
	/// <summary>ET42 locomotive.</summary>
	et42,
	/// <summary>EP05 locomotive.</summary>
	ep05,
	/// <summary>SN61 railcar: the physics has nothing of its own for it; the AI, after setting the direction, moves the master controller up to a position with engine torque so the engine doesn't stall (TController::DirectionForward()).</summary>
	sn61,
	/// <summary>Pseudo-diesel (an electric drivetrain with the input model of a diesel).</summary>
	pseudodiesel,
	/// <summary>Škoda 181 and 182 locomotives (Type=181 or 182).</summary>
	skoda181,
};

/// <summary>Brake-of-mode flag: PS (pneumatic, primary).</summary>
static int const bom_PS = 1;
/// <summary>Brake-of-mode flag: PN (pneumatic, no electrodynamic).</summary>
static int const bom_PN = 2;
/// <summary>Brake-of-mode flag: EP (electro-pneumatic).</summary>
static int const bom_EP = 4;
/// <summary>Brake-of-mode flag: MED (mixed pneumatic+ED).</summary>
static int const bom_MED = 8;

/// <summary>Compressor parameter list — indices into the compressor programmer table.</summary>
enum class TCompressorList // lista parametrów w programatorze sprężarek
{ // pozycje kolejne
  /// <summary>Compressor enable permission (0/1).</summary>
	cl_Allow = 0, // zezwolenie na pracę sprężarek
	              /// <summary>Compressor output multiplier.</summary>
	cl_SpeedFactor = 1, // mnożnik wydajności
	                    /// <summary>Pressure-switch lower threshold multiplier.</summary>
	cl_MinFactor = 2, // mnożnik progu załącznika ciśnieniowego
	                  /// <summary>Pressure-switch upper threshold multiplier.</summary>
	cl_MaxFactor = 3 // mnożnik progu wyłącznika ciśnieniowego
};

/// <summary>3-D position in world coordinates [m].</summary>
struct TLocation
{
	/// <summary>X coordinate.</summary>
	double X;
	/// <summary>Y coordinate (vertical).</summary>
	double Y;
	/// <summary>Z coordinate.</summary>
	double Z;
};

/// <summary>Euler-angle rotation (radians) around X / Y / Z axes.</summary>
struct TRotation
{
	/// <summary>Rotation around X axis.</summary>
	double Rx;
	/// <summary>Rotation around Y axis.</summary>
	double Ry;
	/// <summary>Rotation around Z axis.</summary>
	double Rz;
};

/// <summary>Vehicle bounding box (width × length × height [m]).</summary>
struct TDimension
{
	/// <summary>Width.</summary>
	double W = 0.0;
	/// <summary>Length.</summary>
	double L = 0.0;
	/// <summary>Height.</summary>
	double H = 0.0;
};

/// <summary>A pending command queued for the vehicle, with its arguments and propagation rules.</summary>
struct TCommand
{
	/// <summary>The command.</summary>
	VehicleCommand Command{VehicleCommand::none};
	/// <summary>The command as it came, where it came as text (an event, a script): the AI reads it.</summary>
	std::string Text;
	/// <summary>The name of the load of Load= and UnLoad=.</summary>
	std::string Argument;
	/// <summary>First numeric argument.</summary>
	double Value1 = 0.0; /*argumenty komendy*/
	/// <summary>Second numeric argument.</summary>
	double Value2 = 0.0;
	/// <summary>Coupling flag controlling how the command propagates between vehicles.</summary>
	CouplingSet couplings{Coupling::control}; // the couplings the command passes through
	/// <summary>World-space location associated with the command.</summary>
	TLocation Location;
};

/*tory*/
/// <summary>Geometric shape of a track segment under the vehicle.</summary>
struct TTrackShape
{ /*ksztalt odcinka*/
	/// <summary>Curvature radius [m]; 0 means straight track.</summary>
	double R = 0.0; // promien
	/// <summary>Segment length [m].</summary>
	double Len = 0.0; // dlugosc
	/// <summary>Track gradient (rise/run).</summary>
	double dHtrack = 0.0; // nachylenie
	/// <summary>Track cant / superelevation.</summary>
	double dHrail = 0.0; // przechylka
	/// <summary>Lateral curvature of the track unevenness under the vehicle [1/m], see world/TrackUneven.h.</summary>
	double uneven_curvature = 0.0;
	/// <summary>Cross level unevenness of the track [mm].</summary>
	double uneven_cross = 0.0;
	/// <summary>Curvature a buckle of the track adds under the body [1/m], positive with the curve, see world/TrackBuckle.h.</summary>
	double buckle_curvature = 0.0;
};

/// <summary>Per-segment track parameters: gauge, friction, category, load capacity, damage.</summary>
struct TTrackParam
{ /*parametry odcinka - szerokosc, tarcie statyczne, kategoria,  obciazalnosc w t/os, uszkodzenia*/
	/// <summary>Track gauge / width [m].</summary>
	double Width = 0.0;
	/// <summary>Static friction coefficient on this segment.</summary>
	double friction = 0.0;
	/// <summary>The friction of the segment with a dry clean rail, what the weather took friction down from (the sand gives back a share of it); 0 where not known.</summary>
	double friction_dry = 0.0;
	/// <summary>Track category bit flags.</summary>
	int CategoryFlag = 0;
	/// <summary>Track-quality bit flags.</summary>
	int QualityFlag = 0;
	/// <summary>Track-damage bit flags (dtrack_*).</summary>
	int DamageFlag = 0;
	/// <summary>Maximum allowed velocity on this segment (used by AI driver).</summary>
	double Velmax; /*dla uzytku maszynisty w ai_driver*/
	/// <summary>Snow lying on the track which the axles of the vehicle run into [m over the ground] (TDynamicObject::meet_snow()), and its density [kg/m3].</summary>
	double snow = 0.0;
	double snow_density = 0.0;
	/// <summary>Name of the track, for the log; nullptr where there is none.</summary>
	std::string const *Name = nullptr;
};

/// <summary>The weather the vehicle runs in (physics/weatherphysics.h), set by its TDynamicObject every step; calm, dry and 15 degrees by default.</summary>
struct TWeatherParam
{
	/// <summary>The rain falling on the vehicle, 0..1 (none in a tunnel).</summary>
	double rain = 0.0;
	/// <summary>The snow around the running gear: falling, blown along the ground or thrown up from the track, 0..1.</summary>
	double snow = 0.0;
	/// <summary>Air temperature [degrees C].</summary>
	double temperature = 15.0;
	/// <summary>The wind towards the front of the vehicle, and across it [m/s].</summary>
	double wind_along = 0.0;
	double wind_across = 0.0;
	/// <summary>Density of the air, a share of the one at 15 degrees C.</summary>
	double air_density = 1.0;
};

/// <summary>Traction-supply parameters at the vehicle's current location.</summary>
struct TTractionParam
{
	/// <summary>Catenary voltage [V].</summary>
	double TractionVoltage = 0.0; /*napiecie*/
	/// <summary>Catenary frequency [Hz] (0 for DC).</summary>
	double TractionFreq = 0.0; /*czestotliwosc*/
	/// <summary>Maximum current capacity [A].</summary>
	double TractionMaxCurrent = 0.0; /*obciazalnosc*/
	/// <summary>Pantograph-catenary contact resistance [Ω].</summary>
	double TractionResistivity = 0.0; /*rezystancja styku*/
};
/*powyzsze parametry zwiazane sa z torem po ktorym aktualnie pojazd jedzie*/

// what a horn needs to sound: air from the main reservoir, or the low voltage
enum class horn_supply
{
	air,
	electric
};

/// <summary>High-level brake-system family.</summary>
enum class TBrakeSystem
{
	/// <summary>Individual (vehicle-only) brake.</summary>
	Individual,
	/// <summary>Pneumatic brake (Westinghouse-style).</summary>
	Pneumatic,
	/// <summary>Electro-pneumatic brake.</summary>
	ElectroPneumatic
};
/// <summary>Brake-system subtype identifying the manufacturer's distributor family.</summary>
enum class TBrakeSubSystem
{
	ss_None,
	ss_W,
	ss_K,
	ss_KK,
	ss_Hik,
	ss_ESt,
	ss_KE,
	ss_LSt,
	ss_MT,
	ss_Dako
};
/// <summary>Specific brake-distributor (valve) model.</summary>
enum class TBrakeValve
{
	NoValve,
	W,
	W_Lu_VI,
	W_Lu_L,
	W_Lu_XR,
	K,
	Kg,
	Kp,
	Kss,
	Kkg,
	Kkp,
	Kks,
	Hikg1,
	Hikss,
	Hikp1,
	KE,
	SW,
	EStED,
	NESt3,
	ESt3,
	LSt,
	ESt4,
	ESt3AL2,
	EP1,
	EP2,
	M483,
	CV1_L_TR,
	CV1,
	CV1_R,
	Other
};
/// <summary>Specific driver's brake-handle model (cab valve).</summary>
enum class TBrakeHandle
{
	NoHandle,
	West,
	FV4a,
	M394,
	M254,
	FVE408,
	FVel6,
	D2,
	Knorr,
	FD1,
	BS2,
	testH,
	St113,
	MHZ_P,
	MHZ_T,
	MHZ_EN57,
	MHZ_K5P,
	MHZ_K8P,
	MHZ_6P
};
/// <summary>Type of the auxiliary (independent) brake.</summary>
enum class TLocalBrake
{
	NoBrake,
	ManualBrake,
	PneumaticBrake,
	HydraulicBrake
};
/// <summary>Brake delay parameter table (apply/release for passenger and freight).</summary>
using TBrakeDelayTable = std::array<double, 4>;

/// <summary>One row of the brake pressure / pipe pressure / flow-speed table for a brake handle position.</summary>
struct TBrakePressure
{
	/// <summary>Brake pipe pressure target [bar].</summary>
	double PipePressureVal = 0.0;
	/// <summary>Brake cylinder pressure target [bar].</summary>
	double BrakePressureVal = 0.0;
	/// <summary>Flow speed (orifice scaling).</summary>
	double FlowSpeedVal = 0.0;
	/// <summary>Brake system this entry applies to.</summary>
	TBrakeSystem BrakeType = TBrakeSystem::Pneumatic;
};

/// <summary>Brake pressure table indexed by handle position.</summary>
using TBrakePressureTable = std::map<int, TBrakePressure>;

/// <summary>Engine / drive type.</summary>
enum class TEngineType
{
	None,
	Dumb,
	WheelsDriven,
	ElectricSeriesMotor,
	ElectricInductionMotor,
	DieselEngine,
	SteamEngine,
	DieselElectric,
	Main
};
/// <summary>The word of the .fiz for the given kind of drive, "None" for a vehicle without one.</summary>
std::string_view EngineTypeName(TEngineType type);
/// <summary>Form of energy supplied by the power source.</summary>
enum class TPowerType
{
	NoPower,
	BioPower,
	MechPower,
	ElectricPower,
	SteamPower
};
/// <summary>Fuel type for combustion engines.</summary>
enum class TFuelType
{
	Undefined,
	Coal,
	Oil
};

class TDynamicObject;
struct neighbour_data
{
	TDynamicObject *vehicle{nullptr}; // detected obstacle
	int vehicle_end{-1}; // facing end of the obstacle
	// the distance with no vehicle found: farther than any check of it looks, so that they needn't ask whether there is one. not a
	// negative number, which tells how deep the ends are pressed into each other
	static constexpr float noObstacle{10000.f};
	float distance{noObstacle}; // distance to the obstacle [m]
	// physics.derailment new, either vehicle off the track: the distance is between the ends where they are, and it
	// changes with the moves of the vehicles (along their own axes, as V() and MoveLength() go) by these shares of them,
	// rather than as along a track. see physics::Vehicle::coupler_gap_change()
	bool off_track{false};
	double own_share{0.0};
	double other_share{0.0};
	// the length of the vehicle there (its Dim.L), taken when it was found: the checks of the derailments read it in each
	// step, and the other vehicle lies elsewhere in memory
	double other_length{0.0};

	// the facing end of the obstacle there is
	VehicleEnd FacingEnd() const
	{
		return static_cast<VehicleEnd>(vehicle_end);
	}
};
