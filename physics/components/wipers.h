/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the windscreen wipers of a vehicle, held by physics::Vehicle as wipers. as the parts of the main circuit (maincircuit.h):
// the definition (WiperList: of the .fiz) in `config`, the switches and the arms behind queries and operations. the vehicle
// in the scenery runs their step, turns the arms of its model and plays the sounds from what the step reports

#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <optional>
#include <vector>

namespace physics
{

// what drives the wipers: an electric motor parks a wiper switched off, the air of a pneumatic drive stops where its valve
// closes
enum class WiperDrive
{
	electric,
	pneumatic
};

// the switches of the wipers: one for all of them, one (a valve, a knob) for each wiper, or one for each group of them (Groups)
enum class WiperControl
{
	common,
	single,
	groups
};

// a position of a wiper switch, a row of WiperList
struct WiperScheme
{
	std::uint8_t mask{0}; // the wipers working, bit n for the wiper n; under a common switch counted from the active cab
	double strokeTime{0.0}; // of one stroke, out or back [s]
	double interval{0.0}; // the wait in the park position before the next stroke [s]
	double outBackDelay{0.0}; // the wait at the far end before the stroke back [s]
};

// what the wipers need to know in the step
struct WiperSupply
{
	int cabActive{0}; // the cab the common switch is used from, 0 none
	bool batteryOn{false}; // the power of the electric drive
	double mainReservoirPressure{0.0}; // the air of the pneumatic drive [bar]
};

// what a wiper did in the step, for the sounds of the vehicle
struct WiperMotion
{
	bool strokeOut{false}; // went out on its drive
	bool strokeBack{false}; // went back on its drive (not the return of an electric wiper switched off)
	bool atEnd{false}; // stands at the far end after the step
	bool atPark{false}; // stands in the park position after the step
	bool movedByAir{false}; // a pneumatic wiper moved by its air
};

class Wipers
{
  public:
	// the wipers with switches, cut-off valves and drive handles of their own in the cab
	static constexpr int controlCount{4};

	struct Config
	{
		std::array<WiperScheme, 16> schemes{}; // the rows of WiperList: the positions of the switches
		int positions{0}; // Size: how many of the rows the switches go through
		int defaultPosition{0}; // Default: of the switches as the vehicle is placed
		double angle{45.0}; // Angle: the sweep [deg], turned the other way for every other wiper
		std::array<std::optional<double>, controlCount> angles{}; // Angle1 .. Angle4: the sweep of the wiper as given
		WiperDrive drive{WiperDrive::electric}; // Drive=Electric|Pneumatic
		WiperControl control{WiperControl::common}; // Control=Common|Single|Groups
		// Groups=1,1,2,2: under Control=Groups the switch (1 .. controlCount) each wiper works by, in their order, as the two
		// desks of a cab working two wipers each; the switch takes the reducer of the group too (its knob wiperNreducer:).
		// a wiper not listed goes by the common switch. -1 none
		std::array<int, 16> groups{-1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1};
		double minPressure{0.0}; // MinPress: of the main reservoir a pneumatic wiper works above [bar]
		double manualStrokeTime{1.0}; // ManualTime: of one stroke of a pneumatic wiper moved by its handle [s]
		// CabWipers: how many wipers each cab of a vehicle with a cab at each end has at its glass, the first ones at the front
		// cab, the next ones at the rear one; 0 (or all of them: one cab) not given. with it the channels of the masks of the
		// glasses follow the wipers of the cab the crew is in, counted alike in both cabs, so the two cabs (one model) take one
		// mask (MaskChannelWiper())
		int cabWipers{0};
		// ReducerMax: the outlet of the reducer valves of pneumatic wipers, one for each wiper, at the full setting of its knob
		// [bar], 0 none. with them the wipers work on the air of their reducers, and their strokes take as long as their rows
		// say at the full setting, longer as the pressure over MinPress falls (Wipers::StrokeSlowdown())
		double reducerMaxPressure{0.0};
	};
	Config config;

	// the arms of the model, as many as it animates
	void Fit(int count);
	int Count() const { return static_cast<int>(arms.size()); }
	// the wiper a channel of the masks of the glasses follows (0 R .. 3 A), -1 none, of the count wipers of the vehicle, the
	// masks read in the cab (1 the front one, -1 the rear one, 0 none). by default the wipers counted from the end of that cab:
	// in the front cab the first one first, in the rear cab the last one first. with cabWipers (CabWipers, fewer than count)
	// only the wipers of that cab: the first cabWipers of them in the front cab, the next ones in the rear one, in their order
	static int MaskChannelWiper(int channel, int count, int cab, int cabWipers);
	// CabWipers given for a vehicle of count wipers: the masks follow the wipers of a cab
	static bool MaskByCab(int count, int cabWipers) { return cabWipers > 0 && cabWipers < count; }
	// of the given wiper: 0 parked .. 1 at the far end, and whether it goes back
	double const &Position(int wiper) const;
	bool IsReturning(int wiper) const { return wiper >= 0 && wiper < Count() && arms[wiper].returning; }
	// the sweep of the given wiper [deg]
	double Angle(int wiper) const;

	// the switches set as the vehicle is placed
	void SetToDefault();
	// the common switch, moved by delta positions within the rows; returns whether it moved
	int const &SelectorPosition() const { return selector; }
	bool StepSelector(int delta);
	// whether the given switch (0 .. controlCount - 1) is one of its own: of a wiper (Control=Single) or of a group of them
	// (Control=Groups); otherwise it is the common switch
	bool HasOwnSwitch(int control) const
	{
		return config.control != WiperControl::common && control >= 0 && control < controlCount;
	}
	// the switch the given wiper works by (0 .. controlCount - 1), -1 the common one
	int SwitchOf(int wiper) const;
	// the given switch (0 .. controlCount - 1); under a common switch that one
	int const &SelectorPosition(int control) const;
	bool StepSelector(int control, int delta);
	// the valve that cuts the given wiper off its drive, or its isolating switch: a wiper cut off stops where it is, electric
	// or pneumatic
	bool const &IsCutOff(int wiper) const { return cutOff[wiper]; }
	void ToggleCutOff(int wiper) { cutOff[wiper] = !cutOff[wiper]; }
	// the handle on the drive of a pneumatic wiper held: it strokes out and back while held, and ends the stroke it is on
	// when let go. only a pneumatic wiper whose air doesn't drive it now moves by hand
	void HoldHandle(int wiper, bool state) { handleHeld[wiper] = state; }
	// the handle dragged with the mouse (drag: of its wiperNdrive: in the .mmd) towards the given position, 0 parked .. 1 at
	// the far end: the wiper follows it no faster than a stroke in ManualTime, and stays where the handle is let go (nullopt).
	// as the handle held, it moves only a pneumatic wiper whose air doesn't drive it now
	void DragHandle(int wiper, std::optional<double> position) { handleDrag[wiper] = position; }
	// the reducer valves of pneumatic wipers (ReducerMax), one for each wiper (under Control=Groups one for each group), set
	// by its knob (0 .. controlCount - 1) from 0 (closed) to 1 (its full outlet); a wiper past the knobs goes on a reducer
	// open fully
	bool HasReducer() const { return config.drive == WiperDrive::pneumatic && config.reducerMaxPressure > config.minPressure; }
	double ReducerSetting(int knob) const { return knob >= 0 && knob < controlCount ? reducerSettings[knob] : 1.0; }
	void SetReducer(int knob, double const setting) { reducerSettings[knob] = std::clamp(setting, 0.0, 1.0); }
	// the knob of the reducer of the given wiper, -1 none
	int ReducerOf(int wiper) const;
	// the pressure the air drives a pneumatic wiper with [bar]: of the main reservoir, through its reducer where there is one
	double DrivePressure(int wiper, double mainReservoirPressure) const;
	// how many times longer than its row says a stroke of a pneumatic wiper takes at the given pressure of its air: 1 without
	// a reducer, or at its full outlet; 0 when the air doesn't move the wipers
	double StrokeSlowdown(double pressure) const;
	static constexpr double slowestStroke{10.0}; // the slowest stroke of a wiper on the air of a reducer, times the stroke of its row

	// the step of the arms, by dt [s]; returns what each did
	std::vector<WiperMotion> const &Update(WiperSupply const &supply, double dt);

	// what a snapshot of the simulation keeps of them (physics/components/snapshot.cpp), put back as it was
	struct Snapshot
	{
		int selector{0};
		std::array<int, controlCount> selectors{};
		std::array<bool, controlCount> cutOff{};
		std::array<double, controlCount> reducerSettings{1.0, 1.0, 1.0, 1.0};
	};
	Snapshot TakeSnapshot() const { return {selector, selectors, cutOff, reducerSettings}; }
	void RestoreSnapshot(Snapshot const &state);

  private:
	enum class Handle
	{
		none,
		out,
		back
	};
	struct Arm
	{
		double position{0.0};
		bool returning{false}; // set at the far end, cleared in the park position
		double outTimer{0.0}; // since it was last parked [s]
		double parkTimer{0.0}; // since it was last at the far end [s]
		int workingPosition{0}; // the switch position an electric wiper works by, taken in the park position
		Handle handle{Handle::none}; // the stroke by hand of a pneumatic wiper
	};

	int currentPosition(int wiper) const
	{
		auto const control{SwitchOf(wiper)};
		return control >= 0 ? selectors[control] : selector;
	}
	int lastPosition() const { return std::max(config.positions - 1, 0); }
	bool isActive(int wiper, WiperSupply const &supply, double slowdown) const;
	double stallPressure() const;
	WiperMotion stepDriven(Arm &arm, int wiper, bool active, double dt, double slowdown) const;
	void stepByHand(Arm &arm, bool held, double dt) const;
	void stepDragged(Arm &arm, double target, double dt) const;

	std::vector<Arm> arms;
	std::vector<WiperMotion> motions;
	int selector{0};
	std::array<int, controlCount> selectors{};
	std::array<bool, controlCount> cutOff{};
	std::array<bool, controlCount> handleHeld{};
	std::array<std::optional<double>, controlCount> handleDrag{};
	std::array<double, controlCount> reducerSettings{1.0, 1.0, 1.0, 1.0};
};

} // namespace physics
