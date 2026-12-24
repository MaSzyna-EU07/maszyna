/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the driver's button of the field shunting of a diesel-electric whose field the driver shunts himself (AutoRelay=No), as
// the buttons PBL and PBP of the SM42 (S. Bolewski, E. Kowalczyk, "Lokomotywy spalinowe serii SM42", p. 39-40; the
// schematic 2.8 of "Schematy obwodów elektrycznych lokomotywy spalinowej serii SM/SP42"): the button closes the shunting
// contactors only on the positions of the master controller whose contacts (G13-G14 of the SM42, positions 6 and 7) are in
// its circuit, and only while the current relay of the shunting (PB, ShuntCurrentBlock and ShuntCurrentRelease) is
// released. the contactors then hold themselves past those contacts on any position, until the relay picks up (it takes
// the field back to full) or their circuit loses its supply. held by physics::Vehicle as fieldShuntButton. as the parts of
// the main circuit (maincircuit.h): the definition in `config`, the state behind queries

#pragma once

namespace physics
{

class FieldShuntButton
{
  public:
	struct Config
	{
		// ShuntButtonFirst and ShuntButtonLast: the first and the last position of the master controller on which the button
		// closes the shunting contactors; 0, no button
		int firstPosition{0};
		int lastPosition{0};
	};
	Config config;

	// having taken the controller back for the button, the driver goes on with it down to this share of the speed he began
	// at: the train slows down while the engine runs down, and held to the full speed he would notch up and begin again
	// for ever
	static constexpr double speedKept{0.9};
	// the current relay having taken back the field he shunted, the driver begins again only from this share of the speed:
	// at the speed itself the shunted motors take nearly the current the relay picks up at, so a train which doesn't gain
	// speed, as up a steep gradient, would trip it again and again for the whole climb. over it they take less
	static constexpr double speedAgain{1.1};

	// what the driver keeps of the button between his steps
	struct Attempt
	{
		bool begun{false}; // he took the controller back to a position of the button, for a press of it
		bool shunted{false}; // the field was shunted as he left the controls
		bool refused{false}; // the current relay took back the field he had shunted
		// his look before he acts: the field he left shunted is full again with the line contactors still closed, so the
		// relay took it back. with the contactors open the field is full anyway, and he starts anew
		void Look(bool const Shunted, bool const ContactorsClosed)
		{
			if (false == ContactorsClosed)
			{
				refused = false;
			}
			else if (shunted && false == Shunted)
			{
				refused = true;
			}
			shunted = Shunted;
		}
		// the field as he leaves the controls, what he took off himself with it
		void Leave(bool const Shunted) { shunted = Shunted; }
	};

	// what a driver notching up does about the button next (physics::Vehicle::FieldShuntButtonStep())
	enum class Step
	{
		none, // nothing: he notches up
		notchBack, // the master controller back to the button's last position
		wait, // on a position of the button, until the engine is down to its revolutions
		press, // the button
	};

	// whether the vehicle has the button
	bool Enabled() const { return config.firstPosition > 0 && config.lastPosition >= config.firstPosition; }
	// whether the definition names a button it can't have: a position of 0 or less, or the last under the first
	bool IsMalformed() const { return (config.firstPosition != 0 || config.lastPosition != 0) && false == Enabled(); }
	// whether the button closes the shunting contactors on the Position of the master controller, with the current relay
	// picked up (RelayBlocked) or not
	bool Closes(int const Position, bool const RelayBlocked) const
	{
		return Enabled() && false == RelayBlocked && Position >= config.firstPosition && Position <= config.lastPosition;
	}
};

} // namespace physics
