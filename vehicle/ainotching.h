/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <algorithm>

// an AI driver notching up a diesel-electric whose main circuit has overcurrent relays of its own (MotorGroups:
// Overcurrent=). a driver takes the next position only while the ammeter leaves room for it, and goes a position back
// when the current comes near the setting of the relays: with a heavy train under about 10 km/h the current of a high
// position goes on rising for seconds after the controller stopped, as the engine runs up, and a relay which trips
// takes the power off until the controller is back at 0. the AI went up a position at every look, tripped the
// relays, began again from 0 and tripped them again, the train rolling back meanwhile
namespace ai_notching {

// what the driver does with the controller for the current there is
enum class step {
	up, // room for the next position
	hold, // no further up
	down // a position back
};

// the current as a share of the setting of the overcurrent relays, 1 where they trip
// no further up from this share: 1100 of the 1250 A of the ST43 (docs/st43-physics.md)
inline constexpr double hold_share{0.88};
// a position back from this share
inline constexpr double back_share{0.94};
// how far ahead [s] the driver reads the rise of the ammeter
inline constexpr double lookahead{2.0};
// the rise counts from this share on: under it the current is far from the relays however fast it rises, as when the
// first positions are taken
inline constexpr double watch_share{0.8};

// Share: the greatest current of a group of motors by the setting of its relay; Rate: how fast it changes [1/s].
// a vehicle without such relays has the share 0 and goes up as before
constexpr step by_current(double const Share, double const Rate) {
	using enum step;
	auto const ahead{Share >= watch_share ? Share + std::max(0.0, Rate) * lookahead : Share};
	if (Share >= back_share || ahead >= 1.0) {
		return down;
	}
	if (Share >= hold_share || ahead >= back_share) {
		return hold;
	}
	return up;
}

// the same driver on a diesel-electric with an overspeed relay on its excitation (OverspeedExcitationOff=, the SM31):
// over the speed of the relay the excitation and the line contactors go, and come back only with the controller at 0,
// after which the load regulator needs seconds to bring the force back. allowed the speed of the relay, the AI ran
// into it at full power, lost the force and began again from 0, over and over. a driver takes positions off as the
// speedometer comes near the relay's speed and holds the vehicle just under it
// no further up from this far under the speed of the relay [km/h]
inline constexpr double overspeed_hold_margin{1.5};
// a position back from this far under it [km/h]
inline constexpr double overspeed_back_margin{0.5};
// how far ahead [s] the driver reads the rise of the speed
inline constexpr double overspeed_lookahead{5.0};
// between two positions taken back for the speed [s]: the force follows the controller late
inline constexpr double overspeed_back_interval{2.0};

// Speed [km/h], Acceleration [m/s2] along the way, RelaySpeed [km/h] the excitation goes off above; 0, no such relay
constexpr step by_speed(double const Speed, double const Acceleration, double const RelaySpeed) {
	if (RelaySpeed <= 0.0) {
		return step::up;
	}
	auto const ahead{Speed + std::max(0.0, Acceleration) * 3.6 * overspeed_lookahead};
	if (ahead >= RelaySpeed - overspeed_back_margin) {
		return step::down;
	}
	if (ahead >= RelaySpeed - overspeed_hold_margin) {
		return step::hold;
	}
	return step::up;
}

// the ammeter as the driver watches it: the share of the current and how fast it rises, look after look
class ammeter {
public:
	// one look at the time Now [s]
	constexpr void update(double const Share, double const Now) {
		if (false == m_seen || Now < m_time) {
			m_rate = 0.0;
		}
		else if (Now > m_time) {
			// the looks come a fraction of a second apart: the rise over one of them alone jumps with every position
			// taken, so it is smoothed over about a second
			auto const rate{(Share - m_share) / (Now - m_time)};
			auto const weight{std::min(1.0, Now - m_time)};
			m_rate += (rate - m_rate) * weight;
		}
		m_share = Share;
		m_time = Now;
		m_seen = true;
	}
	constexpr double share() const { return m_share; }
	constexpr double rate() const { return m_rate; }
	constexpr step advice() const { return by_current(m_share, m_rate); }

private:
	double m_share{0.0};
	double m_rate{0.0};
	double m_time{0.0};
	bool m_seen{false};
};

} // namespace ai_notching
