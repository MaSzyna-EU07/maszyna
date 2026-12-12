/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// running a diesel-electric on part of its motors, as with the motor disconnector OS of the SM31 (S. Węclewski,
// "Lokomotywy spalinowe serii SM31", ch. 3.10.13): PoweredAxlesEmergency motors left, the positions of the controller
// taking the rows of WWListEmergency meanwhile. switched only with the controller at 0. held by physics::Vehicle as
// motorDisconnector; the vehicle puts the rows into its DElist. as the parts of the main circuit (maincircuit.h): the
// definition in `config`, the state behind queries and operations

#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <span>

namespace physics
{

class MotorDisconnector
{
  public:
	static constexpr std::size_t positions{33}; // as DElist

	// a row of WWList or WWListEmergency
	struct Row
	{
		double rpm{0.0};
		double genPower{0.0};
		double umax{0.0};
		double imax{0.0};
	};
	using Rows = std::array<Row, positions>;

	struct Config
	{
		int poweredAxles{0}; // PoweredAxlesEmergency; 0, no running on part of the motors
		Rows rows{}; // WWListEmergency
		int rowCount{0}; // of WWListEmergency read; 0, the positions keep the rows of WWList
	};
	Config config;

	// how near two rows of the tables have to be to be the same one
	static constexpr double sameRow{0.5};

	bool IsAvailable() const { return config.poweredAxles > 0; }
	bool HasRows() const { return config.rowCount > 0; }
	bool IsOn() const { return on; }
	// the powered axles with all the motors
	int NormalAxles() const { return normalAxles; }
	// the powered axles it leaves: all of them, or PoweredAxlesEmergency of them switched on
	int PoweredAxles() const { return on ? std::min(config.poweredAxles, normalAxles) : normalAxles; }

	// after loading: the powered axles of the vehicle, with all the motors; the rows of WWList (Normal, positions 0 to
	// LastPosition), which it keeps; the rows WWListEmergency lacks up to LastPosition are taken from them, and for each
	// position the one of WWList whose row it has, for the characteristic of the generator. returns how many rows it had
	// to take
	int Complete(int const PoweredAxles, std::span<Row const> Normal, int LastPosition)
	{
		normalAxles = PoweredAxles;
		auto const last{static_cast<std::size_t>(std::clamp(LastPosition, 0, static_cast<int>(positions) - 1))};
		std::ranges::copy(Normal.first(std::min(Normal.size(), positions)), normal.begin());
		auto taken{0};
		if (HasRows())
		{
			for (auto position = static_cast<std::size_t>(config.rowCount); position <= last; ++position)
			{
				config.rows[position] = normal[position];
				++taken;
			}
			config.rowCount = std::max(config.rowCount, static_cast<int>(last) + 1);
		}
		for (std::size_t position = 0; position < positions; ++position)
		{
			generatorPositions[position] = static_cast<int>(position);
			if (false == HasRows() || position > last)
			{
				continue;
			}
			for (std::size_t other = 0; other <= last; ++other)
			{
				if (std::abs(normal[other].rpm - config.rows[position].rpm) < sameRow && std::abs(normal[other].genPower - config.rows[position].genPower) < sameRow)
				{
					generatorPositions[position] = static_cast<int>(other);
					break;
				}
			}
		}
		return taken;
	}

	// switches it, if it can be: PoweredAxles() then gives the powered axles after it
	void Switch(bool const On) { on = On && IsAvailable(); }

	// the rows the positions take now: those of WWListEmergency switched on, if it has them, else those of WWList
	Row const &RowOf(int const Position) const
	{
		auto const index{static_cast<std::size_t>(std::clamp(Position, 0, static_cast<int>(positions) - 1))};
		return on && HasRows() ? config.rows[index] : normal[index];
	}
	// the row of WWList of the position, whatever it runs on
	Row const &NormalRow(int const Position) const { return normal[static_cast<std::size_t>(std::clamp(Position, 0, static_cast<int>(positions) - 1))]; }
	// the position of WWList whose characteristic of the generator (DEGenUI) the position takes: switched on, that of the
	// same row as that of WWListEmergency, else its own
	int GeneratorPosition(int const Position) const
	{
		auto const index{static_cast<std::size_t>(std::clamp(Position, 0, static_cast<int>(positions) - 1))};
		return on && HasRows() ? generatorPositions[index] : Position;
	}

	// the state, for a snapshot: the powered axles with all the motors are kept for the format only, the vehicle's
	// definition gives them
	struct State
	{
		bool on{false};
		int normalAxles{0};
	};
	State Save() const { return {on, normalAxles}; }
	void Restore(State const &Saved) { Switch(Saved.on); }

  private:
	bool on{false};
	int normalAxles{0};
	Rows normal{};
	std::array<int, positions> generatorPositions{};
};

} // namespace physics
