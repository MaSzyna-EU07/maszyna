/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// an engine of Random() seeded from two numbers (std::seed_seq) only when the first draw needs it: seeding a std::mt19937
// fills its whole state (624 numbers), which took longer than the steps of most of the groups of vehicles it was made for
// in every frame (vehicle_table::update_steps_parallel()), and most of them (parked wagons, cars) draw nothing

#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <random>

struct lazy_random_engine
{
	std::array<std::uint32_t, 2> seed{};
	std::optional<std::mt19937> engine; // NOSONAR: randomness of the simulation, not of anything security-relevant
};

// the engine Random() draws from in the calling thread ahead of the one of set_thread_random_engine(), or none for that one
// again. its draws are the ones of a std::mt19937 built from std::seed_seq{ seed[0], seed[1] } up front
void set_thread_lazy_random_engine(lazy_random_engine *Engine);
// the engine set for the calling thread by set_thread_lazy_random_engine(), or none
lazy_random_engine *thread_lazy_random_engine();

// for what only the machine of the player loads, and at a time of its own (the cab): while it lives, the draws from the engine of the
// run come from one seeded by the seed of the run and the name of what is loaded, so they are the same each time. then the engine of
// the run goes on as if nothing had been drawn. Seed of own_draw_seed(), Key of own_draw_key()
class own_run_draws
{
  public:
	own_run_draws(std::uint32_t Seed, std::uint32_t Key);
	~own_run_draws();
	own_run_draws(own_run_draws const &) = delete;
	own_run_draws &operator=(own_run_draws const &) = delete;

  private:
	lazy_random_engine m_run; // the engine of the run as it was
};
