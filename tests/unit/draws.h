#pragma once

#include <cstddef>
#include <cstdint>
#include <random>

// the draws of a seed, the same on every compiler: std::uniform_real_distribution and std::uniform_int_distribution are left to the
// standard library, so libc++ makes other numbers of one seed than MSVC and libstdc++, and random edits kept on the one are refused
// on the other; std::mt19937 itself is fixed by the standard
class portable_draws {
public:
	explicit portable_draws(unsigned const Seed) : m_random{Seed} {}

	// a number from [Low, High)
	double uniform(double const Low, double const High) {
		// 53 bits of two draws, each in a statement of its own to keep their order
		std::uint64_t const high{m_random() >> 5U};
		std::uint64_t const low{m_random() >> 6U};
		return Low + (High - Low) * (static_cast<double>((high << 26U) | low) * 0x1p-53);
	}
	// an index into a container of the size, which isn't 0
	std::size_t pick(std::size_t const Size) {
		return static_cast<std::size_t>((static_cast<std::uint64_t>(m_random()) * Size) >> 32U);
	}

private:
	std::mt19937 m_random; // NOSONAR(cpp:S2245) seeded on purpose, the same draws in every run; nothing secret
};
