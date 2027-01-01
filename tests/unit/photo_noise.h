#pragma once

#include <cmath>
#include <cstdint>
#include <random>

#include <glm/glm.hpp>

// gaussian noise of a seed, the same on every compiler: std::normal_distribution is left to the standard library, so MSVC and
// libstdc++ make other numbers of one seed; std::mt19937 itself is fixed by the standard, and this turns its numbers into the noise
// by Box-Muller
class photo_noise {
public:
	photo_noise(std::uint32_t const Seed, double const Sigma) : m_random{Seed}, m_sigma{Sigma} {}

	double operator()() {
		if (m_has_spare) {
			m_has_spare = false;
			return m_sigma * m_spare;
		}
		constexpr double range{4294967296.0}; // 2^32, the numbers of std::mt19937
		constexpr double two_pi{6.283185307179586};
		double const u1{(static_cast<double>(m_random()) + 1.0) / range}; // (0, 1], so the log is finite
		double const u2{static_cast<double>(m_random()) / range};
		double const r{std::sqrt(-2.0 * std::log(u1))};
		m_spare = r * std::sin(two_pi * u2);
		m_has_spare = true;
		return m_sigma * r * std::cos(two_pi * u2);
	}
	// a number evenly between 0 and 1, of the same numbers
	double even() { return static_cast<double>(m_random()) / 4294967296.0; }

private:
	std::mt19937 m_random; // NOSONAR: the noise of drawn photos, of a given seed on purpose so that a test is the same each time
	double m_sigma;
	double m_spare{0.0};
	bool m_has_spare{false};
};

// the grey of a pixel of a drawn photo: the average over it, of Each places by Each
template <typename Grey_>
double averaged(Grey_ const &Grey, glm::dvec2 const &Origin, int const Column, int const Row, double const Pixel, int const Each) {
	double sum{0.0};
	for (int a = 0; a < Each; ++a)
		for (int b = 0; b < Each; ++b)
			sum += Grey(Origin + glm::dvec2{Column + (a + 0.5) / Each - 0.5, Row + (b + 0.5) / Each - 0.5} * Pixel);
	return sum / (Each * Each);
}
