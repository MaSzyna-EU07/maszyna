#pragma once

#include <cmath>
#include <cstdint>
#include <random>

// gaussian noise of a seed, the same on every compiler: std::normal_distribution is left to the standard library, so MSVC and
// libstdc++ make other numbers of one seed and a test passing on the one fails on the other; std::mt19937 itself is fixed by the
// standard, and this turns its numbers into the noise by Box-Muller, called as std::normal_distribution is
class portable_normal {
public:
	portable_normal(double const Mean, double const Sigma) : m_mean{Mean}, m_sigma{Sigma} {}

	double operator()(std::mt19937 &Random) { // NOSONAR(cpp:S2245) seeded on purpose, the same draws in every run; nothing secret
		if (m_has_spare) {
			m_has_spare = false;
			return m_mean + m_sigma * m_spare;
		}
		constexpr double range{4294967296.0}; // 2^32, the numbers of std::mt19937
		constexpr double two_pi{6.283185307179586};
		double const u1{(static_cast<double>(Random()) + 1.0) / range}; // (0, 1], so the log is finite
		double const u2{static_cast<double>(Random()) / range};
		double const r{std::sqrt(-2.0 * std::log(u1))};
		m_spare = r * std::sin(two_pi * u2);
		m_has_spare = true;
		return m_mean + m_sigma * r * std::cos(two_pi * u2);
	}

private:
	double m_mean;
	double m_sigma;
	double m_spare{0.0};
	bool m_has_spare{false};
};
