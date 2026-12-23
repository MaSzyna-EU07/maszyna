#pragma once

#include <cstdint>

namespace test {

// random numbers of the tests' own, the same with every compiler
class Draw
{
  public:
	explicit Draw(std::uint32_t const Seed) : state{Seed} {}
	int below(int const Limit)
	{
		state = state * 1664525U + 1013904223U;
		return static_cast<int>((state >> 8U) % static_cast<std::uint32_t>(Limit));
	}
	bool one_in(int const Limit) { return below(Limit) == 0; }
	double between(double const From, double const To) { return From + (To - From) * below(1000003) / 1000003.0; }

  private:
	std::uint32_t state;
};

} // namespace test
