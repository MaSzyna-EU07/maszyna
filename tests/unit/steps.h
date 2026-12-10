#pragma once

namespace test {

// how many steps of Step [s] a run of Seconds takes: as many as it takes the sum of the steps to reach Seconds, the sum added up the
// way a loop adds it (ten steps of 0.1 come to 0.9999..., so a second of them takes eleven)
inline int StepsOf(double const Seconds, double const Step) {
	auto steps{0};
	auto elapsed{0.0};
	while (elapsed < Seconds) {
		elapsed += Step;
		++steps;
	}
	return steps;
}

} // namespace test
