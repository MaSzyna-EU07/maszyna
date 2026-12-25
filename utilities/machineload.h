/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
#include <string_view>

// how busy the processor is and how much is read from the disk, for the train of the loading screen
class MachineLoad
{
  public:
	using Clock = std::chrono::steady_clock;

	// the time the processors have worked and all of their time, since the system started, in any unit
	struct ProcessorTime
	{
		std::uint64_t busy{0};
		std::uint64_t total{0};
	};

	// the samples of the disk kept, and the shortest time between two samples
	static constexpr std::size_t historySize{60};
	static constexpr std::chrono::milliseconds interval{100};

	// asks the system anew, once the interval has passed
	void Update();
	// what the system said at the time: the load since the sample before. none where the system doesn't tell
	void Take(Clock::time_point now, std::optional<ProcessorTime> processorTime, std::optional<std::uint64_t> diskBytes);

	// the load of all the processors together, 0 to 1
	float Processor() const { return processor; }
	// MB read from the disk a second, the newest sample last
	std::deque<float> const &DiskHistory() const { return diskHistory; }

  private:
	Clock::time_point lastTime;
	std::optional<ProcessorTime> lastProcessor;
	std::optional<std::uint64_t> lastDisk;
	float processor{0.f};
	std::deque<float> diskHistory;
};

// the time of the processors out of the text of /proc/stat
std::optional<MachineLoad::ProcessorTime> ProcessorTimeOfProcStat(std::string_view text);
