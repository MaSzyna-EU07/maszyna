/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "utilities/machineload.h"

#include <algorithm>
#include <fstream>
#include <iterator>
#include <sstream>
#include <string>

#ifdef _WIN32
#include <filesystem>
#include <system_error>
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <winioctl.h>
#endif

namespace
{

#ifdef _WIN32

std::uint64_t ticksOf(FILETIME const &time)
{
	return (static_cast<std::uint64_t>(time.dwHighDateTime) << 32) | time.dwLowDateTime;
}

std::optional<MachineLoad::ProcessorTime> readProcessorTime()
{
	FILETIME idle{};
	FILETIME kernel{};
	FILETIME user{};
	if (::GetSystemTimes(&idle, &kernel, &user) == FALSE)
		return std::nullopt;
	// the time of the kernel holds the idle time
	auto const total{ticksOf(kernel) + ticksOf(user)};
	return MachineLoad::ProcessorTime{total - ticksOf(idle), total};
}

// of the drive the game runs from, whoever reads: what the game maps into the memory isn't among the reads of its process
std::optional<std::uint64_t> readDiskBytes()
{
	static auto *const drive{[]() {
		std::error_code error;
		auto const path{L"\\\\.\\" + std::filesystem::current_path(error).root_name().wstring()};
		return ::CreateFileW(path.c_str(), 0, FILE_SHARE_READ | FILE_SHARE_WRITE, nullptr, OPEN_EXISTING, 0, nullptr);
	}()};
	DISK_PERFORMANCE performance{};
	DWORD size{0};
	if (drive == INVALID_HANDLE_VALUE || ::DeviceIoControl(drive, IOCTL_DISK_PERFORMANCE, nullptr, 0, &performance, sizeof(performance), &size, nullptr) == FALSE)
		return std::nullopt;
	return static_cast<std::uint64_t>(performance.BytesRead.QuadPart);
}

#else

// both files are there on Linux only: elsewhere nothing is read
std::optional<MachineLoad::ProcessorTime> readProcessorTime()
{
	std::ifstream file("/proc/stat");
	std::string line;
	std::getline(file, line);
	return ProcessorTimeOfProcStat(line);
}

std::optional<std::uint64_t> readDiskBytes()
{
	std::ifstream file("/proc/self/io");
	std::string key;
	std::uint64_t value{0};
	while (file >> key >> value)
	{
		if (key == "read_bytes:")
			return value;
	}
	return std::nullopt;
}

#endif

} // namespace

std::optional<MachineLoad::ProcessorTime> ProcessorTimeOfProcStat(std::string_view const text)
{
	// cpu user nice system idle iowait irq softirq steal ...: the first line, the sum of all the processors
	std::istringstream fields{std::string{text}};
	std::string name;
	if (false == static_cast<bool>(fields >> name) || name != "cpu")
		return std::nullopt;
	MachineLoad::ProcessorTime result;
	std::uint64_t value{0};
	for (int field{0}; field < 8 && fields >> value; ++field)
	{
		result.total += value;
		if (field != 3 && field != 4)
			result.busy += value;
	}
	return result;
}

void MachineLoad::Update()
{
	if (auto const now{Clock::now()}; now - lastTime >= interval)
		Take(now, readProcessorTime(), readDiskBytes());
}

void MachineLoad::Take(Clock::time_point const now, std::optional<ProcessorTime> const processorTime, std::optional<std::uint64_t> const diskBytes)
{
	processor = 0.f;
	if (processorTime.has_value() && lastProcessor.has_value() && processorTime->total > lastProcessor->total && processorTime->busy >= lastProcessor->busy)
		processor = std::min(1.f, static_cast<float>(processorTime->busy - lastProcessor->busy) / static_cast<float>(processorTime->total - lastProcessor->total));
	auto const seconds{std::chrono::duration<float>(now - lastTime).count()};
	if (diskBytes.has_value() && lastDisk.has_value() && *diskBytes >= *lastDisk && seconds > 0.f)
	{
		diskHistory.push_back(static_cast<float>(*diskBytes - *lastDisk) / 1.0e6f / seconds);
		if (diskHistory.size() > historySize)
			diskHistory.pop_front();
	}
	lastTime = now;
	lastProcessor = processorTime;
	lastDisk = diskBytes;
}
