#pragma once

// the crash report of the simulator (WITHDUMPGEN, windows): a small minidump, a text description of the crash with the recent log lines
// and copies of the log files, written to crashdumps/. when the simulator runs under eu07_starter, the starter writes the minidump

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>

#include "utilities/crashdump_format.h"
#include "utilities/sessionstate.h"

enum class crashdump_log_file
{
	log,
	errors
};

// sets up the reporting, at the start of main
void crashdump_install();
// a named value for the description of the crash: the renderer, the scenario, the graphics card...
void crashdump_set_info(char const *Name, std::string const &Value);
// a line of the log, the last ones go into the description of the crash
void crashdump_note_log(char const *Text, std::size_t Length);
// a log file, copied next to the dump when the simulator crashes
void crashdump_set_log_file(crashdump_log_file File, std::string const &Path);

// the report is also written as crash.json next to the dump, in a folder of its own (crashdumps/<date>_<short id>/), for
// the starter and the tools that read reports. what follows describes the run for it
namespace crashdump
{

// the graphics card the renderer runs on, as the renderer found it
struct GpuInUse
{
	std::uint32_t vendorId{0};
	std::uint32_t deviceId{0};
	std::string name;
	// "vulkan" or "opengl"
	std::string api;
	std::string apiVersion;
	// the version of the driver as its maker numbers it
	std::string driver;
};

// SetPhase and MarkFirstFrame, where the run is: utilities/sessionstate.h
void SetGpu(GpuInUse const &Gpu);

// a graphics adapter the system lists, with the version of its driver as Windows gives it
struct AdapterSeen
{
	std::uint32_t vendorId{0};
	std::uint32_t deviceId{0};
	std::string name;
	std::string driverVersion;
};
// the report keeps the first few the system lists
void AddAdapter(AdapterSeen const &Adapter);
// the vehicle the player drives
void SetVehicle(std::string_view Name);
// the folder of the game is the current one from now on: the reports go to its crashdumps. for a start which moves there from the folder
// it was started in (a model opened from Explorer)
void UseCurrentFolder();
// writes a report of an error the simulator ends with, or can't go on from, without having crashed: the dump of the
// process as it is, with the stack of the calling thread. once per run; the next ones only go to the log
void ReportFatal(std::string_view Kind, std::string_view Message);
// "MSZ-XXXXX-XXXXX", the identifier the report of this run gets if there is one; empty without the reporting
std::string ShortId();
// the UUID of that report; empty without the reporting
std::string ReportUuid();
// hands the crashes the simulator can't report itself (a fail fast) to eu07_wer.dll through Windows Error Reporting, or
// stops handing them (crashdump.wer in eu07.ini); after the settings are read. see utilities/crashdump_wer.h
void EnableWerHelper(bool Enabled);

} // namespace crashdump
