/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "utilities/crashdump.h"

#if defined(_WIN32) && defined(WITHDUMPGEN)

#include <DbgHelp.h>
#include <psapi.h>
#include <atomic>
#include <csignal>
#include <cstdarg>
#include <cstring>
#include <cwchar>
#include <random>

#include "utilities/Globals.h"
#include "utilities/cpu_features.h"
#include "utilities/crashdump_channel.h"
#include "utilities/crashdump_wer.h"
#include "version_info.h"

#include <werapi.h>

#ifdef _MSC_VER
#include <intrin.h>
#pragma comment(lib, "Dbghelp.lib")
#pragma comment(lib, "psapi.lib")
#endif

namespace
{

// the crashes reported without an exception of the system
constexpr DWORD code_abort{0xE0450001};
constexpr DWORD code_purecall{0xE0450002};
constexpr DWORD code_invalid_parameter{0xE0450003};
// the reports kept in crashdumps/, the older ones are removed at the start
constexpr std::size_t reports_kept{10};
// "crash_YYYY-MM-DD_HH-MM-SS", the start of the names of the files of a report, and of the folder of one
constexpr std::size_t report_stamp_length{25};
// an error the simulator reported itself, written as a crash with the stack of the thread that reported it
constexpr DWORD code_fatal_error{0xE0450004};
// the lines of the log crash.json carries
constexpr std::size_t json_log_lines{200};
// the variable the starter sets for the simulator it starts, its name and version: the starter then tells the player
// of the crash, and the simulator doesn't wait for a click on a box of its own
constexpr wchar_t const *launcher_variable{L"EU07_LAUNCHER"};

// the named values, written by the simulator as it goes and read without a lock when it crashes
struct info_entry
{
	char name[48];
	char value[464];
};
info_entry info_entries[48];
std::atomic<std::size_t> info_used{0};
std::mutex info_mutex;

// the recent lines of the log, written under the lock of the log
char log_ring[24 * 1024];
std::size_t log_written{0};
wchar_t log_paths[2][MAX_PATH * 2]{};

// taken at the installation, when it is still safe to
wchar_t report_directory[MAX_PATH * 2]{};
wchar_t executable_stem[MAX_PATH]{};
char executable_path[MAX_PATH * 3]{};
char processor_name[49]{};
char system_version[96]{};
SYSTEMTIME start_time{};
DWORD main_thread_id{0};

// the identifier of the report this run would write, drawn at the start
std::array<char, 40> report_uuid{};
std::array<char, 16> report_short{};
// the starter that started the simulator, empty without one
std::array<char, 64> launcher_name{};
// the build as the executable itself says it: the stamp and the size of its image, and the PDB it was linked with
std::array<char, 24> code_id{};
std::array<char, 48> debug_id{};
std::array<char, MAX_PATH> pdb_name{};
// what the system says of itself
DWORD system_build{0};
bool under_wine{false};

// the start of the run; where it is now is kept by utilities/sessionstate.cpp
ULONGLONG start_tick{0};

struct gpu_record
{
	std::uint32_t vendor;
	std::uint32_t device;
	std::array<char, 128> name;
	std::array<char, 16> api;
	std::array<char, 32> api_version;
	std::array<char, 32> driver;
	// the version of the driver as its maker numbers it, worked out when it was given: nothing is allocated at a crash
	std::array<char, 32> driver_version;
};
// the card the renderer uses, and the adapters the system has (utilities/hardwareprobe.cpp), with the version of their
// drivers as Windows gives it
gpu_record gpu_in_use{};
bool gpu_known{false};
std::array<gpu_record, 4> adapters{};
std::size_t adapter_count{0};

// what wrote the report: a crash, or an error the simulator reported (its kind and message)
crashdump::ReportKind report_kind{crashdump::ReportKind::crash};
std::array<char, 64> fatal_kind{};
std::array<char, 2048> fatal_message{};
volatile LONG fatal_started{0};
// one report at a time: a crash waits for the report of an error to be written, the other way round never happens
volatile LONG report_busy{0};
// what eu07_wer.dll reads of the run when Windows hands it a crash the filter never saw (utilities/crashdump_wer.h)
crashdump::wer_registration wer_block{};
bool wer_registered{false};

// the error of the dump to be sent with the report, 0 when it was written
unsigned long upload_dump_error{0};
// crash.json is put together here, not on a heap a crash may have broken
std::array<char, 96 * 1024> json_buffer{};
std::array<char, 24 * 1024 + 1> log_linear{};

// the report. with eu07_starter the block is shared with it and the starter writes the minidump
crashdump::channel_data local_channel{};
crashdump::channel_data *channel{&local_channel};
HANDLE starter_request{nullptr};
HANDLE starter_done{nullptr};

// the report is written by a thread started beforehand: the crashed one may have no stack left, and a thread started
// after a crash may wait forever for the lock of the loader the crashed one holds
HANDLE report_request{nullptr};
HANDLE report_written{nullptr};
HANDLE report_done{nullptr};
// set when the report of a crash is done, which a thread crashing second waits for; never by the report of an error
HANDLE crash_done{nullptr};
HANDLE reporter_thread{nullptr};
DWORD reporter_thread_id{0};
volatile LONG crash_started{0};
EXCEPTION_POINTERS *crash_exception{nullptr};
DWORD crash_thread_id{0};

bool data_written(crashdump::channel_data const &Data)
{
	return Data.state == crashdump::dump_written;
}

struct text_buffer
{
	char *data;
	std::size_t capacity;
	std::size_t length;
};

void append(text_buffer &Buffer, char const *Format, ...)
{
	if (Buffer.length + 1 >= Buffer.capacity)
	{
		return;
	}
	va_list arguments;
	va_start(arguments, Format);
	auto const written{std::vsnprintf(Buffer.data + Buffer.length, Buffer.capacity - Buffer.length, Format, arguments)};
	va_end(arguments);
	if (written > 0)
	{
		Buffer.length = std::min(Buffer.length + static_cast<std::size_t>(written), Buffer.capacity - 1);
	}
}

void append_wide(text_buffer &Buffer, wchar_t const *Text)
{
	if (Buffer.length + 1 >= Buffer.capacity)
	{
		return;
	}
	auto const written{::WideCharToMultiByte(CP_UTF8, 0, Text, -1, Buffer.data + Buffer.length, static_cast<int>(Buffer.capacity - Buffer.length), nullptr, nullptr)};
	if (written > 0)
	{
		// the count includes the terminating zero
		Buffer.length += static_cast<std::size_t>(written) - 1;
	}
	Buffer.data[Buffer.length] = '\0';
}

char const *exception_name(DWORD const Code)
{
	switch (Code)
	{
	case EXCEPTION_ACCESS_VIOLATION:
		return "access violation";
	case EXCEPTION_STACK_OVERFLOW:
		return "stack overflow";
	case EXCEPTION_ILLEGAL_INSTRUCTION:
		return "illegal instruction";
	case EXCEPTION_PRIV_INSTRUCTION:
		return "privileged instruction";
	case EXCEPTION_IN_PAGE_ERROR:
		return "in page error";
	case EXCEPTION_INT_DIVIDE_BY_ZERO:
		return "integer division by zero";
	case EXCEPTION_INT_OVERFLOW:
		return "integer overflow";
	case EXCEPTION_FLT_DIVIDE_BY_ZERO:
	case EXCEPTION_FLT_INVALID_OPERATION:
	case EXCEPTION_FLT_OVERFLOW:
	case EXCEPTION_FLT_UNDERFLOW:
	case EXCEPTION_FLT_INEXACT_RESULT:
	case EXCEPTION_FLT_DENORMAL_OPERAND:
	case EXCEPTION_FLT_STACK_CHECK:
		return "floating point exception";
	case EXCEPTION_DATATYPE_MISALIGNMENT:
		return "datatype misalignment";
	case EXCEPTION_ARRAY_BOUNDS_EXCEEDED:
		return "array bounds exceeded";
	case EXCEPTION_BREAKPOINT:
		return "breakpoint";
	case 0xC0000374:
		return "heap corruption";
	case 0xC0000409:
		return "stack buffer overrun";
	case 0xE06D7363:
		return "unhandled C++ exception";
	case code_abort:
		return "abort() called";
	case code_purecall:
		return "pure virtual function call";
	case code_invalid_parameter:
		return "invalid parameter passed to a C runtime function";
	default:
		return "unknown";
	}
}

#if defined(_MSC_VER) && defined(_WIN64)
// the type and the message of an unhandled C++ exception, read from the structures msvc throws it with (image relative on x64).
// guarded, the exception may come from anywhere
void describe_cpp_exception(EXCEPTION_RECORD const &Record, text_buffer &Buffer)
{
	if ((Record.ExceptionCode != 0xE06D7363) || (Record.NumberParameters < 4) || (Record.ExceptionInformation[0] != 0x19930520))
	{
		return;
	}
	__try
	{
		auto const object{Record.ExceptionInformation[1]};
		auto const throwinfo{Record.ExceptionInformation[2]};
		auto const imagebase{Record.ExceptionInformation[3]};
		if ((throwinfo == 0) || (imagebase == 0))
		{
			return;
		}
		// ThrowInfo: attributes, unwind, forward compat, catchable type array
		auto const *types{reinterpret_cast<int const *>(imagebase + reinterpret_cast<int const *>(throwinfo)[3])};
		auto const count{types[0]};
		for (int index = 0; (index < count) && (index < 32); ++index)
		{
			// CatchableType: properties, type descriptor, displacement (mdisp, pdisp, vdisp), size, copy function
			auto const *type{reinterpret_cast<int const *>(imagebase + types[1 + index])};
			// TypeDescriptor: vftable, spare, decorated name
			auto const *name{reinterpret_cast<char const *>(imagebase + type[1]) + 2 * sizeof(void *)};
			if (index == 0)
			{
				append(Buffer, "  C++ exception type: %.200s\n", name);
			}
			if ((std::strcmp(name, ".?AVexception@std@@") == 0) && (type[3] == -1))
			{
				auto const *exception{reinterpret_cast<std::exception const *>(object + type[2])};
				append(Buffer, "  C++ exception message: %.1000s\n", exception->what());
				break;
			}
		}
	}
	__except (EXCEPTION_EXECUTE_HANDLER)
	{
		append(Buffer, "  (the C++ exception could not be read)\n");
	}
}
#endif

// the module and the offset in it. through the memory map rather than the module list of the loader, whose lock the crashed thread may hold
void describe_address(void const *Address, text_buffer &Buffer)
{
	MEMORY_BASIC_INFORMATION region{};
	wchar_t path[MAX_PATH * 2];
	if ((::VirtualQuery(Address, &region, sizeof(region)) == 0) || (region.Type != MEM_IMAGE) || (::GetMappedFileNameW(::GetCurrentProcess(), region.AllocationBase, path, MAX_PATH * 2) == 0))
	{
		append(Buffer, "  at 0x%p, outside of the modules\n", Address);
		return;
	}
	path[MAX_PATH * 2 - 1] = L'\0';
	auto const *name{std::wcsrchr(path, L'\\')};
	append(Buffer, "  at 0x%p, ", Address);
	append_wide(Buffer, name != nullptr ? name + 1 : path);
	append(Buffer, "+0x%llx\n", static_cast<unsigned long long>(reinterpret_cast<ULONG_PTR>(Address) - reinterpret_cast<ULONG_PTR>(region.AllocationBase)));
}

void describe_crash(crashdump::channel_data &Data, SYSTEMTIME const &Now)
{
	text_buffer buffer{Data.comment, crashdump::comment_capacity, 0};
	Data.comment[0] = '\0';

	append(buffer, "MaSzyna crash report\n\n");
	append(buffer, "crash id: %s (%s)\n", report_short.data(), report_uuid.data());
	if (report_kind == crashdump::ReportKind::fatalError)
	{
		append(buffer, "error reported: %s: %.1500s\n", fatal_kind.data(), fatal_message.data());
	}
	append(buffer, "phase: %s\n", crashdump::PhaseName(crashdump::CurrentPhase()).data());
	append(buffer, "version: %s\n", Global.asVersion.c_str());
	append(buffer, "build: %s, committed at %s\n", GIT_HASH, SRC_DATE);
	append(buffer, "commit: %s, branch %s, run %s, channel %s\n", GIT_SHA, GIT_BRANCH, BUILD_RUN, BUILD_CHANNEL);
	append(buffer, "image: %s, pdb: %s %s\n", code_id.data(), pdb_name.data(), debug_id.data());
	append(buffer, "executable: %s\n", executable_path);
	append(buffer, "started: %04u-%02u-%02u %02u:%02u:%02u\n", start_time.wYear, start_time.wMonth, start_time.wDay, start_time.wHour, start_time.wMinute, start_time.wSecond);
	append(buffer, "crashed: %04u-%02u-%02u %02u:%02u:%02u\n", Now.wYear, Now.wMonth, Now.wDay, Now.wHour, Now.wMinute, Now.wSecond);
	append(buffer, "processor: %s\n", processor_name);
	append(buffer, "system: %s\n\n", system_version);

	if ((crash_exception != nullptr) && (crash_exception->ExceptionRecord != nullptr))
	{
		auto const &record{*crash_exception->ExceptionRecord};
		append(buffer, "exception: 0x%08lX, %s\n", static_cast<unsigned long>(record.ExceptionCode), exception_name(record.ExceptionCode));
		describe_address(record.ExceptionAddress, buffer);
		if (((record.ExceptionCode == EXCEPTION_ACCESS_VIOLATION) || (record.ExceptionCode == EXCEPTION_IN_PAGE_ERROR)) && (record.NumberParameters >= 2))
		{
			auto const operation{record.ExceptionInformation[0]};
			append(buffer, "  %s of address 0x%p\n", operation == 0 ? "read" : (operation == 8 ? "execution" : "write"), reinterpret_cast<void *>(record.ExceptionInformation[1]));
		}
#if defined(_MSC_VER) && defined(_WIN64)
		describe_cpp_exception(record, buffer);
#endif
	}
	append(buffer, "thread: %lu%s\n\n", static_cast<unsigned long>(crash_thread_id), crash_thread_id == main_thread_id ? " (main)" : "");

	PROCESS_MEMORY_COUNTERS_EX memory{};
	memory.cb = sizeof(memory);
	if (::GetProcessMemoryInfo(::GetCurrentProcess(), reinterpret_cast<PROCESS_MEMORY_COUNTERS *>(&memory), sizeof(memory)) != FALSE)
	{
		append(buffer, "process memory: %llu MB private, %llu MB working set, %llu MB peak working set\n", static_cast<unsigned long long>(memory.PrivateUsage >> 20),
		       static_cast<unsigned long long>(memory.WorkingSetSize >> 20), static_cast<unsigned long long>(memory.PeakWorkingSetSize >> 20));
	}
	MEMORYSTATUSEX system{};
	system.dwLength = sizeof(system);
	if (::GlobalMemoryStatusEx(&system) != FALSE)
	{
		append(buffer, "system memory: %llu MB of %llu MB free, %llu MB of %llu MB of the page file free\n", static_cast<unsigned long long>(system.ullAvailPhys >> 20),
		       static_cast<unsigned long long>(system.ullTotalPhys >> 20), static_cast<unsigned long long>(system.ullAvailPageFile >> 20),
		       static_cast<unsigned long long>(system.ullTotalPageFile >> 20));
	}
	append(buffer, "dump: %s\n\n", Data.full_memory != 0 ? "full memory" : "small");

	append(buffer, "info:\n");
	auto const infocount{std::min(info_used.load(), std::size(info_entries))};
	for (std::size_t index = 0; index < infocount; ++index)
	{
		append(buffer, "  %.47s: %.463s\n", info_entries[index].name, info_entries[index].value);
	}

	append(buffer, "\nrecent log:\n");
	auto const written{log_written};
	auto const capacity{std::size(log_ring)};
	if (written <= capacity)
	{
		append(buffer, "%.*s", static_cast<int>(written), log_ring);
	}
	else
	{
		// the ring went around: from the oldest whole line on
		auto const start{written % capacity};
		auto skip{start};
		while ((skip < capacity) && (log_ring[skip] != '\n'))
		{
			++skip;
		}
		if (skip < capacity)
		{
			append(buffer, "%.*s", static_cast<int>(capacity - skip - 1), log_ring + skip + 1);
		}
		append(buffer, "%.*s", static_cast<int>(start), log_ring);
	}

	Data.comment_length = static_cast<std::uint32_t>(buffer.length);
}

void write_file(wchar_t const *Path, char const *Text, std::size_t const Length)
{
	auto const file{::CreateFileW(Path, GENERIC_WRITE, 0, nullptr, CREATE_ALWAYS, FILE_ATTRIBUTE_NORMAL, nullptr)};
	if (file == INVALID_HANDLE_VALUE)
	{
		return;
	}
	DWORD written{0};
	::WriteFile(file, Text, static_cast<DWORD>(Length), &written, nullptr);
	::CloseHandle(file);
}

template <std::size_t Size>
void copy_text(std::array<char, Size> &Target, std::string_view const Text)
{
	auto const length{std::min(Text.size(), Size - 1)};
	std::memcpy(Target.data(), Text.data(), length);
	Target[length] = '\0';
}

template <std::size_t Size>
std::string_view text_of(std::array<char, Size> const &Text)
{
	return {Text.data(), ::strnlen(Text.data(), Size)};
}

std::string_view text_of(char const *Text, std::size_t const Capacity)
{
	return {Text, ::strnlen(Text, Capacity)};
}

template <std::size_t Size>
void copy_wide(std::array<char, Size> &Target, wchar_t const *Text)
{
	if (::WideCharToMultiByte(CP_UTF8, 0, Text, -1, Target.data(), static_cast<int>(Size), nullptr, nullptr) == 0)
	{
		Target[0] = '\0';
	}
	Target[Size - 1] = '\0';
}

// a named value the simulator gave, empty when it gave none
std::string_view info_value(std::string_view const Name)
{
	auto const count{std::min(info_used.load(), std::size(info_entries))};
	for (std::size_t index = 0; index < count; ++index)
	{
		if (Name == text_of(info_entries[index].name, sizeof(info_entries[index].name)))
		{
			return text_of(info_entries[index].value, sizeof(info_entries[index].value));
		}
	}
	return {};
}

// the module an address is in and the offset in it, through the memory map rather than the module list of the loader, whose
// lock the crashed thread may hold
bool module_of(void const *Address, std::array<wchar_t, MAX_PATH * 2> &Name, ULONG_PTR &Offset)
{
	MEMORY_BASIC_INFORMATION region{};
	std::array<wchar_t, MAX_PATH * 2> path{};
	if ((::VirtualQuery(Address, &region, sizeof(region)) == 0) || (region.Type != MEM_IMAGE) ||
	    (::GetMappedFileNameW(::GetCurrentProcess(), region.AllocationBase, path.data(), static_cast<DWORD>(path.size())) == 0))
	{
		return false;
	}
	path.back() = L'\0';
	auto const *name{std::wcsrchr(path.data(), L'\\')};
	std::swprintf(Name.data(), Name.size(), L"%ls", name != nullptr ? name + 1 : path.data());
	Offset = reinterpret_cast<ULONG_PTR>(Address) - reinterpret_cast<ULONG_PTR>(region.AllocationBase);
	return true;
}

// the lines of the log the ring holds, oldest first and from the first whole one, as one piece of text
std::string_view linear_log()
{
	auto const written{log_written};
	auto const capacity{std::size(log_ring)};
	if (written <= capacity)
	{
		std::memcpy(log_linear.data(), log_ring, written);
		return {log_linear.data(), written};
	}
	auto const start{written % capacity};
	std::memcpy(log_linear.data(), log_ring + start, capacity - start);
	std::memcpy(log_linear.data() + (capacity - start), log_ring, start);
	std::string_view const text{log_linear.data(), capacity};
	auto const first{text.find('\n')};
	return first == std::string_view::npos ? text : text.substr(first + 1);
}

void write_log_tail(crashdump::JsonWriter &Json)
{
	auto const log{linear_log()};
	// back to the newline before the last json_log_lines lines
	std::size_t start{0};
	std::size_t newlines{0};
	for (auto position{log.size()}; position > 0; --position)
	{
		if ((log[position - 1] == '\n') && (++newlines > json_log_lines))
		{
			start = position;
			break;
		}
	}
	Json.Key("log_tail");
	Json.BeginObject();
	Json.FieldInteger("max_lines", static_cast<std::int64_t>(json_log_lines));
	Json.Key("lines");
	Json.BeginArray();
	auto rest{log.substr(start)};
	while (false == rest.empty())
	{
		auto const end{rest.find('\n')};
		auto line{rest.substr(0, end)};
		if (line.ends_with('\r'))
		{
			line.remove_suffix(1);
		}
		Json.String(line);
		rest = end == std::string_view::npos ? std::string_view{} : rest.substr(end + 1);
	}
	Json.EndArray();
	Json.EndObject();
}

void write_hex_field(crashdump::JsonWriter &Json, std::string_view const Name, std::uint64_t const Value)
{
	std::array<char, 24> text{};
	std::snprintf(text.data(), text.size(), "0x%llx", static_cast<unsigned long long>(Value));
	Json.Field(Name, text_of(text));
}

void write_build(crashdump::JsonWriter &Json)
{
	auto const describe{std::string_view{GIT_HASH}};
	auto const *exe{std::strrchr(executable_path, '\\')};
	Json.Key("build");
	Json.BeginObject();
	Json.Field("version", Global.asVersion);
	Json.Field("git_sha", GIT_SHA);
	Json.Field("git_describe", describe);
	Json.FieldBool("dirty", describe.ends_with("-dirty"));
	Json.Field("branch", GIT_BRANCH);
	Json.Field("ci_run", BUILD_RUN);
	Json.Field("channel", BUILD_CHANNEL);
	Json.Field("committed", SRC_DATE);
	Json.Field("exe", exe != nullptr ? exe + 1 : executable_path);
	Json.Field("code_id", text_of(code_id));
	Json.Field("debug_id", text_of(debug_id));
	Json.Field("pdb", text_of(pdb_name));
#ifdef __AVX2__
	Json.FieldBool("avx2", true);
#else
	Json.FieldBool("avx2", false);
#endif
	Json.EndObject();
}

void write_system(crashdump::JsonWriter &Json)
{
	Json.Key("os");
	Json.BeginObject();
	Json.Field("family", "windows");
	Json.Field("version", text_of(system_version, sizeof(system_version)));
	Json.FieldInteger("build", system_build);
	Json.FieldBool("wine", under_wine);
	Json.EndObject();

	Json.Key("cpu");
	Json.BeginObject();
	Json.Field("brand", text_of(processor_name, sizeof(processor_name)));
	Json.FieldBool("avx2", (cpu_features::present() & cpu_features::avx2) != 0);
	Json.EndObject();

	Json.Key("memory");
	Json.BeginObject();
	PROCESS_MEMORY_COUNTERS_EX memory{};
	memory.cb = sizeof(memory);
	if (::GetProcessMemoryInfo(::GetCurrentProcess(), reinterpret_cast<PROCESS_MEMORY_COUNTERS *>(&memory), sizeof(memory)) != FALSE)
	{
		Json.FieldInteger("process_private_mb", static_cast<std::int64_t>(memory.PrivateUsage >> 20));
		Json.FieldInteger("process_peak_working_set_mb", static_cast<std::int64_t>(memory.PeakWorkingSetSize >> 20));
	}
	MEMORYSTATUSEX system{};
	system.dwLength = sizeof(system);
	if (::GlobalMemoryStatusEx(&system) != FALSE)
	{
		Json.FieldInteger("system_free_mb", static_cast<std::int64_t>(system.ullAvailPhys >> 20));
		Json.FieldInteger("system_total_mb", static_cast<std::int64_t>(system.ullTotalPhys >> 20));
		Json.FieldInteger("page_file_free_mb", static_cast<std::int64_t>(system.ullAvailPageFile >> 20));
	}
	Json.EndObject();
}

// the adapter the system lists for the card the renderer uses, nullptr when there is no such
gpu_record const *adapter_of(std::uint32_t const Vendor, std::uint32_t const Device)
{
	for (std::size_t index = 0; index < adapter_count; ++index)
	{
		auto const &adapter{adapters[index]};
		if ((adapter.vendor == Vendor) && ((Device == 0) || (adapter.device == Device)))
		{
			return &adapter;
		}
	}
	return nullptr;
}

struct gpu_seen
{
	gpu_record const *listed{nullptr};
	std::uint32_t vendor{0};
	std::uint32_t device{0};
	std::string_view name;
};

// the card as the renderer told it, with the adapter the system lists for it; without a word of the renderer, the first
// adapter the system lists
gpu_seen gpu_of_report()
{
	gpu_seen seen;
	if (gpu_known)
	{
		seen.listed = adapter_of(gpu_in_use.vendor, gpu_in_use.device);
		seen.vendor = gpu_in_use.vendor;
		seen.device = gpu_in_use.device;
		seen.name = text_of(gpu_in_use.name);
	}
	else if (adapter_count > 0)
	{
		seen.listed = &adapters[0];
		seen.vendor = adapters[0].vendor;
		seen.name = text_of(adapters[0].name);
	}
	if ((seen.device == 0) && (seen.listed != nullptr))
	{
		seen.device = seen.listed->device;
	}
	return seen;
}

void write_gpu(crashdump::JsonWriter &Json)
{
	auto const seen{gpu_of_report()};
	auto const vendor{seen.vendor};
	auto const device{seen.device};
	auto const *const listed{seen.listed};
	Json.Key("gpu");
	Json.BeginObject();
	write_hex_field(Json, "vendor_id", vendor);
	Json.Field("vendor", crashdump::GpuVendorName(vendor));
	write_hex_field(Json, "device_id", device);
	Json.Field("name", seen.name);
	Json.Field("arch", crashdump::GpuArchitecture(vendor, device));
	// opengl doesn't give the version of the driver apart; Windows does, for the adapter of the same maker
	if (gpu_known && (gpu_in_use.driver[0] != '\0'))
	{
		Json.Field("driver", text_of(gpu_in_use.driver));
	}
	else if (listed != nullptr)
	{
		Json.Field("driver", text_of(listed->driver_version));
	}
	else
	{
		Json.FieldNull("driver");
	}
	if (listed != nullptr)
	{
		Json.Field("driver_raw", text_of(listed->driver));
	}
	else
	{
		Json.FieldNull("driver_raw");
	}
	Json.Field("api", gpu_known ? text_of(gpu_in_use.api) : info_value("gfxrenderer"));
	Json.Field("api_version", gpu_known ? text_of(gpu_in_use.api_version) : info_value("gl_version"));
	Json.Field("fallback_reason", info_value("gfxrenderer_fallback"));
	// the rule of gpupolicy.json that marks the card as unsupported, and the version of the policy the run had
	if (auto const unsupported{info_value("gpu_unsupported")}; !unsupported.empty())
	{
		Json.Field("unsupported", unsupported);
	}
	else
	{
		Json.FieldNull("unsupported");
	}
	Json.Field("policy_version", info_value("gpu_policy"));
	Json.Key("adapters");
	Json.BeginArray();
	for (std::size_t index = 0; index < adapter_count; ++index)
	{
		auto const &adapter{adapters[index]};
		Json.BeginObject();
		write_hex_field(Json, "vendor_id", adapter.vendor);
		write_hex_field(Json, "device_id", adapter.device);
		Json.Field("name", text_of(adapter.name));
		Json.Field("driver_raw", text_of(adapter.driver));
		Json.EndObject();
	}
	Json.EndArray();
	Json.EndObject();
}

void write_activity(crashdump::JsonWriter &Json, std::string_view const Name, std::uint32_t const Thread)
{
	Json.Key(Name);
	Json.BeginObject();
	Json.FieldInteger("thread", static_cast<std::int64_t>(Thread));
	for (std::size_t slot = 0; slot < static_cast<std::size_t>(crashdump::Activity::count); ++slot)
	{
		auto const activity{static_cast<crashdump::Activity>(slot)};
		Json.Field(crashdump::ActivityName(activity), crashdump::ActivityTextOf(Thread, activity));
	}
	Json.EndObject();
}

void write_session(crashdump::JsonWriter &Json)
{
	auto const phase{crashdump::CurrentPhase()};
	auto const now{::GetTickCount64()};
	auto const sincefirstframe{crashdump::SecondsSinceFirstFrame()};
	Json.Key("session");
	Json.BeginObject();
	if (Global.test.enabled)
	{
		Json.Field("mode", "test");
	}
	else
	{
		Json.Field("mode", phase == crashdump::Phase::editor ? "editor" : "driver");
	}
	Json.Field("phase", crashdump::PhaseName(phase));
	Json.Key("uptime_s");
	Json.Number(static_cast<double>(now - start_tick) / 1000.0, 1);
	Json.Key("since_first_frame_s");
	if (sincefirstframe >= 0.0)
	{
		Json.Number(sincefirstframe, 1);
	}
	else
	{
		Json.Null();
	}
	Json.Field("scenery", info_value("scenario"));
	Json.Field("vehicle", info_value("vehicle"));
	Json.Field("launcher", text_of(launcher_name));
	// what the thread of the crash was busy with, and the main thread too when the crash was on another one
	write_activity(Json, "activity", static_cast<std::uint32_t>(crash_thread_id));
	if (crash_thread_id != main_thread_id)
	{
		write_activity(Json, "activity_main", static_cast<std::uint32_t>(main_thread_id));
	}
	Json.EndObject();
}

std::string_view access_name(ULONG_PTR const Operation)
{
	switch (Operation)
	{
	case 0:
		return "read";
	case 8:
		return "execute";
	default:
		return "write";
	}
}

void write_exception(crashdump::JsonWriter &Json)
{
	if (report_kind == crashdump::ReportKind::fatalError)
	{
		Json.Key("error");
		Json.BeginObject();
		Json.Field("kind", text_of(fatal_kind));
		Json.Field("message", text_of(fatal_message));
		Json.EndObject();
	}
	Json.Key("exception");
	if ((crash_exception == nullptr) || (crash_exception->ExceptionRecord == nullptr))
	{
		Json.Null();
		return;
	}
	auto const &record{*crash_exception->ExceptionRecord};
	Json.BeginObject();
	write_hex_field(Json, "code", record.ExceptionCode);
	Json.Field("name", record.ExceptionCode == code_fatal_error ? "fatal error reported" : exception_name(record.ExceptionCode));
	std::array<wchar_t, MAX_PATH * 2> module{};
	ULONG_PTR offset{0};
	if (module_of(record.ExceptionAddress, module, offset))
	{
		std::array<char, MAX_PATH * 3> name{};
		copy_wide(name, module.data());
		Json.Field("module", text_of(name));
		write_hex_field(Json, "offset", offset);
	}
	else
	{
		Json.FieldNull("module");
		write_hex_field(Json, "address", reinterpret_cast<ULONG_PTR>(record.ExceptionAddress));
	}
	if (((record.ExceptionCode == EXCEPTION_ACCESS_VIOLATION) || (record.ExceptionCode == EXCEPTION_IN_PAGE_ERROR)) && (record.NumberParameters >= 2))
	{
		auto const operation{record.ExceptionInformation[0]};
		Json.Field("access", access_name(operation));
		write_hex_field(Json, "access_address", record.ExceptionInformation[1]);
	}
#if defined(_MSC_VER) && defined(_WIN64)
	std::array<char, 1536> cpp{};
	text_buffer buffer{cpp.data(), cpp.size(), 0};
	describe_cpp_exception(record, buffer);
	Json.Field("cpp", text_of(cpp));
#endif
	Json.Field("thread", crash_thread_id == main_thread_id ? "main" : "other");
	Json.EndObject();
}

void write_json(wchar_t const *Path, crashdump::channel_data const &Data)
{
	SYSTEMTIME utc;
	::GetSystemTime(&utc);
	std::array<char, 32> created{};
	std::snprintf(created.data(), created.size(), "%04u-%02u-%02uT%02u:%02u:%02uZ", utc.wYear, utc.wMonth, utc.wDay, utc.wHour, utc.wMinute, utc.wSecond);

	crashdump::JsonWriter json{json_buffer};
	json.BeginObject();
	json.Field("schema", crashdump::reportSchema);
	json.Field("crash_id", text_of(report_uuid));
	json.Field("short_id", text_of(report_short));
	json.Field("kind", crashdump::ReportKindName(report_kind));
	json.Field("created_utc", text_of(created));
	write_build(json);
	write_system(json);
	write_gpu(json);
	json.Key("tags");
	json.BeginArray();
	if (false == info_value("gpu_unsupported").empty())
	{
		json.String("gpu_unsupported");
	}
	json.EndArray();
	write_session(json);
	write_exception(json);

	json.Key("dump");
	json.BeginObject();
	if (Data.state == crashdump::dump_written)
	{
		json.Field("file", "crash.dmp");
	}
	else
	{
		json.FieldNull("file");
	}
	json.Field("profile", Data.full_memory != 0 ? "full" : "small");
	if (upload_dump_error == 0)
	{
		json.Field("upload_file", "crash.upload.dmp");
	}
	else
	{
		json.FieldNull("upload_file");
	}
	json.Field("written_by", starter_request != nullptr ? "eu07_starter" : "simulator");
	json.FieldInteger("error", Data.error);
	json.EndObject();

	json.Key("info");
	json.BeginObject();
	auto const count{std::min(info_used.load(), std::size(info_entries))};
	for (std::size_t index = 0; index < count; ++index)
	{
		json.Field(text_of(info_entries[index].name, sizeof(info_entries[index].name)), text_of(info_entries[index].value, sizeof(info_entries[index].value)));
	}
	json.EndObject();
	write_log_tail(json);
	json.FieldBool("truncated", json.Truncated());
	json.EndObject();
	write_file(Path, json.Text().data(), json.Text().size());
}

void copy_log(wchar_t const *Source, std::wstring_view const Folder, wchar_t const *Name)
{
	if (Source[0] == L'\0')
	{
		return;
	}
	std::array<wchar_t, MAX_PATH * 3> path{};
	std::swprintf(path.data(), path.size(), L"%.*ls\\%ls", static_cast<int>(Folder.size()), Folder.data(), Name);
	::CopyFileW(Source, path.data(), FALSE);
}

void write_info_file(std::wstring_view const Folder, crashdump::channel_data const &Data, bool const ByStarter)
{
	std::array<wchar_t, MAX_PATH * 3> path{};
	std::swprintf(path.data(), path.size(), L"%.*ls\\info.txt", static_cast<int>(Folder.size()), Folder.data());
	std::array<char, 160> status{};
	auto const statuslength{data_written(Data) ? std::snprintf(status.data(), status.size(), "\ndump written by the %s\n", ByStarter ? "starter" : "simulator")
	                                           : std::snprintf(status.data(), status.size(), "\ndump failed, error %lu\n", static_cast<unsigned long>(Data.error))};
	auto const file{::CreateFileW(path.data(), GENERIC_WRITE, 0, nullptr, CREATE_ALWAYS, FILE_ATTRIBUTE_NORMAL, nullptr)};
	if (file == INVALID_HANDLE_VALUE)
	{
		return;
	}
	DWORD written{0};
	::WriteFile(file, Data.comment, Data.comment_length, &written, nullptr);
	if (statuslength > 0)
	{
		::WriteFile(file, status.data(), static_cast<DWORD>(std::min<int>(statuslength, static_cast<int>(status.size()) - 1)), &written, nullptr);
	}
	::CloseHandle(file);
}

void tell_the_player(std::wstring_view const Folder, crashdump::channel_data const &Data)
{
	// a starter that started the simulator tells the player itself; in test mode nobody is there to close the box, and the run
	// would wait for it until killed; an error the simulator reported is told where it is reported
	if ((launcher_name[0] != '\0') || Global.test.enabled || (report_kind != crashdump::ReportKind::crash))
	{
		return;
	}
	std::array<wchar_t, MAX_PATH * 4 + 512> message{};
	std::array<wchar_t, 16> shortid{};
	::MultiByteToWideChar(CP_UTF8, 0, report_short.data(), -1, shortid.data(), static_cast<int>(shortid.size()));
	if (data_written(Data))
	{
		std::swprintf(message.data(), message.size(),
		              L"The simulator has crashed.\n\nCrash ID: %ls\nThe crash report was saved in:\n%.*ls\n\nPlease send the files of that folder to the developers.", shortid.data(),
		              static_cast<int>(Folder.size()), Folder.data());
	}
	else
	{
		std::swprintf(message.data(), message.size(), L"The simulator has crashed.\n\nCrash ID: %ls\nIts memory dump could not be written (error %lu), the description of the crash is in:\n%.*ls",
		              shortid.data(), static_cast<unsigned long>(Data.error), static_cast<int>(Folder.size()), Folder.data());
	}
	::MessageBoxW(nullptr, message.data(), L"MaSzyna", MB_ICONERROR | MB_OK | MB_TOPMOST | MB_SETFOREGROUND);
}

void write_report()
{
	auto &data{*channel};
	SYSTEMTIME now;
	::GetLocalTime(&now);

	// crashdumps\crash_<date>_<time>_<short id>\ with crash.dmp, crash.json, info.txt, log.txt and errors.txt
	std::array<wchar_t, 16> shortid{};
	::MultiByteToWideChar(CP_UTF8, 0, report_short.data(), -1, shortid.data(), static_cast<int>(shortid.size()));
	std::array<wchar_t, MAX_PATH * 3> folder{};
	std::swprintf(folder.data(), folder.size(), L"%ls\\crash_%04u-%02u-%02u_%02u-%02u-%02u_%ls", report_directory, now.wYear, now.wMonth, now.wDay, now.wHour, now.wMinute, now.wSecond,
	              shortid.data());
	::CreateDirectoryW(report_directory, nullptr);
	::CreateDirectoryW(folder.data(), nullptr);
	std::wstring_view const folderview{folder.data()};

	data.process_id = ::GetCurrentProcessId();
	data.thread_id = crash_thread_id;
	data.exception_pointers = reinterpret_cast<ULONG_PTR>(crash_exception);
	data.main_module_base = reinterpret_cast<ULONG_PTR>(::GetModuleHandleW(nullptr));
	data.full_memory = Global.crashdump_full ? 1 : 0;
	data.state = crashdump::dump_pending;
	data.error = 0;
	std::swprintf(data.dump_path, crashdump::path_capacity, L"%ls\\crash.dmp", folder.data());
	describe_crash(data, now);

	// the starter writes the dump of a crash from outside; an error the simulator reported is dumped from inside, it goes on
	if ((starter_request != nullptr) && (report_kind == crashdump::ReportKind::crash))
	{
		::SetEvent(starter_request);
		auto const timeout{static_cast<DWORD>((data.full_memory != 0 ? 15 : 3) * 60 * 1000)};
		::WaitForSingleObject(starter_done, timeout);
	}
	bool const bystarter{data_written(data)};
	if (false == data_written(data))
	{
		// without the starter, or it failed: from inside, which works for most of the crashes
		crashdump_write_minidump(::GetCurrentProcess(), data, false);
	}

	// the dump the report is sent with, which keeps nothing the player didn't mean to send (the starter offers this one)
	std::array<wchar_t, MAX_PATH * 3> uploadpath{};
	std::swprintf(uploadpath.data(), uploadpath.size(), L"%ls\\crash.upload.dmp", folder.data());
	// without the reporter thread: its stack holds the paths of the report. written by the crashed thread itself (no
	// reporter thread), that thread stays, as the walk needs it
	auto const writer{::GetCurrentThreadId()};
	upload_dump_error = crashdump_write_upload_minidump(::GetCurrentProcess(), data, false, uploadpath.data(), writer != data.thread_id ? writer : 0);

	write_info_file(folderview, data, bystarter);
	std::array<wchar_t, MAX_PATH * 3> path{};
	std::swprintf(path.data(), path.size(), L"%ls\\crash.json", folder.data());
	write_json(path.data(), data);
	// the log is written again from the start by the next run, the copies keep it with the report
	copy_log(log_paths[0], folderview, L"log.txt");
	copy_log(log_paths[1], folderview, L"errors.txt");
	::SetEvent(report_written);

	tell_the_player(folderview, data);
	if (report_kind == crashdump::ReportKind::crash)
	{
		::SetEvent(crash_done);
	}
	::SetEvent(report_done);
}

DWORD WINAPI reporter_main(LPVOID)
{
	// an error reported may be followed by a crash, each written in turn
	while (::WaitForSingleObject(report_request, INFINITE) == WAIT_OBJECT_0)
	{
		write_report();
	}
	return 0;
}

// waits for the report being written, if any, to be done, and takes the turn. a report taking longer than Timeout is
// left to finish beside the one that follows: two reports at once beat none
void take_report_turn(DWORD const Timeout)
{
	auto const start{::GetTickCount64()};
	while ((::InterlockedCompareExchange(&report_busy, 1, 0) != 0) && (::GetTickCount64() - start < Timeout))
	{
		::Sleep(10);
	}
	::ResetEvent(report_written);
	::ResetEvent(report_done);
}

LONG WINAPI crash_filter(EXCEPTION_POINTERS *Exception)
{
	if (::GetCurrentThreadId() == reporter_thread_id)
	{
		// the report itself crashed
		return EXCEPTION_EXECUTE_HANDLER;
	}
	if (::InterlockedCompareExchange(&crash_started, 1, 0) != 0)
	{
		// another thread crashed first, its report ends the process
		::WaitForSingleObject(crash_done, INFINITE);
		return EXCEPTION_EXECUTE_HANDLER;
	}
	take_report_turn(60 * 1000);
	report_kind = crashdump::ReportKind::crash;
	crash_exception = Exception;
	crash_thread_id = ::GetCurrentThreadId();
	if (reporter_thread != nullptr)
	{
		::SetEvent(report_request);
		auto const timeout{static_cast<DWORD>((Global.crashdump_full ? 16 : 4) * 60 * 1000)};
		if (::WaitForSingleObject(report_written, timeout) == WAIT_OBJECT_0)
		{
			// the message the user reads
			::WaitForSingleObject(report_done, INFINITE);
		}
	}
	else
	{
		write_report();
	}
	// the report is written: the process ends here, at once. returned to the system, the crash would end it by ExitProcess,
	// which stops the other threads wherever they are and then runs the DLLs' detach code, the C runtime flushing its
	// streams among it: a lock a stopped thread held (the log being written) then waits for ever, and the process hangs
	::TerminateProcess(::GetCurrentProcess(), Exception->ExceptionRecord->ExceptionCode);
	return EXCEPTION_EXECUTE_HANDLER;
}

// the fatal errors of the C runtime, reported as crashes with the stack where they happened
void report_and_terminate(DWORD const Code, void *Address)
{
	CONTEXT context{};
	::RtlCaptureContext(&context);
	EXCEPTION_RECORD record{};
	record.ExceptionCode = Code;
	record.ExceptionFlags = EXCEPTION_NONCONTINUABLE;
	record.ExceptionAddress = Address;
	EXCEPTION_POINTERS pointers{&record, &context};
	crash_filter(&pointers);
	::TerminateProcess(::GetCurrentProcess(), Code);
}

#ifdef _MSC_VER
#define EU07_RETURN_ADDRESS() _ReturnAddress()
#else
#define EU07_RETURN_ADDRESS() __builtin_return_address(0)
#endif

void on_abort(int)
{
	report_and_terminate(code_abort, EU07_RETURN_ADDRESS());
}

void __cdecl on_purecall()
{
	report_and_terminate(code_purecall, EU07_RETURN_ADDRESS());
}

void __cdecl on_invalid_parameter(wchar_t const *, wchar_t const *, wchar_t const *, unsigned int, uintptr_t)
{
	report_and_terminate(code_invalid_parameter, EU07_RETURN_ADDRESS());
}

// the starter passes the handles of the shared block and its events in the environment
void connect_to_starter()
{
	wchar_t value[128];
	auto const length{::GetEnvironmentVariableW(crashdump::channel_variable, value, static_cast<DWORD>(std::size(value)))};
	if ((length == 0) || (length >= std::size(value)))
	{
		return;
	}
	// the processes the simulator starts do not get it
	::SetEnvironmentVariableW(crashdump::channel_variable, nullptr);

	unsigned long long mapping{0}, request{0}, done{0};
	if (std::swscanf(value, L"%llx:%llx:%llx", &mapping, &request, &done) != 3)
	{
		return;
	}
	auto *view{static_cast<crashdump::channel_data *>(::MapViewOfFile(reinterpret_cast<HANDLE>(static_cast<ULONG_PTR>(mapping)), FILE_MAP_READ | FILE_MAP_WRITE, 0, 0, sizeof(crashdump::channel_data)))};
	if (view == nullptr)
	{
		return;
	}
	if ((view->magic != crashdump::channel_magic) || (view->version != crashdump::channel_version))
	{
		::UnmapViewOfFile(view);
		return;
	}
	channel = view;
	starter_request = reinterpret_cast<HANDLE>(static_cast<ULONG_PTR>(request));
	starter_done = reinterpret_cast<HANDLE>(static_cast<ULONG_PTR>(done));
}

void read_system_version()
{
	using rtlgetversion = LONG(WINAPI *)(PRTL_OSVERSIONINFOW);
	auto *const ntdll{::GetModuleHandleW(L"ntdll.dll")};
	auto const function{ntdll != nullptr ? reinterpret_cast<rtlgetversion>(reinterpret_cast<void *>(::GetProcAddress(ntdll, "RtlGetVersion"))) : nullptr};
	RTL_OSVERSIONINFOW version{};
	version.dwOSVersionInfoSize = sizeof(version);
	if ((function != nullptr) && (function(&version) == 0))
	{
		std::snprintf(system_version, sizeof(system_version), "Windows %lu.%lu build %lu", version.dwMajorVersion, version.dwMinorVersion, version.dwBuildNumber);
		system_build = version.dwBuildNumber;
	}
	under_wine = (ntdll != nullptr) && (::GetProcAddress(ntdll, "wine_get_version") != nullptr);
}

// the identifier the report of this run will have, drawn now: nothing is drawn or allocated when it crashes
void draw_report_id()
{
	std::random_device random;
	crashdump::ReportId bytes{};
	for (std::size_t index = 0; index < bytes.size(); index += 4)
	{
		auto const value{random()};
		for (std::size_t part = 0; part < 4; ++part)
		{
			bytes[index + part] = static_cast<std::byte>(value >> (8 * part));
		}
	}
	auto const id{crashdump::MakeReportId(bytes)};
	copy_text(report_uuid, crashdump::FormatUuid(id));
	copy_text(report_short, crashdump::FormatShortId(id));
}

void read_launcher()
{
	std::array<wchar_t, 64> value{};
	auto const length{::GetEnvironmentVariableW(launcher_variable, value.data(), static_cast<DWORD>(value.size()))};
	if ((length > 0) && (length < value.size()))
	{
		copy_wide(launcher_name, value.data());
	}
}

// RSDS, the CodeView record of a PDB 7.0 the linker writes into the debug directory of the image
struct codeview_record
{
	DWORD signature;
	GUID guid;
	DWORD age;
	char path[1];
};
constexpr DWORD codeview_signature{0x53445352};

// the identifiers the symbol stores file an image and its PDB under: the stamp and the size of the image, and the GUID and age
// of the PDB with its name
void read_build_ids()
{
	auto const *base{reinterpret_cast<BYTE const *>(::GetModuleHandleW(nullptr))};
	auto const *dos{reinterpret_cast<IMAGE_DOS_HEADER const *>(base)};
	auto const *nt{reinterpret_cast<IMAGE_NT_HEADERS const *>(base + dos->e_lfanew)};
	std::snprintf(code_id.data(), code_id.size(), "%08lX%lx", static_cast<unsigned long>(nt->FileHeader.TimeDateStamp), static_cast<unsigned long>(nt->OptionalHeader.SizeOfImage));
	auto const &directory{nt->OptionalHeader.DataDirectory[IMAGE_DIRECTORY_ENTRY_DEBUG]};
	auto const *entries{reinterpret_cast<IMAGE_DEBUG_DIRECTORY const *>(base + directory.VirtualAddress)};
	auto const count{directory.Size / sizeof(IMAGE_DEBUG_DIRECTORY)};
	for (std::size_t index = 0; index < count; ++index)
	{
		if (entries[index].Type != IMAGE_DEBUG_TYPE_CODEVIEW)
		{
			continue;
		}
		auto const *record{reinterpret_cast<codeview_record const *>(base + entries[index].AddressOfRawData)};
		if (record->signature != codeview_signature)
		{
			continue;
		}
		auto const &guid{record->guid};
		std::snprintf(debug_id.data(), debug_id.size(), "%08lX%04X%04X%02X%02X%02X%02X%02X%02X%02X%02X%lX", static_cast<unsigned long>(guid.Data1), guid.Data2, guid.Data3,
		              guid.Data4[0], guid.Data4[1], guid.Data4[2], guid.Data4[3], guid.Data4[4], guid.Data4[5], guid.Data4[6], guid.Data4[7], static_cast<unsigned long>(record->age));
		auto const *name{std::strrchr(record->path, '\\')};
		copy_text(pdb_name, name != nullptr ? name + 1 : record->path);
		return;
	}
}

template <std::size_t Size>
void copy_wide_text(std::array<wchar_t, Size> &Target, wchar_t const *Text)
{
	std::swprintf(Target.data(), Target.size(), L"%ls", Text);
}

// what eu07_wer.dll needs to write a report like this one, filled once the settings (the version) are read
void fill_wer_block()
{
	wer_block.magic = crashdump::wer_magic;
	wer_block.version = crashdump::wer_version;
	wer_block.phase_address = reinterpret_cast<ULONG_PTR>(crashdump::PhaseCell());
	wer_block.main_module_base = reinterpret_cast<ULONG_PTR>(::GetModuleHandleW(nullptr));
	copy_wide_text(wer_block.report_directory, report_directory);
	copy_wide_text(wer_block.log_path, log_paths[0]);
	copy_wide_text(wer_block.errors_path, log_paths[1]);
	copy_text(wer_block.short_id, text_of(report_short));
	copy_text(wer_block.crash_id, text_of(report_uuid));
	copy_text(wer_block.version_text, Global.asVersion);
	copy_text(wer_block.git_sha, GIT_SHA);
	copy_text(wer_block.branch, GIT_BRANCH);
	copy_text(wer_block.channel, BUILD_CHANNEL);
	copy_text(wer_block.ci_run, BUILD_RUN);
	auto const *exe{std::strrchr(executable_path, '\\')};
	copy_text(wer_block.exe, exe != nullptr ? exe + 1 : executable_path);
	copy_text(wer_block.code_id, text_of(code_id));
	copy_text(wer_block.debug_id, text_of(debug_id));
	copy_text(wer_block.pdb, text_of(pdb_name));
	copy_text(wer_block.launcher, text_of(launcher_name));
	copy_text(wer_block.system, text_of(system_version, sizeof(system_version)));
}

// eu07_wer.dll beside the executable, empty when it isn't there
std::wstring wer_helper_path()
{
	std::array<wchar_t, MAX_PATH * 2> path{};
	auto const length{::GetModuleFileNameW(nullptr, path.data(), static_cast<DWORD>(path.size()))};
	if ((length == 0) || (length >= path.size()))
	{
		return {};
	}
	std::filesystem::path const helper{std::filesystem::path{path.data()}.parent_path() / L"eu07_wer.dll"};
	std::error_code error;
	return std::filesystem::is_regular_file(helper, error) ? helper.wstring() : std::wstring{};
}

// keeps the newest reports, each a folder or the files starting with the same "crash_<date>_<time>"
void remove_old_reports()
{
	std::error_code error;
	std::filesystem::path const directory{report_directory};
	if (false == std::filesystem::is_directory(directory, error))
	{
		return;
	}
	std::set<std::wstring, std::greater<>> stamps;
	std::vector<std::filesystem::path> files;
	for (auto const &entry : std::filesystem::directory_iterator(directory, error))
	{
		auto const filename{entry.path().filename().wstring()};
		if ((filename.size() >= report_stamp_length) && (filename.compare(0, 6, L"crash_") == 0) && (entry.is_regular_file(error) || entry.is_directory(error)))
		{
			stamps.insert(filename.substr(0, report_stamp_length));
			files.push_back(entry.path());
		}
	}
	if (stamps.size() <= reports_kept)
	{
		return;
	}
	auto const oldestkept{*std::next(stamps.begin(), reports_kept - 1)};
	for (auto const &file : files)
	{
		if (file.filename().wstring().substr(0, report_stamp_length) < oldestkept)
		{
			std::filesystem::remove_all(file, error);
		}
	}
}

} // namespace

void crashdump_install()
{
	main_thread_id = ::GetCurrentThreadId();
	::GetLocalTime(&start_time);
	start_tick = ::GetTickCount64();
	draw_report_id();
	read_launcher();
	read_build_ids();

	crashdump::UseCurrentFolder();
	wchar_t path[MAX_PATH * 2];
	auto const length{::GetModuleFileNameW(nullptr, path, MAX_PATH * 2)};
	path[std::min<DWORD>(length, MAX_PATH * 2 - 1)] = L'\0';
	::WideCharToMultiByte(CP_UTF8, 0, path, -1, executable_path, sizeof(executable_path), nullptr, nullptr);
	auto const *filename{std::wcsrchr(path, L'\\')};
	std::swprintf(executable_stem, std::size(executable_stem), L"%ls", filename != nullptr ? filename + 1 : path);
	if (auto *extension{std::wcsrchr(executable_stem, L'.')})
	{
		*extension = L'\0';
	}
	cpu_features::brand(processor_name);
	read_system_version();
	connect_to_starter();

	report_request = ::CreateEventW(nullptr, FALSE, FALSE, nullptr);
	report_written = ::CreateEventW(nullptr, TRUE, FALSE, nullptr);
	report_done = ::CreateEventW(nullptr, TRUE, FALSE, nullptr);
	crash_done = ::CreateEventW(nullptr, TRUE, FALSE, nullptr);
	if ((report_request != nullptr) && (report_written != nullptr) && (report_done != nullptr) && (crash_done != nullptr))
	{
		reporter_thread = ::CreateThread(nullptr, 256 * 1024, reporter_main, nullptr, STACK_SIZE_PARAM_IS_A_RESERVATION, &reporter_thread_id);
	}

	// a debugger gets the unhandled exceptions before the filter, and the fatal errors of the C runtime keep stopping in it as they did
	::SetUnhandledExceptionFilter(crash_filter);
	if (::IsDebuggerPresent() == FALSE)
	{
#ifdef _MSC_VER
		// abort() reports to the system directly by default, past the filter
		_set_abort_behavior(0, _WRITE_ABORT_MSG | _CALL_REPORTFAULT);
#endif
		std::signal(SIGABRT, on_abort);
		_set_purecall_handler(on_purecall);
		_set_invalid_parameter_handler(on_invalid_parameter);
	}

	remove_old_reports();
}

void crashdump_set_info(char const *Name, std::string const &Value)
{
	if (Name == nullptr)
	{
		return;
	}
	std::scoped_lock lock(info_mutex);
	auto const used{info_used.load()};
	std::size_t index{0};
	while ((index < used) && (std::strncmp(info_entries[index].name, Name, sizeof(info_entries[index].name) - 1) != 0))
	{
		++index;
	}
	if (index >= std::size(info_entries))
	{
		return;
	}
	auto &entry{info_entries[index]};
	std::snprintf(entry.value, sizeof(entry.value), "%s", Value.c_str());
	// a fail fast, reported by eu07_wer.dll, is marked as the simulator's own reports are
	if (std::string_view{Name} == "gpu_unsupported")
	{
		copy_text(wer_block.gpu_unsupported, Value);
	}
	if (index == used)
	{
		std::snprintf(entry.name, sizeof(entry.name), "%s", Name);
		info_used.store(used + 1);
	}
}

void crashdump_note_log(char const *Text, std::size_t const Length)
{
	auto const capacity{std::size(log_ring)};
	for (std::size_t index = 0; index <= Length; ++index)
	{
		log_ring[log_written % capacity] = index < Length ? Text[index] : '\n';
		++log_written;
	}
}

void crashdump_set_log_file(crashdump_log_file const File, std::string const &Path)
{
	wchar_t relative[MAX_PATH * 2];
	if (::MultiByteToWideChar(CP_ACP, 0, Path.c_str(), -1, relative, MAX_PATH * 2) == 0)
	{
		return;
	}
	auto &target{log_paths[File == crashdump_log_file::log ? 0 : 1]};
	auto const length{::GetFullPathNameW(relative, MAX_PATH * 2, target, nullptr)};
	if ((length == 0) || (length >= MAX_PATH * 2))
	{
		target[0] = L'\0';
	}
	copy_wide_text(File == crashdump_log_file::log ? wer_block.log_path : wer_block.errors_path, target);
}


namespace crashdump
{

void SetGpu(GpuInUse const &Gpu)
{
	std::scoped_lock lock(info_mutex);
	gpu_in_use.vendor = Gpu.vendorId;
	gpu_in_use.device = Gpu.deviceId;
	copy_text(gpu_in_use.name, Gpu.name);
	copy_text(gpu_in_use.api, Gpu.api);
	copy_text(gpu_in_use.api_version, Gpu.apiVersion);
	copy_text(gpu_in_use.driver, Gpu.driver);
	gpu_known = true;
}

void AddAdapter(AdapterSeen const &Adapter)
{
	std::scoped_lock lock(info_mutex);
	if (adapter_count >= adapters.size())
	{
		return;
	}
	auto &record{adapters[adapter_count]};
	record.vendor = Adapter.vendorId;
	record.device = Adapter.deviceId;
	copy_text(record.name, Adapter.name);
	copy_text(record.driver, Adapter.driverVersion);
	copy_text(record.driver_version, DriverVersionFromWindows(Adapter.vendorId, Adapter.driverVersion));
	++adapter_count;
}

void SetVehicle(std::string_view const Name)
{
	crashdump_set_info("vehicle", std::string{Name});
}

void UseCurrentFolder()
{
	std::array<wchar_t, MAX_PATH> path{};
	auto const length{::GetCurrentDirectoryW(static_cast<DWORD>(path.size()), path.data())};
	if ((length > 0) && (length < path.size()))
	{
		std::swprintf(report_directory, std::size(report_directory), L"%ls\\crashdumps", path.data());
	}
	else
	{
		std::swprintf(report_directory, std::size(report_directory), L"crashdumps");
	}
}

void ReportFatal(std::string_view const Kind, std::string_view const Message)
{
	// before the installation, or once the run crashed, there is no report to write; and one error is reported per run
	if ((report_request == nullptr) || (crash_started != 0) || (::InterlockedCompareExchange(&fatal_started, 1, 0) != 0))
	{
		return;
	}
	take_report_turn(60 * 1000);
	copy_text(fatal_kind, Kind);
	copy_text(fatal_message, Message);
	CONTEXT context{};
	::RtlCaptureContext(&context);
	EXCEPTION_RECORD record{};
	record.ExceptionCode = code_fatal_error;
	record.ExceptionAddress = EU07_RETURN_ADDRESS();
	EXCEPTION_POINTERS pointers{&record, &context};
	report_kind = ReportKind::fatalError;
	crash_exception = &pointers;
	crash_thread_id = ::GetCurrentThreadId();
	bool written{true};
	if (reporter_thread != nullptr)
	{
		::SetEvent(report_request);
		written = ::WaitForSingleObject(report_done, static_cast<DWORD>((Global.crashdump_full ? 16 : 4) * 60 * 1000)) == WAIT_OBJECT_0;
	}
	else
	{
		write_report();
	}
	// the pointers are gone with this frame
	crash_exception = nullptr;
	report_kind = ReportKind::crash;
	// a crash after the error, the one it leads to most of the time, gets a report of its own: an id of its own, which the
	// server takes as another report, and a folder of its own. not while the report is still being written, which reads it
	if (written)
	{
		draw_report_id();
		copy_text(wer_block.short_id, text_of(report_short));
		copy_text(wer_block.crash_id, text_of(report_uuid));
		RenewSessionIds(text_of(report_uuid), text_of(report_short));
	}
	::InterlockedExchange(&report_busy, 0);
}

std::string ShortId()
{
	return std::string{text_of(report_short)};
}

std::string ReportUuid()
{
	return std::string{text_of(report_uuid)};
}

void EnableWerHelper(bool const Enabled)
{
	auto const helper{wer_helper_path()};
	if (helper.empty())
	{
		return;
	}
	DWORD const zero{0};
	if (false == Enabled)
	{
		// a value left by a run before, which named this copy of the helper
		::RegDeleteKeyValueW(HKEY_CURRENT_USER, wer_helper_key, helper.c_str());
		return;
	}
	fill_wer_block();
	// Windows hands a crash to a helper module named in the registry only; the key of the user needs no administrator
	if (::RegSetKeyValueW(HKEY_CURRENT_USER, wer_helper_key, helper.c_str(), REG_DWORD, &zero, sizeof(zero)) != ERROR_SUCCESS)
	{
		return;
	}
	wer_registered = SUCCEEDED(::WerRegisterRuntimeExceptionModule(helper.c_str(), &wer_block));
}


} // namespace crashdump

#else

void crashdump_install() { /* no crash dumps on this platform */ }

void crashdump_set_info(char const *, std::string const &) { /* no crash dumps on this platform */ }

void crashdump_note_log(char const *, std::size_t) { /* no crash dumps on this platform */ }

void crashdump_set_log_file(crashdump_log_file, std::string const &) { /* no crash dumps on this platform */ }

namespace crashdump
{

void SetGpu(GpuInUse const &) 
{
	// the crash report is written on Windows only: elsewhere there is nothing to keep it for
}

void AddAdapter(AdapterSeen const &) 
{
	// the crash report is written on Windows only: elsewhere there is nothing to keep it for
}

void SetVehicle(std::string_view) 
{
	// the crash report is written on Windows only: elsewhere there is nothing to keep it for
}

void UseCurrentFolder()
{
	// the crash report is written on Windows only
}

void ReportFatal(std::string_view, std::string_view) 
{
	// the crash report is written on Windows only: elsewhere there is nothing to keep it for
}

std::string ShortId()
{
	return {};
}

std::string ReportUuid()
{
	return {};
}

void EnableWerHelper(bool) 
{
	// the crash report is written on Windows only: elsewhere there is nothing to keep it for
}

} // namespace crashdump

#endif
