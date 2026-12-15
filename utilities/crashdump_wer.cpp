/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// eu07_wer.dll, the runtime exception helper module of Windows Error Reporting: see utilities/crashdump_wer.h. WER loads it
// into its own process when the simulator ends in a fail fast, and this writes the report the simulator couldn't write
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <psapi.h>
#include <werapi.h>

#include <algorithm>
#include <array>
#include <cstdio>
#include <cstring>
#include <cwchar>
#include <string_view>
#include <type_traits>

#include "utilities/crashdump_channel.h"
#include "utilities/crashdump_format.h"
#include "utilities/crashdump_wer.h"

namespace
{

template <std::size_t Size>
std::string_view text_of(std::array<char, Size> const &Text)
{
	return {Text.data(), static_cast<std::size_t>(std::ranges::find(Text, '\0') - Text.begin())};
}

// the block the simulator left at the address WER gives back, read from the crashed process; false when it isn't one
bool read_registration(HANDLE const Process, void const *Address, crashdump::wer_registration &Registration)
{
	SIZE_T read{0};
	if ((::ReadProcessMemory(Process, Address, &Registration, sizeof(Registration), &read) == FALSE) || (read != sizeof(Registration)))
	{
		return false;
	}
	Registration.report_directory.back() = L'\0';
	Registration.log_path.back() = L'\0';
	Registration.errors_path.back() = L'\0';
	return (Registration.magic == crashdump::wer_magic) && (Registration.version == crashdump::wer_version);
}

// the phase the run was in, read from where the simulator keeps it
crashdump::Phase read_phase(HANDLE const Process, crashdump::wer_registration const &Registration)
{
	std::uint8_t phase{static_cast<std::uint8_t>(crashdump::Phase::startup)};
	SIZE_T read{0};
	::ReadProcessMemory(Process, reinterpret_cast<void const *>(static_cast<ULONG_PTR>(Registration.phase_address)), &phase, sizeof(phase), &read);
	return static_cast<crashdump::Phase>(phase);
}

void write_text(wchar_t const *Path, std::string_view const Text)
{
	auto const file{::CreateFileW(Path, GENERIC_WRITE, 0, nullptr, CREATE_ALWAYS, FILE_ATTRIBUTE_NORMAL, nullptr)};
	if (file == INVALID_HANDLE_VALUE)
	{
		return;
	}
	DWORD written{0};
	::WriteFile(file, Text.data(), static_cast<DWORD>(Text.size()), &written, nullptr);
	::CloseHandle(file);
}

void copy_log(wchar_t const *Source, wchar_t const *Folder, wchar_t const *Name)
{
	if (Source[0] == L'\0')
	{
		return;
	}
	std::array<wchar_t, MAX_PATH * 3> path{};
	std::swprintf(path.data(), path.size(), L"%ls\\%ls", Folder, Name);
	::CopyFileW(Source, path.data(), FALSE);
}

// the module of the crashed process an address is in, and the offset in it
bool module_of(HANDLE const Process, void const *Address, std::array<char, MAX_PATH * 3> &Name, ULONG_PTR &Offset)
{
	MEMORY_BASIC_INFORMATION region{};
	std::array<wchar_t, MAX_PATH * 2> path{};
	if ((::VirtualQueryEx(Process, Address, &region, sizeof(region)) == 0) || (region.Type != MEM_IMAGE) ||
	    (::GetMappedFileNameW(Process, region.AllocationBase, path.data(), static_cast<DWORD>(path.size())) == 0))
	{
		return false;
	}
	path.back() = L'\0';
	auto const *name{std::wcsrchr(path.data(), L'\\')};
	::WideCharToMultiByte(CP_UTF8, 0, name != nullptr ? name + 1 : path.data(), -1, Name.data(), static_cast<int>(Name.size()), nullptr, nullptr);
	Name.back() = '\0';
	Offset = reinterpret_cast<ULONG_PTR>(Address) - reinterpret_cast<ULONG_PTR>(region.AllocationBase);
	return true;
}

void write_hex(crashdump::JsonWriter &Json, std::string_view const Name, unsigned long long const Value)
{
	std::array<char, 24> text{};
	std::snprintf(text.data(), text.size(), "0x%llx", Value);
	Json.Field(Name, text.data());
}

void write_json(wchar_t const *Path, crashdump::wer_registration const &Registration, WER_RUNTIME_EXCEPTION_INFORMATION const &Information, bool const Dumped,
                unsigned long const DumpError, bool const UploadDumped)
{
	static std::array<char, 16 * 1024> buffer{};
	SYSTEMTIME utc;
	::GetSystemTime(&utc);
	std::array<char, 32> created{};
	std::snprintf(created.data(), created.size(), "%04u-%02u-%02uT%02u:%02u:%02uZ", utc.wYear, utc.wMonth, utc.wDay, utc.wHour, utc.wMinute, utc.wSecond);

	crashdump::JsonWriter json{buffer};
	json.BeginObject();
	json.Field("schema", crashdump::reportSchema);
	json.Field("crash_id", text_of(Registration.crash_id));
	json.Field("short_id", text_of(Registration.short_id));
	json.Field("kind", crashdump::ReportKindName(crashdump::ReportKind::crash));
	json.Field("created_utc", text_of(created));

	json.Key("build");
	json.BeginObject();
	json.Field("version", text_of(Registration.version_text));
	json.Field("git_sha", text_of(Registration.git_sha));
	json.Field("branch", text_of(Registration.branch));
	json.Field("ci_run", text_of(Registration.ci_run));
	json.Field("channel", text_of(Registration.channel));
	json.Field("exe", text_of(Registration.exe));
	json.Field("code_id", text_of(Registration.code_id));
	json.Field("debug_id", text_of(Registration.debug_id));
	json.Field("pdb", text_of(Registration.pdb));
	json.EndObject();

	json.Key("os");
	json.BeginObject();
	json.Field("family", "windows");
	json.Field("version", text_of(Registration.system));
	json.EndObject();

	// the card marked unsupported by the GPU policy, as in the simulator's own reports: the gate doesn't count it
	auto const unsupported{text_of(Registration.gpu_unsupported)};
	json.Key("gpu");
	json.BeginObject();
	if (unsupported.empty())
	{
		json.FieldNull("unsupported");
	}
	else
	{
		json.Field("unsupported", unsupported);
	}
	json.EndObject();
	json.Key("tags");
	json.BeginArray();
	if (false == unsupported.empty())
	{
		json.String("gpu_unsupported");
	}
	json.EndArray();

	json.Key("session");
	json.BeginObject();
	json.Field("phase", crashdump::PhaseName(read_phase(Information.hProcess, Registration)));
	json.Field("launcher", text_of(Registration.launcher));
	json.EndObject();

	auto const &record{Information.exceptionRecord};
	json.Key("exception");
	json.BeginObject();
	write_hex(json, "code", record.ExceptionCode);
	json.Field("name", record.ExceptionCode == 0xC0000409 ? "fail fast" : "reported by Windows Error Reporting");
	std::array<char, MAX_PATH * 3> module{};
	if (ULONG_PTR offset{0}; module_of(Information.hProcess, record.ExceptionAddress, module, offset))
	{
		json.Field("module", module.data());
		write_hex(json, "offset", offset);
	}
	else
	{
		json.FieldNull("module");
		write_hex(json, "address", reinterpret_cast<ULONG_PTR>(record.ExceptionAddress));
	}
	if (record.NumberParameters > 0)
	{
		// the code of a fail fast (FAST_FAIL_*) is its first parameter
		write_hex(json, "parameter", record.ExceptionInformation[0]);
	}
	json.EndObject();

	json.Key("dump");
	json.BeginObject();
	if (Dumped)
	{
		json.Field("file", "crash.dmp");
	}
	else
	{
		json.FieldNull("file");
	}
	if (UploadDumped)
	{
		json.Field("upload_file", "crash.upload.dmp");
	}
	else
	{
		json.FieldNull("upload_file");
	}
	json.Field("profile", "small");
	json.Field("written_by", "eu07_wer");
	json.FieldInteger("error", static_cast<std::int64_t>(DumpError));
	json.EndObject();
	json.FieldBool("truncated", json.Truncated());
	json.EndObject();
	write_text(Path, json.Text());
}

void write_report(crashdump::wer_registration const &Registration, WER_RUNTIME_EXCEPTION_INFORMATION const &Information)
{
	SYSTEMTIME now;
	::GetLocalTime(&now);
	std::array<wchar_t, 16> shortid{};
	::MultiByteToWideChar(CP_UTF8, 0, Registration.short_id.data(), -1, shortid.data(), static_cast<int>(shortid.size()));
	std::array<wchar_t, MAX_PATH * 3> folder{};
	std::swprintf(folder.data(), folder.size(), L"%ls\\crash_%04u-%02u-%02u_%02u-%02u-%02u_%ls", Registration.report_directory.data(), now.wYear, now.wMonth, now.wDay, now.wHour,
	              now.wMinute, now.wSecond, shortid.data());
	::CreateDirectoryW(Registration.report_directory.data(), nullptr);
	::CreateDirectoryW(folder.data(), nullptr);

	// the pointers WER gives are copies in this process
	auto record{Information.exceptionRecord};
	auto context{Information.context};
	EXCEPTION_POINTERS pointers{&record, &context};
	static crashdump::channel_data data{};
	data.magic = crashdump::channel_magic;
	data.version = crashdump::channel_version;
	data.process_id = ::GetProcessId(Information.hProcess);
	data.thread_id = ::GetThreadId(Information.hThread);
	data.exception_pointers = reinterpret_cast<ULONG_PTR>(&pointers);
	data.main_module_base = Registration.main_module_base;
	data.full_memory = 0;
	std::swprintf(data.dump_path, crashdump::path_capacity, L"%ls\\crash.dmp", folder.data());
	data.comment_length = static_cast<std::uint32_t>(std::snprintf(data.comment, crashdump::comment_capacity, "MaSzyna crash report\n\ncrash id: %s (%s)\nwritten by eu07_wer after a fail fast\n",
	                                                               Registration.short_id.data(), Registration.crash_id.data()));
	auto const dumped{crashdump_write_minidump(Information.hProcess, data, false)};
	std::array<wchar_t, MAX_PATH * 3> path{};
	std::swprintf(path.data(), path.size(), L"%ls\\crash.upload.dmp", folder.data());
	// written from WerFault's process: no thread of the crashed one writes it
	auto const uploaded{crashdump_write_upload_minidump(Information.hProcess, data, false, path.data(), 0) == 0};

	std::swprintf(path.data(), path.size(), L"%ls\\crash.json", folder.data());
	write_json(path.data(), Registration, Information, dumped, data.error, uploaded);
	std::swprintf(path.data(), path.size(), L"%ls\\info.txt", folder.data());
	write_text(path.data(), {data.comment, data.comment_length});
	copy_log(Registration.log_path.data(), folder.data(), L"log.txt");
	copy_log(Registration.errors_path.data(), folder.data(), L"errors.txt");
}

} // namespace

// the three functions WER looks the module up for. the crash isn't claimed: Windows goes on with its own reporting of it,
// the simulator's report is written beside
extern "C" __declspec(dllexport) HRESULT WINAPI OutOfProcessExceptionEventCallback(PVOID Context, PWER_RUNTIME_EXCEPTION_INFORMATION const Information, BOOL *OwnershipClaimed,
                                                                                    PWSTR, PDWORD, PDWORD)
{
	if (OwnershipClaimed != nullptr)
	{
		*OwnershipClaimed = FALSE;
	}
	if ((Information == nullptr) || (Context == nullptr))
	{
		return S_OK;
	}
	static crashdump::wer_registration registration{};
	if (read_registration(Information->hProcess, Context, registration))
	{
		write_report(registration, *Information);
	}
	return S_OK;
}

extern "C" __declspec(dllexport) HRESULT WINAPI OutOfProcessExceptionEventSignatureCallback(PVOID, PWER_RUNTIME_EXCEPTION_INFORMATION const, DWORD, PWSTR, PDWORD, PWSTR, PDWORD)
{
	// never asked for: the crash isn't claimed
	return E_NOTIMPL;
}

extern "C" __declspec(dllexport) HRESULT WINAPI OutOfProcessExceptionEventDebuggerLaunchCallback(PVOID, PWER_RUNTIME_EXCEPTION_INFORMATION const, PBOOL IsCustomDebugger, PWSTR, PDWORD,
                                                                                                  PBOOL IsDebuggerAutolaunch)
{
	if (IsCustomDebugger != nullptr)
	{
		*IsCustomDebugger = FALSE;
	}
	if (IsDebuggerAutolaunch != nullptr)
	{
		*IsDebuggerAutolaunch = FALSE;
	}
	return S_OK;
}

// WER calls them by these names with these types
static_assert(std::is_same_v<decltype(&OutOfProcessExceptionEventCallback), PFN_WER_RUNTIME_EXCEPTION_EVENT>);
static_assert(std::is_same_v<decltype(&OutOfProcessExceptionEventSignatureCallback), PFN_WER_RUNTIME_EXCEPTION_EVENT_SIGNATURE>);
static_assert(std::is_same_v<decltype(&OutOfProcessExceptionEventDebuggerLaunchCallback), PFN_WER_RUNTIME_EXCEPTION_DEBUGGER_LAUNCH>);
