/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once
// the crashes the simulator can't report itself: a fail fast (__fastfail, the stack buffer overrun and the heap corruption
// checks of the C runtime and of Windows end the process past every handler in it) never reach the filter of
// utilities/crashdump.cpp. Windows Error Reporting hands them to a runtime exception helper module, eu07_wer.dll, in a
// process of its own (Windows 10 20H1 and later), which writes the report the simulator would have written: the dump, read
// from outside, and a crash.json of what the simulator left for it in this block.
//
// the simulator registers the DLL with WerRegisterRuntimeExceptionModule, the address of the block being the context WER
// gives back, and names it in HKCU\Software\Microsoft\Windows\Windows Error Reporting\RuntimeExceptionHelperModules, which a
// user may write without being an administrator. crashdump.wer no in eu07.ini leaves both out.
#ifdef _WIN32
#include <array>
#include <cstddef>
#include <cstdint>

namespace crashdump
{

constexpr std::uint32_t wer_magic{0x52455745}; // "EWER"
constexpr std::uint32_t wer_version{2};
constexpr std::size_t wer_path_capacity{520};
constexpr wchar_t const *wer_helper_key{L"Software\\Microsoft\\Windows\\Windows Error Reporting\\RuntimeExceptionHelperModules"};

// read by eu07_wer.dll from the crashed process with ReadProcessMemory: plain data only (the arrays are standard layout),
// the layout fixed by the version
struct wer_registration
{
	std::uint32_t magic;
	std::uint32_t version;
	// the address of the byte of the phase of the run (crashdump::Phase) in the crashed process
	std::uint64_t phase_address;
	std::uint64_t main_module_base;
	std::uint64_t start_unix_ms;
	std::array<wchar_t, wer_path_capacity> report_directory;
	std::array<wchar_t, wer_path_capacity> log_path;
	std::array<wchar_t, wer_path_capacity> errors_path;
	std::array<char, 16> short_id;
	std::array<char, 40> crash_id;
	std::array<char, 128> version_text;
	std::array<char, 48> git_sha;
	std::array<char, 96> branch;
	std::array<char, 24> channel;
	std::array<char, 24> ci_run;
	std::array<char, 128> exe;
	std::array<char, 24> code_id;
	std::array<char, 48> debug_id;
	std::array<char, 128> pdb;
	std::array<char, 64> launcher;
	std::array<char, 96> system;
	// the rule of the GPU policy that marks the card unsupported, empty when none does (version 2)
	std::array<char, 64> gpu_unsupported;
};

} // namespace crashdump
#endif
