/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "utilities/childprocess.h"

#include <algorithm>
#include <array>
#include <format>
#include <vector>

#ifdef _WIN32
#include <windows.h>
#include <thread>
#else
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>
// POSIX leaves the declaration of environ to the program: the <unistd.h> of macOS has none
extern char **environ; // NOSONAR: declared as POSIX has it, the system writes it
#endif

#ifdef _WIN32
namespace
{

class OwnedHandle
{
  public:
	OwnedHandle() = default;
	explicit OwnedHandle(HANDLE const Handle) : handle{Handle} {}
	~OwnedHandle()
	{
		Reset();
	}
	OwnedHandle(OwnedHandle const &) = delete;
	OwnedHandle &operator=(OwnedHandle const &) = delete;
	HANDLE Get() const
	{
		return handle;
	}
	HANDLE *Put()
	{
		Reset();
		return &handle;
	}
	void Reset()
	{
		if (handle != nullptr && handle != INVALID_HANDLE_VALUE)
			CloseHandle(handle);
		handle = nullptr;
	}

  private:
	HANDLE handle{nullptr};
};

// as the names of the files are given to the system elsewhere: from the code page of this process
std::wstring wide(std::string_view const text)
{
	return std::filesystem::path{std::string{text}}.wstring();
}

// an argument of the command line as the C runtime of the program splits it: quoted when it has to be, the backslashes before
// a quote doubled
std::wstring quoted(std::wstring const &argument)
{
	if (false == argument.empty() && argument.find_first_of(L" \t\n\v\"") == std::wstring::npos)
		return argument;
	std::wstring result{L"\""};
	std::size_t backslashes{0};
	for (auto const character : argument)
	{
		if (character == L'\\')
		{
			++backslashes;
			continue;
		}
		result.append(character == L'"' ? backslashes * 2 + 1 : backslashes, L'\\');
		result += character;
		backslashes = 0;
	}
	result.append(backslashes * 2, L'\\');
	result += L'"';
	return result;
}

// the variables of this process with those of Environment set over them, as CreateProcessW takes them
std::wstring environmentBlock(std::span<std::pair<std::string, std::string> const> const environment)
{
	std::vector<std::wstring> entries;
	if (auto *const strings{GetEnvironmentStringsW()}; strings != nullptr)
	{
		for (auto const *entry{strings}; *entry != L'\0'; entry += wcslen(entry) + 1)
			entries.emplace_back(entry);
		FreeEnvironmentStringsW(strings);
	}
	for (auto const &[name, value] : environment)
	{
		auto const key{wide(name) + L"="};
		std::erase_if(entries, [&key](std::wstring const &entry) {
			return entry.size() >= key.size() && CompareStringOrdinal(entry.c_str(), static_cast<int>(key.size()), key.c_str(), static_cast<int>(key.size()), TRUE) == CSTR_EQUAL;
		});
		entries.emplace_back(key + wide(value));
	}
	std::wstring block;
	for (auto const &entry : entries)
	{
		block += entry;
		block += L'\0';
	}
	block += L'\0';
	return block;
}

std::string readAll(HANDLE const pipe)
{
	std::string result;
	std::array<char, 4096> buffer{};
	DWORD count{0};
	while (ReadFile(pipe, buffer.data(), static_cast<DWORD>(buffer.size()), &count, nullptr) && count > 0)
		result.append(buffer.data(), count);
	return result;
}

} // namespace

ChildProcessRun RunChildProcess(std::string_view const Program, std::span<std::string const> const Arguments, std::filesystem::path const &Folder,
                                std::span<std::pair<std::string, std::string> const> const Environment)
{
	ChildProcessRun result;
	SECURITY_ATTRIBUTES inherited{sizeof(SECURITY_ATTRIBUTES), nullptr, TRUE};
	OwnedHandle outputRead;
	OwnedHandle outputWrite;
	OwnedHandle errorsRead;
	OwnedHandle errorsWrite;
	if (FALSE == CreatePipe(outputRead.Put(), outputWrite.Put(), &inherited, 0) || FALSE == CreatePipe(errorsRead.Put(), errorsWrite.Put(), &inherited, 0))
	{
		result.failure = std::format("no pipe for {}: error {}", Program, GetLastError());
		return result;
	}
	SetHandleInformation(outputRead.Get(), HANDLE_FLAG_INHERIT, 0);
	SetHandleInformation(errorsRead.Get(), HANDLE_FLAG_INHERIT, 0);
	OwnedHandle input{CreateFileW(L"NUL", GENERIC_READ, FILE_SHARE_READ | FILE_SHARE_WRITE, &inherited, OPEN_EXISTING, 0, nullptr)};

	// the program inherits these three handles and no other one of this process
	std::array handles{input.Get(), outputWrite.Get(), errorsWrite.Get()};
	SIZE_T size{0};
	InitializeProcThreadAttributeList(nullptr, 1, 0, &size);
	std::vector<std::byte> storage(size);
	auto *const attributes{reinterpret_cast<LPPROC_THREAD_ATTRIBUTE_LIST>(storage.data())};
	if (FALSE == InitializeProcThreadAttributeList(attributes, 1, 0, &size))
	{
		result.failure = std::format("{} couldn't be started: error {}", Program, GetLastError());
		return result;
	}
	STARTUPINFOEXW startup{};
	startup.StartupInfo.cb = sizeof(startup);
	startup.StartupInfo.dwFlags = STARTF_USESTDHANDLES;
	startup.StartupInfo.hStdInput = input.Get();
	startup.StartupInfo.hStdOutput = outputWrite.Get();
	startup.StartupInfo.hStdError = errorsWrite.Get();
	startup.lpAttributeList = attributes;
	auto command{quoted(wide(Program))};
	for (auto const &argument : Arguments)
		command += L' ' + quoted(wide(argument));
	auto environment{environmentBlock(Environment)};
	auto const folder{Folder.wstring()};
	PROCESS_INFORMATION created{};
	auto const made{UpdateProcThreadAttribute(attributes, 0, PROC_THREAD_ATTRIBUTE_HANDLE_LIST, handles.data(), sizeof(HANDLE) * handles.size(), nullptr, nullptr) &&
	                CreateProcessW(nullptr, command.data(), nullptr, nullptr, TRUE, CREATE_NO_WINDOW | CREATE_UNICODE_ENVIRONMENT | EXTENDED_STARTUPINFO_PRESENT, environment.data(),
	                               folder.empty() ? nullptr : folder.c_str(), &startup.StartupInfo, &created)};
	auto const error{GetLastError()};
	DeleteProcThreadAttributeList(attributes);
	// the program has its own handles of the ends it writes to: the reads end once it closes them
	outputWrite.Reset();
	errorsWrite.Reset();
	input.Reset();
	if (false == made)
	{
		result.failure = std::format("{} couldn't be started: error {}", Program, error);
		return result;
	}
	OwnedHandle const process{created.hProcess};
	CloseHandle(created.hThread);
	result.started = true;
	{
		std::jthread const errors{[&result, &errorsRead]() { result.errors = readAll(errorsRead.Get()); }};
		result.output = readAll(outputRead.Get());
	}
	WaitForSingleObject(process.Get(), INFINITE);
	if (DWORD code{0}; GetExitCodeProcess(process.Get(), &code))
		result.exitCode = static_cast<int>(code);
	return result;
}
#else
namespace
{

// the variables of this process with those of Environment set over them
std::vector<std::string> environmentOf(std::span<std::pair<std::string, std::string> const> const environment)
{
	std::vector<std::string> result;
	for (auto **entry{environ}; *entry != nullptr; ++entry)
	{
		std::string_view const text{*entry};
		auto const replaced{std::ranges::any_of(environment, [text](std::pair<std::string, std::string> const &variable) {
			return text.size() > variable.first.size() && text.starts_with(variable.first) && text[variable.first.size()] == '=';
		})};
		if (false == replaced)
			result.emplace_back(text);
	}
	for (auto const &[name, value] : environment)
		result.emplace_back(std::format("{}={}", name, value));
	return result;
}

std::vector<char *> pointersTo(std::vector<std::string> &strings)
{
	std::vector<char *> result;
	for (auto &text : strings)
		result.push_back(text.data());
	result.push_back(nullptr);
	return result;
}

// what came into a pipe poll() found ready; once it's closed it's left out of the next polls, and Open counts it off
void readReady(pollfd &pipe, std::string &target, std::array<char, 4096> &buffer, int &open)
{
	if (pipe.fd < 0 || pipe.revents == 0)
		return;
	auto const count{read(pipe.fd, buffer.data(), buffer.size())};
	if (count > 0)
	{
		target.append(buffer.data(), static_cast<std::size_t>(count));
		return;
	}
	if (count < 0 && errno == EINTR)
		return;
	pipe.fd = -1;
	--open;
}

// both pipes read until the program closes them, so it never waits on a full one
void readBoth(int const output, int const errors, ChildProcessRun &result)
{
	std::array pipes{pollfd{output, POLLIN, 0}, pollfd{errors, POLLIN, 0}};
	std::array<char, 4096> buffer{};
	auto open{2};
	while (open > 0)
	{
		if (poll(pipes.data(), pipes.size(), -1) < 0 && errno != EINTR)
			return;
		readReady(pipes[0], result.output, buffer, open);
		readReady(pipes[1], result.errors, buffer, open);
	}
}

} // namespace

ChildProcessRun RunChildProcess(std::string_view const Program, std::span<std::string const> const Arguments, std::filesystem::path const &Folder,
                                std::span<std::pair<std::string, std::string> const> const Environment)
{
	ChildProcessRun result;
	std::array output{-1, -1};
	std::array errors{-1, -1};
	if (pipe(output.data()) != 0 || pipe(errors.data()) != 0)
	{
		result.failure = std::format("no pipe for {}: {}", Program, std::strerror(errno));
		for (auto const end : {output[0], output[1], errors[0], errors[1]})
			if (end >= 0)
				close(end);
		return result;
	}
	posix_spawn_file_actions_t actions;
	posix_spawn_file_actions_init(&actions);
	posix_spawn_file_actions_addopen(&actions, 0, "/dev/null", O_RDONLY, 0);
	posix_spawn_file_actions_adddup2(&actions, output[1], 1);
	posix_spawn_file_actions_adddup2(&actions, errors[1], 2);
	for (auto const end : {output[0], output[1], errors[0], errors[1]})
		posix_spawn_file_actions_addclose(&actions, end);
	// the descriptors of this process (its log files, the sockets of the network) stay with it
#if defined(__GLIBC__) && (__GLIBC__ > 2 || __GLIBC_MINOR__ >= 34)
	posix_spawn_file_actions_addclosefrom_np(&actions, 3);
#endif
	auto spawned{0};
	if (false == Folder.empty())
	{
#if defined(__APPLE__) || (defined(__GLIBC__) && (__GLIBC__ > 2 || __GLIBC_MINOR__ >= 29))
		spawned = posix_spawn_file_actions_addchdir_np(&actions, Folder.c_str());
#else
		spawned = ENOTSUP;
#endif
	}
	std::vector<std::string> strings{std::string{Program}};
	strings.insert(strings.end(), Arguments.begin(), Arguments.end());
	auto argv{pointersTo(strings)};
	auto variables{environmentOf(Environment)};
	auto envp{pointersTo(variables)};
	pid_t child{0};
	if (spawned == 0)
		spawned = posix_spawnp(&child, strings.front().c_str(), &actions, nullptr, argv.data(), envp.data());
	posix_spawn_file_actions_destroy(&actions);
	close(output[1]);
	close(errors[1]);
	if (spawned != 0)
	{
		close(output[0]);
		close(errors[0]);
		result.failure = std::format("{} couldn't be started: {}", Program, std::strerror(spawned));
		return result;
	}
	result.started = true;
	readBoth(output[0], errors[0], result);
	close(output[0]);
	close(errors[0]);
	int status{0};
	auto ended{waitpid(child, &status, 0)};
	while (ended == -1 && errno == EINTR)
		ended = waitpid(child, &status, 0);
	if (ended == child && WIFEXITED(status))
		result.exitCode = WEXITSTATUS(status);
	return result;
}
#endif
