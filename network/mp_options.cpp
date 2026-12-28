/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "network/mp_options.h"

#include <algorithm>
#include <array>
#include <charconv>
#include <cstdlib>
#include <cstring>
#include <format>
#include <system_error>
#include <utility>

#ifdef _WIN32
#include <windows.h>
#endif

namespace network
{

namespace
{

template <typename Options> struct Option
{
	std::string_view name;
	bool hasValue{false};
	// false for a value which can't be it
	bool (*set)(Options &options, std::string const &value){nullptr};
};

bool readPort(std::string_view const text, std::uint16_t &port)
{
	std::uint16_t value{0};
	auto const [end, error]{std::from_chars(text.data(), text.data() + text.size(), value)};
	if (error != std::errc{} || end != text.data() + text.size() || value == 0)
	{
		return false;
	}
	port = value;
	return true;
}

bool setText(std::string &into, std::string const &value)
{
	into = value;
	return false == value.empty();
}

constexpr std::array<Option<ServerOptions>, 5> serverOptions{{
    {"--host", true, [](ServerOptions &options, std::string const &value) { return setText(options.interfaceAddress, value); }},
    {"--port", true, [](ServerOptions &options, std::string const &value) { return readPort(value, options.port); }},
    {"--data", true,
     [](ServerOptions &options, std::string const &value) {
	     options.data = value;
	     return false == value.empty();
     }},
    {"--player-collisions", false,
     [](ServerOptions &options, std::string const &) {
	     options.playerCollisions = true;
	     return true;
     }},
    {"--behind-proxy", false,
     [](ServerOptions &options, std::string const &) {
	     options.behindProxy = true;
	     return true;
     }},
}};

struct ClientReading
{
	ClientOptions options;
	std::optional<std::uint16_t> port;
	bool hasServer{false};
};

constexpr std::array<Option<ClientReading>, 6> clientOptions{{
    {"--ip", true,
     [](ClientReading &reading, std::string const &value) {
	     auto address{parse_server_address(value)};
	     reading.hasServer = address.has_value();
	     reading.options.server = std::move(address).value_or(ServerAddress{});
	     return reading.hasServer;
     }},
    {"--port", true, [](ClientReading &reading, std::string const &value) { return readPort(value, reading.port.emplace()); }},
    {"--login", true, [](ClientReading &reading, std::string const &value) { return setText(reading.options.login, value); }},
    {"--pass-file", true, [](ClientReading &reading, std::string const &value) { return setText(reading.options.passFile, value); }},
    {"--insecure-ws", false,
     [](ClientReading &reading, std::string const &) {
	     reading.options.insecure = true;
	     return true;
     }},
    {"--admin", false,
     [](ClientReading &reading, std::string const &) {
	     reading.options.admin = true;
	     return true;
     }},
}};

template <typename Options, std::size_t Count> Option<Options> const *find(std::array<Option<Options>, Count> const &options, std::string_view const name)
{
	auto const found{std::ranges::find(options, name, &Option<Options>::name)};
	return found != options.end() ? &*found : nullptr;
}

// reads the option at the index and moves the index to the last argument it took; what is wrong with it, empty when nothing is
template <typename Options>
std::string readOption(Option<Options> const &option, std::span<std::string const> const arguments, std::size_t &index, Options &into)
{
	std::string value;
	if (option.hasValue)
	{
		// a missing value isn't taken from the next option
		if (index + 1 >= arguments.size() || arguments[index + 1].starts_with("--"))
		{
			return std::format("{} needs a value", option.name);
		}
		++index;
		value = arguments[index];
	}
	return option.set(into, value) ? std::string{} : std::format("{}: \"{}\" can't be used", option.name, clean_text(value, 128));
}

} // namespace

bool WantsServer(std::span<std::string const> const arguments)
{
	return std::ranges::find(arguments, "--host") != arguments.end();
}

ParsedOptions<ServerOptions> ParseServerOptions(std::span<std::string const> const arguments)
{
	ServerOptions options;
	std::size_t index{0};
	while (index < arguments.size())
	{
		auto const *const option{find(serverOptions, arguments[index])};
		if (option == nullptr)
		{
			return {std::nullopt, std::format("\"{}\" isn't an option of the server; to connect to one, use --ip instead of --host", clean_text(arguments[index], 128))};
		}
		if (auto error{readOption(*option, arguments, index, options)}; false == error.empty())
		{
			return {std::nullopt, std::move(error)};
		}
		++index;
	}
	return {std::move(options), {}};
}

ParsedOptions<ClientOptions> ParseClientOptions(std::span<std::string const> const arguments)
{
	ClientReading reading;
	std::string_view first; // of the options found
	std::size_t index{0};
	while (index < arguments.size())
	{
		auto const *const option{find(clientOptions, arguments[index])};
		if (option != nullptr)
		{
			first = first.empty() ? option->name : first;
			if (auto error{readOption(*option, arguments, index, reading)}; false == error.empty())
			{
				return {std::nullopt, std::move(error)};
			}
		}
		++index;
	}
	if (false == reading.hasServer)
	{
		return {std::nullopt, first.empty() ? std::string{} : std::format("{} needs the server, given with --ip", first)};
	}
	auto const &inAddress{reading.options.server.port};
	if (inAddress.has_value() && reading.port.has_value() && *inAddress != *reading.port)
	{
		return {std::nullopt, "--port isn't the port given with --ip"};
	}
	if (auto &scheme{reading.options.server.scheme}; reading.options.insecure && scheme == ServerScheme::none)
	{
		scheme = ServerScheme::ws;
	}
	reading.options.port = reading.port.value_or(inAddress.value_or(defaultPort));
	return {std::move(reading.options), {}};
}

std::string TakeEnvironment(char const *const name)
{
#ifdef _WIN32
	// getenv() has the letters of the code page of the system, everything else here is UTF-8
	std::wstring const wideName{name, name + std::strlen(name)};
	wchar_t const *const found{_wgetenv(wideName.c_str())};
	std::wstring const wide{found != nullptr ? found : L""};
	_wputenv_s(wideName.c_str(), L"");
	int const size{WideCharToMultiByte(CP_UTF8, 0, wide.data(), static_cast<int>(wide.size()), nullptr, 0, nullptr, nullptr)};
	std::string value(static_cast<std::size_t>(size), '\0');
	WideCharToMultiByte(CP_UTF8, 0, wide.data(), static_cast<int>(wide.size()), value.data(), size, nullptr, nullptr);
#else
	char const *const found{std::getenv(name)};
	std::string value{found != nullptr ? found : ""};
	unsetenv(name);
#endif
	return value;
}

std::optional<int> ClientOptionValues(std::string_view const option)
{
	auto const *const found{find(clientOptions, option)};
	if (found == nullptr)
	{
		return std::nullopt;
	}
	return found->hasValue ? 1 : 0;
}

} // namespace network
