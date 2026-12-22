/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "tools/package/packagecommands.h"

#include <array>
#include <format>
#include <system_error>
#include <utility>

#ifdef _WIN32
#include <windows.h>
#include <shlobj.h>
#endif

// the association of the extension .eu07 with eu07-package, for the user who runs it: HKCU\Software\Classes needs no administrator
namespace package_tool {

#ifdef _WIN32

namespace {

constexpr wchar_t const *classes{L"Software\\Classes"};
constexpr wchar_t const *extension{L"Software\\Classes\\.eu07"};
constexpr wchar_t const *type{L"MaSzyna.Package"};
constexpr wchar_t const *typeKey{L"Software\\Classes\\MaSzyna.Package"};

std::string message(LSTATUS const status) {
	return std::system_category().message(static_cast<int>(status));
}

// the default value of the key, made if it isn't there
LSTATUS setDefault(std::wstring const &key, std::wstring const &value) {
	HKEY handle{nullptr};
	auto status{RegCreateKeyExW(HKEY_CURRENT_USER, key.c_str(), 0, nullptr, 0, KEY_SET_VALUE, nullptr, &handle, nullptr)};
	if (status != ERROR_SUCCESS)
		return status;
	status = RegSetValueExW(handle, nullptr, 0, REG_SZ, reinterpret_cast<BYTE const *>(value.c_str()), static_cast<DWORD>((value.size() + 1) * sizeof(wchar_t)));
	RegCloseKey(handle);
	return status;
}

std::wstring defaultValue(std::wstring const &key) {
	std::wstring value(512, L'\0');
	auto size{static_cast<DWORD>(value.size() * sizeof(wchar_t))};
	if (RegGetValueW(HKEY_CURRENT_USER, key.c_str(), nullptr, RRF_RT_REG_SZ, nullptr, value.data(), &size) != ERROR_SUCCESS)
		return {};
	value.resize(size / sizeof(wchar_t) > 0 ? size / sizeof(wchar_t) - 1 : 0);
	return value;
}

} // namespace

std::string RegisterAssociation(std::filesystem::path const &program) {
	auto const quoted{std::format(L"\"{}\"", program.wstring())};
	std::array<std::pair<std::wstring, std::wstring>, 4> const values{{
		{extension, type},
		{typeKey, L"MaSzyna package"},
		{std::format(L"{}\\DefaultIcon", typeKey), std::format(L"{},0", quoted)},
		{std::format(L"{}\\shell\\open\\command", typeKey), std::format(L"{} \"%1\"", quoted)},
	}};
	for (auto const &[key, value] : values) {
		if (auto const status{setDefault(key, value)}; status != ERROR_SUCCESS) {
			auto const name{std::filesystem::path{key}.u8string()};
			return std::format("the key HKCU\\{} can't be written: {}", std::string{name.begin(), name.end()}, message(status));
		}
	}
	SHChangeNotify(SHCNE_ASSOCCHANGED, SHCNF_IDLIST, nullptr, nullptr);
	return {};
}

std::string UnregisterAssociation() {
	if (auto const status{RegDeleteTreeW(HKEY_CURRENT_USER, typeKey)}; status != ERROR_SUCCESS && status != ERROR_FILE_NOT_FOUND)
		return std::format("the key HKCU\\Software\\Classes\\MaSzyna.Package can't be removed: {}", message(status));
	// the extension only where it is still ours: another program may have taken it since
	if (defaultValue(extension) == type) {
		HKEY handle{nullptr};
		if (RegOpenKeyExW(HKEY_CURRENT_USER, classes, 0, KEY_ALL_ACCESS, &handle) == ERROR_SUCCESS) {
			RegDeleteTreeW(handle, L".eu07");
			RegCloseKey(handle);
		}
	}
	SHChangeNotify(SHCNE_ASSOCCHANGED, SHCNF_IDLIST, nullptr, nullptr);
	return {};
}

#else

std::string RegisterAssociation(std::filesystem::path const &) {
	return "the association of the extension is made on Windows only";
}

std::string UnregisterAssociation() {
	return "the association of the extension is made on Windows only";
}

#endif

} // namespace package_tool
