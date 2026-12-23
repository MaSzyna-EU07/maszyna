/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "utilities/fileassociation.h"

#include <array>
#include <format>
#include <optional>
#include <system_error>
#include <utility>

#ifdef _WIN32
#include <windows.h>
#include <shlobj.h>
#endif

namespace file_association
{

#ifdef _WIN32

namespace
{

// the value under the key of an extension which keeps the type it had before (an empty one: it had none)
constexpr wchar_t const *previousValue{L"MaSzyna.Previous"};
// the verb of the extension which opens it with the program it had before
constexpr wchar_t const *editVerb{L"MaSzyna.Edit"};

std::string narrow(std::wstring const &Text)
{
	auto const text{std::filesystem::path{Text}.u8string()};
	return std::string{text.begin(), text.end()};
}

std::string failure(std::wstring const &Key, LSTATUS const Status)
{
	return std::format("the key HKCU\\{} can't be written: {}", narrow(Key), std::system_category().message(static_cast<int>(Status)));
}

// a value of the key under HKCU, made with the key if it isn't there; Name empty: its default value
LSTATUS setValue(std::wstring const &Key, std::wstring const &Name, std::wstring const &Value)
{
	HKEY handle{nullptr};
	auto status{RegCreateKeyExW(HKEY_CURRENT_USER, Key.c_str(), 0, nullptr, 0, KEY_SET_VALUE, nullptr, &handle, nullptr)};
	if (status != ERROR_SUCCESS)
		return status;
	status = RegSetValueExW(handle, Name.empty() ? nullptr : Name.c_str(), 0, REG_SZ, reinterpret_cast<BYTE const *>(Value.c_str()), static_cast<DWORD>((Value.size() + 1) * sizeof(wchar_t)));
	RegCloseKey(handle);
	return status;
}

// a value of the key, none when the key or the value isn't there
std::optional<std::wstring> value(HKEY const Root, std::wstring const &Key, std::wstring const &Name)
{
	DWORD size{0};
	if (RegGetValueW(Root, Key.c_str(), Name.empty() ? nullptr : Name.c_str(), RRF_RT_REG_SZ | RRF_RT_REG_EXPAND_SZ | RRF_NOEXPAND, nullptr, nullptr, &size) != ERROR_SUCCESS)
		return std::nullopt;
	std::wstring text(size / sizeof(wchar_t) + 1, L'\0');
	size = static_cast<DWORD>(text.size() * sizeof(wchar_t));
	if (RegGetValueW(Root, Key.c_str(), Name.empty() ? nullptr : Name.c_str(), RRF_RT_REG_SZ | RRF_RT_REG_EXPAND_SZ | RRF_NOEXPAND, nullptr, text.data(), &size) != ERROR_SUCCESS)
		return std::nullopt;
	text.resize(size / sizeof(wchar_t) > 0 ? size / sizeof(wchar_t) - 1 : 0);
	return text;
}

void deleteValue(std::wstring const &Key, std::wstring const &Name)
{
	RegDeleteKeyValueW(HKEY_CURRENT_USER, Key.c_str(), Name.empty() ? nullptr : Name.c_str());
}

// what the extension is given: the type, the type it had before kept, its verb of opening with the program it had before
std::string registerExtension(std::wstring const &Classes, association const &Association, std::wstring const &Extension, std::wstring const &Edit)
{
	auto const key{std::format(L"{}\\{}", Classes, Extension)};
	auto const before{value(HKEY_CURRENT_USER, key, {}).value_or(std::wstring{})};
	// registered again: what it had before is kept from the first time
	if (before != Association.type)
	{
		if (auto const status{setValue(key, previousValue, before)}; status != ERROR_SUCCESS)
			return failure(key, status);
		// the program it had before stays among those it opens with
		if (false == before.empty())
			setValue(key + L"\\OpenWithProgids", before, {});
	}
	// the type a program installed for all the users gave it: it shows again by itself once ours is taken out, so it isn't kept
	auto const machine{value(HKEY_LOCAL_MACHINE, L"Software\\Classes\\" + Extension, {}).value_or(std::wstring{})};
	if (false == machine.empty())
		setValue(key + L"\\OpenWithProgids", machine, {});
	setValue(key + L"\\OpenWithProgids", Association.type, {});
	if (auto const status{setValue(key, {}, Association.type)}; status != ERROR_SUCCESS)
		return failure(key, status);
	// the program which opened it before, on the menu of the file
	auto const own{value(HKEY_CURRENT_USER, key, previousValue).value_or(std::wstring{})};
	auto const &previous{own.empty() ? machine : own};
	auto const command{previous.empty() ? std::wstring{} : value(HKEY_CLASSES_ROOT, previous + L"\\shell\\open\\command", {}).value_or(std::wstring{})};
	if (false == command.empty() && false == Edit.empty())
	{
		auto const verb{std::format(L"{}\\SystemFileAssociations\\{}\\shell\\{}", Classes, Extension, editVerb)};
		setValue(verb, {}, Edit);
		setValue(verb + L"\\command", {}, command);
	}
	return {};
}

} // namespace

std::string Register(std::wstring const &Classes, association const &Association, std::wstring const &Edit)
{
	auto const typeKey{std::format(L"{}\\{}", Classes, Association.type)};
	std::array<std::pair<std::wstring, std::wstring>, 3> const values{{
	    {typeKey, Association.description},
	    {typeKey + L"\\DefaultIcon", Association.icon},
	    {typeKey + L"\\shell\\open\\command", Association.command},
	}};
	for (auto const &[key, text] : values)
	{
		if (auto const status{setValue(key, {}, text)}; status != ERROR_SUCCESS)
			return failure(key, status);
	}
	for (auto const &extension : Association.extensions)
	{
		if (auto const error{registerExtension(Classes, Association, extension, Edit)}; false == error.empty())
			return error;
	}
	SHChangeNotify(SHCNE_ASSOCCHANGED, SHCNF_IDLIST, nullptr, nullptr);
	return {};
}

std::string Unregister(std::wstring const &Classes, association const &Association)
{
	auto const typeKey{std::format(L"{}\\{}", Classes, Association.type)};
	if (auto const status{RegDeleteTreeW(HKEY_CURRENT_USER, typeKey.c_str())}; status != ERROR_SUCCESS && status != ERROR_FILE_NOT_FOUND)
		return failure(typeKey, status);
	for (auto const &extension : Association.extensions)
	{
		auto const key{std::format(L"{}\\{}", Classes, extension)};
		RegDeleteTreeW(HKEY_CURRENT_USER, std::format(L"{}\\SystemFileAssociations\\{}\\shell\\{}", Classes, extension, editVerb).c_str());
		deleteValue(key + L"\\OpenWithProgids", Association.type);
		// the type it had before given back only where it still has ours: another program may have taken it since
		auto const previous{value(HKEY_CURRENT_USER, key, previousValue)};
		if (value(HKEY_CURRENT_USER, key, {}).value_or(std::wstring{}) == Association.type)
		{
			if (previous.has_value() && false == previous->empty())
				setValue(key, {}, *previous);
			else
				deleteValue(key, {});
		}
		deleteValue(key, previousValue);
	}
	SHChangeNotify(SHCNE_ASSOCCHANGED, SHCNF_IDLIST, nullptr, nullptr);
	return {};
}

std::wstring Default(std::wstring const &Classes, std::wstring const &Key)
{
	return value(HKEY_CURRENT_USER, std::format(L"{}\\{}", Classes, Key), {}).value_or(std::wstring{});
}

std::wstring OpenCommand(std::wstring const &Extension)
{
	auto const type{value(HKEY_CLASSES_ROOT, Extension, {})};
	return type.has_value() ? value(HKEY_CLASSES_ROOT, *type + L"\\shell\\open\\command", {}).value_or(std::wstring{}) : std::wstring{};
}

#else

std::string Register(std::wstring const &, association const &, std::wstring const &)
{
	return "the association of the extensions is made on Windows only";
}

std::string Unregister(std::wstring const &, association const &)
{
	return "the association of the extensions is made on Windows only";
}

std::wstring Default(std::wstring const &, std::wstring const &)
{
	return {};
}

std::wstring OpenCommand(std::wstring const &)
{
	return {};
}

#endif

} // namespace file_association
