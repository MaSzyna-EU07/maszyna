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

#include "utilities/fileassociation.h"

#include <format>

// the association of the extension .eu07 with eu07-package, for the user who runs it: HKCU\Software\Classes needs no administrator
namespace package_tool {

namespace {

file_association::association packageAssociation(std::filesystem::path const &program) {
	auto const quoted{std::format(L"\"{}\"", program.wstring())};
	return {L"MaSzyna.Package", L"MaSzyna package", {L".eu07"}, std::format(L"{} \"%1\"", quoted), std::format(L"{},0", quoted)};
}

} // namespace

std::string RegisterAssociation(std::filesystem::path const &program) {
	return file_association::Register(L"Software\\Classes", packageAssociation(program));
}

std::string UnregisterAssociation() {
	return file_association::Unregister(L"Software\\Classes", packageAssociation({}));
}

} // namespace package_tool
