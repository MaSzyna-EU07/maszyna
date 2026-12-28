/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <filesystem>
#include <string>
#include <vector>

// the association of extensions of files with a program, for the user who runs it: under HKEY_CURRENT_USER, which needs no
// administrator. Classes is the key of the classes there (Software\Classes), another one for a test. on Windows only: elsewhere
// each gives the reason it isn't made
namespace file_association
{

// the values of an association of extensions with a program: what a double click on such a file runs
struct association
{
	std::wstring type; // the name of the type of the files (MaSzyna.Package)
	std::wstring description; // shown by Explorer
	std::vector<std::wstring> extensions; // with their dots
	std::wstring command; // the command of the program for a file, with "%1" for it
	std::wstring icon; // the file of the icon, with its index (program,0)
};

// the extensions given to the type. the type each had before stays among the programs it opens with and is put back by
// Unregister(); its command of opening is kept as the verb "edit" of the type, with the name Edit. an error, empty when done
std::string Register(std::wstring const &Classes, association const &Association, std::wstring const &Edit = {});
// the type taken out, and the extensions which still have it given back the type they had before, or none. an error, empty when
// done
std::string Unregister(std::wstring const &Classes, association const &Association);
// the default value of the key of the classes, empty when there is none
std::wstring Default(std::wstring const &Classes, std::wstring const &Key);
// the command a double click on a file of the extension runs, as Explorer finds it (HKEY_CLASSES_ROOT); empty when none
std::wstring OpenCommand(std::wstring const &Extension);

} // namespace file_association
