/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <format>
#include <string>
#include <string_view>

#include "world/worldsourcerecord.h"

// the texts eu07-package shows, in English in the code and in Polish by the entries of lang/editor_pl.po with the context
// "eu07-package", which are built into the program (it runs without a game folder too). the command line stays in English, as it is
// read by other programs: only the window chooses a language
namespace package_tool {

// Polish from now on, or English
void ShowPolish(bool polish);
bool PolishShown();

// the text in the language shown; the text itself where it has no translation
char const *Text(char const *english);
std::string Text(std::string const &english);
// whether the text has a translation, whatever the language shown (for the tests)
bool HasTranslation(std::string const &english);
// all the translations, for the glyphs of the fonts
std::string TranslatedTexts();

// a text with values in place of its {}
template <typename... Values_> std::string Format(char const *english, Values_ const &...values) {
	return std::vformat(Text(english), std::make_format_args(values...));
}

// a message of the layers under the window (the document, the check of a record), which come in English with their values in them, in
// the language shown: by the entry of the text itself, or by the one with {} it was made of, its values looked up in turn
std::string Message(std::string const &message);

// the names of the types, the forms and the fields of the records: what they are called, with the keyword of the scenery kept beside it
// or in a tooltip, as the authors know it from the .scn files
// the form of the type ("multiple" of an event) by what it does, for a place where the type is known
std::string FormText(std::string_view type, std::string_view form);
// the type, with the form where it has several: "event: wielokrotny"
std::string KindText(world_source_record::Record const &record);
// the keyword of the form, or of the type where it has one form alone
std::string KeywordOf(world_source_record::Record const &record);
std::string FieldText(world_source_record::Field const &field);
// the heading of the part of a form a group of it has: its name, with a capital
std::string SectionText(world_source_record::Field const &field);
// the help of a field: what it is, its keyword, its range
std::string FieldHelp(world_source_record::Field const &field);

} // namespace package_tool
