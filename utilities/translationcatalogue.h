/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "utilities/stringhash.h"
#include <cstddef>
#include <iosfwd>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

// the texts of the .po files and their translations, without the settings and the rest of the game: read entry by entry and looked up
// by the text in English. the game's own (locale, utilities/translation.h) and those of eu07-package (tools/package/packagetexts.h)
// are kept in it. an entry with a context (msgctxt) is looked up as the context, "\x1d" and the text
class translation_catalogue {
public:
	const char* lookup_c(const char *msg, bool constant = false);
	const std::string& lookup_s(const std::string &msg, bool constant = false);
	// the form of the text for the number, by the rule of the language ("pl", any other as english)
	const char* lookup_plural(const char *singular, const char *plural, long long n, std::string_view language);

	// all the translated texts in one, e.g. for the glyphs a font has to have
	std::string translated_texts() const;
	// how many there are
	std::size_t strings() const;
	std::size_t plural_strings() const;

	// reads the next entry of the stream; false at its end
	bool parse_translation(std::istream &stream);
	std::string parse_c_literal(const std::string &str) const;
	std::size_t plural_form(long long n, std::string_view language) const;

private:
	std::unordered_map<std::string, std::string, string_hash, std::equal_to<>> lang_mapping;
	std::unordered_map<const void*, const void*> pointer_cache;
	std::unordered_map<std::string, std::vector<std::string>, string_hash, std::equal_to<>> plural_mapping;
	std::unordered_map<const void*, const std::vector<std::string>*> plural_cache;
};
