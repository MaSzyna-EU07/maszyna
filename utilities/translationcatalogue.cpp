/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "utilities/translationcatalogue.h"

#include <algorithm>
#include <cstddef>
#include <cstdlib>
#include <istream>
#include <sstream>
#include <utility>

const std::string& translation_catalogue::lookup_s(const std::string &msg, bool constant)
{
	if (constant) {
		auto it = pointer_cache.find(&msg);
		if (it != pointer_cache.end())
			return *(const std::string *)it->second;
	}

	if (auto it = lang_mapping.find(msg); it != lang_mapping.end()) {
		if (constant)
			pointer_cache.emplace(&msg, &it->second);
		return it->second;
	}

	if (constant)
		pointer_cache.emplace(&msg, &msg);
	return msg;
}

const char* translation_catalogue::lookup_c(const char *msg, bool constant)
{
	if (constant) {
		auto it = pointer_cache.find(msg);
		if (it != pointer_cache.end())
			return (const char*)it->second;
	}

	if (auto it = lang_mapping.find(std::string(msg)); it != lang_mapping.end()) {
		if (constant)
			pointer_cache.emplace(msg, it->second.c_str());
		return it->second.c_str();
	}

	if (constant)
		pointer_cache.emplace(msg, msg);
	return msg;
}

const char* translation_catalogue::lookup_plural(const char *singular, const char *plural, long long n, std::string_view language)
{
	auto cached = plural_cache.find(singular);
	if (cached == plural_cache.end()) {
		auto it = plural_mapping.find(std::string(singular));
		cached = plural_cache.emplace(singular, it != plural_mapping.end() ? &it->second : nullptr).first;
	}

	// a translation without the plural forms may still have either text as an entry of its own
	if (cached->second == nullptr)
		return lookup_c(n == 1 ? singular : plural);

	auto const &forms = *cached->second;
	auto const form = std::min(plural_form(n, language), forms.size() - 1);
	if (forms[form].empty())
		return n == 1 ? singular : plural;
	return forms[form].c_str();
}

std::size_t translation_catalogue::strings() const
{
	return lang_mapping.size();
}

std::size_t translation_catalogue::plural_strings() const
{
	return plural_mapping.size();
}

std::string translation_catalogue::translated_texts() const
{
	std::string texts;
	for (auto const &[msgid, msgstr] : lang_mapping)
		texts += msgstr;
	for (auto const &[msgid, forms] : plural_mapping)
		for (auto const &form : forms)
			texts += form;
	return texts;
}

std::size_t translation_catalogue::plural_form(long long n, std::string_view language) const
{
	n = std::llabs(n);
	if (language.starts_with("pl")) {
		if (n == 1)
			return 0;
		auto const units = n % 10;
		auto const tens = n % 100;
		return units >= 2 && units <= 4 && (tens < 10 || tens >= 20) ? 1 : 2;
	}
	return n == 1 ? 0 : 1;
}

namespace {

// the fields of the .po entry being read
struct PoEntry {
	std::string msgid;
	std::string msgstr;
	std::string msgctxt;
	std::vector<std::string> forms;
	char last = 'x';

	// the keyword the line starts with decides which field the following lines belong to
	void startField(std::string const &line)
	{
		if (line.starts_with("msgid_plural"))
			last = 'p';
		else if (line.starts_with("msgid"))
			last = 'i';
		else if (line.starts_with("msgstr[")) {
			last = 'n';
			forms.resize(std::max<std::size_t>(forms.size(), std::atoi(line.c_str() + 7) + 1));
		}
		else if (line.starts_with("msgstr"))
			last = 's';
		else if (line.starts_with("msgctxt"))
			last = 'c';
	}

	void appendLiteral(std::string_view const text)
	{
		if (last == 'i')
			msgid += text;
		else if (last == 's')
			msgstr += text;
		else if (last == 'n')
			forms.back() += text;
		else if (last == 'c')
			msgctxt += text;
	}

	template <typename Lang, typename Plural>
	void commit(Lang &lang_mapping, Plural &plural_mapping)
	{
		if (!msgid.empty() && !forms.empty())
			plural_mapping.try_emplace(msgid, std::move(forms));
		else if (!msgid.empty() && !msgstr.empty()) {
			// TODO: context support is incomplete
			if (!msgctxt.empty())
				lang_mapping.try_emplace(msgctxt + "\x1d" + msgid, msgstr);
			else
				lang_mapping.try_emplace(msgid, msgstr);
		}
	}
};

} // namespace

bool translation_catalogue::parse_translation(std::istream &stream)
{
	std::string line;
	PoEntry entry;

	while (std::getline(stream, line)) {
		if (line.size() > 0 && line[0] == '#')
			continue;

		entry.startField(line);

		if (line.size() > 1 && entry.last != 'x') {
			// the literal is read only for the fields which keep it
			if (entry.last == 'i' || entry.last == 's' || entry.last == 'n' || entry.last == 'c')
				entry.appendLiteral(parse_c_literal(line));
		}
		else {
			entry.commit(lang_mapping, plural_mapping);
			return true;
		}
	}

	if (!entry.msgid.empty()) {
		entry.commit(lang_mapping, plural_mapping);
		return true;
	}
	return false;
}

namespace {

// the character a backslash escape stands for; the hexadecimal escape reads its two digits from the stream
void appendEscaped(char const c, std::istream &stream, std::string &out)
{
	if (c == 'r')
		out += '\r';
	else if (c == 'n')
		out += '\n';
	else if (c == 't')
		out += '\t';
	else if (c == '\\')
		out += '\\';
	else if (c == '?')
		out += '?';
	else if (c == '\'')
		out += '\'';
	else if (c == '"')
		out += '"';
	else if (c == 'x') {
		auto n1 = static_cast<char>(stream.get() - 48);
		auto n2 = static_cast<char>(stream.get() - 48);
		if (n1 > 9)
			n1 -= 7;
		if (n1 > 16)
			n1 -= 32;
		if (n2 > 9)
			n2 -= 7;
		if (n2 > 16)
			n2 -= 32;
		out += static_cast<char>(static_cast<std::byte>(n1) << 4 | static_cast<std::byte>(n2));
	}
}

} // namespace

std::string translation_catalogue::parse_c_literal(const std::string &str) const
{
	std::istringstream stream(str);
	std::string out;

	bool active = false;
	bool escape = false;

	char c;
	while ((c = static_cast<char>(stream.get())) != std::char_traits<char>::eof()) {
		if (!escape && c == '"')
			active = !active;
		else if (active && !escape && c == '\\')
			escape = true;
		else if (active && escape) {
			appendEscaped(c, stream, out);
			escape = false;
		}
		else if (active)
			out += c;
	}

	return out;
}
