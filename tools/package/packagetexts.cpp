/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "tools/package/packagetexts.h"

#include <algorithm>
#include <cmath>
#include <optional>
#include <sstream>
#include <utility>
#include <vector>

#include "utilities/translationcatalogue.h"

namespace package_tool {

namespace {

constexpr unsigned char polishTexts[]{ // NOSONAR: the bytes of the entries, written out by CMake (CMakeLists.txt)
#include "package_texts_pl.inc"
};
constexpr std::string_view context{"eu07-package\x1d"};
// a message within a message within a message is as deep as they go
constexpr int deepest{4};

// a text with {} in it: the parts between them
struct Pattern {
	std::string english;
	std::vector<std::string> parts;
	std::size_t letters{0};
};

std::vector<std::string> partsOf(std::string_view text) {
	std::vector<std::string> parts(1);
	while (false == text.empty()) {
		auto const open{std::min(text.find('{'), text.size())};
		parts.back() += text.substr(0, open);
		auto const close{text.find('}', open)};
		if (close == std::string_view::npos)
			break;
		parts.emplace_back();
		text.remove_prefix(close + 1);
	}
	return parts;
}

struct Texts {
	translation_catalogue catalogue;
	std::vector<Pattern> patterns;
	bool polish{false};

	Texts() {
		std::string const text{std::begin(polishTexts), std::end(polishTexts)};
		std::istringstream stream{text};
		while (catalogue.parse_translation(stream)) {
			// each entry is kept as it is read
		}
		readPatterns(text);
	}
	// the entries with {}, the ones with the most text of their own first: they say the most of a message
	void readPatterns(std::string const &text) {
		std::istringstream stream{text};
		std::string line;
		while (std::getline(stream, line)) {
			if (false == line.starts_with("msgid ") || line.find('{') == std::string::npos)
				continue;
			Pattern pattern{catalogue.parse_c_literal(line), {}, 0};
			pattern.parts = partsOf(pattern.english);
			for (auto const &part : pattern.parts)
				pattern.letters += part.size();
			// "{} of {}" says too little: many messages would seem to be made of it
			auto const said{std::ranges::count_if(pattern.english, [](char const letter) { return letter >= 'a' && letter <= 'z'; })};
			if (said >= (pattern.parts.front().empty() ? 4 : 3))
				patterns.push_back(std::move(pattern));
		}
		std::ranges::stable_sort(patterns, std::ranges::greater{}, &Pattern::letters);
	}
	std::string const &Lookup(std::string const &english) {
		auto const key{std::string{context} + english};
		thread_local std::string kept;
		if (auto const &found{catalogue.lookup_s(key)}; &found != &key)
			return found;
		kept = english;
		return kept;
	}
	bool Has(std::string const &english) {
		auto const key{std::string{context} + english};
		return &catalogue.lookup_s(key) != &key;
	}
};

Texts &texts() {
	static Texts kept;
	return kept;
}

// the values the message has in place of the {} of the pattern, none if it isn't made of it
std::optional<std::vector<std::string>> valuesIn(std::string_view const message, std::vector<std::string> const &parts) {
	if (false == message.starts_with(parts.front()) || false == message.ends_with(parts.back()) || message.size() < parts.front().size() + parts.back().size())
		return std::nullopt;
	auto const end{message.size() - parts.back().size()};
	auto from{parts.front().size()};
	std::vector<std::string> values;
	for (std::size_t part = 1; part + 1 < parts.size(); ++part) {
		auto const at{message.find(parts[part], from)};
		if (at == std::string_view::npos || at + parts[part].size() > end)
			return std::nullopt;
		values.emplace_back(message.substr(from, at - from));
		from = at + parts[part].size();
	}
	values.emplace_back(message.substr(from, end - from));
	return values;
}

std::string messageAt(std::string const &message, int const depth) {
	auto &all{texts()};
	if (false == all.polish || message.empty() || depth > deepest)
		return message;
	if (all.Has(message))
		return all.Lookup(message);
	for (auto const &pattern : all.patterns) {
		auto const values{valuesIn(message, pattern.parts)};
		if (false == values.has_value())
			continue;
		auto const parts{partsOf(all.Lookup(pattern.english))};
		auto result{parts.front()};
		for (std::size_t value = 0; value < values->size() && value + 1 < parts.size(); ++value)
			result += messageAt((*values)[value], depth + 1) + parts[value + 1];
		return result;
	}
	return message;
}

} // namespace

void ShowPolish(bool const polish) {
	texts().polish = polish;
}

bool PolishShown() {
	return texts().polish;
}

char const *Text(char const *english) {
	auto &all{texts()};
	if (false == all.polish)
		return english;
	// the text of the entry lives as long as the program; without an entry the text handed in is given back
	std::string const text{english};
	return all.Has(text) ? all.Lookup(text).c_str() : english;
}

std::string Text(std::string const &english) {
	auto &all{texts()};
	return all.polish ? all.Lookup(english) : english;
}

bool HasTranslation(std::string const &english) {
	return texts().Has(english);
}

std::string TranslatedTexts() {
	return texts().catalogue.translated_texts();
}

std::string Message(std::string const &message) {
	return messageAt(message, 0);
}

std::string FormText(std::string_view const type, std::string_view const form) {
	auto const english{std::format("{} {}", type, form)};
	return PolishShown() && HasTranslation(english) ? Text(english) : std::string{form};
}

std::string KindText(world_source_record::Record const &record) {
	auto const *type{world_source_record::FindType(record.type)};
	auto const *form{world_source_record::FormOf(record)};
	if (type == nullptr || form == nullptr)
		return "?";
	auto const name{Text(std::string{type->name})};
	return type->forms.size() < 2 ? name : std::format("{}: {}", name, FormText(type->name, form->name));
}

std::string KeywordOf(world_source_record::Record const &record) {
	auto const *form{world_source_record::FormOf(record)};
	return form == nullptr ? std::string{} : std::string{form->name};
}

std::string FieldText(world_source_record::Field const &field) {
	return Text(std::string{field.name});
}

std::string SectionText(world_source_record::Field const &field) {
	std::string title{field.name};
	if (false == title.empty() && title.front() >= 'a' && title.front() <= 'z')
		title.front() = static_cast<char>(title.front() - 'a' + 'A');
	return Text(title);
}

std::string FieldHelp(world_source_record::Field const &field) {
	auto help{Text(std::string{field.help})};
	if (std::isfinite(field.least) || std::isfinite(field.most))
		help += "\n" + Format("from {} to {}", world_source_record::Word(field.least), world_source_record::Word(field.most));
	if (false == field.refers.empty())
		help += "\n" + Format("the name of: {}", Text(std::string{field.refers}));
	return help;
}

} // namespace package_tool
