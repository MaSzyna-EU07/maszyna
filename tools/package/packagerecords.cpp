/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "tools/package/packagerecords.h"
#include "tools/package/packageevents.h"

#include <algorithm>
#include <charconv>
#include <format>
#include <system_error>
#include <utility>
#include <variant>

#include "utilities/parser.h"

namespace package_tool {

namespace {

using world_source_record::Field;
using world_source_record::FieldKind;
using world_source_record::Record;
using world_source_record::Scalar;
using world_source_record::Value;

// whether the field holds one word of a text or a name
bool namesField(Field const &field) {
	return (field.kind == FieldKind::text || field.kind == FieldKind::name) && false == field.list;
}

std::string firstWord(Value const &value) {
	return value.present && false == value.items.empty() ? world_source_record::Word(value.items.front()) : std::string{};
}

// the same as a name, empty for none
std::string ownName(Value const &value) {
	auto word{firstWord(value)};
	return NamesNothing(word) ? std::string{} : word;
}

Scalar newScalar(Field const &field) {
	using enum FieldKind;
	switch (field.kind) {
	case text:
		return std::string{"new"};
	case name:
		return std::string{"none"};
	case real:
		return std::clamp(0.0, field.least, field.most);
	default:
		return field.kind == integer ? static_cast<std::int64_t>(std::clamp(0.0, field.least, field.most)) : std::int64_t{0};
	}
}

world_source_record::Group newGroup(Field const &field) {
	world_source_record::Group group;
	for (auto const &member : field.Group())
		group.push_back(member.optional ? world_source_record::AbsentValue() : NewValue(member));
	return group;
}

template <typename Convert> bool convertValue(Value &value, Convert const &convert);

template <typename Convert> bool convertScalar(Scalar &value, Convert const &convert) {
	if (auto *const text{std::get_if<std::string>(&value)}; text != nullptr)
		return convert(*text);
	if (auto *const parts{std::get_if<world_source_record::TextTemplate>(&value)}; parts != nullptr) {
		for (auto &part : parts->parts) {
			if (auto *const word{std::get_if<std::string>(&part)}; word != nullptr && false == convert(*word))
				return false;
		}
	}
	return true;
}

template <typename Convert> bool convertValue(Value &value, Convert const &convert) {
	for (auto &item : value.items) {
		if (false == convertScalar(item, convert))
			return false;
	}
	for (auto &group : value.groups) {
		for (auto &member : group) {
			if (false == convertValue(member, convert))
				return false;
		}
	}
	return true;
}

// the last word of the statement of the record as the parser reads it (lower case): the word which ends it
std::vector<std::string> wordsOf(Record const &record) {
	cParser parser{world_source_record::Statement(record)};
	parser.expandIncludes = false;
	std::vector<std::string> words;
	for (auto token{parser.getToken<std::string>(true)}; false == token.empty(); token = parser.getToken<std::string>(true))
		words.push_back(token);
	return words;
}

// the end of the statement of the record in the text from Begin on: past the first word which ends it, read as the parser reads it.
// a window of the text is read, larger until the word is in it, so that a long run isn't copied for each of its statements
std::optional<std::size_t> statementEnd(std::string_view const text, std::size_t const begin, Record const &record) {
	auto const words{wordsOf(record)};
	if (words.empty())
		return std::nullopt;
	// up to its end word, as the statement may hold words its record leaves out; one without an end word (rotate 0 0 0) by the count of
	// its words, any of which may be the same as the last
	auto const &last{words.back()};
	auto const counted{false == last.starts_with("end")};
	for (auto window{std::max<std::size_t>(4096, world_source_record::Statement(record).size() * 4)};; window *= 4) {
		auto const part{text.substr(begin, window)};
		cParser parser{std::string{part}};
		parser.expandIncludes = false;
		std::size_t count{0};
		for (auto token{parser.getToken<std::string>(true)}; false == token.empty(); token = parser.getToken<std::string>(true)) {
			++count;
			// a word cut by the end of the window is read again with a larger one
			if ((counted ? count == words.size() : token == last) && (part.size() == text.size() - begin || static_cast<std::size_t>(parser.TokenEnd()) < part.size()))
				return begin + WordEnd(part, static_cast<std::size_t>(parser.TokenBegin()), static_cast<std::size_t>(parser.TokenEnd()));
		}
		if (part.size() == text.size() - begin)
			return std::nullopt;
	}
}

// the records of the run with their places: false if a piece isn't where the text has it
bool placeRecords(std::size_t const source, std::string_view const text, std::vector<RecordEntry> &records) {
	std::size_t offset{0};
	for (auto &piece : world_source_record::RecordPieces(text)) {
		if (false == piece.record.has_value()) {
			if (text.substr(offset, piece.text.size()) != piece.text)
				return false;
			offset += piece.text.size();
			continue;
		}
		auto const end{statementEnd(text, offset, *piece.record)};
		if (false == end.has_value())
			return false;
		auto name{RecordName(*piece.record)};
		records.emplace_back(source, offset, *end, std::move(*piece.record), std::move(name));
		offset = *end;
	}
	return offset == text.size();
}

bool holds(std::string_view const text, std::string_view const lowerPart) {
	return world_source_record::Lowered(text).find(lowerPart) != std::string::npos;
}

} // namespace

std::string MendComments(std::string &comments) {
	std::size_t at{0};
	while (at < comments.size()) {
		auto const rest{std::string_view{comments}.substr(at)};
		if (rest.starts_with("//")) {
			auto const end{rest.find('\n')};
			if (end == std::string_view::npos) {
				comments += '\n';
				return {};
			}
			at += end + 1;
		}
		else if (rest.starts_with("/*")) {
			auto const end{rest.find("*/", 2)};
			if (end == std::string_view::npos)
				return "a comment isn't closed: /* needs its */";
			at += end + 2;
		}
		else if (std::string_view{" \t\r\n;"}.find(rest.front()) == std::string_view::npos)
			return "the comment has a text which is no comment: start each line with //";
		else
			++at;
	}
	return {};
}

bool NamesNothing(std::string_view const word) {
	return word.empty() || world_source_record::Lowered(word) == "none";
}

std::vector<std::pair<std::string_view, std::string>> NamesReferred(Record const &record) {
	auto names{world_source_record::References(record)};
	std::erase_if(names, [](auto const &reference) { return NamesNothing(reference.second); });
	return names;
}

std::string RecordName(Record const &record) {
	auto const *form{world_source_record::FormOf(record)};
	if (form == nullptr)
		return {};
	auto const &fields{form->fields};
	for (std::size_t index = 0; index < fields.size() && index < record.values.size(); ++index) {
		if (fields[index].name == "name" && namesField(fields[index]))
			return ownName(record.values[index]);
	}
	for (std::size_t index = 0; index < fields.size() && index < record.values.size(); ++index) {
		if (namesField(fields[index]))
			return ownName(record.values[index]);
	}
	return {};
}

std::string RecordKind(Record const &record) {
	auto const *type{world_source_record::FindType(record.type)};
	auto const *form{world_source_record::FormOf(record)};
	if (type == nullptr || form == nullptr)
		return "?";
	return type->forms.size() > 1 ? std::format("{} {}", type->name, form->name) : std::string{type->name};
}

Value NewValue(Field const &field) {
	Value value;
	if (field.list || field.kind == FieldKind::vertices)
		return value;
	if (field.kind == FieldKind::group)
		value.groups.push_back(newGroup(field));
	else
		value.items.push_back(newScalar(field));
	return value;
}

Record NewRecord(world_source_record::Type const &type, std::uint32_t const form) {
	Record record;
	record.type = type.tag;
	record.form = form;
	if (form < type.forms.size()) {
		for (auto const &field : type.forms[form].fields)
			record.values.push_back(field.optional ? world_source_record::AbsentValue() : NewValue(field));
	}
	return record;
}

Record WithForm(Record const &record, std::uint32_t const form) {
	auto const *type{world_source_record::FindType(record.type)};
	auto const *old{world_source_record::FormOf(record)};
	if (type == nullptr || old == nullptr || form >= type->forms.size())
		return record;
	auto made{NewRecord(*type, form)};
	made.lead = record.lead;
	auto const &fields{type->forms[form].fields};
	for (std::size_t index = 0; index < fields.size(); ++index) {
		auto const same{std::ranges::find_if(old->fields, [&fields, index](Field const &field) {
			return field.name == fields[index].name && field.kind == fields[index].kind && field.list == fields[index].list && field.optional == fields[index].optional;
		})};
		if (auto const place{static_cast<std::size_t>(same - old->fields.begin())}; same != old->fields.end() && place < record.values.size())
			made.values[index] = record.values[place];
	}
	return made;
}

bool ConvertWords(Record &record, std::function<bool(std::string &)> const &convert) {
	if (false == convert(record.lead))
		return false;
	return std::ranges::all_of(record.values, [&convert](Value &value) { return convertValue(value, convert); });
}

std::string SlotText(Scalar const &value) {
	return world_source_record::Word(value);
}

std::optional<Scalar> SlotOf(std::string_view const text) {
	world_source_record::TextTemplate made;
	std::size_t from{0};
	for (auto position{text.find("(p")}; position != std::string_view::npos; position = text.find("(p", position + 2)) {
		auto const digits{position + 2};
		std::uint32_t number{0};
		auto const [end, error]{std::from_chars(text.data() + digits, text.data() + text.size(), number)};
		auto const close{static_cast<std::size_t>(end - text.data())};
		if (error != std::errc{} || close >= text.size() || text[close] != ')')
			continue;
		if (position > from)
			made.parts.emplace_back(std::string{text.substr(from, position - from)});
		made.parts.emplace_back(world_source_record::Parameter{number});
		from = close + 1;
	}
	if (made.parts.empty())
		return std::nullopt;
	if (from < text.size())
		made.parts.emplace_back(std::string{text.substr(from)});
	if (made.parts.size() == 1)
		return Scalar{std::get<world_source_record::Parameter>(made.parts.front())};
	return Scalar{std::move(made)};
}

std::size_t TextSize(world_source_record::Piece const &piece) {
	return piece.record.has_value() || piece.instance.has_value() ? world_source_record::Text({piece}).size() : piece.text.size();
}

RecordIndex::RecordIndex(std::vector<EventSource> const &sources) {
	for (auto const &source : sources) {
		if (source.pieces != nullptr) {
			std::size_t offset{0};
			for (std::size_t piece = 0; piece < source.pieces->size(); ++piece) {
				auto const &each{(*source.pieces)[piece]};
				auto const end{offset + TextSize(each)};
				if (each.record.has_value())
					m_records.emplace_back(source.place, offset, end, *each.record, RecordName(*each.record), piece);
				offset = end;
			}
			continue;
		}
		auto const first{m_records.size()};
		if (false == placeRecords(source.place, source.text, m_records)) {
			m_records.resize(first);
			m_unplaced.push_back(source.place);
		}
	}
	for (std::size_t index = 0; index < m_records.size(); ++index) {
		if (false == m_records[index].name.empty())
			m_names.try_emplace(world_source_record::Lowered(m_records[index].name), index);
	}
}

std::vector<std::size_t> RecordIndex::Filter(std::uint32_t const type, std::string_view const text) const {
	auto const part{world_source_record::Lowered(text)};
	std::vector<std::size_t> shown;
	for (std::size_t index = 0; index < m_records.size(); ++index) {
		auto const &entry{m_records[index]};
		if (type != 0 && entry.record.type != type)
			continue;
		if (part.empty() || holds(entry.name, part) || holds(RecordKind(entry.record), part)
		    || std::ranges::any_of(NamesReferred(entry.record), [&part](auto const &reference) { return holds(reference.second, part); }))
			shown.push_back(index);
	}
	return shown;
}

std::vector<std::size_t> RecordIndex::Referrers(std::size_t const record) const {
	std::vector<std::size_t> result;
	auto const name{world_source_record::Lowered(m_records[record].name)};
	if (name.empty())
		return result;
	for (std::size_t index = 0; index < m_records.size(); ++index) {
		if (index == record)
			continue;
		auto const references{NamesReferred(m_records[index].record)};
		if (std::ranges::any_of(references, [&name](auto const &reference) { return world_source_record::Lowered(reference.second) == name; }))
			result.push_back(index);
	}
	return result;
}

bool RecordIndex::Knows(std::string_view const name) const {
	return Find(name).has_value();
}

std::optional<std::size_t> RecordIndex::Find(std::string_view const name) const {
	auto const found{m_names.find(world_source_record::Lowered(name))};
	return found == m_names.end() ? std::nullopt : std::optional{found->second};
}

} // namespace package_tool
