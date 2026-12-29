#include "stdafx.h"

#include "doctest.h"

#include <algorithm>
#include <array>
#include <cstdint>
#include <format>
#include <fstream>
#include <iterator>
#include <set>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "tools/package/packagetexts.h"
#include "world/worldsourceprefabrecords.h"
#include "world/worldsourcerecord.h"

// the texts of eu07-package (tools/package/packagetexts.h): each one its window shows has a Polish translation in lang/editor_pl.po,
// among the entries with the context "eu07-package". the texts are the literals of its sources, and the names, the helps, the units and
// the choices of the schemas of all the types of records: a new one without an entry fails here with its text

namespace {

using package_tool::HasTranslation;

// while it lives the window speaks Polish
struct InPolish {
	InPolish() { package_tool::ShowPolish(true); }
	~InPolish() { package_tool::ShowPolish(false); }
	InPolish(InPolish const &) = delete;
	InPolish &operator=(InPolish const &) = delete;
};

std::string sourceOf(std::string const &file) {
	std::ifstream stream{std::string{EU07_UNIT_TESTS_DATA "/../../../"} + file, std::ios::binary};
	std::string text{std::istreambuf_iterator<char>{stream}, std::istreambuf_iterator<char>{}};
	std::erase(text, '\r');
	return text;
}

// a literal of a source, those written one after another put together, and what is ahead of it
struct Literal {
	std::string before;
	std::string text;
};

// the end of the literal starting at the position, past its closing quote; its text
std::size_t readLiteral(std::string const &source, std::size_t at, std::string &text) {
	auto const quote{source[at++]};
	while (at < source.size() && source[at] != quote) {
		auto const each{source[at++]};
		if (each != '\\') {
			text += each;
			continue;
		}
		auto const escaped{source[at++]};
		if (escaped == 'n')
			text += '\n';
		else if (escaped == '"' || escaped == '\\')
			text += escaped;
		else
			text += std::string{'\\'} + escaped;
	}
	return at + 1;
}

// whether the quote at the position opens a raw literal: an R of its own is right ahead of it
bool opensRaw(std::string_view const source, std::size_t const at) {
	auto const partOfWord{[](char const each) { return each == '_' || (each >= '0' && each <= '9') || (each >= 'a' && each <= 'z') || (each >= 'A' && each <= 'Z'); }};
	return at > 0 && source[at] == '"' && source[at - 1] == 'R' && (at == 1 || false == partOfWord(source[at - 2]));
}

// the end of the raw literal whose opening quote is at the position, past its closing quote; its text, which stands as written
std::size_t readRawLiteral(std::string const &source, std::size_t const at, std::string &text) {
	auto const open{std::min(source.find('(', at), source.size())};
	auto const ending{std::format("){}\"", std::string_view{source}.substr(at + 1, open - at - 1))};
	auto const close{std::min(source.find(ending, open), source.size())};
	text = source.substr(std::min(open + 1, close), close - std::min(open + 1, close));
	return std::min(close + ending.size(), source.size());
}

std::vector<Literal> literalsOf(std::string const &source) {
	std::vector<Literal> literals;
	auto last{std::string::npos};
	std::size_t at{0};
	while (at < source.size()) {
		if (source.compare(at, 2, "//") == 0) {
			at = std::min(source.find('\n', at), source.size());
			continue;
		}
		// a mark between the digits of a number isn't a quote
		if ((source[at] != '"' && source[at] != '\'') || (source[at] == '\'' && at > 0 && source[at - 1] >= '0' && source[at - 1] <= '9')) {
			++at;
			continue;
		}
		std::string text;
		auto const raw{opensRaw(source, at)};
		auto const end{raw ? readRawLiteral(source, at, text) : readLiteral(source, at, text)};
		if (source[at] == '"') {
			if (auto const joined{last != std::string::npos && source.find_first_not_of(" \t\n", last) == at - (raw ? 1 : 0)}; joined)
				literals.back().text += text;
			else
				literals.emplace_back(source.substr(at < 40 ? 0 : at - 40, std::min<std::size_t>(at, 40)), text);
			last = end;
		}
		at = end;
	}
	return literals;
}

bool letter(char const each) {
	return (each >= 'a' && each <= 'z') || (each >= 'A' && each <= 'Z');
}

// whether the line says something: two letters in a row apart from its {} and its %
bool says(std::string_view const line) {
	auto run{0};
	std::size_t at{0};
	while (at < line.size()) {
		if (line[at] == '{') {
			at = std::min(line.find('}', at), line.size()) + 1;
			run = 0;
			continue;
		}
		if (line[at] == '%' || line[at] == '\\') {
			at += 2;
			run = 0;
			continue;
		}
		run = letter(line[at]) ? run + 1 : 0;
		if (run == 2)
			return true;
		++at;
	}
	return false;
}

// the names of the parts of the window, which imgui tells them apart by, and those of the settings of a test
bool named(std::string_view const before) {
	constexpr std::array<std::string_view, 7> callers{"BeginIsland(", "BeginChild(", "BeginTable(", "BeginRows(", "ImGui::Begin(", "#include ", "environment("};
	return std::ranges::any_of(callers, [before](std::string_view const caller) { return before.ends_with(caller); });
}

// what isn't a text to read: keys, names of encodings, a statement, words of the code
std::set<std::string, std::less<>> const notTexts{"Ctrl+S", "Ctrl+F", "Shift+F3", "Windows-1250", ".unsaved.txt", "eu07-package: ", "include {} {} end", "UTF-8", "event new_event multiple 0 none", "endevent", "msgid ", "none", "store", " end", "xyz", ".scm", "which the game reads to no effect", "which the game reads as",
                                                          // parts of the messages of the layers under the tool, and of the statements, looked for in them
                                                          "written in its record as it reads them: ", "left out of its record: ", " (read as ", "the game doesn't know", "a number between two vertices",
                                                          ".eu07", ".inc", "an event of the type", "a value", "rotate 0 0 0"};

// the texts of the file without a translation; single words only where the file draws the window: in the layers under it they are
// words of the formats
std::string missingIn(std::string const &file, bool const window) {
	std::string missing;
	auto const source{sourceOf(file)};
	if (source.empty())
		return file + " can't be read\n";
	for (auto const &[before, text] : literalsOf(source)) {
		if (named(before))
			continue;
		std::size_t from{0};
		while (from <= text.size()) {
			auto const end{std::min(text.find('\n', from), text.size())};
			auto const line{text.substr(from, end - from)};
			from = end + 1;
			if (auto const word{line.find_first_not_of(' ') != std::string::npos && line.find(' ', line.find_first_not_of(' ')) == std::string::npos};
			    false == says(line) || line.find("##") != std::string::npos || line.find("\\x") != std::string::npos || notTexts.contains(line) || (word && false == window) || HasTranslation(line))
				continue;
			missing += std::format("{}: {}\n", file, line);
		}
	}
	return missing;
}

void addFields(std::span<world_source_record::Field const> const fields, std::set<std::string, std::less<>> &texts) {
	for (auto const &field : fields) {
		// the three coordinates of a place have a row with the name ahead of them
		if (field.name.ends_with(" x"))
			texts.emplace(field.name.substr(0, field.name.size() - 2));
		for (auto const &text : {field.name, field.help, field.unit, field.refers})
			texts.emplace(text);
		for (auto const choice : field.choices)
			texts.emplace(choice);
		addFields(field.Group(), texts);
	}
}

// the names of the groups of a form which is shown in parts
void addSections(world_source_record::Form const &form, std::set<std::string, std::less<>> &texts) {
	using enum world_source_record::FieldKind;
	if (std::ranges::none_of(form.fields, [](world_source_record::Field const &field) { return field.kind == group && false == field.list && field.memberCount > 3; }))
		return;
	for (auto const &field : form.fields) {
		if (field.kind == group)
			texts.emplace(package_tool::SectionText(field));
	}
}

} // namespace

TEST_CASE("every text of the window of eu07-package has a Polish translation") {
	std::string missing;
	for (auto const *const file : {"packagegui", "packageeventview", "packagerecordview", "packageprefabview", "packageprofileview", "packageui", "packagetexts", "packagestructureview", "packagescriptview"})
		missing += missingIn(std::format("tools/package/{}.cpp", file), true);
	for (auto const *const file : {"packagedocument", "packagedocumentevents", "packageprefabs", "packageevents", "packagescript", "packagescriptshown"})
		missing += missingIn(std::format("tools/package/{}.cpp", file), false);
	CHECK(missing == "");
}

TEST_CASE("every type, form and field of the records has a Polish name and help") {
	std::set<std::string, std::less<>> texts;
	for (auto const *const type : world_source_record::Types()) {
		texts.emplace(type->name);
		for (auto const &form : type->forms) {
			texts.emplace(std::format("{} {}", type->name, form.name));
			addFields(form.fields, texts);
		}
	}
	for (std::uint8_t number = 0; number <= world_source_prefab::last_parameter_type; ++number)
		texts.emplace(world_source_prefab_records::TypeName(static_cast<world_source_prefab::ParameterType>(number)));
	// a form with a group larger than a place is shown in parts, headed with the names of its groups
	for (auto const *const type : world_source_record::Types()) {
		for (auto const &form : type->forms)
			addSections(form, texts);
	}
	texts.erase("");
	std::string missing;
	for (auto const &text : texts) {
		if (false == HasTranslation(text))
			missing += text + "\n";
	}
	CHECK(missing == "");
}

TEST_CASE("the faults of the fields of a record are told in Polish") {
	InPolish const polish;
	// the faults of world_source_record::Check(), each with the name of its field in its place
	CHECK(package_tool::Message("the field delay can't be empty") == "pole „opóźnienie” nie może być puste");
	CHECK(package_tool::Message("the field range max is -3, out of 0 to 10") == "w polu „widoczny do” jest -3, a może być od 0 do 10");
	std::string missing;
	auto const source{sourceOf("world/worldsourcerecord.cpp")};
	auto const checks{source.find("std::string checkScalar(")};
	auto const end{source.find("void referencesOf(")};
	REQUIRE(checks != std::string::npos);
	REQUIRE(end > checks);
	for (auto const &literal : literalsOf(source.substr(checks, end - checks))) {
		if (says(literal.text) && false == HasTranslation(literal.text))
			missing += literal.text + "\n";
	}
	CHECK(missing == "");
}

TEST_CASE("a message is shown in the language of the window, with the values it came with") {
	using package_tool::Message;
	CHECK(Message("Not saved: an edit") == "Not saved: an edit");
	CHECK(std::string{package_tool::Text("Save")} == "Save");
	InPolish const polish;
	CHECK(std::string{package_tool::Text("Save")} == "Zapisz");
	CHECK(std::string{package_tool::Text("a text nobody translated")} == "a text nobody translated");
	CHECK(package_tool::Format("{} of {}", 3, 7) == "3 z 7");
	CHECK(Message("run 4444, logic/c5.scm") == "fragment 4444, plik logic/c5.scm");
	// a message within a message, and a path with words which seem a pattern of their own
	CHECK(Message("Not saved: the text is of Windows-1250, which has no character of the edit") == "Nie zapisano: tekst jest w kodowaniu Windows-1250, w którym nie ma wpisanego znaku");
	CHECK(Message("\"C:/a of b/x.eu07\" can't be read") == "nie można odczytać „C:/a of b/x.eu07”");
	CHECK(Message("Bad event: something the game logs") == "Bad event: something the game logs");
	CHECK(Message("") == "");
	// the name of a kind keeps the keyword the authors know
	CHECK(package_tool::FormText("event", "multiple") == "wielokrotny");
	CHECK(package_tool::FormText("event", "nosuchkind") == "nosuchkind");
}
