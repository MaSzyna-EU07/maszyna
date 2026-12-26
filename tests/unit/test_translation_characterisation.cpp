// characterisation of the reader of the .po translation files (utilities/translation.cpp): the escapes of a C literal, the
// entries with a context, the plural forms, the comments, the end of an entry and of the file. The reader is compiled into
// this test under another name, as the game's own translations are replaced with stubs in the other tests.

#include <algorithm>
#include <cstdlib>
#include <format>
#include <fstream>
#include <iostream>
#include <locale>
#include <sstream>
#include <string>
#include <vector>

#include "stdafx.h"
#include "doctest.h"

#include "utilities/Globals.h"

#define locale translation_reader_under_test
#define Translations translation_reader_under_test_instance
#define private public
#include "utilities/translation.h"
#undef private
#include "../../utilities/translation.cpp"
#undef locale
#undef Translations

// the crash dump of the game is not linked into the tests
void crashdump_set_info(char const *, std::string const &) { /* nothing to record in the tests */ }

namespace {

std::string escaped(std::string const &Text) {
	std::string out;
	for (auto const c : Text) {
		auto const u{static_cast<unsigned char>(c)};
		if (u < 32 || u > 126)
			out += std::format("<{:02x}>", static_cast<unsigned>(u));
		else
			out += c;
	}
	return out;
}

std::string load(translation_reader_under_test &Reader, std::string const &Text) {
	std::istringstream stream{Text};
	std::string result;
	int entries{0};
	while (Reader.parse_translation(stream)) {
		++entries;
		if (entries > 50)
			break;
	}
	return std::format("calls={} ", entries);
}

std::string pluralForms(translation_reader_under_test &Reader, char const *Singular) {
	std::string out;
	for (long long n : {0LL, 1LL, 2LL, 4LL, 5LL, 12LL, 22LL})
		out += std::format("{}:{} ", n, escaped(Reader.lookup_n(Singular, "plural", n)));
	return out;
}

} // namespace

TEST_CASE("translation: escapes of a C literal") {
	translation_reader_under_test reader;
	{
		std::string const source{R"(msgid "a\r\n\t\\\?\'\"b")"};
		CHECK(escaped(reader.parse_c_literal(source)) == "a<0d><0a><09>\\?'\"b");
	}
	{
		std::string const source{R"(msgid "\x41\x4a\x4A\x7e")"};
		CHECK(escaped(reader.parse_c_literal(source)) == "AJJ~");
	}
	{
		std::string const source{R"("\xe9\xE9\xff")"};
		CHECK(escaped(reader.parse_c_literal(source)) == "<e9><e9><ff>");
	}
	{
		std::string const source{R"("x\qy")"};
		CHECK(escaped(reader.parse_c_literal(source)) == "xy");
	}
	{
		std::string const source{R"(outside "inside" outside "again" \n)"};
		CHECK(escaped(reader.parse_c_literal(source)) == "insideagain");
	}
	{
		std::string const source{R"("unterminated \)"};
		CHECK(escaped(reader.parse_c_literal(source)) == "unterminated ");
	}
	CHECK(escaped(reader.parse_c_literal("")) == "");
	{
		std::string const source{R"("\n" "\\n")"};
		CHECK(escaped(reader.parse_c_literal(source)) == "<0a>\\n");
	}
	{
		std::string const source{R"("\x)"};
		CHECK(escaped(reader.parse_c_literal(source)) == "<ff>");
	}
}

TEST_CASE("translation: entries, contexts and comments") {
	translation_reader_under_test reader;
	std::string const text{"# comment\n"
	                       "msgid \"\"\n"
	                       "msgstr \"header\"\n"
	                       "\n"
	                       "msgid \"one\"\n"
	                       "msgstr \"jeden\"\n"
	                       "\n"
	                       "# another\n"
	                       "msgid \"long\"\n"
	                       "\"er\"\n"
	                       "msgstr \"dluz\"\n"
	                       "\"szy\"\n"
	                       "\n"
	                       "msgctxt \"menu\"\n"
	                       "msgid \"open\"\n"
	                       "msgstr \"otworz\"\n"
	                       "\n"
	                       "msgid \"one\"\n"
	                       "msgstr \"duplicate\"\n"
	                       "\n"
	                       "msgid \"untranslated\"\n"
	                       "msgstr \"\"\n"
	                       "\n"
	                       "msgid \"last\"\n"
	                       "msgstr \"ostatni\""};
	std::istringstream stream{text};
	int calls{0};
	while (reader.parse_translation(stream) && calls < 50)
		++calls;
	CHECK(calls == 7);
	CHECK(reader.lang_mapping.size() == 4);
	CHECK(reader.plural_mapping.empty());
	CHECK(escaped(reader.lookup_s("one")) == "jeden");
	CHECK(escaped(reader.lookup_s("longer")) == "dluzszy");
	CHECK(escaped(reader.lookup_s(std::string("menu") + "\x1d" + "open")) == "otworz");
	CHECK(escaped(reader.lookup_s("open")) == "open");
	CHECK(escaped(reader.lookup_s("untranslated")) == "untranslated");
	CHECK(escaped(reader.lookup_s("last")) == "ostatni");
	CHECK(escaped(reader.lookup_s("")) == "");
}

TEST_CASE("translation: plural forms") {
	translation_reader_under_test reader;
	std::string const text{"msgid \"file\"\n"
	                       "msgid_plural \"files\"\n"
	                       "msgstr[0] \"plik\"\n"
	                       "msgstr[1] \"pliki\"\n"
	                       "msgstr[2] \"plikow\"\n"
	                       "\n"
	                       "msgid \"sparse\"\n"
	                       "msgid_plural \"sparses\"\n"
	                       "msgstr[0] \"\"\n"
	                       "msgstr[1] \"s1\"\n"
	                       "msgstr[2] \"multi\"\n"
	                       "\"line\"\n"
	                       "\n"
	                       "msgid \"nomsgstr\"\n"
	                       "msgid_plural \"nomsgstrs\"\n"
	                       "\n"
	                       "msgid \"single\"\n"
	                       "msgstr \"x\"\n"
	                       "\n"};
	std::istringstream stream{text};
	int calls{0};
	while (reader.parse_translation(stream) && calls < 50)
		++calls;
	CHECK(calls == 4);
	CHECK(reader.plural_mapping.size() == 2);
	CHECK(reader.lang_mapping.size() == 1);
	auto const language{Global.asLang};
	Global.asLang = "pl";
	CHECK(pluralForms(reader, "file") == "0:plikow 1:plik 2:pliki 4:pliki 5:plikow 12:plikow 22:pliki ");
	CHECK(pluralForms(reader, "sparse") == "0:multiline 1:sparse 2:s1 4:s1 5:multiline 12:multiline 22:s1 ");
	CHECK(pluralForms(reader, "nomsgstr") == "0:plural 1:nomsgstr 2:plural 4:plural 5:plural 12:plural 22:plural ");
	Global.asLang = "en";
	CHECK(pluralForms(reader, "file") == "0:pliki 1:plik 2:pliki 4:pliki 5:pliki 12:pliki 22:pliki ");
	Global.asLang = language;
}

TEST_CASE("translation: a text with no plural forms falls back on the entries of its two texts") {
	translation_reader_under_test reader;
	std::istringstream stream{"msgid \"the engine plus the next vehicle\"\n"
	                          "msgstr \"lokomotiva a vuz\"\n"
	                          "\n"
	                          "msgid \"plural\"\n"
	                          "msgstr \"lokomotiva a %d vozu\"\n"
	                          "\n"};
	while (reader.parse_translation(stream)) { /* every entry */ }
	CHECK(pluralForms(reader, "the engine plus the next vehicle") ==
	      "0:lokomotiva a %d vozu 1:lokomotiva a vuz 2:lokomotiva a %d vozu 4:lokomotiva a %d vozu 5:lokomotiva a %d vozu 12:lokomotiva a %d vozu 22:lokomotiva a %d vozu ");
	// neither of the texts translated: as they are in the code
	CHECK(std::string{reader.lookup_n("unknown", "unknowns", 1)} == "unknown");
	CHECK(std::string{reader.lookup_n("unknown", "unknowns", 5)} == "unknowns");
}

TEST_CASE("translation: the end of the entries and of the file") {
	{
		translation_reader_under_test reader;
		std::istringstream empty{""};
		CHECK_FALSE(reader.parse_translation(empty));
	}
	{
		translation_reader_under_test reader;
		std::istringstream comments{"# only\n# comments\n"};
		CHECK_FALSE(reader.parse_translation(comments));
	}
	{
		// a line of one character ends the entry as an empty line does
		translation_reader_under_test reader;
		std::istringstream stream{"msgid \"a\"\nmsgstr \"b\"\nx\nmsgid \"c\"\nmsgstr \"d\"\n"};
		CHECK(reader.parse_translation(stream));
		CHECK(reader.lang_mapping.size() == 1);
		CHECK(reader.parse_translation(stream));
		CHECK(reader.lang_mapping.size() == 2);
		CHECK_FALSE(reader.parse_translation(stream));
	}
	{
		// text before any keyword belongs to no field
		translation_reader_under_test reader;
		std::istringstream stream{"\"stray\"\nmsgid \"a\"\nmsgstr \"b\"\n\n"};
		CHECK(reader.parse_translation(stream));
		CHECK(reader.lang_mapping.empty());
		CHECK(reader.parse_translation(stream));
		CHECK(reader.lang_mapping.size() == 1);
		CHECK(escaped(reader.lookup_s("a")) == "b");
	}
	{
		// msgid without msgstr at the end of the file
		translation_reader_under_test reader;
		std::istringstream stream{"msgid \"a\"\n"};
		CHECK(reader.parse_translation(stream));
		CHECK(reader.lang_mapping.empty());
		CHECK_FALSE(reader.parse_translation(stream));
	}
	{
		// the text of all the translations together
		translation_reader_under_test reader;
		std::istringstream stream{"msgid \"a\"\nmsgstr \"b\"\n\nmsgid \"p\"\nmsgid_plural \"ps\"\nmsgstr[0] \"q\"\nmsgstr[1] \"r\"\n\n"};
		while (reader.parse_translation(stream));
		auto texts{reader.translated_texts()};
		std::ranges::sort(texts);
		CHECK(texts == "bqr");
	}
}
