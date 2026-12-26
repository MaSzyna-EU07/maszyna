// characterisation of the reading of a token from the text (cParser::readTokenFromStream): the token, the place it is reported at, the
// line the reading got to and the state of the parser after it, for the separators, the quotes and the comments in every order

#include <array>
#include <cstddef>
#include <cstdint>
#include <format>
#include <string>
#include <string_view>

#include "stdafx.h"
#include "doctest.h"

#include "utilities/parser.h"

namespace {

constexpr char const *defaultBreak{"\n\r\t ;"};

std::string shown(std::string_view const text) {
	std::string result;
	for (auto const character : text) {
		if (character == '\n')
			result += "<n>";
		else
			result += character;
	}
	return result;
}

// each token with the place it is reported at, the line and the marks of the end (e) and of a failure (f), and the read which finds none
std::string trace(cParser &parser, bool const toLower, char const *separators) {
	std::string result;
	for (;;) {
		auto const token{parser.getToken<std::string>(toLower, separators)};
		result += std::format("[{}]{}-{}:{}{}{} ", shown(token), static_cast<long long>(parser.TokenBegin()), static_cast<long long>(parser.TokenEnd()), parser.Line(), parser.eof() ? "e" : "", parser.ok() ? "" : "f");
		if (token.empty())
			return result;
	}
}

std::string trace(std::string const &text, bool const toLower = true, char const *separators = defaultBreak, bool const skipComments = true) {
	cParser parser(text, cParser::buffer_TEXT);
	parser.skipComments = skipComments;
	return trace(parser, toLower, separators);
}

// a sequence of numbers the same with every compiler
struct Sequence {
	std::uint32_t state{1};
	std::uint32_t next(std::uint32_t const limit) {
		state = state * 1664525U + 1013904223U;
		return (state >> 16U) % limit;
	}
};

std::uint64_t mixed(std::uint64_t hash, std::string_view const text) {
	for (auto const character : text)
		hash = (hash ^ static_cast<unsigned char>(character)) * 0x100'0000'01B3ULL;
	return hash;
}

} // namespace

TEST_CASE("parser tokens: runs of plain characters and of separators, with their places and lines") {
	CHECK(trace("Ab  cD") == "[ab]0-2:1 [cd]4-6:1e []4-6:1ef ");
	CHECK(trace("Ab  cD", false) == "[Ab]0-2:1 [cD]4-6:1e []4-6:1ef ");
	CHECK(trace(" ;\r\n\n\tab;\n\ncd\n") == "[ab]6-8:3 [cd]11-13:6 []11-14:6e ");
	CHECK(trace("") == "[]0-0:1ef ");
	CHECK(trace(" \n ; \n") == "[]0-6:3ef ");
	CHECK(trace("a") == "[a]0-1:1e []0-1:1ef ");
}

TEST_CASE("parser tokens: a line end which isn't a separator is a part of the token and still counted") {
	CHECK(trace("Ab\ncd ef\n", true, " ") == "[ab<n>cd]0-5:2 [ef<n>]6-9:3e []6-9:3ef ");
	CHECK(trace("a,b\nc", true, ",") == "[a]0-1:1 [b<n>c]2-5:2e []2-5:2ef ");
	CHECK(trace("One two\nThree // four\n", false, "") == "[One two<n>Three ]0-22:3 []0-22:3e ");
}

TEST_CASE("parser tokens: quotes on their own, glued to a token, with separators and line ends in them, empty and left open") {
	std::string const own{"\"A b\" c"};
	std::string const glued{"Ab\"C\nd\"Ef gh"};
	std::string const none{"\"\" a"};
	std::string const open{"a \"b c"};
	CHECK(trace(own) == "[A b]0-5:1 [c]6-7:1e []6-7:1ef ");
	CHECK(trace(glued) == "[abC<n>def]0-9:2 [gh]10-12:2e []10-12:2ef ");
	CHECK(trace(glued, false) == "[AbC<n>dEf]0-9:2 [gh]10-12:2e []10-12:2ef ");
	CHECK(trace(none) == "[a]3-4:1e []3-4:1ef ");
	CHECK(trace(open) == "[a]0-1:1 [b c]2-6:1ef []2-6:1ef ");
}

TEST_CASE("parser tokens: comments on their own, glued to a token, at the end of the text, and kept") {
	CHECK(trace("a // b\nc") == "[a]0-1:1 [c]7-8:2e []7-8:2ef ");
	CHECK(trace("ab//c\nd") == "[ab]0-6:2 [d]6-7:2e []6-7:2ef ");
	CHECK(trace("a/* b\n c */d /**/ e") == "[a]0-11:2 [d]11-12:2 [e]18-19:2e []18-19:2ef ");
	CHECK(trace("a / b * c") == "[a]0-1:1 [/]2-3:1 [b]4-5:1 [*]6-7:1 [c]8-9:1e []8-9:1ef ");
	CHECK(trace("//x\n//y\n") == "[]4-8:3ef ");
	CHECK(trace("a //") == "[a]0-1:1 []2-4:1ef ");
	CHECK(trace("a /* b") == "[a]0-1:1 []2-6:1ef ");
	CHECK(trace("a//b\nc/*d*/", true, defaultBreak, false) == "[a//b]0-4:2 [c/*d*/]5-11:2e []5-11:2ef ");
}

TEST_CASE("parser tokens: a comment mark with letters is found in the token as it is read") {
	auto const marked{[](std::string const &text, bool const toLower) {
		cParser parser(text, cParser::buffer_TEXT);
		parser.addCommentStyle("rem", "\n");
		parser.addCommentStyle("END", "\n");
		return trace(parser, toLower, defaultBreak);
	}};
	CHECK(marked("a REM b\nc rem d\nEND e\nf", true) == "[a]0-1:1 [c]8-9:2 [end]16-19:3 [e]20-21:4 [f]22-23:4e []22-23:4ef ");
	CHECK(marked("a REM b\nc rem d\nEND e\nf", false) == "[a]0-1:1 [REM]2-5:1 [b]6-7:2 [c]8-9:2 [f]22-23:4e []22-23:4ef ");
}

TEST_CASE("parser tokens: the separators can change from one token to the next") {
	cParser parser("a,b c\nd e", cParser::buffer_TEXT);
	CHECK(parser.getToken<std::string>(true, ",") == "a");
	CHECK(parser.getToken<std::string>(true, "\n") == "b c");
	CHECK(parser.Line() == 2);
	CHECK(parser.TokenBegin() == 2);
	CHECK(parser.TokenEnd() == 5);
	CHECK(parser.getToken<std::string>() == "d");
	CHECK(parser.getToken<std::string>(true, "") == "e");
}

TEST_CASE("parser tokens: texts made at random of everything the reading tells apart") {
	constexpr std::array<std::string_view, 16> pieces{"a", "Bc", "DeF1.5", " ", "  ", "\n", "\r\n", "\t;", "\"", "\"x Y\"", "//", "/*", "*/", "/", "*", ","};
	constexpr std::array<char const *, 5> separators{defaultBreak, " ", "\n", ",\n", ""};
	Sequence sequence;
	std::uint64_t hash{0xCBF2'9CE4'8422'2325ULL};
	for (int index = 0; index < 4000; ++index) {
		std::string text;
		auto const count{sequence.next(24)};
		for (std::uint32_t piece = 0; piece < count; ++piece)
			text += pieces[sequence.next(static_cast<std::uint32_t>(pieces.size()))];
		auto const *const chosen{separators[sequence.next(static_cast<std::uint32_t>(separators.size()))]};
		auto const toLower{sequence.next(2) == 0};
		auto const skipComments{sequence.next(4) != 0};
		hash = mixed(hash, trace(text, toLower, chosen, skipComments));
	}
	CHECK(hash == 18065095995226037091ULL);
}
