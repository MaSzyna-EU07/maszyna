#include "stdafx.h"
#include "doctest.h"

#include "scene/scenemodelentries.h"

#include <cstddef>
#include <string>
#include <version>

// without std::from_chars for floating point (__cpp_lib_to_chars) the reader declines every definition, nothing to characterise
#ifdef __cpp_lib_to_chars

// the way the reader passes over the separators and the line comments between and inside the definitions (entry_reader::skip in
// scene/scenemodelentries.cpp), at the end of the text, and what it does with a slash which starts no comment

namespace {

struct outcome {
	std::size_t entries;
	std::size_t length;
	std::size_t linebreaks;
	std::size_t line; // of the last entry
};

outcome read(std::string const &Text) {
	auto const run{scene::read_model_entries(Text, false)};
	outcome result{0, run.length, run.linebreaks, 0};
	for (auto const &block : run.blocks) {
		result.entries += block.entries.size();
		if (false == block.entries.empty())
			result.line = block.entries.back().line;
	}
	return result;
}

std::string const head{"node 100 0 a model 1 2 3 4 m.t3d t.dds endmodel\n"};
std::string const second{"node 100 0 b model 1 2 3 4 m.t3d t.dds endmodel\n"};

} // namespace

TEST_CASE("model entries: a comment on a line of its own between the definitions") {
	auto const text{head + "// a comment\n" + second};
	auto const result{read(text)};
	CHECK(result.entries == 2);
	CHECK(result.length == text.size() - 1);
	CHECK(result.linebreaks == 2);
	CHECK(result.line == 2);
}

TEST_CASE("model entries: comments and blank space ahead of the first definition") {
	auto const text{"// one\n// two\n \t\r\n" + head};
	auto const result{read(text)};
	CHECK(result.entries == 1);
	CHECK(result.length == text.size() - 1);
	CHECK(result.linebreaks == 3);
	CHECK(result.line == 3);
}

TEST_CASE("model entries: a comment in the middle of a definition") {
	auto const text{head + "node 100 0 b model 1 2 3 4 m.t3d t.dds // inside\n endmodel\n"};
	auto const result{read(text)};
	CHECK(result.entries == 2);
	CHECK(result.length == text.size() - 1);
	CHECK(result.linebreaks == 2);
}

TEST_CASE("model entries: a comment with no line break after it, at the end of the text or cutting a definition") {
	auto const tail{read(head + "// the end")};
	CHECK(tail.entries == 1);
	CHECK(tail.length == head.size() - 1);
	CHECK(tail.linebreaks == 0);
	auto const cut{read(head + "node 100 0 b model 1 2 3 4 m.t3d t.dds // the end")};
	CHECK(cut.entries == 1);
	CHECK(cut.length == head.size() - 1);
}

TEST_CASE("model entries: a slash which starts no comment is a word of the definition, or the end of the text") {
	auto const word{read(head + "node 100 0 b model 1 2 3 4 m.t3d t.dds / endmodel\n")};
	CHECK(word.entries == 1);
	CHECK(word.length == head.size() - 1);
	auto const last{read(head + "/")};
	CHECK(last.entries == 1);
	CHECK(last.length == head.size() - 1);
	auto const slashed{read(head + "/x node 100 0 b model 1 2 3 4 m.t3d t.dds endmodel\n")};
	CHECK(slashed.entries == 1);
	CHECK(slashed.length == head.size() - 1);
}

TEST_CASE("model entries: the separators are passed over, the line breaks among them counted") {
	auto const text{head + "\n\r\n\t  \n" + second};
	auto const result{read(text)};
	CHECK(result.entries == 2);
	CHECK(result.length == text.size() - 1);
	CHECK(result.linebreaks == 4);
}

#endif
