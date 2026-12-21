#include "stdafx.h"
#include "doctest.h"
#include "scratch.h"
#include "utilities/parser.h"
#include "utilities/parsertape.h"
#include "utilities/Globals.h"

#include <algorithm>
#include <format>
#include <ostream>
#include <sstream>
#include <streambuf>
#include <string>
#include <string_view>
#include <vector>

// the tape of a scenery parser (utilities/parsertape.h): what the outermost parser gave its reader, replayed to the same reader with
// the same answers and without the files (docs/world-format-eu07.md, section 7)

namespace {

// a reader that asks the parser the way the scenery loader does: several tokens at once, single ones in their case, a vector, a
// look ahead, and the header text; it writes down every answer, and the state of the parser after it
std::vector<std::string> read_all(cParser &Input) {
	std::vector<std::string> transcript;
	auto const state{[&Input, &transcript](std::string const &What) {
		transcript.push_back(std::format("{} | {} {} {} {} {} {}", What, Input.Name(), Input.Line(), Input.LineMain(), Input.TokenBegin(), Input.TokenEnd(), Input.InLayerFile()));
	}};
	while (true) {
		auto const header{std::string{Input.headerText(4)}};
		auto const keyword{Input.getToken<std::string>()};
		if (keyword.empty())
			break;
		state(std::format("keyword {} [{}]", keyword, header));
		if (keyword != "node")
			continue;
		Input.getTokens(4);
		std::string name;
		std::string type;
		double range_max{0.0};
		double range_min{0.0};
		Input >> range_max >> range_min >> name >> type;
		state(std::format("node {} {} {} {}", range_max, range_min, name, type));
		auto const position{Input.getToken<glm::vec3>()};
		state(std::format("at {} {} {}", position.x, position.y, position.z));
		auto const texture{Input.getToken<std::string>(false)};
		state("texture " + texture);
		Input.getTokens(1);
		state("peek " + Input.peek());
		Input.getTokens(1);
		std::string end;
		Input >> end;
		state("end " + end);
	}
	return transcript;
}

std::string const injected{"node 1 0 Injected model 0 0 0 none 4 endmodel"};

struct recording {
	std::vector<std::string> transcript;
	std::string bytes;
	std::vector<std::string> files;
};

// reads the scenery with recording, and checks that the reader got what it gets with no tape and gets from the replayed tape
recording record_and_replay(test::scratch_folder const &Folder, std::string const &File, bool const Loadtraction) {
	recording result;
	parser_tape::writer tape;
	{
		cParser input{File, cParser::buffer_FILE, Folder.path(), Loadtraction};
		input.injectString(injected);
		input.startRecording(tape);
		result.transcript = read_all(input);
	}
	result.files = tape.files();
	result.bytes = tape.finish();
	std::vector<std::string> plain;
	{
		cParser input{File, cParser::buffer_FILE, Folder.path(), Loadtraction};
		input.injectString(injected);
		plain = read_all(input);
	}
	CHECK(result.transcript == plain);
	std::vector<std::string> files;
	std::size_t entries{0};
	CHECK(parser_tape::check(result.bytes, files, entries));
	CHECK(files == result.files);
	std::vector<std::string> replayed;
	{
		parser_tape::reader reader{result.bytes};
		cParser input{reader};
		// the loader injects its text again; the tape holds it already
		input.injectString(injected);
		replayed = read_all(input);
	}
	CHECK(replayed == result.transcript);
	return result;
}

std::string joined(std::vector<std::string> const &Lines) {
	std::string all;
	for (auto const &line : Lines)
		all += line + "\n";
	return all;
}

} // namespace

TEST_CASE("a parser replaying its tape gives the reader the same tokens and the same state, with no file opened") {
	test::scratch_folder const folder{"parser_tape"};
	folder.write("main.scn",
		"// the main file\n"
		"node 1000 0 Signal_A model 1.5 2.0 -3.25 Textures/Sem.DDS 7 endmodel\n"
		"include tpl/pole.inc Pole_1 12.5 endtrack end\n"
		"include tr/wire.scm end\n"
		"node 500 0 none track 0 0 0 Rail none endtrack\n");
	folder.write("tpl/pole.inc",
		"node 300 0 (p1) model (p2) 0 0 Pole.dds 1 (p3)\n"
		"include tpl/inner.inc end\n");
	folder.write("tpl/inner.inc", "node 100 0 Inner model 0 0 0 none 2 endmodel\n");
	folder.write("tr/wire.scm", "node 900 0 Wire traction 0 0 0 none 3 endtraction\n");

	auto const with_traction{record_and_replay(folder, "main.scn", true)};
	CHECK(with_traction.transcript.size() > 30);
	// the parameters of the template are in the tokens, the nested include expanded
	CHECK(joined(with_traction.transcript).find("node 300 0 pole_1 model") != std::string::npos);
	CHECK(joined(with_traction.transcript).find("node 100 0 inner model") != std::string::npos);
	CHECK(joined(with_traction.transcript).find("wire traction") != std::string::npos);
	// the two templates opened and closed their node groups, and the tape holds that
	int creates{0};
	int closes{0};
	parser_tape::reader reader{with_traction.bytes};
	while (reader.next_kind() != parser_tape::entry_kind::end) {
		creates += reader.next_kind() == parser_tape::entry_kind::group_create ? 1 : 0;
		closes += reader.next_kind() == parser_tape::entry_kind::group_close ? 1 : 0;
		reader.pop();
	}
	CHECK_FALSE(reader.broken());
	CHECK(creates == 2);
	CHECK(closes == 2);
	// with the traction left out, its include is skipped in the tape as in the files
	auto const without_traction{record_and_replay(folder, "main.scn", false)};
	CHECK(joined(without_traction.transcript).find("wire traction") == std::string::npos);

	SUBCASE("a terrain file the binary terrain stands in for is counted on replay as on the first reading") {
		folder.write("terrain.scn", "include x_ter.scm end\nnode 1 0 After model 0 0 0 none 1 endmodel\n");
		auto const previous_state{Global.file_binary_terrain_state};
		Global.file_binary_terrain_state = true;
		auto const before{Global.file_binary_terrain_skipped};
		parser_tape::writer terrain;
		{
			cParser input{"terrain.scn", cParser::buffer_FILE, folder.path()};
			input.startRecording(terrain);
			read_all(input);
		}
		CHECK(Global.file_binary_terrain_skipped == before + 1);
		auto const bytes{terrain.finish()};
		{
			parser_tape::reader replay{bytes};
			cParser input{replay};
			read_all(input);
		}
		CHECK(Global.file_binary_terrain_skipped == before + 2);
		Global.file_binary_terrain_state = previous_state;
	}
}

namespace {

// a reader that passes over the shapes as the loader does with the binary terrain (cParser::SkipUntil), and over the models token by
// token; it writes down what it read and the state of the parser after each node
std::vector<std::string> readSkipping(cParser &Input) {
	std::vector<std::string> transcript;
	while (true) {
		auto const keyword{Input.getToken<std::string>()};
		if (keyword.empty())
			break;
		Input.getTokens(4);
		std::string name;
		std::string type;
		double rangeMax{0.0};
		double rangeMin{0.0};
		Input >> rangeMax >> rangeMin >> name >> type;
		if (type == "triangles")
			Input.SkipUntil("endtri");
		else
			for (auto token{Input.getToken<std::string>()}; !token.empty() && token != "endmodel"; token = Input.getToken<std::string>())
				transcript.push_back("read " + token);
		transcript.push_back(std::format("{} {} {} | {} {} {} {} {} {}", keyword, name, type, Input.Name(), Input.Line(), Input.LineMain(), Input.TokenBegin(), Input.TokenEnd(), Input.InLayerFile()));
	}
	return transcript;
}

} // namespace

TEST_CASE("a span passed over with SkipUntil() leaves only its end mark on the tape, and replays to the same state") {
	test::scratch_folder const folder{"parser_tape_skip"};
	folder.write("main.scn",
		"node 1 0 First triangles Mat 1 2 3\n4 5 6 7 8 9 EndTri\n"
		"node 1 0 Second triangles include tpl/part.inc end 4 5 6 endtri\n"
		"node 2 0 After model 0 0 0 none 1 endmodel\n");
	folder.write("tpl/part.inc", "1 2 3\n");
	std::vector<std::string> plain;
	{
		cParser input{"main.scn", cParser::buffer_FILE, folder.path()};
		plain = readSkipping(input);
	}
	parser_tape::writer tape;
	std::vector<std::string> recorded;
	{
		cParser input{"main.scn", cParser::buffer_FILE, folder.path()};
		input.startRecording(tape);
		recorded = readSkipping(input);
	}
	CHECK(recorded == plain);
	auto const files{tape.files()};
	auto const bytes{tape.finish()};
	// the file included in the span is still one the tape depends on, and the template still made its node group
	CHECK(std::ranges::find(files, folder.path() + "tpl/part.inc") != files.end());
	std::vector<std::string> tokens;
	int groups{0};
	for (parser_tape::reader reader{bytes}; reader.next_kind() != parser_tape::entry_kind::end; reader.pop()) {
		if (reader.next_kind() == parser_tape::entry_kind::token)
			tokens.emplace_back(reader.next_text());
		groups += reader.next_kind() == parser_tape::entry_kind::group_create ? 1 : 0;
	}
	CHECK(groups == 1);
	CHECK(tokens == std::vector<std::string>{"node", "1", "0", "first", "triangles", "endtri", "node", "1", "0", "second", "triangles", "endtri", "node", "2", "0", "after", "model", "0", "0", "0", "none", "1", "endmodel"});
	std::vector<std::string> replayed;
	{
		parser_tape::reader reader{bytes};
		cParser input{reader};
		replayed = readSkipping(input);
	}
	CHECK(replayed == plain);
}

namespace {

// a reader that passes over the shapes straight in the text where the parser gives it (cParser::remainingTextToSkip()), as a test run
// without the assets does, and token by token otherwise; it counts the shapes passed over straight
std::vector<std::string> readPassingOver(cParser &Input, int &straight) {
	std::vector<std::string> transcript;
	while (true) {
		auto const keyword{Input.getToken<std::string>()};
		if (keyword.empty())
			break;
		Input.getTokens(4);
		std::string name;
		std::string type;
		double rangeMax{0.0};
		double rangeMin{0.0};
		Input >> rangeMax >> rangeMin >> name >> type;
		auto const end{type == "triangles" ? std::string{"endtri"} : std::string{"endmodel"}};
		auto const text{type == "triangles" ? Input.remainingTextToSkip(nullptr) : std::string_view{}};
		if (auto const found{text.find(end)}; found != std::string_view::npos) {
			auto const count{found + end.size()};
			Input.skipTextUnrecorded(count, static_cast<std::size_t>(std::ranges::count(text.substr(0, count), '\n')), end);
			++straight;
		}
		else {
			auto token{Input.getToken<std::string>()};
			while (!token.empty() && token != end)
				token = Input.getToken<std::string>();
		}
		transcript.push_back(std::format("{} {} {} | {} {} {} {} {} {}", keyword, name, type, Input.Name(), Input.Line(), Input.LineMain(), Input.TokenBegin(), Input.TokenEnd(), Input.InLayerFile()));
	}
	return transcript;
}

// the tokens of the tape
std::vector<std::string> tapeTokens(std::string const &bytes) {
	std::vector<std::string> tokens;
	for (parser_tape::reader reader{bytes}; reader.next_kind() != parser_tape::entry_kind::end; reader.pop())
		if (reader.next_kind() == parser_tape::entry_kind::token)
			tokens.emplace_back(reader.next_text());
	return tokens;
}

} // namespace

TEST_CASE("the text passed over straight while a tape is recorded with skipUnrecorded leaves only its end mark on the tape, and replays to the same state") {
	test::scratch_folder const folder{"parser_tape_skip_text"};
	folder.write("main.scn",
		"node 1 0 First triangles Mat 1 2 3\n4 5 6 7 8 9 endtri\n"
		"node 2 0 After model 0 0 0 none 1 endmodel\n"
		"node 1 0 Second triangles Mat\n\n1 2 3 endtri node 3 0 Last model 0 0 0 none 2 endmodel\n");
	std::vector<std::string> plain;
	int straight{0};
	{
		cParser input{"main.scn", cParser::buffer_FILE, folder.path()};
		plain = readPassingOver(input, straight);
	}
	CHECK(straight == 2);
	// a tape recorded without skipUnrecorded gets every token: the text isn't given
	parser_tape::writer whole;
	{
		cParser input{"main.scn", cParser::buffer_FILE, folder.path()};
		input.startRecording(whole);
		straight = 0;
		static_cast<void>(readPassingOver(input, straight));
		CHECK(straight == 0);
	}
	CHECK(tapeTokens(whole.finish()).size() == 48);
	parser_tape::writer tape;
	{
		cParser input{"main.scn", cParser::buffer_FILE, folder.path()};
		input.startRecording(tape);
		input.skipUnrecorded = true;
		straight = 0;
		CHECK(readPassingOver(input, straight) == plain);
		CHECK(straight == 2);
	}
	auto const bytes{tape.finish()};
	CHECK(tapeTokens(bytes) == std::vector<std::string>{"node", "1", "0", "first", "triangles", "endtri", "node", "2", "0", "after", "model", "0", "0", "0", "none", "1", "endmodel", "node", "1", "0", "second", "triangles", "endtri", "node", "3", "0", "last", "model", "0", "0", "0", "none", "2", "endmodel"});
	// the replay gives no text: the reader passes over the shapes token by token, which is their end mark alone
	std::vector<std::string> replayed;
	{
		parser_tape::reader reader{bytes};
		cParser input{reader};
		straight = 0;
		replayed = readPassingOver(input, straight);
		CHECK(straight == 0);
	}
	CHECK(replayed == plain);
}

namespace {

// a reader that reads the shapes while the tape is recorded and passes over them on its replay, as the loader does with world.terrain
// (cParser::ReadUnrecorded); it writes down the state of the parser after each node, and the tokens of the shapes into Shapes
std::vector<std::string> readTerrain(cParser &Input, std::vector<std::string> &Shapes) {
	std::vector<std::string> transcript;
	while (true) {
		auto const keyword{Input.getToken<std::string>()};
		if (keyword.empty())
			break;
		Input.getTokens(4);
		std::string name;
		std::string type;
		double rangeMax{0.0};
		double rangeMin{0.0};
		Input >> rangeMax >> rangeMin >> name >> type;
		if (type != "triangles")
			Input.SkipUntil("endmodel");
		else if (Input.replaying())
			Input.SkipUntil("endtri");
		else
			Input.ReadUnrecorded("endtri", [&Input, &Shapes] {
				for (auto token{Input.getToken<std::string>()}; !token.empty() && token != "endtri"; token = Input.getToken<std::string>())
					Shapes.push_back(token);
			});
		transcript.push_back(std::format("{} {} {} | {} {} {} {} {} {}", keyword, name, type, Input.Name(), Input.Line(), Input.LineMain(), Input.TokenBegin(), Input.TokenEnd(), Input.InLayerFile()));
	}
	return transcript;
}

} // namespace

TEST_CASE("a span read with ReadUnrecorded() leaves only its end mark on the tape, and its replay passed over it gets to the same state") {
	test::scratch_folder const folder{"parser_tape_unrecorded"};
	folder.write("main.scn",
		"node 1 0 First triangles Mat 1 2 3\n4 5 6 7 8 9 EndTri\n"
		"node 1 0 Second triangles include tpl/part.inc end 4 5 6 endtri\n"
		"node 2 0 After model 0 0 0 none 1 endmodel\n");
	folder.write("tpl/part.inc", "1 2 3\n");
	std::vector<std::string> plainshapes;
	std::vector<std::string> plain;
	{
		cParser input{"main.scn", cParser::buffer_FILE, folder.path()};
		plain = readTerrain(input, plainshapes);
	}
	CHECK(plainshapes == std::vector<std::string>{"mat", "1", "2", "3", "4", "5", "6", "7", "8", "9", "1", "2", "3", "4", "5", "6"});
	parser_tape::writer tape;
	std::vector<std::string> recordedshapes;
	std::vector<std::string> recorded;
	{
		cParser input{"main.scn", cParser::buffer_FILE, folder.path()};
		input.startRecording(tape);
		recorded = readTerrain(input, recordedshapes);
	}
	// the reader got the shapes whole while the tape was recorded
	CHECK(recorded == plain);
	CHECK(recordedshapes == plainshapes);
	auto const files{tape.files()};
	auto const bytes{tape.finish()};
	CHECK(std::ranges::find(files, folder.path() + "tpl/part.inc") != files.end());
	std::vector<std::string> tokens;
	for (parser_tape::reader reader{bytes}; reader.next_kind() != parser_tape::entry_kind::end; reader.pop()) {
		if (reader.next_kind() == parser_tape::entry_kind::token)
			tokens.emplace_back(reader.next_text());
	}
	CHECK(tokens == std::vector<std::string>{"node", "1", "0", "first", "triangles", "endtri", "node", "1", "0", "second", "triangles", "endtri", "node", "2", "0", "after", "model", "endmodel"});
	std::vector<std::string> replayedshapes;
	std::vector<std::string> replayed;
	{
		parser_tape::reader reader{bytes};
		cParser input{reader};
		replayed = readTerrain(input, replayedshapes);
	}
	CHECK(replayed == plain);
	CHECK(replayedshapes.empty());
}

TEST_CASE("the statements of a tape replayed one by one through seek() give what the tape gives played through") {
	test::scratch_folder const folder{"parser_tape_seek"};
	folder.write("main.scn",
		"node 1000 0 a model 1 2 3 none 7 endmodel\n"
		"include part.scm end\n"
		"node 500 0 b track 0 0 0 Rail none endtrack\n");
	folder.write("part.scm", "node 10 0 c model 4 5 6 none 8 endmodel\ninclude inner.scm end\n");
	folder.write("inner.scm", "node 20 0 d model 7 8 9 none 9 endmodel\n");
	// each token is a statement here, taken where the loader takes one: the place and the state before its read
	parser_tape::writer tape;
	std::vector<std::pair<std::size_t, parser_tape::state>> starts;
	std::vector<std::string> played;
	{
		cParser input{"main.scn", cParser::buffer_FILE, folder.path()};
		input.startRecording(tape);
		while (true) {
			starts.emplace_back(tape.position(), tape.last_state());
			auto const token{input.getToken<std::string>()};
			if (token.empty())
				break;
			played.push_back(std::format("{} | {} {}", token, input.Name(), input.Line()));
		}
	}
	starts.pop_back();
	auto const files{tape.files()};
	auto const bytes{tape.finish()};
	std::vector<std::string> sought;
	{
		parser_tape::reader reader{bytes};
		cParser input{reader};
		for (std::size_t k = 0; k < starts.size(); ++k) {
			auto const end{k + 1 < starts.size() ? starts[k + 1].first : bytes.size() - 1};
			reader.seek(starts[k].first, end, starts[k].second, files);
			for (auto token{input.getToken<std::string>()}; !token.empty(); token = input.getToken<std::string>())
				sought.push_back(std::format("{} | {} {}", token, input.Name(), input.Line()));
		}
	}
	CHECK(sought == played);
	CHECK(played.size() > 30);
}

TEST_CASE("a cut or foreign tape doesn't read") {
	parser_tape::writer tape;
	parser_tape::state start;
	start.line = 1;
	tape.begin("a.scn", start);
	parser_tape::state state;
	state.line = 3;
	state.begin = 10;
	state.end = 14;
	tape.token("node", "a.scn", state);
	tape.side_effect(parser_tape::entry_kind::group_create);
	tape.token("track", "b.inc", state);
	tape.text("node 1 0 x");
	auto const whole{tape.finish()};
	std::vector<std::string> files;
	std::size_t entries{0};
	REQUIRE(parser_tape::check(whole, files, entries));
	CHECK(files == std::vector<std::string>{"a.scn", "b.inc"});
	CHECK(entries == 4);
	for (std::size_t length = 0; length < whole.size(); ++length)
		CHECK_FALSE(parser_tape::check(whole.substr(0, length), files, entries));
	CHECK_FALSE(parser_tape::check(whole + "x", files, entries));
	auto wrong{whole};
	wrong[0] = 9; // another version
	CHECK_FALSE(parser_tape::check(wrong, files, entries));
}

namespace {

// a stream buffer which takes the bytes up to its limit, then fails, as a full disk does
class failing_buffer : public std::streambuf {
public:
	explicit failing_buffer(std::size_t const Limit) : limit{Limit} {}
	// the bytes sent to it until it failed
	std::size_t sent() const { return sentbytes; }

protected:
	std::streamsize xsputn(char const *, std::streamsize const Count) override {
		sentbytes += static_cast<std::size_t>(Count);
		return sentbytes <= limit ? Count : 0;
	}
	int_type overflow(int_type) override { return traits_type::eof(); }

private:
	std::size_t limit;
	std::size_t sentbytes{0};
};

} // namespace

TEST_CASE("a reader tells where its next entry begins, past the entries of the files ahead of it") {
	parser_tape::writer writer;
	writer.begin("a.scn", {});
	parser_tape::state state;
	state.line = 1;
	writer.token("node", "a.scn", state);
	auto const sideeffect{writer.position()};
	writer.side_effect(parser_tape::entry_kind::group_create);
	// the first token of another file: the entry naming the file comes ahead of it
	auto const fileentry{writer.position()};
	writer.token("model", "b.inc", state);
	auto const bytes{writer.finish()};
	parser_tape::reader reader{bytes};
	REQUIRE(reader.next_kind() == parser_tape::entry_kind::token);
	reader.pop();
	CHECK(reader.next_kind() == parser_tape::entry_kind::group_create);
	CHECK(reader.next_offset() == sideeffect);
	reader.pop();
	CHECK(reader.next_kind() == parser_tape::entry_kind::token);
	CHECK(reader.next_offset() > fileentry);
	CHECK(reader.next_offset() < reader.consumed());
	reader.pop();
	CHECK(reader.next_kind() == parser_tape::entry_kind::end);
}

TEST_CASE("a writer whose stream fails mid-tape goes on to its end, and the stream shows the failure") {
	// a full disk while the tape of a scenery is recorded: the writer goes on to the end of the tape, and the loader sees the stream
	// failed and writes no cache
	failing_buffer buffer{3 * parser_tape::writer::spill_size};
	std::ostream output{&buffer};
	parser_tape::writer writer;
	writer.begin("a.scn", {});
	writer.spill(output);
	for (int index = 0; index < 300'000; ++index) {
		parser_tape::state state;
		state.line = static_cast<std::size_t>(index / 4);
		writer.token(std::format("{:.3f}", index * 7.25), "a.scn", state);
	}
	CHECK(writer.finish().empty());
	// the failure came mid-tape, and the failed stream took nothing after it
	CHECK(buffer.sent() > 3 * parser_tape::writer::spill_size);
	CHECK(buffer.sent() < writer.position());
	CHECK(output.fail());
}

TEST_CASE("a writer given a stream holds no more than a part of the tape, and the stream gets the bytes the tape would have") {
	// the tape of a scenery whose geometry comes from its text runs into gigabytes: recorded into memory it was held whole, and
	// grown by copying
	parser_tape::writer kept;
	parser_tape::writer spilled;
	std::ostringstream output;
	kept.begin("a.scn", {});
	spilled.begin("a.scn", {});
	spilled.spill(output);
	std::size_t mostheld{0};
	for (int index = 0; index < 300'000; ++index) {
		parser_tape::state state;
		state.line = static_cast<std::size_t>(index / 4);
		state.begin = index * 9;
		state.end = state.begin + 8;
		auto const token{std::format("{:.3f}", index * 7.25)};
		auto const file{index % 1000 < 500 ? "a.scn" : "b.inc"};
		kept.token(token, file, state);
		spilled.token(token, file, state);
		if (index % 5000 == 0) {
			kept.mark_include();
			spilled.mark_include();
			kept.side_effect(parser_tape::entry_kind::group_create);
			spilled.side_effect(parser_tape::entry_kind::group_create);
			kept.text("node 1 0 x");
			spilled.text("node 1 0 x");
		}
		REQUIRE(spilled.position() == kept.position());
		mostheld = std::max(mostheld, spilled.position() - static_cast<std::size_t>(output.tellp()));
	}
	CHECK(mostheld <= parser_tape::writer::spill_size + 64);
	CHECK(spilled.includes() == kept.includes());
	CHECK(spilled.files() == kept.files());
	CHECK(spilled.last_state() == kept.last_state());
	CHECK(spilled.entries() == kept.entries());
	auto const bytes{kept.finish()};
	REQUIRE(bytes.size() > 4 * parser_tape::writer::spill_size);
	CHECK(spilled.finish().empty());
	CHECK(spilled.position() == bytes.size());
	CHECK(output.str() == bytes);
}
