#include "stdafx.h"

#include "doctest.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <format>
#include <fstream>
#include <iostream>
#include <iterator>
#include <optional>
#include <sstream>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include "imgui/imgui.h"
#include "imgui/imgui_internal.h"
#include "tools/package/packagecommands.h"
#include "tools/package/packagedocument.h"
#include "tools/package/packagegui.h"
#include "tools/package/packageprefabs.h"
#include "tools/package/packagescript.h"
#include "tools/package/packagescriptshown.h"
#include "tools/package/packagescriptview.h"
#include "tools/package/packagetexts.h"
#include "world/worldsource.h"
#include "world/worldsourcechecks.h"
#include "world/worldsourceprefab.h"
#include "world/worldsourceprefabrecords.h"
#include "world/worldsourcerecord.h"

// the script of eu07-package (tools/package/packagescript.h): the faults found in the sceneries are told at their places, their
// proposals put them right, an edit gives what reading the whole text anew gives, and a file saved keeps what wasn't touched

namespace {

namespace fs = std::filesystem;
using package_tool::Script;
using package_tool::ScriptProblem;
using package_tool::Severity;

struct ScriptScratch {
	fs::path path;
	explicit ScriptScratch(std::string const &name) : path(fs::path{EU07_UNIT_TESTS_SCRATCH} / "package_script" / name) {
		fs::remove_all(path);
		fs::create_directories(path);
	}
	ScriptScratch(ScriptScratch const &) = delete;
	ScriptScratch &operator=(ScriptScratch const &) = delete;
	~ScriptScratch() {
		std::error_code error;
		fs::remove_all(path, error);
	}
};

std::string bytesOf(fs::path const &path) {
	std::ifstream file{path, std::ios::binary};
	return {std::istreambuf_iterator<char>{file}, std::istreambuf_iterator<char>{}};
}

void writeBytes(fs::path const &path, std::string_view const bytes) {
	fs::create_directories(path.parent_path());
	std::ofstream{path, std::ios::binary} << bytes;
}

Script scriptOf(std::string text) {
	world_source_checks::Register();
	Script script;
	script.SetText(std::move(text));
	script.CheckAll();
	return script;
}

std::string wordOf(Script const &script, ScriptProblem const &problem) {
	return script.Text().substr(problem.begin, problem.end - problem.begin);
}

std::string toldOf(Script const &script) {
	std::string all;
	for (auto const &problem : script.Problems())
		all += std::format("{}: {}\n", wordOf(script, problem), problem.message);
	return all;
}

// a fault: the text, the line and the words it is told at, a part of what is said, and the text with the proposal taken (empty for none)
struct Fault {
	std::string text;
	std::size_t line{1};
	std::string words;
	std::string says;
	std::string right;
	Severity severity{Severity::error};
};

std::string const next{"\nevent next multiple 0 none other endevent\n"};

} // namespace

TEST_CASE("the faults found in the sceneries are told at their places, and their proposals put them right") {
	std::vector<Fault> const faults{
	    // of linia053_wrzosy/tlk62104.ctr, in the lines 22 and 75
	    {"event a multiple 5 none b" + next, 1, "b", "\"endevent\" is missing", "event a multiple 5 none b endevent" + next},
	    {"event t:event2 multiple 0 none a b //note\n" + next, 1, "b", "\"endevent\" is missing", "event t:event2 multiple 0 none a b endevent //note\n" + next},
	    // l053_wieczor_events.ctr:1190, 10-posers.scm:64
	    {"event a multiple 5 none b endevent/" + next, 1, "endevent/", "should be \"endevent\"", "event a multiple 5 none b endevent" + next},
	    {"node -1 0 none model 1 2 3 0 posers/a.t3d none endmodel'\nnode -1 0 none model 1 2 3 0 posers/b.t3d none endmodel\n", 1, "endmodel'", "should be \"endmodel\"",
	     "node -1 0 none model 1 2 3 0 posers/a.t3d none endmodel\nnode -1 0 none model 1 2 3 0 posers/b.t3d none endmodel\n"},
	    // nastawnia_podg_rudy_zamknieta.inc:9
	    {"node -1 0 none model 1 2 3 0 a.t3d none end\nrotate 0 0 0\nendorigin\n", 1, "end", "ends with \"endmodel\"", "node -1 0 none model 1 2 3 0 a.t3d none endmodel\nrotate 0 0 0\nendorigin\n"},
	    // l053_posers_debicawschod.scm:35
	    {"event pas1_1visible 0 peron1_1 0 endevent\n", 1, "pas1_1visible 0", "a space is missing before \"visible\"", "event pas1_1 visible 0 peron1_1 0 endevent\n"},
	    {"event a multipel 0 none b endevent\n", 1, "multipel", "maybe \"multiple\"", "event a multiple 0 none b endevent\n"},
	    // wskaznik_zejscia_z_toru.inc:4
	    {"origin 1 2 3\nrotate\nendorigin\n", 2, "rotate", "three numbers", "origin 1 2 3\nrotate 0 0 0\nendorigin\n"},
	    // slup_b2_on_tl.inc:10, baltyk_euro2012.scn:1
	    {"*/\nrotate 0 0 0\n", 1, "*/", "no /* opened", "\nrotate 0 0 0\n"},
	    {"/$n Name\nrotate 0 0 0\n", 1, "/$n Name", "begins with //$", "//$n Name\nrotate 0 0 0\n"},
	    // macierzewo_reszta.scm:1
	    {"5.99785 -15370.2 0 kolejowe/skrajnik.t3d metal/metal1 endmodel\nrotate 0 0 0\n", 1, "5.99785 -15370.2 0 kolejowe/skrajnik.t3d metal/metal1 endmodel", "without its beginning", ""},
	    // pkp/wskazniki/w7.inc:12
	    {"node 750 0 none (p1) 0.0 0.0 0.0 0.0 pkp/w7.t3d pkp/w7 endmodel\n", 1, "(p1)", "probably \"model\"", "node 750 0 none model (p1) 0.0 0.0 0.0 0.0 pkp/w7.t3d pkp/w7 endmodel\n"},
	    // wiejskie/pole2.inc:20
	    {"node -1 0 none triangles grass\n0 0 0 0 1 0 0 0 end\n1 0 0 0 1 0 0 0\n1 0 1 0 1 0 0 0\nendtri\n", 3, "0", "\"end\" is missing after this vertex",
	     "node -1 0 none triangles grass\n0 0 0 0 1 0 0 0 end\n1 0 0 0 1 0 0 0 end\n1 0 1 0 1 0 0 0\nendtri\n"},
	    {"node -1 0 none triangles (p1)\n0 0 0 0 1 0 0 0 end\n1 0 0 0 1 0 0 0\n1 0 1 0 1 0 0 0\nendtri\n", 3, "0", "\"end\" is missing after this vertex",
	     "node -1 0 none triangles (p1)\n0 0 0 0 1 0 0 0 end\n1 0 0 0 1 0 0 0 end\n1 0 1 0 1 0 0 0\nendtri\n"},
	    // skp_retro_events.ctr:270
	    {"node -1 0 su46 eventlauncher 1.0 1.0 1.0 -1 none 742 su46 su46 endevent\n", 1, "endevent", "ends with \"end\"", "node -1 0 su46 eventlauncher 1.0 1.0 1.0 -1 none 742 su46 su46 end\n", Severity::warning},
	    // events_lotos.ctr:2095; events_turkol.ctr:2550, where nobody knows the number meant
	    {"node -1 0 ev eventlauncher 2017.6 5.0 6785.5 10 none dist dist end\n", 1, "dist", "a number belongs here", "node -1 0 ev eventlauncher 2017.6 5.0 6785.5 10 none 0 dist end\n", Severity::warning},
	    {"event g23 sound 1 1 g23 1 endevent\n", 1, "g23", "a number belongs here", "", Severity::warning},
	    // sbl3pczyw18.inc:13
	    {"node -1 0 none model 1 2 3 0 pkp/w18.t3d none sem/slupy endmodel\n", 1, "sem/slupy", "passes over", "node -1 0 none model 1 2 3 0 pkp/w18.t3d none endmodel\n", Severity::warning},
	    // lampa_parkowa01.inc:9
	    {"node -1 0 none model 1 2 3 0 a.t3d none lights 3.7.75 endmodel\n", 1, "3.7.75", "as 3.7", "node -1 0 none model 1 2 3 0 a.t3d none lights 3.7 endmodel\n", Severity::warning},
	    // _b10m11m_2s2d_4r60eeg5_spr.inc:4
	    {"// zawieraj\xC2\xB9" "cego\nrotate 0 0 0\n", 1, "\xC2\xB9", "broken Polish letter", "// zawieraj\xC4\x85" "cego\nrotate 0 0 0\n", Severity::note},
	    // v2_dekoracje.scm:326
	    {"trainset none none 0 0\nendtrainset\nendtrainset\n", 3, "endtrainset", "no trainset is open", "trainset none none 0 0\nendtrainset\n\n", Severity::warning},
	    // the words a record had before it was one, which its comment keeps
	    {"/* words of the statement which the game reads as others, written in its record as it reads them: dist (read as 0) */ node -1 0 ev eventlauncher 0 0 0 10 none 0 dist end\n", 1, "dist (read as 0)",
	     "written before: dist = 0", "", Severity::note},
	    // nastawniaje.inc:14, trakcja.scm:1
	    {"node -1 0 none model 1 2 3 0 a.t3d b none endmodel\n", 1, "none", "passes over", "node -1 0 none model 1 2 3 0 a.t3d b endmodel\n", Severity::note},
	    {"event a multiple 0 none b endevent\n/* never closed\nevent c multiple 0 none d endevent\n", 2, "/*", "never closed", ""},
	    {"node -1 0\nevent a multiple 0 none b endevent\n", 1, "0", "cut short", ""}};
	for (auto const &[text, line, words, says, right, severity] : faults) {
		CAPTURE(text);
		auto script{scriptOf(text)};
		auto const problems{script.Problems()};
		CAPTURE(toldOf(script));
		CHECK(problems.size() == 1);
		if (problems.empty())
			continue;
		auto const &problem{problems.front()};
		CHECK(problem.severity == severity);
		CHECK(script.LineOf(problem.begin) + 1 == line);
		CHECK(wordOf(script, problem) == words);
		CHECK(problem.message.find(says) != std::string::npos);
		CHECK(problem.fix.has_value() == (false == right.empty()));
		if (false == problem.fix.has_value())
			continue;
		script.Replace(problem.fix->begin, problem.fix->end, problem.fix->text);
		CHECK(script.Text() == right);
		script.CheckAll();
		CHECK(toldOf(script) == "");
	}
}

TEST_CASE("a script without faults has no problems, whatever its layout") {
	std::string const text{"// the start\nFirstInit\nconfig hiddenevents 1 endconfig\n"
	                       "event a multiple 0 none b c\n else d condition memcompare * 1 *\nendevent event b updatevalues 1.50 cell \"two words\" 1 2 endevent // glued\n"
	                       "node -1 0 cell memcell 0 0 0 t 1 2 none endmemcell// note\n/* a block\nevent x\n*/\n"
	                       "node -1 0 go eventlauncher 0 0 0 -1 none 1800 a a condition memcompare t * * end\n"
	                       "node -1 0 on eventlauncher 0 0 0 10 none 0 a end\n"
	                       "origin 1 2 3\ninclude pkp/w5.inc 1 2 3 0 end\nendorigin\nrotate 0 0 0\n"
	                       "heightmap_terrain l204 endheightmap_terrain\n"};
	auto const script{scriptOf(text)};
	CHECK(toldOf(script) == "");
	// the parts cover the text, one after another
	std::size_t at{0};
	for (auto const &part : script.Parts()) {
		CHECK(part.begin == at);
		at = part.end;
	}
	CHECK(at == text.size());
}

TEST_CASE("an edit of the script gives what reading its text anew gives") {
	std::string base;
	for (auto number = 0; number < 60; ++number)
		base += std::format("event e{0} multiple {0} none e{1} e{2} endevent\nnode -1 0 c{0} memcell 0 {0} 0 t 1 2 none endmemcell // cell {0}\nrotate 0 {0} 0\n", number, number + 1, number + 2);
	auto script{scriptOf(base)};
	std::array<std::string_view, 16> const pieces{" ", "\n", "x", "endevent", " endevent ", "event ", "\nevent n multiple 0 none m endevent\n", "/*", "*/", "//", "\"", "node -1 0 q ", "end", "0", ";", "rotate"};
	// a sequence of numbers all over the range, the same in each run
	std::uint32_t number{20261223};
	auto const upTo{[&number](std::size_t const most) {
		number = number * 1664525u + 1013904223u;
		return static_cast<std::size_t>(number >> 8u) % (most + 1);
	}};
	for (auto step = 0; step < 1500; ++step) {
		auto text{script.Text()};
		auto const begin{upTo(text.size())};
		auto const length{step % 3 == 0 ? 0 : std::min(upTo(12), text.size() - begin)};
		text.replace(begin, length, step % 3 == 1 ? std::string_view{} : pieces[upTo(pieces.size() - 1)]);
		script.Edit(text);
		CAPTURE(step);
		REQUIRE(script.Text() == text);
		Script anew;
		anew.SetText(text);
		REQUIRE(script.Parts().size() == anew.Parts().size());
		std::string differs{script.Lines() == anew.Lines() ? "" : "the lines"};
		for (std::size_t index = 0; index < anew.Parts().size(); ++index) {
			auto const &one{script.Parts()[index]};
			auto const &other{anew.Parts()[index]};
			if (one.begin != other.begin || one.end != other.end || one.shape != other.shape || one.words.size() != other.words.size() || one.type != other.type)
				differs += std::format("part {} at {}..{} shape {}, anew {}..{} shape {}: {}\n", index, one.begin, one.end, static_cast<int>(one.shape), other.begin, other.end, static_cast<int>(other.shape), text.substr(other.begin, 200));
		}
		for (std::size_t line = 0; line < std::min(anew.Lines(), script.Lines()); ++line)
			differs += script.LineStart(line) == anew.LineStart(line) ? "" : "a line";
		REQUIRE(differs == "");
		// back to a text which reads well now and then, as the pieces break it more and more
		if (step % 40 == 39)
			script.Edit(base);
	}
	script.Edit(base);
	script.CheckAll();
	CHECK(toldOf(script) == "");
}

TEST_CASE("the words of a script are told apart by their places") {
	auto const script{scriptOf("trainset rozklad start 0 0\nnode -1 0 EP07-424 dynamic PKP\\303E 303E-424 303E 0 headdriver 3 0 enddynamic\nnode -1 0 w dynamic a b c 0 nobody 3 0 enddynamic\nendtrainset\nevent (p1)_a multiple 1.5 none b endevent\ntime 10:30 06:30 19:00 endtime\n")};
	using enum package_tool::WordClass;
	std::vector<std::vector<package_tool::WordClass>> const expected{
	    {keyword, file, name, number, number, keyword, number, number, name, type, file, file, file, number, attribute, number, number, keyword, keyword, number, number, name, type, file, file, file, number, other, number, number, keyword, keyword},
	    {keyword, parameter, type, number, other, other, keyword},
	    {keyword, number, number, number, keyword}};
	REQUIRE(script.Parts().size() >= expected.size());
	for (std::size_t index = 0; index < expected.size(); ++index) {
		auto const &part{script.Parts()[index]};
		package_tool::WordClasses classes{script, part};
		std::vector<package_tool::WordClass> found;
		for (std::size_t word = 0; word < part.words.size(); ++word)
			found.push_back(classes.Of(word));
		CAPTURE(index);
		CHECK((found == expected[index]));
	}
}

TEST_CASE("the parameters of a template are named by where they stand in it") {
	auto const names{package_tool::ParameterNames("origin (p2) (p3) (p4)\nrotate 0 (p5) 0\nnode 300 0 (p1)_a model 0 0 0 (p7) a.t3d (p8) endmodel\nevent (p1)_b multiple (p9) none c endevent\n")};
	REQUIRE(names.size() == 9);
	CHECK(names[0] == package_tool::Text("name"));
	CHECK(names[1] == package_tool::Text("place x"));
	CHECK(names[4] == package_tool::Text("turned by"));
	CHECK(names[5].empty());
	CHECK(names[7] == package_tool::Text("texture"));
	CHECK(names[8] == package_tool::Text("delay"));
}

TEST_CASE("only what an edit touches is checked again") {
	std::string text;
	for (auto number = 0; number < 200; ++number)
		text += std::format("event e{} multiple 0 none other endevent\n", number);
	auto script{scriptOf(text)};
	auto const place{text.find("e100 ")};
	script.Replace(place, place + 4, "changed");
	CHECK(std::ranges::count(script.Parts(), false, &package_tool::ScriptPart::checked) == 1);
	CHECK_FALSE(script.Parts()[script.PartAt(place)].checked);
}

TEST_CASE("the lines of a text which weren't touched keep their line ends") {
	std::string const original{"one\r\ntwo\nthree\r\nfour\r\n"};
	CHECK(package_tool::WithLineEndsOf(original, "one\ntwo\nthree\nfour\n") == original);
	CHECK(package_tool::WithLineEndsOf(original, "one\nnew\ntwo\nthree\nfour\nlast") == "one\r\nnew\r\ntwo\nthree\r\nfour\r\nlast");
	CHECK(package_tool::WithLineEndsOf("a\nb\n", "a\nc\nb\n") == "a\nc\nb\n");
	// lines alike with ends of either kind, away from the edit
	CHECK(package_tool::WithLineEndsOf("\r\n\none\n\n\r\ntwo\r\n\n", "\n\nother\n\n\ntwo\n\n") == "\r\n\nother\n\n\r\ntwo\r\n\n");
}

TEST_CASE("a text file is only viewed, and converted into the file the game looks for") {
	ScriptScratch const folder{"text"};
	auto const path{folder.path / "scenery" / "map" / "events.ctr"};
	// Windows-1250, a line end of its own on one line, and an entry the game doesn't read
	std::string const before{"// \xb3" "adunek\r\nevent a multiple 0 none b endevent\r\nevent  b  nosuch 1.50 none c endevent // as written\nevent c multiple 0 none a endevent\r\n"};
	writeBytes(path, before);
	package_tool::Document document;
	REQUIRE(document.Open(path) == "");
	CHECK(document.HoldsScript());
	CHECK_FALSE(document.ScriptIsStored());
	CHECK(document.ReadOnly() != "");
	CHECK(document.EditScript("event a multiple 0 none c endevent\n") != "");
	CHECK(document.ScriptText().starts_with("// \xC5\x82" "adunek\n"));

	fs::path stored;
	REQUIRE(package_tool::ConvertTextFile(path, stored) == "");
	CHECK(stored == folder.path / "scenery" / "source" / "files" / "map" / "events.ctr.eu07");
	CHECK(bytesOf(path) == before);
	package_tool::Document converted;
	REQUIRE(converted.Open(stored) == "");
	CHECK(converted.ReadOnly() == "");
	CHECK(converted.ScriptIsStored());
	// its name is the one the scenarios include it by, and its text the same but for the spelling the records have
	CHECK(converted.Nodes().back().label == "map/events.ctr");
	CHECK(converted.ScriptText() == "// \xC5\x82" "adunek\nevent a multiple 0 none b endevent\nevent  b  nosuch 1.50 none c endevent // as written\nevent c multiple 0 none a endevent\n");
	// the one there is replaced, each time with a copy of its own
	auto const first{bytesOf(stored)};
	writeBytes(path, "event other multiple 0 none a endevent\n");
	REQUIRE(package_tool::ConvertTextFile(path, stored) == "");
	CHECK(bytesOf(stored) != first);
	CHECK(bytesOf(fs::path{stored.native() + fs::path{".bak"}.native()}) == first);
	auto const second{bytesOf(stored)};
	writeBytes(path, "event third multiple 0 none a endevent\n");
	REQUIRE(package_tool::ConvertTextFile(path, stored) == "");
	CHECK(bytesOf(fs::path{stored.native() + fs::path{".bak2"}.native()}) == second);
	CHECK(bytesOf(fs::path{stored.native() + fs::path{".bak"}.native()}) == first);
	// not the files the game converts with their scenery, nor one outside a scenery
	writeBytes(folder.path / "alone.ctr", before);
	CHECK(package_tool::ConvertTextFile(folder.path / "alone.ctr", stored) != "");
	writeBytes(folder.path / "scenery" / "one.scn", "include map/events.ctr end\n");
	writeBytes(folder.path / "scenery" / "tpl.inc", "rotate 0 0 0\n");
	CHECK(package_tool::ConvertTextFile(folder.path / "scenery" / "one.scn", stored) != "");
	CHECK(package_tool::ConvertTextFile(folder.path / "scenery" / "tpl.inc", stored) != "");
	CHECK_FALSE(fs::exists(folder.path / "scenery" / "source" / "files" / "one.scn.eu07"));
}

TEST_CASE("a stored file edited as a script keeps records, and no new text goes into it") {
	ScriptScratch const folder{"stored"};
	world_source_checks::Register();
	// one entry which was text before: a fault of the data, which the conversion kept as it was
	std::string const text{"// the events\nevent a multiple 0 none b endevent\nevent old nosuch 0 none c endevent\nevent b multiple 1.5 none c endevent // of b\n\nnode -1 0 cell memcell 0 0 0 t 1 2 none endmemcell\n"};
	auto const path{folder.path / "source" / "files" / "map" / "events.ctr.eu07"};
	world_source::write_counts counts;
	fs::create_directories(path.parent_path());
	REQUIRE(world_source::StoreFile(path.string(), "map/events.ctr", text, counts, world_source::StoredRecords::made) == "");
	package_tool::Document document;
	REQUIRE(document.Open(path) == "");
	REQUIRE(document.ReadOnly() == "");
	CHECK(document.HoldsScript());
	CHECK(document.ScriptIsStored());
	CHECK(document.ScriptText() == text);
	REQUIRE(document.EditScript(text) == "");
	CHECK_FALSE(document.Dirty());

	// a new entry the game doesn't read holds the save up, and nothing is written; one which was there doesn't
	auto edited{text};
	edited.insert(edited.find("event b"), "event new multiple 0 none a endevent\nevent broken nosuch 0 none a endevent\n");
	REQUIRE(document.EditScript(edited) == "");
	CHECK(document.NewTexts() == std::vector<std::string>{"event broken nosuch 0 none a endevent"});
	CHECK(document.WasText("event old nosuch 0 none c endevent"));
	CHECK_FALSE(document.WasText("event broken nosuch 0 none a endevent"));
	auto const bytes{bytesOf(path)};
	CHECK(document.Save() != "");
	CHECK(bytesOf(path) == bytes);
	CHECK(document.Dirty());
	CHECK(document.ScriptText() == edited);
	// so does a change of the one which was text, to another which is
	auto changed{text};
	changed.replace(changed.find("nosuch"), 6, "nosuch2");
	REQUIRE(document.EditScript(changed) == "");
	CHECK(document.NewTexts().size() == 1);

	// put right it is saved; the entries which weren't touched are the pieces they were
	edited.replace(edited.find("broken nosuch"), 13, "broken multiple");
	REQUIRE(document.EditScript(edited) == "");
	CHECK(document.NewTexts().empty());
	REQUIRE(document.Save() == "");
	CHECK(document.ScriptText() == edited);
	std::string name;
	std::string saved;
	auto records{world_source::StoredRecords::none};
	REQUIRE(world_source::UnpackStoredFile(bytesOf(path), name, saved, &records) == "");
	CHECK(records == world_source::StoredRecords::made);
	CHECK(saved == edited);
	using enum world_source_record::TextEnd;
	auto const before{world_source_record::RecordPieces(text, "map/events.ctr", file, world_source_record::TextStart::file)};
	auto const now{world_source_record::RecordPieces(edited, "map/events.ctr", file, world_source_record::TextStart::file)};
	static_cast<void>(world_source_record::TakeCensus());
	for (auto const &piece : before)
		CHECK((false == piece.record.has_value() || std::ranges::find(now, piece) != now.end()));
	CHECK(std::ranges::count_if(now, [](world_source_record::Piece const &piece) { return piece.record.has_value(); }) == 5);

	// a keyword mistyped makes a comment of the statement in the pieces: it is told as well, where it wasn't there before
	for (std::string const wrong : {"evnet x multiple 0 none b endevent", "x"}) {
		CAPTURE(wrong);
		REQUIRE(document.EditScript(edited + wrong + "\n") == "");
		CHECK(document.NewTexts() == std::vector<std::string>{wrong});
		CHECK(document.Save() != "");
	}
	// an include stays the text the format has for it in a stored file
	REQUIRE(document.EditScript(edited + "include tpl/a.inc 1 2 end\n") == "");
	CHECK(document.NewTexts().empty());
}

TEST_CASE("a map is shown with its long lists folded and its tracks point by point, and given back as it was") {
	world_source_checks::Register();
	std::string const triangle{"node -1 0 none triangles grass 0 0 0 0 1 0 0 0 end 1 0 0 0 1 0 1 0 end 1 0 1 0 1 0 1 1 endtri\n"};
	std::string const track{"node -1 0 t1 track normal 100 1.435 0.15 25 20 0 flat vis rail 4 bed 0.2 2.75 2.5 1 0 2 0 0 0 0 0 0 0 3 0 4 0 0 event2 e endtrack\n"};
	std::string const span{"node -1 0 none traction sec 3500 4500 0.01 Cu 3 1 1 5 2 3 5 4 1 7 2 3 7 4 -0.4 4 3 0.04 vis endtraction\n"};
	std::vector<package_tool::ScriptRun> const runs{{"one", "rotate 0 0 0\n// of the map\n" + track + triangle + triangle + triangle + triangle + span}, {"two", "rotate 0 90 0\n" + triangle + "// a note\nevent a multiple 0 none b endevent\n"}};
	package_tool::ShownScript shown;
	Script script;
	script.SetText(shown.Show(runs));
	CAPTURE(script.Text());
	// what is folded isn't there, the points of the track are on lines of their own
	CHECK(script.Text().find("triangles grass") == std::string::npos);
	CHECK(script.Text().find("\n1 0 2 0\n0 0 0\n0 0 0\n3 0 4 0\n0\nevent2 e\nendtrack") != std::string::npos);
	CHECK(script.Text().find("\n1 5 2\n3 5 4\n1 7 2\n3 7 4\n") != std::string::npos);
	script.CheckAll();
	CHECK(toldOf(script) == "");
	auto const written{shown.Written(script)};
	REQUIRE(written.size() == 2);
	CHECK(written[0] == runs[0].text);
	CHECK(written[1] == runs[1].text);

	// a place of what is written and of what is shown stand for each other
	auto const placeOf{[&shown, &script](std::size_t const run, std::size_t const offset) { return shown.ShownAt(script, {run, offset}); }};
	auto const eventAt{runs[1].text.find("event a")};
	REQUIRE(placeOf(1, eventAt + 3).has_value());
	CHECK(script.Text().substr(*placeOf(1, eventAt + 3)).starts_with("event a"));
	CHECK(script.Text().substr(placeOf(0, runs[0].text.find("track normal")).value_or(0)).starts_with("node -1 0 t1 track normal"));
	CHECK(shown.MarkAt(script.Text(), placeOf(0, runs[0].text.find("grass")).value_or(0)).has_value());
	auto const back{shown.WrittenAt(script, script.Text().find("event2 e"))};
	REQUIRE(back.has_value());
	CHECK(back->run == 0);
	CHECK(back->offset == runs[0].text.find("node -1 0 t1"));

	// the group opened to its statements, and one of them to its lines
	for (auto opened = 0; opened < 2; ++opened) {
		auto const headingEnd{script.Text().find("*/") + 2};
		auto const place{script.Text().find("/*\x01", headingEnd)};
		auto const mark{shown.MarkAt(script.Text(), place)};
		REQUIRE(mark.has_value());
		auto const size{mark->second};
		script.Replace(place, place + size, shown.Opened(*mark->first));
		auto const again{shown.Written(script)};
		REQUIRE(again.size() == 2);
		CHECK(again[0] == runs[0].text);
	}
	CHECK(script.Text().find("triangles grass\n0 0 0 0 1 0 0 0 end\n1 0 0") != std::string::npos);
	// an edit changes its statement alone
	auto const place{script.Text().find("event2 e")};
	script.Replace(place, place + 8, "event2 other");
	auto expected{runs[0].text};
	auto changed{track};
	changed.replace(changed.find("event2 e"), 8, "event2 other");
	auto const now{shown.Written(script)};
	std::array<std::vector<std::string>, 2> words;
	for (auto const &[text, list] : {std::pair{now[0], &words[0]}, std::pair{expected.replace(expected.find(track), track.size(), changed), &words[1]}}) {
		Script each;
		each.SetText(text);
		for (auto const &part : each.Parts()) {
			for (std::size_t word = 0; word < part.words.size(); ++word)
				list->emplace_back(each.Word(part, word));
		}
	}
	CHECK(words[0] == words[1]);
	CHECK(now[1] == runs[1].text);

	// a mark or a heading can't be broken
	auto const &text{script.Text()};
	auto const heading{text.find("/*\x01")};
	auto const breaks{[&script, &shown](std::size_t const begin, std::size_t const size, std::string const &inserted) {
		package_tool::ScriptChange const change{begin, script.Text().substr(begin, size), inserted};
		auto after{script.Text()};
		after.replace(begin, size, inserted);
		return false == shown.KeepsMarks(after, change);
	}};
	CHECK(breaks(heading + 5, 0, "x"));
	CHECK(breaks(heading, 2, ""));
	CHECK(breaks(heading, text.find('\n', heading) - heading, ""));
	CHECK_FALSE(breaks(text.find("event2"), 6, "event1"));
	auto const fold{text.rfind("/*\x01")};
	CHECK_FALSE(breaks(fold, shown.MarkAt(text, fold)->second, ""));
	CHECK(breaks(fold + 3, 4, ""));
}

TEST_CASE("the lines of a script are numbered as the file has them, whatever is folded or laid out") {
	std::string const triangle{"node -1 0 none triangles grass 0 0 0 0 1 0 0 0 end 1 0 0 0 1 0 1 0 end\n1 0 1 0 1 0 1 1 endtri\n"};
	std::string const text{"// first\nnode -1 0 t1 track normal 100 1.435 0.15 25 20 0 flat vis\nrail 4 bed 0.2 2.75 2.5\n1 0 2 0 0 0 0 0 0 0 3 0 4 0 0\nevent2 e\nendtrack\n" + triangle + triangle + triangle +
	                       "event broken multipel 0 none b endevent\n"};
	auto const lineOf{[](std::string_view const where, std::size_t const place) { return static_cast<std::size_t>(std::ranges::count(where.substr(0, place), '\n')) + 1; }};
	package_tool::ShownScript shown;
	Script script;
	script.SetText(shown.Show({{{}, text}}, true));
	auto const lines{shown.FileLines(script)};
	REQUIRE(lines.size() == script.Lines());
	CHECK(lines[script.LineOf(script.Text().find("event broken"))] == lineOf(text, text.find("event broken")));
	CHECK(lines[script.LineOf(script.Text().find("1 0 2 0"))] == 4);
	// the lines only the view has: the second point of the track
	CHECK(lines[script.LineOf(script.Text().find("3 0 4 0"))] == 0);
	CHECK(lines[script.LineOf(script.Text().find("event2 e"))] == 5);
	CHECK(lines[script.LineOf(script.Text().find("endtrack"))] == 6);

	// the fragments of a region, as the text of its file has them: a line of the mark ahead of each
	std::vector<package_tool::ScriptRun> const runs{{"one", "rotate 0 0 0\n" + text}, {"two", "event last multiple 0 none b endevent\n"}};
	auto const whole{"//$x 1 a.scm\n" + runs[0].text + "//$x 2 b.scm\n" + runs[1].text};
	script.SetText(shown.Show(runs));
	auto const ofRegion{shown.FileLines(script)};
	REQUIRE(ofRegion.size() == script.Lines());
	for (auto const *const name : {"// first", "event broken", "event last", "endtrack"})
		CHECK(ofRegion[script.LineOf(script.Text().find(name))] == lineOf(whole, whole.find(name)));
}

TEST_CASE("a search and a line gone to open what they are folded in, and a search doesn't find the words of the window") {
	std::string const triangle{"node -1 0 none triangles grass 0 0 0 0 1 0 0 0 end 1 0 0 0 1 0 1 0 end 1 0 1 0 1 0 1 1 endtri\n"};
	auto const odd{std::string{triangle}.replace(triangle.find("1 1 endtri"), 3, "0.75 1")};
	std::string const text{"event a multiple 0 none b endevent\n" + triangle + odd + triangle + "event c multiple 0 none b endevent\n"};
	package_tool::ScriptView view;
	view.SetRuns({{"heading", text}});
	auto const folded{view.Written()};
	CHECK(folded.find("0.75") == std::string::npos);
	for (auto const *const word : {"points", "objects", "heading"}) {
		view.Search(word);
		view.FindNext(false);
		CHECK(view.Written() == folded);
	}
	view.Search("0.75");
	view.FindNext(false);
	CHECK(view.Written().find("0.75") != std::string::npos);
	CHECK(view.WrittenRuns() == std::vector{text});

	view.SetRuns({{"heading", text}});
	// the mark of the fragment is the first line, the third triangles the fifth
	view.GoToLine(4);
	CHECK(view.Written().find("0.75") != std::string::npos);
	CHECK(view.WrittenRuns() == std::vector{text});
}

TEST_CASE("an edit of a map in the script leaves the other lines of its run and the other runs as they were") {
	ScriptScratch const folder{"map"};
	world_source_checks::Register();
	world_source::package package;
	package.file = "map/map.scm";
	package.stands_for = "include map/map.scm end\n";
	std::string const run{"rotate 0 0 0\n// one\r\n\r\n//$r include map/other.scm end\nevent a multiple 0 none b endevent\r\n\n// two\r\nevent b multiple 0 none a endevent\n"};
	package.runs.emplace_back(0, run, false, "scenery/map/map.scm");
	package.runs.emplace_back(0, "// three\r\nevent c multiple 0 none a endevent\n", false, "scenery/map/map.scm");
	auto const path{folder.path / "source" / "map" / "map.0a0b0c0d.eu07"};
	REQUIRE(world_source::write(path.string(), package).empty());
	package_tool::Document document;
	REQUIRE(document.Open(path / "package.eu07") == "");
	auto const runs{document.RegionScript(0)};
	REQUIRE(runs.size() == 2);
	package_tool::ShownScript shown;
	Script script;
	script.SetText(shown.Show(runs));
	REQUIRE(document.EditRegionScript(0, shown.Written(script)) == "");
	CHECK_FALSE(document.Dirty());
	auto const place{script.Text().find("multiple 0 none b")};
	script.Replace(place, place + 10, "multiple 7");
	REQUIRE(document.EditRegionScript(0, shown.Written(script)) == "");
	REQUIRE(document.Save() == "");
	world_source::package read;
	REQUIRE(world_source::ReadPackage(path.string(), read).empty());
	REQUIRE(read.runs.size() == 2);
	auto expected{run};
	expected.replace(expected.find("multiple 0 none b"), 10, "multiple 7");
	CHECK(read.runs[0].text == expected);
	CHECK(read.runs[1].text == package.runs[1].text);
}

TEST_CASE("the checker of the command line names each fault with its file, line and column") {
	ScriptScratch const folder{"check"};
	writeBytes(folder.path / "good.ctr", "event a multiple 0 none b endevent\n");
	writeBytes(folder.path / "maps" / "bad.scm", "rotate 0 0 0\r\n  event a multipel 0 none b endevent\r\n");
	writeBytes(folder.path / "maps" / "notes.txt", "event a multipel 0 none b endevent\n");
	auto const report{package_tool::CheckScripts(folder.path)};
	CHECK(report.files == 2);
	CHECK(report.errors == 1);
	CHECK(report.text.find("bad.scm:2:11: error: the game doesn't know the type of event \"multipel\"") != std::string::npos);
	CHECK(package_tool::CheckScripts(folder.path / "good.ctr").errors == 0);
	// a stored file by the text it stands for
	auto const stored{folder.path / "source" / "files" / "bad.ctr.eu07"};
	fs::create_directories(stored.parent_path());
	world_source::write_counts counts;
	REQUIRE(world_source::StoreFile(stored.string(), "bad.ctr", "// one\n\nevent a multiple 0 none b\n c endevent\nevent a multipel 0 none b endevent\n", counts, world_source::StoredRecords::made) == "");
	CHECK(package_tool::CheckScripts(stored).text.find("bad.ctr.eu07:5:9: error:") != std::string::npos);
	// a file which can't be read isn't one without errors
	auto bytes{bytesOf(stored)};
	writeBytes(folder.path / "source" / "files" / "cut.ctr.eu07", std::string_view{bytes}.substr(0, bytes.size() / 2));
	writeBytes(folder.path / "none.eu07", "no file of the binary form");
	for (auto const *const name : {"source/files/cut.ctr.eu07", "none.eu07"}) {
		CAPTURE(name);
		std::ostringstream out;
		std::ostringstream errors;
		CHECK(package_tool::RunCommand({"check", (folder.path / name).string()}, {}, out, errors) == 1);
		CHECK(out.str().find("can't be read") != std::string::npos);
	}
	CHECK(package_tool::RunCommand({"check", (folder.path / "good.ctr").string()}, {}, std::cout, std::cerr) == 0);
}

namespace {

std::string &clipboard() {
	static std::string text;
	return text;
}

struct TypedWindow {
	package_tool::Window window;

	TypedWindow() {
		ImGui::CreateContext();
		auto &io{ImGui::GetIO()};
		io.IniFilename = nullptr;
		io.DisplaySize = ImVec2{1600.f, 1000.f};
		io.DeltaTime = 1.f / 60.f;
		// the keys as written here on macOS too, where ImGui swaps Ctrl and Cmd
		io.ConfigMacOSXBehaviors = false;
		unsigned char *pixels{nullptr};
		auto width{0};
		auto height{0};
		io.Fonts->GetTexDataAsRGBA32(&pixels, &width, &height);
		// not the clipboard of the system
		ImGui::GetPlatformIO().Platform_SetClipboardTextFn = [](ImGuiContext *, char const *text) { clipboard() = text; };
		ImGui::GetPlatformIO().Platform_GetClipboardTextFn = [](ImGuiContext *) { return clipboard().c_str(); };
	}
	~TypedWindow() { ImGui::DestroyContext(); }
	TypedWindow(TypedWindow const &) = delete;
	TypedWindow &operator=(TypedWindow const &) = delete;

	void Frames(int const count = 4) {
		for (auto frame = 0; frame < count; ++frame) {
			ImGui::NewFrame();
			window.Draw();
			ImGui::Render();
		}
	}
	void Type(std::string const &text) {
		ImGui::GetIO().AddInputCharactersUTF8(text.c_str());
		Frames();
	}
	void Key(ImGuiKey const key, std::initializer_list<ImGuiKey> const with = {}) {
		auto &io{ImGui::GetIO()};
		for (auto const each : with)
			io.AddKeyEvent(each, true);
		io.AddKeyEvent(key, true);
		Frames(2);
		io.AddKeyEvent(key, false);
		for (auto const each : with)
			io.AddKeyEvent(each, false);
		Frames(2);
	}
};

} // namespace

namespace {

// a stored file of the text, as the game's converter writes it
void storeEvents(fs::path const &path, std::string_view const text) {
	world_source_checks::Register();
	fs::create_directories(path.parent_path());
	world_source::write_counts counts;
	REQUIRE(world_source::StoreFile(path.string(), "events.ctr", text, counts, world_source::StoredRecords::made) == "");
}

} // namespace

TEST_CASE("the script is typed in, copied, undone, put right by its proposals and saved") {
	ScriptScratch const folder{"typed"};
	auto const path{folder.path / "events.ctr.eu07"};
	std::string const shown{"event a multiple 0 none b endevent\nevent b multipel 0 none a endevent\nevent c multiple 0 none a endevent\n"};
	storeEvents(path, shown);
	auto const before{bytesOf(path)};
	TypedWindow typed;
	auto &window{typed.window};
	window.Open(path);
	REQUIRE(window.HasDocument());
	auto &script{window.TextScript()};
	typed.Frames();
	CHECK(script.Written() == shown);
	script.GoTo(shown.size(), shown.size());
	typed.Frames();
	// Polish letters, and a line more
	std::string const comment{"// \xC5\x82" "ad\xC5\xBC" "a"};
	typed.Type(comment);
	typed.Key(ImGuiKey_Enter);
	typed.Type("event d multiple 0 none a endevent");
	auto const written{shown + comment + "\nevent d multiple 0 none a endevent"};
	CHECK(script.Written() == written);
	// undone and done again, step by step
	typed.Key(ImGuiKey_Z, {ImGuiMod_Ctrl});
	typed.Key(ImGuiKey_Z, {ImGuiMod_Ctrl});
	typed.Key(ImGuiKey_Z, {ImGuiMod_Ctrl});
	CHECK(script.Written() == shown);
	typed.Key(ImGuiKey_Y, {ImGuiMod_Ctrl});
	CHECK(script.Written() == shown + comment);
	typed.Key(ImGuiKey_Z, {ImGuiMod_Ctrl, ImGuiMod_Shift});
	CHECK(script.Written().size() > (shown + comment).size());
	typed.Key(ImGuiKey_Y, {ImGuiMod_Ctrl});
	CHECK(script.Written() == written);
	// Escape takes nothing back
	typed.Key(ImGuiKey_Escape);
	CHECK(script.Written() == written);

	// the last two lines selected with the keys, cut and put in again
	script.GoTo(written.size(), written.size());
	typed.Frames();
	typed.Key(ImGuiKey_Home, {ImGuiMod_Shift});
	typed.Key(ImGuiKey_UpArrow, {ImGuiMod_Shift});
	typed.Key(ImGuiKey_X, {ImGuiMod_Ctrl});
	CHECK(clipboard() == comment + "\nevent d multiple 0 none a endevent");
	CHECK(script.Written() == shown);
	typed.Key(ImGuiKey_V, {ImGuiMod_Ctrl});
	CHECK(script.Written() == written);
	typed.Key(ImGuiKey_Z, {ImGuiMod_Ctrl});
	CHECK(script.Written() == shown);
	typed.Key(ImGuiKey_Y, {ImGuiMod_Ctrl});
	CHECK(script.Written() == written);

	// two faults of a kind put right at once, and taken back at once: one which was in the file, one typed now
	script.GoTo(shown.size(), shown.size());
	typed.Frames();
	typed.Type("event e multipel 0 none a endevent\n");
	auto const faulty{script.Written()};
	CHECK(script.CheckAll() == 2);
	script.FixAlike(0);
	typed.Frames();
	auto right{faulty};
	auto place{right.find("multipel")};
	while (place != std::string::npos) {
		right.replace(place, 8, "multiple");
		place = right.find("multipel");
	}
	CHECK(script.Written() == right);
	typed.Key(ImGuiKey_Z, {ImGuiMod_Ctrl});
	CHECK(script.Written() == faulty);

	// a save waits for the one typed alone, and tells it
	typed.Key(ImGuiKey_S, {ImGuiMod_Ctrl});
	CHECK(bytesOf(path) == before);
	CHECK(window.ToPutRight() == std::vector<std::string>{"event e multipel 0 none a endevent"});
	auto *const question{ImGui::FindWindowByName("Not saved yet###errors")};
	REQUIRE(question != nullptr);
	CHECK(question->Active);
	ImGui::ActivateItemByID(question->GetID("###Show the first one"));
	typed.Frames();
	CHECK_FALSE(question->Active);
	CHECK(script.Current().LineOf(script.Cursor()) == script.Current().LineOf(faulty.find("event e")));
	script.CheckAll();
	script.FixAlike(0);
	typed.Frames();
	typed.Key(ImGuiKey_S, {ImGuiMod_Ctrl});
	CHECK_FALSE(window.StatusIsError());
	package_tool::Document saved;
	REQUIRE(saved.Open(path) == "");
	CHECK(saved.ScriptText() == right);
	CHECK(window.RequestClose());
}

TEST_CASE("the object chosen stays chosen between its form and the script") {
	ScriptScratch const folder{"chosen"};
	world_source_checks::Register();
	world_source::package package;
	package.file = "map/map.scm";
	package.stands_for = "include map/map.scm end\n";
	std::string const triangle{"node -1 0 none triangles grass 0 0 0 0 1 0 0 0 end 1 0 0 0 1 0 1 0 end 1 0 1 0 1 0 1 1 endtri\n"};
	// a letter of Windows-1250 and a line end of two bytes ahead, which the script has as two bytes and as one
	package.runs.emplace_back(0, "// \xb3" "\xb3" "\xb3\r\nevent first multiple 0 none b endevent\n" + triangle + triangle + triangle + "event second multiple 0 none b endevent\n", false, "scenery/map/map.scm");
	package.runs.emplace_back(0, "event third multiple 0 none b endevent\n", false, "scenery/map/map.scm");
	auto const path{folder.path / "source" / "map" / "map.0a0b0c0d.eu07"};
	REQUIRE(world_source::write(path.string(), package).empty());
	TypedWindow typed;
	auto &window{typed.window};
	window.Open(path / "package.eu07");
	REQUIRE(window.HasDocument());
	for (std::string const name : {"second", "third", "first"}) {
		CAPTURE(name);
		window.ShowRecords(true);
		typed.Frames();
		window.Records().Select(window.CurrentDocument(), name);
		auto const record{window.Records().Selected()};
		REQUIRE(record.has_value());
		window.ShowScript();
		typed.Frames();
		auto const &script{window.TextScript()};
		auto const line{script.Current().LineOf(script.Written().find("event " + name))};
		auto const at{script.AtCursor()};
		REQUIRE(at.has_value());
		CHECK(script.Current().LineOf(script.Cursor()) == line);
		// and back, from the place of the cursor
		window.ShowRecords(true);
		typed.Frames();
		CHECK(window.Records().Selected() == record);
	}
}

namespace {

std::string const cellTemplate{"// the cell\r\nnode -1 0 (p1) memcell 0 0 0 (p2) 1 2 none endmemcell\nevent (p1)_log logvalues 0 (p1) endevent\n"};

// a folder of sceneries with two maps which use a template, its definition in the store; the name of the definition
std::uint64_t writeTemplateMaps(fs::path const &scenery) {
	world_source_checks::Register();
	auto const maker{[](std::string const &file) -> std::optional<std::uint64_t> {
		world_source_prefab::Definition definition;
		if (file != "tpl/cell.inc" || false == world_source_prefab::MakeDefinition(cellTemplate, nullptr, definition).empty())
			return std::nullopt;
		return world_source_prefab::Name(definition);
	}};
	world_source_prefab::MakeDefinitions(maker);
	for (std::string const map : {"one", "two"}) {
		world_source::package package;
		package.file = std::format("scenery/{}.scm", map);
		package.stands_for = std::format("include {}.scm end\n", map);
		package.runs.emplace_back(0, std::format("include tpl/cell.inc {0}_a hello end\ninclude tpl/cell.inc {0}_b bye end\nevent {0}_c multiple 0 none endevent\n", map), false, package.file);
		package.binary = true;
		CHECK(world_source::write((scenery / "source" / (map + ".0a0b0c0d.eu07")).string(), package).empty());
	}
	world_source_prefab::MakeDefinitions(nullptr);
	static_cast<void>(world_source_prefab::TakeCensus());
	world_source_prefab::Definition definition;
	REQUIRE(world_source_prefab::MakeDefinition(cellTemplate, nullptr, definition).empty());
	auto const name{world_source_prefab::Name(definition)};
	writeBytes(scenery / "source" / "prefabs" / std::format("{:016x}.eu07", name), world_source_prefab::Pack(definition));
	return name;
}

} // namespace

TEST_CASE("a template is written as a script in its own file, saved as a new one, and used on the maps chosen") {
	ScriptScratch const folder{"template"};
	auto const scenery{folder.path / "scenery"};
	auto const name{writeTemplateMaps(scenery)};
	// the checker of the command line goes over each region once: two maps and the definition
	CHECK(package_tool::CheckScripts(scenery).files == 3);
	auto const store{scenery / "source" / "prefabs"};
	auto const file{store / std::format("{:016x}.eu07", name)};
	auto const before{bytesOf(file)};
	auto const untouched{bytesOf(scenery / "source" / "one.0a0b0c0d.eu07" / "package.eu07")};
	TypedWindow typed;
	auto &window{typed.window};
	window.Open(file);
	REQUIRE(window.HasDocument());
	CHECK(window.CurrentDocument().ReadOnly() == "");
	typed.Frames();
	auto &script{window.TextScript()};
	auto const at{script.Written().find("0 0 0") + 5};
	script.GoTo(at - 1, at);
	typed.Frames();
	typed.Type("7");
	CHECK(script.Written().find("memcell 0 0 7 (p2)") != std::string::npos);
	typed.Key(ImGuiKey_S, {ImGuiMod_Ctrl});
	// the one before stays as it was, the new one is open
	CHECK(bytesOf(file) == before);
	REQUIRE(window.CurrentDocument().Stored().has_value());
	auto const saved{*window.CurrentDocument().Stored()};
	CHECK(saved.file == "tpl/cell.inc");
	CHECK(saved.definition != name);
	CHECK(window.CurrentDocument().Path().filename() == fs::path{std::format("{:016x}.eu07", saved.definition)});
	// it goes by the name of the one before until something uses it, and a new one is proposed
	CHECK(window.CurrentDocument().TemplateName() == "tpl/cell.inc");
	CHECK(window.NewTemplate() == "tpl/cell-2");
	auto expected{cellTemplate};
	expected.replace(expected.find("0 0 0"), 5, "0 0 7");
	CHECK(window.CurrentDocument().NodeBytes(window.CurrentDocument().Nodes().back()) == expected);
	// both maps are asked about, and only the one chosen changes
	REQUIRE(window.TemplateUsesAsked() == 2);
	auto *const question{ImGui::FindWindowByName("Where is the changed template to be used?###uses")};
	REQUIRE(question != nullptr);
	CHECK(question->Active);
	window.ChooseTemplateUse(1);
	// a name which another content has, or which is none, isn't taken
	for (auto const *const refused : {"tpl/cell.inc", "tpl/two words.inc", "tpl/cell", "", "../cell", R"(\\server\share\cell)", "con"}) {
		window.NameNewTemplate(refused);
		CHECK(window.NewTemplateFault() != "");
	}
	writeBytes(scenery / "tpl" / "taken.inc", cellTemplate);
	window.NameNewTemplate("tpl/taken.inc");
	CHECK(window.NewTemplateFault() != "");
	window.NameNewTemplate("tpl/crossing.inc");
	CHECK(window.NewTemplateFault() == "");
	window.PointTemplateUses();
	CHECK_FALSE(window.StatusIsError());
	CHECK(window.CurrentDocument().TemplateName() == "tpl/crossing.inc");
	auto uses{package_tool::FindUses(scenery, "tpl/cell.inc")};
	auto const renamed{package_tool::FindUses(scenery, "tpl/crossing.inc")};
	CHECK(renamed.size() == 2);
	uses.insert(uses.end(), renamed.begin(), renamed.end());
	REQUIRE(uses.size() == 4);
	CHECK(std::ranges::count(uses, "tpl/cell.inc", &package_tool::UseEntry::file) == 2);
	for (auto const &use : uses)
		CHECK((use.package.filename() == "two.0a0b0c0d.eu07") == (use.file == "tpl/crossing.inc"));
	CHECK(bytesOf(scenery / "source" / "one.0a0b0c0d.eu07" / "package.eu07") == untouched);
	// the game reads the definition by its new name
	world_source_prefab::Forget();
	world_source::package read;
	REQUIRE(world_source::ReadPackage((scenery / "source" / "two.0a0b0c0d.eu07").string(), read).empty());
	CHECK(world_source_prefab::Noted("tpl/crossing.inc") == saved.definition);
	auto const names{package_tool::ReadTemplateNames(scenery)};
	CHECK(package_tool::ProposedTemplateName(scenery, names, "tpl/crossing.inc", 1) == "tpl/crossing-2.inc");
	CHECK(package_tool::ProposedTemplateName(scenery, names, "tpl/crossing-7.inc", 1) == "tpl/crossing-8.inc");
	world_source_prefab::Forget();
}

TEST_CASE("a template in the view of the prefabs is a form or a script of the same body") {
	ScriptScratch const folder{"faces"};
	auto const scenery{folder.path / "scenery"};
	writeTemplateMaps(scenery);
	TypedWindow typed;
	auto &window{typed.window};
	window.Open(scenery / "source" / "one.0a0b0c0d.eu07" / "package.eu07");
	REQUIRE(window.HasDocument());
	window.ShowPrefabs(true);
	typed.Frames();
	auto &view{window.Prefabs()};
	view.ShowDefinitions(true);
	view.SelectTemplate(window.CurrentDocument(), "cell");
	auto *const body{view.EditedBody()};
	REQUIRE(body != nullptr);
	body->parameters[0].name = "cell";
	auto const named{*body};
	view.ShowAsScript(true);
	typed.Frames();
	auto &script{view.TemplateScript()};
	auto shown{cellTemplate};
	std::erase(shown, '\r');
	CHECK(script.Written() == shown);
	// typed and undone it is the body it was, its parameters with their names
	script.GoTo(shown.size(), shown.size());
	typed.Frames();
	typed.Type("event (p1)_more multiple (p3) none (p1)_log endevent");
	view.ShowAsScript(false);
	auto const *const taken{view.EditedBody()};
	REQUIRE(taken != nullptr);
	REQUIRE(taken->parameters.size() == 3);
	CHECK(taken->parameters[0].name == "cell");
	auto const isRecord{[](world_source_record::Piece const &piece) { return piece.record.has_value(); }};
	CHECK(std::ranges::count_if(taken->pieces, isRecord) == std::ranges::count_if(named.pieces, isRecord) + 1);
	view.ShowAsScript(true);
	typed.Frames();
	// a text no definition can be made of keeps the script open, and isn't saved
	auto const end{script.Written().size()};
	script.GoTo(end, end);
	typed.Frames();
	typed.Type(" include (p1).inc end");
	view.ShowAsScript(false);
	typed.Frames();
	CHECK(view.TemplateEdited());
	auto const refused{view.SaveDefinition(window.CurrentDocument())};
	REQUIRE(refused.has_value());
	CHECK(refused->error);
	world_source_prefab::Forget();
}

TEST_CASE("the question after a save stays open when the text was changed by a proposal just before") {
	ScriptScratch const folder{"question"};
	auto const scenery{folder.path / "scenery"};
	auto const name{writeTemplateMaps(scenery)};
	TypedWindow typed;
	auto &window{typed.window};
	window.Open(scenery / "source" / "prefabs" / std::format("{:016x}.eu07", name));
	REQUIRE(window.HasDocument());
	REQUIRE(window.TextScript().ReplaceFirst("0 0 0", "0 0 7"));
	window.TakeAndSave();
	REQUIRE(window.TemplateUsesAsked() == 2);
	typed.Frames(12);
	auto const *const question{ImGui::FindWindowByName("Where is the changed template to be used?###uses")};
	REQUIRE(question != nullptr);
	CHECK(question->Active);
	world_source_prefab::Forget();
}

TEST_CASE("a text file opened in the window can't be changed, and is converted with its button") {
	ScriptScratch const folder{"viewed"};
	auto const path{folder.path / "scenery" / "events.ctr"};
	auto const stored{folder.path / "scenery" / "source" / "files" / "events.ctr.eu07"};
	std::string const text{"event a multipel 0 none b endevent\n"};
	writeBytes(path, text);
	TypedWindow typed;
	auto &window{typed.window};
	window.Open(path);
	REQUIRE(window.HasDocument());
	typed.Frames();
	auto &script{window.TextScript()};
	REQUIRE(script.CheckAll() == 1);
	script.GoToProblem(0);
	typed.Frames();
	script.Fix(0);
	typed.Type("x");
	typed.Key(ImGuiKey_Period, {ImGuiMod_Ctrl});
	CHECK(script.Written() == text);
	typed.Key(ImGuiKey_S, {ImGuiMod_Ctrl});
	CHECK(bytesOf(path) == text);
	window.AskToConvert();
	typed.Frames();
	CHECK(window.CurrentDocument().Path() == stored);
	CHECK(window.CurrentDocument().ReadOnly() == "");
	CHECK(bytesOf(path) == text);
	auto const *const told{ImGui::FindWindowByName("Converted###converted")};
	REQUIRE(told != nullptr);
	CHECK(told->Active);

	// where there is one, it asks first
	auto const converted{bytesOf(stored)};
	window.Open(path);
	typed.Frames();
	window.AskToConvert();
	typed.Frames();
	CHECK(window.CurrentDocument().Path() == path);
	auto const *const question{ImGui::FindWindowByName("There is a converted file already###convert")};
	REQUIRE(question != nullptr);
	CHECK(question->Active);
	CHECK(bytesOf(stored) == converted);
}

TEST_CASE("the question about what is to be put right stays open when a proposal was taken just before the save") {
	ScriptScratch const folder{"question"};
	auto const path{folder.path / "events.ctr.eu07"};
	storeEvents(path, "event a multipel 0 none b endevent\n");
	TypedWindow typed;
	auto &window{typed.window};
	window.Open(path);
	REQUIRE(window.HasDocument());
	typed.Frames();
	auto &script{window.TextScript()};
	script.GoTo(0, 0);
	typed.Frames();
	typed.Type("event b nosuch 0 none a endevent\n");
	CHECK(script.CheckAll() == 2);
	script.Fix(1);
	auto &io{ImGui::GetIO()};
	io.AddKeyEvent(ImGuiMod_Ctrl, true);
	io.AddKeyEvent(ImGuiKey_S, true);
	typed.Frames(1);
	io.AddKeyEvent(ImGuiKey_S, false);
	io.AddKeyEvent(ImGuiMod_Ctrl, false);
	typed.Frames(12);
	auto const *const question{ImGui::FindWindowByName("Not saved yet###errors")};
	REQUIRE(question != nullptr);
	CHECK(question->Active);
}

TEST_CASE("a name is completed with the keys, gone to where it is defined, and shown with what uses it") {
	ScriptScratch const folder{"names"};
	auto const scenery{folder.path / "scenery"};
	writeBytes(scenery / "one.scn", "include events.ctr end\ninclude map.scm end\n");
	std::string const text{"event first multiple 0 none second endevent\nevent second multiple 0 none cell_a endevent\n"};
	auto const path{scenery / "source" / "files" / "events.ctr.eu07"};
	storeEvents(path, text);
	writeBytes(scenery / "map.scm", "// the map\nnode -1 0 cell_a memcell 0 0 0 t 1 2 none endmemcell\nnode -1 0 cell_b memcell 0 0 0 t 1 2 none endmemcell\nnode -1 0 t1 track normal event1 first endtrack\n");
	TypedWindow typed;
	auto &window{typed.window};
	window.Open(path);
	REQUIRE(window.HasDocument());
	auto &script{window.TextScript()};
	typed.Frames();
	window.WaitForNames();
	REQUIRE(script.Names() != nullptr);

	// F12 in the script, and what uses the name there and in the other files
	script.PlaceCursor("none sec");
	typed.Frames();
	typed.Key(ImGuiKey_F12);
	CHECK(script.Current().LineOf(script.Cursor()) == 1);
	script.PlaceCursor("event fir");
	typed.Frames();
	typed.Key(ImGuiKey_F12, {ImGuiMod_Shift});
	typed.Frames();
	window.WaitForNames();
	CHECK(script.UsesOf() == "first");
	REQUIRE(script.Uses().size() == 1);
	CHECK(script.Uses().front().file == "map.scm");
	CHECK(script.Uses().front().line == 4);

	// the list: the second one chosen with the arrow, put in with Enter, nothing of it in the text itself
	script.GoTo(text.size(), text.size());
	typed.Frames();
	typed.Type("event third multiple 0 none cel");
	typed.Key(ImGuiKey_Space, {ImGuiMod_Ctrl});
	REQUIRE(script.Proposed().size() == 2);
	typed.Key(ImGuiKey_DownArrow);
	typed.Key(ImGuiKey_Enter);
	typed.Frames();
	CHECK(script.Written() == text + "event third multiple 0 none cell_b");
	// the end word comes first after it, and Escape closes the list with the text as it is
	typed.Type(" ");
	typed.Key(ImGuiKey_Space, {ImGuiMod_Ctrl});
	REQUIRE(false == script.Proposed().empty());
	CHECK(script.Proposed().front().text == "endevent");
	typed.Key(ImGuiKey_Escape);
	typed.Key(ImGuiKey_Enter);
	CHECK(script.Written() == text + "event third multiple 0 none cell_b \n");
	typed.Key(ImGuiKey_Z, {ImGuiMod_Ctrl});
	typed.Key(ImGuiKey_Z, {ImGuiMod_Ctrl});
	typed.Key(ImGuiKey_Z, {ImGuiMod_Ctrl});
	typed.Key(ImGuiKey_Z, {ImGuiMod_Ctrl});
	CHECK(script.Written() == text);
	typed.Frames();
	std::this_thread::sleep_for(std::chrono::milliseconds{450});
	typed.Frames();

	// F12 into another file, at its line
	script.PlaceCursor("none cell");
	typed.Frames();
	typed.Key(ImGuiKey_F12);
	typed.Frames();
	CHECK(window.CurrentDocument().Path().filename() == "map.scm");
	CHECK(script.Current().LineOf(script.Cursor()) == 1);
}

TEST_CASE("a template with an entry the game doesn't read isn't saved, whichever way it is edited") {
	ScriptScratch const folder{"faulty"};
	auto const scenery{folder.path / "scenery"};
	auto const name{writeTemplateMaps(scenery)};
	auto const store{scenery / "source" / "prefabs"};
	auto const files{[&store]() { return std::distance(fs::directory_iterator{store}, fs::directory_iterator{}); }};
	package_tool::Document document;
	REQUIRE(document.Open(store / std::format("{:016x}.eu07", name)) == "");
	auto text{document.ScriptText()};
	REQUIRE(document.EditScript(text + "event (p1)_x nosuch 0 none a endevent\n") == "");
	CHECK(document.NewTexts() == std::vector<std::string>{"event (p1)_x nosuch 0 none a endevent"});
	CHECK(document.Save() != "");
	CHECK(files() == 1);

	TypedWindow typed;
	auto &window{typed.window};
	window.Open(scenery / "source" / "one.0a0b0c0d.eu07" / "package.eu07");
	window.ShowPrefabs(true);
	typed.Frames();
	auto &view{window.Prefabs()};
	view.ShowDefinitions(true);
	view.SelectTemplate(window.CurrentDocument(), "cell");
	view.ShowAsScript(true);
	REQUIRE(view.TemplateScript().ReplaceFirst("logvalues", "nosuch"));
	typed.Frames();
	auto const refused{view.SaveDefinition(window.CurrentDocument())};
	REQUIRE(refused.has_value());
	CHECK(refused->error);
	CHECK(files() == 1);
	world_source_prefab::Forget();
}

TEST_CASE("an object is changed as a script in place of its form") {
	ScriptScratch const folder{"object"};
	auto const scenery{folder.path / "scenery"};
	writeTemplateMaps(scenery);
	TypedWindow typed;
	auto &window{typed.window};
	window.Open(scenery / "source" / "one.0a0b0c0d.eu07" / "package.eu07");
	REQUIRE(window.HasDocument());
	window.ShowRecords(true);
	typed.Frames();
	auto &view{window.Records()};
	view.Select(window.CurrentDocument(), "one_c");
	REQUIRE(view.Selected().has_value());
	view.ShowAsScript(true);
	typed.Frames();
	auto &script{view.ObjectScript()};
	CHECK(script.Written().find("event one_c multiple 0 none") != std::string::npos);
	CHECK_FALSE(view.Pending());

	// what isn't one object isn't taken, and keeps the script open
	REQUIRE(script.ReplaceFirst("multiple", "nosuch"));
	typed.Frames();
	CHECK(view.Pending());
	auto document{window.CurrentDocument()};
	auto const refused{view.Apply(document)};
	REQUIRE(refused.has_value());
	CHECK(refused->error);
	view.ShowAsScript(false);
	typed.Frames();
	CHECK(script.Written().find("nosuch") != std::string::npos);

	// put right it is the object in the form too, and goes into the map
	REQUIRE(script.ReplaceFirst("nosuch 0", "multiple 7"));
	view.ShowAsScript(false);
	typed.Frames();
	CHECK(view.Pending());
	auto const applied{view.Apply(document)};
	REQUIRE(applied.has_value());
	CHECK_FALSE(applied->error);
	auto const &records{document.Records().Records()};
	auto const changed{std::ranges::find(records, std::string{"one_c"}, &package_tool::RecordEntry::name)};
	REQUIRE(changed != records.end());
	CHECK(world_source_record::Statement(changed->record).find("event one_c multiple 7") != std::string::npos);
	world_source_prefab::Forget();
}

TEST_CASE("the whole text taken away leaves no problem over the empty one") {
	ScriptScratch const folder{"emptied"};
	auto const path{folder.path / "events.ctr.eu07"};
	storeEvents(path, "event a multiple 0 none b endevent\nevent b multiple 0 none a\nevent c multipel 0 none a endevent\n");
	TypedWindow typed;
	auto &window{typed.window};
	window.Open(path);
	typed.Frames();
	REQUIRE(window.TextScript().CheckAll() > 0);
	typed.Frames();
	REQUIRE_FALSE(window.TextScript().Problems().empty());
	window.TextScript().GoTo(0, 0);
	typed.Frames();
	typed.Key(ImGuiKey_A, {ImGuiMod_Ctrl});
	typed.Key(ImGuiKey_Delete);
	CHECK(window.TextScript().Current().Text().empty());
	typed.Frames(60);
	CHECK(window.TextScript().Problems().empty());
	typed.Key(ImGuiKey_Z, {ImGuiMod_Ctrl});
	CHECK_FALSE(window.TextScript().Current().Text().empty());
}

namespace {

// a package of two regions, the runs given in the first, the second with one event
fs::path writeRegions(fs::path const &folder, std::string const &first) {
	world_source_checks::Register();
	world_source::package package;
	package.file = "map/map.scm";
	package.stands_for = "include map/map.scm end\n";
	package.runs.emplace_back(0, first, false, "scenery/map/map.scm");
	package.runs.emplace_back(0x0123456789abcdefULL, "event other multiple 0 none a endevent\n", false, "scenery/map/map.scm");
	package.binary = true;
	auto const path{folder / "source" / "map" / "map.0a0b0c0d.eu07"};
	REQUIRE(world_source::write(path.string(), package).empty());
	return path;
}

} // namespace

TEST_CASE("a text of a run the document can't take stays in the window, and a character taken back lets the package be saved") {
	ScriptScratch const folder{"refused"};
	// of Windows-1250, by its comment
	auto const path{writeRegions(folder.path, "// \xB9\nevent a multiple 0 none b endevent\n")};
	TypedWindow typed;
	auto &window{typed.window};
	window.Open(path / "package.eu07");
	window.ShowScriptOf("logic/package.eu07");
	typed.Frames(60);
	auto &script{window.TextScript()};
	auto const before{std::string{script.Current().Text()}};
	script.GoTo(before.size(), before.size());
	typed.Frames();
	typed.Type("\xCE\xA9"); // omega, which the encoding hasn't
	auto const with{std::string{script.Current().Text()}};
	REQUIRE(with != before);
	typed.Key(ImGuiKey_S, {ImGuiMod_Ctrl});
	CHECK(window.StatusIsError());
	CHECK(window.Changed());
	CHECK_FALSE(window.RequestClose());
	typed.Frames();
	// the question about it is a modal one, which Escape leaves open: closed as its Cancel does
	REQUIRE(ImGui::GetTopMostPopupModal() != nullptr);
	ImGui::ClosePopupToLevel(0, true);
	typed.Frames();
	REQUIRE(ImGui::GetTopMostPopupModal() == nullptr);
	// another region of the tree isn't shown over it
	window.Select(window.FindNode("0123456789abcdef"));
	typed.Frames(10);
	CHECK(std::string{script.Current().Text()} == with);
	// taken back: nothing is changed, and another edit is saved
	script.GoTo(0, 0);
	typed.Frames();
	typed.Key(ImGuiKey_Z, {ImGuiMod_Ctrl});
	REQUIRE(std::string{script.Current().Text()} == before);
	typed.Key(ImGuiKey_S, {ImGuiMod_Ctrl});
	CHECK_FALSE(window.Changed());
	CHECK_FALSE(window.StatusIsError());
	// nothing is asked about a save with nothing to save: the question about the format would take what is typed next
	REQUIRE(ImGui::GetTopMostPopupModal() == nullptr);
	script.GoTo(before.size(), before.size());
	typed.Frames();
	typed.Type("event c multiple 0 none a endevent\n");
	REQUIRE(std::string{script.Current().Text()} == before + "event c multiple 0 none a endevent\n");
	window.SaveNewest(true);
	CHECK_FALSE(window.StatusIsError());
	CHECK_FALSE(window.Changed());
	world_source::package read;
	REQUIRE(world_source::ReadPackage(path.string(), read).empty());
	CHECK(read.runs[0].text.find("event c multiple 0 none a endevent") != std::string::npos);
}

TEST_CASE("a change of a run taken back takes back its refusal too") {
	ScriptScratch const folder{"refusal"};
	auto const path{writeRegions(folder.path, "// \xB9\nevent a multiple 0 none b endevent\n")};
	package_tool::Document document;
	REQUIRE(document.Open(path / "package.eu07") == "");
	auto texts{std::vector<std::string>{}};
	for (auto const &run : document.RegionScript(0))
		texts.push_back(run.text);
	auto const before{texts};
	texts[0] += "\xCE\xA9";
	CHECK(document.EditRegionScript(0, texts) != "");
	CHECK(document.Dirty());
	CHECK(document.EditRegionScript(0, before) == "");
	CHECK_FALSE(document.Dirty());
	CHECK(document.Save() == "");
}

TEST_CASE("a script of a fragment which can't be edited is only to read, and says why") {
	ScriptScratch const folder{"toolarge"};
	std::string large{"event a multiple 0 none b endevent\n"};
	large.append((16u << 20) + 1, ' ');
	large += '\n';
	auto const path{writeRegions(folder.path, large)};
	package_tool::Document document;
	REQUIRE(document.Open(path / "package.eu07") == "");
	CHECK(document.RegionReadOnly(0).find("too large") != std::string::npos);
	CHECK(document.RegionReadOnly(1) == "");
}

TEST_CASE("a folded list right ahead of another one is taken away whole") {
	std::string const triangle{"node -1 0 none triangles grass 0 0 0 0 1 0 0 0 end 1 0 0 0 1 0 1 0 end\n1 0 1 0 1 0 1 1 endtri\n"};
	ScriptScratch const folder{"folds"};
	auto const path{writeRegions(folder.path, triangle + triangle + triangle + "event a multiple 0 none b endevent\n" + triangle + triangle + triangle)};
	TypedWindow typed;
	auto &window{typed.window};
	window.Open(path / "package.eu07");
	window.ShowScriptOf("logic/package.eu07");
	typed.Frames(10);
	auto &script{window.TextScript()};
	auto const text{std::string{script.Current().Text()}};
	auto const event{text.find("event a")};
	REQUIRE(event != std::string::npos);
	auto const fold{text.rfind("/*\x01", event)};
	auto const following{text.find("/*\x01", event)};
	REQUIRE(fold != std::string::npos);
	REQUIRE(following != std::string::npos);
	// the event first, so that the two lists stand one after another; then the first of them
	script.GoTo(event, following);
	typed.Frames();
	typed.Key(ImGuiKey_Delete);
	auto const two{std::string{script.Current().Text()}};
	REQUIRE(two.size() == text.size() - (following - event));
	script.GoTo(fold, event);
	typed.Frames();
	typed.Key(ImGuiKey_Delete);
	CHECK(std::string{script.Current().Text()} == two.substr(0, fold) + two.substr(event));
}

namespace {

void changeCell(TypedWindow &typed, std::string const &now) {
	auto &script{typed.window.TextScript()};
	REQUIRE(script.ReplaceFirst("memcell 0 0", now));
	typed.Frames();
	typed.Key(ImGuiKey_S, {ImGuiMod_Ctrl});
	REQUIRE_FALSE(typed.window.StatusIsError());
	typed.Frames();
}

ImGuiWindow *usesQuestion() {
	auto *const question{ImGui::FindWindowByName("###uses")};
	return question != nullptr && question->Active ? question : nullptr;
}

void press(TypedWindow &typed, ImGuiWindow &window, std::string const &label) {
	ImGui::ActivateItemByID(window.GetID(("###" + label).c_str()));
	typed.Frames();
}

} // namespace

TEST_CASE("the question about the uses of a template comes after each save until something uses it, and tells the maps it failed for") {
	ScriptScratch const folder{"asked"};
	auto const scenery{folder.path / "scenery"};
	auto const name{writeTemplateMaps(scenery)};
	TypedWindow typed;
	auto &window{typed.window};
	window.Open(scenery / "source" / "prefabs" / std::format("{:016x}.eu07", name));
	typed.Frames();
	changeCell(typed, "memcell 1 0");
	REQUIRE(window.TemplateUsesAsked() == 2);
	auto *const uses{usesQuestion()};
	REQUIRE(uses != nullptr);
	press(typed, *uses, "Nowhere for now");
	CHECK(usesQuestion() == nullptr);
	// saved again: the maps use the one before still
	REQUIRE(window.TextScript().ReplaceFirst("memcell 1 0", "memcell 2 0"));
	typed.Frames();
	typed.Key(ImGuiKey_S, {ImGuiMod_Ctrl});
	CHECK(window.CurrentDocument().TemplateName() == "tpl/cell.inc");
	REQUIRE(window.TemplateUsesAsked() == 2);
	// one of them can't be saved: it is told, and stays to be chosen
	auto const broken{scenery / "source" / "one.0a0b0c0d.eu07" / "package.eu07"};
	auto const bytes{bytesOf(broken)};
	writeBytes(broken, "broken");
	window.ChooseTemplateUse(0);
	window.ChooseTemplateUse(1);
	window.PointTemplateUses();
	CHECK(window.StatusIsError());
	CHECK(window.TemplateUsesAsked() == 1);
	CHECK(window.CurrentDocument().TemplateName() == "tpl/cell-2.inc");
	typed.Frames();
	CHECK(usesQuestion() != nullptr);
	writeBytes(broken, bytes);
	window.PointTemplateUses();
	CHECK_FALSE(window.StatusIsError());
	CHECK(window.TemplateUsesAsked() == 0);
	CHECK(package_tool::FindUses(scenery, "tpl/cell.inc").empty());
	CHECK(package_tool::FindUses(scenery, "tpl/cell-2.inc").size() == 4);
	world_source_prefab::Forget();
}

TEST_CASE("another file waits for the answer about the uses of the template saved on the way to it") {
	ScriptScratch const folder{"waiting"};
	auto const scenery{folder.path / "scenery"};
	auto const name{writeTemplateMaps(scenery)};
	auto const other{scenery / "source" / "one.0a0b0c0d.eu07" / "package.eu07"};
	TypedWindow typed;
	auto &window{typed.window};
	window.Open(scenery / "source" / "prefabs" / std::format("{:016x}.eu07", name));
	typed.Frames();
	REQUIRE(window.TextScript().ReplaceFirst("memcell 0 0", "memcell 1 0"));
	typed.Frames();
	window.RequestOpen(other);
	typed.Frames();
	auto *const question{ImGui::FindWindowByName("###notsaved")};
	REQUIRE(question != nullptr);
	press(typed, *question, "Save");
	typed.Frames();
	auto *const uses{usesQuestion()};
	REQUIRE(uses != nullptr);
	CHECK(window.CurrentDocument().Kind() == package_tool::FileKind::prefab);
	CHECK(window.NewTemplateFault() == "");
	press(typed, *uses, "Nowhere for now");
	typed.Frames();
	CHECK(window.CurrentDocument().Path() == other);
	CHECK(usesQuestion() == nullptr);
	CHECK(window.NewTemplateFault() != "");
	world_source_prefab::Forget();
}

TEST_CASE("two templates changed in one map before a save have two names, and an undone one frees its name") {
	ScriptScratch const folder{"twonames"};
	auto const scenery{folder.path / "scenery"};
	writeTemplateMaps(scenery);
	auto const path{scenery / "source" / "one.0a0b0c0d.eu07" / "package.eu07"};
	package_tool::Document document;
	REQUIRE(document.Open(path) == "");
	auto const definition{[&document, &scenery](std::string_view const place) {
		auto const &info{document.Prefabs().Template("tpl/cell.inc")};
		REQUIRE(info.definition.has_value());
		auto body{world_source_prefab_records::BodyOf(*info.definition)};
		body.parameters.front().fallback = place;
		std::uint64_t name{0};
		REQUIRE(package_tool::StoreDefinition(scenery, body, name) == "");
		return name;
	}};
	auto const first{definition("one")};
	auto const second{definition("two")};
	REQUIRE(first != second);
	auto const nameFor{[&document, &scenery](std::uint64_t const name) { return package_tool::ProposedTemplateName(scenery, document.TakenTemplateNames(), "tpl/cell.inc", name); }};
	CHECK(nameFor(first) == "tpl/cell-2.inc");
	REQUIRE(document.RepointInstance(0, first, "tpl/cell-2.inc") == "");
	CHECK(nameFor(second) == "tpl/cell-3.inc");
	// one name for both would give both the first
	CHECK(document.RepointInstance(1, second, "tpl/cell-2.inc") != "");
	REQUIRE(document.RepointInstance(1, second, "tpl/cell-3.inc") == "");
	REQUIRE(document.Save() == "");
	REQUIRE(document.Prefabs().Instances().size() == 2);
	CHECK(document.Prefabs().Template("tpl/cell-2.inc").name == first);
	CHECK(document.Prefabs().Template("tpl/cell-3.inc").name == second);

	package_tool::Document other;
	REQUIRE(other.Open(scenery / "source" / "two.0a0b0c0d.eu07" / "package.eu07") == "");
	REQUIRE(other.RepointInstance(0, first, "tpl/cell-9.inc") == "");
	other.Revert();
	CHECK_FALSE(world_source_prefab::Noted("tpl/cell-9.inc").has_value());
	REQUIRE(other.RepointInstance(0, second, "tpl/cell-9.inc") == "");
	CHECK(other.Prefabs().Template("tpl/cell-9.inc").name == second);
	world_source_prefab::Forget();
}

TEST_CASE("a template which includes another one is saved again after maps were pointed to it") {
	ScriptScratch const folder{"nested"};
	auto const scenery{folder.path / "scenery"};
	auto const inner{writeTemplateMaps(scenery)};
	world_source_prefab::Definition outer;
	REQUIRE(world_source_prefab::MakeDefinition("include tpl/cell.inc (p1) x end\nevent (p1)_o logvalues 0 (p1) endevent\n", [](std::string const &file) -> std::optional<std::uint64_t> {
		world_source_prefab::Definition definition;
		if (file != "tpl/cell.inc" || false == world_source_prefab::MakeDefinition(cellTemplate, nullptr, definition).empty())
			return std::nullopt;
		return world_source_prefab::Name(definition);
	}, outer).empty());
	REQUIRE(outer.nested.size() == 1);
	CHECK(outer.nested.front().definition == inner);
	auto const path{scenery / "source" / "prefabs" / std::format("{:016x}.eu07", world_source_prefab::Name(outer))};
	writeBytes(path, world_source_prefab::Pack(outer));
	package_tool::Document document;
	REQUIRE(document.Open(path) == "");
	REQUIRE(document.ReadOnly() == "");
	auto text{document.ScriptText()};
	text.replace(text.find("logvalues 0"), 11, "logvalues 1");
	REQUIRE(document.EditScript(text) == "");
	REQUIRE(document.Save() == "");
	// a package opened on the way forgets what was noted, and one which doesn't use the template included doesn't note it again
	static_cast<void>(package_tool::RepointUses("tpl/none.inc", "tpl/none-2.inc", 1, {writeRegions(scenery, "event a multiple 0 none b endevent\n")}));
	REQUIRE_FALSE(world_source_prefab::Noted("tpl/cell.inc").has_value());
	text.replace(text.find("logvalues 1"), 11, "logvalues 2");
	REQUIRE(document.EditScript(text) == "");
	CHECK(document.Save() == "");
	// and what is to be put right in it is still told
	world_source_prefab::Forget();
	REQUIRE(document.EditScript(text + "event bad nosuch 0 none endevent\n") == "");
	CHECK(document.NewTexts() == std::vector<std::string>{"event bad nosuch 0 none endevent"});
	world_source_prefab::Forget();
}

TEST_CASE("the maps asked about are those of the definition edited, and the older ones are told") {
	ScriptScratch const folder{"packageuses"};
	auto const scenery{folder.path / "scenery"};
	auto const name{writeTemplateMaps(scenery)};
	auto uses{package_tool::FindPackageUses(scenery, "TPL/cell.inc", name)};
	REQUIRE(uses.size() == 2);
	CHECK(uses[0].package.filename() == "one.0a0b0c0d.eu07");
	CHECK(uses[0].uses == 2);
	CHECK(uses[0].others == 0);
	CHECK_FALSE(uses[0].older);
	// another definition of the name
	uses = package_tool::FindPackageUses(scenery, "tpl/cell.inc", name + 1);
	REQUIRE(uses.size() == 2);
	CHECK(uses[0].uses == 0);
	CHECK(uses[0].others == 2);
	// a map with a region of an older version among its files, which a save writes in the newest one
	world_source::package package;
	package.file = "scenery/old.scm";
	package.stands_for = "include old.scm end\n";
	package.runs.emplace_back(0x0123456789abcdefULL, "event old multiple 0 none endevent\n", false, package.file);
	package.binary = true;
	auto const old{scenery / "source" / "old.0a0b0c0d.eu07"};
	REQUIRE(world_source::write(old.string(), package).empty());
	fs::copy_file(scenery / "source" / "one.0a0b0c0d.eu07" / "logic" / "package.eu07", old / "logic" / "package.eu07");
	uses = package_tool::FindPackageUses(scenery, "tpl/cell.inc", name);
	REQUIRE(uses.size() == 3);
	CHECK(uses[0].package == old);
	CHECK(uses[0].older);
	CHECK_FALSE(uses[1].older);
	world_source_prefab::Forget();
}

TEST_CASE("a name in the script of an object is gone to and its uses are found, as in the script of the file") {
	ScriptScratch const folder{"objectnames"};
	auto const path{writeRegions(folder.path, "event a multiple 0 none b endevent\nevent b multiple 0 none a endevent\n")};
	TypedWindow typed;
	auto &window{typed.window};
	window.Open(path / "package.eu07");
	window.ShowRecords(true);
	typed.Frames();
	auto &view{window.Records()};
	view.Select(window.CurrentDocument(), "a");
	view.ShowAsScript(true);
	typed.Frames();
	auto &script{view.ObjectScript()};
	script.PlaceCursor("none b");
	typed.Frames();
	script.ShowUses();
	typed.Frames();
	window.WaitForNames();
	typed.Frames();
	CHECK(script.UsesOf() == "b");
	REQUIRE(script.Uses().size() == 1);
	CHECK(script.Uses().front().text.find(" a") != std::string::npos);
	script.GoToDefinition();
	typed.Frames();
	auto const &whole{window.TextScript()};
	CHECK(whole.Current().LineOf(whole.Cursor()) == whole.Current().LineOf(whole.Current().Text().find("event b")));
}
