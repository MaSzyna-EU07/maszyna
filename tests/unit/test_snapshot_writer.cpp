#include "stdafx.h"
#include "doctest.h"

#include "scratch.h"
#include "simulation/simulationsnapshotwriter.h"

#include <chrono>
#include <filesystem>
#include <format>
#include <string>

// the snapshots written in the background (simulation/simulationsnapshotwriter.cpp)

namespace {

namespace snapshot = simulation::snapshot;

// a document as large as asked for, which tells its number
snapshot::document game(int const Number, int const Cells)
{
	snapshot::document document;
	document.add("snapshot", "5").set("timer", Number).set("entries", Cells + 1);
	for (auto cell{0}; cell < Cells; ++cell)
		document.add("memcell", std::format("cell{}", cell)).set("text", "a b").set("value1", cell);
	return document;
}

int number_of(std::string const &File)
{
	auto const document{snapshot::load(File)};
	CHECK(document.problems.empty());
	return document.header() != nullptr ? document.header()->value("timer", -1) : -1;
}

} // namespace

TEST_CASE("snapshot writer: the file is written whole, and told of once")
{
	test::scratch_folder const folder{"snapshot_writer"};
	auto const file{folder.path("a.snapshot")};
	snapshot::background_writer writer;
	CHECK_FALSE(writer.busy());
	CHECK_FALSE(writer.take().has_value());
	CHECK_FALSE(writer.wait().has_value());

	REQUIRE(writer.start(file, game(1, 20000)));
	CHECK(writer.busy());
	auto const written{writer.wait()};
	REQUIRE(written.has_value());
	CHECK(written->file == file);
	CHECK(written->error.empty());
	CHECK(written->entries == 20001);
	CHECK_FALSE(writer.busy());
	CHECK_FALSE(writer.take().has_value());
	CHECK(number_of(file) == 1);
	CHECK_FALSE(std::filesystem::exists(file + ".tmp"));
}

TEST_CASE("snapshot writer: one file at a time")
{
	test::scratch_folder const folder{"snapshot_writer_two"};
	snapshot::background_writer writer;
	REQUIRE(writer.start(folder.path("a.snapshot"), game(1, 10)));
	// until the end of the first one is asked for
	CHECK_FALSE(writer.start(folder.path("b.snapshot"), game(2, 10)));
	CHECK(writer.wait().has_value());
	CHECK(writer.start(folder.path("b.snapshot"), game(2, 10)));
	CHECK(writer.wait().has_value());
	CHECK(number_of(folder.path("a.snapshot")) == 1);
	CHECK(number_of(folder.path("b.snapshot")) == 2);
}

TEST_CASE("snapshot writer: the one which goes away has its file done")
{
	test::scratch_folder const folder{"snapshot_writer_end"};
	{
		snapshot::background_writer writer;
		REQUIRE(writer.start(folder.path("a.snapshot"), game(3, 20000)));
	}
	CHECK(number_of(folder.path("a.snapshot")) == 3);
}

TEST_CASE("snapshot writer: a write which fails leaves the file as it was")
{
	test::scratch_folder const folder{"snapshot_writer_fail"};
	auto const file{folder.path("a.snapshot")};
	snapshot::background_writer writer;
	REQUIRE(writer.start(file, game(1, 10)));
	CHECK(writer.wait()->error.empty());
	// a folder in the place of the file beside it, which can't be written then
	std::filesystem::create_directories(file + ".tmp");
	REQUIRE(writer.start(file, game(2, 10)));
	auto const written{writer.wait()};
	REQUIRE(written.has_value());
	CHECK_FALSE(written->error.empty());
	CHECK(number_of(file) == 1);
	// and the writer goes on
	std::filesystem::remove(file + ".tmp");
	REQUIRE(writer.start(file, game(3, 10)));
	CHECK(writer.wait()->error.empty());
	CHECK(number_of(file) == 3);
}

TEST_CASE("snapshot writer: what a game cut off left is deleted, and nothing else")
{
	test::scratch_folder const folder{"snapshot_leftovers"};
	auto const age = [](std::string const &File) {
		std::filesystem::last_write_time(File, std::filesystem::file_time_type::clock::now() - std::chrono::hours{2});
		return File;
	};
	auto const left{age(folder.write("a.snapshot.tmp", "snapshot 5"))};
	auto const fresh{folder.write("b.snapshot.tmp", "snapshot 5")};
	auto const saved{age(folder.write("a.snapshot", "snapshot 5"))};
	auto const other{age(folder.write("notes.tmp", "mine"))};
	CHECK(snapshot::remove_leftovers(folder.path("")) == 1);
	CHECK_FALSE(std::filesystem::exists(left));
	CHECK(std::filesystem::exists(fresh));
	CHECK(std::filesystem::exists(saved));
	CHECK(std::filesystem::exists(other));
	CHECK(snapshot::remove_leftovers(folder.path("missing")) == 0);
}
