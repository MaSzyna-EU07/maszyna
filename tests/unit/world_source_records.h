#pragma once

#include "doctest.h"
#include "scratch.h"
#include "world/worldsource.h"
#include "world/worldsourcebinary.h"
#include "world/worldsourcechecks.h"
#include "world/worldsourcerecord.h"

#include <cstdint>
#include <string>

// the helpers of the tests of the records of the source packages (test_world_source_record.cpp and the tests of the types)

namespace test {

// the record of the statement, which has to be made: it passes its check, its statement made again makes the same record, and its
// fields written read back the same
inline world_source_record::Record made(world_source_record::Type const &Type, std::string const &Statement) {
	world_source_checks::Register();
	world_source_record::Record record;
	auto const failure{world_source_record::Make(Type, Statement, "", record)};
	INFO(Statement);
	INFO(failure);
	REQUIRE(failure.empty());
	auto const checked{world_source_record::Check(record)};
	INFO(checked);
	CHECK(checked.empty());
	auto const again{world_source_record::Statement(record)};
	INFO(again);
	world_source_record::Record remade;
	REQUIRE(world_source_record::Make(Type, again, "", remade).empty());
	CHECK(remade == record);
	world_source_binary::FieldWriter fields;
	world_source_record::Write(fields, record);
	world_source_binary::FieldReader reader{fields.Bytes()};
	world_source_record::Record read;
	REQUIRE(world_source_record::Read(reader, read).empty());
	CHECK(reader.Done());
	CHECK(read == record);
	return record;
}

// why no record is made of the statement; empty if one is
inline std::string refused(world_source_record::Type const &Type, std::string const &Statement) {
	world_source_checks::Register();
	world_source_record::Record record;
	return world_source_record::Make(Type, Statement, "", record);
}

// a region file of the binary form: its bytes, its fields unpacked and the version of its layout
struct region_file {
	std::string packed;
	std::string fields;
	std::uint32_t version{0};
};

// the package of the run of map/a.scm written into the folder (package/) with its statements as records, and its region file
inline region_file written_region(scratch_folder const &Folder, std::string const &Run) {
	world_source::package package;
	package.file = "map/a.scm";
	package.stands_for = "include map/a.scm end";
	package.runs.emplace_back(0, Run, false, "map/a.scm");
	package.binary = true;
	world_source_checks::Register();
	world_source_record::MakeRecords(true);
	auto const written{world_source::write(Folder.path("package"), package)};
	world_source_record::MakeRecords(false);
	static_cast<void>(world_source_record::TakeCensus());
	REQUIRE(written.empty());
	region_file region;
	REQUIRE(world_source::ReadBytes(Folder.path("package/logic/package.eu07"), region.packed));
	REQUIRE(world_source_binary::Unpack(region.packed, world_source_binary::region_type, region.fields, &region.version).empty());
	return region;
}

} // namespace test
