/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "utilities/parser.h"
#include "world/budgetcategory.h"
#include "world/worldlogiccache.h"
#include "world/worldsourcerecord.h"

// the source of the world format on the plane body (docs/world-format-eu07.md, sections 7 and 13): the map of a scenario in packages,
// split into files by the regions of its logic, in the syntax of .scn. the scenario file stays as it is: its trainsets, its events and
// its time are what scenarios differ in. a package stands for a run of the includes of the scenario file with no statement of the
// scenario between them, and is shared by the scenarios with the same run. each statement is copied byte for byte from the file it
// was read from, with the comments ahead of it; a statement of a node template (*.inc) or of a file included with parameters goes as
// the include directive which made it; the transformations it was read with are written out around it. read in place of the run, the
// package gives the loader the same scenery as the files it was made from
namespace world_source {

// a run of statements of one region read with the same transformations, as it goes into the file of its region
struct run {
	std::uint64_t region{0};
	// the text of the run: the directives of its transformations, its statements, the ends of the transformations
	std::string text;
	// a run of the layer of the surroundings, the model instances nothing can refer to: its region is then the tile of level 13 of
	// the plane body (1024 m) its first instance stands in, and it goes into the folder surroundings/ rather than logic/
	bool surroundings{false};
	// the file of the map the run was read from, as the tape names it: the file a plain include of the scenario opens, whose
	// statements the run holds with those of the files it includes. empty for a run of what the scenario has itself (the directive of
	// a template it includes) and for the rotation the map leaves after it. written after the number of the run on its mark line, so
	// that the editor reads the files of the map from the package and "Export to .scn" writes them anew (world/worldsourceeditor.h)
	std::string layer;
	// what its text is made of, for whoever has it so (an editor of the records themselves): written as they are, the text being theirs
	// (world_source_record::Text()). none: made of the text as it is written
	std::vector<world_source_record::Piece> pieces{};
	// the statements of the instances and the models marked to be kept (world_source_prefab::Instance::keep, world_source_scenery::Kept()),
	// which the text doesn't say: read with it, and put on the same statements where the pieces are made of the text again (write()), so
	// that a save of an editor keeps the marks of what it didn't edit
	std::vector<std::string> kept{};

	friend bool operator==(run const &, run const &) = default;
};

// the package of a map
struct package {
	// the file the first include of the run opens, as the tape names it; the folder of the package is named after it (PackageFolder())
	std::string file;
	// the text of the scenario file the package stands for: its include directives, from the first one to the end of the last one
	std::string stands_for;
	// its runs, in the order the scenery reads them
	std::vector<run> runs;
	// the files the map was read from, their stamps, and the hash of the sources made of them
	std::vector<std::string> files;
	std::vector<world_logic_cache::file_stamp> stamps;
	std::uint64_t source{0};
	// the rotation in effect ahead of the run in the scenario it was recorded from. its runs open with the rotations their statements
	// were read with, whole, and a rotation set ahead of the includes doesn't add to them as an origin would: the package stands for
	// the includes only where the scenario has the same rotation ahead of them
	std::array<float, 3> rotation{};
	// the origin and the scale in effect ahead of the run, where the scenario reads it inside an origin or a scale block of its own
	// (none at the root): its runs open with their origins and scales relative to these, as the loader adds an origin to the one
	// ahead of it and multiplies a scale by the one ahead, so the package stands for the includes only where the scenario has the same
	// ones ahead of them, to the bit
	std::optional<std::array<double, 3>> origin;
	std::optional<std::array<float, 3>> scale;
	// the key of the run of statements on the tape the package is made of (split()), 0 for none: the next split takes the package
	// over while its run has the same key
	std::uint64_t key{0};
	// taken over from the package written before, whose files hold it already: the header alone, its runs not made again
	bool taken{false};
	// the files of the map its runs were read from (run::layer), in their order; the package file lists them, and write() takes them
	// from the runs
	std::vector<std::string> layers;
	// the files of the suspensions of the catenary its directives read ("catenary <file> endcatenary"), as they name them, relative to
	// the folder of the sceneries: read past the tape, they're added to files by whoever stamps the package, so that a change of one
	// makes the package out of date
	std::vector<std::string> catenaries;
	// the form of its files: binary (version 5, world/worldsourcebinary.h), as written with world.binary.standalone, or the text of
	// versions 3 and 4. read_header() and ReadPackage() set it, and write() writes the package in it
	bool binary{false};
	// a package of the binary form written in the newest version of its files (world_source_binary::NewestVersion()) whatever it was
	// before and whatever it holds: each run as its pieces, its statements of the types of records as records and what is left of it as
	// pieces of text. the files of the regions which aren't there in that version are written too, whichever regions are asked for, so
	// that no mixture of versions stays behind. a save of an editor asks for it; a compile writes what its settings say
	bool newest{false};
	// the model of its tracks the editor keeps in the package file (world_source_binary::model_version), none where empty. it goes through
	// a read and a write as it is; the text form holds none
	std::string model;
	// the budget categories of the models of its records, by their names (budget_category::ModelKey()), each model once. write() adds
	// those its records name and it doesn't hold, where their names tell a category, and leaves those it holds as they are. a package
	// file with any is of version 9
	std::map<std::string, budget_category::Category, std::less<>> categories{};
};

// gives the bytes of the file of the name (as the tape names it); false if it can't be read
using file_reader = std::function<bool(std::string const &Name, std::string &Bytes)>;

// what a split made of the scenario recorded on the tape: the packages of its maps, and the runs of includes which got none, each the
// file its first include opens and why (one of templates only, one leaving an origin or a scale of the scenario open, ...). a run
// which stands for the same text as an earlier one of the scenario, with the same transformations ahead, shares its package
struct split_result {
	std::vector<package> packages;
	std::vector<std::pair<std::string, std::string>> skipped;
	// the files the packages and the scenario read as files, as the tape names them, in the order of their names: those of the
	// templates and of the other includes whose directives the packages keep (given parameters, read inside a statement, the text
	// terrain files), and the files of the runs which got no package; not a file whose statements a package holds wherever it is read.
	// of the runs read, not of those taken over (earlier_packages), whose files the split which made their packages stored
	std::vector<std::string> readAsFiles;
};

// what a statement of the scenery made, as the loader notes it for the layer of the surroundings (sections 9 and 11: instances and
// prefabs in tiles of level 13)
enum class surroundings_part : std::uint8_t {
	// nothing of the surroundings: a statement of the logic, or a transformation
	none,
	// a model instance nothing can refer to: it goes into the layer of the surroundings on its own
	instance,
	// geometry with no logic (a shape, lines): it goes there only as a part of a template instance, a prefab, as geometry outside a
	// template may be the terrain, which has layers of its own (section 9)
	geometry
};
struct statement_surroundings {
	surroundings_part part{surroundings_part::none};
	// the tile it stands in (surroundings_tile), 0 if it has none
	std::uint64_t tile{0};
};

// the packages written before, which a split takes over where the run of statements of a map is as it was then, after an edit of
// another part of the scenery (docs/world-format-eu07.md, section 10, E2)
struct earlier_packages {
	// the hash of the build, which goes into the keys: what a package is made of its run may change with any version
	std::uint64_t engine{0};
	// the places on the tape the outermost parser opened its includes at (parser_tape::writer::includes()): the include entries
	// there go into the keys without their places in the scenario file, which an edit ahead of them moves
	std::vector<std::size_t> includes;
	// the headers (read_header()) of the packages written before of the maps whose first include opens the file, those whole and
	// with the files of their maps as their stamps say, to the time, with the source hash of the settings of the load
	// (EarlierPackages())
	std::function<std::vector<package>(std::string const &File)> read;
};

// splits the maps of the scenario recorded on the tape (whole, with its include entries; see parser_tape::writer::include) into their
// packages. returns the empty string on success, the reason why the scenario can't be split otherwise
// Surroundings: what each statement of the table made; the statements past its end are of the logic. a model instance of the
// surroundings goes into the layer of the surroundings, in the tile it stands in, and so does a template instance (the include of a
// template, or of a file given parameters) made of model instances and geometry of the surroundings and of transformations alone, in
// the tile of the first of them. the rest stays in the logic
// Earlier: given, each package gets the key of its run of statements, a hash of its entries on the tape, the statements of the table
// it holds and the one after it, the names of the files of the tape and the build, and a run whose key, first file and text in the
// scenario file are those of the package written before (Earlier.read) is taken over (package::taken) rather than read off the tape
// again: the same key stands for the same package
std::string split(std::string_view Tape, std::vector<std::string> const &Files, world_logic_cache::statement_table const &Table, file_reader const &Read, split_result &Result, std::vector<statement_surroundings> const &Surroundings = {},
                  earlier_packages const *Earlier = nullptr);
// the tile of the layer of the surroundings at the point, in metres of the scenery: of level 13 of the plane body (1024 m), 0 outside
// the square of the plane
std::uint64_t surroundings_tile(double X, double Z);
// the text with its line ends "\r\n" as "\n", as a package holds the text of the scenario it stands for (split())
std::string LfLineEnds(std::string_view Text);

// the folder a package of a map was named before: in the folder source/ of the folder of the sceneries, the file the first include
// of the map opens, relative to the folder of the sceneries, without the extension, with .eu07 after it. the packages are kept apart
// from the files of the sceneries, as the caches are. empty for a file outside the folder of the sceneries. still read
// (PackageFolders()), no longer written: scenarios which include the same map with other directives wrote over each other's package
std::string folder_name(std::string_view Sceneryfolder, std::string_view File);
// the folder of the package: that of folder_name() with the hash of the text the package stands for and of the rotation ahead of it,
// eight hexadecimal digits, ahead of .eu07 (source/baltyk/mod/tory_skm.1a2b3c4d.eu07). the scenarios which include the map with the
// same directives share it, the others get packages of their own. empty for a file outside the folder of the sceneries
std::string PackageFolder(std::string const &sceneryFolder, package const &header);
// the folders there are of the packages of the maps whose first include opens the file: those named by PackageFolder(), in the order
// of their names, then the one named by folder_name(), as packages were named before
std::vector<std::string> PackageFolders(std::string const &sceneryFolder, std::string const &file);
// the file of the key of the run of the package in the folder (package::key), kept beside the shared segments of the logic in the folder
// logic/ of the sceneries rather than in the package: the key depends on the scenario and the build which made the package, the
// package's bytes don't. WriteKey() writes it with the source hash of the package, which it holds for that package only
std::string KeyFile(std::string const &sceneryFolder, std::string const &packageFolder);
bool WriteKey(std::filesystem::path const &File, package const &Package);
// the headers of the packages written before of the maps whose first include opens the file, each in the folder of its name
// (PackageFolder()), which split() can take over (earlier_package()), with their keys kept (KeyFile())
std::vector<package> EarlierPackages(std::string const &sceneryFolder, std::string const &file, world_logic_cache::load_settings const &settings);
// the file of a region in the folder of the package; region 0 is the file of the statements of the whole package. .scm in the text
// form, .eu07 in the binary one
std::string region_file_name(std::uint64_t Region, bool Binary = false);
// the file of a tile of the surroundings in the folder of the package
std::string surroundings_file_name(std::uint64_t Tile, bool Binary = false);

// what write() did with the files of a package
struct write_counts {
	std::size_t written{0}; // new or changed
	std::size_t kept{0}; // already there with the same bytes, left as they were
	std::size_t removed{0}; // there, but no longer of the package
};
// writes the package into its folder in its form (package::binary): the package file, the text it stands for (in a file of its own in
// the text form, in the package file in the binary one) and the file of each region. a file which holds
// its bytes already is left as it is, the others are written through a file beside them renamed over them, and the files of the
// regions the package no longer has are removed. onlyRegions: when given, only the files of these regions (of the surroundings or not,
// and the region) are written, those of the others are taken as they are in the folder, unread; the package file written before then
// stays until the new one is renamed over it, if the package has the regions it lists, so a write cut short leaves a package that
// reads. returns the empty string on success, the reason of the failure otherwise
std::string write(std::string const &Folder, package const &Package, write_counts *Counts = nullptr, std::set<std::pair<bool, std::uint64_t>> const *onlyRegions = nullptr);
// what the package file says of a package: the text it stands for, its files, their stamps, the hash of its sources and the key of
// its run; false if there's no package of this version
bool read_header(std::string const &Folder, package &Header);
// the header of the package in the folder, if split() can take it over: its files are all there, and the files of its map are as the
// stamps it holds say (the package file holds them), with its source hash under the settings, as a load checks them
// (world_logic_cache::sources_current())
std::optional<package> earlier_package(std::string const &Folder, world_logic_cache::load_settings const &Settings);
// the text of the map the package holds: the runs of all its regions in their order. returns the empty string on success, the reason
// why it can't be read otherwise
std::string read(std::string const &Folder, std::string &Text);
// the same, and where its runs come from in it (include_substitute::places)
std::string read(std::string const &Folder, std::string &Text, std::vector<include_substitute::run_place> &Places);
// the whole package in the folder: its header (read_header()) and its runs, each of its region or its tile of the surroundings, as
// write() takes them. returns the empty string on success, the reason why it can't be read otherwise
std::string ReadPackage(std::string const &folder, package &result);

// the text the parser reads in place of the includes of a scenario from the include of the file on (cParser::substituteIncludes):
// a package of the file in the folder of the sceneries (the first of PackageFolders() which fits), when it stands for that very
// text (its line ends as "\r\n" or "\n", either), was made with the transformations the scenario has ahead of the include (Ahead:
// the rotation, and the origin and the scale of the blocks of the scenario open there), and is current with the settings of the load.
// none otherwise, with the reason in the log. AbsentMaps (world.binary.standalone): a package which stands alone (Standalone()) is
// read whatever its stamps, made with the same settings. Records: given the folder of the package, whether the load takes it from its
// records (world/worldload.h) rather than from its text; the substitute is then empty, its include passed over
std::optional<include_substitute> substitute(std::string const &Sceneryfolder, std::string const &File, std::string_view Text, world_logic_cache::context const &Ahead,
                                             world_logic_cache::load_settings const &Settings, bool AbsentMaps = false,
                                             std::function<bool(std::string const &Folder)> const &Records = {});

// the stored files (docs/world-format-eu07.md, section 13, "The stored files"): each file the packages and the scenario read as a
// file (split_result::readAsFiles, the files of the catenary) in the binary form beside the packages, so that a scenery whose files are
// gone but the scenario file loads. the parser reads a file from there when it isn't on the disk (cParser::ReadStoredFiles()).
// StoredFileName: the stored file of the file, as the tape names it: in the folder source/files/ of the folder of the sceneries, the
// file relative to that folder with .eu07 after it; empty for a file outside the folder of the sceneries
std::string StoredFileName(std::string const &sceneryFolder, std::string const &file);
// whether a stored file holds the statements of the types of records as records: none, its bytes as they are (version 5); made, as
// records where it holds any (version 7); or newest, as made but in version 7 whatever it holds (a file with no statement of the types
// of records as one text, its bytes as they are): a save of the scenery editor, which leaves no file of an older version behind
enum class StoredRecords { none, made, newest };
// writes the bytes of the file (Name: relative to the folder of the sceneries) into its stored file (Path), unless that holds them
// already; counted into Counts. with Records made (the caller's choice: the files of the catenary and the terrain files, where the
// writes make records; a save of a file that holds records) the statements of the types of records go in as records
// (world_source_record::RecordPieces()) with the line ends inside them, the rest as text, its line ends "\n", in a stored file of
// version 7, where it holds any. returns the empty string on success, the reason of the failure otherwise
// Model: the model of the tracks of the file (package::model); not given, the one the stored file has already stays
std::string StoreFile(std::string const &path, std::string_view name, std::string_view bytes, write_counts &counts, StoredRecords records = StoredRecords::none,
                      std::optional<std::string_view> model = std::nullopt);
// the bytes of the file its stored file (Path) holds; false if there's none, or it can't be read. of a stored scenario
// (StoreScenario()), its text with the runs put back from the packages, their line ends "\n"
bool ReadStoredFile(std::string const &path, std::string &bytes);
// the same of the bytes of a stored file or a stored scenario kept elsewhere (a version of it); Path: where it belongs, whose folder of
// the sceneries has the packages of a scenario. returns the empty string on success, the reason why it can't be read otherwise
std::string StoredText(std::string const &path, std::string_view packed, std::string &bytes);
// the name and the bytes of the file a stored file holds, from the bytes of the stored file; of one of version 7 its records as their
// statements; Records (given): made for one of version 7, which a save keeps. returns the empty string on success, the reason why it
// can't be read otherwise
std::string UnpackStoredFile(std::string_view packed, std::string &name, std::string &bytes, StoredRecords *records = nullptr);
// the pieces of the file a stored file holds, from the bytes of the stored file, as they are held: of one of version 7 and on its texts,
// records with the line ends inside their statements and instance records (version 8); of an older one its bytes as one text. Version:
// of the stored file. returns the empty string on success, the reason why it can't be read otherwise
std::string StoredFilePieces(std::string_view packed, std::uint32_t &version, std::vector<world_source_record::Piece> &pieces);
// writes the bytes of a file of the binary form (packed already) into the file of the path, unless it holds them already; counted into
// Counts. returns the empty string on success, the reason of the failure otherwise
std::string StorePacked(std::string const &path, std::string_view packed, write_counts &counts);
// the bytes of the file; false if it can't be read
bool ReadBytes(std::string const &path, std::string &bytes);
// the texts a file of the binary form holds as text rather than as records, for the check that none holds a statement as text
// (eu07-package scan): the pieces of text of the runs of a region file and of a stored file (their whole texts before the records), the
// text parts of a stored scenario. a file of another type (a package file, a definition of a prefab, an index) holds none here.
// returns the empty string on success, the reason why the file can't be read otherwise
std::string HeldTexts(std::string_view packed, std::vector<std::string> &texts);
// after a save of an editor, which writes the newest version (package::newest, StoredRecords::newest): the line of the log where the
// file (What: the package, the stored scenario, ...; Name: its name) was of an older version before (Was: 3 and 4 the text form of a
// package), none where it was of the newest one or wasn't there
void LogNewerVersion(std::string_view what, std::string_view name, std::optional<std::uint32_t> was, std::uint32_t type);
// a package of the scenario for its stored scenario: its folder relative to the folder of the sceneries, and the text it stands for
struct stored_run {
	std::string folder;
	std::string standsFor;
};
// the stored scenario (docs/world-format-eu07.md, section 13, "The stored scenario"): the scenario file (Name: relative to the folder
// of the sceneries) into its stored file (Path), so that the scenario loads with its file gone too, unless that holds the same already.
// what isn't of a run of the packages (Runs) is held as text, its line ends "\n"; each place the scenario has the text a package
// stands for, by the name of the package. the statements of the types of records go in as records (version 7) as Records says, the
// caller's choice: made where the writes make them (world_source_record::Making()) or for a save which keeps them, newest for a save
// of the scenery editor, which writes version 7 whatever the scenario holds. counted into Counts; returns the empty string on success,
// the reason of the failure otherwise. Model: the model of the tracks of the scenario itself (package::model); not given, the one the
// stored scenario has already stays
std::string StoreScenario(std::string const &path, std::string_view name, std::string_view bytes, std::vector<stored_run> const &runs, write_counts &counts,
                          StoredRecords records = StoredRecords::none, std::optional<std::string_view> model = std::nullopt);
// the model of the tracks the stored scenario or the stored file (Path) holds, empty for none
std::string StoredModel(std::string const &path);
// the packages of the stored scenario of the file (Path), each with the text it stands for now, in the order the scenario has them and
// each once: what StoreScenario() takes to store the scenario anew, as the editor saved it. returns the empty string on success, the
// reason of the failure otherwise
std::string StoredScenarioRuns(std::string const &path, std::vector<stored_run> &runs);
// where a file of the folder of the sceneries is on the disk (FileOnDisk())
using disk_path = std::function<std::string(std::string const &)>;
// the scenario (relative to the folder of the sceneries) is stored only: its file isn't there, and its stored scenario is. a starter's
// copy of it ($ ahead of its name) is taken for the scenario it was made of
bool StoredOnly(std::string const &sceneryFolder, std::string_view scenario, disk_path const &onDisk);
// the text of the scenario (relative to the folder of the sceneries): of its file, or of its stored scenario where the file isn't there
// (eu07 -scenario-text). false if neither can be read
bool ScenarioText(std::string const &sceneryFolder, std::string_view scenario, disk_path const &onDisk, std::string &bytes);
// the scenarios that are stored only (StoredOnly()) of the folder source/files/ of the folder of the sceneries, relative to that, in the
// order of their names: those the launcher lists beside the scenario files. not a starter's copy
std::vector<std::string> StoredOnlyScenarios(std::string const &sceneryFolder, disk_path const &onDisk);

// the text of the runs of one region (or of one tile of the surroundings), as its file holds them, and the runs back from such
// texts, in their order
std::string region_text(package const &Package, std::uint64_t Region, bool Surroundings = false);
std::string join_regions(std::vector<std::string> const &Regiontexts, std::string &Text);

// the settings a package of a map is made and read with (its source hash): the defaults, whatever those of the load, as none of them
// changes what the package holds (docs/world-format-eu07.md, section 13): the text put ahead of the scenario and its trainsets concern
// the scenario file; the planet (world.planet) places what the text of the map says; the traction (loadtraction) and the classic
// trees (treegenx.classic) are of the templates, whose directives the package keeps and the parser reads as it reads them in the
// files; a load with world.source uses no binary terrain file of the scenery (.sbt), as the package holds that geometry, and the
// terrain files of a terrain directive, which the package keeps, are read or not as the load has it (file.binary.terrain). the
// compiler writes no package of a load whose tape misses statements of the map (no traction, includes of terrain left out for a
// binary terrain file)
world_logic_cache::load_settings MapSettings();

// stage E3 of the world format (docs/world-format-eu07.md, section 10): the package as the source of its map. a package of the header
// (read_header()) stands alone when none of the files of its map (package::layers) is there. with world.binary.standalone it is then
// their only source, read in place of them whatever its stamps (substitute()), and the compiler doesn't write it anew from a load
// without them
bool Standalone(package const &header);

// the files of a package read from their bytes alone, for the tool which shows them and edits the runs (tools/package)

// whether a line of the text starts with the mark of the runs (//$x), which a run of a package can't hold: read from the text form,
// the line would be taken for the start of a run
bool HoldsRunMark(std::string_view text);
// what a package file of either form says: the header as read_header() gives it (the text it stands for of the binary form only, a
// file of its own in the text form), its version, the count of its runs and the files of its regions
struct PackageFile {
	package header;
	int version{0};
	std::uint64_t runs{0};
	std::vector<std::string> regions;
};
// returns the empty string on success, the reason why the bytes can't be read otherwise
std::string ReadPackageFile(std::string_view bytes, PackageFile &result);
// a run of a region file: its place in the order of the package, the file of the map it was read from (run::layer) and its text
struct RegionRun {
	std::size_t index{0};
	std::string layer;
	std::string text;
};
// a region file: of the surroundings or the logic, the region (or the tile), and its runs in their order. the binary form holds the
// region; the text form doesn't, its name does
struct RegionFile {
	bool surroundings{false};
	std::uint64_t region{0};
	std::vector<RegionRun> runs;
};
// the runs of the bytes of a region file of either form. returns the empty string on success, the reason why it can't be read otherwise
std::string ReadRegionFile(std::string bytes, RegionFile &result);
// a piece of a run as a region file of version 7 holds it: a text, an instance record or a record, and its bytes among the fields of
// the file, from the kind of the piece on
struct StoredPiece {
	world_source_record::Piece piece;
	std::size_t begin{0};
	std::size_t end{0};
};
struct StoredRunPieces {
	std::size_t index{0};
	std::string layer;
	std::vector<StoredPiece> pieces;
};
// what a region file of the binary form holds, for the tool which shows it as it is: its version, its size on the disk, its fields
// unpacked and the pieces of its runs, one of text each before version 6
struct StoredRegion {
	int version{0};
	std::size_t packedSize{0};
	std::string fields;
	std::vector<StoredRunPieces> runs;
};
// returns the empty string on success, the reason why the bytes can't be read otherwise
std::string ReadStoredRegion(std::string_view bytes, StoredRegion &result);
// the runs as the region file of the text form holds them, each after its mark line
std::string RegionFileText(std::vector<RegionRun> const &runs);

// whether one of the include directives of the scenario (its text, not that of the files it includes) opens a file of the folder of
// the sceneries with a package (PackageFolders()) which can be read there: it stands for a part of the text of the scenario, and it is
// current or its map files are gone (Standalone()). such a scenario is read from its packages with world.source.read; the memo of the
// stamps (world_logic_cache::use_stamp_memo()) is to be set first
bool IncludesPackages(std::string const &sceneryFolder, std::string const &scenarioText);

} // namespace world_source
