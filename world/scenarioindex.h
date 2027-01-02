/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cstdint>
#include <filesystem>
#include <functional>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "utilities/functionref.h"

// the index of a scenario for the starters (docs/world-format-eu07.md, section 13, "The index of a scenario"): what the built-in
// launcher and StarterNG read of a scenario, written beside the packages of its maps, so that a starter lists the trainsets of the
// scenario when the files of its maps aren't there. a file of its own, with a version: a reader skips the keys it doesn't know and
// refuses a newer version
namespace scenario_index {

// the version of the text form, which a starter reads (eu07 -scenario-index), and of the layout of the fields of the file of the binary
// form, which is the file of the index (a file of the text form, written before, is read too)
constexpr int formatVersion{1};
constexpr std::uint32_t layoutVersion{2};

// a vehicle of a trainset, as the launcher reads it (launcher/scenery_scanner.cpp)
struct Vehicle {
	std::string name;
	// the folder, the skin and the .mmd, as written
	std::string folder;
	std::string skin;
	std::string mmd;
	float offset{0.f};
	std::string driver{"nobody"};
	// the couplings, and the parameters written after them ("3.<parameters>")
	unsigned int coupling{0};
	std::string parameters;
	int loadCount{0};
	std::string loadType{"none"};

	bool operator==(Vehicle const &) const = default;
};

// a trainset, as the launcher reads it, and where it stands
struct Trainset {
	// the file it is written in, relative to the folder of the sceneries, as the scenario names it: the scenario file for its own
	std::string file;
	// its lines in that file, from its keyword to its end
	int firstLine{0};
	int lastLine{0};
	// the name and the track in lower case, as the launcher reads them
	std::string name;
	std::string track;
	float offset{0.f};
	float velocity{0.f};
	bool reversed{false};
	std::vector<Vehicle> vehicles;
	// the line //$o among its lines, after "//$o ", as written (the last one of them)
	std::string description;
	// its sections assignment ... endassignment as written, with every language they are given in, none without one: for the launcher,
	// which writes the trainset anew (trainset_statement() in launcher/scenery_scanner.h). not kept in an index
	std::string assignment;

	bool operator==(Trainset const &) const = default;
};

// a line of a file starting with //$ (//$i image, //$n name, //$d description, //$l category, //$f link, //$o trainset and the
// others), after the //$, as written
struct Mark {
	int line{0};
	std::string text;

	bool operator==(Mark const &) const = default;
};

// what the launcher reads of a file: its trainsets and its marks
struct FileContents {
	std::vector<Trainset> trainsets;
	std::vector<Mark> marks;
};

// the table a name of the logic is looked up in, as the events and the other nodes refer to it
enum class NameKind : std::uint8_t { track, traction, memoryCell, model, sound, event, launcher };

// a name of the logic of the scenario and the region of the statement that made what it names (world_logic_cache::statement_region()), 0
// for a statement of the whole package. one a name of a kind: of a repeated name, the item the tables of the simulation find by it (the
// later in the order of the files, basic_table::insert()), with the region of its own statement
struct Name {
	NameKind kind{NameKind::track};
	std::string name;
	std::uint64_t region{0};
	// a model instance nothing refers to but the events whose effect is kept for a model not made (lights, visible, texture, a part
	// turned or moved: simulation/keptmodels.h): the streaming may make it only around the camera, if it is a plain model
	bool streamed{false};

	bool operator==(Name const &) const = default;
};

struct Index {
	// the scenario file, relative to the folder of the sceneries
	std::string scenario;
	// those of the scenario file
	std::vector<Mark> marks;
	// those of the scenario file, then those of each file it includes plainly (include <file> end), in the order of the includes
	std::vector<Trainset> trainsets;
	// the files the packages of the maps of the scenario hold, relative to the folder of the sceneries: a starter takes them as there
	std::vector<std::string> held;
	// the files the scenario and the packages of its maps read from their stored files when they aren't there (world.binary.standalone,
	// world/worldsource.h), relative to the folder of the sceneries: the stored files no index lists are read by no scenario
	// (world_source_editor::UnreadStoredFiles()). none in an index written without the switch, or before the indexes listed them
	std::optional<std::vector<std::string>> stored;
	// the names of the logic by their kind and name, so that a load by regions finds the region of what an event names rather than
	// binding the regions of a name ahead (layout 2). none in an index written by the editor, or before; not in the text a starter reads
	std::vector<Name> names;

	bool operator==(Index const &) const = default;
};

// gives the bytes of the file of the name, relative to the folder of the sceneries; false if it can't be read. FileReading: the one a
// function is given, only called before it returns
using FileReading = function_ref<bool(std::string const &name, std::string &bytes)>;
using FileReader = std::function<bool(std::string const &name, std::string &bytes)>;
// the reader of the files of the folder of the sceneries: a file from the disk (onDisk: where a file of the folder is on it), or from its
// stored file or stored scenario where it isn't there (world_source::ScenarioText())
FileReader SceneryFiles(std::string sceneryFolder, std::function<std::string(std::string const &)> onDisk);

// what the launcher reads of the bytes of a file (launcher/scenery_scanner.cpp), the trainsets with the file given
FileContents ReadText(std::string const &bytes, std::string_view file);
// the index of the scenario, read through the reader. held: the files the packages of its maps hold. earlier: the index written
// before, which gives the trainsets of a file that can't be read any more. returns the empty string on success, the reason otherwise
std::string Make(std::string const &scenario, FileReading read, std::vector<std::string> held, Index const *earlier, Index &result);
// the file of the index of the scenario: source/<scenario without .scn>.scenario.eu07 in the folder of the sceneries
std::string FileName(std::string_view sceneryFolder, std::string_view scenario);
// the index in the text form, and back. Text(): its fields only, as eu07-package edits them. StarterText(): what a starter reads
// (eu07 -scenario-index), with the time, atmo and config statements of the scenario file and the bytes of each file of its trainsets
// other than the scenario file put back from the files through the reader; none of a file it can't read. Parse() passes over those,
// gives the text without their lines in fields where asked (what Text() of the index is to equal), and returns the empty string on
// success, the reason otherwise
std::string Text(Index const &index);
std::string StarterText(Index const &index, FileReading read);
std::string Parse(std::string_view text, Index &result, std::string *fields = nullptr);
// the index as the file of the binary form holds it (world/worldsourcebinary.h, the kind ESIX), and back from the bytes of a file of either
// form. Decode() returns the empty string on success, the reason otherwise (a newer layout or version refused); layoutRead: where asked, the
// layout of the binary form read, 0 for the text form
std::string Bytes(Index const &index);
std::string Decode(std::string_view bytes, Index &result, std::uint32_t *layoutRead = nullptr);
// the file of the index written whole (in the binary form), and read (of either form). both return the empty string on success, the
// reason otherwise
std::string Write(std::filesystem::path const &path, Index const &index);
std::string Read(std::filesystem::path const &path, Index &result);
// a scenario stored only made anew of its text (the wizard of a new scenery, eu07-package store): its stored scenario
// (world_source::StoreScenario()), of no packages, with the model of its tracks (empty for none), and its index. the scenario is relative
// to the folder of the sceneries. returns the empty string on success, the reason otherwise
std::string StoreNew(std::string const &sceneryFolder, std::string const &scenario, std::string_view text, std::string_view model);

} // namespace scenario_index
