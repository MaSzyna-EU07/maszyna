/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "tools/package/packageevents.h"
#include "tools/package/packageprefabs.h"
#include "tools/package/packagescriptshown.h"
#include "tools/package/packagerecords.h"
#include "world/RailProfileFile.h"
#include "world/worldsource.h"

// a file of the source of the world format opened by eu07-package (docs/world-format-eu07.md, section 13): what it holds, as the tree
// and the texts the window shows, and the edits of the texts of its runs, of a stored file and of the index of a scenario, saved
// through the game's own writers (world/worldsource.h, world/scenarioindex.h)
namespace package_tool {

enum class FileKind {
	// a package: its package file of either form, with the folder of its regions
	package,
	// a file of a region of the binary form away from its package
	region,
	// a stored file (ESFL)
	stored,
	// the index of a scenario (*.scenario.eu07)
	scenarioIndex,
	// a definition of a prefab (ESPF) in the store of the prefabs, source/prefabs/<name>.eu07: shown, the load of the game writes it
	prefab,
	// a profile of the rails (ERPF), source/railprofiles/railprofile_<name>.eu07: its points as text, edited as such, with a preview
	railProfile,
	// a file of the binary form of another kind, or of a newer version this build can't read
	otherBinary,
	// any other text
	text
};

// the 24 bytes ahead of the fields of a file of the binary form (world/worldsourcebinary.h)
struct BinaryHeader {
	std::string magic;
	std::string kind;
	std::uint32_t version{0};
	std::uint32_t flags{0};
	std::uint64_t fieldsSize{0};
	std::uint64_t fileSize{0};
};
// the header of the bytes, none if they aren't of the binary form
std::optional<BinaryHeader> ReadBinaryHeader(std::string_view bytes);

// whether the file is one of statements, by its name
bool HoldsStatements(std::string_view name);
// the text with line ends of "\n", given those of the original: a line which was there gets the end it had, another one the end most lines
// have
std::string WithLineEndsOf(std::string_view original, std::string_view text);
// whether the text has a word the game reads, comments and white space aside
bool GameReads(std::string_view text);

// what a node of the tree stands for
enum class NodeType {
	// what the package file says
	header,
	// the text of the scenario the package stands for
	standsFor,
	// a file of a region of the package, or the file of a region opened alone: the text of its runs
	regionFile,
	// a run of a region
	run,
	// the file a stored file holds, the index, a text
	file
};

struct Node {
	NodeType type{NodeType::file};
	int depth{0};
	std::string label;
	// a run: its place in the order of the package (or among the runs of a region opened alone); a region file: its place in
	// Document::Regions()
	std::size_t index{0};
};

// a region file of a package, as the package file lists it, and its runs
struct RegionEntry {
	std::string name;
	bool surroundings{false};
	std::uint64_t region{0};
	std::vector<std::size_t> runs;
	std::optional<BinaryHeader> binary;
};

// the text of a byte string for the window: UTF-8 as it is, other bytes taken as Windows-1250 (the files of the sceneries written
// before UTF-8), each byte to a character and back, so that the bytes come back as they were
bool IsUtf8(std::string_view bytes);
// whether the bytes of a data file are its text in UTF-8, by the game's rule (data_text_to_utf8()): valid UTF-8 without a letter of
// U+0180 to U+07FF, which two capitals of Windows-1250 in a row (D3 AF, "ÓŻ") make and the texts of the data files don't have
bool IsDataUtf8(std::string_view bytes);
// the path with the suffix after its name, or with a number before it (-2, -3...) where a file of that name is there
std::filesystem::path FreePath(std::filesystem::path const &base, std::string_view suffix);
std::string Cp1250ToUtf8(std::string_view bytes);
// false if the text has a character Windows-1250 hasn't
bool Utf8ToCp1250(std::string_view text, std::string &bytes);
// the file which keeps the key of the run of the package in the folder (world_source::KeyFile()), where the folder is in the folder
// source/ of a folder of sceneries; empty otherwise
std::filesystem::path KeyFileOf(std::filesystem::path const &folder);
// the path for a person to read, in UTF-8 with / between its parts whatever the system
std::string PathText(std::filesystem::path const &path);

// why a text file can't be made a stored one by itself, empty where it can: a scenario and a template are converted by the game with the
// scenery they are of
std::string ConversionRefusal(std::filesystem::path const &file);
// where the game looks for the stored file of a text file of a scenery: source/files/<its name in the folder of the sceneries>.eu07; empty
// for a file outside a folder of sceneries
std::filesystem::path StoredFileOf(std::filesystem::path const &file);
// the text file stored there as the game's converter stores it, its statements as records; a stored file which is there is kept as <file>.bak
// (.bak2 and on where there is one already). the text file isn't touched, and the game goes on reading it while it is there. the reason why not otherwise
std::string ConvertTextFile(std::filesystem::path const &file, std::filesystem::path &stored);

// the statements which are text among the pieces now and weren't before, of a map or a definition of a prefab: with one space between
// their words
std::vector<std::string> NewTextsOf(std::vector<world_source_record::Piece> const &before, std::vector<world_source_record::Piece> const &now);

class Document {
public:
	// opens the file (or the folder of a package). returns the empty string on success, the reason why it can't be opened otherwise
	std::string Open(std::filesystem::path const &path);

	FileKind Kind() const { return m_kind; }
	std::filesystem::path const &Path() const { return m_path; }
	// the folder of the package, of a package
	std::filesystem::path const &Folder() const { return m_folder; }
	std::vector<Node> const &Nodes() const { return m_nodes; }
	std::vector<RegionEntry> const &Regions() const { return m_regions; }
	// the node the file opened stands for: the file of a region opened in its package
	std::size_t FirstNode() const { return m_firstNode; }
	// whether the statements of the package are kept as records (version 7 on); false for the texts of the versions before and for the
	// other files
	bool HoldsRecords() const { return m_kind == FileKind::package && m_packageFile.version >= static_cast<int>(world_source_binary::record_version); }
	// the version of the format of the file, 0 for a text, and the newest one of its kind, which a save writes. a package is written
	// whole in the newest version by any save (world_source::package::newest)
	int FormatVersion() const;
	int NewestVersion() const;
	// the newest version among the files of a package, which FormatVersion() gives the oldest of: more than it for a mixture
	int LatestVersion() const;
	bool Outdated() const { return FormatVersion() < NewestVersion(); }
	// what the package holds: its records, the pieces of text with words the game reads, and those with comments alone
	struct Contents {
		std::size_t records{0};
		std::size_t instances{0};
		std::size_t texts{0};
		std::size_t comments{0};
	};
	Contents Count() const;
	// what the last save changed on the way to the records, for the author: the words the game reads to no effect, which are in a comment
	// ahead of their object now, and the statements which stay text, each with the object and the file it is of
	struct SaveNotes {
		std::vector<std::string> passed;
		// the words the game reads as another one, which the record holds, the word in a comment ahead
		std::vector<std::string> readOtherwise;
		std::vector<std::string> texts;

		bool Empty() const { return passed.empty() && readOtherwise.empty() && texts.empty(); }
		void Add(SaveNotes const &other) {
			passed.insert(passed.end(), other.passed.begin(), other.passed.end());
			readOtherwise.insert(readOtherwise.end(), other.readOtherwise.begin(), other.readOtherwise.end());
			texts.insert(texts.end(), other.texts.begin(), other.texts.end());
		}
	};
	SaveNotes const &Notes() const { return m_notes; }
	// whether the file is one of statements to write as a script: a .scn, .scm, .ctr or .inc, as text or stored (packagescript.h)
	bool HoldsScript() const;
	// whether what is written as a script is kept as records in the file, rather than as the text
	bool ScriptIsStored() const { return m_kind == FileKind::stored; }
	// its text in UTF-8 with line ends of "\n"; and the text edited, the lines which were there with the line ends they had
	std::string ScriptText() const;
	std::string EditScript(std::string_view text);
	// the statements a save would write as text though they weren't text in the file: typed or changed, and no record can be made of them.
	// each with one space between its words. a save waits for them; those which were text before stay as they are
	std::vector<std::string> NewTexts() const;
	// whether the statement of the script was text in the file as it was opened, and so doesn't hold a save up
	bool WasText(std::string_view statement) const;
	// the runs of the region (its place in Regions()) with a heading of each, as the script of a map shows them; and their texts edited
	std::vector<ScriptRun> RegionScript(std::size_t region) const;
	// the runs of the region, by their places (Node::index)
	std::vector<std::size_t> RegionRuns(std::size_t region) const;
	std::string EditRegionScript(std::size_t region, std::vector<std::string> const &texts);
	// why one of the runs of the region can't be edited, which its script can't be then either; empty where all can
	std::string RegionReadOnly(std::size_t region) const;
	// where the last word of the record is in the text of its run as the script has it, and the record which is at such a place
	std::size_t ScriptPlace(std::size_t record) const;
	std::optional<std::size_t> RecordAt(std::size_t run, std::size_t place) const;
	// the file as the scenarios include it, relative to the folder of the sceneries, and that folder; empty where it isn't in one
	std::string SceneryFile() const;
	std::filesystem::path SceneryFolderOfScript() const;
	// of the file of a definition of a prefab: the name of its template, as the packages of its folder of sceneries have it
	std::string TemplateName() const;
	// the parameters of the definition as they are declared
	std::vector<world_source_prefab::Declaration> const &DeclaredParameters() const { return m_declared; }
	// after a save of a definition edited: the template as its uses name it, and the definition made of the edit, which nothing uses yet
	struct StoredTemplate {
		std::string file;
		std::uint64_t definition{0};
		// the definition its uses have: the one before the first edit which nothing uses yet
		std::uint64_t before{0};
	};
	std::optional<StoredTemplate> const &Stored() const { return m_stored; }
	// the definition stored is used by the name from now on: the next edit is one of it
	void NameTemplate(std::string name) {
		m_templateName = std::move(name);
		if (m_stored.has_value())
			m_stored->before = m_stored->definition;
	}
	// the names of the templates of the folder of the sceneries (ReadTemplateNames()), with those given here and not saved yet
	TemplateNames TakenTemplateNames() const;
	// a region file of the package as it is on the disk (world_source::ReadStoredRegion()); the reason why it can't be read otherwise
	std::string StoredRegion(std::size_t region, world_source::StoredRegion &result) const;
	// the header of the file, of the binary form
	std::optional<BinaryHeader> const &Binary() const { return m_binary; }
	// why the file can't be shown, empty where it can
	std::string const &Problem() const { return m_problem; }
	// why the file is read only, empty if its texts can be edited (a package of a newer version, one which couldn't be read whole,
	// a file the writer of this build doesn't write the same, ...)
	std::string const &ReadOnly() const { return m_readOnly; }

	// the bytes of the node, edited or not: a run, the file, a region file with the mark of each run, the description of the header
	std::string NodeBytes(Node const &node) const;
	// the text of the node to show (UTF-8)
	std::string NodeText(Node const &node) const;
	// whether the text of the node is shown from Windows-1250
	bool NodeIsCp1250(Node const &node) const;
	// why the node can't be edited, empty if it can
	std::string NodeReadOnly(Node const &node) const;
	// the node edited: its text as the window has it (UTF-8). returns the empty string on success, the reason why the text can't be
	// taken otherwise (a character Windows-1250 hasn't)
	std::string Edit(Node const &node, std::string_view text);
	// edits not saved, an edit not taken (a character Windows-1250 hasn't) among them
	bool Dirty() const { return false == m_runEdits.empty() || m_fileEdit.has_value() || false == m_refusedEdits.empty(); }
	bool Edited(Node const &node) const;
	// the texts edited and not saved, each run with its name ahead of it, in UTF-8
	std::string UnsavedText() const;
	// why an edit isn't taken, which a save waits for; empty where all are
	std::string RefusedEdit() const { return m_refusedEdits.empty() ? std::string{} : m_refusedEdits.begin()->second; }
	void Revert();
	// writes the edits: the package through world_source::write() (the files of the regions edited and the package file, its key
	// cleared as the editor's patch clears it), a stored file through world_source::StoreFile(), the index through scenario_index::
	// Write(). refuses while an edit isn't taken, when the file changed on the disk since it was opened, and an edit of a run the
	// text form couldn't hold (a line of the mark of the runs, the last line end taken away). the first copy of each file replaced in
	// the session is kept (a package's beside its folder, as <folder>.backup/<file>.bak, so that no backup is taken for a package;
	// another file's as <file>.bak), those of a save which changes the version apart, where no later save writes over them
	// (<folder>.format<version>.backup, <file>.format<version>.bak), and the files are put back when the write fails. returns the empty
	// string on success, the reason why nothing was written otherwise
	std::string Save();
	// the package written whole in the newest version without an edit; nothing for one which is in it
	std::string SaveNewest();
	// whether the files of the map of the package are there, from which a compile of the scenario makes the package anew
	bool MapFilesThere() const;

	// the events of a package, in the texts of its runs as edited (none of another file), read by the game's parser of the events
	EventIndex const &Events() const;
	// where the run is: its number and its file (of a region, of a tile of the surroundings)
	std::string RunLabel(std::size_t run) const;
	// the statement of the event as the window shows it (UTF-8), in the encoding of its run as it was opened
	std::string EventText(std::size_t event) const;
	// a name of the texts of the package (an event, a node) as the window shows it (UTF-8)
	std::string ShownName(std::string_view bytes) const;
	// the statement of the event replaced, a new one added, the event taken away: an edit of the run the event is in, saved as any.
	// a statement is taken only when the game's parser takes it (CheckEvent()); a name it refers to that no event or node of the
	// package has gives a warning, as it may be in another package. a new event goes into the run of the first node of the logic it names, or
	// into the last run of the logic of the package, as the scenery editor puts a new node at the end of a map file, ahead of the
	// lines which close the origin and the scale of the run (endscale, endorigin). an edit keeps the place of the event among the
	// events; a new one's place is given (Added). return the empty string on success, the reason why nothing changed otherwise
	std::string EditEvent(std::size_t event, std::string_view statement, std::vector<std::string> &warnings);
	std::string AddEvent(std::string_view statement, std::vector<std::string> &warnings, std::size_t &added);
	std::string DeleteEvent(std::size_t event);

	// the records of a package, in the texts of its runs as edited (none of another file): its statements of the types of records
	// (world/worldsourcerecord.h), each made into its fields by the game's own reading
	RecordIndex const &Records() const;
	// the record with its words as the window shows them (UTF-8)
	world_source_record::Record ShownRecord(std::size_t record) const;
	// the names the record refers to which no record, event or node of the package has, as the window shows them
	std::vector<std::string> UnknownReferences(world_source_record::Record const &record) const;
	// what has the name in the package (the window's text of it): the kind of its record, "event", the type of its node; empty for
	// nothing, where the schema's word for what a field refers to is all there is
	std::string NamedKind(std::string_view name) const;
	// what names the record apart from the records which refer to it (RecordIndex::Referrers()): the nodes with its name among their
	// words, the include directives with it among their parameters, the events which aren't records; each once
	std::vector<EventCaller> OtherCallers(std::size_t record) const;
	// the record replaced by the one edited (its words as the window has them), a new one added, the record taken away: an edit of the
	// run it is in, as the events are (EditEvent()). a record is taken only when its fields are as its form has them and the game's
	// reading of its type reads its statement to the end (world_source_record::Check()); the statement made of the fields
	// (world_source_record::Statement()) replaces the bytes of the record alone. a name no record, event or node of the package has
	// gives a warning. return the empty string on success, the reason why nothing changed otherwise
	std::string EditRecord(std::size_t record, world_source_record::Record const &edited, std::vector<std::string> &warnings);
	std::string AddRecord(world_source_record::Record const &record, std::vector<std::string> &warnings, std::size_t &added);
	std::string DeleteRecord(std::size_t record);

	// the instances of the templates of a package (its include directives, the instance records of a package of version 6) with the
	// definitions of their templates, from the store of the prefabs of its folder of sceneries or the files of the templates there
	PrefabIndex const &Prefabs() const;
	// the values of the parameters of the instance replaced: an edit of the run its directive is in, its directive written anew with
	// one space between its words. returns the empty string on success, the reason why nothing changed otherwise
	std::string EditInstance(std::size_t instance, std::vector<std::string> const &parameters);
	// the instance pointed to another definition of its template: its directive names the template by the name of that definition
	// (or the one of its author; VariantFile() where none is given), its values kept, and the definition is noted for the save to name in its instance record. returns the empty
	// string on success, the reason why nothing changed otherwise
	std::string RepointInstance(std::size_t instance, std::uint64_t definition, std::string_view name = {});
	// the instances pointed to it all at once: the index of the prefabs, which every edit of a run drops, is made anew once. nothing
	// changes where one of them can't be
	std::string RepointInstances(std::vector<std::size_t> const &instances, std::uint64_t definition, std::string_view name = {});
	// a template edited stored as a definition of its own (package_tool::StoreDefinition()), the templates it includes by the definitions
	// this package names, not by those of another one read since
	std::string StoreDefinition(world_source_prefab_records::Body const &body, std::uint64_t &name) const;
	// whether a text typed into one of the bytes is written in Windows-1250, as an edit of a run is
	bool TextIsCp1250(std::string_view bytes) const { return isCp1250(bytes); }
	// the folder of the sceneries the package is in, empty for none
	std::filesystem::path SceneryFolder() const;

	// the points of a profile of the rails, as edited; none of another file, or where the text of the edit doesn't read to points
	std::vector<rail_profile::Point> ProfilePoints() const;

	// the description of the file: its kind, the header of the binary form, what the package file says
	std::string Describe() const;
	// the text of the file for a diff: the description and the text a package stands for, the runs of a region with their marks, the
	// bytes of a stored file, the text of the index
	std::string Cat() const;

private:
	// how long the bytes ahead of the place of the run are in the text of the script
	std::size_t shownLength(std::size_t run, std::size_t place) const;
	std::string open(std::filesystem::path const &path);
	std::string openPackage(std::filesystem::path const &folder, std::filesystem::path const &packageFile, std::filesystem::path const &selected);
	std::string openBinary(std::string const &bytes);
	void openRegionFile(std::string const &bytes);
	void openScenarioIndex(std::string const &bytes);
	void openPrefab(std::string const &bytes);
	std::vector<std::string> const &originalTexts() const;
	void openRailProfile(std::string const &bytes);
	void openStoredScenario(std::string const &bytes);
	void addRunNodes(std::size_t region);
	// the runs of the package by the files of its regions
	void groupRegions(std::filesystem::path const &folder);
	// why a save would change more than the edit, as the writer of this build writes the package file otherwise; empty when it doesn't
	std::string writtenOtherwise(std::filesystem::path const &folder, std::string const &bytes);
	std::string const &originalRun(std::size_t index) const;
	std::string runReadOnly(std::size_t index) const;
	std::string checkRunEdits() const;
	bool isCp1250(std::string_view bytes) const;
	std::string editedBytes(std::string_view original, std::string_view text, std::string &bytes) const;
	std::string changedOnDisk() const;
	void noteRepointed() const;
	// the templates the definition open includes, whatever was opened and forgotten meanwhile: before one is made of its edit
	void noteNested() const;
	// the definitions the package names, those its instances were pointed to among them, whatever was read since it was opened
	std::map<std::string, std::uint64_t, std::less<>> ownDefinitions() const;
	void keepDefinition(world_source_record::Piece const &piece);
	// those of a package of version 6, which has instance records and no other ones: its runs are kept as texts
	std::string readDefinitions();
	std::filesystem::path fileBackup() const;
	std::string backUpOnce(std::filesystem::path const &file, std::filesystem::path const &backup, std::optional<std::string> const &bytes);
	std::string restoredAfter(std::string const &failure, std::vector<std::pair<std::filesystem::path, std::optional<std::string>>> const &replaced) const;
	std::string saveFile();
	std::string savePackage();
	// the files a save of the package replaces or takes away, with their bytes: all of them for a whole one, the regions given and those of
	// an older version otherwise
	std::vector<std::pair<std::filesystem::path, std::optional<std::string>>> replacedFiles(bool whole, std::set<std::pair<bool, std::uint64_t>> const &regions) const;
	// of a stored file: the version its writes make it again in (PiecedWrites), and why one isn't written as it was opened
	int storedWrites() const;
	std::string storedNotWritten() const;
	// the definitions the instance records of the stored file name noted again, whatever was read since it was opened
	void noteStored() const;
	std::string saveStored();
	std::string saveDefinition();
	std::string saveIndex();
	std::string saveRailProfile();
	std::string describePackage() const;
	std::string describeOpenedRegion() const;
	std::string const &runText(std::size_t index) const;
	// the reason why the run can't take an edit, empty if it can
	std::string runEditRefusal(std::size_t run) const;
	// the run edited to the text (the edit dropped when it is the original)
	void setRun(std::size_t run, std::string text);
	// of a package which keeps records: the pieces of the run as edited, set, and the changes of its text, in their order, made in the
	// pieces they are of, all in one pass. the empty string on success, the reason why not otherwise
	std::vector<world_source_record::Piece> const &runPieces(std::size_t run) const;
	void setPieces(std::size_t run, std::vector<world_source_record::Piece> pieces);
	struct RunChange {
		std::size_t begin{0};
		std::size_t end{0};
		std::string bytes;
	};
	std::string replaceInPieces(std::size_t run, std::vector<RunChange> const &changes);
	// the text from begin to end of the run replaced, in its pieces where it has them
	std::string replaceInRun(std::size_t run, std::size_t begin, std::size_t end, std::string_view bytes);
	std::string replaceInRun(std::size_t run, std::vector<RunChange> const &changes);
	// the record put into the pieces of the run where a new one goes; its place among them
	std::size_t insertRecord(std::size_t run, world_source_record::Record record);
	// a line end ahead of the record where it would run into the piece before the place, or into a comment ending it
	static void separate(std::vector<world_source_record::Piece> const &pieces, std::size_t place, world_source_record::Record &record);
	// the words of the record in the encoding of the run; the reason why they can't be otherwise
	std::string encodedRecord(std::size_t run, world_source_record::Record &record) const;
	// a statement put into the run at the place, as a record in a package which keeps them
	std::string addText(std::size_t run, std::size_t place, std::string_view bytes);
	std::string readPieces();
	// the pieces of a stored run, its texts taken apart where the game would read them
	void takePieces(world_source::StoredRunPieces &run, std::vector<world_source_record::Piece> &pieces);
	std::string saveChanges();
	// a text as the pieces a save of the newest version makes of it: its statements as records, the directives of the prefabs noted as
	// their instances. Notes: where what was made of it is told, if anywhere
	static std::vector<world_source_record::Piece> piecesOf(std::string_view text, std::string_view layer = {}, SaveNotes *notes = nullptr);
	// takes the notes of the records made since the last time (world_source_record::TakeCensus())
	static void takeNotes(SaveNotes &notes);
	// the statement in the encoding of the run, checked; the reason why it isn't taken otherwise
	std::string checkedStatement(std::size_t run, std::string_view statement, std::string &bytes, std::vector<std::string> &warnings) const;
	// the statement of the record in the encoding of the run, checked; the reason why it isn't taken otherwise
	std::string checkedRecord(std::size_t run, world_source_record::Record const &record, std::string &bytes, std::vector<std::string> &warnings) const;
	// the texts of the runs as edited, for the indexes of the events and of the records
	std::vector<EventSource> runSources() const;

	std::vector<world_source_prefab::Declaration> m_declared;
	std::vector<world_source_record::Piece> m_definitionPieces;
	// the name of the template of a definition stored, which no package has yet
	std::string m_templateName;
	std::optional<StoredTemplate> m_stored;
	// the definitions the one open includes, noted again before one made of its edit
	std::vector<world_source_prefab::Nested> m_nested;
	FileKind m_kind{FileKind::text};
	std::filesystem::path m_path;
	std::filesystem::path m_folder;
	std::vector<Node> m_nodes;
	std::size_t m_firstNode{0};
	// of a package opened by one of its region files: that region, whose file the description and the text are of
	std::optional<std::size_t> m_openedRegion;
	std::string m_readOnly;
	std::string m_problem;
	std::optional<BinaryHeader> m_binary;

	// of a package: what its package file says, and the package read whole (its runs); of a region opened alone: its runs
	world_source::PackageFile m_packageFile;
	world_source::package m_package;
	std::vector<RegionEntry> m_regions;
	world_source::RegionFile m_regionFile;
	// the edited texts of the runs, by their places in the order of the package (or among the runs of a region opened alone)
	std::map<std::size_t, std::string> m_runEdits;
	// of a package which keeps records: the pieces of the runs edited, whose texts are those above
	std::map<std::size_t, std::vector<world_source_record::Piece>> m_pieceEdits;
	// the texts of the runs as the files hold them, where their pieces give another one: texts of an earlier version made into records
	std::map<std::size_t, std::string> m_storedTexts;
	// those told of the last save, and those made since: as the package was opened, and as it is written
	SaveNotes m_notes;
	SaveNotes m_made;

	// of a definition of a prefab: what it is made of, as the description lists it
	std::string m_prefabFacts;
	// of a stored file: its name and bytes; of a definition of a prefab: its template; of the index and a text: its bytes
	std::string m_storedName;
	std::string m_bytes;
	// of a stored file: whether it holds records (version 7: the files of the catenary, the terrain files), which a save makes again of
	// the edited text
	// the statements which are text in the file as it was opened, sorted; read when they are asked for
	mutable std::optional<std::vector<std::string>> m_originalTexts;
	world_source::StoredRecords m_storedRecords{world_source::StoredRecords::none};
	// of a stored file: the version it was written in. one of version 8 is written again with the instance records of the templates
	// its records named (world_source_prefab::Noted()), as the compile wrote it
	std::uint32_t m_storedVersion{0};
	std::optional<std::string> m_fileEdit;
	// of a stored file and of the index: the bytes of the file as it was opened, which a save checks the disk against
	std::string m_fileBytes;
	// the encoding a text of ASCII takes edited: that of the package (Windows-1250 unless its texts are of UTF-8)
	bool m_cp1250Default{true};
	// why the edits of the nodes weren't taken (by the type and the place of the node), until an edit of the node is taken
	std::map<std::pair<NodeType, std::size_t>, std::string> m_refusedEdits;
	// the files whose first copy of the session was made
	std::set<std::filesystem::path> m_backedUp;
	// the events of the runs as edited, made when asked after an edit
	mutable std::optional<EventIndex> m_events; // NOSONAR(cpp:S8379): a document is used by one thread, of the window or of the command
	// the records of the runs as edited, made when asked after an edit
	mutable std::optional<RecordIndex> m_records; // NOSONAR(cpp:S8379): a document is used by one thread, of the window or of the command
	// the instances of the templates of the runs as edited, made when asked after an edit
	mutable std::optional<PrefabIndex> m_prefabs; // NOSONAR(cpp:S8379): a document is used by one thread, of the window or of the command
	// the definitions the instance records of the package named as it was opened, by the NotedName() of their templates
	std::map<std::string, std::uint64_t, std::less<>> m_definitions;
	// the definitions the instances were pointed to (RepointInstance()), noted again after each read of the package before the save
	std::vector<std::pair<std::string, std::uint64_t>> m_repointed;
};

// what RepointUses() did: how many uses in how many packages; which packages couldn't be, and why; what the saves told of the others
struct RepointedUses {
	std::size_t instances{0};
	std::size_t packages{0};
	std::vector<std::filesystem::path> failed;
	std::vector<std::string> failures;
	Document::SaveNotes notes;
};
// the uses of the template (as they name it) in the packages of the folders pointed to the definition by its name, each package saved with its
// backup as any save
RepointedUses RepointUses(std::string_view file, std::string_view name, std::uint64_t definition, std::vector<std::filesystem::path> const &packages);

} // namespace package_tool
