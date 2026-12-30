/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "utilities/parser.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/crashdump_format.h"
#include "utilities/filesopenedahead.h"
#include "utilities/utilities.h"

#include "scene/scenenodegroups.h"
#include "scene/scenelayers.h"
#include "world/worldsourcelimits.h"

#include "application/modelview.h"
#include <algorithm>
#include <atomic>
#include <format>
#include <iterator>
#include <unordered_map>
#include <utility>

/*
    MaSzyna EU07 locomotive simulator parser
    Copyright (C) 2003  TOLARIS

*/

/////////////////////////////////////////////////////////////////////////////////////////////////////
// cParser -- generic class for parsing text data.

namespace
{
inline bool startsWithBOM(const std::string &s)
{
	return s.size() >= 3
		&& static_cast<unsigned char>(s[0]) == 0xEF
		&& static_cast<unsigned char>(s[1]) == 0xBB
		&& static_cast<unsigned char>(s[2]) == 0xBF;
}

// reads the file in one go into the buffer. returns: false if it can't be read
// the parsers of this thread read a scenery ahead of its load (cParser::ReadAhead())
bool &reading_ahead()
{
	thread_local bool ahead{false};
	return ahead;
}

// the reader of the files that aren't on the disk (cParser::ReadStoredFiles()), set by the load and read by the parsers of any thread
std::atomic<cParser::stored_file_reader> &storedFiles()
{
	static std::atomic<cParser::stored_file_reader> reader{nullptr};
	return reader;
}

// its check (cParser::StoredThere()), set with it
std::atomic<cParser::stored_file_check> &storedChecks()
{
	static std::atomic<cParser::stored_file_check> check{nullptr};
	return check;
}

bool readWholeFile(std::filesystem::path const &Name, std::string &Buffer)
{
	std::ifstream file(Name, std::ios_base::binary);
	auto opened{Name.string()};
	if (file.fail())
	{
		// named in another case than it's on the disk
		if (auto const cased{FileCased(Name.string())}; false == cased.empty())
		{
			file.clear();
			file.open(cased, std::ios_base::binary);
			opened = cased;
		}
	}
	if (file.fail())
	{
		return false;
	}
	files_opened_ahead::Opened(opened);
	auto const size{file.rdbuf()->pubseekoff(0, std::ios_base::end)};
	file.rdbuf()->pubseekoff(0, std::ios_base::beg);
	if (size > 0 && static_cast<std::uintmax_t>(size) < Buffer.max_size())
	{
		Buffer.resize(static_cast<std::size_t>(size));
		file.read(Buffer.data(), static_cast<std::streamsize>(Buffer.size()));
		Buffer.resize(static_cast<std::size_t>(std::max<std::streamsize>(0, file.gcount())));
	}
	else if (size != 0)
	{
		// not a file which can be read, e.g. a directory, which some systems allow to open
		return false;
	}
	return true;
}
} // namespace

// the recording an outermost parser makes. the side effects of the includes happen in the parsers of the included files, which don't
// know the outermost one, so it is lent to them while the outermost parser reads a token
struct parser_tape_recorder
{
	parser_tape::writer *tape { nullptr };
};

namespace
{
// the recorder of the outermost parser reading a token on this thread, if any
parser_tape_recorder *&active_recorder()
{
	thread_local parser_tape_recorder *recorder{nullptr};
	return recorder;
}

// notes a side effect of an include in the recording being made, if any
void record_side_effect(parser_tape::entry_kind const Kind)
{
	if (auto const *recorder{active_recorder()}; recorder != nullptr)
	{
		recorder->tape->side_effect(Kind);
	}
}

// a file the scenery depends on, into the list of files of the tape being recorded
void record_file(std::string const &Name)
{
	if (auto const *recorder{active_recorder()}; recorder != nullptr)
	{
		recorder->tape->file(Name);
	}
}

// an include opened, in the recording being made, if any; true if it went in
bool record_include(std::string_view const Parent, std::string_view const File, parser_tape::include_entry const &Entry)
{
	auto const *recorder{active_recorder()};
	if (recorder == nullptr)
	{
		return false;
	}
	recorder->tape->include(Parent, File, Entry);
	return true;
}

// lends the recorder to the parsers of the included files for the time of one read, and takes it back
class recorder_scope
{
  public:
	explicit recorder_scope(parser_tape_recorder *Recorder) { active_recorder() = Recorder; }
	~recorder_scope() { active_recorder() = m_previous; }
	recorder_scope(recorder_scope const &) = delete;
	recorder_scope &operator=(recorder_scope const &) = delete;

  private:
	parser_tape_recorder *m_previous{active_recorder()};
};
} // namespace

// constructors
cParser::cParser(std::string const &Stream, buffertype const Type, std::string const &Path, bool const Loadtraction, std::vector<std::string> Parameters, bool allowRandom)
    : allowRandomIncludes(allowRandom), LoadTraction(Loadtraction), mPath(Path)
{
	// store to calculate sub-sequent includes from relative path
	if (Type == buffertype::buffer_FILE)
	{
		mFile = Stream;
		// the file being parsed (a scenery, a vehicle's .fiz, a .mmd...), for a crash report of the loading; the file it
		// was included from comes back when this parser is done
		mPreviousFileActivity = crashdump::ActivityText(crashdump::Activity::file);
		mFileActivitySet = true;
		crashdump::SetActivity(crashdump::Activity::file, Stream);
	}
	mName = mPath + mFile;
	// reset pointers and attach proper type of buffer
	switch (Type)
	{
	case buffer_FILE:
	{
		// the file is read in one go, tokens are then extracted straight from the memory
		// a file of the data of a model opened by itself (eu07 -model) is read from there before the game's own
		auto const own{model_view::InOwnData(Path + Stream)};
		std::filesystem::path const name{own.empty() ? Path + Stream : own};
		// read before in the loading of the scenery (load_cache)
		if (auto const kept{load_cache::file(Path + Stream)}; kept != nullptr)
		{
			mText.open(*kept);
		}
		else
		{
		std::string text;
		auto read{readWholeFile(name, text)};
		if (auto const stored{storedFiles().load()}; false == read && stored != nullptr)
		{
			// not on the disk: the file the store keeps of it, if it keeps one
			read = stored(Path + Stream, text);
		}
		if (read && load_cache::enabled())
		{
			// the copy for the cache only when there is one (a scenery loading): later reads don't copy each file they read
			load_cache::keep_file(Path + Stream, text);
		}
		if (read)
		{
			mText.open(std::move(text));
		}
		else
		{
			mText.fail();
		}
		}
		// content of *.inc files is potentially grouped together
		if (Stream.size() >= 4 && ToLower(Stream.substr(Stream.size() - 4)) == ".inc" && false == reading_ahead())
		{
			mIncFile = true;
			scene::Groups.create();
			record_side_effect(parser_tape::entry_kind::group_create);
		}
		break;
	}
	case buffer_TEXT:
	{
		mText.open(Stream);
		break;
	}
	default:
	{
		break;
	}
	}
	if (mText.failed())
	{
		// only a file fails to open, named by the folder and its name
		ErrorLog("Failed to open file \"" + Path + Stream + "\"");
	}
	// set parameter set if one was provided
	if (false == Parameters.empty())
	{
		parameters.swap(Parameters);
	}
}

cParser::cParser(parser_tape::reader &Tape) : m_replay{&Tape}
{
}

void cParser::ReadAhead(bool const Ahead)
{
	reading_ahead() = Ahead;
}

bool cParser::ReadingAhead()
{
	return reading_ahead();
}

void cParser::ReadStoredFiles(stored_file_reader const Reader, stored_file_check const Check)
{
	storedChecks() = Check;
	storedFiles() = Reader;
}

bool cParser::ReadStored(std::string const &Name, std::string &Bytes)
{
	auto const stored{storedFiles().load()};
	return stored != nullptr && stored(Name, Bytes);
}

bool cParser::StoredThere(std::string const &Name)
{
	if (auto const check{storedChecks().load()}; check != nullptr)
		return check(Name);
	std::string bytes;
	return ReadStored(Name, bytes);
}

// destructor
cParser::~cParser()
{
	if (m_recorder != nullptr && mIncludeParser != nullptr)
	{
		// the files still open close here, and their side effects go into the recording too
		recorder_scope const scope{m_recorder.get()};
		mIncludeParser = nullptr;
	}
	if (m_replay != nullptr)
	{
		// what the files still open did as they closed
		replaySideEffects();
	}
	if (mFileActivitySet)
	{
		crashdump::SetActivity(crashdump::Activity::file, mPreviousFileActivity);
	}

	if (true == mIncFile)
	{
		// wrap up the node group holding content of processed file
		scene::Groups.close();
		record_side_effect(parser_tape::entry_kind::group_close);
	}
	if (true == mRecordedInclude)
	{
		record_side_effect(parser_tape::entry_kind::include_end);
	}
	if (true == mLayerFile)
	{
		// content of the processed file ended, following nodes belong to the parent layer again
		scene::Layers.close();
	}
	if (true == mInstanceFile)
	{
		scene::Layers.instance_end();
	}
}

template <> glm::vec3 cParser::getToken(bool const ToLower, char const *Break)
{
	// NOTE: this specialization ignores default arguments
	getTokens(3, false, "\n\r\t  ,;[]");
	glm::vec3 output;
	*this >> output.x >> output.y >> output.z;
	return output;
};

template <> cParser &cParser::operator>>(std::string &Right)
{

	if (true == this->tokens.empty())
	{
		return *this;
	}

	Right = std::move(this->tokens.front());
	this->tokens.pop_front();

	return *this;
}

template <> cParser &cParser::operator>>(bool &Right)
{

	if (true == this->tokens.empty())
	{
		return *this;
	}

	Right = this->tokens.front() == "true" || this->tokens.front() == "yes" || this->tokens.front() == "1";
	this->tokens.pop_front();

	return *this;
}

template <> std::string cParser::getToken<std::string>(bool const ToLower, const char *Break)
{
	// does what the generic version would, minus the trip of the token through the queue
	if (true == m_autoclear)
	{
		tokens.clear();
	}
	std::string token;
	if (false == tokens.empty())
	{
		*this >> token;
	}
	else
	{
		readToken(token, ToLower, Break);
	}
	return token;
}

template <> bool cParser::getToken<bool>(bool const ToLower, const char *Break)
{

	auto const token = getToken<std::string>(true, Break);
	return token == "true" || token == "yes" || token == "1";
}

// methods
cParser &cParser::autoclear(bool const Autoclear)
{

	m_autoclear = Autoclear;
	if (mIncludeParser)
	{
		mIncludeParser->autoclear(Autoclear);
	}

	return *this;
}

bool cParser::getTokens(unsigned int Count, bool ToLower, const char *Break)
{
	if (true == m_autoclear)
	{
		// legacy parser behaviour
		tokens.clear();
	}
	std::string token; 
	for (auto i = static_cast<unsigned int>(tokens.size()); i < Count; ++i)
	{
		readToken(token, ToLower, Break);
		if (token.empty())
		{
			// no more tokens
			break;
		}
		tokens.emplace_back(std::move(token));
		// collect parameters
	}
	if (tokens.size() < Count)
		return false;
	else
		return true;
}

void cParser::stripFirstTokenBOM(std::string& token, bool ToLower, const char* Break) {
	if (!mFirstToken) return;
	mFirstToken = false;

	if (startsWithBOM(token)) {
		token.erase(0, 3);
		mText.trimTokenBegin(3);
	}

	// if first "token" was standalone BOM, read the next real token (avoid recursion)
	if (token.empty() && mText.hasChar()) {
		// readToken will not re-enter BOM stripping because mFirstToken is now false
		readToken(token, ToLower, Break);
	}
}

void cParser::substituteParameters(std::string& token, bool ToLower) {
	if (parameters.empty()) return;

	// Replace occurrences of "(pN)" anywhere in token.
	// Keep behavior: if missing parameter -> "none".
	size_t pos = 0;
	while ((pos = token.find("(p", pos)) != std::string::npos) {
		const size_t close = token.find(')', pos);
		if (close == std::string::npos) break; // malformed -> stop like old behavior (it would substr weirdly)

		const std::string idxStr = token.substr(pos + 2, close - (pos + 2));
		token.erase(pos, close - pos + 1);

		auto const nr = static_cast<size_t>(std::atoi(idxStr.c_str()));
		std::string repl = nr >= 1 && nr - 1 < parameters.size()
			? parameters[nr - 1]
			: std::string("none");

		// a template giving (p1)(p1) to the next one doubles the word at each: past the limit the rest of it is left out
		bool const cut{repl.size() + token.size() > world_source_limits::most_word};
		if (cut)
		{
			ErrorLog(std::format("Bad include: a word with its parameters put in is longer than {} characters, the rest of it is left out (\"{}\", line {})", world_source_limits::most_word, mName, mText.line()));
			token.resize(pos);
			repl.resize(std::min(repl.size(), world_source_limits::most_word - std::min(pos, world_source_limits::most_word)));
		}
		const size_t insertPos = pos;
		token.insert(insertPos, repl);

		if (ToLower) {
			// Lowercase only what we inserted (same intent as original)
			for (size_t i = insertPos; i < insertPos + repl.size(); ++i) {
				token[i] = word_reader::toLowerChar(token[i]);
			}
		}

		pos = insertPos + repl.size(); // continue after inserted text
		if (cut) return;
	}
}

void cParser::skipIncludeBlock() {
	// mimic original: while token != "end" readToken(true)
	std::string t;
	std::streamoff last{-1};
	do {
		last = mText.tokenBegin();
		readToken(t, true);
	} while (t != "end" && !t.empty());
	mOpenParameter = t.empty() ? last : -1;
}

// leaves the include of a terrain file out where the terrain comes from elsewhere; true if it did
bool cParser::leaveTerrainOut(cParser &srcParser, std::string const &includefile, std::string const &layername) const {
	// the thread reading ahead doesn't look at the state of the binary terrain, which the load sets
	if (false == reading_ahead() && true == Global.file_binary_terrain_state) {
		WriteLog("SBT found, ignoring: " + includefile);
		readParameters(srcParser); // preserve original side-effect: still consume parameters
		++Global.file_binary_terrain_skipped;
		record_side_effect(parser_tape::entry_kind::terrain_skipped);
		if (sceneryLayers)
		{
			// the file is still a part of the scenery, even though its content comes from the binary terrain file
			scene::Layers.layer(scene::Layers.open(layername, include_site())).binary = true;
			scene::Layers.close();
		}
		return true;
	}

	if (Global.test.skip_assets()) {
		// a test run without the assets (test.noassets) leaves the terrain files out unread, as the game does when the geometry
		// comes from the binary terrain above. they hold the terrain and the decoration: triangles, lines, model instances
		WriteLog("Terrain include: " + includefile + " left out (test.noassets)");
		readParameters(srcParser); // the parameters of the include go with it
		return true;
	}
	return false;
}

// replays the tape of the include recorded before in place of the file, if there is one; true if it did
bool cParser::takeIncludeTape(std::string const &includefile, std::vector<std::string> const &includeparameters) {
	if (mTapes)
	{
		if (auto tape{mTapes(includefile, includeparameters)}; tape != nullptr)
		{
			// the tape of the include recorded before stands in for the file, nothing of it goes into a tape being recorded
			mIncludeTape = std::move(tape);
			mIncludeParser = std::make_shared<cParser>(*mIncludeTape);
			mIncludeParser->autoclear(m_autoclear);
			return true;
		}
	}
	return false;
}

// opens the file of the include with a parser of its own
void cParser::openIncludeFile(std::string const &includefile, std::vector<std::string> includeparameters) {
	auto const parentname{Name()};
	mIncludeParser = std::make_shared<cParser>(
		includefile, /*buffer_FILE*/ static_cast<buffertype>(/*buffer_FILE*/ 0), mPath, LoadTraction, std::move(includeparameters)
	);
	mIncludeParser->allowRandomIncludes = allowRandomIncludes;
	mIncludeParser->mIncludes = mIncludes;
	mIncludeParser->mIncludeDepth = mIncludeDepth + 1;
	mIncludeParser->mRewrite = mRewrite;
	if (mRewrite && mIncludeParser->mText.size() > 0)
	{
		if (auto text{mRewrite(includefile, mIncludeParser->parameters)}; text.has_value())
		{
			mIncludeParser->mText.open(std::move(*text));
		}
	}
	mIncludeParser->autoclear(m_autoclear);
	// the file is a part of the scenery whether it gives tokens or not (an include of includes, an empty one, a missing one)
	record_file(mIncludeParser->Name());
	{
		// the directive and the file it opened, for the source of the world format, which copies the files (world/worldsource.h)
		auto const site{include_site()};
		parser_tape::include_entry entry;
		entry.placed = false == site.fixed;
		if (entry.placed)
		{
			entry.begin = site.span.begin;
			entry.end = site.span.end;
		}
		entry.templated = mIncludeParser->mIncFile;
		entry.parameters = false == mIncludeParser->parameters.empty();
		entry.empty = mIncludeParser->mText.size() == 0;
		mIncludeParser->mRecordedInclude = record_include(parentname, mIncludeParser->Name(), entry);
	}

	if (mIncludeParser->mText.size() == 0) {
		ErrorLog("Bad include: can't open file \"" + includefile + "\"");
	}
}

// tells the scenery layers of the file of the include
void cParser::openIncludeLayer(std::string const &includefile, std::string const &layername) const {
	mIncludeParser->sceneryLayers = true;
	// content of an included scenery file forms a layer of its own. *.inc files are node templates
	// reused all over the scenery, so their content stays in the layer of the file which includes them
	if (mIncludeParser->mIncFile)
	{
		scene::Layers.template_used(includefile);
		// include of a template made directly by a layer file is handled by the editor as a whole. templates
		// included by that template are a part of it
		if (auto const site{include_site()}; false == site.fixed && scene::Layers.instance() == 0 && mIncludeParser->mText.size() > 0)
		{
			scene::Layers.instance_begin(includefile, site.span);
			mIncludeParser->mInstanceFile = true;
		}
	}
	else if (mIncludeParser->mText.size() > 0)
	{
		auto site{include_site()};
		site.parameters = false == mIncludeParser->parameters.empty();
		scene::Layers.open(layername, site);
		mIncludeParser->mLayerFile = true;
	}
}

// whether the file an include names may be opened: only one in the folder of the simulator
bool cParser::includeAllowed(std::string_view const includefile) const {
	// the loader puts the includes of the terrain files ahead of the next token, in a text with no folder of its own: named from
	// the folder of the scenery, which is the code's and may be anywhere (in the tests an absolute one). the names are read in
	// lowercase, the folder may have capitals
	std::string_view const scenery{Global.asCurrentSceneryPath};
	if (auto const inscenery{false == scenery.empty() && includefile.size() >= scenery.size() &&
	                         std::ranges::equal(includefile.substr(0, scenery.size()), scenery, {}, word_reader::toLowerChar, word_reader::toLowerChar)};
	    mPath.empty() && inscenery)
	{
		return DataPathAllowed(scenery, includefile.substr(scenery.size()));
	}
	return DataPathAllowed(mPath, includefile);
}

cParser::includes_count &cParser::includesCount() {
	if (mIncludes == nullptr)
	{
		mIncludes = std::make_shared<includes_count>();
	}
	return *mIncludes;
}

cParser::random_set_scope::random_set_scope(cParser &Parser) : m_parser{Parser}
{
	if (auto &includes{m_parser.includesCount()}; ++includes.sets == 1)
	{
		includes.firstSetFile = m_parser.fullName();
		includes.firstSetLine = m_parser.Line();
	}
}

cParser::random_set_scope::~random_set_scope()
{
	--m_parser.mIncludes->sets;
}

bool cParser::random_set_scope::taken() const
{
	auto &includes{*m_parser.mIncludes};
	if (includes.sets <= world_source_limits::most_open_sets)
	{
		return true;
	}
	if (false == std::exchange(includes.setsTold, true))
	{
		ErrorLog(std::format(R"(Bad random set: the sets from line {} of the file "{}" on have no "]", some of them aren't read as sets)", includes.firstSetLine, includes.firstSetFile));
	}
	return false;
}

// counts an include directive among those being read for the time of its reading
class cParser::directive_scope
{
  public:
	explicit directive_scope(cParser &Parser) : m_parser{Parser}
	{
		if (auto &includes{m_parser.includesCount()}; ++includes.directives == 1)
		{
			includes.firstDirective = &m_parser;
			includes.firstLine = m_parser.mText.line();
		}
	}
	~directive_scope() { --m_parser.mIncludes->directives; }
	directive_scope(directive_scope const &) = delete;
	directive_scope &operator=(directive_scope const &) = delete;

  private:
	cParser &m_parser;
};

// whether the include directive just counted is read as one: the parameters of an include go up to its end, so where ends are missing
// the directives after it are read inside one another. past the limit they're words like any others. told of once for each file the
// loader reads
bool cParser::directiveTaken() const {
	auto &includes{*mIncludes};
	if (includes.directives <= world_source_limits::most_open_directives)
	{
		return true;
	}
	if (false == std::exchange(includes.endsTold, true))
	{
		ErrorLog(std::format(R"(Bad include: the includes from line {} of the file "{}" on have no end, some of them aren't opened)", includes.firstLine, includes.firstDirective->mName));
	}
	return false;
}

// whether one more include is opened: not one of a file which includes itself, nor any past the limits. told of once for each file the
// loader reads
bool cParser::includeTaken(std::string_view const includefile) {
	using namespace world_source_limits;
	auto &includes{includesCount()};
	if (mIncludeDepth >= most_include_depth)
	{
		if (false == std::exchange(includes.deepTold, true))
		{
			ErrorLog(std::format(R"(Bad include: "{}" is included {} files deep in "{}", it isn't opened. does a file include itself?)", includefile, mIncludeDepth, mName));
		}
		return false;
	}
	if (++includes.opened > most_includes)
	{
		if (false == std::exchange(includes.manyTold, true))
		{
			ErrorLog(std::format("Bad include: more than {} files are included, \"{}\" and those after it aren't opened", most_includes, includefile));
		}
		return false;
	}
	return true;
}

void cParser::startIncludeFromParser(cParser& srcParser, bool /*ToLower*/, std::string includefile) {
	replace_slashes(includefile);

	if (const bool allowTraction =
			true == LoadTraction ||
			(false == contains(includefile, "tr/") && false == contains(includefile, "tra/"));
		!allowTraction) {
		// skip include block until "end" (original behavior in token-mode include)
		skipIncludeBlock();
		return;
	}
	// the name comes from the data: an include leading out of the folder of the simulator isn't opened. its parameters go with
	// it, off the parser which gave the name: for a file read by its lines (.fiz) that's one of the line alone
	if (false == includeAllowed(includefile))
	{
		readParameters(srcParser);
		return;
	}

	// layers are named by their files relative to the scenery folder; the terrain files (.txtf) come from includes made up by
	// the loader, relative to the folder of the simulator
	auto layername{mPath + includefile};
	layername = (layername.starts_with(Global.asCurrentSceneryPath) ? layername.substr(Global.asCurrentSceneryPath.size()) : includefile);

	const bool isTerrain = contains(includefile, "_ter.scm");
	if (isTerrain && leaveTerrainOut(srcParser, includefile, layername)) {
		return;
	}

	if (Global.ParserLogIncludes && isTerrain)
		WriteLog("including terrain: " + includefile);

	auto includeparameters{readParameters(srcParser)};
	if (false == includeTaken(includefile))
	{
		return;
	}
	if (takeIncludeTape(includefile, includeparameters)) {
		return;
	}
	if (m_recorder != nullptr)
	{
		// an include of the outermost file: where the runs of the map and of the scenario part on the tape (world_logic_cache::split_tape)
		m_recorder->tape->mark_include();
	}
	openIncludeFile(includefile, std::move(includeparameters));
	if (sceneryLayers)
	{
		openIncludeLayer(includefile, layername);
	}
}

bool cParser::substituteInclude(std::string includefile)
{
	if (!mSubstitution || allowRandomIncludes || mIncludeBegin < 0 || mFile.empty() || static_cast<std::size_t>(mIncludeBegin) >= mText.size())
	{
		return false;
	}
	replace_slashes(includefile);
	auto const begin{static_cast<std::size_t>(mIncludeBegin)};
	auto substitute{mSubstitution(mPath + includefile, std::string_view{mText.text()}.substr(begin))};
	if (false == substitute.has_value())
	{
		return false;
	}
	// the directives it stands for are passed over, their lines counted as the reading of them would count them
	mText.passTo(begin + substitute->length);
	mIncludeParser = std::make_shared<cParser>(substitute->text, buffer_TEXT, mPath, LoadTraction);
	mIncludeParser->mFile = std::move(substitute->name);
	mIncludeParser->mName = mPath + mIncludeParser->mFile;
	mIncludeParser->mIncludes = mIncludes;
	mIncludeParser->mIncludeDepth = mIncludeDepth + 1;
	mIncludeParser->mRunPlaces = std::move(substitute->places);
	// the includes the text keeps (the templates) are rewritten as those of the files it stands for would be
	mIncludeParser->mRewrite = mRewrite;
	mIncludeParser->autoclear(m_autoclear);
	return true;
}

// describes the include directive being processed, for the scenery layer bookkeeping
scene::include_site cParser::include_site() const
{
	scene::include_site site;
	// the directive can be rewritten on scenery save only if we know where it is, and it sits in a layer file
	site.fixed = mIncludeBegin < 0 || mFile.empty() || mIncFile;
	if (false == site.fixed)
	{
		site.span = {mIncludeBegin, mText.tokenEnd()};
	}
	return site;
}

// tells of an include without its end which took the lines after it for its parameters, up to the end of the file or to an end of
// something else, with another include on the way. one in the last line takes nothing
void cParser::tellMissingEnd(std::streamoff const From, std::size_t const Line)
{
	auto const last{std::exchange(mOpenParameter, -1)};
	// for the include this one stands in the parameters of, if there is one
	if (std::exchange(mIncludeInside, true))
	{
		ErrorLog(std::format(R"(Bad include: the one in line {} of the file "{}" has no end ahead of the next include, what follows it is read as its parameters)", Line, mName));
		return;
	}
	if (last <= From || mText.position() < static_cast<std::streamoff>(mText.size()) || static_cast<std::size_t>(last) > mText.size())
	{
		return;
	}
	if (std::string_view{mText.text()}.substr(static_cast<std::size_t>(From), static_cast<std::size_t>(last - From)).find('\n') != std::string_view::npos)
	{
		ErrorLog(std::format(R"(Bad include: the one in line {} of the file "{}" has no end, the rest of the file is read as its parameters)", Line, mName));
	}
}

bool cParser::handleIncludeIfPresent(std::string_view const token, bool ToLower, const char* Break) {
	if (false == token.starts_with("include")) {
		return false;
	}
	directive_scope const directive{*this};
	if (false == directiveTaken()) {
		return false;
	}
	// token-mode include: token == "include"
	if (expandIncludes && token == "include") {
		mIncludeBegin = mText.tokenBegin();
		mIncludeLine = mText.line();
		auto const begin{mText.tokenBegin()};
		auto const line{mText.line()};
		mIncludeInside = false;
		std::string includefile;
		if (allowRandomIncludes)
			includefile = deserialize_random_set(*this);
		else
			readToken(includefile, ToLower);

		if (false == substituteInclude(includefile))
			startIncludeFromParser(*this, ToLower, std::move(includefile));
		tellMissingEnd(begin, line);

		// the caller reads the next token in place of the directive
		return true;
	}

	// line-mode HACK: Break == "\n\r" and line begins with "include"
	if (std::strcmp(Break, "\n\r") == 0 && token.starts_with("include")) {
		mIncludeBegin = -1; // the directive is parsed out of a line of text, its exact location isn't known
		cParser includeparser(std::string(token.substr(7)));
		std::string includefile;
		if (allowRandomIncludes)
			includefile = deserialize_random_set(includeparser);
		else
			includeparser.readToken(includefile, ToLower);

		startIncludeFromParser(includeparser, ToLower, std::move(includefile));

		return true;
	}

	return false;
}

void cParser::readToken(std::string &out, bool ToLower, const char *Break)
{
	if (m_replay != nullptr)
	{
		replayToken(out);
		return;
	}
	if (m_recorder == nullptr)
	{
		readTokenSource(out, ToLower, Break);
		return;
	}
	// the reads the parser makes for itself on the way (the name and the parameters of an include) aren't recorded, only what
	// comes out to the reader
	recorder_scope const scope{m_recorder.get()};
	++m_recordDepth;
	readTokenSource(out, ToLower, Break);
	--m_recordDepth;
	if (m_recordDepth == 0)
	{
		recordToken(out);
	}
}

namespace
{
// what the reader may ask the parser about the token read last, for the tape
parser_tape::state parser_state(cParser const &Parser)
{
	parser_tape::state result;
	result.line = Parser.Line();
	result.line_main = Parser.LineMain();
	result.begin = Parser.TokenBegin();
	result.end = Parser.TokenEnd();
	result.layer_file = Parser.InLayerFile();
	return result;
}
} // namespace

void cParser::startRecording(parser_tape::writer &Tape)
{
	m_recorder = std::make_shared<parser_tape_recorder>();
	m_recorder->tape = &Tape;
	Tape.begin(Name(), parser_state(*this));
}

void cParser::recordFile(std::string const &Name) const
{
	if (m_recorder != nullptr && mIncludeTape == nullptr)
	{
		m_recorder->tape->file(Name);
	}
}

void cParser::SkipUntil(std::string_view const Endmark)
{
	// the tokens on the way are left out of the recording as the parser's own reads are; the side effects of the includes among
	// them still go in
	auto const recording{m_recorder != nullptr && m_recordDepth == 0};
	if (recording)
	{
		++m_recordDepth;
	}
	auto token{getToken<std::string>()};
	while (false == token.empty() && token != Endmark)
	{
		token = getToken<std::string>();
	}
	if (recording)
	{
		--m_recordDepth;
		recordToken(token);
	}
}

void cParser::recordToken(std::string const &Token) const
{
	if (Token.empty() || mIncludeTape != nullptr)
	{
		// the end of the data: the replay ends where the tape does. or a token of a tape replayed in place of an include
		return;
	}
	m_recorder->tape->token(Token, fullName(), parser_state(*this));
}

void cParser::replaySideEffects()
{
	using enum parser_tape::entry_kind;
	while (true)
	{
		switch (m_replay->next_kind())
		{
		case group_create:
			scene::Groups.create();
			break;
		case group_close:
			scene::Groups.close();
			break;
		case terrain_skipped:
			++Global.file_binary_terrain_skipped;
			break;
		default:
			// a token, a text, or the end
			return;
		}
		m_replay->pop();
	}
}

void cParser::replayToken(std::string &out)
{
	replaySideEffects();
	if (m_replay->next_kind() != parser_tape::entry_kind::token)
	{
		// the end of the tape, or text the reader didn't ask for: the data ends here
		out.clear();
		mReplayEnded = true;
		return;
	}
	out = m_replay->next_text();
	m_replay->pop();
	mReplayPosition = static_cast<std::streamoff>(m_replay->consumed());
}

parser_tape::state const &cParser::replayState() const
{
	return m_replay->current();
}

std::string_view cParser::headerText(std::size_t const Words)
{
	if (m_replay != nullptr)
	{
		replaySideEffects();
		if (m_replay->next_kind() != parser_tape::entry_kind::text)
		{
			return {};
		}
		auto const text{m_replay->next_text()};
		m_replay->pop();
		return text;
	}
	if (mIncludeTape != nullptr)
	{
		// the text of the tape replayed in place of an include
		return mIncludeParser->headerText(Words);
	}
	// the text up to the end of the given word
	auto const text{remainingTextSource()};
	constexpr std::string_view breaks{"\n\r\t ;"};
	std::size_t position{0};
	for (std::size_t word = 0; word < Words; ++word)
	{
		position = std::min(text.find_first_not_of(breaks, position), text.size());
		position = std::min(text.find_first_of(breaks, position), text.size());
	}
	auto const header{text.substr(0, position)};
	if (m_recorder != nullptr)
	{
		m_recorder->tape->text(header);
	}
	return header;
}

void cParser::readTokenSource(std::string &out, bool ToLower, const char *Break)
{
	// an include directive gives no token of its own: the token after it is read in its place. in a loop rather than by a call for
	// each directive, so that a long run of them giving nothing (missing files, empty ones, ones left out) doesn't use up the stack
	do
	{
		if (mIncludeParser)
		{
			mIncludeParser->readToken(out, ToLower, Break);
			if (out.empty())
			{
				mIncludeParser = nullptr;
				mIncludeTape = nullptr;
				mText.read(out, ToLower, Break, skipComments);
			}
		}
		else
		{
			mText.read(out, ToLower, Break, skipComments);
		}

		// NOTE: the checks repeat what the called methods test first, to skip the calls for vast majority of the tokens
		if (mFirstToken)
		{
			stripFirstTokenBOM(out, ToLower, Break);
		}

		if (false == parameters.empty())
		{
			substituteParameters(out, ToLower);
		}
		// nothing shorter, nor starting with another letter, can be an include directive
	} while (out.size() >= 7 && out[0] == 'i' && handleIncludeIfPresent(out, ToLower, Break));
}

// the checker of the records of an include directive reads the same tokens: readInclude() in world/worldsourcechecks.cpp
std::vector<std::string> cParser::readParameters(cParser &Input)
{

	std::vector<std::string> includeparameters;
	std::string parameter;
	auto last{Input.mText.tokenBegin()};
	Input.readToken(parameter, false); // w parametrach nie zmniejszamy
	while (parameter.empty() == false && parameter != "end")
	{
		last = Input.mText.tokenBegin();
		includeparameters.emplace_back(parameter);
		Input.readToken(parameter, false);
	}
	Input.mOpenParameter = parameter.empty() ? last : -1;
	return includeparameters;
}

void cParser::injectString(const std::string &str)
{
	if (m_replay != nullptr)
	{
		// the tape holds the tokens of the injected text already, where they came out
		return;
	}
	if (mIncludeParser)
	{
		mIncludeParser->injectString(str);
	}
	else
	{
		mIncludeParser = std::make_shared<cParser>(str, buffer_TEXT, "", LoadTraction, std::vector<std::string>(), allowRandomIncludes);
		mIncludeParser->autoclear(m_autoclear);
		mIncludeParser->sceneryLayers = sceneryLayers;
	}
}

int cParser::getProgress() const
{
	auto const size{static_cast<std::streamoff>(m_replay != nullptr ? m_replay->size() : mText.size())};
	auto const position{m_replay != nullptr ? mReplayPosition : mText.position()};
	return (size > 0 ? static_cast<int>(position * 100 / size) : 100);
}

int cParser::getFullProgress() const
{

	int progress = getProgress();
	if (mIncludeParser)
		return progress + (100 - progress) * mIncludeParser->getProgress() / 100;
	else
		return progress;
}

std::size_t cParser::countTokens(std::string const &Stream, std::string const &Path)
{

	return cParser(Stream, buffer_FILE, Path).count();
}

std::size_t cParser::count()
{

	std::string token;
	size_t count{0};
	do
	{
		token.clear();
		readToken(token, false);
		++count;
	} while (false == token.empty());

	return count - 1;
}

void cParser::addCommentStyle(std::string const &Commentstart, std::string const &Commentend)
{

	mText.addCommentStyle(Commentstart, Commentend);
}

// returns name of currently open file, or empty string for text type stream
std::string cParser::Name() const
{
	return fullName();
}

std::string const &cParser::fullName() const
{
	if (m_replay != nullptr)
	{
		return m_replay->file_name(replayState().file);
	}
	if (mIncludeParser)
	{
		return mIncludeParser->fullName();
	}
	return mName;
}

// returns number of currently processed line
std::size_t cParser::Line() const
{
	if (m_replay != nullptr)
	{
		return replayState().line;
	}
	if (mIncludeParser)
	{
		return mIncludeParser->Line();
	}
	else
	{
		return mText.line();
	}
}

namespace
{

// the place of the line of the text of a package by the places of its runs (cParser::Place())
std::string packagePlace(std::string const &Package, std::vector<include_substitute::run_place> const &Places, std::size_t const Line)
{
	// the last run which starts on the line or before
	auto const after{std::ranges::upper_bound(Places, Line, std::ranges::less{}, &include_substitute::run_place::line)};
	if (after == Places.begin())
	{
		return std::format(R"(file "{}" (line {}))", Package, Line);
	}
	auto const &run{*std::prev(after)};
	auto const line{run.regionLine + (Line - run.line)};
	if (run.file.empty())
	{
		return std::format(R"(file "{}/{}" (line {}))", Package, run.region, line);
	}
	return std::format(R"(file "{}" in "{}/{}" (line {}))", run.file, Package, run.region, line);
}

} // namespace

std::string cParser::Place(std::size_t const Line) const
{
	// the innermost parser, and the innermost of those on the way to it which read the text of a package
	auto const *inner{this};
	cParser const *package{mRunPlaces.empty() ? nullptr : this};
	while (inner->m_replay == nullptr && inner->mIncludeParser)
	{
		inner = inner->mIncludeParser.get();
		if (false == inner->mRunPlaces.empty())
		{
			package = inner;
		}
	}
	if (package == nullptr)
	{
		return std::format(R"(file "{}" (line {}))", Name(), Line);
	}
	if (package == inner)
	{
		return packagePlace(package->mName, package->mRunPlaces, Line);
	}
	return std::format(R"(file "{}" (line {}), included from {})", inner->fullName(), Line, packagePlace(package->mName, package->mRunPlaces, package->mIncludeLine));
}

int cParser::LineMain() const
{
	if (m_replay != nullptr)
	{
		return replayState().line_main;
	}
	// the text of a package (its runs placed) isn't the scenario: no line of it is one of the scenario's
	return (mIncludeParser || false == mRunPlaces.empty()) ? -1 : static_cast<int>(mText.line());
}

std::streamoff cParser::TokenBegin() const
{
	if (m_replay != nullptr)
	{
		return replayState().begin;
	}
	return mIncludeParser ? mIncludeParser->TokenBegin() : mText.tokenBegin();
}

std::streamoff cParser::TokenEnd() const
{
	if (m_replay != nullptr)
	{
		return replayState().end;
	}
	return mIncludeParser ? mIncludeParser->TokenEnd() : mText.tokenEnd();
}

bool cParser::InLayerFile() const
{
	if (m_replay != nullptr)
	{
		return replayState().layer_file;
	}
	return mIncludeParser ? mIncludeParser->InLayerFile() : (false == mFile.empty() && false == mIncFile);
}

cParser::TemplateInstance cParser::RootTemplate()
{
	for (auto *parser{this}; parser != nullptr; parser = parser->mIncludeParser.get())
	{
		if (false == parser->mIncFile)
		{
			continue;
		}
		// a parser opened for the file is a new instance of it: the first time it's asked about, it gets the next number
		if (parser->templateNumber == 0)
		{
			parser->templateNumber = ++templatesNumbered;
		}
		return {parser->templateNumber, parser->mFile};
	}
	return {};
}

std::string_view cParser::remainingText(std::vector<std::string const *> *Parameters) const
{
	// with a tape every token goes through it, none is taken straight from the text
	if (taped())
	{
		return {};
	}
	return remainingTextSource(Parameters);
}

std::string_view cParser::remainingTextSource(std::vector<std::string const *> *Parameters) const
{
	if (false == tokens.empty())
	{
		return {};
	}
	// each parser on the way gets to change the tokens of the file being read
	auto const *source{this};
	while (true)
	{
		if ((false == source->parameters.empty() && Parameters == nullptr) || false == source->skipComments || false == source->mText.standardComments())
		{
			return {};
		}
		if (Parameters != nullptr)
		{
			for (auto const &parameter : source->parameters)
			{
				Parameters->push_back(&parameter);
			}
		}
		if (source->mIncludeParser == nullptr)
		{
			break;
		}
		source = source->mIncludeParser.get();
	}
	// NOTE: the first token of a file is left to the regular code, which deals with the byte order mark
	return source->mFirstToken ? std::string_view{} : source->mText.rest();
}

std::string_view cParser::remainingTextToSkip(std::vector<std::string const *> *Parameters) const
{
	if (m_replay != nullptr || (m_recorder != nullptr && (false == skipUnrecorded || m_recordDepth != 0)))
	{
		return {};
	}
	return remainingTextSource(Parameters);
}

void cParser::skipTextUnrecorded(std::size_t const Count, std::size_t const Lines, std::string_view const Endmark)
{
	skipText(Count, Lines, Endmark.size());
	if (m_recorder != nullptr && m_recordDepth == 0)
	{
		recordToken(std::string{Endmark});
	}
}

void cParser::skipText(std::size_t const Count, std::size_t const Lines, std::size_t const Tokenlength)
{
	if (mIncludeParser)
	{
		mIncludeParser->skipText(Count, Lines, Tokenlength);
		return;
	}
	mText.skip(Count, Lines, Tokenlength);
}
