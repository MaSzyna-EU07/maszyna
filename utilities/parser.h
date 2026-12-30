/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "utilities/parsertape.h"

#include <cstdint>
#include <string>
#include <string_view>
#include <sstream>
#include <fstream>
#include <vector>
#include <map>
#include <array>
#include <charconv>
#include <functional>
#include <memory>
#include <optional>
#include <type_traits>

namespace scene
{
struct include_site;
}

// a text read in place of a run of includes of a scenery file: how much of the file it stands for, from the include directive on,
// the text itself (the package of a map of the world format, world/worldsource.h), and the name the parser gives the text, relative to
// the folder of the file, for the messages about what it holds
struct include_substitute
{
	std::size_t length{0};
	std::string text;
	std::string name;
	// where the runs of the text come from, in their order: the line of the text a run starts on, the file of the map it was read
	// from, the region file of the package which holds it and the line its text starts on in that file's text, as eu07-package cat
	// writes it. Place() names the place of a line of the text by them
	struct run_place
	{
		std::size_t line{0};
		std::string file;
		std::string region;
		std::size_t regionLine{0};
	};
	std::vector<run_place> places;
};
// asked at each include directive of the file: given the name of the file it includes and the text of the file from the directive
// on, the text to read instead, or none
using include_substitution = std::function<std::optional<include_substitute>(std::string const &File, std::string_view Text)>;
// asked at each include directive of the file which opens a file: given the name of the file, relative to the folder of the file, and
// the parameters of the include, a tape to replay in place of the file (the tape of that include recorded before), or none
using include_tape = std::function<std::shared_ptr<parser_tape::reader>(std::string const &File, std::vector<std::string> const &Parameters)>;
// asked at each include directive which opens a file, of the file and of the files it includes: given the name of the file and the
// parameters of the include, a text to read in place of that of the file (opened all the same, so its groups, layers and the
// instances of the editor are as they were), or none
using include_rewrite = std::function<std::optional<std::string>(std::string const &File, std::vector<std::string> const &Parameters)>;

/////////////////////////////////////////////////////////////////////////////////////////////////////
// cParser -- generic class for parsing text data, either from file or provided string

struct parser_tape_recorder;

class cParser //: public std::stringstream
{
  public:
    // parameters:
    enum class buffertype
    {
        buffer_FILE,
        buffer_TEXT
    };
    using enum buffertype;
    // constructors:
    explicit cParser(std::string const &Stream, buffertype const Type = buffer_TEXT, std::string const &Path = "", bool const Loadtraction = true, std::vector<std::string> Parameters = std::vector<std::string>(), bool allowRandom = false );
    // a parser which gives back what the tape recorded (utilities/parsertape.h), token by token, with the state the reader may ask
    // about and the side effects of the includes at the same places; the tape has to outlive the parser
    explicit cParser( parser_tape::reader &Tape );
    cParser( cParser const & ) = delete;
    cParser &operator=( cParser const & ) = delete;
    // asks the substitution at each include directive of this file (not of the files it includes) whether to read another text in
    // place of the run of includes from there on
    void substituteIncludes( include_substitution Substitution ) { mSubstitution = std::move( Substitution ); }
    // the text is that of a package: Name is the package as Place() names it, Places where its runs come from
    void PlaceRuns( std::string Name, std::vector<include_substitute::run_place> Places ) { mName = std::move( Name ); mRunPlaces = std::move( Places ); }
    // asks the hook at each include directive of this file (not of the files it includes) whether to replay a tape in place of the
    // file it opens. a tape being recorded gets nothing of what such a tape gives, as if the include weren't there
    void tapeIncludes( include_tape Tapes ) { mTapes = std::move( Tapes ); }
    // asks the hook at each include directive of this file and of the files it includes whether to read another text in place of
    // the file it opens (include_rewrite)
    void rewriteIncludes( include_rewrite Rewrite ) { mRewrite = std::move( Rewrite ); }
    // the token read last came from a tape the hook of tapeIncludes() gave
    bool tapeIncluded() const { return mIncludeTape != nullptr; }
    // the parsers of this thread read a scenery ahead of its load, by another thread than the one which loads it
    // (model/TextModelsAhead.cpp): they change nothing outside themselves (no groups of the .inc files), and read the terrain
    // files where the load takes the binary terrain file in their place
    static void ReadAhead( bool Ahead );
    static bool ReadingAhead();
    // gives the bytes of a file the parsers can't read from the disk (the stored files of the world source, world/worldsource.h),
    // false if it has none; the name as the parser names the file, its folder and its name
    using stored_file_reader = bool ( * )( std::string const &Name, std::string &Bytes );
    // whether that reader has the file, as it would answer, without the bytes it would make of it
    using stored_file_check = bool ( * )( std::string const &Name );
    // the reader the parsers of all threads ask for a file that isn't on the disk; none (nullptr): such a file fails to open. the check
    // answers StoredThere(); without one the reader does
    static void ReadStoredFiles( stored_file_reader Reader, stored_file_check Check = nullptr );
    // the bytes of a file that isn't on the disk from that reader, for what reads a file of the scenery past the parsers; false if
    // there's no reader or it has none. the name as the parser names the file
    static bool ReadStored( std::string const &Name, std::string &Bytes );
    // whether ReadStored() gives the bytes of the file, for what only asks whether the parser can read it
    static bool StoredThere( std::string const &Name );
    // destructor:
    virtual ~cParser();
    // methods:
    template <typename Type_>
    cParser &
        operator>>( Type_ &Right );
    template <typename Output_>
	Output_
		getToken( bool const ToLower = true, char const *Break = "\n\r\t ;" ) {
            getTokens( 1, ToLower, Break );
		    Output_ output{};
            *this >> output;
		    return output; };
    inline
    void
        ignoreToken() {
		std::string out;
            readToken(out); };
    inline
    bool
        expectToken( std::string_view const Value ) {
		std::string out;
		readToken(out);
            return out == Value; };
    // the end of the data: of this text, and of the file included last in it, which an include directive at the very
    // end of the text leaves to be read
    inline
    bool
        eof() const {
            return mEofBit && ( mIncludeParser == nullptr || mIncludeParser->eof() ); };
    inline
    bool
        ok() const {
            return !mFailBit; };
    cParser &
        autoclear( bool const Autoclear );
    inline
    bool
        autoclear() const {
            return m_autoclear; }
    bool
        getTokens( unsigned int Count = 1, bool ToLower = true, char const *Break = "\n\r\t ;" );
	void readTokenFromStream(std::string &token, bool ToLower, const char *Break);
	void stripFirstTokenBOM(std::string &token, bool ToLower, const char *Break);
	void substituteParameters(std::string &token, bool ToLower);
	void skipIncludeBlock();
	// returns next incoming token, if any, without removing it from the set
    inline
    std::string
        peek() const {
            return false == tokens.empty() ? tokens.front() : ""; }
	// inject string as internal include
	void injectString(const std::string &str);

    // returns percentage of file processed so far
    int getProgress() const;
    int getFullProgress() const;
    //
    static std::size_t countTokens( std::string const &Stream, std::string const &Path = "" );
    // add custom definition of text which should be ignored when retrieving tokens
    void addCommentStyle( std::string const &Commentstart, std::string const &Commentend );
    // returns name of currently open file, or empty string for text type stream
    std::string Name() const;
    // returns number of currently processed line
    std::size_t Line() const;
    // the place of the line of the file Name() names, for the log: file "<Name()>" (line <Line>), or, in the text of a package of the
    // world format, the file of the map the line comes from and the line of the text of the region file of the package which holds it
    // (file "<map file>" in "<package>/<region file>" (line <line>)); in a file the text of a package includes, that place of the
    // include after its own
    std::string Place(std::size_t Line) const;
	// returns number of currently processed line in main file, -1 if inside include
	int LineMain() const;
	// location of the most recently read token in its source file, as byte offsets
	std::streamoff TokenBegin() const;
	std::streamoff TokenEnd() const;
	// true if the most recently read token came straight from a scenery file which isn't an *.inc node template
	bool InLayerFile() const;
	// the root template instance the most recently read token comes from, as the text is read (a tape replayed has none): an *.inc
	// file included by a file which isn't one, numbered from 1 in the order this parser is first asked about them, with the name its
	// include gave it. number 0 and no name outside any
	struct TemplateInstance {
		std::uint64_t number { 0 };
		std::string_view file;
	};
	TemplateInstance RootTemplate();
	// text which follows the most recently read token, for the readers which take entries of a known kind straight from
	// the text instead of token by token. empty if the tokens can't be taken that way: some wait to be picked up, there
	// are parameters of an include to put in them, or comment marks other than the standard ones are in use
	// Parameters: given, the text is given for a file included with parameters too (by a parser on the way with them): their values are
	// added to it, for a reader which only looks for the end of an entry it passes over, and has to know what the values could make
	std::string_view remainingText(std::vector<std::string const *> *Parameters = nullptr) const;
	// moves past specified amount of the text returned by remainingText(): Lines is the number of line breaks in it,
	// Tokenlength the length of the token it ends with
	void skipText(std::size_t Count, std::size_t Lines, std::size_t Tokenlength);
	// remainingText() for a reader which only passes over the text up to an end mark (skipTextUnrecorded()): while a tape is recorded
	// too, when it leaves such text out (skipUnrecorded)
	std::string_view remainingTextToSkip(std::vector<std::string const *> *Parameters) const;
	// skipText() past the text of remainingTextToSkip() up to the end mark Endmark: a tape being recorded gets only the end mark, as
	// from SkipUntil()
	void skipTextUnrecorded(std::size_t Count, std::size_t Lines, std::string_view Endmark);
	// converts text holding a plain number without involving a stream. returns: true on success, false if the text needs regular treatment
	template <typename Type_>
	static bool parseNumber( std::string_view Token, Type_ &Output );
	// records into the tape everything this parser gives its reader from now on (utilities/parsertape.h). for the outermost parser
	// of a scenery, not for one that registers scenery layers. the tape has to outlive the parser
	void startRecording( parser_tape::writer &Tape );
	// puts the file into the list of files of the tape being recorded, if one is: a file the scenery depends on without a token from
	// it, as the terrain files of a terrain directive
	void recordFile( std::string const &Name ) const;
	// moves past the next token equal to Endmark, reading the tokens up to it as getToken() does. a tape being recorded gets only that
	// last token: for a span the loader passes over whatever it holds (the geometry the binary terrain file stands in for), so that
	// its replay passes over it in one read
	void SkipUntil( std::string_view Endmark );
	// lets Read take the tokens of a span up to its end mark Endmark, Read's last token, as the readers do; a tape being recorded
	// gets only the end mark, as from SkipUntil(): for the geometry the loader reads while recording and keeps in a cache of its own
	// rather than on the tape (world.terrain), so that its replay passes over it with SkipUntil()
	template <typename Reader_>
	void ReadUnrecorded( std::string_view const Endmark, Reader_ const &Read ) {
		auto const recording { m_recorder != nullptr && m_recordDepth == 0 };
		if( recording ) { ++m_recordDepth; }
		Read();
		if( recording ) {
			--m_recordDepth;
			recordToken( std::string { Endmark } );
		} }
	// the parser records or replays a tape: its readers take every token from it, none straight from the text
	bool taped() const {
		return m_recorder != nullptr || m_replay != nullptr; }
	// the parser replays a tape
	bool replaying() const {
		return m_replay != nullptr; }
	// the beginning of the text which follows the most recently read token, as far as it holds the given number of words
	// (separated as the default token breaks separate them); as remainingText(), and recorded and replayed as a tape entry
	std::string_view headerText( std::size_t Words );
	bool expandIncludes = true;
	bool allowRandomIncludes = false;
    bool skipComments = true;
	// the tape being recorded gets only the end mark of the text a reader passes over (remainingTextToSkip()): for a test run without
	// the assets, whose tape no load with the assets replays (world_logic_cache::load_settings::noAssets)
	bool skipUnrecorded = false;
	bool sceneryLayers = false; // included scenery files are registered as scenery layers (scenery opened for editing)

	// counts a random set ("[") among those being read for the time of its reading, see deserialize_shuffled_set()
	class random_set_scope
	{
	  public:
		explicit random_set_scope(cParser &Parser);
		~random_set_scope();
		random_set_scope(random_set_scope const &) = delete;
		random_set_scope &operator=(random_set_scope const &) = delete;
		// whether the set is read as one: past the limit its "[" is a word like any other. told of once for each file the loader reads
		bool taken() const;

	  private:
		cParser &m_parser;
	};

  private:
    // types:
    // retrieved tokens waiting for pick up. a vector with moving head instead of a deque,
    // as the latter can allocate memory for each stored item
    struct token_queue {
        std::vector<std::string> items;
        std::size_t head { 0 };

        bool empty() const {
            return head == items.size(); }
        std::size_t size() const {
            return items.size() - head; }
        std::string & front() {
            return items[ head ]; }
        std::string const & front() const {
            return items[ head ]; }
        void emplace_back( std::string &&Token ) {
            items.emplace_back( std::move( Token ) ); }
        void pop_front() {
            ++head;
            if( head == items.size() ) {
                clear(); }
            else if( head >= 64 && head * 2 >= items.size() ) {
                // keep the queue from growing without end if it never gets fully emptied
                items.erase( items.begin(), items.begin() + static_cast<std::ptrdiff_t>( head ) );
                head = 0; } }
        void clear() {
            items.clear();
            head = 0; }
    };
	bool includeAllowed(std::string_view includefile) const;
	bool includeTaken(std::string_view includefile);
	void startIncludeFromParser(cParser &srcParser, bool ToLower, std::string includefile);
	bool leaveTerrainOut(cParser &srcParser, std::string const &includefile, std::string const &layername) const;
	bool takeIncludeTape(std::string const &includefile, std::vector<std::string> const &includeparameters);
	void openIncludeFile(std::string const &includefile, std::vector<std::string> includeparameters);
	void openIncludeLayer(std::string const &includefile, std::string const &layername) const;
	scene::include_site include_site() const;
	// opens the file the include directive the token starts names; true if it was one, and the next token is to be read in its place
	bool handleIncludeIfPresent(std::string_view token, bool ToLower, const char *Break);
	// reads the text the substitution gives in place of the run of includes from the directive on, if it gives one
	bool substituteInclude(std::string includefile);
	// methods:
    void readToken(std::string& out, bool ToLower = true, const char *Break = "\n\r\t ;");
	// what readToken() does without a tape
	void readTokenSource(std::string &out, bool ToLower, const char *Break);
	void recordToken(std::string const &Token) const;
	// Name() without a copy: the tape gets it for every token it records
	std::string const &fullName() const;
	void replayToken(std::string &out);
	// remainingText() as the text gives it, with or without a tape
	std::string_view remainingTextSource(std::vector<std::string const *> *Parameters = nullptr) const;
	// applies the side effects the tape holds up to its next token
	void replaySideEffects();
	parser_tape::state const &replayState() const;
	static std::vector<std::string> readParameters( cParser &Input );
    std::string readQuotes( char const Quote = '\"' );
    void skipComment( std::string_view const Endmark );
    bool findQuotes( std::string &String );
    bool trimComments( std::string &String );
    std::size_t count();
    // input access. these mimic peek() and get() of the stream the parser used to read from,
    // including their effect on the state reported by eof() and ok()
    bool hasChar();
    bool getChar( char &Char );
    void updateCharClasses( char const *Break );
    // the parts of readTokenFromStream(), for the class of the next character of the text; there has to be one. inline, as every
    // token goes through them: defined and used in parser.cpp only
    inline void appendPlainRun( std::string &token, bool toLower );
    // true if the token ends with the character
    inline bool readSpecialChar( std::string &token, bool toLower, bool &separated );
    inline void skipSeparators();
    // members:
    bool m_autoclear { true }; // unretrieved tokens are discarded when another read command is issued (legacy behaviour)
    bool LoadTraction { true }; // load traction?
    std::string mBuffer; // content of the open file or the provided text, loaded on creation.
    bool mEofBit { false }; // input state, maintained the way a stream would do it
    bool mFailBit { false };
    enum charclass : unsigned char {
        char_break = 1, // separates tokens
        char_special = 2 }; // can't be simply added to the token: line end, quote, or potential end of a comment mark
    std::array<unsigned char, 256> mCharClasses {}; // lookup built for the most recently used set of token separators
    std::string mCharClassesBreak; // set of separators the lookup was built for
    bool mCharClassesValid { false };
    std::string mFile; // name of the open file, if any
    std::string mPath; // path to open stream, for relative path lookups.
    std::string mName; // mPath + mFile, what Name() gives
    std::streamoff mSize { 0 }; // size of open stream, for progress report.
    std::size_t mLine { 0 }; // currently processed line
    bool mIncFile { false }; // the parser is processing an *.inc file
    bool mLayerFile { false }; // the parser is processing a file registered as scenery layer
    bool mInstanceFile { false }; // the parser is processing a template whose include is registered with the scenery layers
    std::uint64_t templateNumber { 0 }; // the number RootTemplate() of the outermost parser gave the root template instance this one reads
    std::uint64_t templatesNumbered { 0 }; // the root template instances RootTemplate() has numbered
    bool mRecordedInclude { false }; // the include which opened the file is on the tape being recorded, its end goes there too
    include_substitution mSubstitution; // asked at each include directive of the file, see substituteIncludes()
    include_rewrite mRewrite; // asked at each include directive of the file and of the files it includes, see rewriteIncludes()
    std::streamoff mPosition { 0 }; // amount of bytes read from the stream so far
    std::streamoff mTokenBegin { 0 }; // location of the most recently read token
    std::streamoff mTokenEnd { 0 };
    std::streamoff mIncludeBegin { -1 }; // location of the include directive being processed, -1 if unknown
    std::size_t mIncludeLine { 0 }; // the line of the include directive being processed, for Place()
    bool mFirstToken { true }; // processing first token in the current file; helper used when checking for utf bom
    using commentmap = std::map<std::string, std::string, std::less<>>;
    commentmap mComments {
        commentmap::value_type( "/*", "*/" ),
        commentmap::value_type( "//", "\n" ) };
    include_tape mTapes; // asked at each include directive of the file, see tapeIncludes()
    std::shared_ptr<parser_tape::reader> mIncludeTape; // the tape the include parser replays, given by mTapes; outlives that parser
    std::shared_ptr<cParser> mIncludeParser; // child class to handle include directives.
    std::vector<include_substitute::run_place> mRunPlaces; // where the lines of the text of a package come from, see Place()
    std::vector<std::string> parameters; // parameter list for included file.
    std::string mPreviousFileActivity; // the file being parsed before this one, for the crash report (crashdump::Activity::file)
    bool mFileActivitySet { false };
    token_queue tokens;
	// the recording this outermost parser makes, and how deep in its own reads it is: only the reads made by its reader count
	std::shared_ptr<parser_tape_recorder> m_recorder;
	int m_recordDepth { 0 };
	// the tape this parser replays
	parser_tape::reader *m_replay { nullptr };
	// the files included for one the outermost parser reads, that parser's, and what of their limits was told of (includeTaken())
	struct includes_count {
		std::size_t opened { 0 };
		bool deepTold { false };
		bool manyTold { false };
		// the include directives being read, one inside the parameters of another, and where the first of them is
		int directives { 0 };
		cParser const *firstDirective { nullptr };
		std::size_t firstLine { 0 };
		bool endsTold { false };
		// the random sets being read, one inside another, and where the first of them is
		int sets { 0 };
		std::string firstSetFile;
		std::size_t firstSetLine { 0 };
		bool setsTold { false };
	};
	class directive_scope;
	bool directiveTaken() const;
	includes_count &includesCount();
	std::streamoff mOpenParameter { -1 }; // of an include without its end: where the last of its parameters starts, for tellMissingEnd()
	bool mIncludeInside { false }; // another include stands among the parameters of the one read last, for tellMissingEnd()
	void tellMissingEnd(std::streamoff From, std::size_t Line);
	std::shared_ptr<includes_count> mIncludes;
	int mIncludeDepth { 0 }; // how many files the one read is included in
};


template <>
glm::vec3
cParser::getToken( bool const ToLower, const char *Break );


template<typename Type_>
bool
cParser::parseNumber( std::string_view const Token, Type_ &Output ) {

    using type = std::remove_cv_t<Type_>;
    if constexpr(
        std::is_floating_point_v<type> ||
        ( std::is_integral_v<type>
       && false == std::is_same_v<type, bool>
       && false == std::is_same_v<type, char>
       && false == std::is_same_v<type, signed char>
       && false == std::is_same_v<type, unsigned char>
       && false == std::is_same_v<type, wchar_t>
       && false == std::is_same_v<type, char8_t>
       && false == std::is_same_v<type, char16_t>
       && false == std::is_same_v<type, char32_t> ) ) {

        auto const *first { Token.data() };
        auto const *last { first + Token.size() };
        // only text which is a number from start to end is converted here. anything else, including forms
        // the stream extraction doesn't recognize (inf, nan), is left for the stream to make sense of
        auto const *digits { ( first != last && *first == '-' ) ? first + 1 : first };
        if( digits == last ) { return false; }
        if( ( *digits < '0' || *digits > '9' ) && *digits != '.' ) { return false; }
        type value {};
        if( auto const result { std::from_chars( first, last, value ) }; result.ec != std::errc() || result.ptr != last ) { return false; }
        Output = value;
        return true;
    }
    else {
        return false;
    }
}

template<typename Type_>
cParser&
cParser::operator>>( Type_ &Right ) {

    if( true == this->tokens.empty() ) { return *this; }

    if( false == parseNumber( this->tokens.front(), Right ) ) {
        std::stringstream converter( this->tokens.front() );
        converter >> Right;
    }
    this->tokens.pop_front();

    return *this;
}

template<>
cParser&
cParser::operator>>( std::string &Right );

template<>
cParser&
cParser::operator>>( bool &Right );

template<>
bool
cParser::getToken<bool>( bool const ToLower, const char *Break );

template<>
std::string
cParser::getToken<std::string>( bool const ToLower, const char *Break );

// extracts a group of <key, value> pairs from provided data stream
// NOTE: expects no more than single pair per line
template <typename MapType_> void deserialize_map(MapType_ &Map, cParser &Input)
{

	while (Input.ok() && !Input.eof())
	{
		auto const key{Input.getToken<typename MapType_::key_type>(false)};
		auto const value{Input.getToken<typename MapType_::mapped_type>(false, "\n")};
		Map.emplace(key, value);
	}
}
