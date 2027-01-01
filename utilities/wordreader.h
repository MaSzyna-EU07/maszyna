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
#include <cctype>
#include <cstddef>
#include <functional>
#include <ios>
#include <map>
#include <string>
#include <string_view>

// the words of one text, as cParser reads them: split by the separators, the quoted text a part of the word it's in, the comments
// left out, with the line and the place of the word read last. knows nothing of the includes, their parameters and the tapes: these
// are cParser's (utilities/parser.h), which has a reader for each text
class word_reader
{
  public:
	// the lower case of a letter of the text
	static char toLowerChar(char c)
	{
		// Only fold ASCII letters. Bytes >= 0x80 belong to multibyte UTF-8
		// sequences and must be passed through untouched, otherwise a non-"C"
		// global locale could remap them and corrupt UTF-8 encoded text.
		// The remaining ASCII characters have no lower case form, and don't need the call.
		if (c >= 'A' && c <= 'Z')
			return static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
		return c;
	}
	// takes the text to read
	void open(std::string Text);
	// there's no text: its file can't be read
	void fail();
	// the next word of the text, empty at its end. SkipComments: the comments are left out, otherwise they're words as any others
	void read(std::string &token, bool ToLower, char const *Break, bool SkipComments);
	// add custom definition of text which should be ignored when retrieving tokens
	void addCommentStyle(std::string const &Commentstart, std::string const &Commentend);
	// only the standard comment marks are in use
	bool standardComments() const { return mComments.size() == 2; }
	// true if there's more of the text. mimics peek() of the stream the parser used to read from, including its effect on the
	// state reported by eof() and failed()
	bool hasChar();
	bool eof() const { return mEofBit; }
	bool failed() const { return mFailBit; }
	std::string const &text() const { return mBuffer; }
	std::size_t size() const { return mBuffer.size(); }
	// the text after the word read last, empty at the end of the text
	std::string_view rest() const;
	// moves past Count characters of the text with Lines line breaks, which end with a word of the length Tokenlength
	void skip(std::size_t Count, std::size_t Lines, std::size_t Tokenlength);
	// moves on to the place in the text, counting the lines on the way
	void passTo(std::size_t Place);
	// the number of the line being read, 0 without a text
	std::size_t line() const { return mLine; }
	std::streamoff position() const { return mPosition; }
	// the place of the word read last
	std::streamoff tokenBegin() const { return mTokenBegin; }
	std::streamoff tokenEnd() const { return mTokenEnd; }
	// the first characters of the word read last aren't a part of it (a byte order mark)
	void trimTokenBegin(std::streamoff const Count) { mTokenBegin += Count; }

  private:
	std::string readQuotes(char Quote = '\"');
	void skipComment(std::string_view Endmark);
	bool findQuotes(std::string &String);
	bool trimComments(std::string &String);
	// mimics get() of the stream the parser used to read from
	bool getChar(char &Char);
	void updateCharClasses(char const *Break);
	// the parts of read(), for the class of the next character of the text; there has to be one. inline, as every
	// token goes through them: defined and used in wordreader.cpp only
	inline void appendPlainRun(std::string &token, bool toLower);
	// true if the token ends with the character
	inline bool readSpecialChar(std::string &token, bool toLower, bool &separated);
	inline void skipSeparators();

	std::string mBuffer; // content of the open file or the provided text, loaded on creation.
	bool mEofBit { false }; // input state, maintained the way a stream would do it
	bool mFailBit { false };
	// the classes of the characters: what separates tokens,
	static constexpr std::byte char_break{1};
	// and what can't be simply added to the token: line end, quote, or potential end of a comment mark
	static constexpr std::byte char_special{2};
	std::array<std::byte, 256> mCharClasses {}; // lookup built for the most recently used set of token separators
	std::string mCharClassesBreak; // set of separators the lookup was built for
	bool mCharClassesValid { false };
	std::size_t mLine { 0 }; // currently processed line
	std::streamoff mPosition { 0 }; // amount of bytes read from the stream so far
	std::streamoff mTokenBegin { 0 }; // location of the most recently read token
	std::streamoff mTokenEnd { 0 };
	bool mSkipComments{true}; // as read() was told last
	using commentmap = std::map<std::string, std::string, std::less<>>;
	commentmap mComments{commentmap::value_type("/*", "*/"), commentmap::value_type("//", "\n")};
};
