/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "utilities/wordreader.h"

#include <algorithm>

// takes the text: read from its beginning, its first line
void word_reader::open(std::string Text)
{
	mBuffer = std::move(Text);
	mLine = 1;
}

void word_reader::fail()
{
	mFailBit = true;
}

std::string_view word_reader::rest() const
{
	if (mEofBit || mFailBit || static_cast<std::size_t>(mPosition) >= mBuffer.size())
	{
		return {};
	}
	return std::string_view{mBuffer}.substr(static_cast<std::size_t>(mPosition));
}

void word_reader::skip(std::size_t const Count, std::size_t const Lines, std::size_t const Tokenlength)
{
	mPosition = static_cast<std::streamoff>(std::min(static_cast<std::size_t>(mPosition) + Count, mBuffer.size()));
	mLine += Lines;
	mTokenEnd = mPosition;
	mTokenBegin = mPosition - static_cast<std::streamoff>(std::min(Tokenlength, static_cast<std::size_t>(mPosition)));
}

void word_reader::passTo(std::size_t const Place)
{
	auto const end{std::min(Place, mBuffer.size())};
	auto const from{std::min(static_cast<std::size_t>(mPosition), end)};
	mLine += static_cast<std::size_t>(std::count(mBuffer.data() + from, mBuffer.data() + end, '\n'));
	mPosition = static_cast<std::streamoff>(end);
	mTokenEnd = mPosition;
}

void word_reader::addCommentStyle(std::string const &Commentstart, std::string const &Commentend)
{
	mComments.try_emplace(Commentstart, Commentend);
	// the character lookup depends on the comment marks
	mCharClassesValid = false;
}

// mimics std::istream::peek() != EOF of the stream the parser used to read from
bool word_reader::hasChar()
{
	if (mEofBit || mFailBit)
	{
		// an attempt to read from a stream which isn't in good state marks it as failed
		mFailBit = true;
		return false;
	}
	if (static_cast<std::size_t>(mPosition) >= mBuffer.size())
	{
		mEofBit = true;
		return false;
	}
	return true;
}

// mimics std::istream::get(char&). NOTE: doesn't advance the read position, the caller does
bool word_reader::getChar(char &Char)
{
	if (mEofBit || mFailBit)
	{
		mFailBit = true;
		return false;
	}
	if (static_cast<std::size_t>(mPosition) >= mBuffer.size())
	{
		// failed extraction at the end of data sets both flags
		mEofBit = true;
		mFailBit = true;
		return false;
	}
	Char = mBuffer[static_cast<std::size_t>(mPosition)];
	return true;
}

// prepares character lookup for specified set of token separators
void word_reader::updateCharClasses(char const *Break)
{
	if (Break == nullptr)
	{
		Break = "";
	}
	if (mCharClassesValid && mCharClassesBreak == Break)
	{
		// the set of separators rarely changes from one token to another
		return;
	}
	mCharClassesBreak = Break;
	mCharClasses.fill(std::byte{0});
	for (unsigned char const c : mCharClassesBreak)
	{
		mCharClasses[c] |= char_break;
	}
	// characters which need more than being added to the token:
	// line ends are counted,
	mCharClasses[static_cast<unsigned char>('\n')] |= char_special;
	// quotes glue the text they enclose into a single token,
	mCharClasses[static_cast<unsigned char>('\"')] |= char_special;
	// and a comment can start only once the last character of its opening mark arrives
	for (auto const &[opening, closing] : mComments)
	{
		for (auto character{0}; character < 256; ++character)
		{
			// NOTE: the mark is compared with the token, which can hold the character converted to lower case
			if (opening.empty() || opening.back() == static_cast<char>(character) || opening.back() == toLowerChar(static_cast<char>(character)))
			{
				mCharClasses[character] |= char_special;
			}
		}
	}
	mCharClassesValid = true;
}

// adds the run of regular characters, which only need to be added to the token
void word_reader::appendPlainRun(std::string &token, bool const toLower)
{
	auto const *const data{mBuffer.data()};
	auto const size{mBuffer.size()};
	auto const begin{static_cast<std::size_t>(mPosition)};
	auto end{begin + 1};
	while (end < size && mCharClasses[static_cast<unsigned char>(data[end])] == std::byte{0})
	{
		++end;
	}
	if (token.empty())
	{
		mTokenBegin = mPosition;
	}
	auto const converted{token.size()};
	token.append(data + begin, end - begin);
	if (toLower)
	{
		for (auto index{converted}; index < token.size(); ++index)
		{
			token[index] = toLowerChar(token[index]);
		}
	}
	mPosition = static_cast<std::streamoff>(end);
}

// moves past the rest of a run of separators
void word_reader::skipSeparators()
{
	auto const *const data{mBuffer.data()};
	auto const size{mBuffer.size()};
	auto next{static_cast<std::size_t>(mPosition)};
	while (next < size && (mCharClasses[static_cast<unsigned char>(data[next])] & char_break) != std::byte{0}) {
		if (data[next] == '\n') {
			++mLine;
		}
		++next;
	}
	mPosition = static_cast<std::streamoff>(next);
}

// takes a character which needs more than being added to the token. returns: true if the token ends there; separated: set if it was
// ended by a separator, which isn't a part of it
bool word_reader::readSpecialChar(std::string &token, bool const toLower, bool &separated)
{
	char c = mBuffer[static_cast<std::size_t>(mPosition)];
	++mPosition;
	if (c == '\n') {
		++mLine;
	}

	if ((mCharClasses[static_cast<unsigned char>(c)] & char_break) != std::byte{0}) {
		// separator ends token (or continues skipping if token empty)
		if (!token.empty()) {
			separated = true;
			return true;
		}
		// the rest of a run of separators is skipped right away
		skipSeparators();
		return false;
	}

	if (token.empty()) {
		mTokenBegin = mPosition - 1;
	}
	if (toLower) c = toLowerChar(c);
	token.push_back(c);

	if (findQuotes(token)) {
		return false; // glue quoted content
	}
	return mSkipComments && trimComments(token); // don't glue tokens separated by comment
}

void word_reader::read(std::string &token, bool const ToLower, char const *Break, bool const SkipComments)
{
	mSkipComments = SkipComments;
	token.clear();

	updateCharClasses(Break);
	bool separated = false; // the token was ended by a separator, which isn't a part of it

	while (token.empty() && hasChar()) {
		bool ended = false;
		while (!ended && hasChar()) {
			if (mCharClasses[static_cast<unsigned char>(mBuffer[static_cast<std::size_t>(mPosition)])] == std::byte{0})
			{
				appendPlainRun(token, ToLower);
			}
			else
			{
				ended = readSpecialChar(token, ToLower, separated);
			}
		}
	}
	// NOTE: comment glued to the end of a token is counted as a part of it
	mTokenEnd = separated ? mPosition - 1 : mPosition;
}

std::string word_reader::readQuotes(char const Quote)
{ // read the stream until specified char or stream end
	std::string token;
	char c{0};
	bool escaped = false;
	while (getChar(c))
	{ // get all chars until the quote mark
		++mPosition;
		if (escaped)
		{
			escaped = false;
		}
		else
		{
			if (c == '\\')
			{
				escaped = true;
				continue;
			}
			else if (c == Quote)
				break;
		}

		if (c == '\n')
			++mLine; // update line counter
		token += c;
	}

	return token;
}

void word_reader::skipComment(std::string_view const Endmark)
{ // pobieranie znaków aż do znalezienia znacznika końca
	char c{0};
	if (false == getChar(c))
	{
		return;
	}
	auto const begin{static_cast<std::size_t>(mPosition)};
	// szukanie znacznika końca
	// NOTE: with nothing to look for the comment runs until the end of data
	auto const found{Endmark.empty() ? std::string::npos : mBuffer.find(Endmark, begin)};
	auto const end{found != std::string::npos ? found + Endmark.size() : mBuffer.size()};
	// update line counter
	mLine += static_cast<std::size_t>(std::count(mBuffer.data() + begin, mBuffer.data() + end, '\n'));
	mPosition = static_cast<std::streamoff>(end);
	if (found == std::string::npos)
	{
		// the data ended before the comment did; record the attempt to read past the end
		getChar(c);
	}
	return;
}

bool word_reader::findQuotes(std::string &String)
{

	if (String.back() == '\"')
	{

		String.pop_back();
		String += readQuotes();
		return true;
	}
	return false;
}

bool word_reader::trimComments(std::string &String)
{
	for (auto const &[opening, closing] : mComments)
	{
		if (String.size() < opening.size())
		{
			continue;
		}

		if (String.compare(String.size() - opening.size(), opening.size(), opening) == 0)
		{
			skipComment(closing);
			String.resize(String.rfind(opening));
			return true;
		}
	}
	return false;
}
