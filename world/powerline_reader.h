/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// Power lines: what is read of an entry of the scenery (a powerline or a powerpole node), a token at a time.
// The end keyword of the entry is never taken for a value: a read that meets it gives it back and fails, so a broken entry
// is skipped up to its own end and the nodes after it are read as before.

#include <string>
#include <string_view>

class cParser;

namespace powerline
{

class EntryReader
{
  public:
	// reads the entry from Input, up to End (a keyword in lower case)
	EntryReader(cParser &Input, std::string_view End);

	// the next token, the end of the entry included; empty at the end of the file
	std::string Next(bool ToLower = true);
	// the token comes again with the next read
	void Unread(std::string Token);
	// the next token is the end of the entry, or the end of the file; nothing is taken
	bool AtEnd();
	// a word of the entry into Value; false, and nothing taken, at the end of the entry or of the file
	bool Word(std::string &Value, bool ToLower = true);
	// a finite number into Value; false if it isn't one. The end of the entry isn't taken
	bool Number(double &Value);
	// the rest of the entry, its end included
	void SkipToEnd();

  private:
	cParser &input;
	std::string end;
	std::string pending;
	bool hasPending{false};

	bool isEnd(std::string_view Token) const;
};

} // namespace powerline
