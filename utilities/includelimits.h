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
#include <string>
#include <string_view>

// how far the reading of one text and of the files included for it goes (cParser): the files opened, the include directives and the
// random sets read one inside another. past a limit (world/worldsourcelimits.h) they aren't opened or taken, which is told of once for
// each file the loader reads. the parsers of the included files share the one of the parser the loader reads
class include_limits
{
  public:
	// counts an include directive among those being read for the time of its reading
	class directive
	{
	  public:
		// In is the name of the file the directive stands in, kept by the parser of that file, and Line the line of it
		directive(include_limits &Limits, std::string const &In, std::size_t Line);
		~directive();
		directive(directive const &) = delete;
		directive &operator=(directive const &) = delete;
		// whether it's read as one: the parameters of an include go up to its end, so where ends are missing the directives after it
		// are read inside one another. past the limit they're words like any others
		bool taken() const;

	  private:
		include_limits &m_limits;
	};

	// counts a random set ("[") among those being read for the time of its reading
	class random_set
	{
	  public:
		random_set(include_limits &Limits, std::string const &In, std::size_t Line);
		~random_set();
		random_set(random_set const &) = delete;
		random_set &operator=(random_set const &) = delete;
		// whether the set is read as one: past the limit its "[" is a word like any other
		bool taken() const;

	  private:
		include_limits &m_limits;
	};

	// counts one more file to open: File, which the file In includes, Depth files deep itself. false if it isn't to be opened: one of
	// a file which includes itself, or any past the limits
	bool open(std::string_view File, std::string_view In, int Depth);

  private:
	std::size_t opened{0};
	bool deepTold{false};
	bool manyTold{false};
	// the include directives being read, and where the first of them is
	int directives{0};
	std::string const *firstDirectiveFile{nullptr};
	std::size_t firstDirectiveLine{0};
	bool endsTold{false};
	// the random sets being read, and where the first of them is
	int sets{0};
	std::string firstSetFile;
	std::size_t firstSetLine{0};
	bool setsTold{false};
};
