#pragma once

#include "world/powerline_directives.h"

#include <sstream>
#include <string>
#include <vector>

namespace test
{

// the tokens of the Text that a release would take for a directive
inline std::vector<std::string> DirectivesIn(std::string const &Text)
{
	std::vector<std::string> found;
	std::istringstream words{Text};
	for (std::string word; words >> word;)
	{
		if (powerline::IsSceneryDirective(word))
		{
			found.push_back(word);
		}
	}
	return found;
}

} // namespace test
