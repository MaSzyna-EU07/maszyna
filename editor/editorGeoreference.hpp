// which files of a scenery the editor looks into for the origin line (//$g). Nothing of the editor in it, so it's tested alone
#pragma once

#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <sstream>
#include <string>
#include <string_view>

namespace georeference
{

// reads a scenery file line by line, the way its parser would take it as far as the includes go: what is commented out
// isn't read, and an include inside origin ... endorigin or under a rotate other than zero is placed elsewhere than the
// scenery, so the origin it gives isn't the scenery's
class IncludeScanner
{
  public:
	// the file the line includes (include <file> ... end, the keyword in any case, first on the line); empty when it
	// includes none, or includes it moved or turned. Every line of the file is to be given, in order
	std::string Take(std::string_view const Line)
	{
		std::istringstream words{uncommented(Line)};
		std::string word;
		std::string included;
		bool first{true};
		while (words >> word)
		{
			auto const keyword{lowered(word)};
			if (rotationLeft > 0)
				rotationValue(word);
			else if (keyword == "origin")
				++originDepth;
			else if (keyword == "endorigin")
				originDepth = std::max(0, originDepth - 1);
			else if (keyword == "rotate")
				startRotation();
			else if (first && keyword == "include" && placedAsScenery() && words >> included)
				std::ranges::replace(included, '\\', '/');
			first = false;
		}
		return included;
	}

  private:
	static std::string lowered(std::string Text)
	{
		std::ranges::transform(Text, Text.begin(), [](unsigned char const Character) { return static_cast<char>(std::tolower(Character)); });
		return Text;
	}

	// the line without its comments; a block comment may go on from the lines before
	std::string uncommented(std::string_view const Line)
	{
		std::string text;
		std::size_t at{0};
		while (at < Line.size())
		{
			auto const pair{Line.substr(at, 2)};
			if (inBlockComment)
			{
				inBlockComment = pair != "*/";
				at += inBlockComment ? 1 : 2;
				continue;
			}
			if (pair == "//")
				break;
			if (pair == "/*")
			{
				inBlockComment = true;
				text += ' ';
				at += 2;
				continue;
			}
			text += Line[at++];
		}
		return text;
	}

	void startRotation()
	{
		rotationLeft = 3;
		rotated = false;
	}

	void rotationValue(std::string const &Word)
	{
		rotated = rotated || std::strtod(Word.c_str(), nullptr) != 0.0;
		--rotationLeft;
	}

	bool placedAsScenery() const
	{
		return originDepth == 0 && false == rotated;
	}

	bool inBlockComment{false};
	bool rotated{false};
	int originDepth{0};
	int rotationLeft{0};
};

} // namespace georeference
