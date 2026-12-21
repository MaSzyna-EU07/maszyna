/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// The old catenary of a scenery (node ... traction spans and the tr/ tra/ pole includes) turned into the entries of the new one
// (suspension, chain, gantry, anchor, substation), as build/siec-konw/convert_catenary.py did it. It reads the text of the scenery
// files, not the loaded scene: the loaded spans lose values the entries carry over (the resistivity as written, the height and the
// length of the hangers). Nothing is changed here: the result says what to write and which definitions to take out.

#pragma once

#include <array>
#include <cstddef>
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace catenary {
class cantilever_catalog;
}

namespace catenary::conversion {

// what the conversion takes from the catalogue of the cantilevers and supports
struct Scheme {
	int card{0};
	int execution{0};
	double reachMin{0.0};
	double reachMax{0.0};
	double strut{0.0};
};
struct PoleSize {
	double top{0.0};
	double length{1.0};
	double depthTop{0.2};
	double depthBase{0.2};
};
struct MastSize {
	double low{0.0};
	double high{0.0};
	double offset{0.0};
};
struct Catalogue {
	std::vector<Scheme> schemes; // in the order the cards are looked through
	std::map<std::string, PoleSize, std::less<>> poles;
	std::map<std::string, double, std::less<>> beams; // beam -> spacing of the masts
	std::map<std::string, MastSize, std::less<>> masts;
};
Catalogue CatalogueOf(cantilever_catalog const &Source);

// a file of the scenery: its name under scenery/ as it is on the disk, and its bytes
struct SceneryFile {
	std::string name;
	std::string data;
};
// gives the file under scenery/ named so (the case of the names doesn't matter); nothing when there's none
using FileReader = std::function<std::optional<SceneryFile>(std::string const &Relative)>;

struct Settings {
	std::string prefix; // put before the names of the new entries
	std::optional<std::array<double, 4>> region; // x0 z0 x1 z1: only the chains lying wholly in it
};

// a definition to take out of a scenery file: its bytes from begin to end
struct Removal {
	std::string file;
	std::size_t begin{0};
	std::size_t end{0};
};

struct Result {
	std::vector<std::string> lines; // the entries of the new file
	std::vector<std::pair<std::string, int>> problems; // what couldn't be done as it should, the most frequent first
	std::vector<Removal> removed;
	std::size_t files{0}; // scenery files read
	std::size_t spans{0}; // old spans found
	std::size_t poles{0}; // pole includes found
	std::size_t convertedSpans{0};
};

// the prefix of the names as the script made it: the name of the scenery file without "$" and the extension, letters and digits only,
// at most 8, and "_"
std::string PrefixOf(std::string const &Root);
Result Convert(std::string const &Root, Catalogue const &Sizes, FileReader const &Reader, Settings const &Options);
// the report of the script (report.txt) without its first lines: "problems:" and the counts
std::vector<std::string> ProblemLines(Result const &Outcome);

} // namespace catenary::conversion
