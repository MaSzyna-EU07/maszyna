/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// The old catenary of a scenery (node ... traction spans and the pole includes of tr/, tra/ and siec_trakcyjna_ph/) turned into the entries
// of the new one (suspension, chain, gantry, anchor, substation), with the parts of the catalogue that look most like the old ones. Where
// the old wires hang in the air (tunnels, sidings without poles) supports are put, so that no old span is left. It reads the text of the
// scenery files, not the loaded scene: the loaded spans lose values the entries carry over (the resistivity as written, the height and the
// length of the hangers). Nothing is changed here: the result says what to write and which definitions to take out.

#pragma once

#include <array>
#include <compare>
#include <cstddef>
#include <functional>
#include <map>
#include <optional>
#include <stop_token>
#include <string>
#include <string_view>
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
	std::map<std::string, double, std::less<>> singles; // an element of a beam that goes on one mast -> its length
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
// the files under Folder (the scenery folder of the game); a file not there as named is looked for in its folder whatever the case of its name
FileReader FolderReader(std::string const &Folder);

// an old definition: the file it is in and where it starts there
struct Source {
	std::string file;
	std::size_t begin{0};
	auto operator<=>(Source const &) const = default;
};

// what the user decided for an old pole, drop, anchor or gantry include
struct Override {
	bool keepOld{false}; // the include stays as it is, and the wires hanging on it stay old traction
	int card{0}; // the card of the cantilever instead of the one picked by A; 0: picked
	int execution{0}; // its execution; 0: the one of the network
	std::string pole; // the pole instead of the one picked; empty: picked
};

struct Settings {
	std::string prefix; // put before the names of the new entries
	std::optional<std::array<double, 4>> region; // x0 z0 x1 z1: only the chains lying wholly in it
	std::map<Source, Override> overrides;
	std::stop_token stop; // asked to stop: the analysis ends after the file it reads
};

// a definition to take out of a scenery file: its bytes from begin to end
struct Removal {
	std::string file;
	std::size_t begin{0};
	std::size_t end{0};
};

enum class ItemKind { suspension, gantry, anchor, chain, substation, kept };

// an entry made, or an old include left, for the user to look at: where it is and what is doubtful about it
struct Item {
	ItemKind kind{ItemKind::kept};
	std::string name; // of the entry; empty for an include left
	std::string include; // the template of the old include; empty for a chain or a substation
	Source source; // the old definition it comes from: the include, the first span of a chain; "made at <x> <z>" for a support put where there was none
	std::array<double, 3> at{}; // where to look: the wire at a suspension, the middle of a gantry, an anchor, an include left
	std::vector<std::string> doubts; // the problems (as Result::problems names them) which concern it
	std::optional<std::size_t> line; // its entry in Result::lines
	// a suspension: what its card was picked by, the card and the pole it got
	double reach{0.0};
	bool curve{false};
	bool toward{true};
	int execution{0}; // the one of the network
	int card{0};
	int cardExecution{0};
	std::string pole;
	bool drop{false}; // the cantilever hangs on a drop of a gantry: its pole is the drop picked by the length
	std::vector<int> cards; // the cards of its look, side and bend, to choose from
};

struct Result {
	std::vector<std::string> lines; // the entries of the new file
	std::vector<Item> items;
	std::vector<std::pair<std::string, int>> problems; // what couldn't be done as it should, the most frequent first
	std::vector<Removal> removed;
	std::size_t files{0}; // scenery files read
	std::size_t spans{0}; // old spans found
	std::size_t poles{0}; // pole includes found
	std::size_t convertedSpans{0};
	bool stopped{false}; // stopped before the end: nothing else in it
	std::string error; // what went wrong when the analysis couldn't be done
};

// the prefix of the names as the script made it: the name of the scenery file without "$" and the extension, letters and digits only,
// at most 8, and "_"
std::string PrefixOf(std::string_view Root);
// the cards for a cantilever: the silver tube ones or the old ones of tee sections (Tube), for one contact wire, for a wire led off to an
// anchor (Lead: no arms), on a curve, with the arms towards the pole; a rope low over the wire (Rope, m) has cards of its own
std::vector<int> CardsOf(bool Tube, bool Single, bool Lead, bool Curve, bool Toward, double Rope);
Result Convert(std::string const &Root, Catalogue const &Sizes, FileReader const &Reader, Settings const &Options);
// the report of the script (report.txt) without its first lines: "problems:" and the counts
std::vector<std::string> ProblemLines(Result const &Outcome);

} // namespace catenary::conversion
