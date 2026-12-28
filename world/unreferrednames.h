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
#include <set>
#include <string>
#include <functional>
#include <string_view>
#include <unordered_map>
#include <unordered_set>

#include "utilities/functionref.h"
#include "utilities/transparenthash.h"

// the names of the model instances nothing refers to, which the source of the world format puts into the surroundings with their names
// kept (unreferred_models() in simulation/simulationstateserializer.cpp): the words of the files of a scenario which may name them, and
// what its Lua scripts may name them by
namespace unreferred_names {

// counts the words of the text which are among the names counted, in lower case as the parser reads a name. the words are split by the
// separators of the parser and of the lists of names (spaces, ';', ',', '|'), the quotes and brackets around names, and by ':' and '='
// which join a name to what follows it
void CountWords(std::string_view Text, std::unordered_map<std::string_view, std::size_t> &Counts);

// whether the test takes the name of a model instance of the text (node <range> <range> <name> model), in lower case; no other word
bool AnyModel(std::string_view Text, function_ref<bool(std::string_view)> Test);

// what Lua scripts may name a node by: their words, split as CountWords() splits them, and their string literals of two characters or
// more, of which a name may be built. a quote in a comment opens no literal, and one not closed on its line is none
class ScriptNames {
public:
	// adds the text of a script, in lower case
	void Add(std::string_view Text);
	// whether the scripts may name the node: its name is one of their words, or begins or ends with one of their literals
	bool Name(std::string_view Name) const;
	// the models the scripts give a skin to (model_settexture_n(), the one function which looks a model up): those named by a literal,
	// and whether a script has a name it builds or keeps elsewhere, which only Name() can tell of
	std::set<std::string, std::less<>> const &SkinnedModels() const { return skinned; }
	bool SkinsBuiltNames() const { return skinsBuilt; }

private:
	void addSkinned(std::string_view Text);

	std::set<std::string, std::less<>> skinned;
	bool skinsBuilt{false};
	std::unordered_set<std::string, transparent_string_hash, std::equal_to<>> words;
	std::unordered_set<std::string, transparent_string_hash, std::equal_to<>> literals;
	// the lengths of those literals
	std::set<std::size_t> lengths;
};

} // namespace unreferred_names
