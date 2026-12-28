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
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

#include "tools/package/packagenames.h"
#include "tools/package/packagescript.h"
#include "utilities/transparenthash.h"

// what helps to write a script: the words which can stand at a place, where a name is defined, what uses it, and the names nothing
// has. a name is one of the script itself, of its package, or of the scenarios which use the file (ReadSceneryNames())
namespace package_tool {

// a word which can be put at the cursor, and what it is
struct Completion {
	std::string text;
	std::string detail;
};
struct Completions {
	// the word there is, which is replaced
	std::size_t begin{0};
	std::size_t end{0};
	std::vector<Completion> words;
};

class ScriptHelp {
public:
	// the names of the scenarios, once they are read; and whether the package has something of the name (in small letters)
	void SetNames(std::shared_ptr<SceneryNames const> names) { m_names = std::move(names); }
	void SetPackage(std::function<bool(std::string const &)> known) { m_package = std::move(known); }
	std::shared_ptr<SceneryNames const> const &Names() const { return m_names; }

	Completions Complete(Script const &script, std::size_t place) const;
	// the name at the place: the word there, without the quotes; empty for a keyword, a number or no word
	std::string NameAt(Script const &script, std::size_t place) const;
	// where the script itself defines the name
	std::optional<std::size_t> DefinedAt(Script const &script, std::string_view name) const;
	// the places of the script which refer to the name
	std::vector<std::size_t> UsedAt(Script const &script, std::string_view name) const;
	// the names the statements refer to which nothing has, and the events defined twice; none while the names aren't read, or where no
	// scenario uses the file
	std::vector<ScriptProblem> NameProblems(Script const &script) const;

private:
	using NamePlaces = std::unordered_map<std::string, std::vector<std::size_t>, transparent_string_hash, std::equal_to<>>;

	std::shared_ptr<SceneryNames const> m_names;
	std::function<bool(std::string const &)> m_package;
	// the names the script defines, in small letters, with their places; read anew when it changed
	mutable NamePlaces m_own;
	mutable std::uint64_t m_ownOf{0};

	NamePlaces const &own(Script const &script) const;
	// the names the statements refer to which nothing has
	void addUnknown(Script const &script, std::vector<ScriptProblem> &problems) const;
	void addNames(Script const &script, std::string const &written, std::vector<Completion> &words) const;
};

} // namespace package_tool
