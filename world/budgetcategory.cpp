/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "world/budgetcategory.h"

#include <algorithm>
#include <array>
#include <map>
#include <mutex>
#include <optional>
#include <utility>

#include "world/trees/treemodels.h"

namespace budget_category {

namespace {

using NamedCategory = std::pair<std::string_view, Category>;

// the folders whose models and templates are all of one category
constexpr std::array folders{NamedCategory{"grass_l61/", Category::grass}, NamedCategory{"posers/", Category::person}, NamedCategory{"animals/", Category::animal},
                             NamedCategory{"ogrodzenia/", Category::fence}, NamedCategory{"pojazdy/", Category::vehicle}};

// the names of the models and the templates of pctga, without the extension. not here on purpose: the fields (wiejskie/pole1 and the
// like), whose models hold the ground under the crop
constexpr std::array names{
    NamedCategory{"grass", Category::grass},
    NamedCategory{"plants/grass_30x30", Category::grass},
    NamedCategory{"plants/grass_55x205", Category::grass},
    NamedCategory{"plants/grass_98x51", Category::grass},
    NamedCategory{"plants/grass_9x461", Category::grass},
    NamedCategory{"plants/grass_hex20", Category::grass},
    NamedCategory{"plants/grass_rzeka", Category::grass},
    NamedCategory{"plants/grassl100r0", Category::grass},
    NamedCategory{"plants/skrzyp", Category::grass},
    NamedCategory{"plants/skrzyp_big", Category::grass},
    NamedCategory{"krzak", Category::bush},
    NamedCategory{"plants/krzak", Category::bush},
    NamedCategory{"plants/krzaki_kepa", Category::bush},
    NamedCategory{"plants/bushes_30m", Category::bush},
    NamedCategory{"tree_small", Category::smallTree},
    NamedCategory{"treesmall", Category::smallTree},
    NamedCategory{"tree", Category::tree},
    NamedCategory{"treebig", Category::tree},
    NamedCategory{"plants/zywoplot_10m", Category::hedge},
    NamedCategory{"plants/szpaler_krzakow", Category::hedge},
    // a tripod among the people
    NamedCategory{"posers/camera_on_tripod", Category::none},
    NamedCategory{"kwietnik", Category::furniture},
    NamedCategory{"detal/lawka", Category::furniture},
    NamedCategory{"miejskie/lawka_pkp", Category::furniture},
    NamedCategory{"miejskie/lawka_pkp_1", Category::furniture},
    NamedCategory{"miejskie/lawka_pkp_poj", Category::furniture},
    NamedCategory{"miejskie/lawka_pkp_poj_1", Category::furniture},
    NamedCategory{"miejskie/smietnik120l", Category::furniture},
    NamedCategory{"miejskie/smietnik120l_otwarty", Category::furniture},
    NamedCategory{"peronowe/kosz_pomaranczowy", Category::furniture},
    NamedCategory{"peronowe/kosz_szary", Category::furniture},
    NamedCategory{"peronowe/kosz_zielony", Category::furniture},
    NamedCategory{"peronowe/kosz_zielony_pkp", Category::furniture},
    NamedCategory{"peronowe/kwietnik_hexagon", Category::furniture},
    NamedCategory{"peronowe/lawka01", Category::furniture},
    NamedCategory{"peronowe/lawka02", Category::furniture},
    NamedCategory{"peronowe/lawka03", Category::furniture},
    NamedCategory{"peronowe/lawka_drewniana", Category::furniture},
    NamedCategory{"peronowe/smietnik-wsk", Category::furniture},
    NamedCategory{"pm/fiat126p", Category::vehicle},
    NamedCategory{"pm/jelcz315", Category::vehicle},
};

// the height a tree of the pool of TreeGenX is a small one below, metres: tree_small.t3d is 5 m tall, tree.t3d 15 m
constexpr int treeHeight{10};
// the species of the pool which are shrubs, whatever their height
constexpr std::array<std::string_view, 2> shrubs{"tarnina", "mirabelka"};

// the name in lower case with /, without what may be ahead of it
std::string plainName(std::string_view const name) {
	std::string plain{name};
	std::ranges::transform(plain, plain.begin(), [](char const letter) {
		if (letter == '\\')
			return '/';
		return letter >= 'A' && letter <= 'Z' ? static_cast<char>(letter - 'A' + 'a') : letter;
	});
	plain.erase(0, std::min(plain.find_first_not_of('/'), plain.size()));
	if (constexpr std::string_view models{"models/"}; plain.starts_with(models))
		plain.erase(0, models.size());
	return plain;
}

// the extension taken off the name: the empty string for a name without one
std::string takeExtension(std::string &name) {
	auto const dot{name.rfind('.')};
	if (dot == std::string::npos || name.find('/', dot) != std::string::npos)
		return {};
	auto extension{name.substr(dot)};
	name.erase(dot);
	return extension;
}

// the hash an edited definition of a prefab has in the name of its template (grass~0123456789abcdef.inc) taken off
void dropVariant(std::string &name) {
	constexpr std::size_t digits{16};
	if (auto const tilde{name.rfind('~')}; tilde != std::string::npos && name.size() - tilde - 1 == digits && name.find_first_not_of("0123456789abcdef", tilde + 1) == std::string::npos)
		name.erase(tilde);
}

Category treeCategory(trees::variant const &tree) {
	if (std::ranges::find(shrubs, std::string_view{tree.species}) != shrubs.end())
		return Category::bush;
	return tree.height < treeHeight ? Category::smallTree : Category::tree;
}

struct Notes {
	std::map<std::string, Category, std::less<>> models;
	std::map<std::string, Category, std::less<>> templates;
};
std::mutex &notesLock() {
	static std::mutex lock;
	return lock;
}
Notes &notes() {
	static Notes read;
	return read;
}

std::optional<Category> noted(std::map<std::string, Category, std::less<>> const &categories, std::string_view const key) {
	std::scoped_lock const lock{notesLock()};
	auto const found{categories.find(key)};
	return found == categories.end() ? std::nullopt : std::optional{Known(found->second)};
}

} // namespace

Category CategoryOf(std::string_view const name) {
	auto plain{plainName(name)};
	if (auto const extension{takeExtension(plain)}; false == extension.empty() && extension != ".t3d" && extension != ".e3d" && extension != ".inc")
		return Category::none;
	dropVariant(plain);
	if (auto const named{std::ranges::find(names, std::string_view{plain}, &NamedCategory::first)}; named != names.end())
		return named->second;
	if (auto const folder{std::ranges::find_if(folders, [&plain](NamedCategory const &entry) { return plain.starts_with(entry.first); })}; folder != folders.end())
		return folder->second;
	if (auto const pooled{trees::variant_of(plain)}; false == pooled.empty()) {
		if (auto const tree{trees::parse_variant(pooled)}; tree.has_value())
			return treeCategory(*tree);
	}
	return Category::none;
}

std::string ModelKey(std::string_view const name) {
	auto key{plainName(name)};
	if (auto const extension{takeExtension(key)}; extension != ".t3d" && extension != ".e3d")
		key += extension;
	return key;
}

void NoteModel(std::string_view const name, Category const category) {
	std::scoped_lock const lock{notesLock()};
	notes().models.try_emplace(ModelKey(name), category);
}

void NoteTemplate(std::string_view const file, Category const category) {
	std::scoped_lock const lock{notesLock()};
	notes().templates.try_emplace(plainName(file), category);
}

void Forget() {
	std::scoped_lock const lock{notesLock()};
	notes() = {};
}

Category OfModel(std::string_view const name) {
	return noted(notes().models, ModelKey(name)).value_or(CategoryOf(name));
}

Category OfTemplate(std::string_view const file) {
	return noted(notes().templates, plainName(file)).value_or(CategoryOf(file));
}

} // namespace budget_category
