/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cstdint>
#include <string>
#include <string_view>

// what a model or a template of the scenery is, for the settings of the picture which draw fewer of a kind of things on a weak graphics
// card, each kind with a budget of its own (docs/world-format-eu07.md, section 13, "The budget categories"). a package holds the
// category once for each of its models and each definition of a prefab; where none is held, it is told from the name. engine-free
namespace budget_category {

// kept in the files by these numbers: new ones go at the end, none changes its number. a number this build doesn't know (of a newer
// one) stays as it is through a save, and counts as none (Known())
enum class Category : std::uint8_t {
	// of no budget: never left out
	none,
	grass,
	bush,
	smallTree,
	tree,
	// a row of bushes planted as a fence, which would show a gap
	hedge,
	person,
	animal,
	fence,
	// benches, bins and flower stands
	furniture,
	// the cars, tractors, bicycles and the like standing as models; not the ones which drive (node dynamic)
	vehicle
};
inline constexpr Category last_category{Category::vehicle};

// the category, or none for one of a number this build doesn't know
constexpr Category Known(Category const category) {
	return category > last_category ? Category::none : category;
}

// the category told from the name of a model (grass.t3d, plants/krzak.t3d, treegenx/dab_szypulkowy_h14_o_v2) or of a template
// (grass_l61/1.inc), in any case, with either slash, with models/ ahead of it or not; none for a name not known. the names are those the
// sceneries use, whole: a word in a name (krowa_stoi_je_trawe, dom_zielony) tells nothing
Category CategoryOf(std::string_view name);
// the name of a model as the packages and the notes below hold it: in lower case, with /, without models/ ahead of it and the extension
std::string ModelKey(std::string_view name);

// the categories the packages and the definitions of the prefabs read give, for the load: noted as they are read, forgotten as a new
// load starts. the first one noted for a name stays. may be called from any thread
void NoteModel(std::string_view name, Category category);
void NoteTemplate(std::string_view file, Category category);
void Forget();
// what the game goes by: the category noted for the model or the template, else the one told from its name. of templates which include
// each other the outermost with a category tells what its models are. look a model up once, not for each of its instances
Category OfModel(std::string_view name);
Category OfTemplate(std::string_view file);

} // namespace budget_category
