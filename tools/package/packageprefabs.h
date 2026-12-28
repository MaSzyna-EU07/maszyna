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
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

#include "tools/package/packageevents.h"
#include "tools/package/packagerecords.h"
#include "utilities/transparenthash.h"
#include "world/worldsourceprefab.h"
#include "world/worldsourceprefabrecords.h"

// the prefabs of a package in eu07-package (docs/world-format-eu07.md, section 13, "Prefabs in the packages"): the include directives
// of the templates in the texts of its runs, which a package of version 6 keeps as instance records, each with the definition of its
// template (from the store of the prefabs, where the records of the package named it, or made of the template's file), its parameters,
// and the records the template makes with them
namespace package_tool {

// an include directive of a run: its bytes, the file it includes and the values of its parameters as written
struct InstanceEntry {
	std::size_t source{0};
	std::size_t begin{0};
	std::size_t end{0};
	std::string file;
	std::vector<std::string> parameters;
};

// a parameter of a template: its number (pN), and the lines of the template it is in
struct TemplateParameter {
	std::uint32_t number{0};
	std::vector<std::string> uses;
};

// the template of an instance: its definition and where it came from, or why there's none
struct TemplateInfo {
	std::optional<world_source_prefab::Definition> definition;
	std::uint64_t name{0};
	// "store" (the definition in the store of the prefabs), "file" (made of the template's file), empty for none
	std::string from;
	std::string problem;
	std::vector<TemplateParameter> parameters;
};

// the include directives of the texts, in their order
std::vector<InstanceEntry> ScanInstances(std::vector<EventSource> const &sources);
// the folder of the sceneries of a package in its folder source/ (the parent of source), empty for none
std::filesystem::path SceneryFolderOf(std::filesystem::path const &packageFolder);
// the template of the file, as a directive names it: the definition the records of the package read named, from the store of the
// prefabs, else made of the file of the template in the folder of the sceneries
TemplateInfo FindTemplate(std::filesystem::path const &sceneryFolder, std::string const &file);
// the text of the template with the values of the parameters in place of (pN); a parameter without a value stays (pN)
std::string Expanded(world_source_prefab::Definition const &definition, std::vector<std::string> const &parameters);
// the directive of the file and the parameters, as a run writes it; empty if a value can't be one word of it (white space, a ;, a
// quote, a comment, end or include)
std::string DirectiveText(std::string_view file, std::vector<std::string> const &parameters);

// an edited definition stands for its template under a name of its own, which the instances pointed to it name: the template's file
// with ~ and the name of the definition (16 hexadecimal digits) ahead of its extension (tpl/cell~0123456789abcdef.inc), so that the
// other instances keep the definition they had. VariantFile gives that name, TemplateBase the template's file of a name of either kind
std::string VariantFile(std::string_view file, std::uint64_t definition);
std::string TemplateBase(std::string_view file);

// the body of a template of Windows-1250 with its words and texts as the window shows them (UTF-8); whether it was of it. and back, for
// the definition written: false if an edit has a character Windows-1250 hasn't
bool ShowBody(world_source_prefab_records::Body &body);
bool Cp1250Body(world_source_prefab_records::Body &body);

// an instance of a template in a package of the folder of the sceneries
struct UseEntry {
	std::filesystem::path package;
	std::size_t run{0};
	std::string file;
	std::vector<std::string> parameters;
};
// the instances of the template (of either kind of name, TemplateBase()) in the packages of the folder source/ of the folder of the
// sceneries, in the order of their folders; the packages which can't be read are left out
std::vector<UseEntry> FindUses(std::filesystem::path const &sceneryFolder, std::string_view file);
// a template goes by its name in the window, without the .inc its uses name it with: what it is kept in is no text file. and back, the
// name as a use has it
std::string TemplateTitle(std::string_view file);
std::string TemplateFile(std::string_view title);
// the body of a template written as text, its parameters as they were declared: a new one of the text gets the type of the fields it is in,
// one the text no longer has goes, unless its author gave it a name or a value. the reason why no definition can be made of it otherwise
std::string BodyOfText(std::string text, std::vector<world_source_prefab::Declaration> const &declared, world_source_prefab_records::Body &body);
// the definition of the edited body written into the store of the prefabs of the folder of the sceneries, unless it is there; its name.
// the reason why it can't be written otherwise: a record which isn't as its form has it or which the game would read otherwise, a value
// for none which is no word of a directive
std::string StoreDefinition(std::filesystem::path const &sceneryFolder, world_source_prefab_records::Body const &body, std::uint64_t &name);

// how a package uses a template: how often by the definition given, how often by another one of the same name; whether a file of it is of
// an older version, which a save writes whole in the newest one
struct PackageUse {
	std::filesystem::path package;
	std::size_t uses{0};
	std::size_t others{0};
	bool older{false};
};
// the packages of the folder source/ of the folder of the sceneries whose instance records use the template, in the order of their folders
std::vector<PackageUse> FindPackageUses(std::filesystem::path const &sceneryFolder, std::string_view file, std::uint64_t definition);

// the names the packages and the stored scenarios of a folder of sceneries use templates by, in small letters, each with its definitions
// (0 for one a scenario uses, whose definition its text doesn't say)
using TemplateNames = std::unordered_map<std::string, std::vector<std::uint64_t>, transparent_string_hash, std::equal_to<>>;
TemplateNames ReadTemplateNames(std::filesystem::path const &sceneryFolder);
// why the definition can't be used by the name: it isn't one of a template, a file has it, which the game would read, or another
// definition does. empty where it can
std::string TemplateNameFault(std::filesystem::path const &sceneryFolder, TemplateNames const &names, std::string_view name, std::uint64_t definition);
// a name for a definition made of a change of the template: its name with the first number which is free (cell-2.inc)
std::string ProposedTemplateName(std::filesystem::path const &sceneryFolder, TemplateNames const &names, std::string_view file, std::uint64_t definition);
// the stored scenarios of the folder which include the template themselves, and how many times
struct ScenarioUse {
	std::string scenario;
	std::size_t uses{0};
};
std::vector<ScenarioUse> FindScenarioUses(std::filesystem::path const &sceneryFolder, std::string_view file);

// the instances of the templates of the texts of a file, with the templates of their files
class PrefabIndex {
public:
	PrefabIndex(std::vector<EventSource> const &sources, std::filesystem::path const &sceneryFolder);

	std::vector<InstanceEntry> const &Instances() const { return m_instances; }
	std::uint64_t Serial() const { return m_serial; }
	// the templates, in the order of their names, and their instances
	std::vector<std::string> const &Files() const { return m_files; }
	TemplateInfo const &Template(std::string const &file) const;
	std::vector<std::size_t> InstancesOf(std::string_view file) const;
	// the instances whose file or a value of a parameter holds the text (case aside)
	std::vector<std::size_t> Filter(std::string_view text) const;

private:
	std::vector<InstanceEntry> m_instances;
	std::vector<std::string> m_files;
	std::vector<TemplateInfo> m_templates;
	std::uint64_t m_serial{NextSerial()};
};

} // namespace package_tool
