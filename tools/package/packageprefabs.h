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
#include <vector>

#include "tools/package/packageevents.h"
#include "tools/package/packagerecords.h"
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
// the body as the window shows it, of a template of Windows-1250 in UTF-8 (true for one), and the edited one back in its own bytes; false
// where a character typed has none
bool ShowBody(world_source_prefab_records::Body &body);
bool Cp1250Body(world_source_prefab_records::Body &body);
// the definition of the edited body written into the store of the prefabs of the folder of the sceneries, unless it is there; its name.
// the reason why it can't be written otherwise: a record which isn't as its form has it or which the game would read otherwise, a value
// for none which is no word of a directive
std::string StoreDefinition(std::filesystem::path const &sceneryFolder, world_source_prefab_records::Body const &body, std::uint64_t &name);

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
