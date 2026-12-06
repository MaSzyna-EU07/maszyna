/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/powerline_pole.h"

#include "model/AnimModel.h"
#include "scene/scenelayers.h"
#include "simulation/simulation.h"
#include "utilities/Logs.h"
#include "utilities/parser.h"
#include "utilities/utilities.h"
#include "world/powerline_node.h"

#include <array>
#include <charconv>
#include <cmath>
#include <filesystem>
#include <format>
#include <fstream>
#include <limits>
#include <map>
#include <string_view>
#include <optional>
#include <system_error>

namespace
{

// the radius the instance of a pole is drawn within when its entry gives none (metres)
double constexpr defaultRange{2000.0};
// where the models of the poles are made, in models/
std::string_view constexpr generatedFolder{"generated/powerline/"};

// the catalogue of the game data, read once, the first time a pole needs it
powerline::Catalog const &gameCatalogue()
{
	static powerline::Catalog const catalogue{[] {
		powerline::Catalog read;
		auto const path{std::string{paths::data} + "powerline_catalog.txt"};
		if (false == read.Load(path))
		{
			ErrorLog(std::format(R"(Bad scenario: the catalogue of the power lines "{}" can't be read)", path));
		}
		for (auto const &error : read.Errors())
		{
			ErrorLog(std::format(R"(Bad catalogue: "{}" (line {}): {})", path, error.line, error.text));
		}
		for (auto const &warning : read.Warnings())
		{
			WriteLog(std::format(R"(Catalogue "{}" (line {}): {})", path, warning.line, warning.text));
		}
		return read;
	}()};
	return catalogue;
}

// the model is there: as the T3D made of it, or as the binary one convertmodels made of that. Asked of the disk itself, not
// through FileCased(): in a test run its cache keeps a "no", and the lookup of the model just made would get it. The name comes
// from the code in lowercase, so there's no other case to look for
bool modelThere(std::string_view const File)
{
	auto const stem{std::string{paths::models}.append(File.substr(0, File.size() - std::string_view{".t3d"}.size()))};
	std::error_code error;
	return std::filesystem::exists(stem + ".t3d", error) || std::filesystem::exists(stem + ".e3d", error);
}

// where a part of a model is placed: the last row of the transform that follows "Transform:"; nullopt where it isn't moved
// or the transform isn't numbers (a parameter of the model, (p2))
std::optional<glm::dvec3> placeOf(std::istream &File)
{
	std::array<double, 16> numbers{};
	std::string word;
	for (auto &number : numbers)
	{
		if (false == static_cast<bool>(File >> word))
			return std::nullopt;
		if (auto const [end, error]{std::from_chars(word.data(), word.data() + word.size(), number)}; error != std::errc{} || end != word.data() + word.size())
			return std::nullopt;
	}
	glm::dvec3 const place{numbers[12], numbers[13], numbers[14]};
	if (glm::length(place) < 1e-6)
		return std::nullopt;
	return place;
}

// the model of a luminaire as text, which the model of a pole can take in (an include reads text only), and where its lamp
// is: the middle of where the parts under its light_on part are placed, when some are moved (the glare of the lamp, as the
// street lamps of models/elektryczne/latarnie_cnodax have it). nullopt when the game hasn't the model as text
std::optional<powerline::LampModel> lampModelThere(std::string const &Model)
{
	std::ifstream file{std::filesystem::path{paths::models} / (Model + ".t3d"), std::ios::binary};
	if (false == file.good())
		return std::nullopt;
	glm::dvec3 sum{0.0};
	int count{0};
	bool lit{false}; // the part read is under light_on
	std::string word;
	while (file >> word)
	{
		if (word == "Parent:" && file >> word)
		{
			lit = ToLower(word).starts_with("light_on");
			continue;
		}
		if (word != "Transform:" || false == lit)
			continue;
		if (auto const place{placeOf(file)}; place.has_value())
		{
			sum += *place;
			++count;
		}
	}
	powerline::LampModel found;
	if (count > 0)
		found.lamp = sum / static_cast<double>(count);
	return found;
}

// the textures the model of a luminaire names without a folder (Map: Oprawa_ORZ7) are looked for beside the model taking
// it in, models/generated/powerline/ giving textures/generated/powerline/: a material there of that name points at the
// texture beside the luminaire's own model, where it is (textures/<its folder>/). Written once, never over one there
void pointTexturesOf(std::string const &Model)
{
	std::ifstream file{std::filesystem::path{paths::models} / (Model + ".t3d"), std::ios::binary};
	if (false == file.good())
	{
		return;
	}
	auto const folder{Model.substr(0, Model.rfind('/') + 1)};
	std::string word;
	while (file >> word)
	{
		if (word != "Map:" || false == static_cast<bool>(file >> word))
			continue;
		if (word.find_first_of("/\(") != std::string::npos || ToLower(word) == "none")
			continue;
		auto const name{ToLower(word)};
		auto const material{std::filesystem::path{paths::textures} / generatedFolder / (name + ".mat")};
		std::error_code error;
		// one made before, or the name is found anyway: in textures/ itself (alpha)
		if (std::filesystem::exists(material, error) || false == FileExists({std::string{paths::textures} + name}, {".mat", ".dds", ".tga", ".png", ".bmp"}).first.empty())
			continue;
		if (FileExists({std::string{paths::textures} + folder + name}, {".dds", ".tga", ".png", ".bmp"}).first.empty())
			continue;
		std::filesystem::create_directories(material.parent_path(), error);
		std::ofstream{material, std::ios::binary} << std::format("texture1: {}{}\n", folder, name);
	}
}

} // namespace

powerline::Catalog const &PowerlineCatalogue()
{
	return gameCatalogue();
}

PoleModelFile PoleModel(powerline::PoleSpec const &Spec, std::string &Error)
{
	// what the pole is made of, as its entry says it: the same text, the same model
	static std::map<std::string, PoleModelFile, std::less<>> made;
	auto const key{powerline::PoleText(powerline::PoleEntry{.spec = powerline::Normalized(Spec)}, glm::dvec3{0.0})};
	if (auto const found{made.find(key)}; found != made.end())
	{
		return found->second;
	}
	auto const pole{powerline::BuildPole(gameCatalogue(), Spec, lampModelThere)};
	if (false == pole.error.empty())
	{
		Error = pole.error;
		return {};
	}
	for (auto const &lamp : Spec.lamps)
	{
		if (auto const *luminaire{gameCatalogue().FindLuminaire(lamp.luminaire)}; luminaire != nullptr && false == luminaire->model.empty() && lampModelThere(luminaire->model).has_value())
			pointTexturesOf(luminaire->model);
	}
	PoleModelFile model{std::string{generatedFolder} + powerline::ModelName(Spec, pole), pole.attachments};
	if (false == modelThere(model.file) && false == pole.model.Write(std::filesystem::path{paths::models} / model.file, glm::dvec3{0.0}))
	{
		Error = std::format(R"(the model "{}" can't be written)", model.file);
		return {};
	}
	made.try_emplace(key, model);
	return model;
}

powerpole_node::powerpole_node(scene::node_data const &Nodedata) : powerline_entry(Nodedata) {}

bool powerpole_node::ImportFrom(cParser &Input, glm::dvec3 const &Offset)
{
	if (std::string error; false == powerline::ReadPole(Input, Offset, entry, error))
	{
		ErrorLog(std::format(R"(Bad scenario: power pole "{}" in file "{}" (line {}): {})", m_name, Input.Name(), Input.Line(), error));
		return false;
	}
	location(entry.position);
	return true;
}

void powerpole_node::Define(powerline::PoleEntry const &Pole)
{
	entry = Pole;
	location(entry.position);
	// an instance already made gets the new definition with the next Show(), in place: it stays the one the events know
}

void powerpole_node::Show()
{
	if (editorRemoved || simulation::Region == nullptr)
	{
		return;
	}
	if (model == nullptr)
	{
		makeInstance();
		return;
	}
	refitInstance();
}

void powerpole_node::Hide()
{
	// the instance is hidden, never deleted: the events bound to it keep a valid target (an editor's step taken back shows it again)
	if (model != nullptr)
	{
		model->visible(false);
	}
}

// the file of the model of the entry, made if needed; false and the reason in the log when there's none
bool powerpole_node::fileOfModel()
{
	std::string error;
	made = PoleModel(entry.spec, error);
	if (made.file.empty())
	{
		ErrorLog(std::format(R"(Bad scenario: the model of power pole "{}" can't be made: {})", m_name, error));
		return false;
	}
	return true;
}

void powerpole_node::makeInstance()
{
	if (false == fileOfModel())
	{
		return;
	}
	auto const rangeMax{m_rangesquaredmax < std::numeric_limits<double>::max() ? std::sqrt(m_rangesquaredmax) : defaultRange};
	// a pole off the upright leans its instance as the angles of a model entry lean a model (powerline::PoleTurn())
	auto const angles{entry.lean == glm::dvec2{0.0} ? std::string{} : std::format(" angles {} {} {}", entry.lean.x, entry.yaw, entry.lean.y)};
	auto const text{std::format("node {} {} none model 0 0 0 {} {} none{} endmodel", rangeMax, std::sqrt(m_rangesquaredmin), entry.yaw, made.file, angles)};
	// asked before the instance is made: the table maps a name to the newest of its items, so afterwards the name always
	// finds the pole's own (a model read after the pole is told by its own loading, as a duplicate)
	auto const taken{simulation::Instances.find(m_name) != nullptr};
	model = simulation::State.create_model(text, m_name, entry.position);
	if (model == nullptr)
	{
		ErrorLog(std::format(R"(Bad scenario: the model "{}" of power pole "{}" can't be loaded)", made.file, m_name));
		return;
	}
	if (taken)
	{
		ErrorLog(std::format(R"(Bad scenario: power pole "{}" has the name of a model read before it: the events naming it reach the pole)", m_name));
	}
	// the instance belongs to the pole: the scenery is saved with the entry of the pole, the instance isn't edited by itself
	scene::Layers.count(model->layer(), scene::layer_item::model, -1);
	model->layer(null_handle);
	model->m_generated = true;
	setLights();
}

// the state of the lights of the entry on all the lights of the instance: the boxes' Light_On00 and the luminaires'
// own light_on01 onwards (a light the model hasn't is passed over)
void powerpole_node::setLights() const
{
	for (std::size_t light = 0; light < powerline::MostLights; ++light)
		model->LightSet(static_cast<int>(light), static_cast<float>(entry.lights));
}

void powerpole_node::refitInstance()
{
	if (false == fileOfModel())
	{
		// the instance keeps the model it has, hidden: a pole that can't be made isn't shown as another
		model->visible(false);
		return;
	}
	// the region places a node by where it is and how far it reaches, both of which may change
	simulation::Region->erase(model);
	glm::vec3 const angles{static_cast<float>(entry.lean.x), static_cast<float>(entry.yaw), static_cast<float>(entry.lean.y)};
	model->Load(made.file, "none", nullptr, &angles, nullptr, true);
	model->location(entry.position);
	setLights();
	model->visible(true);
	simulation::Region->insert(model);
}

std::optional<glm::dvec3> powerpole_node::NearestFixing(glm::dvec3 const &Point) const
{
	if (model == nullptr || editorRemoved)
	{
		return std::nullopt;
	}
	return powerline::NearestFixing(made.fixings, entry.position, entry.yaw, Point, entry.lean);
}

std::vector<glm::dvec3> powerpole_node::Fixings() const
{
	std::vector<glm::dvec3> fixings;
	if (model == nullptr || editorRemoved)
	{
		return fixings;
	}
	// each fixing alone, turned as NearestFixing() turns them
	for (auto const &fixing : made.fixings)
	{
		if (auto const placed{powerline::NearestFixing({fixing}, entry.position, entry.yaw, entry.position, entry.lean)}; placed.has_value())
		{
			fixings.push_back(*placed);
		}
	}
	return fixings;
}

float powerpole_node::radius_() const
{
	return 1.0f;
}

void powerpole_node::serialize_(std::ostream & /*Output*/) const
{
	// the poles aren't kept in the binary terrain file: their models are made anew on each load, as the roads are
}

void powerpole_node::deserialize_(std::istream & /*Input*/)
{
	// see serialize_()
}

void powerpole_node::export_as_text_(std::ostream &Output) const
{
	Output << powerline::PoleText(entry, ExportOffset()) << "\n";
}

std::vector<powerline_entry *> PowerlineEntries()
{
	std::vector<powerline_entry *> entries;
	for (auto *line : simulation::PowerLines.sequence())
	{
		entries.push_back(line);
	}
	for (auto *pole : simulation::PowerPoles.sequence())
	{
		entries.push_back(pole);
	}
	return entries;
}
