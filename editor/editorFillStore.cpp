/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "editor/editorFillStore.hpp"
#include "editor/editorFormat.hpp"

#include "model/AnimModel.h"
#include "simulation/simulation.h"
#include "utilities/Logs.h"

#include <algorithm>
#include <cstdlib>
#include <format>
#include <memory>
#include <set>
#include <sstream>

namespace fill_store
{

namespace
{

std::string const kMark{"//$u"};

// the areas read from the scenery, and whether they were
std::vector<area> &storedAreas()
{
	static std::vector<area> kept;
	return kept;
}

bool &storeLoaded()
{
	static bool done{false};
	return done;
}

// format of the lines, coordinates in the space of the file:
//   area <id> seed <seed> density <per ha> spacing <m> scale <min> <max> rotation <random|fixed> <deg> ground <0|1>
//     set <kind> <id> objects <count> label <text to the end of the line>
//   clear <m from the tracks and the roads>, only where some is kept; an older version passes it over
//   rows <count> <index of a point of the outline>..., only of rows of models: where each of them starts
//   points <count>, only of models at each point of the outline: how many
//   plants <count> <number pick turn size yaw scale gone>..., only of models whose places are given one by one: the one at each
//     point of the outline
//   outline <count> <x y z>...
//   template <node template to the end of the line>
//   end

std::string trimmed(std::string_view const Text)
{
	auto const first{Text.find_first_not_of(" \t")};
	if (first == std::string::npos)
		return {};
	auto const last{Text.find_last_not_of(" \t\r\n")};
	return std::string{Text.substr(first, last - first + 1)};
}

void mark(scene::layer_handle const Layer)
{
	if (false == scene::Layers.valid(Layer))
		return;
	auto const &context{scene::Layers.layer(Layer).context_insert()};
	std::vector<std::string> lines;
	for (auto const &entry : storedAreas())
	{
		if (entry.layer != Layer)
			continue;
		if (lines.empty())
			lines.emplace_back("# areas filled with models in the editor, the simulation skips these lines");
		auto header{format("area %s seed %u density %.3f spacing %.3f", entry.id.c_str(), static_cast<unsigned>(entry.seed), entry.density, entry.spacing)};
		header += format(" scale %.3f %.3f rotation %s %.3f", entry.scale_min, entry.scale_max, entry.random_rotation ? "random" : "fixed", entry.rotation);
		header += format(" ground %d set %d %d objects %zu label %s", entry.models_as_ground ? 1 : 0, entry.set_kind, entry.set_id, entry.objects, entry.label.c_str());
		lines.push_back(std::move(header));
		if (entry.clearance > 0.0f)
			lines.push_back(std::format("clear {:.3f}", entry.clearance));
		if (false == entry.rows.empty())
		{
			auto rows{std::format("rows {}", entry.rows.size())};
			for (auto const start : entry.rows)
				rows += std::format(" {}", start);
			lines.push_back(std::move(rows));
		}
		if (entry.at_point > 0)
			lines.push_back(std::format("points {}", entry.at_point));
		if (false == entry.plants.empty())
		{
			auto plants{std::format("plants {}", entry.plants.size())};
			for (auto const &plant : entry.plants)
				plants += std::format(" {} {:.6f} {:.6f} {:.6f} {:.3f} {:.4f} {}", plant.number, plant.pick, plant.turn, plant.size, plant.yaw, plant.scale, plant.gone ? 1 : 0);
			lines.push_back(std::move(plants));
		}
		auto outline{format("outline %zu", entry.outline.size())};
		for (auto const &point : entry.outline)
		{
			auto const local{context.to_local(point)};
			outline += format(" %.4f %.4f %.4f", local.x, local.y, local.z);
		}
		lines.push_back(std::move(outline));
		for (auto const &entry_template : entry.templates)
			lines.push_back("template " + entry_template);
		lines.emplace_back("end");
	}
	scene::Layers.mark(Layer, kMark, std::move(lines));
}

// reads the lines of the areas kept in the file of a layer, one after another
struct AreaReader
{
	scene::layer_handle layer;
	scene::layer_context const &context;
	area entry;
	bool open{false};

	void readArea(std::istringstream &line)
	{
		entry = area{};
		entry.layer = layer;
		std::string seed;
		std::string density;
		std::string spacing;
		std::string scale;
		std::string rotation;
		std::string rotationkind;
		std::string ground;
		std::string set;
		std::string objects;
		std::string label;
		int groundvalue{1};
		unsigned seedvalue{0};
		line >> entry.id >> seed >> seedvalue >> density >> entry.density >> spacing >> entry.spacing >> scale >> entry.scale_min >> entry.scale_max;
		line >> rotation >> rotationkind >> entry.rotation >> ground >> groundvalue >> set >> entry.set_kind >> entry.set_id >> objects >> entry.objects >> label;
		open = (false == line.fail()) && (false == entry.id.empty()) && label == "label";
		if (false == open)
			return;
		entry.seed = seedvalue;
		entry.random_rotation = (rotationkind != "fixed");
		entry.models_as_ground = (groundvalue != 0);
		std::string rest;
		std::getline(line, rest);
		entry.label = trimmed(rest);
	}

	void readRows(std::istringstream &line)
	{
		std::size_t count{0};
		line >> count;
		std::size_t start{0};
		while (entry.rows.size() < count && line >> start)
			entry.rows.push_back(start);
	}

	void readPlants(std::istringstream &line)
	{
		std::size_t count{0};
		line >> count;
		fill_store::plant plant;
		while (entry.plants.size() < count && line >> plant.number >> plant.pick >> plant.turn >> plant.size >> plant.yaw >> plant.scale >> plant.gone)
			entry.plants.push_back(plant);
	}

	void readOutline(std::istringstream &line)
	{
		std::size_t count{0};
		line >> count;
		for (std::size_t i = 0; i < count && i < 100000; ++i)
		{
			glm::dvec3 point{0.0};
			line >> point.x >> point.y >> point.z;
			if (line.fail())
				break;
			entry.outline.push_back(context.to_world(point));
		}
	}

	void readTemplate(std::istringstream &line)
	{
		std::string rest;
		std::getline(line, rest);
		rest = trimmed(rest);
		if (false == rest.empty())
			entry.templates.push_back(std::move(rest));
	}

	void readEnd()
	{
		open = false;
		if (entry.plants.size() != entry.outline.size())
			entry.plants.clear();
		if (entry.outline.size() >= LeastPoints(entry))
			storedAreas().push_back(std::move(entry));
	}

	void readLine(std::string const &text)
	{
		std::istringstream line{text};
		std::string keyword;
		line >> keyword;
		if (keyword == "area")
			readArea(line);
		else if (keyword == "clear" && open)
			line >> entry.clearance;
		else if (keyword == "rows" && open)
			readRows(line);
		else if (keyword == "points" && open)
			line >> entry.at_point;
		else if (keyword == "plants" && open)
			readPlants(line);
		else if (keyword == "outline" && open)
			readOutline(line);
		else if (keyword == "template" && open)
			readTemplate(line);
		else if (keyword == "end" && open)
			readEnd();
	}
};

} // namespace

std::vector<std::vector<glm::dvec3>> RowsOf(area const &Area)
{
	std::vector<std::vector<glm::dvec3>> rows;
	for (std::size_t i = 0; i < Area.rows.size(); ++i)
	{
		auto const end{std::min(i + 1 < Area.rows.size() ? Area.rows[i + 1] : Area.outline.size(), Area.outline.size())};
		if (Area.rows[i] < end)
			rows.emplace_back(Area.outline.begin() + static_cast<std::ptrdiff_t>(Area.rows[i]), Area.outline.begin() + static_cast<std::ptrdiff_t>(end));
	}
	return rows;
}

void reset()
{
	storedAreas().clear();
	storeLoaded() = false;
}

void load()
{
	if (storeLoaded() || scene::Layers.empty())
		return;
	storeLoaded() = true;
	storedAreas().clear();
	for (auto const layer : scene::Layers.marked_layers(kMark))
	{
		AreaReader reader{layer, scene::Layers.layer(layer).context_insert()};
		for (auto const &text : scene::Layers.marked(layer, kMark))
			reader.readLine(text);
	}
	if (false == storedAreas().empty())
		WriteLog(std::format("Editor: {} filled area(s) read from the scenery", storedAreas().size()), logtype::generic);
}

std::vector<area> const &areas()
{
	load();
	return storedAreas();
}

area const *find(std::string const &Id)
{
	load();
	auto const lookup{std::ranges::find_if(storedAreas(), [&Id](area const &Entry) { return Entry.id == Id; })};
	return lookup != storedAreas().end() ? std::to_address(lookup) : nullptr;
}

std::string next_id()
{
	load();
	for (std::size_t number = storedAreas().size() + 1;; ++number)
	{
		auto const id{std::format("fill{}", number)};
		if (find(id) == nullptr && simulation::Instances.find(model_name(id, 0)) == nullptr)
			return id;
	}
}

void put(area Entry)
{
	load();
	std::set layers{Entry.layer};
	if (auto const existing{std::ranges::find_if(storedAreas(), [&Entry](area const &Other) { return Other.id == Entry.id; })}; existing != storedAreas().end())
	{
		layers.insert(existing->layer);
		*existing = std::move(Entry);
	}
	else
		storedAreas().push_back(std::move(Entry));
	for (auto const layer : layers)
		mark(layer);
}

void forget(std::string const &Id)
{
	load();
	std::set<scene::layer_handle> layers;
	for (auto const &entry : storedAreas())
		if (entry.id == Id)
			layers.insert(entry.layer);
	std::erase_if(storedAreas(), [&Id](area const &Entry) { return Entry.id == Id; });
	for (auto const layer : layers)
		mark(layer);
}

std::string model_name(std::string const &Id, std::size_t const Number)
{
	return std::format("{}_{}", Id, Number);
}

bool owns(std::string_view const Id, std::string_view const Name)
{
	if (Name.size() <= Id.size() + 1 || Name.compare(0, Id.size(), Id) != 0 || Name[Id.size()] != '_')
		return false;
	return std::all_of(Name.begin() + static_cast<std::ptrdiff_t>(Id.size()) + 1, Name.end(), [](char const Character) { return Character >= '0' && Character <= '9'; });
}

} // namespace fill_store
