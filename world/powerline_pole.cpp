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
#include "world/powerline_node.h"

#include <cmath>
#include <format>
#include <limits>

namespace
{

// the radius the instance of a pole is drawn within when its entry gives none (metres)
double constexpr defaultRange{2000.0};

} // namespace

powerpole_node::powerpole_node(scene::node_data const &Nodedata) : powerline_entry(Nodedata) {}

bool powerpole_node::ImportFrom(cParser &Input, glm::dvec3 const &Offset)
{
	std::string error;
	if (false == powerline::ReadPole(Input, Offset, entry, error))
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

void powerpole_node::makeInstance()
{
	auto const range{m_rangesquaredmax < std::numeric_limits<double>::max() ? std::sqrt(m_rangesquaredmax) : defaultRange};
	auto const text{std::format("node {} {} none model 0 0 0 {} {} none endmodel", range, std::sqrt(m_rangesquaredmin), entry.yaw, entry.model)};
	model = simulation::State.create_model(text, m_name, entry.position);
	if (model == nullptr)
	{
		ErrorLog(std::format(R"(Bad scenario: the model "{}" of power pole "{}" can't be loaded)", entry.model, m_name));
		return;
	}
	if (simulation::Instances.find(m_name) != model)
	{
		ErrorLog(std::format(R"(Bad scenario: power pole "{}" has the name of another model: the events naming it reach that model)", m_name));
	}
	// the instance belongs to the pole: the scenery is saved with the entry of the pole, the instance isn't edited by itself
	scene::Layers.count(model->layer(), scene::layer_item::model, -1);
	model->layer(null_handle);
	model->m_generated = true;
	model->LightSet(0, static_cast<float>(entry.lights));
}

void powerpole_node::refitInstance()
{
	// the region places a node by where it is and how far it reaches, both of which may change
	simulation::Region->erase(model);
	glm::vec3 const angles{0.0f, static_cast<float>(entry.yaw), 0.0f};
	model->Load(entry.model, "none", nullptr, &angles, nullptr, true);
	model->location(entry.position);
	model->LightSet(0, static_cast<float>(entry.lights));
	model->visible(true);
	simulation::Region->insert(model);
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
