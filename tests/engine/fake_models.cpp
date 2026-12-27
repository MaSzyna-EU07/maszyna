// stand-ins for the models (model/Model3d.cpp, model/MdlMngr.cpp), their materials and the queue of the events: what the instances
// of the models ask of them goes to the journal of the test

#include "stdafx.h"
#include "fake_models.h"
#include "engine.h"
#include "kept_text.h"

#include "model/AnimModel.h"
#include "model/MdlMngr.h"
#include "model/TreeGenXModels.h"
#include "model/materialdata.h"
#include "scene/scenenode.h"
#include "simulation/simulation.h"

#include <algorithm>
#include <array>
#include <cstddef>
#include <format>
#include <limits>
#include <optional>

event_manager simulation::Events; // NOSONAR(cpp:S5421) the engine's extern global, declared in the headers; it can't be const

namespace {

std::vector<test::Model *> &models()
{
	static std::vector<test::Model *> list;
	return list;
}

std::string vectorText(glm::dvec3 const &Vector)
{
	return std::format("{} {} {}", test::number(Vector.x), test::number(Vector.y), test::number(Vector.z));
}

} // namespace

// the models of a test -----------------------------------------------------------------------------------------------------

test::Model::Model(std::string_view const Name, std::vector<std::string> const &Parts)
{
	for (auto const &name : Parts)
	{
		m_parts.push_back(std::make_unique<TSubModel>());
		m_parts.back()->pName = name;
	}
	models().push_back(this);
	m_model.LoadFromFile(std::string{Name}, false);
}

test::Model::~Model()
{
	std::erase(models(), this);
}

TSubModel *test::Model::part(std::string_view const Name) const
{
	auto const found{std::ranges::find_if(m_parts, [Name](auto const &Part) { return Part->pName == Name; })};
	return found != m_parts.end() ? found->get() : nullptr;
}

std::string test::Model::shown() const
{
	std::string text;
	for (auto const &part : m_parts)
	{
		text += std::format("  {} shown {} level {}\n", part->pName, part->iVisible, number(part->fVisible));
	}
	return text;
}

basic_event *test::someEvent()
{
	static std::max_align_t place{};
	return static_cast<basic_event *>(static_cast<void *>(&place));
}

// the models of the game ---------------------------------------------------------------------------------------------------

TModel3d::~TModel3d() = default;
bool TModel3d::LoadFromText(std::string const &, std::string const &) // NOSONAR(cpp:S6009) signature from model/Model3d.h
{
	return false;
}

bool TModel3d::LoadFromFile(std::string const &FileName, bool) // NOSONAR(cpp:S6009) signature from model/Model3d.h
{
	m_filename = FileName;
	return true;
}
TSubModel *TModel3d::GetFromName(std::string const &Name) const
{
	auto const owner{std::ranges::find_if(models(), [this](test::Model *Model) { return &Model->model() == this; })};
	return owner != models().end() ? (*owner)->part(Name) : nullptr;
}
TModel3d::instance_submodels const &TModel3d::instance_parts()
{
	for (std::size_t i = 0; i < m_instancesubmodels.lights_on.size(); ++i)
	{
		m_instancesubmodels.lights_on[i] = GetFromName(std::format("Light_On0{}", i));
		m_instancesubmodels.lights_off[i] = GetFromName(std::format("Light_Off0{}", i));
	}
	m_instancesubmodels.variants = {GetFromName("winter_variant"), GetFromName("spring_variant"), GetFromName("summer_variant"), GetFromName("autumn_variant")};
	return m_instancesubmodels;
}
std::vector<float> const &TModel3d::lod_bounds() { return m_lodbounds; } // NOSONAR(cpp:S5817) signature from model/Model3d.h
int TModel3d::TerrainCount() const { return 0; }
TSubModel *TModel3d::TerrainSquare(int) { return nullptr; } // NOSONAR(cpp:S5817) signature from model/Model3d.h

thread_local std::size_t TSubModel::iInstance{0};
thread_local std::uint32_t TSubModel::iVariantSeed{7};
thread_local std::string *TSubModel::pasText{nullptr};

TSubModel::~TSubModel() = default;
void TSubModel::SetRotateXYZ(glm::vec3 vNewAngles) { test::note(std::format("{} turned {}", pName, vectorText(vNewAngles))); } // NOSONAR(cpp:S5817) signature from model/Model3d.h
void TSubModel::SetTranslate(glm::vec3 vNewTransVector) { test::note(std::format("{} moved {}", pName, vectorText(vNewTransVector))); } // NOSONAR(cpp:S5817) signature from model/Model3d.h
std::optional<glm::vec3> TSubModel::GetDiffuse(float) { return std::nullopt; } // NOSONAR(cpp:S5817) signature from model/Model3d.h
void TSubModel::SetClipTransform(glm::mat4 const &) { /* no clips here */ } // NOSONAR(cpp:S5817) signature from model/Model3d.h
void TSubModel::SetDiffuseOverride(glm::vec3 const &Color, bool const Includechildren, bool const Includesiblings) // NOSONAR(cpp:S5817) signature from model/Model3d.h
{
	test::note(std::format("{} coloured {} children {} siblings {}", pName, vectorText(Color), Includechildren, Includesiblings));
}
void TSubModel::SetVisibilityLevel(float const Level, bool const Includechildren, bool const Includesiblings)
{
	fVisible = Level;
	test::note(std::format("{} at level {} children {} siblings {}", pName, test::number(Level), Includechildren, Includesiblings));
}

TModel3d *TModelsManager::GetModel(std::string const &Name, bool const dynamic, bool const Logerrors, int const uid, bool const Streamable)
{
	test::note(std::format("model {} wanted, dynamic {} errors {} uid {} streamable {}", Name, dynamic, Logerrors, uid, Streamable));
	auto const found{std::ranges::find_if(models(), [&Name](test::Model *Model) { return Model->model().NameGet() == Name; })};
	return found != models().end() ? &(*found)->model() : nullptr;
}

// the materials, the nodes and the events ------------------------------------------------------------------------------------

void material_data::assign(std::string const &Replacableskin)
{
	test::note(std::format("skin {} looked for", Replacableskin));
	replacable_skins[1] = Replacableskin.find("missing") == std::string::npos ? 5 : null_handle;
}
std::string treegenx::variant_of(std::string_view const Name)
{
	return Name.starts_with("tree") ? std::format("treegenx/{}", Name) : std::string{};
}

// the ranges as the game's node takes them (scene/scenenode.cpp): a model with none is seen from everywhere
scene::basic_node::basic_node(scene::node_data const &Nodedata)
    : node_type{Nodedata.type}, m_rangesquaredmin{Nodedata.range_min * Nodedata.range_min},
      m_rangesquaredmax{Nodedata.range_max >= 0.0 ? Nodedata.range_max * Nodedata.range_max : std::numeric_limits<double>::max()}, m_name{Nodedata.name} {}
float scene::basic_node::radius_() const { return 0.f; }

event_manager::~event_manager() = default;
bool event_manager::AddToQuery(basic_event *, TDynamicObject const *Owner, double const delay) // NOSONAR(cpp:S5817) signature from world/Event.h
{
	test::note(std::format("event queued, vehicle {} delay {}", Owner != nullptr, test::number(delay)));
	return true;
}
