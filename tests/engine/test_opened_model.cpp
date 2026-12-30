// the model a program is opened with (eu07 -model) through the game's own model manager (model/MdlMngr.cpp), which the other tests stand
// in for (fake_models.cpp): here under another name

#include "stdafx.h"
#include "doctest.h"

#include "model/Model3d.h"
#include "model/TreeGenXModels.h"
#include "utilities/Globals.h"

#include <filesystem>
#include <fstream>
#include <string>

#define TModelsManager openedModelsManager
#define TMdlContainer openedModelContainer
#include "model/MdlMngr.cpp" // NOSONAR: the manager itself, linked under its own name it would clash with the stand-in
#undef TModelsManager
#undef TMdlContainer

std::string treegenx::resolve(std::string const &Name) { return Name; }
float treegenx::sway_reach(TModel3d const &) { return 0.f; }
void treegenx::range_levels(TModel3d &) { /* no trees in these tests */ }
void TModel3d::pin_geometry() const { /* no geometry here */ }

TEST_CASE("the model opened by its whole path is loaded")
{
	// the user named the file, not the data: a check of the paths found in the data mustn't refuse it. when this fails, that check is asked
	// of the model opened as well (model_view::Opened(), application/modelview.h)
	auto const folder{std::filesystem::path{EU07_ENGINE_TESTS_SCRATCH} / "opened_model" / "models" / "bud"};
	std::filesystem::create_directories(folder);
	auto const before{Global.model_view};
	for (std::string const extension : {".t3d", ".e3d", ".ng3d"})
	{
		auto const name{"dom_" + extension.substr(1)};
		std::ofstream{folder / (name + extension)} << 'x';
		Global.model_view = (folder / (name + extension)).generic_string();
		auto const *model{openedModelsManager::GetModel(Global.model_view, false, true, 0, true)};
		REQUIRE(model != nullptr);
		CHECK(model->NameGet() == ToLower((folder / name).generic_string()));
	}
	// opened, but not there
	Global.model_view = (folder / "brak.t3d").generic_string();
	CHECK(openedModelsManager::GetModel(Global.model_view, false, false) == nullptr);
	Global.model_view = before;
	std::error_code error;
	std::filesystem::remove_all(folder.parent_path().parent_path(), error);
}
