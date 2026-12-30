#include "stdafx.h"
#include "doctest.h"
#include "scratch.h"
#include "application/modelview.h"
#include "utilities/Globals.h"
#include "utilities/fileassociation.h"

#include <algorithm>
#include <filesystem>
#include <format>
#include <fstream>
#include <string>
#include <utility>
#include <vector>

#ifdef _WIN32
#include <windows.h>
#endif

namespace
{

std::filesystem::path const data{u8"C:/Users/Jan Kowalski/Gra próbna/pctga"};

} // namespace

TEST_CASE("a model opened by itself finds the folder of its data, whatever the spaces and the letters of the path")
{
	auto const model{data / u8"models/bud/blok_11.t3d"};
	REQUIRE(model_view::DataRoot(model).has_value());
	CHECK(*model_view::DataRoot(model) == data);
	CHECK(model_view::TextureFolder(model) == (data / "textures/bud").generic_string() + '/');
	CHECK(model_view::SceneryName(model) == "bud/blok_11");
	// straight in models: the textures of the data
	CHECK(model_view::TextureFolder(data / "models/br3s.t3d") == (data / "textures").generic_string() + '/');
	// a model of a vehicle: the folder of the vehicle, as the game sets it for its models, and the name from dynamic
	auto const wagon{data / "dynamic/pkp/wap_v1/main/wap_y25.t3d"};
	CHECK(*model_view::DataRoot(wagon) == data);
	CHECK(model_view::TextureFolder(wagon) == (data / "dynamic/pkp/wap_v1").generic_string() + '/');
	CHECK(model_view::SceneryName(wagon) == "pkp/wap_v1/main/wap_y25");
	// the case of the folders as Windows gives it
	CHECK(*model_view::DataRoot(data / "Models/Bud/Blok.t3d") == data);
}

TEST_CASE("a model outside the data of the game has its textures beside it and no folder of data")
{
	auto const model{std::filesystem::path{"D:/Pobrane/model/dom.t3d"}};
	CHECK_FALSE(model_view::DataRoot(model).has_value());
	CHECK(model_view::TextureFolder(model) == "D:/Pobrane/model/");
	CHECK(model_view::SceneryName(model) == "dom");
}

TEST_CASE("the skins of a model are those the sceneries of its data put on it, directly or through an include")
{
	test::scratch_folder const folder{"model_view_skins"};
	folder.write("scenery/bud/blok_11.inc", "origin (p2) (p3) (p4)\r\nnode -1 0 none model 0 0 0 0 bud/blok_11.t3d (p1) lights 4.2 endmodel\r\nendorigin\r\n");
	folder.write("scenery/miasto.scm",
	             "include bud/blok_11.inc bud/blokgreen 10 0 5 end\r\ninclude bud/blok_11.inc bud/blokpompas 20 0 5 end\r\n"
	             "include bud/blok_11.inc bud/blokgreen 30 0 5 end\r\n"
	             "node -1 0 none model 1 0 1 0 bud/blok_11.t3d bud/blokcze endmodel\r\n"
	             "node -1 0 none model 1 0 1 0 bud/blok_111.t3d bud/inny endmodel\r\n");
	folder.write("textures/bud/blokgreen.tga", "x");
	// each once, in the order the files are found in, which the system decides
	auto skins{model_view::SceneSkins(folder.root(), "bud/blok_11")};
	std::ranges::sort(skins);
	CHECK(skins == std::vector<std::string>{"bud/blokcze", "bud/blokgreen", "bud/blokpompas"});
}

TEST_CASE("the skins found for a model are named from its textures, never whole: a colon would be taken for the traits of a texture")
{
	test::scratch_folder const folder{"model_view_names"};
	folder.write("models/bud/blok_11.t3d", "x");
	folder.write("textures/bud/blokgreen.tga", "x");
	auto const model{folder.root() / "models/bud/blok_11.t3d"};
	CHECK(model_view::GuessedSkin(model).empty());
	folder.write("textures/bud/blok_11.tga", "x");
	CHECK(model_view::GuessedSkin(model) == "bud/blok_11");
	CHECK(model_view::VehicleSkins(model).empty());
	// a vehicle: from its own folder, in which the game looks for its textures
	folder.write("dynamic/pkp/wap/main/wap.e3d", "x");
	folder.write("dynamic/pkp/wap/3151,1.mat", "x");
	folder.write("dynamic/pkp/wap/3151,2.mat", "x");
	folder.write("dynamic/pkp/wap/2150,1.mat", "x");
	folder.write("dynamic/pkp/wap/wap_wnetrze.dds", "x");
	auto const vehicle{folder.root() / "dynamic/pkp/wap/main/wap.e3d"};
	CHECK(model_view::VehicleSkins(vehicle) == std::vector<std::string>{"2150", "3151"});
	CHECK(model_view::GuessedSkin(vehicle) == "wap_wnetrze");
	// a model outside any data: from the folder it is in
	folder.write("pobrane/dom.t3d", "x");
	folder.write("pobrane/dom_sciana.png", "x");
	CHECK(model_view::GuessedSkin(folder.root() / "pobrane/dom.t3d") == "dom_sciana");
}

TEST_CASE("a file whose name the code page can't hold, beside the model or among the sceneries, is passed over")
{
	test::scratch_folder const folder{"model_view_code_page"};
	folder.write("pobrane/dom.t3d", "x");
	folder.write("pobrane/dom_sciana.png", "x");
	folder.write("scenery/miasto.scm", "node -1 0 none model 1 0 1 0 bud/dom.t3d bud/tynk endmodel\r\n");
	std::filesystem::path const foreign{u8"\u0434\u043e\u043c \U0001F600"};
	for (auto const *place : {u8"pobrane/", u8"scenery/"})
	{
		for (auto const *extension : {u8",1.mat", u8".png", u8".inc", u8".\U0001F600"})
		{
			auto file{folder.root() / place};
			file += foreign;
			file += extension;
			std::ofstream{file} << "node -1 0 none model 1 0 1 0 bud/dom.t3d (p1) endmodel\r\n";
			REQUIRE(std::filesystem::exists(file));
		}
	}
	auto const model{folder.root() / "pobrane/dom.t3d"};
	CHECK(model_view::GuessedSkin(model) == "dom_sciana");
	CHECK_NOTHROW(model_view::VehicleSkins(model));
	CHECK(model_view::SceneSkins(folder.root(), "bud/dom") == std::vector<std::string>{"bud/tynk"});
}

TEST_CASE("the model opened is loaded from the file asked for, any other from whichever file it has")
{
	auto const before{Global.model_view};
	Global.model_view = "D:/Dane/models/bud/Blok.v2.T3D";
	CHECK(model_view::OpenedAs("d:/dane/models/bud/blok.v2") == ".t3d");
	CHECK(model_view::OpenedAs("d:/dane/models/bud/blok").empty());
	CHECK(model_view::OpenedAs("models/bud/blok.v2").empty());
	Global.model_view = "D:/Dane/models/bud/blok.ng3d";
	CHECK(model_view::OpenedAs("d:/dane/models/bud/blok") == ".ng3d");
	Global.model_view = "D:/Dane/models/bud/blok.e3d";
	CHECK(model_view::OpenedAs("d:/dane/models/bud/blok") == ".e3d");
	Global.model_view = "D:/Dane/models/bud/blok.obj";
	CHECK(model_view::OpenedAs("d:/dane/models/bud/blok").empty());
	Global.model_view.clear();
	CHECK(model_view::OpenedAs("d:/dane/models/bud/blok").empty());
	Global.model_view = before;
}

TEST_CASE("the textures of the model opened are found by their whole paths, a name in the data leads no further than its data")
{
	test::scratch_folder const folder{"model_view_paths"};
	folder.write("dane/models/bud/dom.t3d", "x");
	folder.write("dane/textures/bud/sciana.png", "x");
	folder.write("dane/textures/dach.mat", "x");
	folder.write("tajne.png", "x");
	auto const model{Global.model_view};
	auto const current{Global.asCurrentTexturePath};
	Global.model_view = folder.path("dane/models/bud/dom.t3d");
	model_view::SetOwnData(folder.root() / "dane");
	// while the model is loaded its folder of textures is the current one, as TModelsManager::GetModel() sets it
	Global.asCurrentTexturePath = model_view::TextureFolder(Global.model_view);
	using found = std::pair<std::string, std::string>;
	std::vector<std::string> const extensions{".mat", ".png"};
	CHECK(model_view::OwnFile("sciana", extensions) == found{folder.path("dane/textures/bud/sciana"), ".png"});
	CHECK(model_view::OwnFile("bud/sciana", extensions) == found{folder.path("dane/textures/bud/sciana"), ".png"});
	CHECK(model_view::OwnFile("../dach", extensions).second == ".mat");
	// the same files, and those beside the data, named by a .t3d or a .mat out of the data or whole: nothing of the user's
	CHECK(model_view::OwnPaths(folder.path("dane/textures/bud/sciana")).empty());
	CHECK(model_view::OwnPaths("C:/Windows/win").empty());
	CHECK(model_view::OwnPaths("//eu07-unit-test.invalid/share/x").empty());
	CHECK(model_view::OwnFile("../../../tajne", extensions).first.empty());
	CHECK(model_view::OwnFile("..\\../.. /tajne", extensions).first.empty());
	// another model loaded meanwhile has the textures of the game: only those of the data of the model shown are looked in first
	Global.asCurrentTexturePath = "textures/bud/";
	CHECK(model_view::OwnPaths("bud/sciana") == std::vector<std::string>{folder.path("dane/textures/bud/sciana")});
	model_view::SetOwnData({});
	// a model in no data: its own folder and nothing above it
	Global.model_view = folder.path("dane/pobrane/dom.t3d");
	Global.asCurrentTexturePath = model_view::TextureFolder(Global.model_view);
	CHECK(model_view::OwnPaths("sciana") == std::vector<std::string>{folder.path("dane/pobrane/sciana")});
	CHECK(model_view::OwnPaths("../textures/dach").empty());
	Global.asCurrentTexturePath = current;
	Global.model_view = model;
}

TEST_CASE("of the data of the model only its models, vehicles and textures are read, never its settings")
{
	test::scratch_folder const folder{"model_view_own"};
	folder.write("eu07.ini", "x");
	folder.write("data/load_weights.txt", "x");
	folder.write("models/bud/okno.inc", "x");
	folder.write("textures/bud/blok.mat", "x");
	model_view::SetOwnData(folder.root());
	CHECK(model_view::InOwnData("eu07.ini").empty());
	CHECK(model_view::InOwnData("data/load_weights.txt").empty());
	CHECK(model_view::InOwnData("models\\bud/okno.inc") == (folder.root() / "models/bud/okno.inc").generic_string());
	CHECK(model_view::InOwnData("textures/bud/blok.mat") == (folder.root() / "textures/bud/blok.mat").generic_string());
	CHECK(model_view::InOwnData("models/bud/brak.inc").empty());
	CHECK(model_view::InOwnData("models/../eu07.ini").empty());
	CHECK(model_view::InOwnData("models/../models/bud/okno.inc") == (folder.root() / "models/../models/bud/okno.inc").generic_string());
	model_view::SetOwnData({});
	CHECK(model_view::OwnPaths("bud/blok").empty());
	CHECK(model_view::InOwnData("models/bud/okno.inc").empty());
}

TEST_CASE("the scene of a model is written into the folder given, and nowhere without one")
{
	test::scratch_folder const folder{"model_view_scene"};
	CHECK(model_view::WriteScenery(folder.root() / "model_view", "model.scn"));
	CHECK(std::filesystem::exists(folder.root() / "model_view/model.scn"));
	// no folder of the caches: not into the folder the game runs in
	CHECK_FALSE(model_view::WriteScenery({}, "model_view_nowhere.scn"));
	CHECK_FALSE(std::filesystem::exists("model_view_nowhere.scn"));
}

#ifdef _WIN32
TEST_CASE("the association of the models is made under the classes given, keeps the type the extension had and gives it back")
{
	// a key of its own for the test, never the classes the user's Explorer reads
	std::wstring const classes{L"Software\\MaSzynaTest\\Classes"};
	RegDeleteTreeW(HKEY_CURRENT_USER, L"Software\\MaSzynaTest");
	HKEY handle{nullptr};
	REQUIRE(RegCreateKeyExW(HKEY_CURRENT_USER, (classes + L"\\.t3d").c_str(), 0, nullptr, 0, KEY_SET_VALUE, nullptr, &handle, nullptr) == ERROR_SUCCESS);
	std::wstring const before{L"Blender.t3d"};
	RegSetValueExW(handle, nullptr, 0, REG_SZ, reinterpret_cast<BYTE const *>(before.c_str()), static_cast<DWORD>((before.size() + 1) * sizeof(wchar_t)));
	RegCloseKey(handle);

	std::filesystem::path const program{u8"C:/Gry/MaSzyna próbna/eu07.exe"};
	auto const association{model_view::ModelAssociation(program)};
	CHECK(association.command == std::format(L"\"{}\" -model \"%1\"", program.wstring()));
	CHECK(file_association::Register(classes, association, L"Edytuj").empty());
	CHECK(file_association::Default(classes, L".t3d") == L"MaSzyna.Model");
	CHECK(file_association::Default(classes, L".e3d") == L"MaSzyna.Model");
	CHECK(file_association::Default(classes, L"MaSzyna.Model\\shell\\open\\command") == association.command);
	// registered again, what the extension had before is still the first type
	CHECK(file_association::Register(classes, association, L"Edytuj").empty());

	CHECK(file_association::Unregister(classes, association).empty());
	CHECK(file_association::Default(classes, L".t3d") == before);
	CHECK(file_association::Default(classes, L".e3d").empty());
	CHECK(file_association::Default(classes, L"MaSzyna.Model").empty());
	RegDeleteTreeW(HKEY_CURRENT_USER, L"Software\\MaSzynaTest");
}

TEST_CASE("a program installed for all the users stays on the menu of the files, and its type comes back by itself")
{
	std::wstring const classes{L"Software\\MaSzynaTest\\Machine"};
	RegDeleteTreeW(HKEY_CURRENT_USER, classes.c_str());
	// .bat has its type under HKEY_LOCAL_MACHINE on every Windows
	auto association{model_view::ModelAssociation(u8"C:/Gry/MaSzyna/eu07.exe")};
	association.extensions = {L".bat"};
	CHECK(file_association::Register(classes, association, L"Edytuj").empty());
	CHECK(file_association::Default(classes, L".bat") == association.type);
	CHECK_FALSE(file_association::Default(classes, L"SystemFileAssociations\\.bat\\shell\\MaSzyna.Edit\\command").empty());
	CHECK(RegGetValueW(HKEY_CURRENT_USER, (classes + L"\\.bat\\OpenWithProgids").c_str(), L"batfile", RRF_RT_ANY, nullptr, nullptr, nullptr) == ERROR_SUCCESS);
	// none is kept as the user's own: without ours the one of the machine shows again
	CHECK(file_association::Unregister(classes, association).empty());
	CHECK(file_association::Default(classes, L".bat").empty());
	RegDeleteTreeW(HKEY_CURRENT_USER, L"Software\\MaSzynaTest");
}
#endif
