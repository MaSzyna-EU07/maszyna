#include "stdafx.h"
#include "doctest.h"
#include "scratch.h"
#include "application/modelview.h"
#include "utilities/fileassociation.h"

#include <algorithm>
#include <filesystem>
#include <format>
#include <string>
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
	// a skin the data has is named whole, one it doesn't as the scenery names it, for the game's own data
	CHECK(model_view::SkinFile(folder.root(), "bud/blokgreen") == (folder.root() / "textures/bud/blokgreen").generic_string());
	CHECK(model_view::SkinFile(folder.root(), "bud/blokpompas") == "bud/blokpompas");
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
#endif
