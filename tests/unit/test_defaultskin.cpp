#include "stdafx.h"

#include "doctest.h"

#include "model/defaultskin.h"

#include <string>
#include <vector>

namespace
{

// the textures of textures/przejazdy of the game data, as the folder holds them
std::vector<std::string> const crossings{"ehz13-grabiszyn.tga", "ehz13-zadbany.tga", "sdk2_led.mat", "sdk2_led.tga", "sdk2_refl.tga", "sdk2_specgloss.tga",
	"sdk2_zarowka-old.tga", "sdk2_zarowka.mat", "sdk2_zarowka.tga", "sdk2_zarowka_refl.tga"};

} // namespace

TEST_CASE("default_skin: the skin of a model which takes one from the scenery, guessed from the textures beside it")
{
	SUBCASE("a skin which shares a word of the name of the model, the simplest of them")
	{
		CHECK(default_skin::Guess("przejazdy/sygnalizator_sdk2.t3d", crossings) == "przejazdy/sdk2_led");
		CHECK(default_skin::Guess("przejazdy/sygnalizator_ehz13_okr.t3d", crossings) == "przejazdy/ehz13-zadbany");
	}
	SUBCASE("the separators of the path and the case of the name don't matter")
	{
		CHECK(default_skin::Guess("Przejazdy\\Sygnalizator_SDK2.e3d", crossings) == "Przejazdy/sdk2_led");
	}
	SUBCASE("the maps of a material aren't a skin")
	{
		CHECK(default_skin::Guess("przejazdy/sygnalizator_sdk2.t3d", {"sdk2_refl.tga", "sdk2_specgloss.dds", "sdk2_normal.png"}).empty());
	}
	SUBCASE("no texture shares a word with the model, or no file is a texture")
	{
		CHECK(default_skin::Guess("przejazdy/rogatka.t3d", crossings).empty());
		CHECK(default_skin::Guess("przejazdy/sygnalizator_sdk2.t3d", {"sdk2_led.txt", "sdk2"}).empty());
	}
	SUBCASE("a model at the top of the folder of the models")
	{
		CHECK(default_skin::Guess("latarnia.t3d", {"latarnia_stara.tga"}) == "latarnia_stara");
	}
}
