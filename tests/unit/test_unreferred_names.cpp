#include "stdafx.h"
#include "doctest.h"

#include "world/unreferrednames.h"

#include <set>
#include <string>
#include <string_view>
#include <unordered_map>

// the names of the model instances nothing refers to (world/unreferrednames.h): the words of the files counted, and what the Lua scripts
// may name a node by

TEST_CASE("unreferred names: the words of a scenery file are counted by name, in lower case") {
	std::string const tree{"editor_1f0c-aa"};
	std::string const lamp{"lamp1"};
	std::string const sign{"sign"};
	std::unordered_map<std::string_view, std::size_t> counts{{tree, 0}, {lamp, 0}, {sign, 0}};
	unreferred_names::CountWords("node -1 0 EDITOR_1F0C-AA model 1 2 3 0 tree.t3d none endmodel\r\n"
	                             "node -1 0 lamp1 model 0 0 0 0 lamp.t3d none endmodel\n"
	                             "event lights_on lights 0 lamp1|lamp2 1.0 endevent\n"
	                             "event show visible 0 \"lamp1:x\";signs 1 endevent // sign\n",
	                             counts);
	CHECK(counts.at(tree) == 1);
	CHECK(counts.at(lamp) == 3);
	CHECK(counts.at(sign) == 1);
}

TEST_CASE("unreferred names: a Lua script names a node by a word, or by a literal it may be built of") {
	unreferred_names::ScriptNames names;
	names.Add("local s = \"sem_\" .. n\nevent(\"lamp1\")\nlocal t = '_r'\nlocal a = \"x\"\n");
	CHECK(names.Name("lamp1"));
	CHECK(names.Name("sem_12"));
	CHECK(names.Name("way_r"));
	CHECK(names.Name("event"));
	// a literal of one character builds nothing
	CHECK_FALSE(names.Name("xylophone"));
	CHECK_FALSE(names.Name("editor_1f0c-aa"));
	CHECK_FALSE(names.Name("lamp2"));
}

TEST_CASE("unreferred names: the models Lua gives a skin to are known by a literal, and a name built is told of") {
	unreferred_names::ScriptNames named;
	named.Add("model_settexture_n(\"lampa1\", 1, 'on')\nsim.model_settexture_n ( 'lampa2' , 2, tex)\nprint(\"lampa3\")\n");
	CHECK(named.SkinnedModels() == std::set<std::string, std::less<>>{"lampa1", "lampa2"});
	CHECK_FALSE(named.SkinsBuiltNames());
	unreferred_names::ScriptNames built;
	built.Add("model_settexture_n(\"lampa\" .. n, 1, 'on')");
	CHECK(built.SkinnedModels().empty());
	CHECK(built.SkinsBuiltNames());
	built = {};
	built.Add("local set = model_settexture_n");
	CHECK(built.SkinsBuiltNames());
}

TEST_CASE("unreferred names: only the names of the models of a text are given to the test, in lower case") {
	auto const lamp{[](std::string_view const name) { return name == "lampa1"; }};
	CHECK(unreferred_names::AnyModel("node 1 0 Lampa1 model 0 0 0 0 a.t3d none endmodel", lamp));
	CHECK(unreferred_names::AnyModel("node;1;0;// model\n\"lampa1\" /* its\nname */ model 0 0 0 0 a.t3d none endmodel", lamp));
	CHECK_FALSE(unreferred_names::AnyModel("node 1 0 lampa12 model 0 0 0 0 a.t3d none endmodel", lamp));
	CHECK_FALSE(unreferred_names::AnyModel("node 1 0 none model 0 0 0 0 lampa1 lampa1 endmodel // node 1 0 lampa1 model", lamp));
	CHECK_FALSE(unreferred_names::AnyModel("", lamp));

	// a script which builds a name, with literals and words any statement has
	unreferred_names::ScriptNames lua;
	lua.Add("model_settexture_n(\"lampa\" .. n, 1, 'none')\nx = 0 - 1\nlocal node, model = nil");
	REQUIRE(lua.SkinsBuiltNames());
	auto const built{[&lua](std::string_view const name) { return lua.Name(name); }};
	CHECK_FALSE(unreferred_names::AnyModel("node -1 0 tree_7 model 1 0 0 0 tree.t3d none endmodel\ninclude tree.inc none 1 0 end\n", built));
	CHECK(unreferred_names::AnyModel("node -1 0 tree_7 model 1 0 0 0 tree.t3d none endmodel\nnode -1 0 lampa7 model 1 0 0 0 a.t3d none endmodel\n", built));
	// a model with no name has none to be built
	CHECK_FALSE(unreferred_names::AnyModel("node -1 0 none model 1 0 0 0 tree.t3d none endmodel", built));
}

TEST_CASE("unreferred names: a quote in a Lua comment opens no literal, and one left open ends with its line") {
	unreferred_names::ScriptNames names;
	// the apostrophe of the comment would pair with the quote of "sem_" and take the rest of the script for literals
	names.Add("-- don't touch\nlocal s = \"sem_\" .. n\n--[[ it's\nlong ]]\nlocal t = 'lamp_'\nlocal u = \"open\nlocal v = \"_r\"\n");
	CHECK(names.Name("sem_12"));
	CHECK(names.Name("lamp_3"));
	CHECK(names.Name("way_r"));
	// the literal left open isn't one
	CHECK_FALSE(names.Name("open_x"));
}

TEST_CASE("unreferred names: no script names nothing") {
	unreferred_names::ScriptNames const names;
	CHECK_FALSE(names.Name("editor_1f0c-aa"));
}
