// characterisation of what the editor may do with the layers of a scenery (scene::node_layers): which of them can be edited, receive
// new items, be hidden or removed and why not, which include stands under which, and the comment lines of the editor found in their
// files. the save of the layers has tests of its own (test_scenelayers_save_characterisation.cpp)

#include "stdafx.h"
#include "doctest.h"

#include "scratch.h"

#include "model/AnimModel.h"
#include "scene/layerstore.h"
#include "scene/scenelayers.h"
#include "utilities/Globals.h"

#include <memory>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace {

using scene::layer_handle;
using Lines = std::vector<std::string>;
using Handles = std::vector<layer_handle>;

// a scenery of a few files in a folder of its own, the files themselves missing unless a test writes them
class LayersOfTest {
  public:
	LayersOfTest() { Global.asCurrentSceneryPath = m_folder.path(); }
	~LayersOfTest() { Global.asCurrentSceneryPath = m_path; }
	LayersOfTest(LayersOfTest const &) = delete;
	LayersOfTest &operator=(LayersOfTest const &) = delete;

	// a file included by the one open now, left open
	layer_handle include(std::string const &Name, bool const Parameters = false, bool const Fixed = false) {
		m_offset += 20;
		return m_layers.open(Name, scene::include_site{null_handle, {m_offset, m_offset + 10}, Parameters, Fixed});
	}
	// the same, closed again
	layer_handle file(std::string const &Name, bool const Parameters = false, bool const Fixed = false) {
		auto const handle{include(Name, Parameters, Fixed)};
		m_layers.close();
		return handle;
	}

	test::scratch_folder const &folder() const { return m_folder; }
	scene::node_layers &layers() { return m_layers; }

  private:
	std::string m_path{Global.asCurrentSceneryPath};
	std::streamoff m_offset{0};
	test::scratch_folder m_folder{"layer_rules"};
	scene::node_layers m_layers;
};

std::string whyNotWritable(scene::node_layers const &Layers, layer_handle const Layer) {
	std::string reason;
	return Layers.writable(Layer, &reason) ? "" : reason;
}
std::string whyNotAccepting(scene::node_layers const &Layers, layer_handle const Layer) {
	std::string reason;
	return Layers.accepts(Layer, &reason) ? "" : reason;
}
std::string whyNotRemoved(scene::node_layers const &Layers, layer_handle const Layer) {
	std::string reason;
	return Layers.can_remove(Layer, reason) ? "" : reason;
}
std::string whyNotEdited(scene::node_layers const &Layers, scene::basic_node const &Node) {
	std::string reason;
	return Layers.editable(&Node, &reason) ? "" : reason;
}
std::string whyIncludeStays(scene::node_layers const &Layers, scene::instance_handle const Instance) {
	std::string reason;
	return Layers.removable(Instance, &reason) ? "" : reason;
}

// a package which holds a single file
class OneFileStore : public scene::LayerStore {
  public:
	explicit OneFileStore(std::string Name) : m_name{std::move(Name)} {}
	bool Holds(std::string const &name) const override { return name == m_name; }
	std::shared_ptr<std::string const> Text(std::string const &) const override { return std::make_shared<std::string const>("//$p 7\n"); }
	std::string Write(std::vector<std::pair<std::string, std::string>> const &, std::vector<std::string> &) override { return "not here"; }
	std::string TakeBack() override { return {}; }
	std::string CheckScenario(std::string_view) const override { return {}; }

  private:
	std::string m_name;
};

std::string const binaryFile{"the file is loaded from binary terrain cache"};
std::string const includedTwice{"the file is included more than once"};
std::string const withParameters{"the file is included with parameters"};
std::string const afterInit{"the file is loaded after the scenario initialization (FirstInit), which only vehicles should follow"};
std::string const ofTemplate{"it's a part of an include template (.inc)"};

} // namespace

TEST_CASE("scenery layers: the file includes stand under one another, also once merged") {
	LayersOfTest scenery;
	auto &layers{scenery.layers()};
	auto const root{layers.open("root.scn")};
	auto const outer{scenery.include("outer.scm")};
	auto const inner{scenery.include("inner.scm")};
	auto const deepest{scenery.file("deepest.scm")};
	layers.close();
	layers.close();
	auto const other{scenery.file("other.scm")};
	layers.close();
	CHECK(layers.handle() == null_handle);
	CHECK(Handles{root, outer, inner, deepest, other} == Handles{1, 2, 3, 4, 5});

	CHECK(layers.tree() == Handles{root, outer, inner, deepest, other});
	CHECK(layers.depth(root) == 0);
	CHECK(layers.depth(deepest) == 3);
	CHECK(layers.is_descendant(deepest, root));
	CHECK(layers.is_descendant(deepest, outer));
	CHECK(layers.is_descendant(inner, outer));
	CHECK_FALSE(layers.is_descendant(outer, inner));
	CHECK_FALSE(layers.is_descendant(outer, outer));
	CHECK_FALSE(layers.is_descendant(other, outer));
	CHECK_FALSE(layers.is_descendant(null_handle, root));

	REQUIRE(layers.merge(inner, outer));
	CHECK(layers.resolve(inner) == outer);
	CHECK(layers.tree() == Handles{root, outer, deepest, other});
	CHECK(layers.depth(deepest) == 2);
	CHECK(layers.is_descendant(deepest, outer));
	CHECK_FALSE(layers.is_descendant(deepest, inner));
	CHECK(layers.pending());
}

TEST_CASE("scenery layers: a file which can't be written back isn't edited nor given anything") {
	LayersOfTest scenery;
	auto &layers{scenery.layers()};
	auto const root{layers.open("root.scn")};
	auto const plain{scenery.file("plain.scm")};
	auto const twice{scenery.file("twice.scm")};
	CHECK(scenery.file("twice.scm") == twice);
	auto const parameters{scenery.file("parameters.scm", true)};
	auto const binary{scenery.file("binary.scm")};
	layers.layer(binary).binary = true;
	auto const late{scenery.file("late.scm")};
	layers.layer(late).late = true;
	layers.close();

	for (auto const editable : {root, plain, late})
	{
		CHECK(whyNotWritable(layers, editable) == "");
		CHECK(layers.editable(editable));
	}
	CHECK(whyNotAccepting(layers, root) == "");
	CHECK(whyNotAccepting(layers, plain) == "");
	CHECK(whyNotAccepting(layers, late) == afterInit);
	for (auto const &[layer, reason] : std::vector<std::pair<layer_handle, std::string>>{{twice, includedTwice}, {parameters, withParameters}, {binary, binaryFile}})
	{
		CHECK(whyNotWritable(layers, layer) == reason);
		CHECK(whyNotAccepting(layers, layer) == reason);
		CHECK_FALSE(layers.editable(layer));
	}
	// no layer: a node of the simulation itself, which isn't restricted, but there is no file to write
	CHECK(layers.editable(layer_handle{null_handle}));
	CHECK_FALSE(layers.writable(null_handle));
	CHECK_FALSE(layers.accepts(null_handle));

	layers.locked(plain, true);
	CHECK_FALSE(layers.editable(plain));
	CHECK(layers.accepts(plain));
	layers.visible(root, false);
	CHECK_FALSE(layers.editable(root));
	CHECK(layers.accepts(root));

	// made active a layer is shown and unlocked; one which takes nothing doesn't become active
	layers.active(plain);
	CHECK(layers.active() == plain);
	CHECK_FALSE(layers.layer(plain).locked);
	layers.active(root);
	CHECK(layers.layer(root).visible);
	layers.active(late);
	CHECK(layers.active() == root);
}

TEST_CASE("scenery layers: why a node can't be edited") {
	LayersOfTest scenery;
	auto &layers{scenery.layers()};
	auto const root{layers.open("root.scn")};
	auto const parameters{scenery.file("parameters.scm", true)};
	layers.close();
	TAnimModel node{scene::node_data{}};
	CHECK(whyNotEdited(layers, node) == "");
	node.m_instance = 3; // of a template, but of no layer: a regular load
	CHECK(whyNotEdited(layers, node) == "");
	node.layer(root);
	CHECK(whyNotEdited(layers, node) == ofTemplate);
	node.m_instance = 0;
	CHECK(whyNotEdited(layers, node) == "");
	node.layer(parameters);
	CHECK(whyNotEdited(layers, node) == withParameters);
	node.layer(root);
	layers.visible(root, false);
	CHECK(whyNotEdited(layers, node) == "its layer is hidden");
	layers.locked(root, true);
	CHECK(whyNotEdited(layers, node) == "its layer is locked");
	node.m_catenary = true;
	CHECK(whyNotEdited(layers, node) == "it's a part of the catenary, which is changed with the Catenary tool (F6)");
	node.m_generated = true;
	CHECK(whyNotEdited(layers, node) == "it's made by the game while it runs (the moths at a lamp), not a part of the scenery");
	CHECK_FALSE(layers.editable(&node)); // no reason asked for
	CHECK_FALSE(layers.editable(static_cast<scene::basic_node const *>(nullptr)));
}

TEST_CASE("scenery layers: which of them can be removed") {
	LayersOfTest scenery;
	auto &layers{scenery.layers()};
	layers.UseStore(std::make_shared<OneFileStore>("stored.scm"));
	auto const root{layers.open("root.scn")};
	auto const plain{scenery.file("plain.scm")};
	auto const twice{scenery.file("twice.scm")};
	scenery.file("twice.scm");
	auto const parameters{scenery.file("parameters.scm", true)};
	auto const fixed{scenery.file("fixed.scm", false, true)};
	auto const binary{scenery.file("binary.scm")};
	layers.layer(binary).binary = true;
	auto const stored{scenery.file("stored.scm")};
	layers.close();
	CHECK(whyNotRemoved(layers, null_handle) == "no such layer");
	CHECK(whyNotRemoved(layers, 100) == "no such layer");
	CHECK(whyNotRemoved(layers, root) == "the scenario file can't be removed");
	CHECK(whyNotRemoved(layers, twice) == includedTwice);
	CHECK(whyNotRemoved(layers, fixed) == "the file is included by an include template (.inc)");
	CHECK(whyNotRemoved(layers, binary) == binaryFile);
	CHECK(layers.Stored(stored));
	CHECK(whyNotRemoved(layers, stored) == "the file is held by a package of the world source");
	CHECK(whyNotRemoved(layers, parameters) == ""); // it isn't written, only its include goes
	CHECK(whyNotRemoved(layers, plain) == "");

	std::string reason;
	auto const made{layers.create("Made", root, reason)};
	REQUIRE(layers.valid(made));
	CHECK(layers.layer(made).name == "made.scm");
	CHECK(whyNotRemoved(layers, made) == "");
	REQUIRE(layers.remove(plain));
	CHECK(whyNotRemoved(layers, plain) == "no such layer");
	CHECK_FALSE(layers.remove(plain));
}

TEST_CASE("scenery layers: all of them shown again but the removed ones, with what they include") {
	LayersOfTest scenery;
	auto &layers{scenery.layers()};
	auto const root{layers.open("root.scn")};
	auto const outer{scenery.include("outer.scm")};
	auto const inner{scenery.file("inner.scm")};
	layers.close();
	auto const other{scenery.file("other.scm")};
	layers.close();
	layers.active(inner);
	layers.visible(other, false);
	CHECK(layers.hidden() == Handles{other});
	REQUIRE(layers.remove(outer));
	CHECK(layers.active() == root); // the layer active went with the one including it
	CHECK(layers.layer(inner).removed);
	CHECK(layers.hidden() == Handles{outer, inner, other});
	layers.show_all();
	CHECK(layers.hidden() == Handles{outer, inner});
	// an included one brings back the one which includes it
	layers.restore(inner);
	CHECK(layers.hidden().empty());
	CHECK_FALSE(layers.layer(outer).removed);
	CHECK_FALSE(layers.pending());
}

TEST_CASE("scenery layers: which includes of templates can be removed") {
	LayersOfTest scenery;
	auto &layers{scenery.layers()};
	layers.open("root.scn");
	auto const plain{scenery.include("plain.scm")};
	layers.instance_begin("tree.inc", {100, 120});
	auto const tree{layers.instance()};
	layers.instance_end();
	layers.close();
	scenery.include("parameters.scm", true);
	layers.instance_begin("tree.inc", {100, 120});
	auto const inParameters{layers.instance()};
	layers.instance_end();
	layers.close();
	layers.close();
	CHECK(layers.instance_count() == 2);
	CHECK(layers.instance() == 0);
	CHECK(layers.templates().size() == 1);

	CHECK(whyIncludeStays(layers, 0) == ofTemplate);
	CHECK(whyIncludeStays(layers, 3) == ofTemplate);
	CHECK(whyIncludeStays(layers, inParameters) == withParameters);
	CHECK(whyIncludeStays(layers, tree) == "");
	layers.visible(plain, false);
	CHECK(whyIncludeStays(layers, tree) == ""); // hidden or not
	layers.locked(plain, true);
	CHECK(whyIncludeStays(layers, tree) == "its layer is locked");
	layers.remove(plain);
	CHECK(whyIncludeStays(layers, tree) == "its layer is no longer a part of the scenery");
	CHECK_FALSE(layers.removable(tree)); // no reason asked for
}

TEST_CASE("scenery layers: the comment lines of the editor in their files, not those of other tools") {
	LayersOfTest scenery;
	auto &layers{scenery.layers()};
	std::string const text{"//$n A title\r\n"
	                       "//$p 1 2\r\n"
	                       "  //$p\t3 4 \r\n"
	                       "//$p\r\n"
	                       "//$parade\r\n"
	                       "node //$p 5\r\n"
	                       "//$h alignment 1\r\n"
	                       "//$h a line of another tool\r\n"
	                       "//$o on 1 origin 5\r\n"
	                       "//$o on 1 layer osm origin 5\r\n"
	                       "//$o on the way\r\n"
	                       "//$r switch 7\r\n"
	                       "//$r rainsted.inc\r\n"
	                       "//$a point 8\r\n"
	                       "//$a old.scn\r\n"
	                       "//$f a.txt\r\n"
	                       "//$n gradeline 9"};
	scenery.folder().write("root.scn", text);
	scenery.folder().write("marked.scm", "//$p 6\n");
	auto const root{layers.open("root.scn")};
	auto const marked{scenery.file("marked.scm")};
	auto const missing{scenery.file("missing.scm")};
	layers.close();
	CHECK(layers.layer(root).filesize == text.size());
	CHECK(layers.layer(missing).filesize == 0);

	CHECK(layers.marked(root, "//$p") == Lines{"1 2", "3 4 ", ""});
	CHECK(layers.marked(root, "//$h") == Lines{"alignment 1"});
	CHECK(layers.marked(root, "//$o") == Lines{"on 1 origin 5", "on 1 layer osm origin 5"});
	CHECK(layers.marked(root, "//$r") == Lines{"switch 7"});
	// the letters some of them had before
	CHECK(layers.marked(root, "//$z") == Lines{"point 8"});
	CHECK(layers.marked(root, "//$w") == Lines{"gradeline 9"});
	CHECK(layers.marked(root, "//$a").empty());
	CHECK(layers.marked(root, "//$n").empty());
	CHECK(layers.marked(root, "//$t").empty());
	CHECK(layers.marked(missing, "//$p").empty());
	CHECK(layers.marked_layers("//$p") == Handles{root, marked});
	CHECK(layers.marked_layers("//$h") == Handles{root});
	CHECK(layers.marked_layers("//$k").empty());

	// lines given by the editor take the place of those of the file, and count before they're saved
	layers.mark(missing, "//$p", {"9"});
	layers.mark(root, "//$p", {});
	layers.mark(null_handle, "//$p", {"10"});
	CHECK(layers.marked(missing, "//$p") == Lines{"9"});
	CHECK(layers.marked(root, "//$p").empty());
	CHECK(layers.marked_layers("//$p") == Handles{root, marked, missing}); // also of one whose lines are to go
	CHECK(layers.pending());
	// a merged one is passed over
	REQUIRE(layers.merge(marked, root));
	CHECK(layers.marked_layers("//$p") == Handles{root, missing});
}

TEST_CASE("scenery layers: the comment lines of a file held by a package") {
	LayersOfTest scenery;
	auto &layers{scenery.layers()};
	layers.UseStore(std::make_shared<OneFileStore>("stored.scm"));
	layers.open("root.scn");
	auto const stored{scenery.file("stored.scm")};
	layers.close();
	CHECK(layers.marked(stored, "//$p") == Lines{"7"});
	CHECK(layers.layer(stored).filesize == 0);
	std::string text;
	CHECK(layers.Read(stored, text));
	CHECK(text == "//$p 7\n");
	CHECK_FALSE(layers.Read(1, text)); // there's no file of the scenario
	layers.clear();
	CHECK(layers.empty());
	CHECK(layers.Store() == nullptr);
}
