// characterisation of the scene of the catenary (world/catenary_scene.cpp): what it puts into the world for a few catenary files, as they
// are loaded and after the changes the scenery editor makes, compared with what it put there when the expected files were recorded.
// The files are in data/catenary_scene: scenes/ (made up at random, with entries of every kind), catalogue/ (the entries of the game's
// traction_*.txt they use), expected/ and recomputed/ (what the buttons of the editor which recompute it change). A missing expected file
// is recorded anew, which fails the test once
#include "stdafx.h"

#include "catenary_scene_world.h"
#include "doctest.h"
#include "logcapture.h"
#include "scratch.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/parser.h"
#include "world/catenary_network.h"
#include "world/catenary_scene.h"
#include "world/catenary_suspension.h"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <filesystem>
#include <format>
#include <fstream>
#include <functional>
#include <map>
#include <optional>
#include <sstream>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace {

constexpr std::string_view kFile{"net.txt"};
constexpr std::string_view kOther{"other.txt"};

std::string textOf(std::filesystem::path const &path) {
	std::ifstream const input{path, std::ios::binary};
	std::ostringstream text;
	text << input.rdbuf();
	auto result{text.str()};
	std::erase(result, '\r');
	return result;
}

// the figures of the world ------------------------------------------------------------------------------------------------------------

// how many times a line came, and the sums of its numbers
struct figure {
	std::size_t count{0};
	std::vector<double> sums;
};
using figures = std::map<std::string, figure, std::less<>>;

std::optional<double> numberOf(std::string_view const word) {
	double value{0.0};
	auto const [end, error]{std::from_chars(word.data(), word.data() + word.size(), value)};
	return error == std::errc{} && end == word.data() + word.size() ? std::optional{value} : std::nullopt;
}

void dropAll(std::string &text, std::string_view const what) {
	auto at{text.find(what)};
	while (at != std::string::npos) {
		text.erase(at, what.size());
		at = text.find(what, at);
	}
}

// adds the lines of the text: a line without its numbers tells what it is, its numbers are summed, each in its place
void addFigures(figures &result, std::string const &text) {
	std::istringstream lines{text};
	for (std::string line; std::getline(lines, line);) {
		std::ranges::replace_if(line, [](char const c) { return c == '[' || c == ']' || c == ','; }, ' ');
		dropAll(line, "siec_trakcyjna/");
		std::istringstream words{line};
		std::string kind;
		std::vector<double> numbers;
		for (std::string word; words >> word;) {
			auto const number{numberOf(word)};
			if (number.has_value()) {
				// the angles of a model turned by half a turn come out as 180 or as -180 degrees
				numbers.push_back(std::abs(*number + 180.0) < 0.01 ? 180.0 : *number);
			}
			kind += (kind.empty() ? "" : " ") + (number.has_value() ? "#" : word);
		}
		auto &[count, sums]{result[kind]};
		++count;
		sums.resize(std::max(sums.size(), numbers.size()), 0.0);
		std::ranges::transform(numbers, sums, sums.begin(), std::plus{});
	}
}

// the same but for the last bits, which come from the order the lines were summed in
bool unchanged(figure const &before, figure const &now) {
	return before.count == now.count && std::ranges::equal(before.sums, now.sums, [](double const a, double const b) { return std::abs(a - b) < 1e-5; });
}

std::string written(std::string const &kind, figure const &item) {
	auto line{std::format("{} :: {}", kind, item.count)};
	for (auto const sum : item.sums) {
		auto number{std::format("{:.3f}", sum)};
		number.erase(number.find_last_not_of('0') + 1);
		if (number.back() == '.') {
			number.pop_back();
		}
		line += " " + (number == "-0" ? "0" : number);
	}
	return line + "\n";
}

// the figures which aren't as they were before, and how many kinds of lines are gone
std::string changesOf(figures const &before, figures const &now) {
	std::string text;
	for (auto const &[kind, item] : now) {
		if (auto const found{before.find(kind)}; found == before.end() || false == unchanged(found->second, item)) {
			text += written(kind, item);
		}
	}
	return text + std::format("kinds of lines gone {}\n", std::ranges::count_if(before, [&now](auto const &item) { return now.find(item.first) == now.end(); }));
}

// a line of an expected file is the same as the one from now, but for the rounding of its numbers
bool sameLine(std::string const &expected, std::string const &now) {
	std::istringstream left{expected};
	std::istringstream right{now};
	std::string a;
	std::string b;
	double tolerance{0.0015};
	bool counted{false}; // the next number is how many lines were summed: every one of them may be rounded the other way
	while (left >> a) {
		if (false == static_cast<bool>(right >> b)) {
			return false;
		}
		auto const x{numberOf(a)};
		auto const y{numberOf(b)};
		if (x.has_value() != y.has_value() || (false == x.has_value() && a != b)) {
			return false;
		}
		if (false == x.has_value()) {
			counted = a == "::";
			continue;
		}
		if (std::abs(*x - *y) > (counted ? 0.0 : tolerance)) {
			return false;
		}
		if (counted) {
			tolerance = 0.002 * *x + 0.001;
			counted = false;
		}
	}
	return false == static_cast<bool>(right >> b);
}

std::vector<std::string> linesOf(std::string const &text) {
	std::vector<std::string> result;
	std::istringstream input{text};
	for (std::string line; std::getline(input, line);) {
		result.push_back(line);
	}
	return result;
}

// the lines of both texts which aren't in the other one, some of them
std::string differenceOf(std::string const &expected, std::string const &now) {
	auto const before{linesOf(expected)};
	auto const after{linesOf(now)};
	std::string result;
	std::size_t different{0};
	std::string stage;
	std::size_t index{0};
	while (index < std::max(before.size(), after.size()) && different < 10) {
		auto const &left{index < before.size() ? before[index] : std::string{}};
		auto const &right{index < after.size() ? after[index] : std::string{}};
		if (left.starts_with("====")) {
			stage = left;
		}
		if (left != right && false == sameLine(left, right)) {
			result += std::format("{}\n  expected {}\n  now      {}\n", stage, left, right);
			++different;
		}
		++index;
	}
	return result;
}

// the changes -------------------------------------------------------------------------------------------------------------------------

std::string const &fileName() {
	static std::string const name{kFile};
	return name;
}

template <typename Get_> std::vector<std::size_t> kept(std::size_t const size, Get_ const &get) {
	std::vector<std::size_t> result;
	for (std::size_t index = 0; index < size; ++index) {
		if (get(index) != nullptr) {
			result.push_back(index);
		}
	}
	return result;
}

// changes the entry number Which of its kind, if there are that many
template <typename Get_, typename Update_, typename Change_> void change(std::size_t const size, Get_ const &get, Update_ const &update, std::size_t const which, Change_ const &how) {
	auto const all{kept(size, get)};
	if (which >= all.size()) {
		return;
	}
	auto data{*get(all[which])};
	how(data);
	update(all[which], data);
}

void changeSuspension(std::size_t const which, std::function<void(catenary::suspension &)> const &how) {
	change(catenary_scene_size(), catenary_scene_get, [](std::size_t const index, catenary::suspension const &data) { catenary_scene_update(index, data); }, which, how);
}

void changeChain(std::size_t const which, std::function<void(catenary::chain &)> const &how) {
	change(catenary_chain_size(), catenary_chain_get, catenary_chain_update, which, how);
}

void changeAnchor(std::size_t const which, std::function<void(catenary::anchor &)> const &how) {
	change(catenary_anchor_size(), catenary_anchor_get, [](std::size_t const index, catenary::anchor const &data) { catenary_anchor_update(index, data); }, which, how);
}

void changeEarthing(std::size_t const which, std::function<void(catenary::earthing &)> const &how) {
	change(catenary_earthing_size(), catenary_earthing_get, [](std::size_t const index, catenary::earthing const &data) { catenary_earthing_update(index, data); }, which, how);
}

void moveSuspensions() {
	changeSuspension(1, [](catenary::suspension &data) {
		data.at[0] += 0.2;
		data.rope[0] += 0.2;
		data.pole[2] -= 0.3;
	});
	changeSuspension(3, [](catenary::suspension &data) {
		data.at[1] += 0.1;
		data.has_spread = false == data.has_spread;
	});
	changeSuspension(0, [](catenary::suspension &data) { data.dismantled = 2; });
}

void changeChains() {
	changeChain(0, [](catenary::chain &data) {
		data.middle_device = data.middle_device == "0408" ? "0418" : "0408";
	});
	changeChain(0, [](catenary::chain &data) {
		for (auto &connection : data.connections) {
			connection.at += 1.5;
		}
	});
	changeChain(0, [](catenary::chain &data) {
		data.middle = data.middle.empty() ? data.suspensions[1] : "";
		data.isolated[0] = false == data.isolated[0];
		data.isolated[1] = false;
		catenary::chain::section_insulator insulator;
		insulator.after = data.suspensions[0];
		insulator.kind = "resin";
		insulator.power = "zz";
		data.insulators = {insulator};
	});
	changeChain(1, [](catenary::chain &data) {
		data.isolated[0] = false;
		data.isolated[1] = false;
	});
}

void dismantleChains() {
	changeChain(0, [](catenary::chain &data) { data.dismantled = 1; });
	changeChain(1, [](catenary::chain &data) { data.dismantled = 2; });
}

void changeAnchors() {
	changeAnchor(0, [](catenary::anchor &data) {
		data.missing = 4;
		data.dismantled = 0;
	});
	changeAnchor(1, [](catenary::anchor &data) {
		data.dismantled = 2;
		data.dismantled_weights = 1;
	});
}

void changeEarthings() {
	for (std::size_t which = 0; which < 4; ++which) {
		changeEarthing(which, [which](catenary::earthing &data) {
			for (auto &holder : data.holders) {
				holder.arm = false == holder.arm;
				holder.away = false == holder.away;
				holder.shift += 0.4;
				holder.jumper_shift = 0.2 * static_cast<double>(which) - 0.7;
			}
			data.start = data.start == "split" ? "anchor" : "split";
		});
	}
}

void changeDevices() {
	for (auto const index : kept(catenary_disconnector_size(), catenary_disconnector_get)) {
		auto data{*catenary_disconnector_get(index)};
		data.card = index % 2 == 0 ? "0661" : "0672";
		data.other_side = false == data.other_side;
		catenary_disconnector_update(index, data);
		catenary_disconnector_switch(data.name, 1);
		catenary_disconnector_animate(0.3);
	}
	for (auto const index : kept(catenary_gantry_size(), catenary_gantry_get)) {
		auto data{*catenary_gantry_get(index)};
		data.high = false == data.high;
		catenary_gantry_update(index, data);
	}
}

void warmUp() {
	Global.AirTemperature = 35.0;
	catenary_scene_temperature();
}

void removeSome() {
	if (auto const all{kept(catenary_scene_size(), catenary_scene_get)}; all.size() > 2) {
		catenary_scene_remove(all[2]);
	}
	if (auto const all{kept(catenary_anchor_size(), catenary_anchor_get)}; false == all.empty()) {
		catenary_anchor_remove(all.back());
	}
	if (auto const all{kept(catenary_gantry_size(), catenary_gantry_get)}; false == all.empty()) {
		catenary_gantry_remove(all.front());
	}
}

// what the queries which don't change anything say
std::string queries() {
	std::string out;
	for (auto const index : kept(catenary_scene_size(), catenary_scene_get)) {
		catenary::cantilever_result result;
		auto const good{catenary_scene_probe(*catenary_scene_get(index), result)};
		out += std::format("probe {} {} {}\n", good, result.parts.size(), result.warnings.size());
	}
	return out;
}

std::string moveToOther() {
	auto const all{kept(catenary_scene_size(), catenary_scene_get)};
	if (all.empty()) {
		return {};
	}
	std::string const other{kOther};
	// one with the names of the first is in the other file already, so what is moved gets new names
	auto copy{*catenary_scene_get(all.front())};
	copy.pole[0] += 60.0;
	copy.at[0] += 60.0;
	copy.rope[0] += 60.0;
	catenary_scene_add(other, copy);
	auto const result{catenary_scene_move(all.front(), other, true)};
	return std::format("moved {} {} {} {} {} renamed {}\n", result.suspensions, result.chains, result.anchors, result.gantries, result.earthings, result.renamed);
}

// a scene from its file to its save ---------------------------------------------------------------------------------------------------

class recorder {
  public:
	// catalogue: its folder isn't the same everywhere, so it's left out of the lines of the log
	explicit recorder(std::string const &catalogue) : m_catalogue{catalogue} {}
	// Text: what the stage says of itself. The lines written to the log since the stage before are its first ones
	void stage(std::string_view const name, std::string const &text = {}) {
		figures now;
		addFigures(now, text + test::catenary_world::dump(false) + test::catenary_world::describe());
		m_text += std::format("==== {}\n", name);
		auto const lines{m_capture.lines()};
		for (; m_logged < lines.size(); ++m_logged) {
			auto line{lines[m_logged]};
			dropAll(line, m_catalogue);
			m_text += std::format("log {}\n", line);
		}
		m_text += changesOf(m_before, now);
		m_before = std::move(now);
	}
	void add(std::string_view const text) { m_text += text; }
	std::string const &text() const { return m_text; }

  private:
	std::string m_catalogue;
	[[no_unique_address]] test::log_capture m_capture;
	std::size_t m_logged{0};
	figures m_before;
	std::string m_text;
};

// the state of the game the scene uses, as it was before the test
class global_state {
  public:
	global_state() = default;
	~global_state() {
		Global.asCurrentSceneryPath = m_path;
		Global.AirTemperature = m_temperature;
		Global.bLoadTraction = m_traction;
	}
	global_state(global_state const &) = delete;
	global_state &operator=(global_state const &) = delete;

  private:
	std::string m_path{Global.asCurrentSceneryPath};
	decltype(Global.AirTemperature) m_temperature{Global.AirTemperature};
	bool m_traction{Global.bLoadTraction};
};

// the entries as nodes of a scenery file
void loadNodes(std::string const &text) {
	cParser parser{text, cParser::buffer_TEXT, "", true};
	auto token{parser.getToken<std::string>()};
	while (false == token.empty()) {
		if (token == "skin") {
			catenary_scene_skin(parser, fileName());
		}
		else if (token == "node") {
			auto const rangeMax{parser.getToken<double>()};
			auto const rangeMin{parser.getToken<double>()};
			auto const name{parser.getToken<std::string>(false)};
			auto const type{parser.getToken<std::string>()};
			catenary_scene_node(parser, type, rangeMax, rangeMin, name, fileName(), nullptr);
		}
		token = parser.getToken<std::string>();
	}
}

// asNodes: read as the entries of a scenery file rather than by the "catenary" directive
void loadScene(std::string const &scene, bool const asNodes) {
	if (asNodes) {
		loadNodes(scene);
	}
	else {
		cParser parser{fileName() + " endcatenary", cParser::buffer_TEXT};
		catenary_scene_load(parser, nullptr);
	}
	catenary_scene_resolve();
}

std::string record(std::string const &scene, std::string const &catalogue, bool const asNodes, test::catenary_world::fittings const fittings) {
	global_state const state;
	test::scratch_folder const scratch{"catenary_scene_characterisation"};
	Global.asCurrentSceneryPath = scratch.path();
	Global.bLoadTraction = true;
	Global.AirTemperature = 10.0;
	scratch.write(fileName(), scene);
	recorder result{catalogue};
	test::catenary_world::session const session{fittings};
	loadScene(scene, asNodes);
	result.stage("loaded", queries());
	moveSuspensions();
	result.stage("suspensions moved");
	changeChains();
	result.stage("chains changed");
	changeAnchors();
	result.stage("anchors changed");
	warmUp();
	result.stage("warmer");
	changeEarthings();
	result.stage("earthings changed");
	changeDevices();
	result.stage("devices changed");
	auto const moved{moveToOther()};
	result.stage("moved to the other file", moved);
	dismantleChains();
	result.stage("chains dismantled");
	removeSome();
	result.stage("some removed");
	std::string message;
	auto const saved{catenary_scene_save(message)};
	result.add(std::format("==== saved {} {}\n{}{}", saved, message, textOf(scratch.path(std::string{kFile})), textOf(scratch.path(std::string{kOther}))));
	return result.text();
}

figures standing() {
	figures now;
	addFigures(now, test::catenary_world::dump(false) + test::catenary_world::describe());
	return now;
}

// what the buttons of the editor which recompute a chain and the whole catenary change in the scene as it was loaded. Without the log: a
// part of its lines comes once in the process, so they'd depend on the tests before
std::string recompute(std::string const &scene, std::string const &, bool const asNodes, test::catenary_world::fittings const fittings) {
	global_state const state;
	test::scratch_folder const scratch{"catenary_scene_recompute"};
	Global.asCurrentSceneryPath = scratch.path();
	Global.bLoadTraction = true;
	Global.AirTemperature = 10.0;
	scratch.write(fileName(), scene);
	[[maybe_unused]] test::log_capture const capture;
	test::catenary_world::session const session{fittings};
	loadScene(scene, asNodes);
	auto before{standing()};
	std::string text;
	for (auto const index : kept(catenary_chain_size(), catenary_chain_get)) {
		catenary_chain_refresh(index);
		auto now{standing()};
		text += std::format("==== chain {} recomputed\n{}", catenary_chain_get(index)->name, changesOf(before, now));
		before = std::move(now);
	}
	catenary_scene_refresh();
	return text + std::format("==== all recomputed\n{}", changesOf(before, standing()));
}

// every scene of data/catenary_scene/scenes put down by How and compared with its file in the folder Expected
void checkScenes(std::string_view const expected, std::string (*how)(std::string const &, std::string const &, bool, test::catenary_world::fittings)) {
	std::filesystem::path const data{std::filesystem::path{EU07_UNIT_TESTS_DATA} / "catenary_scene"};
	auto const catalogue{(data / "catalogue").generic_string() + "/"};
	catenary_scene_data(catalogue);
	catenary::types().directory(catalogue);
	catenary::types().on_error = [](std::string const &message) { ErrorLog(message); };

	std::vector<std::filesystem::path> scenes;
	for (auto const &entry : std::filesystem::directory_iterator{data / "scenes"}) {
		scenes.push_back(entry.path());
	}
	std::ranges::sort(scenes);
	REQUIRE(false == scenes.empty());

	for (auto const &scene : scenes) {
		auto const name{scene.filename().string()};
		CAPTURE(name);
		using enum test::catenary_world::fittings;
		auto const now{how(textOf(scene), catalogue, name.find("nodes") != std::string::npos, name.find("bare") != std::string::npos ? none : made)};
		auto const path{data / expected / scene.filename()};
		if (false == std::filesystem::exists(path)) {
			std::filesystem::create_directories(path.parent_path());
			std::ofstream{path, std::ios::binary} << now;
			FAIL_CHECK("no expected file: recorded ", path.generic_string());
			continue;
		}
		auto const difference{differenceOf(textOf(path), now)};
		CHECK_MESSAGE(difference.empty(), difference);
	}
}

} // namespace

TEST_CASE("catenary scene characterisation: files loaded, changed and saved") {
	checkScenes("expected", record);
}

TEST_CASE("catenary scene characterisation: chains and the whole catenary recomputed") {
	checkScenes("recomputed", recompute);
}
