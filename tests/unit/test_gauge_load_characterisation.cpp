#include "stdafx.h"
#include "doctest.h"
#include "gauge_stubs.h"
#include "golden_text.h"
#include "logcapture.h"
#include "scenery_stubs.h"

#include "model/Model3d.h"
#include "utilities/parser.h"
#include "vehicle/DynObj.h"
#include "vehicle/Gauge.h"

#include <bit>
#include <cstddef>
#include <format>
#include <initializer_list>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

// the controls of the cabs as their definitions in the .mmd make them (vehicle/Gauge.cpp): the submodels found, the way they move
// with the value, the sounds with their places, owners and soundproofing, and the copies of a control. what a control is can't be
// seen from the outside, so it's moved about and everything it does to its submodels and sounds goes into the texts in data/gauge

namespace {

// a cab with an inside of low detail, both of named submodels, and the vehicle they belong to
class cab {
  public:
	cab() {
		dynamic().mdKabina = &m_cab;
		dynamic().mdLowPolyInt = &m_lowpoly;
		m_cab.Root = &row({"lever", "lever_on", "lamp_off", "both", "digits", "digits_on", "wiper", "origin"}, {1.f, 2.f, 3.f});
		m_lowpoly.Root = &row({"low", "low_on", "both", "wheel_on", "wheel"}, {-4.f, 5.f, -6.f});
		for (auto const *name : {"digits", "digits_on"}) {
			find(name).Child = &row({"0", "1x", "", "comma", "9"}, {});
		}
		find("wiper").Child = &row({"arm"}, {});
		find("arm").Child = &row({"blade"}, {});
		m_matrices.back()->Identity();
		find("origin").fMatrix = nullptr;
	}

	TDynamicObject &dynamic() { return *std::bit_cast<TDynamicObject *>(m_vehicle.data()); }
	TSubModel &find(std::string const &Name) {
		for (auto const &submodel : m_submodels) {
			if (submodel->pName == Name) {
				return *submodel;
			}
		}
		FAIL("no submodel of the name ", Name);
		return *m_submodels.front();
	}
	// the submodels whose transformation the game is told to keep, and those shown
	std::string submodels() const {
		std::string animated{"animated:"};
		std::string hidden{"hidden:"};
		for (auto const &submodel : m_submodels) {
			if ((submodel->iFlags & 0x4000) != 0) {
				animated += " [" + submodel->pName + "]";
			}
			if (submodel->iVisible == 0) {
				hidden += " [" + submodel->pName + "]";
			}
		}
		return animated + "\n" + hidden + "\n";
	}

  private:
	TSubModel &row(std::vector<std::string> const &Names, glm::vec3 const &At) {
		TSubModel *next{nullptr};
		for (auto name = Names.rbegin(); name != Names.rend(); ++name) {
			auto &made{*m_submodels.emplace_back(std::make_unique<TSubModel>())};
			auto &matrix{*m_matrices.emplace_back(std::make_unique<float4x4>())};
			matrix.Identity();
			matrix(3)[0] = At.x;
			matrix(3)[1] = At.y;
			matrix(3)[2] = At.z;
			made.pName = *name;
			made.iFlags = 0;
			made.iVisible = 1;
			made.fMatrix = &matrix;
			made.Next = next;
			next = &made;
		}
		return *m_submodels.back(); // the first of the names, made last
	}

	std::vector<std::byte> m_vehicle{std::vector<std::byte>(sizeof(TDynamicObject))}; // zeroed, only its models and its name are read
	std::vector<std::unique_ptr<TSubModel>> m_submodels;
	std::vector<std::unique_ptr<float4x4>> m_matrices;
	TModel3d m_cab;
	TModel3d m_lowpoly;
};

std::string name_of(TSubModel const *Submodel) { return Submodel != nullptr ? "[" + Submodel->pName + "]" : "none"; }

std::string taken_calls() {
	std::string text;
	for (auto const &call : test::gauge_calls()) {
		text += call + "\n";
	}
	test::gauge_calls().clear();
	return text;
}

// what the control says of itself, and everything it does as it's moved up and down and switched on and off
std::string moved(TGauge &Gauge, cab const &Cab) {
	std::ostringstream text;
	text << "submodels " << name_of(Gauge.SubModel) << " " << name_of(Gauge.SubModelOn) << " offset " << test::number(Gauge.offset()) << " scale " << test::number(Gauge.scale()) << " type "
	     << static_cast<int>(Gauge.type()) << " declared " << Gauge.type_declared() << " table " << Gauge.has_scaletable() << " drag " << static_cast<int>(Gauge.drag()) << " copies";
	for (auto const &copy : Gauge.mirrors()) {
		text << " " << name_of(copy.SubModel) << " " << name_of(copy.SubModelOn) << " " << test::number(copy.offset()) << " " << test::number(copy.scale());
	}
	text << "\n" << Cab.submodels() << taken_calls();
	auto on{true};
	Gauge.AssignState(&on);
	for (auto const value : {1.f, 2.f, 5.f, 3.f, 0.f, 0.25f, -1.f}) {
		test::delta_time() = 0.05;
		auto const sounded{Gauge.UpdateValue(value)};
		Gauge.Update();
		text << "to " << test::number(value) << " sounded " << sounded << " at " << test::number(Gauge.GetValue()) << "\n" << taken_calls();
		test::delta_time() = 100.0;
		Gauge.Update();
		text << "then\n" << taken_calls();
		on = !on;
	}
	text << Cab.submodels();
	Gauge.AssignState(nullptr);
	test::delta_time() = 0.0;
	return text.str();
}

void load(TGauge &Gauge, cab &Cab, std::string const &Definition, double const Multiplier = 1.0) {
	cParser parser{Definition};
	Gauge.Load(parser, &Cab.dynamic(), Multiplier);
	auto const rest{parser.getToken<std::string>()};
	test::gauge_calls().push_back("left in the file [" + rest + "]");
}

std::string logged(test::log_capture const &Log) {
	std::string text;
	for (auto const &line : Log.lines()) {
		text += "log " + line + "\n";
	}
	return text;
}

// the control the definitions make one after another, with what comes after the last one in the file
std::string made(std::initializer_list<std::string> const Definitions, double const Multiplier = 1.0) {
	cab cab;
	TGauge gauge{sound_source{sound_placement::internal}};
	test::log_capture const log;
	std::string text;
	for (auto const &definition : Definitions) {
		text += "==== " + definition + (Multiplier != 1.0 ? " times " + test::number(Multiplier) : std::string{}) + "\n";
		load(gauge, cab, definition + " next", Multiplier);
	}
	return text + moved(gauge, cab) + logged(log);
}

} // namespace

TEST_CASE("gauge: the definitions of one line") {
	std::string text;
	for (auto const *definition : {"lever rot 0.5 0.1 0", "Lever ROT 0.5 0.1 0", "lever mov 0.25 -0.1 2", "lever rotvar 0.5 0.1 0 4 0.75", "lever movvar 0.5 0.1 0.2 3 -0.75", "wiper wip 0.125 0 0", "arm wip 0.125 0 0",
	                              "blade wip 0.125 0 0", "digits dgt 1000 7 0", "lever odd 1 0 0", "lamp rot 1 0 0", "low rot 1 0 0", "wheel mov 1 0 0", "both rot 1 0 0", "missing rot 1 0 0", "origin rot 1 0 0"}) {
		text += made({definition});
	}
	text += made({"lever rot 0.5 0.1 0"}, 0.1);
	text += made({"lever rotvar 0.5 0.1 0 4 0.75"}, 0.1);
	text += made({"lever mov 2 0.1 0"}, -3.0);
	// one after another: the later one takes the place of the earlier, but for the sounds
	text += made({"lever { rot 0.5 0.1 0 scaletable: [ 0 0, 2 1 ] drag: up soundinc: up.ogg type: push }", "low mov 2 0 0"});
	test::check_golden_text("gauge/line", text);
}

TEST_CASE("gauge: the definitions in blocks") {
	std::string text;
	for (auto const *definition : {
	         "{ lever rot 0.5 0.1 0 }",
	         "{ lever rotvar 0.5 0.1 0 4 0.75 type: impulse }",
	         "{ lever movvar 0.5 0.1 0 4 0.75, type: push; }",
	         "{ lever rot 0.5 0.1 0 type: return }",
	         "{ lever rot 0.5 0.1 0 type: delayed drag: up }",
	         "{ lever rot 0.5 0.1 0 type: pushtoggle }",
	         "{ lever rot 0.5 0.1 0 type: toggle drag: left }",
	         "{ lever rot 0.5 0.1 0 type: whatever drag: sideways }",
	         "{ lever rot 0.5 0.1 0 drag: yes drag: no }",
	         "{ lever rot 0.5 0.1 0 soundinc: up.ogg sounddec: down.ogg soundon: on.ogg soundoff: off.ogg }",
	         "{ lever rot 0.5 0.1 0 soundinc: placed.ogg sounddec: down.ogg soundon: placed_on.ogg soundoff: off.ogg sound2: placed2.ogg sound-1: under.ogg }",
	         "{ origin rot 0.5 0.1 0 soundinc: placed.ogg sounddec: down.ogg }",
	         "{ lever rot 0.5 0.1 0 soundinc: up.ogg sounddec: down.ogg soundon: on.ogg soundoff: off.ogg sound1: one.ogg sound3: three.ogg soundproofing: [ 0.1, 0.2, 0.3, 0.4, 0.5, 0.6 ] }",
	         "{ lever rot 0.5 0.1 0 soundproofing: [0.1 0.2 0.3 0.4 0.5 0.6] soundinc: proofed_up.ogg sounddec: proofed_down.ogg soundon: proofed_on.ogg soundoff: proofed_off.ogg sound1: proofed_one.ogg sound3: three.ogg }",
	         "{ lever rot 0.5 0.1 0 sound1: first.ogg sound1: second.ogg sound05x: five.ogg }",
	         "{ lever rot 0.5 0.1 0 soundless: 3 other: value }",
	         "{ lever rot 0.5 0.1 0 scaletable: [ 0 0, 1 0.1, 2 0.5, 5 1 ] soundinc: up.ogg }",
	         "{ lever mov 0.5 0.1 0 scaletable: [ 5 1, 0 0, 2 0.5 ] scaletable: [ 1 1 ] }",
	         "{ lever mov 0.5 0.1 0 scaletable: [ 5 1, x 0 ] type: push }",
	         "{ lever mov 0.5 0.1 0 scaletable: [ 5 1, 0 0 }",
	         "{ lever mov 0.5 0.1 0 scaletable: [ 5 1, 0 0",
	         "{ lever rot 0.5 0.1 0 duplicate: yes }",
	         "{ digits dgt 1000 7 0.4 }",
	         "{ missing rot 0.5 0.1 0 soundinc: up.ogg }",
	         "{ lever rot 0.5 0.1 0",
	     }) {
		text += made({definition});
	}
	text += made({"{ lever rot 0.5 0.1 0 scaletable: [ 0 0, 1 0.1, 2 0.5, 5 1 ] }"}, 10.0);
	text += made({"{ lever rotvar 0.5 0.1 0 4 0.75 scaletable: [ 0 0, 1 0.1, 2 0.5, 5 1 ] }"}, -0.5);
	test::check_golden_text("gauge/block", text);
}

TEST_CASE("gauge: the copies of a control and the definitions given again") {
	std::string text;
	std::string const first{"{ lever rot 0.5 0.1 0.2 type: push soundinc: up.ogg sound3: three.ogg }"};
	text += made({first, "{ low mov 2 0 0 duplicate: yes type: toggle soundinc: other.ogg sound2: two.ogg }"});
	text += made({first, "{ low mov 2 0 0 duplicate: true }", "{ wiper rotvar 2 0 0 3 4 duplicate: 1 scaletable: [ 0 1, 1 0 ] }"});
	text += made({first, "{ low mov 2 0 0 duplicate: no soundinc: other.ogg }"});
	text += made({first, "{ low mov 2 0 0 drag: down }", "{ lever rot 1 0 0 }"});
	text += made({first, "{ missing mov 2 0 0 duplicate: yes }"});
	text += made({"{ missing mov 2 0 0 }", "{ lever rot 1 0 0 duplicate: yes }"});
	text += made({"low rot 1 0 0", "{ lever rot 1 0 0 duplicate: yes }"});
	{
		// a copy of a control left from another cab isn't one
		cab before;
		cab now;
		TGauge gauge{sound_source{sound_placement::internal}};
		test::log_capture const log;
		load(gauge, before, first + " next");
		load(gauge, now, "{ low mov 2 0 0 duplicate: yes } next");
		text += "==== another cab\n" + moved(gauge, now) + logged(log);
	}
	{
		// a cab of one model only, either of them
		for (auto const kept : {0, 1, 2}) {
			cab cab;
			TGauge gauge;
			test::log_capture const log;
			(kept == 0 ? cab.dynamic().mdKabina : cab.dynamic().mdLowPolyInt) = nullptr;
			if (kept == 2) {
				cab.dynamic().mdKabina = nullptr;
			}
			load(gauge, cab, "both rot 1 0 0 next");
			auto const turned{moved(gauge, cab)};
			text += std::format("==== a cab without a model {}\n{}{}", kept, turned, logged(log));
		}
	}
	test::check_golden_text("gauge/copies", text);
}

TEST_CASE("gauge: the sounds of a control play at the volume given to them") {
	// the volume each sound of the control is played at, with the sounds of its definition in the order they are heard
	auto const volumes = [](std::string const &Definition) {
		cab cab;
		TGauge gauge{sound_source{sound_placement::internal}};
		load(gauge, cab, Definition + " next");
		REQUIRE(test::gauge_calls().back() == "left in the file [next]");
		test::gauge_calls().clear();
		auto on{true};
		gauge.AssignState(&on);
		for (auto const value : {1.f, 2.f, 0.f}) {
			gauge.UpdateValue(value);
			gauge.Update();
			on = false;
		}
		std::string text;
		for (auto const &call : test::gauge_calls()) {
			if (call.starts_with("play [")) {
				auto const volume{call.find(" volume ")};
				text += call.substr(6, call.find(']') - 6) + (volume != std::string::npos ? call.substr(volume + 7) : " 1") + ";";
			}
		}
		test::gauge_calls().clear();
		return text;
	};
	std::string const sounds{"soundinc: up.ogg sounddec: down.ogg soundon: on.ogg soundoff: off.ogg sound2: two.ogg"};
	std::string const quiet{"soundinc: quiet_up.ogg sounddec: raised_down.ogg soundon: quiet_on.ogg soundoff: raised_off.ogg sound2: quiet_two.ogg"};
	CHECK(volumes("{ lever rot 1 0 0 " + sounds + " }") == "up.ogg 1;on.ogg 1;two.ogg 1;off.ogg 1;down.ogg 1;");
	// each its own
	CHECK(volumes("{ lever rot 1 0 0 " + quiet + " }") == "quiet_up.ogg 0.5;quiet_on.ogg 0.5;quiet_two.ogg 0.5;raised_off.ogg 0.75;raised_down.ogg 0.75;");
	// one for the control, wherever it stands in the definition
	CHECK(volumes("{ lever rot 1 0 0 " + sounds + " amplitudefactor: 0.25 }") == "up.ogg 0.25;on.ogg 0.25;two.ogg 0.25;off.ogg 0.25;down.ogg 0.25;");
	CHECK(volumes("{ lever rot 1 0 0 amplitudefactor: 0.25, " + sounds + " }") == "up.ogg 0.25;on.ogg 0.25;two.ogg 0.25;off.ogg 0.25;down.ogg 0.25;");
	// both
	CHECK(volumes("{ lever rot 1 0 0 " + quiet + " amplitudefactor: 2 }") == "quiet_up.ogg 1;quiet_on.ogg 1;quiet_two.ogg 1;raised_off.ogg 1.5;raised_down.ogg 1.5;");
	// one which isn't a number is told of and silences nothing
	test::log_capture const log;
	CHECK(volumes("{ lever rot 1 0 0 " + sounds + " amplitudefactor: loud }") == "up.ogg 1;on.ogg 1;two.ogg 1;off.ogg 1;down.ogg 1;");
	CHECK(logged(log).find("amplitudefactor of a cab control \"loud\"") != std::string::npos);
}

TEST_CASE("gauge: a counter on a submodel without digits turns nothing") {
	cab cab;
	TGauge gauge;
	load(gauge, cab, "lever dgt 1000 7 0 next");
	REQUIRE(gauge.SubModel == &cab.find("lever"));
	REQUIRE(gauge.SubModel->ChildGet() == nullptr);
	test::gauge_calls().clear();
	gauge.UpdateValue(5.f);
	gauge.Update();
	CHECK(taken_calls().empty());
}

TEST_CASE("gauge: a control set up by the code") {
	std::string text;
	auto const set = [&text](std::string const &Name, char const *Submodel, char const *Submodelon, TGaugeAnimation const Type) {
		cab cab;
		TGauge gauge;
		text += "==== " + Name + "\n";
		gauge.Init(Submodel != nullptr ? &cab.find(Submodel) : nullptr, Submodelon != nullptr ? &cab.find(Submodelon) : nullptr, Type, 2.f, 0.5f, 0.f, 1.f);
		// moved first: the kept texts have the value the control ends at
		auto const movement{moved(gauge, cab)};
		text += "at " + test::number(gauge.GetValue()) + "\n" + movement;
	};
	using enum TGaugeAnimation;
	set("rotated", "lever", "lever_on", gt_Rotate);
	set("moved", "lever", nullptr, gt_Move);
	set("the active one alone", nullptr, "lever_on", gt_Move);
	set("nothing", nullptr, nullptr, gt_Rotate);
	set("digits", "digits", "digits_on", gt_Digital);
	set("digits of one state", "digits", nullptr, gt_Digital);
	set("digits of the active state", nullptr, "digits_on", gt_Digital);
	set("no digits", nullptr, nullptr, gt_Digital);
	set("unknown", "lever", nullptr, gt_Unknown);
	{
		// the sounds with places of their own keep them, those without take the place of the submodel they are first given
		cab cab;
		TGauge gauge{sound_source{sound_placement::internal}};
		load(gauge, cab, "{ low rot 1 0 0 soundinc: placed.ogg sounddec: down.ogg sound2: two.ogg sound3: placed3.ogg } next");
		gauge.Init(&cab.find("lever"), nullptr, gt_Rotate);
		text += "==== set up again\n" + moved(gauge, cab);
	}
	test::check_golden_text("gauge/init", text);
}
