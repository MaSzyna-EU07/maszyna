#include "stdafx.h"

#include "doctest.h"

#include "world/EtcsBalise.h"
#include "world/TrackPointDefinition.h"

#include <cstdint>
#include <format>
#include <string>
#include <vector>

// pins WriteEtcsBalise: the entries a content is written as into the data of a point, for a group and for a variant, over the
// parts of the content one by one and all together, with the entries of other keys and of other variants already there

namespace {

using enum physics::EtcsTrackConditionKind;

EtcsBaliseContent full_content() {
	EtcsBaliseContent content;
	content.authority = true;
	content.releaseSpeed = 30.0;
	content.overlap = 120.0;
	EtcsBaliseLevelOrder order;
	order.level = physics::EtcsLevel::level2;
	order.distance = 450.0;
	order.rbc = 7;
	order.acknowledge = 150.0;
	order.alternatives = {physics::EtcsLevel::level1};
	content.levelOrder = order;
	content.conditions = {{lowerPantograph, 100.0, 200.0, 0}, {currentLimit, 300.0, 0.0, 250}};
	content.restrictions = {{500.0, 600.0, 40.0, 0}, {700.0, 100.0, 60.0, 12}};
	content.modeAreas = {{physics::EtcsMode::onSight, 10.0, 300.0, 40.0}};
	content.revokedRestrictions = {9, 11};
	content.levelCrossings = {{4, 20.0, 30.0, true, 0.0, -1.0}, {5, 40.0, 30.0, false, 20.0, -1.0}, {6, 60.0, 30.0, false, 30.0, 200.0}};
	content.text.text = "text";
	content.text.important = true;
	content.text.confirm = 2;
	content.text.length = 800.0;
	content.shunting = EtcsBaliseShunting::signal;
	content.crossingDisc = true;
	content.crossingStart = 1900.0;
	content.crossingLength = 60.0;
	return content;
}

std::vector<EtcsBaliseContent> contents() {
	std::vector<EtcsBaliseContent> all;
	all.emplace_back();
	all.push_back(full_content());
	auto level1{full_content()};
	level1.authority = false;
	level1.levelOrder->level = physics::EtcsLevel::level1;
	level1.levelOrder->acknowledge = -1.0;
	level1.levelOrder->alternatives.clear();
	level1.levelCrossings.clear();
	level1.text = {};
	level1.shunting = EtcsBaliseShunting::stop;
	level1.crossingStart = -1.0;
	all.push_back(level1);
	auto alternative{EtcsBaliseContent{}};
	alternative.levelOrder = EtcsBaliseLevelOrder{};
	alternative.levelOrder->level = physics::EtcsLevel::level1;
	alternative.levelOrder->alternatives = {physics::EtcsLevel::level2};
	alternative.crossingDisc = true;
	all.push_back(alternative);
	auto texts{EtcsBaliseContent{}};
	texts.text.text = "plain";
	texts.conditions = {{tractionSystem, 0.0, 0.0, 2}, {nonStoppingArea, 5.0, 50.0, 0}};
	all.push_back(texts);
	return all;
}

std::string written(EtcsBaliseContent const &Content, std::string_view const Variant, std::string_view const Signal) {
	TrackPointDefinition point;
	point.system = physics::AtpSystem::etcs;
	point.signal = std::string{Signal};
	point.kind = "old";
	point.data = {{"level", "1"}, {"other", "kept"}, {"level@v1", "2"}, {"text@v2", "kept too"}};
	WriteEtcsBalise(Content, point, Variant);
	std::string result{point.kind};
	for (auto const &[key, value] : point.data)
		result += std::format("|{}={}", key, value);
	return result;
}

} // namespace

TEST_CASE("etcs balise: WriteEtcsBalise writes a full content as a group and as a variant") {
	auto const content{full_content()};
	CHECK(written(content, {}, {}) == "signal|other=kept|level@v1=2|text@v2=kept too|release=30|overlap=120|level=2,1|distance=450|rbc=7|ack=150|condition=lower_pantograph:100:200|condition=current_limit:300:0:250|tsr=40:500:600|tsr=60:700:100:12|tsrrevoke=9|tsrrevoke=11|lxprotected=4|lx=5:40:30:20|lx=6:60:30:30:200|mode=os:10:300:40|text=text|textclass=1|textconfirm=2|textlength=800|shunting=signal|crossing=disc:1900:60");
	CHECK(written(content, "v1", {}) == "old|level=1|other=kept|text@v2=kept too|level@v1=2,1|distance@v1=450|rbc@v1=7|ack@v1=150|condition@v1=lower_pantograph:100:200|condition@v1=current_limit:300:0:250|tsr@v1=40:500:600|tsr@v1=60:700:100:12|tsrrevoke@v1=9|tsrrevoke@v1=11|lxprotected@v1=4|lx@v1=5:40:30:20|lx@v1=6:60:30:30:200|mode@v1=os:10:300:40|text@v1=text|textclass@v1=1|textconfirm@v1=2|textlength@v1=800|shunting@v1=signal|crossing@v1=disc:1900:60");
	CHECK(written(content, {}, "S1") == "signal|other=kept|level@v1=2|text@v2=kept too|release=30|overlap=120|level=2,1|distance=450|rbc=7|ack=150|condition=lower_pantograph:100:200|condition=current_limit:300:0:250|tsr=40:500:600|tsr=60:700:100:12|tsrrevoke=9|tsrrevoke=11|lxprotected=4|lx=5:40:30:20|lx=6:60:30:30:200|mode=os:10:300:40|text=text|textclass=1|textconfirm=2|textlength=800|shunting=signal|crossing=disc:1900:60");
}

TEST_CASE("etcs balise: a stop marker written stays one") {
	TrackPointDefinition point;
	point.system = physics::AtpSystem::etcs;
	point.kind = kEtcsMarkerKind;
	auto content{ReadEtcsBalise(point)};
	content.text.text = "typed";
	WriteEtcsBalise(content, point);
	CHECK(point.kind == kEtcsMarkerKind);
	CHECK(point.data.size() == 1);
}

TEST_CASE("etcs balise: WriteEtcsBalise over the contents, the variants and the signals") {
	std::uint64_t hash{14695981039346656037ULL};
	auto const add = [&hash](std::string const &Text) {
		for (auto const letter : Text) {
			hash ^= static_cast<unsigned char>(letter);
			hash *= 1099511628211ULL;
		}
	};
	for (auto const &content : contents()) {
		for (auto const variant : {"", "v1", "v2"}) {
			for (auto const signal : {"", "S1"}) {
				add(written(content, variant, signal));
			}
		}
	}
	CHECK(std::format("{:016x}", hash) == "6d6372c2e2c09ba5");
}
