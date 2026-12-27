/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the values of the records of world/worldsourcescenery.h read through world_load::Fields: apart from the types, so that a program which
// uses the types without the loader (eu07-package) doesn't link the loader

#include "stdafx.h"
#include "world/worldsourcescenery.h"

#include <string>
#include <string_view>
#include <vector>

#include "world/worldload.h"

namespace world_source_scenery {

bool ReadShapeSource(world_load::Fields &values, scene::node_words::ShapeSource &shape) {
	if (values.Present()) {
		for (auto count{values.Count()}; count > 0 && false == values.Failed(); --count) {
			auto const colour{values.Integer()};
			// read one after another: the order of the arguments of a constructor isn't that of their evaluation
			auto const red{values.Float()};
			auto const green{values.Float()};
			auto const blue{values.Float()};
			auto const word{colour < 0 ? std::string_view{} : ColourWord(static_cast<std::size_t>(colour))};
			if (word.empty())
				return false;
			shape.colours.emplace_back(std::string{word}, glm::vec3{red, green, blue});
		}
	}
	shape.texture = values.Lowered();
	// the count of broken bytes reserves nothing: the values run out first
	for (auto count{values.Vertices(ShapeVertexNumbers())}; count > 0 && false == values.Failed(); --count) {
		auto &vertex{shape.vertices.emplace_back()};
		vertex.position.x = values.Real();
		vertex.position.y = values.Real();
		vertex.position.z = values.Real();
		vertex.normal.x = values.Float();
		vertex.normal.y = values.Float();
		vertex.normal.z = values.Float();
		vertex.texture.s = values.Float();
		vertex.texture.t = values.Float();
	}
	return true;
}

void ReadLinesSource(world_load::Fields &values, scene::node_words::LinesSource &lines) {
	lines.colour.r = values.Float();
	lines.colour.g = values.Float();
	lines.colour.b = values.Float();
	lines.width = values.Float();
	for (auto count{values.Vertices(LineVertexNumbers())}; count > 0 && false == values.Failed(); --count) {
		auto &point{lines.points.emplace_back()};
		point.position.x = values.Real();
		point.position.y = values.Real();
		point.position.z = values.Real();
	}
}

std::vector<std::string> ReadTerrainFiles(world_load::Fields &values) {
	std::vector<std::string> files;
	for (auto count{values.Count()}; count > 0 && false == values.Failed(); --count)
		files.emplace_back(values.Lowered());
	return files;
}

std::vector<std::string> ReadHeightmapWords(world_load::Fields &values) {
	std::vector<std::string> words;
	for (auto count{values.Count()}; count > 0 && false == values.Failed(); --count)
		words.emplace_back(values.Text());
	return words;
}

} // namespace world_source_scenery
