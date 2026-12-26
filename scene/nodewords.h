/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// the words of the nodes of triangles and of lines as the game reads them: shared by their import_from() and by the check of the
// records of the world source (world/worldsourcechecks.cpp), which links neither the nodes nor the renderer they reach into

#include <cstdlib>
#include <string>

#include "model/vertex.h"
#include "utilities/parser.h"

namespace scene::node_words {

// one of the colours of the material of a node: three numbers of 0-255
inline void ReadColour(cParser &input, glm::vec4 &colour) {
	input.getTokens(3);
	input >> colour.r >> colour.g >> colour.b;
	colour /= 255.f;
	colour.a = 1.f;
}

// the colours of the material of a node of triangles, up to its endmaterial or the end of the text, each handed to Colour_ with the
// word ahead of it (ambient:, diffuse: or specular:) and read into the colour it gives. the token is the one read last, and on return
// the one that follows the material
template <typename Colour_> void ReadMaterial(cParser &input, std::string &token, Colour_ &&colourOf) {
	token = input.getToken<std::string>();
	while (token != "endmaterial" && false == token.empty()) {
		if (auto *colour{colourOf(token)}; colour != nullptr)
			ReadColour(input, *colour);
		token = input.getToken<std::string>();
	}
	token = input.getToken<std::string>();
}

// the vertices of a node of triangles, eight numbers each, up to endtri or the end of the text; each handed to Vertex_ as it is read,
// the word after it passed over. whether endtri ends them
template <typename Vertex_> bool ReadVertices(cParser &input, Vertex_ &&vertexRead) {
	world_vertex vertex;
	std::string token;
	do {
		input.getTokens(8, false);
		input >> vertex.position.x >> vertex.position.y >> vertex.position.z >> vertex.normal.x >> vertex.normal.y >> vertex.normal.z >>
			vertex.texture.s >> vertex.texture.t;
		vertexRead(vertex);
		token = input.getToken<std::string>();
	} while (token != "endtri" && false == token.empty());
	return token == "endtri";
}

// the colour (three numbers of 0-255) and the width of a node of lines, as they are written
inline void ReadLinesLook(cParser &input, glm::vec4 &colour, float &width) {
	input.getTokens(3, false);
	input >> colour.r >> colour.g >> colour.b;
	input.getTokens(1, false);
	input >> width;
}

// the points of a node of lines, three numbers each, up to endline or the end of the text; each handed to Point_ as it is read.
// whether endline ends them
template <typename Point_> bool ReadPoints(cParser &input, Point_ &&pointRead) {
	world_vertex vertex;
	auto token{input.getToken<std::string>()};
	do {
		vertex.position.x = std::atof(token.c_str());
		input.getTokens(2, false);
		input >> vertex.position.y >> vertex.position.z;
		pointRead(vertex);
		token = input.getToken<std::string>();
	} while (token != "endline" && false == token.empty());
	return token == "endline";
}

} // namespace scene::node_words
