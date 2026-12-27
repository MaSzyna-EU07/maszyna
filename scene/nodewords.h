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

// a colour as it is written, three numbers of 0-255, as the game uses it
inline glm::vec4 ColourOf(glm::vec3 const &written) {
	glm::vec4 colour{written, 0.f};
	colour /= 255.f;
	colour.a = 1.f;
	return colour;
}

// the colours of the material of a node of triangles, up to its endmaterial or the end of the text: each word of a colour (ambient:,
// diffuse: or specular:) handed to Colour_ with the three numbers after it, as written; any other word passed over. the token is the
// one read last, and on return the one that follows the material
template <typename Colour_> void ReadMaterial(cParser &input, std::string &token, Colour_ &&colourRead) {
	token = input.getToken<std::string>();
	while (token != "endmaterial" && false == token.empty()) {
		if (token == "ambient:" || token == "diffuse:" || token == "specular:") {
			glm::vec3 written{0.f};
			input.getTokens(3);
			input >> written.r >> written.g >> written.b;
			colourRead(token, written);
		}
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

// a node of triangles as it is written after its type: the colours of its material (the word of each and its three numbers, 0-255),
// its texture and its vertices, a list, a strip or a fan of triangles by the type. the node is made of it by the same rules
// (scene::shape_node::make()) whether it comes from the text (ReadShape()) or from a record of the world source
struct ShapeSource {
	std::vector<std::pair<std::string, glm::vec3>> colours;
	std::string texture;
	std::vector<world_vertex> vertices;
};

// the node of triangles after its type, up to endtri or the end of the text. whether endtri ends it
inline bool ReadShape(cParser &input, ShapeSource &shape) {
	auto token{input.getToken<std::string>()};
	if (token == "material")
		ReadMaterial(input, token, [&shape](std::string const &word, glm::vec3 const &written) { shape.colours.emplace_back(word, written); });
	shape.texture = token;
	return ReadVertices(input, [&shape](world_vertex const &vertex) { shape.vertices.push_back(vertex); });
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

// a node of lines as it is written after its type: its colour (three numbers of 0-255), its width and its points, two of each line,
// a strip or a loop of them by the type. the node is made of it by the same rules (scene::lines_node::make()) whether it comes from the
// text (ReadLines()) or from a record of the world source
struct LinesSource {
	glm::vec3 colour{0.f};
	float width{0.f};
	std::vector<world_vertex> points;
};

// the node of lines after its type, up to endline or the end of the text. whether endline ends it
inline bool ReadLines(cParser &input, LinesSource &lines) {
	input.getTokens(3, false);
	input >> lines.colour.r >> lines.colour.g >> lines.colour.b;
	input.getTokens(1, false);
	input >> lines.width;
	return ReadPoints(input, [&lines](world_vertex const &point) { lines.points.push_back(point); });
}

} // namespace scene::node_words
