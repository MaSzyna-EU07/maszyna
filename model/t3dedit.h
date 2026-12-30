/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <glm/mat4x4.hpp>
#include <glm/vec3.hpp>

#include <array>
#include <cstddef>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

// the text of a T3D model as the editor of the models changes it. the submodels written in the file itself are found with the
// places of their values, read the way TSubModel::Load reads them (by position, whatever the keys are called), and a change writes
// only the values it changes. the rest of the file (the order, the comments, the includes, the geometry and every number nobody
// touched) stays byte for byte
namespace t3d_edit
{

// a place in the text: from begin up to end
struct Span
{
	std::size_t begin{0};
	std::size_t end{0};
};

// the settings of a light point (FreeSpotLight) as the game reads them
struct Light
{
	glm::vec3 colour{1.f}; // 0..1, the file holds 0..255
	float cosFalloff{-1.f}; // the cosine of the half angle of the cone; -1 shines all around
	float cosHotspot{-1.f};
	float power{1.f}; // hotspotpower: in percent in the file
	float radius{0.f}; // of the glowing ball, metres
	bool castShadows{true};
	bool softFalloff{false};
	bool shadeSelf{false};
	bool lightOnly{false};
	// written only for a light made anew; a change of an existing light leaves them as the file has them
	float nearStart{40.f};
	float nearEnd{80.f};
	int farDecay{0};
	float farRadius{100.f};
};

// the optional settings of a light which follow its cones, in the order they are written
enum class LightOption : std::size_t
{
	power,
	radius,
	shadeSelf,
	castShadows,
	softFalloff,
	lightOnly,
	count
};

// the look of a part as its file writes it, and the animation of its type
struct Look
{
	glm::vec3 ambient{1.f}; // 0..1, the file holds 0..255; a mesh only
	glm::vec3 diffuse{1.f};
	glm::vec3 specular{0.f}; // a mesh only
	std::string selfIllum{"false"}; // as written: true, false, or the light level below which it glows
	float opacity{100.f}; // as written: 0 drawn with the translucent parts (a glass), 100 opaque; a mesh only
	std::string map{"none"}; // as written: a texture or a .mat, none for the colours only, or a replaceable skin (-1..-4); a mesh only
	std::string anim{"false"}; // as written: false, or the kind of the animation (seconds, wind, billboard...)
	bool operator==(Look const &) const = default;
};

struct Submodel
{
	std::string parent; // as written
	std::string type; // in lowercase
	std::string name;
	Span whole; // from its first token up to the first token of what follows it (the last one: up to its last token)
	Span parentSpan;
	Span nameSpan;
	bool animated{false}; // anim: other than false
	Span animSpan; // empty when the file has no anim:
	// the look, found: its values can be changed in place (a mesh has all of them, a light its diffuse colour and glow)
	bool looked{false};
	Look look;
	std::array<Span, 3> ambient{};
	std::array<Span, 3> specular{};
	Span selfIllum;
	Span opacity;
	Span map;
	// what follows was found: the values below can be changed in place
	bool complete{false};
	std::array<Span, 16> transform{};
	glm::mat4 matrix{1.f}; // as the file has it, in the order of the file (that of glm::make_mat4)
	bool identity{true}; // all of the 16 numbers those of the identity, the check of float4x4::IdentityIs()
	Span maxDistance;
	Span minDistance;
	float maxValue{0.f}; // as written: 0 or less is 15 km
	float minValue{0.f};
	// a light
	bool light{false};
	std::array<Span, 3> diffuse{};
	Span cosFalloff;
	Span cosHotspot;
	Span options; // between the value of the hotspot and the key of the distance, the optional settings with what surrounds them
	bool degrees{false}; // the cones written in degrees of the whole cone, not as cosines of its half
	Light settings; // as read
	std::array<bool, static_cast<std::size_t>(LightOption::count)> present{}; // the optional settings the file has
	// a mesh: the positions of its vertices, in the space of its transform, and their places; found only when all of them are
	bool geometry{false};
	std::vector<std::array<Span, 3>> positions;
	std::vector<glm::vec3> points;
};

// an include of another file, as the file writes it
struct Include
{
	std::string file; // as written: from the folder of the game
	std::vector<std::string> parameters; // put in place of (p1), (p2)... in the text of the file
	std::size_t before{0}; // how many submodels the including file has before it
};

struct Document
{
	std::string text;
	std::vector<Submodel> submodels; // in the order of the file
	bool includes{false}; // the file includes others: their submodels aren't in it
	std::vector<Include> included; // in the order of the file
	std::string newline{"\n"}; // the line end the file uses
};

// the submodels of the text of a T3D file; false with Error when it can't be read at all. a submodel whose values can't all be
// found stays incomplete, and is then only left alone
bool Parse(std::string Text, Document &Result, std::string &Error);

// the files the text includes, found without reading its submodels, so that many files are gone through fast: the token after
// each include outside the comments
std::vector<std::string> IncludedFiles(std::string_view Text);
// a path of a file to compare with others as the game opens it: in lowercase, with / for \ and nothing like ./ before it
std::string FileKey(std::string_view Path);

// a change of the text: what is at the place becomes the text; an empty place at the end of the text appends it
struct Edit
{
	Span where;
	std::string text;
};

// the text with the edits put in; false, and Result untouched, when two of them overlap or one is past the end
bool Apply(std::string_view Text, std::vector<Edit> Edits, std::string &Result);

// a number as the file is to have it: no exponent, no locale, no zeros at the end ("1.5", "0", "-0.25")
std::string Number(double Value);
// the 16 numbers of the transform, four in a line, in the order of the file
std::string MatrixText(glm::mat4 const &Matrix, std::string_view Newline);

// the edits which make the light of the submodel the one given: only what differs from what the file has is written
std::vector<Edit> LightEdits(Submodel const &Record, Light const &Settings, std::string_view Newline);
// the edits which make the look of the submodel the one given: only what differs from what the file has is written
std::vector<Edit> LookEdits(Submodel const &Record, Look const &Wanted);
// the edits which give the submodel Records[Record] another name: its own, and the parent: of the submodels of the file under it
std::vector<Edit> RenameEdits(std::vector<Submodel> const &Records, std::size_t Record, std::string_view Name);
// a name, a map or a kind of animation the file can hold: one token of the parser, not empty, with no space, no quote and no comment
bool Writable(std::string_view Token);
// the light level below which a part glows, as the game takes it from what selfillum: has: 2 always, -1 never
float LightLevel(std::string_view SelfIllum);
// the edits of the distances it is seen from, given squared as the game keeps them
std::vector<Edit> RangeEdits(Submodel const &Record, float MinSq, float MaxSq);
// the edits which move all the vertices of a mesh by Offset, in the space of its transform (the positions only): with its transform
// moved the other way the mesh stays where it is, and turns about another point. none when its vertices weren't all found
std::vector<Edit> PositionEdits(Submodel const &Record, glm::vec3 const &Offset);
// the text of a new light point, from its Parent: to the end of its transform, with the line end after it
std::string LightText(std::string_view Parent, std::string_view Name, glm::mat4 const &Matrix, Light const &Settings, std::string_view Newline);

// the text of a new empty point, a mesh with no vertices which the parts under it hang on, from its Parent: to its NumVerts:, with the
// line end after it
std::string EmptyText(std::string_view Parent, std::string_view Name, glm::mat4 const &Matrix, std::string_view Newline);
// the text of the submodel Record of the file Text with the Edits put in, which are all within its place, and the line end after it;
// false, and Result untouched, when one of them isn't or two overlap
bool RecordText(std::string_view Text, Submodel const &Record, std::vector<Edit> Edits, std::string_view Newline, std::string &Result);

// a file of a model, by the name its includes give it (FileKey())
struct File
{
	std::string name;
	Document const *text{nullptr};
};
// a submodel of the files with the names of those the game hangs on it, in lowercase and sorted
struct Loaded
{
	std::size_t file{0};
	std::size_t record{0};
	std::vector<std::string> children;
};
// the submodels in the order the game loads them, from the first file on with the includes followed. the files of a model may each
// write its top part anew under one name: a submodel then hangs on the last one loaded before it, so its children tell them apart
std::vector<Loaded> LoadOrder(std::span<File const> Files);
// the transform all the submodels given have alike; none when they differ, one of them isn't complete or there are none
std::optional<glm::mat4> CommonMatrix(std::span<Submodel const *const> Records);

// the turn of the axes of the file into those of the scenery (x the other way, y and z swapped), as the game turns the
// submodels at the top of a model when it loads its text (TSubModel::InitialRotate); it is its own inverse
glm::mat4 AxesTurn();

} // namespace t3d_edit
