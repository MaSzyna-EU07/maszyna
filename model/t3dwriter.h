/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// A model the simulator reads in its text format, T3D, made by the code instead of a modelling program: a file of submodels,
// each "Parent: Type: Name: Anim: ..." as TSubModel::Load reads them. The meshes are triangles of a material or of a plain
// colour (Map: none); the lights are FreeSpotLight submodels, put under a mesh: Light_On00 and Light_Off00 are the meshes
// the instance lights of a scenery model switch (ls_Dark, a lights event), and a light under Light_On00 shines while it's on.
// The points are given in the axes of the scenery (y up) and moved into those of the models (x the other way, the height
// third) by the writer. The same model gives the same text, byte for byte: generated models can be compared and cached.

#include <array>
#include <cstddef>
#include <filesystem>
#include <list>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include <glm/glm.hpp>

namespace t3d
{

// the self-illumination of a submodel: always dark, always lit, or lit below that luminance of the sky (0..1)
double constexpr SelfIllumNever{-1.0};
double constexpr SelfIllumAlways{2.0};

// the names of the meshes the lights of a scenery model instance switch (TModel3d::instance_parts())
std::string_view constexpr LightOnName{"Light_On00"};
std::string_view constexpr LightOffName{"Light_Off00"};

// where a part stands and how it's turned, in the axes of the scenery: its own x along Along, its z along Up (made square
// to Along), its y square to both. What's under it is in its axes
struct Frame
{
	glm::dvec3 position{0.0};
	glm::dvec3 along{1.0, 0.0, 0.0};
	glm::dvec3 up{0.0, 1.0, 0.0};
};

// a model of the game taken into this one (an include line): its root under the part Parent, handed Parent and Args as
// its parameters (p1) (p2)...; Parts names what it brings that lights of this model may be under (light_on01)
struct Inclusion
{
	std::string file; // from the folder of the game (models/...), with its extension
	std::string parent;
	std::vector<std::string> args;
	std::vector<std::string> parts;
};

struct MeshPart
{
	std::string name;
	std::string parent; // the mesh it's under; empty: a root of the model (a model may have several)
	std::string material; // empty: no texture, the colour alone
	glm::ivec3 colour{255, 255, 255};
	double selfIllum{SelfIllumNever};
	bool smooth{false}; // the normals shared by the triangles meeting at a point
	double maxDistance{-1.0}; // metres from the camera the part is drawn within; -1: as far as the model is
	double minDistance{0.0};
	std::vector<glm::dvec3> points; // three a triangle, in the axes of the scenery
	std::vector<glm::dvec3> normals; // one a point
	std::vector<glm::vec2> uvs; // one a point
	// a part placed and turned: it holds no points of its own (std::invalid_argument from Text()), only what's under it,
	// a model taken in (Include())
	std::optional<Frame> frame;
};

struct SpotLight
{
	std::string name;
	std::string parent; // the mesh it's under, usually Light_On00
	glm::dvec3 position{0.0}; // in the axes of the scenery
	glm::dvec3 direction{0.0, -1.0, 0.0}; // where it shines, in the axes of the scenery
	glm::dvec3 colour{255.0, 255.0, 255.0}; // 0..255
	double falloffAngle{120.0}; // degrees, the whole cone: no light past it
	double hotspotAngle{60.0}; // degrees, the whole cone of the full intensity
	double hotspotPower{100.0}; // percent
	double farDecayRadius{100.0}; // metres
	double maxDistance{-1.0};
	double minDistance{0.0};
	// the frame of the placed part it's under, through the parts a model taken in brings there (whose own transforms are
	// the identity): the light is written in that frame, still given in the axes of the scenery. None: under parts that
	// aren't placed
	std::optional<Frame> within;
	bool lightOnly{false}; // it lights what's around, but its point and its glare aren't drawn
	bool castShadows{true};
};

class Model
{
  public:
	// the mesh of that name, made if there's none. Parent names a mesh made before, empty for a root; a parent not made
	// yet is an error (std::invalid_argument), so the text lists every parent before its children. Asked for again, the
	// mesh is the same one only with the same parent, material and colour; anything else is an error (std::invalid_argument)
	MeshPart &Mesh(std::string_view Name, std::string_view Parent = {}, std::string_view Material = {}, glm::ivec3 const &Colour = {255, 255, 255});
	// a light under a mesh made before or a part a model taken in brings (std::invalid_argument otherwise)
	void Light(SpotLight const &Spot);
	// a model of the game taken in under a mesh made before (std::invalid_argument otherwise). In the text the models
	// taken in come after the meshes and before the lights, so a light may be under a part of theirs
	void Include(Inclusion const &Taken);
	std::vector<Inclusion> const &Inclusions() const
	{
		return inclusionList;
	}
	std::list<MeshPart> const &Meshes() const
	{
		return meshList;
	}
	std::vector<SpotLight> const &Lights() const
	{
		return lightList;
	}
	std::size_t Triangles() const;
	// the text of the model, the points given from Origin (in the axes of the scenery). std::invalid_argument, naming the
	// part, for a value that isn't finite (a point, a normal, a uv, a value of a light)
	std::string Text(glm::dvec3 const &Origin) const;
	// writes the text into the file, making its folder if needed. The file is replaced whole or not at all: never left
	// half written, for a reader or after a failure. False, and nothing written, for a value that isn't finite, a failed
	// write or (Windows) a file somebody holds open
	bool Write(std::filesystem::path const &Path, glm::dvec3 const &Origin) const;

  private:
	bool hasMesh(std::string_view Name) const;
	bool hasChildren(std::string_view Name) const;

	bool brought(std::string_view Name) const;

	std::list<MeshPart> meshList; // a list: the parts handed out stay where they are as more are made
	std::vector<SpotLight> lightList;
	std::vector<Inclusion> inclusionList;
};

// a cone cut square to its axis: a round pole, a tube, a lamp body
struct FrustumShape
{
	glm::dvec3 base{0.0};
	glm::dvec3 axis{0.0, 1.0, 0.0}; // unit, from the base to the top
	double length{1.0};
	double baseRadius{0.1};
	double topRadius{0.1};
	int segments{12};
	double uRepeat{1.0}; // times the image goes round the side
	bool caps{true}; // the base and the top closed
};

// puts faces into a mesh, the triangles turned to face Away, textured by where they lie: the image repeats every Tile metres
class Builder
{
  public:
	Builder(MeshPart &Into, double Tile) : into{&Into}, tile{Tile} {}

	void Triangle(glm::dvec3 const &A, glm::dvec3 const &B, glm::dvec3 const &C, glm::dvec3 const &Away) const;
	void Quad(glm::dvec3 const &A, glm::dvec3 const &B, glm::dvec3 const &C, glm::dvec3 const &D, glm::dvec3 const &Away) const;
	// a block of eight corners, the four of its bottom and the four of its top over them, each face turned out of its middle
	void Solid(std::array<glm::dvec3, 8> const &Corners) const;
	// a bar of a rectangular section from From to To: Width across, Height up from the line
	void Bar(glm::dvec3 const &From, glm::dvec3 const &To, double Width, double Height) const;
	// the side of the cone with normals square to its slope, its ends flat
	void Frustum(FrustumShape const &Shape) const;
	// a round tube of Radius along the Axis (points one after another), bent at its inner points without a gap: the
	// pieces meet in a ring cut halfway through the bend. Its two ends closed when Caps
	void Tube(std::vector<glm::dvec3> const &Axis, double Radius, int Segments, double URepeat, bool Caps) const;

  private:
	void vertex(glm::dvec3 const &Point, glm::dvec3 const &Normal, glm::vec2 const &Uv) const;

	MeshPart *into; // never null: given as a reference
	double tile;
};

} // namespace t3d
