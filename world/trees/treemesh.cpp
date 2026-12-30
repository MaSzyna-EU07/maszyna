/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "world/trees/treemesh.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <numbers>
#include <span>
#include <vector>

#include "world/trees/treemath.h"

namespace trees
{

namespace
{

// not constexpr: with the swizzles of the game (utilities/glmconfig.h) a vector of GLM is no literal type
const glm::vec3 up{0.f, 1.f, 0.f};
constexpr float two_pi{2.f * std::numbers::pi_v<float>};
constexpr float golden_angle{2.39996323f}; // radians, the turn between two leaves of a spiral
constexpr float bark_tile{0.6f}; // metres of bark one repeat of its texture covers

// what a level of detail keeps
struct detail
{
	float thinnest{0.f}; // metres: branches thinner than this have no bark
	float thinnest_share{0.f}; // nor those thinner than this share of the trunk
	int sides_most{10};
	int stride{1}; // every how many points of a branch its tube goes through
	float leaf_share{1.f}; // of the leaf budget of the species
	bool clumps{false}; // the leaves drawn as clumps of foliage facing out of the crown, rather than one by one
	float fuller{1.f}; // the leaves larger than the area they stand for: fewer, larger pieces overlap more and leave more gaps
};

detail detail_of(int const Level, float const Share, bool const Bare)
{
	// the triangles go where they are seen: the nearest level has the leaves one by one, each two triangles a side, and the levels
	// further off fewer and larger clumps, the leaf area kept, so the crown stays as full from any distance. the bark loses its thin
	// branches, its sides and its rings.
	// the nearest level gives its triangles to the leaves rather than to the twigs they hide (no bark under 12 mm, 8 sides), and
	// every level draws its leaves and clumps twice the size or more of the area they stand for: a tree has ten times the leaves
	// any budget has room for, and drawn at their own size the few there are left the sky showing through the crown
	constexpr std::array<detail, levels> table{
	    detail{0.012f, 0.f, 8, 2, 0.7f, false, 2.f},
	    detail{0.02f, 0.08f, 5, 3, 0.14f, true, 2.2f},
	    detail{0.05f, 0.25f, 4, 4, 0.03f, true, 2.6f},
	    detail{0.1f, 0.5f, 3, 6, 0.008f, true, 3.f},
	};
	auto made{table[static_cast<std::size_t>(std::clamp(Level, 0, levels - 1))]};
	// a lighter tree: fewer leaves, larger, and the thinnest twigs without bark
	auto const share{std::clamp(Share, 0.05f, 1.f)};
	made.leaf_share *= share;
	if (share < 1.f)
		made.thinnest = std::max(made.thinnest, 0.004f + 0.01f * (1.f - share));
	// in leaf the twigs are hidden by the leaves; a bare tree shows them, down to the thinnest the nearest level draws
	if (Bare)
		made.thinnest = Level <= 0 ? 0.002f : made.thinnest * 0.5f;
	return made;
}

// the outline of a leaf: its width at points along it, the length being 1, from the stalk to the tip; a leaf is drawn as a diamond
// with its sides where the outline is widest
struct outline_point
{
	float along;
	float half_width;
};

std::span<outline_point const> outline_of(foliage const Leaves)
{
	static constexpr std::array oval{outline_point{0.f, 0.02f}, outline_point{0.18f, 0.3f}, outline_point{0.45f, 0.42f}, outline_point{0.75f, 0.3f}, outline_point{1.f, 0.f}};
	static constexpr std::array lobed{outline_point{0.f, 0.04f},  outline_point{0.15f, 0.26f}, outline_point{0.28f, 0.14f}, outline_point{0.44f, 0.4f},
	                                  outline_point{0.58f, 0.2f}, outline_point{0.74f, 0.38f}, outline_point{0.88f, 0.18f}, outline_point{1.f, 0.f}};
	static constexpr std::array palmate{outline_point{0.f, 0.08f},  outline_point{0.12f, 0.5f}, outline_point{0.3f, 0.22f}, outline_point{0.48f, 0.55f},
	                                    outline_point{0.66f, 0.2f}, outline_point{0.82f, 0.3f}, outline_point{1.f, 0.f}};
	static constexpr std::array heart{outline_point{0.f, 0.18f}, outline_point{0.1f, 0.47f}, outline_point{0.38f, 0.5f}, outline_point{0.7f, 0.32f}, outline_point{1.f, 0.f}};
	static constexpr std::array narrow{outline_point{0.f, 0.02f}, outline_point{0.2f, 0.09f}, outline_point{0.6f, 0.08f}, outline_point{1.f, 0.f}};
	static constexpr std::array pinnate{outline_point{0.f, 0.02f},   outline_point{0.12f, 0.3f}, outline_point{0.2f, 0.04f},  outline_point{0.32f, 0.32f}, outline_point{0.4f, 0.04f},
	                                    outline_point{0.52f, 0.32f}, outline_point{0.6f, 0.04f}, outline_point{0.74f, 0.28f}, outline_point{0.82f, 0.04f}, outline_point{1.f, 0.f}};
	switch (Leaves)
	{
	case foliage::lobed:
		return lobed;
	case foliage::palmate:
		return palmate;
	case foliage::heart:
		return heart;
	case foliage::narrow:
		return narrow;
	case foliage::pinnate:
		return pinnate;
	default:
		return oval;
	}
}

// where along a leaf it's widest, and how wide: the folded diamond a leaf is drawn as has its sides there
outline_point widest_of(foliage const Leaves)
{
	auto const shape{outline_of(Leaves)};
	return *std::ranges::max_element(shape, {}, &outline_point::half_width);
}

// the bone which swings a branch: the first of the branches on the way to the trunk, as a branch which grows from a swinging one
// swings with it, not on its own
std::size_t swingingBone(skeleton const &grown, std::size_t index)
{
	while (true)
	{
		auto const parent{grown.bones[index].parent};
		if (parent < 0 || false == grown.bones[static_cast<std::size_t>(parent)].branch)
			return index;
		index = static_cast<std::size_t>(parent);
	}
}

// how far the branch a vertex is on swings it in a wind of 10 m/s (vertex::swing): the further out along the branch, the further, and
// the thinner the branch, the further; the trunk not at all, the crown bending as a whole already (sway_of()). a vertex takes the
// bone of the branch that swings it, whose phase the export writes
void swingBranches(tree_mesh &mesh, skeleton const &grown)
{
	for (auto &part : mesh.parts)
	{
		for (auto &point : part.vertices)
		{
			if (point.bone >= grown.bones.size() || false == grown.bones[point.bone].branch)
				continue;
			auto const swinging{swingingBone(grown, point.bone)};
			auto const &bone{grown.bones[swinging]};
			point.bone = static_cast<std::uint8_t>(swinging);
			auto const out{glm::distance(point.position, bone.pivot)};
			point.swing = 0.03f * out / std::sqrt(std::max(bone.stiffness, 0.01f));
		}
	}
}

// the leaves of a tree in more detail marked for the shaders, each tree of them in a shade of its own (leaf_mark)
void markLeaves(tree_mesh &mesh)
{
	for (auto &piece : mesh.parts)
	{
		if (piece.kind != part::leaves && piece.kind != part::shapedLeaves)
			continue;
		for (auto &point : piece.vertices)
			point.phase += leaf_mark;
	}
}

// the points of the outline a leaf drawn in its shape has its sides at (builder::shapedBlade()): the widest three at most, but
// for the stalk and the tip, in their order along the leaf
std::vector<outline_point> bladeSides(foliage const leaves)
{
	auto const outline{outline_of(leaves)};
	std::vector<outline_point> sides{outline.begin() + 1, outline.end() - 1};
	if (sides.size() > 3)
	{
		std::ranges::partial_sort(sides, sides.begin() + 3, std::ranges::greater{}, &outline_point::half_width);
		sides.resize(3);
		std::ranges::sort(sides, {}, &outline_point::along);
	}
	return sides;
}

bool needles(foliage const Leaves)
{
	using enum foliage;
	return Leaves == needle_tuft || Leaves == needle_brush || Leaves == needle_flat;
}

// one leaf, a tuft or a spray of needles to be made
struct leaf
{
	glm::vec3 base{0.f}; // where it sits on the twig
	glm::vec3 along{0.f, 1.f, 0.f}; // the way the leaf points
	glm::vec3 face{0.f, 1.f, 0.f}; // the way its upper side faces
	glm::vec3 twig{0.f, 1.f, 0.f}; // the way the twig runs
	float size{0.1f};
	float rank{0.f};
	float phase{0.f};
	float shade{1.f}; // 0 deep in the crown .. 1 on its outside
	glm::vec3 outward{0.f, 1.f, 0.f}; // out of the crown, which the light of the leaf follows
	std::uint8_t bone{0};
};

class builder
{
  public:
	builder(skeleton const &Skeleton, species const &Species, instance const &Tree, int const Level, float const Share, bool const Bare, bool const detailed)
	    : m_skeleton{Skeleton}, m_species{Species}, m_detail{detail_of(Level, Share, Bare)}, m_bare{Bare}, shaped{detailed && (Level == 0)}, m_detailed{detailed},
	      m_random{Tree.seed ^ hash_text(Species.id) ^ 0x6d657368ULL}
	{
		m_mesh.level = Level;
		children();
	}

	tree_mesh build()
	{
		make_bark();
		if (false == m_bare)
			make_leaves();
		else if (m_detail.clumps)
			make_twig_haze();
		make_flowers_and_fruits();
		std::erase_if(m_mesh.parts, [](mesh_part const &Part) { return Part.indices.empty(); });
		return std::move(m_mesh);
	}

  private:
	void children()
	{
		m_children.assign(m_skeleton.nodes.size(), 0);
		for (auto const &point : m_skeleton.nodes)
			if (point.parent >= 0)
				++m_children[point.parent];
	}

	mesh_part &part_of(part const Kind, bool const TwoSided)
	{
		if (auto found{std::ranges::find(m_mesh.parts, Kind, &mesh_part::kind)}; found != m_mesh.parts.end())
			return *found;
		mesh_part made;
		made.kind = Kind;
		made.two_sided = TwoSided;
		m_mesh.parts.push_back(std::move(made));
		return m_mesh.parts.back();
	}

	static std::uint32_t add(mesh_part &Part, vertex const &Vertex)
	{
		Part.vertices.push_back(Vertex);
		return static_cast<std::uint32_t>(Part.vertices.size() - 1);
	}

	static void triangle(mesh_part &Part, std::uint32_t const A, std::uint32_t const B, std::uint32_t const C)
	{
		Part.indices.push_back(A);
		Part.indices.push_back(B);
		Part.indices.push_back(C);
	}

	// --- bark

	// the points a tube of a branch goes through: from the fork it starts at, or from under the ground for a stem
	struct ring_point
	{
		glm::vec3 position;
		float radius;
		std::uint8_t bone;
	};

	std::vector<ring_point> points_of(chain const &Branch) const
	{
		std::vector<ring_point> points;
		auto const &first{m_skeleton.nodes[Branch.nodes.front()]};
		if (Branch.attached >= 0)
		{
			auto const &fork{m_skeleton.nodes[Branch.attached]};
			points.push_back({fork.position, first.radius, static_cast<std::uint8_t>(fork.bone)});
		}
		else
		{
			// the foot widens into the roots, and goes a little under the ground
			points.push_back({first.position - up * 0.3f, first.radius * 1.35f, static_cast<std::uint8_t>(first.bone)});
		}
		// further off a tube goes through every few points of its branch only, its end always
		// a twig bends little over its length, so it goes through every other point even near
		auto const stride{static_cast<std::size_t>(std::max(first.radius < 0.02f ? 3 : 1, m_detail.stride))};
		for (std::size_t step = 0; step < Branch.nodes.size(); ++step)
		{
			if ((step % stride != 0) && (step + 1 != Branch.nodes.size()))
				continue;
			auto const &point{m_skeleton.nodes[Branch.nodes[step]]};
			points.push_back({point.position, point.radius, static_cast<std::uint8_t>(point.bone)});
		}
		if (Branch.attached < 0 && points.size() > 2)
			points[1].radius *= 1.15f;
		return points;
	}

	// the radius of the thinnest branch this level has the bark of, metres
	float thinnestDrawn() const
	{
		auto trunk{0.f};
		for (auto const &branch : m_skeleton.chains)
			if (branch.order == 0)
				trunk = std::max(trunk, m_skeleton.nodes[branch.nodes.front()].radius);
		return std::max(m_detail.thinnest, m_detail.thinnest_share * trunk);
	}

	void make_bark()
	{
		auto &bark{part_of(part::bark, false)};
		auto const thinnest{thinnestDrawn()};
		for (std::size_t index = 0; index < m_skeleton.chains.size(); ++index)
		{
			auto const &branch{m_skeleton.chains[index]};
			auto const radius{m_skeleton.nodes[branch.nodes.front()].radius};
			if (branch.order > 0 && radius < thinnest)
				continue;
			auto const points{points_of(branch)};
			if (points.size() < 2)
				continue;
			auto const sides{std::clamp(static_cast<int>(3.f + radius * 60.f), 3, m_detail.sides_most)};
			tube(bark, points, sides, branch.order, static_cast<float>(index % 97U) / 97.f);
		}
	}

	// a tube through the points, closed with a point at its end
	void tube(mesh_part &Bark, std::vector<ring_point> const &Points, int const Sides, int const Order, float const Phase) const
	{
		auto const count{Points.size()};
		auto const first_vertex{static_cast<std::uint32_t>(Bark.vertices.size())};
		auto const wraps{std::max(1.f, std::floor(two_pi * Points.front().radius / bark_tile + 0.5f))};
		glm::vec3 normal{0.f};
		auto length{0.f};
		for (std::size_t index = 0; index < count; ++index)
		{
			auto const &point{Points[index]};
			auto const behind{Points[index == 0 ? 0 : index - 1].position};
			auto const ahead{Points[index + 1 < count ? index + 1 : count - 1].position};
			auto const along{unit(ahead - behind)};
			// carried along the tube so it doesn't twist
			normal = index == 0 ? square_to(along) : unit(normal - along * glm::dot(normal, along), square_to(along));
			auto const side{glm::cross(along, normal)};
			if (index > 0)
				length += glm::distance(point.position, Points[index - 1].position);
			for (int step = 0; step <= Sides; ++step)
			{
				auto const angle{two_pi * static_cast<float>(step) / static_cast<float>(Sides)};
				auto const c{cosine(angle)};
				auto const s{sine(angle)};
				auto const outward{normal * c + side * s};
				vertex made;
				made.position = point.position + outward * point.radius;
				made.normal = outward;
				made.uv = glm::vec2{wraps * static_cast<float>(step) / static_cast<float>(Sides), length / bark_tile};
				made.tangent = glm::vec4{side * c - normal * s, 1.f};
				made.bone = point.bone;
				made.phase = Phase;
				made.flex = std::min(1.f, static_cast<float>(Order) * 0.25f);
				Bark.vertices.push_back(made);
			}
		}
		auto const row{static_cast<std::uint32_t>(Sides + 1)};
		for (std::uint32_t ring = 0; ring + 1 < count; ++ring)
		{
			for (std::uint32_t step = 0; step < static_cast<std::uint32_t>(Sides); ++step)
			{
				auto const a{first_vertex + ring * row + step};
				auto const b{a + 1};
				auto const c{b + row};
				auto const d{a + row};
				triangle(Bark, a, b, c);
				triangle(Bark, a, c, d);
			}
		}
		// the end: a point a little beyond the last ring
		auto const &last{Points.back()};
		auto const end_along{unit(last.position - Points[count - 2].position)};
		vertex tip;
		tip.position = last.position + end_along * (last.radius * 1.5f);
		tip.normal = end_along;
		tip.uv = glm::vec2{0.5f * wraps, (length + last.radius) / bark_tile};
		tip.bone = last.bone;
		tip.phase = Phase;
		tip.flex = std::min(1.f, static_cast<float>(Order) * 0.25f);
		auto const apex{add(Bark, tip)};
		auto const last_ring{first_vertex + static_cast<std::uint32_t>(count - 1) * row};
		for (std::uint32_t step = 0; step < static_cast<std::uint32_t>(Sides); ++step)
			triangle(Bark, last_ring + step, last_ring + step + 1, apex);
	}

	// --- leaves

	// where the leaves grow: the thin, living branches
	bool leafy(node const &Point) const
	{
		return Point.parent >= 0 && false == Point.dead && Point.order >= 1 && Point.radius <= m_species.twig_radius;
	}

	// the box round the places the leaves grow at: the crown, which the leaves are lit and shaded by as a whole
	struct crown
	{
		glm::vec3 centre{0.f};
		glm::vec3 half{1.f};
	};

	crown crown_of() const
	{
		auto const &points{m_skeleton.nodes};
		glm::vec3 low{std::numeric_limits<float>::max()};
		glm::vec3 high{std::numeric_limits<float>::lowest()};
		for (auto const &point : points)
		{
			if (false == leafy(point))
				continue;
			low = glm::min(low, point.position);
			high = glm::max(high, point.position);
		}
		crown made;
		if (low.x > high.x)
			return made;
		made.centre = (low + high) * 0.5f;
		made.half = glm::max((high - low) * 0.5f, glm::vec3{0.3f});
		return made;
	}

	std::vector<leaf> place_leaves()
	{
		auto random{m_random.fork(0x1eafU)};
		auto const &points{m_skeleton.nodes};
		auto expected{0.f};
		for (auto const &point : points)
			if (leafy(point))
				expected += glm::distance(point.position, points[point.parent].position) * m_species.leaf_density;
		// as many leaves as the level has room for; fewer are larger by as much as keeps the area of the leaves, so the crown is as
		// full from near and far
		// a tuft of pine is four triangles, a leaf or a spray of needles two: the pines carry fewer of them
		auto const tufts{m_species.leaves == foliage::needle_tuft && false == m_detail.clumps ? 0.6f : 1.f};
		auto const budget{std::max(1.f, m_species.leaf_budget * m_detail.leaf_share * tufts)};
		auto const keep{std::min(1.f, budget / std::max(1.f, expected))};
		// a crown seen from a distance has to look as full as near, where the leaves overlap less than clumps of them do: the clumps
		// are larger still, and the leaves of the nearest level a little larger than life, for the few the budget has room for
		auto const enlarge{std::min(16.f, std::sqrt(1.f / keep)) * m_detail.fuller * fuller()};
		auto const box{crown_of()};
		std::vector<leaf> leaves;
		auto turn{0.f};
		for (auto const &point : points)
		{
			if (false == leafy(point))
				continue;
			auto const &parent{points[point.parent]};
			auto const span{point.position - parent.position};
			auto const count{static_cast<int>(glm::length(span) * m_species.leaf_density + random.unit())};
			for (int index = 0; index < count; ++index)
			{
				turn += golden_angle;
				if (false == random.chance(keep))
					continue;
				auto made{leaf_at(parent.position + span * random.unit(), unit(span), turn, static_cast<std::uint8_t>(point.bone), enlarge, random)};
				light(made, box);
				leaves.push_back(made);
			}
		}
		// in the order they come and go: the renderer draws as many of the first ones as the season has
		std::ranges::stable_sort(leaves, {}, &leaf::rank);
		return leaves;
	}

	// a tree in more detail (treegenx.detail) has fuller crowns, the triangles as many: its leaves a quarter larger, the small ones of
	// the lime, the beech, the hornbeam and the alder up to 1.8 times, whose crowns are as full as those of the oak in life
	// but were drawn with as many leaves a third of its size, the sky showing through; the needles stay as they are
	float fuller() const
	{
		if (false == m_detailed || needles(m_species.leaves))
			return 1.f;
		return std::clamp(std::sqrt(0.2f / std::max(m_species.leaf_size, 0.01f)), 1.25f, 1.8f);
	}

	// how a leaf is lit as a part of the crown: its normal out of the crown, and darker the deeper in it and the lower it is, where
	// the other leaves keep the sky from it
	static void light(leaf &Leaf, crown const &Box)
	{
		auto const inside{(Leaf.base - Box.centre) / Box.half};
		auto const depth{glm::length(inside)};
		Leaf.outward = unit(inside / Box.half, up);
		auto const height{std::clamp(inside.y * 0.5f + 0.5f, 0.f, 1.f)};
		Leaf.shade = std::clamp(0.75f * std::min(depth, 1.f) + 0.25f * height, 0.f, 1.f);
	}

	leaf leaf_at(glm::vec3 const &Base, glm::vec3 const &Twig, float const Turn, std::uint8_t const Bone, float const Enlarge, random &Random) const
	{
		auto const across{square_to(Twig)};
		auto const radial{turned(across, Twig, Turn + Random.spread(0.4f))};
		leaf made;
		made.base = Base;
		made.twig = Twig;
		if (needles(m_species.leaves))
		{
			made.along = Twig;
			made.face = radial;
		}
		else
		{
			made.along = unit(Twig * 0.45f + radial * 0.85f - up * 0.25f + Random.direction() * 0.25f);
			// the upper side towards the sky and out of the crown, every way more than a little: leaves lying flat are edges seen from
			// the side, which is how a train sees a tree
			auto const face{up * 0.6f + radial * 0.5f + Random.direction() * 0.6f};
			made.face = unit(face - made.along * glm::dot(face, made.along), radial);
		}
		made.size = m_species.leaf_size * Enlarge * Random.range(0.75f, 1.25f);
		made.rank = Random.unit();
		made.phase = Random.unit();
		made.bone = Bone;
		return made;
	}

	void make_leaves()
	{
		auto const leaves{place_leaves()};
		// made before the part of the leaves is taken, so taking it doesn't move the other
		if (shaped)
			part_of(part::shapedLeaves, true).lit_as_crown = true;
		auto &part{part_of(part::leaves, true)};
		part.lit_as_crown = true;
		auto *const nearBy{shaped ? &part_of(part::shapedLeaves, true) : nullptr};
		for (auto const &placed : leaves)
		{
			if (m_detail.clumps)
			{
				clump(part, placed);
				continue;
			}
			switch (m_species.leaves)
			{
			case foliage::needle_tuft:
				needle_tuft(part, placed);
				break;
			case foliage::needle_brush:
				needle_spray(part, placed, false);
				break;
			case foliage::needle_flat:
				needle_spray(part, placed, true);
				break;
			default:
				leaf_blade(part, placed);
				if (nearBy != nullptr)
					shapedBlade(*nearBy, placed);
				break;
			}
		}
	}

	// the normal a leaf is lit by: out of the crown, tilted up to the sky, a little its own, so the crown is lit as one body and
	// still shimmers. the tilt up stands for the light a leaf lets through: the side of the crown away from the sun, seen against
	// it, still takes some of the sun and the whole of the sky over it, instead of going black
	static glm::vec3 lit_normal(leaf const &Leaf, glm::vec3 const &Own)
	{
		return unit(Leaf.outward * 0.5f + up * 0.4f + Own * 0.2f, up);
	}

	static vertex leaf_vertex(leaf const &Leaf, glm::vec3 const &Position, glm::vec3 const &Normal, glm::vec2 const &Uv, glm::vec3 const &Tangent)
	{
		vertex made;
		made.position = Position;
		made.normal = lit_normal(Leaf, Normal);
		made.uv = Uv;
		made.tangent = glm::vec4{Tangent, 1.f};
		made.bone = Leaf.bone;
		made.phase = Leaf.phase;
		made.flex = 1.f;
		made.rank = Leaf.rank;
		made.shade = Leaf.shade;
		return made;
	}

	// the texture holds four leaves in four shades of the season, two by two; a leaf takes the one of its rank
	static glm::vec2 atlas_uv(leaf const &Leaf, glm::vec2 const &Uv)
	{
		auto const cell{std::min(3, static_cast<int>(Leaf.rank * 4.f))};
		return glm::vec2{static_cast<float>(cell % 2), static_cast<float>(cell / 2)} * 0.5f + glm::clamp(Uv, 0.02f, 0.98f) * 0.5f;
	}

	// a leaf: a diamond of two triangles folded along its midrib, its sides where the outline of the species is widest. the texture
	// gives it the rest; it's a few pixels wide anywhere but at arm's length
	void leaf_blade(mesh_part &Part, leaf const &Leaf) const
	{
		auto const widest{widest_of(m_species.leaves)};
		auto const side{glm::cross(Leaf.along, Leaf.face)};
		constexpr float fold{0.2f};
		constexpr float curl{0.1f};
		auto const stalk{Leaf.base + Leaf.along * (Leaf.size * 0.1f)};
		auto const width{widest.half_width * Leaf.size};
		auto const middle{stalk + Leaf.along * (widest.along * Leaf.size) + Leaf.face * (fold * width)};
		auto const tip{stalk + Leaf.along * Leaf.size - Leaf.face * (curl * Leaf.size)};
		auto const a{add(Part, leaf_vertex(Leaf, stalk, Leaf.face, atlas_uv(Leaf, {0.5f, 0.f}), side))};
		auto const b{add(Part, leaf_vertex(Leaf, middle + side * width, unit(Leaf.face - side * fold), atlas_uv(Leaf, {0.5f + widest.half_width, widest.along}), side))};
		auto const c{add(Part, leaf_vertex(Leaf, tip, Leaf.face, atlas_uv(Leaf, {0.5f, 1.f}), side))};
		auto const d{add(Part, leaf_vertex(Leaf, middle - side * width, unit(Leaf.face + side * fold), atlas_uv(Leaf, {0.5f - widest.half_width, widest.along}), side))};
		triangle(Part, a, b, c);
		triangle(Part, a, c, d);
	}

	// a leaf in the outline of its species (treegenx.detail, the nearest level, drawn up to shaped_leaves_end): its widest points,
	// three at most, in their order from the stalk to the tip, folded along the midrib as the diamond is; up to six triangles, where
	// the diamond has two, so the leaves at arm's length have the edge of an oak's, a maple's or a lime's. the texture lies on it as
	// on the diamond
	void shapedBlade(mesh_part &into, leaf const &placed) const
	{
		auto const sides{bladeSides(m_species.leaves)};
		auto const side{glm::cross(placed.along, placed.face)};
		constexpr float fold{0.2f};
		constexpr float curl{0.1f};
		auto const stalk{placed.base + placed.along * (placed.size * 0.1f)};
		auto const tip{stalk + placed.along * placed.size - placed.face * (curl * placed.size)};
		auto const first{add(into, leaf_vertex(placed, stalk, placed.face, atlas_uv(placed, {0.5f, 0.f}), side))};
		auto right{first};
		auto left{first};
		for (auto const &point : sides)
		{
			auto const width{point.half_width * placed.size};
			auto const middle{stalk + placed.along * (point.along * placed.size) + placed.face * (fold * width)};
			auto const nextRight{add(into, leaf_vertex(placed, middle + side * width, unit(placed.face - side * fold), atlas_uv(placed, {0.5f + point.half_width, point.along}), side))};
			auto const nextLeft{add(into, leaf_vertex(placed, middle - side * width, unit(placed.face + side * fold), atlas_uv(placed, {0.5f - point.half_width, point.along}), side))};
			if (right == first)
				triangle(into, first, nextRight, nextLeft);
			else
			{
				triangle(into, left, right, nextRight);
				triangle(into, left, nextRight, nextLeft);
			}
			right = nextRight;
			left = nextLeft;
		}
		auto const last{add(into, leaf_vertex(placed, tip, placed.face, atlas_uv(placed, {0.5f, 1.f}), side))};
		triangle(into, left, right, last);
	}

	// the area the twigs left out of the bark of this level, which the nearest one draws, take on the screen, square metres
	float leftOutTwigs() const
	{
		auto const drawn{thinnestDrawn()};
		auto const nearest{detail_of(0, 1.f, true).thinnest};
		auto area{0.f};
		for (auto const &branch : m_skeleton.chains)
		{
			if (auto const thickest{m_skeleton.nodes[branch.nodes.front()].radius}; branch.order == 0 || thickest >= drawn || thickest < nearest)
				continue;
			for (auto const index : branch.nodes)
			{
				auto const &point{m_skeleton.nodes[index]};
				if (point.parent >= 0)
					area += 2.f * point.radius * glm::distance(point.position, m_skeleton.nodes[point.parent].position);
			}
		}
		return area;
	}

	// a bare crown from afar: its thin twigs, left out of the bark there, as fewer and longer ones where the leaves would be, two at each
	// place, of the area of those they stand for: the sky shows through the crown as much as it does near by
	void make_twig_haze()
	{
		auto const places{place_leaves()};
		if (places.empty())
			return;
		constexpr float slender{16.f}; // how many times longer than wide a twig is
		constexpr float seen{0.64f}; // the part of a flat piece turned any way about its length which shows
		auto const area{leftOutTwigs() / (seen * 2.f * static_cast<float>(places.size()))};
		auto const length{std::sqrt(2.f * area * slender)};
		auto &part{part_of(part::twigs, true)};
		part.lit_as_crown = true;
		for (auto const &placed : places)
		{
			twig(part, placed, placed.twig, length, length / slender);
			twig(part, placed, unit(placed.twig * 0.7f + placed.along * 0.7f, placed.twig), length, length / slender);
		}
	}

	// a twig from afar: a triangle from the place of the leaf to its tip
	void twig(mesh_part &into, leaf const &placed, glm::vec3 const &along, float const length, float const width) const
	{
		auto const side{turned(square_to(along), along, placed.phase * two_pi) * (width * 0.5f)};
		auto const face{unit(glm::cross(side, along), placed.outward)};
		auto const a{add(into, leaf_vertex(placed, placed.base - side, face, {0.f, 0.f}, unit(side, up)))};
		auto const b{add(into, leaf_vertex(placed, placed.base + side, face, {1.f, 0.f}, unit(side, up)))};
		auto const c{add(into, leaf_vertex(placed, placed.base + along * length, face, {0.5f, 1.f}, unit(side, up)))};
		triangle(into, a, b, c);
	}

	// a clump of foliage for the distance: a broad diamond about the place of the leaf, facing out of the crown, which the texture of
	// the leaves covers as a mottle
	void clump(mesh_part &Part, leaf const &Leaf) const
	{
		auto const face{unit(Leaf.outward * 0.7f + up * 0.3f + Leaf.face * 0.3f, up)};
		auto const along{unit(Leaf.along - face * glm::dot(Leaf.along, face), square_to(face))};
		auto const side{glm::cross(along, face)};
		// as large as what it stands for: a leaf, a spray of needles along a shoot, or the two crossed sprays of a tuft of pine
		auto const half{Leaf.size * clump_half()};
		auto const width{half * 0.8f};
		// the texture of a whole leaf, slanted, so the midrib doesn't run along the clump
		auto const a{add(Part, leaf_vertex(Leaf, Leaf.base - along * half, face, atlas_uv(Leaf, {0.3f, 0.12f}), side))};
		auto const b{add(Part, leaf_vertex(Leaf, Leaf.base + side * width + face * (half * 0.15f), face, atlas_uv(Leaf, {0.82f, 0.5f}), side))};
		auto const c{add(Part, leaf_vertex(Leaf, Leaf.base + along * half, face, atlas_uv(Leaf, {0.7f, 0.88f}), side))};
		auto const d{add(Part, leaf_vertex(Leaf, Leaf.base - side * width + face * (half * 0.15f), face, atlas_uv(Leaf, {0.18f, 0.5f}), side))};
		triangle(Part, a, b, c);
		triangle(Part, a, c, d);
	}

	// a diamond of two triangles from Foot along Along, Width across at its widest, facing Face: the shape a spray of needles is
	// drawn as, the texture giving it the needles
	void diamond(mesh_part &Part, leaf const &Leaf, glm::vec3 const &Foot, glm::vec3 const &Along, glm::vec3 const &Face, float const Length, float const Width) const
	{
		auto const side{unit(glm::cross(Along, Face), square_to(Along))};
		auto const middle{Foot + Along * (Length * 0.45f)};
		auto const a{add(Part, leaf_vertex(Leaf, Foot, Face, atlas_uv(Leaf, {0.5f, 0.f}), side))};
		auto const b{add(Part, leaf_vertex(Leaf, middle + side * (Width * 0.5f), Face, atlas_uv(Leaf, {1.f, 0.45f}), side))};
		auto const c{add(Part, leaf_vertex(Leaf, Foot + Along * Length, Face, atlas_uv(Leaf, {0.5f, 1.f}), side))};
		auto const d{add(Part, leaf_vertex(Leaf, middle - side * (Width * 0.5f), Face, atlas_uv(Leaf, {0.f, 0.45f}), side))};
		triangle(Part, a, b, c);
		triangle(Part, a, c, d);
	}

	// pine: a tuft of long needles round the end of a shoot, thin bundles of them fanning out of it in a cone, open forwards: the
	// crown shows needles against the sky, not plates (two sprays across each other drew a tuft as two solid diamonds)
	void needle_tuft(mesh_part &Part, leaf const &Leaf) const
	{
		constexpr int bundles{5};
		constexpr float spread{0.8f}; // how far out of the axis of the tuft a bundle leans, as a tangent: some 40 degrees
		auto const along{unit(Leaf.twig * 0.8f + up * 0.2f, Leaf.twig)};
		auto const across{turned(square_to(along), along, Leaf.phase * two_pi)};
		auto const length{Leaf.size * 1.1f};
		auto const width{Leaf.size * 0.12f};
		for (int index = 0; index < bundles; ++index)
		{
			auto const out{turned(across, along, two_pi * static_cast<float>(index) / static_cast<float>(bundles))};
			auto const direction{unit(along + out * spread, along)};
			auto const tangent{unit(glm::cross(along, out), square_to(direction))};
			// the bundle faces out of the cone, as a petal of it
			auto const face{unit(glm::cross(tangent, direction), out)};
			auto const a{add(Part, leaf_vertex(Leaf, Leaf.base - tangent * (width * 0.5f), face, atlas_uv(Leaf, {0.35f, 0.f}), tangent))};
			auto const b{add(Part, leaf_vertex(Leaf, Leaf.base + tangent * (width * 0.5f), face, atlas_uv(Leaf, {0.65f, 0.f}), tangent))};
			auto const c{add(Part, leaf_vertex(Leaf, Leaf.base + direction * length, face, atlas_uv(Leaf, {0.5f, 1.f}), tangent))};
			triangle(Part, a, b, c);
		}
	}

	// how much longer than the size of a leaf the piece drawn for it is: a spray is a piece of a shoot with its needles
	float spray_length() const
	{
		return (m_species.leaves == foliage::needle_brush || m_species.leaves == foliage::needle_flat) ? 4.f : 1.f;
	}

	// half the length of a clump for one leaf, in its sizes: of the area the piece drawn near has
	float clump_half() const
	{
		switch (m_species.leaves)
		{
		case foliage::needle_brush:
		case foliage::needle_flat:
			return 1.5f;
		case foliage::needle_tuft:
			// the bundles of a tuft cover a third of the cone they fan over, the clump some more of it, as the cone looks from afar
			return 0.55f;
		default:
			// a leaf is a diamond its length long and twice its widest half width across; the clump, 1.6 times the square of its
			// half length, covers as much
			return std::sqrt(widest_of(m_species.leaves).half_width / 1.6f);
		}
	}

	// spruce, fir and yew: a spray of short needles along a piece of the shoot, hanging a little; fir and yew flat to the sides, spruce
	// all round, so its face turns round the shoot
	void needle_spray(mesh_part &Part, leaf const &Leaf, bool const Flat) const
	{
		auto const length{Leaf.size * spray_length()};
		auto const along{unit(Leaf.twig - up * 0.25f, Leaf.twig)};
		auto const face{Flat ? unit(up - along * glm::dot(up, along), Leaf.face) : Leaf.face};
		diamond(Part, Leaf, Leaf.base - along * (length * 0.3f), along, face, length, length * (Flat ? 0.55f : 0.45f));
	}

	// --- flowers and fruits, at the ends of the twigs

	std::vector<int> tips() const
	{
		std::vector<int> found;
		for (std::size_t index = 0; index < m_skeleton.nodes.size(); ++index)
			if (m_children[index] == 0 && leafy(m_skeleton.nodes[index]))
				found.push_back(static_cast<int>(index));
		return found;
	}

	void make_flowers_and_fruits()
	{
		if (m_species.flower_size <= 0.f && m_species.fruit_size <= 0.f)
			return;
		auto random{m_random.fork(0xf10eU)};
		auto const ends{tips()};
		// the nearest level carries half the leaf budget; the flowers and the fruits go with it, fewer and larger further off
		auto const share{std::min(1.f, m_detail.leaf_share * 2.f)};
		auto const scale{std::min(4.f, std::sqrt(1.f / share))};
		if (m_species.flower_size > 0.f)
		{
			makeFlowers(ends, share, scale, random);
		}
		if (m_species.fruit_size > 0.f)
		{
			auto &fruits{part_of(part::fruits, false)};
			auto const keep{std::min(1.f, 700.f * share / std::max(1.f, static_cast<float>(ends.size())))};
			for (auto const index : ends)
				if (random.chance(keep))
					fruit(fruits, index, m_species.fruit_size * std::sqrt(scale), random);
		}
	}

	// three flowers at each end of a twig, as many of them kept as the share of the leaves takes
	void makeFlowers(std::vector<int> const &Ends, float const Share, float const Scale, random &Random)
	{
		auto &flowers{part_of(part::flowers, true)};
		auto const keep{std::min(1.f, 2400.f * Share / std::max(1.f, static_cast<float>(Ends.size()) * 3.f))};
		for (auto const index : Ends)
			for (int flower = 0; flower < 3; ++flower)
				if (Random.chance(keep))
					blossom(flowers, index, m_species.flower_size * Scale, Random);
	}

	// five petals round a centre, facing out and up
	void blossom(mesh_part &Part, int const Index, float const Size, random &Random) const
	{
		auto const &point{m_skeleton.nodes[Index]};
		auto const centre{point.position + Random.in_ball() * (Size * 2.f)};
		auto const face{unit(up + Random.direction() * 0.6f)};
		auto const across{square_to(face)};
		leaf petal;
		petal.bone = static_cast<std::uint8_t>(point.bone);
		petal.phase = Random.unit();
		petal.rank = Random.unit();
		auto const middle{add(Part, leaf_vertex(petal, centre + face * (Size * 0.15f), face, {0.5f, 0.5f}, across))};
		constexpr int count{5};
		std::array<std::uint32_t, count * 2> rim{};
		for (int index = 0; index < count * 2; ++index)
		{
			auto const angle{two_pi * static_cast<float>(index) / static_cast<float>(count * 2)};
			auto const reach{index % 2 == 0 ? Size : Size * 0.45f};
			auto const direction{turned(across, face, angle)};
			rim[index] = add(Part, leaf_vertex(petal, centre + direction * reach, face, {0.5f + 0.5f * cosine(angle), 0.5f + 0.5f * sine(angle)}, across));
		}
		for (int index = 0; index < count * 2; ++index)
			triangle(Part, middle, rim[index], rim[(index + 1) % (count * 2)]);
	}

	// a small round fruit hanging under the twig: eight faces
	void fruit(mesh_part &Part, int const Index, float const Size, random &Random) const
	{
		auto const &point{m_skeleton.nodes[Index]};
		auto const centre{point.position - up * (Size * 1.4f) + Random.in_ball() * Size};
		leaf hanging;
		hanging.bone = static_cast<std::uint8_t>(point.bone);
		hanging.phase = Random.unit();
		hanging.rank = Random.unit();
		std::array const corners{glm::vec3{1.f, 0.f, 0.f}, glm::vec3{0.f, 0.f, 1.f}, glm::vec3{-1.f, 0.f, 0.f}, glm::vec3{0.f, 0.f, -1.f}};
		auto const top{add(Part, leaf_vertex(hanging, centre + up * Size, up, {0.5f, 1.f}, corners[0]))};
		auto const bottom{add(Part, leaf_vertex(hanging, centre - up * (Size * 1.1f), -up, {0.5f, 0.f}, corners[0]))};
		std::array<std::uint32_t, 4> middle{};
		for (std::size_t index = 0; index < corners.size(); ++index)
			middle[index] = add(Part, leaf_vertex(hanging, centre + corners[index] * Size, corners[index], {0.25f * static_cast<float>(index), 0.5f}, up));
		for (std::size_t index = 0; index < corners.size(); ++index)
		{
			auto const next{(index + 1) % corners.size()};
			triangle(Part, top, middle[next], middle[index]);
			triangle(Part, bottom, middle[index], middle[next]);
		}
	}

	skeleton const &m_skeleton;
	species const &m_species;
	detail m_detail;
	bool m_bare{false};
	bool shaped{false}; // the leaves in the outline of their species (treegenx.detail)
	bool m_detailed{false}; // a tree in more detail (treegenx.detail)
	random m_random;
	tree_mesh m_mesh;
	std::vector<int> m_children;
};

} // namespace

std::size_t tree_mesh::triangles() const
{
	std::size_t count{0};
	for (auto const &piece : parts)
		count += piece.indices.size() / 3;
	return count;
}

mesh_part const *tree_mesh::find(part const Kind) const
{
	auto const found{std::ranges::find(parts, Kind, &mesh_part::kind)};
	return found == parts.end() ? nullptr : std::to_address(found);
}

tree_mesh build_mesh(skeleton const &Skeleton, species const &Species, instance const &Tree, int const Level, float const Share, bool const Bare, bool const detailed)
{
	auto made{builder{Skeleton, Species, Tree, Level, Share, Bare, detailed}.build()};
	if (detailed)
	{
		swingBranches(made, Skeleton);
		markLeaves(made);
	}
	return made;
}

} // namespace trees
