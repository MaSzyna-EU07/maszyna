#pragma once

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <future>
#include <memory>
#include <numbers>
#include <thread>
#include <vector>

#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>

// the masks of the wipers worked out from the rubbers of their blades: a model gives a wiper the submodel of the rubber of its
// blade (<prefix>N_guma beside <prefix>N_p1 of animwiperprefix:, a child of the arm, turned with it), and the glasses of the cab
// read where the rubber went from its place now, instead of the mask drawn into a texture (wipermask). The same sweep in every
// cab of the vehicle, whatever the cabs are placed at, and seen from the eye: the rubber lies on the outer glass, the glass of the
// cab is drawn inside it, so the place a pixel of the glass shows is where the ray from the eye through it meets the rubber
class TDynamicObject;
class TModel3d;
class TSubModel;
struct opengl_material;
namespace gfx
{
class shader_program;
}

namespace gfx::wiper_rubber
{

// a rubber in the space of the model (of the vehicle, the cab is drawn in it too)
struct Shape
{
	bool valid{false};
	glm::dvec3 pivot{0.0}; // the place of the axis of the arm
	glm::dvec3 axis{0.0};  // the axis of the arm, a unit vector, the way of the plane of the sweep
	glm::dvec3 e1{0.0};    // across the plane of the sweep: towards the middle of the rubber at rest
	glm::dvec3 e2{0.0};    // across the plane of the sweep: the way the blade goes out from its park
	glm::dvec2 inner{0.0}; // the end of the rubber nearer the axis at rest, in (e1, e2), metres
	glm::dvec2 outer{0.0}; // the end of the rubber further from the axis at rest
	double depth{0.0};     // how far along the axis from the pivot the rubber lies, metres
	double halfwidth{0.0}; // half the width of the band the rubber wipes, metres
	double angle{0.0};     // the sweep, radians (above 0)
	// a blade kept parallel by the arms (a pantograph: the blade <prefix>N_p3 turned back by the turn of the arm): the rubber goes
	// round without turning, every point of it on a circle of the arm. reach: from the axis to the place the blade hangs on, in
	// (e1, e2)
	bool parallel{false};
	glm::dvec2 reach{0.0};
};

// a rubber measured from its points (model space, at rest) and the arm which turns it: arm the transformation of the arm to the
// model at rest (TSubModel::ParentMatrix), turned around its local y by degrees at the far end (Wipers::Angle). mount: for a
// blade kept parallel, the place it hangs on the arm (model space; null for a rubber turned with the arm). The rubber is taken
// as the line through its points (whatever shape they make: a strip, a triangle), from its nearest to its furthest point along
// it. Not valid for fewer than 2 points, a rubber on the axis or an arm which doesn't turn
inline Shape Measure(std::vector<glm::dvec3> const &points, glm::dmat4 const &arm, double const degrees, glm::dvec3 const *mount = nullptr)
{
	Shape rubber;
	if ((points.size() < 2) || (std::abs(degrees) < 1e-3))
		return rubber;
	rubber.pivot = glm::dvec3{arm * glm::dvec4{0.0, 0.0, 0.0, 1.0}};
	auto const axis{glm::dvec3{arm * glm::dvec4{0.0, 1.0, 0.0, 0.0}}};
	if (glm::length(axis) < 1e-9)
		return rubber;
	rubber.axis = glm::normalize(axis);
	glm::dvec3 middle{0.0};
	for (auto const &point : points)
		middle += point;
	middle /= static_cast<double>(points.size());
	auto const offset{middle - rubber.pivot};
	rubber.depth = glm::dot(offset, rubber.axis);
	auto const across{offset - rubber.axis * rubber.depth};
	if (glm::length(across) < 1e-4)
		return rubber;
	rubber.e1 = glm::normalize(across);
	// the way the arm turns: a point at e1 from the axis turned a little, as the model turns the arm (around its local y, in its
	// own space, whatever handedness its transformation has)
	auto const turn{glm::rotate(glm::dmat4{1.0}, glm::radians(degrees * 0.01), glm::dvec3{0.0, 1.0, 0.0})};
	auto const start{rubber.pivot + rubber.e1};
	auto const moved{glm::dvec3{arm * turn * glm::inverse(arm) * glm::dvec4{start, 1.0}}};
	auto out{moved - start};
	out -= rubber.axis * glm::dot(out, rubber.axis);
	out -= rubber.e1 * glm::dot(out, rubber.e1);
	if (glm::length(out) < 1e-12)
		return rubber;
	rubber.e2 = glm::normalize(out);
	if (mount != nullptr)
	{
		auto const hang{*mount - rubber.pivot};
		rubber.reach = glm::dvec2{glm::dot(hang, rubber.e1), glm::dot(hang, rubber.e2)};
		if (glm::length(rubber.reach) < 1e-3)
			return rubber;
		rubber.parallel = true;
	}
	// the rubber across the plane: the line through its points (their main direction), from the nearest to the furthest
	std::vector<glm::dvec2> flat;
	flat.reserve(points.size());
	glm::dvec2 centre{0.0};
	for (auto const &point : points)
	{
		auto const local{point - rubber.pivot};
		flat.emplace_back(glm::dot(local, rubber.e1), glm::dot(local, rubber.e2));
		centre += flat.back();
	}
	centre /= static_cast<double>(flat.size());
	double xx{0.0};
	double xy{0.0};
	double yy{0.0};
	for (auto const &point : flat)
	{
		auto const d{point - centre};
		xx += d.x * d.x;
		xy += d.x * d.y;
		yy += d.y * d.y;
	}
	// the eigenvector of the larger eigenvalue of [[xx xy] [xy yy]]
	auto const half{0.5 * (xx - yy)};
	auto const larger{0.5 * (xx + yy) + std::sqrt(half * half + xy * xy)};
	glm::dvec2 along{1.0, 0.0};
	if (std::abs(xy) > 1e-15)
		along = glm::dvec2{xy, larger - xx};
	else if (xx < yy)
		along = glm::dvec2{0.0, 1.0};
	along = glm::normalize(along);
	if (glm::dot(along, centre) < 0.0)
		along = -along;
	double first{0.0};
	double last{0.0};
	double side{0.0};
	for (auto const &point : flat)
	{
		auto const d{point - centre};
		auto const t{glm::dot(d, along)};
		first = std::min(first, t);
		last = std::max(last, t);
		side = std::max(side, std::abs(d.x * along.y - d.y * along.x));
	}
	rubber.inner = centre + along * first;
	rubber.outer = centre + along * last;
	if ((false == rubber.parallel) && (glm::length(rubber.outer) - glm::length(rubber.inner) < 1e-3))
		return rubber;
	if (glm::length(rubber.outer - rubber.inner) < 1e-3)
		return rubber;
	rubber.halfwidth = std::max(side, 0.002);
	rubber.angle = glm::radians(std::abs(degrees));
	rubber.valid = true;
	return rubber;
}

// the place of the blade (0 .. 1, as dWiperPos) the model shows at the turn of the arm turn (0 .. 1 of the sweep): the arm
// turns by smoothInterpolate of the place (TDynamicObject::UpdateWiper), this undoes it
inline double PlaceOfTurn(double const turn)
{
	auto const clamped{std::clamp(turn, 0.0, 1.0)};
	return 0.5 - std::sin(std::asin(1.0 - 2.0 * clamped) / 3.0);
}

// the turn of the arm (radians, 0 .. the sweep) at which a rubber turned with the arm goes over the place flat (in (e1, e2) from
// the axis); below -1e8 where it doesn't
inline double TurnTurned(Shape const &rubber, glm::dvec2 const &flat)
{
	auto const radius{glm::length(flat)};
	if (auto const furthest{glm::length(rubber.outer)}; (radius < glm::length(rubber.inner) - rubber.halfwidth) || (radius > furthest + rubber.halfwidth))
		return -1e9;
	// the point of the rubber at rest as far from the axis: |inner + s (outer - inner)| = radius
	auto const run{rubber.outer - rubber.inner};
	auto const qa{glm::dot(run, run)};
	auto const qb{2.0 * glm::dot(rubber.inner, run)};
	auto const qc{glm::dot(rubber.inner, rubber.inner) - radius * radius};
	auto const s{std::clamp((-qb + std::sqrt(std::max(qb * qb - 4.0 * qa * qc, 0.0))) / (2.0 * qa), 0.0, 1.0)};
	auto const rest{rubber.inner + run * s};
	auto const turn{std::remainder(std::atan2(flat.y, flat.x) - std::atan2(rest.y, rest.x), 2.0 * std::numbers::pi)};
	if (auto const band{rubber.halfwidth / std::max(radius, 1e-3)}; (turn < -band) || (turn > rubber.angle + band))
		return -1e9;
	return std::clamp(turn, 0.0, rubber.angle);
}

// whether the place flat is near enough the rubber of a blade kept parallel at the turn of the arm at (radians): the turns past
// the ends of the sweep are worked out poorly where the blade goes nearly along itself (the arm across the way it parks), a place
// there is in the sweep when it is near enough the rubber at that end
inline bool NearParallelRubber(Shape const &rubber, glm::dvec2 const &flat, double const at)
{
	auto const run{rubber.outer - rubber.inner};
	auto const cosine{std::cos(at)};
	auto const sine{std::sin(at)};
	auto const shift{glm::dvec2{rubber.reach.x * cosine - rubber.reach.y * sine, rubber.reach.x * sine + rubber.reach.y * cosine} - rubber.reach};
	auto const from{flat - shift - rubber.inner};
	auto const along{std::clamp(glm::dot(from, run) / glm::dot(run, run), 0.0, 1.0)};
	return glm::length(from - run * along) <= rubber.halfwidth * 1.5;
}

// the same as TurnTurned() for a blade kept parallel: the rubber goes round on the circles of the arm, flat = rest + R(turn)
// reach - reach, with rest a point of the rubber at rest; of two turns the first one the blade comes to
inline double TurnParallel(Shape const &rubber, glm::dvec2 const &flat)
{
	auto const run{rubber.outer - rubber.inner};
	auto const length{glm::length(run)};
	auto const armlength{glm::length(rubber.reach)};
	// R(turn) reach = c - s run, |c - s run| = |reach|
	auto const c{flat + rubber.reach - rubber.inner};
	auto const qa{glm::dot(run, run)};
	auto const qb{-2.0 * glm::dot(c, run)};
	auto const qc{glm::dot(c, c) - armlength * armlength};
	auto const delta{qb * qb - 4.0 * qa * qc};
	auto const margin{rubber.halfwidth / std::max(length, 1e-3)};
	auto best{-1e9};
	for (double const sign : {-1.0, 1.0})
	{
		if (delta < 0.0)
			break;
		auto const s{(-qb + sign * std::sqrt(delta)) / (2.0 * qa)};
		if ((s < -margin) || (s > 1.0 + margin))
			continue;
		auto const v{c - run * s};
		auto const turn{std::atan2(rubber.reach.x * v.y - rubber.reach.y * v.x, glm::dot(rubber.reach, v))};
		if (((turn < 0.0) && (false == NearParallelRubber(rubber, flat, 0.0))) || ((turn > rubber.angle) && (false == NearParallelRubber(rubber, flat, rubber.angle))))
			continue;
		auto const clamped{std::clamp(turn, 0.0, rubber.angle)};
		if ((best < -1e8) || (clamped < best))
			best = clamped;
	}
	if (best < -1e8)
	{
		// no turn found (the end of the sweep where the blade goes along itself): the rubber at either end
		if (NearParallelRubber(rubber, flat, 0.0))
			return 0.0;
		if (NearParallelRubber(rubber, flat, rubber.angle))
			return rubber.angle;
	}
	return best;
}

// the mask of the rubber at point (model space) seen along direction (a unit vector, from the eye through the point; the axis of
// the arm for the glass as it is, without the eye): 0 where the rubber doesn't go, else the place of the blade when it went
// over it, 0.004 .. 1 as the masks of the textures hold it
// beyond: the rubber is there only past the point along direction (seen from the eye: the glass between the eye and the blade),
// not behind it
inline double Mask(Shape const &rubber, glm::dvec3 const &point, glm::dvec3 const &direction, bool const beyond = false)
{
	if (false == rubber.valid)
		return 0.0;
	auto const towards{glm::dot(direction, rubber.axis)};
	if (std::abs(towards) < 1e-4)
		return 0.0;
	auto const plane{rubber.pivot + rubber.axis * rubber.depth};
	auto const along{glm::dot(plane - point, rubber.axis) / towards};
	// a few centimetres the other way: a glass of the cab a little outside the blade of the model
	if (beyond && (along < -0.05))
		return 0.0;
	auto const hit{point + direction * along};
	auto const local{hit - rubber.pivot};
	glm::dvec2 const flat{glm::dot(local, rubber.e1), glm::dot(local, rubber.e2)};
	auto const turn{rubber.parallel ? TurnParallel(rubber, flat) : TurnTurned(rubber, flat)};
	if (turn < -1e8)
		return 0.0;
	return std::max(PlaceOfTurn(turn / rubber.angle), 0.004);
}

// the glass a rubber wipes: the glass the rubber falls on first when thrown straight along the axis of its arm (the glasses
// facing that way, under 60 degrees from it; others, the side glasses, are never wiped by it). a place of the glasses belongs
// to the rubber when the glass there faces the axis and lies about as far along it as that glass (the nearest along it of the
// places the rubber covers when thrown straight; within claimDepth of it, for a glass curved under the blade): the glass of the
// other end of a cab with wipers at both ends lies a metre or more further
struct Claim
{
	bool any{false};
	double nearest{0.0}; // how far along the axis from the plane of the sweep the glass the rubber falls on lies, metres
};
inline constexpr double claimDepth{0.15};

// how far along the axis of the arm from the plane of the sweep a point lies, metres
inline double FromSweep(Shape const &rubber, glm::dvec3 const &point)
{
	return glm::dot(point - (rubber.pivot + rubber.axis * rubber.depth), rubber.axis);
}

// whether a glass with the given unit normal faces the axis of the arm (under 60 degrees from it)
inline bool Facing(Shape const &rubber, glm::dvec3 const &normal)
{
	return std::abs(glm::dot(normal, rubber.axis)) >= 0.5;
}

// a place of a glass to claim: where it lies, the unit normal of the glass there, and whether it is inside a triangle of the glass
struct GlassPoint
{
	glm::dvec3 point{0.0};
	glm::dvec3 normal{0.0};
	bool inside{false};
};

template <typename Points> Claim ClaimOf(Shape const &rubber, Points const &points)
{
	Claim result;
	if (false == rubber.valid)
		return result;
	for (auto const &item : points)
	{
		auto const place{static_cast<GlassPoint>(item)};
		if ((false == place.inside) || (false == Facing(rubber, place.normal)) || (Mask(rubber, place.point, rubber.axis) <= 0.0))
			continue;
		if (auto const away{FromSweep(rubber, place.point)}; (false == result.any) || (std::abs(away) < std::abs(result.nearest)))
			result.nearest = away;
		result.any = true;
	}
	return result;
}

inline bool Claims(Claim const &claim, Shape const &rubber, glm::dvec3 const &point, glm::dvec3 const &normal)
{
	return claim.any && Facing(rubber, normal) && (std::abs(FromSweep(rubber, point) - claim.nearest) <= claimDepth);
}

// the rubber of wiper wiper of the vehicle, as its model has it at rest (not valid without one)
Shape Of(TDynamicObject const &vehicle, int wiper);

// the materials of the manager of the renderer, by their handles
using MaterialAccess = std::function<opengl_material *(std::size_t)>;

// the shader of a material by its handle, null without one
using ShaderAccess = std::function<gfx::shader_program const *(std::size_t)>;

// a material the triangles of a model are drawn with, and the shader it had when looked at. A change of the weather fills a
// material anew in place (opengl_material::update()) with the shader of the new weather, or gives a submodel another material,
// so a glass may gain a mask of the wipers, lose it, or have it in another unit. One submodel is kept for each material: a
// change given only to another submodel of the same material isn't seen (nothing in the game does that to a cab)
struct MaterialLook
{
	int const *slot{nullptr}; // the material of a submodel drawn with it (TSubModel::m_material)
	std::size_t material{0};
	gfx::shader_program const *shader{nullptr};
};

namespace detail
{
template <typename Submodel> void lookAt(Submodel *submodel, ShaderAccess const &shaderOf, std::vector<MaterialLook> &looks)
{
	for (; submodel != nullptr; submodel = submodel->NextGet())
	{
		lookAt(submodel->ChildGet(), shaderOf, looks);
		if ((submodel->m_material <= 0) || (submodel->eType != GL_TRIANGLES))
			continue;
		auto const material{static_cast<std::size_t>(submodel->m_material)};
		if (std::ranges::none_of(looks, [material](MaterialLook const &known) { return known.material == material; }))
			looks.emplace_back(&submodel->m_material, material, shaderOf(material));
	}
}
} // namespace detail

// the materials of the triangles under root, one entry a material, with their shaders now (TSubModel, a template so that this
// header needs no model)
template <typename Submodel> std::vector<MaterialLook> LookAt(Submodel *root, ShaderAccess const &shaderOf)
{
	std::vector<MaterialLook> looks;
	if (shaderOf)
		detail::lookAt(root, shaderOf, looks);
	return looks;
}

// whether a submodel of looks is now drawn with another material, or its material has another shader
inline bool LooksChanged(std::vector<MaterialLook> const &looks, ShaderAccess const &shaderOf)
{
	return shaderOf && std::ranges::any_of(looks, [&shaderOf](MaterialLook const &look) {
		auto const material{static_cast<std::size_t>(*look.slot)};
		return (material != look.material) || (shaderOf(material) != look.shader);
	});
}

// the eye the masks of the rubbers of vehicle are seen from: the place of the driver in its cab (TTrain::pMechOffset, model space;
// it moves only when the driver moves in the cab), false when the camera isn't in its cab
bool DriverEye(TDynamicObject const &vehicle, glm::dvec3 &eye);

// the masks of the wipers of the glasses of the cab of the train worked out from the rubbers, seen from the place of the driver in
// the cab: once when the cab is taken, again when the driver moves in it (the keys moving the camera in the cab), into textures of
// their own which the materials of the glasses read in place of their textures of the mask (wipermask) while the cab is the
// train's. for every material of the cab with a mask of the wipers (the rain, the insects, the snow) whose channels which follow
// a wiper all have the rubber of its blade; the others keep their textures. worked out on a thread of its own, so moving in the
// cab doesn't stop the frames
class Masks
{
  public:
	static constexpr int size{1024}; // the texels of a mask across and down
	static constexpr std::size_t keptCabs{2}; // the cabs whose masks are kept (both cabs of a vehicle)
	static constexpr double restartAfter{0.25}; // seconds at least from one start of the work on a mask of a cab to the next
	// a texel of a mask on the glass and the place in the model it shows
	struct Place
	{
		std::uint32_t texel{0};
		glm::vec3 point{0.f};
		glm::vec3 normal{0.f}; // the unit normal of the glass there
		bool inside{false}; // inside a triangle of the glass, not a texel past its edge
		explicit operator GlassPoint() const { return GlassPoint{glm::dvec3{point}, glm::dvec3{normal}, inside}; }
	};
	// a triangle of a glass: its corners in the space of the model and their uvs
	struct Triangle
	{
		std::array<glm::vec3, 3> positions{};
		std::array<glm::vec2, 3> uvs{};
	};
	// what the thread of a mask of a cab gives back
	struct Work
	{
		std::vector<std::vector<std::uint8_t>> pixels; // the masks of the glasses, RGBA, the bottom row first
		std::vector<std::vector<Place>> places; // the places laid for the glasses which had none
	};

	Masks() = default;
	~Masks();
	Masks(Masks const &) = delete;
	Masks &operator=(Masks const &) = delete;

	void SetHost(MaterialAccess host)
	{
		materialAccess = std::move(host);
	}
	// once a frame, before the passes: vehicle the vehicle of the train whose cab is seen from inside (null: none). The masks of
	// the last cabs seen stay worked out while the cab isn't seen (the outside view): back in the same cab of the same vehicle the
	// mask is there at once, worked out again only when the driver moved in the cab or the wipers changed. true when the masks
	// the materials of the glasses read changed: a mask worked out came in, or the materials got the textures of the masks or
	// theirs back (gfx::windscreen_water bakes them again then)
	bool Update(TDynamicObject const *vehicle);
	// the textures of the masks given back to the materials, the glasses forgotten
	void Release();

  private:
	struct Glass
	{
		std::size_t material{0}; // the material of the glass
		std::size_t unit{0}; // the unit of the texture of the mask
		std::size_t original{0}; // the texture of the mask of the material
		std::size_t texture{0}; // the mask worked out
		std::vector<Place> places; // the texels on the glass, laid on the thread of the first mask from triangles
		std::vector<Triangle> triangles; // the triangles of the glass, until its places are laid
	};
	// the masks of one cab of a vehicle
	struct CabMasks
	{
		TDynamicObject const *vehicle{nullptr};
		TModel3d const *model{nullptr}; // the model of the cab
		std::size_t slot{0}; // which of the kept cabs it is, for the names of its textures (0 .. keptCabs - 1)
		std::vector<MaterialLook> looks; // the materials of the model and their shaders the glasses were found with
		std::vector<Glass> glasses;
		std::array<Shape, 4> rubbers{};
		std::array<int, 4> channels{-1, -1, -1, -1};
		glm::dvec3 eye{0.0};
		bool eyeseen{false};
		bool pending{false}; // the eye or the channels changed while a mask was being worked out
		std::chrono::steady_clock::time_point started{}; // when the work on the last mask started
		bool ready{false}; // the textures of the masks hold a mask worked out
		bool shown{false}; // the textures of the masks are given to the materials of the glasses
		std::future<Work> job;
		std::jthread worker; // works the masks out; declared after the glasses it reads, so it is joined before they go
	};

	// the rubbers of the wipers the channels follow, and the glasses when every channel which follows a wiper has the rubber of
	// its blade, its masks started then; otherwise the glasses forgotten. true when a material got its texture back
	bool prepare(CabMasks &cab, TDynamicObject const &vehicle, std::array<int, 4> const &channels) const;
	// the shaders of the materials of the renderer
	ShaderAccess shaders() const;
	// the glasses of the cab: the materials of cab.looks with a mask of the wipers
	void build(CabMasks &cab, TDynamicObject const &vehicle) const;
	// the materials of the cab looked at again and its glasses found again, prepared; true when the materials had the masks
	bool rebuild(CabMasks &cab, TDynamicObject const &vehicle) const;
	void start(CabMasks &cab, TDynamicObject const &vehicle) const;
	// the textures of the masks of the cab given to the materials of its glasses; true when a material got another texture
	bool show(CabMasks &cab) const;
	// the textures the materials had given back to them; true when a material got another texture
	bool hide(CabMasks &cab) const;
	// a mask finished: into the textures of the cab; true when one came in
	static bool collect(CabMasks &cab);
	void forget(CabMasks &cab) const;
	// a new kept cab for the cab model of vehicle, the oldest forgotten to make room, prepared
	CabMasks &add(TDynamicObject const &vehicle, TModel3d const *model);
	// the steps of Update(): the finished masks of the kept cabs into their textures; true when one came in for the cab seen
	bool collectHeld() const;
	// no cab is seen any more; true when a material of the one seen got its texture back
	bool hideSeen();
	// the cab of vehicle seen again where it's kept, the cabs of the other vehicles forgotten; false when it isn't kept
	bool recall(TDynamicObject const &vehicle, TModel3d const *model);
	// the cab seen after a change of its materials or of the wipers its channels follow; true when a material got another texture
	bool refresh(CabMasks &seen, TDynamicObject const &vehicle) const;

	MaterialAccess materialAccess;
	std::vector<std::unique_ptr<CabMasks>> cabs; // the kept cabs, the one seen last at the end
	CabMasks *seenCab{nullptr}; // the cab seen from inside now
};

} // namespace gfx::wiper_rubber
