/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/common/snowwakefield.h"

#include <algorithm>
#include <bit>
#include <cmath>
#include <format>
#include <numbers>

#include <glm/gtc/matrix_transform.hpp>

#include "world/worldgeometry.h"

namespace gfx
{

namespace
{

// texels the camera may get from the middle of the map before the map is laid around it again
int constexpr DRIFT_TEXELS{24};
// and metres in height
double constexpr DRIFT_HEIGHT{48.0};
// m the camera may get from the anchor of the map space on a curved body: the local axes there turn from the camera's by 0.16 mrad
double constexpr ANCHOR_REACH{1000.0};
// the least radius of a slice in the map, texels: a narrower one would come and go between the texels
float constexpr LEAST_RADIUS{1.6f};
// the sum of the weights of the slices over a texel from which the haze is as thick there as the slices are: where they lie
// one after another along a track it is well above this, so the haze is even over the track and fades out to its sides and at
// its ends, however far apart the slices happen to be
float constexpr FULL_WEIGHT{1.f};
// share of the side of the map the haze fades out over at its edge, and how much it billows
float constexpr EDGE_SHARE{0.06f};
float constexpr BILLOWS{0.55f};
// the sight of the main view (SnowWakeField::Sight). m around the camera the haze is worked in whatever the direction: the
// cloud the camera is in or next to
double constexpr SIGHT_NEAR{30.0};
// the length along the ground of the unit vector of the view under which the view counts as looking straight down or up
double constexpr SIGHT_STEEP{0.2};
// rad added to either side of what the view takes in: the haze just out of the view is there when the view turns to it within
// a frame, and the fog volume blends its cells with those beside them
double constexpr SIGHT_MARGIN{10.0 * std::numbers::pi / 180.0};
// a map made for a sight serves one this little off it, m of its range and rad of its direction and width
double constexpr SIGHT_RANGE_STEP{2.0};
double constexpr SIGHT_TURN_STEP{0.5 * std::numbers::pi / 180.0};

// a float as a half: without the rounding, the subnormals (zero) and the infinities (the largest) the values of the map never need
std::uint16_t halfOf(float const Value)
{
	auto const bits{std::bit_cast<std::uint32_t>(Value)};
	auto const sign{static_cast<std::uint16_t>((bits >> 16U) & 0x8000U)};
	auto const exponent{static_cast<int>((bits >> 23U) & 0xffU) - 112};
	if (exponent <= 0)
	{
		return sign;
	}
	if (exponent >= 31)
	{
		return static_cast<std::uint16_t>(sign | 0x7bffU);
	}
	return static_cast<std::uint16_t>(sign | (static_cast<std::uint32_t>(exponent) << 10U) | ((bits >> 13U) & 0x3ffU));
}

// the texels of a row a slice reaches, the first and one past the last
struct Span
{
	int first;
	int last;
};

// whether a cloud reaches a map Reach m across from Corner
bool reaches(snow_wake::Cloud const &Of, glm::dvec3 const &Corner, double const Reach)
{
	auto const x{Of.centre.x - Corner.x};
	auto const z{Of.centre.z - Corner.z};
	return (std::min(x, z) >= -Of.radius) && (std::max(x, z) <= Reach + Of.radius);
}

// the texels of the rows any slice reaches, in the working room of Rasterize(): two to a row
void reachRow(std::vector<int> &Rows, int const Row, Span const &Columns)
{
	auto *reached{Rows.data() + 2 * static_cast<std::size_t>(Row)};
	reached[0] = std::min(reached[0], Columns.first);
	reached[1] = std::max(reached[1], Columns.last);
}

// what a slice adds to the sums of a row of the map
struct Splat
{
	float u; // the middle of the slice, texels
	float v;
	float radius; // texels
	float density;
	float top;
	float base;
};

void splatRow(Splat const &Item, int const Row, Span const &Columns, int const Side, std::vector<float> &Sums)
{
	auto const dv{static_cast<float>(Row) + 0.5f - Item.v};
	auto const scale{1.f / (Item.radius * Item.radius)};
	auto *sums{Sums.data() + 4 * (static_cast<std::size_t>(Row) * Side + Columns.first)};
	for (auto column = Columns.first; column < Columns.last; ++column, sums += 4)
	{
		auto const du{static_cast<float>(column) + 0.5f - Item.u};
		auto const share{1.f - (du * du + dv * dv) * scale};
		if (share <= 0.f)
		{
			continue;
		}
		auto const weight{share * share};
		sums[0] += weight;
		sums[1] += weight * Item.density;
		sums[2] += weight * Item.top;
		sums[3] += weight * Item.base;
	}
}

} // namespace

SnowWakeField::Layout SnowWakeField::LayoutOf(int const Level)
{
	// 768 m across either way: the haze of a train is seen from afar, and a coarse texel is enough for what is a few metres wide
	// and smooth
	if (Level >= snow_wake::LEVEL_MAX)
	{
		return {512, 1.5f};
	}
	if (Level == snow_wake::LEVEL_MEDIUM)
	{
		return {256, 3.f};
	}
	return {};
}

void SnowWakeField::Rectangle::Include(Rectangle const &Other)
{
	if (Other.Empty())
	{
		return;
	}
	if (Empty())
	{
		*this = Other;
		return;
	}
	x0 = std::min(x0, Other.x0);
	y0 = std::min(y0, Other.y0);
	x1 = std::max(x1, Other.x1);
	y1 = std::max(y1, Other.y1);
}

SnowWakeField::Rectangle SnowWakeField::Rasterize(std::vector<snow_wake::Cloud> const &Clouds, Placement const &Place, WorkRoom &Room, std::vector<float> &Texels)
{
	auto const side{Place.map.side};
	Rectangle result;
	if ((side <= 0) || (Place.map.texel <= 0.f))
	{
		return result;
	}
	auto const count{4 * static_cast<std::size_t>(side) * side};
	// the sums are left zero by the call before
	auto &sums{Room.sums};
	sums.resize(count, 0.f);
	Texels.resize(count, 0.f);
	// the texels of each row any slice reaches: none yet
	auto &rows{Room.rows};
	rows.resize(2 * static_cast<std::size_t>(side));
	for (auto row = 0; row < side; ++row)
	{
		rows[2 * static_cast<std::size_t>(row)] = side;
		rows[2 * static_cast<std::size_t>(row) + 1] = 0;
	}
	for (auto const &cloud : Clouds)
	{
		if (cloud.density <= 0.f)
		{
			continue;
		}
		Splat item;
		item.u = static_cast<float>((cloud.centre.x - Place.corner.x) / Place.map.texel);
		item.v = static_cast<float>((cloud.centre.z - Place.corner.z) / Place.map.texel);
		item.radius = std::max(cloud.radius / Place.map.texel, LEAST_RADIUS);
		item.density = cloud.density;
		item.top = cloud.top;
		item.base = static_cast<float>(cloud.centre.y - Place.corner.y);
		Span const columns{std::max(static_cast<int>(std::floor(item.u - item.radius)), 0), std::min(static_cast<int>(std::ceil(item.u + item.radius)), side)};
		auto const firstrow{std::max(static_cast<int>(std::floor(item.v - item.radius)), 0)};
		auto const lastrow{std::min(static_cast<int>(std::ceil(item.v + item.radius)), side)};
		if ((columns.first >= columns.last) || (firstrow >= lastrow))
		{
			continue;
		}
		for (auto row = firstrow; row < lastrow; ++row)
		{
			splatRow(item, row, columns, side, sums);
			reachRow(rows, row, columns);
		}
		result.Include(Rectangle{columns.first, firstrow, columns.last, lastrow});
	}
	// the sums into what the fog reads, and back to zero for the next call
	for (auto row = result.y0; row < result.y1; ++row)
	{
		auto const first{4 * (static_cast<std::size_t>(row) * side + result.x0)};
		std::fill_n(Texels.begin() + static_cast<std::ptrdiff_t>(first), 4 * static_cast<std::size_t>(result.x1 - result.x0), 0.f);
		auto const reached{Span{rows[2 * static_cast<std::size_t>(row)], rows[2 * static_cast<std::size_t>(row) + 1]}};
		for (auto column = reached.first; column < reached.last; ++column)
		{
			auto const texel{4 * (static_cast<std::size_t>(row) * side + column)};
			if (auto const weight{sums[texel]}; weight > 1e-4f)
			{
				// the heights weighted by the coverage, see the class
				auto const cover{std::min(weight / FULL_WEIGHT, 1.f)};
				Texels[texel] = sums[texel + 1] / weight * cover;
				Texels[texel + 1] = sums[texel + 2] / weight * cover;
				Texels[texel + 2] = sums[texel + 3] / weight * cover;
				Texels[texel + 3] = cover;
			}
			std::fill_n(sums.begin() + static_cast<std::ptrdiff_t>(texel), 4, 0.f);
		}
	}
	return result;
}

void SnowWakeField::place(glm::dvec3 const &Camera)
{
	auto const texel{static_cast<double>(m_layout.texel)};
	auto const half{0.5 * texel * m_layout.side};
	// on whole texels, so the haze doesn't crawl over them as the map follows the camera
	m_place.corner = glm::dvec3{std::floor((Camera.x - half) / texel) * texel, std::floor(Camera.y), std::floor((Camera.z - half) / texel) * texel};
	m_place.map = m_layout;
	m_placed = true;
}

void SnowWakeField::Clear()
{
	m_active = false;
	m_versioned = false;
}

void SnowWakeField::layOut(int const Level)
{
	auto const wanted{LayoutOf(Level)};
	if ((wanted.side == m_layout.side) && (wanted.texel == m_layout.texel) && m_allocated)
	{
		return;
	}
	if (m_allocated)
	{
		gpuRelease();
	}
	m_layout = wanted;
	m_allocated = (wanted.side > 0) && gpuAllocate(wanted.side);
	m_placed = false;
	m_versioned = false;
	m_active = false;
	m_held = Rectangle{};
	m_drawn = 0;
}

bool SnowWakeField::strayed(glm::dvec3 const &Camera) const
{
	if (false == m_placed)
	{
		return true;
	}
	auto const texel{static_cast<double>(m_layout.texel)};
	auto const half{0.5 * texel * m_layout.side};
	auto const aside{std::max(std::abs(Camera.x - (m_place.corner.x + half)), std::abs(Camera.z - (m_place.corner.z + half)))};
	return (aside > DRIFT_TEXELS * texel) || (std::abs(Camera.y - m_place.corner.y) > DRIFT_HEIGHT);
}

bool SnowWakeField::Sight::Sees(glm::dvec2 const &Offset, double const Radius) const
{
	auto const distance{glm::length(Offset)};
	if (distance - Radius > range)
	{
		return false;
	}
	if (everywhere || (distance <= Radius + SIGHT_NEAR))
	{
		return true;
	}
	// the angle from the middle of the view to the centre of the circle, less the half of the angle the circle takes up
	auto const aside{std::acos(std::clamp(glm::dot(Offset, forward) / distance, -1.0, 1.0))};
	return aside - std::asin(std::min(Radius / distance, 1.0)) <= halfAngle;
}

bool SnowWakeField::Sight::Near(Sight const &Other) const
{
	if (everywhere != Other.everywhere)
	{
		return false;
	}
	// two endless ranges are the same one
	if ((range != Other.range) && (false == (std::abs(range - Other.range) <= SIGHT_RANGE_STEP)))
	{
		return false;
	}
	return everywhere || ((std::abs(halfAngle - Other.halfAngle) <= SIGHT_TURN_STEP) && (glm::dot(forward, Other.forward) >= std::cos(SIGHT_TURN_STEP)));
}

SnowWakeField::Sight SnowWakeField::SightOf(glm::dmat3 const &Rotation, double const Tanwidth, double const Tanheight, double const Range)
{
	Sight result;
	result.range = Range;
	// the axes of the eye along those of the world are the rows of the rotation
	auto const axes{glm::transpose(Rotation)};
	auto const ahead{-axes[2]};
	glm::dvec2 const flat{ahead.x, ahead.z};
	auto const length{glm::length(flat)};
	if (false == (length > SIGHT_STEEP))
	{
		return result;
	}
	auto const forward{flat / length};
	// the corners of the view reach the furthest aside along the ground. one which points back or straight down or up: the
	// view takes in the ground all around
	auto widest{0.0};
	for (auto const corner : {glm::dvec2{-1.0, -1.0}, glm::dvec2{1.0, -1.0}, glm::dvec2{-1.0, 1.0}, glm::dvec2{1.0, 1.0}})
	{
		auto const ray{ahead + axes[0] * (corner.x * Tanwidth) + axes[1] * (corner.y * Tanheight)};
		glm::dvec2 const rayflat{ray.x, ray.z};
		auto const along{glm::dot(rayflat, forward)};
		auto const raylength{glm::length(rayflat)};
		if (false == ((along > 0.0) && (raylength > 0.0)))
		{
			return result;
		}
		widest = std::max(widest, std::acos(std::clamp(along / raylength, -1.0, 1.0)));
	}
	result.halfAngle = widest + SIGHT_MARGIN;
	result.forward = forward;
	result.everywhere = (result.halfAngle >= std::numbers::pi);
	return result;
}

double SnowWakeField::ReachOf(int const Level)
{
	auto const layout{LayoutOf(Level)};
	return 0.5 * std::numbers::sqrt2 * static_cast<double>(layout.texel) * layout.side;
}

glm::mat4 SnowWakeField::ClearBoxOf(glm::dmat4 const &Vehicle, glm::dvec3 const &Size)
{
	// the vehicle stands on the origin of its model, along z, up to its height
	glm::dvec3 const centre{0.0, 0.5 * Size.y, 0.0};
	auto const halfsize{glm::max(0.5 * glm::dvec3{Size.x, Size.y, Size.z}, glm::dvec3{0.1})};
	auto const tobox{glm::scale(glm::dmat4{1.0}, 1.0 / halfsize) * glm::translate(glm::dmat4{1.0}, -centre)};
	return glm::mat4{tobox * glm::inverse(Vehicle)};
}

void SnowWakeField::gather(snow_wake::Haze const &From, glm::dvec3 const &Camera)
{
	m_clouds.clear();
	auto const reach{static_cast<double>(m_layout.texel) * m_layout.side};
	// what the filtering of the map spreads a cloud by
	auto const spread{2.0 * static_cast<double>(m_layout.texel)};
	for (auto const &slice : From.Slices())
	{
		auto cloud{From.State(slice)};
		cloud.centre = toMap(cloud.centre);
		// nothing left of it, or wide enough to be left out for the ones beside it
		if ((cloud.density <= 0.f) || (cloud.thinned && ((slice.serial & 1U) != 0U)))
		{
			continue;
		}
		if (false == reaches(cloud, m_place.corner, reach))
		{
			continue;
		}
		// out of the main view, or further than the fog lets one see
		if (false == m_sight.Sees(glm::dvec2{cloud.centre.x - Camera.x, cloud.centre.z - Camera.z}, static_cast<double>(cloud.radius) + spread))
		{
			continue;
		}
		m_clouds.push_back(cloud);
	}
	m_drawn = m_clouds.size();
}

void SnowWakeField::give(Rectangle const &Filled)
{
	// where the haze is, and where it was and is no more
	auto given{m_held};
	given.Include(Filled);
	auto const width{given.x1 - given.x0};
	auto const height{given.y1 - given.y0};
	m_halves.assign(4 * static_cast<std::size_t>(width) * height, 0);
	auto const values{4 * static_cast<std::size_t>(Filled.x1 - Filled.x0)};
	for (auto row = Filled.y0; row < Filled.y1; ++row)
	{
		auto const *source{m_texels.data() + 4 * (static_cast<std::size_t>(row) * m_layout.side + Filled.x0)};
		auto *target{m_halves.data() + 4 * (static_cast<std::size_t>(row - given.y0) * width + (Filled.x0 - given.x0))};
		std::transform(source, source + values, target, halfOf);
	}
	gpuUpload(given.x0, given.y0, width, height, m_halves.data());
	m_held = Filled;
	m_active = (false == Filled.Empty());
}

void SnowWakeField::Update(snow_wake::Haze const &From, glm::dvec3 const &Camera, int const Level, Sight const &By)
{
	layOut(Level);
	if (false == m_allocated)
	{
		return;
	}
	anchor(Camera);
	auto const camera{toMap(Camera)};
	auto const moved{strayed(camera)};
	if ((false == moved) && m_versioned && (m_version == From.Version()) && m_sight.Near(By))
	{
		return;
	}
	m_version = From.Version();
	m_versioned = true;
	m_sight = By;
	if (moved)
	{
		// the map is laid around the camera again. what the gpu holds outside the rectangle of the haze is zero, so the rectangle
		// it held and the one filled now cover all that was or is there: give() clears the one and fills the other
		place(camera);
	}
	gather(From, camera);
	if (m_clouds.empty() && m_held.Empty())
	{
		m_active = false;
		return;
	}
	give(Rasterize(m_clouds, m_place, m_room, m_texels));
}

glm::vec4 SnowWakeField::Origin(glm::dvec3 const &Camera) const
{
	if ((false == m_active) || (false == m_placed))
	{
		return glm::vec4{0.f};
	}
	auto const half{0.5 * static_cast<double>(m_layout.texel) * m_layout.side};
	auto const camera{toMap(Camera)};
	return glm::vec4{static_cast<float>(m_place.corner.x + half - camera.x), static_cast<float>(m_place.corner.z + half - camera.z), static_cast<float>(m_place.corner.y - camera.y), 1.f};
}

void SnowWakeField::anchor(glm::dvec3 const &Camera)
{
	auto const &body{world_geometry::current_body()};
	if ((body.curved() == m_curved) && ((false == m_curved) || (glm::length(Camera - m_anchor) <= ANCHOR_REACH)))
	{
		return;
	}
	m_curved = body.curved();
	m_anchor = (m_curved ? Camera : glm::dvec3{0.0});
	m_frame = world_geometry::local_frame(body, m_anchor);
	// laid out anew in the new space
	m_placed = false;
}

glm::dvec3 SnowWakeField::toMap(glm::dvec3 const &World) const
{
	return (m_curved ? m_frame * (World - m_anchor) : World);
}

glm::vec4 SnowWakeField::Params() const
{
	if ((false == m_active) || (m_layout.side <= 0))
	{
		return glm::vec4{0.f};
	}
	return glm::vec4{1.f / (m_layout.texel * static_cast<float>(m_layout.side)), static_cast<float>(m_layout.side), EDGE_SHARE, BILLOWS};
}

std::string SnowWakeField::Info() const
{
	if (false == m_allocated)
	{
		return {};
	}
	return std::format("snow wake: {} slices in a map of {} x {} texels of {} m, {} x {} of it given to the gpu", m_drawn, m_layout.side, m_layout.side, m_layout.texel, m_held.x1 - m_held.x0,
	                   m_held.y1 - m_held.y0);
}

} // namespace gfx
