/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/editormode.h"
#include "application/editormodelineside.h"
#include "application/editormodeshared.h"
#include "application/editoruilayer.h"
#include "application/editorprojection.h"
#include "editor/editorFormat.hpp"
#include "editor/editorGeometry.hpp"
#include "editor/editorHectometrePosts.hpp"
#include "editor/editorIncludeInfo.hpp"
#include "editor/editorKilometrage.hpp"
#include "editor/editorTrackTrace.hpp"

#include "scene/scene.h"
#include "scene/scenelayers.h"
#include "simulation/simulation.h"
#include "utilities/Logs.h"
#include "utilities/utilities.h"
#include "world/Track.h"

#include "imgui/imgui.h"
#include "utilities/translation.h"
#include <algorithm>
#include <cctype>
#include <cmath>

namespace
{

using geometry::bezier;
using geometry::plan_distance;
using geometry::heading_of;
using geometry::plan_of;

double const kSampleStep{2.0}; // m between the samples of the line
double const kLineCorridor{15.0}; // m from the axis, posts farther away belong to another line
double const kOverlayRange{3000.0};
float const kFoulingPick{12.0f}; // px from a point of the fouling overlay a click takes it
double const kFoulingTrace{250.0}; // m from the start of a switch the tracks are followed for
double const kRailHeight{0.18}; // m from the points of a track to the heads of its rails
int const kRailCategory{1};
std::array const kHektoStyles{"nowy", "stary", "zgnity"};
std::array const kFoulingModels{"ip/pkp/w17.inc", "ip/pkp/w17_new.inc", "ip/pkp/w17_old.inc", "ip/pkp/w17_dwuteo.inc"};

std::string number(double const Value, int const Decimals)
{
	auto text{format("%.*f", Decimals, Value)};
	if (text == "-0" || text.find_first_not_of("-0.") == std::string::npos)
		text.erase(0, text.front() == '-' ? 1 : 0);
	return text;
}

// index of the sample at or before the chainage
std::size_t sample_index(std::vector<editor_track::route_sample> const &Samples, double const Chainage)
{
	auto const found{std::ranges::upper_bound(Samples, Chainage, std::less{}, &editor_track::route_sample::chainage)};
	return found == Samples.begin() ? 0 : std::min<std::size_t>(std::distance(Samples.begin(), found) - 1, Samples.size() - 2);
}

glm::dvec2 sampled_direction(std::vector<editor_track::route_sample> const &Samples, double const Chainage)
{
	auto const index{sample_index(Samples, Chainage)};
	auto const &a{Samples[index]};
	auto const &b{Samples[index + 1]};
	auto const span{b.chainage - a.chainage};
	auto const f{span > 1e-9 ? std::clamp((Chainage - a.chainage) / span, 0.0, 1.0) : 0.0};
	auto const direction{a.direction * (1.0 - f) + b.direction * f};
	return glm::length(direction) > 1e-9 ? glm::normalize(direction) : glm::dvec2{0.0, 1.0};
}

// chainage of the point of the line nearest to the point, and how far from the line it is
double project(std::vector<editor_track::route_sample> const &Samples, glm::dvec3 const &Point, double &Distance)
{
	Distance = std::numeric_limits<double>::max();
	double chainage{0.0};
	auto const point{plan_of(Point)};
	for (std::size_t i = 1; i < Samples.size(); ++i)
	{
		auto const a{plan_of(Samples[i - 1].position)};
		auto const b{plan_of(Samples[i].position)};
		auto const ab{b - a};
		auto const length2{glm::dot(ab, ab)};
		auto const t{length2 > 1e-12 ? std::clamp(glm::dot(point - a, ab) / length2, 0.0, 1.0) : 0.0};
		auto const distance{glm::length(point - (a + ab * t))};
		if (distance < Distance)
		{
			Distance = distance;
			chainage = Samples[i - 1].chainage + (Samples[i].chainage - Samples[i - 1].chainage) * t;
		}
	}
	return chainage;
}

// the digits after the rotation make the number of the post, the last one the hectometre
bool hectometres_of(std::vector<std::string> const &Values, int &Hectometres)
{
	if (Values.size() < 6)
		return false;
	Hectometres = 0;
	for (std::size_t i = 5; i < Values.size(); ++i)
	{
		double digit;
		if (false == numeric(Values[i], digit) || digit < 0.0 || digit > 9.0)
			return false;
		Hectometres = Hectometres * 10 + static_cast<int>(digit);
	}
	return true;
}

std::string hekto_file(int const Hectometres, int const Style)
{
	auto style{Style};
	if (style > 2)
	{
		auto const pick{LocalRandom(0.0, 1.0)};
		if (pick < 0.6)
			style = 0;
		else if (pick < 0.9)
			style = 1;
		else
			style = 2;
	}
	auto const size{[Hectometres] {
		if (Hectometres < 100)
			return "1";
		return Hectometres < 1000 ? "10" : "100";
	}()};
	return std::string{"przytorowe/slupek_hekto_"} + kHektoStyles[style] + "_" + size + ".inc";
}

std::vector<std::string> hekto_digits(int const Hectometres)
{
	return {std::to_string((Hectometres / 1000) % 10), std::to_string((Hectometres / 100) % 10), std::to_string((Hectometres / 10) % 10), std::to_string(Hectometres % 10)};
}

std::string km_text(int const Hectometres)
{
	return format("%d.%d", Hectometres / 10, Hectometres % 10);
}

void draw_label(ImDrawList *Draw, ImVec2 const At, ImU32 const Colour, std::string const &Text)
{
	auto const size{ImGui::CalcTextSize(Text.c_str())};
	Draw->AddRectFilled(ImVec2(At.x + 8.0f, At.y - 8.0f), ImVec2(At.x + 14.0f + size.x, At.y - 6.0f + size.y), IM_COL32(0, 0, 0, 150), 3.0f);
	Draw->AddText(ImVec2(At.x + 11.0f, At.y - 7.0f), Colour, Text.c_str());
}

template <typename Tool>
void drawFoundPosts(Tool const &tool, screen_projection const &projection, ImDrawList *drawlist, glm::dvec3 const &camera)
{
	for (auto const &post : tool.found)
	{
		if ((false == post.wrong && false == post.duplicate) || glm::distance(post.post.location, camera) > kOverlayRange)
			continue;
		ImVec2 screen;
		if (false == projection.project(post.post.location, screen))
			continue;
		auto const colour{post.duplicate ? IM_COL32(255, 160, 40, 235) : IM_COL32(255, 70, 60, 235)};
		drawlist->AddCircle(screen, 9.0f, colour, 16, 2.5f);
		draw_label(drawlist, screen, colour, post.duplicate ? format(STR_C("km %s duplicate"), km_text(post.hectometres).c_str()) : format(STR_C("km %s, %.1f m from its place"), km_text(post.hectometres).c_str(), post.distance));
		if (post.duplicate)
			continue;
		for (auto const &target : tool.posts)
			if (target.hectometres == post.hectometres)
				projection.line(drawlist, post.post.location, target.position, IM_COL32(255, 70, 60, 160), 1.5f);
	}
}

template <typename Tool>
void drawPosts(Tool const &tool, screen_projection const &projection, ImDrawList *drawlist, glm::dvec3 const &camera)
{
	for (auto const &post : tool.posts)
	{
		if (glm::distance(post.position, camera) > kOverlayRange)
			continue;
		ImVec2 screen;
		if (false == projection.project(post.position, screen))
			continue;
		bool const standing{post.standing >= 0 && false == tool.found[post.standing].wrong};
		auto const colour{standing ? IM_COL32(180, 180, 180, 200) : IM_COL32(90, 255, 120, 235)};
		drawlist->AddCircleFilled(screen, 4.0f, colour);
		draw_label(drawlist, screen, colour, km_text(post.hectometres));
	}
}

template <typename Tool>
void logHektoList(Tool const &tool)
{
	std::string list;
	for (auto const &post : tool.posts)
		list += format(" %d@%.0f", post.hectometres, post.chainage);
	WriteLog("SELFTEST hekto posts:" + list);
}

template <typename Tool>
void logHektoPosts(Tool const &tool)
{
	for (std::size_t i = 0; i < tool.posts.size() && i < 4; ++i)
	{
		auto const &post{tool.posts[i]};
		double lateral;
		glm::dvec3 const axis{editor_track::sampled_position(tool.samples, post.chainage)};
		auto const direction{editor_track::sampled_position(tool.samples, post.chainage + 1.0) - axis};
		glm::dvec2 const offset{post.position.x - axis.x, post.position.z - axis.z};
		lateral = glm::length(offset);
		auto const right{(direction.x * offset.y - direction.z * offset.x) * post.growth >= 0.0};
		WriteLog(format("SELFTEST hekto post %d.%d at %.1f m, %.2f m from the axis, %s of the growing kilometrage, at %.1f %.1f %.1f", post.hectometres / 10, post.hectometres % 10, post.chainage, lateral, right ? "right" : "left", post.position.x, post.position.y,
		                post.position.z));
	}
}

// the first fouling point without a marker, -1 where all have one
template <typename Tool>
int firstUnmarked(Tool const &tool)
{
	for (int index = 0; index < static_cast<int>(tool.points.size()); ++index)
		if (tool.points[index].standing < 0)
			return index;
	return -1;
}

template <typename Tool>
void logFoulingWrong(Tool const &tool)
{
	int shown{0};
	for (auto const &found : tool.found)
	{
		if (false == found.wrong)
			continue;
		if (shown == 5)
			break;
		++shown;
		WriteLog(format("SELFTEST fouling: %s %.2f m off, %+.3f m high", found.marker.file.c_str(), found.error, found.height_error));
	}
}

// the side of the line the posts stand on: alternately, left or right
int sideOfPosts(std::string_view const Side)
{
	if (Side == "alt")
		return 0;
	return Side == "left" ? -1 : 1;
}

} // namespace

std::vector<editor_mode::standing_template> editor_mode::standing_templates(std::function<bool(std::string const &)> const &Accept) const
{
	std::vector<standing_template> result;
	for (scene::instance_handle handle = 1; handle <= scene::Layers.instance_count(); ++handle)
	{
		if (false == scene::Layers.tracked(handle))
			continue;
		auto const &included{scene::Layers.instance(handle)};
		if (included.removed || included.dead || included.file == nullptr)
			continue;
		auto const file{editor_includes::normalized(*included.file)};
		if (false == Accept(file) || included.context.rotation != glm::vec3{0.f} || included.context.scale != glm::vec3{1.f})
			continue;
		std::string target;
		std::vector<std::string> values;
		if (false == editor_includes::parse_directive(scene::Layers.directive(handle), target, values) || values.size() < 5)
			continue;
		glm::dvec3 location;
		double yaw;
		if (false == numeric(values[1], location.x) || false == numeric(values[2], location.y) || false == numeric(values[3], location.z) || false == numeric(values[4], yaw))
			continue;
		standing_template standing;
		standing.instance = handle;
		standing.file = file;
		standing.location = included.context.offset + location;
		standing.yaw = yaw;
		standing.values = std::move(values);
		result.push_back(std::move(standing));
	}
	return result;
}

namespace
{

// the search for the layer which takes the part made by the editor: one step of it per member, the steps in the order of the file
struct output_layer_search
{
	std::string const &Part;
	std::string stem;
	std::string reason;
	// the first line of the files made here, which tells them from the files of the scenery named alike
	std::string header;

	explicit output_layer_search(std::string const &Part_) : Part(Part_)
	{
		stem = scene::Layers.layer(scene::layer_handle{1}).name;
		if (auto const slash{stem.find_last_of("/\\")}; slash != std::string::npos)
			stem.erase(0, slash + 1);
		if (auto const dot{stem.rfind('.')}; dot != std::string::npos)
			stem.erase(dot);
		stem.erase(0, stem.find_first_not_of('$'));
		if (stem.empty())
			stem = "scenery";
		header = "// scenery layer created in the editor for its " + Part + " part";
	}

	bool take(scene::layer_handle const Layer)
	{
		if (Layer == null_handle || false == scene::Layers.accepts(Layer, &reason))
			return false;
		scene::Layers.visible(Layer, true);
		scene::Layers.locked(Layer, false);
		return true;
	}

	bool headed(std::string const &Name) const
	{
		std::ifstream input{Global.asCurrentSceneryPath + Name, std::ios_base::binary};
		std::string first;
		std::getline(input, first);
		if (false == first.empty() && first.back() == '\r')
			first.pop_back();
		return first == header;
	}

	// the layer included which the test takes, by its name in lower case and its name as given, if it can take more. returns:
	// null_handle if none
	template <typename Test> scene::layer_handle included(Test const &Named)
	{
		for (std::size_t index = 1; index <= scene::Layers.size(); ++index)
			if (auto const &existing{scene::Layers.layer(static_cast<scene::layer_handle>(index))}; false == existing.dead && false == existing.removed && Named(ToLower(existing.name), existing.name))
				if (auto const layer{scene::Layers.resolve(static_cast<scene::layer_handle>(index))}; take(layer))
					return layer;
		return null_handle;
	}

	std::string name_of(int const Attempt) const { return ToLower(stem + "_" + Part + (Attempt > 1 ? std::to_string(Attempt) : std::string{}) + ".scm"); }

	scene::layer_handle by_name()
	{
		for (int attempt = 1; attempt <= 9; ++attempt)
			if (auto const layer{included([this, attempt](std::string_view const Name, std::string const &) { return Name == name_of(attempt); })}; layer != null_handle)
				return layer;
		return null_handle;
	}

	// the one made here for the scenery saved under another name before, the file it was copied from: what the part made stays
	// in one file. a file of the scenery of a name alike, without the first line written here, is left as it is
	scene::layer_handle by_copy()
	{
		auto const part{"_" + ToLower(Part)};
		return included([this, &part](std::string_view const Name, std::string const &Given) {
			if (false == Name.ends_with(".scm"))
				return false;
			auto base{Name.substr(0, Name.size() - 4)};
			if (false == base.empty() && std::isdigit(static_cast<unsigned char>(base.back())))
				base.remove_suffix(1);
			return base.size() > part.size() && base.ends_with(part) && headed(Given);
		});
	}

	static bool known(std::string_view const Name)
	{
		for (std::size_t index = 1; index <= scene::Layers.size(); ++index)
			if (auto const &existing{scene::Layers.layer(static_cast<scene::layer_handle>(index))}; false == existing.dead && false == existing.removed && ToLower(existing.name) == Name)
				return true;
		return false;
	}

	// a file of that name the scenery doesn't include, or one which can't take more, gives way to the next number
	scene::layer_handle created()
	{
		for (int attempt = 1; attempt <= 9; ++attempt)
		{
			auto const name{name_of(attempt)};
			if (known(name))
				continue;
			if (auto const layer{scene::Layers.create(name, scene::layer_handle{1}, reason, false, header)}; take(layer))
				return layer;
		}
		return null_handle;
	}
};

} // namespace

scene::layer_handle editor_mode::output_layer(std::string const &Part)
{
	if (scene::Layers.empty())
		return null_handle;
	output_layer_search search{Part};
	if (auto const layer{search.by_name()}; layer != null_handle)
		return layer;
	if (auto const layer{search.by_copy()}; layer != null_handle)
		return layer;
	if (auto const layer{search.created()}; layer != null_handle)
		return layer;
	WriteLog("Editor: no layer for " + Part + ", the active one takes it: " + search.reason, logtype::generic);
	return null_handle;
}

std::size_t editor_mode::place_templates(std::vector<template_item> const &Items, std::string &Error, scene::layer_handle const Layer)
{
	drives_changed();
	if (Items.empty())
		return 0;
	if (scene::Layers.empty())
	{
		Error = STR_C("Templates can be placed only in a scenery opened for editing (-edit)");
		return 0;
	}
	auto const layer{scene::Layers.resolve(Layer != null_handle ? Layer : scene::Layers.active())};
	if (std::string reason; false == scene::Layers.accepts(layer, &reason))
	{
		Error = STR_C("The active layer can't take them: ") + (reason.empty() ? std::string{STR_C("there's no active layer")} : reason);
		return 0;
	}
	auto const context{scene::Layers.layer(layer).context_insert()};
	if (context.rotation != glm::vec3{0.f} || context.scale != glm::vec3{1.f})
	{
		Error = STR_C("The file of the active layer would receive them with a rotation or a scale in effect, pick another layer");
		return 0;
	}
	EditorSnapshot snap;
	for (auto const &item : Items)
	{
		auto const local{context.to_local(item.location)};
		std::string directive;
		if (item.described)
		{
			include_info info;
			if (false == editor_includes::load(item.file, info, Error))
				continue;
			directive = editor_includes::directive(item.file, info, editor_includes::parameter_count(item.file), local, static_cast<float>(item.yaw), {.track = item.track, .tilt = item.tilt, .values = item.values});
		}
		else
		{
			auto const name{item.values.find("name")};
			std::vector values{name != item.values.end() ? name->second : std::string{"none"}, number(local.x, 3), number(local.y, 3), number(local.z, 3), number(item.yaw, 2)};
			values.insert(values.end(), item.rest.begin(), item.rest.end());
			directive = editor_includes::compose_directive(item.file, values);
		}
		auto const instance{scene::Layers.place(layer, item.file, directive)};
		if (instance == 0)
			continue;
		simulation::State.preview_include(directive, context, layer, instance);
		snap.instances.push_back(instance);
	}
	if (snap.instances.empty())
	{
		Error = STR_C("The active layer can't take them");
		return 0;
	}
	auto const count{snap.instances.size()};
	snap.node_name = Items.front().file;
	trim_history();
	m_history.push_back(std::move(snap));
	g_redo.clear();
	return count;
}

std::size_t editor_mode::move_templates(std::vector<std::pair<standing_template, template_item>> const &Moves)
{
	EditorSnapshot snap;
	for (auto const &[standing, item] : Moves)
	{
		if (false == scene::Layers.tracked(standing.instance) || false == scene::Layers.removable(standing.instance))
			continue;
		auto const &included{scene::Layers.instance(standing.instance)};
		auto values{standing.values};
		auto const local{item.location - included.context.offset};
		values[1] = number(local.x, 3);
		values[2] = number(local.y, 3);
		values[3] = number(local.z, 3);
		values[4] = number(item.yaw, 2);
		auto before{scene::Layers.directive(standing.instance)};
		set_include_directive(standing.instance, editor_includes::compose_directive(*included.file, values));
		snap.directives.emplace_back(standing.instance, std::move(before));
	}
	if (snap.directives.empty())
		return 0;
	auto const count{snap.directives.size()};
	snap.node_name = Moves.front().first.file;
	trim_history();
	m_history.push_back(std::move(snap));
	g_redo.clear();
	return count;
}

std::size_t editor_mode::remove_templates(std::vector<scene::instance_handle> const &Instances)
{
	drives_changed();
	EditorSnapshot snap;
	for (auto const instance : Instances)
	{
		if (false == scene::Layers.tracked(instance) || false == scene::Layers.removable(instance))
			continue;
		scene::Layers.removed(instance, true);
		snap.instances.push_back(instance);
	}
	if (snap.instances.empty())
		return 0;
	auto const count{snap.instances.size()};
	trim_history();
	m_history.push_back(std::move(snap));
	g_redo.clear();
	select_include(0);
	return count;
}

void hekto_tool::start(TTrack &Track, glm::dvec3 const &Point)
{
	auto &tool{m_hekto};
	tool.track = &Track;
	tool.point = Point;
	tool.km_read = false;
	tool.dirty = true;
	m_tab.expand = true;
	tool.status.clear();
}

void hekto_tool::hekto_read_kilometrage()
{
	auto &tool{m_hekto};
	auto const &found{tool.found};
	if (found.empty())
		return;
	if (found.size() == 1)
	{
		// one post doesn't tell the way the kilometrage grows: it's taken to grow along the longer part of the line past the post
		auto const length{tool.samples.empty() ? 0.0 : tool.samples.back().chainage};
		tool.growth = found.front().chainage > 0.5 * length ? -1 : 1;
		tool.km = found.front().hectometres / 10.0 + tool.growth * (tool.origin - found.front().chainage) / 1000.0;
		tool.status = format(STR_C("Kilometrage read from the post %s, check which way it grows"), km_text(found.front().hectometres).c_str());
		return;
	}
	// a straight line through the numbers of the posts against where they stand
	double sc{0.0};
	double sk{0.0};
	double scc{0.0};
	double sck{0.0};
	for (auto const &post : found)
	{
		auto const km{post.hectometres / 10.0};
		sc += post.chainage;
		sk += km;
		scc += post.chainage * post.chainage;
		sck += post.chainage * km;
	}
	auto const n{static_cast<double>(found.size())};
	auto const denominator{n * scc - sc * sc};
	if (std::abs(denominator) < 1e-9)
		return;
	auto const slope{(n * sck - sc * sk) / denominator};
	auto const intercept{(sk - slope * sc) / n};
	if (std::abs(std::abs(slope) * 1000.0 - 1.0) > 0.2)
	{
		tool.status = format(STR_C("The numbers of the %zu posts along the line don't go by 100 m, the kilometrage wasn't read from them"), found.size());
		return;
	}
	tool.growth = slope > 0.0 ? 1 : -1;
	tool.km = std::round((intercept + slope * tool.origin) * 1000.0) / 1000.0;
	tool.status = format(STR_C("Kilometrage read from %zu posts standing along the line"), found.size());
}

// the hectometre posts standing along the line, with the number they carry
void hekto_tool::hekto_collect_found(double const Length)
{
	auto &tool{m_hekto};
	double distance;
	for (auto const &standing : m_templates.standing_templates([](std::string_view const File) { return File.find("hekto") != std::string_view::npos; }))
	{
		hekto_found post;
		post.post = standing;
		if (false == hectometres_of(standing.values, post.hectometres))
			continue;
		post.chainage = project(tool.samples, standing.location, distance);
		if (distance > kLineCorridor || post.chainage <= 0.0 || post.chainage >= Length)
			continue;
		tool.found.push_back(post);
	}
}

// the place of a post of the line: beside the axis, alternately to the right and to the left
void hekto_tool::hekto_place_post(hekto_post &Post)
{
	auto &tool{m_hekto};
	auto const axis{editor_track::sampled_position(tool.samples, Post.chainage)};
	auto const growing{sampled_direction(tool.samples, Post.chainage) * static_cast<double>(Post.growth)};
	glm::dvec2 const left{-growing.y, growing.x};
	// alternately: the even hectometres on the right, the odd ones on the left of the growing kilometrage
	auto const evenSide{Post.hectometres % 2 == 0 ? 1 : -1};
	auto const side{tool.side != 0 ? tool.side : evenSide};
	auto const planar{plan_of(axis) + left * (side * tool.offset)};
	Post.position = m_ground.placement_on_ground({planar.x, axis.y, planar.y});
	Post.yaw = std::fmod(heading_of(growing) + tool.turn, 360.0);
	tool.posts.push_back(Post);
}

// the posts by the kilometrage of the line: its hectometres, the jumps in it too
void hekto_tool::hekto_posts_by_axis(kilometrage::axis const &Axis, double const Length)
{
	auto &tool{m_hekto};
	double distance;
	if (double km{0.0}; kilometrage::km_at(tool.line, tool.point, km))
		tool.km = std::round(km * 1000.0) / 1000.0;
	tool.growth = kilometrage::growth_at(tool.line, tool.point, sampled_direction(tool.samples, tool.origin)) < 0 ? -1 : 1;
	for (auto const &hectometre : kilometrage::hectometres(Axis))
	{
		hekto_post post;
		post.hectometres = hectometre.number;
		post.chainage = project(tool.samples, hectometre.at, distance);
		if (distance > kLineCorridor || post.chainage <= 0.0 || post.chainage >= Length || hectometre.number < 0 || tool.posts.size() >= 5000)
			continue;
		post.growth = glm::dot(hectometre.rising, sampled_direction(tool.samples, post.chainage)) < 0.0 ? -1 : 1;
		hekto_place_post(post);
	}
	std::ranges::sort(tool.posts, [](hekto_post const &A, hekto_post const &B) { return A.chainage < B.chainage; });
}

// the posts by the kilometrage given here: a post at each hectometre along the line
void hekto_tool::hekto_posts_by_km(double const Length)
{
	auto const &tool{m_hekto};
	auto const km_at = [&](double const Chainage) { return tool.km + tool.growth * (Chainage - tool.origin) / 1000.0; };
	auto const low{std::max(0, static_cast<int>(std::ceil(std::min(km_at(0.0), km_at(Length)) * 10.0 - 1e-6)))};
	auto const high{static_cast<int>(std::floor(std::max(km_at(0.0), km_at(Length)) * 10.0 + 1e-6))};
	for (int hectometres = low; hectometres <= high && tool.posts.size() < 5000; ++hectometres)
	{
		hekto_post post;
		post.hectometres = hectometres;
		post.chainage = tool.origin + tool.growth * (hectometres / 10.0 - tool.km) * 1000.0;
		post.growth = tool.growth;
		if (post.chainage < 0.0 || post.chainage > Length)
			continue;
		hekto_place_post(post);
	}
}

// each post standing goes with the place of its number nearest to it; of the posts going with a place the one nearest to it
// stands for it, the others are duplicates. it stands wrong when it's farther from the place than allowed: along the line,
// across it, or on the other side
void hekto_tool::hekto_match_found()
{
	auto &tool{m_hekto};
	for (auto &found : tool.found)
	{
		found.outside = true;
		found.place = -1;
		for (int i = 0; i < static_cast<int>(tool.posts.size()); ++i)
		{
			auto const &post{tool.posts[i]};
			if (post.hectometres != found.hectometres)
				continue;
			auto const innerDistance{plan_distance(found.post.location, post.position)};
			if (found.place < 0 || innerDistance < found.distance)
			{
				found.outside = false;
				found.place = i;
				found.distance = innerDistance;
				found.expected = post.chainage;
				found.error = found.chainage - post.chainage;
			}
		}
	}
	for (int i = 0; i < static_cast<int>(tool.found.size()); ++i)
	{
		auto const &found{tool.found[i]};
		if (found.place < 0)
			continue;
		auto &post{tool.posts[found.place]};
		if (post.standing < 0 || found.distance < tool.found[post.standing].distance)
			post.standing = i;
	}
	for (int i = 0; i < static_cast<int>(tool.found.size()); ++i)
	{
		auto &found{tool.found[i]};
		found.duplicate = found.place >= 0 && tool.posts[found.place].standing != i;
		found.wrong = found.place >= 0 && false == found.duplicate && found.distance > tool.tolerance;
	}
}

void hekto_tool::hekto_update()
{
	auto &tool{m_hekto};
	if (false == tool.dirty && tool.history == m_history.history_revision())
		return;
	tool.dirty = false;
	tool.history = m_history.history_revision();
	tool.posts.clear();
	tool.found.clear();
	tool.error.clear();
	tool.samples.clear();
	if (tool.track == nullptr || tool.track->m_editorremoved)
	{
		tool.track = nullptr;
		return;
	}
	tool.route = editor_track::run_route(*tool.track, tool.reach);
	if (tool.route.spans.empty())
	{
		tool.error = STR_C("No line through this path");
		return;
	}
	tool.samples = editor_track::sample_route(tool.route, kSampleStep);
	if (tool.samples.size() < 2)
	{
		tool.error = STR_C("No line through this path");
		return;
	}
	double distance;
	tool.origin = project(tool.samples, tool.point, distance);
	auto const length{tool.samples.back().chainage};
	hekto_collect_found(length);
	tool.line_set = kilometrage::line_at(tool.point);
	tool.line = tool.own_km ? std::string{} : tool.line_set;
	if (tool.line.empty() && false == tool.km_read)
	{
		tool.km_read = true;
		hekto_read_kilometrage();
	}
	if (auto const *axis{tool.line.empty() ? nullptr : kilometrage::axis_of(tool.line)}; axis != nullptr)
		hekto_posts_by_axis(*axis, length);
	else
		hekto_posts_by_km(length);
	hekto_match_found();
}

void hekto_tool::hekto_remove_duplicates()
{
	auto &tool{m_hekto};
	hekto_update();
	std::vector<scene::instance_handle> instances;
	for (auto const &found : tool.found)
		if (found.duplicate)
			instances.push_back(found.post.instance);
	auto const removed{m_templates.remove_templates(instances)};
	tool.status = format(STR_P("%zu duplicate hectometre post removed, Ctrl+Z brings it back", "%zu duplicate hectometre posts removed, Ctrl+Z brings them back", static_cast<long long>(removed)), removed);
	WriteLog("Editor: " + tool.status);
	tool.dirty = true;
}

bool hekto_tool::hekto_nearer_other_track(glm::dvec3 const &Point, double const Distance) const
{
	auto const &tool{m_hekto};
	// a few centimetres are left to the two ways of measuring the distance
	auto const *track{kilometrage::track_near(Point, Distance - 0.05)};
	if (track == nullptr || std::ranges::find(tool.route.spans, track, &editor_track::route_span::track) != tool.route.spans.end())
		return false;
	// the kilometrage set for the line knows its second track too
	auto const *axis{tool.line_set.empty() ? nullptr : kilometrage::axis_of(tool.line_set)};
	return axis == nullptr || std::ranges::find(axis->paths, track, &std::pair<TTrack const *, int>::first) == axis->paths.end();
}

void hekto_tool::hekto_remove()
{
	auto &tool{m_hekto};
	hekto_update();
	if (tool.samples.size() < 2)
		return;
	auto const length{tool.samples.back().chainage};
	std::vector<scene::instance_handle> instances;
	std::vector<hectometre_posts::StandingPost> standing;
	for (auto &include : m_templates.standing_templates([](std::string_view const File) { return hectometre_posts::IsPostFile(File); }))
	{
		hectometre_posts::StandingPost post;
		if (false == hectometres_of(include.values, post.number))
			continue;
		double distance;
		auto const chainage{project(tool.samples, include.location, distance)};
		if (distance > std::max(kLineCorridor, tool.offset + 1.0))
			continue;
		post.file = std::move(include.file);
		post.at = plan_of(include.location);
		post.besideLine = distance <= kLineCorridor && chainage > 0.0 && chainage < length;
		post.nearerOtherTrack = hekto_nearer_other_track(include.location, distance);
		standing.push_back(std::move(post));
		instances.push_back(include.instance);
	}
	std::vector<hectometre_posts::Place> places;
	for (auto const &post : tool.posts)
		places.emplace_back(post.hectometres, plan_of(post.position));
	std::vector<scene::instance_handle> chosen;
	for (auto const index : hectometre_posts::PostsOfLine(standing, places))
		chosen.push_back(instances[index]);
	if (chosen.empty())
	{
		tool.status = STR("No hectometre posts of this line to remove");
		return;
	}
	auto const removed{m_templates.remove_templates(chosen)};
	tool.status = removed > 0 ? format(STR_P("%zu hectometre post removed, Ctrl+Z brings it back", "%zu hectometre posts removed, Ctrl+Z brings them back", static_cast<long long>(removed)), removed) : STR("The hectometre posts can't be removed: their layer is locked or its file can't be written");
	WriteLog("Editor: " + tool.status, logtype::generic);
	tool.dirty = true;
}

void hekto_tool::hekto_place()
{
	auto &tool{m_hekto};
	hekto_update();
	std::vector<template_item> items;
	for (auto const &post : tool.posts)
	{
		if (post.standing >= 0)
			continue;
		template_item item;
		item.file = hekto_file(post.hectometres, tool.style);
		item.location = post.position;
		item.yaw = post.yaw;
		item.rest = hekto_digits(post.hectometres);
		items.push_back(std::move(item));
	}
	std::string error;
	auto const layer{static_cast<scene::layer_handle>(items.empty() ? null_handle : m_templates.output_layer("hektometry"))};
	auto const placed{m_templates.place_templates(items, error, layer)};
	tool.status = placed > 0 ? format(STR_P("%zu hectometre post placed, Ctrl+Z takes it back", "%zu hectometre posts placed, Ctrl+Z takes them back", static_cast<long long>(placed)), placed) : error;
	if (placed > 0 && layer != null_handle)
		tool.status += format(STR_C(" (layer \"%s\")"), scene::Layers.layer(layer).name.c_str());
	if (placed > 0)
		m_guide.first_step_done(editor_first_step::posts);
	WriteLog("Editor: " + tool.status, logtype::generic);
	tool.dirty = true;
}

void hekto_tool::hekto_fix()
{
	auto &tool{m_hekto};
	hekto_update();
	std::vector<std::pair<standing_template, template_item>> moves;
	for (auto const &post : tool.posts)
	{
		if (post.standing < 0 || false == tool.found[post.standing].wrong)
			continue;
		template_item item;
		item.location = post.position;
		item.yaw = post.yaw;
		moves.emplace_back(tool.found[post.standing].post, item);
	}
	auto const moved{m_templates.move_templates(moves)};
	tool.status = format(STR_P("%zu hectometre post moved to its place, Ctrl+Z takes it back", "%zu hectometre posts moved to their places, Ctrl+Z takes it back", static_cast<long long>(moved)), moved);
	WriteLog("Editor: " + tool.status, logtype::generic);
	tool.dirty = true;
}

// the posts standing wrong or twice: the button moving the wrong ones, each one in a list flying the camera there
void hekto_tool::render_hekto_wrong(std::ptrdiff_t const Wrong, std::ptrdiff_t const Duplicates)
{
	auto const &tool{m_hekto};
	if (Wrong > 0 || Duplicates > 0)
	{
		if (Wrong > 0)
		{
			if (Duplicates > 0)
				ImGui::SameLine();
			if (ImGui::Button(format(STR_P("Move %d wrong post to its place", "Move %d wrong posts to their places", static_cast<long long>(Wrong)), static_cast<int>(Wrong)).c_str()))
				hekto_fix();
			item_tooltip("Moves each post standing farther from its place than the tolerance onto its place");
		}
		ImGui::BeginChild("##hektowrong", ImVec2(0.0f, static_cast<float>(std::min(6, static_cast<int>(Wrong + Duplicates))) * ImGui::GetTextLineHeightWithSpacing() + 6.0f), true);
		for (auto const &post : tool.found)
		{
			if (false == post.wrong && false == post.duplicate)
				continue;
			if (auto const label{post.duplicate ? format(STR_C("km %s duplicate##%u"), km_text(post.hectometres).c_str(), post.post.instance) : format(STR_C("km %s stands %.1f m from its place##%u"), km_text(post.hectometres).c_str(), post.distance, post.post.instance)}; ImGui::Selectable(label.c_str()))
			{
				m_view.fly_to(post.post.location, glm::normalize(glm::dvec3{-1.0, -0.8, -1.0}), 20.0);
			}
			item_tooltip("Flies the camera to this post");
		}
		ImGui::EndChild();
	}
}


// the report of the check: how many posts are to place, wrong or duplicate, with the buttons mending them and the list of the wrong ones
void hekto_tool::render_hekto_report()
{
	auto &tool{m_hekto};
	auto const missing{std::ranges::count_if(tool.posts, [](hekto_post const &Post) { return Post.standing < 0; })};
	auto const wrong{std::ranges::count_if(tool.found, [](hekto_found const &Post) { return Post.wrong; })};
	auto const duplicates{std::ranges::count_if(tool.found, [](hekto_found const &Post) { return Post.duplicate; })};
	ImGui::Text(STR_C("To place: %d"), static_cast<int>(missing));
	if (ImGui::IsItemHovered())
		ImGui::SetTooltip(STR_C("Line %.0f m, km %s - %s. Standing: %zu, %d of them wrong"), tool.samples.empty() ? 0.0 : tool.samples.back().chainage, tool.posts.empty() ? "-" : km_text(std::min(tool.posts.front().hectometres, tool.posts.back().hectometres)).c_str(),
		                  tool.posts.empty() ? "-" : km_text(std::max(tool.posts.front().hectometres, tool.posts.back().hectometres)).c_str(), tool.found.size(), static_cast<int>(wrong));
	if (missing > 0)
	{
		if (main_button(format(STR_P("Place %d post", "Place %d posts", static_cast<long long>(missing)), static_cast<int>(missing)).c_str(), ImVec2(-1.0f, tall_button_height())))
			hekto_place();
		item_tooltip("Places a hectometre post at each hectometre of the line that has none standing by its place");
	}
	if (duplicates > 0)
	{
		if (ImGui::Button(format(STR_P("Remove %d duplicate post", "Remove %d duplicate posts", static_cast<long long>(duplicates)), static_cast<int>(duplicates)).c_str()))
			hekto_remove_duplicates();
		if (ImGui::IsItemHovered())
			ImGui::SetTooltip("%s", STR_C("Posts with a number another post nearer to its place already has"));
	}
	if (false == tool.found.empty())
	{
		if (ImGui::Button(STR_C("Remove the posts of this line")))
			hekto_remove();
		item_tooltip("Removes the hectometre posts along this line, as far each way as they are checked: those standing where this tool puts "
		             "them with the settings above, and the others with no other track nearer to them, also those not placed with this tool. "
		             "The posts of other lines stay. One step of undo");
	}
	render_hekto_wrong(wrong, duplicates);
	if (false == tool.status.empty())
		ImGui::TextWrapped("%s", tool.status.c_str());
}


// the look of the posts, how they are turned, how far from the axis they stand and how far along the line they are checked
void hekto_tool::render_hekto_more()
{
	auto &tool{m_hekto};
	auto const changed = [&](bool const Changed) {
		if (Changed)
			tool.dirty = true;
	};
	ImGui::TextDisabled("%s", STR_C("Look"));
	segmented("hektostyle", tool.style, {{0, STR_C("new"), "The models of new posts: przytorowe/slupek_hekto_nowy_*.inc"}, {1, STR_C("old"), "The models of old posts: przytorowe/slupek_hekto_stary_*.inc"}, {2, STR_C("rotten"), "The models of rotten posts: przytorowe/slupek_hekto_zgnity_*.inc"}, {3, STR_C("mixed"), "New, old and rotten ones at random, mostly new"}});
	ImGui::TextDisabled("%s", STR_C("Turned by (deg)"));
	if (segmented("hektoturn", tool.turn, {{0, "0", "No extra turn: the posts turned along the line, to the way the km grow"}, {90, "90", "Each post turned by 90 degrees more"}, {180, "180", "Each post turned round, by 180 degrees more"}, {270, "270", "Each post turned by 270 degrees more"}}))
		tool.dirty = true;
	if (begin_fields("##hektofields", 0.6f))
	{
		field_row("From the axis (m)");
		changed(ImGui::InputDouble("##hektooffset", &tool.offset, 0.0, 0.0, "%.2f"));
		item_tooltip("How far from the axis of the track the posts stand, 1.5 to 30 m");
		field_row("Along the line each way (m)");
		changed(ImGui::InputDouble("##hektoreach", &tool.reach, 0.0, 0.0, "%.0f"));
		item_tooltip("How far along the line from the point the posts are checked and placed, each way, 100 m to 100 km");
		field_row("Tolerance (m)");
		changed(ImGui::InputDouble("##hektotolerance", &tool.tolerance, 0.0, 0.0, "%.1f"));
		item_tooltip("A post standing farther than this from its place counts as wrong");
		ImGui::EndTable();
	}
}


// the km the posts go by: those of the line as the Kilometrage tool sets them, or the one given here
void hekto_tool::render_hekto_km()
{
	auto &tool{m_hekto};
	auto const changed = [&](bool const Changed) {
		if (Changed)
			tool.dirty = true;
	};
	if (false == tool.line.empty())
	{
		ImGui::TextWrapped("%s", format(STR_C("The km of line %s, as the Kilometrage tool sets them, its jumps too"), tool.line.c_str()).c_str());
		ImGui::TextDisabled("%s", format(STR_C("km %s at the point"), kilometrage::text(tool.km).c_str()).c_str());
		if (ImGui::SmallButton(STR_C("Give the km here instead")))
		{
			tool.own_km = true;
			tool.km_read = false;
			tool.dirty = true;
		}
		item_tooltip("The posts go by the km given at the point and the way it grows, without the jumps of the line");
	}
	else
	{
		if (false == tool.line_set.empty() && ImGui::SmallButton(format(STR_C("Follow the km of line %s"), tool.line_set.c_str()).c_str()))
		{
			tool.own_km = false;
			tool.dirty = true;
		}
		if (false == tool.line_set.empty())
			item_tooltip("The posts go by the km of the line as the Kilometrage tool sets them, its jumps too, instead of the km typed here");
		if (tool.line_set.empty())
		{
			// no km of the line yet: the one typed below is of the posts alone
			ImGui::TextWrapped("%s", STR_C("The line has no km set yet: the posts count from the km typed here"));
			if (ImGui::SmallButton(ui::with_key(STR_C("Set the km of the line"), editor_commands::command::tracks_kilometrage)))
				m_guide.open_kilometrage();
			item_tooltip("Set with the Kilometrage tool, the km of the line serves the posts, the stations and the block signals, typed once");
		}
		if (begin_fields("##hektokm", 0.45f))
		{
			field_row("Kilometre at the point (km)");
			changed(ImGui::InputDouble("##hektokilometre", &tool.km, 0.0, 0.0, "%.3f"));
			item_tooltip("The km of the line at the point clicked, in km: the posts count from it");
			ImGui::TableNextRow();
			ImGui::TableSetColumnIndex(1);
			if (ImGui::Button(STR_C("Read from the posts"), ImVec2(-FLT_MIN, 0.0f)))
			{
				tool.km_read = false;
				tool.dirty = true;
			}
			item_tooltip("The km at the point and the way it grows read from the posts standing along the line");
			ImGui::EndTable();
		}
		ImGui::TextDisabled("%s", STR_C("The kilometrage grows"));
		changed(segmented("growth", tool.growth, {{1, STR_C("along the line"), "The km grow one way along the line, as the km of the posts drawn in the view show"}, {-1, STR_C("against it"), "The km grow the other way along the line"}}));
	}
}


void hekto_tool::render_options()
{
	auto &tool{m_hekto};
	auto *selected{m_selection.selected_track()};
	auto const restart{tool.track == nullptr || (selected != nullptr && selected != tool.track && ImGui::SmallButton(STR_C("Along the line of the selected path")))};
	if (tool.track != nullptr && selected != nullptr && selected != tool.track)
		item_tooltip("The posts go along the line through the path selected now, not the one they were checked along");
	if (restart)
	{
		if (selected == nullptr)
		{
			ImGui::TextDisabled("%s", STR_C("Select a path of the line, or RMB on it: Hectometre posts"));
			return;
		}
		start(*selected, bezier{selected->m_paths.front()}.point(0.0));
	}
	auto const changed = [&](bool const Changed) {
		if (Changed)
			tool.dirty = true;
	};
	render_hekto_km();
	ImGui::TextDisabled("%s", STR_C("Side, looking where it grows"));
	changed(segmented("side", tool.side, {{1, STR_C("on the right"), "All the posts on the right of the line, looking the way the km grow"}, {-1, STR_C("on the left"), "All the posts on the left of the line, looking the way the km grow"}, {0, STR_C("alternately"), "The even hectometres on the right, the odd ones on the left"}}));
	auto const more{ImGui::TreeNode(STR_C("More settings"))};
	item_tooltip("The look of the posts, how they are turned, how far from the axis they stand and how far along the line they are checked");
	if (more)
	{
		render_hekto_more();
		ImGui::TreePop();
	}
	tool.offset = std::clamp(tool.offset, 1.5, 30.0);
	tool.reach = std::clamp(tool.reach, 100.0, 100000.0);
	tool.tolerance = std::clamp(tool.tolerance, 0.5, 50.0);
	hekto_update();
	if (false == tool.error.empty())
	{
		ImGui::TextColored(ui_style::Ink(ImVec4(1.0f, 0.5f, 0.3f, 1.0f)), "%s", tool.error.c_str());
		return;
	}
	render_hekto_report();
}

void hekto_tool::draw_overlay() const
{
	auto const &tool{m_hekto};
	if (false == m_tab.open || tool.track == nullptr)
		return;
	screen_projection const projection;
	auto *drawlist{ImGui::GetBackgroundDrawList(ImGui::GetMainViewport())};
	glm::dvec3 const camera{Global.pCamera.Pos};
	drawPosts(tool, projection, drawlist, camera);
	drawFoundPosts(tool, projection, drawlist, camera);
	ImVec2 screen;
	if (projection.project(tool.point, screen))
	{
		drawlist->AddCircle(screen, 7.0f, IM_COL32(90, 200, 255, 235), 16, 2.5f);
		draw_label(drawlist, screen, IM_COL32(90, 200, 255, 235), format("km %.3f", tool.km));
	}
}

// the switches the tool looks at: the selected one, or those around the camera or all of them. false (with the error set) if none can be picked
bool fouling_tool::fouling_switches(TTrack *const Selected, std::vector<TTrack *> &Switches)
{
	if (auto &tool{m_fouling}; tool.scope == 0)
	{
		if (Selected == nullptr || Selected->eType != tt_Switch)
		{
			tool.error = STR_C("Select a switch, or check around the camera");
			return false;
		}
		Switches.push_back(Selected);
	}
	else
	{
		for (auto *track : simulation::Paths.sequence())
			if (track != nullptr && track->eType == tt_Switch && false == track->m_editorremoved && (track->iCategoryFlag & 15) == kRailCategory && track->m_paths.size() >= 2 &&
			    (tool.scope == 2 || glm::distance(track->location(), tool.centre) <= tool.reach))
				Switches.push_back(track);
	}
	return true;
}

void fouling_tool::fouling_points_of(std::vector<TTrack *> const &Switches)
{
	auto &tool{m_fouling};
	for (auto *track : Switches)
	{
		if (track->m_paths.size() < 2 || false == editor_track::is_supported(*track))
			continue;
		track_trace::fouling found;
		if (false == track_trace::fouling_of(*track, tool.spacing, kFoulingTrace, found))
			continue;
		fouling_point point;
		point.track = track;
		auto const middle{(found.branch + found.main) * 0.5};
		// the points of the paths are at the rail foot, the heads of the rails are the height of the rail over them
		point.position = tool.height_mode == 1 ? glm::dvec3{middle.x, 0.5 * (found.branch.y + found.main.y) + kRailHeight + tool.height, middle.z} : m_ground.placement_on_ground({middle.x, std::max(found.branch.y, found.main.y), middle.z});
		point.yaw = std::fmod(heading_of(found.back) + tool.turn, 360.0);
		tool.points.push_back(point);
	}
}

// the index of the fouling point nearest to the place, -1 if none, and how far it is
static int nearest_fouling_point(std::vector<glm::dvec3> const &Positions, glm::dvec3 const &Location, double &Best)
{
	int nearest{-1};
	Best = std::numeric_limits<double>::max();
	for (int i = 0; i < static_cast<int>(Positions.size()); ++i)
	{
		auto const distance{plan_distance(Location, Positions[i])};
		if (distance < Best)
		{
			Best = distance;
			nearest = i;
		}
	}
	return nearest;
}

// markers standing: each goes to the nearest fouling point, the others are left alone
void fouling_tool::fouling_match_markers()
{
	auto &tool{m_fouling};
	auto const markers{m_templates.standing_templates([](std::string_view const File) { return File.find("w17") != std::string_view::npos || File.find("ukres") != std::string_view::npos; })};
	std::vector<glm::dvec3> positions;
	for (auto const &fouling : tool.points)
		positions.push_back(fouling.position);
	for (auto const &marker : markers)
	{
		double best;
		auto const nearest{nearest_fouling_point(positions, marker.location, best)};
		if (nearest < 0 || best > 40.0)
			continue;
		auto &point{tool.points[nearest]};
		if (point.standing >= 0 && tool.found[point.standing].error <= best)
			continue;
		fouling_found found;
		found.marker = marker;
		found.point = nearest;
		found.error = best;
		found.height_error = marker.location.y - point.position.y;
		found.wrong = best > tool.tolerance || (tool.height_mode == 1 && std::abs(found.height_error) > tool.height_tolerance);
		if (point.standing >= 0)
			tool.found[point.standing] = found;
		else
		{
			point.standing = static_cast<int>(tool.found.size());
			tool.found.push_back(found);
		}
	}
}

void fouling_tool::fouling_follow_camera()
{
	auto &tool{m_fouling};
	if (tool.scope != 1)
	{
		tool.flown.reset();
		return;
	}
	glm::dvec3 const camera{Global.pCamera.Pos};
	auto moved{glm::distance(tool.centre, camera)};
	if (tool.flown.has_value())
	{
		// on its way there it only comes nearer
		auto const distance{glm::distance(*tool.flown, camera)};
		tool.nearest = std::min(tool.nearest, distance);
		moved = distance - tool.nearest;
	}
	// others are checked once it has moved a good part of the reach
	if (moved <= 0.1 * tool.reach)
		return;
	tool.flown.reset();
	tool.dirty = true;
}

void fouling_tool::fouling_fly_to(glm::dvec3 const &Place)
{
	auto &tool{m_fouling};
	auto const look{glm::normalize(glm::dvec3{-1.0, -0.8, -1.0})};
	constexpr double away{25.0};
	m_view.fly_to(Place, look, away);
	tool.flown = Place - look * away;
	tool.nearest = glm::distance(*tool.flown, glm::dvec3{Global.pCamera.Pos});
}

void fouling_tool::fouling_update()
{
	auto &tool{m_fouling};
	auto *selected{m_selection.selected_track()};
	if (tool.scope == 0 && selected != tool.selected)
		tool.dirty = true;
	fouling_follow_camera();
	if (false == tool.dirty && tool.history == m_history.history_revision())
		return;
	tool.dirty = false;
	if (false == tool.flown.has_value())
		tool.centre = Global.pCamera.Pos;
	tool.history = m_history.history_revision();
	tool.selected = selected;
	tool.points.clear();
	tool.found.clear();
	tool.error.clear();
	std::vector<TTrack *> switches;
	if (false == fouling_switches(selected, switches))
		return;
	fouling_points_of(switches);
	fouling_match_markers();
	auto const missing{std::ranges::count_if(tool.points, [](fouling_point const &Point) { return Point.standing < 0; })};
	auto const wrong{std::ranges::count_if(tool.found, [](fouling_found const &Found) { return Found.wrong; })};
	tool.status = format(STR_C("%zu switches, %zu fouling points: %d without a marker, %d markers standing wrong"), switches.size(), tool.points.size(), static_cast<int>(missing), static_cast<int>(wrong));
}

void fouling_tool::place(int const Only)
{
	auto &tool{m_fouling};
	fouling_update();
	std::vector<template_item> items;
	for (int i = 0; i < static_cast<int>(tool.points.size()); ++i)
	{
		auto const &point{tool.points[i]};
		if (point.standing >= 0 || (Only >= 0 && i != Only))
			continue;
		template_item item;
		item.file = kFoulingModels[std::clamp(tool.model, 0, 3)];
		item.location = point.position;
		item.yaw = point.yaw;
		if (tool.model != 2)
			item.rest = {"0"};
		items.push_back(std::move(item));
	}
	std::string error;
	auto const placed{m_templates.place_templates(items, error)};
	tool.status = placed > 0 ? format(STR_P("%zu fouling point marker placed, Ctrl+Z takes it back", "%zu fouling point markers placed, Ctrl+Z takes them back", static_cast<long long>(placed)), placed) : error;
	WriteLog("Editor: " + tool.status, logtype::generic);
	tool.dirty = true;
}

void fouling_tool::fix(int const Only)
{
	auto &tool{m_fouling};
	fouling_update();
	std::vector<std::pair<standing_template, template_item>> moves;
	for (int i = 0; i < static_cast<int>(tool.found.size()); ++i)
	{
		auto const &found{tool.found[i]};
		if (false == found.wrong || (Only >= 0 && i != Only))
			continue;
		template_item item;
		auto const &point{tool.points[found.point]};
		if (found.error <= tool.tolerance)
		{
			// in its place, only too high or too low
			item.location = {found.marker.location.x, point.position.y, found.marker.location.z};
			item.yaw = found.marker.yaw;
		}
		else
		{
			item.location = point.position;
			item.yaw = point.yaw;
		}
		moves.emplace_back(found.marker, item);
	}
	auto const moved{m_templates.move_templates(moves)};
	tool.status = format(STR_P("%zu fouling point marker moved to its place, Ctrl+Z takes it back", "%zu fouling point markers moved to their places, Ctrl+Z takes it back", static_cast<long long>(moved)), moved);
	WriteLog("Editor: " + tool.status, logtype::generic);
	tool.dirty = true;
}

std::optional<std::pair<int, bool>> fouling_tool::hit() const
{
	auto const &tool{m_fouling};
	screen_projection const projection;
	auto const &mouse{ImGui::GetIO().MousePos};
	glm::dvec3 const camera{Global.pCamera.Pos};
	std::optional<std::pair<int, bool>> result;
	auto best{kFoulingPick * kFoulingPick};
	auto const consider = [&](glm::dvec3 const &Position, int const Index, bool const Marker) {
		ImVec2 screen;
		if (glm::distance(Position, camera) > kOverlayRange || false == projection.project(Position, screen))
			return;
		auto const distance2{(screen.x - mouse.x) * (screen.x - mouse.x) + (screen.y - mouse.y) * (screen.y - mouse.y)};
		if (distance2 < best)
		{
			best = distance2;
			result = std::make_pair(Index, Marker);
		}
	};
	for (int i = 0; i < static_cast<int>(tool.points.size()); ++i)
		if (tool.points[i].standing < 0)
			consider(tool.points[i].position, i, false);
	for (int i = 0; i < static_cast<int>(tool.found.size()); ++i)
		if (tool.found[i].wrong)
			consider(tool.found[i].marker.location, i, true);
	return result;
}

// the spacing of the axes the markers stand at, the tolerances, the height, the model of the marker and how it is turned
void fouling_tool::render_fouling_more()
{
	auto &tool{m_fouling};
	auto const changed = [&](bool const Changed) {
		if (Changed)
			tool.dirty = true;
	};
	if (begin_fields("##foulingfields", 0.6f))
	{
		if (tool.scope == 1)
		{
			field_row("Around the camera (m)");
			changed(ImGui::InputDouble("##foulingreach", &tool.reach, 0.0, 0.0, "%.0f"));
			item_tooltip("The switches this near the camera are checked, 50 m to 50 km");
		}
		field_row("Spacing of the axes (m)");
		changed(ImGui::InputDouble("##foulingspacing", &tool.spacing, 0.0, 0.0, "%.2f"));
		if (ImGui::IsItemHovered())
			ImGui::SetTooltip("%s\n%s", STR_C("W17 where the axes of the tracks meeting at a switch are the spacing apart,\nhalf way between them"), STR_C("Nominally 3.50 m (Standardy techniczne PLK, tom II, 6.5). Where a track lies there in a curve under 250 m,\nthe widening of the gauge from its radius on the side of the other track is added by itself, of both tracks summed (6.6),\nand the leaning of the cars of a track on its cant towards the other one, taken 3.25 m up (Ie-1, bD)"));
		field_row("Tolerance (m)");
		changed(ImGui::InputDouble("##foulingtolerance", &tool.tolerance, 0.0, 0.0, "%.1f"));
		item_tooltip("A marker standing farther than this from its place counts as wrong");
		ImGui::EndTable();
	}
	changed(segmented("foulingheight", tool.height_mode, {{0, STR_C("On the ground"), "Each marker stands on the ground under its place"}, {1, STR_C("Over the rail heads"), "Each marker stands at the height of the rail heads of the two tracks, raised by the value below"}}));
	if (tool.height_mode == 1 && begin_fields("##foulingheights", 0.6f))
	{
		field_row("by (m)");
		changed(ImGui::InputDouble("##foulingby", &tool.height, 0.0, 0.0, "%.3f"));
		item_tooltip("How much higher than the rail heads the marker stands, in m; below them when less than 0");
		field_row("Height tolerance (m)");
		changed(ImGui::InputDouble("##foulingheighttolerance", &tool.height_tolerance, 0.0, 0.0, "%.3f"));
		item_tooltip("A marker higher or lower than its place by more than this counts as wrong");
		tool.height_tolerance = std::clamp(tool.height_tolerance, 0.005, 1.0);
		ImGui::EndTable();
	}
	ImGui::TextDisabled("%s", STR_C("Marker"));
	segmented("foulingmodel", tool.model,
	          {{0, "w17", "Round post (ip/pkp/w17.inc)"}, {1, "w17_new", "Round post, taller than w17 (ip/pkp/w17_new.inc)"}, {2, "w17_old", "Square post (ip/pkp/w17_old.inc)"}, {3, STR_C("I-beam"), "Post of an HEB I-beam (ip/pkp/w17_dwuteo.inc)"}});
	ImGui::TextDisabled("%s", STR_C("Turned by (deg)"));
	if (segmented("foulingturn", tool.turn, {{0, "0", "No extra turn: the markers turned along the tracks at the switch"}, {90, "90", "Each marker turned by 90 degrees more"}, {180, "180", "Each marker turned round, by 180 degrees more"}, {270, "270", "Each marker turned by 270 degrees more"}}))
		tool.dirty = true;
}


// each marker to place or to mend: a click flies there, the button fixes it alone; in the view a click on its point does the same
void fouling_tool::render_fouling_list(std::ptrdiff_t const Pending)
{
	auto &tool{m_fouling};
	// each one: a click flies there, the button fixes it alone; in the view a click on its point does the same
	ImGui::TextDisabled("%s", STR_C("Click the green or red point in the view: that one only"));
	ImGui::BeginChild("##foulinglist", ImVec2(0.0f, static_cast<float>(std::min(8, static_cast<int>(Pending))) * ImGui::GetFrameHeightWithSpacing() + 6.0f), true);
	for (int i = 0; i < static_cast<int>(tool.points.size()); ++i)
	{
		auto const &point{tool.points[i]};
		if (point.standing >= 0)
			continue;
		ImGui::PushID(i);
		if (ImGui::SmallButton(STR_C("Place")))
			place(i);
		item_tooltip("Places the W17 marker of this fouling point alone");
		ImGui::SameLine();
		if (ImGui::Selectable(format(STR_C("%s: no W17"), point.track->name().c_str()).c_str()))
			fouling_fly_to(point.position);
		item_tooltip("Flies the camera to this fouling point");
		ImGui::PopID();
	}
	for (int i = 0; i < static_cast<int>(tool.found.size()); ++i)
	{
		auto const &found{tool.found[i]};
		if (false == found.wrong)
			continue;
		ImGui::PushID(1000000 + i);
		if (ImGui::SmallButton(STR_C("Fix")))
			fix(i);
		item_tooltip("Moves this marker alone onto its fouling point");
		ImGui::SameLine();
		if (ImGui::Selectable(format(STR_C("%s: W17 %.1f m off, %+.2f m high"), tool.points[found.point].track->name().c_str(), found.error, found.height_error).c_str()))
			fouling_fly_to(found.marker.location);
		item_tooltip("Flies the camera to this marker");
		ImGui::PopID();
	}
	ImGui::EndChild();
}


void fouling_tool::render_options()
{
	auto &tool{m_fouling};
	auto const changed = [&](bool const Changed) {
		if (Changed)
			tool.dirty = true;
	};
	changed(segmented("foulingscope", tool.scope, {{0, STR_C("The selected switch"), "The W17 markers of the switch selected only"}, {1, STR_C("Around the camera"), "The W17 markers of the switches within the distance set in More settings from the camera"}, {2, STR_C("Whole scenery"), "The W17 markers of all the switches of the scenery"}}));
	fouling_update();
	if (false == tool.error.empty())
		ImGui::TextColored(ui_style::Ink(ImVec4(1.0f, 0.8f, 0.3f, 1.0f)), "%s", tool.error.c_str());
	else
	{
		ImGui::TextWrapped("%s", tool.status.c_str());
		auto const missing{std::ranges::count_if(tool.points, [](fouling_point const &Point) { return Point.standing < 0; })};
		auto const wrong{std::ranges::count_if(tool.found, [](fouling_found const &Found) { return Found.wrong; })};
		auto const tall{tall_button_height()};
		if (missing > 0)
		{
			if (main_button(format(STR_P("Place %d marker", "Place %d markers", static_cast<long long>(missing)), static_cast<int>(missing)).c_str(), ImVec2(-1.0f, tall)))
				place();
			item_tooltip("Places a W17 fouling point marker at each fouling point that has none standing by it");
		}
		if (wrong > 0)
		{
			ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.6f, 0.4f, 0.1f, 1.0f));
			ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.7f, 0.48f, 0.15f, 1.0f));
			if (ImGui::Button(format(STR_P("Move %d wrong marker to its place", "Move %d wrong markers to their places", static_cast<long long>(wrong)), static_cast<int>(wrong)).c_str(), ImVec2(-1.0f, tall)))
				fix();
			ImGui::PopStyleColor(2);
			item_tooltip("Moves each marker standing farther from its fouling point than the tolerance onto its place");
		}
		if (missing + wrong > 0)
		{
			render_fouling_list(missing + wrong);
		}
	}
	auto const more{ImGui::TreeNode(STR_C("More settings"))};
	item_tooltip("The spacing of the axes the markers stand at, the tolerances, the height, the model of the marker and how it is turned");
	if (more)
	{
		render_fouling_more();
		ImGui::TreePop();
	}
	tool.reach = std::clamp(tool.reach, 50.0, 50000.0);
	tool.spacing = std::clamp(tool.spacing, 2.0, 10.0);
	tool.tolerance = std::clamp(tool.tolerance, 0.2, 20.0);
}

void fouling_tool::draw_overlay() const
{
	auto const &tool{m_fouling};
	if (false == m_tab.open)
		return;
	screen_projection const projection;
	auto *drawlist{ImGui::GetBackgroundDrawList(ImGui::GetMainViewport())};
	glm::dvec3 const camera{Global.pCamera.Pos};
	for (auto const &point : tool.points)
	{
		if (glm::distance(point.position, camera) > kOverlayRange)
			continue;
		ImVec2 screen;
		if (false == projection.project(point.position, screen))
			continue;
		bool const standing{point.standing >= 0 && false == tool.found[point.standing].wrong};
		auto const colour{standing ? IM_COL32(180, 180, 180, 200) : IM_COL32(90, 255, 120, 235)};
		drawlist->AddCircleFilled(screen, 4.0f, colour);
		draw_label(drawlist, screen, colour, "W17");
	}
	for (auto const &found : tool.found)
	{
		if (false == found.wrong || glm::distance(found.marker.location, camera) > kOverlayRange)
			continue;
		ImVec2 screen;
		if (false == projection.project(found.marker.location, screen))
			continue;
		drawlist->AddCircle(screen, 9.0f, IM_COL32(255, 70, 60, 235), 16, 2.5f);
		draw_label(drawlist, screen, IM_COL32(255, 70, 60, 235), format(STR_C("W17 %.1f m off, %+.2f m high"), found.error, found.height_error));
		projection.line(drawlist, found.marker.location, tool.points[found.point].position, IM_COL32(255, 70, 60, 160), 1.5f);
	}
}

editor_selftest_result hekto_tool::selftest(std::string const &Command, std::istringstream &Words)
{
	if (Command == "hekto")
	{
		auto values{selftest_values(Words)};
		auto *track{simulation::Paths.find(values["track"])};
		if (track == nullptr)
		{
			WriteLog("SELFTEST hekto: no such track");
			return editor_selftest_result::handled;
		}
		start(*track, track->m_paths.front().points[segment_data::point::start]);
		auto &tool{m_hekto};
		if (values.contains("reach"))
			tool.reach = std::stod(values["reach"]);
		tool.own_km = values["own"] == "1";
		tool.dirty = true;
		hekto_update();
		if (values.contains("km"))
		{
			tool.km = std::stod(values["km"]);
			tool.growth = values["growth"] == "-1" ? -1 : 1;
		}
		tool.side = sideOfPosts(values["side"]);
		tool.dirty = true;
		hekto_update();
		auto const missing{std::ranges::count_if(tool.posts, [](hekto_post const &Post) { return Post.standing < 0; })};
		auto const wrong{std::ranges::count_if(tool.found, [](hekto_found const &Post) { return Post.wrong; })};
		auto const duplicates{std::ranges::count_if(tool.found, [](hekto_found const &Post) { return Post.duplicate; })};
		WriteLog(format("SELFTEST hekto: line %s km %.3f growth %d, %zu posts along %.0f m, %d to place, %zu standing, %d wrong, %d duplicate. %s", tool.line.empty() ? "-" : tool.line.c_str(), tool.km, tool.growth, tool.posts.size(), tool.samples.empty() ? 0.0 : tool.samples.back().chainage, static_cast<int>(missing), tool.found.size(),
		                static_cast<int>(wrong), static_cast<int>(duplicates), tool.status.c_str()));
		logHektoPosts(tool);
		if (values["list"] == "1")
		{
			logHektoList(tool);
		}
		if (values["place"] == "1")
		{
			hekto_place();
			WriteLog("SELFTEST hekto: " + tool.status);
		}
		if (values["remove"] == "1")
		{
			hekto_remove();
			WriteLog("SELFTEST hekto: " + tool.status);
		}
		return editor_selftest_result::handled;
	}
	return editor_selftest_result::unhandled;
}

glm::dvec3 fouling_tool::position_of(std::pair<int, bool> const &Hit) const
{
	return Hit.second ? m_fouling.found[Hit.first].marker.location : m_fouling.points[Hit.first].position;
}

void fouling_tool::check_selected_switch()
{
	m_fouling.scope = 0;
	m_fouling.dirty = true;
	m_tab.expand = true;
}

editor_selftest_result fouling_tool::selftest(std::string const &Command, std::istringstream &Words)
{
	if (Command == "fouling")
	{
		auto values{selftest_values(Words)};
		auto &tool{m_fouling};
		if (values["show"] == "1")
		{
			m_view.show_track_tab(editor_track_tab::lineside);
			m_tab.expand = true;
		}
		tool.scope = std::stoi(values.contains("scope") ? values["scope"] : "2");
		tool.height_mode = values["mode"] == "ground" ? 0 : 1;
		tool.height = std::stod(values.contains("height") ? values["height"] : "0");
		tool.dirty = true;
		fouling_update();
		WriteLog("SELFTEST fouling: " + tool.status);
		logFoulingWrong(tool);
		if (values["place"] == "one")
		{
			// the first fouling point without a marker alone, as a click on it in the view
			if (auto const index{firstUnmarked(tool)}; index >= 0)
				place(index);
			tool.dirty = true;
			fouling_update();
			WriteLog("SELFTEST fouling one: " + tool.status);
		}
		if (values["place"] == "1")
		{
			place();
			tool.dirty = true;
			fouling_update();
			WriteLog("SELFTEST fouling after placing: " + tool.status);
		}
		if (values["fix"] == "1")
		{
			fix();
			tool.dirty = true;
			fouling_update();
			WriteLog("SELFTEST fouling after the fix: " + tool.status);
		}
		return editor_selftest_result::handled;
	}
	return editor_selftest_result::unhandled;
}
