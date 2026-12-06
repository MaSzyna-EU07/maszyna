/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/TrackSleepers.h"
#include <filesystem>
#include <format>
#include <iterator>
#include <fstream>
#include <regex>
#include <optional>
#include "application/editormode.h"
#include "editor/editorRecords.hpp"
#include "application/editormodeshared.h"
#include "application/editorgestures.h"
#include "scene/scenenodegroups.h"
#include "application/editoruilayer.h"
#include "physics/vehicle.h"
#include "vehicle/DynObj.h"
#ifndef _WIN32
#include <spawn.h>
#include <unistd.h>
extern char **environ;
#endif
#include "application/editorprojection.h"

#include "application/application.h"
#include "editor/editorGeoreference.hpp"
#include "editor/editorKilometrage.hpp"
#include "editor/editorSettings.hpp"
#include "editor/editorPhotoRules.hpp"
#include "editor/editorModelSets.hpp"
#include "editor/editorTrackPresets.hpp"
#include "editor/editorIncludeInfo.hpp"
#include "editor/editorGroundMesh.hpp"
#include "editor/editorFormat.hpp"
#include "editor/editorCatenaryFile.hpp"
#include "editor/editorAlignmentStore.hpp"
#include "editor/editorSwitchStore.hpp"
#include "world/catenary_scene.h"
#include "editor/editorGeometry.hpp"
#include "editor/editorIcons.hpp"
#include "utilities/translation.h"
#include "utilities/Globals.h"
#include "utilities/glmHelpers.h"
#include "simulation/simulation.h"
#include "simulation/simulationtime.h"
#include "simulation/simulationenvironment.h"
#include "widgets/weatherpanel.h"
#include "simulation/blackboxrecorder.h"
#include "utilities/Timer.h"
#include "Console.h"
#include "rendering/renderer.h"
#include "model/AnimModel.h"
#include "model/Model3d.h"
#include "world/Track.h"
#include "utilities/Float3d.h"
#include "scene/scene.h"
#include "scene/scenelayers.h"
#include "scene/sceneterrain.h"
#include "utilities/parser.h"
#include "utilities/utilities.h"


#include "imgui/imgui.h"
#include "imgui/imgui_internal.h"
#include "imgui/ImGuizmo.h"
#include "utilities/Logs.h"
#include "utilities/crashdump.h"
#include "application/uidescription.h"
#include "application/editorcommandmenu.h"
#include <glm/gtc/type_ptr.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <vector>

// Static member initialization
TCamera editor_mode::Camera;
bool editor_mode::m_focus_active = false;
bool editor_mode::m_change_history = false;
bool editor_mode::m_settings_open = false;

namespace
{
    using vec3 = glm::vec3;
    using dvec2 = glm::dvec2;

    // a window kept in the room between the rows of the menu and the tools and the status line: not under them, where its title bar
    // with the close button was out of reach, nor past the edge of the screen. A docked one is left where its dock is
    void keep_in_work_area(char const *Name)
    {
        auto const *window{ImGui::FindWindowByName(Name)};
        if (window == nullptr || window->DockIsActive)
            return;
        auto const *viewport{ImGui::GetMainViewport()};
        auto const low{viewport->WorkPos};
        ImVec2 const high{low.x + viewport->WorkSize.x, low.y + viewport->WorkSize.y};
        ImVec2 position{window->Pos};
        position.x = std::max(low.x, std::min(position.x, high.x - window->Size.x));
        position.y = std::max(low.y, std::min(position.y, high.y - window->Size.y));
        if (position.x != window->Pos.x || position.y != window->Pos.y)
            ImGui::SetNextWindowPos(position);
    }

    // a window of its own floating over the view, out of the docks, as the window of a lesson: opened, it goes into the top left
    // corner of the view below the rows of the menu and the tools for its first frames (its size comes after it's drawn once), a
    // little lower for each Slot so that the windows opened together don't lie one exactly over the other; moved, it stays between
    // the rows and the status line, and its height within that room. Shown counts its frames since it was opened, 0 when closed
    void place_floating(char const *Name, int &Shown, int const Slot)
    {
        auto const *window{ImGui::FindWindowByName(Name)};
        auto const *viewport{ImGui::GetMainViewport()};
        auto const pad{std::round(8.0f * Global.ui_scale)};
        if (Shown < 3 && (window == nullptr || false == window->DockIsActive))
            ImGui::SetNextWindowPos(ImVec2(editor_ui::view_min().x + pad * (1 + 3 * Slot), viewport->WorkPos.y + pad * (1 + 3 * Slot)), ImGuiCond_Always);
        else
            keep_in_work_area(Name);
        Shown = std::min(Shown + 1, 3);
        ImGui::SetNextWindowSizeConstraints(ImVec2(0.0f, 0.0f), ImVec2(FLT_MAX, std::max(100.0f, viewport->WorkSize.y - 2.0f * pad)));
    }

    // the steps of a frame of the editor timed: a frame whose update takes longer than kSlow tells in the log which of them took
    // the time, at most twice a second
    class frame_steps
    {
      public:
        void step(char const *Name)
        {
            auto const now{std::chrono::steady_clock::now()};
            m_steps.emplace_back(Name, std::chrono::duration<double, std::milli>(now - m_last).count());
            m_last = now;
        }
        ~frame_steps()
        {
            constexpr double kSlow{50.0}; // ms
            auto const total{std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - m_start).count()};
            static auto told{std::chrono::steady_clock::time_point{}};
            if (total < kSlow || m_start - told < std::chrono::milliseconds{500})
                return;
            told = m_start;
            std::string text{"Editor: slow frame, update " + std::to_string(static_cast<int>(total)) + " ms:"};
            for (auto const &[name, time] : m_steps)
                if (time >= 3.0)
                    text += " " + std::string{name} + " " + std::to_string(static_cast<int>(time));
            WriteLog(text, logtype::generic);
        }

      private:
        std::chrono::steady_clock::time_point const m_start{std::chrono::steady_clock::now()};
        std::chrono::steady_clock::time_point m_last{m_start};
        std::vector<std::pair<char const *, double>> m_steps;
    };

    inline bool is_release(int state)
    {
        return state == GLFW_RELEASE;
    }

    inline bool is_press(int state)
    {
        return state == GLFW_PRESS;
    }

    // true when the most recent left button press landed in the viewport rather than on an ImGui window.
    // valid once ImGui has processed the press (i.e. from mode update onwards), so it's also used to
    // discard deferred pick callbacks of a press that leaked past the application's UI filter
    inline bool viewport_click()
    {
        return false == ImGui::GetIO().MouseDownOwned[0];
    }

    // tests whether the vertical line through (Px,Pz) passes over triangle abc; if so returns the
    // surface height at that point through OutY. used by the "snap to ground" (END) feature.
    inline bool triangle_height_at(glm::dvec3 const &a, glm::dvec3 const &b, glm::dvec3 const &c,
                                   double const Px, double const Pz, double &OutY)
    {
        double const ux = b.x - a.x, uz = b.z - a.z;
        double const vx = c.x - a.x, vz = c.z - a.z;
        double const wx = Px - a.x, wz = Pz - a.z;
        double const den = ux * vz - vx * uz;
        if (std::abs(den) < 1e-9)
            return false; // degenerate or vertical triangle, no defined height
        double const s = (wx * vz - vx * wz) / den;
        double const t = (ux * wz - wx * uz) / den;
        if (s < 0.0 || t < 0.0 || s + t > 1.0)
            return false;
        OutY = a.y + s * (b.y - a.y) + t * (c.y - a.y);
        return true;
    }

    using world_triangle = std::array<glm::dvec3, 3>;

    // walks a model's submodel tree (mirroring the renderer's transform chain) and appends every
    // mesh triangle, in world space, to Out. siblings are iterated to avoid deep recursion.
    void gather_submodel_triangles(TSubModel *Submodel, glm::dmat4 const &M, std::vector<world_triangle> &Out)
    {
        for (TSubModel *sub = Submodel; sub != nullptr; sub = sub->Next)
        {
            glm::dmat4 mlocal = M;
            if (sub->iFlags & 0xC000 && sub->GetMatrix() != nullptr)
                mlocal = M * glm::dmat4(glm::make_mat4(sub->GetMatrix()->readArray()));

            if (sub->eType < TP_ROTATOR) // a drawable mesh, not a rotator/light/etc.
            {
                auto const handle = sub->m_geometry.handle;
                if (handle.bank != 0 || handle.chunk != 0)
                {
                    auto const &verts = GfxRenderer->Vertices(handle);
                    auto const &indices = GfxRenderer->Indices(handle);
                    auto const to_world = [&](gfx::basic_vertex const &v) {
                        return glm::dvec3(mlocal * glm::dvec4(glm::dvec3(v.position), 1.0));
                    };
                    if (false == indices.empty())
                    {
                        for (std::size_t i = 0; i + 2 < indices.size(); i += 3)
                            Out.push_back({to_world(verts[indices[i]]), to_world(verts[indices[i + 1]]), to_world(verts[indices[i + 2]])});
                    }
                    else
                    {
                        for (std::size_t i = 0; i + 2 < verts.size(); i += 3)
                            Out.push_back({to_world(verts[i]), to_world(verts[i + 1]), to_world(verts[i + 2])});
                    }
                }
            }

            if (sub->Child != nullptr)
                gather_submodel_triangles(sub->Child, mlocal, Out); // children inherit this matrix
        }
    }

    // world transform of a model instance, matching the renderer: translate * rotateY * rotateX * rotateZ * scale
    glm::dmat4 instance_matrix(TAnimModel const &Model)
    {
        glm::dmat4 rootm(1.0);
        rootm = glm::translate(rootm, Model.location());
        glm::vec3 const angles = Model.Angles();
        if (angles.y != 0.0f) rootm = glm::rotate(rootm, glm::radians(static_cast<double>(angles.y)), glm::dvec3(0.0, 1.0, 0.0));
        if (angles.x != 0.0f) rootm = glm::rotate(rootm, glm::radians(static_cast<double>(angles.x)), glm::dvec3(1.0, 0.0, 0.0));
        if (angles.z != 0.0f) rootm = glm::rotate(rootm, glm::radians(static_cast<double>(angles.z)), glm::dvec3(0.0, 0.0, 1.0));
        return glm::scale(rootm, glm::dvec3(Model.Scale()));
    }

    // even-odd test of a point against a polygon outline projected onto the XZ plane
    bool point_in_polygon_xz(std::vector<glm::dvec3> const &Polygon, double const X, double const Z)
    {
        bool inside = false;
        for (std::size_t i = 0, j = Polygon.size() - 1; i < Polygon.size(); j = i++)
        {
            auto const &a = Polygon[i];
            auto const &b = Polygon[j];
            if ((a.z > Z) != (b.z > Z) && X < (b.x - a.x) * (Z - a.z) / (b.z - a.z) + a.x)
                inside = !inside;
        }
        return inside;
    }

    // area of a polygon outline projected onto the XZ plane (shoelace formula)
    double polygon_area_xz(std::vector<glm::dvec3> const &Polygon)
    {
        if (Polygon.size() < 3)
            return 0.0;
        double sum = 0.0;
        for (std::size_t i = 0, j = Polygon.size() - 1; i < Polygon.size(); j = i++)
            sum += Polygon[j].x * Polygon[i].z - Polygon[i].x * Polygon[j].z;
        return std::abs(sum) * 0.5;
    }

    // world triangles bucketed on a uniform XZ grid, for many ground height queries over one area
    class triangle_grid
    {
      public:
        triangle_grid(std::vector<world_triangle> Triangles, glm::dvec2 const &Min, glm::dvec2 const &Max) : m_triangles(std::move(Triangles)), m_min(Min)
        {
            glm::dvec2 const extent = glm::max(Max - Min, glm::dvec2(1.0));
            if (false == std::isfinite(extent.x) || false == std::isfinite(extent.y))
            {
                m_triangles.clear();
                m_cells.resize(1);
                return;
            }
            // ~8 m cells, coarser for big areas so large terrain triangles don't flood the grid
            m_cellsize = std::max(8.0, std::max(extent.x, extent.y) / 128.0);
            m_columns = static_cast<int>(std::ceil(extent.x / m_cellsize)) + 1;
            m_rows = static_cast<int>(std::ceil(extent.y / m_cellsize)) + 1;
            m_cells.resize(static_cast<std::size_t>(m_columns) * m_rows);

            for (std::uint32_t idx = 0; idx < m_triangles.size(); ++idx)
            {
                auto const &t = m_triangles[idx];
                int const c0 = column(std::min({t[0].x, t[1].x, t[2].x}));
                int const c1 = column(std::max({t[0].x, t[1].x, t[2].x}));
                int const r0 = row(std::min({t[0].z, t[1].z, t[2].z}));
                int const r1 = row(std::max({t[0].z, t[1].z, t[2].z}));
                for (int r = r0; r <= r1; ++r)
                    for (int c = c0; c <= c1; ++c)
                        m_cells[static_cast<std::size_t>(r) * m_columns + c].push_back(idx);
            }
        }

        // highest surface at (X,Z) that isn't above Ceiling. returns: true if there is one, and which triangle it is in Index if asked
        bool height_at(double const X, double const Z, double const Ceiling, double &OutY, std::uint32_t *Index = nullptr) const
        {
            bool found = false;
            for (auto const idx : m_cells[static_cast<std::size_t>(row(Z)) * m_columns + column(X)])
            {
                auto const &t = m_triangles[idx];
                double y;
                if (triangle_height_at(t[0], t[1], t[2], X, Z, y) && y <= Ceiling && (!found || y > OutY))
                {
                    OutY = y;
                    found = true;
                    if (Index != nullptr)
                        *Index = idx;
                }
            }
            return found;
        }

      private:
        int column(double const X) const
        {
            double const cell = std::floor((X - m_min.x) / m_cellsize);
            return cell > 0.0 ? static_cast<int>(std::min(cell, static_cast<double>(m_columns - 1))) : 0;
        }
        int row(double const Z) const
        {
            double const cell = std::floor((Z - m_min.y) / m_cellsize);
            return cell > 0.0 ? static_cast<int>(std::min(cell, static_cast<double>(m_rows - 1))) : 0;
        }

        std::vector<world_triangle> m_triangles;
        std::vector<std::vector<std::uint32_t>> m_cells;
        glm::dvec2 m_min;
        double m_cellsize{8.0};
        int m_columns{1};
        int m_rows{1};
    };

    // meshes of the shapes and the models asked about as ground. the ground is asked about a tile at a time, by the orthophoto
    // and by the road tools, and without these every question meant going through every triangle of every terrain model in reach
    struct ground_record
    {
        ground_mesh mesh;
        // what the mesh was made of, to tell when it has to be made again
        std::size_t vertices{0};
        std::size_t indices{0};
        glm::dvec3 origin{0.0};
        TModel3d const *model{nullptr};
        glm::dmat4 matrix{0.0};
        std::uint64_t used{0}; // number of the last question it served
    };
    std::unordered_map<std::uint64_t, ground_record> ground_shapes; // by the geometry of the shape
    std::unordered_map<TAnimModel const *, ground_record> ground_models;
    std::uint64_t ground_question{0};
    std::size_t ground_held{0}; // triangles in the meshes
    std::size_t constexpr ground_limit = 8000000; // triangles kept; some 400 MB with the grids
    std::size_t constexpr ground_small = 256; // triangles; anything smaller is quicker to go through than to look up

    // lets go of the meshes left alone the longest, once there's too much of them
    void trim_ground_meshes()
    {
        if (ground_held <= ground_limit)
            return;
        std::vector<std::uint64_t> ages;
        for (auto const &record : ground_shapes)
            ages.emplace_back(record.second.used);
        for (auto const &record : ground_models)
            ages.emplace_back(record.second.used);
        std::sort(ages.begin(), ages.end());
        // the older half goes, except for what the current question needed
        auto const threshold = std::min(ages[ages.size() / 2], ground_question - 1);
        for (auto record = ground_shapes.begin(); record != ground_shapes.end();)
        {
            if (record->second.used <= threshold)
            {
                ground_held -= record->second.mesh.size();
                record = ground_shapes.erase(record);
            }
            else
                ++record;
        }
        for (auto record = ground_models.begin(); record != ground_models.end();)
        {
            if (record->second.used <= threshold)
            {
                ground_held -= record->second.mesh.size();
                record = ground_models.erase(record);
            }
            else
                ++record;
        }
    }

    // forgets the meshes of the shapes, whose geometry can be changed in place (terrain being sculpted)
    void forget_ground_shapes()
    {
        for (auto const &record : ground_shapes)
            ground_held -= record.second.mesh.size();
        ground_shapes.clear();
    }

    // appends triangles of a shape node which overlap specified XZ rectangle
    void gather_shape_triangles(scene::shape_node const &Shape, glm::dvec2 const &Min, glm::dvec2 const &Max, std::vector<world_triangle> &Out, bool const Skiproads = false)
    {
        auto const &data = Shape.data();
        if (editor_orthophoto::owns(data.geometry))
            return; // the orthophoto laid over the ground isn't ground itself
        if (Skiproads && owned_shapes::owns(data.geometry))
            return; // neither are the roads, for the ones which ask where to put a road
        if (data.area.radius >= 0.0f)
        {
            double const r = data.area.radius;
            if (data.area.center.x + r < Min.x || data.area.center.x - r > Max.x || data.area.center.z + r < Min.y || data.area.center.z - r > Max.y)
                return;
        }

        auto const add = [&](glm::dvec3 const &a, glm::dvec3 const &b, glm::dvec3 const &c) {
            if (std::max({a.x, b.x, c.x}) < Min.x || std::min({a.x, b.x, c.x}) > Max.x || std::max({a.z, b.z, c.z}) < Min.y || std::min({a.z, b.z, c.z}) > Max.y)
                return;
            Out.push_back({a, b, c});
        };

        if (false == data.vertices.empty())
        {
            for (std::size_t i = 0; i + 2 < data.vertices.size(); i += 3)
                add(data.vertices[i].position, data.vertices[i + 1].position, data.vertices[i + 2].position);
            return;
        }
        // once the shape is uploaded its world-space source is released; the renderer keeps an origin-relative copy
        if (data.geometry.bank == 0 && data.geometry.chunk == 0)
            return;
        auto const &verts = GfxRenderer->Vertices(data.geometry);
        auto const &indices = GfxRenderer->Indices(data.geometry);
        auto const count = (indices.empty() ? verts.size() : indices.size()) / 3;
        if (count >= ground_small)
        {
            // a large shape is sorted once, and asked for what's in the rectangle from then on
            auto &record = ground_shapes[(static_cast<std::uint64_t>(data.geometry.bank) << 32) | data.geometry.chunk];
            if (record.mesh.size() == 0 || record.vertices != verts.size() || record.indices != indices.size() || record.origin != data.origin)
            {
                std::vector<ground_mesh::triangle> triangles;
                triangles.reserve(count);
                if (false == indices.empty())
                {
                    for (std::size_t i = 0; i + 2 < indices.size(); i += 3)
                        triangles.push_back({verts[indices[i]].position, verts[indices[i + 1]].position, verts[indices[i + 2]].position});
                }
                else
                {
                    for (std::size_t i = 0; i + 2 < verts.size(); i += 3)
                        triangles.push_back({verts[i].position, verts[i + 1].position, verts[i + 2].position});
                }
                ground_held -= record.mesh.size();
                record.mesh.assign(std::move(triangles), data.origin);
                ground_held += record.mesh.size();
                record.vertices = verts.size();
                record.indices = indices.size();
                record.origin = data.origin;
            }
            record.used = ground_question;
            record.mesh.collect(Min, Max, Out);
            return;
        }
        auto const to_world = [&](gfx::basic_vertex const &v) { return data.origin + glm::dvec3(v.position); };
        if (false == indices.empty())
        {
            for (std::size_t i = 0; i + 2 < indices.size(); i += 3)
                add(to_world(verts[indices[i]]), to_world(verts[indices[i + 1]]), to_world(verts[indices[i + 2]]));
        }
        else
        {
            for (std::size_t i = 0; i + 2 < verts.size(); i += 3)
                add(to_world(verts[i]), to_world(verts[i + 1]), to_world(verts[i + 2]));
        }
    }

    // ground triangles overlapping an XZ rectangle (Min/Max are x,z). shapes hold the (legacy) terrain,
    // model instances at least ModelRadius large (if ModelsAsGround) the terrain tiles
    // Heightmap: the heightmap terrain is given as triangles too (for the ones which can ask the terrain for heights, it's a waste)
    void gather_ground_triangles(glm::dvec2 const &Min, glm::dvec2 const &Max, bool const ModelsAsGround, float const ModelRadius, std::vector<world_triangle> &Out, bool const Skiproads = false,
                                 bool const Heightmap = true)
    {
        auto const started = std::chrono::steady_clock::now();
        ++ground_question;
        glm::dvec2 const center = (Min + Max) * 0.5;
        float const radius = static_cast<float>(glm::length(Max - Min) * 0.5);
        auto const sections = simulation::Region->sections(glm::dvec3(center.x, 0.0, center.y), radius); // copy, the result is a scratchpad
        for (auto *section : sections)
        {
            for (auto const &shape : section->m_shapes)
                gather_shape_triangles(shape, Min, Max, Out, Skiproads);
            for (auto &cell : section->m_cells)
            {
                double const r = cell.m_area.radius;
                if (cell.m_area.center.x + r < Min.x || cell.m_area.center.x - r > Max.x || cell.m_area.center.z + r < Min.y || cell.m_area.center.z - r > Max.y)
                    continue;
                for (auto const &shape : cell.m_shapesopaque)
                    gather_shape_triangles(shape, Min, Max, Out);
                if (false == ModelsAsGround)
                    continue;
                for (auto *instance : cell.m_instancesopaque)
                {
                    if (instance == nullptr || instance->Model() == nullptr || instance->radius() < ModelRadius)
                        continue;
                    // going through the triangles of a model which doesn't reach the rectangle is all cost and no gain
                    double const reach = instance->radius();
                    if (instance->location().x + reach < Min.x || instance->location().x - reach > Max.x || instance->location().z + reach < Min.y || instance->location().z - reach > Max.y)
                        continue;
                    // the model is gone through once, and asked for what's in the rectangle from then on, for as long as it stays put
                    auto const matrix = instance_matrix(*instance);
                    auto &record = ground_models[instance];
                    if (record.model != instance->Model() || record.matrix != matrix)
                    {
                        std::vector<world_triangle> modeltriangles;
                        gather_submodel_triangles(instance->Model()->Root, matrix, modeltriangles);
                        glm::dvec3 const origin = instance->location();
                        std::vector<ground_mesh::triangle> triangles;
                        triangles.reserve(modeltriangles.size());
                        for (auto const &t : modeltriangles)
                            triangles.push_back({glm::vec3(t[0] - origin), glm::vec3(t[1] - origin), glm::vec3(t[2] - origin)});
                        ground_held -= record.mesh.size();
                        record.mesh.assign(std::move(triangles), origin);
                        ground_held += record.mesh.size();
                        // a model which isn't loaded yet has nothing to show for itself, and is looked at again the next time
                        record.model = (record.mesh.size() > 0 ? instance->Model() : nullptr);
                        record.matrix = matrix;
                    }
                    record.used = ground_question;
                    record.mesh.collect(Min, Max, Out);
                }
            }
        }
        // a road cut along the rails of a level crossing: the surface over its gaps as well, so where it's asked for the ground there it's
        // the top of the road and not the bottom of a groove beside a rail (the grooves are only seen, nothing goes down into them)
        if (false == Skiproads)
            for (auto *road : simulation::Roads.sequence())
            {
                if (road == nullptr || road->m_editorremoved || road->bridges().empty())
                    continue;
                auto const &bridges{road->bridges()};
                for (std::size_t i = 0; i + 2 < bridges.size(); i += 3)
                {
                    auto const &a{bridges[i].position};
                    auto const &b{bridges[i + 1].position};
                    auto const &c{bridges[i + 2].position};
                    if (std::max({a.x, b.x, c.x}) < Min.x || std::min({a.x, b.x, c.x}) > Max.x || std::max({a.z, b.z, c.z}) < Min.y || std::min({a.z, b.z, c.z}) > Max.y)
                        continue;
                    Out.push_back({a, b, c});
                }
            }
        // the heightmap terrain answers for itself, with its full grid whatever is drawn of it
        if (Heightmap)
            EditorTerrain.gather_triangles(Min, Max, Out);
        trim_ground_meshes();
        // going through the scenery is the one thing here which can take long enough to be felt; when it does it's worth knowing
        auto const elapsed = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count();
        if (elapsed > 250.0)
            WriteLog("editor: gathering the ground took " + std::to_string(static_cast<int>(elapsed)) + " ms, for " + std::to_string(Out.size()) + " triangles; " + std::to_string(ground_held) + " are kept for the next time");
    }

    // ground kept for the road tools, which ask about the same places frame after frame. it's gathered a tile at a time:
    // gathering is what takes time, so a place asked about for the first time costs a single tile a frame instead of a stall
    struct ground_tile
    {
        std::unique_ptr<triangle_grid> grid;
        double gathered{0.0}; // when, on the clock of the user interface
        int used{0}; // frame it was last asked for
    };
    double constexpr ground_tile_size = 256.0;
    double constexpr ground_tile_lifetime = 30.0; // older tiles are gathered again when asked for, to catch up with the scenery
    std::size_t constexpr ground_tile_limit = 96;
    std::map<std::pair<int, int>, ground_tile> ground_tiles;
    int ground_tile_frame{-1}; // frame the last tile was gathered in without being told to

    // scenery file name without path and extension
    std::string scenery_stem()
    {
        std::string scenery = Global.SceneryFile;
        auto const slash = scenery.find_last_of("/\\");
        if (slash != std::string::npos)
            scenery = scenery.substr(slash + 1);
        auto const dot = scenery.find_last_of('.');
        if (dot != std::string::npos)
            scenery = scenery.substr(0, dot);
        return scenery.empty() ? "default" : scenery;
    }

} 

bool editor_mode::editormode_input::init()
{
    return mouse.init() && keyboard.init();
}

void editor_mode::editormode_input::poll()
{
    keyboard.poll();
}

editor_mode::editor_mode() {
	alignment_store::reset();
	switch_store::reset();
	fill_store::reset();
	kilometrage::reset();
	m_userinterface = std::make_shared<editor_ui>();
	// the area fill settings live in the node bank window, in the tab of the fill mode
	ui()->set_fill_options([this]() { render_area_fill(); });
	ui()->set_tool_card([this]() { render_surroundings_card(); });
	ui()->set_gizmo_options([this]() { render_gizmo_options(); });
	ui()->set_toolbar_options([this]() { render_toolbar(); });
	ui()->set_workspace_bar([this]() { render_workspaces(); });
	ui()->set_capsule([this]() { render_capsule(); });
	ui()->set_accent_source([this]() { return work_area_colour(current_work_area(), EditorSettings.palette() == 3); });
	ui()->set_track_options([this]() { render_track_tool_options(); }, [this]() { render_track_selection(); });
	ui()->set_workspace_options(editor_ui::workspace::roads, [this]() { render_road_tool_options(); }, [this]() { render_road_selection(); });
	ui()->set_workspace_options(editor_ui::workspace::terrain, [this]() { render_terrain_tool_options(); });
	ui()->set_workspace_options(editor_ui::workspace::power, [this]() { render_power_tool_options(); }, [this]() { render_power_selection(); });
	ui()->set_workspace_bank(editor_ui::workspace::terrain, [this]() { render_texture_browser(); }, STR("Textures"));
	// the first steps on top of the inspector of the surroundings, the roads and the terrain, with nothing selected there; the
	// tracks draw them with their own selection
	ui()->set_first_steps([this]() {
		if (m_node == nullptr && m_roadtool.marker == nullptr && m_roadtool.points.empty())
			render_first_steps_card();
	});
	// a node picked in the scene window is selected as if clicked in the view; a double click flies the camera to it
	ui()->set_scene_select([this](scene::basic_node *Node, bool const Focus) {
		if (Focus)
			start_focus(Node);
		if (power_pick_instance(Node))
			return;
		std::string reason;
		if (Node->from_template() || false == scene::Layers.editable(Node, &reason))
		{
			ui()->set_status(format(STR_C("\"%s\" can't be edited: %s"), name_of(*Node).c_str(), reason.c_str()), true);
			return;
		}
		m_track_window_open = false;
		m_power_open = false;
		ui()->set_mode(nodebank_panel::MODIFY);
		m_node = Node;
		ui()->set_node(m_node);
	});
	ui()->set_array_options([this]() { render_array(); });
	ui()->set_bend_options([this]() { render_bend(); });
	ui()->set_file_actions([this]() { save(); }, [this]() { export_scenery(); });
	ui()->set_new_scenery([this]() { m_newscenery_asked = true; });
	ui()->set_open_scenery([this]() { m_openscenery_asked = true; });
	ui()->set_memcell_focus([this](scene::basic_node *Node) { start_focus(Node); });
	ui()->set_edit_menu([this]() { render_edit_menu(); });
	ui()->set_tools_menu([this]() {
		render_track_presets_menu();
		command_menu_item(editor_commands::command::ascii_names);
	});
	ui()->set_command_item([this](editor_commands::command const Id) { command_menu_item(Id); });
	ui()->set_menu_options([this]() {
		render_object_menu();
		render_view_menu();
		render_map_menu();
		render_help_menu();
	});
	m_roadtool.settings.normalize();
	road_select(nullptr);
	ground_sources(m_orthophoto);
	ui()->set_base_layers([this]() { render_base_layers(); });
	ui()->set_status_extra([this]() { render_orthophoto_status(); });
	editor_track::observe(this);
 }

void editor_mode::ground_sources(editor_orthophoto &Layer)
{
	// the imagery is fitted onto the same ground as the area fill uses, terrain tile models included
	// the roads built in the editor aren't ground: the imagery goes under them
	Layer.ground_source([](glm::dvec2 const &Min, glm::dvec2 const &Max, bool const Heightmap, std::vector<world_triangle> &Out) {
		gather_ground_triangles(Min, Max, true, 50.0f, Out, true, Heightmap);
	});
	Layer.height_source([](double const X, double const Z, double &Height) { return EditorTerrain.height_at(X, Z, Height); });
	// a tile doesn't wait for the chunks of the heightmap terrain still to come under it: it lies flat meanwhile, and goes onto them as
	// they come. The imagery often comes before the terrain made from the model: it lies where the terrain will be
	Layer.guess_source([this](double const X, double const Z, double &Height) {
		if (nmt_ground(X, Z, Height))
			return true;
		// asked for, the tile goes onto it once it comes; not where no terrain is to be made of the model, as after the answer without
		// terrain
		if (m_nmt.placed() && (m_nmt_state.grow || nmt_area()))
			m_nmt.request({X - 1.0, Z - 1.0}, {X + 1.0, Z + 1.0});
		return false;
	});
}

editor_mode::~editor_mode()
{
	editor_track::observe(nullptr);
	// the capabilities of a WMS service being read are given up rather than waited for to their timeouts
	m_wms_adding.closing = true;
}

std::vector<double> editor_mode::ground_heights(std::vector<glm::dvec3> const &Points, bool const Fresh, std::vector<char> *Found) const
{
    std::vector<double> heights;
    heights.reserve(Points.size());
    if (Found != nullptr)
        Found->assign(Points.size(), 0);
    for (auto const &point : Points)
        heights.push_back(point.y);
    if (Points.empty() || simulation::Region == nullptr)
        return heights;

    double const now = ImGui::GetTime();
    int const frame = ImGui::GetFrameCount();
    // surfaces much higher than the point are something it's under, rather than the ground
    double constexpr height_tolerance = 50.0;
    auto const terrains = active_terrains();
    for (std::size_t i = 0; i < Points.size(); ++i)
    {
        auto const &p = Points[i];
        if (false == std::isfinite(p.x) || false == std::isfinite(p.y) || false == std::isfinite(p.z))
            continue;
        std::pair<int, int> const key{static_cast<int>(std::floor(p.x / ground_tile_size)), static_cast<int>(std::floor(p.z / ground_tile_size))};
        auto &tile = ground_tiles[key];
        bool const missing = (tile.grid == nullptr);
        bool const stale = missing || now < tile.gathered || now - tile.gathered > ground_tile_lifetime;
        // told to wait the caller gets every tile it needs, otherwise what's there, with one tile gathered each frame
        if (stale && (Fresh ? missing : ground_tile_frame != frame))
        {
            glm::dvec2 const tilemin{key.first * ground_tile_size, key.second * ground_tile_size};
            glm::dvec2 const tilemax{tilemin + glm::dvec2{ground_tile_size}};
            std::vector<world_triangle> triangles;
            // the same ground as the area fill uses, terrain tile models included
            gather_ground_triangles(tilemin, tilemax, true, 50.0f, triangles, true);
            tile.grid = std::make_unique<triangle_grid>(std::move(triangles), tilemin, tilemax);
            tile.gathered = now;
            if (false == Fresh)
                ground_tile_frame = frame;
        }
        tile.used = frame;

        double const ceiling = p.y + height_tolerance;
        double y = 0.0;
        bool found = (tile.grid != nullptr) && tile.grid->height_at(p.x, p.z, ceiling, y);
        for (editor_terrain *terrain : terrains)
        {
            if (!terrain->contains(p.x, p.z))
                continue;
            double const h = terrain->height_at(p.x, p.z);
            if (h <= ceiling && (!found || h > y))
            {
                y = h;
                found = true;
            }
        }
        if (found)
            heights[i] = y;
        if (Found != nullptr)
            (*Found)[i] = found ? 1 : 0;
    }
    // the tiles left alone the longest go once there are too many
    while (ground_tiles.size() > ground_tile_limit)
    {
        auto oldest = ground_tiles.begin();
        for (auto tile = ground_tiles.begin(); tile != ground_tiles.end(); ++tile)
            if (tile->second.used < oldest->second.used)
                oldest = tile;
        if (oldest->second.used == frame)
            break;
        ground_tiles.erase(oldest);
    }
    return heights;
}

editor_ui *editor_mode::ui() const
{
    return static_cast<editor_ui *>(m_userinterface.get());
}

bool editor_mode::init()
{
    EditorSettings.load();
    Global.EditorOrthoTracks = EditorSettings.top_tracks();
    // the terrain model as the user left it; the settings are read only here, after the mode was made
    auto const &model{EditorSettings.terrain_model()};
    m_nmt_state.grow = EditorSettings.terrain_while_laying();
    m_nmt_state.band = std::clamp(model.band, 50.0, 3000.0);
    // the formation and the slopes are always made along the tracks: the switch of them is gone, a setting left off by it isn't kept
    m_nmt_state.follow = model.follow;
    m_terrain_add_count = std::clamp(model.around, 1, 8);
    EditorModelSets.load();
    EditorTrackPresets.load();
    Camera.Init({0, 15, 0}, {glm::radians(-30.0), glm::radians(180.0), 0}, nullptr);
    return m_input.init();
}

void editor_mode::apply_rotation_for_new_node(scene::basic_node *node, int rotation_mode, float fixed_rotation_value)
{
    if (!node)
        return;

    if (rotation_mode == functions_panel::RANDOM)
    {
        const vec3 rotation{0.0f, LocalRandom(0.0, 360.0), 0.0f};
        m_editor.rotate(node, rotation, 1);
    }
    else if (rotation_mode == functions_panel::FIXED)
    {
        const vec3 rotation{0.0f, fixed_rotation_value, 0.0f};
        m_editor.rotate(node, rotation, 0);
    }
}

void editor_mode::start_focus(scene::basic_node *node, double duration)
{
    if (!node)
        return;

    glm::dvec3 const center = node->location();

    // distance that frames the object's bounding sphere within the vertical FOV, with some margin
    double const radius = std::max(1.0, static_cast<double>(node->radius()));
    double const fovy = glm::radians(static_cast<double>(Global.FieldOfView) / std::max(0.01, static_cast<double>(Global.ZoomFactor)));
    double distance = radius / std::tan(fovy * 0.5) * 1.6;
    distance = std::clamp(distance, radius * 1.5, static_cast<double>(kMaxPlacementDistance));

    // keep the camera on the side it currently views from, so the move turns toward the object
    // rather than flying around it; fall back to a pleasant 3/4 direction when sitting on top of it
    glm::dvec3 dir = Camera.Pos - center;
    double const len = glm::length(dir);
    dir = len > 1e-3 ? dir / len : glm::normalize(glm::dvec3(1.0, 0.5, 1.0));

    // looking from there straight at the object
    fly_to(center, -dir, distance, duration);
}

void editor_mode::fly_to(glm::dvec3 const &Target, glm::dvec3 const &Look, double const Distance, double const Duration)
{
    // the camera flown off somewhere leaves the track it rode along
    m_ride.leave();
    m_focus_start_pos = Camera.Pos;
    m_focus_start_angle = Camera.Angle;
    m_focus_target_pos = Target - Look * Distance;
    m_focus_target_angle = glm::vec3(static_cast<float>(std::asin(std::clamp(Look.y, -1.0, 1.0))), static_cast<float>(std::atan2(-Look.x, -Look.z)), 0.0f);
    m_focus_active = true;
    m_focus_time = 0.0;
    m_focus_duration = Duration;
}

void editor_mode::snap_to_ground(scene::basic_node *node, bool const Alone, bool const Joined)
{
    if (!node || !simulation::Region)
        return;

    glm::dvec3 const origin = node->location();
    if (!simulation::Region->point_inside(origin))
        return;

    // the same ground the models are put on when they're inserted: the terrain shapes, the terrain tile models and the terrain
    // patches of the editor, under the node, or over it when it went under the ground. the shapes alone and the spheres of the
    // models around, which were asked about before, missed the ground of the sceneries made of terrain tile models
    glm::dvec3 const target = placement_on_ground(origin);
    if (std::abs(target.y - origin.y) < 1e-4)
        return;

    push_snapshot(node, EditorSnapshot::Action::Move);
    if (false == m_history.empty())
        m_history.back().joined = Joined;
    if (auto *model = dynamic_cast<TAnimModel *>(node); Alone && model != nullptr && node->group() > 1)
    {
        // the model of a group goes down by itself, the rest of the group stays
        simulation::Region->erase(model);
        model->location(target);
        simulation::Region->insert(model);
        model->mark_dirty();
        return;
    }
    m_editor.translate(node, target, true); // true == apply the computed Y (free vertical move)
}

void editor_mode::add_to_hierarchy(scene::basic_node *node)
{
    if (!node) return;
    scene::Hierarchy[node->uuid.to_string()] = node;
}

void editor_mode::remove_from_hierarchy(scene::basic_node *node)
{
    if (!node) return;
    auto it = scene::Hierarchy.find(node->uuid.to_string());
    if (it != scene::Hierarchy.end())
        scene::Hierarchy.erase(it);
}

scene::basic_node* editor_mode::find_in_hierarchy(const std::string &uuid_str)
{
    if (uuid_str.empty()) return nullptr;
    auto it = scene::Hierarchy.find(uuid_str);
    return it != scene::Hierarchy.end() ? it->second : nullptr;
}

scene::basic_node* editor_mode::find_node_by_any(scene::basic_node *node_ptr, const std::string &uuid_str, const std::string &name)
{
    if (node_ptr) return node_ptr;
    
    if (!uuid_str.empty()) {
        auto *node = find_in_hierarchy(uuid_str);
        if (node) return node;
    }
    
    if (!name.empty()) {
        return simulation::Instances.find(name);
    }
    
    return nullptr;
}

void editor_mode::push_snapshot(scene::basic_node *node, EditorSnapshot::Action Action, std::string const &Serialized)
{
    if (!node)
        return;

    if(m_max_history_size >= 0 && (int)m_history.size() >= m_max_history_size)
    {
        m_history.erase(m_history.begin(), m_history.begin() + ((int)m_history.size() - m_max_history_size + 1));
        ++m_history_changes;
    }

    EditorSnapshot snap;
    snap.action = Action;
    snap.node_name = node->name();
    snap.position = node->location();
    snap.uuid = node->uuid;
    snap.layer = node->layer();
    
    if (auto *model = dynamic_cast<TAnimModel *>(node))
    {
        snap.rotation = model->Angles();
        snap.scale = model->Scale();
        // a crossing panel moved, added or taken away: the roads under it follow once the change is done
        crossings_changed(*model);
    }
    else
    {
        snap.rotation = glm::vec3(0.0f);
        snap.scale = glm::vec3(1.0f);
    }

    if (Action == EditorSnapshot::Action::Delete || Action == EditorSnapshot::Action::Add)
    {
        if (!Serialized.empty())
            snap.serialized = Serialized;
        else
            node->export_as_text(snap.serialized);
    }


    snap.node_ptr = node;

    m_history.push_back(std::move(snap));
    g_redo.clear();
}

glm::dvec3 editor_mode::clamp_mouse_offset_to_max(const glm::dvec3 &offset)
{
    double len = glm::length(offset);
    if (len <= static_cast<double>(kMaxPlacementDistance) || len <= 1e-6)
        return offset;
    return glm::normalize(offset) * static_cast<double>(kMaxPlacementDistance);
}

void editor_mode::nullify_history_pointers(scene::basic_node *node)
{
    if (!node)
        return;

    if (ui()->node() == node)
        ui()->set_node(nullptr);
    infra_forget(node);
    for (auto *tool : m_tools)
        tool->forget(node);
    model_forget(node);

    auto const followed = [node](infra::object_state const &State) { return State.saved.node == node; };
    for (auto &s : m_history)
    {
        if (s.node_ptr == node)
            s.node_ptr = nullptr;
        for (auto &copy : s.copies)
        {
            if (copy.model == node)
                copy.model = nullptr;
        }
        s.infra.erase(std::remove_if(s.infra.begin(), s.infra.end(), followed), s.infra.end());
    }

    for (auto &s : g_redo)
    {
        if (s.node_ptr == node)
            s.node_ptr = nullptr;
        s.infra.erase(std::remove_if(s.infra.begin(), s.infra.end(), followed), s.infra.end());
    }

    // deleted nodes drop out of the selection and their group
    m_selection.erase(std::remove(m_selection.begin(), m_selection.end(), node), m_selection.end());
    scene::Groups.remove(node);

    // an array no longer follows its settings once the model it was made of is gone
    if (m_array.base == node)
        m_array.base = nullptr;
}

void editor_mode::terrain_history_step()
{
    if (false == m_streamer.active())
        return;
    // the terrain loaded from the model is taken back as a whole
    if (nmt_busy() && false == m_history_busy)
        return;
    if (m_streamer.recording())
    {
        if (terrain_brush() && mouseHold && false == m_history_busy)
            return; // the stroke goes on
        auto change{m_streamer.end_change()};
        if (false == change.empty())
        {
            trim_history();
            EditorSnapshot snap;
            snap.action = EditorSnapshot::Action::Terrain;
            snap.node_name = STR("terrain");
            if (false == change.chunks.empty())
            {
                auto const centre{heightmap::chunk_corner(change.chunks.begin()->first) + glm::dvec2{heightmap::chunk_size * 0.5}};
                snap.position = {centre.x, 0.0, centre.y};
            }
            snap.terrain = std::make_shared<terrain_streamer::change const>(std::move(change));
            m_history.push_back(std::move(snap));
            g_redo.clear();
        }
    }
    m_streamer.begin_change();
}

void editor_mode::restore_terrain(EditorSnapshot &Snapshot)
{
    if (Snapshot.terrain == nullptr)
        return;
    auto opposite{m_streamer.restore(*Snapshot.terrain)};
    Snapshot.terrain = std::make_shared<terrain_streamer::change const>(std::move(opposite));
    forget_ground();
    m_water_selected = -1;
    m_water_material_of = -1;
}

void editor_mode::undo_last()
{
    // Ctrl+Z with the brush still held: the stroke so far is a step of its own, the one taken back, and the dabs stop there
    end_brush_stroke();
    first_step_done(first_step::undo);
    // the warning by the cursor told of the step taken back now: "Ctrl+Z takes it back" is done
    ui()->drop_refusal();
    ++m_history_changes; // for those who watch the history: a step was taken back or done again
    // a change of the terrain made a moment ago is a step of its own before it's taken back
    m_history_busy = true;
    terrain_history_step();
    m_history_busy = false;
    // the changes made together are taken back together, and their models are the selection again
    std::vector<scene::basic_node *> touched;
    while (false == m_history.empty())
    {
        auto const joined{m_history.back().joined};
        undo_one();
        if (m_node != nullptr && std::find(touched.begin(), touched.end(), m_node) == touched.end())
            touched.push_back(m_node);
        if (false == joined)
            break;
    }
    // what the steps put back isn't a change for the level crossings to follow: the steps put the roads back themselves
    crossings_after_history();
    if (touched.size() > 1)
    {
        // the one with the gizmo was recorded first, so it's taken back last
        m_node = touched.back();
        m_selection.assign(touched.begin(), touched.end() - 1);
        ui()->set_node(m_node);
    }
}

std::string editor_mode::refused(std::string Text)
{
    ui()->set_status(Text, true);
    return Text;
}

std::string editor_mode::switch_refused(std::string Text)
{
    // not in the status line as well: told there, it stayed after the next switch was laid
    ui()->set_refusal(Text);
    m_switch.refusal = Text;
    return Text;
}

void editor_mode::drop_step(std::size_t const Step)
{
    if (Step == 0 || m_history.size() != Step)
        return;
    auto const redo{g_redo.size()};
    undo_one();
    if (g_redo.size() > redo)
        g_redo.erase(g_redo.begin() + redo, g_redo.end());
}

void editor_mode::undo_one()
{
    if (m_history.empty())
        return;

    m_nmt_state.restoring = true;
    struct restored
    {
        bool &flag;
        ~restored() { flag = false; }
    } const restoring{m_nmt_state.restoring};
    EditorSnapshot snap = m_history.back();
    m_history.pop_back();
    // a command of the model: the model takes it back, the step the tracks it made
    model_history(snap.model_token, true);

    if (snap.action == EditorSnapshot::Action::Terrain)
    {
        restore_terrain(snap);
        g_redo.push_back(std::move(snap));
        return;
    }

    if (snap.action == EditorSnapshot::Action::Kilometrage)
    {
        restore_kilometrage(snap);
        g_redo.push_back(std::move(snap));
        return;
    }

    if (snap.action == EditorSnapshot::Action::Bend)
    {
        restore_bend(snap, true);
        g_redo.push_back(std::move(snap));
        return;
    }

    if (false == snap.sweeps.empty() || false == snap.sweeps_toggled.empty())
    {
        restore_sweeps(snap);
        g_redo.push_back(std::move(snap));
        return;
    }

    if (false == snap.instances.empty() || false == snap.directives.empty())
    {
        restore_includes(snap);
        if (snap.action != EditorSnapshot::Action::TrackEdit)
        {
            g_redo.push_back(std::move(snap));
            return;
        }
    }

    if (snap.instance != 0)
    {
        restore_include(snap);
        g_redo.push_back(std::move(snap));
        return;
    }

    if (snap.action == EditorSnapshot::Action::TrackEdit)
    {
        restore_track_snapshot(snap, g_redo, true);
        return;
    }

    if (snap.action == EditorSnapshot::Action::RoadEdit)
    {
        restore_road_snapshot(snap, g_redo, true);
        return;
    }

    if (snap.action == EditorSnapshot::Action::Array)
    {
        restore_array_snapshot(std::move(snap), g_redo, true);
        return;
    }

    if (snap.action == EditorSnapshot::Action::Delete)
    {
        // undo delete -> recreate model
        EditorSnapshot redoSnap;
        redoSnap.action = EditorSnapshot::Action::Delete;
        redoSnap.node_name = snap.node_name;
        redoSnap.serialized = snap.serialized;
        redoSnap.position = snap.position;
        redoSnap.node_ptr = nullptr;
        redoSnap.uuid = snap.uuid;
        redoSnap.layer = snap.layer;
        redoSnap.joined = snap.joined;
        g_redo.push_back(std::move(redoSnap));

        TAnimModel *created = simulation::State.create_model(snap.serialized, snap.node_name, snap.position);
        if (created)
        {
            scene::Layers.move(created, snap.layer); // back to the layer it was deleted from, rather than the active one
            created->location(snap.position);
            created->Angles(snap.rotation);
            m_node = created;
            m_node->uuid = snap.uuid; // restore original UUID for better tracking (not strictly necessary) 
            add_to_hierarchy(created);
            // a node without a name can be found for the redo only this way
            g_redo.back().node_ptr = created;
            ui()->set_node(m_node);
        }
        return;
    }

    scene::basic_node *target = find_node_by_any(snap.node_ptr, snap.uuid.to_string(), snap.node_name);
    if (!target)
        return;

    EditorSnapshot current;
    current.action = snap.action;
    current.joined = snap.joined;
    current.node_name = snap.node_name;
    current.node_ptr = target;
    current.layer = target->layer();
    current.position = target->location();
    if (auto *model = dynamic_cast<TAnimModel *>(target))
    {
        current.rotation = model->Angles();
        current.scale = model->Scale();
    }
    else
        current.rotation = glm::vec3(0.0f);
    g_redo.push_back(std::move(current));

    if (snap.action == EditorSnapshot::Action::Add)
    {
        // undo add -> delete the instance
        if (auto *model = dynamic_cast<TAnimModel *>(target))
        {
          
            erase_model(model);
            m_node = nullptr;
            ui()->set_node(nullptr);
        }
        return;
    }

    target->location(snap.position);

    if (auto *model = dynamic_cast<TAnimModel *>(target))
    {
        glm::vec3 cur = model->Angles();
        glm::vec3 delta = snap.rotation - cur;
        m_editor.rotate(target, delta, 0);
        model->Scale(snap.scale);
    }

    m_node = target;
    ui()->set_node(m_node);
}

void editor_mode::redo_last()
{
    ++m_history_changes; // for those who watch the history: a step was taken back or done again
    // a change of the terrain made since the undo goes to the history, and the redo steps are dropped with it
    m_history_busy = true;
    terrain_history_step();
    m_history_busy = false;
    // Ctrl+Y with the brush still held: the stroke is over and the dabs stop, its step stays as it is
    end_brush_stroke();
    // the first of the changes made together is on the top, the others follow it
    std::vector<scene::basic_node *> touched;
    do
    {
        redo_one();
        if (m_node != nullptr && std::find(touched.begin(), touched.end(), m_node) == touched.end())
            touched.push_back(m_node);
    } while (false == g_redo.empty() && g_redo.back().joined);
    crossings_after_history();
    if (touched.size() > 1)
    {
        m_node = touched.front();
        m_selection.assign(touched.begin() + 1, touched.end());
        ui()->set_node(m_node);
    }
}

void editor_mode::redo_one()
{
    if (g_redo.empty())
        return;

    m_nmt_state.restoring = true;
    struct restored
    {
        bool &flag;
        ~restored() { flag = false; }
    } const restoring{m_nmt_state.restoring};
    EditorSnapshot snap = g_redo.back();
    g_redo.pop_back();
    model_history(snap.model_token, false);

    if (snap.action == EditorSnapshot::Action::Terrain)
    {
        restore_terrain(snap);
        m_history.push_back(std::move(snap));
        return;
    }

    if (snap.action == EditorSnapshot::Action::Kilometrage)
    {
        restore_kilometrage(snap);
        m_history.push_back(std::move(snap));
        return;
    }

    if (snap.action == EditorSnapshot::Action::Bend)
    {
        restore_bend(snap, false);
        m_history.push_back(std::move(snap));
        return;
    }

    if (false == snap.sweeps.empty() || false == snap.sweeps_toggled.empty())
    {
        restore_sweeps(snap);
        m_history.push_back(std::move(snap));
        return;
    }

    if (false == snap.instances.empty() || false == snap.directives.empty())
    {
        restore_includes(snap);
        if (snap.action != EditorSnapshot::Action::TrackEdit)
        {
            m_history.push_back(std::move(snap));
            return;
        }
    }

    if (snap.instance != 0)
    {
        restore_include(snap);
        m_history.push_back(std::move(snap));
        return;
    }

    if (snap.action == EditorSnapshot::Action::TrackEdit)
    {
        restore_track_snapshot(snap, m_history, false);
        return;
    }

    if (snap.action == EditorSnapshot::Action::RoadEdit)
    {
        restore_road_snapshot(snap, m_history, false);
        return;
    }

    if (snap.action == EditorSnapshot::Action::Array)
    {
        restore_array_snapshot(std::move(snap), m_history, false);
        return;
    }

    // handle delete redo (re-delete) separately
    if (snap.action == EditorSnapshot::Action::Delete)
    {
        EditorSnapshot hist;
        hist.action = snap.action;
        hist.node_name = snap.node_name;
        hist.serialized = snap.serialized;
        hist.position = snap.position;
        hist.uuid = snap.uuid;
        hist.layer = snap.layer;
        hist.joined = snap.joined;
        m_history.push_back(std::move(hist));

        // NOTE: located the way other steps do it, as the name alone doesn't lead to a node which has none
        scene::basic_node *target = find_node_by_any(snap.node_ptr, snap.uuid.to_string(), snap.node_name);
        if (target)
        {
            if (auto *model = dynamic_cast<TAnimModel *>(target))
            {
                erase_model(model);
                m_node = nullptr;
                ui()->set_node(nullptr);
            }
        }
        return;
    }

    scene::basic_node *target = find_node_by_any(snap.node_ptr, snap.uuid.to_string(), snap.node_name);

    EditorSnapshot hist;
    hist.action = snap.action;
    hist.joined = snap.joined;
    hist.node_name = snap.node_name;
    hist.node_ptr = target;

    if (target)
    {
        hist.position = target->location();
        if (auto *model = dynamic_cast<TAnimModel *>(target))
        {
            hist.rotation = model->Angles();
            hist.scale = model->Scale();
        }
        hist.uuid = snap.uuid;
    }
    m_history.push_back(std::move(hist));

    if (snap.action == EditorSnapshot::Action::Add)
    {
        TAnimModel *created = simulation::State.create_model(snap.serialized, snap.node_name, snap.position);
        if (created)
        {
            scene::Layers.move(created, snap.layer);
            created->location(snap.position);
            created->Angles(snap.rotation);
            created->Scale(snap.scale);
            m_node = created;
            m_node->uuid = snap.uuid;
            ui()->set_node(m_node);
            if (!m_history.empty())
                m_history.back().node_ptr = created;
        }
        return;
    }

    if (!target)
        return;

    // apply redo position
    target->location(snap.position);
    if (auto *model = dynamic_cast<TAnimModel *>(target))
    {
        glm::vec3 cur = model->Angles();
        glm::vec3 delta = snap.rotation - cur;
        m_editor.rotate(target, delta, 0);
        model->Scale(snap.scale);
    }

    m_node = target;
    ui()->set_node(m_node);
}

bool editor_mode::update()
{
    frame_steps steps;
    // the catenary doesn't need the far tracks drawn (50 km of them cost a lot in a big scenery)
    Global.editor_tracks = (current_work_area() == work_area::tracks);
    selftest_step();
    steps.step("selftest");
    crossings_update();
    thumbnails_trim();
    // the drives of the switches go to the tips of their blades once, as the templates of the scenery are known
    if (false == m_drives_checked)
    {
        EditorIncludes.start();
        if (EditorIncludes.scanned())
        {
            m_drives_checked = true;
            if (auto const moved{drives_to_blade_tips()}; moved > 0)
            {
                auto const text{format(STR_P("The drive of %zu switch is moved to the tips of its blades", "The drives of %zu switches are moved to the tips of their blades", static_cast<long long>(moved)), moved)};
                ui()->set_status(text, false);
                WriteLog("Editor: " + text, logtype::generic);
            }
            // the drives left without their switches are told once, as the scenery is opened
            if (auto const stray{stray_drives().size()}; stray > 0)
            {
                auto const text{format(STR_P("%zu switch drive has no switch of its name: it's listed in the switch tool and marked red in the view",
                                             "%zu switch drives have no switch of their names: they're listed in the switch tool and marked red in the view", static_cast<long long>(stray)),
                                       stray)};
                ui()->set_notice(text);
                WriteLog("Editor: " + text, logtype::generic);
            }
        }
    }
    // after the tool has told its own status
    if (false == m_orphan_note.empty())
    {
        ui()->set_notice(m_orphan_note);
        WriteLog("Editor: " + m_orphan_note);
        m_orphan_note.clear();
    }
    if (m_vehicle.take_leave())
    {
        Application.pop_mode();
        return true;
    }

    steps.step("start");
    Timer::UpdateTimers(true);
    move_thrown_switches();

    simulation::State.update_clocks();
    simulation::Environment.update();
    // bindings are matched with the objects by their locations, before anything gets moved
    if (false == m_bindings_loaded && simulation::is_ready)
        infra_load();
    // the templates are looked for in the background from the start, for the tools to have them at hand
    if (simulation::is_ready)
    {
        EditorIncludes.start();
        EditorIncludes.poll();
    }

    auto const deltarealtime = Timer::GetDeltaRenderTime();
    // the whole frame before, drawing included: one slow where its update wasn't took the time drawing
    if (deltarealtime > 0.15 && simulation::is_ready)
        WriteLog("Editor: slow frame before, " + std::to_string(static_cast<int>(deltarealtime * 1000.0)) + " ms in all", logtype::generic);

    // reconcile camera fly-mode with the real right-button state. ImGui is always fed the button
    // events (even when it captures the mouse), so io.MouseDown[1] is authoritative; if a release
    // was swallowed by an ImGui window while flying, force the editor out of fly-mode here so the
    // camera doesn't get stuck spinning with a hidden cursor.
    if (!ImGui::GetIO().MouseDown[1] && m_input.mouse.button(GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS)
    {
        m_input.mouse.button(GLFW_MOUSE_BUTTON_RIGHT, GLFW_RELEASE);
        Application.set_cursor(GLFW_CURSOR_NORMAL);
    }
    if (m_ortho_pan && !ImGui::GetIO().MouseDown[2])
        ortho_pan_stop();

    // same for the left button (brush / sculpt / click placement). the UI filter in the application
    // uses io.WantCaptureMouse from the previous frame, so a press on a panel the cursor has just
    // moved onto can leak into the viewport, and its release is then swallowed by the UI; the brush
    // would keep painting with the button up. by now ImGui has processed this frame's input, so
    // MouseDown is the real button state and MouseDownOwned tells whether the press hit the UI.
    // (pick callbacks queued by such a press are discarded separately, see viewport_click())
    if (mouseHold && (!ImGui::GetIO().MouseDown[0] || !viewport_click()))
    {
        mouseHold = false;
        m_dragging = false;
        m_input.mouse.button(GLFW_MOUSE_BUTTON_LEFT, GLFW_RELEASE);
    }
    terrain_history_step();
    steps.step("simulation");

    // fixed step render time routines (50 Hz)
    fTime50Hz += deltarealtime; // accumulate even when paused to keep frame reads stable
    while (fTime50Hz >= 1.0 / 50.0)
    {
#ifdef _WIN32
        Console::Update();
#endif
        m_userinterface->update();

        if (mouseHold)
        {
            // process continuous brush placement
            if(ui()->mode() == nodebank_panel::BRUSH)
                handle_brush_mouse_hold(GLFW_REPEAT, GLFW_MOUSE_BUTTON_LEFT);
        }
        else
        {
            // the button let go: the stroke's models make one step of the history
            end_brush_stroke();
        }

        // decelerate camera velocity with thresholding
        Camera.Velocity *= 0.65f;
        if (std::abs(Camera.Velocity.x) < 0.01)
            Camera.Velocity.x = 0.0;
        if (std::abs(Camera.Velocity.y) < 0.01)
            Camera.Velocity.y = 0.0;
        if (std::abs(Camera.Velocity.z) < 0.01)
            Camera.Velocity.z = 0.0;

        fTime50Hz -= 1.0 / 50.0;
 
    }

    steps.step("ui");
    // variable step routines
    update_camera(deltarealtime);
    steps.step("camera");

    // drop the selection if its layer was hidden or locked in the meantime
    if (m_node != nullptr && false == scene::Layers.editable(m_node))
    {
        m_node = nullptr;
        m_dragging = false;
        ui()->set_node(nullptr);
    }
    if (m_instance != 0 && false == scene::Layers.removable(m_instance))
    {
        select_include(0);
    }
    if (m_include.changed)
    {
        // a parameter of the selected include was changed in the node properties
        m_include.changed = false;
        apply_include();
    }
    if (false == m_include.active && false == m_gizmo_using)
    {
        m_include_gesture = false;
    }
    // the gizmo let go of a signal while it wasn't drawn
    if (false == m_gizmo_using)
        signal_gizmo_end();
    // models replaced after changes of includes are destroyed once the renderer can't have them among its pick candidates
    for (auto &retired : m_retired)
    {
        if (--retired.second <= 0)
        {
            simulation::Instances.purge(retired.first);
        }
    }
    m_retired.erase(std::remove_if(m_retired.begin(), m_retired.end(), [](std::pair<TAnimModel *, int> const &Retired) { return Retired.second <= 0; }), m_retired.end());

    simulation::Region->update_sounds();
    audio::renderer.update(Global.iPause ? 0.0 : deltarealtime);

    GfxRenderer->Update(deltarealtime);
    steps.step("renderer");

    simulation::is_ready = true;

    // note: the streamer is advanced centrally in the application main loop (so it runs in every
    // mode), using the published Global.pCamera; nothing to do here

    // the brush of the terrain works while the left mouse button is held
    if (terrain_brush() && mouseHold)
        handle_terrain_brush(deltarealtime);
    else
        m_terrain_stroke = false;
    if (m_terrain_open)
        draw_terrain_overlay();

    // --- geoportal orthophoto: streamed around the camera, drawn beneath the other overlays ---
    // chunks of the terrain come from the files and from the model: the imagery lying at guessed heights goes onto them
    // and so do the squares of the model it lies on meanwhile
    auto const resident{m_streamer.resident()};
    auto const waiting{m_nmt.waiting()};
    if (resident > m_ortho_resident || waiting < m_ortho_waiting)
    {
        m_orthophoto.ground_arrived();
        for (auto &layer : m_wms)
            layer->ground_arrived();
    }
    m_ortho_resident = resident;
    m_ortho_waiting = waiting;
    steps.step("terrain");
    orthophoto_zoom();
    area_grow();
    m_orthophoto.update(Camera.Pos);
    steps.step("orthophoto");
    update_wms_layers();
    steps.step("wms");
    nmt_update();
    keep_nmt_settings();
    steps.step("nmt");
    // what's drawn over the 3d view stays in it, the docks around it are see-through a little
    auto *background{ImGui::GetBackgroundDrawList(ImGui::GetMainViewport())};
    background->PushClipRect(ImVec2(editor_ui::view_clip_min().x, editor_ui::view_clip_min().y), ImVec2(editor_ui::view_clip_max().x, editor_ui::view_clip_max().y), true);
    draw_orthophoto();
    draw_orthophoto_failures();
    draw_nmt_pending();
    area_update();
    draw_download_area();
    steps.step("imagery");

    // the profile of a road, in a window of its own whichever part of the editor is open
    render_road_profile_window();

    // --- ImGuizmo: in-viewport transform gizmo for the selected node ---
    render_gizmo();
    // the tools, the gizmo modes and the axes over the 3d view
    render_viewport_overlays();
    m_ride.draw_hud();

    render_track_inspector();
    steps.step("inspector");
    if (ui()->mode() == nodebank_panel::TRACK)
    {
        draw_track_lines();
        draw_track_labels();
        draw_track_legend();
    }
    else if (Global.EditorOrtho && Global.EditorOrthoTracks > 1)
        draw_track_lines();
    if (selected_track())
        draw_track_overlay();
    if (route_active())
        draw_route_overlay();
    if (ui()->mode() == nodebank_panel::TRACK && m_track_tab == track_tab::straights)
        draw_straights_overlay();
    steps.step("track lines");
    if (ui()->mode() == nodebank_panel::TRACK)
    {
        if (m_track_box.active && false == ImGui::GetIO().MouseDown[0])
            finish_track_box();
        update_track_hover();
        steps.step("hover");
        point_drag_update();
        switch_slide_update();
        draw_switch_slide();
        if (m_track_tab == track_tab::turntable)
            draw_turntable_overlay();
        if (m_track_tab == track_tab::signals)
        {
            signal_refresh();
            signal_move_update();
            draw_signal_overlay();
        }
        if (m_track_tab == track_tab::catenary)
        {
            catenary_drag_update();
            draw_catenary_overlay();
        }
        m_parallel.draw_overlay();
        if (m_track_tab == track_tab::lineside)
        {
            m_hekto.draw_overlay();
            m_fouling.draw_overlay();
            m_vehicle.draw_overlay();
        }
        render_track_context();
        steps.step("context");
        update_build_tools();
        steps.step("laying");
        tape_update();
        update_track_intent();
        steps.step("intent");
        draw_track_hover();
        draw_track_set();
        draw_track_spread();
        draw_build_overlay();
        steps.step("laying drawn");
        draw_blade_tips();
        draw_stray_drives();
        draw_track_intent();
        draw_tape();
        steps.step("track drawn");
        m_speed.update();
        steps.step("speed");
        m_joints.update();
        steps.step("joints");
        m_norms.update();
        steps.step("norms");
        if (m_nmt_state.grade_lines_dirty)
        {
            m_nmt_state.grade_lines_dirty = false;
            grade_lines_store();
        }
        m_nmt_state.grade_line_replaced.clear();
        m_srk.update();
        kilometrage::follow(m_track_edits);
        m_km.update();
        steps.step("srk km");
        draw_track_hints();
        draw_empty_scenery_hint();
        draw_profile_overlay();
        draw_grade_line_pick();
        draw_infra_overlay();
        m_speed.draw_overlay();
        m_joints.draw_overlay();
        m_norms.draw_overlay();
        m_srk.draw_overlay();
        m_km.draw_overlay();
        steps.step("overlays");
    }
    else
    {
        draw_sweep_overlay();
        m_sweep.open = false;
        bend_drag_update();
        draw_bend_overlay();
    }
    m_gauge.update();
    m_gauge.render_windows();
    m_minimap.render_windows();
    render_track_names_window();

    // roads: trajectories of the lanes, and the tools of the road window
    update_road_tool();
    draw_road_overlay();
    render_crossing_fix();
    // a model clicked in the node bank with the select tool of the surroundings is the one inserted next: the insert tool takes over
    // with it. The select tool did nothing with the click, and the model went in only after the insert tool was chosen
    if (ui()->bank_picked() && current_work_area() == work_area::surroundings && ui()->mode() == nodebank_panel::MODIFY)
    {
        choose_edit_mode(nodebank_panel::ADD);
        ui()->set_status(STR_C("Insert: LMB puts the model clicked in the node bank where the cursor points"));
    }
    // the roads and the terrain are fields of work, their tools are drawn in the tool options window in place of the edit mode ones
    auto workspace{editor_ui::workspace::none};
    if (m_terrain_open)
        workspace = editor_ui::workspace::terrain;
    else if (m_power_open)
        workspace = editor_ui::workspace::power;
    else if (m_roadtool.window)
        workspace = editor_ui::workspace::roads;
    ui()->set_workspace(workspace);
    // the power lines: the poles and the lines over the view, what's under the cursor
    if (m_power_open)
        power_update();

    steps.step("roads");
    // --- array: the one made last is kept in line with its settings ---
    update_array();

    // --- area fill: outline overlay while the mode is active (its settings are drawn in the node bank window) ---
    if (ui()->mode() == nodebank_panel::FILL)
        draw_area_fill_outline();
    // --- the brush of models: the cross on the ground under the cursor, the circle of the brush of many ---
    if (ui()->mode() == nodebank_panel::BRUSH && false == ImGui::GetIO().WantCaptureMouse)
        draw_brush_cursor();
    background->PopClipRect();
    draw_ortho_compass();

    render_new_scenery_popup();
    render_open_scenery_popup();
    render_shortcuts_window();
    render_first_steps();
    render_nmt_banner();
    render_nmt_buried();
    render_empty_scenery_hint();
    render_outside_area_hint();
    render_switch_designer();
    render_environment_window();
    if (m_terrain_open)
        render_terrain_chunks_window();
    else
        m_chunklist.scanned = false; // the files are read again when the terrain is the field of work again
    render_orthophoto_window();
    draw_selection_overlay();
    render_context_menu();
    // the assumptions of the project read with the scenery; then the track geometry edited through the model: the project of the map,
    // the questions waiting for an answer
    setup_update();
    render_setup_window();
    model_update();
    render_model_windows();
    steps.step("windows");

    // --- ImGui: Editor Settings & History windows ---
    if(m_settings_open)
        render_settings();
    else
        m_settings_shown = 0;

    if(!m_change_history) return true;

    render_change_history();

    return true;
}

void editor_mode::render_settings()
{
    // a window of its own over the view, not a tab over the inspector which it hid
    place_floating("###settingswindow", m_settings_shown, 0);
    ImGui::SetNextWindowSize(ImVec2(440.0f * Global.ui_scale, 0.0f), ImGuiCond_FirstUseEver);
    if (ImGui::Begin((std::string(STR_C("Editor Settings")) + "###settingswindow").c_str(), &m_settings_open, ImGuiWindowFlags_NoCollapse))
    {
        // the names on the left, the fields on the right, as in the inspector of the tracks
        ImGui::SeparatorText(STR_C("Camera"));
        if (begin_fields("##settingsmovement", 0.45f))
        {
            field_row("Camera movement");
            std::array<char const *, 2> const schemes{STR_C("WSAD (new)"), STR_C("Arrows (legacy)")};
            int current = EditorSettings.movement() == editorSettings::movement_scheme::legacy ? 1 : 0;
            if (ImGui::Combo("##movement_scheme", &current, schemes.data(), static_cast<int>(schemes.size())))
            {
                EditorSettings.movement(current == 1 ? editorSettings::movement_scheme::legacy : editorSettings::movement_scheme::wsad);
                m_input.keyboard.apply_scheme();
                EditorSettings.save();
            }
            ImGui::EndTable();
        }
        // the speed of the camera, as in View > Camera speed
        render_camera_settings(true);

        ImGui::SeparatorText(STR_C("View"));
        ImGui::Checkbox(STR_C("Transform gizmo (ImGuizmo)"), &m_gizmo_enabled);
        if (begin_fields("##settingsview", 0.45f))
        {
            field_row("Colours of the editor");
            std::array<char const *, 4> const palettes{STR_C("Green, as the rest of the simulator"), STR_C("Amber, of the editor"), STR_C("Light, in the colour of the work mode"), STR_C("Dark, in the colour of the work mode")};
            int palette = std::clamp(EditorSettings.palette(), 0, 3);
            if (ImGui::Combo("##palette", &palette, palettes.data(), static_cast<int>(palettes.size())))
            {
                EditorSettings.palette(palette);
                EditorSettings.save();
            }
            ui::rest_description(STR_C("The light and the dark colours lay the editor out as islands over the view: the docks are taken apart and their windows float. Back in the green or the amber colours the windows go back to the docks they had before."));
            ImGui::EndTable();
        }

        // the terrain made of the terrain model by itself, as the layers and the download area have it
        ImGui::SeparatorText(STR_C("Terrain"));
        render_terrain_loading();

        // the tracks laid and edited through the model of the track geometry, a trial: off, as the editor was
        ImGui::SeparatorText(STR_C("Tracks"));
        // what the scenery is drawn to: the norms, the speed, the gauge, the rail
        if (ImGui::Button(STR_C("Assumptions of the project...")))
        {
            m_setup_edit = setup_now();
            m_setup_window = true;
        }
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("%s", STR_C("What the scenery is drawn to: the norms, the speed of the line, the traffic, the track, the gauge and the rail; the defaults of the tools"));
        {
            bool model{EditorSettings.model_editing()};
            if (ImGui::Checkbox(STR_C("Editing on the model (trial)"), &model))
            {
                EditorSettings.model_editing(model);
                EditorSettings.save();
            }
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("%s", STR_C("A line laid in the straights, or applied by the route design, becomes a line of the model of the track geometry: its tracks are made by the model, "
                                              "its edits checked against the norms and refused with the reasons, the project of the map kept next to it.\n"
                                              "The tracks there were stay as they are, edited the old way. Off, the editor works as it did"));
            // taken when a scenery is opened: changed meanwhile, the model and the scene would go out of step
            if (model != model_taken())
                ImGui::TextDisabled("%s", STR_C("Takes effect with the next scenery opened"));
            if (auto const error{model_error()}; model && false == error.empty())
                ImGui::TextColored(ImVec4(1.0f, 0.6f, 0.2f, 1.0f), "%s", format(STR_C("The project of the map can't be opened: %s"), error.c_str()).c_str());
        }

        // as the history of the changes has it
        ImGui::SeparatorText(STR_C("Surroundings"));
        if (begin_fields("##settingsplacement", 0.45f))
        {
            render_placement_distance(true);
            ImGui::EndTable();
        }
    }
    ImGui::End();
}

// the terrain of the terrain model made by itself: under the tracks as they're laid, as the layers window has it, and around the
// camera within the download area, as the settings of the orthophoto have it
void editor_mode::render_terrain_loading()
{
    if (ImGui::Checkbox(STR_C("Terrain of the model right away while laying"), &m_nmt_state.grow))
    {
        EditorSettings.terrain_while_laying(m_nmt_state.grow);
        EditorSettings.save();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", STR_C("Where the terrain of the scenery ends, the terrain model is made under the tracks as they're laid, around the cursor from the first point placed; "
                                      "the chunks there are stay as they are. Off, it's made only when asked for"));
    // as it is for the scenery open: off after the answer Without terrain, and ticked, on again and kept so in the settings
    if (bool area{nmt_area()}; ImGui::Checkbox(STR_C("The terrain of the scenery around the camera"), &area))
    {
        m_nmt_state.declined = false;
        EditorSettings.terrain_model().area = area;
        EditorSettings.save();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", STR_C("Makes the terrain from the terrain model within the area, around the camera wherever it goes,\n"
                                      "a chunk at a time while the editor is idle. The terrain there is already isn't touched.\n"
                                      "The chunks made wait in memory until the scenery is saved (Ctrl+S)."));
    if (m_orthophoto.area().empty())
    {
        ImGui::SameLine();
        ImGui::TextDisabled("%s", STR_C("(within the download area, there is none)"));
    }
    // no question asked: the terrain of a new scenery comes as its first track is laid, unless this is off
    bool offer{EditorSettings.terrain_offer()};
    if (ImGui::Checkbox(STR_C("The terrain loaded by itself as the first track of a new scenery is laid"), &offer))
    {
        EditorSettings.terrain_offer(offer);
        EditorSettings.save();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", STR_C("In the background, where the scenery lies on the map; the panel of the laying tells it, with the button to go without it"));
}

namespace
{
    // point spacings offered for the chunks, as the user reads them
    char const *spacing_label(float const Spacing)
    {
        return Spacing < 0.75f ? "0.5 m" : Spacing < 1.5f ? "1 m" : Spacing < 3.f ? "2 m" : "5 m";
    }

    // the newest imagery, or the newest taken up to the end of the year chosen; true when another one is chosen
    bool orthophoto_year_combo(int &Year)
    {
        int const thisyear = static_cast<int>(std::chrono::year_month_day{std::chrono::floor<std::chrono::days>(std::chrono::system_clock::now())}.year());
        std::string const label = Year != 0 ? std::to_string(Year) : std::string(STR_C("Newest"));
        auto chosen{false};
        if (false == ImGui::BeginCombo("##orthophotoyear", label.c_str()))
            return false;
        if (ImGui::Selectable(STR_C("Newest"), Year == 0))
        {
            Year = 0;
            chosen = true;
        }
        for (int year = thisyear; year >= editor_orthophoto::oldest_year; --year)
        {
            if (ImGui::Selectable(std::to_string(year).c_str(), Year == year))
            {
                Year = year;
                chosen = true;
            }
        }
        ImGui::EndCombo();
        return chosen;
    }

    bool spacing_combo(char const *Label, float &Spacing)
    {
        bool changed = false;
        ImGui::SetNextItemWidth(120.0f);
        if (ImGui::BeginCombo(Label, spacing_label(Spacing)))
        {
            for (auto const spacing : heightmap::spacings)
                if (ImGui::Selectable(spacing_label(spacing), spacing == Spacing))
                {
                    Spacing = spacing;
                    changed = true;
                }
            ImGui::EndCombo();
        }
        return changed;
    }

    // the kinds of the grass palette as a combo, the chosen one by its index; true when another one is chosen
    bool grass_kind_combo(char const *Label, int &Kind, std::vector<heightmap::grass_def> const &Kinds)
    {
        if (Kinds.empty())
            return false;
        Kind = std::clamp(Kind, 0, static_cast<int>(Kinds.size()) - 1);
        auto chosen{false};
        ImGui::SetNextItemWidth(160.0f);
        if (false == ImGui::BeginCombo(Label, Kinds[Kind].name.c_str()))
            return false;
        for (int i = 0; i < static_cast<int>(Kinds.size()); ++i)
        {
            ImGui::PushID(i);
            if (ImGui::Selectable(Kinds[i].name.c_str(), i == Kind))
            {
                Kind = i;
                chosen = true;
            }
            ImGui::PopID();
        }
        ImGui::EndCombo();
        return chosen;
    }

} // namespace

void editor_mode::render_terrain_ui()
{
    if (false == m_streamer.active())
    {
        ImGui::TextUnformatted(STR_C("The scenery has no terrain yet"));
        // the terrain model makes the terrain itself
        auto const model{ImGui::CollapsingHeader(STR_C("Terrain model (NMT)"), ImGuiTreeNodeFlags_DefaultOpen)};
        item_tooltip("The terrain made from the terrain model of the map (NMT): where the scenery lies on the map, and the chunks made from the real ground there");
        if (model)
            render_nmt_ui();
        ImGui::Spacing();
        ImGui::TextDisabled("%s", STR_C("Or without the real ground:"));
        if (ImGui::Button(STR_C("Make an empty, flat terrain")))
            ensure_terrain();
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("%s", STR_C("Kept in the folder terrain/<name of the scenery>/ and written there with the scenery (Ctrl+S)"));
        return;
    }
    // the real terrain first, open: the tracks put onto it from there
    if (nmt_busy())
        ImGui::SetNextItemOpen(true);
    auto const model{ImGui::CollapsingHeader(STR_C("Terrain model (NMT)"), ImGuiTreeNodeFlags_DefaultOpen)};
    item_tooltip("The terrain made from the terrain model of the map (NMT): where the scenery lies on the map, and the chunks made from the real ground there");
    if (model)
        render_nmt_ui();

    // the tools are chosen in the toolbar, here are the settings of the one chosen and nothing of the others
    render_terrain_tool_panel();

    // what the tools share: the modifiers the tracks make, the drawing and the files
    render_terrain_modifiers_panel();
    render_terrain_files_panel();
    if (false == m_terrain_status.empty())
        ImGui::TextWrapped("%s", m_terrain_status.c_str());
}

void editor_mode::render_terrain_tool_panel()
{
    switch (m_terrain_tool)
    {
    case terrain_tool::none:
        ImGui::TextWrapped("%s", STR_C("Select: LMB picks the models, as in the surroundings. The settings of a terrain tool show here once it's chosen in the toolbar."));
        break;
    case terrain_tool::chunks:
        render_terrain_chunks_panel();
        break;
    case terrain_tool::spacing:
        render_terrain_spacing_panel();
        break;
    case terrain_tool::paint:
        render_terrain_brush_panel();
        render_terrain_materials_panel();
        break;
    case terrain_tool::grass:
        render_terrain_brush_panel();
        ImGui::SeparatorText(STR_C("Grass"));
        render_grass_ui();
        break;
    case terrain_tool::holes:
        render_terrain_brush_panel();
        ImGui::SeparatorText(STR_C("Holes"));
        ImGui::TextWrapped("%s", STR_C("Openings in the ground for the portals of tunnels, cuttings under bridges and the like. "
                                       "With the Holes tool LMB cuts the ground under the brush and Shift+LMB closes it; "
                                       "the brush stays on the ground also over an opening. An area outlined with the Fill tool can be cut or closed in the Fill section."));
        ImGui::TextDisabled("%s", STR_C("The holes follow the ground every metre (every grid point of finer chunks), whatever the drawn grid"));
        break;
    case terrain_tool::fill:
        // the material of the fill is chosen in the palette
        render_terrain_materials_panel();
        render_terrain_fill_panel();
        break;
    case terrain_tool::fields:
        // the material of the field is chosen in the palette
        render_terrain_materials_panel();
        ImGui::SeparatorText(STR_C("Fields"));
        render_fields_ui();
        break;
    case terrain_tool::water:
        render_terrain_water_panel();
        break;
    default:
        // sculpt, smooth, level, restore: the brush alone
        render_terrain_brush_panel();
        break;
    }
}

void editor_mode::render_terrain_chunks_panel()
{
    ImGui::SeparatorText(STR_C("Chunks"));
    if (spacing_combo(STR_C("Point spacing of new chunks##Point spacing"), m_terrain_spacing))
        m_streamer.default_spacing(m_terrain_spacing);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", STR_C("Spacing of the grid points of the chunks made.\n"
                                "A chunk is 250 x 250 m; finer grids take more memory and time to draw."));
    ImGui::SetNextItemWidth(120.0f);
    ImGui::InputFloat(STR_C("Base height (m)"), &m_terrain_baseheight, 0.0f, 0.0f, "%.2f");
    item_tooltip("Height in metres of a chunk made where there's no ground under it at all; a chunk with ground under a part of it carries the nearest ground on level instead");
    ImGui::SetNextItemWidth(120.0f);
    ImGui::InputInt(STR_C("Chunks along a side"), &m_terrain_add_count);
    m_terrain_add_count = std::clamp(m_terrain_add_count, 1, 8);
    item_tooltip("Chunks along each side of the square Add around the camera makes, 1 to 8: 3 makes 3 x 3 chunks of 250 m around the chunk under the camera");
    ImGui::SameLine();
    if (ImGui::Button(STR_C("Add around the camera")))
        add_chunks_around(m_terrain_add_count);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", STR_C("Makes the chunks missing around the camera, shaped as the ground under them"));
    if (ImGui::Button(STR_C("List of the chunks...")))
        m_chunklist.open = true;
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", STR_C("All the chunks of the terrain with the files they're kept in and their triangles;\n"
                                "a double click on a chunk takes the camera to it"));
    render_terrain_conversion();
    if (dynamic_cast<TAnimModel *>(m_node) != nullptr)
    {
        if (ImGui::Button(STR_C("Capture the selected model as terrain")))
            capture_terrain();
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("%s", STR_C("The chunks under the model take its shape, and the model is removed"));
    }
}

void editor_mode::render_terrain_spacing_panel()
{
    ImGui::SeparatorText(STR_C("Chunk resolution"));
    // chunks removed since are no longer selected
    for (auto it = m_terrain_selection.begin(); it != m_terrain_selection.end();)
        it = m_streamer.exists(*it) ? std::next(it) : m_terrain_selection.erase(it);
    if (m_terrain_selection.empty())
    {
        ImGui::TextWrapped("%s", STR_C("No chunk selected. With the Point spacing tool LMB selects the clicked chunk, Ctrl+LMB adds one or takes it away."));
        return;
    }
    bool coarser = false;
    std::size_t points = 0;
    std::size_t after = 0;
    int const cells = heightmap::cells_for(m_terrain_convert_spacing);
    ImGui::BeginChild("##chunkselection", ImVec2(0.0f, ImGui::GetTextLineHeightWithSpacing() * std::min<float>(6.0f, static_cast<float>(m_terrain_selection.size()) + 0.5f)), true);
    for (auto const &key : m_terrain_selection)
    {
        auto const centre = heightmap::chunk_corner(key) + glm::dvec2{heightmap::chunk_size * 0.5};
        auto const *chunk = m_streamer.terrain_at(centre.x, centre.y);
        if (chunk == nullptr)
        {
            ImGui::TextDisabled(STR_C("%d,%d: not loaded"), key.first, key.second);
            continue;
        }
        auto const &data = chunk->data();
        coarser |= cells < data.cells;
        points += static_cast<std::size_t>(data.side()) * data.side();
        after += static_cast<std::size_t>(cells + 1) * (cells + 1);
        auto const paint = data.paint > 0 ? format(STR_C(", paint every %.2f m"), heightmap::chunk_size / data.paint) : std::string(STR_C(", one material"));
        auto const touchups = data.adjust.empty() ? std::string() : std::string(STR_C(", touch-ups"));
        ImGui::Text("%d,%d: %s%s%s", key.first, key.second, spacing_label(static_cast<float>(data.spacing())), paint.c_str(), touchups.c_str());
    }
    ImGui::EndChild();
    spacing_combo(STR_C("Convert to"), m_terrain_convert_spacing);
    item_tooltip("The point spacing the selected chunks get: the distance between the points of their grid, in metres");
    ImGui::SameLine();
    if (ImGui::Button(STR_C("Convert")))
        convert_selected_chunks();
    item_tooltip("Gives the selected chunks the point spacing chosen beside it; Ctrl+Z takes it back");
    ImGui::SameLine();
    if (ImGui::Button(STR_C("Clear the selection")))
        m_terrain_selection.clear();
    item_tooltip("No chunk selected any more; the chunks themselves stay as they are");
    if (ImGui::Button(STR_C("Remove the selected (Del)")))
        remove_selected_chunks();
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", STR_C("Takes the selected chunks out of the terrain of the scenery, and out of its files on save; Ctrl+Z brings them back"));
    ImGui::Checkbox(STR_C("Paint every 0.5 m with 0.5 m spacing"), &m_terrain_convert_paint);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", STR_C("Chunks converted to 0.5 m get their paint samples every 0.5 m as well (every metre otherwise),\n"
                                "so the materials can be painted as finely as the ground is shaped"));
    if (points > 0)
        ImGui::TextDisabled(STR_C("Grid points: %zu -> %zu"), points, after);
    if (coarser)
        ImGui::TextWrapped("%s", STR_C("A coarser grid can't hold the shapes smaller than its spacing: they're averaged out. "
                                       "The edges of the chunks keep their heights, so the neighbours still meet them. Ctrl+Z takes it back."));
}

void editor_mode::render_terrain_brush_panel()
{
    ImGui::SeparatorText(STR_C("Brush"));
    auto const holes{m_terrain_tool == terrain_tool::holes};
    ImGui::SetNextItemWidth(120.0f);
    ImGui::DragFloat(STR_C("Radius (m)"), &m_terrain_brush_radius, 0.25f, 0.5f, 500.0f, "%.1f");
    m_terrain_brush_radius = std::max(0.5f, m_terrain_brush_radius);
    item_tooltip(holes ? "Radius of the brush in metres, the circle drawn on the ground: all of the ground within it is cut or closed"
                       : "Radius of the brush in metres, the circle drawn on the ground: the full effect in the middle, fading to nothing at the rim");
    // a hole is cut or not: the strength means nothing to it
    if (false == holes)
    {
        ImGui::SetNextItemWidth(120.0f);
        ImGui::DragFloat(STR_C("Strength"), &m_terrain_brush_strength, 0.05f, 0.05f, 50.0f, m_terrain_tool == terrain_tool::sculpt ? "%.2f m/s" : "%.2f");
        m_terrain_brush_strength = std::max(0.05f, m_terrain_brush_strength);
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("%s", STR_C("Sculpting: metres per second at the middle of the brush; smoothing, levelling, painting and restoring: how fast they work"));
    }
    if (m_terrain_tool == terrain_tool::sculpt || m_terrain_tool == terrain_tool::smooth || m_terrain_tool == terrain_tool::level)
    {
        auto touchup = m_streamer.touch_up();
        if (ImGui::Checkbox(STR_C("Touch up over the tracks"), &touchup))
            m_streamer.touch_up(touchup);
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("%s", STR_C("On: the brush shapes the terrain as it's seen, also where the tracks (modifiers) shape it;\n"
                                    "the changes there are kept as touch-ups over the modifiers, and stay when the track changes.\n"
                                    "The Restore tool takes them back.\n"
                                    "Off: the brush shapes only the ground under the modifiers, the tracks keep their formation and slopes."));
    }
    if (m_terrain_tool != terrain_tool::level)
        return;
    ImGui::SeparatorText(STR_C("Target height"));
    ImGui::SetNextItemWidth(120.0f);
    ImGui::DragFloat(STR_C("Target height (m)"), &m_terrain_target, 0.05f, -1000.0f, 5000.0f, "%.2f");
    item_tooltip("The height in metres the brush leads the ground to, as the heights of the scenery go; drawn as a ring at the brush with the difference from the ground");
    ImGui::SameLine();
    if (ImGui::Button(m_terrain_picking ? STR_C("Click in the view...") : STR_C("Pick")))
        m_terrain_picking = false == m_terrain_picking;
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", STR_C("The next click takes the height of whatever is under the cursor: terrain, a track, a model.\nCtrl+LMB does the same at any time"));
    char const *modes[]{STR_C("Raise and lower"), STR_C("Only raise"), STR_C("Only lower")};
    ImGui::SetNextItemWidth(160.0f);
    ImGui::Combo("##levelmode", &m_terrain_level_mode, modes, IM_ARRAYSIZE(modes));
    item_tooltip("Which ground the brush changes: all of it, only the ground lower than the target height (raised to it), or only the ground higher than it (lowered to it)");
    ImGui::Checkbox(STR_C("Target where the stroke starts"), &m_terrain_target_from_stroke);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", STR_C("Each stroke takes the height of the terrain under the cursor where it starts as its target,\nand drags it along: the ground stroked over is levelled with that point"));
}

void editor_mode::render_terrain_materials_panel()
{
    ImGui::SeparatorText(STR_C("Materials"));
    auto const &layers{m_streamer.manifest().layers};
    m_terrain_layer = std::clamp(m_terrain_layer, 0, static_cast<int>(layers.size()) - 1);
    for (std::size_t i = 0; i < layers.size(); ++i)
    {
        auto label{layers[i].size > 0.f ? format("%zu: %s (%.1f m)", i, layers[i].material.c_str(), layers[i].size) : format("%zu: %s", i, layers[i].material.c_str())};
        if (layers[i].rotation != 0.f)
            label += format(STR_C(", turned %.0f°"), layers[i].rotation);
        if (ImGui::Selectable(label.c_str(), static_cast<int>(i) == m_terrain_layer))
            m_terrain_layer = static_cast<int>(i);
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("%s", STR_C("New chunks are covered with the first material. A texture dragged from the browser onto an entry of the palette takes its place"));
        // a material dropped on an entry takes its place, on every chunk painted with it
        std::string dropped;
        if (material_drop(dropped))
            m_streamer.layer_material(static_cast<std::uint16_t>(i), dropped);
    }
    if (false == layers.empty())
    {
        // the values are kept while dragged and given to the palette once the dragging ends;
        // read back from the palette every frame, the release would hand it the old value
        if (false == m_terrain_layer_size_dragged)
            m_terrain_layer_size = layers[m_terrain_layer].size;
        ImGui::SetNextItemWidth(120.0f);
        ImGui::DragFloat(STR_C("Repeats every (m)"), &m_terrain_layer_size, 0.1f, 0.0f, 200.0f, "%.1f");
        m_terrain_layer_size_dragged = ImGui::IsItemActive();
        if (ImGui::IsItemDeactivatedAfterEdit())
            m_streamer.layer_size(static_cast<std::uint16_t>(m_terrain_layer), m_terrain_layer_size);
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("%s", STR_C("Metres the textures of the chosen material repeat at; 0: as the material gives it, or 8 m"));
        if (false == m_terrain_layer_rotation_dragged)
            m_terrain_layer_rotation = layers[m_terrain_layer].rotation;
        ImGui::SetNextItemWidth(120.0f);
        ImGui::SliderFloat(STR_C("Turned by (deg)"), &m_terrain_layer_rotation, -180.0f, 180.0f, "%.0f");
        m_terrain_layer_rotation_dragged = ImGui::IsItemActive();
        if (ImGui::IsItemDeactivatedAfterEdit())
            m_streamer.layer_rotation(static_cast<std::uint16_t>(m_terrain_layer), m_terrain_layer_rotation);
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("%s", STR_C("Angle the textures of the chosen material are turned by, on every chunk painted with it.\n"
                                    "Ctrl+click to type it. To have the material turned in one place only, fill it there with an angle of its own."));
    }
    texture_field(STR_C("Material"), 160.0f, m_terrain_material, IM_ARRAYSIZE(m_terrain_material), terrain_texture_offer(nullptr));
    item_tooltip("A texture or a material to add to the palette: chosen from the list, or dragged from the texture browser");
    ImGui::SameLine();
    if (ImGui::Button(STR_C("Add to the palette")) && m_terrain_material[0] != '\0')
        m_terrain_layer = m_streamer.layer(m_terrain_material, m_terrain_material_size);
    item_tooltip("Puts the material beside it in the palette and chooses it; one the palette has already is only chosen");
    ImGui::TextDisabled("%s", STR_C("A chunk holds up to 8 materials"));
}

void editor_mode::render_terrain_fill_panel()
{
    ImGui::SeparatorText(STR_C("Fill"));
    auto const &layers{m_streamer.manifest().layers};
    if (false == layers.empty())
    {
        auto const &chosen{layers[std::clamp(m_terrain_layer, 0, static_cast<int>(layers.size()) - 1)]};
        ImGui::Text(STR_C("Material: %s (chosen in the palette above)"), chosen.material.c_str());
    }
    ImGui::Text(STR_C("Outline: %zu points"), m_paint_outline.size());
    item_tooltip("LMB adds a point of the outline, Shift+LMB takes the last one back; from the third point on it's closed");
    ImGui::SetNextItemWidth(120.0f);
    ImGui::DragFloat(STR_C("Edge blur (m)"), &m_paint_feather, 0.1f, 0.0f, 100.0f, m_paint_feather > 0.0f ? "%.1f" : STR_C("sharp"));
    m_paint_feather = std::max(0.0f, m_paint_feather);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", STR_C("Metres across the outline the material blends in over, half of them inside the area.\n"
                                "0: a sharp edge, as sharp as the paint samples go: every metre, or every 0.5 m in chunks converted to 0.5 m with fine paint"));
    ImGui::SetNextItemWidth(120.0f);
    ImGui::SliderFloat(STR_C("Texture turned by (deg)"), &m_paint_rotation, -180.0f, 180.0f, "%.0f");
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", STR_C("The area gets the material turned by this angle: an entry of the palette with the material at that angle\n"
                                "is used, or added. Ctrl+click to type it"));
    ImGui::BeginDisabled(m_paint_outline.size() < 3 || layers.empty());
    if (ImGui::Button(STR_C("Fill the area")))
        fill_terrain_area();
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
        ImGui::SetTooltip("%s", STR_C("Paints the material chosen in the palette within the outline, which is used up then; it takes an outline of 3 points at least"));
    ImGui::SameLine();
    if (ImGui::Button(STR_C("Clear the outline##fill")))
    {
        m_paint_outline.clear();
        m_patch_reoutline.clear();
    }
    item_tooltip("Drops all the points of the outline");
    render_terrain_outline_tools();
}

void editor_mode::render_terrain_outline_tools()
{
    // the outline of the fill for the holes and the grass
    std::vector<glm::dvec2> outline;
    for (auto const &point : m_paint_outline)
        outline.emplace_back(point.x, point.z);
    ImGui::SeparatorText(STR_C("Hole within the outline"));
    ImGui::BeginDisabled(outline.size() < 3);
    if (ImGui::Button(STR_C("Cut a hole")))
    {
        auto const cut = m_streamer.cut(outline, true);
        m_terrain_status = cut ? std::string(STR_C("Hole cut in the outlined area")) : std::string(STR_C("Nothing cut: no chunk under the outline"));
        if (cut)
        {
            ground_tiles.clear();
            forget_ground_shapes();
        }
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", STR_C("Cuts the ground within the outline away, e.g. for the portal of a tunnel"));
    ImGui::SameLine();
    if (ImGui::Button(STR_C("Close the hole")))
    {
        auto const closed = m_streamer.cut(outline, false);
        m_terrain_status = closed ? std::string(STR_C("Hole closed in the outlined area")) : std::string(STR_C("No hole under the outline"));
        if (closed)
        {
            ground_tiles.clear();
            forget_ground_shapes();
        }
    }
    item_tooltip("Closes the holes within the outline cut by hand; the holes under the fields stay, a field is closed by giving it back to the terrain");
    ImGui::EndDisabled();

    ImGui::SeparatorText(STR_C("Grass within the outline"));
    auto const &grasskinds = m_streamer.grass_kinds();
    if (false == grasskinds.empty())
    {
        grass_kind_combo(STR_C("Kind of grass##fill"), m_grass_kind, grasskinds);
        item_tooltip("The kind of the grass palette grown within the outline, the one the Grass tool grows as well");
    }
    ImGui::BeginDisabled(outline.size() < 3);
    ImGui::BeginDisabled(grasskinds.empty());
    if (ImGui::Button(STR_C("Grow grass")))
    {
        auto const kind = static_cast<std::uint16_t>(std::clamp(m_grass_kind, 0, std::max(0, static_cast<int>(grasskinds.size()) - 1)));
        m_terrain_status = m_streamer.grass(outline, kind, false) ? format(STR_C("Grass grown: %s"), grasskinds[kind].name.c_str())
                                                                : std::string(STR_C("Nothing grown: no chunk under the outline, or no room for another kind of grass"));
    }
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
        ImGui::SetTooltip("%s", STR_C("Grows the kind of grass chosen above within the outline; the grass palette is made with the Grass tool"));
    ImGui::EndDisabled();
    ImGui::SameLine();
    if (ImGui::Button(STR_C("Clear the grass")))
        m_terrain_status = m_streamer.grass(outline, 0, true) ? std::string(STR_C("Grass taken away from the outlined area")) : std::string(STR_C("No grass under the outline"));
    item_tooltip("Takes all the grass away within the outline, whatever its kind");
    ImGui::EndDisabled();
}

void editor_mode::render_terrain_water_panel()
{
    ImGui::SeparatorText(STR_C("Water"));
    ImGui::Text(STR_C("Outline: %zu points"), m_water_points.size());
    item_tooltip("LMB adds a point of the shore, Shift+LMB takes the last one back");
    ImGui::SetNextItemWidth(120.0f);
    if (ImGui::DragFloat(STR_C("Level (m)"), &m_water_level, 0.01f, -1000.0f, 5000.0f, "%.2f"))
        m_water_level_edited = true;
    item_tooltip("Height of the surface of the new water in metres, as the heights of the scenery go; the lowest point of the shore clicked, unless changed here");
    texture_field(STR_C("Material##water"), 160.0f, m_water_material, IM_ARRAYSIZE(m_water_material), terrain_texture_offer(STR_C("The default water material")));
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip(STR_C("The default one: %s, the water material of the terrain"), m_streamer.manifest().water_material.c_str());
    ImGui::BeginDisabled(m_water_points.size() < 3);
    if (ImGui::Button(STR_C("Make the water")))
    {
        auto water{m_streamer.water()};
        heightmap::water_body body;
        body.name = format("water %zu", water.size() + 1);
        body.level = m_water_level;
        body.material = m_water_material;
        for (auto const &point : m_water_points)
            body.outline.emplace_back(point.x, point.z);
        water.push_back(std::move(body));
        m_streamer.water(std::move(water));
        m_water_selected = static_cast<int>(m_streamer.water().size()) - 1;
        m_water_points.clear();
        m_water_level_edited = false;
    }
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
        ImGui::SetTooltip("%s", STR_C("A body of water within the outline at the level above, put on the list below; it takes an outline of 3 points at least"));
    ImGui::SameLine();
    if (ImGui::Button(STR_C("Clear the outline")))
    {
        m_water_points.clear();
        m_water_level_edited = false;
    }
    item_tooltip("Drops all the points of the outline; the level is taken from the shore again");
    render_terrain_water_list();
}

void editor_mode::render_terrain_water_list()
{
    auto const &water{m_streamer.water()};
    if (false == water.empty())
        ImGui::SeparatorText(STR_C("Bodies of water"));
    std::optional<std::size_t> removed;
    std::optional<std::pair<std::size_t, std::string>> dropped;
    for (std::size_t i = 0; i < water.size(); ++i)
    {
        ImGui::PushID(static_cast<int>(i));
        auto const material = water[i].material.empty() ? std::string(STR_C("default material")) : water[i].material;
        if (ImGui::Selectable(format(STR_C("%s, %.2f m, %zu points, %s"), water[i].name.c_str(), water[i].level, water[i].outline.size(), material.c_str()).c_str(), static_cast<int>(i) == m_water_selected))
            m_water_selected = static_cast<int>(i);
        item_tooltip("Chooses this water, its level and material are changed below; a texture dragged from the browser onto it becomes its material");
        // a texture dropped on an entry becomes the material of that water
        std::string name;
        if (material_drop(name))
            dropped = std::make_pair(i, name);
        ImGui::PopID();
    }
    if (dropped)
    {
        auto changed{water};
        changed[dropped->first].material = dropped->second;
        m_streamer.water(std::move(changed));
        m_water_selected = static_cast<int>(dropped->first);
        m_water_material_of = -1;
    }
    if (m_water_selected >= 0 && m_water_selected < static_cast<int>(water.size()))
    {
        // the level is changed in the water once the dragging ends
        if (false == m_water_level_dragged)
            m_water_selected_level = static_cast<float>(water[m_water_selected].level);
        ImGui::SetNextItemWidth(120.0f);
        ImGui::DragFloat(STR_C("Level of the chosen (m)"), &m_water_selected_level, 0.01f, -1000.0f, 5000.0f, "%.2f");
        m_water_level_dragged = ImGui::IsItemActive();
        if (ImGui::IsItemDeactivatedAfterEdit())
        {
            auto changed{water};
            changed[m_water_selected].level = m_water_selected_level;
            m_streamer.water(std::move(changed));
        }
        item_tooltip("Height of the surface of the chosen water in metres, as the heights of the scenery go; changed once the dragging ends");
        // the material and the repeat of its texture, changed once the field is left (or a texture dropped on it)
        if (m_water_material_of != m_water_selected)
        {
            std::snprintf(m_water_selected_material, sizeof(m_water_selected_material), "%s", water[m_water_selected].material.c_str());
            m_water_selected_size = water[m_water_selected].size;
            m_water_material_of = m_water_selected;
        }
        bool retexture = false;
        retexture |= texture_field(STR_C("Material of the chosen"), 160.0f, m_water_selected_material, IM_ARRAYSIZE(m_water_selected_material), terrain_texture_offer(STR_C("The default water material")));
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip(STR_C("Chosen from the textures, or dragged from the texture browser.\nThe default one: %s, the water material of the terrain"), m_streamer.manifest().water_material.c_str());
        ImGui::SetNextItemWidth(120.0f);
        ImGui::DragFloat(STR_C("Texture repeats every (m)##water"), &m_water_selected_size, 0.1f, 0.0f, 500.0f, "%.1f");
        m_water_selected_size = std::max(0.0f, m_water_selected_size);
        retexture |= ImGui::IsItemDeactivatedAfterEdit();
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("%s", STR_C("Metres the texture of the water repeats at; 0: as the material gives it, or 8 m"));
        if (retexture)
        {
            auto changed{water};
            changed[m_water_selected].material = m_water_selected_material;
            changed[m_water_selected].size = m_water_selected_size;
            m_streamer.water(std::move(changed));
        }
        if (ImGui::Button(STR_C("Remove the chosen water")))
            removed = static_cast<std::size_t>(m_water_selected);
        item_tooltip("Takes the chosen body of water out of the terrain");
    }
    if (removed)
    {
        auto changed{water};
        changed.erase(changed.begin() + *removed);
        m_streamer.water(std::move(changed));
        m_water_selected = -1;
        m_water_material_of = -1;
    }
    // the material of the bodies of water which don't name their own
    auto defaultmaterial{m_streamer.manifest().water_material};
    auto const redefault{texture_field(STR_C("Default water material"), 160.0f, defaultmaterial, terrain_texture_offer(nullptr))};
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", STR_C("Material of the bodies of water which don't name their own"));
    if (redefault)
        m_streamer.water_material(defaultmaterial);
}

void editor_mode::render_terrain_modifiers_panel()
{
    auto const open{ImGui::CollapsingHeader(STR_C("Modifiers"))};
    item_tooltip("The shapes the tracks give the terrain: their formation, embankments and cuttings, made by the vertical profile of the tracks");
    if (false == open)
        return;
    auto const &modifiers{m_streamer.modifiers()};
    if (modifiers.empty())
        ImGui::TextWrapped("%s", STR_C("None. The vertical profile of the tracks makes them: the terrain follows the formation and the slopes of the route."));
    std::optional<std::string> removed;
    std::optional<std::string> baked;
    for (auto const &modifier : modifiers)
    {
        ImGui::PushID(modifier.name.c_str());
        ImGui::TextUnformatted(format(STR_C("%s, %zu points"), modifier.name.c_str(), modifier.points.size()).c_str());
        ImGui::SameLine();
        if (ImGui::SmallButton(STR_C("Bake")))
            baked = modifier.name;
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("%s", STR_C("The ground keeps the shape the modifier gives it, and the modifier is removed:\n"
                                    "from then on the terrain there is shaped by hand like anywhere else, and no longer follows the track"));
        ImGui::SameLine();
        if (ImGui::SmallButton(STR_C("Remove")))
            removed = modifier.name;
        item_tooltip("Takes the modifier away: the ground there goes back to its shape under it, without the formation and the slopes of the track");
        ImGui::PopID();
    }
    if (auto const touchups = m_streamer.touched_up(); touchups > 0)
        ImGui::TextDisabled(STR_C("Touch-ups over the modifiers: %zu points (of the chunks in memory)"), touchups);
    if (baked)
    {
        m_streamer.bake_modifier(*baked);
        ground_tiles.clear();
        forget_ground_shapes();
    }
    if (removed)
    {
        m_streamer.remove_modifier(*removed);
        ground_tiles.clear();
        forget_ground_shapes();
    }
    render_natural_slopes_ui();
}

void editor_mode::render_terrain_files_panel()
{
    auto const files{format(STR_C("Folder: %s"), m_streamer.directory().c_str()) + "\n" + format(STR_C("Chunks in memory: %zu%s"), m_streamer.resident(), m_streamer.modified() ? STR_C(", changes not saved yet") : "")};
    auto const drawing{ImGui::CollapsingHeader(STR_C("Drawing and files"))};
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", files.c_str());
    if (false == drawing)
        return;
    ImGui::TextDisabled("%s", files.c_str());
    auto detail{m_streamer.detail()};
    ImGui::SetNextItemWidth(160.0f);
    if (ImGui::SliderFloat(STR_C("Detail"), &detail, 30.0f, 400.0f, "%.0f"))
        m_streamer.detail(detail);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", STR_C("How far the full grid of the chunks reaches: metres of distance per metre of the drawn grid. Further away the grid is coarser"));
    bool compress{m_streamer.manifest().compress};
    if (ImGui::Checkbox(STR_C("Compress the files (zstd)"), &compress))
        m_streamer.compress(compress);
    item_tooltip("The files of the chunks written packed with zstd, smaller on the disk, from the next save on; packed and plain files are both read");
    ImGui::TextDisabled("%s", STR_C("The terrain is written with the scenery (Ctrl+S)."));
}

void editor_mode::draw_terrain_overlay()
{
    if (false == m_streamer.active())
        return;
    screen_projection const projection;
    auto *drawlist = ImGui::GetBackgroundDrawList();
    // the cursor where a click would put the point: the ground along the ray through the cursor in this frame
    glm::dvec3 cursor{Camera.Pos};
    bool const hovering = false == ImGui::GetIO().WantCaptureMouse && cursor_on_ground(cursor);
    auto const ground = [&](double const X, double const Z, double const Fallback) {
        double height;
        return m_streamer.height_at(X, Z, height) ? height : Fallback;
    };
    auto const polyline = [&](std::vector<glm::dvec3> const &Points, ImU32 const Color, bool const Closed, float const Thickness) {
        auto const count = Points.size();
        for (std::size_t i = 0; i + (Closed ? 0 : 1) < count; ++i)
        {
            ImVec2 from, to;
            if (projection.project(Points[i], from) && projection.project(Points[(i + 1) % count], to))
                drawlist->AddLine(from, to, Color, Thickness);
        }
    };

    // the brush aimed at the ground itself along the ray through the cursor
    glm::dvec3 brushcentre = cursor;
    bool const onground = false == ImGui::GetIO().WantCaptureMouse && terrain_cursor(brushcentre);
    if (terrain_brush() && onground)
    {
        auto const cursor = brushcentre;
        std::vector<glm::dvec3> circle;
        for (int i = 0; i < 64; ++i)
        {
            auto const angle = i * 6.283185307179586 / 64.0;
            auto const x = cursor.x + std::cos(angle) * m_terrain_brush_radius;
            auto const z = cursor.z + std::sin(angle) * m_terrain_brush_radius;
            circle.emplace_back(x, ground(x, z, cursor.y) + 0.1, z);
        }
        auto const color = m_terrain_tool == terrain_tool::paint     ? IM_COL32(120, 230, 120, 220)
                           : m_terrain_tool == terrain_tool::grass   ? IM_COL32(170, 255, 90, 220)
                           : m_terrain_tool == terrain_tool::holes   ? IM_COL32(255, 90, 90, 230)
                           : m_terrain_tool == terrain_tool::smooth  ? IM_COL32(120, 200, 255, 220)
                           : m_terrain_tool == terrain_tool::restore ? IM_COL32(230, 120, 230, 220)
                                                                     : IM_COL32(255, 180, 80, 220);
        polyline(circle, color, true, 2.0f);
        if (m_terrain_tool == terrain_tool::level)
        {
            // the target: the rim of the brush at its height, joined with the ground, and the height by the cursor
            auto const target = static_cast<double>(m_terrain_target);
            std::vector<glm::dvec3> level;
            for (auto const &point : circle)
                level.emplace_back(point.x, target, point.z);
            ImU32 const levelcolor = IM_COL32(255, 230, 90, 230);
            polyline(level, levelcolor, true, 1.5f);
            for (std::size_t i = 0; i < circle.size(); i += circle.size() / 8)
            {
                ImVec2 from, to;
                if (projection.project(circle[i], from) && projection.project(level[i], to))
                    drawlist->AddLine(from, to, IM_COL32(255, 230, 90, 120), 1.0f);
            }
            ImVec2 label;
            if (projection.project(glm::dvec3{cursor.x, target, cursor.z}, label))
            {
                double ground{cursor.y};
                m_streamer.height_at(cursor.x, cursor.z, ground);
                auto const text = format("%.2f m (%+.2f)", target, target - ground);
                drawlist->AddText(ImVec2(label.x + 12.0f, label.y - 8.0f), levelcolor, text.c_str());
            }
        }
    }
    // outline of a chunk, laid over the ground
    auto const chunk_outline = [&](heightmap::chunk_key const &Key, double const Fallback, ImU32 const Color, float const Thickness) {
        auto const low = heightmap::chunk_corner(Key);
        std::vector<glm::dvec3> square;
        auto const edge = [&](glm::dvec2 const &From, glm::dvec2 const &To) {
            for (int i = 0; i < 25; ++i)
            {
                auto const point = From + (To - From) * (i / 25.0);
                square.emplace_back(point.x, ground(point.x, point.y, Fallback) + 0.2, point.y);
            }
        };
        auto const size = heightmap::chunk_size;
        edge(low, low + glm::dvec2{size, 0.0});
        edge(low + glm::dvec2{size, 0.0}, low + glm::dvec2{size});
        edge(low + glm::dvec2{size}, low + glm::dvec2{0.0, size});
        edge(low + glm::dvec2{0.0, size}, low);
        polyline(square, Color, true, Thickness);
    };
    if (m_terrain_tool == terrain_tool::spacing)
        for (auto const &key : m_terrain_selection)
            chunk_outline(key, cursor.y, IM_COL32(90, 220, 255, 230), 3.0f);
    // the chunk chosen in the list of the chunks
    if (m_chunklist.open && m_chunklist.chosen)
        chunk_outline(*m_chunklist.chosen, cursor.y, IM_COL32(255, 150, 40, 230), 3.0f);
    if ((m_terrain_tool == terrain_tool::chunks || m_terrain_tool == terrain_tool::spacing) && hovering)
    {
        auto const key = heightmap::chunk_at(cursor.x, cursor.z);
        auto const exists = m_streamer.exists(key);
        chunk_outline(key, cursor.y, exists ? IM_COL32(255, 255, 255, 200) : IM_COL32(255, 230, 90, 200), 2.0f);
        ImVec2 label;
        if (exists && projection.project(cursor, label))
        {
            auto const *chunk = m_streamer.terrain_at(cursor.x, cursor.z);
            if (chunk != nullptr)
            {
                auto const &data = chunk->data();
                auto text = std::string(spacing_label(static_cast<float>(data.spacing())));
                if (m_terrain_tool == terrain_tool::spacing)
                {
                    if (data.paint > 0)
                        text += format(STR_C(", paint every %.2f m"), heightmap::chunk_size / data.paint);
                    if (m_terrain_selection.count(key) != 0)
                        text += STR(" (selected)");
                }
                drawlist->AddText(ImVec2(label.x + 14.0f, label.y - 14.0f), IM_COL32(255, 255, 255, 230), text.c_str());
            }
        }
    }
    // the bodies of water, and the one being outlined
    auto const &water = m_streamer.water();
    for (std::size_t i = 0; i < water.size(); ++i)
    {
        std::vector<glm::dvec3> outline;
        for (auto const &point : water[i].outline)
            outline.emplace_back(point.x, water[i].level, point.y);
        polyline(outline, static_cast<int>(i) == m_water_selected ? IM_COL32(120, 200, 255, 255) : IM_COL32(60, 120, 220, 160), true, static_cast<int>(i) == m_water_selected ? 2.5f : 1.5f);
    }
    if ((m_terrain_tool == terrain_tool::fill || m_terrain_tool == terrain_tool::fields) && false == m_paint_outline.empty())
    {
        // laid over the ground, the edges followed every few metres
        std::vector<glm::dvec3> outline;
        auto const closed = m_paint_outline.size() >= 3;
        for (std::size_t i = 0; i + (closed ? 0 : 1) < m_paint_outline.size(); ++i)
        {
            auto const &from = m_paint_outline[i];
            auto const &to = m_paint_outline[(i + 1) % m_paint_outline.size()];
            auto const steps = std::clamp(static_cast<int>(glm::distance(glm::dvec2{from.x, from.z}, glm::dvec2{to.x, to.z}) / 4.0), 1, 200);
            for (int k = 0; k < steps; ++k)
            {
                auto const point = from + (to - from) * (static_cast<double>(k) / steps);
                outline.emplace_back(point.x, ground(point.x, point.z, point.y) + 0.15, point.z);
            }
        }
        if (false == closed)
            outline.push_back(m_paint_outline.back() + glm::dvec3{0.0, 0.15, 0.0});
        polyline(outline, IM_COL32(250, 200, 90, 255), false, 2.0f);
        for (auto const &point : m_paint_outline)
        {
            ImVec2 dot;
            if (projection.project(point + glm::dvec3{0.0, 0.15, 0.0}, dot))
                drawlist->AddCircleFilled(dot, 4.0f, IM_COL32(250, 200, 90, 255));
        }
    }
    if (m_terrain_tool == terrain_tool::water && false == m_water_points.empty())
    {
        std::vector<glm::dvec3> outline;
        for (auto const &point : m_water_points)
            outline.emplace_back(point.x, m_water_level, point.z);
        polyline(outline, IM_COL32(120, 220, 255, 255), m_water_points.size() >= 3, 2.0f);
        for (auto const &point : outline)
        {
            ImVec2 dot;
            if (projection.project(point, dot))
                drawlist->AddCircleFilled(dot, 4.0f, IM_COL32(120, 220, 255, 255));
        }
    }
}

void editor_mode::load_orthophoto_settings()
{
    std::string const scenery = scenery_stem();
    if (scenery == m_orthophoto_scenery)
        return;
    m_orthophoto_scenery = scenery;
    // a scenery of its own: nobody chose for it yet, unless the user or the scenery keeps the orthophoto on or off
    m_orthophoto_chosen = false;
    // the height of the terrain model against the tracks of the scenery, as it was fitted or typed in last
    m_nmt_state.offset = 0.0;
    m_nmt_state.fitted = false;
    std::as_const(EditorSettings).terrain_model_offset(scenery, m_nmt_state.offset, m_nmt_state.fitted);

    auto const &stored = EditorSettings.orthophoto();
    editor_orthophoto::config config = m_orthophoto.settings();
    config.radius = stored.radius;
    config.height = stored.height;
    config.opacity = stored.opacity;
    config.year = stored.year;
    config.hires = stored.hires;
    config.drape = stored.drape;
    config.lift = stored.lift;
    config.in_scene = stored.in_scene;
    m_georeference_read = false;
    read_georeference();
    std::optional<glm::dvec2> remembered;
    if (double north{0.0}, east{0.0}; std::as_const(EditorSettings).orthophoto_origin(scenery, north, east))
        remembered = glm::dvec2{north, east};
    // the scenery's own line: whether the photo is on, the wizard writes it on, and the origin the editor wrote along
    std::optional<bool> scenery_on;
    std::optional<glm::dvec2> marked_origin;
    bool marked_aligned{false};
    m_orthophoto_mark.clear();
    if (auto const marked{scene::Layers.empty() ? std::vector<std::string>{} : scene::Layers.marked(scene::layer_handle{1}, "//$o")}; false == marked.empty())
    {
        editor_orthophoto::config mark;
        bool on{false};
        if (editor_orthophoto::read_mark(marked.front(), mark, on))
        {
            m_orthophoto_mark = marked.front();
            scenery_on = on;
            if (mark.north != 0.0 || mark.east != 0.0)
                marked_origin = glm::dvec2{mark.north, mark.east};
            marked_aligned = mark.aligned;
        }
    }
    // //$g of the scenery file first: an origin the editor remembers for a scenery of the same name made elsewhere doesn't move it. One
    // aligned by hand in the editor, //$o says so, goes before it
    auto const origin{photo_rules::choose_origin(m_georeference ? std::optional<glm::dvec2>{m_georeference_origin} : std::nullopt, marked_origin, remembered, marked_aligned)};
    config.north = origin.origin.x;
    config.east = origin.origin.y;
    config.aligned = marked_aligned && origin.from == photo_rules::origin_source::mark;
    m_georeference_differs = origin.differs > photo_rules::origin_tolerance ? origin.differs : 0.0;
    if (m_georeference_differs > 0.0)
    {
        WriteLog(format("Editor: the orthophoto laid out by //$g of the scenery file, the origin kept before was %.1f m off it", m_georeference_differs));
        ui()->set_status(format(STR_C("Photo: laid out by //$g of the scenery file; the origin kept before was %.0f m off it"), m_georeference_differs));
    }
    // on or off as the user left it in this scenery, else as the scenery keeps it; nothing said, off, and the terrain model turns
    // it on where the scenery lies on the map
    auto const switched{photo_rules::photo_on(std::as_const(EditorSettings).orthophoto_on(scenery), scenery_on)};
    m_orthophoto_chosen = switched.chosen;
    m_orthophoto.enabled(switched.on);
    WriteLog(format("Editor: the orthophoto %s%s", switched.on ? "on" : "off", false == switched.chosen ? ", nothing chosen in the scenery" : ""));
    m_orthophoto.settings(config);
    m_orthophoto_origin_edit = {config.north, config.east};
    // the area the imagery and the terrain model are downloaded in, none in a scenery which has none
    m_orthophoto_area_mark = scene::Layers.empty() ? std::vector<std::string>{} : scene::Layers.marked(scene::layer_handle{1}, "//$z");
    m_orthophoto.area(editor_orthophoto::read_area(m_orthophoto_area_mark));
    if (false == m_orthophoto.area().empty())
        WriteLog(format("Editor: the download area of the scenery, %zu points, %d tiles of the orthophoto", m_orthophoto.area().size(), m_orthophoto.stats().area_tiles));
}

void editor_mode::save_orthophoto_settings()
{
    editor_orthophoto::config const &config = m_orthophoto.settings();
    auto &stored = EditorSettings.orthophoto();
    stored.radius = config.radius;
    stored.height = config.height;
    stored.opacity = config.opacity;
    stored.year = config.year;
    stored.hires = config.hires;
    stored.drape = config.drape;
    stored.lift = config.lift;
    stored.in_scene = config.in_scene;
    if (config.north != 0.0 || config.east != 0.0)
        EditorSettings.orthophoto_origin(m_orthophoto_scenery, config.north, config.east);
    EditorSettings.save();
}

void editor_mode::choose_orthophoto(bool const On)
{
    m_orthophoto.enabled(On);
    m_orthophoto_chosen = true;
    // the scenery's: the photo of another one, the wizard's turned on, isn't turned off by it
    if (false == m_orthophoto_scenery.empty())
    {
        EditorSettings.orthophoto_on(m_orthophoto_scenery, On);
        EditorSettings.save();
    }
}

void editor_mode::keep_nmt_settings()
{
    // not while a number is being typed in, which changes it at every key
    if (ImGui::IsAnyItemActive())
        return;
    auto const &state{m_nmt_state};
    auto &stored{EditorSettings.terrain_model()};
    auto changed{stored.band != state.band || stored.around != m_terrain_add_count || stored.shape != state.shape || stored.follow != state.follow};
    stored.band = state.band;
    stored.around = m_terrain_add_count;
    stored.shape = state.shape;
    stored.follow = state.follow;
    // the offset of the model is the scenery's, fitted to its tracks or typed in
    if (false == m_orthophoto_scenery.empty())
    {
        double offset{0.0};
        bool fitted{false};
        std::as_const(EditorSettings).terrain_model_offset(m_orthophoto_scenery, offset, fitted);
        if (offset != state.offset || fitted != state.fitted)
        {
            EditorSettings.terrain_model_offset(m_orthophoto_scenery, state.offset, state.fitted);
            changed = true;
        }
    }
    if (changed)
        EditorSettings.save();
}

void editor_mode::render_orthophoto_ui()
{
    load_orthophoto_settings();

    editor_orthophoto::config config = m_orthophoto.settings();
    bool changed = false; // apply to the layer
    bool persist = false; // and store in the editor settings

    ImGui::TextUnformatted(STR_C("Scenery origin (0,0,0) in PUWG 1992 / EPSG:2180"));
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", STR_C("PUWG 1992 (EPSG:2180): the coordinate system of the maps of Poland, in metres; the numbers as on geoportal.gov.pl"));
    // geodetic convention, as displayed by geoportal.gov.pl: X grows north, Y grows east.
    // applied once editing ends, so half-typed numbers don't trigger downloads. The names on the left, the fields on the right, as
    // in the inspector of the tracks
    bool northedited{false};
    bool eastedited{false};
    if (begin_fields("##orthophotoorigin", 0.4f))
    {
        field_row("X (northing, m)");
        ImGui::InputDouble("##northing", &m_orthophoto_origin_edit.x, 0.0, 0.0, "%.2f");
        northedited = ImGui::IsItemDeactivatedAfterEdit();
        item_tooltip("X of the point 0,0,0 of the scenery in PUWG 1992, metres to the north; taken once the field is left, and kept as aligned by hand");
        field_row("Y (easting, m)");
        ImGui::InputDouble("##easting", &m_orthophoto_origin_edit.y, 0.0, 0.0, "%.2f");
        eastedited = ImGui::IsItemDeactivatedAfterEdit();
        item_tooltip("Y of the point 0,0,0 of the scenery in PUWG 1992, metres to the east; taken once the field is left, and kept as aligned by hand");
        ImGui::EndTable();
    }
    if (northedited || eastedited)
    {
        config.north = m_orthophoto_origin_edit.x;
        config.east = m_orthophoto_origin_edit.y;
        // aligned by hand: kept so in //$o, which //$g of the scenery file doesn't override when the scenery is opened again
        config.aligned = true;
        changed = true;
        persist = true;
    }
    if (m_georeference)
    {
        ImGui::TextDisabled("%s", m_georeference_line.c_str());
        ImGui::TextDisabled(STR_C("in the scenery file: Y (easting) %.0f m, X (northing) %.0f m"), m_georeference_origin.y, m_georeference_origin.x);
        if (config.north != m_georeference_origin.x || config.east != m_georeference_origin.y)
        {
            // //$g goes first when the scenery is opened, unless the origin was aligned here by hand, which //$o keeps
            if (false == config.aligned)
                ImGui::TextColored(ImVec4(1.0f, 0.75f, 0.2f, 1.0f), "%s", STR_C("Opened again, the scenery is laid out by //$g of its file"));
            auto const use{ImGui::SmallButton(STR_C("Use it"))};
            item_tooltip("The origin takes the X and Y //$g of the scenery file gives, and the terrain model is placed by it");
            if (use)
            {
                m_orthophoto_origin_edit.x = m_georeference_origin.x;
                config.north = m_orthophoto_origin_edit.x;
                m_orthophoto_origin_edit.y = m_georeference_origin.y;
                config.east = m_orthophoto_origin_edit.y;
                config.aligned = false;
                changed = true;
                persist = true;
                // the same as "The middle the scenery file gives" of the terrain model: the heights fitted at the place before mean nothing here
                nmt_place_scenery({config.east, config.north});
            }
        }
    }
    if (config.north == 0.0 && config.east == 0.0)
        ImGui::TextColored(ImVec4(1.0f, 0.75f, 0.2f, 1.0f), STR_C("Enter the origin of this scenery first"));
    else
        ImGui::TextDisabled(STR_C("Camera at X %.1f  Y %.1f"), config.north + Camera.Pos.z, config.east - Camera.Pos.x);

    ImGui::Separator();
    if (begin_fields("##orthophotodistance", 0.4f))
    {
        // the square the tiles make around the camera written in the slider
        int const span = static_cast<int>((2 * config.radius + 1) * editor_orthophoto::tile_size);
        field_row("Distance (tiles)");
        changed |= ImGui::SliderInt("##orthodistance", &config.radius, 0, editor_orthophoto::max_radius, format("%%d  (%d x %d m)", span, span).c_str());
        persist |= ImGui::IsItemDeactivatedAfterEdit();
        item_tooltip("Tiles of 256 m shown each way from the tile under the camera, 0 to 10; the square they make is written beside the number");
        ImGui::EndTable();
    }

    // ImGui 1.73 has no public disabled state yet, the internal item flag does the job
    auto const begin_disabled = [](bool Disabled) {
        if (!Disabled)
            return;
        ImGui::PushItemFlag(ImGuiItemFlags_Disabled, true);
        ImGui::PushStyleVar(ImGuiStyleVar_Alpha, ImGui::GetStyle().Alpha * 0.5f);
    };
    auto const end_disabled = [](bool Disabled) {
        if (!Disabled)
            return;
        ImGui::PopStyleVar();
        ImGui::PopItemFlag();
    };

    auto const stats = m_orthophoto.stats();
    if (stats.failed > 0 || stats.area_failed > 0)
    {
        ImGui::Text(STR_C("Tiles: %d shown, %d loading, %d failed"), stats.resident, stats.loading, stats.failed);
        ImGui::SameLine();
        if (ImGui::Button(STR_C("Retry")))
            m_orthophoto.retry_failed();
        item_tooltip("Asks for the tiles which failed again at once, rather than waiting for them to be tried again by themselves");
    }

    ImGui::Separator();
    render_download_area_ui(stats);
    ImGui::Separator();

    auto const more{ImGui::TreeNode(STR_C("More settings"))};
    item_tooltip("How the photos are shown, their height, opacity and year, the 4K tiles and the cache of the tiles");
    if (more)
    {
        // one choice of three, what it means under it: drawn over the view (laid on the ground, where there's none at the height), a
        // surface of the scene on the ground, or a flat sheet in the scene; flat over the view says nothing more than on the ground
        enum class look
        {
            overlay,
            ground,
            sheet
        };
        auto const current{false == config.in_scene ? look::overlay : config.drape ? look::ground : look::sheet};
        auto const choice = [&](char const *Label, look const Look) {
            if (ImGui::RadioButton(Label, current == Look) && current != Look)
            {
                config.in_scene = Look != look::overlay;
                config.drape = Look != look::sheet;
                changed = true;
                persist = true;
            }
        };
        auto const explain = [](char const *Text) {
            ImGui::Indent();
            ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + 360.0f);
            ImGui::TextDisabled("%s", Text);
            ImGui::PopTextWrapPos();
            ImGui::Unindent();
        };

        ImGui::TextUnformatted(STR_C("Show the photos"));
        // the radio buttons tell what they do as the text under the chosen one does
        choice(STR_C("Over the view"), look::overlay);
        item_tooltip("The photos are drawn over the whole view, over the tracks and models as well: lower the opacity to see "
                     "what's under them. The quickest way to compare the scenery with the map.");
        choice(STR_C("On the terrain, in the scene"), look::ground);
        item_tooltip("The photos lie on the terrain as its surface: tracks and models standing on them cover them, the scene lights "
                     "them, and fully opaque the mouse places objects on them as on the ground.");
        choice(STR_C("A flat sheet in the scene"), look::sheet);
        item_tooltip("One flat sheet at the height below, in the scene: for a scenery with no terrain yet. Where there is "
                     "terrain, it cuts through the sheet.");
        switch (current)
        {
        case look::overlay:
            explain(STR_C("The photos are drawn over the whole view, over the tracks and models as well: lower the opacity to see "
                          "what's under them. The quickest way to compare the scenery with the map."));
            break;
        case look::ground:
            explain(STR_C("The photos lie on the terrain as its surface: tracks and models standing on them cover them, the scene lights "
                          "them, and fully opaque the mouse places objects on them as on the ground."));
            break;
        case look::sheet:
            explain(STR_C("One flat sheet at the height below, in the scene: for a scenery with no terrain yet. Where there is "
                          "terrain, it cuts through the sheet."));
            break;
        }

        if (config.drape)
        {
            if (ImGui::Button(STR_C("Refit")))
            {
                // the ground was edited: what's kept of it has to go as well
                ground_tiles.clear();
                forget_ground_shapes();
                m_orthophoto.refit();
                for (auto &layer : m_wms)
                    layer->refit();
            }
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("%s", STR_C("Samples the ground again, after it was edited"));
        }
        // the names on the left, the fields on the right, as in the inspector of the tracks
        if (begin_fields("##orthophotolook", 0.45f))
        {
            // the lift only matters where the scene can cover the photos
            if (config.drape && config.in_scene)
            {
                field_row("Lift above ground (m)");
                changed |= ImGui::DragFloat("##orthophotolift", &config.lift, 0.01f, 0.0f, 50.0f, "%.2f");
                persist |= ImGui::IsItemDeactivatedAfterEdit();
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip("%s", STR_C("Raises the photos above the ground.\n"
                                                  "Whatever is lower than this, the rails and the sleepers too, ends up under them: keep it small."));
            }
            if (config.drape)
                field_row("Height where there's no ground (m)");
            else
                field_row("Height (m)");
            changed |= ImGui::DragFloat("##orthophotoheight", &config.height, 0.1f, -1000.0f, 3000.0f, "%.2f");
            persist |= ImGui::IsItemDeactivatedAfterEdit();
            item_tooltip(config.drape ? "Height in metres the photos lie at where there's no terrain under them, as the heights of the scenery go"
                                      : "Height in metres of the flat sheet of the photos, as the heights of the scenery go");
            field_row("Opacity");
            changed |= ImGui::SliderFloat("##orthophotoopacity", &config.opacity, 0.0f, 1.0f, "%.2f");
            persist |= ImGui::IsItemDeactivatedAfterEdit();
            if (config.in_scene && ImGui::IsItemHovered())
                ImGui::SetTooltip("%s", STR_C("In the scene the opacity is part of the textures: the tiles are read again from the cache\n"
                                  "shortly after the slider stops, which takes a moment."));
            else if (false == config.in_scene)
                item_tooltip("0: the photos not seen at all, 1: they cover what's under them fully");
            field_row("Photo year");
            if (orthophoto_year_combo(config.year))
            {
                changed = true;
                persist = true;
            }
            item_tooltip("Newest: the newest photos of each place; a year: the newest taken up to the end of that year");
            ImGui::EndTable();
        }

        if (ImGui::Checkbox(STR_C("4K tiles where available"), &config.hires))
        {
            changed = true;
            persist = true;
        }
        // right after the checkbox: after the line under it, the tooltip went with the line, and the checkbox had none while it was off
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("%s", STR_C("4096 px tiles (~6 cm/px) from the high-resolution orthophoto, for the tiles around the camera.\n"
                              "Areas it doesn't cover use the standard imagery. Each 4K tile takes ~85 MB of video memory."));
        if (false == config.hires)
            ImGui::TextDisabled("%s", STR_C("With the view zoomed in to 15 cm a pixel they come by themselves next to the camera"));

        ImGui::Separator();
        if (stats.failed == 0)
            ImGui::Text(STR_C("Tiles: %d shown, %d loading, %d failed"), stats.resident, stats.loading, stats.failed);
        if (!editor_orthophoto::can_download())
            ImGui::TextDisabled(STR_C("This build has no HTTP client, only cached tiles are shown"));
        ImGui::TextDisabled(STR_C("Cache: %s"), editor_orthophoto::cache_directory().c_str());
        if (ImGui::Button(STR_C("Clear cache")))
            m_orthophoto.clear_cache();
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("%s", STR_C("Deletes downloaded tiles from disk. They are fetched again around the camera."));
        ImGui::TreePop();
    }

    if (changed)
        m_orthophoto.settings(config);
    if (persist)
        save_orthophoto_settings();

    ImGui::TextDisabled(STR_C("Imagery: GUGiK, geoportal.gov.pl"));
}

void editor_mode::draw_orthophoto()
{
    if (false == m_orthophoto.enabled() && std::none_of(m_wms.begin(), m_wms.end(), [](auto const &Layer) { return Layer->enabled(); }))
        return;
    // the camera was just published to the renderer (update_camera), so build the view from it rather than
    // from the renderer's previous frame; camera-relative rotation, same projection as the other overlays
    glm::dmat4 viewmatrix{1.0};
    Camera.SetMatrix(viewmatrix);
    glm::mat4 const view = glm::mat4(glm::mat3(viewmatrix));
    ImGuiIO const &io = ImGui::GetIO();
    float const aspect = io.DisplaySize.y > 0.0f ? io.DisplaySize.x / io.DisplaySize.y : 1.0f;
    auto const projection{editor_mode::projection_matrix(aspect) * view};
    m_orthophoto.draw(projection, Camera.Pos, io.DisplaySize.x, io.DisplaySize.y);
    // the WMS layers over it, the top one of the list last
    for (auto layer{m_wms.rbegin()}; layer != m_wms.rend(); ++layer)
        (*layer)->draw(projection, Camera.Pos, io.DisplaySize.x, io.DisplaySize.y);
}

double editor_mode::view_metres_per_pixel() const
{
    auto const &io{ImGui::GetIO()};
    if (io.DisplaySize.y <= 0.0f)
        return 0.0;
    if (Global.EditorOrtho)
        return 2.0 * static_cast<double>(Global.EditorOrthoExtent) / io.DisplaySize.y;
    // in the 3d view the ground under the camera, as far below it as the terrain or the photo there is
    double ground{static_cast<double>(m_orthophoto.settings().height)};
    if (double height; EditorTerrain.height_at(Camera.Pos.x, Camera.Pos.z, height))
        ground = height;
    auto const above{Camera.Pos.y - ground};
    if (above <= 0.0)
        return 0.0;
    return above * 2.0 * std::tan(glm::radians(Global.FieldOfView / Global.ZoomFactor) * 0.5) / io.DisplaySize.y;
}

void editor_mode::orthophoto_zoom()
{
    // the 4K photos of the tiles around the camera by themselves once the view shows the ground at 15 cm a pixel or finer; asked of the
    // service as the setting for them asks, the tile under the camera alone (the setting for them takes the 3 x 3 around it), so the zoom
    // doesn't take some 0.75 GB of the memory of the graphics card by itself
    auto const wanted{m_orthophoto.enabled() && photo_rules::hires_wanted(view_metres_per_pixel(), m_orthophoto.zoom_hires())};
    if (wanted != m_orthophoto.zoom_hires())
    {
        m_orthophoto.zoom_hires(wanted);
        WriteLog(format("Editor: the 4K photos around the camera %s, the view at %.3f m a pixel", wanted ? "on" : "off", view_metres_per_pixel()));
    }
}

void editor_mode::area_grow()
{
    // the area is carried along where the photo is looked at or the tracks are laid, now and then: the tiles added go to the disk
    // cache in the background, a few at a time, as the rest of the area
    auto const now{ImGui::GetTime()};
    if (now - m_area_grow_time < 5.0 || m_area_drawing.active || m_orthophoto.area().empty() || (false == m_orthophoto.enabled() && false == m_lay.active))
        return;
    // every 5 s, whatever comes of it: set only by a growth, an area which didn't grow, or at its limit, was rastered and flood filled
    // every frame
    m_area_grow_time = now;
    auto const &config{m_orthophoto.settings()};
    if (config.north == 0.0 && config.east == 0.0)
        return;
    std::vector<glm::dvec2> points{{Camera.Pos.x, Camera.Pos.z}};
    if (m_lay.active)
    {
        points.emplace_back(m_lay.mouse.x, m_lay.mouse.z);
        if (false == m_lay.points.empty())
            points.emplace_back(m_lay.points.back().x, m_lay.points.back().z);
    }
    std::size_t constexpr limit{1600}; // tiles of 256 m: about 105 sq km
    for (auto const &point : points)
    {
        auto const grown{photo_rules::grow_area(m_orthophoto.area(), m_orthophoto.to_puwg(point), editor_orthophoto::tile_size, 1, 2, limit)};
        if (grown.limited)
        {
            if (false == m_area_grow_limited)
            {
                m_area_grow_limited = true;
                m_area_grow_time = now;
                ui()->set_status(format(STR_C("Photo: the download area is at its limit of %zu tiles; draw it again where it's needed, in Map > Orthophoto settings..."), limit));
            }
            return;
        }
        if (grown.polygon.empty())
            continue;
        m_area_grow_time = now;
        m_orthophoto.area(grown.polygon);
        WriteLog(format("Editor: the download area grown by %zu tiles at %.0f %.0f, %zu in all", grown.added, point.x, point.y, grown.total));
        ui()->set_status(format(STR_P("Photo: the download area grown by %zu tile at its edge, %zu in all", "Photo: the download area grown by %zu tiles at its edge, %zu in all", grown.added), grown.added, grown.total));
        return;
    }
}

namespace
{
// the failed tiles drawn, the first of them; those after aren't outlined
std::size_t constexpr orthophoto_failures_drawn = 400;
} // namespace

void editor_mode::ground_orthophoto_failures(std::vector<std::pair<glm::dvec2, glm::dvec2>> const &Failed) const
{
    // the tiles no longer failing forgotten
    std::set<std::pair<double, double>> failing;
    for (auto const &tile : Failed)
        failing.emplace(tile.first.x, tile.first.y);
    std::erase_if(m_orthophoto_failure_ground, [&failing](auto const &Entry) { return false == failing.contains(Entry.first); });

    // two tiles asked for a frame: those with a corner not found yet each second, those found all round each 30 s, as the ground
    // under them may have come or changed since
    double const now{ImGui::GetTime()};
    int asked{0};
    auto const count{std::min(Failed.size(), orthophoto_failures_drawn)};
    for (std::size_t index = 0; index < count && asked < 2; ++index)
    {
        auto const &[low, high]{Failed[index]};
        auto &entry{m_orthophoto_failure_ground[{low.x, low.y}]};
        auto const complete{std::ranges::all_of(entry.found, [](bool const Found) { return Found; })};
        if (now - entry.asked < (complete ? 30.0 : 1.0))
            continue;
        entry.asked = now;
        ++asked;
        std::vector<glm::dvec3> const above{{low.x, 10000.0, low.y}, {high.x, 10000.0, low.y}, {high.x, 10000.0, high.y}, {low.x, 10000.0, high.y}};
        std::vector<char> found;
        auto const ground{ground_heights(above, false, &found)};
        for (std::size_t corner = 0; corner < entry.heights.size(); ++corner)
        {
            if (found[corner] == 0)
                continue;
            entry.heights[corner] = ground[corner];
            entry.found[corner] = true;
        }
    }
}

void editor_mode::draw_orthophoto_failures() const
{
    if (false == m_orthophoto.enabled())
    {
        m_orthophoto_failure_ground.clear();
        return;
    }
    auto const failed{m_orthophoto.failed()};
    if (failed.empty())
    {
        m_orthophoto_failure_ground.clear();
        return;
    }
    // the tiles which failed outlined in red, with a cross over them: there's no photo there yet, it's tried again by itself
    screen_projection const projection;
    auto *drawlist{ImGui::GetBackgroundDrawList(ImGui::GetMainViewport())};
    auto const height{static_cast<double>(m_orthophoto.settings().height)};
    // in the 3D view on the ground, where the photo draped over it lies: at the height of the layer they stood off the tiles they mark
    // where the terrain lies well above or below it. Seen from above the height doesn't matter
    auto const grounded{m_orthophoto.settings().drape && false == Global.EditorOrtho};
    auto const colour{IM_COL32(240, 70, 60, 210)};
    if (grounded)
        ground_orthophoto_failures(failed);
    std::size_t drawn{0};
    for (auto const &[low, high] : failed)
    {
        if (++drawn > orthophoto_failures_drawn)
            break;
        std::array<glm::dvec3, 4> corners{{{low.x, height, low.y}, {high.x, height, low.y}, {high.x, height, high.y}, {low.x, height, high.y}}};
        if (auto const entry{grounded ? m_orthophoto_failure_ground.find({low.x, low.y}) : m_orthophoto_failure_ground.end()}; entry != m_orthophoto_failure_ground.end())
        {
            for (std::size_t i = 0; i < corners.size(); ++i)
                corners[i].y = entry->second.found[i] ? entry->second.heights[i] : corners[i].y;
        }
        for (int i = 0; i < 4; ++i)
            projection.line(drawlist, corners[i], corners[(i + 1) % 4], colour, 2.0f);
        projection.line(drawlist, corners[0], corners[2], (colour & ~IM_COL32_A_MASK) | IM_COL32(0, 0, 0, 110), 1.5f);
        projection.line(drawlist, corners[1], corners[3], (colour & ~IM_COL32_A_MASK) | IM_COL32(0, 0, 0, 110), 1.5f);
    }
}

void editor_mode::render_orthophoto_status()
{
    // in the status bar, after the status: the tiles which failed, why, and the button trying them again at once
    if (false == m_orthophoto.enabled())
        return;
    auto const stats{m_orthophoto.stats()};
    auto const count{static_cast<std::size_t>(stats.failed + stats.area_failed)};
    if (count == 0)
        return;
    ImGui::SameLine(0.0f, ImGui::GetFontSize());
    auto text{format(STR_P("Photos: %zu tile not downloaded", "Photos: %zu tiles not downloaded", count), count)};
    if (auto const reason{m_orthophoto.last_failure()}; false == reason.empty())
        text += std::string{" ("} + STR(reason) + ")";
    ImGui::TextColored(ImVec4(1.0f, 0.55f, 0.35f, 1.0f), "%s", text.c_str());
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", STR_C("They're marked red in the view and tried again by themselves, later and later, up to 5 min apart"));
    ImGui::SameLine();
    ImGui::TextDisabled("%s", "\xc2\xb7");
    ImGui::SameLine();
    auto const retry{ImGui::SmallButton(STR_C("Retry##photos"))};
    item_tooltip("Asks for the tiles which failed again at once, rather than waiting for them to be tried again by themselves");
    if (retry)
    {
        m_orthophoto.retry_failed();
        orthophoto_hurry();
    }
}

void editor_mode::draw_ortho_compass() const
{
    if (false == Global.EditorOrtho)
        return;
    screen_projection const projection;
    ImVec2 north_from, north_to, east_from, east_to;
    glm::dvec3 const eye{Camera.Pos};
    if (false == projection.project(eye + glm::dvec3{0.0, 0.0, -80.0}, north_from) || false == projection.project(eye + glm::dvec3{0.0, 0.0, 80.0}, north_to) ||
        false == projection.project(eye + glm::dvec3{80.0, 0.0, 0.0}, east_from) || false == projection.project(eye + glm::dvec3{-80.0, 0.0, 0.0}, east_to))
        return;
    auto const dir = [](ImVec2 const From, ImVec2 const To) {
        ImVec2 const d{To.x - From.x, To.y - From.y};
        auto const length{std::sqrt(d.x * d.x + d.y * d.y)};
        return length > 1e-3f ? ImVec2{d.x / length, d.y / length} : ImVec2{0.0f, -1.0f};
    };
    auto const north{dir(north_from, north_to)};
    auto const east{dir(east_from, east_to)};
    ImVec2 const south{-north.x, -north.y};
    ImVec2 const west{-east.x, -east.y};

    ImGuiIO const &io = ImGui::GetIO();
    float const radius{36.0f};
    float const margin{16.0f};
    // in the corner of the view, where the buttons of the toolbar and the hints along its bottom aren't
    ImVec2 const center{editor_ui::view_max().x - margin - radius - 14.0f, editor_ui::view_max().y - margin - radius - 54.0f};
    auto *drawlist{ImGui::GetForegroundDrawList()};
    drawlist->AddCircleFilled(center, radius + 14.0f, IM_COL32(0, 0, 0, 180), 48);
    drawlist->AddCircle(center, radius - 6.0f, IM_COL32(255, 255, 255, 50), 48, 1.2f);
    drawlist->AddCircleFilled(center, 3.0f, IM_COL32(255, 255, 255, 200), 12);

    auto const at = [&](ImVec2 const Unit, float const Length) { return ImVec2{center.x + Unit.x * Length, center.y + Unit.y * Length}; };
    ImVec2 const side{-north.y * 5.0f, north.x * 5.0f};
    drawlist->AddTriangleFilled(at(north, radius - 14.0f), ImVec2{center.x + side.x, center.y + side.y}, ImVec2{center.x - side.x, center.y - side.y}, IM_COL32(230, 70, 55, 255));
    drawlist->AddTriangleFilled(at(south, radius - 18.0f), ImVec2{center.x + side.x, center.y + side.y}, ImVec2{center.x - side.x, center.y - side.y}, IM_COL32(210, 210, 210, 210));

    auto const letter = [&](char const *Text, ImVec2 const Unit, ImU32 const Color) {
        auto const size{ImGui::CalcTextSize(Text)};
        auto const p{at(Unit, radius + 2.0f)};
        drawlist->AddText(ImVec2(p.x - size.x * 0.5f, p.y - size.y * 0.5f), Color, Text);
    };
    letter("N", north, IM_COL32(255, 90, 70, 255));
    letter("E", east, IM_COL32(230, 230, 230, 230));
    letter("S", south, IM_COL32(190, 190, 190, 180));
    letter("W", west, IM_COL32(230, 230, 230, 230));
}

void editor_mode::forget_ground()
{
    ground_tiles.clear();
    forget_ground_shapes();
}

void editor_mode::forget_ground_in(glm::dvec2 const &Min, glm::dvec2 const &Max)
{
    for (auto tile{ground_tiles.begin()}; tile != ground_tiles.end();)
    {
        glm::dvec2 const low{tile->first.first * ground_tile_size, tile->first.second * ground_tile_size};
        if (low.x <= Max.x && low.x + ground_tile_size >= Min.x && low.y <= Max.y && low.y + ground_tile_size >= Min.y)
            tile = ground_tiles.erase(tile);
        else
            ++tile;
    }
}

editor_terrain *editor_mode::terrain_at(double X, double Z)
{
    return m_streamer.terrain_at(X, Z);
}

std::vector<editor_terrain *> editor_mode::active_terrains() const
{
    std::vector<editor_terrain *> out;
    out.reserve(m_streamer.resident());
    m_streamer.collect(out);
    return out;
}

bool editor_mode::ensure_terrain()
{
    if (m_streamer.active())
        return true;
    auto const name = scenery_stem();
    if (name.empty())
        return false;
    m_streamer.open(name);
    m_terrain_spacing = m_streamer.manifest().spacing;
    return m_streamer.active();
}

bool editor_mode::add_chunk_from_ground(heightmap::chunk_key const &Key, float const Spacing, std::uint16_t const Layer)
{
    if (m_streamer.exists(Key))
        return false;
    auto const low = heightmap::chunk_corner(Key);
    auto const high = low + glm::dvec2{heightmap::chunk_size};
    // the ground under the chunk, the edges of the neighbouring chunks included, so the new one meets them
    std::vector<world_triangle> triangles;
    gather_ground_triangles(low - glm::dvec2{1.0}, high + glm::dvec2{1.0}, true, 50.0f, triangles, true);
    triangle_grid const ground(std::move(triangles), low - glm::dvec2{1.0}, high + glm::dvec2{1.0});
    auto const cells = heightmap::cells_for(Spacing);
    auto const side = static_cast<std::size_t>(cells) + 1;
    auto const step = heightmap::chunk_size / cells;
    std::vector<double> heights(side * side, 0.0);
    std::vector<char> found(side * side, 0);
    bool any = false;
    for (std::size_t iz = 0; iz < side; ++iz)
        for (std::size_t ix = 0; ix < side; ++ix)
        {
            auto const index = iz * side + ix;
            if (ground.height_at(low.x + ix * step, low.y + iz * step, std::numeric_limits<double>::max(), heights[index]))
                found[index] = 1, any = true;
        }
    // past the edge of the ground the chunk is carried on level with the nearest point of it
    if (any)
        fill_from_nearest(heights, found, side);
    else
        std::fill(heights.begin(), heights.end(), m_terrain_baseheight);
    auto const added = m_streamer.add_chunk(Key.first, Key.second, Spacing, [&](double const X, double const Z) {
        auto const ix = static_cast<std::size_t>(std::clamp<long>(std::lround((X - low.x) / step), 0, cells));
        auto const iz = static_cast<std::size_t>(std::clamp<long>(std::lround((Z - low.y) / step), 0, cells));
        return static_cast<float>(heights[iz * side + ix]);
    }, Layer);
    if (added)
    {
        ground_tiles.clear();
        forget_ground_shapes();
    }
    return added;
}

void editor_mode::add_chunks_around(int const Count)
{
    if (false == ensure_terrain())
        return;
    auto const centre = heightmap::chunk_at(Camera.Pos.x, Camera.Pos.z);
    auto const first = -(Count - 1) / 2;
    int made = 0;
    for (int dz = 0; dz < Count; ++dz)
        for (int dx = 0; dx < Count; ++dx)
            if (add_chunk_from_ground({centre.first + first + dx, centre.second + first + dz}, m_terrain_spacing))
                ++made;
    m_terrain_status = format(STR_C("%d chunks made"), made);
}

void editor_mode::handle_terrain_click(bool const Shift)
{
    glm::dvec3 world;
    if (false == cursor_on_ground(world))
        return; // nothing under the cursor
    switch (m_terrain_tool)
    {
    case terrain_tool::chunks:
    {
        if (false == ensure_terrain())
            return;
        auto const key = heightmap::chunk_at(world.x, world.z);
        if (Shift)
        {
            if (m_streamer.exists(key))
            {
                m_streamer.remove_chunk(key.first, key.second);
                ground_tiles.clear();
                forget_ground_shapes();
                m_terrain_status = format(STR_C("Chunk %d,%d removed"), key.first, key.second);
            }
            return;
        }
        // a click on a chunk adds the neighbour by the nearest edge, a click outside fills the clicked place
        auto target = key;
        if (m_streamer.exists(key))
        {
            auto const low = heightmap::chunk_corner(key);
            double const west = world.x - low.x, east = heightmap::chunk_size - west, south = world.z - low.y, north = heightmap::chunk_size - south;
            double const nearest = std::min({west, east, south, north});
            if (nearest == west)
                --target.first;
            else if (nearest == east)
                ++target.first;
            else if (nearest == south)
                --target.second;
            else
                ++target.second;
        }
        m_terrain_status = add_chunk_from_ground(target, m_terrain_spacing) ? format(STR_C("Chunk %d,%d made"), target.first, target.second) : std::string(STR_C("There's a chunk there already"));
        break;
    }
    case terrain_tool::spacing:
    {
        // a click selects the chunk, Ctrl adds it to the selection or takes it away
        auto const key = heightmap::chunk_at(world.x, world.z);
        if (false == m_streamer.exists(key))
        {
            if (false == Global.ctrlState)
                m_terrain_selection.clear();
            return;
        }
        if (false == Global.ctrlState)
            m_terrain_selection = {key};
        else if (m_terrain_selection.erase(key) == 0)
            m_terrain_selection.insert(key);
        m_terrain_status = format(STR_C("Chunks selected: %zu"), m_terrain_selection.size());
        break;
    }
    case terrain_tool::fill:
    case terrain_tool::fields:
    {
        if (Shift)
        {
            if (false == m_paint_outline.empty())
                m_paint_outline.pop_back();
            return;
        }
        m_paint_outline.push_back(placement_on_ground(world));
        break;
    }
    case terrain_tool::water:
    {
        if (Shift)
        {
            if (false == m_water_points.empty())
                m_water_points.pop_back();
            return;
        }
        auto const point = placement_on_ground(world);
        // the water reaches the lowest point of its shore, unless given by hand
        if (false == m_water_level_edited)
            m_water_level = m_water_points.empty() ? static_cast<float>(point.y) : std::min(m_water_level, static_cast<float>(point.y));
        m_water_points.push_back(point);
        break;
    }
    default:
        break;
    }
}

namespace
{
    // takes the shapes of specified terrain files and materials out of the scene. returns: the count of the shapes
    std::size_t drop_terrain_shapes(std::set<std::uint16_t> const &Files, std::set<material_handle> const &Materials)
    {
        std::size_t dropped = 0;
        auto const dropping = [&](scene::shape_node const &Shape) {
            auto const &data = Shape.data();
            bool const drop = Files.count(data.terrainfile) != 0 && Materials.count(data.material) != 0;
            dropped += drop ? 1 : 0;
            return drop;
        };
        for (std::size_t i = 0; i < sq(scene::EU07_REGIONSIDESECTIONCOUNT); ++i)
        {
            auto *section = simulation::Region->get_section(i);
            if (section == nullptr)
                continue;
            section->m_shapes.erase(std::remove_if(section->m_shapes.begin(), section->m_shapes.end(), dropping), section->m_shapes.end());
            for (auto &cell : section->m_cells)
            {
                cell.m_shapesopaque.erase(std::remove_if(cell.m_shapesopaque.begin(), cell.m_shapesopaque.end(), dropping), cell.m_shapesopaque.end());
                cell.m_shapestranslucent.erase(std::remove_if(cell.m_shapestranslucent.begin(), cell.m_shapestranslucent.end(), dropping), cell.m_shapestranslucent.end());
            }
        }
        return dropped;
    }
} // namespace

void editor_mode::load_ground_files()
{
    auto &conversion{m_ground_conversion};
    conversion.files.clear();
    conversion.triangles.clear();
    conversion.materials.clear();
    conversion.names.clear();
    conversion.chosen.clear();
    std::map<std::string, std::uint16_t> lookup;
    auto const &references{scene::terrain_file::references()};
    for (std::size_t index = 0; index < references.size(); ++index)
    {
        ground_conversion::source source;
        source.file = references[index].file;
        source.reference = static_cast<std::uint16_t>(index + 1);
        source.first = conversion.triangles.size();
        source.good = scene::terrain_file::read_triangles(
            references[index],
            [&](std::string const &Material, std::array<glm::dvec3, 3> const &Triangle) {
                auto found{lookup.find(Material)};
                if (found == lookup.end())
                {
                    found = lookup.emplace(Material, static_cast<std::uint16_t>(conversion.names.size())).first;
                    conversion.names.push_back(Material);
                }
                conversion.triangles.push_back(Triangle);
                conversion.materials.push_back(found->second);
            },
            &source.message, &source.text);
        if (false == source.good)
        {
            // what was read before the failure doesn't count
            conversion.triangles.resize(source.first);
            conversion.materials.resize(source.first);
            source.chosen = false;
        }
        source.count = conversion.triangles.size() - source.first;
        conversion.files.push_back(std::move(source));
    }
    // the terrain files hold the ground, all of it is taken unless told otherwise
    for (std::size_t index = 0; index < conversion.names.size(); ++index)
        conversion.chosen.insert(index);
}

std::string editor_mode::convert_ground()
{
    auto &conversion{m_ground_conversion};
    if (simulation::Region == nullptr || conversion.chosen.empty())
        return {};
    if (false == ensure_terrain())
        return STR_C("The heightmap terrain can't be opened");
    double const size = heightmap::chunk_size;
    int const cells = heightmap::cells_for(m_terrain_spacing);
    double const cellsize = size / cells;

    // the chosen triangles of the chosen files
    std::vector<world_triangle> triangles;
    std::vector<std::uint16_t> materials;
    std::set<std::uint16_t> files;
    for (auto const &source : conversion.files)
    {
        if (false == source.good || false == source.chosen)
            continue;
        files.insert(source.reference);
        for (auto index = source.first; index < source.first + source.count; ++index)
        {
            if (conversion.chosen.count(conversion.materials[index]) == 0)
                continue;
            triangles.push_back(conversion.triangles[index]);
            materials.push_back(conversion.materials[index]);
        }
    }
    if (triangles.empty())
        return STR_C("The chosen files and materials have no triangles");

    // the triangles reaching each chunk
    std::map<heightmap::chunk_key, std::vector<std::uint32_t>> buckets;
    for (std::uint32_t i = 0; i < triangles.size(); ++i)
    {
        auto const &t = triangles[i];
        // a triangle which only touches the edge of a chunk gives it nothing but the edge, which the chunk on the other side has
        auto const margin{1e-3};
        auto const low{heightmap::chunk_at(std::min({t[0].x, t[1].x, t[2].x}) + margin, std::min({t[0].z, t[1].z, t[2].z}) + margin)};
        auto const high{heightmap::chunk_at(std::max({t[0].x, t[1].x, t[2].x}) - margin, std::max({t[0].z, t[1].z, t[2].z}) - margin)};
        for (int x = low.first; x <= high.first; ++x)
            for (int z = low.second; z <= high.second; ++z)
                buckets[{x, z}].push_back(i);
    }

    // palette entries of the materials, added as they're needed
    std::map<std::uint16_t, std::uint16_t> palette;
    auto const layer_of = [&](std::uint16_t const Material) {
        auto const found{palette.find(Material)};
        if (found != palette.end())
            return found->second;
        auto const layer{m_streamer.layer(conversion.names[Material])};
        palette.emplace(Material, layer);
        return layer;
    };

    std::size_t made = 0, skipped = 0;
    std::size_t const side = static_cast<std::size_t>(cells) + 1;
    auto const samples{heightmap::default_paint_samples};
    std::size_t const paintside = static_cast<std::size_t>(samples) + 1;
    double const paintstep = size / samples;
    for (auto const &bucket : buckets)
    {
        auto const &key = bucket.first;
        if (m_streamer.exists(key))
        {
            ++skipped;
            continue;
        }
        auto const low{heightmap::chunk_corner(key)};
        std::vector<world_triangle> local;
        std::vector<std::uint16_t> localmaterials;
        for (auto const i : bucket.second)
        {
            local.push_back(triangles[i]);
            localmaterials.push_back(materials[i]);
        }
        triangle_grid const ground(std::move(local), low - glm::dvec2{1.0}, low + glm::dvec2{size + 1.0});
        auto const ceiling{std::numeric_limits<double>::max()};
        // heights of the grid points; where there's no ground they're taken from the nearest point which has some
        std::vector<double> heights(side * side, 0.0);
        std::vector<char> found(side * side, 0);
        bool any = false;
        for (std::size_t iz = 0; iz < side; ++iz)
            for (std::size_t ix = 0; ix < side; ++ix)
            {
                auto const index = iz * side + ix;
                if (ground.height_at(low.x + ix * cellsize, low.y + iz * cellsize, ceiling, heights[index]))
                    found[index] = 1, any = true;
            }
        if (false == any)
            continue;
        fill_from_nearest(heights, found, side);
        // the material on top at each paint sample
        std::vector<std::uint16_t> paint(paintside * paintside, 0);
        std::vector<char> painted(paintside * paintside, 0);
        std::map<std::uint16_t, std::size_t> counts;
        for (std::size_t iz = 0; iz < paintside; ++iz)
            for (std::size_t ix = 0; ix < paintside; ++ix)
            {
                double height;
                std::uint32_t triangle;
                if (false == ground.height_at(low.x + ix * paintstep, low.y + iz * paintstep, ceiling, height, &triangle))
                    continue;
                auto const index = iz * paintside + ix;
                paint[index] = localmaterials[triangle];
                painted[index] = 1;
                ++counts[paint[index]];
            }
        if (counts.empty())
        {
            // the points of the grid hit the ground, the samples in between didn't; the nearest triangle covers the chunk
            counts[localmaterials.front()] = 1;
            std::fill(paint.begin(), paint.end(), localmaterials.front());
        }
        else
            fill_from_nearest(paint, painted, paintside);
        // a chunk holds up to 8 materials, the ones covering the most; the rest is given to the one covering the most
        std::vector<std::pair<std::size_t, std::uint16_t>> ranking;
        for (auto const &count : counts)
            ranking.emplace_back(count.second, count.first);
        std::sort(ranking.begin(), ranking.end(), [](auto const &A, auto const &B) { return A.first > B.first; });
        if (ranking.size() > heightmap::max_chunk_layers)
            ranking.resize(heightmap::max_chunk_layers);

        auto data{heightmap::chunk_data::make_flat(key, m_terrain_spacing, 0.f)};
        for (std::size_t index = 0; index < data->heights.size(); ++index)
            data->heights[index] = static_cast<float>(heights[index]);
        std::map<std::uint16_t, std::size_t> slots;
        for (std::size_t slot = 0; slot < ranking.size(); ++slot)
        {
            data->layers[slot] = layer_of(ranking[slot].second);
            slots.emplace(ranking[slot].second, slot);
        }
        if (ranking.size() > 1)
        {
            auto const plane{paintside * paintside};
            data->paint = samples;
            data->weights.assign(plane * ranking.size(), 0);
            for (std::size_t index = 0; index < plane; ++index)
            {
                auto const slot{slots.find(paint[index])};
                data->weights[(slot != slots.end() ? slot->second : 0) * plane + index] = 255;
            }
        }
        if (m_streamer.add_chunk(std::move(data)))
            ++made;
    }
    forget_ground();

    // the converted ground goes from the scene, and from the text files on save
    std::set<material_handle> handles;
    for (auto const material : conversion.chosen)
        if (material < conversion.names.size())
            handles.insert(GfxRenderer->Fetch_Material(conversion.names[material]));
    auto const dropped = drop_terrain_shapes(files, handles);
    std::set<scene::layer_handle> layers;
    std::size_t binary = 0;
    for (auto const &source : conversion.files)
    {
        if (false == source.good || false == source.chosen)
            continue;
        if (false == source.text)
        {
            ++binary;
            continue;
        }
        auto const textfile{source.file + ".txtf"};
        for (std::size_t layer = 1; layer <= scene::Layers.size(); ++layer)
        {
            auto name{scene::Layers.layer(static_cast<scene::layer_handle>(layer)).name};
            replace_slashes(name);
            if (name.ends_with(textfile))
                layers.insert(static_cast<scene::layer_handle>(layer));
        }
    }
    auto const erased = scene::Layers.erase_shapes(handles, &layers);
    auto summary = format(STR_C("Ground converted: %zu chunks of heightmap terrain made, %zu shapes taken out of the scene, %zu triangle nodes go from the terrain files on save"), made, dropped, erased.first);
    if (skipped > 0)
        summary += format(STR_C(", %zu chunks kept as there was terrain already"), skipped);
    if (erased.second > 0)
        summary += format(STR_C(", %zu nodes stay as their files can't be rewritten"), erased.second);
    if (binary > 0)
        summary += format(STR_C(". %zu of the files are binary (.btf) without their text: their triangles come back with the next load, until the files are taken out of the terrain directive"), binary);
    WriteLog("Editor: " + summary, logtype::generic);
    return summary;
}

bool editor_mode::save()
{
    if (scene::Layers.empty())
    {
        // without the sources tracked during the load there's no telling where the changes belong
        ui()->set_status(STR("The scenery wasn't opened for editing. Start the simulator with: -edit <scenery file>"), true);
        return false;
    }
    first_step_done(first_step::save);

    // what can refuse the save is checked before anything is written, and the catenary files go first, all of them or none:
    // a save refused there leaves the files on the disk as they were
    for (auto const &file : catenary_scene_new_files())
    {
        if (catenary_file_name_valid(file))
            continue;
        ui()->set_status(format(STR_C("The catenary in \"%s\" couldn't be saved: %s"), file.c_str(), STR_C("The name of the catenary file can't have spaces, ';', quotes, ':' or \"..\" in it, nor start with a slash: the directive including it couldn't read it")), true);
        return false;
    }
    bool catenarywritten{false};
    // the catenary (cantilevers on the poles) lives in files of its own; a file made in the editor needs the directive, in the file
    // of the layer it was made on (the scenario file when that layer can't take it)
    std::vector<std::string> catenarynew;
    auto const same_file = [](std::string const &A, std::string const &B) {
        auto a{std::filesystem::path(A).lexically_normal().generic_string()};
        auto b{std::filesystem::path(B).lexically_normal().generic_string()};
        std::transform(a.begin(), a.end(), a.begin(), [](unsigned char const C) { return static_cast<char>(std::tolower(C)); });
        std::transform(b.begin(), b.end(), b.begin(), [](unsigned char const C) { return static_cast<char>(std::tolower(C)); });
        return a == b;
    };
    // the catenary straight in the scenery files: the node entries of the changed ones go into the files of their layers anew
    scene::node_blocks catenaryblocks;
    catenaryblocks.kinds = {"suspension", "chain", "gantry", "anchor"};
    std::vector<std::string> catenaryinline;
    for (auto const &file : catenary_scene_files())
    {
        if (false == catenary_scene_file_inline(file) || false == catenary_scene_file_changed(file))
            continue;
        scene::layer_handle target{null_handle};
        for (std::size_t layer = 1; layer <= scene::Layers.size() && target == null_handle; ++layer)
            if (scene::Layers.listed(static_cast<scene::layer_handle>(layer)) && same_file(scene::Layers.layer(static_cast<scene::layer_handle>(layer)).name, file))
                target = static_cast<scene::layer_handle>(layer);
        std::string reason;
        if (target == null_handle)
            reason = STR("it isn't in a scenery file the editor can rewrite (an include template)");
        else
            scene::Layers.accepts(target, &reason);
        if (target == null_handle || false == scene::Layers.accepts(target))
        {
            ui()->set_status(format(STR_C("The catenary in \"%s\" couldn't be saved: %s"), file.c_str(), reason.c_str()), true);
            return false;
        }
        catenaryblocks.lines[target] = catenary_scene_entries(file);
        catenaryinline.push_back(file);
    }
    if (catenary_scene_changed())
    {
        std::string message;
        if (false == catenary_scene_save(message))
        {
            ui()->set_status(format(STR_C("The catenary couldn't be saved: %s"), message.c_str()), true);
            return false;
        }
        catenarywritten = false == message.empty();
        WriteLog("Editor: catenary written: " + message, logtype::generic);
    }

    // the heightmap terrain is kept in files of its own, the scenery only needs the directive which loads it, in a layer of its own
    std::vector<std::string> rootstatements;
    std::map<scene::layer_handle, std::vector<std::string>> statements;
    if (m_streamer.active())
    {
        std::string error;
        if (false == m_streamer.save(&error))
        {
            if (catenarywritten)
                ui()->set_status(format(STR_C("The terrain couldn't be saved: %s. The catenary files are written already, the scenery files aren't: save again once it's fixed"), error.c_str()), true);
            else
                ui()->set_status(format(STR_C("The terrain couldn't be saved: %s"), error.c_str()), true);
            return false;
        }
        if (false == scene::Layers.terrain_directive())
        {
            auto const directive{"heightmap_terrain " + m_streamer.name() + " endheightmap_terrain"};
            if (auto const layer{output_layer("teren")}; layer != null_handle)
                statements[layer].push_back(directive);
            else
                rootstatements.push_back(directive);
        }
    }

    auto const terrainadded{false == rootstatements.empty() || false == statements.empty()};
    if (m_profile.changed)
        profile_store();
    setup_store();
    switch_store::tidy();
    switch_store::settle();
    infra_store();
    for (auto const &file : catenary_scene_new_files())
    {
        if (auto const layer{static_cast<scene::layer_handle>(catenary_scene_file_layer(file))}; layer > 1 && scene::Layers.accepts(layer))
            statements[scene::Layers.resolve(layer)].emplace_back("catenary " + file + " endcatenary");
        else
            rootstatements.emplace_back("catenary " + file + " endcatenary");
        catenarynew.push_back(file);
    }
    m_srk.store();
    if (false == m_saved_camera.has_value() || glm::distance(m_saved_camera->first, glm::dvec3{Camera.Pos}) > 0.5 || glm::distance(m_saved_camera->second, glm::vec3{Camera.Angle}) > 0.01f)
    {
        m_saved_camera = std::make_pair(glm::dvec3{Camera.Pos}, glm::vec3{Camera.Angle});
        scene::Layers.mark(scene::layer_handle{1}, "//$c", {editor_records::camera_line({glm::dvec3{Camera.Pos}, glm::vec3{Camera.Angle}})});
    }
    if (auto const map{editor_orthophoto::mark(m_orthophoto.settings(), m_orthophoto.enabled(), m_orthophoto.settings().north != 0.0 || m_orthophoto.settings().east != 0.0)}; false == m_orthophoto_scenery.empty() && map != m_orthophoto_mark && (m_orthophoto.enabled() || false == m_orthophoto_mark.empty()))
    {
        m_orthophoto_mark = map;
        scene::Layers.mark(scene::layer_handle{1}, "//$o", {map});
    }
    if (auto const area{editor_orthophoto::area_lines(m_orthophoto.area())}; false == m_orthophoto_scenery.empty() && area != m_orthophoto_area_mark)
    {
        m_orthophoto_area_mark = area;
        scene::Layers.mark(scene::layer_handle{1}, "//$z", area);
    }
    auto const controls{turntable_controls(rootstatements)};
    auto const noses{nose_controls(rootstatements)};
    std::vector<std::string> trailing;
    auto const placed{m_vehicle.trainset_lines(trailing)};
    if (placed == 0)
        starter_trainset(trailing);
    auto const result = scene::Layers.save(rootstatements, trailing, statements, &catenaryblocks);
    if (result.success)
        for (auto const &file : catenaryinline)
            catenary_scene_file_saved(file);
    // the project of the map after the scenery: the tracks of its lines as they were written
    model_saved(result.success);
    if (result.success && controls)
        m_turntable_included = true;
    if (result.success && noses)
        m_nose_included = true;
    if (result.success && placed > 0)
        m_vehicle.trainsets_written();
    if (result.success && placed == 0 && trailing.size() == 3)
    {
        std::istringstream header{trailing.front()};
        std::string keyword;
        std::string timetable;
        std::string track;
        double offset{0.0};
        header >> keyword >> timetable >> track >> offset;
        if (auto *path{simulation::Paths.find(track)}; path != nullptr && simulation::Vehicles.find("wmb10-6457") == nullptr)
            simulation::State.insert_trainset("wmb10-6457", path, offset, trailing[1] + "\n");
    }
    if (result.success && terrainadded)
    {
        scene::Layers.terrain_directive(true);
    }
    if (result.success)
        for (auto const &file : catenarynew)
            catenary_scene_file_included(file);
    if (false == result.success && (catenarywritten || m_streamer.active()))
    {
        // the files of the terrain and of the catenary went before the scenery files
        ui()->set_status(format("%s %s", result.message.c_str(), STR_C("Files of the terrain or of the catenary may be written already, the scenery files aren't: save again once it's fixed")), true);
        WriteLog("Editor: " + result.message, logtype::generic);
        return false;
    }
    ui()->set_status(result.message, false == result.success);
    WriteLog("Editor: " + result.message, logtype::generic);
    return result.success;
}

void editor_mode::toggle_include(scene::instance_handle const Instance)
{
    if (false == scene::Layers.tracked(Instance))
        return;
    auto const &included = scene::Layers.instance(Instance);
    if (included.dead)
    {
        // its directive is gone from the scenery file, and the place it was at with it
        ui()->set_status(format(STR_C("Include of \"%s\" was removed from the saved scenery, this can't be taken back"), included.file->c_str()), true);
        return;
    }
    scene::Layers.removed(Instance, false == included.removed);
    drives_changed();
    ui()->set_status(format(included.removed ? STR_C("Include of \"%s\" removed") : STR_C("Include of \"%s\" restored"), included.file->c_str()));
}

void editor_mode::restore_include(EditorSnapshot &Snapshot)
{
    if (Snapshot.serialized.empty())
    {
        // the include was placed or removed; either is taken back by flipping its removal
        toggle_include(Snapshot.instance);
        select_include(0);
        return;
    }
    // parameters of the include were changed. the snapshot holds the directive to go back to, and leaves with the current one
    auto current = scene::Layers.directive(Snapshot.instance);
    if (current.empty() || scene::Layers.instance(Snapshot.instance).dead)
    {
        ui()->set_status(format(STR_C("Include of \"%s\" is gone from the scenery, the change can't be taken back"), Snapshot.node_name.c_str()), true);
        return;
    }
    set_include_directive(Snapshot.instance, Snapshot.serialized);
    Snapshot.serialized = std::move(current);
    select_include(scene::Layers.removable(Snapshot.instance) ? Snapshot.instance : 0);
}

void editor_mode::restore_includes(EditorSnapshot &Snapshot)
{
    std::size_t gone{0};
    for (auto const instance : Snapshot.instances)
    {
        if (false == scene::Layers.tracked(instance) || scene::Layers.instance(instance).dead)
        {
            ++gone;
            continue;
        }
        scene::Layers.removed(instance, false == scene::Layers.instance(instance).removed);
    }
    drives_changed();
    for (auto &entry : Snapshot.directives)
    {
        auto current = scene::Layers.directive(entry.first);
        if (current.empty() || scene::Layers.instance(entry.first).dead)
        {
            ++gone;
            continue;
        }
        set_include_directive(entry.first, entry.second);
        entry.second = std::move(current);
    }
    select_include(0);
    ui()->set_status(gone > 0 ? format(STR_C("Includes gone from the saved scenery, they can't be taken back: %zu"), gone) : format(STR_C("Includes restored: %zu"), Snapshot.instances.size() + Snapshot.directives.size()), gone > 0);
}

void editor_mode::select_include(scene::instance_handle const Instance)
{
    m_instance = (scene::Layers.tracked(Instance) ? Instance : 0);
    m_include = include_selection{};
    m_include_gesture = false;
    if (m_instance == 0)
    {
        ui()->set_include(nullptr);
        return;
    }
    auto const &included = scene::Layers.instance(m_instance);
    m_include.instance = m_instance;
    m_include.target = *included.file;
    // NOTE: a template without a usable description is still presented, with its parameters unnamed
    std::string error;
    editor_includes::load(*included.file, m_include.info, error);
    if (false == editor_includes::parse_directive(scene::Layers.directive(m_instance), m_include.target, m_include.values))
    {
        m_include.values.clear();
        m_include.issue = STR_C("The directive of the include can't be read from the scenery file, its parameters can't be changed");
    }
    // with a rotation or a scale in effect the parameters don't translate to a location in the scene in a single way,
    // see place_include()
    m_include.placement = (included.context.rotation == glm::vec3{0.f} && included.context.scale == glm::vec3{1.f});
    ui()->set_include(&m_include);
}

void editor_mode::set_include_directive(scene::instance_handle const Instance, std::string const &Directive)
{
    drives_changed();
    std::string file;
    std::vector<std::string> values;
    if (scene::Layers.tracked(Instance) && editor_includes::parse_directive(Directive, file, values) && scene::Layers.instance(Instance).file != nullptr &&
        editor_includes::normalized(file) == editor_includes::normalized(*scene::Layers.instance(Instance).file))
        file.clear();
    if (false == scene::Layers.modify(Instance, Directive, file))
        return;
    std::vector<TAnimModel *> retired;
    simulation::State.rebuild_include(Instance, retired);
    // the pick of the renderer is resolved a few frames after it's requested, and can still deliver one of these
    for (auto *model : retired)
    {
        nullify_history_pointers(model);
        m_retired.emplace_back(model, 120);
    }
}

void editor_mode::apply_include()
{
    if (m_instance == 0 || false == m_include.issue.empty())
        return;
    for (auto const &value : m_include.values)
    {
        if (value == "end" || value.find_first_of("\"\r\n") != std::string::npos)
        {
            // either would cut the directive short
            ui()->set_status(STR_C("A parameter of an include can't be \"end\", or have a quotation mark in it"), true);
            select_include(m_instance); // back to the values of the directive
            return;
        }
    }
    auto before = scene::Layers.directive(m_instance);
    if (false == m_include.info.signal_kind.empty()
     && std::ranges::any_of(m_include.info.parameters, [](auto const &Parameter) { return Parameter.id == 6 && Parameter.role == "texture"; }))
    {
        // the drawn plate of a signal follows its name; a plate picked from the textures stays, and so does a drawn one given
        // another name by hand. While the name is cleared or one the plate can't carry, the plate keeps the last name, and
        // follows again once a usable name is typed. No plate, or the texture named like the signal the editor gave before the
        // plates were drawn, become the drawn one. The look, the index and the m of the plate go with it
        std::string file;
        std::vector<std::string> previous;
        if (editor_includes::parse_directive(before, file, previous) && previous.size() >= 6 && m_include.values.size() >= 6)
        {
            auto const look{signal_plate_style(previous[5])};
            auto const carried = [&](std::string const &Name) { return Name != "none" && signal_plate_drawn(signal_plate(Name, look)); };
            if (previous[0] != m_include.values[0] && m_include.values[5] == previous[5] && carried(m_include.values[0])
             && (previous[5] == signal_plate(previous[0], look) || (false == carried(previous[0]) && signal_plate_drawn(previous[5])) || signal_plate_blank(previous[0], previous[5])))
                m_include.values[5] = signal_plate(m_include.values[0], look);
        }
    }
    auto const directive = editor_includes::compose_directive(m_include.target, m_include.values);
    if (directive == before)
        return;
    std::string read_before;
    std::string read_after;
    // a signal renamed: its indicators are named after it
    std::string name_before;
    glm::dvec3 standing{0.0};
    // the signal templates known, though no signal tool looked for them yet
    if (m_include.info.category == "signal")
        signal_scan(true);
    if (false == m_include.info.signal_read.empty() || signal_template_of(m_include.target) != nullptr)
    {
        std::string file;
        std::vector<std::string> previous;
        if (editor_includes::parse_directive(before, file, previous))
        {
            if (false == m_include.info.signal_read.empty())
            {
                read_before = editor_includes::substitute(m_include.info.signal_read, previous);
                read_after = editor_includes::substitute(m_include.info.signal_read, m_include.values);
            }
            if (previous.size() >= 4 && false == m_include.values.empty() && previous.front() != m_include.values.front())
            {
                name_before = previous.front();
                standing = scene::Layers.instance(m_instance).context.offset + glm::dvec3{std::strtod(previous[1].c_str(), nullptr), std::strtod(previous[2].c_str(), nullptr), std::strtod(previous[3].c_str(), nullptr)};
            }
        }
    }
    if (false == m_include_gesture)
    {
        // a single undo step for the whole drag
        EditorSnapshot snap;
        snap.instance = m_instance;
        snap.node_name = *scene::Layers.instance(m_instance).file;
        snap.serialized = std::move(before);
        if (read_before != read_after)
            signal_renamed(read_before, read_after, snap);
        m_history.push_back(std::move(snap));
        g_redo.clear();
        m_include_gesture = true;
    }
    else if (read_before != read_after && false == m_history.empty())
        signal_renamed(read_before, read_after, m_history.back());
    set_include_directive(m_instance, directive);
    if (false == name_before.empty() && false == m_history.empty())
    {
        std::vector<std::pair<scene::instance_handle, std::string>> carried;
        signal_indicators_renamed(name_before, m_include.values.front(), standing, carried);
        history_add_directives(m_history.back(), carried);
    }
}

void editor_mode::place_include(std::string const &File, int const RotationMode, float const FixedRotation)
{
    if (scene::Layers.empty())
    {
        // the directive has to go to a scenery file, and without the sources tracked there's no telling which
        ui()->set_status(STR_C("Scenery templates can be placed only in a scenery opened for editing (-edit)"), true);
        WriteLog("Editor: scenery templates can be placed only in a scenery opened for editing (-edit)", logtype::generic);
        return;
    }
    include_info info;
    std::string issue;
    auto const parameters = editor_includes::parameter_count(File);
    if (false == editor_includes::load(File, info, issue) || false == editor_includes::complete(info, parameters, &issue))
    {
        ui()->set_status(format(STR_C("Template \"%s\" can't be placed: %s"), File.c_str(), issue.c_str()), true);
        return;
    }

    // the directive is added to the file of the active layer, and has to make sense with the placement in effect where it goes
    auto const layer = scene::Layers.resolve(scene::Layers.active());
    if (std::string reason; false == scene::Layers.accepts(layer, &reason))
    {
        ui()->set_status(format(STR_C("Template \"%s\" can't be placed: %s"), File.c_str(), (reason.empty() ? std::string{STR_C("there's no active layer to put it in")} : format(STR_C("the active layer can't take it, %s"), reason.c_str())).c_str()), true);
        return;
    }
    auto const context = scene::Layers.layer(layer).context_insert();
    if (context.rotation != glm::vec3{0.f} || context.scale != glm::vec3{1.f})
    {
        // a template can pass its parameters to an origin directive, which isn't affected by these, or straight to
        // the nodes, which are. there's no single set of parameter values which puts both at the cursor
        ui()->set_status(format(STR_C("Template \"%s\" can't be placed: the file of the active layer would receive it with a rotation or a scale in effect. Pick another layer"), File.c_str()), true);
        return;
    }
    glm::dvec3 const location = placement_on_ground(Camera.Pos + clamp_mouse_offset_to_max(GfxRenderer->Mouse_Position()));
    std::optional<float> yaw;
    if (RotationMode == functions_panel::RANDOM)
        yaw = static_cast<float>(LocalRandom(0.0, 360.0));
    else if (RotationMode == functions_panel::FIXED)
        yaw = FixedRotation;

    auto const directive = editor_includes::directive(File, info, parameters, context.to_local(location), yaw);
    auto const instance = scene::Layers.place(layer, File, directive);
    if (instance == 0)
    {
        ui()->set_status(format(STR_C("Template \"%s\" can't be placed in the active layer"), File.c_str()), true);
        return;
    }
    // show the models of the template right away. the rest of it comes into play when the saved scenery is loaded
    auto const preview = simulation::State.preview_include(directive, context, layer, instance);

    EditorSnapshot snap;
    snap.instance = instance;
    snap.node_name = File;
    m_history.push_back(std::move(snap));
    g_redo.clear();
    select_include(instance);

    ui()->set_status(format(STR_C("\"%s\" placed in layer \"%s\", models shown: %d"), info.name.c_str(), scene::Layers.layer(layer).name.c_str(), static_cast<int>(preview.first)) +
                     (preview.second > 0 ? format(STR_C(", other statements of the template, working once the scenery is saved and loaded again: %d"), static_cast<int>(preview.second)) : std::string{}));
}

void editor_mode::export_scenery()
{
    // hiding a layer clears the visibility flag of its nodes, and the flag is a part of exported node data.
    // show the hidden layers for the duration of the export, so the files get the visibility defined in the scenery
    auto const hiddenlayers = scene::Layers.hidden();
    for (auto const layer : hiddenlayers)
        scene::Layers.visible(layer, true);

    simulation::State.export_as_text(Global.SceneryFile);

    for (auto const layer : hiddenlayers)
        scene::Layers.visible(layer, false);
}

void editor_mode::handle_terrain_brush(double Deltatime)
{
    // the ground itself along the ray through the cursor in this frame
    glm::dvec3 world;
    if (false == terrain_cursor(world))
        return;
    // only when the cursor is over the terrain
    if (terrain_at(world.x, world.z) == nullptr)
        return;

    double const rate = m_terrain_brush_strength * Deltatime;
    bool shaped = false;
    switch (m_terrain_tool)
    {
    case terrain_tool::sculpt:
        shaped = m_streamer.sculpt(world.x, world.z, m_terrain_brush_radius, Global.shiftState ? -rate : rate);
        break;
    case terrain_tool::smooth:
        shaped = m_streamer.smooth(world.x, world.z, m_terrain_brush_radius, std::min(1.0, rate * 0.5));
        break;
    case terrain_tool::level:
    {
        if (false == m_terrain_stroke && m_terrain_target_from_stroke)
        {
            double height;
            if (m_streamer.height_at(world.x, world.z, height))
                m_terrain_target = static_cast<float>(height);
        }
        m_terrain_stroke = true;
        shaped = m_streamer.level(world.x, world.z, m_terrain_brush_radius, m_terrain_target, std::min(1.0, rate * 0.5), m_terrain_level_mode);
        break;
    }
    case terrain_tool::paint:
        m_streamer.paint(world.x, world.z, m_terrain_brush_radius, std::min(1.0, rate * 0.25), Global.shiftState ? std::uint16_t{0} : static_cast<std::uint16_t>(m_terrain_layer));
        break;
    case terrain_tool::restore:
        shaped = m_streamer.restore_stitching(world.x, world.z, m_terrain_brush_radius, std::min(1.0, rate * 0.5));
        break;
    case terrain_tool::holes:
        // the ground there is no longer ground for the tools which ask about it
        shaped = m_streamer.cut(world.x, world.z, m_terrain_brush_radius, false == Global.shiftState);
        break;
    case terrain_tool::grass:
    {
        if (m_streamer.grass_kinds().empty() && false == Global.shiftState)
        {
            // the first kind of the presets, so the brush grows something
            m_streamer.add_grass_kind(heightmap::grass_presets().front());
            m_grass_kind = 0;
        }
        m_grass_kind = std::clamp(m_grass_kind, 0, std::max(0, static_cast<int>(m_streamer.grass_kinds().size()) - 1));
        m_streamer.grass(world.x, world.z, m_terrain_brush_radius, std::min(1.0, rate * 0.25), static_cast<std::uint16_t>(m_grass_kind), Global.shiftState);
        break;
    }
    default:
        break;
    }
    if (shaped)
    {
        // what the road tools know about the ground is no longer true
        ground_tiles.clear();
        forget_ground_shapes();
    }
}

bool editor_mode::cursor_on_ground(glm::dvec3 &World)
{
    if (m_streamer.active() && terrain_cursor(World))
        return true;
    // no terrain under the ray: the depth read back under the cursor, as before, where it hit anything
    if (false == GfxRenderer->Mouse_Hit())
        return false;
    World = Camera.Pos + GfxRenderer->Mouse_Position();
    return true;
}

bool editor_mode::terrain_cursor(glm::dvec3 &World) const
{
    // along the ray through the cursor as it is in this frame: the depth read back lags a frame behind
    ImGuiIO const &io = ImGui::GetIO();
    if (io.DisplaySize.x <= 0.0f || io.DisplaySize.y <= 0.0f)
        return false;
    auto const inverse = glm::inverse(editor_mode::projection_matrix(io.DisplaySize.x / io.DisplaySize.y) * GfxRenderer->Camera_View_Matrix());
    glm::vec2 const ndc{io.MousePos.x / io.DisplaySize.x * 2.0f - 1.0f, 1.0f - io.MousePos.y / io.DisplaySize.y * 2.0f};
    // two points of the ray, whatever the depth range of the projection
    auto const point = [&](float const Depth) {
        auto const clip = inverse * glm::vec4(ndc, Depth, 1.0f);
        return glm::dvec3{glm::vec3{clip} / clip.w};
    };
    auto const direction = point(0.5f) - point(0.0f);
    if (glm::length(direction) < 1e-9)
        return false;
    // the top view sees from 10 km behind the plane of the camera (the near plane of its projection): the ray starts there,
    // so the ground higher than the camera is met too
    auto const back{Global.EditorOrtho ? 10000.0 : 0.0};
    auto const along{glm::normalize(direction)};
    return m_streamer.raycast(GfxRenderer->Camera_Position() + point(0.0f) - along * back, along, 5000.0 + back, World);
}

void editor_mode::render_grass_ui()
{
    auto const &kinds = m_streamer.grass_kinds();
    if (kinds.empty())
        ImGui::TextWrapped("%s", STR_C("No kinds of grass yet. Add one of the presets below; the first stroke of the brush adds a meadow."));
    m_grass_kind = std::clamp(m_grass_kind, 0, std::max(0, static_cast<int>(kinds.size()) - 1));
    for (std::size_t i = 0; i < kinds.size(); ++i)
    {
        ImGui::PushID(static_cast<int>(i));
        // a swatch of the colours of the kind, from the root to the tip
        auto *drawlist = ImGui::GetWindowDrawList();
        auto const corner = ImGui::GetCursorScreenPos();
        auto const height = ImGui::GetTextLineHeight();
        auto const colour = [](glm::vec3 const &Colour) { return ImGui::ColorConvertFloat4ToU32(ImVec4(Colour.r, Colour.g, Colour.b, 1.0f)); };
        drawlist->AddRectFilledMultiColor(corner, ImVec2(corner.x + height, corner.y + height), colour(kinds[i].tip), colour(kinds[i].tip), colour(kinds[i].base), colour(kinds[i].base));
        ImGui::Dummy(ImVec2(height, height));
        ImGui::SameLine();
        if (ImGui::Selectable(format(STR_C("%zu: %s, %.2f m, %.0f blades/m2"), i, kinds[i].name.c_str(), kinds[i].height, kinds[i].density).c_str(), static_cast<int>(i) == m_grass_kind))
            m_grass_kind = static_cast<int>(i);
        item_tooltip("Chooses the kind the brush grows: its height and its blades on a square metre; it's changed below");
        ImGui::PopID();
    }
    if (false == kinds.empty())
    {
        // the chosen kind, given to the palette once a field is left
        if (m_grass_edit_of != m_grass_kind || false == m_grass_edit_active)
        {
            m_grass_edit = kinds[m_grass_kind];
            m_grass_edit_of = m_grass_kind;
        }
        auto &kind = m_grass_edit;
        bool changed = false;
        bool active = false;
        auto const field = [&](bool const Edited) {
            changed |= ImGui::IsItemDeactivatedAfterEdit() || (Edited && false == ImGui::IsItemActive());
            active |= ImGui::IsItemActive();
        };
        char name[64];
        std::snprintf(name, sizeof(name), "%s", kind.name.c_str());
        ImGui::SetNextItemWidth(160.0f);
        if (ImGui::InputText(STR_C("Name##grass"), name, sizeof(name)))
            kind.name = name;
        field(false);
        item_tooltip("The name of the chosen kind, as the lists show it");
        ImGui::SetNextItemWidth(200.0f);
        field(ImGui::ColorEdit3(STR_C("Root colour"), &kind.base.r, ImGuiColorEditFlags_NoInputs));
        item_tooltip("Colour of the blades at the root; they pass into the tip colour towards the top");
        ImGui::SameLine();
        field(ImGui::ColorEdit3(STR_C("Tip colour"), &kind.tip.r, ImGuiColorEditFlags_NoInputs));
        item_tooltip("Colour of the tips of the blades, fresh; dried out they take the colour of Dried out");
        ImGui::SetNextItemWidth(120.0f);
        field(ImGui::DragFloat(STR_C("Height (m)##grass"), &kind.height, 0.005f, 0.02f, 2.0f, "%.2f"));
        item_tooltip("Height of an average blade in metres, 0.02 to 2");
        ImGui::SetNextItemWidth(120.0f);
        field(ImGui::SliderFloat(STR_C("Height varies by"), &kind.variation, 0.0f, 1.0f, "%.2f"));
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("%s", STR_C("Share of the height the blades differ by, either way"));
        ImGui::SetNextItemWidth(120.0f);
        field(ImGui::DragFloat(STR_C("Blade width (m)"), &kind.width, 0.0002f, 0.002f, 0.05f, "%.3f m"));
        item_tooltip("Width of a blade at its root in metres, 0.002 to 0.05 (2 mm to 5 cm)");
        ImGui::SetNextItemWidth(120.0f);
        field(ImGui::DragFloat(STR_C("Density (blades/m2)"), &kind.density, 0.5f, 1.0f, 300.0f, "%.0f"));
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("%s", STR_C("Blades on a square metre painted fully. The renderer draws fewer further away, and wider;\n"
                                          "gfx.grass.distance, gfx.grass.fadedistance and gfx.grass.density in eu07.ini set how far and how many"));
        ImGui::SetNextItemWidth(120.0f);
        field(ImGui::SliderFloat(STR_C("Lean"), &kind.bend, 0.0f, 1.0f, "%.2f"));
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("%s", STR_C("How far the tips of the blades lean over, share of their height; the wind adds to it"));
        ImGui::SetNextItemWidth(200.0f);
        field(ImGui::ColorEdit3(STR_C("Dried out"), &kind.dry.r, ImGuiColorEditFlags_NoInputs));
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("%s", STR_C("Colour the tips take as the grass dries out, in late summer, autumn and winter"));
        ImGui::SameLine();
        ImGui::SetNextItemWidth(120.0f);
        field(ImGui::SliderFloat(STR_C("Follows the seasons"), &kind.seasonal, 0.0f, 1.0f, "%.2f"));
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("%s", STR_C("How much the colour and the height change through the year with the date of the scenario:\n"
                                          "dry and low in winter, greening up in spring, fresh in May, drying out from August.\n"
                                          "0: the same all year (e.g. a watered lawn), 1: fully"));
        m_grass_edit_active = active;
        if (changed)
        {
            kind.height = std::max(0.02f, kind.height);
            kind.width = std::max(0.002f, kind.width);
            kind.density = std::max(1.0f, kind.density);
            m_streamer.grass_kind(static_cast<std::uint16_t>(m_grass_kind), kind);
        }
    }
    // the presets, added to the palette
    ImGui::TextUnformatted(STR_C("Add:"));
    for (auto const &preset : heightmap::grass_presets())
    {
        ImGui::SameLine();
        if (ImGui::SmallButton(STR(preset.name.c_str()).c_str()))
        {
            m_grass_kind = m_streamer.add_grass_kind(preset);
            m_grass_edit_of = -1;
        }
        item_tooltip("Adds this kind to the grass palette, with its colours and sizes, and chooses it");
    }
    ImGui::TextDisabled("%s", STR_C("A chunk holds up to 4 kinds of grass. LMB grows the chosen kind, Shift+LMB takes all grass away"));
    if (false == Global.gfx_grass)
        ImGui::TextColored(ImVec4(1.0f, 0.8f, 0.3f, 1.0f), "%s", STR_C("The grass isn't drawn: gfx.grass is off"));
}

void editor_mode::fill_terrain_area()
{
    auto const &layers = m_streamer.manifest().layers;
    if (m_paint_outline.size() < 3 || layers.empty())
        return;
    auto const chosen = layers[std::clamp(m_terrain_layer, 0, static_cast<int>(layers.size()) - 1)];
    // the material turned by its own angle is another entry of the palette
    auto const rotation = static_cast<float>(std::remainder(static_cast<double>(m_paint_rotation), 360.0));
    auto const layer = chosen.rotation == rotation ? static_cast<std::uint16_t>(std::clamp(m_terrain_layer, 0, static_cast<int>(layers.size()) - 1))
                                                   : m_streamer.layer(chosen.material, chosen.size, rotation);
    std::vector<glm::dvec2> outline;
    for (auto const &point : m_paint_outline)
        outline.emplace_back(point.x, point.z);
    auto const filled = m_streamer.fill(outline, m_paint_feather, layer);
    m_terrain_status = filled ? format(STR_C("Area filled with %s"), chosen.material.c_str()) : std::string(STR_C("Nothing filled: no chunk under the outline, or no room for another material"));
    if (filled)
    {
        // the outline used up: the field picked with "Outline it again" doesn't take the next outline drawn
        m_paint_outline.clear();
        m_patch_reoutline.clear();
    }
}

void editor_mode::remove_selected_chunks()
{
    // one step of the history, as the terrain changed in a frame goes
    std::size_t removed{0};
    for (auto const &key : m_terrain_selection)
        if (m_streamer.exists(key))
        {
            m_streamer.remove_chunk(key.first, key.second);
            ++removed;
        }
    m_terrain_selection.clear();
    if (removed > 0)
    {
        ground_tiles.clear();
        forget_ground_shapes();
    }
    m_terrain_status = format(STR_P("%zu chunk removed, Ctrl+Z brings it back", "%zu chunks removed, Ctrl+Z brings them back", removed), removed);
}

void editor_mode::convert_selected_chunks()
{
    // with 0.5 m spacing the paint can be as fine, the other spacings keep a sample per metre
    auto const paint = m_terrain_convert_paint ? (m_terrain_convert_spacing < 0.75f ? heightmap::default_paint_samples * 2 : heightmap::default_paint_samples) : 0;
    std::size_t converted = 0;
    for (auto const &key : m_terrain_selection)
        if (m_streamer.spacing(key.first, key.second, m_terrain_convert_spacing, paint))
            ++converted;
    if (converted > 0)
    {
        ground_tiles.clear();
        forget_ground_shapes();
    }
    m_terrain_status = format(STR_C("Chunks converted to %s: %zu of %zu"), spacing_label(m_terrain_convert_spacing), converted, m_terrain_selection.size());
}

bool editor_mode::pick_terrain_target()
{
    glm::dvec3 world;
    if (false == cursor_on_ground(world))
        return false; // nothing under the cursor
    m_terrain_target = static_cast<float>(world.y);
    m_terrain_status = format(STR_C("Target height: %.2f m"), m_terrain_target);
    return true;
}

void editor_mode::capture_terrain()
{
    TAnimModel *model = dynamic_cast<TAnimModel *>(m_node);
    if (model == nullptr || model->pModel == nullptr)
    {
        WriteLog("Editor: select a model instance to capture as terrain", logtype::generic);
        return;
    }
    if (false == ensure_terrain())
        return;

    std::vector<world_triangle> tris;
    gather_submodel_triangles(model->pModel->Root, instance_matrix(*model), tris);
    if (tris.empty())
    {
        WriteLog("Editor: selected model has no readable geometry to capture", logtype::generic);
        return;
    }

    // horizontal bounds of the captured geometry
    glm::dvec2 lo(std::numeric_limits<double>::max());
    glm::dvec2 hi(-std::numeric_limits<double>::max());
    for (auto const &t : tris)
        for (auto const &p : t)
        {
            lo = glm::min(lo, glm::dvec2(p.x, p.z));
            hi = glm::max(hi, glm::dvec2(p.x, p.z));
        }
    triangle_grid const surface(std::move(tris), lo - glm::dvec2(1.0), hi + glm::dvec2(1.0));

    // the chunks under the model are made where missing, then take its shape wherever it has any
    auto const first = heightmap::chunk_at(lo.x, lo.y);
    auto const last = heightmap::chunk_at(hi.x, hi.y);
    for (int cz = first.second; cz <= last.second; ++cz)
        for (int cx = first.first; cx <= last.first; ++cx)
            add_chunk_from_ground({cx, cz}, m_terrain_spacing);
    m_streamer.reshape(lo, hi, [&](double X, double Z, float &Height) {
        double y;
        if (false == surface.height_at(X, Z, std::numeric_limits<double>::max(), y))
            return false;
        Height = static_cast<float>(y);
        return true;
    });
    ground_tiles.clear();
    forget_ground_shapes();

    // remove the original instance (recorded as a deletion so it can be undone)
    std::string as_text;
    model->export_as_text(as_text);
    push_snapshot(model, EditorSnapshot::Action::Delete, as_text);
    m_node = nullptr;
    m_dragging = false;
    ui()->set_node(nullptr);
    erase_model(model);
}

// where a click of the insert tool puts the model: on the ground under the cursor. With nothing under it the model stood at the point
// the renderer last had under the cursor, out of sight and with nothing said; now it stands at the height 0 where the cursor points,
// or in front of the camera when the cursor points above the horizon, and Notice says where
glm::dvec3 editor_mode::insert_point(std::string &Notice)
{
    Notice.clear();
    if (GfxRenderer->Mouse_Hit())
        return placement_on_ground(Camera.Pos + clamp_mouse_offset_to_max(GfxRenderer->Mouse_Position()));
    screen_projection const projection;
    if (glm::dvec3 level; projection.on_level(ImGui::GetIO().MousePos, 0.0, level) && glm::distance(level, glm::dvec3{Camera.Pos}) <= static_cast<double>(kMaxPlacementDistance))
    {
        Notice = format(STR_C("No ground under the cursor: the model stands at the height 0 where the cursor points (%.0f, %.0f)"), level.x, level.z);
        return level;
    }
    // the camera looks along its angles, as fly_to() sets them: up and down by the first, around by the second; the model goes ahead
    // of it along the ground
    auto const yaw{static_cast<double>(Camera.Angle.y)};
    glm::dvec3 const ahead{-std::sin(yaw), 0.0, -std::cos(yaw)};
    auto const distance{std::min(30.0, static_cast<double>(kMaxPlacementDistance))};
    auto const location{placement_on_ground(glm::dvec3{Camera.Pos} + ahead * distance)};
    Notice = format(STR_C("No ground under the cursor: the model stands %.0f m in front of the camera (%.0f, %.0f)"), distance, location.x, location.z);
    return location;
}

// the ground under a point the cursor landed on. the orthophoto laid over the ground catches the cursor like any
// other surface, so the point can hang over the ground by as much as the orthophoto is lifted, or lie on the flat sheet
// the orthophoto makes where it's not fitted to the ground. what's put in the scenery is to stand on the ground itself
glm::dvec3 editor_mode::placement_on_ground(glm::dvec3 Location)
{
    return ground_at(Location);
}

glm::dvec3 editor_mode::ground_at(glm::dvec3 Location) const
{
    double constexpr reach = 2.0; // the ground is asked about this far around the point
    double constexpr slack = 0.5; // a surface this far over the point still is what the cursor landed on
    double constexpr height_tolerance = 50.0; // with nothing there or lower, how far up the ground is looked for
    float constexpr terrain_model_radius = 50.0f; // the same models count as ground as for the area fill and the orthophoto

    if (false == std::isfinite(Location.x) || false == std::isfinite(Location.y) || false == std::isfinite(Location.z))
        return Location;
    glm::dvec2 const bmin{Location.x - reach, Location.z - reach};
    glm::dvec2 const bmax{Location.x + reach, Location.z + reach};
    std::vector<world_triangle> triangles;
    gather_ground_triangles(bmin, bmax, true, terrain_model_radius, triangles);
    triangle_grid const ground(std::move(triangles), bmin, bmax);
    auto const terrains = active_terrains();
    for (double const ceiling : {Location.y + slack, Location.y + height_tolerance})
    {
        double y = -std::numeric_limits<double>::max();
        bool found = ground.height_at(Location.x, Location.z, ceiling, y);
        for (editor_terrain *terrain : terrains)
        {
            if (!terrain->contains(Location.x, Location.z))
                continue;
            double const h = terrain->height_at(Location.x, Location.z);
            if (h <= ceiling && (!found || h > y))
            {
                y = h;
                found = true;
            }
        }
        if (found)
        {
            Location.y = y;
            break;
        }
    }
    // with no ground found the point stays where the cursor landed
    return Location;
}

// puts every instance of the model the selected node shows on the ground under it
void editor_mode::drop_model_instances()
{
    auto *selected = dynamic_cast<TAnimModel *>(m_node);
    if (selected == nullptr || selected->Model() == nullptr)
    {
        ui()->set_status(STR("Select a model in the scene first"), true);
        return;
    }
    if (selected->radius() >= 50.0f)
    {
        // it'd be put on top of itself
        ui()->set_status(format(STR_C("\"%s\" is large enough to count as ground itself, so there's nothing to put it on"), selected->Model()->NameGet().c_str()), true);
        return;
    }
    std::vector<TAnimModel *> instances;
    std::vector<glm::dvec3> points;
    int locked = 0;
    for (auto *instance : simulation::Instances.sequence())
    {
        if (instance == nullptr || instance->Model() != selected->Model())
            continue;
        if (instance->from_template() || false == scene::Layers.editable(instance))
        {
            // placed by a template, or on a layer which is hidden or locked
            ++locked;
            continue;
        }
        instances.push_back(instance);
        points.push_back(instance->location());
    }
    // the ground the road tools use: terrain shapes, large models and the terrain made in the editor, without the roads and the orthophoto.
    // a point with nothing under it comes back with the height it has
    auto const heights = ground_heights(points, true);
    int moved = 0;
    for (std::size_t idx = 0; idx < instances.size(); ++idx)
    {
        if (std::abs(heights[idx] - points[idx].y) < 0.001)
            continue;
        auto *instance = instances[idx];
        // one step of the history for each instance
        push_snapshot(instance, EditorSnapshot::Action::Move);
        auto location = points[idx];
        location.y = heights[idx];
        simulation::Region->erase(instance);
        instance->location(location);
        simulation::Region->insert(instance);
        instance->mark_dirty();
        ++moved;
    }
    std::string status = format(STR_C("%d of %d copies of \"%s\" put on the ground"), moved, static_cast<int>(instances.size()), selected->Model()->NameGet().c_str());
    if (moved > 0)
        status += STR_C("; Ctrl+Z takes them back one at a time");
    if (locked > 0)
        status += format(STR_C(". Left alone, placed by a template or on a layer which can't be edited: %d"), locked);
    ui()->set_status(status);
}

namespace
{

// Rainsted writes the origin of the scenery as: //$g <system> <easting> <northing>, in kilometres. The origin read from
// what follows the mark, as northing and easting in metres
std::optional<glm::dvec2> georeference_origin(std::string const &Text)
{
    std::istringstream words(Text);
    std::string system;
    double east{0.0};
    double north{0.0};
    if (false == static_cast<bool>(words >> system >> east >> north) || system.find("1992") == std::string::npos)
        return std::nullopt;
    auto const scale = (east < 10000.0 && north < 10000.0) ? 1000.0 : 1.0;
    return glm::dvec2{north * scale, east * scale};
}

} // namespace

void editor_mode::read_georeference()
{
    if (m_georeference_read)
        return;
    m_georeference_read = true;
    m_georeference = false;
    m_georeference_line.clear();
    // the scenery file first, then the files it includes near its top: a scenery made of an include (the IRT one) keeps its
    // origin in the included file. The name of the scenery is kept in lower case, the file may have capitals in its name
    std::vector<std::filesystem::path> files{FileOnDisk(Global.asCurrentSceneryPath + Global.SceneryFile)};
    for (std::size_t index = 0; index < files.size() && false == m_georeference; ++index)
        read_georeference(files, index);
}

// looks for the origin in the first lines of a file of the scenery; the files the scenery file itself includes are added
// to the ones to look in (one level down only)
void editor_mode::read_georeference(std::vector<std::filesystem::path> &Files, std::size_t const Index)
{
    std::ifstream stream(Files[Index]);
    georeference::IncludeScanner includes;
    std::string line;
    for (int count = 0; count < 200 && std::getline(stream, line); ++count)
    {
        auto const name{includes.Take(line)};
        auto const mark = line.find("//$g");
        if (mark == std::string::npos)
        {
            if (Index == 0 && Files.size() < 8 && false == name.empty())
                Files.emplace_back(FileOnDisk(Global.asCurrentSceneryPath + name));
            continue;
        }
        auto const origin{georeference_origin(line.substr(mark + 4))};
        if (false == origin.has_value())
            continue;
        m_georeference_origin = *origin;
        m_georeference_line = line.substr(mark);
        if (false == m_georeference_line.empty() && m_georeference_line.back() == '\r')
            m_georeference_line.pop_back();
        // a line out of an included file names it, as the panels show it
        if (Index > 0)
            m_georeference_line += " (" + Files[Index].filename().string() + ")";
        m_georeference = true;
        return;
    }
}

void editor_mode::render_map_menu()
{
    auto const menu{ImGui::BeginMenu(STR_C("Map"))};
    ui::note_menu_title("Map");
    if (false == menu)
        return;
    using enum editor_commands::command;
    command_menu_item(minimap);
    ImGui::Separator();
    command_menu_item(orthophoto);
    command_menu_item(orthophoto_first);
    command_menu_item(orthophoto_settings);
    ImGui::EndMenu();
}

bool editor_mode::orthophoto_settings_open() const
{
    // their window drawn open in this frame or in the last one
    return ImGui::GetCurrentContext() != nullptr && ImGui::GetFrameCount() - m_orthophoto_frame <= 1;
}

void editor_mode::render_base_layers()
{
    auto &stored{EditorSettings.wms_layers()};
    bool save{false};
    // the WMS layers of the user's, the top one first, each drawn over the ones under it
    int moved{-1};
    int removed{-1};
    for (int i = 0; i < static_cast<int>(stored.size()); ++i)
    {
        auto &entry{stored[static_cast<std::size_t>(i)]};
        ImGui::PushID(i + 1);
        save |= ImGui::Checkbox("##visible", &entry.visible);
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("%s", STR_C("Show or hide the layer"));
        ImGui::SameLine();
        if (ImGui::TreeNode("##wms", "%s", entry.title.empty() ? entry.layers.c_str() : entry.title.c_str()))
        {
            ImGui::PushTextWrapPos(0.0f);
            ImGui::TextDisabled("%s", entry.url.c_str());
            ImGui::TextDisabled(STR_C("Layers: %s"), entry.layers.c_str());
            ImGui::PopTextWrapPos();
            ImGui::SetNextItemWidth(160.0f);
            ImGui::SliderFloat(STR_C("Opacity"), &entry.opacity, 0.0f, 1.0f, "%.2f");
            save |= ImGui::IsItemDeactivatedAfterEdit();
            if (false == entry.terms.empty())
            {
                ImGui::TextUnformatted(STR_C("Terms of the service:"));
                ImGui::PushTextWrapPos(0.0f);
                ImGui::TextDisabled("%s", entry.terms.c_str());
                ImGui::PopTextWrapPos();
            }
            if (i > 0)
            {
                if (ImGui::SmallButton(STR_C("Up")))
                    moved = i - 1;
                ImGui::SameLine();
            }
            if (i + 1 < static_cast<int>(stored.size()))
            {
                if (ImGui::SmallButton(STR_C("Down")))
                    moved = i;
                ImGui::SameLine();
            }
            if (ImGui::SmallButton(STR_C("Remove")))
                removed = i;
            ImGui::TreePop();
        }
        ImGui::PopID();
    }
    // a layer swapped with the one under it, or one taken away; the ones of the view go along
    if (moved >= 0 && moved + 1 < static_cast<int>(stored.size()))
    {
        std::swap(stored[static_cast<std::size_t>(moved)], stored[static_cast<std::size_t>(moved) + 1]);
        if (moved + 1 < static_cast<int>(m_wms.size()))
            std::swap(m_wms[static_cast<std::size_t>(moved)], m_wms[static_cast<std::size_t>(moved) + 1]);
        save = true;
    }
    if (removed >= 0)
    {
        stored.erase(stored.begin() + removed);
        if (removed < static_cast<int>(m_wms.size()))
        {
            m_wms[static_cast<std::size_t>(removed)]->enabled(false);
            m_wms[static_cast<std::size_t>(removed)]->detach_scene();
            m_wms.erase(m_wms.begin() + removed);
        }
        save = true;
    }
    if (save)
        EditorSettings.save();

    // the orthophoto at the bottom, its settings opened here from the map menu too
    ImGui::PushID("orthophoto");
    bool enabled{m_orthophoto.enabled()};
    if (ImGui::Checkbox("##visible", &enabled))
        choose_orthophoto(enabled);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", STR_C("Aerial imagery of geoportal.gov.pl under the scenery, laid out by the origin of the scenery"));
    ImGui::SameLine();
    ImGui::TextUnformatted(STR_C("Orthophoto (geoportal.gov.pl)"));
    // its settings in a window of their own, as from Map > Orthophoto settings...: unfolded here they made the layers scroll
    same_line_if_fits(STR_C("Settings..."));
    if (ImGui::SmallButton(STR_C("Settings...")))
        m_orthophoto_window = true;
    ImGui::PopID();

    // the terrain of the model under the tracks laid, as the terrain panel has it too
    if (ImGui::Checkbox(STR_C("Terrain of the model right away while laying"), &m_nmt_state.grow))
    {
        EditorSettings.terrain_while_laying(m_nmt_state.grow);
        EditorSettings.save();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", STR_C("Where the terrain of the scenery ends, the terrain model is made under the tracks as they're laid, around the cursor from the first point placed; "
                                      "the chunks there are stay as they are. Off, it's made only when asked for"));

    render_wms_adding();
}

void editor_mode::render_orthophoto_window()
{
    if (false == m_orthophoto_window)
    {
        m_orthophoto_shown = 0;
        return;
    }
    place_floating("###orthophotowindow", m_orthophoto_shown, 2);
    ImGui::SetNextWindowSize(ImVec2(460.0f * Global.ui_scale, 0.0f), ImGuiCond_FirstUseEver);
    if (ImGui::Begin((std::string(STR_C("Orthophoto settings")) + "###orthophotowindow").c_str(), &m_orthophoto_window, ImGuiWindowFlags_NoCollapse))
    {
        m_orthophoto_frame = ImGui::GetFrameCount();
        bool enabled{m_orthophoto.enabled()};
        if (ImGui::Checkbox(STR_C("Show orthophoto (geoportal.gov.pl)"), &enabled))
            choose_orthophoto(enabled);
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("%s", STR_C("Aerial imagery of geoportal.gov.pl under the scenery, laid out by the origin of the scenery"));
        ImGui::PushTextWrapPos(0.0f);
        render_orthophoto_ui();
        ImGui::PopTextWrapPos();
    }
    ImGui::End();
}

void editor_mode::render_wms_adding()
{
    auto &adding{m_wms_adding};
    ImGui::PushID("wmsadding");
    if (false == ImGui::TreeNode("##add", "%s", STR_C("Add a WMS layer")))
    {
        ImGui::PopID();
        return;
    }
    ImGui::PushTextWrapPos(0.0f);
    ImGui::TextDisabled("%s", STR_C("The address of a WMS service drawing in PUWG 1992 (EPSG:2180). Its tiles are kept in memory only and asked for only around the camera; "
                                    "what the service allows is up to you, its terms are shown below"));
    ImGui::PopTextWrapPos();
    ImGui::SetNextItemWidth(-1.0f);
    auto const entered{ImGui::InputTextWithHint("##url", "https://...", adding.url.data(), adding.url.size(), ImGuiInputTextFlags_EnterReturnsTrue)};
    std::string const url{adding.url.data()};
    if ((ImGui::Button(STR_C("Read the layers")) || entered) && false == adding.reading.valid() && false == url.empty())
    {
        adding.info.reset();
        adding.ticked.clear();
        adding.service = url;
        adding.reading = std::async(std::launch::async, [url, closing = &adding.closing]() { return editor_orthophoto::describe(url, [closing]() { return closing->load(); }); });
    }
    if (adding.reading.valid())
    {
        if (adding.reading.wait_for(std::chrono::seconds(0)) == std::future_status::ready)
        {
            adding.info = adding.reading.get();
            adding.ticked.assign(adding.info->layers.size(), 0);
        }
        else
            ImGui::TextDisabled("%s", STR_C("Reading the capabilities of the service..."));
    }
    if (adding.info.has_value())
    {
        auto const &info{*adding.info};
        ImGui::PushTextWrapPos(0.0f);
        if (false == info.error.empty())
            ImGui::TextColored(ImVec4(1.0f, 0.45f, 0.4f, 1.0f), STR_C("The service can't be read: %s"), info.error.c_str());
        if (false == info.title.empty())
            ImGui::TextUnformatted(info.title.c_str());
        if (false == info.terms.empty())
        {
            ImGui::TextUnformatted(STR_C("Terms of the service:"));
            ImGui::TextDisabled("%s", info.terms.c_str());
        }
        if (false == info.puwg && false == info.layers.empty())
            ImGui::TextColored(ImVec4(1.0f, 0.75f, 0.2f, 1.0f), "%s", STR_C("The service doesn't draw in PUWG 1992 (EPSG:2180), the editor can't lay it out"));
        ImGui::PopTextWrapPos();
        if (false == info.layers.empty())
        {
            ImGui::SetNextItemWidth(-1.0f);
            ImGui::InputTextWithHint("##filter", STR_C("Filter the layers"), adding.filter.data(), adding.filter.size());
            auto const filter{ToLower(adding.filter.data())};
            ImGui::BeginChild("##layers", ImVec2(0.0f, std::min(200.0f, ImGui::GetFrameHeightWithSpacing() * static_cast<float>(info.layers.size()) + 4.0f)), true);
            for (std::size_t i = 0; i < info.layers.size(); ++i)
            {
                auto const &[name, title]{info.layers[i]};
                auto const label{title.empty() || title == name ? name : title + " (" + name + ")"};
                if (false == filter.empty() && ToLower(label).find(filter) == std::string::npos)
                    continue;
                bool ticked{adding.ticked[i] != 0};
                ImGui::PushID(static_cast<int>(i));
                if (ImGui::Checkbox(label.c_str(), &ticked))
                    adding.ticked[i] = ticked ? 1 : 0;
                ImGui::PopID();
            }
            ImGui::EndChild();
            std::string layers;
            for (std::size_t i = 0; i < info.layers.size(); ++i)
                if (adding.ticked[i] != 0)
                    layers += (layers.empty() ? "" : ",") + info.layers[i].first;
            auto const ready{info.puwg && false == layers.empty()};
            if (false == ready)
            {
                ImGui::PushItemFlag(ImGuiItemFlags_Disabled, true);
                ImGui::PushStyleVar(ImGuiStyleVar_Alpha, ImGui::GetStyle().Alpha * 0.5f);
            }
            auto const add{ImGui::Button(STR_C("Add")) && ready};
            if (false == ready)
            {
                ImGui::PopStyleVar();
                ImGui::PopItemFlag();
            }
            if (add)
            {
                editorSettings::wms_layer entry;
                entry.url = adding.service;
                entry.layers = layers;
                entry.title = info.title.empty() ? layers : info.title;
                entry.terms = info.terms;
                // on top of the others
                EditorSettings.wms_layers().insert(EditorSettings.wms_layers().begin(), entry);
                EditorSettings.save();
                adding.info.reset();
                adding.ticked.clear();
                adding.url.fill('\0');
                adding.filter.fill('\0');
            }
        }
    }
    ImGui::TreePop();
    ImGui::PopID();
}

void editor_mode::update_wms_layers()
{
    auto const &stored{EditorSettings.wms_layers()};
    // a layer added or removed: the ones of the view made again, as the settings have them
    auto same{m_wms.size() == stored.size()};
    for (std::size_t i = 0; same && i < stored.size(); ++i)
        same = m_wms[i]->settings().service == stored[i].url && m_wms[i]->settings().layers == stored[i].layers;
    if (false == same)
    {
        for (auto &layer : m_wms)
        {
            layer->enabled(false);
            layer->detach_scene();
        }
        m_wms.clear();
        for (auto const &entry : stored)
        {
            auto layer{std::make_unique<editor_orthophoto>()};
            auto config{layer->settings()};
            config.service = entry.url;
            config.layers = entry.layers;
            config.hires = false;
            config.year = 0;
            config.in_scene = false;
            layer->settings(config);
            ground_sources(*layer);
            m_wms.push_back(std::move(layer));
        }
    }
    // laid out by the origin of the scenery and onto the ground as the orthophoto is, around the camera as far as it
    load_orthophoto_settings();
    auto const &base{m_orthophoto.settings()};
    auto const placed{base.north != 0.0 || base.east != 0.0};
    for (std::size_t i = 0; i < m_wms.size(); ++i)
    {
        auto &layer{*m_wms[i]};
        auto config{layer.settings()};
        if (config.north != base.north || config.east != base.east || config.radius != base.radius || config.drape != base.drape || config.lift != base.lift || config.height != base.height ||
            config.opacity != stored[i].opacity)
        {
            config.north = base.north;
            config.east = base.east;
            config.radius = base.radius;
            config.drape = base.drape;
            config.lift = base.lift;
            config.height = base.height;
            config.opacity = stored[i].opacity;
            layer.settings(config);
        }
        layer.enabled(stored[i].visible && placed);
        layer.update(Camera.Pos);
    }
}

void editor_mode::render_view_menu()
{
    auto const menu{ImGui::BeginMenu(STR_C("View"))};
    ui::note_menu_title("View");
    if (false == menu)
        return;
    using enum editor_commands::command;
    command_menu_item(top_view);
    // the choices in a submenu; the key goes round them
    if (ui::command_submenu(top_view_tracks, "Tracks in the top view", STR_C("Tracks in the top view")))
    {
        render_top_tracks_choice(false);
        ImGui::EndMenu();
    }
    if (ui::command_submenu(track_colours, "Track colours", STR_C("Track colours")))
    {
        constexpr std::array<char const *, 4> names{"Plain", "By the radius", "By the speed", "By the grade"};
        for (std::size_t i = 0; i < names.size(); ++i)
            if (ImGui::MenuItem(STR_C(names[i]), nullptr, static_cast<std::size_t>(m_track_colouring) == i))
                m_track_colouring = static_cast<track_colouring>(i);
        ImGui::EndMenu();
    }
    if (ImGui::BeginMenu((ui::menu_label(STR_C("Camera speed")) + "###cameraspeed").c_str()))
    {
        render_camera_settings(false);
        ImGui::EndMenu();
    }
    command_menu_item(track_labels);
    command_menu_item(show_lanes);
    command_menu_item(cursor_capture);
    command_menu_item(structure_gauge);
    ImGui::Separator();
    command_menu_item(weather_time);
    ImGui::EndMenu();
}

namespace
{

// the name of the period of the day, of the season or of the weather as the environment keeps it, translated; it ends with a colon,
// being a key of other lookups. One not known is shown as it is, without the colon
std::string environment_name(std::string_view const Key)
{
    static std::array<std::pair<std::string_view, char const *>, 12> const names{{{"day:", STRN("day")},
                                                                               {"night:", STRN("night")},
                                                                               {"winter:", STRN("winter")},
                                                                               {"spring:", STRN("spring")},
                                                                               {"summer:", STRN("summer")},
                                                                               {"autumn:", STRN("autumn")},
                                                                               {"clear:", STRN("clear")},
                                                                               {"scattered:", STRN("scattered")},
                                                                               {"broken:", STRN("broken")},
                                                                               {"overcast:", STRN("overcast")},
                                                                               {"rain:", STRN("rain")},
                                                                               {"snow:", STRN("snow")}}};
    for (auto const &[key, text] : names)
        if (key == Key)
            return STR_C(text);
    return std::string{Key.ends_with(':') ? Key.substr(0, Key.size() - 1) : Key};
}

} // namespace

void editor_mode::render_environment_window()
{
    if (false == m_environment_open)
    {
        m_environment_shown = 0;
        return;
    }
    // a window of its own over the view, not a tab over the inspector which it hid
    place_floating("###weatherwindow", m_environment_shown, 1);
    ImGui::SetNextWindowSize(ImVec2(420.0f * Global.ui_scale, 0.0f), ImGuiCond_FirstUseEver);
    if (ImGui::Begin((std::string(STR_C("Weather and time")) + "###weatherwindow").c_str(), &m_environment_open, ImGuiWindowFlags_NoCollapse))
    {
        // what the setdatetime, setweather and settemperature commands do in the driver mode; the editor doesn't take commands
        auto const set_date_time = [](int const Yearday, int const Minute) {
            simulation::Time.set_time(Yearday, Minute);
            auto const weather{Global.Weather};
            simulation::Environment.compute_season(Yearday);
            if (weather != Global.Weather)
            {
                // HACK: force re-calculation of precipitation, as the command does
                Global.Overcast = std::clamp(Global.Overcast - 0.0001f, 0.0f, 2.0f);
            }
            simulation::Environment.update_moon();
        };
        auto const &time{simulation::Time.data()};
        // the names on the left, the sliders on the right, as in the inspector of the tracks
        auto const fields{begin_fields("##environmentfields", 0.38f)};
        auto minute{time.wHour * 60 + time.wMinute};
        auto const clock{format("%02d:%02d (%s)", time.wHour, time.wMinute, environment_name(Global.Period).c_str())};
        if (fields)
            field_row("Time of day");
        if (ImGui::SliderInt("##timeofday", &minute, 0, 1439, clock.c_str()))
            set_date_time(static_cast<int>(std::round(Global.fMoveLight)), std::clamp(minute, 0, 1439));
        auto yearday{Global.fMoveLight};
        auto const day{format("%.0f (%s)", Global.fMoveLight, environment_name(Global.Season).c_str())};
        if (fields)
            field_row("Day of the year");
        if (ImGui::SliderFloat("##dayofyear", &yearday, 0.0f, 364.0f, day.c_str()))
            set_date_time(static_cast<int>(std::round(std::clamp(yearday, 0.0f, 365.0f))), time.wHour * 60 + time.wMinute);
        auto visibility{std::log(Global.fFogEnd)};
        auto const fog{format("%.0f m", Global.fFogEnd)};
        if (fields)
            field_row("Visibility");
        if (ImGui::SliderFloat("##visibility", &visibility, std::log(10.0f), std::log(50000.0f), fog.c_str()))
        {
            Global.fFogEnd = std::clamp(std::exp(visibility), 10.0f, 50000.0f);
            simulation::Environment.compute_weather();
        }
        auto overcast{Global.Overcast};
        auto const clouds{format("%.2f (%s)", Global.Overcast, environment_name(Global.Weather).c_str())};
        if (fields)
            field_row("Clouds");
        if (ImGui::SliderFloat("##overcast", &overcast, 0.0f, 2.0f, clouds.c_str()))
        {
            Global.Overcast = std::clamp(overcast, 0.0f, 2.0f);
            simulation::Environment.compute_weather();
        }
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("%s", STR_C("Up to 1 the sky clouds over, past it rain or snow falls, by the air temperature"));
        auto temperature{Global.AirTemperature};
        // the degree sign as UTF-8 bytes: the literal itself goes into the build in the ANSI code page, which ImGui shows as '?'
        auto const air{format("%.1f \xc2\xb0" "C", Global.AirTemperature)};
        if (fields)
            field_row("Air temperature");
        if (ImGui::SliderFloat("##airtemperature", &temperature, -35.0f, 40.0f, air.c_str()))
        {
            Global.AirTemperature = std::clamp(temperature, -35.0f, 40.0f);
            simulation::Environment.compute_weather();
            catenary_scene_temperature(); // ciężary kotwień idą za temperaturą
        }
        if (fields)
            ImGui::EndTable();
        // the layers of clouds, the fog and a weather report, as the weather section of a scenery describes them
        if (ImGui::CollapsingHeader(STR_C("Clouds, fog and weather report")))
            ui::weather_controls(simulation::Environment.weather());
        ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
        ImGui::TextWrapped("%s", STR_C("Seen in the editor only; the scenery keeps its own time and weather"));
        ImGui::PopStyleColor();
    }
    ImGui::End();
}

void editor_mode::render_new_scenery_popup()
{
    if (m_newscenery_asked)
    {
        ImGui::OpenPopup(STR_C("New scenery##restart"));
        m_newscenery_asked = false;
    }
    if (false == ImGui::BeginPopupModal(STR_C("New scenery##restart"), nullptr, ImGuiWindowFlags_AlwaysAutoResize))
        return;
    ImGui::TextUnformatted(STR_C("The editor starts again, with the wizard of a new scenery."));
    auto const editsession{false == scene::Layers.empty()};
    if (false == m_history.empty())
        ImGui::TextColored(ImVec4(1.0f, 0.7f, 0.3f, 1.0f), "%s", STR_C("What isn't saved of this scenery is lost."));
    if (editsession && ImGui::Button(STR_C("Save and start the wizard")))
    {
        if (save() && false == restart_for_new_scenery())
            ui()->set_status(STR_C("The editor couldn't be started again"), true);
        ImGui::CloseCurrentPopup();
    }
    if (editsession)
        ImGui::SameLine();
    if (ImGui::Button(STR_C("Start the wizard")))
    {
        if (false == restart_for_new_scenery())
            ui()->set_status(STR_C("The editor couldn't be started again"), true);
        ImGui::CloseCurrentPopup();
    }
    ImGui::SameLine();
    if (ImGui::Button(STR_C("Cancel")))
        ImGui::CloseCurrentPopup();
    ImGui::EndPopup();
}

bool editor_mode::restart_for_new_scenery()
{
    return restart_editor(std::string{});
}

bool editor_mode::restart_editor(std::string const &Scenery)
{
#ifdef _WIN32
    _putenv("EU07_EDITOR_SELFTEST=");
    wchar_t path[MAX_PATH];
    if (GetModuleFileNameW(nullptr, path, MAX_PATH) == 0)
        return false;
    std::wstring command{L"\"" + std::wstring{path} + L"\" -edit"};
    if (false == Scenery.empty())
        command += L" \"" + std::filesystem::path(Scenery).wstring() + L"\"";
    STARTUPINFOW startup{};
    startup.cb = sizeof(startup);
    PROCESS_INFORMATION process{};
    if (false == CreateProcessW(nullptr, command.data(), nullptr, nullptr, FALSE, 0, nullptr, nullptr, &startup, &process))
        return false;
    CloseHandle(process.hThread);
    CloseHandle(process.hProcess);
#else
    unsetenv("EU07_EDITOR_SELFTEST");
    char path[4096];
    auto const size{readlink("/proc/self/exe", path, sizeof(path) - 1)};
    if (size <= 0)
        return false;
    path[size] = '\0';
    char edit[]{"-edit"};
    std::string scenery{Scenery};
    char *arguments[]{path, edit, scenery.empty() ? nullptr : scenery.data(), nullptr};
    posix_spawnattr_t attributes;
    posix_spawnattr_init(&attributes);
    posix_spawnattr_setflags(&attributes, POSIX_SPAWN_SETSID);
    pid_t child;
    auto const result{posix_spawn(&child, path, nullptr, &attributes, arguments, environ)};
    posix_spawnattr_destroy(&attributes);
    if (result != 0)
        return false;
#endif
    WriteLog(Scenery.empty() ? std::string{"Editor: started again for a new scenery"} : "Editor: started again with scenery " + Scenery);
    Application.queue_quit(true);
    return true;
}

void editor_mode::render_open_scenery_popup()
{
    auto const lower = [](std::string Text) {
        std::transform(Text.begin(), Text.end(), Text.begin(), [](unsigned char const Character) { return static_cast<char>(std::tolower(Character)); });
        return Text;
    };
    if (m_openscenery_asked)
    {
        m_openscenery_asked = false;
        m_openscenery_list.clear();
        m_openscenery_choice.clear();
        std::error_code error;
        for (std::filesystem::directory_iterator entry{Global.asCurrentSceneryPath, error}, end; entry != end; entry.increment(error))
        {
            std::string name;
            try
            {
                name = entry->path().filename().string();
            }
            catch (std::exception const &)
            {
                continue;
            }
            std::error_code status;
            if (entry->is_regular_file(status) && name.size() > 4 && lower(name.substr(name.size() - 4)) == ".scn" && name.front() != '$')
                m_openscenery_list.emplace_back(name);
        }
        std::sort(m_openscenery_list.begin(), m_openscenery_list.end(), [&](std::string const &A, std::string const &B) { return lower(A) < lower(B); });
        ImGui::OpenPopup(STR_C("Open scenery##restart"));
    }
    if (false == ImGui::BeginPopupModal(STR_C("Open scenery##restart"), nullptr, ImGuiWindowFlags_AlwaysAutoResize))
        return;
    ImGui::TextUnformatted(STR_C("The editor starts again with the scenery chosen below."));
    ImGui::SetNextItemWidth(360.0f);
    if (ImGui::IsWindowAppearing())
        ImGui::SetKeyboardFocusHere();
    ImGui::InputTextWithHint("##opensearch", STR_C("search"), m_openscenery_search, sizeof(m_openscenery_search));
    std::string const text{lower(m_openscenery_search)};
    ImGui::BeginChild("##openlist", ImVec2(360.0f, ImGui::GetTextLineHeightWithSpacing() * 14.0f), true);
    for (auto const &name : m_openscenery_list)
    {
        if (false == text.empty() && lower(name).find(text) == std::string::npos)
            continue;
        if (ImGui::Selectable(name.c_str(), name == m_openscenery_choice, ImGuiSelectableFlags_AllowDoubleClick))
        {
            m_openscenery_choice = name;
            if (ImGui::IsMouseDoubleClicked(0) && false == restart_editor(name))
                ui()->set_status(STR_C("The editor couldn't be started again"), true);
        }
    }
    ImGui::EndChild();
    auto const editsession{false == scene::Layers.empty()};
    if (false == m_history.empty())
        ImGui::TextColored(ImVec4(1.0f, 0.7f, 0.3f, 1.0f), "%s", STR_C("What isn't saved of this scenery is lost."));
    auto const chosen{false == m_openscenery_choice.empty()};
    if (chosen && editsession && ImGui::Button(STR_C("Save and open")))
    {
        if (save() && false == restart_editor(m_openscenery_choice))
            ui()->set_status(STR_C("The editor couldn't be started again"), true);
        ImGui::CloseCurrentPopup();
    }
    if (chosen && editsession)
        ImGui::SameLine();
    if (chosen && ImGui::Button(STR_C("Open")))
    {
        if (false == restart_editor(m_openscenery_choice))
            ui()->set_status(STR_C("The editor couldn't be started again"), true);
        ImGui::CloseCurrentPopup();
    }
    if (chosen)
        ImGui::SameLine();
    if (ImGui::Button(STR_C("Cancel")))
        ImGui::CloseCurrentPopup();
    ImGui::EndPopup();
}

void editor_mode::terrain_workspace(bool const Open)
{
    m_terrain_open = Open;
    // the terrain takes the place of the power lines as the field of work
    if (Open && m_power_open)
    {
        m_power_open = false;
        power_leave();
    }
    if (false == Open)
        m_terrain_tool = terrain_tool::none;
    else if (m_streamer.active())
        m_terrain_spacing = m_streamer.manifest().spacing;
}

editor_mode::texture_offer editor_mode::terrain_texture_offer(char const *None)
{
    return {STR_C("In the palette and on the water of this terrain:"),
            [this]() {
                std::vector<texture_use> list;
                auto const add = [&](std::string const &Name, char const *Note) {
                    if (Name.empty() || Name == "none" || std::any_of(list.begin(), list.end(), [&](texture_use const &Use) { return Use.name == Name; }))
                        return;
                    list.push_back({null_handle, Name, 0, Note});
                };
                for (auto const &layer : m_streamer.manifest().layers)
                    add(layer.material, STR_C("In the palette of the terrain"));
                add(m_streamer.manifest().water_material, STR_C("The default water material"));
                for (auto const &body : m_streamer.water())
                    add(body.material, STR_C("On a body of water"));
                return list;
            },
            None, ""};
}

void editor_mode::render_terrain_tool_options()
{
    render_terrain_card();
    render_terrain_ui();
}

void editor_mode::render_object_menu()
{
    auto const menu{ImGui::BeginMenu(STR_C("Objects"))};
    ui::note_menu_title("Objects");
    if (false == menu)
        return;
    command_menu_item(editor_commands::command::drop_instances);
    ImGui::EndMenu();
}

void editor_mode::add_area_fill_point()
{
    // the ground along the ray through the cursor in this frame
    glm::dvec3 world;
    if (false == cursor_on_ground(world))
        return; // no ground under the cursor

    // the outline gives the fill the height to look for the ground at, and the height of what it finds no ground for
    m_fill_points.push_back(placement_on_ground(world));
}

fill_store::area editor_mode::fill_settings() const
{
    fill_store::area area;
    area.set_kind = static_cast<int>(m_fill_source.kind);
    area.set_id = m_fill_source.id;
    area.density = std::max(0.0f, m_fill_density);
    area.spacing = std::max(0.0f, m_fill_min_spacing);
    area.scale_min = std::max(0.01f, std::min(m_fill_scale_min, m_fill_scale_max));
    area.scale_max = std::max(0.01f, std::max(m_fill_scale_min, m_fill_scale_max));
    area.random_rotation = m_fill_random_rotation;
    // without the random rotation the one of the Functions panel goes with the area, a fixed one or none
    area.rotation = (false == m_fill_random_rotation && ui()->rot_mode() == functions_panel::FIXED) ? ui()->rot_val() : 0.0f;
    area.models_as_ground = m_fill_models_as_ground;
    if (m_fill_source.kind == model_set_ref::source::manual)
        area.templates = m_fill_custom;
    else
        for (auto const *entry : ui()->nodebank().set_entries(m_fill_source))
            area.templates.push_back(*entry);
    area.templates.erase(std::remove_if(area.templates.begin(), area.templates.end(), [](std::string const &Template) { return Template.empty(); }), area.templates.end());
    return area;
}

std::vector<TAnimModel *> editor_mode::fill_area_models(std::string const &Id) const
{
    std::vector<TAnimModel *> models;
    if (Id.empty())
        return models;
    for (auto *model : simulation::Instances.sequence())
        if (model != nullptr && fill_store::owns(Id, model->name()))
            models.push_back(model);
    return models;
}

std::size_t editor_mode::erase_fill_area_models(std::string const &Id)
{
    auto const models{fill_area_models(Id)};
    for (auto *model : models)
    {
        if (m_node == model)
        {
            m_node = nullptr;
            ui()->set_node(nullptr);
        }
        erase_model(model);
    }
    return models.size();
}

std::size_t editor_mode::place_fill_area(fill_store::area const &Area, std::size_t &Target, std::size_t &Unsupported)
{
    // limits keeping a single click from freezing the editor for too long
    std::size_t constexpr max_objects = 20000;
    // the models go to the layer of the area, whichever is active (on an undo, on a change): the area and its models are saved together;
    // the active one if the area's is gone
    auto layer{scene::Layers.resolve(Area.layer)};
    if (false == scene::Layers.listed(layer))
        layer = null_handle;
    // large model instances (e.g. terrain tiles) are treated as ground, smaller ones (houses, trees) are not
    float constexpr terrain_model_radius = 50.0f;
    // ground is searched up to this far above the height interpolated from the outline points,
    // so hills inside the outline are found but bridges or roofs high above it are not
    double constexpr height_tolerance = 50.0;

    Target = 0;
    Unsupported = 0;
    auto const &outline{Area.outline};
    if (outline.size() < 3 || Area.templates.empty())
        return 0;

    // every random number of the fill comes from its seed, so the area filled again with the same settings gets the same objects
    std::mt19937 random{Area.seed}; // NOSONAR(cpp:S2245) the placement of models, not security: it must repeat from the seed
    auto const uniform = [&](double const Low, double const High) { return std::uniform_real_distribution<double>{Low, High}(random); };

    // area bounds
    glm::dvec2 bmin(std::numeric_limits<double>::max());
    glm::dvec2 bmax(-std::numeric_limits<double>::max());
    for (auto const &p : outline)
    {
        bmin = glm::min(bmin, glm::dvec2(p.x, p.z));
        bmax = glm::max(bmax, glm::dvec2(p.x, p.z));
    }
    double const area = polygon_area_xz(outline);
    Target = static_cast<std::size_t>(std::min<double>(std::round(area / 10000.0 * std::max(0.0f, Area.density)), max_objects));
    if (Target == 0)
        return 0;

    // scatter points: random samples inside the outline, rejecting the ones closer than the minimal spacing
    // to an already accepted point (checked on a hashed grid with cell size == spacing)
    double const spacing = std::max(0.0f, Area.spacing);
    std::unordered_map<std::int64_t, std::vector<std::size_t>> occupancy;
    auto const cell_key = [](std::int64_t const X, std::int64_t const Z) { return (X << 32) ^ (Z & 0xffffffff); };
    std::vector<glm::dvec2> points;
    points.reserve(Target);
    for (std::size_t attempt = 0; attempt < Target * 30 && points.size() < Target; ++attempt)
    {
        glm::dvec2 const p(uniform(bmin.x, bmax.x), uniform(bmin.y, bmax.y));
        if (false == point_in_polygon_xz(outline, p.x, p.y))
            continue;
        if (spacing > 0.0)
        {
            auto const cx = static_cast<std::int64_t>(std::floor(p.x / spacing));
            auto const cz = static_cast<std::int64_t>(std::floor(p.y / spacing));
            bool free = true;
            for (std::int64_t dz = -1; dz <= 1 && free; ++dz)
                for (std::int64_t dx = -1; dx <= 1 && free; ++dx)
                {
                    auto const lookup = occupancy.find(cell_key(cx + dx, cz + dz));
                    if (lookup == occupancy.end())
                        continue;
                    for (auto const idx : lookup->second)
                        if (glm::distance(points[idx], p) < spacing)
                        {
                            free = false;
                            break;
                        }
                }
            if (!free)
                continue;
            occupancy[cell_key(cx, cz)].push_back(points.size());
        }
        points.push_back(p);
    }

    // ground geometry within the area
    std::vector<world_triangle> triangles;
    gather_ground_triangles(bmin, bmax, Area.models_as_ground, terrain_model_radius, triangles);
    triangle_grid const ground(std::move(triangles), bmin, bmax);
    auto const terrains = active_terrains();

    std::size_t placed{0};
    std::size_t number{0};
    for (auto const &p : points)
    {
        // the random numbers of the point are drawn before anything can skip it, so the points after it get the same ones
        auto const pick{uniform(0.0, 1.0)};
        auto const yaw{uniform(0.0, 360.0)};
        auto const scale{uniform(0.0, 1.0)};

        // reference height: the outline points, weighted by inverse squared distance
        double weights = 0.0, reference = 0.0;
        for (auto const &v : outline)
        {
            double const w = 1.0 / std::max(1e-6, glm::length2(glm::dvec2(v.x, v.z) - p));
            weights += w;
            reference += w * v.y;
        }
        reference /= weights;
        double const ceiling = reference + height_tolerance;

        double y = -std::numeric_limits<double>::max();
        bool found = ground.height_at(p.x, p.y, ceiling, y);
        for (editor_terrain *terrain : terrains)
        {
            if (!terrain->contains(p.x, p.y))
                continue;
            double const h = terrain->height_at(p.x, p.y);
            if (h <= ceiling && (!found || h > y))
            {
                y = h;
                found = true;
            }
        }
        if (!found)
        {
            y = reference;
            ++Unsupported;
        }

        glm::dvec3 const location(p.x, y, p.y);
        if (!simulation::Region->point_inside(location))
            continue;

        auto const &src = Area.templates[std::min(Area.templates.size() - 1, static_cast<std::size_t>(pick * static_cast<double>(Area.templates.size())))];
        // named after the area, so its models are found again in a scenery loaded later
        TAnimModel *cloned = simulation::State.create_model(src, fill_store::model_name(Area.id, number++), location, layer);
        if (!cloned)
            continue;
        if (Area.random_rotation)
            m_editor.rotate(cloned, glm::vec3{0.0f, static_cast<float>(yaw), 0.0f}, 1);
        else if (Area.rotation != 0.0f)
            m_editor.rotate(cloned, glm::vec3{0.0f, Area.rotation, 0.0f}, 0);
        if (Area.scale_min != 1.0f || Area.scale_max != 1.0f)
            cloned->Scale(static_cast<float>(Area.scale_min + (Area.scale_max - Area.scale_min) * scale));
        ++placed;
    }
    return placed;
}

void editor_mode::finish_area_fill()
{
    if (m_fill_points.size() < 3)
    {
        m_fill_status = STR("Outline needs at least 3 points");
        return;
    }
    auto area{fill_settings()};
    if (area.templates.empty())
    {
        m_fill_status = STR("Selected model package is empty");
        return;
    }
    area.outline = m_fill_points;
    if (std::round(polygon_area_xz(area.outline) / 10000.0 * area.density) < 1.0)
    {
        m_fill_status = STR("Density too low for this area, nothing to place");
        return;
    }
    // a changed area keeps its name and the names of its models, a new one gets them
    auto const *before{m_fill_editing.empty() ? nullptr : fill_store::find(m_fill_editing)};
    fill_undo undo;
    if (before != nullptr)
    {
        undo.what = fill_undo::kind::changed;
        undo.before = *before;
        area.id = before->id;
        area.label = before->label;
        // its own rotation, unless the rotation of the Functions panel was changed since it was picked up
        if (false == area.random_rotation && false == before->random_rotation && static_cast<int>(ui()->rot_mode()) == m_fill_editing_panel_mode &&
            ui()->rot_val() == m_fill_editing_panel_value)
            area.rotation = m_fill_editing_rotation;
        erase_fill_area_models(area.id);
    }
    else
    {
        undo.what = fill_undo::kind::added;
        area.id = fill_store::next_id();
        area.label = format(STR_C("Area %zu"), fill_store::areas().size() + 1);
    }
    undo.id = area.id;
    area.seed = static_cast<std::uint32_t>(LocalRandom(0.0, 4294967295.0));
    // a changed area stays in its layer, with its models; a new one goes to the active layer
    area.layer = before != nullptr ? undo.before.layer : scene::Layers.active();

    std::size_t target{0};
    std::size_t unsupported{0};
    area.objects = place_fill_area(area, target, unsupported);
    fill_store::put(area);
    m_fill_undo = std::move(undo);
    m_fill_points.clear();
    m_fill_editing.clear();

    m_fill_status = format(STR_C("%s: placed %zu of %zu objects"), area.label.c_str(), area.objects, target);
    if (area.objects < target)
        m_fill_status += STR_C(" (limited by min. spacing)");
    if (unsupported > 0)
        m_fill_status += format(STR_C(", without ground under them (height from the outline): %zu"), unsupported);
    WriteLog("Editor: area fill - " + m_fill_status, logtype::generic);
}

void editor_mode::cancel_area_fill()
{
    if (false == m_fill_editing.empty())
    {
        if (auto const *area{fill_store::find(m_fill_editing)})
            m_fill_status = format(STR_C("%s left as it was"), area->label.c_str());
        m_fill_editing.clear();
    }
    m_fill_points.clear();
}

void editor_mode::edit_fill_area(std::string const &Id)
{
    auto const *area{fill_store::find(Id)};
    if (area == nullptr)
        return;
    m_fill_editing = Id;
    m_fill_points = area->outline;
    m_fill_density = area->density;
    m_fill_min_spacing = area->spacing;
    m_fill_scale_min = area->scale_min;
    m_fill_scale_max = area->scale_max;
    m_fill_random_rotation = area->random_rotation;
    m_fill_editing_rotation = area->rotation;
    m_fill_editing_panel_mode = static_cast<int>(ui()->rot_mode());
    m_fill_editing_panel_value = ui()->rot_val();
    m_fill_models_as_ground = area->models_as_ground;
    // the set the models came from, while it still holds the same templates; otherwise the templates of the area themselves
    model_set_ref source;
    source.kind = static_cast<model_set_ref::source>(std::clamp(area->set_kind, 0, 2));
    source.id = area->set_id;
    std::vector<std::string> entries;
    if (source.kind != model_set_ref::source::manual)
        for (auto const *entry : ui()->nodebank().set_entries(source))
            if (false == entry->empty())
                entries.push_back(*entry);
    if (source.kind != model_set_ref::source::manual && entries == area->templates)
        m_fill_source = source;
    else
    {
        m_fill_source = model_set_ref{};
        m_fill_custom = area->templates;
        m_fill_custom_idx = -1;
    }
    m_fill_status = format(STR_C("%s picked up: change the outline or the settings, Enter fills it anew, Esc leaves it as it was"), area->label.c_str());
}

void editor_mode::remove_fill_area(std::string const &Id)
{
    auto const *area{fill_store::find(Id)};
    if (area == nullptr)
        return;
    if (m_fill_editing == Id)
    {
        m_fill_editing.clear();
        m_fill_points.clear();
    }
    fill_undo undo;
    undo.what = fill_undo::kind::removed;
    undo.id = Id;
    undo.before = *area;
    auto const removed{erase_fill_area_models(Id)};
    m_fill_status = format(STR_C("%s removed with its %zu objects"), undo.before.label.c_str(), removed);
    fill_store::forget(Id);
    m_fill_undo = std::move(undo);
}

void editor_mode::show_fill_area(std::string const &Id)
{
    auto const *area{fill_store::find(Id)};
    if (area == nullptr || area->outline.empty())
        return;
    glm::dvec3 low{std::numeric_limits<double>::max()};
    glm::dvec3 high{-std::numeric_limits<double>::max()};
    for (auto const &point : area->outline)
    {
        low = glm::min(low, point);
        high = glm::max(high, point);
    }
    auto const centre{(low + high) * 0.5};
    auto const extent{std::max(30.0, std::max(high.x - low.x, high.z - low.z))};
    // from the south-east, high enough to see the whole outline
    Camera.Pos = centre + glm::dvec3{-0.5 * extent, 0.8 * extent, 0.5 * extent};
    auto const look{glm::normalize(centre - Camera.Pos)};
    Camera.Angle = glm::vec3(static_cast<float>(std::asin(std::clamp(look.y, -1.0, 1.0))), static_cast<float>(std::atan2(-look.x, -look.z)), 0.0f);
    Camera.Velocity = {};
    Camera.m_owner = nullptr;
    m_focus_active = false;
    Global.pCamera = Camera;
}

void editor_mode::undo_last_area_fill()
{
    if (false == m_fill_undo.has_value())
        return;
    auto const undo{std::move(*m_fill_undo)};
    m_fill_undo.reset();
    if (m_fill_editing == undo.id)
    {
        m_fill_editing.clear();
        m_fill_points.clear();
    }
    auto const removed{erase_fill_area_models(undo.id)};
    if (undo.what == fill_undo::kind::added)
    {
        fill_store::forget(undo.id);
        m_fill_status = format(STR_C("Removed %zu objects of the last fill"), removed);
        return;
    }
    // changed or removed: the area as it was, filled again from its seed, which gives the same objects
    std::size_t target{0};
    std::size_t unsupported{0};
    auto before{undo.before};
    before.objects = place_fill_area(before, target, unsupported);
    fill_store::put(before);
    m_fill_status = format(STR_C("%s back as it was, %zu objects"), before.label.c_str(), before.objects);
}

void editor_mode::draw_area_fill_outline() const
{
    // same camera-relative view and clean perspective the transform gizmo uses
    ImGuiIO const &io = ImGui::GetIO();
    glm::mat4 const view = GfxRenderer->Camera_View_Matrix();
    glm::dvec3 const camerapos = GfxRenderer->Camera_Position();
    float const aspect = io.DisplaySize.y > 0.0f ? io.DisplaySize.x / io.DisplaySize.y : 1.0f;
    glm::mat4 const viewprojection = editor_mode::projection_matrix(aspect) * view;

    auto const to_clip = [&](glm::dvec3 const &Point) { return viewprojection * glm::vec4(glm::vec3(Point - camerapos), 1.0f); };
    auto const to_screen = [&](glm::vec4 const &Clip) {
        return ImVec2((Clip.x / Clip.w * 0.5f + 0.5f) * io.DisplaySize.x, (0.5f - Clip.y / Clip.w * 0.5f) * io.DisplaySize.y);
    };
    float constexpr nearw = 0.1f;

    ImDrawList *drawlist = ImGui::GetBackgroundDrawList(ImGui::GetMainViewport());
    auto const draw_edges = [&](std::vector<glm::dvec3> const &Points, bool const Open, ImU32 const Color, ImU32 const Closing, float const Thickness) {
        std::size_t const count = Points.size();
        for (std::size_t i = 0; i < count; ++i)
        {
            bool const closing = (i + 1 == count);
            if (closing && (count < 3 || (Open && Closing == 0)))
                break;
            glm::vec4 a = to_clip(Points[i]);
            glm::vec4 b = to_clip(Points[(i + 1) % count]);
            // clip the edge against the near plane, so points behind the camera don't flip across the screen
            if (a.w < nearw && b.w < nearw)
                continue;
            if (a.w < nearw)
                a = glm::mix(a, b, (nearw - a.w) / (b.w - a.w));
            else if (b.w < nearw)
                b = glm::mix(b, a, (nearw - b.w) / (a.w - b.w));
            drawlist->AddLine(to_screen(a), to_screen(b), closing && Open ? Closing : Color, Thickness);
        }
    };

    // the areas on the list, the one under the cursor in the list brighter; the one being changed is drawn as the outline
    for (auto const &area : fill_store::areas())
    {
        if (area.id == m_fill_editing)
            continue;
        auto const hovered{area.id == m_fill_hover};
        draw_edges(area.outline, false, hovered ? IM_COL32(120, 230, 255, 255) : IM_COL32(120, 200, 255, 110), 0, hovered ? 3.0f : 1.5f);
    }

    if (m_fill_points.empty())
        return;
    ImU32 const edgecolor = IM_COL32(255, 200, 40, 230);
    ImU32 const closingcolor = IM_COL32(255, 200, 40, 110);
    draw_edges(m_fill_points, true, edgecolor, closingcolor, 2.0f);
    std::size_t const count = m_fill_points.size();
    for (std::size_t i = 0; i < count; ++i)
    {
        glm::vec4 const c = to_clip(m_fill_points[i]);
        if (c.w < nearw)
            continue;
        drawlist->AddCircleFilled(to_screen(c), i == 0 ? 6.0f : 4.0f, i == 0 ? IM_COL32(255, 90, 40, 255) : edgecolor);
    }
}

void editor_mode::render_area_fill()
{
    // the mouse and the keys are on the card of the tool
    if (false == m_fill_editing.empty())
        if (auto const *editing{fill_store::find(m_fill_editing)})
            ImGui::TextColored(ImVec4(0.47f, 0.9f, 1.0f, 1.0f), STR_C("Changing: %s"), editing->label.c_str());
    double const area = polygon_area_xz(m_fill_points);
    // the square sign written as its utf-8 bytes: the game is built without /utf-8 where it has the debug symbols
    ImGui::Text(STR_C("Points: %zu   Area: %.0f m\xC2\xB2 (%.2f ha)"), m_fill_points.size(), area, area / 10000.0);
    if (ImGui::Button(STR_C("Remove last point")) && !m_fill_points.empty())
        m_fill_points.pop_back();
    item_tooltip("Takes back the last point of the outline. Backspace does the same");
    ImGui::SameLine();
    if (ImGui::Button(STR_C("Clear outline")))
        cancel_area_fill();
    item_tooltip("Drops all the points of the outline; an area picked up for a change stays as it was. Esc does the same");

    ImGui::Separator();

    // model package: a hand-assembled list, a user-defined set or a node bank group
    auto &bank = ui()->nodebank();
    bank.set_combo(STR_C("Model set"), m_fill_source, STR_C("Custom list"));
    item_tooltip("The models the area is filled with: a list made here, one of the model sets or a group of the node bank. Each object is one of them picked at random");
    if (m_fill_source.kind == model_set_ref::source::manual)
        bank.manual_list("fillset", m_fill_custom, m_fill_custom_idx);
    else
        ImGui::TextDisabled(STR_C("%zu templates in set"), bank.set_entries(m_fill_source).size());

    ImGui::Separator();

    ImGui::SetNextItemWidth(120.0f);
    ImGui::InputFloat(STR_C("Density (objects/ha)"), &m_fill_density, 10.0f, 100.0f, "%.1f");
    item_tooltip("How many objects are put on each hectare of the area (1 ha = 10 000 square metres)");
    m_fill_density = std::max(0.0f, m_fill_density);
    ImGui::PushID("areafill");
    auto const more{ImGui::TreeNode(STR_C("More settings"))};
    item_tooltip("The spacing, the scale and the turn of the objects, and what counts as the ground under them");
    if (more)
    {
        ImGui::SetNextItemWidth(120.0f);
        ImGui::InputFloat(STR_C("Min. spacing (m)"), &m_fill_min_spacing, 0.5f, 2.0f, "%.1f");
        item_tooltip("No two objects are put closer to each other than this many metres; 0 lets them stand anywhere");
        m_fill_min_spacing = std::max(0.0f, m_fill_min_spacing);
        ImGui::SetNextItemWidth(200.0f);
        ImGui::DragFloatRange2(STR_C("Scale"), &m_fill_scale_min, &m_fill_scale_max, 0.01f, 0.1f, 5.0f, "min %.2f", "max %.2f");
        item_tooltip("Each object is scaled by a factor picked at random between min and max; 1 is the size of the model");
        ImGui::Checkbox(STR_C("Random rotation"), &m_fill_random_rotation);
        item_tooltip("Each object turned at random around the vertical axis; off, they're all turned as the rotation below says");
        if (!m_fill_random_rotation)
            ui()->render_rotation_controls();
        ImGui::Checkbox(STR_C("Large models count as ground (terrain tiles)"), &m_fill_models_as_ground);
        item_tooltip("The objects stand also on the large models (a radius of 50 m or more), such as the tiles of a terrain made of models; off, only on the terrain");
        ImGui::TreePop();
    }
    ImGui::PopID();

    ImGui::Text(STR_C("Estimated objects: %.0f"), std::round(area / 10000.0 * m_fill_density));
    item_tooltip("The area times the density; at most 20 000 objects are put, and fewer where the min. spacing leaves no room for them");

    if (ImGui::Button(m_fill_editing.empty() ? STR_C("Fill area (Enter)") : STR_C("Fill again (Enter)")))
        finish_area_fill();
    item_tooltip("Fills the outline with the models and puts the area on the list below, where it can be changed later");
    ImGui::SameLine();
    if (m_fill_undo.has_value())
    {
        if (ImGui::Button(STR_C("Undo last fill")))
            undo_last_area_fill();
        item_tooltip("Takes back the last fill, change or removal of an area: its models go away or come back as they were");
    }
    else
        ImGui::TextDisabled("%s", STR_C("Undo last fill"));

    if (!m_fill_status.empty())
        ImGui::TextWrapped("%s", m_fill_status.c_str());

    render_fill_area_list();
}

void editor_mode::render_fill_area_list()
{
    ImGui::Separator();
    auto const &areas{fill_store::areas()};
    ImGui::Text(STR_C("Filled areas: %zu"), areas.size());
    m_fill_hover.clear();
    if (areas.empty())
    {
        ImGui::TextDisabled("%s", STR_C("None yet. Enter fills the outline and puts the area here, to be changed later"));
        return;
    }
    // the buttons act after the list is drawn: they change the list
    std::string edit;
    std::string remove;
    std::string show;
    if (ImGui::BeginTable("fillareas", 4, ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerH | ImGuiTableFlags_SizingStretchProp | ImGuiTableFlags_ScrollY, ImVec2(0.0f, std::min(10, static_cast<int>(areas.size()) + 1) * ImGui::GetFrameHeightWithSpacing())))
    {
        ImGui::TableSetupScrollFreeze(0, 1);
        ImGui::TableSetupColumn(STR_C("Name"), ImGuiTableColumnFlags_WidthStretch, 3.0f);
        ImGui::TableSetupColumn(STR_C("Objects"), ImGuiTableColumnFlags_WidthFixed);
        ImGui::TableSetupColumn(STR_C("ha"), ImGuiTableColumnFlags_WidthFixed);
        ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthFixed);
        ImGui::TableHeadersRow();
        for (auto const &area : areas)
        {
            ImGui::PushID(area.id.c_str());
            ImGui::TableNextRow();
            if (area.id == m_fill_editing)
                ImGui::TableSetBgColor(ImGuiTableBgTarget_RowBg1, IM_COL32(60, 120, 150, 120));
            ImGui::TableNextColumn();
            // the name, changed in place and kept with the area once the field is left
            std::array<char, 96> name{};
            std::snprintf(name.data(), name.size(), "%s", area.label.c_str());
            ImGui::SetNextItemWidth(-1.0f);
            ImGui::InputText("##name", name.data(), name.size());
            item_tooltip("The name of the area, kept once the field is left");
            if (ImGui::IsItemDeactivatedAfterEdit())
            {
                auto changed{area};
                changed.label = name.data();
                fill_store::put(std::move(changed));
                ImGui::PopID();
                break; // the list changed under the loop
            }
            auto hovered{ImGui::IsItemHovered()};
            ImGui::TableNextColumn();
            ImGui::Text("%zu", area.objects);
            hovered = hovered || ImGui::IsItemHovered();
            ImGui::TableNextColumn();
            ImGui::Text("%.2f", polygon_area_xz(area.outline) / 10000.0);
            hovered = hovered || ImGui::IsItemHovered();
            ImGui::TableNextColumn();
            if (ImGui::SmallButton(STR_C("Change")))
                edit = area.id;
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("%s", STR_C("Its outline and settings back in the tool: move the points, change the models or the density, Enter fills it anew"));
            hovered = hovered || ImGui::IsItemHovered();
            ImGui::SameLine();
            if (ImGui::SmallButton(STR_C("Show")))
                show = area.id;
            item_tooltip("Moves the camera over the area, so the whole outline is seen");
            hovered = hovered || ImGui::IsItemHovered();
            ImGui::SameLine();
            if (ImGui::SmallButton(STR_C("Remove")))
                remove = area.id;
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("%s", STR_C("The area and its models removed; Undo last fill brings them back"));
            hovered = hovered || ImGui::IsItemHovered();
            if (hovered)
                m_fill_hover = area.id;
            ImGui::PopID();
        }
        ImGui::EndTable();
    }
    if (false == show.empty())
        show_fill_area(show);
    if (false == edit.empty())
    {
        edit_fill_area(edit);
        show_fill_area(edit);
    }
    if (false == remove.empty())
        remove_fill_area(remove);
}

glm::vec3 editor_mode::array_size(TAnimModel const &Base)
{
    auto *model = Base.Model();
    if (model == nullptr)
        return glm::vec3{0.0f};
    if (m_array.sized == model)
        return m_array.size;
    // the triangles the other tools take for the ground, left where the model has them
    std::vector<world_triangle> triangles;
    gather_submodel_triangles(model->Root, glm::dmat4{1.0}, triangles);
    if (triangles.empty())
        return glm::vec3{0.0f}; // not loaded yet, or nothing to it; it's asked about again the next time
    glm::dvec3 low{std::numeric_limits<double>::max()};
    glm::dvec3 high{-std::numeric_limits<double>::max()};
    for (auto const &triangle : triangles)
    {
        for (auto const &vertex : triangle)
        {
            low = glm::min(low, vertex);
            high = glm::max(high, vertex);
        }
    }
    m_array.sized = model;
    m_array.size = glm::vec3{high - low};
    return m_array.size;
}

glm::dvec3 editor_mode::array_offset(TAnimModel const &Base)
{
    auto const &settings = m_array.settings;
    glm::dvec3 offset{0.0};
    if (settings.relative)
        offset += glm::dvec3{settings.relative_offset * array_size(Base) * Base.Scale()};
    if (settings.constant)
        offset += glm::dvec3{settings.constant_offset};
    return offset;
}

int editor_mode::array_count(double const Step) const
{
    auto const &settings = m_array.settings;
    if (settings.fit == 0)
        return std::clamp(settings.count, 1, array_tool::limit);
    if (Step < array_tool::minimal_step)
        return 1;
    // the model, and a copy for each whole offset the length takes
    return static_cast<int>(std::min<double>(array_tool::limit, std::floor(std::max(0.0f, settings.length) / Step + 1e-6) + 1.0));
}

std::vector<std::pair<glm::dvec3, glm::vec3>> editor_mode::array_placements(TAnimModel &Base)
{
    // a model this large counts as ground itself, and would be put on top of its own copies
    float constexpr terrain_model_radius = 50.0f;

    std::vector<std::pair<glm::dvec3, glm::vec3>> places;
    auto const &settings = m_array.settings;
    auto const offset = array_offset(Base);
    auto const count = array_count(glm::length(offset));
    if (count < 2 || glm::length(offset) < array_tool::minimal_step)
        return places;

    // the offset goes along the axes of the model, which is turned the way the renderer does it: around y, then x, then z
    auto angles = Base.Angles();
    glm::dmat4 turned{1.0};
    turned = glm::rotate(turned, glm::radians(static_cast<double>(angles.y)), glm::dvec3{0.0, 1.0, 0.0});
    turned = glm::rotate(turned, glm::radians(static_cast<double>(angles.x)), glm::dvec3{1.0, 0.0, 0.0});
    turned = glm::rotate(turned, glm::radians(static_cast<double>(angles.z)), glm::dvec3{0.0, 0.0, 1.0});
    auto step = glm::dvec3{turned * glm::dvec4{offset, 0.0}};
    auto location = Base.location();
    places.reserve(count - 1);
    for (int idx = 1; idx < count; ++idx)
    {
        // each copy is turned against the one before it, and leads to the next one the way it faces
        location += step;
        if (false == simulation::Region->point_inside(location))
            break; // the row ends at the edge of the region, nodes past it are left out of the scene
        if (settings.turn != 0.0f)
        {
            step = glm::rotateY(step, glm::radians(static_cast<double>(settings.turn)));
            angles.y = clamp_circular(angles.y + settings.turn, 360.0f);
        }
        places.emplace_back(location, angles);
    }

    if (settings.ground && Base.radius() < terrain_model_radius)
    {
        // the ground the road tools use. a copy with nothing under it stays at the height the offset gave it
        std::vector<glm::dvec3> points;
        points.reserve(places.size() + 1);
        points.push_back(Base.location());
        for (auto const &place : places)
            points.push_back(place.first);
        std::vector<char> found;
        auto const heights = ground_heights(points, true, &found);
        if (found[0])
        {
            auto const clearance = points[0].y - heights[0];
            for (std::size_t idx = 0; idx < places.size(); ++idx)
            {
                if (found[idx + 1])
                    places[idx].first.y = heights[idx + 1] + clearance;
            }
        }
    }
    return places;
}

bool editor_mode::array_live() const
{
    // the model the array was made of is still selected, and the array is the last thing done
    return m_array.base != nullptr && m_array.base == m_node && false == m_history.empty() && m_history.size() == m_array.step &&
           m_history.back().action == EditorSnapshot::Action::Array;
}

void editor_mode::make_array()
{
    auto *base = dynamic_cast<TAnimModel *>(m_node);
    if (base == nullptr || false == scene::Layers.editable(base))
        return;
    auto const step = glm::length(array_offset(*base));
    if (step < array_tool::minimal_step)
    {
        m_array.status = STR("The offsets come to nothing, the copies would sit in the model");
        return;
    }
    if (array_count(step) < 2)
    {
        m_array.status = (m_array.settings.fit == 0 ? STR("An array of one is the model itself, nothing to make") : STR("The length takes no copy, nothing to make"));
        return;
    }

    // a single undo step for the whole array, whatever is done to it while it follows the settings
    trim_history();
    EditorSnapshot snap;
    snap.action = EditorSnapshot::Action::Array;
    snap.node_name = base->name();
    snap.position = base->location();
    snap.layer = base->layer();
    m_history.push_back(std::move(snap));
    g_redo.clear();
    m_array.base = base;
    m_array.step = m_history.size();
    shape_array();
}

void editor_mode::shape_array()
{
    auto *base = m_array.base;
    auto &copies = m_history.back().copies;
    auto const places = array_placements(*base);

    // the copies there's no place for anymore go
    while (copies.size() > places.size())
    {
        auto *model = copies.back().model;
        copies.pop_back();
        if (model == nullptr)
            continue;
        erase_model(model);
    }

    std::string definition;
    for (std::size_t idx = 0; idx < places.size(); ++idx)
    {
        TAnimModel *model = nullptr;
        if (idx < copies.size())
        {
            model = copies[idx].model;
            m_editor.translate(model, places[idx].first, true); // true: the height is set as well
        }
        else
        {
            if (definition.empty())
                base->export_as_text(definition);
            // NOTE: no names for the copies, same as with the brush
            model = simulation::State.create_model(definition, std::string{}, places[idx].first);
            if (model == nullptr)
                break;
            // the copies go where the model is, rather than to the active layer
            scene::Layers.move(model, base->layer());
            EditorSnapshot::array_copy copy;
            copy.model = model;
            copy.uuid = model->uuid;
            copies.push_back(std::move(copy));
        }
        model->Angles(places[idx].second);
        model->Scale(base->Scale());
    }

    m_array.applied = m_array.settings;
    m_array.location = base->location();
    m_array.angles = base->Angles();
    m_array.scale = base->Scale();
    if (copies.size() < places.size())
        m_array.status = format(STR_C("Only %zu of %zu copies could be made"), copies.size(), places.size());
    else if (copies.empty())
        m_array.status = STR("No copies with these settings");
    else
        m_array.status = format(STR_C("The model and %zu copies; Ctrl+Z takes the array back"), copies.size());
}

void editor_mode::update_array()
{
    if (m_array.base == nullptr)
        return;
    if (false == array_live())
    {
        // once left, the copies are models like any other
        m_array.base = nullptr;
        return;
    }
    auto const *base = m_array.base;
    if (m_array.settings == m_array.applied && base->location() == m_array.location && base->Angles() == m_array.angles && base->Scale() == m_array.scale)
        return;
    shape_array();
}

void editor_mode::restore_array_snapshot(EditorSnapshot Snapshot, std::vector<EditorSnapshot> &Opposite, bool const Undo)
{
    // either way the array is done with following the settings
    m_array.base = nullptr;
    for (auto &copy : Snapshot.copies)
    {
        if (Undo)
        {
            // NOTE: a copy which was deleted and brought back is another model by now, found by its uuid
            auto *model = dynamic_cast<TAnimModel *>(find_node_by_any(copy.model, copy.uuid.to_string(), std::string{}));
            copy.model = nullptr;
            copy.serialized.clear();
            if (model == nullptr)
                continue; // deleted since, and stays that way
            // the copy is brought back the way it is now, with whatever was done to it since the array was made
            model->export_as_text(copy.serialized);
            copy.name = model->name();
            copy.position = model->location();
            copy.rotation = model->Angles();
            copy.scale = model->Scale();
            if (m_node == model)
            {
                m_node = nullptr;
                m_dragging = false;
                ui()->set_node(nullptr);
            }
            erase_model(model);
        }
        else
        {
            if (copy.serialized.empty())
                continue;
            auto *model = simulation::State.create_model(copy.serialized, copy.name, copy.position);
            if (model == nullptr)
                continue;
            scene::Layers.move(model, Snapshot.layer);
            model->Angles(copy.rotation);
            model->Scale(copy.scale);
            model->uuid = copy.uuid;
            add_to_hierarchy(model);
            copy.model = model;
        }
    }
    Opposite.push_back(std::move(Snapshot));
}

void editor_mode::render_array()
{
    auto &settings = m_array.settings;
    auto *selected = dynamic_cast<TAnimModel *>(m_node);
    if (selected != nullptr && false == scene::Layers.editable(selected))
        selected = nullptr;

    ImGui::PushID("array");
    ImGui::TextDisabled(STR_C("Copies of the selected model, set out in a row"));
    ImGui::RadioButton(STR_C("Fixed count"), &settings.fit, 0);
    item_tooltip("The array holds as many models as given in Count");
    ImGui::SameLine();
    ImGui::RadioButton(STR_C("Fit length"), &settings.fit, 1);
    item_tooltip("The array holds as many models as fit in the length given, in metres");
    ImGui::SetNextItemWidth(120.0f);
    if (settings.fit == 0)
    {
        ImGui::InputInt(STR_C("Count"), &settings.count);
        settings.count = std::clamp(settings.count, 1, array_tool::limit);
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("%s", STR_C("Number of the models in the array, the selected one included"));
    }
    else
    {
        ImGui::InputFloat(STR_C("Length (m)"), &settings.length, 1.0f, 10.0f, "%.2f");
        settings.length = std::max(0.0f, settings.length);
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("%s", STR_C("As many copies are made as fit in this length, measured along the row"));
    }

    ImGui::SetNextItemWidth(120.0f);
    ImGui::DragFloat(STR_C("Turn per copy (deg)"), &settings.turn, 0.1f, -180.0f, 180.0f, "%.2f");
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", STR_C("Each copy is turned by this much around the vertical axis against the one before it,\n"
                                "and the row bends with them into an arc"));
    auto const more{ImGui::TreeNode(STR_C("More settings"))};
    item_tooltip("The distance between the copies and whether they follow the ground");
    if (more)
    {
        ImGui::Checkbox(STR_C("Relative offset"), &settings.relative);
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("%s", STR_C("Distance between the copies as a part of the size of the model, along its axes: x, y (up), z.\n"
                                    "1 along an axis puts the copies end to end"));
        if (settings.relative)
        {
            ImGui::SetNextItemWidth(200.0f);
            ImGui::DragFloat3(STR_C("x size"), &settings.relative_offset.x, 0.01f, 0.0f, 0.0f, "%.3f");
            item_tooltip("The step from copy to copy along x, y (up) and z, as a fraction of the size of the model along that axis");
        }
        ImGui::Checkbox(STR_C("Constant offset"), &settings.constant);
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("%s", STR_C("Distance between the copies in metres, along the axes of the model: x, y (up), z.\n"
                                    "With both offsets on the copies are set apart by their sum"));
        if (settings.constant)
        {
            ImGui::SetNextItemWidth(200.0f);
            ImGui::DragFloat3("m", &settings.constant_offset.x, 0.05f, 0.0f, 0.0f, "%.3f");
            item_tooltip("The step from copy to copy along x, y (up) and z of the model, in metres");
        }
        ImGui::Checkbox(STR_C("Follow the ground"), &settings.ground);
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("%s", STR_C("The copies are put as high over the ground as the model is, instead of level with it.\n"
                                    "Not for the models large enough to count as ground themselves"));
        ImGui::TreePop();
    }

    if (selected != nullptr)
    {
        auto const size = array_size(*selected) * selected->Scale();
        auto const step = glm::length(array_offset(*selected));
        ImGui::TextDisabled(STR_C("Model %.2f x %.2f x %.2f m, %d in the array, %.2f m apart"), size.x, size.y, size.z, array_count(step), step);
    }

    if (array_live())
    {
        // NOTE: kept away from the place of the other button, a click too many on which would make the array twice
        ImGui::TextDisabled(STR_C("The array follows the settings"));
        ImGui::SameLine();
        if (ImGui::Button(STR_C("Done")))
            m_array.base = nullptr;
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("%s", STR_C("The copies stay the way they are. Selecting or changing anything else does the same"));
    }
    else if (selected != nullptr)
    {
        if (ImGui::Button(STR_C("Make array")))
            make_array();
        item_tooltip("Makes the copies of the selected model; until Done, they follow the changes of the settings. Ctrl+Z takes them back");
    }
    else
    {
        ImGui::TextDisabled(STR_C("Select a model to make an array of"));
    }
    if (false == m_array.status.empty())
        ImGui::TextUnformatted(m_array.status.c_str());
    ImGui::PopID();
}

void editor_mode::choose_edit_mode(nodebank_panel::edit_mode const Mode)
{
	// an edit mode is the field of work instead of the tracks, roads or terrain
	m_track_window_open = false;
	m_roadtool.window = false;
	m_power_open = false;
	power_leave();
	terrain_workspace(false);
	if (Mode != nodebank_panel::MODIFY)
		m_selection.clear();
	ui()->set_mode(Mode);
}

editor_mode::work_area editor_mode::current_work_area() const
{
	// the terrain is shown over the tracks, see the tool options window
	if (m_terrain_open)
		return work_area::terrain;
	if (m_power_open)
		return work_area::power;
	if (m_track_window_open)
		return m_track_tab == track_tab::catenary ? work_area::catenary : work_area::tracks;
	if (m_roadtool.window)
		return work_area::roads;
	return work_area::surroundings;
}

int editor_mode::work_area_colour(work_area const Area, bool const Dark)
{
	// a colour of its own for each work mode, brighter on the dark panels: the accents say where one is
	switch (Area)
	{
	case work_area::surroundings:
		return Dark ? 0x2bc49b : 0x12866a;
	case work_area::tracks:
		return Dark ? 0x5b82ff : 0x2a55e5;
	case work_area::roads:
		return Dark ? 0xff8a45 : 0xe0601a;
	case work_area::terrain:
		return Dark ? 0x86c447 : 0x4f8a1f;
	case work_area::catenary:
		return Dark ? 0xb48cff : 0x7447d1;
	case work_area::power:
		return Dark ? 0xf2c230 : 0xb08300;
	}
	return -1;
}

void editor_mode::choose_work_area(work_area const Area)
{
	// the power lines left: the line being hung there ends
	if (Area != work_area::power && m_power_open)
	{
		m_power_open = false;
		power_leave();
	}
	switch (Area)
	{
	case work_area::surroundings:
		// the edit mode used last
		choose_edit_mode(ui()->nodebank().mode);
		break;
	case work_area::tracks:
		terrain_workspace(false);
		show_track_tab(m_track_tab == track_tab::catenary ? track_tab::path : m_track_tab);
		break;
	case work_area::catenary:
		terrain_workspace(false);
		show_track_tab(track_tab::catenary);
		break;
	case work_area::roads:
		m_track_window_open = false;
		terrain_workspace(false);
		m_roadtool.window = true;
		break;
	case work_area::terrain:
		m_track_window_open = false;
		m_roadtool.window = false;
		terrain_workspace(true);
		break;
	case work_area::power:
		m_track_window_open = false;
		m_roadtool.window = false;
		terrain_workspace(false);
		m_power_open = true;
		break;
	}
}

void editor_mode::render_workspaces()
{
	struct area
	{
		char const *label;
		work_area which;
		editor_icons::icon picture;
		char const *tooltip;
		// the key of the field of work, from the table of the commands
		editor_commands::command key;
	};
	area const areas[] = {
	    {STR_C("Surroundings"), work_area::surroundings, editor_icons::icon::work_surroundings, STR_C("Models around the line: select, insert, brush, area fill, copy to the node bank"), editor_commands::command::area_surroundings},
	    {STR_C("Tracks"), work_area::tracks, editor_icons::icon::work_tracks, STR_C("Tracks and switches, signals, kilometrage and posts along the track, checks of the line"), editor_commands::command::area_tracks},
	    {STR_C("Roads"), work_area::roads, editor_icons::icon::work_roads, STR_C("Roads and junctions, level crossings, the points where the traffic comes and goes"), editor_commands::command::area_roads},
	    {STR_C("Terrain"), work_area::terrain, editor_icons::icon::work_terrain, STR_C("Heightmap terrain: chunks, sculpting, painting, water, orthophoto"), editor_commands::command::area_terrain},
	    {STR_C("Catenary"), work_area::catenary, editor_icons::icon::work_catenary, STR_C("The overhead catenary: poles with cantilevers, gantries, the wires of the chains"), editor_commands::command::area_catenary},
	    {STR_C("Power lines"), work_area::power, editor_icons::icon::work_power, STR_C("The power lines by their voltage: nN with the street lighting, SN, WN; their poles and conductors"), editor_commands::command::area_power},
	};
	auto const current{current_work_area()};
	auto const &style{ImGui::GetStyle()};
	auto *list{ImGui::GetWindowDrawList()};
	// bigger and bold, with the font made for it if there's one, or drawn twice a pixel apart
	auto *font{ui_layer::font_bold != nullptr ? ui_layer::font_bold : ImGui::GetFont()};
	auto const fontsize{ui_layer::font_bold != nullptr ? ui_layer::font_bold->FontSize : ImGui::GetFontSize() * 1.25f};
	auto const height{ImGui::GetWindowHeight()};
	auto const padding{style.FramePadding.x * 3.0f};
	// the icon of the field of work before its name
	auto const iconside{editor_icons::size()};
	auto const spacing{style.ItemInnerSpacing.x * 1.5f};
	render_toolbar_caption(STR_C("Work modes"));
	for (auto const &entry : areas)
	{
		auto const text{font->CalcTextSizeA(fontsize, FLT_MAX, 0.0f, entry.label)};
		ImVec2 const size{text.x + iconside + spacing + padding * 2.0f, height};
		auto const position{ImGui::GetCursorScreenPos()};
		ImGui::PushID(static_cast<int>(entry.which));
		if (ImGui::InvisibleButton("##area", size))
			choose_work_area(entry.which);
		ImGui::PopID();
		auto const hovered{ImGui::IsItemHovered()};
		auto const chosen{entry.which == current};
		ImVec2 const end{position.x + size.x, position.y + size.y};
		if (chosen || hovered)
			list->AddRectFilled(position, end, ImGui::GetColorU32(chosen ? ImGuiCol_Header : ImGuiCol_HeaderHovered));
		if (chosen)
			list->AddRectFilled(ImVec2(position.x, end.y - 3.0f), end, ImGui::GetColorU32(ImGuiCol_CheckMark));
		ImVec2 const textposition{position.x + padding + iconside + spacing, position.y + (height - text.y) * 0.5f};
		auto const color{ImGui::GetColorU32(chosen ? ImGuiCol_Text : ImGuiCol_TextDisabled)};
		editor_icons::draw(list, entry.picture, ImVec2(position.x + padding + iconside * 0.5f, position.y + height * 0.5f), color);
		list->AddText(font, fontsize, textposition, color, entry.label);
		if (ui_layer::font_bold == nullptr)
			list->AddText(font, fontsize, ImVec2(textposition.x + 1.0f, textposition.y), color, entry.label);
		if (hovered)
			ImGui::SetTooltip("%s  [%s]", entry.tooltip, editor_commands::key_text(entry.key));
		ImGui::SameLine(0.0f, style.ItemSpacing.x);
	}
}

void editor_mode::render_toolbar()
{
	// the modes of the gizmo and the top view are over the 3d view, see render_viewport_overlays()
	render_toolbar_tools();
}

void editor_mode::render_edit_menu()
{
	auto const menu{ImGui::BeginMenu(STR_C("Edit"))};
	ui::note_menu_title("Edit");
	if (false == menu)
		return;
	using enum editor_commands::command;
	command_menu_item(undo);
	command_menu_item(redo);
	ImGui::Separator();
	command_menu_item(delete_selection);
	command_menu_item(copy);
	command_menu_item(paste);
	ImGui::Separator();
	command_menu_item(group_selection);
	command_menu_item(ungroup_selection);
	command_menu_item(drop_to_ground);
	command_menu_item(fly_to);
	command_menu_item(find_track);
	command_menu_item(bend_along);
	ImGui::EndMenu();
}

void editor_mode::render_help_menu()
{
	auto const menu{ImGui::BeginMenu(STR_C("Help"))};
	ui::note_menu_title("Help");
	if (false == menu)
		return;
	command_menu_item(editor_commands::command::help);
	command_menu_item(editor_commands::command::tutorial);
	ImGui::EndMenu();
}

void editor_mode::first_step_done(first_step const Step)
{
	m_first_steps_done[static_cast<std::size_t>(Step)] = true;
}

void editor_mode::open_kilometrage()
{
	choose_work_area(work_area::tracks);
	show_track_tab(track_tab::kilometrage);
}

namespace
{

// the commands whose keys the texts of the tutorial and of the shortcuts name, each by its {name}: the key comes from the table,
// so a key changed there changes in the texts too
std::array<std::pair<std::string_view, editor_commands::command>, 15> const named_commands{{
    {"{top_view}", editor_commands::command::top_view},
    {"{area_tracks}", editor_commands::command::area_tracks},
    {"{area_terrain}", editor_commands::command::area_terrain},
    {"{ride_start}", editor_commands::command::ride_start},
    {"{ride_way}", editor_commands::command::ride_way},
    {"{tracks_lay}", editor_commands::command::tracks_lay},
    {"{tracks_switch}", editor_commands::command::tracks_switch},
    {"{tracks_kilometrage}", editor_commands::command::tracks_kilometrage},
    {"{tracks_posts}", editor_commands::command::tracks_posts},
    {"{tracks_parallel}", editor_commands::command::tracks_parallel},
    {"{tracks_plan}", editor_commands::command::tracks_plan},
    {"{tracks_profile}", editor_commands::command::tracks_profile},
    {"{gizmo_translate}", editor_commands::command::gizmo_translate},
    {"{gizmo_rotate}", editor_commands::command::gizmo_rotate},
    {"{gizmo_scale}", editor_commands::command::gizmo_scale},
}};

// the text with the keys of the table put in for the {names} of their commands
std::string with_command_keys(std::string Text)
{
	for (auto const &[name, id] : named_commands)
	{
		std::string const key{editor_commands::key_text(id)};
		auto at{Text.find(name)};
		while (at != std::string::npos)
		{
			Text.replace(at, name.size(), key);
			at = Text.find(name, at + key.size());
		}
	}
	return Text;
}

// the text translated, then the keys put in
std::string translated_with_keys(char const *Text)
{
	return with_command_keys(STR_C(Text));
}

void tutorial_input(char const *Keys, char const *Text, float const Column)
{
	auto &list{*ImGui::GetWindowDrawList()};
	auto const at{ImGui::GetCursorScreenPos()};
	auto const height{std::round(ImGui::GetTextLineHeight() * 1.45f)};
	auto const gap{std::round(height * 0.2f)};
	float x{0.0f};
	std::istringstream words{Keys};
	for (std::string word; words >> word;)
	{
		ImVec2 const place{at.x + x, at.y};
		if (word == "+")
		{
			auto const size{ImGui::CalcTextSize("+")};
			list.AddText(ImVec2(place.x, std::round(at.y + (height - size.y) * 0.5f)), ImGui::GetColorU32(ImGuiCol_TextDisabled), "+");
			x += size.x + gap;
		}
		else if (word == "LMB" || word == "RMB" || word == "MMB" || word == "wheel" || word == "move")
			x += gesture_mouse(list, place, height, word) + gap;
		else
			x += gesture_key(list, place, height, word) + gap;
	}
	ImGui::Dummy(ImVec2(std::max(x, Column), height));
	ImGui::SameLine();
	ImGui::SetCursorPosY(ImGui::GetCursorPosY() + std::round((height - ImGui::GetTextLineHeight()) * 0.5f));
	ImGui::TextWrapped("%s", translated_with_keys(Text).c_str());
}

// the strip of the profile: the ground, the track as it lies, the grade line over them with a point of it dragged up and down,
// the grades on both sides of it following
void tutorial_profile_sketch(ImDrawList &List, ImVec2 const Low, ImVec2 const High, double const Time)
{
	auto const width{High.x - Low.x};
	auto const height{High.y - Low.y};
	auto const x_of = [&](float const Share) { return Low.x + width * (0.06f + 0.88f * Share); };
	auto const y_of = [&](float const Level) { return Low.y + height * (0.82f - 0.6f * Level); };
	std::vector<ImVec2> ground;
	for (int i = 0; i <= 60; ++i)
	{
		auto const share{i / 60.0f};
		ground.emplace_back(x_of(share), y_of(0.25f + 0.35f * std::sin(share * 5.2f + 0.6f) * 0.5f + 0.18f * share));
	}
	auto const flags{List.Flags};
	List.Flags &= ~ImDrawListFlags_AntiAliasedFill;
	for (std::size_t i = 0; i + 1 < ground.size(); ++i)
		List.AddQuadFilled(ground[i], ground[i + 1], ImVec2(ground[i + 1].x, High.y), ImVec2(ground[i].x, High.y), IM_COL32(110, 85, 55, 70));
	List.Flags = flags;
	List.AddPolyline(ground.data(), static_cast<int>(ground.size()), IM_COL32(170, 130, 80, 220), 0, 1.5f);
	auto const lift{static_cast<float>(0.5 + 0.5 * std::sin(Time * 1.6))};
	std::array const points{ImVec2(x_of(0.0f), y_of(0.32f)), ImVec2(x_of(0.38f), y_of(0.42f)), ImVec2(x_of(0.66f), y_of(0.35f + 0.4f * lift)), ImVec2(x_of(1.0f), y_of(0.55f))};
	List.AddPolyline(points.data(), static_cast<int>(points.size()), IM_COL32(170, 170, 170, 160), 0, 1.0f);
	List.AddPolyline(points.data(), static_cast<int>(points.size()), IM_COL32(90, 220, 110, 255), 0, 2.5f);
	for (std::size_t i = 0; i < points.size(); ++i)
		List.AddCircleFilled(points[i], i == 2 ? 6.0f : 4.5f, i == 2 ? kGestureLit : IM_COL32(250, 210, 80, 255));
	List.AddCircle(points[2], 9.0f, kGestureLit, 0, 1.5f);
	for (std::size_t i = 0; i + 1 < points.size(); ++i)
	{
		auto const grade{-(points[i + 1].y - points[i].y) / (points[i + 1].x - points[i].x) * 40.0f};
		auto const text{std::format("{:+.1f}", std::abs(grade) < 0.05f ? 0.0f : grade)};
		ImVec2 const middle{(points[i].x + points[i + 1].x) * 0.5f, (points[i].y + points[i + 1].y) * 0.5f - ImGui::GetTextLineHeight() - 2.0f};
		List.AddText(ImVec2(middle.x - ImGui::CalcTextSize(text.c_str()).x * 0.5f, middle.y), i == 0 ? IM_COL32(200, 200, 200, 255) : IM_COL32(255, 255, 255, 255), text.c_str());
	}
	gesture_mouse(List, ImVec2(points[2].x + 12.0f, points[2].y + 10.0f), height * 0.18f, "LMB");
}

// the points of a switch clicked one after another: its start, the ends of its two tracks, the way on, the points along the diverging track
void tutorial_template_sketch(ImDrawList &List, ImVec2 const Low, ImVec2 const High, double const Time)
{
	auto const width{High.x - Low.x};
	auto const height{High.y - Low.y};
	auto const at = [&](float const X, float const Y) { return ImVec2(Low.x + width * X, Low.y + height * Y); };
	auto const curve = [&](float const Share) { return at(0.08f + 0.70f * Share, 0.72f - 0.42f * Share * Share); };
	auto const shown{static_cast<int>(std::fmod(static_cast<float>(Time), 10.0f))};
	std::vector<ImVec2> line;
	for (int i = 0; i <= 24; ++i)
		line.push_back(curve(static_cast<float>(i) / 24.0f));
	List.AddLine(at(0.08f, 0.72f), at(0.78f, 0.72f), IM_COL32(150, 150, 150, 130), 3.0f);
	List.AddPolyline(line.data(), static_cast<int>(line.size()), IM_COL32(150, 150, 150, 130), ImDrawFlags_None, 3.0f);
	std::array<ImVec2, 8> const points{at(0.08f, 0.72f), at(0.78f, 0.72f), curve(1.0f), at(0.94f, 0.14f), curve(0.28f), curve(0.5f), curve(0.72f), curve(0.88f)};
	if (shown >= 1)
		List.AddLine(points[0], points[1], IM_COL32(255, 255, 255, 230), 1.5f);
	if (shown >= 3)
		List.AddLine(points[2], points[3], IM_COL32(90, 200, 255, 230), 1.5f);
	for (int i = 0; i < static_cast<int>(points.size()) && i <= shown; ++i)
	{
		List.AddCircleFilled(points[i], 4.0f, i < 4 ? IM_COL32(255, 225, 60, 255) : IM_COL32(120, 255, 120, 255));
		if (i < 4)
			List.AddText(ImVec2(points[i].x + 6.0f, points[i].y - 18.0f), IM_COL32(255, 255, 255, 255), std::to_string(i + 1).c_str());
	}
	if (shown >= 8)
		List.AddPolyline(line.data(), static_cast<int>(line.size()), IM_COL32(255, 90, 200, 255), ImDrawFlags_None, 2.0f);
}

// the radius of the curve at a bend: the two straights clicked stay, the curve between them grows from sharp to gentle and back
void tutorial_corner_sketch(ImDrawList &List, ImVec2 const Low, ImVec2 const High, double const Time)
{
	auto const width{High.x - Low.x};
	auto const height{High.y - Low.y};
	glm::vec2 const from{Low.x + width * 0.04f, Low.y + height * 0.80f};
	glm::vec2 const vertex{Low.x + width * 0.50f, Low.y + height * 0.18f};
	glm::vec2 const to{Low.x + width * 0.96f, Low.y + height * 0.80f};
	auto const point = [](glm::vec2 const Point) { return ImVec2(Point.x, Point.y); };
	List.AddLine(point(from), point(vertex), IM_COL32(150, 150, 150, 130), 1.0f);
	List.AddLine(point(vertex), point(to), IM_COL32(150, 150, 150, 130), 1.0f);
	List.AddCircleFilled(point(vertex), 4.0f, IM_COL32(255, 255, 255, 255));
	// there and back in 8 s, a moment at each end
	auto const cycle{std::fmod(static_cast<float>(Time), 8.0f) / 8.0f};
	auto const swing{std::clamp(1.3f - std::abs(cycle * 2.0f - 1.0f) * 1.6f, 0.0f, 1.0f)};
	auto const share{swing * swing * (3.0f - 2.0f * swing)};
	auto const in{glm::normalize(from - vertex)};
	auto const out{glm::normalize(to - vertex)};
	auto const tangent{glm::mix(0.12f, 0.92f, share) * glm::length(from - vertex)};
	auto const half{std::acos(glm::dot(in, out)) * 0.5f};
	auto const centre{vertex + glm::normalize(in + out) * (tangent / std::cos(half))};
	auto const start{vertex + in * tangent};
	auto const end{vertex + out * tangent};
	auto const begin{std::atan2(start.y - centre.y, start.x - centre.x)};
	auto sweep{std::atan2(end.y - centre.y, end.x - centre.x) - begin};
	while (sweep > glm::pi<float>())
		sweep -= glm::two_pi<float>();
	while (sweep < -glm::pi<float>())
		sweep += glm::two_pi<float>();
	auto const radius{glm::length(start - centre)};
	std::vector line{point(from)};
	for (int i = 0; i <= 32; ++i)
	{
		auto const angle{begin + sweep * static_cast<float>(i) / 32.0f};
		line.push_back(ImVec2(centre.x + radius * std::cos(angle), centre.y + radius * std::sin(angle)));
	}
	line.push_back(point(to));
	List.AddPolyline(line.data(), static_cast<int>(line.size()), IM_COL32(230, 190, 90, 255), ImDrawFlags_None, 3.0f);
	auto const label{format(STR_C("R %.0f m: %s"), glm::mix(300.0, 6000.0, static_cast<double>(share)), share < 0.5f ? STR_C("a sharp curve, a slow train") : STR_C("a gentle curve, a fast train"))};
	List.AddText(ImVec2(Low.x + (width - ImGui::CalcTextSize(label.c_str()).x) * 0.5f, High.y - ImGui::GetTextLineHeight() - 4.0f), IM_COL32(235, 235, 235, 255), label.c_str());
}

// the route of the grade line picked on the map: a click lights up the whole line through the track, Shift and a box only the
// tracks between the outermost ones in it; beside it the strip with a point of the line dragged
void tutorial_route_sketch(ImDrawList &List, ImVec2 const Low, ImVec2 const High, double const Time)
{
	auto const split{std::round(Low.x + (High.x - Low.x) * 0.48f)};
	tutorial_profile_sketch(List, ImVec2(split + 6.0f, Low.y), High, Time);
	List.AddLine(ImVec2(split + 2.0f, Low.y + 6.0f), ImVec2(split + 2.0f, High.y - 6.0f), ImGui::GetColorU32(ImGuiCol_Border), 1.0f);
	auto const width{split - Low.x};
	auto const height{High.y - Low.y};
	auto const at = [&](float const X, float const Y) { return ImVec2(Low.x + width * X, Low.y + height * Y); };
	auto const mix = [](ImVec2 const A, ImVec2 const B, float const T) { return ImVec2(A.x + (B.x - A.x) * T, A.y + (B.y - A.y) * T); };
	auto const ease = [](float const T) { auto const t{std::clamp(T, 0.0f, 1.0f)}; return t * t * (3.0f - 2.0f * t); };
	// the joints of the tracks of the line, and a siding going off it at a switch
	std::array const joints{at(0.04f, 0.72f), at(0.18f, 0.64f), at(0.32f, 0.54f), at(0.46f, 0.48f), at(0.60f, 0.46f), at(0.74f, 0.42f), at(0.88f, 0.32f), at(0.98f, 0.24f)};
	int constexpr tracks{7};
	List.AddBezierQuadratic(joints[3], at(0.58f, 0.52f), at(0.80f, 0.66f), IM_COL32(130, 130, 130, 200), 2.0f);
	auto const cycle{static_cast<float>(std::fmod(Time, 8.0))};
	bool const boxing{cycle >= 4.0f};
	int first{0};
	int last{tracks - 1};
	bool lit{false};
	ImVec2 cursor;
	if (false == boxing)
	{
		auto const target{mix(joints[4], joints[5], 0.5f)};
		cursor = mix(at(0.75f, 0.92f), target, ease(cycle / 1.0f));
		lit = cycle > 1.3f;
	}
	else
	{
		auto const corner{at(0.29f, 0.28f)};
		auto const drag{ease((cycle - 4.6f) / 1.5f)};
		auto const other{mix(corner, at(0.72f, 0.70f), drag)};
		cursor = cycle < 4.6f ? mix(at(0.75f, 0.92f), corner, ease((cycle - 4.0f) / 0.6f)) : other;
		if (cycle >= 4.6f && cycle < 6.6f)
		{
			List.AddRectFilled(corner, other, IM_COL32(90, 175, 255, 40));
			List.AddRect(corner, other, kGestureLit, 0.0f, 0, 1.5f);
		}
		lit = cycle >= 6.2f;
		first = 2;
		last = 4;
		gesture_key(List, ImVec2(Low.x + 6.0f, Low.y + 6.0f), std::round(ImGui::GetTextLineHeight() * 1.3f), "Shift");
	}
	for (int i = 0; i < tracks; ++i)
	{
		auto const on{lit && i >= first && i <= last};
		List.AddLine(joints[i], joints[i + 1], on ? IM_COL32(90, 220, 110, 255) : IM_COL32(170, 170, 170, 220), on ? 4.0f : 2.0f);
	}
	for (auto const &joint : joints)
		List.AddCircleFilled(joint, 2.5f, IM_COL32(220, 220, 220, 255));
	gesture_mouse(List, ImVec2(cursor.x + 2.0f, cursor.y + 2.0f), std::round(height * 0.16f), "LMB");
	auto const caption{boxing ? STR_C("Shift + a box: between the outermost tracks") : STR_C("LMB on a track: its whole line")};
	List.AddText(ImVec2(Low.x + 6.0f, High.y - ImGui::GetTextLineHeight() - 4.0f), IM_COL32(230, 230, 230, 230), caption);
}

// a signal put by a track: pressed beside it and dragged along, the arrow tells the way of the trains which see it; then the
// hectometre posts of the line stand up one after the other
void tutorial_signal_sketch(ImDrawList &List, ImVec2 const Low, ImVec2 const High, double const Time)
{
	auto const width{High.x - Low.x};
	auto const height{High.y - Low.y};
	auto const at = [&](float const X, float const Y) { return ImVec2(Low.x + width * X, Low.y + height * Y); };
	auto const ease = [](float const T) { auto const t{std::clamp(T, 0.0f, 1.0f)}; return t * t * (3.0f - 2.0f * t); };
	auto const cycle{static_cast<float>(std::fmod(Time, 8.0))};
	// the track seen from above: sleepers and the two rails
	auto const middle{at(0.0f, 0.5f).y};
	auto const gauge{height * 0.07f};
	for (int sleeper = 0; sleeper < 40; ++sleeper)
	{
		auto const x{at(0.02f + 0.025f * static_cast<float>(sleeper), 0.0f).x};
		List.AddLine(ImVec2(x, middle - gauge * 1.6f), ImVec2(x, middle + gauge * 1.6f), IM_COL32(110, 90, 70, 255), 3.0f);
	}
	List.AddLine(ImVec2(Low.x, middle - gauge), ImVec2(High.x, middle - gauge), IM_COL32(200, 200, 205, 255), 2.0f);
	List.AddLine(ImVec2(Low.x, middle + gauge), ImVec2(High.x, middle + gauge), IM_COL32(200, 200, 205, 255), 2.0f);
	auto const line{ImGui::GetTextLineHeight()};
	if (cycle < 4.0f)
	{
		// pressed beside the track, dragged along it
		auto const press{at(0.32f, 0.67f)};
		auto const drag{ease((cycle - 1.0f) / 1.4f)};
		ImVec2 const cursor{cycle < 1.0f ? ImVec2(press.x + (1.0f - ease(cycle)) * width * 0.3f, press.y + (1.0f - ease(cycle)) * height * 0.2f) : ImVec2(press.x + width * 0.3f * drag, press.y)};
		if (cycle >= 1.0f)
		{
			ImVec2 const tip{cursor.x, press.y};
			List.AddLine(press, tip, IM_COL32(255, 210, 60, 255), 3.0f);
			if (drag > 0.2f)
				List.AddTriangleFilled(ImVec2(tip.x + 8.0f, tip.y), ImVec2(tip.x - 4.0f, tip.y - 7.0f), ImVec2(tip.x - 4.0f, tip.y + 7.0f), IM_COL32(255, 210, 60, 255));
		}
		if (cycle >= 2.6f)
		{
			// the signal by the track: the mast and the head with its lights
			auto const foot{at(0.32f, 0.98f)};
			List.AddLine(foot, ImVec2(foot.x, foot.y - height * 0.06f), IM_COL32(200, 200, 200, 255), 3.0f);
			ImVec2 const head_low{foot.x - height * 0.04f, foot.y - height * 0.27f};
			ImVec2 const head_high{foot.x + height * 0.04f, foot.y - height * 0.06f};
			List.AddRectFilled(head_low, head_high, IM_COL32(25, 25, 25, 255), height * 0.03f);
			List.AddRect(head_low, head_high, IM_COL32(150, 150, 150, 255), height * 0.03f);
			std::array const lights{IM_COL32(230, 60, 50, 255), IM_COL32(70, 210, 90, 255), IM_COL32(240, 240, 240, 255)};
			for (std::size_t i = 0; i < lights.size(); ++i)
				List.AddCircleFilled(ImVec2(foot.x, head_low.y + height * (0.04f + 0.065f * static_cast<float>(i))), height * 0.025f, lights[i]);
			List.AddText(ImVec2(foot.x - height * 0.06f - ImGui::CalcTextSize("S1").x, foot.y - line), IM_COL32(255, 255, 255, 230), "S1");
		}
		gesture_mouse(List, ImVec2(cursor.x + 2.0f, cursor.y + 2.0f), std::round(height * 0.16f), "LMB");
		List.AddText(ImVec2(Low.x + 6.0f, Low.y + 4.0f), IM_COL32(230, 230, 230, 230), STR_C("LMB by the track, drag along: the way the trains run"));
		return;
	}
	// the hectometre posts of the line, one after the other
	auto const shown{static_cast<int>((cycle - 4.3f) / 0.35f) + 1};
	for (int i = 0; i < std::min(shown, 9); ++i)
	{
		auto const x{at(0.07f + 0.105f * static_cast<float>(i), 0.0f).x};
		auto const foot{middle - gauge * 3.2f};
		List.AddRectFilled(ImVec2(x - 3.0f, foot - height * 0.14f), ImVec2(x + 3.0f, foot), IM_COL32(240, 240, 240, 255), 1.0f);
		auto const text{std::format("12.{}", i + 1)};
		auto const size{ImGui::CalcTextSize(text.c_str())};
		List.AddText(ImVec2(std::round(x - size.x * 0.5f), foot - height * 0.14f - size.y - 1.0f), IM_COL32(255, 220, 120, 255), text.c_str());
	}
	List.AddText(ImVec2(Low.x + 6.0f, High.y - line - 4.0f), IM_COL32(230, 230, 230, 230), STR_C("B: posts every 100 m along the whole line at once"));
}

// a vehicle seen from the side, drawn simply: the body with its windows on two bogies
void tutorial_vehicle(ImDrawList &List, ImVec2 const Low, ImVec2 const High, ImU32 const Body, bool const Locomotive)
{
	auto const width{High.x - Low.x};
	auto const height{High.y - Low.y};
	auto const wheel{height * 0.14f};
	ImVec2 const body_high{High.x, High.y - wheel * 1.6f};
	List.AddRectFilled(Low, body_high, Body, height * 0.12f);
	auto const windows{Locomotive ? 2 : 5};
	for (int i = 0; i < windows; ++i)
	{
		// a locomotive has a window at each end, a coach a row of them
		auto window_x{Low.x + width * (0.08f + 0.18f * static_cast<float>(i))};
		if (Locomotive)
			window_x = (i == 0 ? Low.x + width * 0.06f : High.x - width * 0.2f);
		auto const size{Locomotive ? width * 0.14f : width * 0.12f};
		List.AddRectFilled(ImVec2(window_x, Low.y + height * 0.15f), ImVec2(window_x + size, Low.y + height * 0.42f), IM_COL32(30, 40, 50, 255), 2.0f);
	}
	for (float const share : {0.22f, 0.78f})
	{
		ImVec2 const middle{Low.x + width * share, High.y - wheel};
		List.AddCircleFilled(ImVec2(middle.x - wheel * 1.1f, middle.y), wheel, IM_COL32(40, 40, 40, 255));
		List.AddCircleFilled(ImVec2(middle.x + wheel * 1.1f, middle.y), wheel, IM_COL32(40, 40, 40, 255));
	}
}

// the trainset tool: a double click on the list puts a vehicle into the train, the train grows on the track, Place and drive
// and it runs off
void tutorial_trainset_sketch(ImDrawList &List, ImVec2 const Low, ImVec2 const High, double const Time)
{
	auto const width{High.x - Low.x};
	auto const height{High.y - Low.y};
	auto const at = [&](float const X, float const Y) { return ImVec2(Low.x + width * X, Low.y + height * Y); };
	auto const cycle{static_cast<float>(std::fmod(Time, 9.0))};
	std::array const colours{IM_COL32(200, 60, 50, 255), IM_COL32(60, 120, 70, 255), IM_COL32(70, 100, 160, 255)};
	auto const line{ImGui::GetTextLineHeight()};
	// the list: the side view of each vehicle and its name
	for (std::size_t i = 0; i < colours.size(); ++i)
	{
		auto const slot{static_cast<float>(i)};
		auto const top{0.08f + 0.28f * slot};
		// lit while it's double clicked
		if (cycle > 0.8f + 1.4f * slot && cycle < 1.2f + 1.4f * slot)
			List.AddRectFilled(at(0.02f, top - 0.02f), at(0.40f, top + 0.24f), IM_COL32(90, 175, 255, 70), 3.0f);
		tutorial_vehicle(List, at(0.03f, top), at(0.16f, top + 0.2f), colours[i], i == 0);
		List.AddRectFilled(at(0.19f, top + 0.03f), at(0.36f, top + 0.03f + line / height * 0.6f), IM_COL32(220, 220, 220, 200), 2.0f);
		List.AddRectFilled(at(0.19f, top + 0.12f), at(0.31f, top + 0.12f + line / height * 0.5f), IM_COL32(150, 150, 150, 160), 2.0f);
	}
	// the cursor goes down the list double clicking, then to the button
	auto const row{std::min(2, static_cast<int>(std::max(0.0f, cycle - 0.4f) / 1.4f))};
	ImVec2 cursor{at(0.30f, 0.16f + 0.28f * static_cast<float>(row))};
	auto const added{std::clamp(static_cast<int>((cycle - 0.8f) / 1.4f) + 1, 0, 3)};
	auto const button_low{at(0.55f, 0.08f)};
	auto const button_high{at(0.95f, 0.30f)};
	if (cycle > 4.6f)
		cursor = ImVec2((button_low.x + button_high.x) * 0.5f, (button_low.y + button_high.y) * 0.5f);
	bool const pressed{cycle > 5.2f && cycle < 5.6f};
	List.AddRectFilled(button_low, button_high, pressed ? IM_COL32(60, 170, 75, 255) : IM_COL32(50, 140, 64, 255), 4.0f);
	auto const label{STR_C("Place and drive")};
	auto const size{ImGui::CalcTextSize(label)};
	List.AddText(ImVec2(std::round((button_low.x + button_high.x - size.x) * 0.5f), std::round((button_low.y + button_high.y - size.y) * 0.5f)), IM_COL32(255, 255, 255, 255), label);
	// the track and the train on it, the head on the left; after the button it runs off
	auto const rail{at(0.0f, 0.86f).y};
	List.AddLine(ImVec2(at(0.44f, 0.0f).x, rail), ImVec2(High.x, rail), IM_COL32(170, 170, 170, 255), 2.0f);
	auto const run{cycle > 5.6f ? (cycle - 5.6f) * (cycle - 5.6f) * width * 0.06f : 0.0f};
	auto const car{width * 0.15f};
	List.PushClipRect(ImVec2(at(0.44f, 0.0f).x, Low.y), High, true);
	for (std::size_t i = 0; i < static_cast<std::size_t>(added); ++i)
	{
		auto const front{at(0.46f, 0.0f).x + (car + 3.0f) * static_cast<float>(i) - run};
		tutorial_vehicle(List, ImVec2(front, rail - height * 0.24f), ImVec2(front + car, rail), colours[i], i == 0);
	}
	List.PopClipRect();
	gesture_mouse(List, ImVec2(cursor.x + 2.0f, cursor.y + 2.0f), std::round(height * 0.16f), "LMB");
	if (cycle < 4.6f)
		List.AddText(ImVec2(cursor.x + height * 0.16f, cursor.y), IM_COL32(255, 220, 120, 255), "x2");
}

// the terrain model under the tracks: the track laid level sinks onto the ground along, the formation and the slopes under it
void tutorial_terrain_sketch(ImDrawList &List, ImVec2 const Low, ImVec2 const High, double const Time)
{
	auto const width{High.x - Low.x};
	auto const height{High.y - Low.y};
	auto const phase{static_cast<float>(std::fmod(Time * 0.3, 1.4))};
	auto const settle{std::clamp(phase / 0.8f, 0.0f, 1.0f)};
	auto const eased{settle * settle * (3.0f - 2.0f * settle)};
	auto const ground_at = [&](float const Share) { return 0.45f + 0.22f * std::sin(Share * 4.0f) + 0.08f * std::sin(Share * 13.0f); };
	auto const smooth_at = [&](float const Share) { return 0.45f + 0.18f * std::sin(Share * 4.0f); };
	auto const x_of = [&](float const Share) { return Low.x + width * Share; };
	auto const y_of = [&](float const Level) { return Low.y + height * (0.95f - 0.75f * Level); };
	int constexpr steps{80};
	std::vector<ImVec2> ground;
	std::vector<ImVec2> track;
	for (int i = 0; i <= steps; ++i)
	{
		auto const share{static_cast<float>(i) / steps};
		ground.emplace_back(x_of(share), y_of(ground_at(share)));
		track.emplace_back(x_of(share), y_of(0.55f + (smooth_at(share) + 0.04f - 0.55f) * eased));
	}
	auto const flags{List.Flags};
	List.Flags &= ~ImDrawListFlags_AntiAliasedFill;
	for (int i = 0; i < steps; ++i)
	{
		std::array const quad{ground[i], ground[i + 1], ImVec2(ground[i + 1].x, High.y), ImVec2(ground[i].x, High.y)};
		List.AddConvexPolyFilled(quad.data(), static_cast<int>(quad.size()), IM_COL32(95, 120, 70, 120));
	}
	if (eased > 0.99f)
		for (int i = 0; i < steps; ++i)
		{
			auto const fill{track[i].y < ground[i].y};
			List.AddQuadFilled(track[i], track[i + 1], ground[i + 1], ground[i], fill ? IM_COL32(190, 150, 90, 150) : IM_COL32(60, 45, 30, 150));
		}
	List.Flags = flags;
	List.AddPolyline(ground.data(), static_cast<int>(ground.size()), IM_COL32(150, 190, 110, 255), 0, 1.5f);
	List.AddPolyline(track.data(), static_cast<int>(track.size()), IM_COL32(230, 230, 230, 255), 0, 3.0f);
	auto const label{eased > 0.99f ? STR_C("embankment and cutting") : STR_C("the terrain model")};
	List.AddText(ImVec2(Low.x + 6.0f, Low.y + 4.0f), IM_COL32(220, 220, 220, 200), label);
}

} // namespace

// a lesson of the tutorial: its clip or sketch, the mouse and the keys it teaches, the steps to try and the button under it
struct editor_mode::tutorial_lesson
{
	// what the button under a lesson does: opens the tool the lesson is about, or switches the view
	enum class trial { reading, top, lay, turnout, select, profile, terrain, plan, trainset, signals, station };
	struct input
	{
		char const *keys;
		char const *text;
	};
	struct goal
	{
		first_step step;
		char const *text;
	};
	char const *title;
	char const *clip;
	std::vector<input> inputs;
	std::vector<goal> goals;
	trial action;
	void (*sketch)(ImDrawList &, ImVec2, ImVec2, double){nullptr};
};

std::vector<editor_mode::tutorial_lesson> const &editor_mode::tutorial_lessons()
{
	using trial = tutorial_lesson::trial;
	static std::vector<tutorial_lesson> const lessons{
	    {"Looking around",
	     "camera",
	     {{"RMB + move", "Hold the right mouse button and move the mouse to look around"},
	      {"RMB + W S A D", "Keep holding the right button and press W S A D to fly around; E takes you up, Q down"},
	      {editor_commands::key_text(editor_commands::command::top_view), "Switches between the view from above, like a map, and the normal 3D view"},
	      {"wheel", "Zooms in and out at the mouse pointer"},
	      {"MMB + move", "Press the wheel down and drag to move the view, from above and in 3D"},
	      {editor_commands::key_text(editor_commands::command::ride_start), "Rides the camera along the track under the mouse pointer, as from a train; {ride_start} again gets off. The tools keep working on the way"},
	      {"RMB + W S A D", "While riding: W and S drive, Shift faster; A and D jump to the next track on the left or right; {ride_way} picks the way at the next switch"},
	      {editor_commands::key_text(editor_commands::command::fly_to), "Flies to what you have selected"}},
	     {{first_step::look, "Look around with the right mouse button held"}, {first_step::top, "Press {top_view}: from above to 3D, or back"}, {first_step::ride, "Ride along a track with {ride_start}"}},
	     trial::top},
	    {"Laying track",
	     "lay",
	     {{editor_commands::key_text(editor_commands::command::area_tracks), "Opens Tracks, the part of the editor where track is laid"},
	      {editor_commands::key_text(editor_commands::command::tracks_lay), "Turns laying on"},
	      {"LMB", "Click the ground where the track should start, or the end of a track to carry it on"},
	      {"LMB", "Click again wherever the track should turn; the curves are made for you. Until you press Enter it is only a line, not a track"},
	      {"Enter", "Lays the track along the line. To carry on, click its end"},
	      {"Backspace", "Removes the last point you clicked"},
	      {"Esc", "Throws away the points not laid yet, but only when pressed twice within 3 seconds: the first press just warns. With no points left, Esc stops laying"}},
	     {{first_step::tracks, "Open Tracks ({area_tracks})"}, {first_step::lay, "Turn laying on ({tracks_lay})"}, {first_step::laid, "Click a few points and press Enter"}},
	     trial::lay},
	    {"Laying from the photo",
	     // the clip of the curves showed Tab: none till one of the photo traced is recorded
	     nullptr,
	     {{"LMB", "With the photo on, the lay tool traces it: click points along the middle of the track you see, on the straights every 100-300 m, on the curves closer. The first point turns the view from above on"},
	      {"LMB", "Straights and curves are recognised by themselves, very gentle ones and compound ones too. The labels tell what was understood: a straight and its length, a curve and its radius"},
	      {"LMB", "An orange label: the curve is sharper than the rules allow at the speed of the line, so it is laid slower there, as the label says"},
	      {"Backspace", "Takes back the last point. A point gone yellow is one the line could not follow: take it back and click again"},
	      {"Enter", "Lays the track. The next clicks carry it on from its end; Esc ends it"},
	      {"Tab", "Switches to the bends: each point a corner of straights, rounded with a curve. Without the photo laying starts with the bends"},
	      {"wheel", "The wheel alone zooms, as everywhere; a click near the edge of the view moves the view on"}},
	     {{first_step::trace_points, "Click a few points along the track on the photo"}, {first_step::trace, "Press Enter to lay them"}},
	     trial::lay},
	    {"Radius of the curves at the bends",
	     nullptr,
	     {{"LMB", "Where the line turns, two straight pieces meet at a corner no train could take, so the editor rounds it off with a curve"},
	      {"R", "The radius tells how big the curve is, in metres: the bigger it is, the gentler the curve and the faster a train can go round it"},
	      {"R", "The editor picks the biggest curve that fits between your points. A slight turn gets only a gentle easing in and out; a sharper one gets a real curve, eased in and out, with the outer rail raised, as the railway rules say"},
	      {"LMB", "Points too close together leave little room, so the curve comes out smaller. When it no longer meets the rules, its label turns orange: click the points further apart"},
	      {"R L h", "The label of a curve: R is the radius, L the length of the easing into it, h how much higher the outer rail is, in millimetres. A slight turn with no real curve reads 2xL"}},
	     {{first_step::bend, "Lay a track that turns and read the label of its curve"}},
	     trial::lay,
	     tutorial_corner_sketch},
	    {"Plan",
	     "plan",
	     {{editor_commands::key_text(editor_commands::command::tracks_plan), "Turns Plan on. Click a curve to see how it is built; its corner point and its size can be dragged in the view"},
	      {"LMB + move", "The strip in the panel shows how much the track turns along the way. Drag a flat part of it up or down to change how sharp that curve is"},
	      {"LMB + move", "Drag a sloping part sideways: the easing into the curve gets longer or shorter"},
	      {"wheel", "Over the strip, the wheel changes it in small steps"},
	      {"LMB", "Apply to the scenery: the tracks are laid again as the plan shows"}},
	     {{first_step::plan, "Open the plan of a curve"}, {first_step::plan_band, "Change the curve on the strip"}, {first_step::plan_apply, "Apply the change"}},
	     trial::plan},
	    {"Joining tracks",
	     "join",
	     {{"LMB + move", "Press on the loose end of a track (a pink ring while laying) and drag: a new track comes out of it"},
	      {"LMB", "Let go on another loose end: a curve joins the two tracks"},
	      {"LMB", "While laying, a click on a loose end joins your track to it exactly, with no gap"},
	      {"Ctrl + wheel", "Over the other end: makes the joining curve bigger or smaller"},
	      {"Shift + wheel", "Over the other end: tries another way of joining"}},
	     {{first_step::join, "Join two loose ends"}, {first_step::wheel, "Change the size of the joining curve with Ctrl+wheel"}},
	     trial::lay},
	    {"Switches",
	     "switch",
	     {{editor_commands::key_text(editor_commands::command::tracks_switch), "Turns Switch on. The tiles at the top choose what you put in: a switch, a slip switch or a crossing"},
	      {"LMB", "Click the track the switch should go into"},
	      {"LMB + move", "Press on it and drag: along the track sets which way the switch points, sideways which side it branches off to; let go to lay it"},
	      {"LMB + move", "Drag from a straight track onto the track beside it: two switches joining them (a crossover). Over a crossover going the other way you get a double or a scissors one"},
	      {"LMB + move", "Drag from a straight across several tracks running alongside and let go on the farthest: a row of switches leading onto each of them (a switch ladder)"},
	      {"Esc", "Back to selecting"}},
	     {{first_step::turnout, "Put a switch into a track"}},
	     trial::turnout},
	    {"Switch templates",
	     nullptr,
	     {{editor_commands::key_text(editor_commands::command::tracks_switch), "In Switch, the Template editor... button: ready switch shapes and your own. Point at a number to see on the drawing what it means"},
	      {"LMB", "To copy a switch from the orthophoto: Click off the view..., then click where the switch starts, the end of its straight track, the end of its branching track and one point further along that branch"},
	      {"LMB", "Then at least 3 points along the branching track: its shape and size follow them"},
	      {"Backspace", "Removes the last point; Esc stops clicking"},
	      {editor_commands::key_text(editor_commands::command::top_view), "The view from above; the orthophoto is turned on in the Layers panel"},
	      {"LMB", "Make the template: the new switch lies on the photo where it was clicked and changes as its numbers change"}},
	     {{first_step::template_open, "Open the template editor"}, {first_step::template_clicked, "Make a template by clicking in the view"}},
	     trial::turnout,
	     tutorial_template_sketch},
	    {"Signals and posts",
	     nullptr,
	     {{editor_commands::key_text(editor_commands::command::tracks_signals), "Turns Signals on. Click a kind of signal in its list; it shows the signals this scenery has"},
	      {"LMB", "Click beside a track: the signal stands on that side"},
	      {"LMB + move", "Press beside the track and drag along it: the signal faces the trains going the way you dragged"},
	      {"LMB + move", "Drag a signal that already stands: it slides along its track"},
	      {editor_commands::key_text(editor_commands::command::tracks_kilometrage), "Turns Kilometrage on. Click a track where you know the km, by a post or a station: the posts every 100 m and the block signals are numbered after it"},
	      {editor_commands::key_text(editor_commands::command::tracks_posts), "Things beside the track: posts every 100 m along a whole line at once, the W17 signs by the switches (how far a wagon may stand) and trains. The posts take their numbers from the km set with X, or from the km you type in their panel for the place you clicked"}},
	     {{first_step::signal, "Put up a signal"}, {first_step::posts, "Put up the posts along a line"}},
	     trial::signals,
	     tutorial_signal_sketch},
	    {"A whole line, step by step",
	     nullptr,
	     {{"1", "Lay the tracks of the line ({tracks_lay}), and the switches ({tracks_switch}) where the stations are"},
	      {"2", "Kilometrage ({tracks_kilometrage}): click a track where you know the km, by a post or at a station. One point is enough: the posts, the stations and the block signals count from it"},
	      {"3", "Station (under More): click a switch of the station, then give its name, its code and the number of the line"},
	      {"4", "Station signals (under More): Set the signals puts up the entry, exit and shunting signals of the whole station at once"},
	      {"5", "Line block (under More): the block signals on the line out of each station, once the stations are set"},
	      {"6", "Posts ({tracks_posts}): click the line, then Place the posts, every 100 m along all of it"},
	      {"7", "Save with Ctrl+S, put a train on the track and drive: the last lesson"}},
	     {},
	     trial::station},
	    {"Selecting and fixing",
	     "edit",
	     {{"Esc", "Turns selecting on"},
	      {"LMB", "Click a track to select it; its ends show"},
	      {"LMB + move", "Drag an end: where tracks meet, the ones beside follow; a loose end pulls out a new track, or with Ctrl moves by itself"},
	      {"RMB", "Click a track: a menu of what can be done with it"},
	      {"Del", "Deletes what is selected"},
	      {"Ctrl + Z", "Undoes the last change; Ctrl+Y brings it back"},
	      {editor_commands::key_text(editor_commands::command::gizmo_translate), "Handles on the track to move, turn, lengthen or bend it: the next lesson"}},
	     {{first_step::select, "Select a track"}, {first_step::undo, "Undo a change"}},
	     trial::select},
	    {"Editing with the gizmo",
	     "gizmo",
	     {{editor_commands::key_text(editor_commands::command::gizmo_translate), "Shows arrows on the selected track: drag one to move the track"},
	      {editor_commands::key_text(editor_commands::command::gizmo_rotate), "Shows rings: drag one to turn the track, to tilt it up or down, or to raise one rail; the tracks joined to it follow"},
	      {editor_commands::key_text(editor_commands::command::gizmo_scale), "Shows handles that make the track longer at its loose end; a curve stays as sharp as it was"},
	      {"LMB + move", "With the handles out there are also points that bend the track: drag one and the track bends after it"},
	      {"LMB", "Click a point of the track to put the handles there: Q then moves that point only, W turns the whole track around it"},
	      {"Ctrl", "Hold it while dragging to move in even steps"},
	      {"Esc", "Lets go of the point; the arrow button above the view hides the handles again"}},
	     {{first_step::gizmo, "Show the handles with {gizmo_translate}, {gizmo_rotate} or {gizmo_scale}"}, {first_step::vector, "Bend a track by one of its points, or move it with the handles"}},
	     trial::select},
	    {"The grade line",
	     nullptr,
	     {{editor_commands::key_text(editor_commands::command::tracks_profile), "Turns Profile on. Click a track: below the view you see how its whole line goes up and down"},
	      {"Shift + LMB", "A click adds another track; a box drawn from empty ground takes the tracks inside it. The route runs between the outermost of them, through the switches"},
	      {"LMB + move", "Drag a point of the line: the slopes on both sides of it change with it"},
	      {"LMB LMB", "Double-click the line to add a point"},
	      {"Del", "Removes the chosen point"},
	      {"LMB", "Tracks running side by side share one line: change it, press Apply to the scenery, and the tracks beside it (blue) change too"},
	      {"LMB", "To give the route open in Profile a line of its own, press Take off the common grade line"},
	      {"Ctrl + wheel", "Over the chart: stretches it up and down, so the slopes are easier to see"},
	      {"RMB + move", "Over the chart: moves along the line"}},
	     {{first_step::profile, "Open the profile of a track"}, {first_step::profile_point, "Move or add a point"}, {first_step::profile_apply, "Apply it: the tracks take the new heights"}},
	     trial::profile,
	     tutorial_route_sketch},
	    {"Terrain model (NMT)",
	     nullptr,
	     {{editor_commands::key_text(editor_commands::command::tracks_lay), "In a new, empty scenery the first track laid asks whether you want the real ground of the place or a flat plane"},
	      {editor_commands::key_text(editor_commands::command::area_terrain), "Opens Terrain; the terrain model (NMT) is in its panel"},
	      {"LMB", "Step 1, Location: show where the scenery is, with a click on the map or by typing the place"},
	      {"LMB", "Step 2, before there are tracks: Load around the camera brings the ground of that spot from geoportal.gov.pl"},
	      {"LMB", "Step 2, once there are tracks: Tracks onto the terrain puts the tracks not fitted yet onto the real ground; Terrain under the tracks brings the ground up or down to them; The terrain of the model only loads the ground along them and leaves the tracks alone"},
	      {editor_commands::key_text(editor_commands::command::area_tracks), "The terrain to some of the tracks only: select them ({area_tracks}), Terrain in the inspector"},
	      {"LMB", "A new track partly under the ground: the message above the view has Fit the ground to the track; one click builds the bank or the cutting along it"},
	      {"", "A line you shaped by hand in Profile stays as it is, even when all the tracks are fitted anew, unless you tick that the ones edited by hand go too"},
	      {"", "Tracks close side by side (under 5.1 m apart) get one common line of heights; a track crossing others where the ground is low on both sides goes under them"},
	      {"Ctrl + Z", "Takes the changes back"}},
	     {{first_step::terrain, "Open Terrain ({area_terrain})"}, {first_step::nmt, "Load the terrain model"}},
	     trial::terrain,
	     tutorial_terrain_sketch},
	    {"Sceneries made before",
	     nullptr,
	     {{"LMB", "Some tracks can't be changed, for example ones put in from a ready .inc file or lying on a locked layer: the Inspector says why"},
	      {editor_commands::key_text(editor_commands::command::tracks_switch), "Switches laid earlier keep their shape; a template picked for one in the Inspector gives it the ready shape"},
	      {editor_commands::key_text(editor_commands::command::tracks_profile), "Heights saved by an older editor are read as they were saved"},
	      {"Ctrl + S", "Saving writes only what was changed; the rest of the files stays as it was"}},
	     {},
	     trial::reading},
	    {"Saving and driving",
	     nullptr,
	     {{"Ctrl + S", "Saves the scenery"},
	      {"LMB", "The trainset tool (the button below): click the track where the train should stand"},
	      {"LMB LMB", "Double-click a vehicle in the list to add it to the train; click a vehicle in the train to move it, turn it round or take it out"},
	      {"LMB", "Place and drive: the train stands on the track and you sit in the cab"}},
	     {{first_step::save, "Save the scenery"}, {first_step::drive, "Drive on the new track"}},
	     trial::trainset,
	     tutorial_trainset_sketch},
	};
	return lessons;
}

bool editor_mode::tutorial_done(tutorial_lesson const &Lesson) const
{
	return false == Lesson.goals.empty() && std::ranges::all_of(Lesson.goals, [this](tutorial_lesson::goal const &Goal) { return m_first_steps_done[static_cast<std::size_t>(Goal.step)]; });
}

void editor_mode::note_first_steps()
{
	if (ui()->mode() == nodebank_panel::TRACK)
		first_step_done(first_step::tracks);
	if (m_lay.active)
		first_step_done(first_step::lay);
	if (ui()->mode() == nodebank_panel::TRACK && m_track_tab == track_tab::path && selected_track() != nullptr)
		first_step_done(first_step::select);
	if (current_work_area() == work_area::terrain)
		first_step_done(first_step::terrain);
	if (ui()->mode() == nodebank_panel::TRACK && m_track_tab == track_tab::route && false == m_route.chain.tracks.empty())
		first_step_done(first_step::plan);
	if (ui()->mode() == nodebank_panel::TRACK && m_track_gizmo_on)
		first_step_done(first_step::gizmo);
	if (m_track_gizmo_using || (m_point_drag.moved && m_track_point.valid() && false == editor_track::is_end(m_track_point.kind)))
		first_step_done(first_step::vector);
	if (m_ride.active())
		first_step_done(first_step::ride);
}

char const *editor_mode::tutorial_of_tool()
{
	auto const &lessons{tutorial_lessons()};
	// the first of the lessons named whose steps aren't all reached yet
	auto const undone = [&](std::initializer_list<char const *> const Titles) {
		for (auto const *title : Titles)
			if (auto const found{std::ranges::find_if(lessons, [title](tutorial_lesson const &Lesson) { return std::string_view{title} == Lesson.title; })};
			    found != lessons.end() && false == tutorial_done(*found))
				return title;
		return "";
	};
	if (m_lay.active)
		return m_lay.mode == lay_mode::traced ? undone({"Laying from the photo", "Laying track", "Joining tracks"}) : undone({"Laying track", "Radius of the curves at the bends", "Laying from the photo", "Joining tracks"});
	if (current_work_area() == work_area::terrain)
		return undone({"Terrain model (NMT)"});
	if (ui()->mode() != nodebank_panel::TRACK)
		return "";
	switch (m_track_tab)
	{
	case track_tab::turnout:
		return undone({m_switch_designer.open ? "Switch templates" : "Switches"});
	case track_tab::profile:
		return undone({"The grade line"});
	case track_tab::route:
	case track_tab::straights:
		return undone({"Plan"});
	case track_tab::signals:
	case track_tab::kilometrage:
		return undone({"Signals and posts"});
	case track_tab::station:
	case track_tab::station_signals:
	case track_tab::line_block:
		return undone({"A whole line, step by step"});
	case track_tab::path:
		// a scenery opened in Tracks starts with laying a track, not with the camera, the first lesson
		return undone({"Laying track"});
	default:
		return "";
	}
}

void editor_mode::follow_tutorial()
{
	auto const &lessons{tutorial_lessons()};
	auto const open_lesson = [&](std::string_view const Title) {
		if (auto const found{std::ranges::find_if(lessons, [Title](tutorial_lesson const &Lesson) { return Title == Lesson.title; })}; found != lessons.end())
			m_tutorial_page = static_cast<int>(found - lessons.begin());
	};
	// the lesson of what's being done now, the next one once its steps are reached; opened when that changes, so a page turned by
	// hand stays
	if (auto const *followed{tutorial_of_tool()}; m_tutorial_followed != followed)
	{
		m_tutorial_followed = followed;
		open_lesson(followed);
	}
	if (m_tutorial_goto != nullptr)
	{
		open_lesson(m_tutorial_goto);
		m_tutorial_goto = nullptr;
	}
	m_tutorial_page = std::clamp(m_tutorial_page, 0, static_cast<int>(lessons.size()) - 1);
	auto const &lesson{lessons[m_tutorial_page]};
	// the clip only for the window of the lesson; the card of the first steps has none
	if (lesson.clip == nullptr || false == m_first_steps_open)
	{
		if (false == m_tutorial_clip.path().empty())
			m_tutorial_clip.close();
	}
	else if (auto const path{std::string{"lang/editor_tutorial/"} + lesson.clip + ".gif"}; path != m_tutorial_clip.path())
	{
		m_tutorial_clip.open(path);
		m_tutorial_since = ImGui::GetTime();
	}
}

void editor_mode::render_first_steps()
{
	// the card of the first steps in the inspector follows the lesson of the tool as the window does, with the window closed too
	if (false == m_first_steps_open && false == EditorSettings.first_steps())
	{
		m_first_steps_shown = 0;
		if (false == m_tutorial_clip.path().empty())
			m_tutorial_clip.close();
		return;
	}
	note_first_steps();
	follow_tutorial();
	if (false == m_first_steps_open)
	{
		m_first_steps_shown = 0;
		return;
	}
	auto const &lessons{tutorial_lessons()};
	auto const &lesson{lessons[m_tutorial_page]};
	auto const scale{Global.ui_scale};
	auto const *viewport{ImGui::GetMainViewport()};
	// opened, it goes into the corner of the view by the inspector, below the rows of the tools, for its first frames, as its size
	// comes after it's drawn once (placed by the size it had then, it lay over the panels); moved, it stays between the rows and the
	// status line. It's as high as the room there at most, its lesson scrolled inside
	auto const pad{std::round(8.0f * scale)};
	auto const *window{ImGui::FindWindowByName("###tutorial")};
	if (m_first_steps_shown < 3 && (window == nullptr || false == window->DockIsActive))
		ImGui::SetNextWindowPos(ImVec2(editor_ui::view_max().x - pad, viewport->WorkPos.y + pad), ImGuiCond_Always, ImVec2(1.0f, 0.0f));
	else
		keep_in_work_area("###tutorial");
	m_first_steps_shown = std::min(m_first_steps_shown + 1, 3);
	ImGui::SetNextWindowBgAlpha(1.0f);
	ImGui::SetNextWindowSizeConstraints(ImVec2(0.0f, 0.0f), ImVec2(FLT_MAX, std::max(100.0f, viewport->WorkSize.y - 2.0f * pad)));
	if (ImGui::Begin((std::string(STR_C("Tutorial")) + "###tutorial").c_str(), &m_first_steps_open, ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_AlwaysAutoResize))
	{
		// floating it's as wide as the clips; docked it takes the width of its dock, the texts wrapped to it
		auto const width{ImGui::IsWindowDocked() ? std::max(160.0f * scale, ImGui::GetContentRegionAvail().x) : 520.0f * scale};
		ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + width);
		ImGui::TextDisabled(STR_C("Lesson %d of %d"), m_tutorial_page + 1, static_cast<int>(lessons.size()));
		ImGui::SameLine();
		ImGui::TextColored(ImVec4(0.55f, 0.8f, 1.0f, 1.0f), "%s", STR_C(lesson.title));
		render_tutorial_media(lesson, width);
		render_tutorial_goals(lesson);
		render_tutorial_trial(lesson);
		ImGui::PopTextWrapPos();
		ImGui::Separator();
		render_tutorial_pages();
	}
	ImGui::End();
}

void editor_mode::render_tutorial_media(tutorial_lesson const &Lesson, float const Width)
{
	if (Lesson.clip != nullptr && false == m_tutorial_clip.missing())
	{
		// the room of a clip still loading, as the clips are recorded: 520 x 325
		auto const height{Width * 325.0f / 520.0f};
		if (auto const texture{m_tutorial_clip.texture(ImGui::GetTime() - m_tutorial_since)}; texture != 0)
		{
			auto const shown{Width * static_cast<float>(m_tutorial_clip.height()) / static_cast<float>(std::max(1, m_tutorial_clip.width()))};
			ImGui::Image(static_cast<ImTextureID>(texture), ImVec2(Width, shown));
			if (ImGui::IsItemClicked())
				m_tutorial_since = ImGui::GetTime();
			if (ImGui::IsItemHovered())
				ImGui::SetTooltip("%s", STR_C("Click: play it from the start"));
		}
		else
		{
			auto const at{ImGui::GetCursorScreenPos()};
			ImGui::GetWindowDrawList()->AddRectFilled(at, ImVec2(at.x + Width, at.y + height), ImGui::GetColorU32(ImGuiCol_FrameBg));
			ImGui::Dummy(ImVec2(Width, height));
		}
	}
	if (Lesson.sketch != nullptr)
	{
		auto const at{ImGui::GetCursorScreenPos()};
		ImVec2 const end{at.x + Width, at.y + std::round(Width * 0.36f)};
		auto *list{ImGui::GetWindowDrawList()};
		list->AddRectFilled(at, end, ImGui::GetColorU32(ImGuiCol_FrameBg), 4.0f);
		list->PushClipRect(at, end, true);
		Lesson.sketch(*list, at, end, ImGui::GetTime());
		list->PopClipRect();
		ImGui::Dummy(ImVec2(Width, end.y - at.y));
	}
}

void editor_mode::render_tutorial_goals(tutorial_lesson const &Lesson)
{
	ImGui::SeparatorText(STR_C("Mouse and keys"));
	for (auto const &entry : Lesson.inputs)
		tutorial_input(entry.keys, entry.text, 150.0f * Global.ui_scale);
	if (false == Lesson.goals.empty())
		ImGui::SeparatorText(STR_C("Try it"));
	render_tutorial_steps(Lesson);
	render_ground_warning(Lesson);
}

void editor_mode::render_tutorial_steps(tutorial_lesson const &Lesson)
{
	for (auto const &entry : Lesson.goals)
	{
		bool const reached{m_first_steps_done[static_cast<std::size_t>(entry.step)]};
		ImGui::TextColored(reached ? ImVec4(0.4f, 0.9f, 0.4f, 1.0f) : ImGui::GetStyleColorVec4(ImGuiCol_Text), "%s", reached ? "[x]" : "[ ]");
		ImGui::SameLine();
		auto const text{translated_with_keys(entry.text)};
		if (reached)
			ImGui::TextDisabled("%s", text.c_str());
		else
			ImGui::TextWrapped("%s", text.c_str());
	}
}

void editor_mode::render_ground_warning(tutorial_lesson const &Lesson)
{
	// over a panel the pointer is over no ground, and in a scenery laid without terrain no ground is to be there
	if (Lesson.action != tutorial_lesson::trial::lay || ui()->mode() != nodebank_panel::TRACK || ImGui::GetIO().WantCaptureMouse || false == ImGui::IsMousePosValid())
		return;
	auto const expected{m_streamer.resident() > 0 || ((m_nmt_state.grow || nmt_area()) && m_nmt.placed())};
	if (expected && false == GfxRenderer->Mouse_Hit())
		ImGui::TextColored(ImVec4(1.0f, 0.7f, 0.2f, 1.0f), "%s", format(STR_C("There is no ground under the mouse: the track will lie flat at height 0. Terrain model: %s"), editor_commands::key_text(editor_commands::command::area_terrain)).c_str());
}

bool editor_mode::render_first_steps_card()
{
	if (false == EditorSettings.first_steps() || m_first_steps_open)
		return false;
	auto const &lessons{tutorial_lessons()};
	auto const page{std::clamp(m_tutorial_page, 0, static_cast<int>(lessons.size()) - 1)};
	auto const &lesson{lessons[page]};
	auto const font{ImGui::GetFontSize()};
	ImGui::Spacing();
	ImGui::PushStyleColor(ImGuiCol_ChildBg, ImGui::GetStyleColorVec4(ImGuiCol_FrameBg));
	ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(std::round(font * 0.6f), std::round(font * 0.5f)));
	if (ImGui::BeginChild("##firststeps", ImVec2(0.0f, 0.0f), ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY | ImGuiChildFlags_AlwaysUseWindowPadding))
	{
		ImGui::PushTextWrapPos(0.0f);
		ImGui::TextUnformatted(STR_C("First steps"));
		ImGui::SameLine();
		ImGui::TextDisabled(STR_C("Lesson %d of %d"), page + 1, static_cast<int>(lessons.size()));
		ImGui::TextColored(ImVec4(0.55f, 0.8f, 1.0f, 1.0f), "%s", STR_C(lesson.title));
		render_tutorial_steps(lesson);
		render_ground_warning(lesson);
		ImGui::PopTextWrapPos();
		ImGui::Spacing();
		if (ImGui::TextLink(STR_C("Show the lesson")))
			m_first_steps_open = true;
		item_tooltip("The whole lesson in its window: a clip, the mouse and the keys, the lessons before and after");
		// a scenery opened in Tracks starts with laying a track: the camera, the first lesson, stays a click away
		if (page != 0)
		{
			same_line_if_fits(STR_C("The camera"));
			if (ImGui::TextLink(STR_C("The camera")))
			{
				m_first_steps_open = true;
				m_tutorial_goto = lessons.front().title;
			}
			item_tooltip("The lesson of the camera: looking around, flying, the view from above");
		}
		// hidden for good, as the checkbox of the window of the lessons hides it
		auto const *hide{STR_C("Hide")};
		ImGui::SameLine();
		auto const right{ImGui::GetCursorPosX() + ImGui::GetContentRegionAvail().x - ImGui::CalcTextSize(hide).x};
		if (right > ImGui::GetCursorPosX())
			ImGui::SetCursorPosX(right);
		else
			ImGui::NewLine();
		if (ImGui::TextLink(hide))
		{
			EditorSettings.first_steps(false);
			EditorSettings.save();
		}
		item_tooltip("Hides the first steps for good; Help > Tutorial opens the lessons, and its checkbox brings the first steps back");
	}
	ImGui::EndChild();
	ImGui::PopStyleVar();
	ImGui::PopStyleColor();
	return true;
}

void editor_mode::render_tutorial_trial(tutorial_lesson const &Lesson)
{
	using trial = tutorial_lesson::trial;
	if (Lesson.action == trial::top)
	{
		if (ImGui::Button(Global.EditorOrtho ? ui::with_key(STR_C("3D view"), editor_commands::command::top_view) : ui::with_key(STR_C("Top view, orthographic"), editor_commands::command::top_view)))
			toggle_ortho();
		return;
	}
	if (Lesson.action == trial::terrain)
	{
		ImGui::BeginDisabled(current_work_area() == work_area::terrain);
		if (ImGui::Button((format(STR_C("Terrain (%s)"), editor_commands::key_text(editor_commands::command::area_terrain)) + "###groundterrain").c_str()))
			choose_work_area(work_area::terrain);
		ImGui::EndDisabled();
		return;
	}
	// a tool of Tracks: the tab its button opens, and the one beside it which counts as that tool open as well
	struct tool_button
	{
		char const *label;
		track_tab tab;
		track_tab also;
	};
	tool_button button{};
	switch (Lesson.action)
	{
	case trial::lay:
		button = {ui::with_key(STR_C("Lay track"), editor_commands::command::tracks_lay), track_tab::lay, track_tab::lay};
		break;
	case trial::turnout:
		button = {ui::with_key(STR_C("The switch tool"), editor_commands::command::tracks_switch), track_tab::turnout, track_tab::turnout};
		break;
	case trial::select:
		button = {STR_C("The select tool (Esc)"), track_tab::path, track_tab::path};
		break;
	case trial::profile:
		button = {ui::with_key(STR_C("The profile tool"), editor_commands::command::tracks_profile), track_tab::profile, track_tab::profile};
		break;
	case trial::signals:
		button = {ui::with_key(STR_C("The signals tool"), editor_commands::command::tracks_signals), track_tab::signals, track_tab::signals};
		break;
	case trial::station:
		button = {STR_C("The station tool"), track_tab::station, track_tab::station_signals};
		break;
	case trial::plan:
		button = {ui::with_key(STR_C("The plan tool"), editor_commands::command::tracks_plan), track_tab::straights, track_tab::route};
		break;
	case trial::trainset:
		button = {STR_C("The trainset tool"), track_tab::lineside, track_tab::lineside};
		break;
	default:
		return;
	}
	// the trainset tool is open only with its part of the tab expanded
	auto const in_use{ui()->mode() == nodebank_panel::TRACK && (m_track_tab == button.tab || m_track_tab == button.also) && (Lesson.action != trial::trainset || m_vehicle.tab().open)};
	ImGui::BeginDisabled(in_use);
	if (ImGui::Button(button.label))
	{
		choose_work_area(work_area::tracks);
		show_track_tab(button.tab);
		if (Lesson.action == trial::trainset)
			m_vehicle.tab().expand = true;
	}
	ImGui::EndDisabled();
}

void editor_mode::render_tutorial_pages()
{
	auto const &lessons{tutorial_lessons()};
	auto const count{static_cast<int>(lessons.size())};
	ImGui::BeginDisabled(m_tutorial_page == 0);
	if (ImGui::Button(STR_C("< Back")))
		--m_tutorial_page;
	ImGui::EndDisabled();
	ImGui::SameLine();
	auto const dot{ImGui::GetFrameHeight()};
	for (int index = 0; index < count; ++index)
	{
		ImGui::PushID(index);
		auto const at{ImGui::GetCursorScreenPos()};
		if (ImGui::InvisibleButton("##lesson", ImVec2(dot * 0.8f, dot)))
			m_tutorial_page = index;
		if (ImGui::IsItemHovered())
			ImGui::SetTooltip("%s", STR_C(lessons[index].title));
		ImVec2 const centre{at.x + dot * 0.4f, at.y + dot * 0.5f};
		auto const colour{tutorial_done(lessons[index]) ? IM_COL32(100, 230, 100, 255) : ImGui::GetColorU32(ImGuiCol_TextDisabled)};
		if (index == m_tutorial_page)
			ImGui::GetWindowDrawList()->AddCircle(centre, dot * 0.3f, kGestureLit, 0, 2.0f);
		ImGui::GetWindowDrawList()->AddCircleFilled(centre, dot * 0.17f, colour);
		ImGui::PopID();
		ImGui::SameLine(0.0f, 0.0f);
	}
	ImGui::SameLine();
	if (m_tutorial_page + 1 < count)
	{
		if (ImGui::Button(STR_C("Next >")))
			++m_tutorial_page;
	}
	else if (ImGui::Button(STR_C("Close")))
		m_first_steps_open = false;
	// the window doesn't open by itself any more: the first steps are the card in the inspector with nothing selected
	bool show{EditorSettings.first_steps()};
	if (ImGui::Checkbox(STR_C("Show the first steps in the inspector"), &show))
	{
		EditorSettings.first_steps(show);
		EditorSettings.save();
	}
}

namespace
{

// the key of a command drawn as keys, "Ctrl" "+" "Shift" "+" "L"; the width it took
float draw_command_key(ImDrawList &List, ImVec2 const At, float const Height, std::string_view const Key)
{
	auto const gap{std::round(Height * 0.2f)};
	auto const plus{ImGui::CalcTextSize("+")};
	float x{0.0f};
	std::size_t from{0};
	while (from < Key.size())
	{
		auto const end{std::min(Key.find('+', from), Key.size())};
		if (x > 0.0f)
		{
			List.AddText(ImVec2(At.x + x, std::round(At.y + (Height - plus.y) * 0.5f)), ImGui::GetColorU32(ImGuiCol_TextDisabled), "+");
			x += plus.x + gap;
		}
		x += gesture_key(List, ImVec2(At.x + x, At.y), Height, std::string{Key.substr(from, end - from)}) + gap;
		from = end + 1;
	}
	return std::max(0.0f, x - gap);
}

std::string lowered(std::string Text)
{
	std::ranges::transform(Text, Text.begin(), [](unsigned char const Character) { return static_cast<char>(std::tolower(Character)); });
	return Text;
}

bool command_matches(editor_commands::entry const &Item, std::string const &Wanted)
{
	if (Wanted.empty())
		return true;
	return lowered(STR_C(Item.label)).find(Wanted) != std::string::npos || lowered(editor_commands::key_text(Item.id)).find(Wanted) != std::string::npos ||
	       lowered(STR_C(Item.description)).find(Wanted) != std::string::npos;
}

// one row of the window of the shortcuts for a command of the table: its icon and its key, its name with the tooltip of what it does
void command_shortcut_row(editor_commands::entry const &Item, float const Picture)
{
	ImGui::TableNextColumn();
	auto &list{*ImGui::GetWindowDrawList()};
	auto const at{ImGui::GetCursorScreenPos()};
	auto const side{editor_icons::size()};
	editor_icons::draw(&list, Item.picture, ImVec2(at.x + side * 0.5f, at.y + Picture * 0.5f), ImGui::GetColorU32(ImGuiCol_Text));
	auto const drawn{draw_command_key(list, ImVec2(at.x + side + Picture * 0.3f, at.y), Picture, editor_commands::key_text(Item.id))};
	ImGui::Dummy(ImVec2(side + Picture * 0.3f + drawn, std::max(side, Picture)));
	ImGui::TableNextColumn();
	ImGui::SetCursorPosY(ImGui::GetCursorPosY() + std::round((Picture - ImGui::GetTextLineHeight()) * 0.5f));
	ImGui::TextWrapped("%s", STR_C(Item.label));
	ui::command_tooltip(Item.id);
}

// the commands of the table in the window of the shortcuts, a section for each menu or bar they're in
void command_shortcut_rows(std::string const &Wanted, float const Picture)
{
	using enum editor_commands::group;
	struct section
	{
		editor_commands::group in;
		char const *title;
	};
	static constexpr std::array sections{section{help, STRN("Help")},
	                                     section{work_areas, STRN("Fields of work")},
	                                     section{file, STRN("File")},
	                                     section{edit, STRN("Edit")},
	                                     section{view, STRN("View")},
	                                     section{map, STRN("Map")},
	                                     section{windows, STRN("Windows")},
	                                     section{general, STRN("General")},
	                                     section{gizmo, STRN("Gizmo")},
	                                     section{surroundings_tools, STRN("Surroundings")},
	                                     section{tracks_tools, STRN("Tracks")},
	                                     section{roads_tools, STRN("Roads")},
	                                     section{catenary_tools, STRN("Catenary")},
	                                     section{power_tools, STRN("Power lines")},
	                                     section{ride, STRN("Ride along the track")}};
	// the tables apart from those of the mouse, which have some of the same titles
	ImGui::PushID("##commands");
	for (auto const &part : sections)
	{
		auto const in_part = [&part, &Wanted](editor_commands::entry const &Item) { return Item.in == part.in && command_matches(Item, Wanted); };
		if (std::ranges::none_of(editor_commands::all(), in_part))
			continue;
		ImGui::SeparatorText(STR_C(part.title));
		if (false == ImGui::BeginTable(part.title, 2, ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchProp))
			continue;
		ImGui::TableSetupColumn("##keys", ImGuiTableColumnFlags_WidthFixed, 250.0f * Global.ui_scale);
		ImGui::TableSetupColumn("##action", ImGuiTableColumnFlags_WidthStretch, 1.0f);
		for (auto const &item : editor_commands::all())
			if (in_part(item))
				command_shortcut_row(item, Picture);
		ImGui::EndTable();
	}
	ImGui::PopID();
}

} // namespace

void editor_mode::render_shortcuts_window()
{
	if (false == m_shortcuts_open)
	{
		m_shortcuts_shown = 0;
		return;
	}
	struct shortcut
	{
		char const *keys;
		char const *action;
	};
	struct group
	{
		char const *title;
		std::vector<shortcut> shortcuts;
	};
	// the mouse and the keys inside the tools, which aren't commands of the table
	static std::vector<group> const groups{
	    {"Camera",
	     {{"RMB held, mouse", "Look around"},
	      {"RMB held, W S A D", "Fly forwards, back, left, right (arrows in the legacy scheme)"},
	      {"RMB held, E / Q", "Fly up / down (Page Up / Page Down in the legacy scheme)"}}},
	    {"Ride along the track",
	     {{"RMB held, W / S", "Drive; Shift faster, Ctrl+W / Ctrl+Down much faster"},
	      {"RMB held, A / D", "Next track on the left / right"},
	      {"RMB held, E / Q; wheel", "Higher / lower"}}},
	    {"Gizmo",
	     {{"Ctrl held while dragging", "Snap to the step set in the gizmo settings"},
	      {"Tool options, Gizmo, Off", "Hides the gizmo, so nothing moves by chance; in the tracks it is hidden until {gizmo_translate}, {gizmo_rotate} or {gizmo_scale}"}}},
	    {"Surroundings",
	     {{"LMB", "Select a model, or place one in the insert and brush modes"},
	      {"Shift+LMB", "Add a model to the selection, or take it out"},
	      {"Ctrl+RMB", "Menu of the selection at the cursor"},
	      {"Backspace", "Area fill: take the last point of the outline back"}}},
	    {"Tracks",
	     {{"Esc", "Select tool; cancels what's going on first"},
	      {"Shift+LMB", "Add a track to the selection, drag: a box"},
	      {"RMB on a track", "What can be done with it"},
	      {"{tracks_lay}, LMB, LMB...", "Lay track: with the photo on, points along the middle of the track seen on it, its straights and curves recognised; without it, each click a bend of the straights, eased with a large curve. Enter lays them; a click on a free end goes on from it"},
	      {"Tab while laying", "From the photo or the bends, for the points clicked so far and on"},
	      {"Enter, LMB... while laying from the photo", "The line laid goes on from its end with the next clicks; Esc ends it"},
	      {"Drag from a free end", "Lead a track out of it: a straight, an arc and a straight; onto another free end: join the two"},
	      {"Ctrl+wheel", "Dragging from a free end: radius"},
	      {"Shift+wheel", "Dragging over another free end: another way to join"},
	      {"0-9 while laying", "Type the length of the next straight, Enter puts the point"},
	      {"Alt held while laying", "The direction in steps of 15 degrees, or 1:9, 1:6.6... to a straight track; the first click with Alt goes onto the axis of the track"},
	      {"Shift+LMB on a track while laying", "The Parallel tool ({tracks_parallel}) with it"},
	      {"Enter / Backspace", "Laying track: lay the points clicked / take back the last point"},
	      {"Esc twice while laying", "Drop the points clicked and not laid yet"}}},
	    {"Plan",
	     {{"{tracks_plan}, LMB on a curve", "Its design: the vertex and the radius to drag in the view, the curvature in the panel"},
	      {"Drag a plateau of the curvature band", "The radius of that arc"},
	      {"Drag a ramp sideways", "The length of the transition curve"},
	      {"Wheel over the band", "The radius by 5%, a transition by 5 m"},
	      {"Apply to the scenery", "Lay the paths by the design; Ctrl+Z takes it back"}}},
	    {"Trainset",
	     {{"{tracks_posts}, Trainset, LMB on a track", "Where the train stands"},
	      {"LMB LMB on the list", "Adds the vehicle to the train"},
	      {"LMB on a vehicle of the train", "Moves it, turns it around or takes it out"},
	      {"Place and drive", "Puts the train on the track and gives the cab at once"}}},
	    {"Vertical profile",
	     {{"{tracks_profile}, LMB on a track", "The grade line of its whole line, in the strip under the view"},
	      {"Shift+LMB box", "The route between the outermost of the tracks, through the switches"},
	      {"LMB + move on a point", "Change the grade before and after it"},
	      {"LMB LMB on the line", "Add a point"},
	      {"Del", "Remove the chosen point"},
	      {"Wheel", "Zoom along the line"},
	      {"Ctrl+wheel", "Stretch the heights"},
	      {"RMB + move", "Move the view along the line"},
	      {"Apply in the scenery", "Write the heights into the tracks; Ctrl+Z takes them back"}}},
	    {"Roads",
	     {{"Esc", "Finish the road being built"},
	      {"Ctrl held", "Build: straight ahead"},
	      {"Shift+LMB", "Select: add a point, or take it out"}}},
	    {"Terrain", {{"LMB", "Sculpt: raise; smooth: even out; chunks: add one"}, {"Shift+LMB", "Sculpt: lower; chunks: delete one"}}},
	};
	ImGui::SetNextWindowSize(ImVec2(620.0f * Global.ui_scale, 560.0f * Global.ui_scale), ImGuiCond_FirstUseEver);
	// in the room between the rows of the tools and the status line, as the window of a lesson
	place_floating("###shortcuts", m_shortcuts_shown, 0);
	// it floats over the view, read better on a solid background
	ImGui::SetNextWindowBgAlpha(0.97f);
	if (ImGui::Begin((std::string(STR_C("Keyboard shortcuts")) + "###shortcuts").c_str(), &m_shortcuts_open, ImGuiWindowFlags_NoCollapse))
	{
		static char filter[64]{};
		ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x * 0.6f);
		ImGui::InputTextWithHint("##shortcutfilter", STR_C("Find: a key or what it does"), filter, sizeof(filter));
		ImGui::SameLine();
		if (ImGui::Button(STR_C("Tutorial")))
			m_first_steps_open = true;
		auto const wanted{lowered(filter)};
		auto const matches = [&wanted](shortcut const &Item) { return wanted.empty() || lowered(translated_with_keys(Item.keys)).find(wanted) != std::string::npos || lowered(translated_with_keys(Item.action)).find(wanted) != std::string::npos; };
		auto const picture{std::round(ImGui::GetTextLineHeight() * 1.15f)};
		command_shortcut_rows(wanted, picture);
		ImGui::SeparatorText(STR_C("The mouse and the keys inside the tools"));
		for (auto const &entry : groups)
		{
			if (std::none_of(entry.shortcuts.begin(), entry.shortcuts.end(), matches))
				continue;
			ImGui::SeparatorText(STR_C(entry.title));
			if (false == ImGui::BeginTable(entry.title, 2, ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchProp))
				continue;
			ImGui::TableSetupColumn("##keys", ImGuiTableColumnFlags_WidthFixed, 250.0f * Global.ui_scale);
			ImGui::TableSetupColumn("##action", ImGuiTableColumnFlags_WidthStretch, 1.0f);
			for (auto const &item : entry.shortcuts)
			{
				if (false == matches(item))
					continue;
				ImGui::TableNextColumn();
				// the picture drawn of the keys as written (English), the keys of the commands put in
				auto const keys{with_command_keys(item.keys)};
				auto const words{gesture_picture(keys)};
				if (false == words.empty())
				{
					auto const at{ImGui::GetCursorScreenPos()};
					auto const drawn{gesture_draw(*ImGui::GetWindowDrawList(), at, picture, words, ImGui::GetColorU32(ImGuiCol_Text))};
					ImGui::Dummy(ImVec2(drawn, picture));
					ImGui::SameLine();
					ImGui::SetCursorPosY(ImGui::GetCursorPosY() + std::round((picture - ImGui::GetTextLineHeight()) * 0.5f));
				}
				if (words.empty() || false == gesture_keys_only(keys))
					ImGui::TextColored(ImGui::GetStyleColorVec4(ImGuiCol_CheckMark), "%s", translated_with_keys(item.keys).c_str());
				else
					ImGui::NewLine();
				ImGui::TableNextColumn();
				if (false == words.empty())
					ImGui::SetCursorPosY(ImGui::GetCursorPosY() + std::round((picture - ImGui::GetTextLineHeight()) * 0.5f));
				ImGui::TextWrapped("%s", translated_with_keys(item.action).c_str());
			}
			ImGui::EndTable();
		}
	}
	ImGui::End();
}

bool editor_mode::gizmo_shown() const
{
	return ui()->mode() == nodebank_panel::TRACK ? m_track_gizmo_on : m_gizmo_enabled;
}

void editor_mode::render_gizmo_options()
{
    if (ImGui::Button(Global.EditorOrtho ? ui::with_key(STR_C("3D view"), editor_commands::command::top_view) : ui::with_key(STR_C("Top view, orthographic"), editor_commands::command::top_view)))
        toggle_ortho();
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", Global.EditorOrtho ? STR_C("Wheel zooms. Hold the wheel and drag to pan.") : STR_C("Top-down orthographic view"));
    if (Global.EditorOrtho)
    {
        ImGui::SameLine();
        ImGui::SetNextItemWidth(120.0f);
        ImGui::SliderFloat(STR_C("Extent (m), wheel / MMB pan"), &Global.EditorOrthoExtent, 5.0f, 50000.0f, "%.0f", ImGuiSliderFlags_Logarithmic);
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("%s", STR_C("Wheel zooms. Hold the wheel and drag to pan."));
        ImGui::SameLine();
        render_top_tracks_choice(true);
    }
    if (ui()->mode() == nodebank_panel::TRACK && m_track_tab != track_tab::path && m_track_tab != track_tab::turnout && m_track_tab != track_tab::turntable && m_track_tab != track_tab::signals &&
        m_track_tab != track_tab::lineside)
        return;
    auto &enabled{ui()->mode() == nodebank_panel::TRACK ? m_track_gizmo_on : m_gizmo_enabled};
    int op{enabled ? static_cast<int>(m_gizmo_op) : -1};
    if (segmented("gizmo", op,
                  {{-1, STR_C("Off"), "The gizmo hidden: the selected things won't move by chance"},
                   {static_cast<int>(gizmo_operation::translate), ui::with_key(STR_C("Translate"), editor_commands::command::gizmo_translate), "Arrows which move the selected thing"},
                   {static_cast<int>(gizmo_operation::rotate), ui::with_key(STR_C("Rotate"), editor_commands::command::gizmo_rotate), "Rings which turn the selected thing"},
                   {static_cast<int>(gizmo_operation::scale), ui::with_key(STR_C("Scale"), editor_commands::command::gizmo_scale), "Handles which scale the selected thing; a track is lengthened"}}))
    {
        enabled = op >= 0;
        if (enabled)
            m_gizmo_op = static_cast<gizmo_operation>(op);
    }
    if (!enabled)
        return;
    if (terrain_brush() || terrain_clicking())
    {
        ImGui::TextDisabled(STR_C("Suspended while editing terrain"));
        return;
    }

    if (m_gizmo_op != gizmo_operation::scale) // ImGuizmo always scales in local space
    {
        ImGui::Checkbox(ui::with_key(STR_C("Local space"), editor_commands::command::gizmo_local), &m_gizmo_local);
        item_tooltip("The axes of the gizmo along the model turned, or along the axes of the world.");
    }
    if (m_gizmo_op == gizmo_operation::translate)
    {
        ImGui::SetNextItemWidth(120.0f);
        ImGui::InputFloat(STR_C("Snap (hold Ctrl)"), &m_gizmo_snap);
        item_tooltip("While Ctrl is held the gizmo moves the selection in steps of this many metres; 0 moves it freely");
        if (m_gizmo_snap < 0.0f)
            m_gizmo_snap = 0.0f;
    }
    if (m_instance != 0)
    {
        auto const located = editor_includes::parameter_with_role(m_include.info, "pos.x") != 0 || editor_includes::parameter_with_role(m_include.info, "pos.y") != 0 ||
                             editor_includes::parameter_with_role(m_include.info, "pos.z") != 0;
        ImGui::TextDisabled("%s", false == located             ? STR_C("Include selected, no position parameters described") :
                                  false == m_include.placement ? STR_C("Include selected, no gizmo under rotate or scale") :
                                                                 STR_C("Include selected, axes as its template allows"));
    }
    else if (!m_node && ui()->mode() != nodebank_panel::TRACK)
        ImGui::TextDisabled(STR_C("No node selected"));
}

void editor_mode::render_gizmo()
{
    if (straights_active())
    {
        render_straight_gizmo();
        return;
    }

    if (route_active())
    {
        render_route_gizmo();
        return;
    }

    // the transform gizmo is suppressed while editing terrain, so the brush/chunk tool owns the mouse
    if (!gizmo_shown() || terrain_brush() || terrain_clicking())
    {
        m_gizmo_using = false;
        m_track_gizmo_using = false;
        return;
    }

    if (ui()->mode() == nodebank_panel::TRACK && m_track_tab == track_tab::path && m_track_set.size() >= 2)
    {
        render_track_set_gizmo();
        return;
    }

    if (!m_node && m_instance == 0)
    {
        m_gizmo_using = false;
        return;
    }

    if (selected_track())
    {
        // in the track modes the whole path is moved only while selecting, or the switch in its mode
        if (ui()->mode() != nodebank_panel::TRACK || (m_track_tab == track_tab::path && false == m_point_drag.active) || (m_track_tab == track_tab::turnout && selected_track()->eType == tt_Switch))
            render_track_gizmo();
        else
            m_track_gizmo_using = false;
        return;
    }

    ImGuizmo::BeginFrame();
    ImGuizmo::SetOrthographic(Global.EditorOrtho);

    ImGuiIO const &io = ImGui::GetIO();
    ImGuizmo::SetRect(0.0f, 0.0f, io.DisplaySize.x, io.DisplaySize.y);

    // the view matrix comes from the most recent color pass and is camera-relative
    // (rotation only), so the gizmo is positioned relative to the camera as well.
    glm::mat4 const view = GfxRenderer->Camera_View_Matrix();
    glm::dvec3 const camerapos = GfxRenderer->Camera_Position();

    // the engine's own projection bakes in reverse-Z (and screen orientation), which ImGuizmo
    // doesn't expect; rebuild a clean, standard perspective that matches the rendered view.
    // for the main viewport the engine uses a symmetric frustum with this exact fov/aspect.
    float const aspect = io.DisplaySize.y > 0.0f ? io.DisplaySize.x / io.DisplaySize.y : 1.0f;
    glm::mat4 const projection = editor_mode::projection_matrix(aspect);

    if (!m_node)
    {
        render_include_gizmo(view, projection, camerapos);
        return;
    }

    // rotation/scale are only meaningful for instanced models; other node types translate only
    TAnimModel *model = dynamic_cast<TAnimModel *>(m_node);

    glm::vec3 const relativepos = glm::vec3(m_node->location() - camerapos);
    glm::vec3 const angles = model ? model->Angles() : glm::vec3(0.0f);
    glm::vec3 const scalevec = model ? model->Scale() : glm::vec3(1.0f);

    // build the gizmo model matrix from the node's current translation + rotation + scale
    float const translation[3] = {relativepos.x, relativepos.y, relativepos.z};
    float const rotation[3] = {angles.x, angles.y, angles.z};
    float const scale[3] = {scalevec.x, scalevec.y, scalevec.z};
    glm::mat4 matrix(1.0f);
    ImGuizmo::RecomposeMatrixFromComponents(translation, rotation, scale, glm::value_ptr(matrix));

    // map the editor's transform mode onto ImGuizmo; fall back to translate for non-models
    ImGuizmo::OPERATION operation = ImGuizmo::TRANSLATE;
    EditorSnapshot::Action action = EditorSnapshot::Action::Move;
    if (model && m_gizmo_op == gizmo_operation::rotate)
    {
        operation = ImGuizmo::ROTATE;
        action = EditorSnapshot::Action::Rotate;
    }
    else if (model && m_gizmo_op == gizmo_operation::scale)
    {
        operation = ImGuizmo::SCALE;
        action = EditorSnapshot::Action::Scale;
    }
    ImGuizmo::MODE const mode = m_gizmo_local ? ImGuizmo::LOCAL : ImGuizmo::WORLD;

    // optional snapping while Ctrl is held (metres / degrees / scale factor depending on mode)
    glm::vec3 snapvalue(0.0f);
    if (operation == ImGuizmo::TRANSLATE)
        snapvalue = glm::vec3(m_gizmo_snap);
    else if (operation == ImGuizmo::ROTATE)
        snapvalue = glm::vec3(5.0f);
    else
        snapvalue = glm::vec3(0.1f);
    float const *snap = Global.ctrlState && snapvalue.x > 0.0f ? glm::value_ptr(snapvalue) : nullptr;

    // the change of this frame alone: a turn is taken from it, not from the angles the whole matrix decomposes into,
    // which can't tell a turn of more than 90 degrees about the vertical axis (it comes out as 180 - angle with the
    // other two axes flipped, and the model turned back and forth while dragged one way)
    glm::mat4 delta(1.0f);
    ImGuizmo::Manipulate(glm::value_ptr(view), glm::value_ptr(projection),
                         operation, mode, glm::value_ptr(matrix), glm::value_ptr(delta), snap);

    if (ImGuizmo::IsUsing())
    {
        // record a single undo snapshot at the start of the drag
        if (!m_gizmo_using)
        {
            // the models selected along with it and their groups go into the same step of the history
            selection_snapshots(action);
            m_gizmo_using = true;
        }

        float newtranslation[3], newrotation[3], newscale[3];
        ImGuizmo::DecomposeMatrixToComponents(glm::value_ptr(matrix), newtranslation, newrotation, newscale);

        if (operation == ImGuizmo::ROTATE && model)
        {
            // the turn of this frame, small, so its angles decompose with no ambiguity
            float deltatranslation[3], deltarotation[3], deltascale[3];
            ImGuizmo::DecomposeMatrixToComponents(glm::value_ptr(delta), deltatranslation, deltarotation, deltascale);
            auto const wrapped = [](float Angle) { return Angle - 360.0f * std::floor((Angle + 180.0f) / 360.0f); };
            glm::vec3 const turned{wrapped(deltarotation[0]), wrapped(deltarotation[1]), wrapped(deltarotation[2])};
            m_editor.rotate(model, turned, 0.0f);
            selection_follow(glm::dvec3(0.0), turned, model->location());
        }
        else if (operation == ImGuizmo::SCALE && model)
        {
            model->Scale(glm::vec3(newscale[0], newscale[1], newscale[2]));
        }
        else
        {
            glm::dvec3 const newworldpos = camerapos + glm::dvec3(newtranslation[0], newtranslation[1], newtranslation[2]);
            // pass Snaptoground == true so the gizmo's Y component is applied (free 3D move)
            auto const before{m_node->location()};
            m_editor.translate(m_node, newworldpos, true);
            selection_follow(m_node->location() - before, glm::vec3(0.0f), m_node->location());
        }
    }
    else
    {
        m_gizmo_using = false;
    }
}

void editor_mode::render_include_gizmo(glm::mat4 const &View, glm::mat4 const &Projection, glm::dvec3 const &Camerapos)
{
    m_gizmo_using = false;
    if (false == m_include.placement || false == m_include.issue.empty())
        return;

    // parameters of the template the gizmo can drive, as indices of their values; -1 where the template has none
    static char const *const positionroles[] = {"pos.x", "pos.y", "pos.z"};
    static char const *const rotationroles[] = {"rot.x", "rot.y", "rot.z"};
    auto const numeric_parameter = [this](char const *Role, double &Value) {
        auto const index = editor_includes::parameter_with_role(m_include.info, Role) - 1;
        if (index < 0 || index >= static_cast<int>(m_include.values.size()))
            return -1;
        auto const &text = m_include.values[index];
        char *end = nullptr;
        auto const number = std::strtod(text.c_str(), &end);
        if (text.empty() || *end != '\0')
            return -1;
        Value = number;
        return index;
    };
    int position[3], rotation[3];
    double location[3] = {0.0, 0.0, 0.0}, angles[3] = {0.0, 0.0, 0.0};
    auto positions = 0, rotations = 0;
    for (auto axis = 0; axis < 3; ++axis)
    {
        position[axis] = numeric_parameter(positionroles[axis], location[axis]);
        rotation[axis] = numeric_parameter(rotationroles[axis], angles[axis]);
        positions += (position[axis] >= 0 ? 1 : 0);
        rotations += (rotation[axis] >= 0 ? 1 : 0);
    }
    if (positions == 0)
        return; // nothing tells where the include is

    // only the axes the template has parameters for can be manipulated. a signal stands on the ground by its track: it is moved in
    // the plan, at the height it has
    // not waited for: a scan started again while a signal is selected would stop the editor for its whole length
    if (m_include.info.category == "signal")
        signal_scan(false);
    auto const signal{signal_template_of(m_include.target) != nullptr};
    auto operation = 0;
    for (auto axis = 0; axis < 3; ++axis)
    {
        if (m_gizmo_op == gizmo_operation::translate && position[axis] >= 0 && false == (signal && axis == 1))
            operation |= (ImGuizmo::TRANSLATE_X << axis);
        else if (m_gizmo_op == gizmo_operation::rotate && rotation[axis] >= 0)
            operation |= (ImGuizmo::ROTATE_X << axis);
    }
    if (operation == 0)
        return;
    auto const translating = (m_gizmo_op == gizmo_operation::translate);

    // the parameters are relative to the origin in effect at the directive
    auto const &offset = scene::Layers.instance(m_instance).context.offset;
    glm::vec3 const relativepos = glm::vec3(offset + glm::dvec3{location[0], location[1], location[2]} - Camerapos);
    float const translation[3] = {relativepos.x, relativepos.y, relativepos.z};
    float const rotationangles[3] = {static_cast<float>(angles[0]), static_cast<float>(angles[1]), static_cast<float>(angles[2])};
    float const scale[3] = {1.0f, 1.0f, 1.0f};
    glm::mat4 matrix(1.0f);
    ImGuizmo::RecomposeMatrixFromComponents(translation, rotationangles, scale, glm::value_ptr(matrix));

    // moving along the axes of the include would need all three of them
    ImGuizmo::MODE const mode = (m_gizmo_local && (false == translating || positions == 3)) ? ImGuizmo::LOCAL : ImGuizmo::WORLD;
    glm::vec3 const snapvalue(translating ? m_gizmo_snap : 5.0f);
    float const *snap = Global.ctrlState && snapvalue.x > 0.0f ? glm::value_ptr(snapvalue) : nullptr;

    // in the signal tool a press on the mast drags the signal along its track: the gizmo, whose up axis runs along the
    // mast, gives way over a signal and while one is dragged
    auto const yield{ui()->mode() == nodebank_panel::TRACK && m_track_tab == track_tab::signals && false == ImGuizmo::IsUsing() && (m_signal.moving || m_signal.placing || signal_hit() >= 0)};
    ImGuizmo::Enable(false == yield);
    ImGuizmo::Manipulate(glm::value_ptr(View), glm::value_ptr(Projection), static_cast<ImGuizmo::OPERATION>(operation), mode, glm::value_ptr(matrix), nullptr, snap);
    ImGuizmo::Enable(true);

    if (false == ImGuizmo::IsUsing())
    {
        signal_gizmo_end();
        return;
    }
    m_gizmo_using = true;
    signal_gizmo_begin();

    float newtranslation[3], newrotation[3], newscale[3];
    ImGuizmo::DecomposeMatrixToComponents(glm::value_ptr(matrix), newtranslation, newrotation, newscale);
    if (translating)
    {
        glm::dvec3 const newlocation = Camerapos + glm::dvec3{newtranslation[0], newtranslation[1], newtranslation[2]} - offset;
        for (auto axis = 0; axis < 3; ++axis)
        {
            if (position[axis] >= 0)
                m_include.values[position[axis]] = editor_includes::number(newlocation[axis]);
        }
    }
    else
    {
        if (rotations == 1)
        {
            // the decomposition spreads a turn of more than a quarter over all three angles;
            // with a single axis to turn around the angle is taken straight from the matrix
            newrotation[0] = glm::degrees(std::atan2(matrix[1][2], matrix[1][1]));
            newrotation[1] = glm::degrees(std::atan2(-matrix[0][2], matrix[0][0]));
            newrotation[2] = glm::degrees(std::atan2(matrix[0][1], matrix[0][0]));
        }
        for (auto axis = 0; axis < 3; ++axis)
        {
            if (rotation[axis] >= 0)
                m_include.values[rotation[axis]] = editor_includes::number(clamp_circular(newrotation[axis]));
        }
    }
    apply_include();
    signal_gizmo_step();
}

glm::mat4 editor_mode::projection_matrix(float const Aspect)
{
    if (Global.EditorOrtho)
    {
        auto const height{Global.EditorOrthoExtent};
        return glm::ortho(-height * Aspect, height * Aspect, -height, height, -10000.0f, 10000.0f);
    }
    return glm::perspective(glm::radians(Global.FieldOfView / Global.ZoomFactor), Aspect, 0.1f, 10000.0f);
}

void editor_mode::toggle_ortho()
{
    // the view from above isn't one from the track, the ride ends
    m_ride.leave();
    Global.EditorOrtho = !Global.EditorOrtho;
    // either way: a scenery made in the wizard opens seen from above already
    first_step_done(first_step::top);
    if (Global.EditorOrtho)
    {
        m_ortho_pitch = Camera.Angle.x;
        Camera.Angle.x = -M_PI_2;
        Camera.Angle.z = 0.0;
    }
    else
    {
        Camera.Angle.x = m_ortho_pitch;
        ortho_pan_stop();
        camera_above_ground();
    }
}

void editor_mode::ortho_pan_to(double const Horizontal, double const Vertical)
{
    auto const &io{ImGui::GetIO()};
    if (io.DisplaySize.y <= 0.0f)
        return;
    auto const dx{Horizontal - m_ortho_pan_cursor.x};
    auto const dy{Vertical - m_ortho_pan_cursor.y};
    m_ortho_pan_cursor = {Horizontal, Vertical};
    auto const scale{Global.EditorOrtho ? 2.0 * static_cast<double>(Global.EditorOrthoExtent) / static_cast<double>(io.DisplaySize.y) : m_pan_metres};
    // looked at from the side, a pixel up the screen is more of the ground than one across
    auto const along{Global.EditorOrtho ? 1.0 : 1.0 / std::max(0.25, std::abs(std::sin(static_cast<double>(Camera.Angle.x))))};
    auto const world{RotateY(glm::dvec3{dx * scale, 0.0, dy * scale * along}, static_cast<double>(Camera.Angle.y))};
    m_ride.leave();
    Camera.Pos.x -= world.x;
    Camera.Pos.z -= world.z;
    Camera.Velocity = {};
    m_focus_active = false;
    Global.pCamera = Camera;
}

void editor_mode::ortho_pan_stop()
{
    m_ortho_pan = false;
}

void editor_mode::on_scroll(double const Xoffset, double const Yoffset)
{
    if (false == ImGui::GetIO().WantCaptureMouse && track_wheel(Yoffset != 0.0 ? Yoffset : Xoffset))
        return;
    // riding along the track the wheel the tools left raises and lowers the camera over the rails
    if (m_ride.active())
    {
        if (false == ImGui::GetIO().WantCaptureMouse && Yoffset != 0.0)
            m_ride.wheel(std::clamp(Yoffset, -2.0, 2.0));
        return;
    }
    // a swipe on a touchpad goes on after the cursor left the window, with no place for the ray under it
    if (ImGui::GetIO().WantCaptureMouse || Yoffset == 0.0 || false == ImGui::IsMousePosValid())
        return;
    // a fast swipe on a touchpad can come as one big step
    auto const notches{std::clamp(Yoffset, -2.0, 2.0)};
    if (false == Global.EditorOrtho)
    {
        // in 3D the camera flies along the ray under the cursor, by a share of the distance to what it points at;
        // a touchpad sends many small steps, together they come to the same
        screen_projection const projection;
        glm::dvec3 origin;
        glm::dvec3 direction;
        projection.ray(ImGui::GetIO().MousePos, origin, direction);
        // with nothing under the cursor, the ground under the camera stands for it: the level 0 can lie far below the terrain
        std::vector<char> found;
        auto const below{ground_heights({Camera.Pos}, false, &found)};
        auto const ground{found[0] != 0 ? below[0] : 0.0};
        auto const height{std::max(2.0, std::abs(Camera.Pos.y - ground))};
        glm::dvec3 level;
        auto distance{std::min(GfxRenderer->Mouse_Hit() ? glm::length(GfxRenderer->Mouse_Position()) : projection.on_level(ImGui::GetIO().MousePos, ground, level) ? glm::distance(level, origin) : 2.0 * height, 20000.0)};
        // backing away from a point on the horizon would throw the camera kilometres up
        if (notches < 0.0)
            distance = std::min(distance, std::max(100.0, 4.0 * height));
        auto step{distance * (1.0 - std::pow(0.85, notches))};
        // no nearer than 2 m to the point, not through it
        if (notches > 0.0)
            step = std::max(0.0, std::min(step, distance - 2.0));
        // a point under the cursor which isn't a number, as one on a broken path, moves the camera nowhere
        if (false == std::isfinite(step) || glm::any(glm::isnan(direction)) || glm::any(glm::isinf(direction)))
            return;
        Camera.Pos += direction * step;
        Global.pCamera = Camera;
        return;
    }
    auto const before{Global.EditorOrthoExtent};
    auto const after{std::clamp(before * static_cast<float>(std::pow(0.85, notches)), 5.0f, 50000.0f)};
    screen_projection const projection;
    glm::dvec3 origin;
    glm::dvec3 direction;
    projection.ray(ImGui::GetIO().MousePos, origin, direction);
    auto const scale{static_cast<double>(after) / static_cast<double>(before)};
    Camera.Pos.x = origin.x + (Camera.Pos.x - origin.x) * scale;
    Camera.Pos.z = origin.z + (Camera.Pos.z - origin.z) * scale;
    Global.EditorOrthoExtent = after;
    Global.pCamera = Camera;
}

void editor_mode::update_camera(double const Deltatime)
{
    Camera.Update();
    if (Global.EditorOrtho)
    {
        Camera.Angle.x = -M_PI_2;
        Camera.Angle.z = 0.0;
    }
    // riding along the track the camera goes where the track takes it, a framing doesn't fly it off
    if (m_ride.active())
    {
        m_focus_active = false;
        m_ride.advance(Camera, Deltatime, m_input.mouse.button(GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS);
    }

    // focus animation runs after Camera.Update() so it overrides any residual velocity/rotation;
    // it smoothly drives both position and orientation toward the framed object
    if (m_focus_active)
    {
        m_focus_time += Deltatime;
        double t = m_focus_duration > 0.0 ? m_focus_time / m_focus_duration : 1.0;
        if (t >= 1.0)
            t = 1.0;
        // smoothstep easing
        float const s = static_cast<float>(t * t * (3.0 - 2.0 * t));

        Camera.Pos = glm::mix(m_focus_start_pos, m_focus_target_pos, static_cast<double>(s));

        // interpolate angles, taking the shortest path around the yaw wrap-around
        constexpr float TWO_PI = 6.283185307179586f;
        float const dyaw = std::remainder(m_focus_target_angle.y - m_focus_start_angle.y, TWO_PI);
        Camera.Angle.x = m_focus_start_angle.x + (m_focus_target_angle.x - m_focus_start_angle.x) * s;
        Camera.Angle.y = m_focus_start_angle.y + dyaw * s;
        Camera.Angle.z = m_focus_start_angle.z + (m_focus_target_angle.z - m_focus_start_angle.z) * s;

        // suppress any residual fly velocity so it doesn't fight the animation
        Camera.Velocity = glm::dvec3(0.0);

        if (t >= 1.0)
            m_focus_active = false;
    }

    // reset window state (will be set again if UI requires it)
    Global.CabWindowOpen = false;

    // a camera at no finite place, as a zoom or a framing aimed at a broken path could put it, draws nothing sane and can
    // stall the graphics card: it goes back to where it last was
    auto const number = [](auto const &Vector) { return false == glm::any(glm::isnan(Vector)) && false == glm::any(glm::isinf(Vector)); };
    if (number(Camera.Pos) && number(Camera.Angle))
    {
        m_camera_finite_pos = Camera.Pos;
        m_camera_finite_angle = Camera.Angle;
        m_camera_finite = true;
    }
    else if (m_camera_finite)
    {
        WriteLog("Editor: the camera went to no finite place, back where it was", logtype::generic);
        Camera.Pos = m_camera_finite_pos;
        Camera.Angle = m_camera_finite_angle;
        Camera.Velocity = glm::dvec3(0.0);
        m_focus_active = false;
    }

    // publish camera back to global copy
    Global.pCamera = Camera;
}

glm::dvec3 editor_mode::camera_look() const
{
    return {-std::sin(Camera.Angle.y), 0.0, -std::cos(Camera.Angle.y)};
}

void editor_mode::ride_enter()
{
    // the track under the cursor, else the one nearest the ground under it, else the one nearest the camera
    auto under{track_under_cursor(nullptr, 30.0f)};
    auto *track{under.track};
    auto path{under.path};
    auto point{under.point};
    if (track == nullptr && ImGui::IsMousePosValid())
    {
        point = std::as_const(*this).cursor_ground();
        track = kilometrage::track_near(point, 30.0, path);
    }
    if (track == nullptr)
    {
        point = Camera.Pos;
        track = kilometrage::track_near(point, 200.0, path);
    }
    if (false == m_ride.enter(track, path, point, camera_look(), true))
        ui()->set_status(STR_C("No track nearby"), true);
}

void editor_mode::enter()
{
	crashdump::SetPhase(crashdump::Phase::editor);
    m_statebackup = {Global.pCamera, FreeFlyModeFlag, Global.ControlPicking};
    // the editor changes the tracks, their sleepers are worked out as they're needed
    track_sleepers::lay_in_background(false);
    // the editor may remove the tracks and the vehicles the recording refers to: it ends here
    simulation::Blackbox.close();
    // the cursor drawn into the picture is the editor's: back on when it comes back, if it was chosen
    ui_layer::draw_cursor(m_draw_cursor);
    apply_camera_settings();
    Global.EditorCameraOn = true;

    if (simulation::Region != nullptr)
    {
        // the editor works with geometry of the whole scenery, including the parts of binary terrain which weren't needed so far
        simulation::Region->load_terrain();
    }

    Camera = Global.pCamera;

    if (!FreeFlyModeFlag)
    {
        auto const *vehicle = Camera.m_owner;
        if (vehicle)
        {
            const int cab = vehicle->physics->CabOccupied() == 0 ? 1 : vehicle->physics->CabOccupied();
            const glm::dvec3 left = vehicle->VectorLeft() * (double)cab;
            Camera.Pos = glm::dvec3(Camera.Pos.x, vehicle->GetPosition().y, Camera.Pos.z) + left * vehicle->GetWidth() + glm::dvec3(1.25f * left.x, 1.6f, 1.25f * left.z);
            Camera.m_owner = nullptr;
            Camera.LookAt = vehicle->GetPosition();
            Camera.RaLook(); // single camera reposition
            FreeFlyModeFlag = true;
        }
    }

    if (Global.editor_session && false == m_opened_at_track)
    {
        m_opened_at_track = true;
        check_track_names(true);
        auto const saved{scene::Layers.empty() ? std::vector<std::string>{} : scene::Layers.marked(scene::layer_handle{1}, "//$c")};
        if (auto const camera{editor_records::read_camera(saved)})
        {
            Camera.Pos = camera->position;
            Camera.Angle = camera->angle;
            Camera.m_owner = nullptr;
            FreeFlyModeFlag = true;
            Global.pCamera = Camera;
            m_saved_camera = {camera->position, camera->angle};
            WriteLog("Editor: camera where it was at the last save");
        }
        for (auto *track : simulation::Paths.sequence())
        {
            if (m_saved_camera.has_value() || track == nullptr || track->m_editorremoved || track->m_paths.empty())
                continue;
            auto const &path{track->m_paths.front()};
            auto const start{path.points[segment_data::point::start]};
            auto const end{path.points[segment_data::point::end]};
            auto const centre{0.5 * (start + end)};
            glm::dvec3 along{end.x - start.x, 0.0, end.z - start.z};
            along = glm::length(along) > 1e-6 ? glm::normalize(along) : glm::dvec3{0.0, 0.0, 1.0};
            glm::dvec3 const side{-along.z, 0.0, along.x};
            Camera.Pos = centre - along * 30.0 + side * 15.0 + glm::dvec3{0.0, 20.0, 0.0};
            auto const look{glm::normalize(centre - Camera.Pos)};
            Camera.Angle = glm::vec3(static_cast<float>(std::asin(std::clamp(look.y, -1.0, 1.0))), static_cast<float>(std::atan2(-look.x, -look.z)), 0.0f);
            Camera.m_owner = nullptr;
            FreeFlyModeFlag = true;
            Global.pCamera = Camera;
            WriteLog("Editor: camera at the first track, " + track->name());
            break;
        }
        if (false == m_saved_camera.has_value() && simulation::Paths.sequence().empty())
        {
            std::vector<char> found;
            auto const ground{ground_heights({glm::dvec3{0.0, 5000.0, 0.0}}, true, &found).front()};
            Camera.Pos = glm::dvec3{0.0, (found.front() != 0 ? ground : 0.0) + 60.0, 0.0};
            // facing north, the top view with the north up as on a map: the yaw 0 looks along -z, to the south
            Camera.Angle = glm::vec3(glm::radians(-45.0f), glm::pi<float>(), 0.0f);
            Camera.m_owner = nullptr;
            FreeFlyModeFlag = true;
            if (false == Global.EditorOrtho)
            {
                Global.EditorOrthoExtent = 150.0f;
                toggle_ortho();
            }
            Global.pCamera = Camera;
            choose_work_area(work_area::tracks);
            WriteLog("Editor: camera over the origin of the empty scenery");
        }
        // the window of the lessons isn't opened by itself over the view: the first steps are a card in the inspector
    }

    Global.ControlPicking = true;
    EditorModeFlag = true;

    load_orthophoto_settings();
    m_orthophoto.area_paused(m_area_paused);
    m_nmt.prefetch_paused(m_area_paused);

    Application.set_cursor(GLFW_CURSOR_NORMAL);
}

void editor_mode::exit()
{
    m_ride.leave();
    track_sleepers::lay_in_background(true);
    // the driver's view has no menu to switch the drawn cursor off: the system one there
    ui_layer::draw_cursor(false);
    Global.EditorCameraOn = false;
    Global.editor_tracks = false;
    EditorModeFlag = false;
    Global.ControlPicking = m_statebackup.picking;
    FreeFlyModeFlag = m_statebackup.freefly;
    Global.pCamera = m_statebackup.camera;

    commit_track_drag(true);
    m_track_gizmo_using = false;
    m_track_drag.clear();
    m_track_drag_points.clear();
    m_track_snap = {};
    m_track_point = {};
    m_route = {};
    m_route_dragging = false;
    if (Global.EditorOrtho)
        toggle_ortho();

    g_redo.clear();
    m_history.clear();
    m_orphans.clear();
    m_fill_undo.reset();
    m_orthophoto.cancel_pending();
    m_orthophoto.detach_scene(); // the layer is an editor aid, keep it out of the other modes
    for (auto &layer : m_wms)
    {
        layer->cancel_pending();
        layer->detach_scene();
    }
    // the download of the area held while the scenery is driven, it goes on once the editor is back
    m_orthophoto.area_paused(true);
    m_nmt.prefetch_paused(true);
    scene::Layers.show_all(); // likewise for hidden scenery layers, the other modes get the scenery as it was defined

    // drop selection so a stale/dangling node pointer isn't used on the next editor session
    m_node = nullptr;
    select_include(0);
    m_gizmo_using = false;
    ui()->set_node(nullptr);

    Application.set_cursor(Global.ControlPicking ? GLFW_CURSOR_NORMAL : GLFW_CURSOR_DISABLED);

    if (!Global.ControlPicking)
    {
        Application.set_cursor_pos(0, 0);
    }
}

void editor_mode::delete_model(TAnimModel *model, bool const Joined)
{
    // record deletion for undo (serialize full node)
    std::string as_text;

    model->export_as_text(as_text);
    std::string debug = "Deleting node: " + as_text + "\nSerialized data:\n";
    push_snapshot(model, EditorSnapshot::Action::Delete, as_text);
    if (false == m_history.empty())
        m_history.back().joined = Joined;
    WriteLog(debug, logtype::generic);

    erase_model(model);
}

void editor_mode::erase_model(TAnimModel *model)
{
    nullify_history_pointers(model);
    remove_from_hierarchy(model);
    if (m_node == model)
    {
        m_node = nullptr;
        m_dragging = false;
    }
    simulation::State.delete_model(model);
}

void editor_mode::delete_selected()
{
    // what's selected: a road piece or point, a signal, an include of a scenery template, a model, tracks
    if (m_power_open && power_delete_selected())
        return;
    if (road_delete())
        return;
    if (m_track_tab == track_tab::catenary && ui()->mode() == nodebank_panel::TRACK && catenary_delete_selected())
        return;
    if (m_instance != 0 && signal_delete(m_instance))
        return;
    if (m_instance != 0)
    {
        // include of a scenery template. what it shows goes out of sight, the directive is erased on save
        scene::Layers.removed(m_instance, true);
        EditorSnapshot snap;
        snap.instance = m_instance;
        snap.node_name = *scene::Layers.instance(m_instance).file;
        m_history.push_back(std::move(snap));
        g_redo.clear();
        ui()->set_status(format(STR_C("Include of \"%s\" removed, Ctrl+Z brings it back. Its directive is erased when the scenery is saved"), scene::Layers.instance(m_instance).file->c_str()));
        select_include(0);
        return;
    }
    TAnimModel *model = dynamic_cast<TAnimModel *>(m_node);
    if (model)
    {
        // the models of the selection go together, one step of the history
        auto joined{false};
        for (auto *node : selected_nodes())
        {
            if (auto *selected = dynamic_cast<TAnimModel *>(node))
            {
                delete_model(selected, joined);
                joined = true;
            }
        }
        m_selection.clear();
    }
    else if (ui()->mode() == nodebank_panel::TRACK && m_track_tab == track_tab::path && m_track_set.size() >= 2)
    {
        track_set_delete();
    }
    else if (selected_track() != nullptr)
    {
        delete_selected_track();
    }
}

void editor_mode::on_key(int const Key, int const Scancode, int const Action, int const Mods)
{
#ifndef __unix__
    Global.shiftState = Mods & GLFW_MOD_SHIFT ? true : false;
    Global.ctrlState = Mods & GLFW_MOD_CONTROL ? true : false;
    Global.altState = Mods & GLFW_MOD_ALT ? true : false;
#endif
    bool anyModifier = Mods & (GLFW_MOD_SHIFT | GLFW_MOD_CONTROL | GLFW_MOD_ALT);

    if (Action == GLFW_RELEASE && Key >= 0 && Key <= GLFW_KEY_LAST)
    {
        input::keys[Key] = GLFW_RELEASE;
        if (Key == GLFW_KEY_LEFT_SHIFT || Key == GLFW_KEY_RIGHT_SHIFT)
            input::key_shift = false;
        if (Key == GLFW_KEY_LEFT_CONTROL || Key == GLFW_KEY_RIGHT_CONTROL)
            input::key_ctrl = false;
        if (Key == GLFW_KEY_LEFT_ALT || Key == GLFW_KEY_RIGHT_ALT)
            input::key_alt = false;
    }

    // first give UI a chance to handle the key
    if (!anyModifier && m_userinterface->on_key(Key, Action))
        return;

    // riding along the track the keys drive the camera (the ride is started and left by its command, Ctrl+Shift+Y)
    if (false == ImGui::GetIO().WantTextInput)
    {
        std::string status;
        auto const taken{m_ride.key(Key, Action, Mods, camera_look(), m_input.mouse.button(GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS, status)};
        if (false == status.empty())
            ui()->set_status(status, m_ride.active());
        if (taken)
        {
            // the right button held to drive isn't a click for the menu of the track under the cursor
            m_track_context.armed = false;
            return;
        }
    }

    if (ui()->mode() == nodebank_panel::TRACK && is_press(Action) && (Mods & (GLFW_MOD_CONTROL | GLFW_MOD_ALT)) == 0 && typed_key(Key))
        return;

    // the power lines take Enter and Esc to end the line being hung
    if (m_power_open && ui()->mode() != nodebank_panel::TRACK && power_on_key(Key, Action, Mods))
        return;

    // the catenary tool takes Esc for what it has going on
    if (ui()->mode() == nodebank_panel::TRACK && m_track_tab == track_tab::catenary && catenary_on_key(Key, Action, Mods))
        return;

    // the commands of the table (editor/editorCommands.hpp): F1-F12, Ctrl+Shift with a key, the Ctrl keys every program has, Del.
    // ahead of the camera keys, which have the letters bound to flying
    if (is_press(Action) && command_key(Key, Mods))
        return;

    // then internal input handling
    if (m_input.keyboard.key(Key, Action))
        return;

    if (Action == GLFW_RELEASE)
        return;

    // legacy hardcoded keyboard commands
    switch (Key)
    {
    case GLFW_KEY_ESCAPE:
        // an open list or menu takes this Esc for itself, the selection behind it stays
        if (ImGui::IsPopupOpen("", ImGuiPopupFlags_AnyPopupId | ImGuiPopupFlags_AnyPopupLevel))
            break;
        // the window of the shortcuts goes first, as F1 takes it away; what goes on in the view stays
        if (is_press(Action) && m_shortcuts_open)
        {
            m_shortcuts_open = false;
            break;
        }
        // and so does an open drawer of the rail, which this Esc puts away: what the tool has going stays for the next one
        if (editor_ui::drawer_takes_escape())
            break;
        // the switch being clicked off the view given up
        if (is_press(Action) && m_switch_designer.open && m_switch_designer.picking)
        {
            m_switch_designer.picking = false;
            break;
        }
        // the download area being drawn given up, the one before stays
        if (is_press(Action) && m_area_drawing.active)
        {
            area_finish(false);
            break;
        }
        // the line of the brush being clicked given up
        if (is_press(Action) && brush_on_line() && false == m_brush_line.empty())
        {
            m_brush_line.clear();
            break;
        }
        // area fill: the outline dropped, an area picked up for a change left as it was
        if (is_press(Action) && ui()->mode() == nodebank_panel::FILL && false == ImGui::GetIO().WantTextInput && (false == m_fill_points.empty() || false == m_fill_editing.empty()))
        {
            cancel_area_fill();
            break;
        }
        if (is_press(Action))
        {
            // in the road window the first Esc gives up the road being drawn, the next one goes back to the selection
            auto const &road{m_roadtool};
            auto const next{editor_road::tool_after_escape(road.tool, road.chain || road.branchroad != nullptr || road.branchjunction != nullptr, road.lifting)};
            road_cancel();
            if (road.window && ui()->mode() != nodebank_panel::TRACK)
                road_choose_tool(next);
        }
        // the first Esc drops what is going on in the track mode, the next one goes back to the selection
        if (is_press(Action) && ui()->mode() == nodebank_panel::TRACK)
        {
            if (m_tape.active)
                m_tape = {};
            else if (m_route.trace.active && route_active())
                route_trace_end(false);
            else if (m_lay.active && false == m_lay.points.empty())
                lay_escape();
            else if (m_track_style.picking)
                m_track_style.picking = false;
            else if (m_profile.picking)
                m_profile.picking = false;
            else if (track_busy())
            {
                cancel_track_tools();
                m_straights.tool = 0;
            }
            else if (m_track_tab == track_tab::signals && m_signal.picking_read)
                m_signal.picking_read = false;
            else if (m_track_tab == track_tab::signals && m_signal.armed)
                m_signal.armed = false;
            else if (m_track_tab == track_tab::path && m_track_set.size() >= 2)
                select_tracks({});
            else if (m_track_tab != track_tab::path)
                show_track_tab(track_tab::path);
            else if (selected_track() != nullptr)
            {
                m_node = nullptr;
                m_track_point = {};
                ui()->set_node(nullptr);
            }
        }
        break;

    case GLFW_KEY_TAB:
        // a switch dragged from a free end and bent: its diverging track the other way than the main one, or the same way
        if (is_press(Action) && false == anyModifier && m_switch.placing && m_switch.free && false == ImGui::GetIO().WantTextInput)
        {
            m_switch.one_sided = false == m_switch.one_sided;
            break;
        }
        // laying: the bends of straights or the line traced on the photo, for the points clicked so far and on
        if (is_press(Action) && false == anyModifier && ui()->mode() == nodebank_panel::TRACK && m_lay.active && false == ImGui::GetIO().WantTextInput)
            lay_switch_mode();
        break;

    case GLFW_KEY_BACKSPACE:
        // the switch being clicked off the view: the last point taken back
        if (m_switch_designer.open && m_switch_designer.picking)
        {
            if (is_press(Action) && false == m_switch_designer.clicks.empty())
            {
                m_switch_designer.clicks.pop_back();
                switch_designer_measure();
            }
            break;
        }
        // the download area: the last point taken back
        if (is_press(Action) && m_area_drawing.active)
        {
            if (false == m_area_drawing.points.empty())
                m_area_drawing.points.pop_back();
            break;
        }
        // area fill: remove the last outline point
        if (is_press(Action) && ui()->mode() == nodebank_panel::FILL && !m_fill_points.empty())
            m_fill_points.pop_back();
        // the line of the brush: the last point taken back
        if (is_press(Action) && brush_on_line() && false == m_brush_line.empty())
            m_brush_line.pop_back();
        if (is_press(Action) && ui()->mode() == nodebank_panel::TRACK && m_lay.active && !m_lay.points.empty())
            lay_back();
        if (is_press(Action) && m_route.trace.active && route_active() && !m_route.trace.points.empty())
        {
            m_route.trace.points.pop_back();
            route_trace_fit();
        }
        break;

    case GLFW_KEY_ENTER:
    case GLFW_KEY_KP_ENTER:
        // the download area closed, from three points on
        if (is_press(Action) && m_area_drawing.active)
        {
            if (m_area_drawing.points.size() >= 3)
                area_finish(true);
            break;
        }
        // area fill: the outline filled and put on the list, the next one can be started
        if (is_press(Action) && ui()->mode() == nodebank_panel::FILL && false == ImGui::GetIO().WantTextInput && false == m_fill_points.empty())
        {
            finish_area_fill();
            break;
        }
        if (is_press(Action) && ui()->mode() == nodebank_panel::TRACK && m_lay.active)
            lay_enter();
        // the models of the brush put along the line clicked
        if (is_press(Action) && brush_on_line() && false == m_brush_line.empty())
            brush_line_finish();
        if (is_press(Action) && m_route.trace.active && route_active())
            route_trace_end(true);
        break;

    default:
        break;
    }
}

void editor_mode::on_cursor_pos(double const Horizontal, double const Vertical)
{
    if (m_ortho_pan)
        ortho_pan_to(Horizontal, Vertical);
    // object transforms are handled by the gizmo now; here we only forward the cursor to the
    // mouse input, which rotates the camera while the right mouse button is held (panning mode)
    m_input.mouse.position(Horizontal, Vertical);
}

void editor_mode::on_mouse_button(int const Button, int const Action, int const Mods)
{
    // UI first
    if (m_userinterface->on_mouse_button(Button, Action))
    {
        m_input.mouse.button(Button, Action);
        return;
    }

    // a switch being clicked off the view for the template editor takes the left button
    if (m_switch_designer.open && m_switch_designer.picking && Button == GLFW_MOUSE_BUTTON_LEFT)
    {
        // on the terrain under the cursor, then on the level of the first point: no track or ballast in the view catches the point
        if (is_press(Action))
            switch_designer_click(m_switch_designer.clicks.empty() ? cursor_terrain(std::as_const(*this).cursor_ground().y) : cursor_level(m_switch_designer.clicks.front().y));
        m_input.mouse.button(Button, Action);
        return;
    }

    // the download area drawn on the map takes the left button while it's drawn
    if (m_area_drawing.active && Button == GLFW_MOUSE_BUTTON_LEFT)
    {
        if (is_press(Action))
            area_click(Global.shiftState);
        else
            m_area_drawing.dragged = -1;
        m_input.mouse.button(Button, Action);
        return;
    }

    // the chunk, spacing and water tools of the terrain work on a click (Shift: the other way round)
    if (terrain_clicking() && Button == GLFW_MOUSE_BUTTON_LEFT)
    {
        if (is_press(Action))
            handle_terrain_click(Global.shiftState);
        m_input.mouse.button(Button, Action);
        return;
    }

    // with a brush of the terrain the left button works the brush instead of picking nodes
    if (terrain_brush() && Button == GLFW_MOUSE_BUTTON_LEFT)
    {
        if (m_terrain_tool == terrain_tool::level && is_press(Action) && (Global.ctrlState || m_terrain_picking))
        {
            // a click which picks the target height doesn't level anything
            pick_terrain_target();
            m_terrain_picking = false;
            mouseHold = false;
            m_input.mouse.button(Button, Action);
            return;
        }
        mouseHold = is_press(Action);
        m_input.mouse.button(Button, Action);
        return;
    }

    // with the power lines the field of work the left button works their tools
    if (m_power_open && Button == GLFW_MOUSE_BUTTON_LEFT && ui()->mode() != nodebank_panel::TRACK)
    {
        if (is_press(Action))
        {
            // NOTE: the pick is resolved a few frames later, by then it's known whether the press was meant for the UI
            GfxRenderer->Pick_Node_Callback([this](scene::basic_node * /*node*/) {
                if (viewport_click())
                    power_click();
            });
        }
        m_input.mouse.button(Button, Action);
        return;
    }

    // with the road window open the left button works its tools, whichever edit mode is on but the track one
    if (m_roadtool.window && Button == GLFW_MOUSE_BUTTON_LEFT && ui()->mode() != nodebank_panel::TRACK)
    {
        // Alt+LMB on a point: its height (and the other selected ones') dragged up or down
        if (is_press(Action) && Global.altState && false == ImGui::GetIO().WantCaptureMouse && road_lift_start())
        {
            m_input.mouse.button(Button, Action);
            return;
        }
        if (false == is_press(Action) && m_roadtool.lifting)
        {
            road_lift_finish();
            m_input.mouse.button(Button, Action);
            return;
        }
        if (is_press(Action))
        {
            // NOTE: the pick is resolved a few frames later, by then it's known whether the press was meant for the UI
            GfxRenderer->Pick_Node_Callback([this](scene::basic_node * /*node*/) {
                if (viewport_click())
                    road_click();
            });
        }
        m_input.mouse.button(Button, Action);
        return;
    }

    if (Button == GLFW_MOUSE_BUTTON_LEFT && is_press(Action) && false == m_bend.picking && ui()->mode() != nodebank_panel::TRACK && (bend_drag_start(Mods) || bend_click()))
    {
        m_input.mouse.button(Button, Action);
        return;
    }

    if (m_bend.picking && Button == GLFW_MOUSE_BUTTON_LEFT && ui()->mode() != nodebank_panel::TRACK)
    {
        if (is_press(Action))
            bend_pick(Global.pCamera.Pos + GfxRenderer->Mouse_Position());
        m_input.mouse.button(Button, Action);
        return;
    }

    if (Button == GLFW_MOUSE_BUTTON_LEFT)
    {
		
        auto const mode = ui()->mode();
        auto const rotation_mode = ui()->rot_mode();
        auto const fixed_rotation_value = ui()->rot_val();

        if (is_press(Action))
        {
            mouseHold = true;
            m_brush_has_last = false; // every brush stroke starts with a placement

            // the brush puts models, it doesn't select
            if (mode == nodebank_panel::BRUSH)
            {
                brush_press();
                m_input.mouse.button(Button, Action);
                return;
            }

            // in area fill mode the left button only adds outline points, it doesn't touch the selection
            if (mode == nodebank_panel::FILL)
            {
                GfxRenderer->Pick_Node_Callback([this](scene::basic_node * /*node*/) {
                    if (viewport_click())
                        add_area_fill_point();
                });
                m_input.mouse.button(Button, Action);
                return;
            }

            if (mode == nodebank_panel::TRACK)
            {
                track_press(track_intent_at(Mods));
                m_input.mouse.button(Button, Action);
                return;
            }

            // delegate node picking behaviour depending on current panel mode.
            // NOTE: the pick is resolved a few frames later, often after the button was already released,
            // so the callback mustn't depend on the button still being held
            // Shift+LMB adds a model to the selection, or takes it out
            auto const additive{mode == nodebank_panel::MODIFY && (Mods & GLFW_MOD_SHIFT) != 0};
            GfxRenderer->Pick_Node_Callback(
                [this, mode, rotation_mode, fixed_rotation_value, additive](scene::basic_node *node) {
                    // the press turned out to be meant for the UI
                    if (!viewport_click())
                        return;

                    auto *const previous{m_node};
                    m_node = nullptr;
                    select_include(0);
                    ui()->set_node(additive ? previous : nullptr);

                    // in a scenery opened for editing selection has its limits. nodes of locked layers are off limits.
                    // nodes defined by a scenery template can't be rewritten one by one on save, so a click on one
                    // selects the include of the template as a whole
                    // a part of the catenary: the catenary tool takes what it belongs to (moved or deleted as a node it would part
                    // from the catenary which keeps it)
                    // the model of a power pole: the power lines tool takes the pole
                    if (node && mode == nodebank_panel::MODIFY && power_pick_instance(node))
                        return;
                    if (node && node->m_catenary && mode == nodebank_panel::MODIFY)
                    {
                        if (false == catenary_pick_part(node))
                            ui()->set_status(std::format("{} ({})", STR_C("A part of the catenary: it's changed with the Catenary tool"), editor_commands::key_text(editor_commands::command::area_catenary)), true);
                        return;
                    }
                    if (node && mode == nodebank_panel::MODIFY)
                    {
                        std::string reason;
                        if (node->from_template() && scene::Layers.removable(node->m_instance, &reason))
                        {
                            select_include(node->m_instance);
                            ui()->set_status(format(STR_C("Include of \"%s\" selected. Its parameters are in the inspector, Del removes it from the scenery"), scene::Layers.instance(m_instance).file->c_str()));
                            node = nullptr;
                        }
                        else if (node->from_template() || false == scene::Layers.editable(node, &reason))
                        {
                            ui()->set_status(format(STR_C("\"%s\" can't be edited: %s"), name_of(*node).c_str(), reason.c_str()), true);
                            node = nullptr;
                        }
                    }

                    // models stay within placement distance; tracks in the track workspace have no range cap
                    if (node && false == (Global.editor_tracks && dynamic_cast<TTrack *>(node) != nullptr)) {
                        double const dist = glm::distance(node->location(), glm::dvec3{Global.pCamera.Pos});
                        if (dist > static_cast<double>(kMaxPlacementDistance))
                        {
                            if (additive)
                                m_node = previous;
                            return;
                        }
                    }
                    if (mode == nodebank_panel::MODIFY)
                    {
                        if (additive)
                            m_node = previous;
                        select_node(node, additive);
                    }
                    else if (mode == nodebank_panel::COPY)
                    {
                        if (node && typeid(*node) == typeid(TAnimModel))
                        {
                            std::string as_text;
                            node->export_as_text(as_text);
                            ui()->add_node_template(as_text);
                        }

                        m_dragging = false;
                    }
                    else if (mode == nodebank_panel::ADD)
                    {
                        const std::string *src = ui()->get_active_node_template();
                        if (!src)
                            return;

                        if (src->starts_with(editor_includes::directive_mark))
                        {
                            // a scenery template rather than a single node
                            place_include(src->substr(editor_includes::directive_mark.size()), rotation_mode, fixed_rotation_value);
                            return;
                        }

                        std::string name = "editor_";
                        std::string notice;
                        auto const location{insert_point(notice)};
                        TAnimModel *cloned = simulation::State.create_model(*src, name, location);
                        if (!cloned)
                            return;
                        // with no ground under the cursor the model went where the user may not look for it
                        ui()->set_notice(notice);

                        std::string new_name = "editor_" + cloned->uuid.to_string();
                        cloned->m_name = new_name;
                        apply_rotation_for_new_node(cloned, rotation_mode, fixed_rotation_value);

                        // record addition for undo (after rotation, so a redo recreates the same thing)
                        std::string as_text;
                        cloned->export_as_text(as_text);
                        push_snapshot(cloned, EditorSnapshot::Action::Add, as_text);

                        m_node = cloned;
                        ui()->set_node(m_node);
                    }
                });

            m_dragging = true;
            m_takesnapshot = true;
        }
        else
        {
            if (is_release(Action))
            {
                mouseHold = false;
                finish_track_box();
                point_drag_finish();
                m_handle_drag = {};
                sweep_release();
                if (m_straights.tool_mouse)
                    finish_straight_gesture();
                if (m_extend.active)
                    finish_extend();
                if (m_switch.placing)
                {
                    // a press let go with no drag places no switch: the track it took is only selected, the ground with no track there
                    // selects nothing
                    auto const &io{ImGui::GetIO()};
                    if (glm::length(glm::vec2{io.MousePos.x, io.MousePos.y} - m_switch.pressed_at) <= 10.0f)
                    {
                        m_switch.placing = false;
                        if (m_switch.free)
                        {
                            m_switch.free = false;
                            track_click_select(nullptr);
                        }
                    }
                    else
                        finish_switch_placement();
                }
                if (m_turntable.placing)
                    turntable_finish_placement();
                if (m_signal.placing || m_signal.moving)
                    signal_release();
                if (m_switch.slide.active)
                    switch_slide_finish();
                if (catenary_dragging())
                    catenary_release();
            }

            m_dragging = false;
        }
    }
    else if (Button == GLFW_MOUSE_BUTTON_RIGHT)
    {
        // Ctrl+RMB: the menu at the cursor, for the model under it or the selection; RMB alone turns the camera
        if ((Mods & GLFW_MOD_CONTROL) != 0 && ui()->mode() != nodebank_panel::TRACK)
        {
            if (is_press(Action))
            {
                m_contextpoint = cursor_ground();
                GfxRenderer->Pick_Node_Callback([this](scene::basic_node *node) {
                    if (!viewport_click())
                        return;
                    auto const selection{selected_nodes()};
                    if (node != nullptr && false == node->from_template() && scene::Layers.editable(node) && std::find(selection.begin(), selection.end(), node) == selection.end())
                        select_node(node, false);
                    m_contextopen = true;
                });
            }
            return;
        }
        if (ui()->mode() == nodebank_panel::TRACK)
        {
            if (is_press(Action))
                track_context_press();
            else if (is_release(Action))
                track_context_release();
        }
        // game-engine style look: hide & grab the cursor while flying, restore it on release
        Application.set_cursor(is_press(Action) ? GLFW_CURSOR_DISABLED : GLFW_CURSOR_NORMAL);
    }
    else if (Button == GLFW_MOUSE_BUTTON_MIDDLE)
    {
        if (is_press(Action))
        {
            m_ortho_pan = true;
            m_ortho_pan_cursor = m_input.mouse.position();
            m_focus_active = false;
            Camera.Velocity = {};
            // in the perspective view the ground under the cursor goes along with it: metres of it to a pixel there, as far as it is
            m_pan_metres = 0.0;
            if (false == Global.EditorOrtho)
            {
                auto const &io{ImGui::GetIO()};
                auto const distance{glm::length(GfxRenderer->Mouse_Position())};
                if (GfxRenderer->Mouse_Hit() && io.DisplaySize.y > 0.0f && distance > 0.5 && distance < 20000.0)
                    m_pan_metres = 2.0 * distance * std::tan(glm::radians(Global.FieldOfView / Global.ZoomFactor) * 0.5) / static_cast<double>(io.DisplaySize.y);
                else
                    m_ortho_pan = false; // nothing under the cursor to hold
            }
        }
        else if (is_release(Action))
            ortho_pan_stop();
    }

    m_input.mouse.button(Button, Action);
}

// the farthest a model is placed from the camera: a row of the fields of the history of the changes and of the settings of the editor
void editor_mode::render_placement_distance(bool const Fields)
{
    if (Fields)
        field_row("Max placement distance");
    float dist = kMaxPlacementDistance;
    if (ImGui::InputFloat(Fields ? "##maxplacement" : STR_C("Max placement distance"), &dist, 0.0f, 0.0f, "%.0f"))
    {
        kMaxPlacementDistance = std::max(0.0f, dist);
    }
    item_tooltip("How far from the camera, in metres, the models are inserted and picked in the view");
}

void editor_mode::render_change_history(){


    ImGui::Begin((std::string(STR_C("Change History")) + "###editorhistory").c_str(), &m_change_history);
    int maxsize = m_max_history_size;
    // the names on the left, the fields on the right, as in the inspector of the tracks
    auto const fields{begin_fields("##historyfields", 0.45f)};
    if (fields)
        field_row("Max history size");
    if (ImGui::InputInt("##maxhistory", &maxsize))
    {
        m_max_history_size = std::max(1, maxsize);
        if ((int)m_history.size() > m_max_history_size && m_max_history_size >= 0)
        {
            auto remove_count = (int)m_history.size() - m_max_history_size;
            m_history.erase(m_history.begin(), m_history.begin() + remove_count);
            ++m_history_changes;
            // adjust selected index
            if (m_selected_history_idx >= (int)m_history.size())
                m_selected_history_idx = (int)m_history.size() - 1;
        }
        
    }  

    render_placement_distance(fields);
    if (fields)
        ImGui::EndTable();

    ImGui::Separator();

    ImGui::Text(STR_C("History (newest at end): %zu entries"), m_history.size());
    ImGui::BeginChild("history_list", ImVec2(400, 200), true);
    for (int i = 0; i < (int)m_history.size(); ++i)
    {
        auto &s = m_history[i];
        char buf[256];
        std::snprintf(buf, sizeof(buf), "%3d: %s %s pos=(%.1f,%.1f,%.1f)", i,
                        s.action == EditorSnapshot::Action::Add ? "ADD" :
                        s.action == EditorSnapshot::Action::Delete ? "DEL" :
                        s.action == EditorSnapshot::Action::Move ? "MOV" :
                        s.action == EditorSnapshot::Action::Rotate ? "ROT" :
                        s.action == EditorSnapshot::Action::Scale ? "SCA" :
                        s.action == EditorSnapshot::Action::TrackEdit ? "TRK" :
                        s.action == EditorSnapshot::Action::RoadEdit ? "ROAD" :
                        s.action == EditorSnapshot::Action::Array ? "ARR" :
                        s.action == EditorSnapshot::Action::Terrain ? "TER" :
                        s.action == EditorSnapshot::Action::Kilometrage ? "KM" : "OTH",
                        s.node_name.empty() ? STR_C("(no name)") : s.node_name.c_str(),
                        s.position.x, s.position.y, s.position.z);

        if (ImGui::Selectable(buf, m_selected_history_idx == i))
            m_selected_history_idx = i;
    }
    ImGui::EndChild();

    ImGui::Separator();
    if (ImGui::Button(STR_C("Clear History")))
    {
        m_history.clear();
        g_redo.clear();
        m_selected_history_idx = -1;
    }
    ImGui::SameLine();
   
    ImGui::SameLine();
    if (ImGui::Button(STR_C("Undo back to the selected")))
    {
        if (m_selected_history_idx >= 0 && m_selected_history_idx < (int)m_history.size())
        {
            int target = m_selected_history_idx;
            int undoCount = (int)m_history.size() - 1 - target;
            for (int k = 0; k < undoCount; ++k)
                undo_last();
            m_selected_history_idx = -1;
        }
    }      

    ImGui::End();
}


void editor_mode::on_event_poll()
{
    m_selftest.input.deliver();
    // game-engine style camera: WSAD/EQ only fly the camera while the right mouse button is held.
    // when it's released the keyboard is free for gizmo shortcuts, and we flush a zero-movement
    // command once so the camera doesn't keep coasting on the last velocity it was given.
    bool const flying = m_input.mouse.button(GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS;
    if (flying)
    {
        // riding along the track the camera only looks around, the keys drive the ride
        if (false == m_ride.active())
            m_input.poll();
        first_step_done(first_step::look);
    }
    else if (m_camera_flying)
    {
        m_camera_relay.post(user_command::movehorizontal, 0.0, 0.0, GLFW_PRESS, 0);
        m_camera_relay.post(user_command::movevertical, 0.0, 0.0, GLFW_PRESS, 0);
    }
    m_camera_flying = flying;
}

bool editor_mode::is_command_processor() const
{
    return false;
}

bool editor_mode::focus_active()
{
    return m_focus_active;
}

void editor_mode::set_focus_active(bool isActive)
{
    m_focus_active = isActive;
}

void editor_mode::starter_trainset(std::vector<std::string> &Trailing)
{
    static std::regex const trainset{R"((^|\n)[ \t]*trainset[ \t])", std::regex::icase};
    for (std::size_t handle = 1; handle <= scene::Layers.size(); ++handle)
    {
        auto const &layer{scene::Layers.layer(static_cast<scene::layer_handle>(handle))};
        if (layer.created)
            continue;
        // the file as it's named on the disk, as node_layers::path() reads it
        std::ifstream input{FileOnDisk(Global.asCurrentSceneryPath + layer.name), std::ios_base::binary};
        std::string const content{std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>()};
        if (std::regex_search(content, trainset))
            return;
    }
    std::error_code error;
    if (false == std::filesystem::exists("dynamic/pkp/wmb10_v1/wmb10.mmd", error))
        return;
    for (auto const *track : simulation::Paths.sequence())
    {
        if (track == nullptr || track->m_editorremoved || track->eType != tt_Normal || (track->iCategoryFlag & 1) == 0 || track->name().empty() || track->m_paths.empty())
            continue;
        auto const length{geometry::bezier{track->m_paths.front()}.plan_length()};
        if (length < 15.0)
            continue;
        Trailing.push_back("trainset none " + track->name() + " " + to_string(std::min(length, 0.5 * length + 5.0), 2) + " 0");
        Trailing.push_back("node -1 0 wmb10-6457 dynamic pkp/wmb10_v1 wmb10-6457 wmb10 0 headdriver 0 0 enddynamic");
        Trailing.push_back("endtrainset");
        WriteLog("Editor: the scenery has no trainset, a WMB10 is put on " + track->name() + " to drive");
        return;
    }
}

void editor_mode::render_top_tracks_choice(bool const Combo)
{
    static char const *const labels[]{"Whole", "Without ballast", "Rails only"};
    static char const *const tooltips[]{"The tracks as in the 3D view", "The rails and the sleepers, the ground under them shows", "The rails alone, without the sleepers and the timbers of the switches, as on a plan"};
    auto chosen{std::clamp(Global.EditorOrthoTracks, 0, 2)};
    auto const pick = [&](int const Choice) {
        Global.EditorOrthoTracks = Choice;
        EditorSettings.top_tracks(Choice);
        EditorSettings.save();
    };
    if (false == Combo)
    {
        for (int choice = 0; choice < 3; ++choice)
        {
            if (ImGui::MenuItem(STR_C(labels[choice]), nullptr, chosen == choice))
                pick(choice);
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("%s", STR_C(tooltips[choice]));
        }
        return;
    }
    ImGui::SetNextItemWidth(130.0f);
    if (ImGui::BeginCombo(STR_C("Tracks"), STR_C(labels[chosen])))
    {
        for (int choice = 0; choice < 3; ++choice)
        {
            if (ImGui::Selectable(STR_C(labels[choice]), chosen == choice))
                pick(choice);
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("%s", STR_C(tooltips[choice]));
        }
        ImGui::EndCombo();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", STR_C("How the top view draws the tracks"));
    if (chosen < 2)
        return;
    ImGui::SameLine();
    auto colour{ImGui::ColorConvertU32ToFloat4(EditorSettings.top_rails())};
    if (ImGui::ColorEdit3("##toprails", &colour.x, ImGuiColorEditFlags_NoInputs | ImGuiColorEditFlags_NoLabel))
    {
        EditorSettings.top_rails(ImGui::ColorConvertFloat4ToU32(ImVec4(colour.x, colour.y, colour.z, 1.0f)));
        EditorSettings.save();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", STR_C("The colour of the rails, to stand out on the imagery and the map"));
}

void editor_mode::apply_camera_settings()
{
    auto const &camera{EditorSettings.camera()};
    Global.EditorCameraSpeed = camera.speed;
    Global.EditorCameraFast = camera.fast;
    Global.EditorCameraZoomed = camera.zoomed;
}

void editor_mode::render_camera_settings(bool const Window)
{
    auto &camera{EditorSettings.camera()};
    auto changed{false};
    auto release{false};
    // in the settings of the editor the names on the left, the sliders on the right; in the menu as a menu has them
    auto const fields{Window && begin_fields("##camerafields", 0.45f)};
    if (false == fields)
        ImGui::PushItemWidth(180.0f * Global.ui_scale);
    auto speed{static_cast<float>(camera.speed)};
    if (fields)
        field_row("Speed of the camera");
    if (ImGui::SliderFloat(fields ? "##cameraspeed" : STR_C("Speed of the camera"), &speed, 0.05f, 10.0f, "x %.2f", ImGuiSliderFlags_Logarithmic))
    {
        camera.speed = speed;
        changed = true;
    }
    release |= ImGui::IsItemDeactivatedAfterEdit();
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", STR_C("How fast the arrows or WSAD move the camera, Shift a bit faster; 1 as it was"));
    auto fast{static_cast<float>(camera.fast)};
    if (fields)
        field_row("Ctrl speeds it up");
    if (ImGui::SliderFloat(fields ? "##camerafast" : STR_C("Ctrl speeds it up"), &fast, 1.0f, 30.0f, "x %.1f", ImGuiSliderFlags_Logarithmic))
    {
        camera.fast = fast;
        changed = true;
    }
    release |= ImGui::IsItemDeactivatedAfterEdit();
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", STR_C("How many times faster the camera goes with Ctrl held, Ctrl+Shift too; 30 as it was"));
    if (fields)
        ImGui::EndTable();
    else
        ImGui::PopItemWidth();
    if (ImGui::Checkbox(STR_C("In the top view as fast as the view is zoomed"), &camera.zoomed))
        changed = release = true;
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", STR_C("Zoomed in the map moves slowly, zoomed out fast: across the screen at the same pace whatever the zoom"));
    auto reset{false};
    if (Window)
        reset = ImGui::Button(STR_C("As it was"));
    else
    {
        ImGui::Separator();
        reset = ImGui::MenuItem(STR_C("As it was"));
    }
    if (reset)
    {
        camera = {};
        changed = release = true;
    }
    if (changed)
        apply_camera_settings();
    if (release)
        EditorSettings.save();
}

void editor_mode::orthophoto_hurry()
{
    if (false == m_orthophoto.enabled())
        choose_orthophoto(true);
    // what the camera sees of the ground: rays through a grid over the screen to the level of the ground under the camera, or as far
    // as the reach of the orthophoto along it where they don't come down to it (the sky)
    ImGuiIO const &io = ImGui::GetIO();
    if (io.DisplaySize.x <= 0.0f || io.DisplaySize.y <= 0.0f)
        return;
    auto const inverse = glm::inverse(editor_mode::projection_matrix(io.DisplaySize.x / io.DisplaySize.y) * GfxRenderer->Camera_View_Matrix());
    auto const camera{GfxRenderer->Camera_Position()};
    // the level of the ground under the camera: the terrain, else the scenery; with neither the rays go as far as the reach
    std::optional<double> level;
    // only a level below the camera: one above it (in a tunnel, or flown under the terrain) would put the hits behind it
    if (double ground{0.0}; m_streamer.active() && m_streamer.height_at(camera.x, camera.z, ground) && ground < camera.y)
        level = ground;
    else if (std::vector<char> found; Global.EditorOrtho == false)
    {
        auto const heights{ground_heights({camera}, true, &found)};
        if (false == found.empty() && found.front() != 0 && heights.front() < camera.y)
            level = heights.front();
    }
    double constexpr reach{2500.0};
    glm::dvec2 low{camera.x, camera.z};
    glm::dvec2 high{camera.x, camera.z};
    for (int j = 0; j <= 6; ++j)
        for (int i = 0; i <= 6; ++i)
        {
            glm::vec2 const ndc{static_cast<float>(i) / 3.0f - 1.0f, static_cast<float>(j) / 3.0f - 1.0f};
            auto const point = [&inverse, &ndc](float const Depth) {
                auto const clip = inverse * glm::vec4(ndc, Depth, 1.0f);
                return glm::dvec3{glm::vec3{clip} / clip.w};
            };
            if (Global.EditorOrtho)
            {
                // the view straight down: the corners of the screen are where it reaches on the ground
                auto const corner{camera + point(0.0f)}; // the view matrix is camera-relative
                low = glm::min(low, glm::dvec2{corner.x, corner.z});
                high = glm::max(high, glm::dvec2{corner.x, corner.z});
                continue;
            }
            auto direction = point(0.5f) - point(0.0f);
            if (glm::length(direction) < 1e-9)
                continue;
            direction = glm::normalize(direction);
            glm::dvec2 flat{direction.x, direction.z};
            auto distance{reach};
            if (level && direction.y < -1e-6)
                distance = std::min(reach, (camera.y - *level) / -direction.y * glm::length(flat));
            if (glm::length(flat) < 1e-6)
                continue;
            flat = glm::normalize(flat) * distance;
            glm::dvec2 const hit{camera.x + flat.x, camera.z + flat.y};
            low = glm::min(low, hit);
            high = glm::max(high, hit);
        }
    auto const count{m_orthophoto.hurry(low, high, camera)};
    ui()->set_status(count > 0 ? format(STR_C("Orthophoto: %zu tiles of the view downloaded first (Ctrl+~)"), count)
                               : std::string{STR("Orthophoto: the view is all shown already (Ctrl+~)")});
}
