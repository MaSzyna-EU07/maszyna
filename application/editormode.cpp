/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/common/debugwindows.h"
#include "world/TrackPoint.h"
#include "world/TrackSleepers.h"
#include <algorithm>
#include <filesystem>
#include <format>
#include <iterator>
#include <regex>
#include <string_view>
#include <optional>
#include <ranges>
#include <span>
#include "application/editormode.h"
#include "vehicle/DynObj.h"
#include "vehicle/Train.h"
#include "application/editormodeshared.h"
#include "application/editorgestures.h"
#include "application/editorshortcuts.h"
#include "scene/scenenodegroups.h"
#include "application/editoruilayer.h"
#include "physics/vehicle.h"
#include "application/editordirectcache.h"
#include "application/editorhistorynodes.h"
#include "application/editorprojection.h"

#include "application/application.h"
#include "editor/editorGeoreference.hpp"
#include "editor/editorPhotoRules.hpp"
#include "editor/editorRecords.hpp"
#include "environment/georeference.h"
#include "editor/editorKilometrage.hpp"
#include "editor/editorSettings.hpp"
#include "editor/editorForeign.hpp"
#include "editor/editorModelSets.hpp"
#include "editor/editorTrackPresets.hpp"
#include "editor/editorIncludeInfo.hpp"
#include "editor/editorGroundMesh.hpp"
#include "editor/editorFormat.hpp"
#include "editor/editorCatenaryFile.hpp"
#include "editor/editorAlignmentStore.hpp"
#include "editor/editorSwitchStore.hpp"
#include "editor/sceneryJournal.hpp"
#include "world/catenary_scene.h"
#include "world/worldsourceeditor.h"
#include "editor/editorGeometry.hpp"
#include "editor/editorIcons.hpp"
#include "utilities/translation.h"
#include "utilities/Globals.h"
#include "utilities/glmHelpers.h"
#include "simulation/simulation.h"
#include "simulation/scenerychunks.h"
#include "simulation/simulationtime.h"
#include "simulation/simulationenvironment.h"
#include "widgets/weatherpanel.h"
#include "simulation/blackboxrecorder.h"
#include "utilities/Timer.h"
#include "Console/Console.h"
#include "rendering/renderer.h"
#include "model/AnimModel.h"
#include "model/Model3d.h"
#include "model/MdlMngr.h"
#include "model/defaultskin.h"
#include "model/t3dedit.h"
#include "world/Track.h"
#include "world/worldgeometry.h"
#include "vehicle/cameraviews.h"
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
#include "application/uidescription.h"
#include "application/editorcommandmenu.h"
#include "utilities/crashdump.h"
#include <glm/gtc/type_ptr.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <vector>

#ifndef _WIN32
#include <spawn.h>
#include <unistd.h>
extern char **environ;
#endif

// Static member initialization
TCamera editor_mode::Camera;
bool editor_mode::m_focus_active = false;
bool editor_mode::m_change_history = false;
bool editor_mode::m_settings_open = false;

namespace
{
    using vec3 = glm::vec3;
    using dvec2 = glm::dvec2;

    // the steps of a frame of the editor timed: a frame whose update takes longer than kSlow tells in the log which of them took
    // the time, at most twice a second
    class frame_steps
    {
      public:
        frame_steps() = default;
        frame_steps(frame_steps const &) = delete;
        frame_steps &operator=(frame_steps const &) = delete;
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
            // a destructor must not throw: a log line lost to bad_alloc is better than std::terminate
            try
            {
                auto text{std::format("Editor: slow frame, update {} ms:", static_cast<int>(total))};
                for (auto const &[name, time] : m_steps)
                    if (time >= 3.0)
                        text += std::format(" {} {}", name, static_cast<int>(time));
                WriteLog(text, logtype::generic);
            }
            catch (...)
            {
                // nothing to do about it: the line is lost, the destructor ends quietly
            }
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
        double const ux = b.x - a.x;
        double const uz = b.z - a.z;
        double const vx = c.x - a.x;
        double const vz = c.z - a.z;
        double const wx = Px - a.x;
        double const wz = Pz - a.z;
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

    // appends the triangles of the mesh of a submodel, in world space, to Out
    void gather_mesh_triangles(TSubModel const &Submodel, glm::dmat4 const &Matrix, std::vector<world_triangle> &Out)
    {
        auto const handle = Submodel.m_geometry.handle;
        if (handle.bank == 0 && handle.chunk == 0)
            return;
        auto const &verts = GfxRenderer->Vertices(handle);
        auto const &indices = GfxRenderer->Indices(handle);
        auto const to_world = [&Matrix](gfx::basic_vertex const &v) {
            return glm::dvec3(Matrix * glm::dvec4(glm::dvec3(v.position), 1.0));
        };
        if (false == indices.empty())
        {
            for (std::size_t i = 0; i + 2 < indices.size(); i += 3)
            {
                world_triangle const triangle{to_world(verts[indices[i]]), to_world(verts[indices[i + 1]]), to_world(verts[indices[i + 2]])};
                Out.push_back(triangle);
            }
        }
        else
        {
            for (std::size_t i = 0; i + 2 < verts.size(); i += 3)
            {
                world_triangle const triangle{to_world(verts[i]), to_world(verts[i + 1]), to_world(verts[i + 2])};
                Out.push_back(triangle);
            }
        }
    }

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
                gather_mesh_triangles(*sub, mlocal, Out);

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
    // the meshes of the ground kept for the next questions
    struct ground_mesh_store
    {
        std::unordered_map<std::uint64_t, ground_record> shapes; // by the geometry of the shape
        std::unordered_map<TAnimModel const *, ground_record> models;
        std::uint64_t question{0};
        std::size_t held{0}; // triangles in the meshes
    };
    ground_mesh_store &ground_meshes()
    {
        static ground_mesh_store store;
        return store;
    }
    std::size_t constexpr ground_limit = 8000000; // triangles kept; some 400 MB with the grids
    std::size_t constexpr ground_small = 256; // triangles; anything smaller is quicker to go through than to look up

    // lets go of the meshes left alone the longest, once there's too much of them
    void trim_ground_meshes()
    {
        if (ground_meshes().held <= ground_limit)
            return;
        std::vector<std::uint64_t> ages;
        for (auto const &[key, record] : ground_meshes().shapes)
            ages.emplace_back(record.used);
        for (auto const &[key, record] : ground_meshes().models)
            ages.emplace_back(record.used);
        std::ranges::sort(ages);
        // the older half goes, except for what the current question needed
        auto const threshold = std::min(ages[ages.size() / 2], ground_meshes().question - 1);
        for (auto record = ground_meshes().shapes.begin(); record != ground_meshes().shapes.end();)
        {
            if (record->second.used <= threshold)
            {
                ground_meshes().held -= record->second.mesh.size();
                record = ground_meshes().shapes.erase(record);
            }
            else
                ++record;
        }
        for (auto record = ground_meshes().models.begin(); record != ground_meshes().models.end();)
        {
            if (record->second.used <= threshold)
            {
                ground_meshes().held -= record->second.mesh.size();
                record = ground_meshes().models.erase(record);
            }
            else
                ++record;
        }
    }

    // forgets the meshes of the shapes, whose geometry can be changed in place (terrain being sculpted)
    void forget_ground_shapes()
    {
        for (auto const &[key, record] : ground_meshes().shapes)
            ground_meshes().held -= record.mesh.size();
        ground_meshes().shapes.clear();
    }

    // the shape has a bounding area, which lies out of the XZ rectangle
    bool lies_beyond(scene::bounding_area const &Area, glm::dvec2 const &Min, glm::dvec2 const &Max)
    {
        if (Area.radius < 0.0f)
            return false;
        double const r = Area.radius;
        return Area.center.x + r < Min.x || Area.center.x - r > Max.x || Area.center.z + r < Min.y || Area.center.z - r > Max.y;
    }

    // the triangles of the geometry, as they are in it
    std::vector<ground_mesh::triangle> geometry_triangles(gfx::vertex_array const &verts, gfx::index_array const &indices, std::size_t const Count)
    {
        std::vector<ground_mesh::triangle> triangles;
        triangles.reserve(Count);
        if (false == indices.empty())
        {
            for (std::size_t i = 0; i + 2 < indices.size(); i += 3)
            {
                ground_mesh::triangle const triangle{verts[indices[i]].position, verts[indices[i + 1]].position, verts[indices[i + 2]].position};
                triangles.push_back(triangle);
            }
        }
        else
        {
            for (std::size_t i = 0; i + 2 < verts.size(); i += 3)
            {
                ground_mesh::triangle const triangle{verts[i].position, verts[i + 1].position, verts[i + 2].position};
                triangles.push_back(triangle);
            }
        }
        return triangles;
    }

    // a large shape is sorted once, and asked for what's in the rectangle from then on
    void collect_large_shape(scene::shape_node::shapenode_data const &data, gfx::vertex_array const &verts, gfx::index_array const &indices, std::size_t const Count, glm::dvec2 const &Min, glm::dvec2 const &Max, std::vector<world_triangle> &Out)
    {
        auto &record = ground_meshes().shapes[(static_cast<std::uint64_t>(data.geometry.bank) << 32) | data.geometry.chunk];
        if (record.mesh.size() == 0 || record.vertices != verts.size() || record.indices != indices.size() || record.origin != data.origin)
        {
            auto triangles{geometry_triangles(verts, indices, Count)};
            ground_meshes().held -= record.mesh.size();
            record.mesh.assign(std::move(triangles), data.origin);
            ground_meshes().held += record.mesh.size();
            record.vertices = verts.size();
            record.indices = indices.size();
            record.origin = data.origin;
        }
        record.used = ground_meshes().question;
        record.mesh.collect(Min, Max, Out);
    }

    // appends triangles of a shape node which overlap specified XZ rectangle
    void gather_shape_triangles(scene::shape_node const &Shape, glm::dvec2 const &Min, glm::dvec2 const &Max, std::vector<world_triangle> &Out, bool const Skiproads = false)
    {
        auto const &data = Shape.data();
        if (editor_orthophoto::owns(data.geometry))
            return; // the orthophoto laid over the ground isn't ground itself
        if (Skiproads && owned_shapes::owns(data.geometry))
            return; // neither are the roads, for the ones which ask where to put a road
        if (lies_beyond(data.area, Min, Max))
            return;

        auto const add = [&Min, &Max, &Out](glm::dvec3 const &a, glm::dvec3 const &b, glm::dvec3 const &c) {
            if (std::max({a.x, b.x, c.x}) < Min.x || std::min({a.x, b.x, c.x}) > Max.x || std::max({a.z, b.z, c.z}) < Min.y || std::min({a.z, b.z, c.z}) > Max.y)
                return;
            world_triangle const triangle{a, b, c};
            Out.push_back(triangle);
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
        if (auto const count = (indices.empty() ? verts.size() : indices.size()) / 3; count >= ground_small)
        {
            collect_large_shape(data, verts, indices, count, Min, Max, Out);
            return;
        }
        auto const to_world = [&data](gfx::basic_vertex const &v) { return data.origin + glm::dvec3(v.position); };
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

    // appends the triangles of a model instance which overlap the XZ rectangle
    void gather_model_triangles(TAnimModel &Instance, glm::dvec2 const &Min, glm::dvec2 const &Max, std::vector<world_triangle> &Out)
    {
        // going through the triangles of a model which doesn't reach the rectangle is all cost and no gain
        if (double const reach = Instance.radius(); Instance.location().x + reach < Min.x || Instance.location().x - reach > Max.x || Instance.location().z + reach < Min.y || Instance.location().z - reach > Max.y)
            return;
        // the model is gone through once, and asked for what's in the rectangle from then on, for as long as it stays put
        auto const matrix = instance_matrix(Instance);
        auto &record = ground_meshes().models[&Instance];
        if (record.model != Instance.Model() || record.matrix != matrix)
        {
            std::vector<world_triangle> modeltriangles;
            gather_submodel_triangles(Instance.Model()->Root, matrix, modeltriangles);
            glm::dvec3 const origin = Instance.location();
            std::vector<ground_mesh::triangle> triangles;
            triangles.reserve(modeltriangles.size());
            for (auto const &t : modeltriangles)
            {
                ground_mesh::triangle const triangle{glm::vec3(t[0] - origin), glm::vec3(t[1] - origin), glm::vec3(t[2] - origin)};
                triangles.push_back(triangle);
            }
            ground_meshes().held -= record.mesh.size();
            record.mesh.assign(std::move(triangles), origin);
            ground_meshes().held += record.mesh.size();
            // a model which isn't loaded yet has nothing to show for itself, and is looked at again the next time
            record.model = (record.mesh.size() > 0 ? Instance.Model() : nullptr);
            record.matrix = matrix;
        }
        record.used = ground_meshes().question;
        record.mesh.collect(Min, Max, Out);
    }

    // those of the shapes of a cell, and of its models at least ModelRadius large if ModelsAsGround
    void gather_cell_triangles(scene::basic_cell const &cell, glm::dvec2 const &Min, glm::dvec2 const &Max, bool const ModelsAsGround, float const ModelRadius, std::vector<world_triangle> &Out)
    {
        if (double const r = cell.m_area.radius; cell.m_area.center.x + r < Min.x || cell.m_area.center.x - r > Max.x || cell.m_area.center.z + r < Min.y || cell.m_area.center.z - r > Max.y)
            return;
        for (auto const &shape : cell.m_shapesopaque)
            gather_shape_triangles(shape, Min, Max, Out);
        if (false == ModelsAsGround)
            return;
        for (auto *instance : cell.m_instancesopaque)
            if (instance != nullptr && instance->Model() != nullptr && false == (instance->radius() < ModelRadius))
                gather_model_triangles(*instance, Min, Max, Out);
    }

    // ground triangles overlapping an XZ rectangle (Min/Max are x,z). shapes hold the (legacy) terrain,
    // model instances at least ModelRadius large (if ModelsAsGround) the terrain tiles
    // Heightmap: the heightmap terrain is given as triangles too (for the ones which can ask the terrain for heights, it's a waste)
    void gather_ground_triangles(glm::dvec2 const &Min, glm::dvec2 const &Max, bool const ModelsAsGround, float const ModelRadius, std::vector<world_triangle> &Out, bool const Skiproads = false,
                                 bool const Heightmap = true)
    {
        auto const started = std::chrono::steady_clock::now();
        ++ground_meshes().question;
        glm::dvec2 const center = (Min + Max) * 0.5;
        auto const radius = static_cast<float>(glm::length(Max - Min) * 0.5);
        auto const sections = simulation::Region->sections(glm::dvec3(center.x, 0.0, center.y), radius); // copy, the result is a scratchpad
        for (auto const *section : sections)
        {
            for (auto const &shape : section->m_shapes)
                gather_shape_triangles(shape, Min, Max, Out, Skiproads);
            for (auto const &cell : section->m_cells)
                gather_cell_triangles(cell, Min, Max, ModelsAsGround, ModelRadius, Out);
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
            WriteLog(std::format("editor: gathering the ground took {} ms, for {} triangles; {} are kept for the next time", static_cast<int>(elapsed), Out.size(), ground_meshes().held));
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
    // the tiles of the ground gathered so far
    struct ground_tile_store
    {
        std::map<std::pair<int, int>, ground_tile> tiles;
        int frame{-1}; // frame the last tile was gathered in without being told to
    };
    ground_tile_store &tiles_of_ground()
    {
        static ground_tile_store store;
        return store;
    }

    // scenery file name without path and extension
    std::string scenery_stem()
    {
        std::string scenery = Global.SceneryFile;
        if (auto const slash = scenery.find_last_of("/\\"); slash != std::string::npos)
            scenery = scenery.substr(slash + 1);
        if (auto const dot = scenery.find_last_of('.'); dot != std::string::npos)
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
	m_minimap.underlay(&m_map_underlay_link);
	ui()->set_fill_options([this]() { render_area_fill(); });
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
	// the models have no tool options of their own: the model, its parts and their settings are all in the inspector
	ui()->set_workspace_options(editor_ui::workspace::models, {}, [this]() {
		if (render_model_view())
			ui()->model_panel().render_selection();
	});
	ui()->set_workspace_bank(editor_ui::workspace::models, [this]() { ui()->model_panel().render_bank(); }, STR("Model"));
	ui()->set_edit_model([this]() { choose_work_area(work_area::models); });
	ui()->model_panel().place_model = [this](std::string const &File) { place_model_file(File); };
	ui()->model_panel().enter_cab = [this](TDynamicObject &Vehicle) { return enter_cab(Vehicle); };
	ui()->model_panel().take_cab = [this](TDynamicObject &Vehicle, int const Index) { return takeCab(Vehicle, Index); };
	ui()->model_panel().cab_light_key = [this](int const Light) {
		if (false == cabKeys.has_value())
		{
			cabKeys.emplace();
			cabKeys->init();
		}
		return cabKeys->binding_hint(TTrain::CabLightCommand(static_cast<TTrain::cab_light>(Light)));
	};
	ui()->model_panel().set_default_lamps = [this](TAnimModel &Model, std::vector<float> const &Before) { return setDefaultLamps(Model, Before); };
	ui()->model_panel().place_vehicle = [this]() {
		// the Trainset tool of the tracks: a click on a track, the vehicle picked, Place
		choose_work_area(work_area::tracks);
		show_track_tab(track_tab::lineside);
		m_vehicle.tab().expand = true;
		ui()->set_status(STR("Click a track, pick the vehicle and Place it; F7 goes back to the models"));
	};
	// a node picked in the scene window is selected as if clicked in the view; a double click flies the camera to it
	ui()->set_scene_select([this](scene::basic_node *Node, bool const Focus) {
		if (Focus)
			start_focus(Node);
		if (power_pick_instance(Node))
			return;
		if (std::string reason; Node->from_template() || false == scene::Layers.editable(Node, &reason))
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
	ui()->set_drive_action([this]() { drive_nearest_vehicle(); });
	ui()->set_export_scn_action([]() { return nullptr != dynamic_cast<world_source_editor::MapStore const *>(scene::Layers.Store()); }, [this]() { exportScn(); });
	ui()->set_new_scenery([this]() { m_newscenery_asked = true; });
	ui()->set_open_scenery([this]() { ask_open_scenery(); });
	ui()->OnModelChange([this](TAnimModel &Model, std::string_view const Name) {
		push_snapshot(&Model, EditorSnapshot::Action::Properties);
		m_history.back().node_name = Name;
	});
	ui()->set_memcell_focus([this](scene::basic_node *Node) { start_focus(Node); });
	ui()->set_model_focus([this](glm::dvec3 const &Point, double const Radius) { focus_sphere(Point, Radius); });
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
		render_treegenx_menu();
		render_help_menu();
	});
	m_roadtool.settings.normalize();
	road_select(nullptr);
	ground_sources(m_orthophoto);
	ui()->set_base_layers([this]() { render_base_layers(); });
	ui()->set_status_extra([this]() { return orthophoto_failed_tiles() > 0; }, [this]() { render_orthophoto_status(); });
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

namespace
{

// the tile of the ground at the key, gathered now when it is due: told to wait the caller gets every tile it needs, otherwise what's
// there, with one tile gathered each frame
ground_tile &ground_tile_at(std::pair<int, int> const &key, bool const Fresh, double const now, int const frame)
{
    auto &tile = tiles_of_ground().tiles[key];
    bool const missing = (tile.grid == nullptr);
    if (bool const stale = missing || now < tile.gathered || now - tile.gathered > ground_tile_lifetime; stale && (Fresh ? missing : tiles_of_ground().frame != frame))
    {
        glm::dvec2 const tilemin{key.first * ground_tile_size, key.second * ground_tile_size};
        glm::dvec2 const tilemax{tilemin + glm::dvec2{ground_tile_size}};
        std::vector<world_triangle> triangles;
        // the same ground as the area fill uses, terrain tile models included
        gather_ground_triangles(tilemin, tilemax, true, 50.0f, triangles, true);
        tile.grid = std::make_unique<triangle_grid>(std::move(triangles), tilemin, tilemax);
        tile.gathered = now;
        if (false == Fresh)
            tiles_of_ground().frame = frame;
    }
    tile.used = frame;
    return tile;
}

// the surface of the terrains at the point put in y when it's higher than what was found, not over the ceiling
void raise_to_terrains(std::span<editor_terrain *const> const terrains, glm::dvec3 const &p, double const ceiling, bool &found, double &y)
{
    for (editor_terrain const *terrain : terrains)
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
}

// the tiles left alone the longest go once there are too many
void trim_ground_tiles(int const frame)
{
    while (tiles_of_ground().tiles.size() > ground_tile_limit)
    {
        auto oldest = tiles_of_ground().tiles.begin();
        for (auto tile = tiles_of_ground().tiles.begin(); tile != tiles_of_ground().tiles.end(); ++tile)
            if (tile->second.used < oldest->second.used)
                oldest = tile;
        if (oldest->second.used == frame)
            break;
        tiles_of_ground().tiles.erase(oldest);
    }
}

} // namespace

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
        auto &tile = ground_tile_at(key, Fresh, now, frame);

        double const ceiling = p.y + height_tolerance;
        double y = 0.0;
        bool found = (tile.grid != nullptr) && tile.grid->height_at(p.x, p.z, ceiling, y);
        raise_to_terrains(terrains, p, ceiling, found, y);
        if (found)
            heights[i] = y;
        if (Found != nullptr)
            (*Found)[i] = found ? 1 : 0;
    }
    trim_ground_tiles(frame);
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

void editor_mode::apply_rotation_for_new_node(scene::basic_node *node, functions_panel::rotation_mode rotation_mode, float fixed_rotation_value)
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

    focus_sphere(node->location(), std::max(1.0, static_cast<double>(node->radius())), duration);
}

void editor_mode::focus_sphere(glm::dvec3 const &center, double const radius, double const duration)
{
    // distance that frames the object's bounding sphere within the vertical FOV, with some margin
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

void editor_mode::remove_from_hierarchy(scene::basic_node const *node)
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

void editor_mode::push_snapshot(scene::basic_node *node, EditorSnapshot::Action Action, std::string_view const Serialized)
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
    if (double len = glm::length(offset); len <= static_cast<double>(kMaxPlacementDistance) || len <= 1e-6)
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

    history_steps::forget_node(m_history, node);
    history_steps::forget_node(g_redo, node);

    // deleted nodes drop out of the selection and their group
    std::erase(m_selection, node);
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
    // a change of the terrain made a moment ago is a step of its own before it's taken back
    m_history_busy = true;
    terrain_history_step();
    m_history_busy = false;
    // with nothing to take back the history is as it was: those who watch it see no change
    if (m_history.empty())
        return;
    ++m_history_changes; // for those who watch the history: a step was taken back or done again
    // the changes made together are taken back together, and their models are the selection again
    std::vector<scene::basic_node *> touched;
    while (false == m_history.empty())
    {
        auto const joined{m_history.back().joined};
        undo_one();
        if (m_node != nullptr && std::ranges::find(touched, m_node) == touched.end())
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

bool editor_mode::restore_whole_step(EditorSnapshot &snap, bool const Undone)
{
    using enum EditorSnapshot::Action;
    if (snap.action == Terrain)
    {
        restore_terrain(snap);
        return true;
    }

    if (snap.action == Kilometrage)
    {
        restore_kilometrage(snap);
        return true;
    }

    if (snap.action == Fill)
    {
        restore_fill(snap, Undone);
        return true;
    }

    if (snap.action == Lamps)
    {
        swapLamps(snap);
        return true;
    }

    if (snap.action == Properties)
    {
        swapProperties(snap);
        return true;
    }

    if (snap.action == TrackPoints)
    {
        restore_trackpoints(snap, Undone);
        return true;
    }

    if (snap.action == Bend)
    {
        restore_bend(snap, Undone);
        return true;
    }

    if (false == snap.sweeps.empty() || false == snap.sweeps_toggled.empty())
    {
        restore_sweeps(snap);
        return true;
    }

    if (false == snap.instances.empty() || false == snap.directives.empty())
    {
        restore_includes(snap);
        if (snap.action != TrackEdit)
            return true;
    }

    if (snap.instance != 0)
    {
        restore_include(snap);
        return true;
    }
    return false;
}

void editor_mode::undo_one()
{
    if (m_history.empty())
        return;

    m_nmt_state.restoring = true;
    struct restored
    {
        bool &flag;
        explicit restored(bool &Flag) : flag(Flag) {}
        restored(restored const &) = delete;
        restored &operator=(restored const &) = delete;
        ~restored() { flag = false; }
    };
    restored const restoring{m_nmt_state.restoring};
    EditorSnapshot snap = m_history.back();
    m_history.pop_back();
    // a command of the model: the model takes it back, the step the tracks it made
    model_history(snap.model_token, true);
    // the points of the train protection a step of another kind took along (bound to a signal moved)
    if (snap.action != EditorSnapshot::Action::TrackPoints && false == snap.trackpoints.empty())
        restore_trackpoints(snap, true);

    if (restore_whole_step(snap, true))
    {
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

        if (TAnimModel *created = simulation::State.create_model(snap.serialized, snap.node_name, snap.position); created)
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
    if (auto const *model = dynamic_cast<TAnimModel *>(target))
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

    // back into the region at the place, so the cell there holds it
    scene::basic_editor::place(target, snap.position);

    if (auto *model = dynamic_cast<TAnimModel *>(target))
    {
        glm::vec3 cur = model->Angles();
        glm::vec3 delta = snap.rotation - cur;
        m_editor.rotate(target, delta, 0);
        scene::basic_editor::scale(model, snap.scale);
    }

    m_node = target;
    ui()->set_node(m_node);
}

void editor_mode::redo_last()
{
    // a change of the terrain made since the undo goes to the history, and the redo steps are dropped with it
    m_history_busy = true;
    terrain_history_step();
    m_history_busy = false;
    // Ctrl+Y with the brush still held: the stroke is over and the dabs stop, its step stays as it is
    end_brush_stroke();
    // with nothing to do again the history is as it was: those who watch it see no change
    if (g_redo.empty())
        return;
    ++m_history_changes; // for those who watch the history: a step was taken back or done again
    // the first of the changes made together is on the top, the others follow it
    std::vector<scene::basic_node *> touched;
    do
    {
        redo_one();
        if (m_node != nullptr && std::ranges::find(touched, m_node) == touched.end())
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

void editor_mode::redo_delete(EditorSnapshot const &snap)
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
}

void editor_mode::redo_one()
{
    if (g_redo.empty())
        return;

    m_nmt_state.restoring = true;
    struct restored
    {
        bool &flag;
        explicit restored(bool &Flag) : flag(Flag) {}
        restored(restored const &) = delete;
        restored &operator=(restored const &) = delete;
        ~restored() { flag = false; }
    };
    restored const restoring{m_nmt_state.restoring};
    EditorSnapshot snap = g_redo.back();
    g_redo.pop_back();
    model_history(snap.model_token, false);
    if (snap.action != EditorSnapshot::Action::TrackPoints && false == snap.trackpoints.empty())
        restore_trackpoints(snap, false);

    if (restore_whole_step(snap, false))
    {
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
        redo_delete(snap);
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
        if (auto const *model = dynamic_cast<TAnimModel *>(target))
        {
            hist.rotation = model->Angles();
            hist.scale = model->Scale();
        }
        hist.uuid = snap.uuid;
    }
    m_history.push_back(std::move(hist));

    if (snap.action == EditorSnapshot::Action::Add)
    {
        if (TAnimModel *created = simulation::State.create_model(snap.serialized, snap.node_name, snap.position); created)
        {
            scene::Layers.move(created, snap.layer);
            created->location(snap.position);
            created->Angles(snap.rotation);
            scene::basic_editor::scale(created, snap.scale);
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

    // apply redo position: back into the region at the place, so the cell there holds it
    scene::basic_editor::place(target, snap.position);
    if (auto *model = dynamic_cast<TAnimModel *>(target))
    {
        glm::vec3 cur = model->Angles();
        glm::vec3 delta = snap.rotation - cur;
        m_editor.rotate(target, delta, 0);
        scene::basic_editor::scale(model, snap.scale);
    }

    m_node = target;
    ui()->set_node(m_node);
}

void editor_mode::check_drives_once()
{
    if (m_drives_checked)
        return;
    EditorIncludes.start();
    if (false == EditorIncludes.scanned())
        return;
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

void editor_mode::tell_orphan_note()
{
    if (m_orphan_note.empty())
        return;
    ui()->set_notice(m_orphan_note);
    WriteLog("Editor: " + m_orphan_note);
    m_orphan_note.clear();
}

void editor_mode::release_missed_buttons()
{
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
}

void editor_mode::fixed_step()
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

void editor_mode::settle_selection()
{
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
}

void editor_mode::retire_models()
{
    // models replaced after changes of includes are destroyed once the renderer can't have them among its pick candidates
    for (auto &[model, frames] : m_retired)
    {
        if (--frames <= 0)
        {
            simulation::Instances.purge(model);
        }
    }
    std::erase_if(m_retired, [](std::pair<TAnimModel *, int> const &Retired) { return Retired.second <= 0; });
}

void editor_mode::draw_terrain_aids(double const Deltatime)
{
    // the brush of the terrain works while the left mouse button is held
    if (terrain_brush() && mouseHold)
        handle_terrain_brush(Deltatime);
    else
        m_terrain_stroke = false;
    if (m_terrain_open)
        draw_terrain_overlay();
    // the trees of TreeGenX shown, its outline and its brush, whatever the field of work
    draw_treegenx_overlay(ImGui::GetBackgroundDrawList());
    // the area, the lines of the railway map and the tracks designed from them, while its window is open
    if (m_rails_open)
        draw_rails_preview(ImGui::GetBackgroundDrawList());
}

void editor_mode::ground_arrivals()
{
    // chunks of the terrain come from the files and from the model: the imagery lying at guessed heights goes onto them
    // and so do the squares of the model it lies on meanwhile
    auto const resident{m_streamer.resident()};
    auto const waiting{m_nmt.waiting()};
    if (resident > m_ortho_resident || waiting < m_ortho_waiting)
    {
        m_orthophoto.ground_arrived();
        for (auto const &layer : m_wms)
            layer->ground_arrived();
    }
    m_ortho_resident = resident;
    m_ortho_waiting = waiting;
}

void editor_mode::draw_track_aids()
{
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
}

void editor_mode::update_track_tab_tools()
{
    using enum editor_track_tab;
    if (m_track_tab == turntable)
        draw_turntable_overlay();
    if (m_track_tab == signals)
    {
        signal_refresh();
        signal_move_update();
        draw_signal_overlay();
    }
    if (m_track_tab == catenary)
    {
        catenary_drag_update();
        draw_catenary_overlay();
    }
    m_parallel.draw_overlay();
    if (m_track_tab == lineside)
    {
        m_hekto.draw_overlay();
        m_fouling.draw_overlay();
        m_vehicle.draw_overlay();
    }
}

void editor_mode::update_track_followers()
{
    if (m_nmt_state.grade_lines_dirty)
    {
        m_nmt_state.grade_lines_dirty = false;
        grade_lines_store();
    }
    m_nmt_state.grade_line_replaced.clear();
    m_srk.update();
    kilometrage::follow(m_track_edits);
    m_km.update();
    m_atp.update();
    if (m_atp.Grabbing())
    {
        auto const under{track_under_cursor()};
        m_atp.Drag(under.track, under.point);
    }
}

void editor_mode::switch_cab_view(bool const Shown)
{
    auto const &panel{ui()->model_panel()};
    // the view from the cab has the vehicle as the owner of the camera (the sounds and the drops on the glass go by it), the
    // free view none
    m_cabview = Shown;
    FreeFlyModeFlag = false == Shown;
    display_cab(Shown ? panel.vehicle() : nullptr);
    if (false == Shown)
    {
        // the free camera has its angles in the world: the line it looked along in the cab is turned into them
        if (Camera.m_owner != nullptr)
        {
            auto const ahead{Camera.LookAt - Camera.Pos};
            Camera.Angle.y += static_cast<float>(std::atan2(-ahead.x, -ahead.z));
        }
        Camera.m_owner = nullptr;
    }
    else if (Camera.m_owner != panel.vehicle())
    {
        Camera.m_owner = panel.vehicle();
        Camera.m_owneroffset = simulation::Train->pMechSittingPosition;
    }
    Global.pCamera = Camera;
}

void editor_mode::update_cab_view()
{
    auto const &panel{ui()->model_panel()};
    if (auto const cabview{m_models_open && panel.shows_cab() && simulation::Train != nullptr && simulation::Train->Dynamic() == panel.vehicle()}; cabview != m_cabview)
        switch_cab_view(cabview);
    if (m_cabview)
    {
        // the train isn't updated here: the lamps and the light of the cab follow their switches all the same
        simulation::Train->UpdateCabLightsForEditor();
        ui()->model_panel().ShowLampTests();
    }
}

void editor_mode::tell_workspace()
{
    using enum editor_ui::workspace;
    if (m_models_open)
        ui()->set_workspace(models);
    else if (m_terrain_open)
        ui()->set_workspace(terrain);
    else if (m_power_open)
        ui()->set_workspace(power);
    else
        ui()->set_workspace(m_roadtool.window ? roads : none);
}

void editor_mode::prepare_scene()
{
    // the catenary follows a change of the air temperature a piece at a time, the nearest to the camera first
    if (simulation::is_ready)
    {
        catenary_scene_frame(Global.pCamera.Pos);
        TTrack::update_rail_joints(Global.pCamera.Pos);
    }
    // bindings are matched with the objects by their locations, before anything gets moved
    if (false == m_bindings_loaded && simulation::is_ready)
        infra_load();
    // the templates are looked for in the background from the start, for the tools to have them at hand
    if (simulation::is_ready)
    {
        EditorIncludes.start();
        EditorIncludes.poll();
    }
}

bool editor_mode::update()
{
    frame_steps steps;
    // the catenary doesn't need the far tracks drawn (50 km of them cost a lot in a big scenery)
    Global.editor_tracks = (current_work_area() == work_area::tracks);
    selftest_step();
    steps.step("selftest");
    crossings_update();
    if (false == Global.model_view.empty())
        update_model_view(Timer::GetDeltaRenderTime());
    thumbnails_trim();
    if (auto const compiled{sourceCompile.Poll()}; compiled.has_value())
    {
        ui()->set_status(compiled->text, compiled->failed);
        WriteLog("Editor: " + compiled->text, logtype::generic);
    }
    check_drives_once();
    // after the tool has told its own status
    tell_orphan_note();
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
    prepare_scene();

    auto const deltarealtime = Timer::GetDeltaRenderTime();
    // the whole frame before, drawing included: one slow where its update wasn't took the time drawing
    if (deltarealtime > 0.15 && simulation::is_ready)
        WriteLog(std::format("Editor: slow frame before, {} ms in all", static_cast<int>(deltarealtime * 1000.0)), logtype::generic);

    release_missed_buttons();
    terrain_history_step();
    steps.step("simulation");

    // fixed step render time routines (50 Hz)
    fTime50Hz += deltarealtime; // accumulate even when paused to keep frame reads stable
    while (fTime50Hz >= 1.0 / 50.0)
    {
        fixed_step();
    }

    steps.step("ui");
    // variable step routines
    update_camera(deltarealtime);
    steps.step("camera");

    settle_selection();
    retire_models();

    simulation::Region->update_sounds();
    audio::renderer.update(Global.iPause ? 0.0 : deltarealtime);

    GfxRenderer->Update(deltarealtime);
    steps.step("renderer");

    simulation::is_ready = true;

    // note: the streamer is advanced centrally in the application main loop (so it runs in every
    // mode), using the published Global.pCamera; nothing to do here

    draw_terrain_aids(deltarealtime);

    // --- geoportal orthophoto: streamed around the camera, drawn beneath the other overlays ---
    ground_arrivals();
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
    draw_track_aids();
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
        update_track_tab_tools();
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
        update_track_followers();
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
        m_atp.draw_overlay();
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
    render_orthophoto_window();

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
    // the cab of the vehicle driven is drawn while it's edited in the field of work of the models, as from the seat of the driver
    update_cab_view();
    tell_workspace();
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
    render_save_version_popup();
    renderRepositoryPopup();
    render_leave_popup();
    render_shortcuts_window();
    render_first_steps();
    render_nmt_banner();
    render_nmt_buried();
    render_empty_scenery_hint();
    render_outside_area_hint();
    render_switch_designer();
    render_environment_window();
    render_treegenx_window();
    render_rails_window();
    render_go_to_window();
    if (m_terrain_open)
        render_terrain_chunks_window();
    else
        m_chunklist.scanned = false; // the files are read again when the terrain is the field of work again
    draw_selection_overlay();
    render_context_menu();
    renderContextCard();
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

    if(!m_change_history) return true;

    render_change_history();

    return true;
}

void editor_mode::render_settings()
{
    ImGui::Begin((std::string(STR_C("Editor Settings")) + "###editorsettings").c_str(), &m_settings_open);

    if (ImGui::BeginTabBar("##editorsettings"))
    {
        if (ImGui::BeginTabItem(STR_C("General")))
        {
            ImGui::TextUnformatted(STR_C("Camera movement"));

            std::array schemes = {STR_C("WSAD (new)"), STR_C("Arrows (legacy)")};
            if (int current = EditorSettings.movement() == editorSettings::movement_scheme::legacy ? 1 : 0; ImGui::Combo("##movement_scheme", &current, schemes.data(), static_cast<int>(schemes.size())))
            {
                EditorSettings.movement(current == 1 ? editorSettings::movement_scheme::legacy
                                                     : editorSettings::movement_scheme::wsad);
                m_input.keyboard.apply_scheme();
                EditorSettings.save();
            }

            ImGui::Separator();
            ImGui::Checkbox(STR_C("Transform gizmo (ImGuizmo)"), &m_gizmo_enabled);

            ImGui::Separator();
            ImGui::TextUnformatted(STR_C("Colours of the editor"));
            std::array palettes = {STR_C("Green, as the rest of the simulator"), STR_C("Amber, of the editor"), STR_C("Light, in the colour of the work mode"), STR_C("Dark, in the colour of the work mode")};
            if (int palette = std::clamp(EditorSettings.palette(), 0, 3); ImGui::Combo("##palette", &palette, palettes.data(), static_cast<int>(palettes.size())))
            {
                EditorSettings.palette(palette);
                EditorSettings.save();
            }
            ui::rest_description(STR_C("The light and the dark colours lay the editor out as islands over the view: the docks are taken apart and their windows float. Back in the green or the amber colours the windows go back to the docks they had before."));
            render_model_settings();
            ImGui::EndTabItem();
        }
        ImGui::EndTabBar();
    }

    ImGui::End();
}

// what the scenery is drawn to, and the tracks laid and edited through the model of the track geometry, a trial: off, as the editor was
void editor_mode::render_model_settings()
{
    ImGui::Separator();
    ImGui::TextUnformatted(STR_C("Tracks"));
    if (ImGui::Button(STR_C("Norms...")) && false == m_setup_window)
        run_command(editor_commands::command::project_setup);
    ui::command_tooltip(editor_commands::command::project_setup);
    // no question asked: the terrain of a new scenery comes as its first track is laid, unless this is off
    bool offer{EditorSettings.terrain_offer()};
    if (ImGui::Checkbox(STR_C("The terrain loaded by itself as the first track of a new scenery is laid"), &offer))
    {
        EditorSettings.terrain_offer(offer);
        EditorSettings.save();
    }
    item_tooltip("In the background, where the scenery lies on the map; the panel of the laying tells it, with the button to go without it");
    bool model{EditorSettings.model_editing()};
    if (ImGui::Checkbox(STR_C("Editing on the model (trial)"), &model))
    {
        EditorSettings.model_editing(model);
        EditorSettings.save();
    }
    item_tooltip("A line laid in the straights, or applied by the route design, becomes a line of the model of the track geometry: its tracks are made by the model, "
                 "its edits checked against the norms and refused with the reasons, the model kept with the scenery.\n"
                 "The tracks there were stay as they are, edited the old way. Off, the editor works as it did");
    // taken when a scenery is opened: changed meanwhile, the model and the scene would go out of step
    if (model != model_taken())
        ImGui::TextDisabled("%s", STR_C("Takes effect with the next scenery opened"));
    if (auto const error{model_error()}; model && false == error.empty())
        ImGui::TextColored(ui_style::Ink(ImVec4(1.0f, 0.6f, 0.2f, 1.0f)), "%s", format(STR_C("The project of the map can't be opened: %s"), error.c_str()).c_str());
}

namespace
{
    // point spacings offered for the chunks, as the user reads them
    char const *spacing_label(float const Spacing)
    {
        if (Spacing < 0.75f)
        {
            return "0.5 m";
        }
        if (Spacing < 1.5f)
        {
            return "1 m";
        }
        if (Spacing < 3.f)
        {
            return "2 m";
        }
        return "5 m";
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
    using enum terrain_tool;
    switch (m_terrain_tool)
    {
    case none:
        ImGui::TextWrapped("%s", STR_C("Select: LMB picks the models, as in the surroundings. The settings of a terrain tool show here once it's chosen in the toolbar."));
        break;
    case chunks:
        render_terrain_chunks_panel();
        break;
    case spacing:
        render_terrain_spacing_panel();
        break;
    case paint:
        render_terrain_brush_panel();
        render_terrain_materials_panel();
        break;
    case grass:
        render_terrain_brush_panel();
        ImGui::SeparatorText(STR_C("Grass"));
        render_grass_path_ui();
        render_grass_ui();
        break;
    case holes:
        render_terrain_brush_panel();
        ImGui::SeparatorText(STR_C("Holes"));
        ImGui::TextWrapped("%s", STR_C("Openings in the ground for the portals of tunnels, cuttings under bridges and the like. "
                                       "With the Holes tool LMB cuts the ground under the brush and Shift+LMB closes it; "
                                       "the brush stays on the ground also over an opening. An area outlined with the Fill tool can be cut or closed in the Fill section."));
        ImGui::TextDisabled("%s", STR_C("The holes follow the ground every metre (every grid point of finer chunks), whatever the drawn grid"));
        break;
    case fill:
        // the material of the fill is chosen in the palette
        render_terrain_materials_panel();
        render_terrain_fill_panel();
        break;
    case fields:
        // the material of the field is chosen in the palette
        render_terrain_materials_panel();
        ImGui::SeparatorText(STR_C("Fields"));
        render_fields_ui();
        break;
    case water:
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
    terrain_brush_sync();
    ImGui::SeparatorText(STR_C("Brush"));
    auto const holes{m_terrain_tool == terrain_tool::holes};
    ImGui::SetNextItemWidth(120.0f);
    ImGui::DragFloat(STR_C("Radius (m)"), &m_terrain_brush_radius, 0.25f, 0.5f, 500.0f, "%.1f");
    m_terrain_brush_radius = std::max(0.5f, m_terrain_brush_radius);
    bool edited{ImGui::IsItemDeactivatedAfterEdit()};
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", STR_C("[ and ]: smaller and larger. Each tool keeps a brush of its own"));
    // a hole is cut or not: the strength means nothing to it
    if (false == holes)
    {
        ImGui::SetNextItemWidth(120.0f);
        ImGui::DragFloat(STR_C("Strength"), &m_terrain_brush_strength, 0.05f, 0.05f, 50.0f, m_terrain_tool == terrain_tool::sculpt ? "%.2f m/s" : "%.2f");
        m_terrain_brush_strength = std::max(0.05f, m_terrain_brush_strength);
        edited |= ImGui::IsItemDeactivatedAfterEdit();
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("%s", STR_C("Sculpting: metres per second at the middle of the brush; smoothing, levelling, painting and restoring: how fast they work.\nShift+[ and Shift+]: weaker and stronger. Each tool keeps a brush of its own"));
    }
    if (edited)
        terrain_brush_sync(true);
    if (m_terrain_tool == terrain_tool::sculpt || m_terrain_tool == terrain_tool::smooth || m_terrain_tool == terrain_tool::level)
    {
        if (auto touchup = m_streamer.touch_up(); ImGui::Checkbox(STR_C("Touch up over the tracks"), &touchup))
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
    std::array modes{STR_C("Raise and lower"), STR_C("Only raise"), STR_C("Only lower")};
    ImGui::SetNextItemWidth(160.0f);
    ImGui::Combo("##levelmode", &m_terrain_level_mode, modes.data(), static_cast<int>(modes.size()));
    item_tooltip("Which ground the brush changes: all of it, only the ground lower than the target height (raised to it), or only the ground higher than it (lowered to it)");
    ImGui::Checkbox(STR_C("Target where the stroke starts"), &m_terrain_target_from_stroke);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", STR_C("Each stroke takes the height of the terrain under the cursor where it starts as its target,\nand drags it along: the ground stroked over is levelled with that point"));
}

void editor_mode::render_terrain_material_rows()
{
    auto const &layers{m_streamer.manifest().layers};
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
}

void editor_mode::render_terrain_material_fields()
{
    auto const &layers{m_streamer.manifest().layers};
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

void editor_mode::render_terrain_materials_panel()
{
    ImGui::SeparatorText(STR_C("Materials"));
    auto const &layers{m_streamer.manifest().layers};
    m_terrain_layer = std::clamp(m_terrain_layer, 0, static_cast<int>(layers.size()) - 1);
    render_terrain_material_rows();
    if (false == layers.empty())
        render_terrain_material_fields();
    texture_field(STR_C("Material"), 160.0f, m_terrain_material.data(), m_terrain_material.size(), terrain_texture_offer(nullptr));
    item_tooltip("A texture or a material to add to the palette: chosen from the list, or dragged from the texture browser");
    ImGui::SameLine();
    if (ImGui::Button(STR_C("Add to the palette")) && m_terrain_material[0] != '\0')
        m_terrain_layer = m_streamer.layer(m_terrain_material.data(), m_terrain_material_size);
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
            tiles_of_ground().tiles.clear();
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
            tiles_of_ground().tiles.clear();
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
    texture_field(STR_C("Material##water"), 160.0f, m_water_material.data(), m_water_material.size(), terrain_texture_offer(STR_C("The default water material")));
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip(STR_C("The default one: %s, the water material of the terrain"), m_streamer.manifest().water_material.c_str());
    ImGui::BeginDisabled(m_water_points.size() < 3);
    if (ImGui::Button(STR_C("Make the water")))
    {
        auto water{m_streamer.water()};
        heightmap::water_body body;
        body.name = format("water %zu", water.size() + 1);
        body.level = m_water_level;
        body.material = m_water_material.data();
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

bool editor_mode::render_chosen_water()
{
    auto const &water{m_streamer.water()};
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
        *std::format_to_n(m_water_selected_material.data(), std::ssize(m_water_selected_material) - 1, "{}", water[m_water_selected].material).out = '\0';
        m_water_selected_size = water[m_water_selected].size;
        m_water_material_of = m_water_selected;
    }
    bool retexture = false;
    retexture |= texture_field(STR_C("Material of the chosen"), 160.0f, m_water_selected_material.data(), m_water_selected_material.size(), terrain_texture_offer(STR_C("The default water material")));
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
        changed[m_water_selected].material = m_water_selected_material.data();
        changed[m_water_selected].size = m_water_selected_size;
        m_streamer.water(std::move(changed));
    }
    auto const removed{ImGui::Button(STR_C("Remove the chosen water"))};
    item_tooltip("Takes the chosen body of water out of the terrain");
    return removed;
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
        if (auto const material = water[i].material.empty() ? std::string(STR_C("default material")) : water[i].material;
            ImGui::Selectable(format(STR_C("%s, %.2f m, %zu points, %s"), water[i].name.c_str(), water[i].level, water[i].outline.size(), material.c_str()).c_str(), static_cast<int>(i) == m_water_selected))
            m_water_selected = static_cast<int>(i);
        item_tooltip("Chooses this water, its level and material are changed below; a texture dragged from the browser onto it becomes its material");
        // a texture dropped on an entry becomes the material of that water
        if (std::string name; material_drop(name))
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
    if (m_water_selected >= 0 && m_water_selected < static_cast<int>(water.size()) && render_chosen_water())
        removed = static_cast<std::size_t>(m_water_selected);
    if (removed.has_value())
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
        tiles_of_ground().tiles.clear();
        forget_ground_shapes();
    }
    if (removed)
    {
        m_streamer.remove_modifier(*removed);
        tiles_of_ground().tiles.clear();
        forget_ground_shapes();
    }
    render_natural_slopes_ui();
}

void editor_mode::render_terrain_files_panel()
{
    if (false == m_streamer.description_error().empty())
        ImGui::TextWrapped(STR_C("The description of the terrain couldn't be read: %s. Changes of the terrain won't be saved: repair the file and load the scenery again"), m_streamer.description_error().c_str());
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
    if (bool compress{m_streamer.manifest().compress}; ImGui::Checkbox(STR_C("Compress the files (zstd)"), &compress))
        m_streamer.compress(compress);
    item_tooltip("The files of the chunks written packed with zstd, smaller on the disk, from the next save on; packed and plain files are both read");
    ImGui::TextDisabled("%s", STR_C("The terrain is written with the scenery (Ctrl+S)."));
}

struct editor_mode::terrain_pen
{
    terrain_streamer const &streamer;
    screen_projection projection;
    ImDrawList *drawlist{ImGui::GetBackgroundDrawList()};

    explicit terrain_pen(terrain_streamer const &Streamer) : streamer(Streamer) {}

    double ground(double const X, double const Z, double const Fallback) const
    {
        double height;
        return streamer.height_at(X, Z, height) ? height : Fallback;
    }
    void polyline(std::span<glm::dvec3 const> const Points, ImU32 const Color, bool const Closed, float const Thickness) const
    {
        auto const count = Points.size();
        for (std::size_t i = 0; i + (Closed ? 0 : 1) < count; ++i)
        {
            ImVec2 from;
            ImVec2 to;
            if (projection.project(Points[i], from) && projection.project(Points[(i + 1) % count], to))
                drawlist->AddLine(from, to, Color, Thickness);
        }
    }
    void dots(std::span<glm::dvec3 const> const Points, ImU32 const Color) const
    {
        for (auto const &point : Points)
        {
            ImVec2 dot;
            if (projection.project(point, dot))
                drawlist->AddCircleFilled(dot, 4.0f, Color);
        }
    }
    // outline of a chunk, laid over the ground
    void chunk_outline(heightmap::chunk_key const &Key, double const Fallback, ImU32 const Color, float const Thickness) const
    {
        auto const low = heightmap::chunk_corner(Key);
        std::vector<glm::dvec3> square;
        auto const edge = [this, &square, Fallback](glm::dvec2 const &From, glm::dvec2 const &To) {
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
    }
};

ImU32 editor_mode::terrain_brush_colour(terrain_tool const Tool)
{
    using enum terrain_tool;
    switch (Tool)
    {
    case paint:
        return IM_COL32(120, 230, 120, 220);
    case grass:
        return IM_COL32(170, 255, 90, 220);
    case holes:
        return IM_COL32(255, 90, 90, 230);
    case smooth:
        return IM_COL32(120, 200, 255, 220);
    case restore:
        return IM_COL32(230, 120, 230, 220);
    default:
        return IM_COL32(255, 180, 80, 220);
    }
}

void editor_mode::draw_terrain_level(terrain_pen const &Pen, std::span<glm::dvec3 const> const circle, glm::dvec3 const &circleCentre) const
{
    // the target: the rim of the brush at its height, joined with the ground, and the height by the cursor
    auto const target = static_cast<double>(m_terrain_target);
    std::vector<glm::dvec3> level;
    for (auto const &point : circle)
        level.emplace_back(point.x, target, point.z);
    ImU32 const levelcolor = IM_COL32(255, 230, 90, 230);
    Pen.polyline(level, levelcolor, true, 1.5f);
    for (std::size_t i = 0; i < circle.size(); i += circle.size() / 8)
    {
        ImVec2 from;
        ImVec2 to;
        if (Pen.projection.project(circle[i], from) && Pen.projection.project(level[i], to))
            Pen.drawlist->AddLine(from, to, IM_COL32(255, 230, 90, 120), 1.0f);
    }
    ImVec2 label;
    if (Pen.projection.project(glm::dvec3{circleCentre.x, target, circleCentre.z}, label))
    {
        double groundHeight{circleCentre.y};
        m_streamer.height_at(circleCentre.x, circleCentre.z, groundHeight);
        auto const text = format("%.2f m (%+.2f)", target, target - groundHeight);
        Pen.drawlist->AddText(ImVec2(label.x + 12.0f, label.y - 8.0f), levelcolor, text.c_str());
    }
}

void editor_mode::draw_terrain_brush(terrain_pen const &Pen, glm::dvec3 const &circleCentre) const
{
    std::vector<glm::dvec3> circle;
    for (int i = 0; i < 64; ++i)
    {
        auto const angle = i * 2.0 * std::numbers::pi / 64.0;
        auto const x = circleCentre.x + std::cos(angle) * m_terrain_brush_radius;
        auto const z = circleCentre.z + std::sin(angle) * m_terrain_brush_radius;
        circle.emplace_back(x, Pen.ground(x, z, circleCentre.y) + 0.1, z);
    }
    Pen.polyline(circle, terrain_brush_colour(m_terrain_tool), true, 2.0f);
    if (m_terrain_tool == terrain_tool::level)
        draw_terrain_level(Pen, circle, circleCentre);
}

void editor_mode::draw_terrain_chunk_label(terrain_pen const &Pen, glm::dvec3 const &cursor, heightmap::chunk_key const &key) const
{
    ImVec2 label;
    if (false == Pen.projection.project(cursor, label))
        return;
    auto const *chunk = m_streamer.terrain_at(cursor.x, cursor.z);
    if (chunk == nullptr)
        return;
    auto const &data = chunk->data();
    auto text = std::string(spacing_label(static_cast<float>(data.spacing())));
    if (m_terrain_tool == terrain_tool::spacing)
    {
        if (data.paint > 0)
            text += format(STR_C(", paint every %.2f m"), heightmap::chunk_size / data.paint);
        if (m_terrain_selection.contains(key))
            text += STR(" (selected)");
    }
    Pen.drawlist->AddText(ImVec2(label.x + 14.0f, label.y - 14.0f), IM_COL32(255, 255, 255, 230), text.c_str());
}

void editor_mode::draw_terrain_chunks(terrain_pen const &Pen, glm::dvec3 const &cursor, bool const hovering) const
{
    using enum terrain_tool;
    if (m_terrain_tool == spacing)
        for (auto const &key : m_terrain_selection)
            Pen.chunk_outline(key, cursor.y, IM_COL32(90, 220, 255, 230), 3.0f);
    // the chunk chosen in the list of the chunks
    if (m_chunklist.open && m_chunklist.chosen)
        Pen.chunk_outline(*m_chunklist.chosen, cursor.y, IM_COL32(255, 150, 40, 230), 3.0f);
    if ((m_terrain_tool == chunks || m_terrain_tool == spacing) && hovering)
    {
        auto const key = heightmap::chunk_at(cursor.x, cursor.z);
        auto const exists = m_streamer.exists(key);
        Pen.chunk_outline(key, cursor.y, exists ? IM_COL32(255, 255, 255, 200) : IM_COL32(255, 230, 90, 200), 2.0f);
        if (exists)
            draw_terrain_chunk_label(Pen, cursor, key);
    }
}

void editor_mode::draw_terrain_water(terrain_pen const &Pen) const
{
    // the bodies of water, and the one being outlined
    auto const &water = m_streamer.water();
    for (std::size_t i = 0; i < water.size(); ++i)
    {
        std::vector<glm::dvec3> outline;
        for (auto const &point : water[i].outline)
            outline.emplace_back(point.x, water[i].level, point.y);
        Pen.polyline(outline, static_cast<int>(i) == m_water_selected ? IM_COL32(120, 200, 255, 255) : IM_COL32(60, 120, 220, 160), true, static_cast<int>(i) == m_water_selected ? 2.5f : 1.5f);
    }
}

void editor_mode::draw_paint_outline(terrain_pen const &Pen) const
{
    if ((m_terrain_tool != terrain_tool::fill && m_terrain_tool != terrain_tool::fields) || m_paint_outline.empty())
        return;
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
            outline.emplace_back(point.x, Pen.ground(point.x, point.z, point.y) + 0.15, point.z);
        }
    }
    if (false == closed)
        outline.push_back(m_paint_outline.back() + glm::dvec3{0.0, 0.15, 0.0});
    Pen.polyline(outline, IM_COL32(250, 200, 90, 255), false, 2.0f);
    for (auto const &point : m_paint_outline)
    {
        ImVec2 dot;
        if (Pen.projection.project(point + glm::dvec3{0.0, 0.15, 0.0}, dot))
            Pen.drawlist->AddCircleFilled(dot, 4.0f, IM_COL32(250, 200, 90, 255));
    }
}

void editor_mode::draw_grass_path(terrain_pen const &Pen) const
{
    if (false == grass_on_path() || m_grass_path_points.empty())
        return;
    std::vector<glm::dvec3> path;
    for (auto const &point : m_grass_path_points)
        path.emplace_back(point.x, Pen.ground(point.x, point.z, point.y) + 0.15, point.z);
    Pen.polyline(path, IM_COL32(170, 255, 90, 255), false, 2.0f);
    Pen.dots(path, IM_COL32(170, 255, 90, 255));
}

void editor_mode::draw_water_outline(terrain_pen const &Pen) const
{
    if (m_terrain_tool != terrain_tool::water || m_water_points.empty())
        return;
    std::vector<glm::dvec3> outline;
    for (auto const &point : m_water_points)
        outline.emplace_back(point.x, m_water_level, point.z);
    Pen.polyline(outline, IM_COL32(120, 220, 255, 255), m_water_points.size() >= 3, 2.0f);
    Pen.dots(outline, IM_COL32(120, 220, 255, 255));
}

void editor_mode::draw_terrain_overlay()
{
    if (false == m_streamer.active())
        return;
    terrain_pen const pen{m_streamer};
    // the cursor where a click would put the point: the ground along the ray through the cursor in this frame
    glm::dvec3 cursor{Camera.Pos};
    bool const hovering = false == ImGui::GetIO().WantCaptureMouse && cursor_on_ground(cursor);

    // the brush aimed at the ground itself along the ray through the cursor
    glm::dvec3 brushcentre = cursor;
    if (bool const onground = false == ImGui::GetIO().WantCaptureMouse && terrain_cursor(brushcentre); terrain_brush() && onground)
        draw_terrain_brush(pen, brushcentre);
    draw_terrain_chunks(pen, cursor, hovering);
    draw_terrain_water(pen);
    draw_paint_outline(pen);
    draw_grass_path(pen);
    draw_water_outline(pen);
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

struct editor_mode::orthophoto_edit
{
    editor_orthophoto::config config;
    bool changed{false}; // apply to the layer
    bool persist{false}; // and store in the editor settings
};

// what lies under the scenery: the orthophoto of geoportal.gov.pl, or a map layer which comes much quicker
void editor_mode::render_orthophoto_layer(orthophoto_edit &Edit)
{
    auto &[config, changed, persist]{Edit};
    auto const layers{editor_foreign::layers()};
    std::string current{STR("Orthophoto (geoportal.gov.pl)")};
    std::string credit;
    for (auto const &item : layers)
        if (item.name == config.layer)
        {
            current = STR(item.title);
            credit = item.credit;
        }
    ImGui::SetNextItemWidth(260.0f);
    if (ImGui::BeginCombo(STR_C("Layer"), current.c_str()))
    {
        if (ImGui::Selectable(STR_C("Orthophoto (geoportal.gov.pl)"), config.layer.empty()))
        {
            config.layer.clear();
            persist = true;
            changed = persist;
        }
        for (auto const &item : layers)
            if (ImGui::Selectable((STR(item.title) + "###layer_" + item.name).c_str(), config.layer == item.name))
            {
                config.layer = item.name;
                persist = true;
                changed = persist;
            }
        ImGui::EndCombo();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", STR_C("The orthophoto of geoportal.gov.pl (and of the other countries where it has none), or instead of it a map or the world-wide imagery,\n"
                                     "which come much quicker: to find the way around, then back to the orthophoto for the work. The list: editor/foreign_sources.txt, map lines"));
    if (false == credit.empty())
        ImGui::TextDisabled(STR_C("Map: %s"), credit.c_str());
}

void editor_mode::render_orthophoto_origin(orthophoto_edit &Edit)
{
    auto &[config, changed, persist]{Edit};
    ImGui::TextUnformatted(STR_C("Scenery origin (0,0,0) in PUWG 1992 / EPSG:2180"));
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", STR_C("PUWG 1992 (EPSG:2180): the coordinate system of the maps of Poland, in metres; the numbers as on geoportal.gov.pl"));
    // geodetic convention, as displayed by geoportal.gov.pl: X grows north, Y grows east.
    // applied once editing ends, so half-typed numbers don't trigger downloads
    ImGui::SetNextItemWidth(160.0f);
    ImGui::InputDouble(STR_C("X (northing, m)"), &m_orthophoto_origin_edit.x, 0.0, 0.0, "%.2f");
    bool const northedited = ImGui::IsItemDeactivatedAfterEdit();
    item_tooltip("X of the point 0,0,0 of the scenery in PUWG 1992, metres to the north; taken once the field is left");
    ImGui::SetNextItemWidth(160.0f);
    ImGui::InputDouble(STR_C("Y (easting, m)"), &m_orthophoto_origin_edit.y, 0.0, 0.0, "%.2f");
    bool const eastedited = ImGui::IsItemDeactivatedAfterEdit();
    item_tooltip("Y of the point 0,0,0 of the scenery in PUWG 1992, metres to the east; taken once the field is left");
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
                ImGui::TextColored(ui_style::Ink(ImVec4(1.0f, 0.75f, 0.2f, 1.0f)), "%s", STR_C("Opened again, the scenery is laid out by //$g of its file"));
            else
                ImGui::SameLine();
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
        ImGui::TextColored(ui_style::Ink(ImVec4(1.0f, 0.75f, 0.2f, 1.0f)), "%s", STR_C("Enter the origin of this scenery first"));
    else
        ImGui::TextDisabled(STR_C("Camera at X %.1f  Y %.1f"), config.north + Camera.Pos.z, config.east - Camera.Pos.x);
}

void editor_mode::render_orthophoto_look(orthophoto_edit &Edit)
{
    auto &[config, changed, persist]{Edit};
    // one choice of three, what it means under it: drawn over the view (laid on the ground, where there's none at the height), a
    // surface of the scene on the ground, or a flat sheet in the scene; flat over the view says nothing more than on the ground
    enum class look
    {
        overlay,
        ground,
        sheet
    };
    auto current{look::overlay};
    if (config.in_scene)
        current = config.drape ? look::ground : look::sheet;
    auto const choice = [&config, &changed, &persist, current](char const *Label, look const Look) {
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
}

void editor_mode::render_orthophoto_height(orthophoto_edit &Edit)
{
    auto &[config, changed, persist]{Edit};
    if (config.drape)
    {
        if (ImGui::Button(STR_C("Refit")))
        {
            // the ground was edited: what's kept of it has to go as well
            tiles_of_ground().tiles.clear();
            forget_ground_shapes();
            m_orthophoto.refit();
            for (auto const &layer : m_wms)
                layer->refit();
        }
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("%s", STR_C("Samples the ground again, after it was edited"));
        // the lift only matters where the scene can cover the photos
        if (config.in_scene)
        {
            ImGui::SetNextItemWidth(160.0f);
            changed |= ImGui::DragFloat(STR_C("Lift above ground (m)"), &config.lift, 0.01f, 0.0f, 50.0f, "%.2f");
            persist |= ImGui::IsItemDeactivatedAfterEdit();
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("%s", STR_C("Raises the photos above the ground.\n"
                                              "Whatever is lower than this, the rails and the sleepers too, ends up under them: keep it small."));
        }
    }
    ImGui::SetNextItemWidth(160.0f);
    changed |= ImGui::DragFloat(config.drape ? STR_C("Height where there's no ground (m)") : STR_C("Height (m)"), &config.height, 0.1f, -1000.0f, 3000.0f, "%.2f");
    persist |= ImGui::IsItemDeactivatedAfterEdit();
    item_tooltip(config.drape ? "Height in metres the photos lie at where there's no terrain under them, as the heights of the scenery go"
                              : "Height in metres of the flat sheet of the photos, as the heights of the scenery go");
}

void editor_mode::render_orthophoto_year(orthophoto_edit &Edit)
{
    auto &[config, changed, persist]{Edit};
    // newest imagery, or the newest imagery taken up to the end of the selected year
    auto const thisyear = static_cast<int>(std::chrono::year_month_day{std::chrono::floor<std::chrono::days>(std::chrono::system_clock::now())}.year());
    std::string const yearlabel = config.year ? std::to_string(config.year) : std::string(STR_C("Newest"));
    ImGui::SetNextItemWidth(160.0f);
    if (ImGui::BeginCombo(STR_C("Photo year"), yearlabel.c_str()))
    {
        if (ImGui::Selectable(STR_C("Newest"), config.year == 0))
        {
            config.year = 0;
            changed = true;
            persist = true;
        }
        for (int year = thisyear; year >= editor_orthophoto::oldest_year; --year)
        {
            if (ImGui::Selectable(std::to_string(year).c_str(), config.year == year))
            {
                config.year = year;
                changed = true;
                persist = true;
            }
        }
        ImGui::EndCombo();
    }
    item_tooltip("Newest: the newest photos of each place; a year: the newest taken up to the end of that year");
}

void editor_mode::render_orthophoto_picture(orthophoto_edit &Edit)
{
    auto &[config, changed, persist]{Edit};
    ImGui::SetNextItemWidth(160.0f);
    changed |= ImGui::SliderFloat(STR_C("Opacity"), &config.opacity, 0.0f, 1.0f, "%.2f");
    persist |= ImGui::IsItemDeactivatedAfterEdit();
    if (config.in_scene && ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", STR_C("In the scene the opacity is part of the textures: the tiles are read again from the cache\n"
                          "shortly after the slider stops, which takes a moment."));
    else if (false == config.in_scene)
        item_tooltip("0: the photos not seen at all, 1: they cover what's under them fully");

    render_orthophoto_year(Edit);

    if (ImGui::Checkbox(STR_C("4K tiles where available"), &config.hires))
    {
        changed = true;
        persist = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", STR_C("4096 px tiles (~6 cm/px) from the high-resolution orthophoto, for the tiles around the camera.\n"
                          "Areas it doesn't cover use the standard imagery. Each 4K tile takes ~85 MB of video memory."));
    if (false == config.hires)
        ImGui::TextDisabled("%s", STR_C("With the view zoomed in to 15 cm a pixel they come by themselves next to the camera"));
}

void editor_mode::render_orthophoto_cache(editor_orthophoto::statistics const &stats)
{
    if (stats.failed == 0)
        ImGui::Text(STR_C("Tiles: %d shown, %d loading, %d failed"), stats.resident, stats.loading, stats.failed);
    if (!editor_orthophoto::can_download())
        ImGui::TextDisabled("%s", STR_C("This build has no HTTP client, only cached tiles are shown"));
    ImGui::TextDisabled(STR_C("Cache: %s"), editor_orthophoto::cache_directory().c_str());
    if (ImGui::Button(STR_C("Clear cache")))
        m_orthophoto.clear_cache();
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", STR_C("Deletes downloaded tiles from disk. They are fetched again around the camera."));
    ImGui::SameLine();
    if (ImGui::Button(STR_C("Reload other sources")))
    {
        editor_foreign::reload();
        m_orthophoto.retry_failed();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip(STR_C("Reads the list of the sources beyond geoportal.gov.pl again (the services of other countries and the world-wide imagery and terrain): %s\n%s"),
                          editor_foreign::sources_file().c_str(), editor_foreign::status().c_str());
}

void editor_mode::render_orthophoto_ui()
{
    load_orthophoto_settings();

    orthophoto_edit edit{m_orthophoto.settings()};
    auto &[config, changed, persist]{edit};

    render_orthophoto_layer(edit);

    ImGui::Separator();
    render_orthophoto_origin(edit);

    ImGui::Separator();
    ImGui::SetNextItemWidth(160.0f);
    changed |= ImGui::SliderInt(STR_C("Distance (tiles)"), &config.radius, 0, editor_orthophoto::max_radius);
    persist |= ImGui::IsItemDeactivatedAfterEdit();
    item_tooltip("Tiles of 256 m shown each way from the tile under the camera, 0 to 10; the square they make is written beside the number");
    ImGui::SameLine();
    auto const span = static_cast<int>((2 * config.radius + 1) * m_orthophoto.tile_side());
    ImGui::TextDisabled("%d x %d m", span, span);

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
        render_orthophoto_look(edit);

        render_orthophoto_height(edit);
        ImGui::Spacing();

        render_orthophoto_picture(edit);

        ImGui::Separator();
        render_orthophoto_cache(stats);
        ImGui::TreePop();
    }

    if (changed)
        m_orthophoto.settings(config);
    if (persist)
        save_orthophoto_settings();

    ImGui::TextDisabled("%s", STR_C("Imagery: GUGiK, geoportal.gov.pl"));
    if (auto const credits{editor_foreign::credits(editor_foreign::kind::ortho)}; false == credits.empty())
        ImGui::TextDisabled(STR_C("Outside Poland: %s"), credits.c_str());
}

void editor_mode::draw_orthophoto()
{
    if (false == m_orthophoto.enabled() && std::ranges::none_of(m_wms, [](auto const &Layer) { return Layer->enabled(); }))
        return;
    // the camera was just published to the renderer (update_camera), so build the view from it rather than
    // from the renderer's previous frame; camera-relative rotation, same projection as the other overlays
    glm::dmat4 viewmatrix{1.0};
    Camera.SetMatrix(viewmatrix);
    auto const view = glm::mat4(glm::mat3(viewmatrix));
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

std::size_t editor_mode::orthophoto_failed_tiles() const
{
    if (false == m_orthophoto.enabled())
        return 0;
    auto const stats{m_orthophoto.stats()};
    return static_cast<std::size_t>(stats.failed + stats.area_failed);
}

void editor_mode::render_orthophoto_status()
{
    // with the status: the tiles which failed, why, and the button trying them again at once
    auto const count{orthophoto_failed_tiles()};
    auto text{format(STR_P("Photos: %zu tile not downloaded", "Photos: %zu tiles not downloaded", count), count)};
    if (auto const reason{m_orthophoto.last_failure()}; false == reason.empty())
        text += std::string{" ("} + STR(reason) + ")";
    ImGui::TextColored(ui_style::Ink(ImVec4(1.0f, 0.55f, 0.35f, 1.0f)), "%s", text.c_str());
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", STR_C("They're marked red in the view and tried again by themselves, later and later, up to 5 min apart"));
    ImGui::SameLine();
    ImGui::TextDisabled("%s", "\xc2\xb7");
    ImGui::SameLine();
    if (ImGui::SmallButton(STR_C("Retry##photos")))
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
    ImVec2 north_from;
    ImVec2 north_to;
    ImVec2 east_from;
    ImVec2 east_to;
    if (glm::dvec3 const eye{Camera.Pos}; false == projection.project(eye + glm::dvec3{0.0, 0.0, -80.0}, north_from) || false == projection.project(eye + glm::dvec3{0.0, 0.0, 80.0}, north_to) ||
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
    tiles_of_ground().tiles.clear();
    forget_ground_shapes();
}

void editor_mode::forget_ground_in(glm::dvec2 const &Min, glm::dvec2 const &Max)
{
    for (auto tile{tiles_of_ground().tiles.begin()}; tile != tiles_of_ground().tiles.end();)
    {
        glm::dvec2 const low{tile->first.first * ground_tile_size, tile->first.second * ground_tile_size};
        if (low.x <= Max.x && low.x + ground_tile_size >= Min.x && low.y <= Max.y && low.y + ground_tile_size >= Min.y)
            tile = tiles_of_ground().tiles.erase(tile);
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
    std::vector heights(side * side, 0.0);
    std::vector<char> found(side * side, 0);
    bool any = false;
    for (std::size_t iz = 0; iz < side; ++iz)
        for (std::size_t ix = 0; ix < side; ++ix)
        {
            auto const index = iz * side + ix;
            if (ground.height_at(low.x + static_cast<double>(ix) * step, low.y + static_cast<double>(iz) * step, std::numeric_limits<double>::max(), heights[index]))
            {
                found[index] = 1;
                any = true;
            }
        }
    // past the edge of the ground the chunk is carried on level with the nearest point of it
    if (any)
        fill_from_nearest(heights, found, side);
    else
        std::ranges::fill(heights, m_terrain_baseheight);
    auto const added = m_streamer.add_chunk(Key.first, Key.second, Spacing, [&low, &step, &cells, &heights, &side](double const X, double const Z) {
        auto const ix = static_cast<std::size_t>(std::clamp<long>(std::lround((X - low.x) / step), 0, cells));
        auto const iz = static_cast<std::size_t>(std::clamp<long>(std::lround((Z - low.y) / step), 0, cells));
        return static_cast<float>(heights[iz * side + ix]);
    }, Layer);
    if (added)
    {
        tiles_of_ground().tiles.clear();
        forget_ground_shapes();
    }
    return added;
}

void editor_mode::add_chunks_around(int const Count)
{
    if (false == ensure_terrain())
        return;
    auto const [centrex, centrez] = heightmap::chunk_at(Camera.Pos.x, Camera.Pos.z);
    auto const first = -(Count - 1) / 2;
    int made = 0;
    for (int dz = 0; dz < Count; ++dz)
        for (int dx = 0; dx < Count; ++dx)
            if (add_chunk_from_ground({centrex + first + dx, centrez + first + dz}, m_terrain_spacing))
                ++made;
    m_terrain_status = format(STR_C("%d chunks made"), made);
}

namespace
{
    // the neighbour of the chunk by its edge nearest to the point
    heightmap::chunk_key nearest_neighbour(heightmap::chunk_key const &key, glm::dvec3 const &world)
    {
        auto target = key;
        auto const low = heightmap::chunk_corner(key);
        double const west = world.x - low.x;
        double const east = heightmap::chunk_size - west;
        double const south = world.z - low.y;
        double const north = heightmap::chunk_size - south;
        if (double const nearest = std::min({west, east, south, north}); nearest == west)
            --target.first;
        else if (nearest == east)
            ++target.first;
        else if (nearest == south)
            --target.second;
        else
            ++target.second;
        return target;
    }
} // namespace

void editor_mode::click_terrain_chunk(glm::dvec3 const &world, bool const Shift)
{
    if (false == ensure_terrain())
        return;
    auto const key = heightmap::chunk_at(world.x, world.z);
    if (Shift)
    {
        if (m_streamer.exists(key))
        {
            m_streamer.remove_chunk(key.first, key.second);
            tiles_of_ground().tiles.clear();
            forget_ground_shapes();
            m_terrain_status = format(STR_C("Chunk %d,%d removed"), key.first, key.second);
        }
        return;
    }
    // a click on a chunk adds the neighbour by the nearest edge, a click outside fills the clicked place
    auto const target = m_streamer.exists(key) ? nearest_neighbour(key, world) : key;
    m_terrain_status = add_chunk_from_ground(target, m_terrain_spacing) ? format(STR_C("Chunk %d,%d made"), target.first, target.second) : std::string(STR_C("There's a chunk there already"));
}

void editor_mode::click_terrain_spacing(glm::dvec3 const &world)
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
}

void editor_mode::click_terrain_outline(glm::dvec3 const &world, bool const Shift)
{
    // the field from the cadastre: the parcel under the click, Shift adds the next one or takes one away
    if (m_terrain_tool == terrain_tool::fields && m_parcel_click)
    {
        parcel_fetch(world, {}, Shift);
        return;
    }
    if (Shift)
    {
        if (false == m_paint_outline.empty())
            m_paint_outline.pop_back();
        return;
    }
    m_paint_outline.push_back(placement_on_ground(world));
}

void editor_mode::click_grass_path(glm::dvec3 const &world, bool const Shift)
{
    // the path of the 3D grass: a point of it, Shift takes the last one back
    if (Shift)
    {
        if (false == m_grass_path_points.empty())
            m_grass_path_points.pop_back();
        return;
    }
    m_grass_path_points.push_back(placement_on_ground(world));
}

void editor_mode::click_terrain_water(glm::dvec3 const &world, bool const Shift)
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
}

void editor_mode::handle_terrain_click(bool const Shift)
{
    using enum terrain_tool;
    glm::dvec3 world;
    if (false == cursor_on_ground(world))
        return; // nothing under the cursor
    switch (m_terrain_tool)
    {
    case chunks:
        click_terrain_chunk(world, Shift);
        break;
    case spacing:
        click_terrain_spacing(world);
        break;
    case fill:
    case fields:
        click_terrain_outline(world, Shift);
        break;
    case grass:
        click_grass_path(world, Shift);
        break;
    case water:
        click_terrain_water(world, Shift);
        break;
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
        auto const dropping = [&Files, &Materials, &dropped](scene::shape_node const &Shape) {
            auto const &data = Shape.data();
            bool const drop = Files.contains(data.terrainfile) && Materials.contains(data.material);
            dropped += drop ? 1 : 0;
            return drop;
        };
        for (auto const &[key, section] : simulation::Region->all_sections())
        {
            std::erase_if(section->m_shapes, dropping);
            for (auto &cell : section->m_cells)
            {
                std::erase_if(cell.m_shapesopaque, dropping);
                std::erase_if(cell.m_shapestranslucent, dropping);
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
    std::map<std::string, std::uint16_t, std::less<>> lookup;
    auto const &references{scene::terrain_file::references()};
    for (std::size_t index = 0; index < references.size(); ++index)
    {
        ground_conversion::source source;
        source.file = references[index].file;
        source.reference = static_cast<std::uint16_t>(index + 1);
        source.first = conversion.triangles.size();
        source.good = scene::terrain_file::read_triangles(
            references[index],
            [&lookup, &conversion](std::string const &Material, std::array<glm::dvec3, 3> const &Triangle) {
                auto found{lookup.find(Material)};
                if (found == lookup.end())
                {
                    found = lookup.try_emplace(Material, static_cast<std::uint16_t>(conversion.names.size())).first;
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

struct editor_mode::chosen_ground
{
    std::vector<world_triangle> triangles;
    std::vector<std::uint16_t> materials;
    std::set<std::uint16_t> files;
};

struct editor_mode::ground_palette
{
    terrain_streamer &streamer;
    std::vector<std::string> const &names;
    // palette entries of the materials, added as they're needed
    std::map<std::uint16_t, std::uint16_t> palette{};

    std::uint16_t layer_of(std::uint16_t const Material)
    {
        if (auto const found{palette.find(Material)}; found != palette.end())
            return found->second;
        auto const layer{streamer.layer(names[Material])};
        palette.emplace(Material, layer);
        return layer;
    }
};

editor_mode::chosen_ground editor_mode::choose_ground(ground_conversion const &conversion)
{
    // the chosen triangles of the chosen files
    chosen_ground chosen;
    for (auto const &source : conversion.files)
    {
        if (false == source.good || false == source.chosen)
            continue;
        chosen.files.insert(source.reference);
        for (auto index = source.first; index < source.first + source.count; ++index)
        {
            if (false == conversion.chosen.contains(conversion.materials[index]))
                continue;
            chosen.triangles.push_back(conversion.triangles[index]);
            chosen.materials.push_back(conversion.materials[index]);
        }
    }
    return chosen;
}

namespace
{
    // the triangles reaching each chunk
    std::map<heightmap::chunk_key, std::vector<std::uint32_t>> chunk_buckets(std::span<world_triangle const> const triangles)
    {
        std::map<heightmap::chunk_key, std::vector<std::uint32_t>> buckets;
        for (std::uint32_t i = 0; i < triangles.size(); ++i)
        {
            auto const &t = triangles[i];
            // a triangle which only touches the edge of a chunk gives it nothing but the edge, which the chunk on the other side has
            auto const margin{1e-3};
            auto const [lowx, lowz]{heightmap::chunk_at(std::min({t[0].x, t[1].x, t[2].x}) + margin, std::min({t[0].z, t[1].z, t[2].z}) + margin)};
            auto const [highx, highz]{heightmap::chunk_at(std::max({t[0].x, t[1].x, t[2].x}) - margin, std::max({t[0].z, t[1].z, t[2].z}) - margin)};
            for (int x = lowx; x <= highx; ++x)
                for (int z = lowz; z <= highz; ++z)
                    buckets[{x, z}].push_back(i);
        }
        return buckets;
    }

    // the ground of one chunk, with the materials of its triangles
    struct chunk_ground
    {
        triangle_grid ground;
        std::vector<std::uint16_t> materials;
        glm::dvec2 low;
    };

    double constexpr no_ceiling{std::numeric_limits<double>::max()};

    // heights of the grid points; where there's no ground they're taken from the nearest point which has some. returns: false with no ground
    bool chunk_heights(chunk_ground const &Chunk, int const cells, std::vector<double> &heights)
    {
        double const cellsize = heightmap::chunk_size / cells;
        std::size_t const side = static_cast<std::size_t>(cells) + 1;
        heights.assign(side * side, 0.0);
        std::vector<char> found(side * side, 0);
        bool any = false;
        for (std::size_t iz = 0; iz < side; ++iz)
            for (std::size_t ix = 0; ix < side; ++ix)
            {
                auto const index = iz * side + ix;
                if (Chunk.ground.height_at(Chunk.low.x + static_cast<double>(ix) * cellsize, Chunk.low.y + static_cast<double>(iz) * cellsize, no_ceiling, heights[index]))
                {
                    found[index] = 1;
                    any = true;
                }
            }
        if (any)
            fill_from_nearest(heights, found, side);
        return any;
    }

    // the material on top at each paint sample. returns: the counts of the samples of the materials
    std::map<std::uint16_t, std::size_t> chunk_paint(chunk_ground const &Chunk, int const samples, std::vector<std::uint16_t> &paint)
    {
        std::size_t const paintside = static_cast<std::size_t>(samples) + 1;
        double const paintstep = heightmap::chunk_size / samples;
        paint.assign(paintside * paintside, 0);
        std::vector<char> painted(paintside * paintside, 0);
        std::map<std::uint16_t, std::size_t> counts;
        for (std::size_t iz = 0; iz < paintside; ++iz)
            for (std::size_t ix = 0; ix < paintside; ++ix)
            {
                double height;
                std::uint32_t triangle;
                if (false == Chunk.ground.height_at(Chunk.low.x + static_cast<double>(ix) * paintstep, Chunk.low.y + static_cast<double>(iz) * paintstep, no_ceiling, height, &triangle))
                    continue;
                auto const index = iz * paintside + ix;
                paint[index] = Chunk.materials[triangle];
                painted[index] = 1;
                ++counts[paint[index]];
            }
        if (counts.empty())
        {
            // the points of the grid hit the ground, the samples in between didn't; the nearest triangle covers the chunk
            counts[Chunk.materials.front()] = 1;
            std::ranges::fill(paint, Chunk.materials.front());
        }
        else
            fill_from_nearest(paint, painted, paintside);
        return counts;
    }

    // a chunk holds up to 8 materials, the ones covering the most; the rest is given to the one covering the most
    std::vector<std::pair<std::size_t, std::uint16_t>> chunk_ranking(std::map<std::uint16_t, std::size_t> const &counts)
    {
        std::vector<std::pair<std::size_t, std::uint16_t>> ranking;
        for (auto const &[material, count] : counts)
            ranking.emplace_back(count, material);
        std::ranges::sort(ranking, [](auto const &A, auto const &B) { return A.first > B.first; });
        if (ranking.size() > heightmap::max_chunk_layers)
            ranking.resize(heightmap::max_chunk_layers);
        return ranking;
    }
} // namespace

bool editor_mode::convert_chunk(heightmap::chunk_key const &key, std::span<std::uint32_t const> const Indices, chosen_ground const &Chosen, ground_palette &Palette)
{
    auto const low{heightmap::chunk_corner(key)};
    std::vector<world_triangle> local;
    std::vector<std::uint16_t> localmaterials;
    for (auto const i : Indices)
    {
        local.push_back(Chosen.triangles[i]);
        localmaterials.push_back(Chosen.materials[i]);
    }
    chunk_ground const chunk{triangle_grid(std::move(local), low - glm::dvec2{1.0}, low + glm::dvec2{heightmap::chunk_size + 1.0}), std::move(localmaterials), low};
    std::vector<double> heights;
    if (false == chunk_heights(chunk, heightmap::cells_for(m_terrain_spacing), heights))
        return false;
    auto const samples{heightmap::default_paint_samples};
    std::vector<std::uint16_t> paint;
    auto const ranking{chunk_ranking(chunk_paint(chunk, samples, paint))};

    auto data{heightmap::chunk_data::make_flat(key, m_terrain_spacing, 0.f)};
    for (std::size_t index = 0; index < data->heights.size(); ++index)
        data->heights[index] = static_cast<float>(heights[index]);
    std::map<std::uint16_t, std::size_t> slots;
    for (std::size_t slot = 0; slot < ranking.size(); ++slot)
    {
        data->layers[slot] = Palette.layer_of(ranking[slot].second);
        slots.emplace(ranking[slot].second, slot);
    }
    if (ranking.size() > 1)
    {
        auto const plane{paint.size()};
        data->paint = samples;
        data->weights.assign(plane * ranking.size(), 0);
        for (std::size_t index = 0; index < plane; ++index)
        {
            auto const slot{slots.find(paint[index])};
            data->weights[(slot != slots.end() ? slot->second : 0) * plane + index] = 255;
        }
    }
    return m_streamer.add_chunk(std::move(data));
}

std::set<scene::layer_handle> editor_mode::ground_layers(ground_conversion const &conversion, std::size_t &binary)
{
    std::set<scene::layer_handle> layers;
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
    return layers;
}

std::string editor_mode::convert_ground()
{
    auto const &conversion{m_ground_conversion};
    if (simulation::Region == nullptr || conversion.chosen.empty())
        return {};
    if (false == ensure_terrain())
        return STR_C("The heightmap terrain can't be opened");

    auto const chosen{choose_ground(conversion)};
    if (chosen.triangles.empty())
        return STR_C("The chosen files and materials have no triangles");
    auto const buckets{chunk_buckets(chosen.triangles)};
    ground_palette palette{m_streamer, conversion.names};
    std::size_t made = 0;
    std::size_t skipped = 0;
    for (auto const &[key, indices] : buckets)
    {
        if (m_streamer.exists(key))
        {
            ++skipped;
            continue;
        }
        if (convert_chunk(key, indices, chosen, palette))
            ++made;
    }
    forget_ground();

    // the converted ground goes from the scene, and from the text files on save
    std::set<material_handle> handles;
    for (auto const material : conversion.chosen)
        if (material < conversion.names.size())
            handles.insert(GfxRenderer->Fetch_Material(conversion.names[material]));
    auto const dropped = drop_terrain_shapes(chosen.files, handles);
    std::size_t binary = 0;
    auto const layers{ground_layers(conversion, binary)};
    auto const [erased, unwritable] = scene::Layers.erase_shapes(handles, &layers);
    auto summary = format(STR_C("Ground converted: %zu chunks of heightmap terrain made, %zu shapes taken out of the scene, %zu triangle nodes go from the terrain files on save"), made, dropped, erased);
    if (skipped > 0)
        summary += format(STR_C(", %zu chunks kept as there was terrain already"), skipped);
    if (unwritable > 0)
        summary += format(STR_C(", %zu nodes stay as their files can't be rewritten"), unwritable);
    if (binary > 0)
        summary += format(STR_C(". %zu of the files are binary (.btf) without their text: their triangles come back with the next load, until the files are taken out of the terrain directive"), binary);
    WriteLog("Editor: " + summary, logtype::generic);
    return summary;
}

struct editor_mode::save_pass
{
    bool catenarywritten{false};
    // the catenary (cantilevers on the poles) lives in files of its own; a file made in the editor needs the directive, in the file
    // of the layer it was made on (the scenario file when that layer can't take it)
    std::vector<std::string> catenarynew;
    // the catenary straight in the scenery files: the node entries of the changed ones go into the files of their layers anew
    scene::node_blocks catenaryblocks;
    std::vector<std::string> catenaryinline;
    std::vector<std::string> rootstatements;
    std::map<scene::layer_handle, std::vector<std::string>> statements;
    std::vector<std::string> trailing;
    bool terrainadded{false};
    std::string terrainrefused; // why the terrain is left out of the save
    bool controls{false};
    bool noses{false};
    std::size_t placed{0};
};

namespace
{
    bool same_catenary_file(std::string_view const A, std::string_view const B)
    {
        auto a{std::filesystem::path(A).lexically_normal().generic_string()};
        auto b{std::filesystem::path(B).lexically_normal().generic_string()};
        std::ranges::transform(a, a.begin(), [](unsigned char const C) { return static_cast<char>(std::tolower(C)); });
        std::ranges::transform(b, b.begin(), [](unsigned char const C) { return static_cast<char>(std::tolower(C)); });
        return a == b;
    }

    // the layer of the scenery file listed under the name, null_handle for none
    scene::layer_handle layer_of_file(std::string_view const file)
    {
        for (std::size_t layer = 1; layer <= scene::Layers.size(); ++layer)
            if (scene::Layers.listed(static_cast<scene::layer_handle>(layer)) && same_catenary_file(scene::Layers.layer(static_cast<scene::layer_handle>(layer)).name, file))
                return static_cast<scene::layer_handle>(layer);
        return null_handle;
    }
} // namespace

bool editor_mode::save_refused()
{
    if (scene::Layers.empty())
    {
        // without the sources tracked during the load there's no telling where the changes belong
        ui()->set_status(STR("The scenery wasn't opened for editing. Start the simulator with: -edit <scenery file>"), true);
        return true;
    }
    // the files a pull changed are read only by opening the scenery again: saved now, it would write over them as it holds them
    if (repositoryWindow.step == RepositoryStep::pull && repositoryWindow.pending.valid())
    {
        ui()->set_status(STR("A pull runs: wait for it to end before saving."), true);
        WriteLog("Editor: not saved, a pull runs", logtype::generic);
        return true;
    }
    if (repositoryWindow.reloadNeeded)
    {
        ui()->set_status(STR("A pull changed the files of the scenery: open it again before saving, or the save would undo what came in."), true);
        WriteLog("Editor: not saved, a pull changed the files of the scenery and it wasn't opened again", logtype::generic);
        return true;
    }
    return false;
}

bool editor_mode::catenary_names_valid()
{
    for (auto const &file : catenary_scene_new_files())
    {
        if (catenary_file_name_valid(file))
            continue;
        ui()->set_status(format(STR_C("The catenary in \"%s\" couldn't be saved: %s"), file.c_str(), STR_C("The name of the catenary file can't have spaces, ';', quotes, ':' or \"..\" in it, nor start with a slash: the directive including it couldn't read it")), true);
        return false;
    }
    return true;
}

bool editor_mode::gather_catenary_blocks(save_pass &Pass)
{
    Pass.catenaryblocks.kinds = {"suspension", "chain", "gantry", "anchor", "earthing", "disconnector", "substation"};
    for (auto const &file : catenary_scene_files())
    {
        if (false == catenary_scene_file_inline(file) || false == catenary_scene_file_changed(file))
            continue;
        auto const target{layer_of_file(file)};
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
        Pass.catenaryblocks.lines[target] = catenary_scene_entries(file);
        Pass.catenaryinline.push_back(file);
    }
    return true;
}

bool editor_mode::save_catenary_files(save_pass &Pass)
{
    if (false == catenary_scene_changed())
        return true;
    std::string message;
    if (false == catenary_scene_save(message))
    {
        ui()->set_status(format(STR_C("The catenary couldn't be saved: %s"), message.c_str()), true);
        return false;
    }
    Pass.catenarywritten = false == message.empty();
    WriteLog("Editor: catenary written: " + message, logtype::generic);
    return true;
}

bool editor_mode::save_heightmap(save_pass &Pass, std::string &Error)
{
    if (false == m_streamer.active())
        return true;
    if (false == m_streamer.save(&Error))
    {
        if (false == m_streamer.save_refused())
            return false;
        Pass.terrainrefused = std::move(Error);
        return true;
    }
    if (false == scene::Layers.terrain_directive())
    {
        auto const directive{"heightmap_terrain " + m_streamer.name() + " endheightmap_terrain"};
        if (auto const layer{output_layer("teren")}; layer != null_handle)
            Pass.statements[layer].push_back(directive);
        else
            Pass.rootstatements.push_back(directive);
    }
    return true;
}

void editor_mode::add_catenary_directives(save_pass &Pass)
{
    for (auto const &file : catenary_scene_new_files())
    {
        if (auto const layer{static_cast<scene::layer_handle>(catenary_scene_file_layer(file))}; layer > 1 && scene::Layers.accepts(layer))
            Pass.statements[scene::Layers.resolve(layer)].emplace_back("catenary " + file + " endcatenary");
        else
            Pass.rootstatements.emplace_back("catenary " + file + " endcatenary");
        Pass.catenarynew.push_back(file);
    }
}

void editor_mode::mark_scenery_state()
{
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
}

void editor_mode::insert_starter_vehicle(std::span<std::string const> const trailing)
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

void editor_mode::settle_saved(save_pass const &Pass, scene::save_result const &result)
{
    if (false == result.success)
        return;
    for (auto const &file : Pass.catenaryinline)
        catenary_scene_file_saved(file);
    catenary_saved();
    journal_saved(result.files, result.previous);
    journal_stored(result.stored);
    // with the terrain left out there's still something to save, the editor asks before it's closed
    if (Pass.terrainrefused.empty())
        mark_saved();
    if (Pass.controls)
        m_turntable_included = true;
    if (Pass.noses)
        m_nose_included = true;
    if (Pass.placed > 0)
        m_vehicle.trainsets_written();
    if (Pass.placed == 0 && Pass.trailing.size() == 3)
        insert_starter_vehicle(Pass.trailing);
    if (Pass.terrainadded)
        scene::Layers.terrain_directive(true);
    for (auto const &file : Pass.catenarynew)
        catenary_scene_file_included(file);
}

void editor_mode::tell_saved(save_pass const &Pass, scene::save_result const &result)
{
    WriteLog("Editor: " + result.message, logtype::generic);
    if (result.success && false == Pass.terrainrefused.empty())
        ui()->set_status(format(STR_C("The scenery is saved, the changes of its terrain aren't: %s. Repair the file and load the scenery again. With the file moved away the terrain is saved anew, without the layers, waters, embankments and grass described in it"), Pass.terrainrefused.c_str()), true);
    else
        ui()->set_status(result.message, false == result.success);
}

bool editor_mode::save()
{
    if (save_refused())
        return false;
    first_step_done(first_step::save);
    auto const started{std::chrono::steady_clock::now()};

    // what can refuse the save is checked before anything is written, and the catenary files go first, all of them or none:
    // a save refused there leaves the files on the disk as they were
    if (false == catenary_names_valid())
        return false;
    save_pass pass;
    if (false == gather_catenary_blocks(pass))
        return false;
    // the files the save writes by itself beside the layers go to the journal by their content before and after it, also when a
    // later step of the save fails: they are written then, and the next save wouldn't write them again
    auto const beside{scenery_journal::Take(Global.asCurrentSceneryPath, filesBesideLayers())};
    auto const journal_beside = [this, &beside]() {
        std::vector<std::string> files;
        std::vector<std::optional<std::string>> previous;
        for (auto &written : scenery_journal::Written(Global.asCurrentSceneryPath, beside))
        {
            files.emplace_back(std::move(written.name));
            previous.emplace_back(std::move(written.before));
        }
        journal_saved(files, previous);
    };
    if (false == save_catenary_files(pass))
        return false;

    // the heightmap terrain is kept in files of its own, the scenery only needs the directive which loads it, in a layer of its own
    if (std::string error; false == save_heightmap(pass, error))
    {
        journal_beside();
        if (pass.catenarywritten)
            ui()->set_status(format(STR_C("The terrain couldn't be saved: %s. The catenary files are written already, the scenery files aren't: save again once it's fixed"), error.c_str()), true);
        else
            ui()->set_status(format(STR_C("The terrain couldn't be saved: %s"), error.c_str()), true);
        return false;
    }

    pass.terrainadded = false == pass.rootstatements.empty() || false == pass.statements.empty();
    if (m_profile.changed)
        profile_store();
    setup_store();
    switch_store::tidy();
    switch_store::settle();
    infra_store();
    add_catenary_directives(pass);
    m_srk.store();
    mark_scenery_state();
    pass.controls = turntable_controls(pass.rootstatements);
    pass.noses = nose_controls(pass.rootstatements);
    pass.placed = m_vehicle.trainset_lines(pass.trailing);
    if (pass.placed == 0)
        starter_trainset(pass.trailing);
    auto const result = scene::Layers.save(pass.rootstatements, pass.trailing, pass.statements, &pass.catenaryblocks);
    journal_beside();
    settle_saved(pass, result);
    model_saved(result.success);
    if (false == result.success && (pass.catenarywritten || m_streamer.active()))
    {
        // the files of the terrain and of the catenary went before the scenery files
        ui()->set_status(format("%s %s", result.message.c_str(), STR_C("Files of the terrain or of the catenary may be written already, the scenery files aren't: save again once it's fixed")), true);
        WriteLog("Editor: " + result.message, logtype::generic);
        return false;
    }
    tell_saved(pass, result);
    // what closes the editor or takes the scenery as saved after this one doesn't, with the terrain left out
    auto const saved{result.success && pass.terrainrefused.empty()};
    WriteLog(std::format("Editor: the save took {:.0f} ms", std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count()), logtype::generic);
    // a scenario stored only loads from its packages and its stored scenario as saved, with no caches: nothing to compile
    if (false == result.success || Global.SceneryFile.empty()
        || world_source::StoredOnly(Global.asCurrentSceneryPath, Global.SceneryFile, [](std::string const &path) { return FileOnDisk(path); }))
    {
        return saved;
    }
    if (false == result.packages.empty())
    {
        // the packages saved into hold the maps alone: the compiler makes the caches from them
        sourceCompile.Start(Global.SceneryFile);
    }
    else if (Global.world_source)
    {
        // the caches patched from the edits of the save; the compiler makes them anew when the patch doesn't make them all
        auto const direct{editor_direct_cache::Run(result, sourceCompile.Running())};
        WriteLog("Editor: " + direct.text, logtype::generic);
        if (false == direct.complete)
            sourceCompile.Start(Global.SceneryFile);
    }
    return saved;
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
    for (auto &[entryFirst, entrySecond] : Snapshot.directives)
    {
        auto current = scene::Layers.directive(entryFirst);
        if (current.empty() || scene::Layers.instance(entryFirst).dead)
        {
            ++gone;
            continue;
        }
        set_include_directive(entryFirst, entrySecond);
        entrySecond = std::move(current);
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
    if (std::vector<std::string> values; scene::Layers.tracked(Instance) && editor_includes::parse_directive(Directive, file, values) && scene::Layers.instance(Instance).file != nullptr &&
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

bool editor_mode::include_values_fit()
{
    for (auto const &value : m_include.values)
    {
        if (value == "end" || value.find_first_of("\"\r\n") != std::string::npos)
        {
            // either would cut the directive short
            ui()->set_status(STR_C("A parameter of an include can't be \"end\", or have a quotation mark in it"), true);
            select_include(m_instance); // back to the values of the directive
            return false;
        }
    }
    return true;
}

void editor_mode::follow_signal_plate(std::string const &before)
{
    if (m_include.info.signal_kind.empty()
     || std::ranges::none_of(m_include.info.parameters, [](auto const &Parameter) { return Parameter.id == 6 && Parameter.role == "texture"; }))
        return;
    // the drawn plate of a signal follows its name; a plate picked from the textures stays, and so does a drawn one given
    // another name by hand. While the name is cleared or one the plate can't carry, the plate keeps the last name, and
    // follows again once a usable name is typed. No plate, or the texture named like the signal the editor gave before the
    // plates were drawn, become the drawn one. The look, the index and the m of the plate go with it
    std::string file;
    std::vector<std::string> previous;
    if (false == editor_includes::parse_directive(before, file, previous) || previous.size() < 6 || m_include.values.size() < 6)
        return;
    auto const look{signal_plate_style(previous[5])};
    auto const carried = [&look](std::string const &Name) { return Name != "none" && signal_plate_drawn(signal_plate(Name, look)); };
    if (previous[0] != m_include.values[0] && m_include.values[5] == previous[5] && carried(m_include.values[0])
     && (previous[5] == signal_plate(previous[0], look) || (false == carried(previous[0]) && signal_plate_drawn(previous[5])) || signal_plate_blank(previous[0], previous[5])))
        m_include.values[5] = signal_plate(m_include.values[0], look);
}

editor_mode::changed_signal editor_mode::signal_change(std::string const &before)
{
    changed_signal change;
    // the signal templates known, though no signal tool looked for them yet
    if (m_include.info.category == "signal")
        signal_scan(true);
    if (m_include.info.signal_read.empty() && signal_template_of(m_include.target) == nullptr)
        return change;
    std::string file;
    std::vector<std::string> previous;
    if (false == editor_includes::parse_directive(before, file, previous))
        return change;
    if (false == m_include.info.signal_read.empty())
    {
        change.read_before = editor_includes::substitute(m_include.info.signal_read, previous);
        change.read_after = editor_includes::substitute(m_include.info.signal_read, m_include.values);
    }
    if (previous.size() >= 4 && false == m_include.values.empty() && previous.front() != m_include.values.front())
    {
        change.name_before = previous.front();
        change.standing = scene::Layers.instance(m_instance).context.offset + glm::dvec3{std::strtod(previous[1].c_str(), nullptr), std::strtod(previous[2].c_str(), nullptr), std::strtod(previous[3].c_str(), nullptr)};
    }
    return change;
}

void editor_mode::apply_include()
{
    if (m_instance == 0 || false == m_include.issue.empty())
        return;
    if (false == include_values_fit())
        return;
    auto before = scene::Layers.directive(m_instance);
    follow_signal_plate(before);
    auto const directive = editor_includes::compose_directive(m_include.target, m_include.values);
    if (directive == before)
        return;
    auto const [read_before, read_after, name_before, standing]{signal_change(before)};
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

void editor_mode::place_include(std::string const &File, functions_panel::rotation_mode const RotationMode, float const FixedRotation)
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
    auto const [models, others] = simulation::State.preview_include(directive, context, layer, instance);

    EditorSnapshot snap;
    snap.instance = instance;
    snap.node_name = File;
    m_history.push_back(std::move(snap));
    g_redo.clear();
    select_include(instance);

    ui()->set_status(format(STR_C("\"%s\" placed in layer \"%s\", models shown: %d"), info.name.c_str(), scene::Layers.layer(layer).name.c_str(), static_cast<int>(models)) +
                     (others > 0 ? format(STR_C(", other statements of the template, working once the scenery is saved and loaded again: %d"), static_cast<int>(others)) : std::string{}));
}

bool editor_mode::drive_nearest_vehicle()
{
    // the same search F5 makes in the free camera of the driving, around the camera of the editor
    auto const *dynamic{std::get<TDynamicObject *>(simulation::Region->find_vehicle(Camera.Pos, 50, false, false))};
    if (dynamic == nullptr)
    {
        ui()->set_status(STR("No vehicle within 50 m of the camera"), true);
        return false;
    }
    // entered at the start of the driving (driver_mode::update), as after "Place and drive"
    Global.editor_enter_vehicle = dynamic->name();
    WriteLog("Editor: driving " + dynamic->name(), logtype::generic);
    Application.pop_mode();
    return true;
}

void editor_mode::export_scenery()
{
    // the models of the tiles of the surroundings streamed around the camera are made only near it and go into no table: the export would
    // leave them out
    if (simulation::StreamedTiles() != 0)
    {
        ui()->set_status(STR("The scenery isn't exported: the models of its surroundings are streamed around the camera (world.load.tiles). Load it in the editor to export it"), true);
        return;
    }
    // hiding a layer clears the visibility flag of its nodes, and the flag is a part of exported node data.
    // show the hidden layers for the duration of the export, so the files get the visibility defined in the scenery
    auto const hiddenlayers = scene::Layers.hidden();
    for (auto const layer : hiddenlayers)
        scene::Layers.visible(layer, true);

    simulation::State.export_as_text(Global.SceneryFile);

    for (auto const layer : hiddenlayers)
        scene::Layers.visible(layer, false);
}

bool editor_mode::exportScn()
{
    auto const *maps{dynamic_cast<world_source_editor::MapStore const *>(scene::Layers.Store())};
    if (maps == nullptr || Global.SceneryFile.empty())
        return false;
    std::size_t files{0};
    std::filesystem::path const target{"export"};
    if (auto const failure{maps->Export(Global.SceneryFile, target / Global.asCurrentSceneryPath, files)}; false == failure.empty())
    {
        WriteLog(std::format("Editor: export to .scn failed: {}", failure), logtype::generic);
        ui()->set_status(format(STR_C("Export to .scn failed: %s"), failure.c_str()), true);
        return false;
    }
    WriteLog(std::format(R"(Editor: exported to .scn, {} files into "{}")", files, (target / Global.asCurrentSceneryPath).generic_string()), logtype::generic);
    ui()->set_status(format(STR_C("Exported to .scn: %zu files in the folder %s"), files, (target / Global.asCurrentSceneryPath).generic_string().c_str()));
    return true;
}

void editor_mode::terrain_brush_sync(bool const Store)
{
    auto const index = [](terrain_tool const Tool) { return static_cast<int>(Tool); };
    if (m_terrain_tool != m_terrain_brush_of)
    {
        // the brush of the tool left is kept, the one of the tool chosen is taken; a tool not set up yet takes over the brush as it is
        if (m_terrain_brush_of != terrain_tool::none)
            EditorSettings.terrain_brush(index(m_terrain_brush_of), m_terrain_brush_radius, m_terrain_brush_strength);
        float radius;
        if (float strength; m_terrain_tool != terrain_tool::none && EditorSettings.terrain_brush_stored(index(m_terrain_tool), radius, strength))
        {
            m_terrain_brush_radius = std::clamp(radius, 0.5f, 500.0f);
            m_terrain_brush_strength = std::clamp(strength, 0.05f, 50.0f);
        }
        if (m_terrain_brush_of != terrain_tool::none)
            EditorSettings.save();
        m_terrain_brush_of = m_terrain_tool;
        return;
    }
    if (Store && m_terrain_tool != terrain_tool::none)
    {
        EditorSettings.terrain_brush(index(m_terrain_tool), m_terrain_brush_radius, m_terrain_brush_strength);
        EditorSettings.save();
    }
}

void editor_mode::handle_terrain_brush(double Deltatime)
{
    terrain_brush_sync();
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
        tiles_of_ground().tiles.clear();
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

void editor_mode::render_grass_kinds()
{
    auto const &kinds = m_streamer.grass_kinds();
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
}

void editor_mode::render_grass_kind_edit()
{
    auto const &kinds = m_streamer.grass_kinds();
    // the chosen kind, given to the palette once a field is left
    if (m_grass_edit_of != m_grass_kind || false == m_grass_edit_active)
    {
        m_grass_edit = kinds[m_grass_kind];
        m_grass_edit_of = m_grass_kind;
    }
    auto &kind = m_grass_edit;
    bool changed = false;
    bool active = false;
    auto const field = [&changed, &active](bool const Edited) {
        changed |= ImGui::IsItemDeactivatedAfterEdit() || (Edited && false == ImGui::IsItemActive());
        active |= ImGui::IsItemActive();
    };
    std::array<char, 64> name;
    *std::format_to_n(name.data(), std::ssize(name) - 1, "{}", kind.name).out = '\0';
    ImGui::SetNextItemWidth(160.0f);
    if (ImGui::InputText(STR_C("Name##grass"), name.data(), name.size()))
        kind.name = name.data();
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

void editor_mode::render_grass_ui()
{
    auto const &kinds = m_streamer.grass_kinds();
    if (kinds.empty())
        ImGui::TextWrapped("%s", STR_C("No kinds of grass yet. Add one of the presets below; the first stroke of the brush adds a meadow."));
    m_grass_kind = std::clamp(m_grass_kind, 0, std::max(0, static_cast<int>(kinds.size()) - 1));
    render_grass_kinds();
    if (false == kinds.empty())
        render_grass_kind_edit();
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
        ImGui::TextColored(ui_style::Ink(ImVec4(1.0f, 0.8f, 0.3f, 1.0f)), "%s", STR_C("The grass isn't drawn: gfx.grass is off"));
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
        tiles_of_ground().tiles.clear();
        forget_ground_shapes();
    }
    m_terrain_status = format(STR_P("%zu chunk removed, Ctrl+Z brings it back", "%zu chunks removed, Ctrl+Z brings them back", removed), removed);
}

void editor_mode::convert_selected_chunks()
{
    // with 0.5 m spacing the paint can be as fine, the other spacings keep a sample per metre
    int paint{0};
    if (m_terrain_convert_paint)
        paint = m_terrain_convert_spacing < 0.75f ? heightmap::default_paint_samples * 2 : heightmap::default_paint_samples;
    std::size_t converted = 0;
    for (auto const &[keyFirst, keySecond] : m_terrain_selection)
        if (m_streamer.spacing(keyFirst, keySecond, m_terrain_convert_spacing, paint))
            ++converted;
    if (converted > 0)
    {
        tiles_of_ground().tiles.clear();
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
    auto *model = dynamic_cast<TAnimModel *>(m_node);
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
    auto const [firstx, firstz] = heightmap::chunk_at(lo.x, lo.y);
    auto const [lastx, lastz] = heightmap::chunk_at(hi.x, hi.y);
    for (int cz = firstz; cz <= lastz; ++cz)
        for (int cx = firstx; cx <= lastx; ++cx)
            add_chunk_from_ground({cx, cz}, m_terrain_spacing);
    m_streamer.reshape(lo, hi, [&surface](double X, double Z, float &Height) {
        double y;
        if (false == surface.height_at(X, Z, std::numeric_limits<double>::max(), y))
            return false;
        Height = static_cast<float>(y);
        return true;
    });
    tiles_of_ground().tiles.clear();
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
        for (editor_terrain const *terrain : terrains)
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
    // origin in the included file. The name of the scenery is kept in lower case, the file may have capitals in its name; a scenario
    // stored only is read from its stored scenario (georeference::SceneryStream())
    std::vector files{Global.SceneryFile};
    for (std::size_t index = 0; index < files.size() && false == m_georeference; ++index)
        read_georeference(files, index);
}

// looks for the origin in the first lines of a file of the scenery; the files the scenery file itself includes are added
// to the ones to look in (one level down only)
void editor_mode::read_georeference(std::vector<std::string> &Files, std::size_t const Index)
{
    auto const stream{georeference::SceneryStream(Files[Index])};
    georeference::IncludeScanner includes;
    std::string line;
    for (int count = 0; count < 200 && std::getline(*stream, line); ++count)
    {
        auto const name{includes.Take(line)};
        auto const mark = line.find("//$g");
        if (mark == std::string::npos)
        {
            if (Index == 0 && Files.size() < 8 && false == name.empty())
                Files.emplace_back(name);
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
            m_georeference_line += " (" + std::filesystem::path{Files[Index]}.filename().string() + ")";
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
    if (ImGui::MenuItem(STR_C("Go to..."), nullptr, m_goto_open))
        m_goto_open = !m_goto_open;
    ui::rest_description(STR_C("A window which takes the camera to a point clicked on the map of Poland, to a town or village found by name, or to a place of the camera kept next to the scenery."));
    ImGui::Separator();
    command_menu_item(orthophoto);
    command_menu_item(orthophoto_first);
    command_menu_item(orthophoto_settings);
    ImGui::Separator();
    command_menu_item(project_setup);
    ImGui::EndMenu();
}

bool editor_mode::map_underlay::controls()
{
	m_mode.load_orthophoto_settings(); // the origin of the scenery, as the orthophoto has it
	auto const &origin{m_mode.m_orthophoto.settings()};
	return m_mode.m_map_underlay.controls(origin.north != 0.0 || origin.east != 0.0);
}

void editor_mode::map_underlay::draw(ImDrawList &Drawlist, std::function<ImVec2(glm::dvec2 const &)> const &Screen, glm::dvec2 const &Low, glm::dvec2 const &High, double const Scale)
{
	auto const &origin{m_mode.m_orthophoto.settings()};
	m_mode.m_map_underlay.draw(Drawlist, editor_minimap::view{origin.north, origin.east, Low, High, Scale, Screen});
}

std::string editor_mode::map_underlay::status()
{
	return m_mode.m_map_underlay.status();
}

void editor_mode::map_underlay::release()
{
	m_mode.m_map_underlay.release();
}

// the settings of the orthophoto, floating (Jan 2026-12-06: at the bottom of the layers window nobody could find them); it doesn't dock,
// so it can't get lost in the layout
void editor_mode::render_orthophoto_window()
{
    if (false == m_orthophoto_window)
        return;
    ImGui::SetNextWindowSize(ImVec2(480.0f * Global.ui_scale, 640.0f * Global.ui_scale), ImGuiCond_FirstUseEver);
    if (ImGui::Begin((std::string(STR_C("Orthophoto settings...")) + "###orthophotosettings").c_str(), &m_orthophoto_window, ImGuiWindowFlags_NoDocking))
    {
        m_orthophoto_frame = ImGui::GetFrameCount();
        render_orthophoto_ui();
    }
    ImGui::End();
}

bool editor_mode::orthophoto_settings_open() const
{
    // drawn in this frame or in the last one
    return ImGui::GetCurrentContext() != nullptr && ImGui::GetFrameCount() - m_orthophoto_frame <= 1;
}

namespace
{
    struct wms_list_change
    {
        int moved{-1};
        int removed{-1};
        bool save{false};
    };

    void render_wms_row(int const i, std::vector<editorSettings::wms_layer> &stored, wms_list_change &Change)
    {
        auto &[moved, removed, save]{Change};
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
} // namespace

void editor_mode::arrange_wms_layers(int const moved, int const removed)
{
    auto &stored{EditorSettings.wms_layers()};
    if (moved >= 0)
    {
        std::swap(stored[static_cast<std::size_t>(moved)], stored[static_cast<std::size_t>(moved) + 1]);
        if (moved + 1 < static_cast<int>(m_wms.size()))
            std::swap(m_wms[static_cast<std::size_t>(moved)], m_wms[static_cast<std::size_t>(moved) + 1]);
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
    }
}

void editor_mode::render_orthophoto_row()
{
    ImGui::PushID("orthophoto");
    if (bool enabled{m_orthophoto.enabled()}; ImGui::Checkbox("##visible", &enabled))
        choose_orthophoto(enabled);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", STR_C("Aerial imagery of geoportal.gov.pl under the scenery, laid out by the origin of the scenery"));
    ImGui::SameLine();
    ImGui::AlignTextToFramePadding();
    ImGui::TextUnformatted(STR_C("Orthophoto (geoportal.gov.pl)"));
    ImGui::SameLine();
    if (ImGui::SmallButton(STR_C("Orthophoto settings...")))
        m_orthophoto_window = true;
    ImGui::PopID();
}

void editor_mode::render_base_layers()
{
    auto &stored{EditorSettings.wms_layers()};
    // the WMS layers of the user's, the top one first, each drawn over the ones under it
    wms_list_change change;
    for (int i = 0; i < static_cast<int>(stored.size()); ++i)
        render_wms_row(i, stored, change);
    // a layer swapped with the one under it, or one taken away; the ones of the view go along
    auto const moved{change.moved + 1 < static_cast<int>(stored.size()) ? change.moved : -1};
    arrange_wms_layers(moved, change.removed);
    if (change.save || moved >= 0 || change.removed >= 0)
        EditorSettings.save();

    // the orthophoto at the bottom, its settings in a window of their own
    render_orthophoto_row();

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

namespace
{
    void render_wms_service(editor_orthophoto::service_info const &info)
    {
        ImGui::PushTextWrapPos(0.0f);
        if (false == info.error.empty())
            ImGui::TextColored(ui_style::Ink(ImVec4(1.0f, 0.45f, 0.4f, 1.0f)), STR_C("The service can't be read: %s"), info.error.c_str());
        if (false == info.title.empty())
            ImGui::TextUnformatted(info.title.c_str());
        if (false == info.terms.empty())
        {
            ImGui::TextUnformatted(STR_C("Terms of the service:"));
            ImGui::TextDisabled("%s", info.terms.c_str());
        }
        if (false == info.puwg && false == info.layers.empty())
            ImGui::TextColored(ui_style::Ink(ImVec4(1.0f, 0.75f, 0.2f, 1.0f)), "%s", STR_C("The service doesn't draw in PUWG 1992 (EPSG:2180), the editor can't lay it out"));
        ImGui::PopTextWrapPos();
    }

    void render_wms_ticks(editor_orthophoto::service_info const &info, std::string_view const filter, std::span<char> const ticks)
    {
        ImGui::BeginChild("##layers", ImVec2(0.0f, std::min(200.0f, ImGui::GetFrameHeightWithSpacing() * static_cast<float>(info.layers.size()) + 4.0f)), true);
        for (std::size_t i = 0; i < info.layers.size(); ++i)
        {
            auto const &[name, title]{info.layers[i]};
            auto const label{title.empty() || title == name ? name : title + " (" + name + ")"};
            if (false == filter.empty() && ToLower(label).find(filter) == std::string::npos)
                continue;
            bool ticked{ticks[i] != 0};
            ImGui::PushID(static_cast<int>(i));
            if (ImGui::Checkbox(label.c_str(), &ticked))
                ticks[i] = ticked ? 1 : 0;
            ImGui::PopID();
        }
        ImGui::EndChild();
    }

    // the names of the layers ticked, as the service takes them
    std::string ticked_wms_layers(editor_orthophoto::service_info const &info, std::span<char const> const ticks)
    {
        std::string layers;
        for (std::size_t i = 0; i < info.layers.size(); ++i)
            if (ticks[i] != 0)
                layers += (layers.empty() ? "" : ",") + info.layers[i].first;
        return layers;
    }
} // namespace

void editor_mode::add_wms_layer(editor_orthophoto::service_info const &info, std::string const &layers)
{
    auto &adding{m_wms_adding};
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

void editor_mode::render_wms_offer()
{
    auto &adding{m_wms_adding};
    if (false == adding.info.has_value())
        return;
    auto const &info{*adding.info};
    render_wms_service(info);
    if (info.layers.empty())
        return;
    ImGui::SetNextItemWidth(-1.0f);
    ImGui::InputTextWithHint("##filter", STR_C("Filter the layers"), adding.filter.data(), adding.filter.size());
    auto const filter{ToLower(adding.filter.data())};
    render_wms_ticks(info, filter, adding.ticked);
    auto const layers{ticked_wms_layers(info, adding.ticked)};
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
        add_wms_layer(info, layers);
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
    if (std::string const url{adding.url.data()}; (ImGui::Button(STR_C("Read the layers")) || entered) && false == adding.reading.valid() && false == url.empty())
    {
        adding.info.reset();
        adding.ticked.clear();
        adding.service = url;
        std::packaged_task<editor_orthophoto::service_info()> reading{[url, closing = &adding.closing]() { return editor_orthophoto::describe(url, [closing]() { return closing->load(); }); }};
        adding.reading = reading.get_future();
        adding.worker = std::jthread{std::move(reading)};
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
    render_wms_offer();
    ImGui::TreePop();
    ImGui::PopID();
}

void editor_mode::update_wms_layers()
{
    auto const &stored{EditorSettings.wms_layers()};
    // a layer added or removed: the ones of the view made again, as the settings have them
    if (false == std::ranges::equal(m_wms, stored, [](auto const &Layer, auto const &Entry) { return Layer->settings().service == Entry.url && Layer->settings().layers == Entry.layers; }))
    {
        for (auto const &layer : m_wms)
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
        if (auto config{layer.settings()}; config.north != base.north || config.east != base.east || config.radius != base.radius || config.drape != base.drape || config.lift != base.lift || config.height != base.height ||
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

// View > Catenary: what the overlay of the catenary tool draws (application/editormodecatenary.cpp)
void catenary_view_menu();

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
        render_camera_settings();
        ImGui::EndMenu();
    }
    command_menu_item(track_labels);
    command_menu_item(show_lanes);
    command_menu_item(cursor_capture);
    command_menu_item(context_card);
    command_menu_item(structure_gauge);
    command_menu_item(wireframe);
    catenary_view_menu();
    // the windows of the renderer settings (headlights, light clusters, sun shadows, weather, particles, sky and exposure, instance
    // culling, pickbuffer), each on its own as in Windows > Renderer of the driving mode, here without the debug mode (Jan 2026-12-06)
    if (ImGui::BeginMenu(STR_C("Renderer settings")))
    {
        gfx::debug_windows_menu();
        ImGui::EndMenu();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", STR_C("The windows of the renderer settings that used to open together with the headlight configuration, each on its own"));
    ImGui::Separator();
    command_menu_item(weather_time);
    ImGui::EndMenu();
}

void editor_mode::render_environment_window()
{
    if (false == m_environment_open)
        return;
    ImGui::SetNextWindowSize(ImVec2(420.0f * Global.ui_scale, 0.0f), ImGuiCond_FirstUseEver);
    if (ImGui::Begin((std::string(STR_C("Weather and time")) + "###environment").c_str(), &m_environment_open, ImGuiWindowFlags_NoCollapse))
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
        // the names of the period, season and weather end with a colon, being keys of other lookups
        auto const name = [](std::string Text) {
            if (false == Text.empty() && Text.back() == ':')
                Text.pop_back();
            return Text;
        };
        auto const &time{simulation::Time.data()};
        auto minute{time.wHour * 60 + time.wMinute};
        if (auto const clock{format("%02d:%02d (%s)", time.wHour, time.wMinute, name(Global.Period).c_str())}; ImGui::SliderInt((std::string(STR_C("Time of day")) + "###timeofday").c_str(), &minute, 0, 1439, clock.c_str()))
            set_date_time(static_cast<int>(std::round(Global.fMoveLight)), std::clamp(minute, 0, 1439));
        auto yearday{Global.fMoveLight};
        if (auto const day{format("%.0f (%s)", Global.fMoveLight, name(Global.Season).c_str())}; ImGui::SliderFloat((std::string(STR_C("Day of the year")) + "###dayofyear").c_str(), &yearday, 0.0f, 364.0f, day.c_str()))
            set_date_time(static_cast<int>(std::round(std::clamp(yearday, 0.0f, 365.0f))), time.wHour * 60 + time.wMinute);
        ImGui::Separator();
        auto visibility{std::log(Global.fFogEnd)};
        if (auto const fog{format("%.0f m", Global.fFogEnd)}; ImGui::SliderFloat((std::string(STR_C("Visibility")) + "###visibility").c_str(), &visibility, std::log(10.0f), std::log(50000.0f), fog.c_str()))
        {
            Global.fFogEnd = std::clamp(std::exp(visibility), 10.0f, 50000.0f);
            simulation::Environment.compute_weather();
        }
        auto overcast{Global.Overcast};
        if (auto const clouds{format("%.2f (%s)", Global.Overcast, name(Global.Weather).c_str())}; ImGui::SliderFloat((std::string(STR_C("Clouds")) + "###overcast").c_str(), &overcast, 0.0f, 2.0f, clouds.c_str()))
        {
            Global.Overcast = std::clamp(overcast, 0.0f, 2.0f);
            simulation::Environment.compute_weather();
        }
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("%s", STR_C("Up to 1 the sky clouds over, past it rain or snow falls, by the air temperature"));
        auto temperature{Global.AirTemperature};
        if (auto const air{format("%.1f °C", Global.AirTemperature)}; ImGui::SliderFloat((std::string(STR_C("Air temperature")) + "###airtemperature").c_str(), &temperature, -35.0f, 40.0f, air.c_str()))
        {
            Global.AirTemperature = std::clamp(temperature, -35.0f, 40.0f);
            simulation::Environment.compute_weather();
            catenary_scene_temperature_later(); // ciężary kotwień i wysięgniki idą za temperaturą po kawałku (catenary_scene_frame)
        }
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
    if (false == ImGui::IsPopupOpen(STR_C("New scenery##restart")))
        return;
    // in the middle of the view, between the rail and the palette
    ImGui::SetNextWindowPos(ImVec2((editor_ui::view_min().x + editor_ui::view_max().x) * 0.5f, (editor_ui::view_min().y + editor_ui::view_max().y) * 0.5f), ImGuiCond_Appearing, ImVec2(0.5f, 0.5f));
    if (false == ImGui::BeginPopupModal(STR_C("New scenery##restart"), nullptr, ImGuiWindowFlags_AlwaysAutoResize))
        return;
    ImGui::TextUnformatted(STR_C("The editor starts again, with the wizard of a new scenery."));
    auto const editsession{false == scene::Layers.empty() && unsaved()};
    if (editsession)
        ImGui::TextColored(ui_style::Ink(ImVec4(1.0f, 0.7f, 0.3f, 1.0f)), "%s", STR_C("What isn't saved of this scenery is lost."));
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
    // Esc leaves it as Cancel does: the keyboard navigation of ImGui, which would close it, is off
    if (ImGui::Button(STR_C("Cancel")) || ImGui::IsKeyPressed(ImGuiKey_Escape, false))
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
    std::array<char, 4096> path;
    auto const size{readlink("/proc/self/exe", path.data(), path.size() - 1)};
    if (size <= 0)
        return false;
    path[size] = '\0';
    std::string edit{"-edit"};
    std::string scenery{Scenery};
    std::array<char *, 4> const arguments{path.data(), edit.data(), scenery.empty() ? nullptr : scenery.data(), nullptr};
    posix_spawnattr_t attributes;
    posix_spawnattr_init(&attributes);
    posix_spawnattr_setflags(&attributes, POSIX_SPAWN_SETSID);
    pid_t child;
    auto const result{posix_spawn(&child, path.data(), nullptr, &attributes, arguments.data(), environ)};
    posix_spawnattr_destroy(&attributes);
    if (result != 0)
        return false;
#endif
    WriteLog(Scenery.empty() ? std::string{"Editor: started again for a new scenery"} : "Editor: started again with scenery " + Scenery);
    // what isn't saved was asked about by whoever starts the editor again
    m_leave_confirmed = true;
    Application.queue_quit(true);
    return true;
}

void editor_mode::terrain_workspace(bool const Open)
{
    m_terrain_open = Open;
    if (Open)
        m_models_open = false;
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
                    if (Name.empty() || Name == "none" || std::ranges::any_of(list, [&](texture_use const &Use) { return Use.name == Name; }))
                        return;
                    list.emplace_back(null_handle, Name, 0, Note);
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
    // the orthophoto has its settings among the base layers in the layers window, see render_base_layers()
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
    std::erase_if(area.templates, [](std::string_view const Template) { return Template.empty(); });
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

namespace
{
    double uniform_number(std::mt19937 &Random, double const Low, double const High) // NOSONAR(cpp:S2245) the placement of models, not security: it must repeat from the seed
    {
        return std::uniform_real_distribution<double>{Low, High}(Random);
    }

    // the points of an area taken so far, on a hashed grid with cell size == spacing
    struct fill_scatter
    {
        double spacing{0.0};
        std::vector<glm::dvec2> points{};
        std::unordered_map<std::int64_t, std::vector<std::size_t>> occupancy{};

        static std::int64_t cell_key(std::int64_t const X, std::int64_t const Z) { return (X << 32) ^ (Z & 0xffffffff); }
        // a point of the cell is closer than the spacing
        bool crowded(std::int64_t const Key, glm::dvec2 const &p) const
        {
            auto const lookup = occupancy.find(Key);
            return lookup != occupancy.end() && std::ranges::any_of(lookup->second, [this, &p](std::size_t const Index) { return glm::distance(points[Index], p) < spacing; });
        }
        // the same of the cell or of one of those around it
        bool crowded_around(std::int64_t const cx, std::int64_t const cz, glm::dvec2 const &p) const
        {
            for (std::int64_t dz = -1; dz <= 1; ++dz)
                for (std::int64_t dx = -1; dx <= 1; ++dx)
                    if (crowded(cell_key(cx + dx, cz + dz), p))
                        return true;
            return false;
        }
        // takes the point unless it's closer than the spacing to one already accepted
        void add(glm::dvec2 const &p)
        {
            if (spacing > 0.0)
            {
                auto const cx = static_cast<std::int64_t>(std::floor(p.x / spacing));
                auto const cz = static_cast<std::int64_t>(std::floor(p.y / spacing));
                if (crowded_around(cx, cz, p))
                    return;
                occupancy[cell_key(cx, cz)].push_back(points.size());
            }
            points.push_back(p);
        }
    };

    // reference height: the outline points, weighted by inverse squared distance
    double outline_height(std::span<glm::dvec3 const> const outline, glm::dvec2 const &p)
    {
        double weights = 0.0;
        double reference = 0.0;
        for (auto const &v : outline)
        {
            double const w = 1.0 / std::max(1e-6, glm::length2(glm::dvec2(v.x, v.z) - p));
            weights += w;
            reference += w * v.y;
        }
        return reference / weights;
    }
} // namespace

void editor_mode::pose_fill_model(TAnimModel *cloned, fill_store::area const &Area, double const yaw, double const scale)
{
    if (Area.random_rotation)
        m_editor.rotate(cloned, glm::vec3{0.0f, static_cast<float>(yaw), 0.0f}, 1);
    else if (Area.rotation != 0.0f)
        m_editor.rotate(cloned, glm::vec3{0.0f, Area.rotation, 0.0f}, 0);
    if (Area.scale_min != 1.0f || Area.scale_max != 1.0f)
        scene::basic_editor::scale(cloned, glm::vec3(static_cast<float>(Area.scale_min + (Area.scale_max - Area.scale_min) * scale)));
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
    fill_scatter scatter{std::max(0.0f, Area.spacing)};
    auto &points{scatter.points};
    points.reserve(Target);
    for (std::size_t attempt = 0; attempt < Target * 30 && points.size() < Target; ++attempt)
    {
        glm::dvec2 const p(uniform_number(random, bmin.x, bmax.x), uniform_number(random, bmin.y, bmax.y));
        if (point_in_polygon_xz(outline, p.x, p.y))
            scatter.add(p);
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
        auto const pick{uniform_number(random, 0.0, 1.0)};
        auto const yaw{uniform_number(random, 0.0, 360.0)};
        auto const scale{uniform_number(random, 0.0, 1.0)};

        double const reference = outline_height(outline, p);
        double const ceiling = reference + height_tolerance;

        double y = -std::numeric_limits<double>::max();
        bool found = ground.height_at(p.x, p.y, ceiling, y);
        raise_to_terrains(terrains, glm::dvec3{p.x, 0.0, p.y}, ceiling, found, y);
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
        pose_fill_model(cloned, Area, yaw, scale);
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
    // a copy: putting the area anew may move the stored ones
    std::optional<fill_store::area> before;
    if (auto const *stored{m_fill_editing.empty() ? nullptr : fill_store::find(m_fill_editing)}; stored != nullptr)
        before = *stored;
    std::vector<EditorSnapshot::fill_model> models;
    if (before.has_value())
    {
        area.id = before->id;
        area.label = before->label;
        // its own rotation, unless the rotation of the Functions panel was changed since it was picked up
        if (false == area.random_rotation && false == before->random_rotation && static_cast<int>(ui()->rot_mode()) == m_fill_editing_panel_mode &&
            ui()->rot_val() == m_fill_editing_panel_value)
            area.rotation = m_fill_editing_rotation;
        models = fill_models_now(area.id);
        erase_fill_area_models(area.id);
    }
    else
    {
        area.id = fill_store::next_id();
        area.label = format(STR_C("Area %zu"), fill_store::areas().size() + 1);
    }
    area.seed = static_cast<std::uint32_t>(LocalRandom(0.0, 4294967295.0));
    // a changed area stays in its layer, with its models; a new one goes to the active layer
    area.layer = before.has_value() ? before->layer : scene::Layers.active();

    std::size_t target{0};
    std::size_t unsupported{0};
    area.objects = place_fill_area(area, target, unsupported);
    fill_store::put(area);
    push_fill_step(area.id, std::move(before), area, std::move(models));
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
    auto before{*area};
    auto models{fill_models_now(Id)};
    auto const removed{erase_fill_area_models(Id)};
    m_fill_status = format(STR_C("%s removed with its %zu objects"), before.label.c_str(), removed);
    fill_store::forget(Id);
    push_fill_step(Id, std::move(before), std::nullopt, std::move(models));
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

void editor_mode::push_fill_step(std::string const &Id, std::optional<fill_store::area> Before, std::optional<fill_store::area> After, std::vector<EditorSnapshot::fill_model> Models)
{
    trim_history();
    EditorSnapshot step;
    step.action = EditorSnapshot::Action::Fill;
    if (auto const &shown{After.has_value() ? After : Before}; shown.has_value())
    {
        step.node_name = shown->label;
        if (false == shown->outline.empty())
            step.position = shown->outline.front();
    }
    step.fill = EditorSnapshot::fill_change{Id, std::move(Before), std::move(After), std::move(Models)};
    m_history.push_back(std::move(step));
    g_redo.clear();
}

void editor_mode::restore_fill(EditorSnapshot const &Snapshot, bool const Back)
{
    if (false == Snapshot.fill.has_value())
        return;
    auto const &change{*Snapshot.fill};
    // the outline of this area in the tool would be filled as a change of what isn't there any more
    if (m_fill_editing == change.id)
    {
        m_fill_editing.clear();
        m_fill_points.clear();
    }
    auto const removed{erase_fill_area_models(change.id)};
    auto const &wanted{Back ? change.before : change.after};
    if (false == wanted.has_value())
    {
        fill_store::forget(change.id);
        // taken back, a fill is gone; made again, a removal is
        if (Back || false == change.before.has_value())
            m_fill_status = format(STR_C("Removed %zu objects of the last fill"), removed);
        else
            m_fill_status = format(STR_C("%s removed with its %zu objects"), change.before->label.c_str(), removed);
        return;
    }
    // the area as it was, filled again from its seed, which gives the same objects
    std::size_t target{0};
    std::size_t unsupported{0};
    auto area{*wanted};
    area.objects = place_fill_area(area, target, unsupported);
    // taken back, the area is as it was just before the step, not as it was filled: the models removed or moved since are so again,
    // or the steps which removed or moved them would be taken back onto models which aren't as they left them
    if (Back)
        area.objects = keep_fill_models(change.id, change.models);
    fill_store::put(area);
    m_fill_status = format(STR_C("%s back as it was, %zu objects"), area.label.c_str(), area.objects);
}

std::vector<editor_mode::EditorSnapshot::fill_model> editor_mode::fill_models_now(std::string const &Id) const
{
    std::vector<EditorSnapshot::fill_model> models;
    for (auto const *model : fill_area_models(Id))
        models.emplace_back(model->name(), model->location(), model->Angles(), model->Scale());
    return models;
}

std::size_t editor_mode::keep_fill_models(std::string const &Id, std::vector<EditorSnapshot::fill_model> const &Models)
{
    std::size_t kept{0};
    for (auto *model : fill_area_models(Id))
    {
        auto const stood{std::ranges::find(Models, model->name(), &EditorSnapshot::fill_model::name)};
        if (stood == Models.end())
        {
            if (m_node == model)
            {
                m_node = nullptr;
                ui()->set_node(nullptr);
            }
            erase_model(model);
            continue;
        }
        ++kept;
        if (model->location() != stood->position)
            scene::basic_editor::place(model, stood->position);
        if (model->Angles() != stood->rotation)
            m_editor.rotate(model, stood->rotation - model->Angles(), 0);
        scene::basic_editor::scale(model, stood->scale);
    }
    return kept;
}

void editor_mode::relabel_fill_steps(std::string const &Id, std::string const &Label)
{
    auto const relabel = [&Id, &Label](EditorSnapshot &Step) {
        if (false == Step.fill.has_value() || Step.fill->id != Id)
            return;
        for (auto *area : {&Step.fill->before, &Step.fill->after})
            if (area->has_value())
                (*area)->label = Label;
        Step.node_name = Label;
    };
    std::ranges::for_each(m_history, relabel);
    std::ranges::for_each(g_redo, relabel);
}

std::optional<std::size_t> editor_mode::last_fill_step() const
{
    auto const step{std::ranges::find_if(std::views::reverse(m_history), [](EditorSnapshot const &Step) { return Step.action == EditorSnapshot::Action::Fill; })};
    if (step == m_history.rend())
        return std::nullopt;
    return static_cast<std::size_t>(std::distance(step, m_history.rend())) - 1;
}

void editor_mode::undo_last_area_fill()
{
    auto const step{last_fill_step()};
    if (false == step.has_value())
        return;
    // the steps done since are taken back first, as Ctrl+Z would: left in the history they would point at models of the area which
    // aren't there any more. Ctrl+Y makes them all again
    while (m_history.size() > *step)
    {
        auto const steps{m_history.size()};
        undo_last();
        if (m_history.size() == steps)
            break;
    }
}

namespace
{
    // the view the outlines of the areas are drawn in
    struct outline_view
    {
        static float constexpr nearw = 0.1f;

        ImGuiIO const &io;
        glm::dvec3 camerapos;
        glm::mat4 viewprojection;
        ImDrawList *drawlist;

        glm::vec4 to_clip(glm::dvec3 const &Point) const { return viewprojection * glm::vec4(glm::vec3(Point - camerapos), 1.0f); }
        ImVec2 to_screen(glm::vec4 const &Clip) const
        {
            return ImVec2((Clip.x / Clip.w * 0.5f + 0.5f) * io.DisplaySize.x, (0.5f - Clip.y / Clip.w * 0.5f) * io.DisplaySize.y);
        }
        void draw_edges(std::span<glm::dvec3 const> const Points, bool const Open, ImU32 const Color, ImU32 const Closing, float const Thickness) const
        {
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
        }
    };
} // namespace

void editor_mode::draw_area_fill_outline() const
{
    // same camera-relative view and clean perspective the transform gizmo uses
    ImGuiIO const &io = ImGui::GetIO();
    glm::mat4 const view = GfxRenderer->Camera_View_Matrix();
    glm::dvec3 const camerapos = GfxRenderer->Camera_Position();
    float const aspect = io.DisplaySize.y > 0.0f ? io.DisplaySize.x / io.DisplaySize.y : 1.0f;
    glm::mat4 const viewprojection = editor_mode::projection_matrix(aspect) * view;

    outline_view const drawn{io, camerapos, viewprojection, ImGui::GetBackgroundDrawList(ImGui::GetMainViewport())};

    // the areas on the list, the one under the cursor in the list brighter; the one being changed is drawn as the outline
    for (auto const &area : fill_store::areas())
    {
        if (area.id == m_fill_editing)
            continue;
        auto const hovered{area.id == m_fill_hover};
        drawn.draw_edges(area.outline, false, hovered ? IM_COL32(120, 230, 255, 255) : IM_COL32(120, 200, 255, 110), 0, hovered ? 3.0f : 1.5f);
    }

    if (m_fill_points.empty())
        return;
    ImU32 const edgecolor = IM_COL32(255, 200, 40, 230);
    ImU32 const closingcolor = IM_COL32(255, 200, 40, 110);
    drawn.draw_edges(m_fill_points, true, edgecolor, closingcolor, 2.0f);
    std::size_t const count = m_fill_points.size();
    for (std::size_t i = 0; i < count; ++i)
    {
        glm::vec4 const c = drawn.to_clip(m_fill_points[i]);
        if (c.w < outline_view::nearw)
            continue;
        drawn.drawlist->AddCircleFilled(drawn.to_screen(c), i == 0 ? 6.0f : 4.0f, i == 0 ? IM_COL32(255, 90, 40, 255) : edgecolor);
    }
}

void editor_mode::render_area_fill()
{
    ImGui::TextDisabled("%s", STR_C("LMB: add outline point   Backspace: remove last point   Enter: fill and finish   Esc: drop the outline"));
    if (false == m_fill_editing.empty())
        if (auto const *editing{fill_store::find(m_fill_editing)})
            ImGui::TextColored(ui_style::Ink(ImVec4(0.47f, 0.9f, 1.0f, 1.0f)), STR_C("Changing: %s"), editing->label.c_str());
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
    if (last_fill_step().has_value())
    {
        if (ImGui::Button(STR_C("Undo last fill")))
            undo_last_area_fill();
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("%s", STR_C("Takes back the last fill, change or removal of an area, together with everything done after it. Ctrl+Y makes it all again"));
    }
    else
        ImGui::TextDisabled("%s", STR_C("Undo last fill"));

    if (!m_fill_status.empty())
        ImGui::TextWrapped("%s", m_fill_status.c_str());

    render_fill_area_list();
}

bool editor_mode::render_fill_area_buttons(fill_store::area const &area, fill_list_choice &Choice)
{
    if (ImGui::SmallButton(STR_C("Change")))
        Choice.edit = area.id;
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", STR_C("Its outline and settings back in the tool: move the points, change the models or the density, Enter fills it anew"));
    auto hovered{ImGui::IsItemHovered()};
    ImGui::SameLine();
    if (ImGui::SmallButton(STR_C("Show")))
        Choice.show = area.id;
    item_tooltip("Moves the camera over the area, so the whole outline is seen");
    hovered = hovered || ImGui::IsItemHovered();
    ImGui::SameLine();
    if (ImGui::SmallButton(STR_C("Remove")))
        Choice.remove = area.id;
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", STR_C("The area and its models removed; Undo last fill brings them back"));
    hovered = hovered || ImGui::IsItemHovered();
    return hovered;
}

bool editor_mode::render_fill_area_row(fill_store::area const &area, fill_list_choice &Choice)
{
    ImGui::PushID(area.id.c_str());
    ImGui::TableNextRow();
    if (area.id == m_fill_editing)
        ImGui::TableSetBgColor(ImGuiTableBgTarget_RowBg1, IM_COL32(60, 120, 150, 120));
    ImGui::TableNextColumn();
    // the name, changed in place and kept with the area once the field is left
    std::array<char, 96> name{};
    *std::format_to_n(name.data(), std::ssize(name) - 1, "{}", area.label).out = '\0';
    ImGui::SetNextItemWidth(-1.0f);
    ImGui::InputText("##name", name.data(), name.size());
    item_tooltip("The name of the area, kept once the field is left");
    if (ImGui::IsItemDeactivatedAfterEdit())
    {
        auto changed{area};
        changed.label = name.data();
        relabel_fill_steps(changed.id, changed.label);
        fill_store::put(std::move(changed));
        ImGui::PopID();
        return false; // the list changed under the loop
    }
    auto hovered{ImGui::IsItemHovered()};
    ImGui::TableNextColumn();
    ImGui::Text("%zu", area.objects);
    hovered = hovered || ImGui::IsItemHovered();
    ImGui::TableNextColumn();
    ImGui::Text("%.2f", polygon_area_xz(area.outline) / 10000.0);
    hovered = hovered || ImGui::IsItemHovered();
    ImGui::TableNextColumn();
    if (auto const overbuttons{render_fill_area_buttons(area, Choice)}; hovered || overbuttons)
        m_fill_hover = area.id;
    ImGui::PopID();
    return true;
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
    fill_list_choice choice;
    if (ImGui::BeginTable("fillareas", 4, ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerH | ImGuiTableFlags_SizingStretchProp | ImGuiTableFlags_ScrollY, ImVec2(0.0f, static_cast<float>(std::min(10, static_cast<int>(areas.size()) + 1)) * ImGui::GetFrameHeightWithSpacing())))
    {
        ImGui::TableSetupScrollFreeze(0, 1);
        ImGui::TableSetupColumn(STR_C("Name"), ImGuiTableColumnFlags_WidthStretch, 3.0f);
        ImGui::TableSetupColumn(STR_C("Objects"), ImGuiTableColumnFlags_WidthFixed);
        ImGui::TableSetupColumn(STR_C("ha"), ImGuiTableColumnFlags_WidthFixed);
        ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthFixed);
        ImGui::TableHeadersRow();
        for (auto const &area : areas)
        {
            if (false == render_fill_area_row(area, choice))
                break;
        }
        ImGui::EndTable();
    }
    if (false == choice.show.empty())
        show_fill_area(choice.show);
    if (false == choice.edit.empty())
    {
        edit_fill_area(choice.edit);
        show_fill_area(choice.edit);
    }
    if (false == choice.remove.empty())
        remove_fill_area(choice.remove);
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

namespace
{

// the copies put this much over the ground found under them, the model itself first on the lists of the ground; the rest stays
void array_over_ground(std::vector<std::pair<glm::dvec3, glm::vec3>> &Places, std::vector<double> const &Heights, std::vector<char> const &Found, double const Clearance)
{
    for (std::size_t idx = 0; idx < Places.size(); ++idx)
    {
        if (Found[idx + 1])
            Places[idx].first.y = Heights[idx + 1] + Clearance;
    }
}

} // namespace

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
        for (auto const &[place, turn] : places)
            points.push_back(place);
        std::vector<char> found;
        auto const heights = ground_heights(points, true, &found);
        if (found[0])
        {
            array_over_ground(places, heights, found, points[0].y - heights[0]);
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
        scene::basic_editor::scale(model, base->Scale());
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
    if (auto const *base = m_array.base; m_array.settings == m_array.applied && base->location() == m_array.location && base->Angles() == m_array.angles && base->Scale() == m_array.scale)
        return;
    // the copies change inside the last step of the history, which keeps its serial and its place: a change not saved all the same
    ++m_edits;
    shape_array();
}

void editor_mode::restore_array_snapshot(EditorSnapshot Snapshot, std::vector<EditorSnapshot> &Opposite, bool const Undo)
{
    // either way the array is done with following the settings
    m_array.base = nullptr;
    // a step which took the copies out is taken back by putting them in
    auto const take_out{Undo != Snapshot.copies_removed};
    for (auto &copy : Snapshot.copies)
    {
        if (take_out)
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
            copy.layer = model->layer();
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
            scene::Layers.move(model, copy.layer.value_or(Snapshot.layer));
            model->Angles(copy.rotation);
            scene::basic_editor::scale(model, copy.scale);
            model->uuid = copy.uuid;
            add_to_hierarchy(model);
            copy.model = model;
        }
    }
    Opposite.push_back(std::move(Snapshot));
}

void editor_mode::render_array_count()
{
    auto &settings = m_array.settings;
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
}

void editor_mode::render_array_offsets()
{
    auto &settings = m_array.settings;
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
}

void editor_mode::render_array()
{
    auto &settings = m_array.settings;
    auto const *selected = dynamic_cast<TAnimModel *>(m_node);
    if (selected != nullptr && false == scene::Layers.editable(selected))
        selected = nullptr;

    ImGui::PushID("array");
    ImGui::TextDisabled("%s", STR_C("Copies of the selected model, set out in a row"));
    ImGui::RadioButton(STR_C("Fixed count"), &settings.fit, 0);
    item_tooltip("The array holds as many models as given in Count");
    ImGui::SameLine();
    ImGui::RadioButton(STR_C("Fit length"), &settings.fit, 1);
    item_tooltip("The array holds as many models as fit in the length given, in metres");
    render_array_count();

    ImGui::SetNextItemWidth(120.0f);
    ImGui::DragFloat(STR_C("Turn per copy (deg)"), &settings.turn, 0.1f, -180.0f, 180.0f, "%.2f");
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", STR_C("Each copy is turned by this much around the vertical axis against the one before it,\n"
                                "and the row bends with them into an arc"));
    auto const more{ImGui::TreeNode(STR_C("More settings"))};
    item_tooltip("The distance between the copies and whether they follow the ground");
    if (more)
    {
        render_array_offsets();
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
        ImGui::TextDisabled("%s", STR_C("The array follows the settings"));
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
        ImGui::TextDisabled("%s", STR_C("Select a model to make an array of"));
    }
    if (false == m_array.status.empty())
        ImGui::TextUnformatted(m_array.status.c_str());
    ImGui::PopID();
}

void editor_mode::choose_edit_mode(nodebank_panel::edit_mode const Mode)
{
	// an edit mode is the field of work instead of the tracks, roads, terrain or models
	m_track_window_open = false;
	m_models_open = false;
	m_roadtool.window = false;
	m_power_open = false;
	power_leave();
	terrain_workspace(false);
	if (Mode != nodebank_panel::MODIFY)
		m_selection.clear();
	ui()->set_mode(Mode);
}

bool editor_mode::enter_cab(TDynamicObject &Vehicle)
{
	// the train of the vehicle, made as the simulation makes it when someone gets in: it loads the cab
	auto *train{simulation::Trains.find(Vehicle.name())};
	if (train == nullptr)
	{
		// a vehicle nobody drives has no cab taken, and the driver would sit in the room between the cabs: the one taken is the front
		// cab, the one a player gets into
		if ((Vehicle.Mechanik == nullptr) && (Vehicle.physics->CabOccupied() == 0))
		{
			Vehicle.physics->SetCabOccupied(1);
			m_cabstaken.insert(Vehicle.name());
		}
		train = new TTrain();
		if (false == train->Init(&Vehicle))
		{
			delete train;
			ui()->set_status(format(STR_C("The cab of %s couldn't be loaded, the log says why"), Vehicle.name().c_str()), true);
			return false;
		}
		simulation::Trains.insert(train);
	}
	if (false == m_driven_before_cab.has_value())
		m_driven_before_cab = (simulation::Train != nullptr) ? simulation::Train->Dynamic()->name() : std::string{};
	simulation::Train = train;
	if ((Vehicle.mdKabina == nullptr) || (Vehicle.mdKabina == Vehicle.mdModel))
		return false;
	// in the seat of the driver, looking ahead from the cab taken: the camera of a vehicle looks at LookAt, and its angles are the
	// turn of the head from there (TCamera::SetMatrix)
	Camera.m_owner = &Vehicle;
	Camera.m_owneroffset = train->pMechSittingPosition;
	Camera.Angle = glm::vec3(0.0f);
	aim_cab_camera();
	Global.pCamera = Camera;
	ui()->set_status(format(STR_C("In the cab of %s; the editor draws it while the cab is edited"), Vehicle.name().c_str()));
	return true;
}

bool editor_mode::takeCab(TDynamicObject const &Vehicle, int const Index)
{
	auto *train{simulation::Trains.find(Vehicle.name())};
	if (train == nullptr)
	{
		return false;
	}
	auto const before{train->CabIndex()};
	if (false == train->TakeCab(Index))
	{
		return false;
	}
	// a cab the .mmd defines without a model of its own has nothing to edit: the one before is taken again
	if ((Vehicle.mdKabina == nullptr) || (Vehicle.mdKabina == Vehicle.mdModel))
	{
		WriteLog(std::format("Editor: cab {} of {} has no model of its own, cab {} stays", Index, Vehicle.name(), before));
		train->TakeCab(before);
		return false;
	}
	cabsBefore.try_emplace(Vehicle.name(), before);
	// in the seat of the driver of that cab, looking ahead from it
	Camera.m_owneroffset = train->pMechSittingPosition;
	Camera.Angle = glm::vec3(0.0f);
	aim_cab_camera();
	Global.pCamera = Camera;
	return true;
}

bool editor_mode::cabLightKey(int const Key, int const Action, int const Mods)
{
    if ((false == m_cabview) || (Action != GLFW_PRESS) || ImGui::GetIO().WantTextInput || (simulation::Train == nullptr))
    {
        return false;
    }
    if (false == cabKeys.has_value())
    {
        cabKeys.emplace();
        cabKeys->init();
    }
    auto code{Key};
    if ((Mods & GLFW_MOD_SHIFT) != 0)
    {
        code |= keyboard_input::keymodifier::shift;
    }
    if ((Mods & GLFW_MOD_CONTROL) != 0)
    {
        code |= keyboard_input::keymodifier::control;
    }
    auto const light{std::ranges::find_if(TTrain::cab_lights, [this, code](TTrain::cab_light const Light) { return cabKeys->binding(TTrain::CabLightCommand(Light)) == code; })};
    if ((light == TTrain::cab_lights.end()) || (false == simulation::Train->HasCabLight(*light)))
    {
        return false;
    }
    simulation::Train->ToggleCabLight(*light);
    return true;
}

void editor_mode::aim_cab_camera()
{
	// as the camera of the driver: at its place in the vehicle, looking ahead of the cab taken, upright with the vehicle
	// (driver_mode::CabView)
	auto const *vehicle{Camera.m_owner};
	// the cab shown, which may be another than the one the vehicle is occupied from (takeCab())
	auto const *train{simulation::Trains.find(vehicle->name())};
	auto const rear{(train != nullptr) ? (train->CabIndex() == 2) : (vehicle->OccupiedCab() < 0)};
	auto const side{rear ? -1.0 : 1.0};
	Camera.Pos = vehicle->GetWorldPosition(Camera.m_owneroffset);
	Camera.LookAt = Camera.Pos + vehicle->VectorFront() * 5.0 * side;
	Camera.vUp = vehicle->VectorUp();
}

void editor_mode::display_cab(TDynamicObject *Vehicle)
{
	// the vehicle whose cab was drawn is as it was
	if (m_cabdisplayed.has_value())
	{
		if (auto *before{simulation::Vehicles.find(m_cabdisplayed->first)}; before != nullptr)
			before->bDisplayCab = m_cabdisplayed->second;
		m_cabdisplayed.reset();
	}
	if (Vehicle == nullptr)
		return;
	// the cab model drawn in place of the low poly inside of the vehicle, as when the driver gets in (driver_mode::InOutKey): the
	// cab is the model the panel edits
	m_cabdisplayed.emplace(Vehicle->name(), Vehicle->bDisplayCab);
	Vehicle->bDisplayCab = true;
}

namespace
{

// whether the submodel, one after it or one under it is mapped with a replaceable texture (Map: -1 to -4)
bool takes_skin(TSubModel *Submodel)
{
	for (auto *submodel{Submodel}; submodel != nullptr; submodel = submodel->NextGet())
	{
		if (auto const material{submodel->GetMaterial()}; ((material < 0) && (material >= -4)) || takes_skin(submodel->ChildGet()))
		{
			return true;
		}
	}
	return false;
}

// the skin a model put in by the editor wears, so that a model which takes it from the line of the scenery isn't drawn without a
// texture: one of the textures of its folder (default_skin::Guess()), none for a model which doesn't take one
std::string skin_to_put(std::string const &File)
{
	if (auto *const model{TModelsManager::GetModel(File, false, true, 0, true)}; (model == nullptr) || (false == takes_skin(model->GetSMRoot())))
	{
		return "none";
	}
	std::vector<std::string> textures;
	std::error_code error;
	auto const folder{std::filesystem::path{File}.parent_path()};
	for (std::filesystem::directory_iterator entry{std::filesystem::path{paths::textures} / folder, error}, end; (false == static_cast<bool>(error)) && (entry != end); entry.increment(error))
	{
		// a name in a line of the scenery ends at a space: a texture with one couldn't be written there
		if (auto name{entry->path().filename().string()}; t3d_edit::Writable(name))
			textures.push_back(std::move(name));
	}
	auto skin{default_skin::Guess(File, textures)};
	return skin.empty() ? std::string{"none"} : skin;
}

} // namespace

void editor_mode::place_model_file(std::string const &File, std::string const &Parameters)
{
	// on the ground some way ahead of the camera, as far as Insert would put it by a click there
	auto const view{GfxRenderer->Camera_View_Matrix()};
	glm::dvec3 ahead{-view[0][2], 0.0, -view[2][2]};
	ahead = glm::length(ahead) > 1e-6 ? glm::normalize(ahead) : glm::dvec3{0.0, 0.0, 1.0};
	auto const where{placement_on_ground(Camera.Pos + ahead * 12.0)};
	// a name in a line of the scenery ends at a space: a file with one would be read as another
	if (File.find_first_of(" \t") != std::string::npos)
	{
		ui()->set_status(format(STR_C("The model %s can't be put in: a scenery doesn't take a space in the name of a file"), File.c_str()), true);
		return;
	}
	auto *placed{simulation::State.create_model("node -1 0 none model 0 0 0 0 " + File + " " + skin_to_put(File) + " " + (Parameters.empty() ? std::string{} : Parameters + " ") + "endmodel", "editor_", where)};
	if (placed == nullptr)
	{
		ui()->set_status(format(STR_C("The model %s couldn't be put in, the log says why"), File.c_str()), true);
		return;
	}
	placed->m_name = "editor_" + placed->uuid.to_string();
	std::string as_text;
	placed->export_as_text(as_text);
	push_snapshot(placed, EditorSnapshot::Action::Add, as_text);
	m_node = placed;
	ui()->set_node(m_node);
	ui()->set_status(format(STR_C("%s stands in the scenery; Whole model in the toolbar moves it"), File.c_str()));
}

bool editor_mode::modelsClick(scene::basic_node *Node)
{
	// a part of the model shown or a light put on it; a click on anything else but a model leaves the selection as it is
	auto &panel{ui()->model_panel()};
	auto *const instance{dynamic_cast<TAnimModel *>(Node)};
	if (panel.pick(Node) || (instance == nullptr))
	{
		return true;
	}
	// a model the surroundings wouldn't select (of a template, of a locked layer, out of the reach of moving) has its model edited
	// all the same; the node stays as it is and isn't selected
	if (auto const outOfReach{glm::distance(Node->location(), glm::dvec3{Global.pCamera.Pos}) > static_cast<double>(kMaxPlacementDistance)}; (false == Node->from_template()) && scene::Layers.editable(Node) && (false == outOfReach))
	{
		return false;
	}
	m_node = nullptr;
	select_include(0);
	ui()->set_node(nullptr);
	panel.PickInstance(*instance);
	auto const name{name_of(*Node)};
	ui()->set_status(std::vformat(STR("{}: only its model is edited here, the node itself isn't selected"), std::make_format_args(name)));
	return true;
}

bool editor_mode::setDefaultLamps(TAnimModel &Model, std::vector<float> const &Before)
{
	if (Model.from_template() || (false == scene::Layers.editable(&Model)))
	{
		ui()->set_status(STR("The lamps can't be made the default of this model: it comes from a template or a locked layer of the scenery"), true);
		return false;
	}
	push_snapshot(&Model, EditorSnapshot::Action::Lamps);
	m_history.back().lamps = Before;
	Model.mark_dirty();
	ui()->set_status(STR("The model starts with these lamps in the scenery now; Ctrl+Z takes it back"));
	return true;
}

void editor_mode::swapLamps(EditorSnapshot &Snapshot)
{
	auto *const model{dynamic_cast<TAnimModel *>(find_node_by_any(Snapshot.node_ptr, Snapshot.uuid.to_string(), Snapshot.node_name))};
	if (model == nullptr)
	{
		return;
	}
	std::vector<float> const current(model->lsLights.begin(), model->lsLights.begin() + model->iNumLights);
	for (int idx = 0; (idx < model->iNumLights) && (static_cast<std::size_t>(idx) < Snapshot.lamps.size()); ++idx)
	{
		model->LightSet(idx, Snapshot.lamps[static_cast<std::size_t>(idx)]);
	}
	model->LightsAtOnce();
	Snapshot.lamps = current;
	model->mark_dirty();
}

void editor_mode::swapProperties(EditorSnapshot &Snapshot)
{
	auto *const model{dynamic_cast<TAnimModel *>(find_node_by_any(Snapshot.node_ptr, Snapshot.uuid.to_string(), Snapshot.node_name))};
	if (model == nullptr)
	{
		return;
	}
	auto const name{model->name()};
	auto const position{model->location()};
	auto const rotation{model->Angles()};
	auto const scale{model->Scale()};
	if (name != Snapshot.node_name)
	{
		simulation::State.rename_model(model, Snapshot.node_name);
	}
	scene::basic_editor::place(model, Snapshot.position);
	model->Angles(Snapshot.rotation);
	scene::basic_editor::scale(model, Snapshot.scale);
	Snapshot.node_name = name;
	Snapshot.position = position;
	Snapshot.rotation = rotation;
	Snapshot.scale = scale;
	m_node = model;
	ui()->set_node(m_node);
}

editor_mode::work_area editor_mode::current_work_area() const
{
	if (m_models_open)
		return work_area::models;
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
	using enum work_area;
	switch (Area)
	{
	case surroundings:
		return ui_style::teal.On(Dark);
	case tracks:
		return ui_style::blue.On(Dark);
	case roads:
		return ui_style::orange.On(Dark);
	case terrain:
		return ui_style::leaf.On(Dark);
	case catenary:
		return ui_style::violet.On(Dark);
	case power:
		return ui_style::gold.On(Dark);
	case models:
		return ui_style::pink.On(Dark);
	default:
		break;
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
		m_models_open = false;
		terrain_workspace(false);
		m_roadtool.window = true;
		break;
	case work_area::terrain:
		m_track_window_open = false;
		m_roadtool.window = false;
		terrain_workspace(true);
		break;
	case work_area::models:
		// a model of the scenery or a vehicle; a click on another model selects it, as in the surroundings
		choose_edit_mode(nodebank_panel::MODIFY);
		m_models_open = true;
		break;
	case work_area::power:
		m_track_window_open = false;
		m_roadtool.window = false;
		m_models_open = false;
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
	std::array const areas{
	    area{STR_C("Surroundings"), work_area::surroundings, editor_icons::icon::work_surroundings, STR_C("Models around the line: select, insert, brush, area fill, copy to the node bank"), editor_commands::command::area_surroundings},
	    area{STR_C("Tracks"), work_area::tracks, editor_icons::icon::work_tracks, STR_C("Tracks and switches, signals, kilometrage and posts along the track, checks of the line"), editor_commands::command::area_tracks},
	    area{STR_C("Roads"), work_area::roads, editor_icons::icon::work_roads, STR_C("Roads and junctions, level crossings, the points where the traffic comes and goes"), editor_commands::command::area_roads},
	    area{STR_C("Terrain"), work_area::terrain, editor_icons::icon::work_terrain, STR_C("Heightmap terrain: chunks, sculpting, painting, water, orthophoto"), editor_commands::command::area_terrain},
	    area{STR_C("Catenary"), work_area::catenary, editor_icons::icon::work_catenary, STR_C("The overhead catenary: poles with cantilevers, gantries, the wires of the chains"), editor_commands::command::area_catenary},
	    area{STR_C("Models"), work_area::models, editor_icons::icon::work_models, STR_C("The models of the vehicles and of the scenery: their lights, the parts of a vehicle, moving and turning their parts"), editor_commands::command::area_models},
	    area{STR_C("Power lines"), work_area::power, editor_icons::icon::work_power, STR_C("The power lines by their voltage: nN with the street lighting, SN, WN; their poles and conductors"), editor_commands::command::area_power},
	};
	auto const current{current_work_area()};
	auto const &style{ImGui::GetStyle()};
	auto *list{ImGui::GetWindowDrawList()};
	// bigger and bold, with the font made for it if there's one, or drawn twice a pixel apart
	auto *font{ui_layer::font_bold != nullptr ? ui_layer::font_bold : ImGui::GetFont()};
	auto const fontsize{ui_layer::font_bold != nullptr ? ui_layer::font_bold->FontSize * ui_layer::font_bold->Scale * ImGui::GetIO().FontGlobalScale : ImGui::GetFontSize() * 1.25f};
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
	    {"Correcting a curve",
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
	      {"LMB", "To copy a switch from the aerial photo: Click off the view..., then click where the switch starts, the end of its straight track, the end of its branching track and one point further along that branch"},
	      {"LMB", "Then at least 3 points along the branching track: its shape and size follow them"},
	      {"Backspace", "Removes the last point; Esc stops clicking"},
	      {editor_commands::key_text(editor_commands::command::top_view), "The view from above; the aerial photo is turned on in the Layers panel"},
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
	    {"Terrain from the terrain model",
	     nullptr,
	     {{editor_commands::key_text(editor_commands::command::tracks_lay), "In a new, empty scenery laid out on the map the real ground of the place comes by itself with the first track; the panel of the laying tells it, with the button to go without it"},
	      {editor_commands::key_text(editor_commands::command::area_terrain), "Opens Terrain; the real ground (the terrain model) is in its panel"},
	      {"LMB", "Step 1, Location: show where the scenery is, with a click on the map or by typing the place"},
	      {"LMB", "Step 2, before there are tracks: Load around the camera brings the ground of that spot from geoportal.gov.pl"},
	      {"LMB", "Step 2, once there are tracks: Tracks onto the terrain puts the tracks not fitted yet onto the real ground; Terrain under the tracks brings the ground up or down to them; The terrain of the model only loads the ground along them and leaves the tracks alone"},
	      {editor_commands::key_text(editor_commands::command::area_tracks), "The terrain to some of the tracks only: select them ({area_tracks}), Terrain in the inspector"},
	      {"LMB", "A new track partly under the ground: the message above the view has Fit the ground to the track; one click builds the bank or the cutting along it"},
	      {"", "A line you shaped by hand in Profile stays as it is, even when all the tracks are fitted anew, unless you tick that the ones edited by hand go too"},
	      {"", "Tracks close side by side (under 5.1 m apart) get one common line of heights; a track crossing others where the ground is low on both sides goes under them"},
	      {"Ctrl + Z", "Takes the changes back"}},
	     {{first_step::terrain, "Open Terrain ({area_terrain})"}, {first_step::nmt, "Load the real ground"}},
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
		return lay_traced() ? undone({"Laying from the photo", "Laying track", "Joining tracks"}) : undone({"Laying track", "Radius of the curves at the bends", "Laying from the photo", "Joining tracks"});
	if (current_work_area() == work_area::terrain)
		return undone({"Terrain from the terrain model"});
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
		return undone({"Correcting a curve"});
	case track_tab::signals:
	case track_tab::kilometrage:
		return undone({"Signals and posts"});
	case track_tab::station:
	case track_tab::station_signals:
	case track_tab::line_block:
		return undone({"A whole line, step by step"});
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
	if (lesson.clip == nullptr)
		m_tutorial_clip.close();
	else if (auto const path{std::string{"lang/editor_tutorial/"} + lesson.clip + ".gif"}; path != m_tutorial_clip.path())
	{
		m_tutorial_clip.open(path);
		m_tutorial_since = ImGui::GetTime();
	}
}

void editor_mode::render_first_steps()
{
	if (false == m_first_steps_open)
	{
		if (false == m_tutorial_clip.path().empty())
			m_tutorial_clip.close();
		return;
	}
	note_first_steps();
	follow_tutorial();
	auto const &lessons{tutorial_lessons()};
	auto const &lesson{lessons[m_tutorial_page]};
	auto const scale{Global.ui_scale};
	ImGui::SetNextWindowBgAlpha(1.0f);
	ImGui::SetNextWindowSizeConstraints(ImVec2(0.0f, 0.0f), ImVec2(FLT_MAX, ImGui::GetIO().DisplaySize.y - 60.0f));
	editor_ui::keep_title_reachable("###tutorial");
	// docked, the clip is as wide as the window: a scrollbar which came and went would change its height, and with it the need of the bar
	auto const *window{ImGui::FindWindowByName("###tutorial")};
	auto const bar{window != nullptr && window->DockIsActive ? ImGuiWindowFlags_AlwaysVerticalScrollbar : ImGuiWindowFlags_None};
	if (ImGui::Begin((std::string(STR_C("Tutorial")) + "###tutorial").c_str(), &m_first_steps_open, ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_AlwaysAutoResize | bar))
	{
		// floating it's as wide as the clips; docked it takes the width of its dock, the texts wrapped to it
		auto const width{ImGui::IsWindowDocked() ? std::max(160.0f * scale, ImGui::GetContentRegionAvail().x) : 520.0f * scale};
		ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + width);
		ImGui::TextDisabled(STR_C("Lesson %d of %d"), m_tutorial_page + 1, static_cast<int>(lessons.size()));
		ImGui::SameLine();
		ImGui::TextColored(ui_style::Ink(ImVec4(0.55f, 0.8f, 1.0f, 1.0f)), "%s", STR_C(lesson.title));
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
	for (auto const &entry : Lesson.goals)
	{
		bool const reached{m_first_steps_done[static_cast<std::size_t>(entry.step)]};
		ImGui::TextColored(reached ? ui_style::Ink(ImVec4(0.4f, 0.9f, 0.4f, 1.0f)) : ImGui::GetStyleColorVec4(ImGuiCol_Text), "%s", reached ? "[x]" : "[ ]");
		ImGui::SameLine();
		auto const text{translated_with_keys(entry.text)};
		if (reached)
			ImGui::TextDisabled("%s", text.c_str());
		else
			ImGui::TextWrapped("%s", text.c_str());
	}
	// its room kept while there is ground under the mouse: the window fits its contents, and would jump with each move of the mouse
	if (Lesson.action == tutorial_lesson::trial::lay && ui()->mode() == nodebank_panel::TRACK)
		ImGui::TextColored(ui_style::Ink(ImVec4(1.0f, 0.7f, 0.2f, GfxRenderer->Mouse_Hit() ? 0.0f : 1.0f)), "%s", format(STR_C("There is no ground under the mouse: the track will lie flat at height 0. Real ground: %s"), editor_commands::key_text(editor_commands::command::area_terrain)).c_str());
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
	bool show{EditorSettings.first_steps()};
	if (ImGui::Checkbox(STR_C("Show when the editor opens"), &show))
	{
		EditorSettings.first_steps(show);
		EditorSettings.save();
	}
}

void editor_mode::render_shortcuts_window()
{
	if (false == m_shortcuts_open)
		return;
	ImGui::SetNextWindowSize(ImVec2(620.0f * Global.ui_scale, 560.0f * Global.ui_scale), ImGuiCond_FirstUseEver);
	editor_ui::keep_title_reachable("###shortcuts");
	// it floats over the view, read better on a solid background
	ImGui::SetNextWindowBgAlpha(0.97f);
	if (ImGui::Begin((std::string(STR_C("Keyboard shortcuts")) + "###shortcuts").c_str(), &m_shortcuts_open, ImGuiWindowFlags_NoCollapse))
	{
		static std::array<char, 64> filter{};
		ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x * 0.6f);
		ImGui::InputTextWithHint("##shortcutfilter", STR_C("Find: a key or what it does"), filter.data(), filter.size());
		ImGui::SameLine();
		if (ImGui::Button(STR_C("Tutorial")))
			m_first_steps_open = true;
		auto const wanted{editor_shortcuts::lower(filter.data())};
		editor_shortcuts::draw_commands(wanted);
		ImGui::SeparatorText(STR_C("The mouse and the keys inside the tools"));
		editor_shortcuts::draw(wanted);
	}
	ImGui::End();
}

bool editor_mode::gizmo_shown() const
{
	// the models move their parts with a gizmo of their own, the model as a whole only when Whole model is chosen
	if (m_models_open)
		return ui()->model_panel().moves_whole();
	return ui()->mode() == nodebank_panel::TRACK ? m_track_gizmo_on : m_gizmo_enabled;
}

void editor_mode::render_ortho_options()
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
}

void editor_mode::render_gizmo_settings()
{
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
    if (m_gizmo_op == gizmo_operation::rotate)
    {
        auto step{EditorSettings.turn_step()};
        ImGui::SetNextItemWidth(120.0f);
        if (ImGui::InputFloat(STR_C("Turn step (hold Ctrl)"), &step, 0.0f, 0.0f, "%.1f"))
            EditorSettings.turn_step(step);
        if (ImGui::IsItemDeactivatedAfterEdit())
            EditorSettings.save();
        item_tooltip("While Ctrl is held the gizmo turns the selection in steps of this many degrees; 0 turns it freely");
    }
}

void editor_mode::render_gizmo_target() const
{
    if (m_instance == 0)
    {
        if (!m_node && ui()->mode() != nodebank_panel::TRACK)
            ImGui::TextDisabled("%s", STR_C("No node selected"));
        return;
    }
    if (auto const located = editor_includes::parameter_with_role(m_include.info, "pos.x") != 0 || editor_includes::parameter_with_role(m_include.info, "pos.y") != 0 ||
                             editor_includes::parameter_with_role(m_include.info, "pos.z") != 0;
        false == located)
    {
        ImGui::TextDisabled("%s", STR_C("Include selected, no position parameters described"));
        return;
    }
    ImGui::TextDisabled("%s", false == m_include.placement ? STR_C("Include selected, no gizmo under rotate or scale") :
                                                             STR_C("Include selected, axes as its template allows"));
}

void editor_mode::render_gizmo_options()
{
    using enum editor_track_tab;
    render_ortho_options();
    if (ui()->mode() == nodebank_panel::TRACK && m_track_tab != path && m_track_tab != turnout && m_track_tab != turntable && m_track_tab != signals &&
        m_track_tab != lineside)
        return;
    auto &enabled{ui()->mode() == nodebank_panel::TRACK ? m_track_gizmo_on : m_gizmo_enabled};
    if (int op{enabled ? static_cast<int>(m_gizmo_op) : -1};
        segmented("gizmo", op,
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
        ImGui::TextDisabled("%s", STR_C("Suspended while editing terrain"));
        return;
    }

    render_gizmo_settings();
    render_gizmo_target();
}

namespace
{
    // optional snapping while Ctrl is held (metres / degrees / scale factor depending on mode)
    glm::vec3 gizmo_snap(ImGuizmo::OPERATION const operation, float const Metres)
    {
        if (operation == ImGuizmo::TRANSLATE)
            return glm::vec3(Metres);
        if (operation == ImGuizmo::ROTATE)
            return glm::vec3(EditorSettings.turn_step());
        return glm::vec3(0.1f);
    }
} // namespace

bool editor_mode::render_tool_gizmo()
{
    if (straights_active())
    {
        render_straight_gizmo();
        return true;
    }

    if (route_active())
    {
        render_route_gizmo();
        return true;
    }

    // the transform gizmo is suppressed while editing terrain, so the brush/chunk tool owns the mouse; the window of an EU07M
    // model shows the gizmo of a node of the model instead
    if (!gizmo_shown() || terrain_brush() || terrain_clicking() || ui()->model_gizmo_shown())
    {
        m_gizmo_using = false;
        m_track_gizmo_using = false;
        return true;
    }

    if (ui()->mode() == nodebank_panel::TRACK && m_track_tab == track_tab::path && m_track_set.size() >= 2)
    {
        render_track_set_gizmo();
        return true;
    }

    if (!m_node && m_instance == 0)
    {
        m_gizmo_using = false;
        return true;
    }

    if (selected_track())
    {
        // in the track modes the whole path is moved only while selecting, or the switch in its mode
        if (ui()->mode() != nodebank_panel::TRACK || (m_track_tab == track_tab::path && false == m_point_drag.active) || (m_track_tab == track_tab::turnout && selected_track()->eType == tt_Switch))
            render_track_gizmo();
        else
            m_track_gizmo_using = false;
        return true;
    }
    return false;
}

void editor_mode::apply_node_gizmo(scene::basic_node &node, int const operation, glm::mat4 const &matrix, glm::mat4 const &delta, glm::dvec3 const &camerapos)
{
    glm::dvec3 const before{node.location()};
    auto *model = dynamic_cast<TAnimModel *>(&node);
    std::array<float, 3> newtranslation;
    std::array<float, 3> newrotation;
    std::array<float, 3> newscale;
    ImGuizmo::DecomposeMatrixToComponents(glm::value_ptr(matrix), newtranslation.data(), newrotation.data(), newscale.data());

    if (operation == ImGuizmo::ROTATE && model)
    {
        // the turn of this frame, small, so its angles decompose with no ambiguity
        std::array<float, 3> deltatranslation;
        std::array<float, 3> deltarotation;
        std::array<float, 3> deltascale;
        ImGuizmo::DecomposeMatrixToComponents(glm::value_ptr(delta), deltatranslation.data(), deltarotation.data(), deltascale.data());
        auto const wrapped = [](float Angle) { return Angle - 360.0f * std::floor((Angle + 180.0f) / 360.0f); };
        glm::vec3 const turned{wrapped(deltarotation[0]), wrapped(deltarotation[1]), wrapped(deltarotation[2])};
        m_editor.rotate(model, turned, 0.0f);
        selection_follow(glm::dvec3(0.0), turned, model->location());
    }
    else if (operation == ImGuizmo::SCALE && model)
    {
        scene::basic_editor::scale(model, glm::vec3(newscale[0], newscale[1], newscale[2]));
    }
    else
    {
        glm::dvec3 const newworldpos = camerapos + glm::dvec3(newtranslation[0], newtranslation[1], newtranslation[2]);
        // pass Snaptoground == true so the gizmo's Y component is applied (free 3D move)
        m_editor.translate(&node, newworldpos, true);
        selection_follow(node.location() - before, glm::vec3(0.0f), node.location());
    }
}

void editor_mode::render_node_gizmo(glm::mat4 const &view, glm::mat4 const &projection, glm::dvec3 const &camerapos)
{
    // rotation/scale are only meaningful for instanced models; other node types translate only
    auto const *model = dynamic_cast<TAnimModel *>(m_node);

    auto const relativepos = glm::vec3(m_node->location() - camerapos);
    glm::vec3 const angles = model ? model->Angles() : glm::vec3(0.0f);
    glm::vec3 const scalevec = model ? model->Scale() : glm::vec3(1.0f);

    // build the gizmo model matrix from the node's current translation + rotation + scale
    std::array const translation{relativepos.x, relativepos.y, relativepos.z};
    std::array const rotation{angles.x, angles.y, angles.z};
    std::array const scale{scalevec.x, scalevec.y, scalevec.z};
    glm::mat4 matrix(1.0f);
    ImGuizmo::RecomposeMatrixFromComponents(translation.data(), rotation.data(), scale.data(), glm::value_ptr(matrix));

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

    glm::vec3 const snapvalue{gizmo_snap(operation, m_gizmo_snap)};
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
        apply_node_gizmo(*m_node, operation, matrix, delta, camerapos);
    }
    else
    {
        m_gizmo_using = false;
    }
}

void editor_mode::render_gizmo()
{
    if (render_tool_gizmo())
        return;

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
    render_node_gizmo(view, projection, camerapos);
}

int editor_mode::numeric_parameter(char const *Role, double &Value) const
{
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
}

editor_mode::include_axes editor_mode::read_include_axes() const
{
    static std::array constexpr positionroles = {"pos.x", "pos.y", "pos.z"};
    static std::array constexpr rotationroles = {"rot.x", "rot.y", "rot.z"};
    include_axes axes;
    auto &[position, rotation, location, angles, positions, rotations]{axes};
    for (auto axis = 0; axis < 3; ++axis)
    {
        position[axis] = numeric_parameter(positionroles[axis], location[axis]);
        rotation[axis] = numeric_parameter(rotationroles[axis], angles[axis]);
        positions += (position[axis] >= 0 ? 1 : 0);
        rotations += (rotation[axis] >= 0 ? 1 : 0);
    }
    return axes;
}

int editor_mode::include_gizmo_operation(include_axes const &Axes, bool const signal) const
{
    auto operation = 0;
    for (auto axis = 0; axis < 3; ++axis)
    {
        if (m_gizmo_op == gizmo_operation::translate && Axes.position[axis] >= 0 && false == (signal && axis == 1))
            operation |= (ImGuizmo::TRANSLATE_X << axis);
        else if (m_gizmo_op == gizmo_operation::rotate && Axes.rotation[axis] >= 0)
            operation |= (ImGuizmo::ROTATE_X << axis);
    }
    return operation;
}

void editor_mode::write_include_axes(include_axes const &Axes, glm::mat4 const &matrix, glm::dvec3 const &Camerapos)
{
    auto const translating = (m_gizmo_op == gizmo_operation::translate);
    // the parameters are relative to the origin in effect at the directive
    auto const &offset = scene::Layers.instance(m_instance).context.offset;
    std::array<float, 3> newtranslation;
    std::array<float, 3> newrotation;
    std::array<float, 3> newscale;
    ImGuizmo::DecomposeMatrixToComponents(glm::value_ptr(matrix), newtranslation.data(), newrotation.data(), newscale.data());
    if (translating)
    {
        glm::dvec3 const newlocation = Camerapos + glm::dvec3{newtranslation[0], newtranslation[1], newtranslation[2]} - offset;
        for (auto axis = 0; axis < 3; ++axis)
        {
            if (Axes.position[axis] >= 0)
                m_include.values[Axes.position[axis]] = editor_includes::number(newlocation[axis]);
        }
    }
    else
    {
        if (Axes.rotations == 1)
        {
            // the decomposition spreads a turn of more than a quarter over all three angles;
            // with a single axis to turn around the angle is taken straight from the matrix
            newrotation[0] = glm::degrees(std::atan2(matrix[1][2], matrix[1][1]));
            newrotation[1] = glm::degrees(std::atan2(-matrix[0][2], matrix[0][0]));
            newrotation[2] = glm::degrees(std::atan2(matrix[0][1], matrix[0][0]));
        }
        for (auto axis = 0; axis < 3; ++axis)
        {
            if (Axes.rotation[axis] >= 0)
                m_include.values[Axes.rotation[axis]] = editor_includes::number(clamp_circular(newrotation[axis]));
        }
    }
}

void editor_mode::render_include_gizmo(glm::mat4 const &View, glm::mat4 const &Projection, glm::dvec3 const &Camerapos)
{
    m_gizmo_using = false;
    if (false == m_include.placement || false == m_include.issue.empty())
        return;

    auto const axes{read_include_axes()};
    if (axes.positions == 0)
        return; // nothing tells where the include is

    // only the axes the template has parameters for can be manipulated. a signal stands on the ground by its track: it is moved in
    // the plan, at the height it has
    // not waited for: a scan started again while a signal is selected would stop the editor for its whole length
    if (m_include.info.category == "signal")
        signal_scan(false);
    auto const signal{signal_template_of(m_include.target) != nullptr};
    auto const operation{include_gizmo_operation(axes, signal)};
    if (operation == 0)
        return;
    auto const translating = (m_gizmo_op == gizmo_operation::translate);

    // the parameters are relative to the origin in effect at the directive
    auto const &offset = scene::Layers.instance(m_instance).context.offset;
    auto const relativepos = glm::vec3(offset + glm::dvec3{axes.location[0], axes.location[1], axes.location[2]} - Camerapos);
    std::array const translation{relativepos.x, relativepos.y, relativepos.z};
    std::array<float, 3> const rotationangles{static_cast<float>(axes.angles[0]), static_cast<float>(axes.angles[1]), static_cast<float>(axes.angles[2])};
    std::array const scale{1.0f, 1.0f, 1.0f};
    glm::mat4 matrix(1.0f);
    ImGuizmo::RecomposeMatrixFromComponents(translation.data(), rotationangles.data(), scale.data(), glm::value_ptr(matrix));

    // moving along the axes of the include would need all three of them
    ImGuizmo::MODE const mode = (m_gizmo_local && (false == translating || axes.positions == 3)) ? ImGuizmo::LOCAL : ImGuizmo::WORLD;
    glm::vec3 const snapvalue(translating ? m_gizmo_snap : EditorSettings.turn_step());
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

    write_include_axes(axes, matrix, Camerapos);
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
        Camera.Angle.x = -0.5f * std::numbers::pi_v<float>;
        Camera.Angle.z = 0.0;
    }
    else
    {
        Camera.Angle.x = static_cast<float>(m_ortho_pitch);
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
        auto distance{2.0 * height};
        if (GfxRenderer->Mouse_Hit())
            distance = glm::length(GfxRenderer->Mouse_Position());
        else if (projection.on_level(ImGui::GetIO().MousePos, ground, level))
            distance = glm::distance(level, origin);
        distance = std::min(distance, 20000.0);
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
    // in the cab the camera moves with the vehicle, by its offset in it, as the camera of the driver does
    if (m_cabview && Camera.m_owner != nullptr)
        aim_cab_camera();
    if (Global.EditorOrtho)
    {
        Camera.Angle.x = -0.5f * std::numbers::pi_v<float>;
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
        auto const s = static_cast<float>(t * t * (3.0 - 2.0 * t));

        Camera.Pos = glm::mix(m_focus_start_pos, m_focus_target_pos, static_cast<double>(s));

        // interpolate angles, taking the shortest path around the yaw wrap-around
        constexpr float TWO_PI = 2.0f * std::numbers::pi_v<float>;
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
    if (auto const number = [](auto const &Vector) { return false == glm::any(glm::isnan(Vector)) && false == glm::any(glm::isinf(Vector)); }; number(Camera.Pos) && number(Camera.Angle))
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

void editor_mode::leave_vehicle_view()
{
    if (FreeFlyModeFlag)
        return;
    auto const *vehicle = Camera.m_owner;
    if (vehicle)
    {
        const int cab = vehicle->physics->CabOccupied() == 0 ? 1 : vehicle->physics->CabOccupied();
        const glm::dvec3 left = vehicle->VectorLeft() * (double)cab;
        // up along the vertical of the body at the vehicle: y on the plane
        Camera.Pos = cameraviews::beside_eye(Camera.Pos, vehicle->GetPosition(), left, vehicle->GetWidth(), world_geometry::current_body().up(vehicle->GetPosition()));
        Camera.m_owner = nullptr;
        Camera.LookAt = vehicle->GetPosition();
        Camera.RaLook(); // single camera reposition
        FreeFlyModeFlag = true;
    }
}

void editor_mode::restore_saved_camera()
{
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
}

void editor_mode::show_first_track()
{
    for (auto *track : simulation::Paths.sequence())
    {
        if (track == nullptr || track->m_editorremoved || track->m_paths.empty())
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
        return;
    }
}

void editor_mode::show_empty_origin()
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

void editor_mode::place_opening_camera()
{
    m_opened_at_track = true;
    check_track_names(true);
    restore_saved_camera();
    if (false == Global.model_view.empty())
        open_model_view();
    else if (false == m_saved_camera.has_value())
    {
        show_first_track();
        if (simulation::Paths.sequence().empty())
            show_empty_origin();
    }
    // a model opened from Explorer is shown alone, without the tutorial over it
    m_first_steps_open = EditorSettings.first_steps() && Global.model_view.empty();
}

void editor_mode::enter()
{
	crashdump::SetPhase(crashdump::Phase::editor);
    m_statebackup = {Global.pCamera, FreeFlyModeFlag, Global.ControlPicking};
    Global.editor_open = true;
    m_cabview = false; // the view from outside to start with, the cab is drawn again once it's edited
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

    leave_vehicle_view();

    if (Global.editor_session && false == m_opened_at_track)
        place_opening_camera();

    Global.ControlPicking = true;
    EditorModeFlag = true;

    load_orthophoto_settings();
    m_orthophoto.area_paused(m_area_paused);
    m_nmt.prefetch_paused(m_area_paused);

    // before anything is changed: the save won't write over such a terrain
    if (m_streamer.active() && m_streamer.save_refused())
        ui()->set_status(format(STR_C("The description of the terrain couldn't be read: %s. Changes of the terrain won't be saved: repair the file and load the scenery again"), m_streamer.description_error().c_str()), true);

    Application.set_cursor(GLFW_CURSOR_NORMAL);
}

void editor_mode::exit()
{
    Global.editor_open = false;
    // a pantograph held down by the model panel would cut the power of the vehicle driven next, one held up would rise without air
    ui()->model_panel().release_holds();
    // the cab drawn for the editor is drawn as it was before
    display_cab(nullptr);
    m_cabview = false;
    // a cab the editor took in a vehicle nobody drove is free again, as the starts and the tests of the vehicle go by it
    // the cabs shown in the editor are the ones the vehicles are occupied from again
    for (auto const &[name, index] : cabsBefore)
    {
        if (auto *train{simulation::Trains.find(name)}; train != nullptr)
            train->TakeCab(index);
    }
    cabsBefore.clear();
    for (auto const &name : m_cabstaken)
    {
        if (auto *vehicle{simulation::Vehicles.find(name)}; (vehicle != nullptr) && (vehicle->Mechanik == nullptr))
            vehicle->physics->SetCabOccupied(0);
    }
    m_cabstaken.clear();
    // the vehicle driven before a cab was entered in the editor is the player's again
    if (m_driven_before_cab.has_value())
    {
        simulation::Train = m_driven_before_cab->empty() ? nullptr : simulation::Trains.find(*m_driven_before_cab);
        m_driven_before_cab.reset();
    }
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
    m_orthophoto.cancel_pending();
    m_orthophoto.detach_scene(); // the layer is an editor aid, keep it out of the other modes
    for (auto const &layer : m_wms)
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
    m_selection.clear();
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
    if (m_model_view.model == model)
        m_model_view.model = nullptr;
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
    auto const *model = dynamic_cast<TAnimModel *>(m_node);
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

void editor_mode::release_modifier(int const Key)
{
    input::keys[Key] = GLFW_RELEASE;
    if (Key == GLFW_KEY_LEFT_SHIFT || Key == GLFW_KEY_RIGHT_SHIFT)
        input::key_shift = false;
    if (Key == GLFW_KEY_LEFT_CONTROL || Key == GLFW_KEY_RIGHT_CONTROL)
        input::key_ctrl = false;
    if (Key == GLFW_KEY_LEFT_ALT || Key == GLFW_KEY_RIGHT_ALT)
        input::key_alt = false;
}

bool editor_mode::ride_key(int const Key, int const Action, int const Mods)
{
    if (ImGui::GetIO().WantTextInput)
        return false;
    std::string status;
    auto const taken{m_ride.key(Key, Action, Mods, camera_look(), m_input.mouse.button(GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS, status)};
    if (false == status.empty())
        ui()->set_status(status, m_ride.active());
    if (taken)
    {
        // the right button held to drive isn't a click for the menu of the track under the cursor
        m_track_context.armed = false;
        return true;
    }
    return false;
}

bool editor_mode::terrain_brush_key(int const Key, int const Action, int const Mods)
{
    if (false == m_terrain_open || false == terrain_brush() || (Key != GLFW_KEY_LEFT_BRACKET && Key != GLFW_KEY_RIGHT_BRACKET) || (Action != GLFW_PRESS && Action != GLFW_REPEAT) ||
        (Mods & (GLFW_MOD_CONTROL | GLFW_MOD_ALT)) != 0 || ImGui::GetIO().WantTextInput)
        return false;
    terrain_brush_sync();
    auto const factor{Key == GLFW_KEY_RIGHT_BRACKET ? 1.1f : 1.f / 1.1f};
    if (Mods & GLFW_MOD_SHIFT)
        m_terrain_brush_strength = std::clamp(m_terrain_brush_strength * factor, 0.05f, 50.0f);
    else
        m_terrain_brush_radius = std::clamp(m_terrain_brush_radius * factor, 0.5f, 500.0f);
    m_terrain_status = format(STR_C("Brush: radius %.1f m, strength %.2f"), m_terrain_brush_radius, m_terrain_brush_strength);
    if (Action == GLFW_PRESS)
        terrain_brush_sync(true);
    return true;
}

bool editor_mode::models_key(int const Key, int const Action)
{
    // in the field of work of the models the changes of the model are taken back first, then those of the scenery (a model put in or
    // moved as a whole); while the whole model is moved, those of the scenery. ahead of the commands of the table, whose undo, redo
    // and delete don't know the panel of the model
    if (Global.ctrlState && (Key == GLFW_KEY_Z || Key == GLFW_KEY_Y) && is_press(Action) && m_models_open)
    {
        auto &panel{ui()->model_panel()};
        if (auto const whole{panel.moves_whole()}; Key == GLFW_KEY_Z && (whole || false == panel.undo()))
            undo_last();
        else if (Key == GLFW_KEY_Y && (whole || false == panel.redo()))
            redo_last();
        return true;
    }
    // a light of the model; the scenery isn't changed there
    if (Key == GLFW_KEY_DELETE && is_press(Action) && m_models_open && false == (m_terrain_open && false == m_terrain_selection.empty()))
    {
        ui()->model_panel().remove_selected();
        return true;
    }
    return false;
}

bool editor_mode::tool_key(int const Key, int const Action, int const Mods)
{
    if (ui()->mode() == nodebank_panel::TRACK && is_press(Action) && (Mods & (GLFW_MOD_CONTROL | GLFW_MOD_ALT)) == 0 && typed_key(Key))
        return true;

    // the brush of the terrain: [ ] the radius, Shift+[ ] the strength, a tenth at a time
    if (terrain_brush_key(Key, Action, Mods))
        return true;

    // the power lines take Enter and Esc to end the line being hung
    if (m_power_open && ui()->mode() != nodebank_panel::TRACK && power_on_key(Key, Action, Mods))
        return true;

    // the catenary tool takes Esc for what it has going on
    if (ui()->mode() == nodebank_panel::TRACK && m_track_tab == track_tab::catenary && catenary_on_key(Key, Action, Mods))
        return true;

    return models_key(Key, Action);
}

bool editor_mode::escape_outline()
{
    // the switch being clicked off the view given up
    if (m_switch_designer.open && m_switch_designer.picking)
    {
        m_switch_designer.picking = false;
        return true;
    }
    // the download area being drawn given up, the one before stays
    if (m_area_drawing.active)
    {
        area_finish(false);
        return true;
    }
    // the line of the brush being clicked given up
    if (brush_on_line() && false == m_brush_line.empty())
    {
        m_brush_line.clear();
        return true;
    }
    // the path of the 3D grass being clicked given up, unless a field of text is being typed in
    if (grass_on_path() && false == ImGui::GetIO().WantTextInput && false == m_grass_path_points.empty())
    {
        m_grass_path_points.clear();
        return true;
    }
    // area fill: the outline dropped, an area picked up for a change left as it was
    if (ui()->mode() == nodebank_panel::FILL && false == ImGui::GetIO().WantTextInput && (false == m_fill_points.empty() || false == m_fill_editing.empty()))
    {
        cancel_area_fill();
        return true;
    }
    return false;
}

void editor_mode::escape_track_mode()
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

void editor_mode::escape_key(int const Action)
{
    // an open list or menu takes this Esc for itself, the selection behind it stays
    if (ImGui::IsPopupOpen("", ImGuiPopupFlags_AnyPopupId | ImGuiPopupFlags_AnyPopupLevel))
        return;
    // and so does an open drawer of the rail, which this Esc puts away: what the tool has going stays for the next one
    if (editor_ui::drawer_takes_escape())
        return;
    // the window of the shortcuts goes first, as F1 takes it away; what goes on in the view stays
    if (is_press(Action) && m_shortcuts_open)
    {
        m_shortcuts_open = false;
        return;
    }
    if (false == is_press(Action) || escape_outline())
        return;
    // in the road window the first Esc gives up the road being drawn, the next one goes back to the selection
    auto const &road{m_roadtool};
    auto const next{editor_road::tool_after_escape(road.tool, road.chain || road.branchroad != nullptr || road.branchjunction != nullptr, road.lifting)};
    road_cancel();
    if (road.window && ui()->mode() != nodebank_panel::TRACK)
        road_choose_tool(next);
    // the first Esc drops what is going on in the track mode, the next one goes back to the selection
    if (ui()->mode() == nodebank_panel::TRACK)
        escape_track_mode();
}

void editor_mode::tab_key(int const Action, bool const anyModifier)
{
    // a switch dragged from a free end and bent: its diverging track the other way than the main one, or the same way
    if (is_press(Action) && false == anyModifier && m_switch.placing && m_switch.free && false == ImGui::GetIO().WantTextInput)
    {
        m_switch.one_sided = false == m_switch.one_sided;
        return;
    }
    // laying: the bends of straights or the line traced on the photo, for the points clicked so far and on
    if (is_press(Action) && false == anyModifier && ui()->mode() == nodebank_panel::TRACK && m_lay.active && false == ImGui::GetIO().WantTextInput)
        lay_switch_mode();
}

void editor_mode::backspace_key(int const Action)
{
    if (false == is_press(Action))
        return;
    // the switch being clicked off the view: the last point taken back
    if (m_switch_designer.open && m_switch_designer.picking)
    {
        if (false == m_switch_designer.clicks.empty())
        {
            m_switch_designer.clicks.pop_back();
            switch_designer_measure();
        }
        return;
    }
    // the download area: the last point taken back
    if (m_area_drawing.active)
    {
        if (false == m_area_drawing.points.empty())
            m_area_drawing.points.pop_back();
        return;
    }
    // area fill: remove the last outline point
    if (ui()->mode() == nodebank_panel::FILL && !m_fill_points.empty())
        m_fill_points.pop_back();
    // the line of the brush: the last point taken back
    if (brush_on_line() && false == m_brush_line.empty())
        m_brush_line.pop_back();
    // the path of the 3D grass: the last point taken back, unless a field of text is being typed in
    if (grass_on_path() && false == ImGui::GetIO().WantTextInput && false == m_grass_path_points.empty())
        m_grass_path_points.pop_back();
    if (ui()->mode() == nodebank_panel::TRACK && m_lay.active && !m_lay.points.empty())
        lay_back();
    if (m_route.trace.active && route_active() && !m_route.trace.points.empty())
    {
        m_route.trace.points.pop_back();
        route_trace_fit();
    }
}

void editor_mode::enter_key(int const Action)
{
    if (false == is_press(Action))
        return;
    // the download area closed, from three points on
    if (m_area_drawing.active)
    {
        if (m_area_drawing.points.size() >= 3)
            area_finish(true);
        return;
    }
    // area fill: the outline filled and put on the list, the next one can be started
    if (ui()->mode() == nodebank_panel::FILL && false == ImGui::GetIO().WantTextInput && false == m_fill_points.empty())
    {
        finish_area_fill();
        return;
    }
    if (ui()->mode() == nodebank_panel::TRACK && m_lay.active)
        lay_enter();
    // the models of the brush put along the line clicked
    if (brush_on_line() && false == m_brush_line.empty())
        brush_line_finish();
    // the 3D grass grown along the path clicked, Shift+Enter: taken away
    if (grass_on_path() && false == ImGui::GetIO().WantTextInput && false == m_grass_path_points.empty())
        grow_grass_along(Global.shiftState);
    if (m_route.trace.active && route_active())
        route_trace_end(true);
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
        release_modifier(Key);
    }

    // in the view of the cab the keys of the game switch the lights of the cab
    if (cabLightKey(Key, Action, Mods))
        return;

    // first give UI a chance to handle the key
    if (!anyModifier && m_userinterface->on_key(Key, Action))
        return;

    // riding along the track the keys drive the camera (the ride is started and left by its command, Ctrl+Shift+Y)
    if (ride_key(Key, Action, Mods))
        return;

    if (tool_key(Key, Action, Mods))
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
    case GLFW_KEY_F11:
        // F11 and Ctrl+Shift+F11 are commands of the table; Shift+F11 drives the nearest vehicle
        if (Action != GLFW_PRESS)
            break;

        if (Global.shiftState && !Global.ctrlState)
        {
            drive_nearest_vehicle();
        }
        break;

    case GLFW_KEY_ESCAPE:
        escape_key(Action);
        break;

    case GLFW_KEY_TAB:
        tab_key(Action, anyModifier);
        break;

    case GLFW_KEY_BACKSPACE:
        backspace_key(Action);
        break;

    case GLFW_KEY_ENTER:
    case GLFW_KEY_KP_ENTER:
        enter_key(Action);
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

bool editor_mode::tool_takes_left(int const Action)
{
    // a switch being clicked off the view for the template editor takes the left button
    if (m_switch_designer.open && m_switch_designer.picking)
    {
        // on the terrain under the cursor, then on the level of the first point: no track or ballast in the view catches the point
        if (is_press(Action))
            switch_designer_click(m_switch_designer.clicks.empty() ? cursor_terrain(std::as_const(*this).cursor_ground().y) : cursor_level(m_switch_designer.clicks.front().y));
        return true;
    }

    // the download area drawn on the map takes the left button while it's drawn
    if (m_area_drawing.active)
    {
        if (is_press(Action))
            area_click(Global.shiftState);
        else
            m_area_drawing.dragged = -1;
        return true;
    }

    return terrain_takes_left(Action);
}

bool editor_mode::terrain_takes_left(int const Action)
{
    // Alt+LMB with the ground texture or the 3D grass picks what's under the cursor instead of painting
    if (Global.altState && (m_terrain_tool == terrain_tool::paint || m_terrain_tool == terrain_tool::grass))
    {
        if (is_press(Action))
            pick_terrain_under_cursor();
        mouseHold = false;
        return true;
    }

    // the brush and the outline of TreeGenX take the left button while they're on
    if (treegenx_takes_click())
    {
        if (is_press(Action))
            treegenx_click(Global.shiftState);
        return true;
    }

    // the chunk, spacing and water tools of the terrain work on a click (Shift: the other way round)
    if (terrain_clicking())
    {
        if (is_press(Action))
            handle_terrain_click(Global.shiftState);
        return true;
    }

    // with a brush of the terrain the left button works the brush instead of picking nodes
    if (terrain_brush())
    {
        terrain_brush_left(Action);
        return true;
    }
    return false;
}

void editor_mode::terrain_brush_left(int const Action)
{
    if (m_terrain_tool == terrain_tool::level && is_press(Action) && (Global.ctrlState || m_terrain_picking))
    {
        // a click which picks the target height doesn't level anything
        pick_terrain_target();
        m_terrain_picking = false;
        mouseHold = false;
        return;
    }
    mouseHold = is_press(Action);
}

bool editor_mode::workspace_takes_left(int const Action, int const Mods)
{
    if (ui()->mode() == nodebank_panel::TRACK)
        return false;

    // with the power lines the field of work the left button works their tools
    if (m_power_open)
    {
        if (is_press(Action))
        {
            // NOTE: the pick is resolved a few frames later, by then it's known whether the press was meant for the UI
            GfxRenderer->Pick_Node_Callback([this](scene::basic_node * /*node*/) {
                if (viewport_click())
                    power_click();
            });
        }
        return true;
    }

    // with the road window open the left button works its tools, whichever edit mode is on but the track one
    if (m_roadtool.window)
    {
        road_left(Action);
        return true;
    }

    if (is_press(Action) && false == m_bend.picking && (bend_drag_start(Mods) || bend_click()))
        return true;

    if (m_bend.picking)
    {
        if (is_press(Action))
            bend_pick(Global.pCamera.Pos + GfxRenderer->Mouse_Position());
        return true;
    }
    return false;
}

void editor_mode::road_left(int const Action)
{
    // Alt+LMB on a point: its height (and the other selected ones') dragged up or down
    if (is_press(Action) && Global.altState && false == ImGui::GetIO().WantCaptureMouse && road_lift_start())
        return;
    if (false == is_press(Action) && m_roadtool.lifting)
    {
        road_lift_finish();
        return;
    }
    if (is_press(Action))
    {
        // NOTE: the pick is resolved a few frames later, by then it's known whether the press was meant for the UI
        GfxRenderer->Pick_Node_Callback([this](scene::basic_node * /*node*/) {
            if (viewport_click())
                road_click();
        });
        m_roadtool.held = true;
    }
    else if (is_release(Action))
    {
        m_roadtool.held = false;
        road_drag_end();
    }
}

bool editor_mode::pick_for_tool(scene::basic_node const *node)
{
    // the model of a point of the train protection: the point is edited in its tool, not the model the game made for it
    if (auto *point{simulation::TrackPoints.OfModel(node)}; point != nullptr)
    {
        choose_work_area(work_area::tracks);
        show_track_tab(track_tab::atp);
        m_atp.SelectPoint(point);
        return true;
    }
    // the model of a power pole: the power lines tool takes the pole
    if (power_pick_instance(node))
        return true;
    // a part of the catenary: the catenary tool takes what it belongs to (moved or deleted as a node it would part
    // from the catenary which keeps it)
    if (false == node->m_catenary)
        return false;
    if (false == catenary_pick_part(node))
        ui()->set_status(std::format("{} ({})", STR_C("A part of the catenary: it's changed with the Catenary tool"), editor_commands::key_text(editor_commands::command::area_catenary)), true);
    return true;
}

scene::basic_node *editor_mode::editable_pick(scene::basic_node *node)
{
    std::string reason;
    if (node->from_template() && scene::Layers.removable(node->m_instance, &reason))
    {
        select_include(node->m_instance);
        ui()->set_status(format(STR_C("Include of \"%s\" selected. Its parameters are in the inspector, Del removes it from the scenery"), scene::Layers.instance(m_instance).file->c_str()));
        return nullptr;
    }
    if (node->from_template() || false == scene::Layers.editable(node, &reason))
    {
        ui()->set_status(format(STR_C("\"%s\" can't be edited: %s"), name_of(*node).c_str(), reason.c_str()), true);
        return nullptr;
    }
    return node;
}

void editor_mode::place_picked(node_pick const &Pick)
{
    const std::string *src = ui()->get_active_node_template();
    if (!src)
        return;

    if (src->starts_with(editor_includes::directive_mark))
    {
        // a scenery template rather than a single node
        place_include(src->substr(editor_includes::directive_mark.size()), Pick.rotation_mode, Pick.fixed_rotation_value);
        return;
    }

    std::string const name = "editor_";
    std::string notice;
    auto const location{insert_point(notice)};
    TAnimModel *cloned = simulation::State.create_model(*src, name, location);
    if (!cloned)
        return;
    // with no ground under the cursor the model went where the user may not look for it
    ui()->set_notice(notice);

    std::string const new_name = "editor_" + cloned->uuid.to_string();
    cloned->m_name = new_name;
    apply_rotation_for_new_node(cloned, Pick.rotation_mode, Pick.fixed_rotation_value);

    // record addition for undo (after rotation, so a redo recreates the same thing)
    std::string as_text;
    cloned->export_as_text(as_text);
    push_snapshot(cloned, EditorSnapshot::Action::Add, as_text);

    m_node = cloned;
    ui()->set_node(m_node);
}

bool editor_mode::pick_in_reach(scene::basic_node const &node) const
{
    // models stay within placement distance; tracks in the track workspace have no range cap
    if (Global.editor_tracks && dynamic_cast<TTrack const *>(&node) != nullptr)
        return true;
    double const dist = glm::distance(node.location(), glm::dvec3{Global.pCamera.Pos});
    return false == (dist > static_cast<double>(kMaxPlacementDistance));
}

void editor_mode::copy_picked(scene::basic_node const *node)
{
    if (node && typeid(*node) == typeid(TAnimModel))
    {
        std::string as_text;
        node->export_as_text(as_text);
        ui()->add_node_template(as_text);
    }

    m_dragging = false;
}

void editor_mode::node_picked(scene::basic_node *node, node_pick const &Pick)
{
    // the press turned out to be meant for the UI, or for the gizmo or a mark of a light of the model window
    if (!viewport_click() || ui()->model_took_press())
        return;
    // in the field of work of the models a click picks a part of the model shown, or another model; anything else
    // leaves the selection as it is
    if (m_models_open && modelsClick(node))
        return;

    auto *const previous{m_node};
    m_node = nullptr;
    select_include(0);
    ui()->set_node(Pick.additive ? previous : nullptr);

    // in a scenery opened for editing selection has its limits. nodes of locked layers are off limits.
    // nodes defined by a scenery template can't be rewritten one by one on save, so a click on one
    // selects the include of the template as a whole
    if (node && Pick.mode == nodebank_panel::MODIFY)
    {
        if (pick_for_tool(node))
            return;
        node = editable_pick(node);
    }

    if (node && false == pick_in_reach(*node))
    {
        if (Pick.additive)
            m_node = previous;
        return;
    }
    if (Pick.mode == nodebank_panel::MODIFY)
    {
        if (Pick.additive)
            m_node = previous;
        select_node(node, Pick.additive);
    }
    else if (Pick.mode == nodebank_panel::COPY)
        copy_picked(node);
    else if (Pick.mode == nodebank_panel::ADD)
        place_picked(Pick);
}

void editor_mode::left_pressed(int const Mods)
{
    auto const mode = ui()->mode();
    mouseHold = true;
    m_brush_has_last = false; // every brush stroke starts with a placement

    // the brush puts models, it doesn't select
    if (mode == nodebank_panel::BRUSH)
    {
        brush_press();
        return;
    }

    // in area fill mode the left button only adds outline points, it doesn't touch the selection
    if (mode == nodebank_panel::FILL)
    {
        GfxRenderer->Pick_Node_Callback([this](scene::basic_node * /*node*/) {
            if (viewport_click())
                add_area_fill_point();
        });
        return;
    }

    if (mode == nodebank_panel::TRACK)
    {
        track_press(track_intent_at(Mods));
        return;
    }

    // delegate node picking behaviour depending on current panel mode.
    // NOTE: the pick is resolved a few frames later, often after the button was already released,
    // so the callback mustn't depend on the button still being held
    // Shift+LMB adds a model to the selection, or takes it out
    node_pick const pick{mode, ui()->rot_mode(), ui()->rot_val(), mode == nodebank_panel::MODIFY && (Mods & GLFW_MOD_SHIFT) != 0};
    GfxRenderer->Pick_Node_Callback([this, pick](scene::basic_node *node) { node_picked(node, pick); });

    m_dragging = true;
    m_takesnapshot = true;
}

void editor_mode::switch_placing_released()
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

void editor_mode::left_released()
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
        switch_placing_released();
    if (m_turntable.placing)
        turntable_finish_placement();
    if (m_signal.placing || m_signal.moving)
        signal_release();
    if (m_atp.Grabbing())
        m_atp.Release();
    if (m_switch.slide.active)
        switch_slide_finish();
    if (catenary_dragging())
        catenary_release();
}

bool editor_mode::right_button(int const Action, int const Mods)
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
                if (auto const selection{selected_nodes()}; node != nullptr && false == node->from_template() && scene::Layers.editable(node) && std::ranges::find(selection, node) == selection.end())
                    select_node(node, false);
                m_contextopen = true;
            });
        }
        return true;
    }
    if (ui()->mode() == nodebank_panel::TRACK)
    {
        if (is_press(Action))
            track_context_press();
        else if (is_release(Action))
            track_context_release();
    }
    // the card of the selected element: of the models and the scenery templates of the surroundings so far
    else if (EditorSettings.context_card() && current_work_area() == work_area::surroundings)
    {
        if (is_press(Action))
            contextCardPress();
        else if (is_release(Action))
            contextCardRelease();
    }
    // game-engine style look: hide & grab the cursor while flying, restore it on release
    Application.set_cursor(is_press(Action) ? GLFW_CURSOR_DISABLED : GLFW_CURSOR_NORMAL);
    return false;
}

void editor_mode::middle_pressed()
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

void editor_mode::on_mouse_button(int const Button, int const Action, int const Mods)
{
    // UI first
    if (m_userinterface->on_mouse_button(Button, Action))
    {
        m_input.mouse.button(Button, Action);
        return;
    }

    if (Button == GLFW_MOUSE_BUTTON_LEFT && (tool_takes_left(Action) || workspace_takes_left(Action, Mods)))
    {
        m_input.mouse.button(Button, Action);
        return;
    }

    if (Button == GLFW_MOUSE_BUTTON_LEFT)
    {
        if (is_press(Action))
            left_pressed(Mods);
        else
        {
            if (is_release(Action))
                left_released();

            m_dragging = false;
        }
    }
    else if (Button == GLFW_MOUSE_BUTTON_RIGHT)
    {
        if (right_button(Action, Mods))
            return;
    }
    else if (Button == GLFW_MOUSE_BUTTON_MIDDLE)
    {
        if (is_press(Action))
            middle_pressed();
        else if (is_release(Action))
            ortho_pan_stop();
    }

    m_input.mouse.button(Button, Action);
}

char const *editor_mode::history_tag(EditorSnapshot::Action const Action)
{
    using enum EditorSnapshot::Action;
    switch (Action)
    {
    case Add: return "ADD";
    case Delete: return "DEL";
    case Move: return "MOV";
    case Rotate: return "ROT";
    case Scale: return "SCA";
    case TrackEdit: return "TRK";
    case RoadEdit: return "ROAD";
    case Array: return "ARR";
    case Terrain: return "TER";
    case Kilometrage: return "KM";
    case Fill: return "FILL";
    case Properties: return "PROP";
    default: return "OTH";
    }
}

void editor_mode::render_change_history(){


    ImGui::Begin((std::string(STR_C("Change History")) + "###editorhistory").c_str(), &m_change_history);
    if (int maxsize = m_max_history_size; ImGui::InputInt(STR_C("Max history size"), &maxsize))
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

    if (float dist = kMaxPlacementDistance; ImGui::InputFloat(STR_C("Max placement distance"), &dist))
    {
        kMaxPlacementDistance = std::max(0.0f, dist);
    }

    ImGui::Separator();

    ImGui::Text(STR_C("History (newest at end): %zu entries"), m_history.size());
    ImGui::BeginChild("history_list", ImVec2(400, 200), true);
    for (int i = 0; i < (int)m_history.size(); ++i)
    {
        auto const &s = m_history[i];
        std::array<char, 256> buf;
        *std::format_to_n(buf.data(), std::ssize(buf) - 1, "{:3}: {} {} pos=({:.1f},{:.1f},{:.1f})", i, history_tag(s.action),
                          s.node_name.empty() ? STR_C("(no name)") : s.node_name.c_str(),
                          s.position.x, s.position.y, s.position.z).out = '\0';

        if (ImGui::Selectable(buf.data(), m_selected_history_idx == i))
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
    if (ImGui::Button(STR_C("Undo back to the selected")) && m_selected_history_idx >= 0 && m_selected_history_idx < static_cast<int>(m_history.size()))
    {
        int const undoCount = static_cast<int>(m_history.size()) - 1 - m_selected_history_idx;
        for (int k = 0; k < undoCount; ++k)
            undo_last();
        m_selected_history_idx = -1;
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

void editor_mode::set_focus_active(bool isActive)
{
    m_focus_active = isActive;
}

void editor_mode::starter_trainset(std::vector<std::string> &Trailing)
{
    static std::regex const trainset{R"((^|\n)[ \t]*trainset[ \t])", std::regex::icase};
    for (std::size_t handle = 1; handle <= scene::Layers.size(); ++handle)
    {
        if (scene::Layers.layer(static_cast<scene::layer_handle>(handle)).created)
            continue;
        // the file as node_layers reads it: from the disk, or from the package of the world source which holds it
        if (std::string content; scene::Layers.Read(static_cast<scene::layer_handle>(handle), content) && std::regex_search(content, trainset))
            return;
    }
    if (std::error_code error; false == std::filesystem::exists("dynamic/pkp/wmb10_v1/wmb10.mmd", error))
        return;
    for (auto const *track : simulation::Paths.sequence())
    {
        if (track == nullptr || track->m_editorremoved || track->eType != tt_Normal || (track->iCategoryFlag & 1) == 0 || track->name().empty() || track->m_paths.empty())
            continue;
        auto const length{geometry::bezier{track->m_paths.front()}.plan_length()};
        if (length < 15.0)
            continue;
        Trailing.push_back("trainset none " + track->name() + " " + to_string(std::min(length, 0.5 * length + 5.0), 2) + " 0");
        Trailing.emplace_back("node -1 0 wmb10-6457 dynamic pkp/wmb10_v1 wmb10-6457 wmb10 0 headdriver 0 0 enddynamic");
        Trailing.emplace_back("endtrainset");
        WriteLog("Editor: the scenery has no trainset, a WMB10 is put on " + track->name() + " to drive");
        return;
    }
}

void editor_mode::render_top_tracks_choice(bool const Combo)
{
    static std::array const labels{"Whole", "Without ballast", "Rails only"};
    static std::array const tooltips{"The tracks as in the 3D view", "The rails and the sleepers, the ground under them shows", "The rails alone, without the sleepers and the timbers of the switches, as on a plan"};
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
    if (auto colour{ImGui::ColorConvertU32ToFloat4(EditorSettings.top_rails())}; ImGui::ColorEdit3("##toprails", &colour.x, ImGuiColorEditFlags_NoInputs | ImGuiColorEditFlags_NoLabel))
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

void editor_mode::render_camera_settings()
{
    auto &camera{EditorSettings.camera()};
    auto changed{false};
    auto release{false};
    ImGui::PushItemWidth(180.0f * Global.ui_scale);
    if (auto speed{static_cast<float>(camera.speed)}; ImGui::SliderFloat(STR_C("Speed of the camera"), &speed, 0.05f, 10.0f, "x %.2f", ImGuiSliderFlags_Logarithmic))
    {
        camera.speed = speed;
        changed = true;
    }
    release |= ImGui::IsItemDeactivatedAfterEdit();
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", STR_C("How fast the arrows or WSAD move the camera, Shift a bit faster; 1 as it was"));
    if (auto fast{static_cast<float>(camera.fast)}; ImGui::SliderFloat(STR_C("Ctrl speeds it up"), &fast, 1.0f, 30.0f, "x %.1f", ImGuiSliderFlags_Logarithmic))
    {
        camera.fast = fast;
        changed = true;
    }
    release |= ImGui::IsItemDeactivatedAfterEdit();
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", STR_C("How many times faster the camera goes with Ctrl held, Ctrl+Shift too; 30 as it was"));
    ImGui::PopItemWidth();
    if (ImGui::Checkbox(STR_C("In the top view as fast as the view is zoomed"), &camera.zoomed))
    {
        release = true;
        changed = true;
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", STR_C("Zoomed in the map moves slowly, zoomed out fast: across the screen at the same pace whatever the zoom"));
    ImGui::Separator();
    if (ImGui::MenuItem(STR_C("As it was")))
    {
        camera = {};
        release = true;
        changed = release;
    }
    if (changed)
        apply_camera_settings();
    if (release)
        EditorSettings.save();
}

std::optional<double> editor_mode::level_below(glm::dvec3 const &camera) const
{
    // only a level below the camera: one above it (in a tunnel, or flown under the terrain) would put the hits behind it
    if (double ground{0.0}; m_streamer.active() && m_streamer.height_at(camera.x, camera.z, ground) && ground < camera.y)
        return ground;
    if (Global.EditorOrtho)
        return std::nullopt;
    std::vector<char> found;
    if (auto const heights{ground_heights({camera}, true, &found)}; false == found.empty() && found.front() != 0 && heights.front() < camera.y)
        return heights.front();
    return std::nullopt;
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
    auto const level{level_below(camera)};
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
            if (level.has_value() && direction.y < -1e-6)
                distance = std::min(reach, (camera.y - *level) / -direction.y * glm::length(flat));
            if (glm::length(flat) < 1e-6)
                continue;
            flat = glm::normalize(flat) * distance;
            glm::dvec2 const hit{camera.x + flat.x, camera.z + flat.y};
            low = glm::min(low, hit);
            high = glm::max(high, hit);
        }
    auto const count{m_orthophoto.hurry(low, high, camera)};
    auto const key{editor_commands::key_text(editor_commands::command::orthophoto_first)};
    ui()->set_status(count > 0 ? format(STR_C("Orthophoto: %zu tiles of the view downloaded first (%s)"), count, key)
                               : format(STR_C("Orthophoto: the view is all shown already (%s)"), key));
}
