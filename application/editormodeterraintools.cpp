/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// The tools of the field of work of the terrain: the chunks, the brushes, the palette of the materials, the fill, the water and the grass,
// with what they draw over the view. The fields are in editormodefields.cpp, the grass along a path in editormodegrasspath.cpp, the
// track bed cut out in editormodetrackbed_cut.cpp

#include "stdafx.h"
#include "application/editormodeterraintools.h"
#include "application/editormodeshared.h"
#include "application/editormodeterrainchunks.h"
#include "application/editorprojection.h"
#include "application/editoruilayer.h"
#include "editor/editorFormat.hpp"
#include "editor/editorSettings.hpp"
#include "rendering/renderer.h"
#include "utilities/globalgraphics.h"
#include "utilities/translation.h"

#include "imgui/imgui.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <format>
#include <map>
#include <numbers>
#include <optional>
#include <span>
#include <string>
#include <utility>
#include <vector>

TerrainTool::TerrainTool(editor_services &Services, editor_terrain_host &Host, TerrainChunkList &ChunkList) : services{Services}, host{Host}, chunkList{ChunkList} {}

void TerrainTool::render_options()
{
    // the tools are chosen in the toolbar, here are the settings of the one chosen and nothing of the others
    renderToolPanel();

    // what the tools share: the modifiers the tracks make, the drawing and the files
    renderModifiersPanel();
    renderFilesPanel();
    if (false == status.empty())
        ImGui::TextWrapped("%s", status.c_str());
}

void TerrainTool::Choose(ToolKind const Tool)
{
    // another tool than the fields: the field picked with "Outline it again" no longer waits for its outline, which the fill can use up
    if (Tool != ToolKind::fields)
        patchReoutline.clear();
    tool = Tool;
}

bool TerrainTool::PickTarget()
{
    if (tool != ToolKind::level || (false == Global.ctrlState && false == picking))
        return false;
    pickTarget();
    picking = false;
    return true;
}

void TerrainTool::ChooseMaterial(std::string const &Name)
{
    *std::format_to_n(newMaterial.data(), static_cast<std::ptrdiff_t>(newMaterial.size()) - 1, "{}", Name).out = '\0';
}

void TerrainTool::AddMaterial(std::string const &Name)
{
    paletteEntry = streamer.layer(Name, materialSize);
}

void TerrainTool::ForgetWater()
{
    waterSelected = -1;
    waterMaterialOf = -1;
}

void TerrainTool::Select(heightmap::chunk_key const &Key, bool const Add)
{
    if (false == Add)
        selection.clear();
    if (streamer.exists(Key))
        selection.insert(Key);
}

void TerrainTool::SetConversion(float const Spacing, bool const Paint)
{
    convertSpacing = heightmap::valid_spacing(Spacing);
    convertPaint = Paint;
}

void TerrainTool::SetFill(int const Entry, float const Feather, float const Rotation, std::vector<glm::dvec3> Outline)
{
    paletteEntry = Entry;
    paintFeather = Feather;
    paintRotation = Rotation;
    paintOutline = std::move(Outline);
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

void TerrainTool::renderToolPanel()
{
    using enum ToolKind;
    switch (tool)
    {
    case none:
        ImGui::TextWrapped("%s", STR_C("Select: LMB picks the models, as in the surroundings. The settings of a terrain tool show here once it's chosen in the toolbar."));
        break;
    case chunks:
        renderChunksPanel();
        break;
    case spacing:
        renderSpacingPanel();
        break;
    case paint:
        renderBrushPanel();
        renderMaterialsPanel();
        break;
    case grass:
        renderBrushPanel();
        ImGui::SeparatorText(STR_C("Grass"));
        renderGrassPathUi();
        renderGrassUi();
        break;
    case holes:
        renderBrushPanel();
        ImGui::SeparatorText(STR_C("Holes"));
        ImGui::TextWrapped("%s", STR_C("Openings in the ground for the portals of tunnels, cuttings under bridges and the like. "
                                       "With the Holes tool LMB cuts the ground under the brush and Shift+LMB closes it; "
                                       "the brush stays on the ground also over an opening. An area outlined with the Fill tool can be cut or closed in the Fill section."));
        ImGui::TextDisabled("%s", STR_C("The holes follow the ground every metre (every grid point of finer chunks), whatever the drawn grid"));
        break;
    case fill:
        // the material of the fill is chosen in the palette
        renderMaterialsPanel();
        renderFillPanel();
        break;
    case fields:
        // the material of the field is chosen in the palette
        renderMaterialsPanel();
        ImGui::SeparatorText(STR_C("Fields"));
        renderFieldsUi();
        break;
    case water:
        renderWaterPanel();
        break;
    default:
        // sculpt, smooth, level, restore: the brush alone
        renderBrushPanel();
        break;
    }
}

void TerrainTool::renderChunksPanel()
{
    ImGui::SeparatorText(STR_C("Chunks"));
    if (spacing_combo(STR_C("Point spacing of new chunks##Point spacing"), host.chunk_settings().spacing))
        streamer.default_spacing(host.chunk_settings().spacing);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", STR_C("Spacing of the grid points of the chunks made.\n"
                                "A chunk is 250 x 250 m; finer grids take more memory and time to draw."));
    ImGui::SetNextItemWidth(120.0f);
    ImGui::InputFloat(STR_C("Base height (m)"), &host.chunk_settings().baseheight, 0.0f, 0.0f, "%.2f");
    item_tooltip("Height in metres of a chunk made where there's no ground under it at all; a chunk with ground under a part of it carries the nearest ground on level instead");
    ImGui::SetNextItemWidth(120.0f);
    ImGui::InputInt(STR_C("Chunks along a side"), &host.chunk_settings().around);
    host.chunk_settings().around = std::clamp(host.chunk_settings().around, 1, 8);
    item_tooltip("Chunks along each side of the square Add around the camera makes, 1 to 8: 3 makes 3 x 3 chunks of 250 m around the chunk under the camera");
    ImGui::SameLine();
    if (ImGui::Button(STR_C("Add around the camera")))
        AddChunksAround(host.chunk_settings().around);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", STR_C("Makes the chunks missing around the camera, shaped as the ground under them"));
    if (ImGui::Button(STR_C("List of the chunks...")))
        chunkList.Open();
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", STR_C("All the chunks of the terrain with the files they're kept in and their triangles;\n"
                                "a double click on a chunk takes the camera to it"));
    host.render_terrain_conversion();
    if (host.can_capture_terrain())
    {
        if (ImGui::Button(STR_C("Capture the selected model as terrain")))
            host.capture_terrain();
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("%s", STR_C("The chunks under the model take its shape, and the model is removed"));
    }
}

void TerrainTool::renderSpacingPanel()
{
    ImGui::SeparatorText(STR_C("Chunk resolution"));
    // chunks removed since are no longer selected
    for (auto it = selection.begin(); it != selection.end();)
        it = streamer.exists(*it) ? std::next(it) : selection.erase(it);
    if (selection.empty())
    {
        ImGui::TextWrapped("%s", STR_C("No chunk selected. With the Point spacing tool LMB selects the clicked chunk, Ctrl+LMB adds one or takes it away."));
        return;
    }
    bool coarser = false;
    std::size_t points = 0;
    std::size_t after = 0;
    int const cells = heightmap::cells_for(convertSpacing);
    ImGui::BeginChild("##chunkselection", ImVec2(0.0f, ImGui::GetTextLineHeightWithSpacing() * std::min<float>(6.0f, static_cast<float>(selection.size()) + 0.5f)), true);
    for (auto const &key : selection)
    {
        auto const centre = heightmap::chunk_corner(key) + glm::dvec2{heightmap::chunk_size * 0.5};
        auto const *chunk = streamer.terrain_at(centre.x, centre.y);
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
    spacing_combo(STR_C("Convert to"), convertSpacing);
    item_tooltip("The point spacing the selected chunks get: the distance between the points of their grid, in metres");
    ImGui::SameLine();
    if (ImGui::Button(STR_C("Convert")))
        ConvertSelected();
    item_tooltip("Gives the selected chunks the point spacing chosen beside it; Ctrl+Z takes it back");
    ImGui::SameLine();
    if (ImGui::Button(STR_C("Clear the selection")))
        selection.clear();
    item_tooltip("No chunk selected any more; the chunks themselves stay as they are");
    if (ImGui::Button(STR_C("Remove the selected (Del)")))
        RemoveSelected();
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", STR_C("Takes the selected chunks out of the terrain of the scenery, and out of its files on save; Ctrl+Z brings them back"));
    ImGui::Checkbox(STR_C("Paint every 0.5 m with 0.5 m spacing"), &convertPaint);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", STR_C("Chunks converted to 0.5 m get their paint samples every 0.5 m as well (every metre otherwise),\n"
                                "so the materials can be painted as finely as the ground is shaped"));
    if (points > 0)
        ImGui::TextDisabled(STR_C("Grid points: %zu -> %zu"), points, after);
    if (coarser)
        ImGui::TextWrapped("%s", STR_C("A coarser grid can't hold the shapes smaller than its spacing: they're averaged out. "
                                       "The edges of the chunks keep their heights, so the neighbours still meet them. Ctrl+Z takes it back."));
}

void TerrainTool::renderBrushPanel()
{
    brushSync();
    ImGui::SeparatorText(STR_C("Brush"));
    auto const holes{tool == ToolKind::holes};
    ImGui::SetNextItemWidth(120.0f);
    ImGui::DragFloat(STR_C("Radius (m)"), &brushRadius, 0.25f, 0.5f, 500.0f, "%.1f");
    brushRadius = std::max(0.5f, brushRadius);
    bool edited{ImGui::IsItemDeactivatedAfterEdit()};
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", STR_C("[ and ]: smaller and larger. Each tool keeps a brush of its own"));
    // a hole is cut or not: the strength means nothing to it
    if (false == holes)
    {
        ImGui::SetNextItemWidth(120.0f);
        ImGui::DragFloat(STR_C("Strength"), &brushStrength, 0.05f, 0.05f, 50.0f, tool == ToolKind::sculpt ? "%.2f m/s" : "%.2f");
        brushStrength = std::max(0.05f, brushStrength);
        edited |= ImGui::IsItemDeactivatedAfterEdit();
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("%s", STR_C("Sculpting: metres per second at the middle of the brush; smoothing, levelling, painting and restoring: how fast they work.\nShift+[ and Shift+]: weaker and stronger. Each tool keeps a brush of its own"));
    }
    if (edited)
        brushSync(true);
    if (tool == ToolKind::sculpt || tool == ToolKind::smooth || tool == ToolKind::level)
    {
        if (auto touchup = streamer.touch_up(); ImGui::Checkbox(STR_C("Touch up over the tracks"), &touchup))
            streamer.touch_up(touchup);
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("%s", STR_C("On: the brush shapes the terrain as it's seen, also where the tracks (modifiers) shape it;\n"
                                    "the changes there are kept as touch-ups over the modifiers, and stay when the track changes.\n"
                                    "The Restore tool takes them back.\n"
                                    "Off: the brush shapes only the ground under the modifiers, the tracks keep their formation and slopes."));
    }
    if (tool != ToolKind::level)
        return;
    ImGui::SeparatorText(STR_C("Target height"));
    ImGui::SetNextItemWidth(120.0f);
    ImGui::DragFloat(STR_C("Target height (m)"), &levelTarget, 0.05f, -1000.0f, 5000.0f, "%.2f");
    item_tooltip("The height in metres the brush leads the ground to, as the heights of the scenery go; drawn as a ring at the brush with the difference from the ground");
    ImGui::SameLine();
    if (ImGui::Button(picking ? STR_C("Click in the view...") : STR_C("Pick")))
        picking = false == picking;
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", STR_C("The next click takes the height of whatever is under the cursor: terrain, a track, a model.\nCtrl+LMB does the same at any time"));
    std::array modes{STR_C("Raise and lower"), STR_C("Only raise"), STR_C("Only lower")};
    ImGui::SetNextItemWidth(160.0f);
    ImGui::Combo("##levelmode", &levelMode, modes.data(), static_cast<int>(modes.size()));
    item_tooltip("Which ground the brush changes: all of it, only the ground lower than the target height (raised to it), or only the ground higher than it (lowered to it)");
    ImGui::Checkbox(STR_C("Target where the stroke starts"), &targetFromStroke);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", STR_C("Each stroke takes the height of the terrain under the cursor where it starts as its target,\nand drags it along: the ground stroked over is levelled with that point"));
}

void TerrainTool::renderMaterialRows()
{
    auto const &layers{streamer.manifest().layers};
    for (std::size_t i = 0; i < layers.size(); ++i)
    {
        auto label{layers[i].size > 0.f ? format("%zu: %s (%.1f m)", i, layers[i].material.c_str(), layers[i].size) : format("%zu: %s", i, layers[i].material.c_str())};
        if (layers[i].rotation != 0.f)
            label += format(STR_C(", turned %.0f°"), layers[i].rotation);
        if (ImGui::Selectable(label.c_str(), static_cast<int>(i) == paletteEntry))
            paletteEntry = static_cast<int>(i);
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("%s", STR_C("New chunks are covered with the first material. A texture dragged from the browser onto an entry of the palette takes its place"));
        // a material dropped on an entry takes its place, on every chunk painted with it
        std::string dropped;
        if (MaterialDrop(dropped))
            streamer.layer_material(static_cast<std::uint16_t>(i), dropped);
    }
}

void TerrainTool::renderMaterialFields()
{
    auto const &layers{streamer.manifest().layers};
    // the values are kept while dragged and given to the palette once the dragging ends;
    // read back from the palette every frame, the release would hand it the old value
    if (false == layerSizeDragged)
        layerSize = layers[paletteEntry].size;
    ImGui::SetNextItemWidth(120.0f);
    ImGui::DragFloat(STR_C("Repeats every (m)"), &layerSize, 0.1f, 0.0f, 200.0f, "%.1f");
    layerSizeDragged = ImGui::IsItemActive();
    if (ImGui::IsItemDeactivatedAfterEdit())
        streamer.layer_size(static_cast<std::uint16_t>(paletteEntry), layerSize);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", STR_C("Metres the textures of the chosen material repeat at; 0: as the material gives it, or 8 m"));
    if (false == layerRotationDragged)
        layerRotation = layers[paletteEntry].rotation;
    ImGui::SetNextItemWidth(120.0f);
    ImGui::SliderFloat(STR_C("Turned by (deg)"), &layerRotation, -180.0f, 180.0f, "%.0f");
    layerRotationDragged = ImGui::IsItemActive();
    if (ImGui::IsItemDeactivatedAfterEdit())
        streamer.layer_rotation(static_cast<std::uint16_t>(paletteEntry), layerRotation);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", STR_C("Angle the textures of the chosen material are turned by, on every chunk painted with it.\n"
                                "Ctrl+click to type it. To have the material turned in one place only, fill it there with an angle of its own."));
}

void TerrainTool::renderMaterialsPanel()
{
    ImGui::SeparatorText(STR_C("Materials"));
    auto const &layers{streamer.manifest().layers};
    paletteEntry = std::clamp(paletteEntry, 0, static_cast<int>(layers.size()) - 1);
    renderMaterialRows();
    if (false == layers.empty())
        renderMaterialFields();
    services.texture_field(STR_C("Material"), 160.0f, newMaterial.data(), newMaterial.size(), textureOffer(nullptr));
    item_tooltip("A texture or a material to add to the palette: chosen from the list, or dragged from the texture browser");
    ImGui::SameLine();
    if (ImGui::Button(STR_C("Add to the palette")) && newMaterial[0] != '\0')
        paletteEntry = streamer.layer(newMaterial.data(), materialSize);
    item_tooltip("Puts the material beside it in the palette and chooses it; one the palette has already is only chosen");
    ImGui::TextDisabled("%s", STR_C("A chunk holds up to 8 materials"));
}

void TerrainTool::renderFillPanel()
{
    ImGui::SeparatorText(STR_C("Fill"));
    auto const &layers{streamer.manifest().layers};
    if (false == layers.empty())
    {
        auto const &chosen{layers[std::clamp(paletteEntry, 0, static_cast<int>(layers.size()) - 1)]};
        ImGui::Text(STR_C("Material: %s (chosen in the palette above)"), chosen.material.c_str());
    }
    ImGui::Text(STR_C("Outline: %zu points"), paintOutline.size());
    item_tooltip("LMB adds a point of the outline, Shift+LMB takes the last one back; from the third point on it's closed");
    ImGui::SetNextItemWidth(120.0f);
    ImGui::DragFloat(STR_C("Edge blur (m)"), &paintFeather, 0.1f, 0.0f, 100.0f, paintFeather > 0.0f ? "%.1f" : STR_C("sharp"));
    paintFeather = std::max(0.0f, paintFeather);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", STR_C("Metres across the outline the material blends in over, half of them inside the area.\n"
                                "0: a sharp edge, as sharp as the paint samples go: every metre, or every 0.5 m in chunks converted to 0.5 m with fine paint"));
    ImGui::SetNextItemWidth(120.0f);
    ImGui::SliderFloat(STR_C("Texture turned by (deg)"), &paintRotation, -180.0f, 180.0f, "%.0f");
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", STR_C("The area gets the material turned by this angle: an entry of the palette with the material at that angle\n"
                                "is used, or added. Ctrl+click to type it"));
    ImGui::BeginDisabled(paintOutline.size() < 3 || layers.empty());
    if (ImGui::Button(STR_C("Fill the area")))
        FillArea();
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
        ImGui::SetTooltip("%s", STR_C("Paints the material chosen in the palette within the outline, which is used up then; it takes an outline of 3 points at least"));
    ImGui::SameLine();
    if (ImGui::Button(STR_C("Clear the outline##fill")))
    {
        paintOutline.clear();
        patchReoutline.clear();
    }
    item_tooltip("Drops all the points of the outline");
    renderOutlineTools();
}

void TerrainTool::renderOutlineTools()
{
    // the outline of the fill for the holes and the grass
    std::vector<glm::dvec2> outline;
    for (auto const &point : paintOutline)
        outline.emplace_back(point.x, point.z);
    ImGui::SeparatorText(STR_C("Hole within the outline"));
    ImGui::BeginDisabled(outline.size() < 3);
    if (ImGui::Button(STR_C("Cut a hole")))
    {
        auto const cut = streamer.cut(outline, true);
        status = cut ? std::string(STR_C("Hole cut in the outlined area")) : std::string(STR_C("Nothing cut: no chunk under the outline"));
        if (cut)
        {
            services.forget_ground();
        }
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", STR_C("Cuts the ground within the outline away, e.g. for the portal of a tunnel"));
    ImGui::SameLine();
    if (ImGui::Button(STR_C("Close the hole")))
    {
        auto const closed = streamer.cut(outline, false);
        status = closed ? std::string(STR_C("Hole closed in the outlined area")) : std::string(STR_C("No hole under the outline"));
        if (closed)
        {
            services.forget_ground();
        }
    }
    item_tooltip("Closes the holes within the outline cut by hand; the holes under the fields stay, a field is closed by giving it back to the terrain");
    ImGui::EndDisabled();

    ImGui::SeparatorText(STR_C("Grass within the outline"));
    auto const &grasskinds = streamer.grass_kinds();
    if (false == grasskinds.empty())
    {
        grass_kind_combo(STR_C("Kind of grass##fill"), grassKind, grasskinds);
        item_tooltip("The kind of the grass palette grown within the outline, the one the Grass tool grows as well");
    }
    ImGui::BeginDisabled(outline.size() < 3);
    ImGui::BeginDisabled(grasskinds.empty());
    if (ImGui::Button(STR_C("Grow grass")))
    {
        auto const kind = static_cast<std::uint16_t>(std::clamp(grassKind, 0, std::max(0, static_cast<int>(grasskinds.size()) - 1)));
        status = streamer.grass(outline, kind, false) ? format(STR_C("Grass grown: %s"), grasskinds[kind].name.c_str())
                                                                : std::string(STR_C("Nothing grown: no chunk under the outline, or no room for another kind of grass"));
    }
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
        ImGui::SetTooltip("%s", STR_C("Grows the kind of grass chosen above within the outline; the grass palette is made with the Grass tool"));
    ImGui::EndDisabled();
    ImGui::SameLine();
    if (ImGui::Button(STR_C("Clear the grass")))
        status = streamer.grass(outline, 0, true) ? std::string(STR_C("Grass taken away from the outlined area")) : std::string(STR_C("No grass under the outline"));
    item_tooltip("Takes all the grass away within the outline, whatever its kind");
    ImGui::EndDisabled();
}

void TerrainTool::renderWaterPanel()
{
    ImGui::SeparatorText(STR_C("Water"));
    ImGui::Text(STR_C("Outline: %zu points"), waterPoints.size());
    item_tooltip("LMB adds a point of the shore, Shift+LMB takes the last one back");
    ImGui::SetNextItemWidth(120.0f);
    if (ImGui::DragFloat(STR_C("Level (m)"), &waterLevel, 0.01f, -1000.0f, 5000.0f, "%.2f"))
        waterLevelEdited = true;
    item_tooltip("Height of the surface of the new water in metres, as the heights of the scenery go; the lowest point of the shore clicked, unless changed here");
    services.texture_field(STR_C("Material##water"), 160.0f, waterMaterial.data(), waterMaterial.size(), textureOffer(STR_C("The default water material")));
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip(STR_C("The default one: %s, the water material of the terrain"), streamer.manifest().water_material.c_str());
    ImGui::BeginDisabled(waterPoints.size() < 3);
    if (ImGui::Button(STR_C("Make the water")))
    {
        auto water{streamer.water()};
        heightmap::water_body body;
        body.name = format("water %zu", water.size() + 1);
        body.level = waterLevel;
        body.material = waterMaterial.data();
        for (auto const &point : waterPoints)
            body.outline.emplace_back(point.x, point.z);
        water.push_back(std::move(body));
        streamer.water(std::move(water));
        waterSelected = static_cast<int>(streamer.water().size()) - 1;
        waterPoints.clear();
        waterLevelEdited = false;
    }
    ImGui::EndDisabled();
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
        ImGui::SetTooltip("%s", STR_C("A body of water within the outline at the level above, put on the list below; it takes an outline of 3 points at least"));
    ImGui::SameLine();
    if (ImGui::Button(STR_C("Clear the outline")))
    {
        waterPoints.clear();
        waterLevelEdited = false;
    }
    item_tooltip("Drops all the points of the outline; the level is taken from the shore again");
    renderWaterList();
}

bool TerrainTool::renderChosenWater()
{
    auto const &water{streamer.water()};
    // the level is changed in the water once the dragging ends
    if (false == waterLevelDragged)
        waterSelectedLevel = static_cast<float>(water[waterSelected].level);
    ImGui::SetNextItemWidth(120.0f);
    ImGui::DragFloat(STR_C("Level of the chosen (m)"), &waterSelectedLevel, 0.01f, -1000.0f, 5000.0f, "%.2f");
    waterLevelDragged = ImGui::IsItemActive();
    if (ImGui::IsItemDeactivatedAfterEdit())
    {
        auto changed{water};
        changed[waterSelected].move_to(waterSelectedLevel);
        streamer.water(std::move(changed));
    }
    item_tooltip("Height of the surface of the chosen water in metres, as the heights of the scenery go; changed once the dragging ends");
    // the material and the repeat of its texture, changed once the field is left (or a texture dropped on it)
    if (waterMaterialOf != waterSelected)
    {
        *std::format_to_n(waterSelectedMaterial.data(), std::ssize(waterSelectedMaterial) - 1, "{}", water[waterSelected].material).out = '\0';
        waterSelectedSize = water[waterSelected].size;
        waterMaterialOf = waterSelected;
    }
    bool retexture = false;
    retexture |= services.texture_field(STR_C("Material of the chosen"), 160.0f, waterSelectedMaterial.data(), waterSelectedMaterial.size(), textureOffer(STR_C("The default water material")));
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip(STR_C("Chosen from the textures, or dragged from the texture browser.\nThe default one: %s, the water material of the terrain"), streamer.manifest().water_material.c_str());
    ImGui::SetNextItemWidth(120.0f);
    ImGui::DragFloat(STR_C("Texture repeats every (m)##water"), &waterSelectedSize, 0.1f, 0.0f, 500.0f, "%.1f");
    waterSelectedSize = std::max(0.0f, waterSelectedSize);
    retexture |= ImGui::IsItemDeactivatedAfterEdit();
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", STR_C("Metres the texture of the water repeats at; 0: as the material gives it, or 8 m"));
    if (retexture)
    {
        auto changed{water};
        changed[waterSelected].material = waterSelectedMaterial.data();
        changed[waterSelected].size = waterSelectedSize;
        streamer.water(std::move(changed));
    }
    auto const removed{ImGui::Button(STR_C("Remove the chosen water"))};
    item_tooltip("Takes the chosen body of water out of the terrain");
    return removed;
}

void TerrainTool::renderWaterList()
{
    auto const &water{streamer.water()};
    if (false == water.empty())
        ImGui::SeparatorText(STR_C("Bodies of water"));
    std::optional<std::size_t> removed;
    std::optional<std::pair<std::size_t, std::string>> dropped;
    for (std::size_t i = 0; i < water.size(); ++i)
    {
        ImGui::PushID(static_cast<int>(i));
        if (auto const material = water[i].material.empty() ? std::string(STR_C("default material")) : water[i].material;
            ImGui::Selectable(format(STR_C("%s, %.2f m, %zu points, %s"), water[i].name.c_str(), water[i].level, water[i].outline.size(), material.c_str()).c_str(), static_cast<int>(i) == waterSelected))
            waterSelected = static_cast<int>(i);
        item_tooltip("Chooses this water, its level and material are changed below; a texture dragged from the browser onto it becomes its material");
        // a texture dropped on an entry becomes the material of that water
        if (std::string name; MaterialDrop(name))
            dropped = std::make_pair(i, name);
        ImGui::PopID();
    }
    if (dropped)
    {
        auto changed{water};
        changed[dropped->first].material = dropped->second;
        streamer.water(std::move(changed));
        waterSelected = static_cast<int>(dropped->first);
        waterMaterialOf = -1;
    }
    if (waterSelected >= 0 && waterSelected < static_cast<int>(water.size()) && renderChosenWater())
        removed = static_cast<std::size_t>(waterSelected);
    if (removed.has_value())
    {
        auto changed{water};
        changed.erase(changed.begin() + *removed);
        streamer.water(std::move(changed));
        waterSelected = -1;
        waterMaterialOf = -1;
    }
    // the material of the bodies of water which don't name their own
    auto defaultmaterial{streamer.manifest().water_material};
    auto const redefault{services.texture_field(STR_C("Default water material"), 160.0f, defaultmaterial, textureOffer(nullptr))};
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", STR_C("Material of the bodies of water which don't name their own"));
    if (redefault)
        streamer.water_material(defaultmaterial);
}

void TerrainTool::renderModifiersPanel()
{
    auto const open{ImGui::CollapsingHeader(STR_C("Modifiers"))};
    item_tooltip("The shapes the tracks give the terrain: their formation, embankments and cuttings, made by the vertical profile of the tracks");
    if (false == open)
        return;
    auto const &modifiers{streamer.modifiers()};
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
    if (auto const touchups = streamer.touched_up(); touchups > 0)
        ImGui::TextDisabled(STR_C("Touch-ups over the modifiers: %zu points (of the chunks in memory)"), touchups);
    if (baked)
    {
        streamer.bake_modifier(*baked);
        services.forget_ground();
    }
    if (removed)
    {
        streamer.remove_modifier(*removed);
        services.forget_ground();
    }
    renderNaturalSlopesUi();
}

void TerrainTool::renderFilesPanel()
{
    if (false == streamer.description_error().empty())
        ImGui::TextWrapped(STR_C("The description of the terrain couldn't be read: %s. Changes of the terrain won't be saved: repair the file and load the scenery again"), streamer.description_error().c_str());
    auto const files{format(STR_C("Folder: %s"), streamer.directory().c_str()) + "\n" + format(STR_C("Chunks in memory: %zu%s"), streamer.resident(), streamer.modified() ? STR_C(", changes not saved yet") : "")};
    auto const drawing{ImGui::CollapsingHeader(STR_C("Drawing and files"))};
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", files.c_str());
    if (false == drawing)
        return;
    ImGui::TextDisabled("%s", files.c_str());
    auto detail{streamer.detail()};
    ImGui::SetNextItemWidth(160.0f);
    if (ImGui::SliderFloat(STR_C("Detail"), &detail, 30.0f, 400.0f, "%.0f"))
        streamer.detail(detail);
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", STR_C("How far the full grid of the chunks reaches: metres of distance per metre of the drawn grid. Further away the grid is coarser"));
    if (bool compress{streamer.manifest().compress}; ImGui::Checkbox(STR_C("Compress the files (zstd)"), &compress))
        streamer.compress(compress);
    item_tooltip("The files of the chunks written packed with zstd, smaller on the disk, from the next save on; packed and plain files are both read");
    ImGui::TextDisabled("%s", STR_C("The terrain is written with the scenery (Ctrl+S)."));
}

struct TerrainTool::OverlayPen
{
    terrain_streamer const &streamer;
    screen_projection projection;
    ImDrawList *drawlist{ImGui::GetBackgroundDrawList()};

    explicit OverlayPen(terrain_streamer const &Streamer) : streamer(Streamer) {}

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

ImU32 TerrainTool::brushColour(ToolKind const Tool)
{
    using enum ToolKind;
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

void TerrainTool::drawLevel(OverlayPen const &Pen, std::span<glm::dvec3 const> const circle, glm::dvec3 const &circleCentre) const
{
    // the target: the rim of the brush at its height, joined with the ground, and the height by the cursor
    auto const target = static_cast<double>(levelTarget);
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
        streamer.height_at(circleCentre.x, circleCentre.z, groundHeight);
        auto const text = format("%.2f m (%+.2f)", target, target - groundHeight);
        Pen.drawlist->AddText(ImVec2(label.x + 12.0f, label.y - 8.0f), levelcolor, text.c_str());
    }
}

void TerrainTool::drawBrush(OverlayPen const &Pen, glm::dvec3 const &circleCentre) const
{
    std::vector<glm::dvec3> circle;
    for (int i = 0; i < 64; ++i)
    {
        auto const angle = i * 2.0 * std::numbers::pi / 64.0;
        auto const x = circleCentre.x + std::cos(angle) * brushRadius;
        auto const z = circleCentre.z + std::sin(angle) * brushRadius;
        circle.emplace_back(x, Pen.ground(x, z, circleCentre.y) + 0.1, z);
    }
    Pen.polyline(circle, brushColour(tool), true, 2.0f);
    if (tool == ToolKind::level)
        drawLevel(Pen, circle, circleCentre);
}

void TerrainTool::drawChunkLabel(OverlayPen const &Pen, glm::dvec3 const &cursor, heightmap::chunk_key const &key) const
{
    ImVec2 label;
    if (false == Pen.projection.project(cursor, label))
        return;
    auto const *chunk = streamer.terrain_at(cursor.x, cursor.z);
    if (chunk == nullptr)
        return;
    auto const &data = chunk->data();
    auto text = std::string(spacing_label(static_cast<float>(data.spacing())));
    if (tool == ToolKind::spacing)
    {
        if (data.paint > 0)
            text += format(STR_C(", paint every %.2f m"), heightmap::chunk_size / data.paint);
        if (selection.contains(key))
            text += STR(" (selected)");
    }
    Pen.drawlist->AddText(ImVec2(label.x + 14.0f, label.y - 14.0f), IM_COL32(255, 255, 255, 230), text.c_str());
}

void TerrainTool::drawChunks(OverlayPen const &Pen, glm::dvec3 const &cursor, bool const hovering) const
{
    using enum ToolKind;
    if (tool == spacing)
        for (auto const &key : selection)
            Pen.chunk_outline(key, cursor.y, IM_COL32(90, 220, 255, 230), 3.0f);
    // the chunk chosen in the list of the chunks
    if (auto const chosen{chunkList.Chosen()}; chosen.has_value())
        Pen.chunk_outline(*chosen, cursor.y, IM_COL32(255, 150, 40, 230), 3.0f);
    if ((tool == chunks || tool == spacing) && hovering)
    {
        auto const key = heightmap::chunk_at(cursor.x, cursor.z);
        auto const exists = streamer.exists(key);
        Pen.chunk_outline(key, cursor.y, exists ? IM_COL32(255, 255, 255, 200) : IM_COL32(255, 230, 90, 200), 2.0f);
        if (exists)
            drawChunkLabel(Pen, cursor, key);
    }
}

void TerrainTool::drawWater(OverlayPen const &Pen) const
{
    // the bodies of water, and the one being outlined
    auto const &water = streamer.water();
    for (std::size_t i = 0; i < water.size(); ++i)
    {
        std::vector<glm::dvec3> outline;
        for (std::size_t at = 0; at < water[i].outline.size(); ++at)
            outline.emplace_back(water[i].outline[at].x, water[i].level_at(at), water[i].outline[at].y);
        Pen.polyline(outline, static_cast<int>(i) == waterSelected ? IM_COL32(120, 200, 255, 255) : IM_COL32(60, 120, 220, 160), true, static_cast<int>(i) == waterSelected ? 2.5f : 1.5f);
    }
}

void TerrainTool::drawPaintOutline(OverlayPen const &Pen) const
{
    if ((tool != ToolKind::fill && tool != ToolKind::fields) || paintOutline.empty())
        return;
    // laid over the ground, the edges followed every few metres
    std::vector<glm::dvec3> outline;
    auto const closed = paintOutline.size() >= 3;
    for (std::size_t i = 0; i + (closed ? 0 : 1) < paintOutline.size(); ++i)
    {
        auto const &from = paintOutline[i];
        auto const &to = paintOutline[(i + 1) % paintOutline.size()];
        auto const steps = std::clamp(static_cast<int>(glm::distance(glm::dvec2{from.x, from.z}, glm::dvec2{to.x, to.z}) / 4.0), 1, 200);
        for (int k = 0; k < steps; ++k)
        {
            auto const point = from + (to - from) * (static_cast<double>(k) / steps);
            outline.emplace_back(point.x, Pen.ground(point.x, point.z, point.y) + 0.15, point.z);
        }
    }
    if (false == closed)
        outline.push_back(paintOutline.back() + glm::dvec3{0.0, 0.15, 0.0});
    Pen.polyline(outline, IM_COL32(250, 200, 90, 255), false, 2.0f);
    for (auto const &point : paintOutline)
    {
        ImVec2 dot;
        if (Pen.projection.project(point + glm::dvec3{0.0, 0.15, 0.0}, dot))
            Pen.drawlist->AddCircleFilled(dot, 4.0f, IM_COL32(250, 200, 90, 255));
    }
}

void TerrainTool::drawGrassPath(OverlayPen const &Pen) const
{
    if (false == grassOnPath() || grassPathPoints.empty())
        return;
    std::vector<glm::dvec3> path;
    for (auto const &point : grassPathPoints)
        path.emplace_back(point.x, Pen.ground(point.x, point.z, point.y) + 0.15, point.z);
    Pen.polyline(path, IM_COL32(170, 255, 90, 255), false, 2.0f);
    Pen.dots(path, IM_COL32(170, 255, 90, 255));
}

void TerrainTool::drawWaterOutline(OverlayPen const &Pen) const
{
    if (tool != ToolKind::water || waterPoints.empty())
        return;
    std::vector<glm::dvec3> outline;
    for (auto const &point : waterPoints)
        outline.emplace_back(point.x, waterLevel, point.z);
    Pen.polyline(outline, IM_COL32(120, 220, 255, 255), waterPoints.size() >= 3, 2.0f);
    Pen.dots(outline, IM_COL32(120, 220, 255, 255));
}

void TerrainTool::draw_overlay() const
{
    if (false == streamer.active())
        return;
    OverlayPen const pen{streamer};
    // the cursor where a click would put the point: the ground along the ray through the cursor in this frame
    glm::dvec3 cursor{services.camera_position()};
    bool const hovering = false == ImGui::GetIO().WantCaptureMouse && host.cursor_on_ground(cursor);

    // the brush aimed at the ground itself along the ray through the cursor
    glm::dvec3 brushcentre = cursor;
    if (bool const onground = false == ImGui::GetIO().WantCaptureMouse && Cursor(brushcentre); IsBrush() && onground)
        drawBrush(pen, brushcentre);
    drawChunks(pen, cursor, hovering);
    drawWater(pen);
    drawPaintOutline(pen);
    drawGrassPath(pen);
    drawWaterOutline(pen);
}

void TerrainTool::AddChunksAround(int const Count)
{
    if (false == host.ensure_terrain())
        return;
    auto const [centrex, centrez] = heightmap::chunk_at(services.camera_position().x, services.camera_position().z);
    auto const first = -(Count - 1) / 2;
    int made = 0;
    for (int dz = 0; dz < Count; ++dz)
        for (int dx = 0; dx < Count; ++dx)
            if (host.add_chunk_from_ground({centrex + first + dx, centrez + first + dz}, host.chunk_settings().spacing))
                ++made;
    status = format(STR_C("%d chunks made"), made);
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

void TerrainTool::clickChunk(glm::dvec3 const &world, bool const Shift)
{
    if (false == host.ensure_terrain())
        return;
    auto const key = heightmap::chunk_at(world.x, world.z);
    if (Shift)
    {
        if (streamer.exists(key))
        {
            streamer.remove_chunk(key.first, key.second);
            services.forget_ground();
            status = format(STR_C("Chunk %d,%d removed"), key.first, key.second);
        }
        return;
    }
    // a click on a chunk adds the neighbour by the nearest edge, a click outside fills the clicked place
    auto const target = streamer.exists(key) ? nearest_neighbour(key, world) : key;
    status = host.add_chunk_from_ground(target, host.chunk_settings().spacing) ? format(STR_C("Chunk %d,%d made"), target.first, target.second) : std::string(STR_C("There's a chunk there already"));
}

void TerrainTool::clickSpacing(glm::dvec3 const &world)
{
    // a click selects the chunk, Ctrl adds it to the selection or takes it away
    auto const key = heightmap::chunk_at(world.x, world.z);
    if (false == streamer.exists(key))
    {
        if (false == Global.ctrlState)
            selection.clear();
        return;
    }
    if (false == Global.ctrlState)
        selection = {key};
    else if (selection.erase(key) == 0)
        selection.insert(key);
    status = format(STR_C("Chunks selected: %zu"), selection.size());
}

void TerrainTool::clickOutline(glm::dvec3 const &world, bool const Shift)
{
    // the field from the cadastre: the parcel under the click, Shift adds the next one or takes one away
    if (tool == ToolKind::fields && parcelClick)
    {
        parcelFetch(world, {}, Shift);
        return;
    }
    if (Shift)
    {
        if (false == paintOutline.empty())
            paintOutline.pop_back();
        return;
    }
    paintOutline.push_back(services.placement_on_ground(world));
}

void TerrainTool::clickGrassPath(glm::dvec3 const &world, bool const Shift)
{
    // the path of the 3D grass: a point of it, Shift takes the last one back
    if (Shift)
    {
        if (false == grassPathPoints.empty())
            grassPathPoints.pop_back();
        return;
    }
    grassPathPoints.push_back(services.placement_on_ground(world));
}

void TerrainTool::clickWater(glm::dvec3 const &world, bool const Shift)
{
    if (Shift)
    {
        if (false == waterPoints.empty())
            waterPoints.pop_back();
        return;
    }
    auto const point = services.placement_on_ground(world);
    // the water reaches the lowest point of its shore, unless given by hand
    if (false == waterLevelEdited)
        waterLevel = waterPoints.empty() ? static_cast<float>(point.y) : std::min(waterLevel, static_cast<float>(point.y));
    waterPoints.push_back(point);
}

void TerrainTool::Click(bool const Shift)
{
    using enum ToolKind;
    glm::dvec3 world;
    if (false == host.cursor_on_ground(world))
        return; // nothing under the cursor
    switch (tool)
    {
    case chunks:
        clickChunk(world, Shift);
        break;
    case spacing:
        clickSpacing(world);
        break;
    case fill:
    case fields:
        clickOutline(world, Shift);
        break;
    case grass:
        clickGrassPath(world, Shift);
        break;
    case water:
        clickWater(world, Shift);
        break;
    default:
        break;
    }
}

void TerrainTool::brushSync(bool const Store)
{
    auto const index = [](ToolKind const Tool) { return static_cast<int>(Tool); };
    if (tool != brushOf)
    {
        // the brush of the tool left is kept, the one of the tool chosen is taken; a tool not set up yet takes over the brush as it is
        if (brushOf != ToolKind::none)
            EditorSettings.terrain_brush(index(brushOf), brushRadius, brushStrength);
        float radius;
        if (float strength; tool != ToolKind::none && EditorSettings.terrain_brush_stored(index(tool), radius, strength))
        {
            brushRadius = std::clamp(radius, 0.5f, 500.0f);
            brushStrength = std::clamp(strength, 0.05f, 50.0f);
        }
        if (brushOf != ToolKind::none)
            EditorSettings.save();
        brushOf = tool;
        return;
    }
    if (Store && tool != ToolKind::none)
    {
        EditorSettings.terrain_brush(index(tool), brushRadius, brushStrength);
        EditorSettings.save();
    }
}

void TerrainTool::Brush(double Deltatime)
{
    brushSync();
    // the ground itself along the ray through the cursor in this frame
    glm::dvec3 world;
    if (false == Cursor(world))
        return;
    // only when the cursor is over the terrain
    if (streamer.terrain_at(world.x, world.z) == nullptr)
        return;

    double const rate = brushStrength * Deltatime;
    bool shaped = false;
    switch (tool)
    {
    case ToolKind::sculpt:
        shaped = streamer.sculpt(world.x, world.z, brushRadius, Global.shiftState ? -rate : rate);
        break;
    case ToolKind::smooth:
        shaped = streamer.smooth(world.x, world.z, brushRadius, std::min(1.0, rate * 0.5));
        break;
    case ToolKind::level:
    {
        if (false == stroke && targetFromStroke)
        {
            double height;
            if (streamer.height_at(world.x, world.z, height))
                levelTarget = static_cast<float>(height);
        }
        stroke = true;
        shaped = streamer.level(world.x, world.z, brushRadius, levelTarget, std::min(1.0, rate * 0.5), levelMode);
        break;
    }
    case ToolKind::paint:
        streamer.paint(world.x, world.z, brushRadius, std::min(1.0, rate * 0.25), Global.shiftState ? std::uint16_t{0} : static_cast<std::uint16_t>(paletteEntry));
        break;
    case ToolKind::restore:
        shaped = streamer.restore_stitching(world.x, world.z, brushRadius, std::min(1.0, rate * 0.5));
        break;
    case ToolKind::holes:
        // the ground there is no longer ground for the tools which ask about it
        shaped = streamer.cut(world.x, world.z, brushRadius, false == Global.shiftState);
        break;
    case ToolKind::grass:
    {
        if (streamer.grass_kinds().empty() && false == Global.shiftState)
        {
            // the first kind of the presets, so the brush grows something
            streamer.add_grass_kind(heightmap::grass_presets().front());
            grassKind = 0;
        }
        grassKind = std::clamp(grassKind, 0, std::max(0, static_cast<int>(streamer.grass_kinds().size()) - 1));
        streamer.grass(world.x, world.z, brushRadius, std::min(1.0, rate * 0.25), static_cast<std::uint16_t>(grassKind), Global.shiftState);
        break;
    }
    default:
        break;
    }
    if (shaped)
    {
        // what the road tools know about the ground is no longer true
        services.forget_ground();
    }
}

bool TerrainTool::Cursor(glm::dvec3 &World) const
{
    // along the ray through the cursor as it is in this frame: the depth read back lags a frame behind
    ImGuiIO const &io = ImGui::GetIO();
    if (io.DisplaySize.x <= 0.0f || io.DisplaySize.y <= 0.0f)
        return false;
    auto const inverse = glm::inverse(EditorProjection(io.DisplaySize.x / io.DisplaySize.y) * GfxRenderer->Camera_View_Matrix());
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
    return streamer.raycast(GfxRenderer->Camera_Position() + point(0.0f) - along * back, along, 5000.0 + back, World);
}

void TerrainTool::renderGrassKinds()
{
    auto const &kinds = streamer.grass_kinds();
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
        if (ImGui::Selectable(format(STR_C("%zu: %s, %.2f m, %.0f blades/m2"), i, kinds[i].name.c_str(), kinds[i].height, kinds[i].density).c_str(), static_cast<int>(i) == grassKind))
            grassKind = static_cast<int>(i);
        item_tooltip("Chooses the kind the brush grows: its height and its blades on a square metre; it's changed below");
        ImGui::PopID();
    }
}

TerrainTool::FieldState TerrainTool::renderSwardEdit(heightmap::grass_def &kind) const
{
    FieldState state;
    auto const field = [&state](bool const Edited) {
        state.changed |= ImGui::IsItemDeactivatedAfterEdit() || (Edited && false == ImGui::IsItemActive());
        state.active |= ImGui::IsItemActive();
    };
    if (false == Global.grassNatural)
        ImGui::TextColored(ui_style::Ink(ImVec4(1.0f, 0.8f, 0.3f, 1.0f)), "%s", STR_C("They aren't drawn: gfx.grass.natural is off in eu07.ini"));
    // what the kind doesn't give is worked out of its height and colours (heightmap::GrassKind())
    auto own{kind.stems >= 0.f};
    if (ImGui::Checkbox(STR_C("Set by hand"), &own))
    {
        auto const worked{heightmap::GrassKind(kind)};
        kind.stems = own ? worked.stems : -1.f;
        kind.stemHeight = own ? worked.stemHeight : -1.f;
        kind.dead = own ? worked.dead : -1.f;
        kind.head = own ? glm::pow(worked.head, glm::vec3{1.f / 2.2f}) : glm::vec3{0.f};
        kind.head_length = own ? worked.head_length : 0.f;
        kind.head_width = own ? worked.head_width : 0.f;
        kind.head_droop = own ? worked.head_droop : -1.f;
        state.changed = true;
    }
    item_tooltip("Off: the stems, their heads and the dead blades follow from the height and the colours of the kind");
    if (false == own)
        return state;
    ImGui::SetNextItemWidth(120.0f);
    field(ImGui::DragFloat(STR_C("Stems (per m2)"), &kind.stems, 0.5f, 0.0f, 400.0f, "%.0f"));
    item_tooltip("Flowering stems on a square metre painted fully; 0: none, as in a mown lawn");
    ImGui::SetNextItemWidth(120.0f);
    field(ImGui::DragFloat(STR_C("Stem height (m)"), &kind.stemHeight, 0.005f, 0.05f, 3.0f, "%.2f"));
    item_tooltip("Height of an average stem with its head, in metres");
    ImGui::SetNextItemWidth(200.0f);
    field(ImGui::ColorEdit3(STR_C("Head colour"), &kind.head.r, ImGuiColorEditFlags_NoInputs));
    item_tooltip("Colour of the spikelets at the top of the stems");
    ImGui::SetNextItemWidth(120.0f);
    field(ImGui::DragFloat(STR_C("Head length (m)"), &kind.head_length, 0.002f, 0.01f, 1.0f, "%.3f"));
    item_tooltip("How much of the top of a stem its spikelets take, in metres");
    ImGui::SetNextItemWidth(120.0f);
    field(ImGui::DragFloat(STR_C("Spikelet width (m)"), &kind.head_width, 0.0001f, 0.0005f, 0.05f, "%.4f"));
    item_tooltip("Width of a spikelet in metres: 0.002 is a fine haze, 0.005 a coarse ear");
    ImGui::SetNextItemWidth(120.0f);
    field(ImGui::SliderFloat(STR_C("Head droops"), &kind.head_droop, 0.0f, 1.0f, "%.2f"));
    item_tooltip("0: the heads stand upright, 1: they hang and bow their stems over");
    ImGui::SetNextItemWidth(120.0f);
    field(ImGui::SliderFloat(STR_C("Dead blades"), &kind.dead, 0.0f, 1.0f, "%.2f"));
    item_tooltip("Share of the blades which are dead, in the colour of Dried out, all year");
    return state;
}

void TerrainTool::renderGrassKindEdit()
{
    auto const &kinds = streamer.grass_kinds();
    // the chosen kind, given to the palette once a field is left
    if (grassEditOf != grassKind || false == grassEditActive)
    {
        grassEdit = kinds[grassKind];
        grassEditOf = grassKind;
    }
    auto &kind = grassEdit;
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
    ImGui::SetNextItemOpen(true, ImGuiCond_Once);
    if (kind.archetype == heightmap::grass_archetype::blade && ImGui::TreeNode(STR_C("Flowering stems and dead blades")))
    {
        auto const edited{renderSwardEdit(kind)};
        changed = changed || edited.changed;
        active = active || edited.active;
        ImGui::TreePop();
    }
    grassEditActive = active;
    if (changed)
    {
        kind.height = std::max(0.02f, kind.height);
        kind.width = std::max(0.002f, kind.width);
        kind.density = std::max(1.0f, kind.density);
        streamer.grass_kind(static_cast<std::uint16_t>(grassKind), kind);
    }
}

void TerrainTool::renderGrassUi()
{
    auto const &kinds = streamer.grass_kinds();
    if (kinds.empty())
        ImGui::TextWrapped("%s", STR_C("No kinds of grass yet. Add one of the presets below; the first stroke of the brush adds a meadow."));
    grassKind = std::clamp(grassKind, 0, std::max(0, static_cast<int>(kinds.size()) - 1));
    renderGrassKinds();
    if (false == kinds.empty())
        renderGrassKindEdit();
    // the presets, added to the palette
    ImGui::TextUnformatted(STR_C("Add:"));
    for (auto const &preset : heightmap::grass_presets())
    {
        // on the next line where the button doesn't fit in this one
        auto const label{STR(preset.name.c_str())};
        ImGui::SameLine();
        if (ImGui::GetContentRegionAvail().x < ImGui::CalcTextSize(label.c_str()).x + ImGui::GetStyle().FramePadding.x * 2.0f)
            ImGui::NewLine();
        if (ImGui::SmallButton(label.c_str()))
        {
            grassKind = streamer.add_grass_kind(preset);
            grassEditOf = -1;
        }
        item_tooltip("Adds this kind to the grass palette, with its colours and sizes, and chooses it");
    }
    ImGui::TextDisabled("%s", STR_C("A chunk holds up to 4 kinds of grass. LMB grows the chosen kind, Shift+LMB takes all grass away"));
    if (false == Global.gfx_grass)
        ImGui::TextColored(ui_style::Ink(ImVec4(1.0f, 0.8f, 0.3f, 1.0f)), "%s", STR_C("The grass isn't drawn: gfx.grass is off"));
}

void TerrainTool::FillArea()
{
    auto const &layers = streamer.manifest().layers;
    if (paintOutline.size() < 3 || layers.empty())
        return;
    auto const chosen = layers[std::clamp(paletteEntry, 0, static_cast<int>(layers.size()) - 1)];
    // the material turned by its own angle is another entry of the palette
    auto const rotation = static_cast<float>(std::remainder(static_cast<double>(paintRotation), 360.0));
    auto const layer = chosen.rotation == rotation ? static_cast<std::uint16_t>(std::clamp(paletteEntry, 0, static_cast<int>(layers.size()) - 1))
                                                   : streamer.layer(chosen.material, chosen.size, rotation);
    std::vector<glm::dvec2> outline;
    for (auto const &point : paintOutline)
        outline.emplace_back(point.x, point.z);
    auto const filled = streamer.fill(outline, paintFeather, layer);
    status = filled ? format(STR_C("Area filled with %s"), chosen.material.c_str()) : std::string(STR_C("Nothing filled: no chunk under the outline, or no room for another material"));
    if (filled)
    {
        // the outline used up: the field picked with "Outline it again" doesn't take the next outline drawn
        paintOutline.clear();
        patchReoutline.clear();
    }
}

void TerrainTool::RemoveSelected()
{
    // one step of the history, as the terrain changed in a frame goes
    std::size_t removed{0};
    for (auto const &key : selection)
        if (streamer.exists(key))
        {
            streamer.remove_chunk(key.first, key.second);
            ++removed;
        }
    selection.clear();
    if (removed > 0)
    {
        services.forget_ground();
    }
    status = format(STR_P("%zu chunk removed, Ctrl+Z brings it back", "%zu chunks removed, Ctrl+Z brings them back", removed), removed);
}

void TerrainTool::ConvertSelected()
{
    // with 0.5 m spacing the paint can be as fine, the other spacings keep a sample per metre
    int paint{0};
    if (convertPaint)
        paint = convertSpacing < 0.75f ? heightmap::default_paint_samples * 2 : heightmap::default_paint_samples;
    std::size_t converted = 0;
    for (auto const &[keyFirst, keySecond] : selection)
        if (streamer.spacing(keyFirst, keySecond, convertSpacing, paint))
            ++converted;
    if (converted > 0)
    {
        services.forget_ground();
    }
    status = format(STR_C("Chunks converted to %s: %zu of %zu"), spacing_label(convertSpacing), converted, selection.size());
}

bool TerrainTool::pickTarget()
{
    glm::dvec3 world;
    if (false == host.cursor_on_ground(world))
        return false; // nothing under the cursor
    levelTarget = static_cast<float>(world.y);
    status = format(STR_C("Target height: %.2f m"), levelTarget);
    return true;
}

TextureOffer TerrainTool::textureOffer(char const *None)
{
    return {STR_C("In the palette and on the water of this terrain:"),
            [this]() {
                std::vector<TextureUse> list;
                auto const add = [&](std::string const &Name, char const *Note) {
                    if (Name.empty() || Name == "none" || std::ranges::any_of(list, [&](TextureUse const &Use) { return Use.name == Name; }))
                        return;
                    list.emplace_back(null_handle, Name, 0, Note);
                };
                for (auto const &layer : streamer.manifest().layers)
                    add(layer.material, STR_C("In the palette of the terrain"));
                add(streamer.manifest().water_material, STR_C("The default water material"));
                for (auto const &body : streamer.water())
                    add(body.material, STR_C("On a body of water"));
                return list;
            },
            None, ""};
}

bool TerrainTool::BrushKey(int const Key, int const Action, int const Mods)
{
    if (false == IsBrush() || (Key != GLFW_KEY_LEFT_BRACKET && Key != GLFW_KEY_RIGHT_BRACKET) || (Action != GLFW_PRESS && Action != GLFW_REPEAT) ||
        (Mods & (GLFW_MOD_CONTROL | GLFW_MOD_ALT)) != 0 || ImGui::GetIO().WantTextInput)
        return false;
    brushSync();
    auto const factor{Key == GLFW_KEY_RIGHT_BRACKET ? 1.1f : 1.f / 1.1f};
    if (Mods & GLFW_MOD_SHIFT)
        brushStrength = std::clamp(brushStrength * factor, 0.05f, 50.0f);
    else
        brushRadius = std::clamp(brushRadius * factor, 0.5f, 500.0f);
    status = format(STR_C("Brush: radius %.1f m, strength %.2f"), brushRadius, brushStrength);
    if (Action == GLFW_PRESS)
        brushSync(true);
    return true;
}
