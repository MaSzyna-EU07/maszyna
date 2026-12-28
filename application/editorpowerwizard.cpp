/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/editorpowerwizard.h"
#include "application/uistyle.h"
#include "application/editormodeshared.h"
#include "utilities/globalsession.h"
#include "utilities/Logs.h"
#include "utilities/translation.h"
#include "utilities/utilities.h"
#include "world/powerline_pole.h"
#include "imgui/imgui.h"

#include <algorithm>
#include <cctype>
#include <cfloat>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <format>
#include <iterator>
#include <string_view>
#include <system_error>

namespace
{

// how deep in models/ the models are looked for, and how many of those whose names hold what's typed are listed
int constexpr modelDepth{8};
std::size_t constexpr listedModels{40};

template <std::size_t Size> void copyInto(std::array<char, Size> &Into, std::string_view const Text)
{
	Into.fill('\0');
	std::copy_n(Text.begin(), std::min(Text.size(), Size - 1), Into.begin());
}

template <std::size_t Size> std::string textOf(std::array<char, Size> const &Field)
{
	return std::string{Field.data()};
}

std::string lowered(std::string_view const Text)
{
	std::string text{Text};
	std::ranges::transform(text, text.begin(), [](unsigned char const Letter) { return static_cast<char>(std::tolower(Letter)); });
	return text;
}

// a code or an id of the catalogue: a word of letters, digits and - _ . , /
bool catalogueWord(std::string_view const Text)
{
	return false == Text.empty() && std::ranges::all_of(Text, [](unsigned char const Letter) { return std::isalnum(Letter) || std::strchr("-_.,/", Letter) != nullptr; });
}

// the model of a file found in models/, without its extension; empty for any other file and for the models made by the
// editor itself (models/generated/)
std::string modelOf(std::filesystem::path const &File)
{
	auto const extension{lowered(File.extension().string())};
	if (extension != ".t3d" && extension != ".e3d")
		return {};
	std::error_code error;
	auto const relative{std::filesystem::relative(File, paths::models, error)};
	if (error)
		return {};
	auto name{relative.generic_string()};
	if (lowered(name).starts_with("generated/"))
		return {};
	name.resize(name.size() - extension.size());
	return name;
}

// the folder of a model in models/, with its slash; empty for a model in models/ itself
std::string folderOf(std::string_view const Model)
{
	return std::string{Model.substr(0, Model.rfind('/') + 1)};
}

// the name of a model without its folder
std::string nameOf(std::string_view const Model)
{
	return std::string{Model.substr(Model.rfind('/') + 1)};
}

// a word made of the folder of a model, for the id of its source: set_<folder>
std::string sourceIdOf(std::string_view const Model)
{
	auto folder{folderOf(Model)};
	if (false == folder.empty())
		folder.pop_back();
	std::string id{"set_" + lowered(folder)};
	std::ranges::replace_if(id, [](unsigned char const Letter) { return false == (std::isalnum(Letter) || Letter == '_' || Letter == '-'); }, '_');
	return id;
}

// the items of a combo of the parts of the model
bool partCombo(char const *Id, std::vector<std::string> const &Parts, int &Chosen)
{
	auto changed{false};
	if (auto const *const shown{Chosen > 0 ? Parts[Chosen].c_str() : STR_C("(none)")}; ImGui::BeginCombo(Id, shown))
	{
		for (int i = 0; i < static_cast<int>(Parts.size()); ++i)
		{
			auto const *const label{i > 0 ? Parts[i].c_str() : STR_C("(none)")};
			if (ImGui::Selectable(std::format("{}##{}", label, i).c_str(), i == Chosen))
			{
				Chosen = i;
				changed = true;
			}
		}
		ImGui::EndCombo();
	}
	return changed;
}

} // namespace

void power_luminaire_wizard::open()
{
	m_open = true;
	if (m_models.empty())
		find_models();
	ImGui::SetWindowFocus("###powerluminairewizard");
}

void power_luminaire_wizard::show(std::string_view const Model)
{
	if (Model == "-")
	{
		m_open = false;
		return;
	}
	open();
	if (false == Model.empty())
		measure(Model);
}

void power_luminaire_wizard::find_models()
{
	std::error_code error;
	std::filesystem::recursive_directory_iterator walk{paths::models, std::filesystem::directory_options::follow_directory_symlink | std::filesystem::directory_options::skip_permission_denied,
	                                                   error};
	for (; !error && walk != std::filesystem::recursive_directory_iterator{}; walk.increment(error))
	{
		if (walk.depth() >= modelDepth)
			walk.disable_recursion_pending();
		if (auto model{modelOf(walk->path())}; false == model.empty())
			m_models.push_back(std::move(model));
	}
	std::ranges::sort(m_models);
	auto const [first, last]{std::ranges::unique(m_models)};
	m_models.erase(first, last);
	WriteLog(std::format("Power lines: {} models found in models/ for a luminaire", m_models.size()));
}

std::string power_luminaire_wizard::render()
{
	if (false == m_open)
		return {};
	auto const *viewport{ImGui::GetMainViewport()};
	ImGui::SetNextWindowPos(ImVec2(viewport->WorkPos.x + 0.5f * viewport->WorkSize.x, viewport->WorkPos.y + 0.5f * viewport->WorkSize.y), ImGuiCond_Appearing, ImVec2(0.5f, 0.5f));
	ImGui::SetNextWindowSize(ImVec2(560.0f * Global.ui_scale, 0.0f), ImGuiCond_Appearing);
	ImGui::SetNextWindowSizeConstraints(ImVec2(std::min(320.0f * Global.ui_scale, viewport->WorkSize.x), 0.0f), viewport->WorkSize);
	std::string added;
	if (ImGui::Begin((std::string(STR_C("Add a luminaire of a model")) + "###powerluminairewizard").c_str(), &m_open, ImGuiWindowFlags_NoCollapse))
	{
		render_model();
		if (m_read.has_value())
		{
			render_fit();
			render_data();
			render_source();
			if (render_add())
				added = add();
		}
		if (false == m_status.empty())
		{
			if (m_status_error)
				ImGui::PushStyleColor(ImGuiCol_Text, ui_style::Ink(ImVec4(1.0f, 0.45f, 0.4f, 1.0f)));
			ImGui::TextWrapped("%s", m_status.c_str());
			if (m_status_error)
				ImGui::PopStyleColor();
		}
	}
	ImGui::End();
	return added;
}

void power_luminaire_wizard::render_model()
{
	ImGui::SeparatorText(STR_C("The model"));
	ImGui::TextWrapped("%s", STR_C("A model of the game which isn't made as a luminaire of the power lines: its name in models/, typed, then picked from the list."));
	ImGui::SetNextItemWidth(-FLT_MIN);
	auto const entered{ImGui::InputTextWithHint("##powerwizardmodel", STR_C("a part of its name, e.g. latarnia"), m_typed.data(), m_typed.size(), ImGuiInputTextFlags_EnterReturnsTrue)};
	item_tooltip("The model in models/, without its extension (.t3d or .e3d): Enter reads the one of exactly this name, the list below shows those whose names hold what's typed");
	auto const typed{lowered(textOf(m_typed))};
	if (entered && false == typed.empty())
		measure(textOf(m_typed));
	if (typed.size() < 2 || typed == lowered(m_model))
	{
		if (false == m_model.empty())
			ImGui::TextWrapped(STR_C("Read: models/%s (%d parts)"), m_model.c_str(), static_cast<int>(m_parts.size()) - 1);
		return;
	}
	std::vector<std::string const *> found;
	for (auto const &model : m_models)
	{
		if (lowered(model).find(typed) != std::string::npos)
			found.push_back(&model);
		if (found.size() >= listedModels)
			break;
	}
	if (found.empty())
	{
		ImGui::TextWrapped("%s", STR_C("No model in models/ has that in its name."));
		return;
	}
	if (ImGui::BeginListBox("##powerwizardmodels", ImVec2(-FLT_MIN, 7.5f * ImGui::GetTextLineHeightWithSpacing())))
	{
		for (auto const *model : found)
		{
			if (ImGui::Selectable(model->c_str(), *model == m_model))
				measure(*model);
		}
		ImGui::EndListBox();
	}
	item_tooltip("The models whose names hold what's typed (at most 40): a click reads and measures the model");
}

void power_luminaire_wizard::render_fit()
{
	ImGui::SeparatorText(STR_C("How it hangs on the arm"));
	auto changed{false};
	if (begin_fields("##powerwizardfit", 0.40f))
	{
		field_row("Its axis along the arm##powerwizardaxis");
		std::array<char const *, 4> const axes{"+x", "-x", "+y", "-y"};
		changed = ImGui::Combo("##powerwizardaxis", &m_axis, axes.data(), static_cast<int>(axes.size()));
		item_tooltip("The axis of the model which runs from its spigot to its far end: hung, it runs along the arm, away from the pole. The model is only turned round its upright (its z)");
		field_row("Spigot (mm)##powerwizardspigot");
		changed = ImGui::DragFloat3("##powerwizardspigot", m_spigot.data(), 1.0f, -5000.0f, 5000.0f, "%.0f") || changed;
		item_tooltip("The point of the model the end of the arm goes into, x y z in mm in the axes of the model");
		field_row("Lit part##powerwizardlit");
		changed = partCombo("##powerwizardlit", m_parts, m_lit) || changed;
		item_tooltip("The part of the model shown with the light on (a glowing bowl), with the parts under it; (none): the model looks the same day and night. The light comes out under its middle");
		field_row("Unlit part##powerwizardunlit");
		changed = partCombo("##powerwizardunlit", m_parts, m_unlit) || changed;
		item_tooltip("The part of the model shown with the light off, in place of the lit one; (none): no such part");
		ImGui::EndTable();
	}
	if (changed)
		refit();
	if (ImGui::Button(STR_C("Guess again")))
		measure(m_model);
	item_tooltip("The axis, the spigot and the lit parts guessed anew: along the longer side of the model, from the end nearer to its origin; the parts named light_on and light_off");
	if (false == m_measure.has_value())
	{
		ImGui::TextWrapped("%s", STR_C("The model has no points to measure."));
		return;
	}
	auto const size{(m_measure->high - m_measure->low) * 1000.0};
	ImGui::TextWrapped(STR_C("Measured: %.0f mm long, %.0f mm wide, %.0f mm high; the spigot %.0f mm from its near end, the light %.0f mm along the arm and %.0f mm below the spigot"), size.x,
	                   size.y, size.z, 0.0 - m_measure->low.x * 1000.0, m_measure->lamp.x * 1000.0 + 0.0, 0.0 - m_measure->lamp.z * 1000.0);
}

void power_luminaire_wizard::render_data()
{
	ImGui::SeparatorText(STR_C("The luminaire"));
	if (false == begin_fields("##powerwizarddata", 0.40f))
		return;
	field_row("Code##powerwizardcode");
	ImGui::InputText("##powerwizardcode", m_data.code.data(), m_data.code.size());
	item_tooltip("The code of the luminaire in the catalogue, one word (letters, digits, - _ . , /), not taken by another");
	field_row("Maker##powerwizardmaker");
	ImGui::InputText("##powerwizardmaker", m_data.maker.data(), m_data.maker.size());
	item_tooltip("Who makes the luminaire; unknown when it isn't known");
	field_row("Name##powerwizardname");
	ImGui::InputText("##powerwizardname", m_data.name.data(), m_data.name.size());
	item_tooltip("The name of the luminaire as its maker gives it");
	field_row("Power (W)##powerwizardpower");
	ImGui::DragFloat("##powerwizardpower", &m_data.power, 1.0f, 1.0f, 2000.0f, "%.0f");
	item_tooltip("The power of its lamp, in watts");
	field_row("Flux (lm)##powerwizardflux");
	ImGui::DragFloat("##powerwizardflux", &m_data.flux, 10.0f, 1.0f, 200000.0f, "%.0f");
	item_tooltip("The flux of its light, in lumens: of its lamp, or of the whole luminaire as the line below says");
	field_row("Flux of##powerwizardfluxkind");
	std::array<char const *, 2> const kinds{STR_C("The luminaire"), STR_C("Its lamp")};
	ImGui::Combo("##powerwizardfluxkind", &m_data.flux_kind, kinds.data(), static_cast<int>(kinds.size()));
	item_tooltip("Whose flux the number above is: the luminaire's (its sheet gives it so, a LED one) or its lamp's (a discharge lamp: sodium, mercury)");
	field_row("Colour temperature (K)##powerwizardcct");
	ImGui::DragFloat("##powerwizardcct", &m_data.cct, 10.0f, 1000.0f, 10000.0f, "%.0f");
	item_tooltip("The colour of its light, in kelvins: 2000 a sodium lamp, 3000 to 4000 a white LED");
	field_row("Tilt (deg)##powerwizardtilt");
	ImGui::DragFloat("##powerwizardtilt", &m_data.tilt, 0.5f, 0.0f, 45.0f, "%.1f");
	item_tooltip("How much the luminaire is tilted up on the end of its arm, in degrees, besides the tilt of the arm");
	field_row("Arms it fits (mm)##powerwizardspigots");
	ImGui::DragFloat2("##powerwizardspigots", m_data.spigot_sizes.data(), 0.5f, 10.0f, 200.0f, "%.0f");
	item_tooltip("The diameters of the end of an arm the luminaire fits, in mm, from the least to the most: 42 to 60 for most street luminaires");
	ImGui::EndTable();
}

void power_luminaire_wizard::render_source()
{
	ImGui::SeparatorText(STR_C("Where the model comes from"));
	if (false == begin_fields("##powerwizardsource", 0.40f))
		return;
	field_row("Source##powerwizardsource");
	ImGui::InputText("##powerwizardsource", m_data.source.data(), m_data.source.size());
	item_tooltip("The id of the source in the catalogue, one word: the set of models, the author's thread; one already in the catalogue is used as it is");
	auto const known{PowerlineCatalogue().FindSource(textOf(m_data.source)) != nullptr};
	ImGui::BeginDisabled(known);
	field_row("Link##powerwizardurl");
	ImGui::InputText("##powerwizardurl", m_data.source_url.data(), m_data.source_url.size());
	item_tooltip("Where the set of models is: a link to its page or its thread, or its folder in models/");
	field_row("Title##powerwizardtitle");
	ImGui::InputText("##powerwizardtitle", m_data.source_title.data(), m_data.source_title.size());
	item_tooltip("What the source is: the set, its authors");
	ImGui::EndDisabled();
	ImGui::EndTable();
	if (known)
		ImGui::TextWrapped("%s", STR_C("This source is in the catalogue already: its link and title are kept."));
}

bool power_luminaire_wizard::render_add() const
{
	ImGui::Separator();
	std::string problem;
	auto const ready{luminaire(problem).has_value()};
	ImGui::TextWrapped(STR_C("It's written to %s"), BesideCatalogueOf(m_model).c_str());
	ImGui::BeginDisabled(false == ready);
	auto const pressed{ImGui::Button(STR_C("Add the luminaire"))};
	ImGui::EndDisabled();
	item_tooltip("The luminaire is written to the catalogue beside the model and the catalogue is read anew: it's in the list of the luminaires of the poles at once, under Also the models");
	if (false == ready)
	{
		ImGui::SameLine();
		ImGui::TextWrapped("%s", problem.c_str());
	}
	return pressed && ready;
}

void power_luminaire_wizard::measure(std::string_view const Model)
{
	std::string error;
	auto text{PowerlineModelText(Model, error)};
	std::optional<powerline::ModelText> read;
	if (text.has_value())
		read = powerline::ReadModelText(*text, error);
	if (false == read.has_value())
	{
		status(std::format("{} models/{}: {}", STR_C("The model can't be read:"), Model, error), true);
		return;
	}
	m_model = std::string{Model};
	copyInto(m_typed, Model);
	m_read = std::move(read);
	m_parts.assign(1, std::string{});
	for (auto const &part : m_read->parts)
		m_parts.push_back(part.name);
	auto const guessed{powerline::GuessFit(*m_read)};
	m_axis = static_cast<int>(guessed.axis);
	for (std::size_t axis = 0; axis < m_spigot.size(); ++axis)
		m_spigot[axis] = static_cast<float>(std::round(guessed.spigot[axis] * 1000.0));
	auto const index = [this](std::string const &Name) {
		auto const found{std::ranges::find(m_parts, Name)};
		return Name.empty() || found == m_parts.end() ? 0 : static_cast<int>(std::distance(m_parts.begin(), found));
	};
	m_lit = index(guessed.lit);
	m_unlit = index(guessed.unlit);
	auto const name{nameOf(Model)};
	std::string code{name};
	std::ranges::transform(code, code.begin(), [](unsigned char const Letter) { return std::isalnum(Letter) ? static_cast<char>(std::toupper(Letter)) : '-'; });
	copyInto(m_data.code, code);
	copyInto(m_data.maker, "unknown");
	copyInto(m_data.name, name);
	copyInto(m_data.source, sourceIdOf(Model));
	copyInto(m_data.source_url, std::format("models/{}", folderOf(Model)));
	copyInto(m_data.source_title, std::format("Models of models/{}", folderOf(Model)));
	refit();
	status(std::format("{} models/{}", STR_C("Read and measured:"), Model), false);
}

std::optional<powerline::LampFit> power_luminaire_wizard::fit() const
{
	if (false == m_read.has_value())
		return std::nullopt;
	powerline::LampFit fit{.axis = static_cast<powerline::FitAxis>(m_axis)};
	for (std::size_t axis = 0; axis < m_spigot.size(); ++axis)
		fit.spigot[axis] = m_spigot[axis] / 1000.0;
	if (m_lit > 0)
		fit.lit = m_parts[m_lit];
	if (m_unlit > 0)
		fit.unlit = m_parts[m_unlit];
	return fit;
}

void power_luminaire_wizard::refit()
{
	m_measure.reset();
	if (auto const hung{fit()}; hung.has_value())
		m_measure = powerline::MeasureFit(*m_read, *hung);
}

std::optional<powerline::Luminaire> power_luminaire_wizard::luminaire(std::string &Problem) const
{
	auto const hung{fit()};
	if (false == hung.has_value() || false == m_measure.has_value())
	{
		Problem = STR("The model isn't measured.");
		return std::nullopt;
	}
	auto const code{textOf(m_data.code)};
	if (false == catalogueWord(code) || false == catalogueWord(textOf(m_data.source)))
	{
		Problem = STR("The code and the source are each one word of letters, digits and - _ . , /");
		return std::nullopt;
	}
	if (PowerlineCatalogue().FindLuminaire(code) != nullptr)
	{
		Problem = STR("The code is taken by a luminaire of the catalogue.");
		return std::nullopt;
	}
	if (textOf(m_data.maker).empty() || textOf(m_data.name).empty() || textOf(m_data.source_url).empty() || textOf(m_data.source_title).empty())
	{
		Problem = STR("The maker, the name, the link and the title are needed.");
		return std::nullopt;
	}
	if (hung->lit.empty() && false == hung->unlit.empty())
	{
		Problem = STR("An unlit part goes with a lit one.");
		return std::nullopt;
	}
	auto const size{m_measure->high - m_measure->low};
	powerline::Luminaire lamp{.info = {code, textOf(m_data.source), "the sizes measured off the model in the editor"},
	                          .maker = textOf(m_data.maker),
	                          .name = textOf(m_data.name),
	                          .power = m_data.power,
	                          .flux = m_data.flux,
	                          .fluxKind = m_data.flux_kind == 1 ? powerline::FluxKind::lamp : powerline::FluxKind::luminaire,
	                          .cct = m_data.cct,
	                          .tiltFrom = m_data.tilt,
	                          .tiltTo = m_data.tilt,
	                          .spigotMin = std::min(m_data.spigot_sizes[0], m_data.spigot_sizes[1]) / 1000.0,
	                          .spigotMax = std::max(m_data.spigot_sizes[0], m_data.spigot_sizes[1]) / 1000.0,
	                          .length = size.x,
	                          .width = size.y,
	                          .height = size.z,
	                          .model = m_model,
	                          .fit = hung};
	if (lamp.length < 0.001 || lamp.width < 0.001 || lamp.height < 0.001)
	{
		Problem = STR("The model is flat: a luminaire needs a length, a width and a height.");
		return std::nullopt;
	}
	return lamp;
}

std::string power_luminaire_wizard::add()
{
	std::string problem;
	auto const lamp{luminaire(problem)};
	if (false == lamp.has_value())
	{
		status(problem, true);
		return {};
	}
	powerline::Source const source{textOf(m_data.source), textOf(m_data.source_url), textOf(m_data.source_title)};
	if (std::string error; false == AddBesideLuminaire(source, *lamp, error))
	{
		status(std::format("{} {}", STR_C("The luminaire can't be added:"), error), true);
		return {};
	}
	status(std::format("{} {} -> {}", STR_C("Added:"), lamp->info.code, BesideCatalogueOf(m_model)), false);
	// done: the window closes, the luminaire is chosen for the next pole
	m_open = false;
	return lamp->info.code;
}

std::string power_luminaire_wizard::add_guessed(std::string_view const Model, std::string_view const Code)
{
	measure(Model);
	if (false == m_read.has_value() || m_model != Model)
	{
		WriteLog(std::format("SELFTEST powerfit: {}", m_status));
		return {};
	}
	copyInto(m_data.code, Code);
	auto code{add()};
	WriteLog(std::format("SELFTEST powerfit: {}", m_status));
	return code;
}

void power_luminaire_wizard::status(std::string Text, bool const Error)
{
	m_status = std::move(Text);
	m_status_error = Error;
}
