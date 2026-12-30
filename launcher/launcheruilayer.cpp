#include "stdafx.h"
#include "launcher/launcheruilayer.h"
#include "utilities/globalsession.h"
#include "application/application.h"
#include "utilities/translation.h"

launcher_ui::launcher_ui() : m_scenery_scanner(m_vehicles_bank), m_scenerylist_panel(m_scenery_scanner)
{
	m_vehicles_bank.scan_textures();
	m_scenery_scanner.scan();

	add_external_panel(&m_scenerylist_panel);
	add_external_panel(&m_savedgames_panel);
	add_external_panel(&m_keymapper_panel);
	add_external_panel(&m_editorshortcuts_panel);
	add_external_panel(&m_vehiclepicker_panel);
	add_external_panel(&m_scenerywizard_panel);
	// the log F9 shows, which the base adds only with loadinglog
	m_logpanel.is_open = false;
	if (false == Global.loading_log)
		add_external_panel(&m_logpanel);

	open_panel(Global.editor_session ? static_cast<ui_panel *>(&m_scenerywizard_panel) : &m_scenerylist_panel);
	if (Global.launcher_saved_games && false == Global.editor_session)
		open_saved_games();
	m_suppress_menu = true;

}

bool launcher_ui::on_key(const int Key, const int Action)
{
	if (m_scenerylist_panel.on_key(Key, Action))
		return true;
	if (m_keymapper_panel.key(Key))
		return true;

	return ui_layer::on_key(Key, Action);
}

void launcher_ui::on_window_resize(int w, int h)
{
	open_panel(m_current_panel);
}

void launcher_ui::render_()
{
	ImGuiWindowFlags flags = ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoMove;
	const float topbar_height = 50 * Global.ui_scale;
	auto const topbar_button_size = ImVec2(150 * Global.ui_scale, topbar_height - 16);
	ImGui::SetNextWindowPos(ImVec2(0, 0));
    ImGui::SetNextWindowSize(ImVec2(static_cast<float>(Global.window_size.x), topbar_height));

	if (ImGui::Begin(STR_C("Main menu"), nullptr, flags)) {
		if (ImGui::Button(STR_C("Scenario list"), topbar_button_size))
			open_panel(&m_scenerylist_panel);
		ImGui::SameLine();
		if (false == Global.editor_session)
		{
			if (ImGui::Button(STR_C("Saved games"), topbar_button_size))
				open_saved_games();
			ImGui::SameLine();
		}
		if (ImGui::Button(STR_C("Vehicle list"), topbar_button_size))
			open_panel(&m_vehiclepicker_panel);
		ImGui::SameLine();
		// an edit session shows the shortcuts of the editor, not the keys of the simulator
		if (Global.editor_session)
		{
			if (ImGui::Button(STR_C("Keyboard shortcuts"), topbar_button_size))
				open_panel(&m_editorshortcuts_panel);
		}
		else if (ImGui::Button(STR_C("Keymapper"), topbar_button_size))
			open_panel(&m_keymapper_panel);
		ImGui::SameLine();
		if (ImGui::Button(STR_C("New scenery"), topbar_button_size))
			open_panel(&m_scenerywizard_panel);
		ImGui::SameLine();
        if (ImGui::Button(STR_C("Quit"), topbar_button_size))
            Application.queue_quit(false);
	}
	ImGui::End();
}

void launcher_ui::close_panels()
{
	m_scenerylist_panel.is_open = false;
	m_savedgames_panel.is_open = false;
	m_vehiclepicker_panel.is_open = false;
	m_keymapper_panel.is_open = false;
	m_editorshortcuts_panel.is_open = false;
	m_scenerywizard_panel.is_open = false;
}

void launcher_ui::open_saved_games()
{
	m_savedgames_panel.refresh();
	open_panel(&m_savedgames_panel);
}

void launcher_ui::open_panel(ui_panel* panel)
{
	close_panels();
	const float topbar_height = 50 * Global.ui_scale;
	panel->pos = glm::vec2(0, topbar_height);
	panel->size = glm::vec2(static_cast<float>(Global.window_size.x), static_cast<float>(Global.window_size.y) - topbar_height);
	panel->no_title_bar = true;
	// it fills the window: a click in it isn't to hide the log and the question whether to quit under it
	panel->window_flags = ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoBringToFrontOnFocus;
	panel->is_open = true;

	m_current_panel = panel;
}
