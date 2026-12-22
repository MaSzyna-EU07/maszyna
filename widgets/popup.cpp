#include "stdafx.h"
#include "widgets/popup.h"
#include <format>

ui::popup::popup(ui_panel &panel) : m_parent(panel) {}

ui::popup::~popup() = default;

bool ui::popup::render()
{
	if (!m_id.size())
	{
		m_id = std::format("popup:{}", id++);
		ImGui::OpenPopup(m_id.c_str());
	}

	if (!ImGui::BeginPopup(m_id.c_str()))
		return true;

	render_content();

	ImGui::EndPopup();

	return false;
}

int ui::popup::id = 0;
