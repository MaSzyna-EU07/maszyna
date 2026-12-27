#pragma once

#include "application/uilayer.h"
#include "utilities/translation.h"
#include "input/command.h"
#include "rendering/renderer.h"

namespace ui
{
class vehicleparams_panel : public ui_panel
{
	std::string m_vehicle_name;
	[[no_unique_address]] command_relay m_relay;
	texture_handle vehicle_mini;

	void draw_infobutton(const char *str, ImVec2 pos = ImVec2(-1.0f, -1.0f), const ImVec4 color = ImVec4(1.0f, 1.0f, 0.0f, 1.0f)) const;
	void draw_mini(const physics::Vehicle &physics) const;
	void drawCommands(TDynamicObject const &Vehicle) const;
  public:
	explicit vehicleparams_panel(const std::string &vehicle);

	void render_contents() override;
};
} // namespace ui
