#include "stdafx.h"
#include "widgets/vehiclelist.h"
#include "utilities/Globals.h"
#include "simulation/simulation.h"
#include "vehicle/Driver.h"
#include "widgets/vehicleparams.h"
#include <format>

ui::vehiclelist_panel::vehiclelist_panel(ui_layer &parent)
    : ui_panel(STR_C("Vehicle list"), false), m_parent(parent)
{
}

void ui::vehiclelist_panel::render_contents()
{
    if (m_first_show && Global.gui_trainingdefault) {
        for (TDynamicObject const *vehicle : simulation::Vehicles.sequence())
        {
            if (!vehicle->Mechanik || vehicle->name() != ToLower(Global.local_start_vehicle))
                continue;

            ui_panel *panel = new vehicleparams_panel(vehicle->name());
            m_parent.add_owned_panel(panel);
        }

        m_first_show = false;
        is_open = false;
        return;
    }

	for (TDynamicObject const *vehicle : simulation::Vehicles.sequence())
	{
		if (!vehicle->Mechanik)
			continue;

		std::string name = vehicle->name();
		double speed = vehicle->GetVelocity();
		std::string timetable;
		if (vehicle->Mechanik)
			timetable = vehicle->Mechanik->TrainName() + ", ";

		auto label = std::format("{}, {}{:f} km/h###", name, timetable, speed);

		ImGui::PushID(vehicle);
		if (ImGui::Button(label.c_str())) {
			ui_panel *panel = new vehicleparams_panel(vehicle->name());
			m_parent.add_owned_panel(panel);
		}
		ImGui::PopID();
	}
}
