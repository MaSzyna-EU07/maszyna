#include "stdafx.h"
#include "widgets/vehiclelist.h"
#include "utilities/Globals.h"
#include "utilities/utilities.h"
#include "simulation/simulation.h"
#include "vehicle/Driver.h"
#include "widgets/vehicleparams.h"
#include <format>
#include <memory>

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

            m_parent.add_owned_panel(std::make_unique<vehicleparams_panel>(vehicle->name()).release());
        }

        m_first_show = false;
        is_open = false;
        return;
    }

	for (TDynamicObject const *vehicle : simulation::Vehicles.sequence())
	{
		if (!vehicle->Mechanik)
			continue;

		auto const name{data_name_to_utf8(vehicle->name())};
		double speed = vehicle->GetVelocity();
		std::string timetable;
		if (vehicle->Mechanik)
			timetable = data_name_to_utf8(vehicle->Mechanik->TrainName()) + ", ";

		auto label = std::format("{}, {}{:f} km/h###", name, timetable, speed);

		ImGui::PushID(vehicle);
		if (ImGui::Button(label.c_str())) {
			m_parent.add_owned_panel(std::make_unique<vehicleparams_panel>(vehicle->name()).release());
		}
		ImGui::PopID();
	}
}
