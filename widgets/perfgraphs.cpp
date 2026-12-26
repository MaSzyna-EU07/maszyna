#include "stdafx.h"
#include "widgets/perfgraphs.h"
#include "utilities/Timer.h"
#include "utilities/translation.h"

#include <format>

namespace {

float milliseconds(Timer::stopwatch const &Stopwatch) {
	return static_cast<float>(static_cast<double>(Stopwatch.last().count()) / 1000.0);
}

} // namespace

perfgraph_panel::perfgraph_panel() : ui_panel(STR("Performance"), false) {}

void perfgraph_panel::render_contents() {
	if (ImGui::BeginCombo(STR_C("Timer"), timer_label[current_timer].c_str())) // The second parameter is the label previewed before opening the combo.
	{
		for (size_t i = 0; i < (size_t)TIMER_MAX; i++)
		{
			bool is_selected = (current_timer == (timers_e)i);
			if (ImGui::Selectable(timer_label[i].c_str(), is_selected))
				current_timer = (timers_e)i;
			if (is_selected)
				ImGui::SetItemDefaultFocus();
		}
		ImGui::EndCombo();
	}

	auto const sample{last_milliseconds()};
	if (false == sample.has_value())
		return;

	history[history_pos] = *sample;
	const std::string label = std::format("{:f}ms", history[history_pos]);

	history_pos++;
	if (history_pos >= history.size())
		history_pos = 0;

	ImGui::SliderFloat(STR_C("Range"), &max, 0.1f, 250.0f);
	ImGui::PlotLines("##timer", &history[0], static_cast<int>(history.size()), static_cast<int>(history_pos), label.c_str(), 0.0f, max, ImVec2(500, 200));
}

// the time of the chosen timer in its last measurement [ms]; sim_ai is the sum of the AI drivers of the vehicles over the last frame
std::optional<float> perfgraph_panel::last_milliseconds() const {
	switch (current_timer) {
	case gfx_total:
		return milliseconds(Timer::subsystem.gfx_total);
	case gfx_color:
		return milliseconds(Timer::subsystem.gfx_color);
	case gfx_shadows:
		return milliseconds(Timer::subsystem.gfx_shadows);
	case gfx_reflections:
		return milliseconds(Timer::subsystem.gfx_reflections);
	case gfx_swap:
		return milliseconds(Timer::subsystem.gfx_swap);
	case gfx_gui:
		return milliseconds(Timer::subsystem.gfx_gui);
	case gfx_animate:
		return milliseconds(Timer::subsystem.gfx_animate);
	case sim_total:
		return milliseconds(Timer::subsystem.sim_total);
	case sim_dynamics:
		return milliseconds(Timer::subsystem.sim_dynamics);
	case sim_events:
		return milliseconds(Timer::subsystem.sim_events);
	case sim_ai:
		return Timer::subsystem.vehicles_ai.last();
	case mainloop_total:
		return milliseconds(Timer::subsystem.mainloop_total);
	default:
		return std::nullopt;
	}
}
