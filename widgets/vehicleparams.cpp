#include "stdafx.h"
#include "widgets/vehicleparams.h"
#include "utilities/Globals.h"
#include "utilities/utilities.h"
#include "simulation/simulation.h"
#include "application/driveruipanels.h"
#include "vehicle/Driver.h"
#include "vehicle/Train.h"
#include "physics/vehicle.h"

#include <format>

namespace
{

// the mark of the water heater in the list of the devices
char waterHeaterMark(physics::Vehicle const &Physics)
{
	if (true == Physics.WaterHeater.is_damaged)
		return '!';
	if (Physics.WaterHeater.is_active)
		return 'H';
	if (false == Physics.WaterHeater.breaker)
		return '-';
	return Physics.WaterHeater.is_enabled ? 'h' : '.';
}

// the mark of the converter in the list of the devices
char converterMark(physics::Vehicle const &Physics)
{
	if (false == Physics.converter.LocalSwitchOn())
		return '-';
	if (false == Physics.converter.IsAllowed())
		return '.';
	return Physics.converter.IsRunning() ? 'X' : 'x';
}

// the mark of the compressor in the list of the devices
char compressorMark(physics::Vehicle const &Physics)
{
	auto const &compressor{Physics.air.compressor};
	if (compressor.IsRunning())
		return 'C';
	if (false == compressor.LocalSwitchOn())
		return '-';
	return (compressor.IsAllowed() || compressor.config.start == start_t::automatic) ? 'c' : '.';
}

// the mark of a raised pantograph, with the voltage of the wire or without it
char pantographMark(bool const Raised, double const Voltage, char const Live, char const Dead)
{
	if (false == Raised)
		return '.';
	return Voltage > 0.0 ? Live : Dead;
}

// the mark of the pressure switch of the pantographs
char pressureSwitchMark(physics::Vehicle const &Physics)
{
	if (Physics.pantographAir.IsPressureLockActive())
		return '!';
	return Physics.pantographAir.IsPressureSwitchPrimed() ? '*' : '.';
}

// the mark of the water pump in the list of the devices
char waterPumpMark(physics::Vehicle const &Physics)
{
	if (Physics.WaterPump.is_active)
		return 'W';
	if (false == Physics.WaterPump.breaker)
		return '-';
	return Physics.WaterPump.is_enabled ? 'w' : '.';
}

// the mark of the fuel or the oil pump
char pumpMark(bool const Active, bool const Enabled, char const Running, char const Ready)
{
	if (Active)
		return Running;
	return Enabled ? Ready : '.';
}

// the cab the vehicle is driven from, its own or the one of the vehicle driven by its owner; 1 without either
int activeCab(physics::Vehicle const &Physics, TDynamicObject const &Vehicle)
{
	if (Physics.CabActive != 0)
		return Physics.CabActive;
	return Vehicle.ctOwner != nullptr ? Vehicle.ctOwner->Controlling()->CabActive : 1;
}

} // namespace

ui::vehicleparams_panel::vehicleparams_panel(const std::string &vehicle) : ui_panel(std::string(STR("Vehicle parameters")) + ": " + data_name_to_utf8(vehicle), false), m_vehicle_name(vehicle)
{
	vehicle_mini = GfxRenderer->Fetch_Texture("vehicle_mini");
}

void screen_window_callback(ImGuiSizeCallbackData *data)
{
	auto config = static_cast<const global_settings::pythonviewport_config *>(data->UserData);
	data->DesiredSize.y = data->DesiredSize.x * (float)config->size.y / (float)config->size.x;
}

void ui::vehicleparams_panel::draw_infobutton(const char *str, ImVec2 position, const ImVec4 color) const
{
	if (position.x != -1.0f)
	{
		ImVec2 window_size = ImGui::GetWindowSize();

		ImGuiStyle const &style = ImGui::GetStyle();
		ImVec2 text_size = ImGui::CalcTextSize(str);
		auto button_size = ImVec2(text_size.x + style.FramePadding.x * 2.0f, text_size.y + style.FramePadding.y * 2.0f);

		position.x = position.x * window_size.x / 512.0f - button_size.x / 2.0f;
		position.y = position.y * window_size.y / 118.0f - button_size.y / 2.0f;

		ImGui::SetCursorPos(position);
	}

	if ((color.x + color.y + color.z) / 3.0f < 0.5f)
		ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0f, 1.0f, 1.0f, 1.0f));
	else
		ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.0f, 0.0f, 0.0f, 1.0f));
	ImGui::PushStyleColor(ImGuiCol_Button, color);
	ImGui::PushStyleColor(ImGuiCol_ButtonActive, color);
	ImGui::PushStyleColor(ImGuiCol_ButtonHovered, color);

	ImGui::Button(str);
	ImGui::SameLine();

	ImGui::PopStyleColor(4);
}

void ui::vehicleparams_panel::draw_mini(const physics::Vehicle &physics) const
{
	if (vehicle_mini == null_handle)
		return;

	auto &tex = GfxRenderer->Texture(vehicle_mini);
	tex.create();

	ImVec2 innerSize = ImGui::GetContentRegionAvail();
	float x = innerSize.x;
	if (float y = x * ((float)tex.get_height() / static_cast<float>(tex.get_width())); ImGui::BeginChild("mini", ImVec2(x, y)))
	{
		using enum VehicleEnd;
		ImGui::Image((ImTextureID)(intptr_t)(tex.get_id()), ImVec2(x, y), ImVec2(0, 1), ImVec2(1, 0));

		if (physics.pantographs[rear].is_active)
			draw_infobutton("╨╨╨", ImVec2(126, 10));
		if (physics.pantographs[front].is_active)
			draw_infobutton("╨╨╨", ImVec2(290, 10));

		if (physics.lowVoltage.IsBatteryOn())
			draw_infobutton(STR_C("bat."), ImVec2(120, 55));
		if (physics.lineBreaker.IsClosed())
			draw_infobutton(STR_C("main."));
		if (physics.converter.IsRunning())
			draw_infobutton(STR_C("conv."));
		if (physics.air.compressor.IsRunning())
			draw_infobutton(STR_C("comp."));

		if (physics.WarningSignal())
			draw_infobutton(STR_C("horn"), ImVec2(361, 11));

		if (physics.LitLights()[front] & light::redmarker_left)
			draw_infobutton("o", ImVec2(490, 71), ImVec4(1.0f, 0.0f, 0.0f, 1.0f));
		else if (physics.LitLights()[front] & light::headlight_left)
			draw_infobutton("O", ImVec2(490, 71), ImVec4(1.0f, 1.0f, 1.0f, 1.0f));

		if (physics.LitLights()[front] & light::redmarker_right)
			draw_infobutton("o", ImVec2(443, 71), ImVec4(1.0f, 0.0f, 0.0f, 1.0f));
		else if (physics.LitLights()[front] & light::headlight_right)
			draw_infobutton("O", ImVec2(443, 71), ImVec4(1.0f, 1.0f, 1.0f, 1.0f));

		if (physics.LitLights()[front] & light::headlight_upper)
			draw_infobutton("O", ImVec2(467, 18), ImVec4(1.0f, 1.0f, 1.0f, 1.0f));
	}
	ImGui::EndChild();
}

namespace
{

using TextBuffer = std::array<char, 1024>;

// the screens of the cab the settings give windows to
void drawScreens(TTrain &Train)
{
	const TTrain::screenentry_sequence &screens = Train.get_screens();

	for (const auto &viewport : Global.python_viewports)
	{
		for (auto const &entry : screens)
		{
			if (entry.script != viewport.surface)
				continue;

			std::string window_name = STR("Screen") + "##" + viewport.surface;
			ImGui::SetNextWindowSizeConstraints(ImVec2(200, 200), ImVec2(2500, 2500), screen_window_callback, const_cast<global_settings::pythonviewport_config *>(&viewport));
			if (ImGui::Begin(window_name.c_str()))
			{
				glm::mat3 proj = glm::translate(glm::scale(glm::mat3(), 1.0f / viewport.scale), viewport.offset);

				auto uv0 = glm::vec2(proj * glm::vec3(0.0f, 1.0f, 1.0f));
				auto uv1 = glm::vec2(proj * glm::vec3(1.0f, 0.0f, 1.0f));

				ImVec2 innerSize = ImGui::GetContentRegionAvail();

				ImGui::Image((ImTextureID)(intptr_t)(entry.rt->shared_tex), innerSize, ImVec2(uv0.x, uv0.y), ImVec2(uv1.x, uv1.y));
			}
			ImGui::End();
		}
	}
}

bool dieselPowered(physics::Vehicle const &Physics)
{
	return (Physics.EngineType == TEngineType::DieselElectric) || (Physics.EngineType == TEngineType::DieselEngine);
}

// the devices of the vehicle and the power passed on through its couplers
void drawDevices(TDynamicObject const &Vehicle, physics::Vehicle const &Physics)
{
	TextBuffer buffer;
	std::snprintf(buffer.data(), buffer.size(), STR_C("Devices: %c%c%c%c%c%c%c%c%c%c%c%c%c%c%s%s\nPower transfers: %.0f@%.0f%s%s%s%.0f@%.0f"),
	              // devices
	              (Physics.lowVoltage.IsBatteryOn() ? 'B' : '.'), (Physics.lineBreaker.IsClosed() ? 'M' : '.'), (Physics.FuseFlag ? '!' : '.'), pantographMark(Physics.pantographs[VehicleEnd::rear].is_active, Physics.pantographCircuit.RearVoltage(), 'O', 'o'),
	              pantographMark(Physics.pantographs[VehicleEnd::front].is_active, Physics.pantographCircuit.FrontVoltage(), 'P', 'p'), pressureSwitchMark(Physics),
	              waterPumpMark(Physics),
	              waterHeaterMark(Physics),
	              pumpMark(Physics.FuelPump.is_active, Physics.FuelPump.is_enabled, 'F', 'f'), pumpMark(Physics.OilPump.is_active, Physics.OilPump.is_enabled, 'O', 'o'),
	              converterMark(Physics), (Physics.converter.IsOverloaded() ? '!' : '.'),
	              compressorMark(Physics),
	              (Physics.air.compressor.IsGovernorLocked() ? '!' : '.'), "", std::string(dieselPowered(Physics) ? STR(" oil pressure: ") + to_string(Physics.OilPump.pressure, 2) : "").c_str(),
	              // power transfers
	              Physics.Couplers[VehicleEnd::front].power_high.voltage, Physics.Couplers[VehicleEnd::front].power_high.current, std::string(Physics.Couplers[VehicleEnd::front].power_high.is_local ? "" : "-").c_str(),
	              std::string(Vehicle.DirectionGet() ? ":<<:" : ":>>:").c_str(), std::string(Physics.Couplers[VehicleEnd::rear].power_high.is_local ? "" : "-").c_str(),
	              Physics.Couplers[VehicleEnd::rear].power_high.voltage, Physics.Couplers[VehicleEnd::rear].power_high.current);

	ImGui::TextUnformatted(buffer.data());
}

// the controllers and the engine
void drawEngine(physics::Vehicle const &Physics)
{
	TextBuffer buffer;
	auto const isdieselinshuntmode{Physics.ShuntMode && Physics.EngineType == TEngineType::DieselElectric};

	std::snprintf(buffer.data(), buffer.size(),
	              STR_C("Controllers:\n master: %d(%d), secondary: %s\nEngine output: %.1f, current: %.0f\nRevolutions:\n engine: %.0f, motors: %.0f\n engine fans: %.0f, motor fans: %.0f+%.0f, "
	                    "cooling fans: %.0f+%.0f"),
	              // controllers
	              Physics.MainCtrlPos(), Physics.MainCtrlActualPos,
	              std::string(isdieselinshuntmode ? to_string(Physics.AnPos(), 2) + STR(" (shunt mode)") : std::format("{}({})", Physics.ScndCtrlPos(), Physics.ScndCtrlActualPos)).c_str(),
	              // engine
	              Physics.EnginePower, std::abs(Physics.TrainType() == train_type::emu ? Physics.ShowCurrent(0) : Physics.Im),
	              // revolutions
	              std::abs(Physics.enrot) * 60, std::abs(Physics.nrot()) * Physics.Transmision.Ratio * 60, Physics.RventRot * 60, std::abs(Physics.MotorBlowers[VehicleEnd::front].revolutions),
	              std::abs(Physics.MotorBlowers[VehicleEnd::rear].revolutions), Physics.diesel.heat.rpmw, Physics.diesel.heat.rpmw2);

	ImGui::TextUnformatted(buffer.data());

	if (dieselPowered(Physics))
	{
		std::snprintf(buffer.data(), buffer.size(), STR_C("\nTemperatures:\n engine: %.2f, oil: %.2f, water: %.2f%c%.2f"), Physics.diesel.heat.Ts, Physics.diesel.heat.To, Physics.diesel.heat.temperatura1,
		              (Physics.WaterCircuitsLink() ? '-' : '|'), Physics.diesel.heat.temperatura2);
		ImGui::TextUnformatted(buffer.data());
	}
}

// the brakes and the air
void drawBrakes(physics::Vehicle const &Physics)
{
	TextBuffer buffer;
	std::string brakedelay;
	{
		std::vector<std::pair<int, std::string>> delays{{bdelay_G, "G"}, {bdelay_P, "P"}, {bdelay_R, "R"}, {bdelay_M, "+Mg"}};

		for (auto const &[setting, mark] : delays)
		{
			if ((Physics.brakes.delaySetting & setting) == setting)
			{
				brakedelay += mark;
			}
		}
	}

	std::snprintf(buffer.data(), buffer.size(),
	              STR_C("Brakes:\n train: %.2f, independent: %.2f, mode: %d, delay: %s, load flag: %d\nBrake cylinder pressures:\n train: %.2f, independent: %.2f, status: 0x%.2x\nPipe pressures:\n "
	                    "brake: %.2f (hat: %.2f), main: %.2f, control: %.2f\nTank pressures:\n auxiliary: %.2f, main: %.2f, control: %.2f"),
	              // brakes
	              Physics.brakes.HandlePositionSmooth(), Physics.brakes.IndependentPosition(), Physics.brakes.operatingMode, brakedelay.c_str(), Physics.brakes.loadSetting,
	              // cylinders
	              Physics.brakes.cylinderPressure, Physics.brakes.independentCylinderPressure, Physics.brakes.distributor->GetBrakeStatus(),
	              // pipes
	              Physics.brakePipe.Pressure(), Physics.brakes.HandleCapPosition(), Physics.mainPipe.Pressure(), Physics.brakes.controlReservoirPressure,
	              // tanks
	              Physics.brakes.distributor->GetBRP(), Physics.air.MainReservoirPressure(), Physics.brakes.distributor->GetCRP());

	ImGui::TextUnformatted(buffer.data());

	if (Physics.EnginePowerSource.SourceType == TPowerSource::CurrentCollector)
	{
		std::snprintf(buffer.data(), buffer.size(), STR_C(" pantograph: %.2f%cMT"), Physics.pantographAir.Pressure(), (Physics.pantographAir.IsConnectedToMainReservoir() ? '-' : '|'));
		ImGui::TextUnformatted(buffer.data());
	}
}

// the forces, the acceleration, the velocity and the position
void drawMotion(TDynamicObject const &Vehicle, physics::Vehicle const &Physics)
{
	TextBuffer buffer;
	std::snprintf(buffer.data(), buffer.size(),
	              STR_C("Forces:\n tractive: %.1f, brake: %.1f, friction: %.2f%s\nAcceleration:\n tangential: %.2f, normal: %.2f (path radius: %s)\nVelocity: %.2f, distance traveled: %.2f\nPosition: "
	                    "[%.2f, %.2f, %.2f]"),
	              // forces
	              Physics.Ft() * 0.001f * activeCab(Physics, Vehicle) +
	                  0.001f,
	              Physics.Fb() * 0.001f, Physics.Adhesive(Physics.RunningTrack.friction), (Physics.SlippingWheels() ? " (!)" : ""),
	              // acceleration
	              Physics.AccSVBased(), Physics.AccN() + 0.001f, std::string(std::abs(Physics.RunningShape.R) > 10000.0 ? "~0" : to_string(Physics.RunningShape.R, 0)).c_str(),
	              // velocity
	              Vehicle.GetVelocity(), Physics.DistCounter(),
	              // position
	              Vehicle.GetPosition().x, Vehicle.GetPosition().y, Vehicle.GetPosition().z);

	ImGui::TextUnformatted(buffer.data());
}

// the electricity used and given back by the whole trainset
void drawElectricityUsage(TDynamicObject const &Vehicle)
{
	TextBuffer buffer;
	std::pair<double, double> TrainsetPowerMeter;

	TDynamicObject const *vehicle_iter = &Vehicle;
	while (vehicle_iter)
	{
		if (vehicle_iter->Next())
			vehicle_iter = vehicle_iter->Next();
		else
			break;
	}

	while (vehicle_iter)
	{
		TrainsetPowerMeter.first += vehicle_iter->physics->EnergyMeter.first;
		TrainsetPowerMeter.second += vehicle_iter->physics->EnergyMeter.second;
		vehicle_iter = vehicle_iter->Prev();
	}

	if (TrainsetPowerMeter.first != 0.0 || TrainsetPowerMeter.second != 0.0)
	{
		std::snprintf(buffer.data(), buffer.size(), STR_C("Electricity usage:\n drawn: %.1f kWh\n returned: %.1f kWh\n balance: %.1f kWh"), TrainsetPowerMeter.first, -TrainsetPowerMeter.second,
		              TrainsetPowerMeter.first + TrainsetPowerMeter.second);

		ImGui::TextUnformatted(buffer.data());
	}
}

} // namespace

void ui::vehicleparams_panel::drawCommands(TDynamicObject const &Vehicle) const
{
	if (ImGui::Button(STR_C("Radiostop")))
		m_relay.post(user_command::radiostopsend, 0.0, 0.0, GLFW_PRESS, 0, Vehicle.GetPosition());
	ImGui::SameLine();

	if (ImGui::Button(STR_C("Stop and repair")))
		m_relay.post(user_command::resetconsist, 0.0, 0.0, GLFW_PRESS, 0, glm::vec3(0.0f), &Vehicle.name());
	ImGui::SameLine();

	if (ImGui::Button(STR_C("Reset position")))
	{
		// by the name: the track itself may be gone with its region of the logic, and is found again when it's back
		std::string payload = Vehicle.name() + '%' + Vehicle.initial_track_name;
		m_relay.post(user_command::consistteleport, 0.0, 0.0, GLFW_PRESS, 0, glm::vec3(0.0f), &payload);
		m_relay.post(user_command::resetconsist, 0.0, 0.0, GLFW_PRESS, 0, glm::vec3(0.0f), &Vehicle.name());
	}

	if (ImGui::Button(STR_C("Refill main tank")))
		m_relay.post(user_command::fillcompressor, 0.0, 0.0, GLFW_PRESS, 0, glm::vec3(0.0f), &Vehicle.name());
	ImGui::SameLine();

	if (ImGui::Button(STR_C("Rupture main pipe")))
		m_relay.post(user_command::pullalarmchain, 0.0, 0.0, GLFW_PRESS, 0, glm::vec3(0.0f), &Vehicle.name());
	ImGui::SameLine();

	ImGui::Button(STR_C("independent brake releaser"));
	if (ImGui::IsItemClicked())
		m_relay.post(user_command::consistreleaser, 0.0, 0.0, GLFW_PRESS, 0, glm::vec3(0.0f), &Vehicle.name());
	if (ImGui::IsItemDeactivated())
		m_relay.post(user_command::consistreleaser, 0.0, 0.0, GLFW_RELEASE, 0, glm::vec3(0.0f), &Vehicle.name());

	if (Vehicle.physics->V() < 0.01)
	{
		if (ImGui::Button(STR_C("Move +500m")))
			m_relay.post(user_command::dynamicmove, 500.0, 0.0, GLFW_PRESS, 0, glm::vec3(0.0f), &Vehicle.name());
		ImGui::SameLine();

		if (ImGui::Button(STR_C("Move -500m")))
			m_relay.post(user_command::dynamicmove, -500.0, 0.0, GLFW_PRESS, 0, glm::vec3(0.0f), &Vehicle.name());
	}
}

void ui::vehicleparams_panel::render_contents()
{
	TDynamicObject const *vehicle_ptr = simulation::Vehicles.find(m_vehicle_name);
	if (!vehicle_ptr)
	{
		is_open = false;
		return;
	}

	if (TTrain *train_ptr = simulation::Trains.find(m_vehicle_name); train_ptr != nullptr)
	{
		drawScreens(*train_ptr);
	}

	TDynamicObject const &vehicle = *vehicle_ptr;
	physics::Vehicle const &physics = *vehicle.physics;

	drawDevices(vehicle, physics);
	drawEngine(physics);
	drawBrakes(physics);
	drawMotion(vehicle, physics);
	drawElectricityUsage(vehicle);
	draw_mini(physics);
	drawCommands(vehicle);
}
