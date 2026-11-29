#include "stdafx.h"
#include "golden.h"
#include "doctest.h"

#include <array>
#include <charconv>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>

#include "physics/brakes.h"

namespace test {

namespace {

// the number the traces record for the type of a vehicle: the bit it was before the type became an enum, so the traces
// recorded before it still compare
int legacy_code(train_type const Type) {
	switch (Type) {
	case train_type::emu: return 0x1;
	case train_type::et41: return 0x2;
	case train_type::et42: return 0x4;
	case train_type::pseudodiesel: return 0x8;
	case train_type::et22: return 0x10;
	case train_type::sn61: return 0x20;
	case train_type::ep05: return 0x40;
	case train_type::et40: return 0x80;
	case train_type::skoda181: return 0x100;
	case train_type::dmu: return 0x200;
	case train_type::generic: return 0;
	}
	return 0;
}

} // namespace

namespace channels {

std::vector<channel> motion() {
	return {
	    {"V", [](auto const &M) { return M.V(); }},
	    {"DistCounter", [](auto const &M) { return M.DistCounter(); }},
	    {"AccS", [](auto const &M) { return M.AccS(); }},
	    {"nrot", [](auto const &M) { return M.nrot(); }},
	    {"Ft", [](auto const &M) { return M.Ft(); }},
	    {"Fb", [](auto const &M) { return M.Fb(); }},
	    {"FStand", [](auto const &M) { return M.FStand; }},
	    {"SlippingWheels", [](auto const &M) { return M.SlippingWheels() ? 1.0 : 0.0; }},
	};
}

std::vector<channel> traction() {
	return {
	    {"Mains", [](auto const &M) { return M.lineBreaker.IsClosed() ? 1.0 : 0.0; }},
	    {"DirActive", [](auto const &M) { return M.DirActive; }},
	    {"MainCtrlPos", [](auto const &M) { return M.MainCtrlPos(); }},
	    {"MainCtrlActualPos", [](auto const &M) { return M.MainCtrlActualPos; }},
	    {"ScndCtrlPos", [](auto const &M) { return M.ScndCtrlPos(); }},
	    {"ScndCtrlActualPos", [](auto const &M) { return M.ScndCtrlActualPos; }},
	    {"Im", [](auto const &M) { return M.Im; }},
	    {"Itot", [](auto const &M) { return M.Itot; }},
	    {"EngineVoltage", [](auto const &M) { return M.EngineVoltage; }},
	    {"EnginePower", [](auto const &M) { return M.EnginePower; }},
	    {"enrot", [](auto const &M) { return M.enrot; }},
	    {"dizel_fill", [](auto const &M) { return M.diesel.fill; }},
	    {"eimv_pr", [](auto const &M) { return M.inductionMotor.forceShare; }},
	    {"DynamicBrakeFlag", [](auto const &M) { return M.brakes.electrodynamic.on ? 1.0 : 0.0; }},
	};
}

std::vector<channel> brakes() {
	return {
	    {"BrakeCtrlPos", [](auto const &M) { return M.brakes.HandlePosition(); }},
	    {"PipePress", [](auto const &M) { return M.brakePipe.Pressure(); }},
	    {"BrakePress", [](auto const &M) { return M.brakes.cylinderPressure; }},
	    {"LocBrakePress", [](auto const &M) { return M.brakes.independentCylinderPressure; }},
	    {"BRP", [](auto const &M) { return M.brakes.distributor->GetBRP(); }},
	    {"VRP", [](auto const &M) { return M.brakes.distributor->GetVRP(); }},
	    {"CRP", [](auto const &M) { return M.brakes.distributor->GetCRP(); }},
	};
}

std::vector<channel> air() {
	return {
	    {"Compressor", [](auto const &M) { return M.air.MainReservoirPressure(); }},
	    {"CompressorFlag", [](auto const &M) { return M.air.compressor.IsRunning() ? 1.0 : 0.0; }},
	    {"ScndPipePress", [](auto const &M) { return M.mainPipe.Pressure(); }},
	};
}

std::vector<channel> handles() {
	std::vector<channel> result{
	    {"BrakeCtrlPosR", [](auto const &M) { return M.brakes.HandlePositionReal(); }},
	    {"dpMainValve", [](auto const &M) { return M.brakes.driverValveFlow; }},
	    {"HandleCP", [](auto const &M) { return M.brakes.driverValve->GetCP(); }},
	    {"HandleRP", [](auto const &M) { return M.brakes.driverValve->GetRP(); }},
	    {"HandleEP", [](auto const &M) { return M.brakes.driverValve->GetEP(); }},
	    {"LocalBrakePosA", [](auto const &M) { return M.brakes.IndependentPosition(); }},
	    {"dpLocalValve", [](auto const &M) { return M.brakes.independentValveFlow; }},
	};
	for (int i = 0; i < 5; ++i) {
		result.emplace_back(std::format("HandleSound{}", i), [i](auto const &M) { return M.brakes.driverValve->GetSound(i); });
	}
	return result;
}

std::vector<channel> doors() {
	std::vector<channel> result{
	    {"DoorsLocked", [](auto const &M) { return M.Doors.is_locked ? 1.0 : 0.0; }},
	};
	for (auto const side : VehicleSides) {
		auto const name{std::string{side == VehicleSide::right ? "Right" : "Left"}};
		result.emplace_back(name + "Position", [side](auto const &M) { return M.Doors.instances[side].position; });
		result.emplace_back(name + "Step", [side](auto const &M) { return M.Doors.instances[side].step_position; });
		result.emplace_back(name + "Open", [side](auto const &M) { return M.Doors.instances[side].is_open ? 1.0 : 0.0; });
		result.emplace_back(name + "Closed", [side](auto const &M) { return M.Doors.instances[side].is_closed ? 1.0 : 0.0; });
		result.emplace_back(name + "Permit", [side](auto const &M) { return M.Doors.instances[side].open_permit ? 1.0 : 0.0; });
	}
	return result;
}

std::vector<channel> parameters() {
	std::vector<channel> result{
	    {"CategoryFlag", [](auto const &M) { return M.CategoryFlag; }},
	    {"TrainType", [](auto const &M) { return legacy_code(M.TrainType()); }},
	    {"EngineType", [](auto const &M) { return static_cast<int>(M.EngineType); }},
	    {"Vmax", [](auto const &M) { return M.Vmax(); }},
	    {"Mass", [](auto const &M) { return M.Mass(); }},
	    {"TotalMass", [](auto const &M) { return M.TotalMass(); }},
	    {"Mred", [](auto const &M) { return M.Mred(); }},
	    {"Power", [](auto const &M) { return M.Power; }},
	    {"HeatingPower", [](auto const &M) { return M.trainHeating.config.power; }},
	    {"LightPower", [](auto const &M) { return M.LightPower; }},
	    {"BatteryVoltage", [](auto const &M) { return M.lowVoltage.BatteryVoltage(); }},
	    {"Cx", [](auto const &M) { return M.Cx; }},
	    {"WheelDiameter", [](auto const &M) { return M.WheelDiameter(); }},
	    {"TrackW", [](auto const &M) { return M.TrackW; }},
	    {"AxleInertialMoment", [](auto const &M) { return M.AxleInertialMoment; }},
	    {"NPoweredAxles", [](auto const &M) { return M.NPoweredAxles(); }},
	    {"NAxles", [](auto const &M) { return M.NAxles(); }},
	    {"BearingType", [](auto const &M) { return M.BearingType; }},
	    {"ADist", [](auto const &M) { return M.ADist(); }},
	    {"BDist", [](auto const &M) { return M.BDist(); }},
	    {"NBpA", [](auto const &M) { return M.brakes.config.blocksPerAxle; }},
	    {"SandCapacity", [](auto const &M) { return M.SandCapacity; }},
	    {"BrakeSystem", [](auto const &M) { return static_cast<int>(M.brakes.config.kind); }},
	    {"BrakeValve", [](auto const &M) { return static_cast<int>(M.brakes.config.distributorType); }},
	    {"BrakeHandle", [](auto const &M) { return static_cast<int>(M.brakes.config.driverValveType); }},
	    {"BrakeLocHandle", [](auto const &M) { return static_cast<int>(M.brakes.config.independentValveType); }},
	    {"LocalBrake", [](auto const &M) { return static_cast<int>(M.brakes.config.localKind); }},
	    {"ASBType", [](auto const &M) { return M.brakes.config.antiSlipType; }},
	    {"MaxBrakeForce", [](auto const &M) { return M.brakes.config.maxForce; }},
	    {"P2FTrans", [](auto const &M) { return M.brakes.config.pressureToForce; }},
	    {"BrakeMethod", [](auto const &M) { return M.brakes.config.method; }},
	    {"HighPipePress", [](auto const &M) { return M.brakes.config.pipeHighPressure; }},
	    {"LowPipePress", [](auto const &M) { return M.brakes.config.pipeLowPressure; }},
	    {"DeltaPipePress", [](auto const &M) { return M.brakes.config.pipePressureRange; }},
	    {"CntrlPipePress", [](auto const &M) { return M.brakes.controlReservoirPressure; }},
	    {"BrakeVolume", [](auto const &M) { return M.brakes.config.cylinderVolume; }},
	    {"BrakeVVolume", [](auto const &M) { return M.brakes.config.valveVolume; }},
	    {"VeselVolume", [](auto const &M) { return M.air.config.mainReservoirVolume; }},
	    {"BrakeCylNo", [](auto const &M) { return M.brakes.config.cylinders.count; }},
	    {"BrakeCylRadius", [](auto const &M) { return M.brakes.config.cylinders.radius; }},
	    {"BrakeCylDist", [](auto const &M) { return M.brakes.config.cylinders.stroke; }},
	    {"BrakeCylSpring", [](auto const &M) { return M.brakes.config.cylinders.springForce; }},
	    {"BrakeSlckAdj", [](auto const &M) { return M.brakes.config.cylinders.slackAdjusterForce; }},
	    {"BrakeRigEff", [](auto const &M) { return M.brakes.config.cylinders.riggingEfficiency; }},
	    {"RapidMult", [](auto const &M) { return M.brakes.config.rapidRatio; }},
	    {"RapidVel", [](auto const &M) { return M.brakes.config.rapidSpeed; }},
	    {"BrakeValveSize", [](auto const &M) { return M.brakes.config.distributorSize; }},
	    {"MinCompressor", [](auto const &M) { return M.air.compressor.config.minPressure; }},
	    {"MaxCompressor", [](auto const &M) { return M.air.compressor.config.maxPressure; }},
	    {"CompressorSpeed", [](auto const &M) { return M.air.compressor.config.speed; }},
	    {"EmergencyValveOn", [](auto const &M) { return M.brakes.emergencyValve.onPressure; }},
	    {"AirLeakRate", [](auto const &M) { return M.air.config.leakRate; }},
	    {"BrakeCtrlPosNo", [](auto const &M) { return M.brakes.config.handlePositions; }},
	    {"MainCtrlPosNo", [](auto const &M) { return M.MainCtrlPosNo; }},
	    {"ScndCtrlPosNo", [](auto const &M) { return M.ScndCtrlPosNo(); }},
	    {"LightsPosNo", [](auto const &M) { return M.LightsPosNo; }},
	    {"MBrake", [](auto const &M) { return M.brakes.config.hasHandBrake ? 1.0 : 0.0; }},
	    {"StopBrakeDecc", [](auto const &M) { return M.brakes.holding.deceleration; }},
	    {"BrakeDelays", [](auto const &M) { return M.brakes.config.availableDelays; }},
	    {"BrakeOpModes", [](auto const &M) { return M.brakes.config.availableOperatingModes; }},
	    {"Imin", [](auto const &M) { return M.Imin(); }},
	    {"Imax", [](auto const &M) { return M.Imax; }},
	    {"EIMCtrlType", [](auto const &M) { return M.EIMCtrlType; }},
	    {"Volume", [](auto const &M) { return M.brakes.reservoirAir; }},
	    {"PantVolume", [](auto const &M) { return M.pantographAir.Volume(); }},
	};
	for (int i = 0; i < 5; ++i) {
		result.emplace_back(std::format("MaxBrakePress{}", i), [i](auto const &M) { return M.brakes.config.maxCylinderPressure[i]; });
	}
	for (int i = 0; i < 3; ++i) {
		result.emplace_back(std::format("BrakeCylMult{}", i), [i](auto const &M) { return M.brakes.config.cylinders.leverRatio[i]; });
	}
	return result;
}

std::vector<channel> operator+(std::vector<channel> Left, std::vector<channel> const &Right) {
	Left.insert(Left.end(), Right.begin(), Right.end());
	return Left;
}

} // namespace channels

namespace {

bool environment(char const *Name) {
	auto const *value{std::getenv(Name)};
	return value != nullptr && value[0] != '\0' && value[0] != '0';
}

std::string number(double Value) {
	// the shortest text which reads back as the same double
	std::array<char, 32> text{};
	auto const result{std::to_chars(text.data(), text.data() + text.size(), Value)};
	return {text.data(), result.ptr};
}

// a line of the file, whichever line ends the checkout gave it
bool read_line(std::ifstream &File, std::string &Line) {
	if (false == static_cast<bool>(std::getline(File, Line))) {
		return false;
	}
	if (false == Line.empty() && Line.back() == '\r') {
		Line.pop_back();
	}
	return true;
}

std::vector<std::string> split(std::string const &Line) {
	std::vector<std::string> fields;
	std::stringstream stream(Line);
	std::string field;
	while (std::getline(stream, field, ',')) {
		fields.push_back(field);
	}
	if (false == Line.empty() && Line.back() == ',') {
		fields.emplace_back();
	}
	return fields;
}

bool same(std::string const &Recorded, std::string const &Now, bool const Exact) {
	if (Recorded == Now) {
		return true;
	}
	if (Exact) {
		return false;
	}
	char *end{nullptr};
	auto const recorded{std::strtod(Recorded.c_str(), &end)};
	auto const now{std::strtod(Now.c_str(), &end)};
	if (std::isnan(recorded) || std::isnan(now)) {
		return std::isnan(recorded) && std::isnan(now);
	}
	return std::abs(recorded - now) <= 1e-9 * std::max(std::abs(recorded), std::abs(now)) + 1e-12;
}

} // namespace

trace::trace(std::string Name, std::vector<channel> Channels, int Every, bool Figures)
    : m_name(std::move(Name)), m_channels(std::move(Channels)), m_every(Every), m_keep_figures(Figures) {}

void trace::sample(double Time, physics::Vehicle const &Vehicle) {
	// the invariants on every step, the first time each is broken
	for (auto const &invariant : invariants()) {
		if (std::ranges::find(m_broken, invariant.name) != m_broken.end()) {
			continue;
		}
		if (false == invariant.holds(Vehicle, Time, m_sampled ? &m_before : nullptr)) {
			m_broken.push_back(invariant.name);
			m_violations.push_back(std::format("invariant \"{}\" broken in {} at {:.3f} s{}: {}", invariant.name, m_name, Time,
			                                   m_last_event.empty() ? std::string{} : std::format(", after \"{}\"", m_last_event), invariant.explain(Vehicle)));
		}
	}
	m_before = {Time, Vehicle.V(), Vehicle.DistCounter()};
	m_sampled = true;
	m_figures.sample(Time, Vehicle);

	if (m_step++ % m_every != 0) {
		return;
	}
	// the time is a label, summed up from the steps: milliseconds are all it needs
	auto row{std::format("{:.3f}", Time)};
	for (auto const &channel : m_channels) {
		row += "," + number(channel.value(Vehicle));
	}
	row += "," + m_event;
	m_event.clear();
	m_rows.push_back(row);
}

void trace::mark(std::string const &Event) {
	m_event += (m_event.empty() ? "" : " ") + Event;
	m_last_event = Event;
	m_figures.mark(Event);
}

void trace::check_figures(std::filesystem::path const &Path, bool const Exact) const {
	// like the samples, the key figures are recorded on the code before a change and compared after it
	std::ifstream file(Path, std::ios::binary);
	if (false == file.is_open()) {
		if (Exact) {
			FAIL_CHECK("no key figures " << Path.string() << ", run the tests with EU07_UNIT_TESTS_UPDATE_GOLDEN=1 on the code before the change to record them");
		}
		return;
	}
	std::vector<std::string> recorded;
	std::string line;
	while (read_line(file, line)) {
		recorded.push_back(line);
	}
	auto const differences{figures::compare(recorded, m_figures.lines())};
	if (false == differences.empty()) {
		std::string text;
		for (auto const &difference : differences) {
			text += "\n  " + difference;
		}
		FAIL_CHECK("key figures of " << m_name << " differ:" << text);
	}
}

void trace::check() const {
	for (std::size_t i = 0; i < m_violations.size(); ++i) {
		if (false == excused(m_name, m_broken[i])) {
			FAIL_CHECK(m_violations[i]);
		}
	}

	std::string header{"time"};
	for (auto const &channel : m_channels) {
		header += "," + channel.name;
	}
	header += ",event";

	// no spaces in the file names: the build depends on the files, and make doesn't take to them
	auto name{m_name};
	std::ranges::replace(name, ' ', '_');
	std::filesystem::path const filename{name + ".csv"};
	auto const path{std::filesystem::path{EU07_UNIT_TESTS_DATA} / "golden" / filename};
	auto figurespath{path};
	figurespath.replace_extension(".figures");
	if (environment("EU07_UNIT_TESTS_UPDATE_GOLDEN")) {
		record(path, figurespath, header);
		return;
	}

	// the samples aren't kept in the repository, they're recorded on the code before a change and compared after it
	auto const exact{environment("EU07_UNIT_TESTS_GOLDEN_EXACT")};
	if (m_keep_figures) {
		check_figures(figurespath, exact);
	}
	check_samples(path, header, exact);
}

void trace::record(std::filesystem::path const &Path, std::filesystem::path const &FiguresPath, std::string const &Header) const {
	std::filesystem::create_directories(Path.parent_path());
	std::ofstream file(Path, std::ios::binary);
	file << Header << "\n";
	for (auto const &row : m_rows) {
		file << row << "\n";
	}
	if (m_keep_figures) {
		std::ofstream figuresfile(FiguresPath, std::ios::binary);
		for (auto const &line : m_figures.lines()) {
			figuresfile << line << "\n";
		}
	}
	MESSAGE("recorded the golden trace " << Path.string());
}

void trace::check_samples(std::filesystem::path const &path, std::string const &header, bool const exact) const {
	std::ifstream file(path, std::ios::binary);
	if (false == file.is_open()) {
		if (exact) {
			FAIL_CHECK("no golden trace " << path.string() << ", run the tests with EU07_UNIT_TESTS_UPDATE_GOLDEN=1 on the code before the change to record it");
		}
		return;
	}
	std::string line;
	read_line(file, line);
	if (line != header) {
		FAIL_CHECK("golden trace " << m_name << " has other channels: " << line << ", the test records " << header);
		return;
	}
	auto const names{split(header)};
	std::size_t row{0};
	while (read_line(file, line)) {
		if (row >= m_rows.size()) {
			FAIL_CHECK("golden trace " << m_name << " is longer: " << m_rows.size() << " rows now, more recorded");
			return;
		}
		auto const recorded{split(line)};
		auto const now{split(m_rows[row])};
		for (std::size_t field = 0; field < names.size(); ++field) {
			auto const recordedvalue{field < recorded.size() ? recorded[field] : std::string{}};
			auto const nowvalue{field < now.size() ? now[field] : std::string{}};
			if (false == same(recordedvalue, nowvalue, exact || names[field] == "event")) {
				FAIL_CHECK("golden trace " << m_name << " differs first at time " << now.front() << " in " << names[field] << ": " << nowvalue
				                           << " now, " << recordedvalue << " recorded\n  now:      " << m_rows[row] << "\n  recorded: " << line);
				return;
			}
		}
		++row;
	}
	if (row != m_rows.size()) {
		FAIL_CHECK("golden trace " << m_name << " is shorter: " << m_rows.size() << " rows now, " << row << " recorded");
	}
}

} // namespace test
