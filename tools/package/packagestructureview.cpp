/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "tools/package/packagestructureview.h"

#include <algorithm>
#include <array>
#include <format>
#include <memory>
#include <utility>

#include "imgui/imgui.h"
#include "tools/package/packagerecords.h"
#include "tools/package/packagerecordview.h"
#include "tools/package/packagetexts.h"
#include "utilities/parser.h"

namespace package_tool {

namespace {

using world_source_record::Field;
using world_source_record::FieldKind;
using world_source_record::Value;

std::string scalarText(Field const &field, world_source_record::Scalar const &value) {
	auto word{world_source_record::Word(value)};
	if (auto const *const choice{std::get_if<std::int64_t>(&value)}; choice != nullptr && field.kind == FieldKind::choice && *choice >= 0 && static_cast<std::size_t>(*choice) < field.choices.size())
		return std::format("{}  ({})", word, field.choices[static_cast<std::size_t>(*choice)]);
	return word;
}

void addValues(std::string const &ahead, Field const &field, Value const &value, std::vector<StoredValue> &values);

void addGroup(std::string const &ahead, Field const &field, world_source_record::Group const &group, std::vector<StoredValue> &values) {
	auto const members{field.Group()};
	for (std::size_t member = 0; member < std::min(members.size(), group.size()); ++member)
		addValues(ahead + ", ", members[member], group[member], values);
}

// the numbers of each vertex in a row
void addVertices(std::string const &name, Field const &field, Value const &value, std::vector<StoredValue> &values) {
	auto const columns{std::max<std::size_t>(field.Group().size(), 1)};
	for (std::size_t vertex = 0; vertex * columns < value.numbers.size(); ++vertex) {
		std::string numbers;
		for (std::size_t column = 0; column < columns && vertex * columns + column < value.numbers.size(); ++column)
			numbers += (numbers.empty() ? "" : "  ") + world_source_record::Word(value.numbers[vertex * columns + column]);
		values.emplace_back(std::format("{} {}", name, vertex + 1), std::move(numbers));
	}
}

void addValues(std::string const &ahead, Field const &field, Value const &value, std::vector<StoredValue> &values) {
	auto const name{ahead + FieldText(field)};
	if (false == value.present) {
		values.emplace_back(name, absentValue);
		return;
	}
	if (field.kind == FieldKind::vertices) {
		addVertices(name, field, value, values);
		return;
	}
	if (field.kind == FieldKind::group) {
		for (std::size_t index = 0; index < value.groups.size(); ++index)
			addGroup(field.list ? std::format("{} {}", name, index + 1) : name, field, value.groups[index], values);
		return;
	}
	for (std::size_t item = 0; item < value.items.size(); ++item)
		values.emplace_back(field.list ? std::format("{} {}", name, item + 1) : name, scalarText(field, value.items[item]));
}

std::string sizeOf(std::size_t const bytes) {
	return bytes < 10240 ? std::format("{} B", bytes) : std::format("{:.1f} KB", static_cast<double>(bytes) / 1024.);
}

// a line of what is told of a file: its name, and its value in a column of its own
void drawFact(char const *name, std::string const &value, ImVec4 const &colour = {}) {
	auto const left{ImGui::GetCursorPosX()};
	ImGui::TextDisabled("%s", Text(name));
	ImGui::SameLine();
	ImGui::SetCursorPosX(left + Scaled(210.f));
	if (colour.w > 0.f)
		ImGui::TextColored(colour, "%s", value.c_str());
	else
		ImGui::TextUnformatted(value.c_str());
}

// a number at the right of its column
void drawNumberCell(std::string const &number, ImVec4 const &colour = {}) {
	ImGui::TableNextColumn();
	ImGui::SetCursorPosX(ImGui::GetCursorPosX() + std::max(0.f, ImGui::GetContentRegionAvail().x - ImGui::CalcTextSize(number.c_str()).x));
	if (colour.w > 0.f)
		ImGui::TextColored(colour, "%s", number.c_str());
	else
		ImGui::TextUnformatted(number.c_str());
}

// the first words of a text the game reads, comments aside, in one line
std::string excerptOf(std::string const &text) {
	cParser parser{IsDataUtf8(text) ? text : Cp1250ToUtf8(text), cParser::buffer_TEXT};
	parser.expandIncludes = false;
	std::string words;
	auto word{parser.getToken<std::string>(false)};
	while (false == word.empty() && words.size() < 80) {
		words += (words.empty() ? "" : " ") + word;
		word = parser.getToken<std::string>(false);
	}
	return words;
}

// whether a file of a region is of a version before the newest one
bool isOlder(int const version) {
	return version < static_cast<int>(world_source_binary::NewestVersion(world_source_binary::region_type));
}

// what a text the game passes over is
char const *passedText(std::string_view const text) {
	return text.find_first_not_of(" \t\r\n") == std::string_view::npos ? "line ends" : "a comment of the author";
}

// what a piece is, for the table of a run
Row pieceRow(world_source::StoredPiece const &stored) {
	Row row;
	auto const size{stored.end - stored.begin};
	if (stored.piece.record.has_value()) {
		auto const &record{*stored.piece.record};
		auto const name{RecordName(record)};
		auto const told{RecordRow(record, IsDataUtf8(name) ? name : Cp1250ToUtf8(name), KindText(record))};
		row.text = told.detail.empty() ? told.text : std::format("{}   {}", told.detail, told.text);
		row.detail = Format("fields: {}, {} B", StoredValues(record).size(), size);
	}
	else if (stored.piece.instance.has_value()) {
		row.text = std::format("{}   {}", Text("prefab"), stored.piece.instance->file);
		row.detail = Format("fields: {}, {} B", stored.piece.instance->parameters.size(), size);
	}
	else if (GameReads(stored.piece.text)) {
		// the text itself tells which type of objects is missing
		row.text = std::format("{}:   {}", Text("this is still text"), excerptOf(stored.piece.text));
		row.detail = std::format("{} B", size);
		row.colour = WarningColour();
	}
	else {
		row.text = Text(passedText(stored.piece.text));
		row.detail = std::format("{} B", size);
		row.colour = QuietColour();
	}
	return row;
}

} // namespace

std::vector<StoredValue> StoredValues(world_source_record::Record const &record) {
	std::vector<StoredValue> values;
	auto const *const form{world_source_record::FormOf(record)};
	if (form == nullptr)
		return values;
	for (std::size_t field = 0; field < std::min(form->fields.size(), record.values.size()); ++field)
		addValues({}, form->fields[field], record.values[field], values);
	return values;
}

std::string HexLine(std::string_view const bytes, std::size_t const line, std::size_t const ofLine) {
	auto const from{line * ofLine};
	auto text{std::format("{:06x}  ", from)};
	std::string letters;
	for (std::size_t at = from; at < from + ofLine; ++at) {
		if (at >= bytes.size()) {
			text += "   ";
			continue;
		}
		auto const byte{static_cast<unsigned char>(bytes[at])};
		text += std::format("{:02x} ", byte);
		letters += byte >= 32 && byte < 127 ? static_cast<char>(byte) : '.';
	}
	return text + " " + letters;
}

void StructureView::Reset() {
	m_summaries.clear();
	m_region.reset();
	m_run.reset();
	m_piece = 0;
	m_stored = {};
	m_problem.clear();
}

StructureView::Summary const &StructureView::summaryOf(Document const &document, std::size_t const region) {
	auto const [place, added]{m_summaries.try_emplace(region)};
	auto &summary{place->second};
	if (false == added)
		return summary;
	world_source::StoredRegion stored;
	summary.problem = document.StoredRegion(region, stored);
	summary.version = stored.version;
	summary.packed = stored.packedSize;
	summary.unpacked = stored.fields.size();
	for (auto const &run : stored.runs) {
		for (auto const &each : run.pieces) {
			auto const &piece{each.piece};
			summary.objects += piece.record.has_value() || piece.instance.has_value() ? 1 : 0;
			if (piece.record.has_value())
				++summary.records[std::string{world_source_record::FindType(piece.record->type)->name}];
			else if (piece.instance.has_value())
				++summary.records["prefab"];
			else if (GameReads(piece.text))
				++summary.texts;
		}
	}
	return summary;
}

void StructureView::Draw(Document const &document, std::size_t const node, Area const &area) {
	auto const &shown{document.Nodes()[node]};
	if (shown.type == NodeType::regionFile)
		drawRegion(document, shown.index, area);
	else if (shown.type == NodeType::run)
		drawRun(document, shown.index, area);
	else
		drawPackage(document, area);
}

void StructureView::drawPackage(Document const &document, Area const &area) {
	// counted in the files as they are on the disk
	std::size_t objects{0};
	std::size_t texts{0};
	for (std::size_t region = 0; region < document.Regions().size(); ++region) {
		objects += summaryOf(document, region).objects;
		texts += summaryOf(document, region).texts;
	}
	BeginIsland("structure", area);
	Heading(Text("What is inside the package"), Format("objects: {}, kept as text: {}", objects, texts), PathText(document.Path()));
	if (texts > 0)
		Wrapped(WarningColour(), Text("Some of this file is still text, in the places marked in this colour. A save makes objects of what the game can keep so."));
	else
		Wrapped(FineColour(), Text("Everything the game reads here is kept as objects, none of it as text."));
	SmallHeading(Text("Package file"));
	if (auto const &header{document.Binary()}; header.has_value()) {
		drawFact("kind of the file", std::format("{} {}", header->magic, header->kind));
		drawFact("version of the format", std::format("{}", header->version));
		drawFact("size on the disk", sizeOf(header->fileSize));
		drawFact("size unpacked", sizeOf(header->fieldsSize));
	}
	drawRegions(document);
	EndIsland();
}

void StructureView::drawRegions(Document const &document) {
	if (document.Regions().empty())
		return;
	SmallHeading(Text("Files of the regions"));
	if (false == ImGui::BeginTable("regions", 6, ImGuiTableFlags_RowBg))
		return;
	ImGui::TableSetupColumn(Text("name"), ImGuiTableColumnFlags_WidthStretch, 2.4f);
	for (auto const *const title : {"format", "objects", "kept as text", "on the disk", "unpacked"})
		ImGui::TableSetupColumn(Text(title), ImGuiTableColumnFlags_WidthStretch, 1.f);
	ImGui::TableHeadersRow();
	ImGuiListClipper clipper;
	clipper.Begin(static_cast<int>(document.Regions().size()));
	while (clipper.Step()) {
		for (auto row{clipper.DisplayStart}; row < clipper.DisplayEnd; ++row) {
			auto const &summary{summaryOf(document, static_cast<std::size_t>(row))};
			auto const older{isOlder(summary.version) ? WarningColour() : ImVec4{}};
			ImGui::TableNextRow();
			ImGui::TableNextColumn();
			CutText(document.Regions()[static_cast<std::size_t>(row)].name, ImGui::GetContentRegionAvail().x);
			drawNumberCell(std::format("{}", summary.version), older);
			drawNumberCell(std::format("{}", summary.objects));
			drawNumberCell(std::format("{}", summary.texts), summary.texts > 0 ? WarningColour() : ImVec4{});
			drawNumberCell(sizeOf(summary.packed));
			drawNumberCell(sizeOf(summary.unpacked));
		}
	}
	ImGui::EndTable();
}

void StructureView::drawRegion(Document const &document, std::size_t const region, Area const &area) {
	auto const &summary{summaryOf(document, region)};
	BeginIsland("structure", area);
	Heading(Text("File of a region"), document.Regions()[region].name);
	if (false == summary.problem.empty()) {
		Wrapped(ErrorColour(), Message(summary.problem));
		EndIsland();
		return;
	}
	drawFact("version of the format", std::format("{}", summary.version), isOlder(summary.version) ? WarningColour() : ImVec4{});
	drawFact("size on the disk", sizeOf(summary.packed));
	drawFact("size unpacked", sizeOf(summary.unpacked));
	drawFact("parts", std::format("{}", document.Regions()[region].runs.size()));
	drawFact("objects", std::format("{}", summary.objects));
	drawFact("kept as text", std::format("{}", summary.texts), summary.texts > 0 ? WarningColour() : ImVec4{});
	SmallHeading(Text("Objects by their kind"));
	for (auto const &[kind, number] : summary.records)
		drawFact(kind.c_str(), std::format("{}", number));
	EndIsland();
}

world_source::StoredRunPieces const *StructureView::readRun(Document const &document, std::size_t const run) {
	auto const &regions{document.Regions()};
	auto const of{std::ranges::find_if(regions, [run](RegionEntry const &entry) { return std::ranges::find(entry.runs, run) != entry.runs.end(); })};
	if (of == regions.end())
		return nullptr;
	if (auto const region{static_cast<std::size_t>(of - regions.begin())}; m_region != region) {
		m_stored = {};
		m_problem = document.StoredRegion(region, m_stored);
		m_region = region;
	}
	if (m_run != run) {
		if (m_run.has_value())
			m_piece = 0;
		m_run = run;
		m_scrollToPiece = true;
	}
	auto const stored{std::ranges::find(m_stored.runs, run, &world_source::StoredRunPieces::index)};
	return stored == m_stored.runs.end() ? nullptr : std::to_address(stored);
}

void StructureView::drawRun(Document const &document, std::size_t const run, Area const &area) {
	auto const *const stored{readRun(document, run)};
	if (stored == nullptr) {
		BeginIsland("structure", area);
		EmptyState(Format("Part {}", run), Text("This part can't be shown"), Message(m_problem));
		EndIsland();
		return;
	}
	auto const [pieces, rest]{SplitRows("##piecesplit", area, m_piecesShare, Scaled(150.f))};
	drawPieces(*stored, pieces);
	auto const [values, bytes]{SplitColumns("##bytesplit", rest, m_valuesShare, Scaled(240.f))};
	if (m_piece >= stored->pieces.size())
		m_piece = 0;
	if (stored->pieces.empty())
		return;
	drawValues(stored->pieces[m_piece], values);
	drawBytes(stored->pieces[m_piece], bytes);
}

void StructureView::drawPieces(world_source::StoredRunPieces const &run, Area const &area) {
	auto const texts{std::ranges::count_if(run.pieces, [](world_source::StoredPiece const &stored) { return false == stored.piece.record.has_value() && false == stored.piece.instance.has_value() && GameReads(stored.piece.text); })};
	auto const objects{std::ranges::count_if(run.pieces, [](world_source::StoredPiece const &stored) { return stored.piece.record.has_value() || stored.piece.instance.has_value(); })};
	BeginIsland("pieces", area, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
	Heading(Format("Part {}, read from {}", run.index, run.layer.empty() ? Text("the scenario") : run.layer.c_str()), Format("objects: {}, kept as text: {}", objects, texts));
	if (texts > 0)
		Wrapped(WarningColour(), Text("This part is still partly text."));
	BeginRows("rows");
	std::optional<std::size_t> scrollTo;
	if (std::exchange(m_scrollToPiece, false) && m_piece < run.pieces.size())
		scrollTo = m_piece;
	DrawRows(run.pieces.size(), scrollTo, [this, &run](std::size_t const row) {
		if (SelectableRow(static_cast<int>(row), pieceRow(run.pieces[row]), row == m_piece))
			m_piece = row;
	});
	EndRows();
	EndIsland();
}

void StructureView::drawValues(world_source::StoredPiece const &piece, Area const &area) const {
	BeginIsland("values", area, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
	std::vector<StoredValue> values;
	if (piece.piece.record.has_value()) {
		Heading(KindHeading(*piece.piece.record), Text("Stored values"));
		values = StoredValues(*piece.piece.record);
		if (false == piece.piece.record->lead.empty())
			values.emplace_back(Text("The author's comment"), piece.piece.record->lead);
	}
	else if (piece.piece.instance.has_value()) {
		Heading(piece.piece.instance->file, Text("Stored values"));
		for (std::size_t parameter = 0; parameter < piece.piece.instance->parameters.size(); ++parameter)
			values.emplace_back(std::format("(p{})", parameter + 1), piece.piece.instance->parameters[parameter]);
	}
	else {
		Heading(Text("Not an object"), Text(GameReads(piece.piece.text) ? "Text" : passedText(piece.piece.text)));
		PushMono();
		ImGui::TextWrapped("%s", (IsDataUtf8(piece.piece.text) ? piece.piece.text : Cp1250ToUtf8(piece.piece.text)).c_str());
		ImGui::PopFont();
	}
	BeginRows("rows");
	DrawRows(values.size(), std::nullopt, [&values](std::size_t const row) {
		auto const &[name, value]{values[row]};
		auto const shown{IsDataUtf8(value) ? value : Cp1250ToUtf8(value)};
		PlainRow({.text = shown.empty() ? std::string{"\"\""} : shown, .detail = name, .tooltip = std::format("{}\n{}", name, shown)});
	});
	EndRows();
	EndIsland();
}

void StructureView::drawBytes(world_source::StoredPiece const &piece, Area const &area) const {
	auto const bytes{std::string_view{m_stored.fields}.substr(piece.begin, piece.end - piece.begin)};
	BeginIsland("bytes", area, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
	Heading(Format("Bytes from {} on, after unpacking", piece.begin), Format("{} bytes", bytes.size()));
	ImGui::PushStyleColor(ImGuiCol_ChildBg, ImGui::GetStyleColorVec4(ImGuiCol_FrameBg));
	ImGui::BeginChild("hex", ImVec2{0.f, 0.f}, ImGuiChildFlags_AlwaysUseWindowPadding, ImGuiWindowFlags_HorizontalScrollbar);
	ImGui::PopStyleColor();
	PushMono();
	// sixteen in a line where they fit, else eight
	auto const ofLine{ImGui::CalcTextSize(HexLine(bytes, 0).c_str()).x > ImGui::GetContentRegionAvail().x - Scaled(12.f) ? std::size_t{8} : std::size_t{16}};
	ImGuiListClipper clipper;
	clipper.Begin(static_cast<int>((bytes.size() + ofLine - 1) / ofLine));
	while (clipper.Step()) {
		for (auto line{clipper.DisplayStart}; line < clipper.DisplayEnd; ++line)
			ImGui::TextUnformatted(HexLine(bytes, static_cast<std::size_t>(line), ofLine).c_str());
	}
	ImGui::PopFont();
	ImGui::EndChild();
	EndIsland();
}

} // namespace package_tool
