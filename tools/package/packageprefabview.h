/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cstddef>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "tools/package/packagedocument.h"
#include "tools/package/packageeventview.h"

// the view of the prefabs of eu07-package's window: the instances of the templates of the package on the left, filtered by the
// template or a value; the instance selected on the right as a form of the parameters of its template, each with where the template
// uses it, and a preview of the records the template makes with the values (as the generic form shows records, read only), with the
// text it expands to; the values applied through the document (Document::EditInstance())
namespace package_tool {

class PrefabView {
public:
	std::optional<ViewStatus> Draw(Document &document, float bottom);
	void Reset();
	void SetFilter(std::string_view filter) { m_filter = filter; }
	// selects the first instance whose template holds the text
	void Select(Document const &document, std::string_view file);
	// the value of a parameter in the form (from 1), as a test sets it
	void SetValue(std::size_t number, std::string_view value);
	// selects the record of the preview (its place among the records the template makes)
	void SelectPreview(std::size_t record) { m_previewRecord = record; }
	bool Pending() const;
	std::optional<ViewStatus> Apply(Document &document);

private:
	void drawList(Document const &document, float bottom);
	std::optional<ViewStatus> drawInstance(Document &document, float bottom);
	void drawParameters(TemplateInfo const &info);
	void drawPreview(TemplateInfo const &info, float bottom);
	void selectInstance(Document const &document, std::size_t instance);
	void drawSelectQuestion(Document const &document);
	void preview(TemplateInfo const &info);

	std::string m_filter;
	std::vector<std::size_t> m_shown;
	std::optional<std::size_t> m_selected;
	std::vector<std::string> m_original;
	std::vector<std::string> m_values;
	// the records the template makes with the values in the form, and the text it expands to
	std::vector<world_source_record::Record> m_preview;
	std::string m_expanded;
	std::vector<std::string> m_previewed;
	std::size_t m_previewRecord{0};
	bool m_showText{false};
	bool m_scrollToSelected{false};
	// another instance clicked while the form isn't applied: the question whether to drop it
	std::optional<std::size_t> m_askedInstance;
};

} // namespace package_tool
