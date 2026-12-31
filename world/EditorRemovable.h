/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// what the editor can take out of the scenery and put back
struct editor_removable
{
	bool m_editorremoved{false}; // removed in the editor; kept around so the removal can be undone
};
