/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "utilities/logqueue.h"

void log_queue::push_log(std::string Line, bool const IsError, note_function const &Note)
{
	std::scoped_lock lock(m_mutex);
	if (Note != nullptr)
		Note(Line.data(), Line.size());
	m_lines.log.emplace_back(std::move(Line), IsError);
}

void log_queue::push_error(std::string Line)
{
	std::scoped_lock lock(m_mutex);
	m_lines.errors.push_back(std::move(Line));
}

log_queue::lines log_queue::take()
{
	lines taken;
	std::scoped_lock lock(m_mutex);
	std::swap(taken, m_lines);
	return taken;
}

void log_queue::wait_for(std::chrono::milliseconds const Timeout)
{
	std::unique_lock lock(m_mutex);
	m_stop.wait_for(lock, Timeout, [this] { return m_stopped; });
}

void log_queue::stop()
{
	{
		std::scoped_lock lock(m_mutex);
		m_stopped = true;
	}
	m_stop.notify_all();
}

bool log_queue::stopped() const
{
	std::scoped_lock lock(m_mutex);
	return m_stopped;
}
