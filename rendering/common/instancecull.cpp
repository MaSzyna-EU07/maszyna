/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/common/instancecull.h"
#include "rendering/common/walksync.h"

#include "model/AnimModel.h"
#include "model/Model3d.h"
#include "rendering/frustum.h"
#include "utilities/globalgraphics.h"
#include "utilities/utilities.h"

#include <algorithm>
#include <format>
#include <string_view>

namespace gfx
{

namespace
{

constexpr std::int64_t RECORD_SIZE{sizeof(scene::basic_cell::instance_record)};

// the first instance of the bucket, none when it has none
TAnimModel *firstInstance(scene::basic_cell::instance_bucket const &Bucket)
{
	for (auto *candidate : Bucket.instances)
	{
		if (candidate != nullptr)
		{
			return candidate;
		}
	}
	return nullptr;
}

} // namespace

instance_cull::instance_cull()
{
	m_checked.readback.resize(gl::INSTANCE_COUNTER_HEADER + READBACK_ENTRIES);
}

void instance_cull::begin_pass(pass_setup const &Setup)
{
	collect();

	m_inpass = true;
	m_ran = true;
	m_dispatched = false;
	m_setup = Setup;
	m_queue.buckets.clear();
	m_queue.jobs.clear();
	m_queue.groups.clear();
	m_queue.drawgroups.clear();
	m_queue.lods.clear();
	m_queue.groupmap.clear();
	m_queue.sleepergroupmap.clear();
	m_checked.counts.clear();
	m_queue.candidates = 0;
	m_queue.outputs = 0;
	m_queue.entries = 0;
	m_sleepertracks = 0;
	m_sleepers = 0;
	m_models = 0;
	m_counts = {};
}

void instance_cull::add_bucket(scene::basic_cell::instance_bucket_key const &Key, scene::basic_cell::instance_bucket const &Bucket, scene::bounding_area const &Area)
{
	add(Key, Bucket, Area, false);
}

void instance_cull::skip_bucket(scene::basic_cell::instance_bucket const &Bucket)
{
	if (!m_inpass)
		return;
	++m_counts.skippedbuckets;
	m_counts.skippedinstances += Bucket.cache->records.size();
}

void instance_cull::add_sleepers(scene::basic_cell::instance_bucket_key const &Key, scene::basic_cell::instance_bucket const &Bucket, scene::bounding_area const &Area)
{
	add(Key, Bucket, Area, true);
}

void instance_cull::add(scene::basic_cell::instance_bucket_key const &Key, scene::basic_cell::instance_bucket const &Bucket, scene::bounding_area const &Area, bool const Sleepers)
{
	if (!m_inpass || Bucket.cache->records.empty() || Key.pModel == nullptr)
		return;

	// range of the squared distances the instances of the bucket can be at, scaled as in the culling, with some slack for
	// its single precision: the draws are made only for the lod bands within it. sleepers go by the plain distance from the
	// camera of the pass
	auto const &distancecamera{Sleepers ? m_setup.camera : m_setup.distancecamera};
	auto const distancescale{Sleepers ? 1.0 : static_cast<double>(m_setup.distancescale)};
	auto const distanceoffset{Sleepers ? 0.0 : static_cast<double>(m_setup.distanceoffset)};
	auto const centerdistance{glm::length(Area.center - distancecamera)};
	auto const nearest{std::max(0.0, centerdistance - Area.radius)};
	auto const farthest{centerdistance + Area.radius};
	auto const distancemin{static_cast<float>(0.999 * (nearest * nearest * distancescale + distanceoffset))};
	auto const distancemax{static_cast<float>(1.001 * (farthest * farthest * distancescale + distanceoffset))};

	auto &groupmap{Sleepers ? m_queue.sleepergroupmap : m_queue.groupmap};
	auto lookup{groupmap.find(Key)};
	if (lookup == groupmap.end())
	{
		// lod bounds of the model, the same set Render_Instanced() splits the distance into bands with, found once for the model
		auto const lodfirst{static_cast<std::uint32_t>(m_queue.lods.size())};
		std::uint32_t lodcount{0};
		{
			// found by the first pass which asks, of the passes walked at the same time (walk_sync)
			gfx::walk_sync::model_hold hold{Key.pModel};
			auto const &lodbounds{Key.pModel->lod_bounds()};
			m_queue.lods.insert(m_queue.lods.end(), lodbounds.begin(), lodbounds.end());
			lodcount = static_cast<std::uint32_t>(lodbounds.size());
		}

		// a tree crossfading its levels has the entries of its bands twice: the second set draws the instances again by the level
		// they're fading to
		auto const lodfade{(false == Sleepers) && m_setup.lodfade && Key.pModel->sways()};
		group_data const group{static_cast<std::uint32_t>(m_queue.groups.size()), m_queue.entries, (lodcount + 1) * (lodfade ? 2u : 1u), distancemin, distancemax, lodfade};
		m_queue.groups.push_back({lodfirst, lodcount, m_queue.entries, lodfade ? 1u : 0u});
		m_queue.entries += group.entrycount;
		lookup = groupmap.try_emplace(Key, group).first;
		if (m_setup.drawing)
		{
			// any instance of the group serves; it's only prepared and asked for its material
			TAnimModel *instance{firstInstance(Bucket)};
			m_queue.drawgroups.emplace_back(&lookup->first, instance, Sleepers, lodfirst, lodcount, group.entryfirst, distancemin, distancemax, lodfade);
		}
	}
	else
	{
		lookup->second.distancemin = std::min(lookup->second.distancemin, distancemin);
		lookup->second.distancemax = std::max(lookup->second.distancemax, distancemax);
		if (m_setup.drawing)
		{
			auto &drawgroup{m_queue.drawgroups[lookup->second.index]};
			drawgroup.distancemin = lookup->second.distancemin;
			drawgroup.distancemax = lookup->second.distancemax;
			if (drawgroup.instance == nullptr)
			{
				drawgroup.instance = firstInstance(Bucket);
			}
		}
	}

	{
		// the places in the record buffer the passes share are given by one walk at a time (walk_sync)
		auto const &shared{*m_records};
		gfx::walk_sync::change change{(Bucket.cache->gpugeneration != shared.recordgeneration) || Bucket.cache->gpustale};
		place(Bucket);
	}

	auto const &cache{*Bucket.cache};
	gl::instance_cull_job job{};
	job.origin = packed_vec3{cache.recordorigin - m_setup.camera};
	job.first = cache.gpufirst;
	job.distanceorigin = packed_vec3{cache.recordorigin - m_setup.distancecamera};
	job.count = static_cast<std::uint32_t>(cache.records.size());
	job.group = lookup->second.index;
	job.candidatestart = m_queue.candidates;
	job.flags = (Sleepers ? static_cast<std::uint32_t>(gl::instance_cull_job_flags::INSTANCE_JOB_SLEEPERS) : 0u);
	m_queue.jobs.push_back(job);
	m_queue.buckets.push_back(&Bucket);
	m_queue.candidates += job.count;
	m_queue.outputs += job.count * (lookup->second.lodfade ? 2u : 1u);
	if (Sleepers)
	{
		++m_sleepertracks;
		m_sleepers += job.count;
	}
	else if (Key.instance != nullptr)
	{
		++m_models;
	}
}

void instance_cull::place(scene::basic_cell::instance_bucket const &Bucket)
{
	auto &cache{*Bucket.cache};
	auto &shared{*m_records};
	auto const count{static_cast<std::uint32_t>(cache.records.size())};
	auto const current{cache.gpugeneration == shared.recordgeneration};
	if (current && !cache.gpustale)
		return;
	if (current && count <= cache.gpucapacity)
	{
		send_records(cache.gpufirst, cache.records.data(), count);
		m_counts.sentrecords += count;
		cache.gpustale = false;
		return;
	}

	// a new place, with some room for instances the editor adds
	auto const allocate = [this, &shared](scene::basic_cell::instance_bucket const &Target) {
		auto &target{*Target.cache};
		auto const records{static_cast<std::uint32_t>(target.records.size())};
		target.gpufirst = shared.recordfill;
		target.gpucapacity = records + records / 4;
		target.gpugeneration = shared.recordgeneration;
		target.gpustale = false;
		shared.recordfill += target.gpucapacity;
		send_records(target.gpufirst, target.records.data(), records);
		m_counts.sentrecords += records;
	};

	if (auto const capacity{static_cast<std::uint32_t>(record_buffer_size() / RECORD_SIZE)}; shared.recordfill + count + count / 4 > capacity)
	{
		// the buffer is started over, and only the buckets of this pass get places again. the places left behind by
		// buckets which were made anew or are out of sight are dropped this way. the passes of a frame queue different
		// buckets: when those of all of them don't fit in the buffer together, some pass would start it over in every frame,
		// so a buffer started over again in the same or the next frame grows
		std::int64_t live{count + count / 4};
		for (auto const *bucket : m_queue.buckets)
			live += bucket->cache->records.size() + bucket->cache->records.size() / 4;
		if (auto const again{shared.restarted && (m_setup.frame - shared.restartframe <= 1)}; (2 * live * RECORD_SIZE > record_buffer_size()) || again)
			resize_record_buffer(std::max(2 * live * RECORD_SIZE, 2 * record_buffer_size()));
		else
			restart_records();
		shared.restarted = true;
		shared.restartframe = m_setup.frame;
		m_counts.restarted = true;
		++shared.recordgeneration;
		shared.recordfill = 0;
		for (std::size_t job = 0; job < m_queue.buckets.size(); ++job)
		{
			allocate(*m_queue.buckets[job]);
			m_queue.jobs[job].first = m_queue.buckets[job]->cache->gpufirst;
		}
	}
	allocate(Bucket);
}

void instance_cull::refresh_places()
{
	auto const &shared{*m_records};
	if (auto const moved{std::ranges::any_of(m_queue.buckets, [&](scene::basic_cell::instance_bucket const *Bucket) { return (Bucket->cache->gpugeneration != shared.recordgeneration) || Bucket->cache->gpustale; })}; moved)
	{
		for (auto const *bucket : m_queue.buckets)
		{
			place(*bucket);
		}
	}
	// another pass which started the buffer over placed the buckets it shares with this one anew, current again
	for (std::size_t job = 0; job < m_queue.buckets.size(); ++job)
	{
		m_queue.jobs[job].first = m_queue.buckets[job]->cache->gpufirst;
	}
}

bool instance_cull::dispatch_begin()
{
	m_occlusion = false;
	m_twophase = false;
	return (m_inpass && !m_queue.jobs.empty());
}

void instance_cull::frustum_planes(std::array<glm::vec4, 6> &Planes) const
{
	auto const &frustumplanes{m_setup.frustum->planes()};
	for (int plane = 0; plane < 6; ++plane)
	{
		auto const &source{frustumplanes[plane]};
		Planes[plane] = glm::vec4{static_cast<float>(source[0]), static_cast<float>(source[1]), static_cast<float>(source[2]),
		                          static_cast<float>(source[0] * m_setup.camera.x + source[1] * m_setup.camera.y + source[2] * m_setup.camera.z + source[3])};
	}
}

void instance_cull::frustum_sides(std::array<glm::vec4, cFrustum::max_sides> &Sides) const
{
	Sides.fill(glm::vec4{0.f, 0.f, 0.f, 1.f});
	std::ranges::transform(m_setup.frustum->sides(), Sides.begin(), [this](glm::vec4 const &Side) {
		return glm::vec4{Side.x, Side.y, Side.z, static_cast<float>(Side.x * m_setup.camera.x + Side.y * m_setup.camera.y + Side.z * m_setup.camera.z + Side.w)};
	});
}

void instance_cull::dispatch_end()
{
	m_checked.counts.assign(m_queue.entries, 0);
	m_dispatched = true;
}

void instance_cull::draw_result(std::uint32_t const Draws, std::uint32_t const Prepassdraws, std::uint32_t const Calls, std::uint32_t const Prepasscalls, double const Cputime)
{
	m_drawn.draws = Draws;
	m_drawn.prepassdraws = Prepassdraws;
	m_drawn.calls = Calls;
	m_drawn.prepasscalls = Prepasscalls;
	m_drawn.cputime = Cputime;
}

void instance_cull::cpu_result(scene::basic_cell::instance_bucket_key const &Key, std::vector<std::uint32_t> const &Bandcounts, bool const Sleepers)
{
	if (!m_dispatched)
		return;
	auto const &groupmap{Sleepers ? m_queue.sleepergroupmap : m_queue.groupmap};
	auto const lookup{groupmap.find(Key)};
	if (lookup == groupmap.end())
		return;
	auto const &group{lookup->second};
	for (std::size_t band = 0; band < std::min<std::size_t>(Bandcounts.size(), group.entrycount); ++band)
		m_checked.counts[group.entryfirst + band] += Bandcounts[band];
}

void instance_cull::cpu_instance(scene::basic_cell::instance_bucket_key const &Key, float const Distancesquared)
{
	if (!m_dispatched)
		return;
	auto const lookup{m_queue.groupmap.find(Key)};
	if (lookup == m_queue.groupmap.end())
		return;
	auto const &group{lookup->second};
	auto const &lods{m_queue.groups[group.index]};
	// the band the culling gives the distance: the number of bounds it reached
	auto const first{m_queue.lods.begin() + lods.lodfirst};
	auto const band{static_cast<std::uint32_t>(std::upper_bound(first, first + lods.lodcount, Distancesquared) - first)};
	if (band < group.entrycount)
		++m_checked.counts[group.entryfirst + band];
}

void instance_cull::end_pass()
{
	// the counts of both phases, for the panel and the comparison
	if (m_dispatched)
		push_counts();
	// the cpu counts are there to compare with only when the cpu drew
	if (m_dispatched && !m_setup.drawing)
	{
		std::uint64_t total{0};
		for (auto const count : m_checked.counts)
			total += count;
		m_checked.passes.emplace_back(m_setup.frame, m_checked.counts, total);
		// the gpu is never this far behind
		while (m_checked.passes.size() > 8)
			m_checked.passes.pop_front();
	}
	m_lastsleepertracks = m_sleepertracks;
	m_lastsleepers = m_sleepers;
	m_lastmodels = m_models;
	m_counts.jobs = static_cast<std::uint32_t>(m_queue.jobs.size());
	m_counts.candidates = m_queue.candidates;
	m_lastcounts = m_counts;
	m_inpass = false;
	m_dispatched = false;
}

void instance_cull::collect()
{
	if (!pop_counts(m_checked.readback.data()))
		return;

	auto const frame{m_checked.readback[0]};
	comparison result;
	result.frame = frame;
	result.occluded = m_checked.readback[3];
	result.gputotal = m_checked.readback[1] - std::min(m_checked.readback[1], result.occluded);
	result.entries = m_checked.readback[2];
	result.first = m_checked.readback[4];
	while (!m_checked.passes.empty() && m_checked.passes.front().frame != frame)
		m_checked.passes.pop_front();
	if (m_checked.passes.empty())
	{
		// drawn from the gpu: nothing to compare with
		m_checked.last = result;
		return;
	}

	auto const &cpu{m_checked.passes.front()};
	result.cputotal = cpu.total;
	result.compared = std::min<std::uint32_t>({result.entries, READBACK_ENTRIES, static_cast<std::uint32_t>(cpu.counts.size())});
	for (std::uint32_t entry = 0; entry < result.compared; ++entry)
	{
		auto const gpu{m_checked.readback[gl::INSTANCE_COUNTER_HEADER + entry]};
		auto const difference{gpu > cpu.counts[entry] ? gpu - cpu.counts[entry] : cpu.counts[entry] - gpu};
		if (difference > 0)
		{
			++result.mismatched;
			result.largestdifference = std::max(result.largestdifference, difference);
		}
	}

	m_checked.last = result;
	++m_checked.frames;
	if ((result.mismatched > 0) || (result.gputotal != result.cputotal) || (result.entries != cpu.counts.size()))
		++m_checked.mismatchedframes;
	// only now: cpu refers to the pass
	m_checked.passes.pop_front();
}

std::string instance_cull::info(std::string const &Label, bool const Occlusion) const
{
	if (Global.gfx_gpucull == 0)
		return {};
	// the sleepers are among the instances counted
	auto sleepers{m_lastsleepertracks > 0 ? std::format("\n{}: {} sleepers of {} tracks queued", Label, m_lastsleepers, m_lastsleepertracks) : std::string{}};
	// and so are the models drawn on their own
	if (m_lastmodels > 0)
		sleepers += std::format("\n{}: {} models drawn on their own queued", Label, m_lastmodels);
	// what the pass tested and sent to the gpu
	sleepers += std::format("\n{}: {} instances tested in {} buckets", Label, m_lastcounts.candidates, m_lastcounts.jobs);
	if (Global.gfx_gpucull_bucketrange)
		sleepers += std::format(", {} buckets ({} instances) left out before the culling", m_lastcounts.skippedbuckets, m_lastcounts.skippedinstances);
	sleepers += std::format(", {} records sent{}", m_lastcounts.sentrecords, m_lastcounts.restarted ? ", record buffer started over" : "");
	if (Global.gfx_gpucull == 1)
	{
		if (m_checked.last.frame == 0)
			return "\n" + Label + ": no result yet" + sleepers;
		if (false == Occlusion)
			return std::format("\n{}: {} instances drawn, {} bands; {} indirect draws in {} calls, cpu {} ms{}", Label, m_checked.last.gputotal, m_checked.last.entries, m_drawn.draws, m_drawn.calls, to_string(m_drawn.cputime, 3),
			                   sleepers);
		auto const firstnote{m_twophase ? std::format(" ({} of them first, seen in the last frame)", m_checked.last.first) : std::string{}};
		std::string_view occlusionnote{" (test off)"};
		if (m_occlusion)
			occlusionnote = (m_twophase ? " (also by one another)" : "");
		return std::format("\n{}: {} instances drawn{}, {} hidden by occlusion{}, {} bands; {} indirect draws in {} calls (+{} depth prepass in {}), cpu {} ms{}", Label, m_checked.last.gputotal, firstnote,
		                   m_checked.last.occluded, occlusionnote, m_checked.last.entries, m_drawn.draws, m_drawn.calls, m_drawn.prepassdraws, m_drawn.prepasscalls, to_string(m_drawn.cputime, 3), sleepers);
	}
	if (m_checked.frames == 0)
		return "\n" + Label + ": no result yet" + sleepers;
	return std::format("\n{}: {} instances (cpu {}), {} bands, {} differ (by up to {}); frames differing {} of {}{}", Label, m_checked.last.gputotal, m_checked.last.cputotal, m_checked.last.entries, m_checked.last.mismatched,
	                   m_checked.last.largestdifference, m_checked.mismatchedframes, m_checked.frames, sleepers);
}

} // namespace gfx
