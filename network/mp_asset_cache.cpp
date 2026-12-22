#include "stdafx.h"
#include "network/mp_asset_cache.h"
#include "network/mp_protocol.h"

#include <algorithm>
#include <array>
#include <cctype>

namespace network
{

mp_asset_cache &mp_asset_cache::instance()
{
	static mp_asset_cache inst;
	return inst;
}

void mp_asset_cache::clear()
{
	std::scoped_lock lock(m_mutex);
	m_files.clear();
	m_missing.clear();
	m_fetch_cb = nullptr;
}

void mp_asset_cache::set_fetch_callback(fetch_callback_t cb)
{
	std::scoped_lock lock(m_mutex);
	m_fetch_cb = std::move(cb);
}

std::optional<std::string> mp_asset_cache::fetch_or_get(std::string_view virtual_path)
{
	if (auto cached = get(virtual_path))
	{
		return cached;
	}
	fetch_callback_t cb;
	{
		std::scoped_lock lock(m_mutex);
		cb = m_fetch_cb;
	}
	if (cb && cb(virtual_path))
	{
		return get(virtual_path);
	}
	return std::nullopt;
}

std::string mp_asset_cache::normalize_key(std::string_view path)
{
	std::string out;
	out.reserve(path.size());
	for (char c : path)
	{
		if (c == '\\') c = '/';
		out.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(c))));
	}
	return out;
}

bool mp_asset_cache::is_allowed_asset_extension(std::string_view path)
{
	auto const dot = path.rfind('.');
	if (dot == std::string_view::npos)
	{
		return false;
	}
	std::string ext = normalize_key(path.substr(dot));
	static constexpr std::array<std::string_view, 22> allowed{
	    ".scn", ".scm", ".inc", ".ctr", ".txt", ".txtf", ".fiz", ".mmd",
	    ".e3d", ".t3d", ".mat", ".dds", ".tga", ".png", ".bmp", ".jpg",
	    ".jpeg", ".wav", ".ogg", ".flac", ".sbt", ".py"};
	return std::ranges::find(allowed, ext) != allowed.end();
}

void mp_asset_cache::store(std::string_view virtual_path, std::string data)
{
	if (!is_safe_relative_path(virtual_path))
	{
		return;
	}
	std::string key = normalize_key(virtual_path);
	std::scoped_lock lock(m_mutex);
	m_missing.erase(key);
	m_files.insert_or_assign(std::move(key), std::move(data));
}

bool mp_asset_cache::has(std::string_view virtual_path) const
{
	std::string const key = normalize_key(virtual_path);
	std::scoped_lock lock(m_mutex);
	return m_files.contains(key);
}

std::optional<std::string> mp_asset_cache::get(std::string_view virtual_path) const
{
	std::string const key = normalize_key(virtual_path);
	std::scoped_lock lock(m_mutex);
	auto const it = m_files.find(key);
	if (it == m_files.end())
	{
		return std::nullopt;
	}
	return it->second;
}

void mp_asset_cache::mark_missing(std::string_view virtual_path)
{
	std::string key = normalize_key(virtual_path);
	std::scoped_lock lock(m_mutex);
	m_missing.insert_or_assign(std::move(key), true);
}

bool mp_asset_cache::is_known_missing(std::string_view virtual_path) const
{
	std::string const key = normalize_key(virtual_path);
	std::scoped_lock lock(m_mutex);
	return m_missing.contains(key);
}

std::string mp_asset_cache::base64_encode(std::string_view data)
{
	static constexpr char table[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
	std::string out;
	out.reserve(((data.size() + 2) / 3) * 4);
	for (size_t i = 0; i < data.size(); i += 3)
	{
		uint32_t const a = static_cast<unsigned char>(data[i]);
		uint32_t const b = (i + 1 < data.size()) ? static_cast<unsigned char>(data[i + 1]) : 0U;
		uint32_t const c = (i + 2 < data.size()) ? static_cast<unsigned char>(data[i + 2]) : 0U;
		uint32_t const triple = (a << 16) | (b << 8) | c;
		out.push_back(table[(triple >> 18) & 0x3F]);
		out.push_back(table[(triple >> 12) & 0x3F]);
		out.push_back((i + 1 < data.size()) ? table[(triple >> 6) & 0x3F] : '=');
		out.push_back((i + 2 < data.size()) ? table[triple & 0x3F] : '=');
	}
	return out;
}

std::optional<std::string> mp_asset_cache::base64_decode(std::string_view b64)
{
	static constexpr auto make_lut = []() {
		std::array<int, 256> t{};
		t.fill(-1);
		for (int i = 0; i < 26; ++i)
		{
			t[static_cast<size_t>('A' + i)] = i;
			t[static_cast<size_t>('a' + i)] = i + 26;
		}
		for (int i = 0; i < 10; ++i)
		{
			t[static_cast<size_t>('0' + i)] = i + 52;
		}
		t[static_cast<size_t>('+')] = 62;
		t[static_cast<size_t>('/')] = 63;
		return t;
	};
	static constexpr auto lut = make_lut();

	if (b64.size() % 4 != 0)
	{
		return std::nullopt;
	}
	std::string out;
	out.reserve((b64.size() / 4) * 3);
	for (size_t i = 0; i < b64.size(); i += 4)
	{
		int const v0 = lut[static_cast<unsigned char>(b64[i])];
		int const v1 = lut[static_cast<unsigned char>(b64[i + 1])];
		if (v0 < 0 || v1 < 0) return std::nullopt;

		bool const pad2 = (b64[i + 2] == '=');
		bool const pad3 = (b64[i + 3] == '=');
		int const v2 = pad2 ? 0 : lut[static_cast<unsigned char>(b64[i + 2])];
		int const v3 = pad3 ? 0 : lut[static_cast<unsigned char>(b64[i + 3])];
		if ((!pad2 && v2 < 0) || (!pad3 && v3 < 0)) return std::nullopt;
		if (pad2 && !pad3) return std::nullopt;

		uint32_t const triple = (static_cast<uint32_t>(v0) << 18) | (static_cast<uint32_t>(v1) << 12) |
		                        (static_cast<uint32_t>(v2) << 6) | static_cast<uint32_t>(v3);
		out.push_back(static_cast<char>((triple >> 16) & 0xFF));
		if (!pad2) out.push_back(static_cast<char>((triple >> 8) & 0xFF));
		if (!pad3) out.push_back(static_cast<char>(triple & 0xFF));
	}
	return out;
}

} // namespace network
