#pragma once

#include <cstdint>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace network
{

class mp_asset_cache
{
public:
	using fetch_callback_t = std::function<bool(std::string_view)>;

	static mp_asset_cache &instance();

	void clear();
	void store(std::string_view virtual_path, std::string data);
	bool has(std::string_view virtual_path) const;
	std::optional<std::string> get(std::string_view virtual_path) const;
	void set_fetch_callback(fetch_callback_t cb);
	std::optional<std::string> fetch_or_get(std::string_view virtual_path);

	void mark_missing(std::string_view virtual_path);
	bool is_known_missing(std::string_view virtual_path) const;

	static std::string normalize_key(std::string_view path);
	static bool is_allowed_asset_extension(std::string_view path);
	static std::string base64_encode(std::string_view data);
	static std::optional<std::string> base64_decode(std::string_view b64);

private:
	mp_asset_cache() = default;

	mutable std::mutex m_mutex;
	std::unordered_map<std::string, std::string> m_files;
	std::unordered_map<std::string, bool> m_missing;
	fetch_callback_t m_fetch_cb;
};

} // namespace network
