#pragma once
#include <array>
#include <random>
#include <sstream>
#include <iomanip>
#include <string>
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include "utilities/utilities.h"
#include "utilities/Globals.h"

class UID {
public:
    std::array<std::byte,16> bytes;


    // the uuid of each scene node, which only the editor goes by. drawn from an engine of its own: from the one of the
    // simulation (Global.random_engine) each node made took two of the numbers the run's seed gives, and a node added to
    // the scenery, or made by the program before it (a memory cell of the scripting interface), changed every random
    // number drawn after it, the physics of the vehicles among them
    static UID random() {
        static std::mt19937 engine(static_cast<std::mt19937::result_type>(true_random_seed())); // NOSONAR: an identifier, not anything security-relevant
        static std::mutex mutex;
        UID u;
        std::scoped_lock lock(mutex);
        uint64_t a = engine();
        uint64_t b = engine();
        for (int i = 0; i < 8; ++i) u.bytes[i] = static_cast<std::byte>(a >> (i * 8) & 0xFF);
        for (int i = 0; i < 8; ++i) u.bytes[8 + i] = static_cast<std::byte>(b >> (i * 8) & 0xFF);

        u.bytes[6] = u.bytes[6] & std::byte{0x0F} | std::byte{0x40};
        u.bytes[8] = u.bytes[8] & std::byte{0x3F} | std::byte{0x80};

        return u;
    }

    std::string to_string() const {
        // NOTE: done by hand as the text is made for each model instance of a scenery, and a string stream took a few microseconds each
        static constexpr char digits[] = "0123456789abcdef";
        std::string text;
        text.reserve(36);
        // format 12-4-4-4-8, the one node names in scenery files were written with
        for (int i = 0; i < 16; ++i) {
            if (i == 6 || i == 8 || i == 10 || i == 12) text += '-';
            text += digits[std::to_integer<unsigned>(bytes[i]) >> 4];
            text += digits[std::to_integer<unsigned>(bytes[i]) & 0x0F];
        }
        return text;
    }

    static UID from_string(const std::string& str) {
        std::istringstream is(str);
        is >> std::hex;
        UID u;
        for (int i = 0; i < 16; ++i) {
            int byte;
            is >> byte;
            u.bytes[i] = static_cast<std::byte>(byte);
            if (is.peek() == '-') is.get();
        }
        return u;
    }

    bool operator==(const UID &other) const noexcept = default;
};
