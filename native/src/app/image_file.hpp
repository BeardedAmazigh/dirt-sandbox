// A picture file (JPEG, PNG) decoded by Windows (WIC) into 8-bit RGBA, straight alpha.
#pragma once

#include <cstdint>
#include <filesystem>
#include <optional>
#include <vector>

namespace app {
struct Image {
    uint32_t w = 0, h = 0;
    std::vector<uint8_t> rgba;
};
/// Nothing if the file is missing or not a picture. On the thread that calls it (COM is started there if needed).
std::optional<Image> load_image(const std::filesystem::path& file);
}  // namespace app
