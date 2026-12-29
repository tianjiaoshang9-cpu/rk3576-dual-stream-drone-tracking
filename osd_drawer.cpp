#include "osd_drawer.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>

namespace osd {
namespace {

uint64_t getGlyphBits(char c) {
    c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    static const uint64_t kDigits[10] = {
        0x3C666E7666663C00ULL, 0x1838181818187E00ULL, 0x3C66060C18307E00ULL,
        0x3C66061C06663C00ULL, 0x0C1C3C6C7E0C0C00ULL, 0x7E607C0606663C00ULL,
        0x1C30607C66663C00ULL, 0x7E66060C18181800ULL, 0x3C66663C66663C00ULL,
        0x3C66663E060C3800ULL
    };
    static const uint64_t kAlpha[26] = {
        0x183C66667E666600ULL, 0x7C66667C66667C00ULL, 0x3C66606060663C00ULL,
        0x786C6666666C7800ULL, 0x7E60607C60607E00ULL, 0x7E60607C60606000ULL,
        0x3C66606E66663E00ULL, 0x6666667E66666600ULL, 0x3C18181818183C00ULL,
        0x1E0C0C0C0C6C3800ULL, 0x666C7870786C6600ULL, 0x6060606060607E00ULL,
        0x63777F6B63636300ULL, 0x66767E7E6E666600ULL, 0x3C66666666663C00ULL,
        0x7C66667C60606000ULL, 0x3C6666666A6C3600ULL, 0x7C66667C6C666600ULL,
        0x3C66603C06663C00ULL, 0x7E18181818181800ULL, 0x6666666666663C00ULL,
        0x66666666663C1800ULL, 0x6363636B7F776300ULL, 0x66663C183C666600ULL,
        0x6666663C18181800ULL, 0x7E060C1830607E00ULL
    };
    if (c >= '0' && c <= '9') return kDigits[c - '0'];
    if (c >= 'A' && c <= 'Z') return kAlpha[c - 'A'];
    if (c == '.') return 0x0000000000001818ULL;
    if (c == '-') return 0x0000007E7E000000ULL;
    if (c == '_') return 0x000000000000007EULL;
    if (c == '#') return 0x247E24247E240000ULL;
    if (c == ':') return 0x0018180018180000ULL;
    return 0ULL;
}

} // namespace

void drawRectRGB(uint8_t* rgb, int w, int h, int x1, int y1, int x2, int y2, int thickness) {
    x1 = std::clamp(x1, 0, w - 1);
    y1 = std::clamp(y1, 0, h - 1);
    x2 = std::clamp(x2, 0, w - 1);
    y2 = std::clamp(y2, 0, h - 1);
    auto setPx = [&](int x, int y) {
        if (x < 0 || x >= w || y < 0 || y >= h) return;
        size_t idx = static_cast<size_t>((y * w + x) * 3);
        rgb[idx] = 0; rgb[idx + 1] = 255; rgb[idx + 2] = 0;
    };
    for (int t = 0; t < thickness; ++t) {
        for (int x = x1; x <= x2; ++x) { setPx(x, y1 + t); setPx(x, y2 - t); }
        for (int y = y1; y <= y2; ++y) { setPx(x1 + t, y); setPx(x2 - t, y); }
    }
}

void drawTrailRGB(uint8_t* rgb, int w, int h, const std::deque<std::pair<int, int>>& trail) {
    if (trail.empty()) return;
    auto drawDot = [&](int cx, int cy, int r) {
        for (int dy = -r; dy <= r; ++dy) {
            for (int dx = -r; dx <= r; ++dx) {
                int px = cx + dx, py = cy + dy;
                if (px >= 0 && px < w && py >= 0 && py < h) {
                    size_t idx = static_cast<size_t>((py * w + px) * 3);
                    rgb[idx] = 255; rgb[idx + 1] = 215; rgb[idx + 2] = 0;
                }
            }
        }
    };
    for (size_t i = 0; i < trail.size(); ++i) {
        drawDot(trail[i].first, trail[i].second, (i + 1 == trail.size()) ? 3 : 2);
        if (i > 0) {
            int x0 = trail[i - 1].first, y0 = trail[i - 1].second;
            int x1 = trail[i].first,     y1 = trail[i].second;
            int steps = std::max(std::abs(x1 - x0), std::abs(y1 - y0));
            for (int s = 1; s < steps; ++s) {
                drawDot(x0 + (x1 - x0) * s / steps, y0 + (y1 - y0) * s / steps, 1);
            }
        }
    }
}

void drawLabelBanner(uint8_t* rgb, int img_w, int img_h,
                     int box_x1, int box_y1, const std::string& text,
                     uint8_t bg_r, uint8_t bg_g, uint8_t bg_b) {
    const int scale = 2;
    const int char_w = 8 * scale;
    const int char_h = 8 * scale;
    const int pad = 3;
    int banner_w = static_cast<int>(text.size()) * char_w + pad * 2;
    int banner_h = char_h + pad * 2;
    int start_x = std::clamp(box_x1, 0, std::max(0, img_w - banner_w));
    int start_y = (box_y1 >= banner_h) ? (box_y1 - banner_h) : std::max(0, box_y1);

    for (int y = start_y; y < std::min(img_h, start_y + banner_h); ++y) {
        for (int x = start_x; x < std::min(img_w, start_x + banner_w); ++x) {
            size_t idx = static_cast<size_t>((y * img_w + x) * 3);
            rgb[idx] = bg_r; rgb[idx + 1] = bg_g; rgb[idx + 2] = bg_b;
        }
    }

    for (size_t i = 0; i < text.size(); ++i) {
        uint64_t bits = getGlyphBits(text[i]);
        int cx = start_x + pad + static_cast<int>(i) * char_w;
        int cy = start_y + pad;
        for (int row = 0; row < 8; ++row) {
            uint8_t row_bits = static_cast<uint8_t>((bits >> (56 - row * 8)) & 0xFFU);
            for (int col = 0; col < 8; ++col) {
                if (row_bits & (0x80U >> col)) {
                    for (int dy = 0; dy < scale; ++dy) {
                        for (int dx = 0; dx < scale; ++dx) {
                            int px = cx + col * scale + dx;
                            int py = cy + row * scale + dy;
                            if (px >= 0 && px < img_w && py >= 0 && py < img_h) {
                                size_t idx = static_cast<size_t>((py * img_w + px) * 3);
                                rgb[idx] = 0; rgb[idx + 1] = 0; rgb[idx + 2] = 0;
                            }
                        }
                    }
                }
            }
        }
    }
}

void drawTracksAndBadge(uint8_t* rgb, int img_w, int img_h,
                        const std::vector<TrackedObject>& tracks,
                        const std::string& badge_text) {
    for (const auto& t : tracks) {
        drawTrailRGB(rgb, img_w, img_h, t.trail);
        drawRectRGB(rgb, img_w, img_h,
                    static_cast<int>(t.mx1), static_cast<int>(t.my1),
                    static_cast<int>(t.mx2), static_cast<int>(t.my2));
        char tag[64];
        std::snprintf(tag, sizeof(tag), "#%d %s %.2f", t.track_id, t.label.c_str(), t.score);
        drawLabelBanner(rgb, img_w, img_h,
                        static_cast<int>(t.mx1), static_cast<int>(t.my1), tag);
    }
    drawLabelBanner(rgb, img_w, img_h, 8, 8, badge_text, 0, 200, 255);
}

} // namespace osd
