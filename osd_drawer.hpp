#pragma once

#include "drone_tracker.hpp"

#include <cstdint>
#include <deque>
#include <string>
#include <utility>
#include <vector>

namespace osd {

void drawRectRGB(uint8_t* rgb, int w, int h, int x1, int y1, int x2, int y2, int thickness = 2);
void drawTrailRGB(uint8_t* rgb, int w, int h, const std::deque<std::pair<int, int>>& trail);
void drawLabelBanner(uint8_t* rgb, int img_w, int img_h,
                     int box_x1, int box_y1, const std::string& text,
                     uint8_t bg_r = 0, uint8_t bg_g = 255, uint8_t bg_b = 0);
void drawTracksAndBadge(uint8_t* rgb, int img_w, int img_h,
                        const std::vector<TrackedObject>& tracks,
                        const std::string& badge_text);

} // namespace osd
