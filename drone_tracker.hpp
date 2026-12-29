#pragma once

#include "yolov8_rknn.hpp"

#include <cstddef>
#include <deque>
#include <string>
#include <utility>
#include <vector>

struct TrackedObject {
    int track_id = -1;
    int class_id = -1;
    std::string label;
    float score = 0.0f;
    float x1 = 0.0f, y1 = 0.0f, x2 = 0.0f, y2 = 0.0f;
    float mx1 = 0.0f, my1 = 0.0f, mx2 = 0.0f, my2 = 0.0f;
    float vx = 0.0f, vy = 0.0f;
    int hits = 1;
    int lost_frames = 0;
    std::deque<std::pair<int, int>> trail;
};

class DroneTracker {
public:
    DroneTracker(float iou_thresh = 0.15f, int max_lost = 10, int min_hits = 4, size_t max_trail = 25);
    std::vector<TrackedObject> update(const std::vector<Detection>& dets);

private:
    static float calcIoU(const TrackedObject& a, const Detection& b);
    void pushTrail(TrackedObject& t);

    float iou_thresh_;
    int max_lost_;
    int min_hits_;
    size_t max_trail_;
    int next_id_ = 1;
    std::vector<TrackedObject> tracks_;
};
