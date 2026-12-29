#include "drone_tracker.hpp"

#include <algorithm>
#include <cmath>

DroneTracker::DroneTracker(float iou_thresh, int max_lost, int min_hits, size_t max_trail)
    : iou_thresh_(iou_thresh), max_lost_(max_lost), min_hits_(min_hits), max_trail_(max_trail) {}

std::vector<TrackedObject> DroneTracker::update(const std::vector<Detection>& dets) {
    for (auto& t : tracks_) {
        float old_w = std::max(1.0f, t.x2 - t.x1);
        float m_scale = (t.mx2 - t.mx1) / old_w;
        t.x1 += t.vx;  t.x2 += t.vx;
        t.y1 += t.vy;  t.y2 += t.vy;
        t.mx1 += t.vx * m_scale; t.mx2 += t.vx * m_scale;
        t.my1 += t.vy * m_scale; t.my2 += t.vy * m_scale;
    }

    std::vector<bool> det_matched(dets.size(), false);
    std::vector<bool> trk_matched(tracks_.size(), false);

    for (size_t ti = 0; ti < tracks_.size(); ++ti) {
        float best_iou = iou_thresh_;
        int best_di = -1;
        for (size_t di = 0; di < dets.size(); ++di) {
            if (det_matched[di] || dets[di].class_id != tracks_[ti].class_id) continue;
            float iou = calcIoU(tracks_[ti], dets[di]);
            if (iou > best_iou) {
                best_iou = iou;
                best_di = static_cast<int>(di);
            }
        }
        if (best_di >= 0) {
            const auto& d = dets[best_di];
            auto& t = tracks_[ti];
            float new_vx = ((d.x1 + d.x2) - (t.x1 + t.x2)) * 0.5f;
            float new_vy = ((d.y1 + d.y2) - (t.y1 + t.y2)) * 0.5f;
            t.vx = 0.7f * t.vx + 0.3f * new_vx;
            t.vy = 0.7f * t.vy + 0.3f * new_vy;

            t.x1 = d.x1; t.y1 = d.y1; t.x2 = d.x2; t.y2 = d.y2;
            t.mx1 = d.mx1; t.my1 = d.my1; t.mx2 = d.mx2; t.my2 = d.my2;
            t.score = 0.6f * t.score + 0.4f * d.score;
            t.hits++;
            t.lost_frames = 0;
            pushTrail(t);

            det_matched[best_di] = true;
            trk_matched[ti] = true;
        }
    }

    for (size_t ti = 0; ti < tracks_.size(); ++ti) {
        if (!trk_matched[ti]) {
            tracks_[ti].lost_frames++;
            pushTrail(tracks_[ti]);
        }
    }
    for (size_t di = 0; di < dets.size(); ++di) {
        if (!det_matched[di]) {
            const auto& d = dets[di];
            TrackedObject t;
            t.track_id = next_id_++;
            t.class_id = d.class_id;
            t.label = d.label;
            t.score = d.score;
            t.x1 = d.x1; t.y1 = d.y1; t.x2 = d.x2; t.y2 = d.y2;
            t.mx1 = d.mx1; t.my1 = d.my1; t.mx2 = d.mx2; t.my2 = d.my2;
            pushTrail(t);
            tracks_.push_back(std::move(t));
        }
    }

    tracks_.erase(std::remove_if(tracks_.begin(), tracks_.end(), [this](const TrackedObject& t) {
        return t.lost_frames > max_lost_;
    }), tracks_.end());

    std::vector<TrackedObject> active;
    for (const auto& t : tracks_) {
        if (t.hits >= min_hits_) active.push_back(t);
    }
    return active;
}

float DroneTracker::calcIoU(const TrackedObject& a, const Detection& b) {
    float xx1 = std::max(a.x1, b.x1), yy1 = std::max(a.y1, b.y1);
    float xx2 = std::min(a.x2, b.x2), yy2 = std::min(a.y2, b.y2);
    float inter = std::max(0.0f, xx2 - xx1) * std::max(0.0f, yy2 - yy1);
    float area_a = std::max(0.0f, a.x2 - a.x1) * std::max(0.0f, a.y2 - a.y1);
    float area_b = std::max(0.0f, b.x2 - b.x1) * std::max(0.0f, b.y2 - b.y1);
    float uni = area_a + area_b - inter;
    return (uni > 1e-5f) ? (inter / uni) : 0.0f;
}

void DroneTracker::pushTrail(TrackedObject& t) {
    int cx = static_cast<int>((t.mx1 + t.mx2) * 0.5f);
    int cy = static_cast<int>((t.my1 + t.my2) * 0.5f);
    t.trail.emplace_back(cx, cy);
    if (t.trail.size() > max_trail_) t.trail.pop_front();
}
