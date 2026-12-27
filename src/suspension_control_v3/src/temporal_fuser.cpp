#include "suspension_control_v3/temporal_fuser.hpp"

#include <algorithm>
#include <cmath>

namespace suspension_control_v3 {

void TemporalProfileFuser::push(const suspension_preview_v2::RoadProfileFrame& frame) {
    cache_valid_ = false;
    clamp_params();  // 外部可通过 params() 动态调整窗口
    buf_.push_back(frame);
    while (buf_.size() > params_.frames) {
        buf_.pop_front();
    }
}

bool TemporalProfileFuser::fuse(double now_sec, bool has_speed, double speed_mps,
                                suspension_preview_v2::RoadProfileFrame& out) {
    const auto* result = fuse_view(now_sec, has_speed, speed_mps);
    if (!result) return false;
    out = *result;
    return true;
}

const suspension_preview_v2::RoadProfileFrame* TemporalProfileFuser::fuse_view(
    double now_sec, bool has_speed, double speed_mps) {
    if (buf_.empty()) return nullptr;
    const auto& newest = buf_.back();
    const auto passthrough = [this, &newest]() {
        clear_result();
        last_used_frames_ = 1;
        return &newest;
    };
    if (!has_speed || !std::isfinite(speed_mps) || speed_mps <= 0.0 ||
        params_.frames <= 1 || buf_.size() == 1 || !(newest.spacing > 0.0f)) {
        return passthrough();
    }

    // push 已将窗口限制在 kMaxFrames 内。按采集顺序选帧，保持中位数和插值算法不变。
    const double a_newest = std::max(0.0, now_sec - newest.stamp_sec);
    std::array<std::size_t, kMaxFrames> indices{};
    std::array<double, kMaxFrames> shift{};
    std::size_t count = 0;
    const auto first = buf_.size() - std::min(buf_.size(), params_.frames);
    for (std::size_t i = first; i < buf_.size(); ++i) {
        const auto& frame = buf_[i];
        const double age = std::max(0.0, now_sec - frame.stamp_sec);
        if (age > params_.max_age_s || frame.left.size() != newest.left.size() ||
            frame.right.size() != newest.right.size() || frame.spacing != newest.spacing ||
            frame.wheel_dist != newest.wheel_dist || frame.frame_id != newest.frame_id) continue;
        indices[count] = i;
        shift[count] = speed_mps * (age - a_newest);
        ++count;
    }
    if (count <= 1) return passthrough();

    // 只复用完全相同的融合输入。仍逐拍检查帧龄、几何和位移，绝不复用控制输出。
    if (cache_valid_ && count == last_used_frames_ && indices == cached_indices_ &&
        shift == cached_shift_ && params_.max_dispersion_m == cached_dispersion_limit_) {
        return &fused_;
    }
    clear_result();
    const double spacing = newest.spacing;
    const std::size_t cells = newest.left.size();
    auto& out = fused_;
    out.stamp_sec = newest.stamp_sec;
    out.frame_id = newest.frame_id;
    out.spacing = newest.spacing;
    out.wheel_dist = newest.wheel_dist;
    out.preview_dist = newest.preview_dist;
    out.left.reset(cells);
    out.right.reset(cells);
    std::array<const suspension_preview_v2::RoadProfileFrame*, kMaxFrames> usable{};
    for (std::size_t k = 0; k < count; ++k) usable[k] = &buf_[indices[k]];

    std::array<double, kMaxFrames> samples{};
    double dispersion_sum = 0.0;
    std::size_t dispersion_count = 0;

    // 按轮迹逐格融合。left 选左/右迹——两行 lambda 各调一次，
    // 比传函数指针或模板直白
    auto fuse_lane = [&](suspension_preview_v2::LaneProfile& dst, bool left) {
        for (std::size_t j = 0; j < cells; ++j) {
            const double x_newest = static_cast<double>(j) * spacing;
            std::size_t n = 0;
            for (std::size_t k = 0; k < count; ++k) {
                const auto& lane = left ? usable[k]->left : usable[k]->right;
                double h = 0.0;
                bool interp = false;
                // 第 k 帧里的对应坐标 = 最新系坐标 + 该帧的平移量
                if (sample_lane(lane, x_newest + shift[k], spacing, h, interp)) {
                    samples[n++] = h;
                }
            }
            if (n == 0) continue;   // 没有任何帧在该位置有数据：保持无效

            if (n == 1) {
                dst.height[j] = static_cast<float>(samples[0]);
                dst.valid[j] = suspension_preview_v2::kFused;
                continue;
            }

            // 常用的两帧、三帧窗口只需 1 或 3 次比较。
            if (n <= 3) {
                if (samples[1] < samples[0]) std::swap(samples[0], samples[1]);
                if (n == 3 && samples[2] < samples[1]) {
                    std::swap(samples[1], samples[2]);
                    if (samples[1] < samples[0]) std::swap(samples[0], samples[1]);
                }
            } else {
                std::sort(samples.begin(), samples.begin() + static_cast<long>(n));
            }
            const double lo = samples[0];
            const double hi = samples[static_cast<std::size_t>(n - 1)];
            const double dispersion = hi - lo;
            if (params_.max_dispersion_m > 0.0 && dispersion > params_.max_dispersion_m) {
                // 跨帧互相打架：这一格的数据不可信，置无效。
                // 后果由下游处理（跨侧回退或不用前馈），比拿吵架的数据下指令安全
                ++last_low_confidence_;
                continue;
            }
            const double median = (n % 2 == 1)
                ? samples[n / 2]
                : 0.5 * (samples[n / 2 - 1] + samples[n / 2]);
            dst.height[j] = static_cast<float>(median);
            dst.valid[j] = suspension_preview_v2::kFused;
            dispersion_sum += dispersion;
            ++dispersion_count;
        }
    };

    fuse_lane(out.left, true);
    fuse_lane(out.right, false);

    last_used_frames_ = count;
    last_mean_dispersion_mm_ = (dispersion_count > 0)
        ? 1000.0 * dispersion_sum / static_cast<double>(dispersion_count)
        : 0.0;
    cached_indices_ = indices;
    cached_shift_ = shift;
    cached_dispersion_limit_ = params_.max_dispersion_m;
    cache_valid_ = true;
    return &fused_;
}

}  // namespace suspension_control_v3
