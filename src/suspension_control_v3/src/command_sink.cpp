#include "suspension_control_v3/command_sink.hpp"

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <cmath>
#include <optional>
#include <mutex>
#include <thread>
#include <utility>

namespace suspension_control_v3 {
namespace {

using Clock = std::chrono::steady_clock;
using Mode = suspension_preview_v2::SuspensionMode;
using Driver = suspension_preview_v2::ISuspensionDriver;
using Cmd = std::array<int, kWheelCount>;
using DriverCmd = std::array<int, suspension_preview_v2::kSuspensionWheelCount>;

DriverCmd to_driver_cmd(const Cmd& c) { return {c[0], c[1], c[2], c[3]}; }

double since_ms(Clock::time_point t, Clock::time_point now) {
    return std::chrono::duration<double, std::milli>(now - t).count();
}

// ---------------------------------------------------------------------------
// 同步通道：行为与旧版完全一致（写失败不重试，成功才记账）
// ---------------------------------------------------------------------------
class DirectCommandSink : public ICommandSink {
public:
    explicit DirectCommandSink(std::shared_ptr<Driver> driver) : driver_(std::move(driver)) {}

    void submit(const Cmd& cmd) override {
        std::lock_guard<std::mutex> lk(mu_);
        ++stats_.submitted;
        if (!driver_ || (estop_active_ && cmd != Cmd{})) return;
        if (driver_->set_target_height(to_driver_cmd(cmd))) {
            ++stats_.sent;
            last_sent_ = Clock::now();
        } else {
            ++stats_.failed;
        }
    }

    bool submit_mode(Mode mode) override {
        std::lock_guard<std::mutex> lk(mu_);
        if (estop_active_ && mode != Mode::Emergency) return false;
        if (driver_ && driver_->set_mode(mode)) return true;
        ++stats_.failed;
        return false;
    }

    void reset_after_recovery() override {
        std::lock_guard<std::mutex> lk(mu_);
        if (estop_active_ && !estop_delivered_) return;
        estop_active_ = false;
        estop_delivered_ = false;
    }

    void request_emergency_stop() override {
        std::lock_guard<std::mutex> lk(mu_);
        if (estop_delivered_) return;
        estop_active_ = true;
        if (!driver_) return;
        if (driver_->emergency_stop()) {
            ++stats_.estop_sent;
            estop_delivered_ = true;
        } else {
            ++stats_.failed;
        }
    }

    bool emergency_stop_delivered() const override {
        std::lock_guard<std::mutex> lk(mu_);
        return estop_delivered_;
    }

    bool is_async() const override { return false; }

    bool flush(double) override { return true; }  // 提交即完成，没有队列

    CommandSinkStats stats() const override {
        std::lock_guard<std::mutex> lk(mu_);
        CommandSinkStats s = stats_;
        s.last_sent_age_ms =
            last_sent_ == Clock::time_point{} ? -1.0 : since_ms(last_sent_, Clock::now());
        return s;
    }

private:
    mutable std::mutex mu_;
    std::shared_ptr<Driver> driver_;
    CommandSinkStats stats_;
    bool estop_active_{false};
    bool estop_delivered_{false};
    Clock::time_point last_sent_{};
};

// ---------------------------------------------------------------------------
// 异步通道：控制线程只投递，后台线程负责真的写出去
// ---------------------------------------------------------------------------
class AsyncCommandSink : public ICommandSink {
public:
    AsyncCommandSink(std::shared_ptr<Driver> driver, double retry_interval_s)
        : driver_(std::move(driver)),
          retry_interval_(std::chrono::duration_cast<Clock::duration>(
              std::chrono::duration<double>(std::isfinite(retry_interval_s) &&
                                            retry_interval_s >= 0.001 && retry_interval_s <= 60.0
                                                ? retry_interval_s : 0.02))),
          worker_(&AsyncCommandSink::run, this) {}

    ~AsyncCommandSink() override {
        // 最多给重试 1 s。已经进入驱动的调用仍须返回后才能安全销毁对象。
        flush(1.0);
        {
            std::lock_guard<std::mutex> lk(mu_);
            stop_ = true;
        }
        cv_.notify_all();
        worker_.join();
    }

    void submit(const Cmd& cmd) override {
        std::lock_guard<std::mutex> lk(mu_);
        ++stats_.submitted;
        if (estop_active_ && cmd != Cmd{}) return;
        if (cmd_) ++stats_.coalesced;
        cmd_ = cmd;
        cv_.notify_all();
    }

    bool submit_mode(Mode mode) override {
        std::lock_guard<std::mutex> lk(mu_);
        if (estop_active_ && mode != Mode::Emergency) return false;
        mode_ = mode;
        mode_due_ = {};
        cv_.notify_all();
        return true;
    }

    void request_emergency_stop() override {
        std::lock_guard<std::mutex> lk(mu_);
        if (estop_active_) return;
        discard_pending();
        estop_active_ = true;
        cv_.notify_all();
    }

    void reset_after_recovery() override {
        std::lock_guard<std::mutex> lk(mu_);
        if (estop_active_ && !estop_delivered_) return;
        discard_pending();
        estop_active_ = false;
        estop_delivered_ = false;
        cv_.notify_all();
    }

    bool emergency_stop_delivered() const override {
        std::lock_guard<std::mutex> lk(mu_);
        return estop_delivered_;
    }

    bool is_async() const override { return true; }

    bool flush(double timeout_s) override {
        std::unique_lock<std::mutex> lk(mu_);
        return cv_.wait_for(lk, std::chrono::duration<double>(timeout_s), [this] {
            return !in_flight_ && !cmd_ && !mode_ && (!estop_active_ || estop_delivered_);
        });
    }

    CommandSinkStats stats() const override {
        std::lock_guard<std::mutex> lk(mu_);
        CommandSinkStats s = stats_;
        s.last_sent_age_ms =
            last_sent_ == Clock::time_point{} ? -1.0 : since_ms(last_sent_, Clock::now());
        return s;
    }

private:
    // 调用方持有 mu_。旧写入可能稍后才返回，失败时不得把旧目标放回新队列。
    void discard_pending() {
        ++generation_;
        cmd_.reset();
        mode_.reset();
        cmd_due_ = mode_due_ = estop_due_ = {};
    }

    enum class Write { Stop, ModeChange, Height };

    void run() {
        std::unique_lock<std::mutex> lk(mu_);
        while (!stop_) {
            const bool need_stop = estop_active_ && !estop_delivered_;
            // 模式未切换成功时只允许回中。各类写独立退避，避免某一路失败
            // 堵住急停，也避免急停帧失败时连应急模式和回中都发不出去。
            const bool can_send = cmd_ && (!mode_ || *cmd_ == Cmd{});
            const auto now = Clock::now();
            Write op;
            Cmd cmd{};
            Mode mode{};
            if (need_stop && now >= estop_due_) {
                op = Write::Stop;
            } else if (mode_ && now >= mode_due_) {
                op = Write::ModeChange;
                mode = *mode_;
                mode_.reset();
            } else if (can_send && now >= cmd_due_) {
                op = Write::Height;
                cmd = *cmd_;
                cmd_.reset();
            } else {
                auto deadline = Clock::time_point::max();
                if (need_stop) deadline = estop_due_;
                if (mode_) deadline = std::min(deadline, mode_due_);
                if (can_send) deadline = std::min(deadline, cmd_due_);
                if (deadline == Clock::time_point::max()) cv_.wait(lk);
                else cv_.wait_until(lk, deadline);
                continue;
            }

            const auto generation = generation_;
            in_flight_ = true;
            lk.unlock();
            bool ok = false;
            if (driver_) {
                switch (op) {
                    case Write::Stop: ok = driver_->emergency_stop(); break;
                    case Write::ModeChange: ok = driver_->set_mode(mode); break;
                    case Write::Height: ok = driver_->set_target_height(to_driver_cmd(cmd)); break;
                }
            }
            lk.lock();
            in_flight_ = false;
            if (!ok) ++stats_.failed;
            const auto retry = Clock::now() + retry_interval_;
            switch (op) {
                case Write::Stop:
                    if (ok) {
                        ++stats_.estop_sent;
                        estop_delivered_ = true;
                    } else {
                        estop_due_ = retry;
                    }
                    break;
                case Write::ModeChange:
                    if (!ok && generation == generation_ && !mode_) {
                        mode_ = mode;
                        mode_due_ = retry;
                    }
                    break;
                case Write::Height:
                    if (ok) {
                        ++stats_.sent;
                        last_sent_ = Clock::now();
                    } else if (generation == generation_) {
                        if (!cmd_) cmd_ = cmd;
                        cmd_due_ = retry;
                    }
                    break;
            }
            cv_.notify_all();
        }
    }

    mutable std::mutex mu_;
    std::condition_variable cv_;
    std::shared_ptr<Driver> driver_;
    const Clock::duration retry_interval_;
    std::optional<Cmd> cmd_;
    std::optional<Mode> mode_;
    Clock::time_point cmd_due_{}, mode_due_{}, estop_due_{};
    std::uint64_t generation_{0};
    bool in_flight_{false};
    bool estop_active_{false};
    bool estop_delivered_{false};
    bool stop_{false};
    CommandSinkStats stats_;
    Clock::time_point last_sent_{};
    std::thread worker_;  // 必须最后构造，run() 启动时以上成员均已初始化
};

}  // namespace

std::shared_ptr<ICommandSink> make_direct_command_sink(
    std::shared_ptr<suspension_preview_v2::ISuspensionDriver> driver) {
    return std::make_shared<DirectCommandSink>(std::move(driver));
}

std::shared_ptr<ICommandSink> make_async_command_sink(
    std::shared_ptr<suspension_preview_v2::ISuspensionDriver> driver, double retry_interval_s) {
    return std::make_shared<AsyncCommandSink>(std::move(driver), retry_interval_s);
}

}  // namespace suspension_control_v3
