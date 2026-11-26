#ifndef ALICIA_D_DRIVER_ACTUATION_CONFIRMATION_HPP
#define ALICIA_D_DRIVER_ACTUATION_CONFIRMATION_HPP

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

enum class ActuationState
{
    DISABLED,
    PENDING,
    CONFIRMED,
    UNCONFIRMED,
    OVERHEAT_BLOCKED,
};

struct ActuationConfirmationConfig
{
    double sync_tolerance_rad = 0.05;
    double position_quantization_rad = 0.0;
    double command_probe_min_delta_rad = 0.02;
    double measured_response_min_delta_rad = 0.003;
    double response_timeout_sec = 1.0;
    double confirmation_freshness_sec = 2.0;
};

class ActuationConfirmation
{
public:
    explicit ActuationConfirmation(
        const ActuationConfirmationConfig& config =
            ActuationConfirmationConfig()
    )
        : config_(config)
    {
        config_.sync_tolerance_rad =
            std::max(0.0, config_.sync_tolerance_rad);
        config_.command_probe_min_delta_rad =
            std::max(0.0, config_.command_probe_min_delta_rad);
        config_.measured_response_min_delta_rad =
            std::max(0.0, config_.measured_response_min_delta_rad);
        config_.response_timeout_sec =
            std::max(0.0, config_.response_timeout_sec);
        config_.confirmation_freshness_sec =
            std::max(0.0, config_.confirmation_freshness_sec);
    }

    bool can_preserve_positive_enable(
        bool connected,
        bool motion_commands_enabled,
        double now_sec
    ) const
    {
        return connected && motion_commands_enabled && motion_confirmed(now_sec);
    }

    void reset_command_synchronization()
    {
        synchronized_ = false;
        clear_probe();
        if (state_ == ActuationState::PENDING) {
            reason_ = "POSITIVE_ENABLE_REQUESTED";
        }
    }

    // A control-owner change cancels the previous motion observation, but is
    // not a torque reset and cannot invalidate an already synchronized servo.
    // The driver separately requires fresh measured automatic handoff.
    void reset_motion_observation()
    {
        clear_probe();
        if (state_ == ActuationState::PENDING) {
            reason_ = synchronized_ ? "COMMAND_SYNCHRONIZED" : "POSITIVE_ENABLE_REQUESTED";
        }
    }

    void reset_for_positive_enable(double now_sec)
    {
        (void)now_sec;
        initial_probe_failed_ = false;
        state_ = ActuationState::PENDING;
        reason_ = "POSITIVE_ENABLE_REQUESTED";
        synchronized_ = false;
        has_feedback_ = false;
        latest_feedback_.clear();
        latest_feedback_stamp_sec_ = 0.0;
        clear_probe();
    }

    void set_disabled(double now_sec)
    {
        (void)now_sec;
        state_ = ActuationState::DISABLED;
        reason_ = "EXPLICIT_TORQUE_OFF";
        synchronized_ = false;
        has_feedback_ = false;
        latest_feedback_.clear();
        latest_feedback_stamp_sec_ = 0.0;
        clear_probe();
    }

    void mark_overheat_blocked(
        const std::string& reason,
        double now_sec
    )
    {
        (void)now_sec;
        state_ = ActuationState::OVERHEAT_BLOCKED;
        reason_ = reason.empty()
            ? "SUSTAINED_SAME_CHANNEL_TEMPERATURE"
            : reason;
        synchronized_ = false;
        clear_probe();
    }

    void mark_unconfirmed(
        const std::string& reason,
        double now_sec
    )
    {
        (void)now_sec;
        state_ = ActuationState::UNCONFIRMED;
        reason_ = reason.empty() ? "ACTUATION_UNCONFIRMED" : reason;
        clear_probe();
    }

    void note_feedback(
        const std::vector<double>& joints,
        double stamp_sec
    )
    {
        if (!valid_joints(joints) || !std::isfinite(stamp_sec)) {
            return;
        }

        latest_feedback_ = joints;
        latest_feedback_stamp_sec_ = stamp_sec;
        has_feedback_ = true;

        if (
            (state_ != ActuationState::PENDING &&
             state_ != ActuationState::CONFIRMED) ||
            !probe_active_ ||
            stamp_sec - probe_start_sec_ > config_.response_timeout_sec ||
            probe_baseline_.size() != joints.size() ||
            probe_requested_delta_.size() != joints.size() ||
            probe_response_start_sec_.size() != joints.size()
        ) {
            return;
        }

        for (std::size_t i = 0; i < joints.size(); ++i) {
            const double requested_delta = probe_requested_delta_[i];
            if (
                std::abs(requested_delta) <
                    config_.command_probe_min_delta_rad ||
                stamp_sec <= probe_response_start_sec_[i]
            ) {
                continue;
            }
            const double measured_delta =
                joints[i] - probe_baseline_[i];
            if (
                std::abs(measured_delta) >=
                    config_.measured_response_min_delta_rad &&
                requested_delta * measured_delta > 0.0
            ) {
                state_ = ActuationState::CONFIRMED;
                reason_ = "MEASURED_DIRECTIONAL_RESPONSE";
                clear_probe();
                return;
            }
        }
    }

    bool admit_command(
        const std::vector<double>& target,
        double stamp_sec,
        std::string* rejection_reason
    )
    {
        if (rejection_reason != nullptr) {
            rejection_reason->clear();
        }
        if (initial_probe_failed_) {
            set_rejection(rejection_reason, "INITIAL_PROBE_FAILED_REQUIRES_POSITIVE_ENABLE");
            return false;
        }
        if (
            !valid_joints(target) ||
            !std::isfinite(stamp_sec)
        ) {
            set_rejection(rejection_reason, "INVALID_JOINT_COMMAND");
            return false;
        }
        if (state_ == ActuationState::DISABLED) {
            set_rejection(rejection_reason, "MOTION_NOT_REQUESTED");
            return false;
        }
        if (state_ == ActuationState::OVERHEAT_BLOCKED) {
            set_rejection(rejection_reason, "OVERHEAT_BLOCKED");
            return false;
        }
        if (!has_feedback_ || latest_feedback_.size() != target.size()) {
            set_rejection(
                rejection_reason,
                "FEEDBACK_REQUIRED_FOR_SYNC"
            );
            return false;
        }
        if (synchronized_) {
            return true;
        }

        for (std::size_t i = 0; i < target.size(); ++i) {
            if (
                std::abs(target[i] - latest_feedback_[i]) >
                config_.sync_tolerance_rad
            ) {
                set_rejection(
                    rejection_reason,
                    "STALE_COMMAND_AFTER_RECONNECT"
                );
                return false;
            }
        }
        synchronized_ = true;
        reason_ = "COMMAND_SYNCHRONIZED";
        return true;
    }

    void note_streamed_target(
        const std::vector<double>& target,
        double stamp_sec
    )
    {
        // An SDK keepalive can outlive the GUI/task request that timed out.
        // Keep failure evidence stable until an explicit positive-enable
        // handshake resets it; streaming an old target is not a new request.
        if (
            !synchronized_ ||
            initial_probe_failed_ ||
            !has_feedback_ ||
            (state_ != ActuationState::PENDING &&
             state_ != ActuationState::CONFIRMED) ||
            !valid_joints(target) ||
            latest_feedback_.size() != target.size() ||
            !std::isfinite(stamp_sec) ||
            stamp_sec < latest_feedback_stamp_sec_ ||
            stamp_sec - latest_feedback_stamp_sec_ > config_.confirmation_freshness_sec
        ) {
            return;
        }

        if (probe_active_) {
            // Axes in a smooth multi-joint trajectory cross the displacement
            // threshold at different times. Keep this window's original
            // measured baseline and deadline, but admit another axis when its
            // transmitted displacement becomes substantial in the same
            // direction. Freezing the eligible-axis set can falsely report
            // response loss while another commanded axis is visibly moving.
            if (stamp_sec <= probe_start_sec_ + config_.response_timeout_sec &&
                stream_command_baseline_.size() == target.size() &&
                probe_requested_delta_.size() == target.size() &&
                probe_command_extreme_.size() == target.size() &&
                probe_response_start_sec_.size() == target.size()) {
                for (std::size_t i = 0; i < target.size(); ++i) {
                    const double requested = probe_requested_delta_[i];
                    if (std::abs(requested) >= config_.command_probe_min_delta_rad) {
                        const double reversal = target[i] - probe_command_extreme_[i];
                        if (reversal * requested >= 0.0) {
                            probe_command_extreme_[i] = target[i];
                        } else if (std::abs(reversal) >= config_.command_probe_min_delta_rad) {
                            const double remaining = target[i] - latest_feedback_[i];
                            // A retracting target can still lie ahead of the
                            // encoder. Reverse the response direction only if
                            // the new target is sufficiently beyond the current
                            // measured position in that same reverse direction.
                            if (remaining * reversal > 0.0 &&
                                std::abs(remaining) >= config_.command_probe_min_delta_rad) {
                                // Require a subsequent measured response, with
                                // the ORIGINAL deadline: repeated reversals may
                                // never hide a stall. Other axes are unchanged.
                                probe_baseline_[i] = latest_feedback_[i];
                                probe_requested_delta_[i] = remaining;
                                probe_command_extreme_[i] = target[i];
                                probe_response_start_sec_[i] = stamp_sec;
                            }
                        }
                        continue;
                    }
                    const double delta = target[i] - stream_command_baseline_[i];
                    if (std::abs(probe_requested_delta_[i]) < config_.command_probe_min_delta_rad &&
                        std::abs(delta) >= config_.command_probe_min_delta_rad &&
                        delta * probe_requested_delta_[i] >= 0.0) {
                        probe_requested_delta_[i] = delta;
                        probe_command_extreme_[i] = target[i];
                    }
                }
            }
            return;
        }

        if (stream_baseline_.empty()) {
            bool unchanged = true;
            for (std::size_t i = 0; i < target.size(); ++i) {
                unchanged = unchanged && std::abs(target[i] - latest_feedback_[i]) <= 1e-9;
            }
            if (unchanged) {
                return;
            }
        }
        // A confirmed servo can still be settling toward the preceding
        // command while SDK keepalives remain unchanged. Until the FIRST new
        // command displacement, use the latest encoder baseline: otherwise a
        // reversal is tested against the old forward-motion origin and can
        // falsely time out despite real reverse motion (September 13 Joint5).
        // Once displacement has begun, freeze this baseline so small streamed
        // increments still accumulate. An active probe retains its original
        // response deadline even when another axis joins that same window.
        if (stream_target_.size() == target.size() &&
            stream_target_ == stream_command_baseline_) {
            stream_baseline_ = latest_feedback_;
            stream_start_sec_ = stamp_sec;
        }

        // Smooth trajectories arrive as small increments. Measuring each
        // increment against the latest feedback can wait forever when the
        // servo follows well. Keep a short, continuously streamed command
        // window and measure the requested/actual displacement from its start.
        double ahead_margin = config_.measured_response_min_delta_rad;
        const double quantum = config_.position_quantization_rad;
        if (std::isfinite(quantum) && quantum > 0.0 && quantum <= ahead_margin) {
            ahead_margin = std::ceil(ahead_margin / quantum) * quantum;
        }
        bool feedback_ahead_of_command = false;
        if (stream_baseline_.size() == target.size() &&
            stream_target_.size() == target.size()) {
            for (std::size_t i = 0; i < target.size(); ++i) {
                if ((target[i] - stream_command_baseline_[i]) *
                        (latest_feedback_[i] - stream_baseline_[i]) <= 0.0) {
                    // Motion on an uncommanded axis or against the requested
                    // direction cannot reset the response observation window.
                    // This applies to the initial bounded GUI probe as well:
                    // held-axis feedback drift is neither evidence for that
                    // probe nor a reason to erase another axis's command sum.
                    // A newly commanded axis still checks any prior motion in
                    // its requested direction below, before opening a probe.
                    continue;
                }
                feedback_ahead_of_command = feedback_ahead_of_command ||
                    std::abs(latest_feedback_[i] - stream_baseline_[i]) >
                        std::abs(stream_target_[i] - stream_command_baseline_[i]) +
                            ahead_margin + 1e-12;
            }
        }
        if (feedback_ahead_of_command || stream_baseline_.size() != target.size() ||
            stamp_sec < stream_start_sec_ ||
            stamp_sec - stream_last_sec_ > config_.response_timeout_sec ||
            stamp_sec - stream_start_sec_ >
                config_.response_timeout_sec + config_.confirmation_freshness_sec) {
            stream_baseline_ = latest_feedback_;
            // For a smooth stream compare command changes and encoder changes
            // separately. A fixed servo setpoint/encoder offset is not motion.
            // Preserve the original immediate probe for a nontrivial step.
            double immediate_delta = 0.0;
            for (std::size_t i = 0; i < target.size(); ++i) {
                immediate_delta = std::max(immediate_delta, std::abs(target[i] - latest_feedback_[i]));
            }
            // Once confirmed, monitor NEW command displacement. An unchanged
            // hold with a fixed encoder/setpoint offset is not a new motion
            // request and must not manufacture a missing-response timeout.
            stream_command_baseline_ = state_ != ActuationState::CONFIRMED &&
                immediate_delta >= config_.command_probe_min_delta_rad
                ? latest_feedback_ : target;
            stream_start_sec_ = stamp_sec;
        }
        stream_target_ = target;
        stream_last_sec_ = stamp_sec;
        bool non_trivial = false;
        for (std::size_t i = 0; i < target.size(); ++i) {
            if (
                std::abs(target[i] - stream_command_baseline_[i]) >=
                config_.command_probe_min_delta_rad
            ) {
                non_trivial = true;
                break;
            }
        }
        if (!non_trivial) {
            return;
        }

        probe_active_ = true;
        probe_baseline_ = stream_baseline_;
        probe_requested_delta_.resize(target.size());
        probe_command_extreme_ = target;
        probe_response_start_sec_.assign(target.size(), stamp_sec);
        for (std::size_t i = 0; i < target.size(); ++i) {
            // Retain the exact delta used by the admission threshold above.
            // Reconstructing an absolute encoder target and subtracting again
            // can round a valid boundary delta below the threshold forever.
            probe_requested_delta_[i] = target[i] - stream_command_baseline_[i];
        }
        probe_start_sec_ = stamp_sec;
        // Continue checking streamed motion after the initial confirmation.
        // Keep the confirmed state while awaiting the next bounded response;
        // fresh packets alone must not preserve it after a servo stalls.
        if (state_ != ActuationState::CONFIRMED) {
            state_ = ActuationState::PENDING;
            reason_ = "AWAITING_ENCODER_RESPONSE";
        }
    }

    void update(double now_sec)
    {
        if (!std::isfinite(now_sec)) {
            return;
        }
        if (
            probe_active_ &&
            now_sec - probe_start_sec_ >
                config_.response_timeout_sec
        ) {
            if (state_ == ActuationState::PENDING) {
                initial_probe_failed_ = true;
            }
            reason_ = state_ == ActuationState::CONFIRMED
                ? "ENCODER_RESPONSE_LOST" : "ENCODER_RESPONSE_TIMEOUT";
            state_ = ActuationState::UNCONFIRMED;
            clear_probe();
            return;
        }
        if (
            state_ == ActuationState::CONFIRMED &&
            (
                !has_feedback_ ||
                now_sec - latest_feedback_stamp_sec_ >
                    config_.confirmation_freshness_sec
            )
        ) {
            state_ = ActuationState::UNCONFIRMED;
            reason_ = "CONFIRMED_FEEDBACK_STALE";
            clear_probe();
        }
    }

    ActuationState state() const
    {
        return state_;
    }

    // A failed initial probe retires its host target until another explicit
    // positive-enable handshake. This is not a torque/enable command, and it
    // deliberately excludes response loss after confirmation and stale input.
    bool initial_probe_failed() const
    {
        return initial_probe_failed_;
    }

    bool synchronized() const
    {
        return synchronized_;
    }

    bool motion_confirmed(double now_sec) const
    {
        return (
            state_ == ActuationState::CONFIRMED &&
            has_feedback_ &&
            std::isfinite(now_sec) &&
            now_sec >= latest_feedback_stamp_sec_ &&
            now_sec - latest_feedback_stamp_sec_ <=
                config_.confirmation_freshness_sec
        );
    }

    std::string status_text() const
    {
        return state_name(state_) + ":" + reason_;
    }

private:
    static bool valid_joints(const std::vector<double>& joints)
    {
        if (joints.size() != 6) {
            return false;
        }
        for (double value : joints) {
            if (!std::isfinite(value)) {
                return false;
            }
        }
        return true;
    }

    static std::string state_name(ActuationState state)
    {
        switch (state) {
        case ActuationState::DISABLED:
            return "DISABLED";
        case ActuationState::PENDING:
            return "PENDING";
        case ActuationState::CONFIRMED:
            return "CONFIRMED";
        case ActuationState::UNCONFIRMED:
            return "UNCONFIRMED";
        case ActuationState::OVERHEAT_BLOCKED:
            return "OVERHEAT_BLOCKED";
        }
        return "UNCONFIRMED";
    }

    static void set_rejection(
        std::string* rejection_reason,
        const std::string& reason
    )
    {
        if (rejection_reason != nullptr) {
            *rejection_reason = reason;
        }
    }

    void clear_probe()
    {
        stream_baseline_.clear();
        stream_target_.clear();
        stream_command_baseline_.clear();
        stream_start_sec_ = 0.0;
        stream_last_sec_ = 0.0;
        probe_active_ = false;
        probe_baseline_.clear();
        probe_requested_delta_.clear();
        probe_command_extreme_.clear();
        probe_response_start_sec_.clear();
        probe_start_sec_ = 0.0;
    }

    std::vector<double> stream_baseline_;
    std::vector<double> stream_target_;
    std::vector<double> stream_command_baseline_;
    double stream_start_sec_ = 0.0;
    double stream_last_sec_ = 0.0;
    ActuationConfirmationConfig config_;
    ActuationState state_ = ActuationState::DISABLED;
    std::string reason_ = "NOT_REQUESTED";
    bool synchronized_ = false;
    bool initial_probe_failed_ = false;
    bool has_feedback_ = false;
    std::vector<double> latest_feedback_;
    double latest_feedback_stamp_sec_ = 0.0;
    bool probe_active_ = false;
    std::vector<double> probe_baseline_;
    std::vector<double> probe_requested_delta_;
    std::vector<double> probe_command_extreme_;
    std::vector<double> probe_response_start_sec_;
    double probe_start_sec_ = 0.0;
};

#endif  // ALICIA_D_DRIVER_ACTUATION_CONFIRMATION_HPP
