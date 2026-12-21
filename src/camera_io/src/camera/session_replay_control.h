/**
 * @file session_replay_control.h
 * @brief Manage pause, step and seek transitions during session playback.
 */
#ifndef SESSION_REPLAY_CONTROL_H
#define SESSION_REPLAY_CONTROL_H

#include <algorithm>
#include <cstdint>
#include <optional>
#include <string>

namespace camera_io::replay
{

// Called under the publisher's mutex. Commands never advance the input cursor;
// only a completed target can consume a step or reach a fast-forward goal.
class Control
{
public:
    enum class Mode
    {
        kInitializing,
        kPlaying,
        kPauseRequested,
        kPaused,
        kStepping,
        kFastForward,
        kFinishing,
        kFinished,
        kError
    };

    explicit Control(bool start_paused = false) : start_paused_(start_paused) {}

    bool Command(const std::string& command, std::int64_t current_stamp, std::int64_t last_stamp,
        std::int64_t advance_ns)
    {
        if (Terminal())
            return false;
        if (mode_ == Mode::kInitializing)
        {
            if (command == "toggle")
                start_paused_ = !start_paused_;
            else if (command == "pause" || command == "resume")
                start_paused_ = command == "pause";
            else
                return false;
            return true;
        }
        if (command == "toggle" || command == "pause" || command == "resume")
        {
            const bool resume = command == "resume" ||
                (command == "toggle" && (mode_ == Mode::kPaused || mode_ == Mode::kPauseRequested));
            mode_ = resume ? Mode::kPlaying : Mode::kPauseRequested;
            goal_.reset();
            return true;
        }
        if (command == "step" && mode_ == Mode::kPaused)
        {
            mode_ = Mode::kStepping;
            return true;
        }
        if (command == "fast_forward" && (mode_ == Mode::kPaused || mode_ == Mode::kPlaying) &&
            advance_ns > 0 && current_stamp <= last_stamp)
        {
            return_paused_ = mode_ == Mode::kPaused;
            // Saturate without overflowing the source timestamp.
            goal_ = current_stamp + std::min(advance_ns, last_stamp - current_stamp);
            mode_ = Mode::kFastForward;
            return true;
        }
        return false;
    }

    void Start()
    {
        if (mode_ == Mode::kInitializing)
            mode_ = start_paused_ ? Mode::kPaused : Mode::kPlaying;
    }

    void Boundary()
    {
        if (mode_ == Mode::kPauseRequested)
            mode_ = Mode::kPaused;
    }

    void TargetComplete(std::int64_t stamp, bool last)
    {
        if (last)
        {
            mode_ = Mode::kFinishing;
            goal_.reset();
        }
        else if (mode_ == Mode::kStepping)
        {
            mode_ = Mode::kPaused;
        }
        else if (mode_ == Mode::kFastForward && stamp >= *goal_)
        {
            mode_ = return_paused_ ? Mode::kPaused : Mode::kPlaying;
            goal_.reset();
        }
        Boundary();
    }

    void Finish(bool error)
    {
        mode_ = error ? Mode::kError : Mode::kFinished;
        goal_.reset();
    }

    Mode GetMode() const { return mode_; }

    bool Paused() const { return mode_ == Mode::kPaused; }

    bool Paced() const { return mode_ == Mode::kPlaying; }

    bool Terminal() const
    {
        return mode_ == Mode::kFinishing || mode_ == Mode::kFinished || mode_ == Mode::kError;
    }

    const char* Name() const
    {
        switch (mode_)
        {
        case Mode::kInitializing:
            return "initializing";
        case Mode::kPlaying:
            return "playing";
        case Mode::kPauseRequested:
            return "pause_requested";
        case Mode::kPaused:
            return "paused";
        case Mode::kStepping:
            return "stepping";
        case Mode::kFastForward:
            return "fast_forward";
        case Mode::kFinishing:
            return "finishing";
        case Mode::kFinished:
            return "finished";
        case Mode::kError:
            return "error";
        }
        return "error";
    }

private:
    Mode mode_{Mode::kInitializing};
    bool start_paused_{false}, return_paused_{false};
    std::optional<std::int64_t> goal_;
};

}  // namespace camera_io::replay

#endif  // SESSION_REPLAY_CONTROL_H
