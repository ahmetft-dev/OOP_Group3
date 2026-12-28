#include "telemetry/ReplayController.h"

#include <algorithm>
#include <cmath>

ReplayController::ReplayController(const TelemetryRecorder &recorder)
    : recorder_(recorder) {}

bool ReplayController::enterReplay()
{
    if (recorder_.frameCount() == 0)
    {
        inReplayMode_ = false;
        playing_ = false;
        currentIndex_ = 0;
        return false;
    }

    inReplayMode_ = true;
    playing_ = false;
    currentIndex_ = 0;
    playbackTimeSec_ = recorder_.frameAt(0)->timestampSec;
    return true;
}

void ReplayController::exitReplay()
{
    inReplayMode_ = false;
    playing_ = false;
}

bool ReplayController::isInReplayMode() const
{
    return inReplayMode_;
}

void ReplayController::play()
{
    const std::size_t count = recorder_.frameCount();
    if (!inReplayMode_ || count == 0)
    {
        return;
    }

    if (currentIndex_ + 1 >= count)
    {
        currentIndex_ = 0;
        playbackTimeSec_ = recorder_.frameAt(0)->timestampSec;
    }
    playing_ = true;
}

void ReplayController::pause()
{
    playing_ = false;
}

bool ReplayController::isPlaying() const
{
    return playing_;
}

bool ReplayController::seek(std::size_t frameIndex)
{
    if (!inReplayMode_ || frameIndex >= recorder_.frameCount())
    {
        return false;
    }

    currentIndex_ = frameIndex;
    if (auto f = recorder_.frameAt(currentIndex_)) playbackTimeSec_ = f->timestampSec;
    return true;
}

bool ReplayController::stepForward()
{
    const std::size_t count = recorder_.frameCount();
    if (!inReplayMode_ || count == 0 || currentIndex_ + 1 >= count)
    {
        playing_ = false;
        return false;
    }

    ++currentIndex_;
    if (auto f = recorder_.frameAt(currentIndex_)) playbackTimeSec_ = f->timestampSec;
    return true;
}

bool ReplayController::stepBackward()
{
    if (!inReplayMode_ || recorder_.frameCount() == 0 || currentIndex_ == 0)
    {
        return false;
    }

    --currentIndex_;
    if (auto f = recorder_.frameAt(currentIndex_)) playbackTimeSec_ = f->timestampSec;
    return true;
}

bool ReplayController::advance()
{
    if (!inReplayMode_ || !playing_)
    {
        return false;
    }

    return stepForward();
}

bool ReplayController::advanceBy(double realElapsedSec)
{
    if (!inReplayMode_ || !playing_ || !std::isfinite(realElapsedSec) || realElapsedSec <= 0.0)
    {
        return false;
    }
    const std::size_t count = recorder_.frameCount();
    if (count == 0 || currentIndex_ + 1 >= count)
    {
        playing_ = false;
        return false;
    }

    const std::size_t prevIndex = currentIndex_;
    playbackTimeSec_ += realElapsedSec * playbackSpeed_;

    while (currentIndex_ + 1 < count)
    {
        const auto next = recorder_.frameAt(currentIndex_ + 1);
        if (!next.has_value() || next->timestampSec > playbackTimeSec_ + 1e-9)
        {
            break;
        }
        ++currentIndex_;
    }

    if (currentIndex_ + 1 >= count)
    {
        if (const auto last = recorder_.frameAt(count - 1))
        {
            playbackTimeSec_ = last->timestampSec;
        }
        playing_ = false;
    }
    return currentIndex_ != prevIndex;
}

double ReplayController::playbackTimeSec() const
{
    return playbackTimeSec_;
}

void ReplayController::setPlaybackSpeed(double speed)
{
    if (!std::isfinite(speed))
    {
        return;
    }
    playbackSpeed_ = std::clamp(speed, 0.25, 4.0);
}

double ReplayController::playbackSpeed() const
{
    return playbackSpeed_;
}

std::size_t ReplayController::currentIndex() const
{
    return currentIndex_;
}

std::size_t ReplayController::totalFrames() const
{
    return recorder_.frameCount();
}

std::optional<RecordedFrame> ReplayController::currentFrame() const
{
    if (!inReplayMode_)
    {
        return std::nullopt;
    }
    return recorder_.frameAt(currentIndex_);
}