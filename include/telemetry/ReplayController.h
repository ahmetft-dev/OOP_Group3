#ifndef REPLAY_CONTROLLER_H
#define REPLAY_CONTROLLER_H

#include "telemetry/TelemetryRecorder.h"
#include <cstddef>
#include <optional>

class ReplayController
{
public:
    explicit ReplayController(const TelemetryRecorder &recorder);

    bool enterReplay();
    void exitReplay();
    bool isInReplayMode() const;

    void play();
    void pause();
    bool isPlaying() const;

    bool seek(std::size_t frameIndex);
    bool stepForward();
    bool stepBackward();
    bool advance();
    bool advanceBy(double realElapsedSec);

    void setPlaybackSpeed(double speed);
    double playbackSpeed() const;
    double playbackTimeSec() const;

    std::size_t currentIndex() const;
    std::size_t totalFrames() const;
    std::optional<RecordedFrame> currentFrame() const;

private:
    const TelemetryRecorder &recorder_;
    bool inReplayMode_ = false;
    bool playing_ = false;
    std::size_t currentIndex_ = 0;
    double playbackSpeed_ = 1.0;
    double playbackTimeSec_ = 0.0;
};

#endif // REPLAY_CONTROLLER_H