#include "telemetry/TelemetryRecorder.h"

#include <cmath>

TelemetryRecorder::TelemetryRecorder(double recordIntervalSec,
                                     std::size_t maxFrames)
    : recordIntervalSec_(std::isfinite(recordIntervalSec) && recordIntervalSec > 0.0
                             ? recordIntervalSec
                             : 0.25),
      maxFrames_(maxFrames > 0 ? maxFrames : 1) {}

void TelemetryRecorder::startRecording()
{
    clear();
    recording_ = true;
}

void TelemetryRecorder::stopRecording()
{
    recording_ = false;
}

bool TelemetryRecorder::isRecording() const
{
    return recording_;
}

bool TelemetryRecorder::recordIfDue(const WorldSnapshot &snapshot)
{
    if (!recording_)
    {
        return false;
    }

    if (hasRecordedAny_ &&
        (snapshot.simTimeSec - lastRecordTimeSec_) < recordIntervalSec_)
    {
        return false;
    }

    if (frames_.size() >= maxFrames_)
    {
        frames_.erase(frames_.begin());
    }

    RecordedFrame frame;
    frame.timestampSec = snapshot.simTimeSec;
    frame.mapRevision = snapshot.mapRevision;
    frame.uavs = snapshot.uavs;
    frame.threats = snapshot.threats;
    frame.noFlyZones = snapshot.noFlyZones;

    frames_.push_back(std::move(frame));
    lastRecordTimeSec_ = snapshot.simTimeSec;
    hasRecordedAny_ = true;
    return true;
}

std::optional<RecordedFrame> TelemetryRecorder::frameAt(std::size_t index) const
{
    if (index >= frames_.size())
    {
        return std::nullopt;
    }
    return frames_[index];
}

std::size_t TelemetryRecorder::frameCount() const
{
    return frames_.size();
}

void TelemetryRecorder::setRecordInterval(double intervalSec)
{
    if (std::isfinite(intervalSec) && intervalSec > 0.0)
    {
        recordIntervalSec_ = intervalSec;
    }
}

void TelemetryRecorder::clear()
{
    frames_.clear();
    lastRecordTimeSec_ = 0.0;
    hasRecordedAny_ = false;
}