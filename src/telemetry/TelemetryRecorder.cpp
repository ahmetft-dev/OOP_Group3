#include "telemetry/TelemetryRecorder.h"

#include <algorithm>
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

void TelemetryRecorder::resumeRecording()
{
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

bool TelemetryRecorder::recordIfDue(
    const WorldSnapshot &snapshot,
    const std::optional<RecordedFormationContext> &formationContext)
{
    if (!recording_ || !std::isfinite(snapshot.simTimeSec))
    {
        return false;
    }

    constexpr double kTimeEpsilon = 1e-9;
    if (hasRecordedAny_ &&
        (snapshot.simTimeSec - lastRecordTimeSec_) < (recordIntervalSec_ - kTimeEpsilon))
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
    frame.obstacles = snapshot.obstacles;
    frame.selectedFormation = snapshot.formation;

    if (formationContext.has_value())
    {
        frame.formation = *formationContext;
        frame.formation.hasContext = true;
        frame.selectedFormation = formationContext->selectedFormation;
    }
    else
    {
        frame.formation.selectedFormation = snapshot.formation;
        frame.formation.appliedFormation = FormationType::None;
        frame.formation.activeMemberIds.clear();
        frame.formation.reason.clear();
        frame.formation.hasContext = false;
    }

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

std::optional<RecordedFrame> TelemetryRecorder::latestFrame() const
{
    if (frames_.empty())
    {
        return std::nullopt;
    }
    return frames_.back();
}

std::vector<RecordedFrame> TelemetryRecorder::framesUpTo(std::size_t inclusiveIndex) const
{
    if (frames_.empty())
    {
        return {};
    }
    const std::size_t endIndex = std::min(inclusiveIndex, frames_.size() - 1);
    return std::vector<RecordedFrame>(frames_.begin(),
                                      frames_.begin() + static_cast<std::ptrdiff_t>(endIndex + 1));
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