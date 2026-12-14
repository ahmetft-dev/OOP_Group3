#ifndef TELEMETRY_RECORDER_H
#define TELEMETRY_RECORDER_H

#include "core/Types.h"
#include "telemetry/RecordedFrame.h"

#include <cstddef>
#include <optional>
#include <vector>

class TelemetryRecorder
{
public:
    explicit TelemetryRecorder(double recordIntervalSec = 0.25,
                               std::size_t maxFrames = 3600);

    void startRecording();
    void stopRecording();
    bool isRecording() const;

    bool recordIfDue(const WorldSnapshot &snapshot);

    std::optional<RecordedFrame> frameAt(std::size_t index) const;
    std::size_t frameCount() const;
    void setRecordInterval(double intervalSec);
    void clear();

private:
    std::vector<RecordedFrame> frames_;
    double recordIntervalSec_;
    double lastRecordTimeSec_ = 0.0;
    std::size_t maxFrames_;
    bool recording_ = false;
    bool hasRecordedAny_ = false;
};

#endif