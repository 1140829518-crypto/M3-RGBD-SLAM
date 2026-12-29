#ifndef ORB_SLAM2_IBGPR_CANDIDATE_EVIDENCE_H
#define ORB_SLAM2_IBGPR_CANDIDATE_EVIDENCE_H
#include <cstdint>
#include <memory>
#include <string>
#include <vector>
namespace ORB_SLAM2 {
class Frame;struct PoseOptimizationResult;
namespace IBGPRPose {class ResidualProvenance;struct Report;
namespace Evidence {
// Instrumentation only: no candidate admission, solver or ownership authority.
// Source identifiers are caller-supplied values; an external manifest verifier
// must check the files. They are not Factor IDs or a fabricated Map revision.
struct InputMetadata {
    std::string runId,sequenceId,rgbPath,depthPath,rgbSha256,depthSha256,settingsSha256;
    std::string sourceKind="UNVERIFIED_CALLER_METADATA";
    double rgbTimestamp=0,depthTimestamp=0;
    bool timestampsAvailable=false;
    bool rgbd=false;
};
class InputScope {
public:
    explicit InputScope(const InputMetadata&);
    ~InputScope();
    InputScope(const InputScope&)=delete;InputScope& operator=(const InputScope&)=delete;
private:struct Impl;std::unique_ptr<Impl> impl_;
};
// Constructed by real Tracking while its existing MapUpdate lock is held.
// No object address survives the scope; only accepted value banks are retained.
class TrackingFrameScope {
public:
    TrackingFrameScope(const void* owner,Frame&,bool rgbd) noexcept;
    ~TrackingFrameScope() noexcept;
    void Complete(bool accepted) noexcept;
    TrackingFrameScope(const TrackingFrameScope&)=delete;
    TrackingFrameScope& operator=(const TrackingFrameScope&)=delete;
private:struct Impl;std::unique_ptr<Impl> impl_;
};
void PreviousFrameRebased(const Frame&) noexcept;
void ResetHistory() noexcept;
class PoseScope {
public:
    PoseScope(Frame*,const PoseOptimizationResult&,const Report&) noexcept;
    ~PoseScope() noexcept;
    PoseScope(const PoseScope&)=delete;PoseScope& operator=(const PoseScope&)=delete;
private:struct Impl;std::unique_ptr<Impl> impl_;
};
void CaptureOriginalCandidates(Frame&,const ResidualProvenance&) noexcept;
struct Statistics {
    std::uint64_t invocations=0,frames=0,candidates=0,lostRecords=0;
    std::uint64_t snapshotNs=0,finalCheckNs=0,serializationNs=0;
};
std::vector<std::string> TakeRecords(); // call outside core locks; owned values
Statistics GetStatistics() noexcept;
}}
}
#endif
