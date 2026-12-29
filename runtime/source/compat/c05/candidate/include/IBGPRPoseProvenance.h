#ifndef ORB_SLAM2_IBGPR_POSE_PROVENANCE_H
#define ORB_SLAM2_IBGPR_POSE_PROVENANCE_H
#include "IBGPRPoseBackend.h"
#include "Thirdparty/g2o/g2o/types/types_six_dof_expmap.h"

namespace ORB_SLAM2 {
class MapPoint;
namespace IBGPRPose {
class OriginalPoseBridge;
struct ClassifiedObservation {
    Observation identity;
    const MapPoint* association=nullptr; // synchronous identity comparison only
    bool bound=false, classified=false;
    int level=-1;
    unsigned classificationRound=0;
    float classificationChi2=0, octaveInformation=0;
    double originalInformation=0, fx=0, fy=0, cx=0, cy=0, bf=0;
    std::array<double,9> originalInformationMatrix{}; // stride 3; mono uses top-left 2x2
    std::array<double,3> world{}, measurement{};
};
// No public constructor/copy/mutator: only the real original implementation
// can issue a credential. It is never stored in a Frame or persisted.
class ResidualProvenance {
    friend class OriginalPoseBridge;
    ResidualProvenance()=default;
    ResidualProvenance(const ResidualProvenance&)=delete;
    ResidualProvenance& operator=(const ResidualProvenance&)=delete;
    const Frame* frame_=nullptr;
    std::uint64_t frameId_=0;
    g2o::SE3Quat pose_;
    std::array<float,16> inputPose_{};
    std::vector<ClassifiedObservation> observations_;
public:
    const Frame* FrameAddress() const { return frame_; }
    std::uint64_t FrameId() const { return frameId_; }
    const g2o::SE3Quat& Pose() const { return pose_; }
    const std::array<float,16>& InputPose() const { return inputPose_; }
    const std::vector<ClassifiedObservation>& Observations() const { return observations_; }
};
bool ValidateOriginalInput(Frame* frame, Report& report);
void OriginalClassificationReady();
bool Run(Frame* frame, double budgetNats, Report& report, int& inliers,
         const ResidualProvenance& provenance);
}}
#endif
