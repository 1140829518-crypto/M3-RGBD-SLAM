#ifndef ORB_SLAM2_IBGPR_POSE_BACKEND_H
#define ORB_SLAM2_IBGPR_POSE_BACKEND_H

#include <array>
#include <cstdint>
#include <string>
#include <vector>
#ifdef IBGPR_B29_TEST_HOOKS
#include <functional>
namespace g2o { class VertexSE3Expmap; }
#endif

namespace ORB_SLAM2 {
class Frame;
namespace IBGPRPose {

// Invocation-local observation identity, NOT a durable Factor/Run identifier.
struct Observation {
    std::uint64_t frame = 0, point = 0;
    std::size_t feature = 0;
    bool stereo = false;
    bool operator<(const Observation& b) const;
};
struct FactorTrace {
    Observation observation;
    bool candidate = false, geometry = false, selected = false;
    bool positiveDepth = false, finiteResidual = false, residualAccepted = false;
    double originalInformation = 0, originalInformationScale = 0;
    double chi2 = 0, rho1 = 0, octaveInformation = 0;
    double gainAtAcceptance = 0, totalGainAtAcceptance = 0;
    double nativeIncrementDifference = 0;
    unsigned nativeForms = 0, solveErrors = 0, solveJacobians = 0;
    bool originalClassified = false;
    int originalLevel = -1;
    unsigned originalRound = 0;
    float originalChi2 = 0;
    std::array<double,36> information{};
    std::array<double,9> measurementInformation{}; // actual Omega, row-major stride 3
};
struct RoundTrace {
    std::uint64_t candidateGeometryNs=0,candidateInformationNs=0,candidateGreedyNs=0;
    unsigned round = 0, base = 0, eligible = 0, recovered = 0, active = 0;
    int actualIterations = 0;
    double gain = 0, baseLogDet = 0, finalLogDet = 0;
    double nativeGain = 0, nativeLogDet = 0, nativeAssemblyDifference = 0;
    double rawAsymmetry = 0;
    std::array<double,36> baseInformation{}, finalInformation{};
    std::array<double,36> nativeActiveInformation{};
    std::array<double,16> poseBefore{}, poseAfter{};
    std::vector<FactorTrace> factors;
};
struct OriginalTrace {
    Observation observation;
    int level = -1;
    unsigned round = 0;
    float chi2 = 0;
    double originalInformation = 0, octaveInformation = 0;
};
// Non-durable per-thread diagnostics. No correlation, Journal or binding claim.
// Profiling and explicitly labelled experimental ablations, not Factor identity.
enum class ProfilePhase : std::size_t { Gather, Geometry, Information, Selection, NativeCheck, Solve, Classification, Commit, Count };
struct CounterfactualArm {
    std::string status="NOT_RUN";
    bool solved=false;
    int inliers=0;
    unsigned optimizes=0, commits=0, constructed=0, destroyed=0;
    std::uint64_t durationNs=0;
    std::array<std::uint64_t,static_cast<std::size_t>(ProfilePhase::Count)> phaseNs{};
    std::array<double,16> pose{};
    std::vector<bool> outliers;
    std::vector<RoundTrace> rounds;
};
struct DiagnosticObservation {
    Observation identity;
    int level=-1, pointObservations=-1, descriptorHamming=-1;
    double originalChi2=0, octaveInformation=0, originalInformation=0;
    double dynamicProbability=0, uncertainty=0, persistence=0;
    std::uint64_t lastObservationFrame=0, beliefObservationCount=0;
    bool metadataCaptured=false;
    std::array<double,3> world{}, measurement{};
    std::array<double,5> camera{};
    std::array<double,16> originalPose{};
};
struct CandidateDiagnostic {
    DiagnosticObservation current, previous;
    bool hasPreviousFrame=false;
};
struct ThreeArmAudit {
    double budgetNats=0;
    bool baseReused=false;
    bool requested=false, valid=false, isolated=false, sameBase=false, sameFirstLinearization=false;
    bool emptySExact=false;
    std::string status="DISABLED";
    std::uint64_t durationNs=0;
    std::array<double,16> invocationInput{}, recoverySeed{}, originalPose{};
    CounterfactualArm base, plus;
};
// Diagnostic-only payload. Never read by selection, budget or publication.
struct AbortRoundDiagnostic {
    bool enabled=false, present=false, captureFailed=false;
    bool active=false, valid=false, positiveDepth=false;
    Observation failed;
    double originalChi2=0, currentChi2=0, threshold=0;
    std::size_t finalChecksCompleted=0;
    std::array<double,16> pose{};
    RoundTrace trace;
};
struct Report {
    AbortRoundDiagnostic abortRound;

    std::uint64_t originalNs=0;
    ThreeArmAudit threeArm;
    std::vector<ThreeArmAudit> budgetAudits;
    std::vector<CandidateDiagnostic> candidateDiagnostics;
    std::string experimentArm="ORIGINAL";
    std::string basePolicy="NOT_APPLIED"; // versioned ON policy, not durable identity
    bool profileEnabled=false, fastQuadraticCallbacks=true;
    std::array<std::uint64_t,static_cast<std::size_t>(ProfilePhase::Count)> phaseNs{};
    std::uint64_t backendNs=0, fullQuadraticCallbacks=0, fastQuadraticCalls=0;
    bool pairedRequested=false, pairedCompleted=false, pairedNoCommit=true;
    bool pairedEmptySIdentical=false;
    std::string pairedStatus="DISABLED";
    std::array<double,16> pairedBasePose{}, pairedFullPose{}, pairedInitialPose{};
    int pairedBaseInliers=0, pairedFullInliers=0;
    unsigned pairedBaseOptimizes=0, pairedBaseCommits=0, pairedObservationCount=0;
    unsigned pairedBaseConstructed=0, pairedBaseDestroyed=0;
    bool requested = false, completed = false, baselineFallback = false;
    double budgetNats = 0;
    unsigned invalid = 0, duplicates = 0, hardRejected = 0;
    unsigned nativeFactorsConstructed = 0, nativeFactorsDestroyed = 0;
    unsigned baselineCalls = 0, originalOptimizeCalls = 0;
    unsigned runCalls = 0, onOptimizeCalls = 0, onFrameCommits = 0;
    unsigned associationRejected = 0, originalLevel0 = 0, originalLevel1 = 0;
    std::string status = "OFF";
    std::vector<RoundTrace> rounds;
    std::vector<OriginalTrace> originalClassification;
};
Report LastReport();
// Exact ON + explicit finite B>0; no default or automatic budget.
bool RecoveryAdmissionConfigured();
int Dispatch(Frame* frame); // called by the production PoseOptimization entry
// Compatibility entry has no provenance: always rejects, never constructs a graph.
bool Run(Frame* frame, double budgetNats, Report& report, int& inliers);
#ifdef IBGPR_B29_TEST_HOOKS
void SetStageHook(const std::function<void(const char*)>& hook);
void SetPoseStageHook(const std::function<void(unsigned,g2o::VertexSE3Expmap&)>& hook);
#endif
} // namespace IBGPRPose
} // namespace ORB_SLAM2
#endif
