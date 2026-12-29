#ifndef ORB_IBGPR_INVOCATION_DIAGNOSTICS_H
#define ORB_IBGPR_INVOCATION_DIAGNOSTICS_H
#include <cstdint>
#include <array>
#include <cstddef>
#include <string>
#include <vector>
#ifdef IBGPR_B29_TEST_HOOKS
#include <functional>
#endif
namespace ORB_SLAM2 {
class Frame;
struct PoseOptimizationResult;
namespace IBGPRPose {
struct Report;
// Opt-in value diagnostics only. Ordinals/clocks are process-local telemetry,
// NOT persistent Invocation/Factor identity, Map revision or a Journal.
class DiagnosticCallerScope {
public:
    explicit DiagnosticCallerScope(const char* literal) noexcept;
    ~DiagnosticCallerScope();
private:
    const char* previous_;
};
class DiagnosticPreparationScope {
public:
    DiagnosticPreparationScope() noexcept;
    ~DiagnosticPreparationScope() noexcept;
    DiagnosticPreparationScope(const DiagnosticPreparationScope&) = delete;
    DiagnosticPreparationScope& operator=(const DiagnosticPreparationScope&) = delete;
private:
    void* state_=nullptr;
    void* previous_=nullptr;
};
void DiagnosticPreparedSlot(const char* literal,std::size_t slot,std::uint64_t point) noexcept;
void DiagnosticProducerBoundary(const char* literal);
// Synchronous owned-value copies only; no Frame/MapPoint pointer or reference
// is retained. Opt-in paired diagnostics never choose an optimization result.
void DiagnosticPairedBaseValues(const Report&,const std::array<double,16>& pose,
                               const std::vector<bool>& outliers,int inliers,bool valid,
                               const std::array<double,16>& originalPose,
                               const std::array<double,16>& recoverySeed) noexcept;
void DiagnosticPairedPlusValues(const std::array<double,16>& pose,
                               const std::vector<bool>& outliers) noexcept;

#ifdef IBGPR_B29_TEST_HOOKS
void SetDiagnosticProducerHookForTests(const std::function<void(const char*)>&);
#endif
class InvocationDiagnosticScope {
public:
    InvocationDiagnosticScope(const Frame*, const PoseOptimizationResult&, const Report&) noexcept;
    ~InvocationDiagnosticScope() noexcept;
    InvocationDiagnosticScope(const InvocationDiagnosticScope&) = delete;
    InvocationDiagnosticScope& operator=(const InvocationDiagnosticScope&) = delete;
private:
    void* state_ = nullptr;
    void* previous_ = nullptr;
    const PoseOptimizationResult* result_;
    const Report* report_;
    bool active_ = false;
};
// Owned scalar profiling only; no object address, no admission authority.
void DiagnosticWindowProbe(const char* order,std::uint64_t slowA,std::uint64_t slowC,
                           std::uint64_t fastA,std::uint64_t fastC,std::uint64_t ns,
                           bool eligible,bool verified,bool matched) noexcept;
void DiagnosticStage(const char* literal) noexcept;
void DiagnosticCheckpoint(const char* literal, std::size_t slot, std::uint64_t point) noexcept;
void DiagnosticFailure(const char* literal, std::size_t slot, std::uint64_t expectedPoint=0,
                       std::uint64_t observedPoint=0) noexcept;
// Safe under object locks: fixed atomic ring, no allocation, no mutex, no I/O.
void DiagnosticPointMutation(std::uint64_t point, const char* literal,
                             std::uint64_t replacement=0) noexcept;
// Drain outside the System/Tracking operation; strings contain values only.
std::vector<std::string> TakeInvocationDiagnostics();
std::uint64_t InvocationDiagnosticLossCount() noexcept;
}}
#endif
