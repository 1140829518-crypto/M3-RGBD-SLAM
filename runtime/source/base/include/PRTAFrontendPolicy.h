#ifndef ORB_SLAM2_PRTA_FRONTEND_POLICY_H
#define ORB_SLAM2_PRTA_FRONTEND_POLICY_H
#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>
#include <unordered_map>
#include <unordered_set>

namespace ORB_SLAM2 { namespace PRTA {
// Match-order adaptation only. No ownership, addresses, threshold or weight changes.
enum class Mode { Off, Shadow, On };
Mode ReadMode() noexcept;
const char* Name(Mode mode) noexcept;
bool TraceEnabled() noexcept;
struct HistoryValue {
    std::uint64_t pointId=0, lastFrame=0;
    std::uint32_t observations=0;
    float probability=0, uncertainty=0, persistence=0;
    bool recorded=false;
};
struct Record {
    std::uint64_t frameId=0, inputOrder=0, proposedOrder=0, appliedOrder=0;
    std::uint64_t earliestHistory=0, latestHistory=0, policyNanoseconds=0;
    std::size_t inputCount=0, knownCount=0, proposedMoved=0, appliedMoved=0;
    int nativeMatches=0;
    Mode mode=Mode::Off;
    bool planValid=false, failed=false;
};
class Plan {
public:
    // All allocations and permutation checks finish before the first noexcept swap.
    // Only function-local, Map-borrow-pinned pointer vectors may be permuted.
    template<class T> bool Apply(std::vector<T*>& values) const noexcept {
        if(values.size()!=size_) return false;
        for(const auto& p:swaps_) std::swap(values[p.first],values[p.second]);
        return true;
    }
    const std::vector<std::size_t>& Order() const noexcept { return order_; }
private:
    std::size_t size_=0;
    std::vector<std::size_t> order_;
    std::vector<std::pair<std::size_t,std::size_t>> swaps_;
    friend Plan Prepare(const std::vector<HistoryValue>&,std::uint64_t,Record&);
};
// Unknown/equal-frame/future/invalid history keeps its exact original position.
Plan Prepare(const std::vector<HistoryValue>& values,std::uint64_t frame,Record& record);
// Optional completed value-only diagnostics; drained by caller after Tracking returns.
void Complete(const Record& record) noexcept;
std::vector<Record> TakeRecords();
std::uint64_t LostRecords() noexcept;

// QUALITY_TIE_V2 never reorders inputs. Call-local, value-only native match context.
enum class MatchPolicy { HistoryOrderV1, QualityTieV2, QualityDominanceV3, Invalid };
MatchPolicy ReadMatchPolicy() noexcept;
struct MatchHistory { std::uint64_t id=0, frame=0; float reliability=0; bool known=false; };
struct NativeClaim {
    bool valid=false;
    std::size_t source=0;
    int distance=256;
    double projection=0, right=0;
};
struct MatchCompetition {
    std::size_t slot=0, challenger=0, incumbent=0;
    std::uint64_t challengerId=0, incumbentId=0, challengerFrame=0, incumbentFrame=0;
    int distance=256, incumbentDistance=256;
    float reliability=0, incumbentReliability=0;
    double projection=0, incumbentProjection=0, right=0, incumbentRight=0;
    unsigned checks=0;
    bool proposed=false, replaced=false, ratioRejected=false;
};
struct MatchReport {
    std::uint64_t frame=0;
    Mode mode=Mode::Off;
    std::size_t input=0, known=0, occupied=0, preexisting=0, offers=0, eligible=0;
    std::size_t proposals=0, replacements=0, ratioRejected=0, dropped=0;
    int nativeMatches=0;
    bool failed=false;
    std::vector<MatchCompetition> competitions;
};
struct MatchAlternative { std::size_t source=0; bool eligible=false; };
// Bounded persistent-map refill. Metadata only; Map borrow/Tracking owner pin
// actual objects. This is not a Handle, Factor identity or physical owner.
struct SemanticDecision {
    bool dynamic=false, rejected=false;
    int classId=-1;
    float score=0, threshold=0;
    bool readOnlyBackground=false;
};
struct SupportReport {
    std::uint64_t frame=0, elapsedNanoseconds=0;
    Mode mode=Mode::Off;
    int threshold=0, before=0, after=0, temporary=0, zeroObservation=0, invalid=0;
    int projected=0, replayed=0, semanticMismatch=0, added=0, optimizations=0;
    int freshProjected=0, freshEvaluated=0, freshRejected=0, freshMatched=0, freshInliers=0;
    bool attempted=false, relocalization=false, relocated=false, accepted=false;
    const char* status="UNREACHED";
};
struct SupportContext {
    SupportReport report;
    std::unordered_map<std::uint64_t,SemanticDecision> decisions;
    std::unordered_set<std::uint64_t> visible;
    bool visibilityComplete=true;
    bool visibilityReplay=false; // only the one additional SearchLocalPoints pass
};
Mode ReadSupportMode() noexcept;
bool SupportCoordinationConfigured() noexcept;
// Explicit experimental, default OFF. Does not modify any temporal evidence.
bool BackgroundCoverageEnabled() noexcept;
// One independent native relocalization before LOST, explicit default OFF.
bool UpstreamRelocalizationEnabled() noexcept;
void RecordSupportVisibility(std::uint64_t id) noexcept;
// Preserve native first-pass credit; additional read-only replay reuses it.
bool ShouldIncrementSupportVisibility(std::uint64_t id) noexcept;
class SupportScope {
public:
    explicit SupportScope(SupportContext* context) noexcept;
    ~SupportScope();
    SupportScope(const SupportScope&)=delete;
    SupportScope& operator=(const SupportScope&)=delete;
private: SupportContext* previous_;
};
SupportContext* CurrentSupport() noexcept;
class SemanticReadOnlyScope {
public:
    SemanticReadOnlyScope() noexcept;
    ~SemanticReadOnlyScope();
    SemanticReadOnlyScope(const SemanticReadOnlyScope&)=delete;
    SemanticReadOnlyScope& operator=(const SemanticReadOnlyScope&)=delete;
private: bool previous_;
};
bool SemanticReadOnly() noexcept;
void CompleteSupport(const SupportReport&) noexcept;
std::vector<SupportReport> TakeSupportRecords();
struct MatchContext {
    std::vector<MatchHistory> history;
    std::vector<NativeClaim> claims;
    std::vector<MatchAlternative> alternatives;
    MatchReport report;
    bool detail=false;
    bool qualityEnabled=true, semanticReplay=false;
    bool allowBetterDescriptor=false; // explicit QUALITY_DOMINANCE_V3; V2 stays exact-tie
    std::vector<bool> replaySlots;
    SupportContext* support=nullptr;
    bool Offer(std::size_t source,std::size_t slot,int distance,double projection,
               double right,bool nativeStereo) noexcept;
    bool Allowed(std::size_t source,std::size_t slot) const noexcept;
    void Claim(std::size_t slot,std::size_t source,int distance,double projection,double right) noexcept;
    void Select(std::size_t source,std::size_t slot,bool ratioPass) noexcept;
};
MatchContext PrepareMatch(const std::vector<HistoryValue>& values,std::uint64_t frame,
                          Mode mode,std::size_t slots,Record& record);
// Pure historical short circuit. Unmeasured event values use distance/projection=-1.
bool IsHistoryContender(const MatchContext& context,std::size_t source,std::size_t slot) noexcept;
void NoteHistoryBlocked(MatchContext& context,std::size_t source,std::size_t slot) noexcept;
void CompleteMatch(MatchReport&& report) noexcept;
std::vector<MatchReport> TakeMatchRecords();
// Optional bounded value-only diagnostics. Never owns or exports object addresses.
struct MatchFeatureDiagnostic {
    std::size_t slot=0;
    const char* reason="UNSEEN";
    int distance=-1;
    float rightError=0, rightLimit=0;
};
struct MatchDiagnosticRow {
    std::uint64_t frame=0, call=0, point=0, keyframe=0;
    std::size_t source=0;
    const char* phase="UNSET";
    const char* reason="UNREACHED";
    bool identityKnown=false;
    int chosen=-1, best=256, second=256, bestLevel=-1, secondLevel=-1;
    int featureCount=0, protectedSlots=0, occupied=0, stereoRejected=0, evaluated=0;
    int sharedNodes=0, sharedFeatures=0, inputFeatures=0, nonNullSources=0;
    int wordFeatures=0, frameWordFeatures=0, hammingLimit=0;
    float ratio=0;
    int matchedBefore=0, matchedAfter=0;
    int persistent=0, temporary=0, zeroObservation=0, invalid=0;
    float radius=0, projectionX=0, projectionY=0;
    float cameraDepth=0;
    bool freshBackground=false;
    std::vector<MatchFeatureDiagnostic> features;
    void Feature(std::size_t,const char*,int=-1,float=0,float=0) noexcept;
};
bool MatchDiagnosticsEnabled(std::uint64_t frame,bool force=false) noexcept;
std::uint64_t NextMatchDiagnosticCall() noexcept;
class MatchDiagnosticScope {
public:
    MatchDiagnosticScope(bool active,const char* phase,std::uint64_t frame,
                         std::uint64_t call,std::size_t source=0) noexcept;
    ~MatchDiagnosticScope();
    MatchDiagnosticScope(const MatchDiagnosticScope&)=delete;
    MatchDiagnosticScope& operator=(const MatchDiagnosticScope&)=delete;
    MatchDiagnosticRow row;
private: bool active_;
};
std::vector<MatchDiagnosticRow> TakeMatchDiagnostics();
} }
#endif
