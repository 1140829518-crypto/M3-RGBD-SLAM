#ifndef ORB_SLAM2_ASSOCIATION_FORENSICS_H
#define ORB_SLAM2_ASSOCIATION_FORENSICS_H

#include <cstddef>
#include <cstdint>
#include <array>
#include <vector>

// Passive, value-only diagnostics. Numeric object IDs are local aliases, not
// unique lifetime identities. Consumers must treat unlinked records as partial.
namespace ORB_SLAM2 { namespace AssociationForensics {

enum class Kind : uint8_t {
    MapPointBorn, MapPointDestroyed, KeyFrameBorn, MapPointPublished,
    KeyFramePublished, TrackingOptimization, ProjectionMatch, ResetBoundary,
    MapPointObservationAdded, MapPointObservationErased, MapPointReplaced,
    MapPointBad, MapPointDescriptorUpdated, KeyFrameBad,
    KeyFrameAssociationWritten, KeyFrameAssociationErased,
    KeyFrameDatabaseAdded, KeyFrameDatabaseErased, KeyFrameDatabaseCleared,
    LocalMappingStage, LoopClosingStage, KeyFrameDestroyed, MatchCandidate,
    FrameBorn, FrameDestroyed
};

struct Event {
    uint64_t sequence = 0;
    Kind kind = Kind::ResetBoundary;
    uint64_t subject_id = 0;
    uint64_t related_id = 0;
    int64_t value_a = 0;
    int64_t value_b = 0;
    uint64_t subject_instance = 0;
    uint64_t related_instance = 0;
    uint64_t thread_token = 0;
    uint64_t reset_epoch = 0;
    uint32_t source_site = 0;
    // No pointer or inferred Map revision is stored.
};

struct Summary {
    uint64_t accepted = 0;
    uint64_t overflow = 0;
    uint64_t capacity = 0;
    bool closed = true;
};

// B47: fixed-size, value-only observation of a production local-projection
// candidate. A zero instance token or missing descriptor marks the input
// partial. This record does not grant access to the underlying MapPoint.
struct CandidateInput {
    // B49 source rows include exits before any slot exists. A source row is
    // not an accepted feature candidate and cannot be counted as one.
    bool source_row = false;
    std::array<char,64> source_reason{};
    uint64_t source_feature_count = 0;
    uint64_t call = 0;
    uint64_t frame_id = 0;
    uint64_t frame_instance = 0;
    uint64_t point_id = 0;
    uint64_t point_instance = 0;
    uint64_t event_sequence = 0;
    uint64_t source_order = 0;
    uint64_t candidate_order = 0;
    uint64_t slot = 0;
    std::array<uint8_t,32> map_descriptor{};
    std::array<uint8_t,32> frame_descriptor{};
    bool descriptors_valid = false;
    bool slot_occupied = false;
    bool claimed_before = false;
    bool stereo_pass = false;
    bool native_selected = false;
    bool alternative_eligible = false;
    bool proposed = false;
    bool wrote = false;
    int descriptor_distance = -1;
    int best_distance = -1;
    int second_distance = -1;
    int best_level = -1;
    int second_level = -1;
    int semantic_class = -1;
    int reason = 0; // branch code, never inferred after the call
    float ratio = 0;
    float projection_x = 0;
    float projection_y = 0;
    float projection_error_squared = 0;
    float right_coordinate = 0;
    float right_error = 0;
    float right_limit = 0;
    float depth = 0;
    bool depth_valid = false;
    bool semantic_rejected = false;
    bool ratio_pass = false;
    // B48: production-time PRTA and incumbent value read set. Zero instance
    // tokens remain unknown; none of these values grants object access.
    uint64_t reset_epoch = 0;
    uint64_t incumbent_point_id = 0;
    uint64_t incumbent_instance = 0;
    uint64_t slot_occupant_instance = 0;
    uint64_t claim_source = 0;
    uint64_t history_last_frame = 0;
    uint64_t incumbent_last_frame = 0;
    float history_reliability = 0;
    float incumbent_reliability = 0;
    float semantic_score = 0;
    float semantic_threshold = 0;
    double incumbent_projection = 0;
    double incumbent_right = 0;
    int policy_mode = 0;
    int policy_version = 0;
    int incumbent_distance = 256;
    bool history_known = false;
    bool incumbent_known = false;
    bool claim_valid = false;
    bool claim_valid_after_check = false;
    bool quality_enabled = false;
    bool allow_better_descriptor = false;
    bool semantic_dynamic = false;
    bool offer_called = false;
};

struct CandidateSummary {
    uint64_t accepted = 0;
    uint64_t overflow = 0;
    uint64_t capacity = 0;
    bool closed = true;
};

// Start once, before creating System. Stop only after System::Shutdown and
// producer thread joins. No collector-owned SLAM objects or background thread.
// run_id must come from an already registered Run; this API does not create it.
bool Start(uint64_t capacity, const char* run_id) noexcept;
// Call exactly once after Start and before any System worker starts.
bool StartCandidates(uint64_t capacity) noexcept;
bool Enabled() noexcept;
void TryEmit(Event event) noexcept;
uint64_t TryEmitIndexed(Event event) noexcept;
uint64_t NextMatchCall() noexcept;
uint64_t CurrentResetEpoch() noexcept;
void TryCaptureCandidate(CandidateInput input) noexcept;
void MarkCandidateIncomplete() noexcept;
CandidateSummary GetCandidateSummary() noexcept;
std::vector<CandidateInput> CopyClosedCandidates();
bool WriteClosedCandidatesCsv(const char* path) noexcept;
// The registry uses addresses only as short-lived lookup keys inside an
// object's actual constructor/destructor or an existing live-object write.
// Exported identities are monotonically allocated run-scoped tokens.
uint64_t RegisterObject(const void* object) noexcept;
uint64_t InstanceOf(const void* object) noexcept;
uint64_t ForgetObject(const void* object) noexcept;
uint64_t AdvanceResetEpoch() noexcept;
// A false timeout result leaves the buffer owned and admission permanently closed.
bool Stop(uint64_t timeout_ms) noexcept;
Summary GetSummary() noexcept;
// Only valid after successful Stop; no core lock or SLAM object is accessed.
std::vector<Event> CopyClosed();
// Caller supplies a fresh path after Stop and after producer thread joins.
// Never call from a SLAM critical section.
bool WriteClosedCsv(const char* path) noexcept;
// Free the value buffer only after successful Stop and final export.
void ReleaseClosed() noexcept;
#ifdef B44_CAPTURE_TEST_HOOKS
void SetAfterAdmissionHook(void (*hook)()) noexcept;
#endif

}} // namespace ORB_SLAM2::AssociationForensics
#endif
