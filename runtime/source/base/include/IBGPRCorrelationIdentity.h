/**
 * B1 correlation identity core for IB-GPR audit transactions.
 *
 * This file deliberately contains no Journal codec, persistence, ticket,
 * optimizer, or Map-terminal behavior.  Those capabilities belong to later
 * R2.3.12-B stages and are not authorized by the B1 implementation scope.
 */
#ifndef IBGPR_CORRELATION_IDENTITY_H
#define IBGPR_CORRELATION_IDENTITY_H

#include <array>
#include <cstddef>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <string>

namespace ORB_SLAM2
{
namespace IBGPR
{

enum class IdentityError
{
    NONE = 0,
    INVALID_ARGUMENT,
    RANDOM_SOURCE_FAILURE,
    INVALID_UUID,
    INVALID_BUILD_SHA256,
    EMPTY_RUN_ID,
    EMPTY_SEQUENCE_ID,
    EMPTY_MAP_IDENTITY,
    INVALID_UTF8,
    EMBEDDED_NUL,
    UNICODE_NORMALIZATION_POLICY_OPEN,
    INVALID_SNAPSHOT_SHA256,
    INVALID_PAYLOAD_SHA256,
    IDENTITY_PAYLOAD_CONFLICT
};

const char* IdentityErrorName(IdentityError error);

struct IdentityNamespaceV1
{
    std::string build_sha256;
    std::string run_id;
    std::string sequence_id;
    std::string map_identity;
    std::uint64_t map_epoch;
    std::uint64_t worker_generation;

    IdentityNamespaceV1();
};

class RandomByteSource
{
public:
    virtual ~RandomByteSource() {}
    virtual bool Fill(std::uint8_t* destination, std::size_t size) = 0;
};

/** OS CSPRNG source.  Failure is returned to the caller; there is no fallback. */
class OsCsprngRandomByteSource : public RandomByteSource
{
public:
    virtual bool Fill(std::uint8_t* destination, std::size_t size);
};

class CorrelationIdentityV1
{
public:
    static const std::uint32_t kFormatVersion = 1U;

    static bool Create(const IdentityNamespaceV1& identity_namespace,
                       RandomByteSource& random_source,
                       std::shared_ptr<const CorrelationIdentityV1>* result,
                       IdentityError* error);

    /** Import path for recovery/tests.  It validates UUID version and variant. */
    static bool FromUuidBytes(
        const IdentityNamespaceV1& identity_namespace,
        const std::array<std::uint8_t, 16>& invocation_uuid,
        std::shared_ptr<const CorrelationIdentityV1>* result,
        IdentityError* error);

    std::uint32_t format_version() const;
    const std::array<std::uint8_t, 16>& invocation_uuid() const;
    const IdentityNamespaceV1& identity_namespace() const;
    std::string UuidText() const;

    bool SameIdentity(const CorrelationIdentityV1& other) const;

private:
    CorrelationIdentityV1(
        const IdentityNamespaceV1& identity_namespace,
        const std::array<std::uint8_t, 16>& invocation_uuid);

    const std::uint32_t format_version_;
    const std::array<std::uint8_t, 16> invocation_uuid_;
    const IdentityNamespaceV1 identity_namespace_;
};

/** Immutable context copied/shared between the future main and sidecar paths. */
class InvocationContextV1
{
public:
    static bool Create(
        const std::shared_ptr<const CorrelationIdentityV1>& correlation,
        std::shared_ptr<const InvocationContextV1>* result,
        IdentityError* error);

    const std::shared_ptr<const CorrelationIdentityV1>& correlation() const;

private:
    explicit InvocationContextV1(
        const std::shared_ptr<const CorrelationIdentityV1>& correlation);

    const std::shared_ptr<const CorrelationIdentityV1> correlation_;
};

/** Snapshot data is a later binding and never mutates the correlation value. */
class SnapshotBindingV1
{
public:
    static bool Create(
        const std::shared_ptr<const InvocationContextV1>& context,
        std::uint64_t map_revision,
        const std::string& snapshot_sha256,
        std::uint64_t loop_keyframe_id,
        std::shared_ptr<const SnapshotBindingV1>* result,
        IdentityError* error);

    const std::shared_ptr<const InvocationContextV1>& context() const;
    std::uint64_t map_revision() const;
    const std::string& snapshot_sha256() const;
    std::uint64_t loop_keyframe_id() const;

private:
    SnapshotBindingV1(
        const std::shared_ptr<const InvocationContextV1>& context,
        std::uint64_t map_revision,
        const std::string& snapshot_sha256,
        std::uint64_t loop_keyframe_id);

    const std::shared_ptr<const InvocationContextV1> context_;
    const std::uint64_t map_revision_;
    const std::string snapshot_sha256_;
    const std::uint64_t loop_keyframe_id_;
};

enum class IdentityAdmissionStatus
{
    INSERTED = 0,
    IDEMPOTENT,
    IDENTITY_PAYLOAD_CONFLICT,
    INVALID_INPUT
};

/**
 * In-memory B1 contract checker only.  It is not a Journal admission index and
 * supplies no durability semantics.
 */
class IdentityPayloadIndex
{
public:
    IdentityAdmissionStatus Admit(
        const CorrelationIdentityV1& identity,
        const std::string& canonical_payload_sha256,
        IdentityError* error);

    std::size_t size() const;

private:
    struct IdentityKey
    {
        std::array<std::uint8_t, 16> uuid;
        std::string build_sha256;
        std::string run_id;
        std::string sequence_id;
        std::string map_identity;
        std::uint64_t map_epoch;
        std::uint64_t worker_generation;

        bool operator<(const IdentityKey& other) const;
    };

    static IdentityKey MakeKey(const CorrelationIdentityV1& identity);

    mutable std::mutex mutex_;
    std::map<IdentityKey, std::string> payload_by_identity_;
};

}  // namespace IBGPR
}  // namespace ORB_SLAM2

#endif  // IBGPR_CORRELATION_IDENTITY_H
