#include "IBGPRCorrelationIdentity.h"

#include <algorithm>
#include <cerrno>
#include <iomanip>
#include <sstream>
#include <tuple>

#if defined(__linux__)
#include <sys/random.h>
#endif

namespace ORB_SLAM2
{
namespace IBGPR
{
namespace
{

void SetError(IdentityError value, IdentityError* error)
{
    if(error)
        *error = value;
}

bool IsLowerHexSha256(const std::string& value)
{
    if(value.size() != 64U)
        return false;
    for(std::size_t i = 0; i < value.size(); ++i)
    {
        const char c = value[i];
        if(!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f')))
            return false;
    }
    return true;
}

IdentityError ValidateUtf8Field(const std::string& value)
{
    bool has_non_ascii = false;
    for(std::size_t i = 0; i < value.size();)
    {
        const unsigned char c = static_cast<unsigned char>(value[i]);
        if(c == 0U)
            return IdentityError::EMBEDDED_NUL;
        if(c < 0x80U)
        {
            ++i;
            continue;
        }

        has_non_ascii = true;
        std::uint32_t codepoint = 0U;
        std::size_t continuation = 0U;
        std::uint32_t minimum = 0U;
        if((c & 0xe0U) == 0xc0U)
        {
            codepoint = c & 0x1fU;
            continuation = 1U;
            minimum = 0x80U;
        }
        else if((c & 0xf0U) == 0xe0U)
        {
            codepoint = c & 0x0fU;
            continuation = 2U;
            minimum = 0x800U;
        }
        else if((c & 0xf8U) == 0xf0U)
        {
            codepoint = c & 0x07U;
            continuation = 3U;
            minimum = 0x10000U;
        }
        else
        {
            return IdentityError::INVALID_UTF8;
        }

        if(i + continuation >= value.size())
            return IdentityError::INVALID_UTF8;
        for(std::size_t j = 1U; j <= continuation; ++j)
        {
            const unsigned char next =
                static_cast<unsigned char>(value[i + j]);
            if((next & 0xc0U) != 0x80U)
                return IdentityError::INVALID_UTF8;
            codepoint = (codepoint << 6U) | (next & 0x3fU);
        }
        if(codepoint < minimum || codepoint > 0x10ffffU ||
           (codepoint >= 0xd800U && codepoint <= 0xdfffU))
            return IdentityError::INVALID_UTF8;
        i += continuation + 1U;
    }

    // MM-OPEN-014 did not freeze NFC/NFD/other normalization.  Refuse the
    // ambiguous case instead of silently selecting a policy in B1.
    return has_non_ascii ? IdentityError::UNICODE_NORMALIZATION_POLICY_OPEN
                         : IdentityError::NONE;
}

IdentityError ValidateNamespace(const IdentityNamespaceV1& value)
{
    if(!IsLowerHexSha256(value.build_sha256))
        return IdentityError::INVALID_BUILD_SHA256;
    if(value.run_id.empty())
        return IdentityError::EMPTY_RUN_ID;
    if(value.sequence_id.empty())
        return IdentityError::EMPTY_SEQUENCE_ID;
    if(value.map_identity.empty())
        return IdentityError::EMPTY_MAP_IDENTITY;

    const std::string* fields[] = {
        &value.run_id, &value.sequence_id, &value.map_identity};
    for(std::size_t i = 0; i < 3U; ++i)
    {
        const IdentityError error = ValidateUtf8Field(*fields[i]);
        if(error != IdentityError::NONE)
            return error;
    }
    return IdentityError::NONE;
}

bool IsCanonicalUuidV4(const std::array<std::uint8_t, 16>& uuid)
{
    bool any_nonzero = false;
    for(std::size_t i = 0; i < uuid.size(); ++i)
        any_nonzero = any_nonzero || uuid[i] != 0U;
    return any_nonzero && (uuid[6] & 0xf0U) == 0x40U &&
           (uuid[8] & 0xc0U) == 0x80U;
}

}  // namespace

const char* IdentityErrorName(IdentityError error)
{
    switch(error)
    {
        case IdentityError::NONE: return "NONE";
        case IdentityError::INVALID_ARGUMENT: return "INVALID_ARGUMENT";
        case IdentityError::RANDOM_SOURCE_FAILURE: return "RANDOM_SOURCE_FAILURE";
        case IdentityError::INVALID_UUID: return "INVALID_UUID";
        case IdentityError::INVALID_BUILD_SHA256: return "INVALID_BUILD_SHA256";
        case IdentityError::EMPTY_RUN_ID: return "EMPTY_RUN_ID";
        case IdentityError::EMPTY_SEQUENCE_ID: return "EMPTY_SEQUENCE_ID";
        case IdentityError::EMPTY_MAP_IDENTITY: return "EMPTY_MAP_IDENTITY";
        case IdentityError::INVALID_UTF8: return "INVALID_UTF8";
        case IdentityError::EMBEDDED_NUL: return "EMBEDDED_NUL";
        case IdentityError::UNICODE_NORMALIZATION_POLICY_OPEN:
            return "UNICODE_NORMALIZATION_POLICY_OPEN";
        case IdentityError::INVALID_SNAPSHOT_SHA256:
            return "INVALID_SNAPSHOT_SHA256";
        case IdentityError::INVALID_PAYLOAD_SHA256:
            return "INVALID_PAYLOAD_SHA256";
        case IdentityError::IDENTITY_PAYLOAD_CONFLICT:
            return "IDENTITY_PAYLOAD_CONFLICT";
    }
    return "UNKNOWN_IDENTITY_ERROR";
}

IdentityNamespaceV1::IdentityNamespaceV1()
    : map_epoch(0U), worker_generation(0U)
{
}

bool OsCsprngRandomByteSource::Fill(std::uint8_t* destination,
                                    std::size_t size)
{
    if(!destination && size != 0U)
        return false;
#if defined(__linux__)
    std::size_t offset = 0U;
    while(offset < size)
    {
        const ssize_t result =
            ::getrandom(destination + offset, size - offset, 0U);
        if(result > 0)
        {
            offset += static_cast<std::size_t>(result);
            continue;
        }
        if(result < 0 && errno == EINTR)
            continue;
        return false;
    }
    return true;
#else
    (void)destination;
    (void)size;
    return false;
#endif
}

CorrelationIdentityV1::CorrelationIdentityV1(
    const IdentityNamespaceV1& identity_namespace,
    const std::array<std::uint8_t, 16>& invocation_uuid)
    : format_version_(kFormatVersion),
      invocation_uuid_(invocation_uuid),
      identity_namespace_(identity_namespace)
{
}

bool CorrelationIdentityV1::Create(
    const IdentityNamespaceV1& identity_namespace,
    RandomByteSource& random_source,
    std::shared_ptr<const CorrelationIdentityV1>* result,
    IdentityError* error)
{
    if(!result)
    {
        SetError(IdentityError::INVALID_ARGUMENT, error);
        return false;
    }
    result->reset();
    const IdentityError namespace_error = ValidateNamespace(identity_namespace);
    if(namespace_error != IdentityError::NONE)
    {
        SetError(namespace_error, error);
        return false;
    }

    std::array<std::uint8_t, 16> uuid;
    uuid.fill(0U);
    if(!random_source.Fill(uuid.data(), uuid.size()))
    {
        SetError(IdentityError::RANDOM_SOURCE_FAILURE, error);
        return false;
    }
    uuid[6] = static_cast<std::uint8_t>((uuid[6] & 0x0fU) | 0x40U);
    uuid[8] = static_cast<std::uint8_t>((uuid[8] & 0x3fU) | 0x80U);
    return FromUuidBytes(identity_namespace, uuid, result, error);
}

bool CorrelationIdentityV1::FromUuidBytes(
    const IdentityNamespaceV1& identity_namespace,
    const std::array<std::uint8_t, 16>& invocation_uuid,
    std::shared_ptr<const CorrelationIdentityV1>* result,
    IdentityError* error)
{
    if(!result)
    {
        SetError(IdentityError::INVALID_ARGUMENT, error);
        return false;
    }
    result->reset();
    const IdentityError namespace_error = ValidateNamespace(identity_namespace);
    if(namespace_error != IdentityError::NONE)
    {
        SetError(namespace_error, error);
        return false;
    }
    if(!IsCanonicalUuidV4(invocation_uuid))
    {
        SetError(IdentityError::INVALID_UUID, error);
        return false;
    }

    *result = std::shared_ptr<const CorrelationIdentityV1>(
        new CorrelationIdentityV1(identity_namespace, invocation_uuid));
    SetError(IdentityError::NONE, error);
    return true;
}

std::uint32_t CorrelationIdentityV1::format_version() const
{
    return format_version_;
}

const std::array<std::uint8_t, 16>&
CorrelationIdentityV1::invocation_uuid() const
{
    return invocation_uuid_;
}

const IdentityNamespaceV1&
CorrelationIdentityV1::identity_namespace() const
{
    return identity_namespace_;
}

std::string CorrelationIdentityV1::UuidText() const
{
    std::ostringstream output;
    output << std::hex << std::setfill('0');
    for(std::size_t i = 0; i < invocation_uuid_.size(); ++i)
    {
        if(i == 4U || i == 6U || i == 8U || i == 10U)
            output << '-';
        output << std::setw(2) << static_cast<unsigned int>(invocation_uuid_[i]);
    }
    return output.str();
}

bool CorrelationIdentityV1::SameIdentity(
    const CorrelationIdentityV1& other) const
{
    const IdentityNamespaceV1& lhs = identity_namespace_;
    const IdentityNamespaceV1& rhs = other.identity_namespace_;
    return format_version_ == other.format_version_ &&
           invocation_uuid_ == other.invocation_uuid_ &&
           lhs.build_sha256 == rhs.build_sha256 &&
           lhs.run_id == rhs.run_id &&
           lhs.sequence_id == rhs.sequence_id &&
           lhs.map_identity == rhs.map_identity &&
           lhs.map_epoch == rhs.map_epoch &&
           lhs.worker_generation == rhs.worker_generation;
}

InvocationContextV1::InvocationContextV1(
    const std::shared_ptr<const CorrelationIdentityV1>& correlation)
    : correlation_(correlation)
{
}

bool InvocationContextV1::Create(
    const std::shared_ptr<const CorrelationIdentityV1>& correlation,
    std::shared_ptr<const InvocationContextV1>* result,
    IdentityError* error)
{
    if(!result || !correlation)
    {
        if(result)
            result->reset();
        SetError(IdentityError::INVALID_ARGUMENT, error);
        return false;
    }
    *result = std::shared_ptr<const InvocationContextV1>(
        new InvocationContextV1(correlation));
    SetError(IdentityError::NONE, error);
    return true;
}

const std::shared_ptr<const CorrelationIdentityV1>&
InvocationContextV1::correlation() const
{
    return correlation_;
}

SnapshotBindingV1::SnapshotBindingV1(
    const std::shared_ptr<const InvocationContextV1>& context,
    std::uint64_t map_revision,
    const std::string& snapshot_sha256,
    std::uint64_t loop_keyframe_id)
    : context_(context),
      map_revision_(map_revision),
      snapshot_sha256_(snapshot_sha256),
      loop_keyframe_id_(loop_keyframe_id)
{
}

bool SnapshotBindingV1::Create(
    const std::shared_ptr<const InvocationContextV1>& context,
    std::uint64_t map_revision,
    const std::string& snapshot_sha256,
    std::uint64_t loop_keyframe_id,
    std::shared_ptr<const SnapshotBindingV1>* result,
    IdentityError* error)
{
    if(!result || !context)
    {
        if(result)
            result->reset();
        SetError(IdentityError::INVALID_ARGUMENT, error);
        return false;
    }
    if(!IsLowerHexSha256(snapshot_sha256))
    {
        result->reset();
        SetError(IdentityError::INVALID_SNAPSHOT_SHA256, error);
        return false;
    }
    *result = std::shared_ptr<const SnapshotBindingV1>(new SnapshotBindingV1(
        context, map_revision, snapshot_sha256, loop_keyframe_id));
    SetError(IdentityError::NONE, error);
    return true;
}

const std::shared_ptr<const InvocationContextV1>&
SnapshotBindingV1::context() const
{
    return context_;
}

std::uint64_t SnapshotBindingV1::map_revision() const
{
    return map_revision_;
}

const std::string& SnapshotBindingV1::snapshot_sha256() const
{
    return snapshot_sha256_;
}

std::uint64_t SnapshotBindingV1::loop_keyframe_id() const
{
    return loop_keyframe_id_;
}

bool IdentityPayloadIndex::IdentityKey::operator<(
    const IdentityKey& other) const
{
    return std::tie(uuid, build_sha256, run_id, sequence_id, map_identity,
                    map_epoch, worker_generation) <
           std::tie(other.uuid, other.build_sha256, other.run_id,
                    other.sequence_id, other.map_identity, other.map_epoch,
                    other.worker_generation);
}

IdentityPayloadIndex::IdentityKey IdentityPayloadIndex::MakeKey(
    const CorrelationIdentityV1& identity)
{
    const IdentityNamespaceV1& identity_namespace =
        identity.identity_namespace();
    IdentityKey key;
    key.uuid = identity.invocation_uuid();
    key.build_sha256 = identity_namespace.build_sha256;
    key.run_id = identity_namespace.run_id;
    key.sequence_id = identity_namespace.sequence_id;
    key.map_identity = identity_namespace.map_identity;
    key.map_epoch = identity_namespace.map_epoch;
    key.worker_generation = identity_namespace.worker_generation;
    return key;
}

IdentityAdmissionStatus IdentityPayloadIndex::Admit(
    const CorrelationIdentityV1& identity,
    const std::string& canonical_payload_sha256,
    IdentityError* error)
{
    if(!IsLowerHexSha256(canonical_payload_sha256))
    {
        SetError(IdentityError::INVALID_PAYLOAD_SHA256, error);
        return IdentityAdmissionStatus::INVALID_INPUT;
    }

    const IdentityKey key = MakeKey(identity);
    std::lock_guard<std::mutex> lock(mutex_);
    const std::map<IdentityKey, std::string>::const_iterator existing =
        payload_by_identity_.find(key);
    if(existing == payload_by_identity_.end())
    {
        payload_by_identity_.insert(
            std::make_pair(key, canonical_payload_sha256));
        SetError(IdentityError::NONE, error);
        return IdentityAdmissionStatus::INSERTED;
    }
    if(existing->second == canonical_payload_sha256)
    {
        SetError(IdentityError::NONE, error);
        return IdentityAdmissionStatus::IDEMPOTENT;
    }
    SetError(IdentityError::IDENTITY_PAYLOAD_CONFLICT, error);
    return IdentityAdmissionStatus::IDENTITY_PAYLOAD_CONFLICT;
}

std::size_t IdentityPayloadIndex::size() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return payload_by_identity_.size();
}

}  // namespace IBGPR
}  // namespace ORB_SLAM2
