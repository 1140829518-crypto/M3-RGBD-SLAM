#ifndef ORB_SLAM2_FRAME_MAP_POINT_SLOTS_H
#define ORB_SLAM2_FRAME_MAP_POINT_SLOTS_H

#include "MapObjectLifetime.h"
#include "TemporaryMapPointAccess.h"

#include <cstddef>
#include <memory>
#include <stdexcept>
#include <vector>

namespace ORB_SLAM2 {

class MapPoint;

// B26 stage-one prototype.  No production Frame uses this class yet: the
// public legacy vector also carries ordinary MapPoints without safe handles.
// It deliberately has no raw-pointer read, iterator, or vector-copy API.
class FrameMapPointSlots {
public:
    typedef MapObjectLifetime<MapPoint> Domain;
    typedef Domain::Handle Handle;
    typedef Domain::Lease Lease;

    explicit FrameMapPointSlots(std::size_t count = 0) : slots_(count) {}

    std::size_t size() const { return slots_.size(); }
    void Resize(std::size_t count) { slots_.resize(count); }

    void Publish(std::size_t index, Handle handle, const Domain& domain) {
        if(index >= slots_.size()) throw std::out_of_range("Frame slot index");
        Lease check = domain.Acquire(handle);
        if(!check) throw std::logic_error("Frame slot handle is not live");
        slots_[index] = handle;
    }

    Lease Borrow(std::size_t index, const Domain& domain) const {
        if(index >= slots_.size()) throw std::out_of_range("Frame slot index");
        return domain.Acquire(slots_[index]);
    }

    void Clear(std::size_t index) {
        if(index >= slots_.size()) throw std::out_of_range("Frame slot index");
        slots_[index] = Handle();
    }

    void ClearAll() { slots_.assign(slots_.size(), Handle()); }

private:
    std::vector<Handle> slots_;
};

// B27-A typed, non-owning Frame storage. Copying identities never transfers
// destruction responsibility. Ordinary pointers require the caller's existing
// Map protection; only temporary identities can be acquired as a domain Lease.
class ManagedFrameMapPointSlots {
public:
    using Domain = FrameMapPointSlots::Domain;
    using Handle = FrameMapPointSlots::Handle;
    using Lease = FrameMapPointSlots::Lease;
    enum class Kind { Empty, OrdinaryExternalOwner, TemporaryIdentity,
                      ExternalTemporaryIdentity };
    struct Identity {
        Kind kind = Kind::Empty;
        Handle temporary;
        std::shared_ptr<TemporaryMapPointIdBinding> externalTemporary;
    };
    explicit ManagedFrameMapPointSlots(std::size_t count = 0) : slots_(count) {}
    std::size_t size() const { return slots_.size(); }
    Identity IdentityAt(std::size_t i) const { return slots_.at(i).identity; }
    std::vector<Identity> Identities() const {
        std::vector<Identity> result;
        result.reserve(slots_.size());
        for(const auto& slot : slots_) result.push_back(slot.identity);
        return result;
    }
    void SetOrdinary(std::size_t i, MapPoint* point) {
        Slot replacement;
        if(point) replacement.identity.kind = Kind::OrdinaryExternalOwner;
        replacement.ordinary = point;
        slots_.at(i) = replacement;
    }
    void SetTemporary(std::size_t i, Handle handle, const Domain& domain) {
        slots_.at(i); // validate before mutation
        Lease lease = domain.Acquire(handle);
        if(!lease) throw std::logic_error("temporary Frame identity is unavailable");
        Slot replacement;
        replacement.identity.kind = Kind::TemporaryIdentity;
        replacement.identity.temporary = handle;
        slots_[i] = replacement;
    }
    void SetExternalTemporary(std::size_t i,
                              std::shared_ptr<TemporaryMapPointIdBinding> binding) {
        slots_.at(i); // reject an invalid index before acquiring or replacing
        if(!binding || !binding->Acquire())
            throw std::logic_error("external temporary Frame identity is unavailable");
        Slot replacement;
        replacement.identity.kind = Kind::ExternalTemporaryIdentity;
        replacement.identity.externalTemporary = std::move(binding);
        slots_[i] = std::move(replacement);
    }
    // Explicitly NOT a Lease. Never use this for a temporary object.
    MapPoint* OrdinaryPointerRequiresExternalProtection(std::size_t i) const {
        const Slot& slot = slots_.at(i);
        if(slot.identity.kind == Kind::TemporaryIdentity ||
           slot.identity.kind == Kind::ExternalTemporaryIdentity)
            throw std::logic_error("temporary identity cannot export a raw pointer");
        return slot.ordinary;
    }
    Lease BorrowTemporary(std::size_t i, const Domain& domain) const {
        const Slot& slot = slots_.at(i);
        if(slot.identity.kind != Kind::TemporaryIdentity) return Lease();
        return domain.Acquire(slot.identity.temporary);
    }
    std::unique_ptr<TemporaryMapPointReadPin> BorrowExternalTemporary(std::size_t i) const {
        const Slot& slot = slots_.at(i);
        if(slot.identity.kind != Kind::ExternalTemporaryIdentity) return {};
        return slot.identity.externalTemporary->Acquire();
    }
    void Clear(std::size_t i) { slots_.at(i) = Slot(); }
    void ClearAll() { for(auto& slot : slots_) slot = Slot(); }
    void SwapNoThrow(ManagedFrameMapPointSlots& other) noexcept {
        slots_.swap(other.slots_);
    }
private:
    struct Slot { Identity identity; MapPoint* ordinary = nullptr; };
    std::vector<Slot> slots_;
};

// The existing lifetime registry has one destruction responsibility.  This
// helper coordinates the temporary MapPoint's process-wide ID index with it.
// Revoke first closes ID admission; Retire then closes Handle admission.  A
// borrower admitted before either step is drained before Reclaim succeeds.
class TemporalMapPointPrototypeDomain {
public:
    typedef FrameMapPointSlots::Domain Domain;
    typedef FrameMapPointSlots::Handle Handle;
    typedef FrameMapPointSlots::Lease Lease;

    Handle Publish(std::unique_ptr<MapPoint> point);

    Lease Acquire(Handle handle) const { return domain_.Acquire(handle); }
    const Domain& Registry() const { return domain_; }

    bool Retire(Handle handle);

    bool Reclaim(Handle handle) { return domain_.Reclaim(handle); }
    void CloseAdmission() { domain_.CloseAdmission(); }
    bool WaitForReadersToDrain() const {
        return domain_.WaitForReadersToDrain();
    }
    std::size_t ReaderCount() const { return domain_.ReaderCount(); }

private:
    Domain domain_;
};

} // namespace ORB_SLAM2
#endif
