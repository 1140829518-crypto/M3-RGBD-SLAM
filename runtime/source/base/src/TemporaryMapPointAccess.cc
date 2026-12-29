#include "TemporaryMapPointAccess.h"
#include "MapPoint.h"
#include "MapObjectLifetime.h"
#include <list>
#include <algorithm>
#include <cstdint>
#include <mutex>
#include <thread>
#include <stdexcept>
#include <unordered_map>
#include <vector>
#ifdef IBGPR_P1_TEST_HOOKS
#include <functional>
#endif
namespace ORB_SLAM2 {
namespace {
using Domain = ExternalOwnerBorrowDomain<MapPoint>;
thread_local std::size_t temporaryPins = 0;
thread_local std::vector<const MapPoint*> temporaryPinAddresses;
std::mutex temporaryCatalogMutex;
std::unordered_map<const MapPoint*, std::uint64_t> temporaryCatalog;
std::uint64_t nextTemporaryCatalogToken = 1;
#ifdef IBGPR_P1_TEST_HOOKS
thread_local std::function<void()> afterTemporaryPinAcquireHook;
#endif
}
#ifdef IBGPR_P1_TEST_HOOKS
void B715SetAfterTemporaryPinAcquireHookForTests(std::function<void()> hook) {
    afterTemporaryPinAcquireHook = std::move(hook);
}
#endif
struct TemporaryMapPointAccessState {
    struct Record {
        std::unique_ptr<MapPoint> point;
        Domain::Handle handle;
        bool registered = false;
        std::uint64_t catalogToken = 0;
    };
    Domain domain;
    Domain::Owner owner;
    std::list<Record> records;
    TemporaryMapPointAccessState() : owner(domain.CreateOwner()) {}
    ~TemporaryMapPointAccessState() { if(!records.empty()) std::terminate(); }
};
struct TemporaryMapPointReadPin::Impl {
    Domain::Lease lease;
    MapPoint* address = nullptr;
    std::thread::id thread;
    explicit Impl(Domain::Lease value) : lease(std::move(value)), thread(std::this_thread::get_id()) {
        lease.Access([this](MapPoint& point) { address = &point; });
        temporaryPinAddresses.push_back(address);
        ++temporaryPins;
    }
    ~Impl() {
        if(thread != std::this_thread::get_id() || !temporaryPins) std::terminate();
        lease.Release();
        auto pin = std::find(temporaryPinAddresses.begin(),
                             temporaryPinAddresses.end(), address);
        if(pin == temporaryPinAddresses.end()) std::terminate();
        temporaryPinAddresses.erase(pin);
        --temporaryPins;
    }
};
struct TemporaryMapPointIdBinding::Impl {
    std::weak_ptr<TemporaryMapPointAccessState> state;
    Domain::Handle handle;
};
TemporaryMapPointReadPin::TemporaryMapPointReadPin(std::unique_ptr<Impl> p) : impl_(std::move(p)) {}
TemporaryMapPointReadPin::~TemporaryMapPointReadPin() = default;
bool TemporaryMapPointReadPin::Covers(const MapPoint* point) const noexcept {
    return point && impl_ && impl_->address == point;
}
MapPoint* TemporaryMapPointReadPin::Address() const { return impl_->address; }
TemporaryMapPointIdBinding::TemporaryMapPointIdBinding(std::shared_ptr<Impl> p) : impl_(std::move(p)) {}
std::unique_ptr<TemporaryMapPointReadPin> TemporaryMapPointIdBinding::Acquire() const {
    auto state = impl_->state.lock();
    if(!state) return {};
    auto lease = state->domain.Acquire(impl_->handle);
    if(!lease) return {};
    std::unique_ptr<TemporaryMapPointReadPin::Impl> pin(new TemporaryMapPointReadPin::Impl(std::move(lease)));
    std::unique_ptr<TemporaryMapPointReadPin> result(
        new TemporaryMapPointReadPin(std::move(pin)));
#ifdef IBGPR_P1_TEST_HOOKS
    if(afterTemporaryPinAcquireHook) afterTemporaryPinAcquireHook();
#endif
    return result;
}
void TemporaryMapPointIdBinding::Close() const {
    if(auto state = impl_->state.lock()) state->owner.Close(impl_->handle);
}
TrackingTemporaryMapPoints::TrackingTemporaryMapPoints() : state_(std::make_shared<TemporaryMapPointAccessState>()) {}
TrackingTemporaryMapPoints::~TrackingTemporaryMapPoints() = default;
MapPoint* TrackingTemporaryMapPoints::Adopt(std::unique_ptr<MapPoint> point) {
    if(!point) throw std::invalid_argument("empty temporary owner");
    state_->records.emplace_back(); // failure still leaves point privately owned
    auto& record = state_->records.back();
    record.point = std::move(point);
    try {
        if(!state_->domain.RegisterExternal(*record.point,state_->owner,&record.handle))
            throw std::logic_error("temporary external registration rejected");
        record.registered = true;
        auto impl = std::make_shared<TemporaryMapPointIdBinding::Impl>();
        impl->state = state_; impl->handle = record.handle;
        std::shared_ptr<TemporaryMapPointIdBinding> binding(new TemporaryMapPointIdBinding(impl));
        record.point->mTemporaryIdBinding = std::move(binding); // before ID publication
        record.point->PublishDeferredId();
        {
            std::lock_guard<std::mutex> lock(temporaryCatalogMutex);
            if(!nextTemporaryCatalogToken)
                throw std::overflow_error("temporary catalog identity exhausted");
            const auto token = nextTemporaryCatalogToken++;
            if(!temporaryCatalog.emplace(record.point.get(),token).second)
                throw std::logic_error("temporary address already registered");
            record.catalogToken = token;
        }
        return record.point.get();
    } catch(...) {
        // Never delete a registered/published object in a failed publication.
        // It remains uniquely owned, closed, and finalized outside core locks.
        if(record.registered) state_->owner.Close(record.handle);
        throw;
    }
}
std::shared_ptr<TemporaryMapPointIdBinding>
TrackingTemporaryMapPoints::IdentityFor(MapPoint* point) const {
    for(const auto& record : state_->records)
        if(record.point.get() == point && record.registered)
            return record.point->mTemporaryIdBinding;
    return {};
}
void TrackingTemporaryMapPoints::CloseAll() {
    for(auto& r : state_->records)
        if(r.registered) state_->owner.Close(r.handle);
}
void TrackingTemporaryMapPoints::FinalizeClosed(std::chrono::milliseconds timeout) {
    if(CurrentThreadHasReadPin()) throw std::logic_error("temporary drain would wait for its own ID reader");
    CloseAll();
    for(auto it=state_->records.begin(); it!=state_->records.end();) {
        auto& r=*it;
        if(r.registered) {
            if(!state_->owner.Drain(r.handle,timeout))
                throw std::runtime_error("temporary reader drain timed out; owner retained closed object");
            MapPoint::RevokeIdBeforeDeletion(r.point.get());
            if(!state_->owner.Detach(r.handle) || !state_->owner.AllowDelete(r.handle))
                throw std::logic_error("temporary deletion protocol rejected");
        }
        if(!r.registered) MapPoint::RevokeIdBeforeDeletion(r.point.get());
        const MapPoint* address = r.point.get();
        r.point.reset(); // unique physical deletion, no domain/registry/Map lock held
        if(r.catalogToken) {
            std::lock_guard<std::mutex> lock(temporaryCatalogMutex);
            const auto found = temporaryCatalog.find(address);
            if(found == temporaryCatalog.end() || found->second != r.catalogToken)
                std::terminate();
            temporaryCatalog.erase(found);
        }
        if(r.registered && !state_->owner.ConfirmDeleted(r.handle)) std::terminate();
        it=state_->records.erase(it);
    }
}
std::size_t TrackingTemporaryMapPoints::Pending() const { return state_->records.size(); }
bool TrackingTemporaryMapPoints::CurrentThreadHasReadPin() { return temporaryPins != 0; }
bool TrackingTemporaryMapPoints::CurrentThreadCoversActiveTemporarySlots(
    const std::vector<MapPoint*>& slots) {
    if(!temporaryPins) return false;
    return CurrentThreadCoversRegisteredTemporaryPointers(slots);
}
bool TrackingTemporaryMapPoints::CurrentThreadCoversRegisteredTemporaryPointers(
    const std::vector<MapPoint*>& pointers) {
    std::lock_guard<std::mutex> lock(temporaryCatalogMutex);
    for(const MapPoint* point : pointers) {
        if(!point || temporaryCatalog.find(point)==temporaryCatalog.end()) continue;
        if(std::find(temporaryPinAddresses.begin(),
                     temporaryPinAddresses.end(),point)==temporaryPinAddresses.end())
            return false;
    }
    return true;
}
bool TrackingTemporaryMapPoints::ContainsRegisteredTemporaryPointers(
    const std::vector<MapPoint*>& pointers) {
    std::lock_guard<std::mutex> lock(temporaryCatalogMutex);
    for(const MapPoint* point : pointers)
        if(point && temporaryCatalog.find(point)!=temporaryCatalog.end())
            return true;
    return false;
}
}
