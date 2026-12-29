#ifndef ORB_SLAM2_MAP_OBJECT_LIFETIME_H
#define ORB_SLAM2_MAP_OBJECT_LIFETIME_H

#include <atomic>
#include <chrono>
#include <exception>
#include <stdexcept>
#include <type_traits>
#include <condition_variable>
#include <cstdint>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <utility>
#ifdef IBGPR_P1_TEST_HOOKS
#include <functional>
#include <new>
#endif

namespace ORB_SLAM2 {

// Gate-independent ownership primitive.  An object has one registry owner;
// borrowers receive a move-only lease.  Retire closes new borrows, while
// Reclaim requires every old lease to have ended.  This class deliberately
// does not grant safety to raw pointers obtained outside Acquire().
template<class T>
class MapObjectLifetime {
    struct Entry {
        std::shared_ptr<T> object;
        std::size_t readers = 0;
        bool retired = false;
    };

    struct State {
        std::mutex mutex;
        std::condition_variable changed;
        std::map<std::uint64_t, Entry> entries;
        std::uint64_t next = 1;
        bool admissionOpen = true;
        std::size_t totalReaders = 0;
    };

public:
    struct Handle {
        std::uint64_t value = 0;
        std::weak_ptr<State> domain;
        bool valid() const { return value != 0 && !domain.expired(); }
    };

    class Lease {
    public:
        Lease() = default;
        Lease(const Lease&) = delete;
        Lease& operator=(const Lease&) = delete;
        Lease(Lease&& other) noexcept { MoveFrom(other); }
        Lease& operator=(Lease&& other) noexcept {
            if(this != &other) {
                Release();
                MoveFrom(other);
            }
            return *this;
        }
        ~Lease() { Release(); }

        T* get() const { return object_.get(); }
        T& operator*() const { return *object_; }
        T* operator->() const { return object_.get(); }
        explicit operator bool() const { return static_cast<bool>(object_); }
        Handle handle() const { return handle_; }

        void Release() noexcept {
            if(!state_) return;
            std::shared_ptr<State> state = std::move(state_);
            // The registry still owns the entry while its reader count is
            // nonzero. Drop this lease's object reference before publishing
            // the final reader departure to WaitForReadersToDrain().
            object_.reset();
            {
                std::lock_guard<std::mutex> lock(state->mutex);
                typename std::map<std::uint64_t, Entry>::iterator it =
                    state->entries.find(handle_.value);
                // Reclaim is forbidden while a reader exists.  If this fails,
                // the owning registry has violated its own protocol.
                if(it != state->entries.end() && it->second.readers > 0) {
                    --it->second.readers;
                    --state->totalReaders;
                }
            }
            state->changed.notify_all();
            handle_ = Handle();
        }

    private:
        friend class MapObjectLifetime<T>;
        Lease(std::shared_ptr<State> state, Handle handle,
              std::shared_ptr<T> object)
            : state_(std::move(state)), handle_(handle),
              object_(std::move(object)) {}
        void MoveFrom(Lease& other) noexcept {
            state_ = std::move(other.state_);
            handle_ = other.handle_;
            object_ = std::move(other.object_);
            other.handle_ = Handle();
        }
        std::shared_ptr<State> state_;
        Handle handle_;
        std::shared_ptr<T> object_;
    };

    MapObjectLifetime() : state_(std::make_shared<State>()) {}
    MapObjectLifetime(const MapObjectLifetime&) = delete;
    MapObjectLifetime& operator=(const MapObjectLifetime&) = delete;

    // Transfer the creator's unique ownership.  On failure, the object is
    // destroyed after the registry lock is released; no handle is published.
    bool Register(std::unique_ptr<T> object, Handle* handle) {
        if(!object || !handle) return false;
        std::shared_ptr<T> owned(std::move(object));
        std::lock_guard<std::mutex> lock(state_->mutex);
        if(!state_->admissionOpen ||
           state_->next == std::numeric_limits<std::uint64_t>::max())
            return false;
        const std::uint64_t id = state_->next;
        Entry entry;
        entry.object = owned;
        state_->entries.emplace(id, std::move(entry));
        ++state_->next;
        handle->value = id;
        handle->domain = state_;
        return true;
    }

    Lease Acquire(Handle handle) const {
        if(handle.domain.lock() != state_) return Lease();
        std::lock_guard<std::mutex> lock(state_->mutex);
        typename std::map<std::uint64_t, Entry>::iterator it =
            state_->entries.find(handle.value);
        if(!state_->admissionOpen || it == state_->entries.end() ||
           it->second.retired)
            return Lease();
        ++it->second.readers;
        ++state_->totalReaders;
        return Lease(state_, handle, it->second.object);
    }

    bool Retire(Handle handle) {
        if(handle.domain.lock() != state_) return false;
        std::lock_guard<std::mutex> lock(state_->mutex);
        typename std::map<std::uint64_t, Entry>::iterator it =
            state_->entries.find(handle.value);
        if(it == state_->entries.end() || it->second.retired) return false;
        it->second.retired = true;
        state_->changed.notify_all();
        return true;
    }

    bool Reclaim(Handle handle) {
        if(handle.domain.lock() != state_) return false;
        std::shared_ptr<T> object;
        {
            std::lock_guard<std::mutex> lock(state_->mutex);
            typename std::map<std::uint64_t, Entry>::iterator it =
                state_->entries.find(handle.value);
            if(it == state_->entries.end() || !it->second.retired ||
               it->second.readers != 0)
                return false;
            object = std::move(it->second.object);
            state_->entries.erase(it);
        }
        object.reset(); // destruction may re-enter the registry
        return true;
    }

    void CloseAdmission() {
        std::lock_guard<std::mutex> lock(state_->mutex);
        state_->admissionOpen = false;
    }

    bool WaitForReadersToDrain() const {
        std::unique_lock<std::mutex> lock(state_->mutex);
        if(state_->admissionOpen) return false;
        state_->changed.wait(lock, [&] { return state_->totalReaders == 0; });
        return true;
    }

    std::size_t ReaderCount() const {
        std::lock_guard<std::mutex> lock(state_->mutex);
        return state_->totalReaders;
    }

private:
    std::shared_ptr<State> state_;
};


// B27-B1: external physical ownership, separate types from the legacy owning
// API above. shared_ptr below owns metadata ONLY, never T. A cooperating owner
// must obtain delete permission before destruction and confirm it afterwards.
template<class T>
class ExternalOwnerBorrowDomain {
    struct OwnerTag { std::atomic<std::size_t> registrations{0}; };
public:
    enum class Phase { ACTIVE, CLOSING, DRAINING, DETACHED, OWNER_DELETE_ALLOWED };
#ifdef IBGPR_P1_TEST_HOOKS
    // B27-B1.1: scoped fault/control points. Only this external-mode template
    // uses these allocators; no global new replacement and no T allocation.
    enum class AllocationSite { None, StateControl, OwnerControl, EntryNode, CatalogNode };
    enum class TestPoint { AcquireBeforeLock, AcquireLockedBeforeAdmission,
                           CloseBeforeLock, CloseCommittedLocked,
                           DetachCommittedLocked, DrainBeforeWaitLocked,
                           DrainAfterWaitLocked };
private:
    struct AllocationFault {
        AllocationSite site = AllocationSite::None;
        std::size_t hits = 0;
    };
    static AllocationFault& FaultForThread() { static thread_local AllocationFault fault; return fault; }
    using TestHook = std::function<void(TestPoint)>;
    static TestHook& HookForThread() { static thread_local TestHook hook; return hook; }
    static void TestObserve(TestPoint point) { if(HookForThread()) HookForThread()(point); }
    template<class U, AllocationSite Site> struct TestAllocator {
        using value_type = U;
        TestAllocator() noexcept = default;
        template<class V> TestAllocator(const TestAllocator<V,Site>&) noexcept {}
        template<class V> struct rebind { using other = TestAllocator<V,Site>; };
        U* allocate(std::size_t count) {
            auto& fault = FaultForThread();
            if(fault.site == Site) {
                fault.site = AllocationSite::None;
                ++fault.hits;
                throw std::bad_alloc();
            }
            return std::allocator<U>().allocate(count);
        }
        void deallocate(U* address, std::size_t count) noexcept {
            std::allocator<U>().deallocate(address,count);
        }
        template<class V> bool operator==(const TestAllocator<V,Site>&) const noexcept { return true; }
        template<class V> bool operator!=(const TestAllocator<V,Site>&) const noexcept { return false; }
    };
public:
    class AllocationFailureForTests {
        AllocationFault previous_;
    public:
        explicit AllocationFailureForTests(AllocationSite site) : previous_(FaultForThread()) {
            FaultForThread().site = site; FaultForThread().hits = 0;
        }
        AllocationFailureForTests(const AllocationFailureForTests&) = delete;
        AllocationFailureForTests& operator=(const AllocationFailureForTests&) = delete;
        ~AllocationFailureForTests() { FaultForThread() = previous_; }
        std::size_t Hits() const { return FaultForThread().hits; }
    };
    class HookScopeForTests {
        TestHook previous_;
    public:
        explicit HookScopeForTests(TestHook hook) : previous_(std::move(HookForThread())) {
            HookForThread() = std::move(hook);
        }
        HookScopeForTests(const HookScopeForTests&) = delete;
        HookScopeForTests& operator=(const HookScopeForTests&) = delete;
        ~HookScopeForTests() { HookForThread() = std::move(previous_); }
    };
#endif

private:
    struct Entry {
        T* address = nullptr;
        T* identityAddress = nullptr;
        std::shared_ptr<OwnerTag> owner;
        Phase phase = Phase::ACTIVE;
        std::size_t readers = 0;
        bool drained = false;
#ifdef IBGPR_P1_TEST_HOOKS
        std::size_t waitingDrains = 0;
#endif
    };
    struct State {
        std::mutex mutex;
        std::condition_variable changed;
        bool open = true;
        std::uint64_t next = 1;
#ifdef IBGPR_P1_TEST_HOOKS
        using Entries = std::map<std::uint64_t, Entry, std::less<std::uint64_t>,
            TestAllocator<std::pair<const std::uint64_t, Entry>, AllocationSite::EntryNode>>;
#else
        using Entries = std::map<std::uint64_t, Entry>;
#endif
        Entries entries;
    };
    // Process-wide external registration uniqueness for T. Catalog -> State
    // is the only nested lock order. Object methods never run under either.
    struct Catalog {
        std::mutex mutex;
#ifdef IBGPR_P1_TEST_HOOKS
        std::map<T*, std::weak_ptr<State>, std::less<T*>,
            TestAllocator<std::pair<T* const, std::weak_ptr<State>>, AllocationSite::CatalogNode>> objects;
#else
        std::map<T*, std::weak_ptr<State>> objects;
#endif
    };
    static Catalog& Registry() { static Catalog catalog; return catalog; }
public:
    class Handle {
        friend class ExternalOwnerBorrowDomain;
        std::weak_ptr<State> state_;
        std::uint64_t serial_ = 0;
    public:
        Handle() = default;
        bool operator==(const Handle& other) const {
            return serial_ == other.serial_ &&
                !state_.owner_before(other.state_) && !other.state_.owner_before(state_);
        }
    };
    class Lease {
        friend class ExternalOwnerBorrowDomain;
        std::shared_ptr<State> state_;
        std::uint64_t serial_ = 0;
        T* address_ = nullptr;
        Lease(std::shared_ptr<State> s, std::uint64_t n, T* p)
            : state_(std::move(s)), serial_(n), address_(p) {}
    public:
        Lease() = default;
        Lease(const Lease&) = delete;
        Lease& operator=(const Lease&) = delete;
        Lease(Lease&& other) noexcept
            : state_(std::move(other.state_)), serial_(other.serial_), address_(other.address_) {
            other.address_ = nullptr; other.serial_ = 0;
        }
        Lease& operator=(Lease&& other) noexcept {
            if(this != &other) {
                Release(); state_ = std::move(other.state_);
                serial_ = other.serial_; address_ = other.address_;
                other.address_ = nullptr; other.serial_ = 0;
            }
            return *this;
        }
        ~Lease() { Release(); }
        explicit operator bool() const { return address_ != nullptr; }
        // No get/operator->/pointer result. The callback is synchronous and
        // must not retain the reference. An internal reader pin also covers
        // callback exceptions and reentrant Release of the enclosing Lease.
        // Its exception leaves the lease held; stack unwinding releases it.
        template<class F> void Access(F&& operation) const {
            static_assert(std::is_same<decltype(operation(std::declval<T&>())), void>::value,
                          "external access cannot return an object reference/pointer");
            if(!address_) throw std::logic_error("external lease is empty");
            // Pin before invoking user code; releasing the outer Lease inside the
            // callback cannot make an in-progress access drain prematurely.
            auto state = state_;
            const auto serial = serial_;
            T* address = address_;
            {
                std::lock_guard<std::mutex> lock(state->mutex);
                auto it = state->entries.find(serial);
                if(it == state->entries.end() || it->second.readers == 0)
                    throw std::logic_error("external lease has no reader registration");
                if(it->second.readers == std::numeric_limits<std::size_t>::max())
                    throw std::overflow_error("external reader count exhausted");
                ++it->second.readers;
            }
            Lease accessPin(state,serial,address);
            operation(*address); // no catalog/state lock held
        }
        void Release() noexcept {
            if(!state_) return;
            auto state = std::move(state_);
            address_ = nullptr;
            {
                std::lock_guard<std::mutex> lock(state->mutex);
                auto it = state->entries.find(serial_);
                if(it == state->entries.end() || it->second.readers == 0)
                    std::terminate();
                --it->second.readers;
            }
            serial_ = 0;
            state->changed.notify_all();
        }
    };
    class Owner {
        friend class ExternalOwnerBorrowDomain;
        std::shared_ptr<State> state_;
        std::shared_ptr<OwnerTag> tag_;
        explicit Owner(std::shared_ptr<State> state)
            : state_(std::move(state)),
#ifdef IBGPR_P1_TEST_HOOKS
              tag_(std::allocate_shared<OwnerTag>(TestAllocator<OwnerTag,AllocationSite::OwnerControl>())) {}
#else
              tag_(std::make_shared<OwnerTag>()) {}
#endif
    public:
        Owner(const Owner&) = delete;
        Owner& operator=(const Owner&) = delete;
        Owner(Owner&&) noexcept = default;
        Owner& operator=(Owner&&) = delete;
        // Never destroys T. A token cannot silently abandon an object whose
        // owner has not completed the explicit deletion protocol.
        ~Owner() {
            if(tag_ && tag_->registrations.load() != 0) std::terminate();
        }
        bool Close(Handle h) const { return ExternalOwnerBorrowDomain::Close(*this,h); }
        bool Drain(Handle h, std::chrono::milliseconds timeout) const {
            return ExternalOwnerBorrowDomain::Drain(*this,h,timeout);
        }
        bool Detach(Handle h) const { return ExternalOwnerBorrowDomain::Detach(*this,h); }
        bool AllowDelete(Handle h) const { return ExternalOwnerBorrowDomain::AllowDelete(*this,h); }
        bool ConfirmDeleted(Handle h) const { return ExternalOwnerBorrowDomain::ConfirmDeleted(*this,h); }
        Phase Status(Handle h) const {
            if(!state_) throw std::logic_error("moved external owner token");
            std::lock_guard<std::mutex> lock(state_->mutex);
            auto it = Find(*this,h);
            if(it == state_->entries.end()) throw std::logic_error("unknown external identity");
            return it->second.phase;
        }
    };
    ExternalOwnerBorrowDomain()
#ifdef IBGPR_P1_TEST_HOOKS
        : state_(std::allocate_shared<State>(TestAllocator<State,AllocationSite::StateControl>())) {}
#else
        : state_(std::make_shared<State>()) {}
#endif
    ExternalOwnerBorrowDomain(const ExternalOwnerBorrowDomain&) = delete;
    ExternalOwnerBorrowDomain& operator=(const ExternalOwnerBorrowDomain&) = delete;
    ~ExternalOwnerBorrowDomain() {
        // Owner token retains metadata so it can finish drainage after domain
        // facade destruction. No object destructor is invoked here.
        std::lock_guard<std::mutex> lock(state_->mutex);
        state_->open = false;
        for(auto& pair : state_->entries)
            if(pair.second.phase == Phase::ACTIVE) pair.second.phase = Phase::CLOSING;
    }
    Owner CreateOwner() const { return Owner(state_); }
    bool RegisterExternal(T& object, const Owner& owner, Handle* output) {
        if(!output || owner.state_ != state_ || !owner.tag_) return false;
        auto& catalog = Registry();
        std::lock_guard<std::mutex> catalogLock(catalog.mutex);
        std::lock_guard<std::mutex> lock(state_->mutex);
        if(!state_->open || state_->next == std::numeric_limits<std::uint64_t>::max()) return false;
        auto old = catalog.objects.find(&object);
        if(old != catalog.objects.end() && !old->second.expired()) return false;
        if(old != catalog.objects.end()) catalog.objects.erase(old);
        Entry entry; entry.address = &object; entry.identityAddress = &object; entry.owner = owner.tag_;
        auto inserted = state_->entries.emplace(state_->next,entry);
        try { catalog.objects.emplace(&object,state_); }
        catch(...) { state_->entries.erase(inserted.first); throw; }
        ++owner.tag_->registrations;
        output->state_ = state_; output->serial_ = state_->next++;
        return true;
    }
    Lease Acquire(Handle h) const {
        if(h.state_.lock() != state_) return Lease();
#ifdef IBGPR_P1_TEST_HOOKS
        TestObserve(TestPoint::AcquireBeforeLock);
#endif
        std::lock_guard<std::mutex> lock(state_->mutex);
        auto it = state_->entries.find(h.serial_);
        if(!state_->open || it == state_->entries.end() || it->second.phase != Phase::ACTIVE)
            return Lease();
        if(it->second.readers == std::numeric_limits<std::size_t>::max())
            throw std::overflow_error("external reader count exhausted");
#ifdef IBGPR_P1_TEST_HOOKS
        // Test-only lock boundary, before the reader increment. No domain/T calls.
        TestObserve(TestPoint::AcquireLockedBeforeAdmission);
#endif
        ++it->second.readers;
        return Lease(state_,h.serial_,it->second.address);
    }
#ifdef IBGPR_P1_TEST_HOOKS
    struct TestStatistics {
        std::size_t entries, catalogEntries, ownerRegistrations, waitingDrains;
        std::uint64_t nextSerial;
    };
    TestStatistics StatisticsForTests(const Owner& owner) const {
        auto& catalog = Registry();
        std::lock_guard<std::mutex> catalogLock(catalog.mutex);
        std::lock_guard<std::mutex> lock(state_->mutex);
        if(owner.state_ != state_ || !owner.tag_) throw std::logic_error("foreign test owner");
        std::size_t waiting = 0;
        for(const auto& entry : state_->entries) waiting += entry.second.waitingDrains;
        return {state_->entries.size(),catalog.objects.size(),owner.tag_->registrations.load(),waiting,state_->next};
    }
    static std::size_t CatalogEntriesForTests() {
        auto& catalog = Registry(); std::lock_guard<std::mutex> lock(catalog.mutex);
        return catalog.objects.size();
    }
    static bool StateExpiredForTests(Handle h) { return h.state_.expired(); }
    bool AdvanceNextSerialForTests(std::uint64_t next) {
        std::lock_guard<std::mutex> lock(state_->mutex);
        if(!state_->entries.empty() || next < state_->next) return false;
        state_->next = next; return true; // never rewind or forge a Handle
    }
    // Observes wait entry only; never releases readers or changes admission.
    bool WaitForDrainWaitersForTests(Handle h, std::size_t count,
                                    std::chrono::milliseconds timeout) const {
        std::unique_lock<std::mutex> lock(state_->mutex);
        return state_->changed.wait_for(lock,timeout,[&] {
            auto it = state_->entries.find(h.serial_);
            return h.state_.lock() == state_ && it != state_->entries.end() &&
                   it->second.waitingDrains >= count;
        });
    }
#endif
    std::size_t Readers(Handle h) const {
        std::lock_guard<std::mutex> lock(state_->mutex);
        auto it = state_->entries.find(h.serial_);
        return h.state_.lock() == state_ && it != state_->entries.end() ? it->second.readers : 0;
    }
private:
    static typename State::Entries::iterator Find(const Owner& o, Handle h) {
        if(h.state_.lock() != o.state_) return o.state_->entries.end();
        auto it = o.state_->entries.find(h.serial_);
        if(it != o.state_->entries.end() && it->second.owner != o.tag_) return o.state_->entries.end();
        return it;
    }
    static bool Close(const Owner& o, Handle h) {
        if(!o.state_ || !o.tag_) return false;
#ifdef IBGPR_P1_TEST_HOOKS
        TestObserve(TestPoint::CloseBeforeLock);
#endif
        std::lock_guard<std::mutex> lock(o.state_->mutex);
        auto it = Find(o,h); if(it == o.state_->entries.end()) return false;
        if(it->second.phase == Phase::ACTIVE) it->second.phase = Phase::CLOSING;
#ifdef IBGPR_P1_TEST_HOOKS
        TestObserve(TestPoint::CloseCommittedLocked);
#endif
        return true; // idempotent, never reopens
    }
    static bool Drain(const Owner& o, Handle h, std::chrono::milliseconds timeout) {
        if(!o.state_ || !o.tag_) return false;
        std::unique_lock<std::mutex> lock(o.state_->mutex);
        auto it = Find(o,h);
        if(it == o.state_->entries.end() || it->second.phase == Phase::ACTIVE) return false;
        if(it->second.phase == Phase::DETACHED || it->second.phase == Phase::OWNER_DELETE_ALLOWED) return true;
        it->second.phase = Phase::DRAINING;
#ifdef IBGPR_P1_TEST_HOOKS
        ++it->second.waitingDrains;
        // Declared after lock: unwind this diagnostic before unlocking State.
        // Re-find the entry: another completed drainer may erase it while
        // condition_variable releases the lock; never retain an Entry reference.
        struct WaitingGuard {
            const Owner& owner;
            Handle handle;
            ~WaitingGuard() {
                auto current = Find(owner,handle);
                if(current != owner.state_->entries.end()) --current->second.waitingDrains;
            }
        } waitingGuard{o,h};
        o.state_->changed.notify_all();
#endif
#ifdef IBGPR_P1_TEST_HOOKS
        TestObserve(TestPoint::DrainBeforeWaitLocked);
#endif
        const bool ready = o.state_->changed.wait_for(lock,timeout,[&] {
            auto current = Find(o,h);
            return current == o.state_->entries.end() || current->second.readers == 0;
        });
#ifdef IBGPR_P1_TEST_HOOKS
        TestObserve(TestPoint::DrainAfterWaitLocked);
#endif
        it = Find(o,h);
        if(!ready || it == o.state_->entries.end()) return false;
        it->second.drained = true;
        return true; // timeout grants no deletion permission
    }
    static bool Detach(const Owner& o, Handle h) {
        if(!o.state_ || !o.tag_) return false;
        std::lock_guard<std::mutex> lock(o.state_->mutex);
        auto it = Find(o,h); if(it == o.state_->entries.end()) return false;
        if(it->second.phase == Phase::DETACHED) return true;
        if(it->second.phase != Phase::DRAINING || !it->second.drained || it->second.readers) return false;
        it->second.address = nullptr; it->second.phase = Phase::DETACHED;
#ifdef IBGPR_P1_TEST_HOOKS
        TestObserve(TestPoint::DetachCommittedLocked);
#endif
        return true;
    }
    static bool AllowDelete(const Owner& o, Handle h) {
        if(!o.state_ || !o.tag_) return false;
        std::lock_guard<std::mutex> lock(o.state_->mutex);
        auto it = Find(o,h);
        if(it == o.state_->entries.end() || it->second.phase != Phase::DETACHED) return false;
        it->second.phase = Phase::OWNER_DELETE_ALLOWED;
        return true; // one permission, duplicate request returns false
    }
    static bool ConfirmDeleted(const Owner& o, Handle h) {
        if(!o.state_ || !o.tag_) return false;
        auto& catalog = Registry();
        std::lock_guard<std::mutex> catalogLock(catalog.mutex);
        std::lock_guard<std::mutex> lock(o.state_->mutex);
        auto it = Find(o,h);
        if(it == o.state_->entries.end() || it->second.phase != Phase::OWNER_DELETE_ALLOWED) return false;
        catalog.objects.erase(it->second.identityAddress);
        o.state_->entries.erase(it); --o.tag_->registrations;
        return true; // caller confirms its deletion, no dereference/delete here
    }
    std::shared_ptr<State> state_;
};

} // namespace ORB_SLAM2
#endif
