#ifndef ORB_TEMPORARY_MAPPOINT_ACCESS_H
#define ORB_TEMPORARY_MAPPOINT_ACCESS_H
#include <memory>
#include <chrono>
#include <cstddef>
#include <vector>
namespace ORB_SLAM2 {
class MapPoint;
struct TemporaryMapPointAccessState;
class TemporaryMapPointIdBinding;
// Compatibility ID reads are thread-affine. The pin never owns the object.
class TemporaryMapPointReadPin {
public:
    ~TemporaryMapPointReadPin();
    TemporaryMapPointReadPin(const TemporaryMapPointReadPin&) = delete;
    TemporaryMapPointReadPin& operator=(const TemporaryMapPointReadPin&) = delete;
    // Identity comparison only; never dereferences or exports the address.
    bool Covers(const MapPoint* point) const noexcept;
private:
    struct Impl;
    explicit TemporaryMapPointReadPin(std::unique_ptr<Impl>);
    std::unique_ptr<Impl> impl_;
    MapPoint* Address() const;
    friend class MapPoint;
    friend class TemporaryMapPointIdBinding;
};
class TemporaryMapPointIdBinding {
public:
    std::unique_ptr<TemporaryMapPointReadPin> Acquire() const;
    void Close() const;
private:
    struct Impl;
    explicit TemporaryMapPointIdBinding(std::shared_ptr<Impl>);
    std::shared_ptr<Impl> impl_;
    friend class TrackingTemporaryMapPoints;
};
// Only this Tracking-owned ledger destroys its privately adopted objects.
// The alias list in Tracking is NOT an owner. Calls on this ledger are serialized
// by the frontend admission protocol; ID readers use only the domain metadata.
class TrackingTemporaryMapPoints {
public:
    TrackingTemporaryMapPoints();
    ~TrackingTemporaryMapPoints();
    TrackingTemporaryMapPoints(const TrackingTemporaryMapPoints&) = delete;
    TrackingTemporaryMapPoints& operator=(const TrackingTemporaryMapPoints&) = delete;
    MapPoint* Adopt(std::unique_ptr<MapPoint> point);
    // Trusted non-owning identity for an object already adopted by this ledger.
    // The address is compared only; it is never dereferenced by this lookup.
    std::shared_ptr<TemporaryMapPointIdBinding> IdentityFor(MapPoint* point) const;
    void CloseAll();
    void FinalizeClosed(std::chrono::milliseconds timeout);
    std::size_t Pending() const;
    static bool CurrentThreadHasReadPin();
    // For a Frame marked as carrying temporary aliases, reject a reader if
    // any currently registered temporary address lacks an exact thread pin.
    // The comparison never dereferences the supplied raw slots.
    static bool CurrentThreadCoversActiveTemporarySlots(
        const std::vector<MapPoint*>& slots);
    // For legacy vector parameters that may include ordinary points, require
    // an exact pin for every still-registered temporary address.
    static bool CurrentThreadCoversRegisteredTemporaryPointers(
        const std::vector<MapPoint*>& pointers);
    // Copy/long-term association must reject a live temporary even if a
    // caller cleared the legacy Frame's boolean admission marker.
    static bool ContainsRegisteredTemporaryPointers(
        const std::vector<MapPoint*>& pointers);
private:
    std::shared_ptr<TemporaryMapPointAccessState> state_;
};
}
#endif
