#ifndef V5_MOTION_SHADOW_H
#define V5_MOTION_SHADOW_H

#include "Frame.h"
#include "V5MotionState.h"
#include "paper2_development/modules/ObjectDynamic/ObjectDynamicAdapter.h"

#include <fstream>
#include <map>
#include <string>
#include <vector>

#ifndef ENABLE_OBJECT_DYNAMIC_SHADOW_MODE
#define ENABLE_OBJECT_DYNAMIC_SHADOW_MODE 1
#endif

namespace ORB_SLAM2
{

namespace V5ShadowMatching
{
inline int HammingDistance(const cv::Mat &first, const cv::Mat &second)
{
    if(first.empty() || second.empty() || first.cols != second.cols
       || first.type() != CV_8U || second.type() != CV_8U)
        return 257;
    return static_cast<int>(cv::norm(first, second, cv::NORM_HAMMING));
}

inline bool PassRatio(const int best, const int second,
                      const int maximum = 64, const double ratio = 0.75)
{
    return best <= maximum && second < 257
        && static_cast<double>(best) < ratio * static_cast<double>(second);
}
} // namespace V5ShadowMatching

#if ENABLE_OBJECT_DYNAMIC_SHADOW_MODE
class V5MotionShadow
{
public:
    V5MotionShadow();
    bool Enabled() const;
    void Observe(const Frame &frame, const Paper2::StableMapView &objects);

private:
    struct PreviousPoint { double timestamp; cv::Point3d world; };
    struct Innovation
    {
        std::size_t feature_index;
        unsigned long map_point_id;
        int object_index;
        Paper2::ObjectState::ObjectId object_id;
        int class_id;
        cv::Point2d observed, predicted, raw;
        float depth;
        bool depth_valid, dynamic_box;
        std::string unavailable_reason;
    };
    struct RawObservation
    {
        std::size_t feature_index;
        std::string source_label;
        Paper2::ObjectState::ObjectId object_id;
        int class_id;
        cv::Point2d pixel;
        cv::Mat descriptor;
        float depth;
        bool depth_valid;
        int depth_support;
        double depth_range;
        bool depth_boundary;
        cv::Point3d world;
        bool world_valid;
        cv::Point2d predicted;
        bool prediction_valid;
        double timestamp;
        double center_radius;
        std::string region;
        std::uint64_t track_id;
        std::uint64_t lineage_id;
        int object_index;
    };

    bool enabled_, state_enabled_, initialized_;
    std::uint64_t next_evidence_id_;
    std::string output_directory_;
    std::ofstream frames_, points_, objects_, matches_;
    std::ofstream feature_states_, object_states_, evidence_ledger_;
    std::ofstream lineage_events_, state_frames_;
    std::map<unsigned long, PreviousPoint> previous_points_;
    std::vector<RawObservation> previous_raw_;
    V5Motion::StateEngine state_engine_;
    std::size_t ledger_rows_written_, lineage_rows_written_;
    void InitializeLogs();
};
#endif

} // namespace ORB_SLAM2
#endif
