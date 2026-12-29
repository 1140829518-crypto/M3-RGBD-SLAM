#include "V5MotionShadow.h"

#include "MapPoint.h"
#include "SemanticConfig.h"

#include <algorithm>
#include <cmath>
#include <chrono>
#include <cstdlib>
#include <iomanip>
#include <limits>
#include <sstream>
#include <set>
#include <stdexcept>
#include <vector>
#include <sys/stat.h>

namespace ORB_SLAM2
{
#if ENABLE_OBJECT_DYNAMIC_SHADOW_MODE
namespace
{
bool EnvEnabled(const char *name)
{
    const char *value=std::getenv(name);
    return value && std::string(value)=="1";
}
bool Inside(const cv::Point2d &p,const Paper2::BoundingBox2D &b)
{ return p.x>=b.left&&p.x<=b.right&&p.y>=b.top&&p.y<=b.bottom; }
double IoU(const Paper2::BoundingBox2D &a,const Paper2::BoundingBox2D &b)
{
    const double l=std::max(a.left,b.left),t=std::max(a.top,b.top);
    const double r=std::min(a.right,b.right),d=std::min(a.bottom,b.bottom);
    const double i=std::max(0.0,r-l)*std::max(0.0,d-t);
    const double aa=std::max(0.0,a.right-a.left)*std::max(0.0,a.bottom-a.top);
    const double ab=std::max(0.0,b.right-b.left)*std::max(0.0,b.bottom-b.top);
    return aa+ab-i>0.0?i/(aa+ab-i):0.0;
}
double Median(std::vector<double> v)
{
    if(v.empty()) return 0.0;
    const std::size_t m=v.size()/2;
    std::nth_element(v.begin(),v.begin()+m,v.end());
    const double upper=v[m];
    if(v.size()%2) return upper;
    std::nth_element(v.begin(),v.begin()+m-1,v.end());
    return 0.5*(v[m-1]+upper);
}
std::string Number(double value)
{
    if(!std::isfinite(value)) return "";
    std::ostringstream out; out<<std::setprecision(12)<<value; return out.str();
}
} // namespace

V5MotionShadow::V5MotionShadow()
    : enabled_(EnvEnabled("ORB_SLAM2_V5_MOTION_SHADOW_ENABLED")),
      state_enabled_(EnvEnabled("ORB_SLAM2_V5_MOTION_STATE_ENABLED")),
      initialized_(false),next_evidence_id_(1),ledger_rows_written_(0),
      lineage_rows_written_(0)
{
    state_enabled_=enabled_&&state_enabled_;
    if(!enabled_) return;
    const char *dir=std::getenv("ORB_SLAM2_V5_MOTION_SHADOW_DIR");
    if(!dir||!dir[0]) dir=std::getenv("ORB_SLAM2_OUTPUT_DIR");
    if(!dir||!dir[0])
        throw std::runtime_error("V5 shadow requires ORB_SLAM2_V5_MOTION_SHADOW_DIR or ORB_SLAM2_OUTPUT_DIR");
    output_directory_=dir;
}
bool V5MotionShadow::Enabled() const { return enabled_; }

void V5MotionShadow::InitializeLogs()
{
    if(initialized_||!enabled_) return;
    struct stat s;
    if(stat(output_directory_.c_str(),&s)!=0||!S_ISDIR(s.st_mode))
        throw std::runtime_error("V5 shadow output directory does not exist: "+output_directory_);
    frames_.open((output_directory_+"/v5_motion_shadow_frames.csv").c_str());
    points_.open((output_directory_+"/v5_motion_shadow_points.csv").c_str());
    objects_.open((output_directory_+"/v5_motion_shadow_objects.csv").c_str());
    matches_.open((output_directory_+"/v5_motion_shadow_matches.csv").c_str());
    if(!frames_||!points_||!objects_||!matches_) throw std::runtime_error("cannot create V5 shadow CSV files");
    frames_<<"frame_id,timestamp,tracking_points,raw_candidates,raw_valid_depth,background_candidates,static_box_candidates,person_box_candidates,background_matches,static_box_matches,person_box_matches,background_references,background_mad,common_dx,common_dy,descriptor_matches,descriptor_geometry_reliable,evidence_usable,match_compute_ms,log_write_ms,shadow_time_ms,pose_valid,tcw_00,tcw_01,tcw_02,tcw_03,tcw_10,tcw_11,tcw_12,tcw_13,tcw_20,tcw_21,tcw_22,tcw_23,measurement_set_unchanged\n";
    points_<<"frame_id,timestamp,source,feature_index,map_point_id,object_id,class_id,u,v,octave,depth,depth_valid,previous_timestamp,predicted_u,predicted_v,raw_dx,raw_dy,compensated_dx,compensated_dy,innovation_available,compensation_available,unavailable_reason,direct_observation,derived_quantity,confidence_status\n";
    objects_<<"frame_id,timestamp,object_index,object_id,class_id,left,top,right,bottom,confidence,confidence_status,position_valid,raw_features,raw_valid_depth,tracked_points,cross_frame_correspondences,descriptor_matches,descriptor_geometry_reliable,association_status\n";
    matches_<<"frame_id,timestamp,source_label,current_feature_index,previous_feature_index,object_id,class_id,region,center_radius,image_x_norm,image_y_norm,current_u,current_v,previous_u,previous_v,current_depth,current_depth_valid,current_depth_support,current_depth_range,current_depth_boundary,previous_depth,previous_depth_valid,previous_depth_boundary,delta_time,time_valid,descriptor_best,descriptor_second,ratio,forward_pass,mutual_pass,prediction_valid,geometric_gate_pass,raw_displacement,ego_dx,ego_dy,ego_residual,common_compensated_residual,background_reference_count,background_mad,geometry_reliable,evidence_usable,abstain_reason,status,direct_observation,derived_quantity\n";
    if(state_enabled_)
    {
        feature_states_.open((output_directory_+"/v5_motion_feature_states.csv").c_str());
        object_states_.open((output_directory_+"/v5_motion_object_states.csv").c_str());
        evidence_ledger_.open((output_directory_+"/v5_motion_evidence_ledger.csv").c_str());
        lineage_events_.open((output_directory_+"/v5_motion_lineage_events.csv").c_str());
        state_frames_.open((output_directory_+"/v5_motion_state_frames.csv").c_str());
        if(!feature_states_||!object_states_||!evidence_ledger_||!lineage_events_||!state_frames_)
            throw std::runtime_error("cannot create V5 motion-state CSV files");
        feature_states_<<"frame_id,timestamp,track_id,lineage_id,last_evidence_id,experimental_uncalibrated_score,reliability,last_observation_timestamp,last_decay_timestamp,time_status,missing_frames,updated\n";
        object_states_<<"frame_id,timestamp,lineage_id,object_dynamic_id,class_id,association_reliability,experimental_uncalibrated_score,reliability,next_frame_prior,unique_feature_tracks,effective_evidence_groups,common_mode_reliability,background_mad,camera_motion_risk,depth_group_coverage,coverage,last_observation_timestamp,last_decay_timestamp,time_status,missing_frames,lifecycle,updated\n";
        evidence_ledger_<<"frame_id,evidence_id,track_id,lineage_id,consumer,accepted,consume_count,reason\n";
        lineage_events_<<"frame_id,timestamp,lineage_id,previous_object_id,current_object_id,event,reliability,votes,total_votes,spatial_groups,probation_count\n";
        state_frames_<<"frame_id,timestamp,feature_states,object_states,usable_evidence,abstained_evidence,duplicate_rejects,state_time_ms,measurement_set_unchanged,score_semantics\n";
    }
    initialized_=true;
}

void V5MotionShadow::Observe(const Frame &frame,const Paper2::StableMapView &view)
{
    if(!enabled_) return;
    InitializeLogs();
    const std::chrono::steady_clock::time_point shadowStart =
        std::chrono::steady_clock::now();
    const bool poseValid=!frame.mTcw.empty()&&frame.mTcw.rows==4&&frame.mTcw.cols==4;
    cv::Mat Tcw,Rwc,Ow;
    if(poseValid){ frame.mTcw.convertTo(Tcw,CV_64F); Rwc=Tcw.rowRange(0,3).colRange(0,3).t(); Ow=-Rwc*Tcw.rowRange(0,3).col(3); }

    std::vector<Paper2::ObjectState> states=view.active_objects;
    states.insert(states.end(),view.recovered_objects.begin(),view.recovered_objects.end());
    std::vector<Paper2::ObjectState::ObjectId> ids(frame.objects_cur_.size(),0);
    std::vector<std::string> association(frame.objects_cur_.size(),"unmatched");
    for(std::size_t oi=0;oi<frame.objects_cur_.size();++oi)
    {
        if(!frame.objects_cur_[oi]||frame.objects_cur_[oi]->vdetect_parameter.size()<4) continue;
        const std::vector<double>& b=frame.objects_cur_[oi]->vdetect_parameter;
        const Paper2::BoundingBox2D box(b[0],b[1],b[2],b[3]); double best=0.0;
        for(std::size_t j=0;j<states.size();++j) if(states[j].GetClassId()==frame.objects_cur_[oi]->ndetect_class)
        { const double score=IoU(box,states[j].GetBoundingBox()); if(score>best){best=score;ids[oi]=states[j].GetObjectId();} }
        if(best>0.999) association[oi]="exact_bbox_class"; else if(best>0.0) association[oi]="iou_bbox_class";
    }

    std::vector<Innovation> values;
    std::map<unsigned long,PreviousPoint> next;
    std::vector<std::size_t> tracked(frame.objects_cur_.size(),0),matched(frame.objects_cur_.size(),0);
    std::size_t trackingPoints=0;
    for(std::size_t i=0;i<frame.mvpMapPoints.size()&&i<frame.mvKeysUn.size();++i)
    {
        MapPoint *mp=frame.mvpMapPoints[i];
        if(!mp||mp->isBad()||(i<frame.mvbOutlier.size()&&frame.mvbOutlier[i])) continue;
        ++trackingPoints;
        Innovation x={i,mp->mnId,-1,0,-1,cv::Point2d(frame.mvKeysUn[i].pt.x,frame.mvKeysUn[i].pt.y),cv::Point2d(),cv::Point2d(),i<frame.mvDepth.size()?frame.mvDepth[i]:-1.0f,false,false,""};
        x.depth_valid=std::isfinite(x.depth)&&x.depth>0.0f;
        for(std::size_t oi=0;oi<frame.objects_cur_.size();++oi)
        {
            if(!frame.objects_cur_[oi]||frame.objects_cur_[oi]->vdetect_parameter.size()<4) continue;
            const std::vector<double>& b=frame.objects_cur_[oi]->vdetect_parameter;
            if(Inside(x.observed,Paper2::BoundingBox2D(b[0],b[1],b[2],b[3])))
            { x.object_index=static_cast<int>(oi);x.object_id=ids[oi];x.class_id=frame.objects_cur_[oi]->ndetect_class;x.dynamic_box=SemanticConfig::IsDynamicObjectClass(x.class_id);++tracked[oi];break; }
        }
        const std::map<unsigned long,PreviousPoint>::const_iterator p=previous_points_.find(x.map_point_id);
        if(p==previous_points_.end()) x.unavailable_reason="no_previous_mappoint_observation";
        else if(!poseValid) x.unavailable_reason="invalid_camera_pose";
        else
        {
            cv::Mat Xw=(cv::Mat_<double>(4,1)<<p->second.world.x,p->second.world.y,p->second.world.z,1.0),Xc=Tcw*Xw;
            const double z=Xc.at<double>(2);
            if(!(z>0.0)||!std::isfinite(z)) x.unavailable_reason="prediction_behind_camera";
            else {x.predicted=cv::Point2d(Frame::fx*Xc.at<double>(0)/z+Frame::cx,Frame::fy*Xc.at<double>(1)/z+Frame::cy);x.raw=x.observed-x.predicted;if(x.object_index>=0)++matched[x.object_index];}
        }
        if(x.depth_valid&&poseValid)
        {
            cv::Mat Xc=(cv::Mat_<double>(3,1)<<(x.observed.x-Frame::cx)*x.depth*Frame::invfx,(x.observed.y-Frame::cy)*x.depth*Frame::invfy,x.depth),Xw=Rwc*Xc+Ow;
            next[x.map_point_id]=PreviousPoint{static_cast<double>(frame.mTimeStamp),cv::Point3d(Xw.at<double>(0),Xw.at<double>(1),Xw.at<double>(2))};
        }
        values.push_back(x);
    }
    std::vector<double> dx,dy;
    for(const Innovation &x:values) if(x.unavailable_reason.empty()&&!x.dynamic_box){dx.push_back(x.raw.x);dy.push_back(x.raw.y);}
    const bool compensatedAvailable=dx.size()>=10;
    const double commonDx=compensatedAvailable?Median(dx):0.0,commonDy=compensatedAvailable?Median(dy):0.0;

    // V5-B0: build an independent observation set from the ORB candidates
    // copied before V4 semantic deletion. These observations never enter the
    // Frame grid, Map, or Optimizer.
    std::vector<RawObservation> currentRaw;
    currentRaw.reserve(frame.mvV5MotionRawFeatures.size());
    for(const V5MotionRawFeature &raw:frame.mvV5MotionRawFeatures)
    {
        RawObservation observation;
        observation.feature_index=raw.feature_index;
        observation.source_label=raw.source_label;
        observation.object_id=raw.object_index>=0
            && raw.object_index<static_cast<int>(ids.size())?ids[raw.object_index]:0;
        observation.class_id=raw.class_id;
        observation.pixel=cv::Point2d(raw.keypoint.pt.x,raw.keypoint.pt.y);
        observation.descriptor=raw.descriptor;
        observation.depth=raw.depth;
        observation.depth_valid=raw.depth_valid;
        observation.depth_support=raw.depth_support;
        observation.depth_range=raw.depth_range;
        observation.depth_boundary=raw.depth_boundary;
        observation.world_valid=false;
        observation.prediction_valid=false;
        observation.timestamp=static_cast<double>(frame.mTimeStamp);
        observation.center_radius=std::numeric_limits<double>::quiet_NaN();
        observation.region="unknown";
        observation.track_id=0;
        observation.lineage_id=0;
        observation.object_index=raw.object_index;
        if(raw.object_index>=0
           && raw.object_index<static_cast<int>(frame.objects_cur_.size())
           && frame.objects_cur_[raw.object_index]
           && frame.objects_cur_[raw.object_index]->vdetect_parameter.size()>=4)
        {
            const std::vector<double> &box=
                frame.objects_cur_[raw.object_index]->vdetect_parameter;
            const double halfWidth=std::max(1.0,(box[2]-box[0])*0.5);
            const double halfHeight=std::max(1.0,(box[3]-box[1])*0.5);
            const double nx=(observation.pixel.x-(box[0]+box[2])*0.5)/halfWidth;
            const double ny=(observation.pixel.y-(box[1]+box[3])*0.5)/halfHeight;
            observation.center_radius=std::sqrt(nx*nx+ny*ny);
            observation.region=observation.center_radius<=0.5?"center":"edge";
        }
        if(observation.depth_valid&&poseValid)
        {
            cv::Mat Xc=(cv::Mat_<double>(3,1)<<
                (observation.pixel.x-Frame::cx)*observation.depth*Frame::invfx,
                (observation.pixel.y-Frame::cy)*observation.depth*Frame::invfy,
                observation.depth),Xw=Rwc*Xc+Ow;
            observation.world=cv::Point3d(
                Xw.at<double>(0),Xw.at<double>(1),Xw.at<double>(2));
            observation.world_valid=true;
        }
        currentRaw.push_back(observation);
    }
    for(std::size_t i=0;i<previous_raw_.size();++i)
    {
        RawObservation &previous=previous_raw_[i];
        previous.prediction_valid=false;
        if(!poseValid||!previous.world_valid) continue;
        cv::Mat Xw=(cv::Mat_<double>(4,1)<<previous.world.x,previous.world.y,
                    previous.world.z,1.0),Xc=Tcw*Xw;
        const double z=Xc.at<double>(2);
        if(z>0.0&&std::isfinite(z))
        {
            previous.predicted=cv::Point2d(
                Frame::fx*Xc.at<double>(0)/z+Frame::cx,
                Frame::fy*Xc.at<double>(1)/z+Frame::cy);
            previous.prediction_valid=true;
        }
    }

    const int maximumDescriptorDistance=64;
    const double ratioThreshold=0.75;
    const double searchRadius=80.0;
    const double maximumTimeGap=0.20;
    struct MatchResult
    {
        int best,second;
        std::size_t best_index,same_group,geometry_candidates;
        bool ratio_pass,mutual,matched,time_valid,geometry_reliable,evidence_usable;
        cv::Point2d ego;
        double raw_displacement,ego_residual,compensated_residual,ratio,delta_time;
        std::string status,abstain_reason;
        MatchResult():best(257),second(257),best_index(0),same_group(0),geometry_candidates(0),
            ratio_pass(false),mutual(false),matched(false),time_valid(false),
            geometry_reliable(false),evidence_usable(false),ego(),
            raw_displacement(std::numeric_limits<double>::quiet_NaN()),
            ego_residual(std::numeric_limits<double>::quiet_NaN()),
            compensated_residual(std::numeric_limits<double>::quiet_NaN()),
            ratio(std::numeric_limits<double>::quiet_NaN()),
            delta_time(std::numeric_limits<double>::quiet_NaN()) {}
    };
    std::vector<MatchResult> results(currentRaw.size());
    std::vector<int> reverseBest(previous_raw_.size(),257);
    std::vector<std::size_t> reverseIndex(previous_raw_.size(),currentRaw.size());
    for(std::size_t ci=0;ci<currentRaw.size();++ci)
    {
        MatchResult &result=results[ci];result.best_index=previous_raw_.size();
        const RawObservation &current=currentRaw[ci];
        for(std::size_t pi=0;pi<previous_raw_.size();++pi)
        {
            const RawObservation &previous=previous_raw_[pi];
            if(current.source_label!=previous.source_label) continue;
            const bool background=current.source_label=="background";
            if(!background&&previous.class_id!=current.class_id) continue;
            // Preserve the B1/B2 matcher when state fusion is disabled. The
            // state prototype may provisionally match across ObjectDynamic ID
            // changes, but lineage resolution later requires coherent feature
            // votes and abstains on conflicts.
            if(!background&&!state_enabled_
               &&(current.object_id==0||previous.object_id!=current.object_id)) continue;
            ++result.same_group;
            if(!previous.prediction_valid
               ||cv::norm(current.pixel-previous.predicted)>searchRadius) continue;
            ++result.geometry_candidates;
            const int distance=V5ShadowMatching::HammingDistance(
                current.descriptor,previous.descriptor);
            if(distance<result.best)
            {result.second=result.best;result.best=distance;result.best_index=pi;}
            else if(distance<result.second) result.second=distance;
            if(distance<reverseBest[pi]){reverseBest[pi]=distance;reverseIndex[pi]=ci;}
        }
    }
    std::vector<double> backgroundDx,backgroundDy;
    std::vector<std::size_t> descriptorMatches(frame.objects_cur_.size(),0);
    std::vector<std::size_t> reliableMatches(frame.objects_cur_.size(),0);
    std::size_t totalDescriptorMatches=0;
    for(std::size_t ci=0;ci<currentRaw.size();++ci)
    {
        const RawObservation &current=currentRaw[ci];MatchResult &result=results[ci];
        result.ratio_pass=V5ShadowMatching::PassRatio(
            result.best,result.second,maximumDescriptorDistance,ratioThreshold);
        result.mutual=result.ratio_pass&&result.best_index<previous_raw_.size()
            &&reverseIndex[result.best_index]==ci;
        if(previous_raw_.empty()) result.status="no_previous_shadow_frame";
        else if(!state_enabled_&&current.source_label!="background"&&current.object_id==0)
            result.status="current_object_id_unavailable";
        else if(current.descriptor.empty()) result.status="current_descriptor_unavailable";
        else if(result.same_group==0) result.status="occlusion_or_object_id_change";
        else if(result.geometry_candidates==0) result.status="no_candidate_in_geometric_window";
        else if(result.second==257) result.status="insufficient_ratio_candidates";
        else if(result.best>maximumDescriptorDistance) result.status="descriptor_distance_rejected";
        else if(!result.ratio_pass) result.status="ratio_test_rejected";
        else if(!result.mutual) result.status="forward_backward_rejected";
        else result.status="matched";
        result.matched=result.status=="matched";
        if(result.best_index<previous_raw_.size())
        {
            const RawObservation &previous=previous_raw_[result.best_index];
            result.delta_time=current.timestamp-previous.timestamp;
            result.time_valid=result.delta_time>0.0&&result.delta_time<=maximumTimeGap;
            if(result.matched)
            {
                result.raw_displacement=cv::norm(current.pixel-previous.pixel);
                result.ego=current.pixel-previous.predicted;
                result.ego_residual=cv::norm(result.ego);
                ++totalDescriptorMatches;
                if(current.source_label=="background"&&result.time_valid
                   &&current.depth_valid&&previous.depth_valid
                   &&!current.depth_boundary&&!previous.depth_boundary)
                {backgroundDx.push_back(result.ego.x);backgroundDy.push_back(result.ego.y);}
            }
        }
        result.ratio=result.second<257?static_cast<double>(result.best)/result.second:
            std::numeric_limits<double>::quiet_NaN();
    }
    const bool sidecarCompensationAvailable=backgroundDx.size()>=20;
    const double sidecarCommonDx=sidecarCompensationAvailable?Median(backgroundDx):0.0;
    const double sidecarCommonDy=sidecarCompensationAvailable?Median(backgroundDy):0.0;
    std::vector<double> backgroundDeviation;
    for(std::size_t i=0;i<backgroundDx.size();++i)
        backgroundDeviation.push_back(std::hypot(backgroundDx[i]-sidecarCommonDx,
                                                 backgroundDy[i]-sidecarCommonDy));
    const double backgroundMad=sidecarCompensationAvailable?Median(backgroundDeviation):
        std::numeric_limits<double>::quiet_NaN();
    const double cameraMotionRisk=sidecarCompensationAvailable
        ?std::min(1.0,std::hypot(sidecarCommonDx,sidecarCommonDy)/20.0):1.0;
    const double commonModeReliability=sidecarCompensationAvailable&&std::isfinite(backgroundMad)
        ?std::min(0.75,std::max(0.0,1.0-backgroundMad/3.0)
                            *std::max(0.0,1.0-0.5*cameraMotionRisk)):0.0;
    std::size_t totalReliableMatches=0,totalUsable=0;
    for(std::size_t ci=0;ci<currentRaw.size();++ci)
    {
        const RawObservation &current=currentRaw[ci];MatchResult &result=results[ci];
        if(result.matched&&sidecarCompensationAvailable)
        {
            result.compensated_residual=cv::norm(
                result.ego-cv::Point2d(sidecarCommonDx,sidecarCommonDy));
            result.geometry_reliable=result.time_valid;
        }
        if(!result.matched) result.abstain_reason=result.status;
        else if(!result.time_valid) result.abstain_reason="invalid_time_gap";
        else if(!sidecarCompensationAvailable) result.abstain_reason="insufficient_background_reference";
        else if(!current.depth_valid) result.abstain_reason="current_depth_missing";
        else if(result.best_index>=previous_raw_.size()||!previous_raw_[result.best_index].depth_valid)
            result.abstain_reason="previous_depth_missing";
        else if(current.depth_boundary||previous_raw_[result.best_index].depth_boundary)
            result.abstain_reason="depth_boundary";
        else if(result.best>50||result.ratio>0.70) result.abstain_reason="weak_descriptor_margin";
        else if(backgroundMad>3.0) result.abstain_reason="unstable_background_reference";
        else {result.evidence_usable=true;result.abstain_reason="";++totalUsable;}
        if(result.geometry_reliable)++totalReliableMatches;
        if(result.matched&&current.object_id!=0) for(std::size_t oi=0;oi<ids.size();++oi)
            if(ids[oi]==current.object_id)
            {++descriptorMatches[oi];if(result.geometry_reliable)++reliableMatches[oi];break;}
    }
    const std::chrono::steady_clock::time_point stateStart=std::chrono::steady_clock::now();
    std::size_t stateUsable=0,stateAbstained=0;
    if(state_enabled_)
    {
        std::vector<std::uint64_t> objectLineages(frame.objects_cur_.size(),0);
        std::vector<double> objectAssociationReliability(frame.objects_cur_.size(),0.0);
        for(std::size_t oi=0;oi<frame.objects_cur_.size();++oi)
        {
            if(!frame.objects_cur_[oi]) continue;
            std::vector<V5Motion::LineageVote> votes;
            for(std::size_t ci=0;ci<currentRaw.size();++ci)
            {
                if(currentRaw[ci].object_index!=static_cast<int>(oi)||!results[ci].matched
                   ||results[ci].best_index>=previous_raw_.size()) continue;
                const RawObservation &prior=previous_raw_[results[ci].best_index];
                if(prior.lineage_id)
                    votes.push_back(V5Motion::LineageVote(prior.lineage_id,
                        prior.class_id,
                        currentRaw[ci].pixel.x/std::max(1.0f,Frame::mnMaxX),
                        currentRaw[ci].pixel.y/std::max(1.0f,Frame::mnMaxY)));
            }
            const std::uint64_t identity=ids[oi]?ids[oi]:
                ((std::uint64_t(1)<<63)|(std::uint64_t(frame.mnId)<<16)|oi);
            objectLineages[oi]=state_engine_.ResolveLineage(
                frame.mnId,frame.mTimeStamp,identity,
                frame.objects_cur_[oi]->ndetect_class,votes,
                &objectAssociationReliability[oi]);
        }

        std::map<std::uint64_t,std::size_t> lineageCandidates,lineageUsable;
        std::map<std::uint64_t,std::set<int> > lineageGroups,lineageDepthGroups;
        for(std::size_t ci=0;ci<currentRaw.size();++ci)
        {
            RawObservation &current=currentRaw[ci]; MatchResult &result=results[ci];
            if(current.object_index>=0
               &&current.object_index<static_cast<int>(objectLineages.size()))
                current.lineage_id=objectLineages[current.object_index];
            if(current.lineage_id) ++lineageCandidates[current.lineage_id];

            const RawObservation *previous=result.best_index<previous_raw_.size()
                ?&previous_raw_[result.best_index]:NULL;
            const bool identityReliable=previous&&result.matched&&result.time_valid
                &&result.best<=50&&result.ratio<=0.70
                &&previous->track_id!=0
                &&(current.lineage_id==0||previous->lineage_id==0
                    ||current.lineage_id==previous->lineage_id);
            current.track_id=identityReliable?previous->track_id:state_engine_.NewTrackId();
            if(!identityReliable) continue; // no claimed cross-frame identity yet

            V5Motion::Evidence evidence;
            evidence.evidence_id=next_evidence_id_++;
            evidence.frame_id=frame.mnId;evidence.timestamp=frame.mTimeStamp;
            evidence.track_id=current.track_id;evidence.lineage_id=current.lineage_id;
            evidence.object_id=current.object_id;evidence.class_id=current.class_id;
            evidence.residual=result.compensated_residual;
            const int spatialGroup=(current.pixel.x>=0.5*(Frame::mnMinX+Frame::mnMaxX)?1:0)
                +2*(current.pixel.y>=0.5*(Frame::mnMinY+Frame::mnMaxY)?1:0);
            const int depthGroup=!current.depth_valid?-1:(current.depth<1.5?0:(current.depth<3.0?1:2));
            evidence.depth_group=depthGroup;
            evidence.evidence_group=depthGroup<0?-1:spatialGroup+4*depthGroup;
            const double descriptorReliability=std::max(0.0,std::min(1.0,
                0.5*(1.0-static_cast<double>(result.best)/64.0)
                +0.5*(1.0-result.ratio/0.75)));
            const double associationReliability=current.object_index>=0
                &&current.object_index<static_cast<int>(objectAssociationReliability.size())
                ?objectAssociationReliability[current.object_index]:1.0;
            evidence.reliability=descriptorReliability*associationReliability
                *commonModeReliability;
            evidence.available=result.evidence_usable
                &&std::isfinite(result.compensated_residual)
                &&commonModeReliability>=0.20
                &&(current.lineage_id==0||associationReliability>0.0);
            evidence.abstain_reason=evidence.available?"":
                (commonModeReliability<0.20?"common_mode_unreliable":
                 (associationReliability<=0.0&&current.lineage_id
                    ?"ambiguous_object_lineage":result.abstain_reason));
            if(evidence.available){++stateUsable;if(current.lineage_id){++lineageUsable[current.lineage_id];
                if(evidence.evidence_group>=0)lineageGroups[current.lineage_id].insert(evidence.evidence_group);
                if(evidence.depth_group>=0)lineageDepthGroups[current.lineage_id].insert(evidence.depth_group);}}
            else ++stateAbstained;
            state_engine_.ConsumeFeatureEvidence(evidence);
        }
        V5Motion::FrameReliabilityContext context;
        context.background_reference_count=backgroundDx.size();
        context.background_mad=backgroundMad;
        context.camera_motion_risk=cameraMotionRisk;
        context.common_mode_reliability=commonModeReliability;
        state_engine_.FinalizeFrame(frame.mnId,frame.mTimeStamp,lineageCandidates,
                                    lineageUsable,lineageGroups,lineageDepthGroups,context);
    }
    const double stateMilliseconds=state_enabled_
        ?std::chrono::duration_cast<std::chrono::duration<double,std::milli> >(
            std::chrono::steady_clock::now()-stateStart).count():0.0;
    const double matchComputeMilliseconds=
        std::chrono::duration_cast<std::chrono::duration<double,std::milli> >(
            std::chrono::steady_clock::now()-shadowStart).count();
    const std::chrono::steady_clock::time_point logStart=std::chrono::steady_clock::now();
    for(std::size_t ci=0;ci<currentRaw.size();++ci)
    {
        const RawObservation &current=currentRaw[ci];const MatchResult &result=results[ci];
        const RawObservation *previous=result.best_index<previous_raw_.size()
            ?&previous_raw_[result.best_index]:NULL;
        const double xNorm=(current.pixel.x-Frame::mnMinX)/std::max(1.0f,Frame::mnMaxX-Frame::mnMinX);
        const double yNorm=(current.pixel.y-Frame::mnMinY)/std::max(1.0f,Frame::mnMaxY-Frame::mnMinY);
        matches_<<frame.mnId<<','<<static_cast<double>(frame.mTimeStamp)<<','<<current.source_label<<','
            <<current.feature_index<<','<<(previous?Number(previous->feature_index):"")<<','
            <<current.object_id<<','<<current.class_id<<','<<current.region<<','
            <<Number(current.center_radius)<<','<<xNorm<<','<<yNorm<<','<<current.pixel.x<<','<<current.pixel.y<<','
            <<(previous?Number(previous->pixel.x):"")<<','<<(previous?Number(previous->pixel.y):"")<<','
            <<(current.depth_valid?Number(current.depth):"")<<','<<(current.depth_valid?1:0)<<','
            <<current.depth_support<<','<<Number(current.depth_range)<<','<<(current.depth_boundary?1:0)<<','
            <<(previous&&previous->depth_valid?Number(previous->depth):"")<<','
            <<(previous&&previous->depth_valid?1:0)<<','<<(previous&&previous->depth_boundary?1:0)<<','
            <<Number(result.delta_time)<<','<<(result.time_valid?1:0)<<','
            <<(result.best<257?Number(result.best):"")<<','
            <<(result.second<257?Number(result.second):"")<<','<<Number(result.ratio)<<','
            <<(result.ratio_pass?1:0)<<','<<(result.mutual?1:0)<<','
            <<(previous&&previous->prediction_valid?1:0)<<','
            <<(previous&&previous->prediction_valid&&cv::norm(current.pixel-previous->predicted)<=searchRadius?1:0)<<','
            <<Number(result.raw_displacement)<<','<<Number(result.ego.x)<<','<<Number(result.ego.y)<<','
            <<Number(result.ego_residual)<<','<<Number(result.compensated_residual)<<','
            <<backgroundDx.size()<<','<<Number(backgroundMad)<<','<<(result.geometry_reliable?1:0)<<','
            <<(result.evidence_usable?1:0)<<','<<result.abstain_reason<<','<<result.status
            <<",1,"<<(result.matched?1:0)<<'\n';
    }

    std::size_t rawValid=0,available=0,compensated=0;
    std::size_t backgroundCandidates=0,staticCandidates=0,personCandidates=0;
    std::size_t backgroundMatches=0,staticMatches=0,personMatches=0;
    for(const V5MotionRawFeature &raw:frame.mvV5MotionRawFeatures)
    {
        if(raw.depth_valid)++rawValid;
        if(raw.source_label=="background")++backgroundCandidates;
        else if(raw.source_label=="static_box")++staticCandidates;
        else if(raw.source_label=="person_box")++personCandidates;
        const Paper2::ObjectState::ObjectId oid=raw.object_index>=0&&raw.object_index<static_cast<int>(ids.size())?ids[raw.object_index]:0;
        points_<<frame.mnId<<','<<static_cast<double>(frame.mTimeStamp)<<",pre_filter_"<<raw.source_label<<','<<raw.feature_index<<",,"<<oid<<','<<raw.class_id<<','<<raw.keypoint.pt.x<<','<<raw.keypoint.pt.y<<','<<raw.keypoint.octave<<','<<(raw.depth_valid?Number(raw.depth):"")<<','<<(raw.depth_valid?1:0)<<",,,,,,,,0,0,shadow_sidecar_only,1,0,missing\n";
    }
    for(std::size_t i=0;i<currentRaw.size();++i) if(results[i].matched)
    {
        if(currentRaw[i].source_label=="background")++backgroundMatches;
        else if(currentRaw[i].source_label=="static_box")++staticMatches;
        else if(currentRaw[i].source_label=="person_box")++personMatches;
    }
    for(const Innovation &x:values)
    {
        const bool ok=x.unavailable_reason.empty();if(ok)++available;if(ok&&compensatedAvailable)++compensated;
        const std::map<unsigned long,PreviousPoint>::const_iterator p=previous_points_.find(x.map_point_id);
        const double pt=p==previous_points_.end()?std::numeric_limits<double>::quiet_NaN():p->second.timestamp;
        points_<<frame.mnId<<','<<static_cast<double>(frame.mTimeStamp)<<",tracked_mappoint,"<<x.feature_index<<','<<x.map_point_id<<','<<x.object_id<<','<<x.class_id<<','<<x.observed.x<<','<<x.observed.y<<','<<frame.mvKeysUn[x.feature_index].octave<<','<<(x.depth_valid?Number(x.depth):"")<<','<<(x.depth_valid?1:0)<<','<<Number(pt)<<','<<(ok?Number(x.predicted.x):"")<<','<<(ok?Number(x.predicted.y):"")<<','<<(ok?Number(x.raw.x):"")<<','<<(ok?Number(x.raw.y):"")<<','<<(ok&&compensatedAvailable?Number(x.raw.x-commonDx):"")<<','<<(ok&&compensatedAvailable?Number(x.raw.y-commonDy):"")<<','<<(ok?1:0)<<','<<(ok&&compensatedAvailable?1:0)<<','<<(ok?(compensatedAvailable?"":"insufficient_background_reference"):x.unavailable_reason)<<",1,"<<(ok?1:0)<<",missing\n";
    }
    for(std::size_t oi=0;oi<frame.objects_cur_.size();++oi)
    {
        if(!frame.objects_cur_[oi]||frame.objects_cur_[oi]->vdetect_parameter.size()<4)continue;
        const std::vector<double>& b=frame.objects_cur_[oi]->vdetect_parameter;std::size_t rc=0,rv=0;bool pv=false;
        for(const V5MotionRawFeature &raw:frame.mvV5MotionRawFeatures)if(raw.object_index==static_cast<int>(oi)){++rc;if(raw.depth_valid)++rv;}
        for(const Paper2::ObjectState &state:states)if(state.GetObjectId()==ids[oi])pv=state.IsPositionValid();
        objects_<<frame.mnId<<','<<static_cast<double>(frame.mTimeStamp)<<','<<oi<<','<<ids[oi]<<','<<frame.objects_cur_[oi]->ndetect_class<<','<<b[0]<<','<<b[1]<<','<<b[2]<<','<<b[3]<<",,missing,"<<(pv?1:0)<<','<<rc<<','<<rv<<','<<tracked[oi]<<','<<matched[oi]<<','<<descriptorMatches[oi]<<','<<reliableMatches[oi]<<','<<association[oi]<<'\n';
    }
    const double logWriteMilliseconds=
        std::chrono::duration_cast<std::chrono::duration<double,std::milli> >(
            std::chrono::steady_clock::now()-logStart).count();
    const double shadowMilliseconds=
        std::chrono::duration_cast<std::chrono::duration<double,std::milli> >(
            std::chrono::steady_clock::now()-shadowStart).count();
    frames_<<frame.mnId<<','<<static_cast<double>(frame.mTimeStamp)<<','<<trackingPoints<<','
        <<frame.mvV5MotionRawFeatures.size()<<','<<rawValid<<','<<backgroundCandidates<<','
        <<staticCandidates<<','<<personCandidates<<','<<backgroundMatches<<','<<staticMatches<<','
        <<personMatches<<','<<backgroundDx.size()<<','<<Number(backgroundMad)<<','
        <<(sidecarCompensationAvailable?Number(sidecarCommonDx):"")<<','
        <<(sidecarCompensationAvailable?Number(sidecarCommonDy):"")<<','
        <<totalDescriptorMatches<<','<<totalReliableMatches<<','<<totalUsable<<','
        <<Number(matchComputeMilliseconds)<<','<<Number(logWriteMilliseconds)<<','
        <<Number(shadowMilliseconds)<<','<<(poseValid?1:0);
    for(int row=0;row<3;++row) for(int col=0;col<4;++col)
        frames_<<','<<(poseValid?Number(Tcw.at<double>(row,col)):"");
    frames_<<",1\n";
    if(state_enabled_)
    {
        for(const auto &entry:state_engine_.FeatureStates())
        {
            const V5Motion::FeatureState &state=entry.second;
            feature_states_<<frame.mnId<<','<<frame.mTimeStamp<<','<<state.track_id<<','
                <<state.lineage_id<<','<<state.last_evidence_id<<','
                <<state.experimental_score<<','<<state.reliability<<','
                <<state.last_observation_timestamp<<','<<state.last_decay_timestamp<<','
                <<state.time_status<<','<<state.missing_frames<<','<<(state.updated?1:0)<<'\n';
        }
        for(const auto &entry:state_engine_.ObjectStates())
        {
            const V5Motion::ObjectState &state=entry.second;
            object_states_<<frame.mnId<<','<<frame.mTimeStamp<<','<<state.lineage_id<<','
                <<state.object_id<<','<<state.class_id<<','<<state.association_reliability<<','
                <<state.experimental_score<<','
                <<state.reliability<<','<<state.next_frame_prior<<','
                <<state.unique_feature_tracks<<','<<state.effective_evidence_groups<<','
                <<state.common_mode_reliability<<','<<state.background_mad<<','
                <<state.camera_motion_risk<<','<<state.depth_group_coverage<<','
                <<state.coverage<<','<<state.last_observation_timestamp<<','
                <<state.last_decay_timestamp<<','<<state.time_status<<','
                <<state.missing_frames<<','<<state.lifecycle<<','<<(state.updated?1:0)<<'\n';
        }
        const std::vector<V5Motion::Consumption> &ledger=state_engine_.Ledger();
        for(;ledger_rows_written_<ledger.size();++ledger_rows_written_)
        {
            const V5Motion::Consumption &row=ledger[ledger_rows_written_];
            evidence_ledger_<<row.frame_id<<','<<row.evidence_id<<','<<row.track_id<<','
                <<row.lineage_id<<','<<row.consumer<<','<<(row.accepted?1:0)<<','
                <<row.consume_count<<','<<row.reason<<'\n';
        }
        const std::vector<V5Motion::LineageEvent> &events=state_engine_.LineageEvents();
        for(;lineage_rows_written_<events.size();++lineage_rows_written_)
        {
            const V5Motion::LineageEvent &row=events[lineage_rows_written_];
            lineage_events_<<row.frame_id<<','<<row.timestamp<<','<<row.lineage_id<<','
                <<row.previous_object_id<<','<<row.current_object_id<<','<<row.event<<','
                <<row.reliability<<','<<row.votes<<','<<row.total_votes<<','
                <<row.spatial_groups<<','<<row.probation_count<<'\n';
        }
        state_frames_<<frame.mnId<<','<<frame.mTimeStamp<<','
            <<state_engine_.FeatureStates().size()<<','<<state_engine_.ObjectStates().size()<<','
            <<stateUsable<<','<<stateAbstained<<','<<state_engine_.DuplicateRejectCount()<<','
            <<stateMilliseconds<<",1,experimental_uncalibrated_bounded_score\n";
    }
    // rgbd_tum may terminate through a path that does not reliably destroy
    // this observer. Flush each completed frame so a failed run remains
    // auditable rather than leaving a truncated final CSV row.
    frames_.flush();points_.flush();objects_.flush();matches_.flush();
    if(state_enabled_){feature_states_.flush();object_states_.flush();evidence_ledger_.flush();lineage_events_.flush();state_frames_.flush();}
    previous_points_.swap(next);previous_raw_.swap(currentRaw);
}
#endif
} // namespace ORB_SLAM2
