#include "IBGPRCandidateEvidence.h"
#include "IBGPRPoseProvenance.h"
#include "Optimizer.h"
#include "Frame.h"
#include "MapPoint.h"
#include "Converter.h"
#include <array>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <exception>
#include <iomanip>
#include <limits>
#include <mutex>
#include <sstream>
#include <stdexcept>
namespace ORB_SLAM2 { namespace IBGPRPose { namespace Evidence {
namespace {
using Clock=std::chrono::steady_clock;
using Pose=std::array<double,16>;
struct Feature {
    double rawU=0,rawV=0,u=0,v=0,right=0,depth=0;
    int octave=-1;bool rawPixel=false,depthAvailable=false,descriptor=false;
    std::array<unsigned char,32> bytes{};
    bool associated=false,finalInlier=false,bad=false,replaced=false;
    std::uint64_t point=0;
};
struct Bank {std::uint64_t frame=0;double timestamp=0;bool poseValid=false,rgbd=false;
    Pose pose{};std::array<double,5> camera{};InputMetadata input;
    std::vector<Feature> features;
};
struct TrackingContext {const void* owner=nullptr;Frame* frame=nullptr;bool rgbd=false,rebase=false;
    std::uint64_t rebaseFrame=0;double rebaseTime=0;Pose rebasedPose{};
};
struct Candidate {ClassifiedObservation source;bool legal=false,bad=false,replaced=false;
    std::string captureReason;bool finalSame=false,finalBad=false,finalReplaced=false;
};
struct Packet {Bank current;std::vector<ClassifiedObservation> classification;
    std::vector<Candidate> candidates;std::vector<const MapPoint*> expected;
    bool historyAvailable=false,historyRebased=false,captured=false;Bank historyHeader;
    std::uint64_t captureNs=0,finalCheckNs=0;
    std::uint64_t invocation=0,resetOrdinal=0;Pose originalPose{};
};
thread_local const InputMetadata* input=nullptr;
thread_local TrackingContext* tracking=nullptr;
thread_local Packet* pending=nullptr;
thread_local std::deque<Bank> history;
thread_local const void* historyOwner=nullptr;
thread_local std::string historyRun;
thread_local std::vector<std::string> records;
thread_local std::size_t queuedBytes=0;
thread_local Statistics statistics;
thread_local std::uint64_t ordinal=0,resetOrdinal=0;
bool Enabled(){const char* p=std::getenv("ORB_SLAM2_IBGPR_EVIDENCE");return p&&!std::strcmp(p,"1");}
std::uint64_t Ns(Clock::time_point t){return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now()-t).count();}
InputMetadata Metadata(){if(input)return *input;InputMetadata m;if(const char* p=std::getenv("IBGPR_RUN_ID"))m.runId=p;return m;}
std::string Quote(const std::string& s){std::ostringstream o;o<<'"';for(unsigned char c:s){switch(c){case '"':o<<"\\\"";break;case '\\':o<<"\\\\";break;case '\n':o<<"\\n";break;case '\r':o<<"\\r";break;case '\t':o<<"\\t";break;default:if(c<32)o<<"\\u"<<std::hex<<std::setw(4)<<std::setfill('0')<<unsigned(c)<<std::dec;else o<<c;}}o<<'"';return o.str();}
void Number(std::ostream&o,double x){if(std::isfinite(x))o<<x;else o<<"null";}
template<std::size_t N>void Array(std::ostream&o,const std::array<double,N>& a){o<<'[';for(std::size_t i=0;i<N;++i){if(i)o<<',';Number(o,a[i]);}o<<']';}
const char* Bool(bool v){return v?"true":"false";}
bool ReadPose(const cv::Mat&m,Pose& p){if(m.rows!=4||m.cols!=4||m.type()!=CV_32F||!cv::checkRange(m))return false;for(int i=0;i<16;++i)p[i]=m.at<float>(i/4,i%4);return true;}
void Queue(std::string line){
    // Software output capacity, never a candidate cap or admission parameter.
    const std::size_t limit=64u*1024u*1024u;
    if(records.size()>=2048 || line.size()>limit-std::min(limit,queuedBytes)){++statistics.lostRecords;return;}
    queuedBytes+=line.size();records.push_back(std::move(line));
}
Bank Snapshot(const Frame& f,bool associations){
    if(f.N<0||f.N>20000||f.mvKeysUn.size()<std::size_t(f.N))throw std::runtime_error("evidence Frame shape/capacity");
    Bank b;b.frame=f.mnId;b.timestamp=f.mTimeStamp;b.input=Metadata();b.rgbd=tracking?tracking->rgbd:b.input.rgbd;
    b.camera={{f.fx,f.fy,f.cx,f.cy,f.mbf}};b.poseValid=ReadPose(f.mTcw,b.pose);b.features.resize(f.N);
    std::unique_lock<std::mutex> guard(MapPoint::mGlobalMutex,std::defer_lock);if(associations)guard.lock();
    for(int i=0;i<f.N;++i){auto&v=b.features[i];const auto&k=f.mvKeysUn[i];v.u=k.pt.x;v.v=k.pt.y;v.octave=k.octave;
        if(f.mvKeys.size()>std::size_t(i)){v.rawU=f.mvKeys[i].pt.x;v.rawV=f.mvKeys[i].pt.y;v.rawPixel=true;}
        if(f.mvuRight.size()>std::size_t(i))v.right=f.mvuRight[i];
        if(f.mvDepth.size()>std::size_t(i)){v.depth=f.mvDepth[i];v.depthAvailable=std::isfinite(v.depth)&&v.depth>0;}
        if(f.mDescriptors.type()==CV_8U&&f.mDescriptors.cols==32&&f.mDescriptors.rows>i){v.descriptor=true;std::copy(f.mDescriptors.ptr<unsigned char>(i),f.mDescriptors.ptr<unsigned char>(i)+32,v.bytes.begin());}
        if(associations&&f.mvpMapPoints.size()>std::size_t(i)&&f.mvpMapPoints[i]){
            auto*p=f.mvpMapPoints[i];v.associated=true;v.point=p->mnId;v.bad=p->isBad();v.replaced=p->GetReplaced()!=nullptr;
            v.finalInlier=f.mvbOutlier.size()>std::size_t(i)&&!f.mvbOutlier[i]&&!v.bad&&!v.replaced;
        }
    }return b;
}
void MetadataJson(std::ostream&o,const InputMetadata&m){o<<"{\"run_id\":"<<Quote(m.runId)<<",\"sequence_id\":"<<Quote(m.sequenceId)<<",\"source_kind\":"<<Quote(m.sourceKind)<<",\"rgb_path\":"<<Quote(m.rgbPath)<<",\"depth_path\":"<<Quote(m.depthPath)<<",\"rgb_sha256\":"<<Quote(m.rgbSha256)<<",\"depth_sha256\":"<<Quote(m.depthSha256)<<",\"settings_sha256\":"<<Quote(m.settingsSha256)<<",\"timestamps_available\":"<<Bool(m.timestampsAvailable)<<",\"rgb_timestamp\":";Number(o,m.rgbTimestamp);o<<",\"depth_timestamp\":";Number(o,m.depthTimestamp);o<<",\"caller_metadata_requires_external_verification\":true}";}
void BankJson(std::ostream&o,const Bank& b,bool full){o<<"{\"frame\":"<<b.frame<<",\"timestamp\":";Number(o,b.timestamp);o<<",\"rgbd\":"<<Bool(b.rgbd)<<",\"pose_valid\":"<<Bool(b.poseValid)<<",\"pose\":";Array(o,b.pose);o<<",\"camera\":";Array(o,b.camera);o<<",\"input\":";MetadataJson(o,b.input);
    if(full){o<<",\"features\":[";for(std::size_t i=0;i<b.features.size();++i){if(i)o<<',';const auto&v=b.features[i];o<<"{\"slot\":"<<i<<",\"u\":";Number(o,v.u);o<<",\"v\":";Number(o,v.v);o<<",\"raw_pixel_available\":"<<Bool(v.rawPixel)<<",\"raw_u\":";Number(o,v.rawU);o<<",\"raw_v\":";Number(o,v.rawV);o<<",\"octave\":"<<v.octave<<",\"frame_depth_m\":";Number(o,v.depth);o<<",\"depth_valid\":"<<Bool(v.depthAvailable)<<",\"right\":";Number(o,v.right);o<<",\"descriptor_hex\":";if(v.descriptor){std::ostringstream h;for(auto c:v.bytes)h<<std::hex<<std::setw(2)<<std::setfill('0')<<unsigned(c);o<<Quote(h.str());}else o<<"null";o<<",\"associated\":"<<Bool(v.associated)<<",\"point\":"<<v.point<<",\"final_inlier\":"<<Bool(v.finalInlier)<<",\"bad\":"<<Bool(v.bad)<<",\"replaced\":"<<Bool(v.replaced)<<'}';}o<<']';}o<<'}';
}
void SourceJson(std::ostream&o,const ClassifiedObservation&s){o<<"{\"frame\":"<<s.identity.frame<<",\"point\":"<<s.identity.point<<",\"slot\":"<<s.identity.feature<<",\"stereo_edge\":"<<Bool(s.identity.stereo)<<",\"bound\":"<<Bool(s.bound)<<",\"classified\":"<<Bool(s.classified)<<",\"level\":"<<s.level<<",\"round\":"<<s.classificationRound<<",\"chi2\":";Number(o,s.classificationChi2);o<<",\"octave_information\":";Number(o,s.octaveInformation);o<<",\"original_omega\":";Array(o,s.originalInformationMatrix);o<<",\"world\":";Array(o,s.world);o<<",\"measurement\":";Array(o,s.measurement);o<<'}';}
const char* Disposition(PoseOptimizationDisposition d){switch(d){case PoseOptimizationDisposition::OriginalResult:return "OriginalResult";case PoseOptimizationDisposition::RecoveryCommitted:return "RecoveryCommitted";case PoseOptimizationDisposition::OriginalFallbackCommitted:return "OriginalFallbackCommitted";case PoseOptimizationDisposition::InputRejected:return "InputRejected";default:return "NoEstimate";}}
}
struct InputScope::Impl {InputMetadata metadata;const InputMetadata*previous;explicit Impl(const InputMetadata&m):metadata(m),previous(input){input=&metadata;}~Impl(){input=previous;}};
InputScope::InputScope(const InputMetadata&m):impl_(new Impl(m)){}InputScope::~InputScope()=default;
struct TrackingFrameScope::Impl {TrackingContext context;TrackingContext*previous;bool complete=false,accepted=false;Bank bank;
    Impl(const void*owner,Frame&f,bool rgbd):previous(tracking){context.owner=owner;context.frame=&f;context.rgbd=rgbd;const auto m=Metadata();if(historyOwner!=owner||historyRun!=m.runId||(!history.empty()&&(f.mnId<=history.back().frame||f.mTimeStamp<=history.back().timestamp))){history.clear();historyOwner=owner;historyRun=m.runId;}tracking=&context;}
    ~Impl(){tracking=previous;}
};
TrackingFrameScope::TrackingFrameScope(const void*owner,Frame&f,bool rgbd)noexcept{if(Enabled())try{impl_.reset(new Impl(owner,f,rgbd));}catch(...){++statistics.lostRecords;}}
void TrackingFrameScope::Complete(bool accepted)noexcept{if(impl_)try{const auto t=Clock::now();impl_->bank=Snapshot(*impl_->context.frame,true);statistics.snapshotNs+=Ns(t);impl_->complete=true;impl_->accepted=accepted;}catch(...){++statistics.lostRecords;}}
TrackingFrameScope::~TrackingFrameScope()noexcept{if(impl_)try{
    const bool accepted=impl_->complete&&impl_->accepted&&!std::uncaught_exception();
    const auto t=Clock::now();std::ostringstream o;o<<std::setprecision(17)<<"{\"schema\":1,\"kind\":\"accepted_frame_evidence\",\"identity_scope\":\"RUN_SCOPED_OBSERVER_NOT_FACTOR_ID\",\"reset_event_ordinal\":"<<resetOrdinal<<",\"completed\":"<<Bool(impl_->complete)<<",\"accepted\":"<<Bool(accepted)<<",\"unwinding\":"<<Bool(std::uncaught_exception())<<",\"bank\":";
    if(impl_->complete)BankJson(o,impl_->bank,true);else o<<"null";o<<'}';Queue(o.str());statistics.serializationNs+=Ns(t);++statistics.frames;
    if(accepted){history.push_back(std::move(impl_->bank));while(history.size()>2)history.pop_front();}
}catch(...){++statistics.lostRecords;}}
void PreviousFrameRebased(const Frame&f)noexcept{if(tracking)try{Pose p;if(ReadPose(f.mTcw,p)){tracking->rebase=true;tracking->rebaseFrame=f.mnId;tracking->rebaseTime=f.mTimeStamp;tracking->rebasedPose=p;}}catch(...){++statistics.lostRecords;}}
void ResetHistory()noexcept{history.clear();historyOwner=nullptr;historyRun.clear();++resetOrdinal;}
struct PoseScope::Impl {Frame*frame;const PoseOptimizationResult*result;const Report*report;Packet packet;Packet*previous;bool captured=false;
    Impl(Frame*f,const PoseOptimizationResult&r,const Report&p):frame(f),result(&r),report(&p),previous(pending){packet.invocation=++ordinal;packet.resetOrdinal=resetOrdinal;pending=&packet;}
    ~Impl(){pending=previous;}
};
PoseScope::PoseScope(Frame*f,const PoseOptimizationResult&r,const Report&p)noexcept{if(Enabled())try{impl_.reset(new Impl(f,r,p));}catch(...){++statistics.lostRecords;}}
void CaptureOriginalCandidates(Frame&f,const ResidualProvenance&source)noexcept{if(!pending)return;try{
    const auto t=Clock::now();auto&p=*pending;
    if(source.FrameAddress()!=&f||source.FrameId()!=f.mnId)throw std::runtime_error("evidence provenance/frame mismatch");
    p.current=Snapshot(f,false);const auto pose=source.Pose().to_homogeneous_matrix();for(int i=0;i<16;++i)p.originalPose[i]=pose(i/4,i%4);
    const auto m=p.current.input;
    if(tracking&&!history.empty()&&historyRun==m.runId){p.historyAvailable=true;p.historyHeader=history.back();p.historyHeader.features.clear();
        if(tracking->rebase&&tracking->rebaseFrame==p.historyHeader.frame&&tracking->rebaseTime==p.historyHeader.timestamp){p.historyRebased=true;p.historyHeader.pose=tracking->rebasedPose;p.historyHeader.poseValid=true;}}
    std::unique_lock<std::mutex> guard(MapPoint::mGlobalMutex);
    for(const auto&s:source.Observations())if(s.bound&&s.classified){p.classification.push_back(s);if(s.level!=1)continue;
        Candidate c;c.source=s;const auto i=s.identity.feature;
        bool same=i<f.mvpMapPoints.size()&&f.mvpMapPoints[i]&&f.mvpMapPoints[i]==s.association;
        if(!same)c.captureReason="ASSOCIATION_CHANGED";
        else{auto*point=f.mvpMapPoints[i];c.bad=point->isBad();c.replaced=point->GetReplaced()!=nullptr;
            if(point->mnId!=s.identity.point)c.captureReason="POINT_ID_CHANGED";
            else if(c.bad)c.captureReason="POINT_BAD";else if(c.replaced)c.captureReason="POINT_REPLACED";
            else if(!std::isfinite(s.classificationChi2)||!(s.classificationChi2>(s.identity.stereo?7.815f:5.991f)))c.captureReason="INVALID_ORIGINAL_CLASSIFICATION";
            else if(i>=p.current.features.size()||s.identity.frame!=f.mnId||p.current.features[i].u!=s.measurement[0]||p.current.features[i].v!=s.measurement[1]||(s.identity.stereo&&p.current.features[i].right!=s.measurement[2])||f.fx!=s.fx||f.fy!=s.fy||f.cx!=s.cx||f.cy!=s.cy||f.mbf!=s.bf||p.current.features[i].octave<0||std::size_t(p.current.features[i].octave)>=f.mvInvLevelSigma2.size()||f.mvInvLevelSigma2[p.current.features[i].octave]!=s.octaveInformation)c.captureReason="OBSERVATION_CHANGED";
            else {c.legal=true;c.captureReason="SOURCE_ASSOCIATION_VALID";}}
        p.candidates.push_back(c);p.expected.push_back(s.association);
    }
    p.captured=true;p.captureNs=Ns(t);statistics.candidates+=p.candidates.size();statistics.snapshotNs+=p.captureNs;
}catch(...){++statistics.lostRecords;}}
PoseScope::~PoseScope()noexcept{if(!impl_)return;try{
    auto&p=impl_->packet;const auto check=Clock::now();
    {std::unique_lock<std::mutex> guard(MapPoint::mGlobalMutex);
    for(std::size_t k=0;k<p.candidates.size();++k){auto&c=p.candidates[k];const auto i=c.source.identity.feature;
        c.finalSame=impl_->frame&&i<impl_->frame->mvpMapPoints.size()&&impl_->frame->mvpMapPoints[i]&&impl_->frame->mvpMapPoints[i]==p.expected[k];
        if(c.finalSame){auto*mp=impl_->frame->mvpMapPoints[i];c.finalSame=mp->mnId==c.source.identity.point;c.finalBad=mp->isBad();c.finalReplaced=mp->GetReplaced()!=nullptr;}
    }}p.finalCheckNs=Ns(check);statistics.finalCheckNs+=p.finalCheckNs;
    const auto t=Clock::now();const auto&r=*impl_->report;
    std::ostringstream o;o<<std::setprecision(17)<<"{\"schema\":1,\"kind\":\"candidate_evidence_invocation\",\"identity_scope\":\"RUN_SCOPED_OBSERVER_NOT_FACTOR_ID\",\"observer_invocation\":"<<p.invocation<<",\"capture_complete\":"<<Bool(p.captured)<<",\"capture_ns\":"<<p.captureNs<<",\"final_check_ns\":"<<p.finalCheckNs<<",\"reset_event_ordinal\":"<<p.resetOrdinal<<",\"base_policy\":"<<Quote(r.basePolicy)<<",\"optimization_status\":"<<Quote(r.status)<<",\"disposition\":"<<Quote(Disposition(impl_->result->disposition))<<",\"unwinding\":"<<Bool(std::uncaught_exception())<<",\"run_calls\":"<<r.runCalls<<",\"on_commits\":"<<r.onFrameCommits<<",\"original_optimizes\":"<<r.originalOptimizeCalls<<",\"map_revision\":null,\"map_incarnation\":null,\"current\":";BankJson(o,p.current,true);o<<",\"original_classifier_pose\":";Array(o,p.originalPose);o<<",\"reference_pose_role\":\"ORIGINAL_CLASSIFIER_POSE_NOT_INDEPENDENT_OF_C\",\"history_available\":"<<Bool(p.historyAvailable)<<",\"history_rebased_by_native_UpdateLastFrame\":"<<Bool(p.historyRebased)<<",\"historical_pose_basis\":"<<Quote(p.historyRebased?"NATIVE_REBASE_IN_TRACKING_SCOPE_NOT_MAP_REVISION":"UNVERIFIED_COMMON_BASIS")<<",\"history\":";if(p.historyAvailable)BankJson(o,p.historyHeader,false);else o<<"null";
    o<<",\"source_classification\":[";for(std::size_t i=0;i<p.classification.size();++i){if(i)o<<',';SourceJson(o,p.classification[i]);}o<<"],\"candidates\":[";
    for(std::size_t i=0;i<p.candidates.size();++i){if(i)o<<',';const auto&c=p.candidates[i];o<<"{\"source\":";SourceJson(o,c.source);o<<",\"legal_at_capture\":"<<Bool(c.legal)<<",\"capture_reason\":"<<Quote(c.captureReason)<<",\"bad_at_capture\":"<<Bool(c.bad)<<",\"replacement_at_capture\":"<<Bool(c.replaced)<<",\"same_association_at_return\":"<<Bool(c.finalSame)<<",\"bad_at_return\":"<<Bool(c.finalBad)<<",\"replacement_at_return\":"<<Bool(c.finalReplaced)<<",\"pool_role\":"<<Quote(c.legal?"ORIGINAL_LEVEL1_SOURCE_REQUIRES_UNCHANGED_M08":"INVALID_SOURCE_AUDIT_ONLY")<<",\"initial_label\":\"UNKNOWN\",\"label_basis\":\"NO_INDEPENDENT_LABEL\",\"virtual_right_is_independent_depth\":false}";}
    o<<"],\"evidence_is_not_admission\":true,\"lost_records_total\":"<<statistics.lostRecords<<'}';Queue(o.str());statistics.serializationNs+=Ns(t);++statistics.invocations;
}catch(...){++statistics.lostRecords;}}
std::vector<std::string> TakeRecords(){std::vector<std::string> result;result.swap(records);queuedBytes=0;return result;}
Statistics GetStatistics()noexcept{return statistics;}
}}}
