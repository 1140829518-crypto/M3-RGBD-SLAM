#include "IBGPRInvocationDiagnostics.h"
#include "IBGPRPoseBackend.h"
#include "IBGPRPoseProvenance.h"
#include "Frame.h"
#include "MapPoint.h"
#include "Converter.h"
#include "Thirdparty/g2o/g2o/core/block_solver.h"
#include "Thirdparty/g2o/g2o/core/optimization_algorithm_levenberg.h"
#include "Thirdparty/g2o/g2o/core/robust_kernel_impl.h"
#include "Thirdparty/g2o/g2o/solvers/linear_solver_dense.h"
#include <Eigen/Cholesky>
#include <algorithm>
#include <cstring>
#include <cstdlib>
#include <cerrno>
#include <cmath>
#include <limits>
#include <memory>
#include <mutex>
#include <set>
#include <stdexcept>
#include "TemporaryMapPointAccess.h"
#include <chrono>
#include <map>

namespace ORB_SLAM2 { namespace IBGPRPose {
using Matrix6 = Eigen::Matrix<double,6,6>;

bool Observation::operator<(const Observation& b) const {
    if(frame != b.frame) return frame < b.frame;
    if(point != b.point) return point < b.point;
    if(stereo != b.stereo) return stereo < b.stereo;
    return feature < b.feature;
}
namespace {
#ifdef IBGPR_B29_TEST_HOOKS
thread_local std::function<void(const char*)> stageHook;
thread_local std::function<void(unsigned,g2o::VertexSE3Expmap&)> poseStageHook;
void Stage(const char* s) {
    if(std::strcmp(s,"before_edge_registration") && std::strcmp(s,"after_edge_registration")) DiagnosticStage(s);
    if(stageHook) stageHook(s);
}
#else
void Stage(const char* s) {
    if(std::strcmp(s,"before_edge_registration") && std::strcmp(s,"after_edge_registration")) DiagnosticStage(s);
}
#endif
bool EnvIs(const char* key,const char* value) {const char* e=std::getenv(key);return e && std::strcmp(e,value)==0;}
class ScopeNs {
    bool enabled_; std::uint64_t& sum_;
    std::chrono::steady_clock::time_point start_;
public:
    ScopeNs(bool enabled,std::uint64_t& sum):enabled_(enabled),sum_(sum){if(enabled_)start_=std::chrono::steady_clock::now();}
    ~ScopeNs(){if(enabled_)sum_+=std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now()-start_).count();}
};
std::uint64_t& Phase(Report& r,ProfilePhase p){return r.phaseNs[static_cast<std::size_t>(p)];}
enum class BasePolicy { OriginalInformationV1, LegacyRawOctave };
const char* PolicyName(BasePolicy p) { return p==BasePolicy::OriginalInformationV1 ? "ORIGINAL_INFORMATION_V1" : "LEGACY_RAW_OCTAVE"; }
struct Solution {std::array<double,16> pose{};std::vector<bool> outliers;int inliers=0;bool valid=false;};
void Require(bool ok, const char* message) {
    if(!ok) throw std::runtime_error(message);
}
std::array<double,36> Values(const Matrix6& h) {
    std::array<double,36> a{};
    for(int i=0; i<6; ++i) for(int j=0; j<6; ++j) a[6*i+j]=h(i,j);
    return a;
}
// Same lower-triangle convention as bundled LinearSolverDense's Eigen LDLT.
// No averaging, epsilon, diagonal prior, eigenvalue clipping or matrix repair.
bool LogDet(const Matrix6& h, double& value) {
    if(!h.allFinite()) return false;
    Eigen::LDLT<Matrix6,Eigen::Lower> ldlt(h);
    if(ldlt.info()!=Eigen::Success || !ldlt.isPositive()) return false;
    const auto pivots=ldlt.vectorD();
    if(!pivots.allFinite() || (pivots.array()<=0).any()) return false;
    value=pivots.array().log().sum();
    return std::isfinite(value);
}
struct Factor {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    Observation identity;
    const ClassifiedObservation* original=nullptr;
    std::unique_ptr<g2o::OptimizableGraph::Edge> privateEdge;
    g2o::OptimizableGraph::Edge* edge=nullptr;
    Matrix6 information=Matrix6::Zero();
    bool candidate=false, geometry=false, positiveDepth=false;
    double threshold=0, invSigma2=0, chi2=0, rho1=0, incrementDifference=0;
    unsigned forms=0, errors=0, jacobians=0;
    std::size_t traceIndex=std::numeric_limits<std::size_t>::max();
};
template<class Base> class CapturedEdge final : public Base {
    Factor& factor_;
    bool& solving_;
    Report& report_;
    const bool captureDuringSolve_;
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    CapturedEdge(Factor& factor, bool& solving, Report& report,bool captureDuringSolve)
        :factor_(factor),solving_(solving),report_(report),captureDuringSolve_(captureDuringSolve) { ++report_.nativeFactorsConstructed; }
    ~CapturedEdge() override { ++report_.nativeFactorsDestroyed; }
    void computeError() override {
        if(solving_) ++factor_.errors;
        Base::computeError();
    }
    void linearizeOplus() override {
        if(solving_) ++factor_.jacobians;
        Base::linearizeOplus();
    }
    void constructQuadraticForm() override {
        // The native LM Hessian must still be assembled exactly as before.
        // The extra J^T rho1 Omega J extraction is only consumed by pre-solve
        // evaluation/selection/checks, never by LM's damping or acceptance.
        if(solving_ && !captureDuringSolve_) {
            Base::constructQuadraticForm(); ++factor_.forms;
            ++report_.fastQuadraticCalls; return;
        }
        ++report_.fullQuadraticCallbacks;
        const auto* v=static_cast<const g2o::VertexSE3Expmap*>(this->vertex(0));
        const Matrix6 before=v->A();
        Eigen::Vector3d rho(this->chi2(),1,0);
        if(this->robustKernel()) this->robustKernel()->robustify(this->chi2(),rho);
        const auto& j=this->jacobianOplusXi();
        // Extraction INSIDE the actual native quadratic-form callback.
        factor_.information.noalias()=j.transpose()*(rho[1]*this->information())*j;
        factor_.rho1=rho[1];
        Base::constructQuadraticForm();
        factor_.incrementDifference=(v->A()-before-factor_.information).cwiseAbs().maxCoeff();
        ++factor_.forms;
    }
};
struct Graph {
    // Private edges transfer exactly once to g2o. Inactive candidate edges stay
    // in its allocation arena, never in activeEdges() during recovery solves.
    // Factor metadata outlives the graph and its captured edge callbacks.
    std::vector<std::unique_ptr<Factor>> factors;
    g2o::SparseOptimizer optimizer;
    g2o::OptimizationAlgorithmLevenberg* algorithm=nullptr;
    g2o::VertexSE3Expmap* pose=nullptr;
    bool solving=false;
    bool captureDuringSolve=false;
    explicit Graph(bool capture):captureDuringSolve(capture) {
        auto* block=new g2o::BlockSolver_6_3(
            new g2o::LinearSolverDense<g2o::BlockSolver_6_3::PoseMatrixType>);
        algorithm=new g2o::OptimizationAlgorithmLevenberg(block);
        optimizer.setAlgorithm(algorithm);
        std::unique_ptr<g2o::VertexSE3Expmap> vertex(new g2o::VertexSE3Expmap);
        vertex->setId(0); vertex->setFixed(false);
        Require(optimizer.addVertex(vertex.get()),"IBGPR_VERTEX_ADD_FAILED");
        pose=vertex.release();
    }
    void CommitArena() {
        for(auto& f:factors) {
            Stage("before_edge_registration");
            bool added=false;
            try { added=optimizer.addEdge(f->edge); }
            catch(...) {
                if(optimizer.edges().count(f->edge)) f->privateEdge.release();
                throw;
            }
            // addEdge may insert before reporting parameter/cache resolution failure.
            if(optimizer.edges().count(f->edge)) f->privateEdge.release();
            Require(added,"IBGPR_EDGE_ADD_FAILED");
            f->edge->setLevel(1);
            Stage("after_edge_registration");
        }
    }
    void Deactivate() {
        for(auto& f:factors) f->edge->setLevel(1);
    }
    void Add(Factor& f) { f.edge->setLevel(0); }
    void Evaluate() {
        Require(optimizer.initializeOptimization(0),"IBGPR_EVALUATION_EMPTY");
        Require(algorithm->init() && algorithm->buildLinearStructure(),"IBGPR_STRUCTURE_FAILED");
        optimizer.computeActiveErrors();
        // Bundled BlockSolver returns false unconditionally; inspect native callbacks.
        algorithm->solver()->buildSystem();
    }
};
template<class Edge> void Prepare(Edge* e, Factor& f, Graph& graph,
                                 const Eigen::Vector3d& world, Frame& frame) {
    e->setVertex(0,graph.pose); e->setId(static_cast<int>(f.identity.feature));
    e->Xw=world; e->fx=frame.fx; e->fy=frame.fy; e->cx=frame.cx; e->cy=frame.cy;
    std::unique_ptr<g2o::RobustKernelHuber> kernel(new g2o::RobustKernelHuber);
    // Preserve the legacy float delta exactly, not a higher-precision replacement.
    const float delta=f.identity.stereo ? std::sqrt(7.815) : std::sqrt(5.991);
    kernel->setDelta(delta); e->setRobustKernel(kernel.release());
}
bool Geometry(Factor& f) {
    bool depth=false;
    if(f.identity.stereo) depth=static_cast<g2o::EdgeStereoSE3ProjectXYZOnlyPose*>(f.edge)->isDepthPositive();
    else depth=static_cast<g2o::EdgeSE3ProjectXYZOnlyPose*>(f.edge)->isDepthPositive();
    f.positiveDepth=depth;
    f.edge->computeError(); f.chi2=f.edge->chi2();
    return depth && std::isfinite(f.chi2) && f.chi2>=0;
}
bool Inlier(const Factor& f) {
    // Legacy PoseOptimization classifies a float chi2 against float thresholds.
    return static_cast<float>(f.chi2)<=static_cast<float>(f.threshold);
}
bool ShapeValid(const Frame& frame) {
    if(frame.N<0 || frame.mvpMapPoints.size()!=static_cast<std::size_t>(frame.N)
       || frame.mvbOutlier.size()!=static_cast<std::size_t>(frame.N)
       || frame.mvKeysUn.size()<static_cast<std::size_t>(frame.N)
       || frame.mvuRight.size()<static_cast<std::size_t>(frame.N)
       || !std::isfinite(frame.fx) || !std::isfinite(frame.fy) || frame.fx<=0 || frame.fy<=0
       || !std::isfinite(frame.cx) || !std::isfinite(frame.cy)
       || frame.mTcw.rows!=4 || frame.mTcw.cols!=4 || frame.mTcw.type()!=CV_32F
       || !cv::checkRange(frame.mTcw)) return false;
    return true;
}
bool Gather(Frame& frame, Graph& graph, Report& report, const ResidualProvenance& source, BasePolicy policy) {
    DiagnosticStage("gather_begin");
    if(!ShapeValid(frame) || source.FrameAddress()!=&frame || source.FrameId()!=frame.mnId
       || source.Observations().size()!=static_cast<std::size_t>(frame.N)) {
        DiagnosticFailure("GATHER_FRAME_OR_PROVENANCE_SHAPE",static_cast<std::size_t>(-1));
        report.status="ASSOCIATION_CHANGED"; return false;
    }
    for(int r=0;r<4;++r) for(int c=0;c<4;++c)
        if(frame.mTcw.at<float>(r,c)!=source.InputPose()[4*r+c]) {
            DiagnosticFailure("GATHER_INPUT_POSE_CHANGED",static_cast<std::size_t>(-1));
            report.status="ASSOCIATION_CHANGED"; ++report.associationRejected; return false;
        }
    // Same existing object-read boundary as legacy PoseOptimization. This does
    // NOT establish a new Map lifetime/revision or enable physical reclamation.
    std::unique_lock<std::mutex> guard(MapPoint::mGlobalMutex);
    std::set<std::uint64_t> seen;
    std::set<Observation> seenBaseObservations;
    std::set<std::uint64_t> originalBasePoints;
    for(const auto& record:source.Observations())
        if(record.bound && record.classified && record.level==0)
            originalBasePoints.insert(record.identity.point);
    for(int i=0; i<frame.N; ++i) {
        MapPoint* mp=frame.mvpMapPoints[i];
        const auto& record=source.Observations()[i];
        if(!record.bound) {
            if(mp) { DiagnosticFailure("GATHER_UNBOUND_NONNULL_SLOT",i); ++report.associationRejected; }
            continue;
        }
        if(!record.classified || mp!=record.association || !mp) {
            DiagnosticFailure(!record.classified?"GATHER_NOT_CLASSIFIED":(!mp?"GATHER_SLOT_CLEARED":"GATHER_ASSOCIATION_REPLACED"),i,record.identity.point);
            ++report.associationRejected; continue;
        }
        if(mp->isBad()) { DiagnosticFailure("GATHER_POINT_BAD",i,record.identity.point,mp->mnId); ++report.hardRejected; ++report.associationRejected; continue; }
        if(mp->GetReplaced()) { DiagnosticFailure("GATHER_POINT_REPLACED",i,record.identity.point,mp->mnId); ++report.hardRejected; ++report.associationRejected; continue; }
        if(mp->mnId!=record.identity.point) { DiagnosticFailure("GATHER_POINT_ID_CHANGED",i,record.identity.point,mp->mnId); ++report.associationRejected; continue; }
        const auto& key=frame.mvKeysUn[i];
        const bool stereo=frame.mvuRight[i]>=0;
        const bool valid=std::isfinite(key.pt.x) && std::isfinite(key.pt.y)
            && std::isfinite(frame.mvuRight[i]) && key.octave>=0
            && static_cast<std::size_t>(key.octave)<frame.mvInvLevelSigma2.size()
            && std::isfinite(frame.mvInvLevelSigma2[key.octave]) && frame.mvInvLevelSigma2[key.octave]>0
            && (!stereo || (std::isfinite(frame.mbf) && frame.mbf>0));
        if(!valid || !std::isfinite(record.classificationChi2)) {
            DiagnosticFailure("GATHER_OBSERVATION_OR_CLASSIFICATION_NONFINITE",i,record.identity.point,mp->mnId);
            ++report.invalid; continue;
        }
        const bool same=record.identity.feature==static_cast<std::size_t>(i)
            && record.identity.frame==frame.mnId && record.identity.stereo==stereo
            && key.pt.x==record.measurement[0] && key.pt.y==record.measurement[1]
            && (!stereo || frame.mvuRight[i]==record.measurement[2])
            && frame.fx==record.fx && frame.fy==record.fy && frame.cx==record.cx
            && frame.cy==record.cy && frame.mbf==record.bf
            && frame.mvInvLevelSigma2[key.octave]==record.octaveInformation;
        if(!same) { DiagnosticFailure("GATHER_OBSERVATION_IDENTITY_CHANGED",i,record.identity.point,mp->mnId); ++report.associationRejected; continue; }
        if(record.level==1 && originalBasePoints.count(record.identity.point)) {
            ++report.duplicates; continue;
        }
        const bool repeatedPoint=!seen.insert(mp->mnId).second;
        const bool fixedBase=policy==BasePolicy::OriginalInformationV1 && record.level==0;
        // Fixed A consists of original feature observations, not unique points.
        // Keep every original A measurement/Omega, including distinct slots
        // bound to the same point. Candidate and legacy point dedup stay intact.
        if(repeatedPoint && !fixedBase) { ++report.duplicates; continue; }
        if(fixedBase && !seenBaseObservations.insert(record.identity).second) {
            ++report.duplicates;
            report.status="BASE_SET_MISMATCH_ORIGINAL_FALLBACK"; return false;
        }
        std::unique_ptr<Factor> f(new Factor);
        f->identity=record.identity; f->original=&record;
        f->threshold=stereo?7.815f:5.991f; f->invSigma2=frame.mvInvLevelSigma2[key.octave];
        if(record.level!=0 && record.level!=1) { ++report.invalid; continue; }
        f->candidate=record.level==1;
        if(f->candidate && !(record.classificationChi2>static_cast<float>(f->threshold))) {
            ++report.invalid; continue;
        }
        const Eigen::Vector3d xyz(record.world[0],record.world[1],record.world[2]);
        if(stereo) {
            auto* e=new CapturedEdge<g2o::EdgeStereoSE3ProjectXYZOnlyPose>(*f,graph.solving,report,graph.captureDuringSolve);
            f->privateEdge.reset(e); f->edge=e; Prepare(e,*f,graph,xyz,frame); e->bf=frame.mbf;
            e->setMeasurement(Eigen::Vector3d(key.pt.x,key.pt.y,frame.mvuRight[i]));
            Eigen::Matrix3d omega=Eigen::Matrix3d::Identity()*f->invSigma2;
            if(!f->candidate && policy==BasePolicy::OriginalInformationV1)
                for(int r=0;r<3;++r) for(int c=0;c<3;++c) omega(r,c)=record.originalInformationMatrix[3*r+c];
            const Eigen::LDLT<Eigen::Matrix3d> decomposition(omega);
            if(!omega.allFinite() || !(omega.array()==omega.transpose().array()).all() ||
               decomposition.info()!=Eigen::Success || (decomposition.vectorD().array()<=0).any()) {
                report.status="INVALID_ORIGINAL_BASE_INFORMATION"; return false;
            }
            e->setInformation(omega);
        } else {
            auto* e=new CapturedEdge<g2o::EdgeSE3ProjectXYZOnlyPose>(*f,graph.solving,report,graph.captureDuringSolve);
            f->privateEdge.reset(e); f->edge=e; Prepare(e,*f,graph,xyz,frame);
            e->setMeasurement(Eigen::Vector2d(key.pt.x,key.pt.y));
            Eigen::Matrix2d omega=Eigen::Matrix2d::Identity()*f->invSigma2;
            if(!f->candidate && policy==BasePolicy::OriginalInformationV1)
                for(int r=0;r<2;++r) for(int c=0;c<2;++c) omega(r,c)=record.originalInformationMatrix[3*r+c];
            const Eigen::LDLT<Eigen::Matrix2d> decomposition(omega);
            if(!omega.allFinite() || !(omega.array()==omega.transpose().array()).all() ||
               decomposition.info()!=Eigen::Success || (decomposition.vectorD().array()<=0).any()) {
                report.status="INVALID_ORIGINAL_BASE_INFORMATION"; return false;
            }
            e->setInformation(omega);
        }
        graph.factors.push_back(std::move(f));
    }
    DiagnosticStage("gather_end");
    if(report.associationRejected>0) { report.status="ASSOCIATION_CHANGED"; return false; }
    if(policy==BasePolicy::OriginalInformationV1) {
        const auto expected=std::count_if(source.Observations().begin(),source.Observations().end(),
            [](const ClassifiedObservation& r){return r.bound && r.classified && r.level==0;});
        const auto actual=std::count_if(graph.factors.begin(),graph.factors.end(),
            [](const std::unique_ptr<Factor>& f){return !f->candidate;});
        if(actual!=expected) { report.status="BASE_SET_MISMATCH_ORIGINAL_FALLBACK"; return false; }
    }
    return true;
}
// Finite feasible marginal-gain greedy. Every accepted set is checked against
// logdet(H_A + sum Lambda) - logdet(H_A), not rounded summed marginal gains.
void Select(const Matrix6& base, const std::vector<Factor*>& pool, double budget,
            RoundTrace& trace, Matrix6& current, std::vector<Factor*>& selected,bool profile=false) {
    current=base;
    Require(LogDet(base,trace.baseLogDet),"BASE_NOT_SPD");
    double currentLog=trace.baseLogDet;
    ScopeNs candidateWork(profile && !pool.empty(),trace.candidateGreedyNs);
    std::vector<Factor*> remaining=pool;
    std::sort(remaining.begin(),remaining.end(),[](Factor* a,Factor* b){return a->identity<b->identity;});
    while(!remaining.empty()) {
        std::size_t best=remaining.size(); double bestMarginal=0, bestLog=0;
        for(std::size_t i=0; i<remaining.size(); ++i) {
            double nextLog=0;
            if(!LogDet(current+remaining[i]->information,nextLog)) continue;
            const double total=nextLog-trace.baseLogDet, marginal=nextLog-currentLog;
            if(!std::isfinite(total) || !std::isfinite(marginal)
               || total<0 || total>budget || marginal<=0) continue;
            if(best==remaining.size() || marginal>bestMarginal) {
                best=i; bestMarginal=marginal; bestLog=nextLog;
            }
        }
        if(best==remaining.size()) break;
        Factor* factor=remaining[best]; selected.push_back(factor);
        auto& record=trace.factors.at(factor->traceIndex);
        record.selected=true; record.gainAtAcceptance=bestMarginal;
        record.totalGainAtAcceptance=bestLog-trace.baseLogDet;
        current+=factor->information; currentLog=bestLog;
        remaining.erase(remaining.begin()+best);
    }
    trace.finalLogDet=currentLog; trace.gain=currentLog-trace.baseLogDet;
    Require(trace.gain>=0 && trace.gain<=budget,"BUDGET_CHECK_FAILED");
}
} // namespace

#ifdef IBGPR_B29_TEST_HOOKS
void SetStageHook(const std::function<void(const char*)>& hook) { stageHook=hook; }
void SetPoseStageHook(const std::function<void(unsigned,g2o::VertexSE3Expmap&)>& hook) { poseStageHook=hook; }
#endif

void OriginalClassificationReady() { Stage("after_original_classification"); }

bool RecoveryAdmissionConfigured() {
    const char* mode=std::getenv("ORB_SLAM2_IBGPR_POSE");
    if(!mode || (std::strcmp(mode,"ON") && std::strcmp(mode,"1"))) return false;
    const char* raw=std::getenv("ORB_SLAM2_IBGPR_BUDGET_NATS");
    if(!raw) return false;
    const int saved=errno;errno=0;char* end=nullptr;
    const double budget=std::strtod(raw,&end);
    const bool admitted=end!=raw && *end=='\0' && errno!=ERANGE && std::isfinite(budget) && budget>0;
    errno=saved;return admitted;
}

bool ValidateOriginalInput(Frame* frame, Report& report) {
    if(!frame || !ShapeValid(*frame)) { DiagnosticFailure("INPUT_FRAME_SHAPE",static_cast<std::size_t>(-1)); report.status="INVALID_FRAME"; return false; }
    std::unique_lock<std::mutex> guard(MapPoint::mGlobalMutex);
    DiagnosticStage("input_validation_begin");
    const auto pose=Converter::toSE3Quat(frame->mTcw);
    for(int i=0;i<frame->N;++i) {
        auto* mp=frame->mvpMapPoints[i]; if(!mp) continue;
        if(mp->isBad()) {
            DiagnosticFailure("INPUT_POINT_BAD",i,mp->mnId,mp->mnId);
            ++report.hardRejected; report.status="INVALID_ORIGINAL_INPUT"; return false;
        }
        if(mp->GetReplaced()) {
            DiagnosticFailure("INPUT_POINT_REPLACED",i,mp->mnId,mp->mnId);
            ++report.hardRejected; report.status="INVALID_ORIGINAL_INPUT"; return false;
        }
        const auto& key=frame->mvKeysUn[i];
        const bool stereo=frame->mvuRight[i]>=0;
        cv::Mat world=mp->GetWorldPos();
        if(!std::isfinite(key.pt.x) || !std::isfinite(key.pt.y) || !std::isfinite(frame->mvuRight[i])
           || key.octave<0 || static_cast<std::size_t>(key.octave)>=frame->mvInvLevelSigma2.size()
           || !std::isfinite(frame->mvInvLevelSigma2[key.octave]) || frame->mvInvLevelSigma2[key.octave]<=0
           || (stereo && (!std::isfinite(frame->mbf) || frame->mbf<=0))
           || world.rows!=3 || world.cols!=1 || world.type()!=CV_32F || !cv::checkRange(world)) {
            DiagnosticFailure("INPUT_OBSERVATION_OR_WORLD_INVALID",i,mp->mnId,mp->mnId);
            ++report.invalid; report.status="INVALID_ORIGINAL_INPUT"; return false;
        }
        const Eigen::Vector3d camera=pose.map(Eigen::Vector3d(world.at<float>(0),world.at<float>(1),world.at<float>(2)));
        if(!camera.allFinite() || camera.z()==0) {
            DiagnosticFailure("INPUT_CAMERA_NONFINITE_OR_ZERO_DEPTH",i,mp->mnId,mp->mnId);
            ++report.invalid; report.status="INVALID_ORIGINAL_INPUT"; return false;
        }
        DiagnosticCheckpoint("accepted_by_input_checks",i,mp->mnId);
    }
    DiagnosticStage("input_validation_end");
    return true;
}

bool Run(Frame*, double budget, Report& report, int&) {
    if(!std::isfinite(budget) || budget<=0) { report.status="INVALID_BUDGET"; return false; }
    report.status="MISSING_ORIGINAL_CLASSIFICATION";
    return false;
}

// This internal path can solve a counterfactual without publishing anything.
// All graph input is the same authenticated original ResidualProvenance.
static bool Solve(Frame* frame, double budgetNats, Report& report, int& inliers,
         const ResidualProvenance& source,BasePolicy policy,bool baseOnly,bool commit,bool recoveryRequired,Solution* output) {
    ScopeNs total(report.profileEnabled,report.backendNs);
    report.experimentArm=baseOnly?"BASE_ONLY":"FULL";
    report.basePolicy=PolicyName(policy);
    report.fastQuadraticCallbacks=!EnvIs("ORB_SLAM2_IBGPR_QUADRATIC_AUDIT","FULL");
    Require(frame!=nullptr,"NULL_FRAME");
    Require(std::isfinite(budgetNats) && budgetNats>0,"INVALID_BUDGET");
    ++report.runCalls;
    const bool compactTrace=!EnvIs("ORB_SLAM2_IBGPR_THREE_ARM_AUDIT","1") && EnvIs("ORB_SLAM2_IBGPR_COMPACT_TRACE","1");
    const bool reuseNativeBase=EnvIs("ORB_SLAM2_IBGPR_REUSE_NATIVE_BASE","1");
    report.abortRound.enabled=EnvIs("ORB_SLAM2_IBGPR_ABORT_DIAGNOSTICS","1");
    Graph graph(!report.fastQuadraticCallbacks);
    {
        ScopeNs gather(report.profileEnabled,Phase(report,ProfilePhase::Gather));
        if(!Gather(*frame,graph,report,source,policy)) return false;
    }
    if(std::none_of(graph.factors.begin(),graph.factors.end(),
                    [](const std::unique_ptr<Factor>& f){return f->candidate;})) {
        report.status="EMPTY_CANDIDATE_POOL"; return false;
    }
    graph.pose->setEstimate(source.Pose());
    graph.CommitArena();
    std::vector<bool> outliers(frame->N,true);
    for(unsigned round=0; round<4; ++round) {
#ifdef IBGPR_B29_TEST_HOOKS
        if(poseStageHook) poseStageHook(round,*graph.pose);
#endif
        RoundTrace trace; trace.round=round;
        std::vector<Factor*> base, pool;
        {
        ScopeNs geometry(report.profileEnabled,Phase(report,ProfilePhase::Geometry));
        const auto beforePose=graph.pose->estimate().to_homogeneous_matrix();
        for(int i=0;i<16;++i)trace.poseBefore[i]=beforePose(i/4,i%4);
        trace.factors.resize(compactTrace ? std::count_if(graph.factors.begin(),graph.factors.end(),
            [](const std::unique_ptr<Factor>& f){return f->candidate;}) : frame->N);
        std::size_t nextCandidateTrace=0;
        for(auto& owner:graph.factors) {
            Factor& f=*owner; f.forms=f.errors=f.jacobians=0;
            if(round==3) f.edge->setRobustKernel(nullptr); // same fourth-round unrobust solve
            {
                ScopeNs candidateGeometry(report.profileEnabled && f.candidate,trace.candidateGeometryNs);
                f.geometry=Geometry(f) && ((!f.candidate && policy==BasePolicy::LegacyRawOctave) || Inlier(f));
                // Fixed A is never silently reduced or promoted to C.
                if(!f.candidate && !f.geometry && policy==BasePolicy::OriginalInformationV1) {
                    report.status="BASE_GEOMETRY_INVALID_ORIGINAL_FALLBACK"; return false;
                }
            }
            f.traceIndex=compactTrace ? (f.candidate?nextCandidateTrace++:std::numeric_limits<std::size_t>::max()) : f.identity.feature;
            if(f.traceIndex!=std::numeric_limits<std::size_t>::max()) {
            auto& r=trace.factors[f.traceIndex]; r.observation=f.identity;
            r.originalClassified=f.original->classified; r.originalLevel=f.original->level;
            r.originalRound=f.original->classificationRound; r.originalChi2=f.original->classificationChi2;
            r.candidate=f.candidate; r.geometry=f.geometry; r.chi2=f.chi2;
            r.octaveInformation=f.invSigma2;
            r.positiveDepth=f.positiveDepth;
            r.finiteResidual=std::isfinite(f.chi2) && f.chi2>=0;
            r.residualAccepted=r.finiteResidual && static_cast<float>(f.chi2)<=static_cast<float>(f.threshold);
            r.originalInformation=f.original->originalInformation;
            r.originalInformationScale=r.originalInformation/f.invSigma2;
            const int dimension=f.identity.stereo?3:2;
            for(int row=0;row<dimension;++row) for(int col=0;col<dimension;++col)
                r.measurementInformation[3*row+col]=f.identity.stereo
                    ? static_cast<g2o::EdgeStereoSE3ProjectXYZOnlyPose*>(f.edge)->information()(row,col)
                    : static_cast<g2o::EdgeSE3ProjectXYZOnlyPose*>(f.edge)->information()(row,col);
            }
            if(!f.geometry) continue;
            (f.candidate?pool:base).push_back(&f);
        }
        Require(base.size()>=3,"BASE_TOO_SMALL");
        }
        const bool keepNativeBase=reuseNativeBase && pool.empty();
        Matrix6 baseH;
        {
        ScopeNs information(report.profileEnabled,Phase(report,ProfilePhase::Information));
        for(auto* f:base) graph.Add(*f);
        graph.Evaluate();
        baseH=graph.pose->A(); // actual native BASE graph, no candidates/damping
        if(!keepNativeBase)graph.Deactivate();
        if(!pool.empty()) {
            ScopeNs candidateInformation(report.profileEnabled,trace.candidateInformationNs);
            for(auto* f:pool) graph.Add(*f);
            graph.Evaluate(); // same actual candidate edges; no pose solve here
            graph.Deactivate();
        }
        for(auto& owner:graph.factors) {
            Factor& f=*owner; if(!f.geometry) continue;
            Require(f.forms>0 && f.information.allFinite() && std::isfinite(f.rho1)
                    && f.rho1>=0,"INVALID_NATIVE_CONTRIBUTION");
            if(f.traceIndex==std::numeric_limits<std::size_t>::max())continue;
            auto& r=trace.factors[f.traceIndex];
            r.information=Values(f.information); r.rho1=f.rho1;
            r.nativeIncrementDifference=f.incrementDifference;
            r.nativeForms=f.forms;
        }
        trace.base=base.size(); trace.eligible=pool.size();
        trace.baseInformation=Values(baseH);
        trace.rawAsymmetry=(baseH-baseH.transpose()).cwiseAbs().maxCoeff();
        }
        Matrix6 finalH; std::vector<Factor*> selected;
        {
        ScopeNs selection(report.profileEnabled,Phase(report,ProfilePhase::Selection));
        // Explicit experiment arm only: A/C/weights/iterations are unchanged;
        // the only intervention is that the recovery set S must be empty.
        const std::vector<Factor*> emptyPool;
        Select(baseH,baseOnly?emptyPool:pool,budgetNats,trace,finalH,selected,report.profileEnabled);
        }
        trace.finalInformation=Values(finalH); trace.recovered=selected.size();
        Stage("after_selection");
        {
        ScopeNs nativeCheck(report.profileEnabled,Phase(report,ProfilePhase::NativeCheck));
        if(!keepNativeBase) {
            for(auto* f:base) graph.Add(*f);
            for(auto* f:selected) graph.Add(*f);
            Require(graph.optimizer.initializeOptimization(0),"RECOVERY_GRAPH_EMPTY");
        } else {
            Require(pool.empty() && selected.empty(),"NATIVE_REUSE_WITH_RECOVERY_FORBIDDEN");
            const auto& active=graph.optimizer.activeEdges();
            Require(active.size()==base.size(),"NATIVE_REUSE_SET_CHANGED");
            for(std::size_t i=0;i<base.size();++i)
                Require(active[i]==base[i]->edge && active[i]->level()==0,"NATIVE_REUSE_EDGE_CHANGED");
            const auto samePose=graph.pose->estimate().to_homogeneous_matrix();
            for(int i=0;i<16;++i)Require(samePose(i/4,i%4)==trace.poseBefore[i],"NATIVE_REUSE_POSE_CHANGED");
        }
        trace.active=graph.optimizer.activeEdges().size();
        Require(trace.active==base.size()+selected.size(),"ACTIVE_SET_MISMATCH");
        // Recheck the ACTUAL active graph's native undamped matrix as well as
        // the decision sum. Roundoff never licenses a budget overshoot.
        // For an unchanged, already assembled native BASE graph, this reads
        // its actual g2o A directly. A recovered/changed graph is always rebuilt.
        if(!keepNativeBase)graph.Evaluate();
        const Matrix6 nativeH=graph.pose->A();
        trace.nativeActiveInformation=Values(nativeH);
        trace.nativeAssemblyDifference=(nativeH-finalH).cwiseAbs().maxCoeff();
        Require(LogDet(nativeH,trace.nativeLogDet),"ACTIVE_GRAPH_NOT_SPD");
        trace.nativeGain=trace.nativeLogDet-trace.baseLogDet;
        Require(trace.nativeGain>=0 && trace.nativeGain<=budgetNats,"ACTIVE_GRAPH_BUDGET_FAILED");
        }
        Stage("before_optimize");
        {
        ScopeNs solve(report.profileEnabled,Phase(report,ProfilePhase::Solve));
        graph.solving=true;
        ++report.onOptimizeCalls;
        trace.actualIterations=graph.optimizer.optimize(10);
        graph.solving=false;
        Require(trace.actualIterations>0,"OPTIMIZE_FAILED");
        }
        Stage("after_optimize");
        {
        ScopeNs classify(report.profileEnabled,Phase(report,ProfilePhase::Classification));
        Require(graph.pose->estimate().to_homogeneous_matrix().allFinite(),"NONFINITE_POSE");
        for(auto& owner:graph.factors) {
            Factor& f=*owner;
            if(f.traceIndex!=std::numeric_limits<std::size_t>::max()) {
                auto& r=trace.factors[f.traceIndex];
                r.solveErrors=f.errors; r.solveJacobians=f.jacobians;
            }
            const bool active=f.edge->level()==0;
            const bool valid=Geometry(f) && Inlier(f);
            if(!f.candidate && policy==BasePolicy::OriginalInformationV1 && (!active || !valid)) {
                // Read-only capture after the original failure decision. Allocation
                // failures affect completeness only, never the original fallback.
                if(report.abortRound.enabled) try {
                    AbortRoundDiagnostic a; a.enabled=true;
                    a.failed=f.identity; a.active=active; a.valid=valid;
                    a.positiveDepth=f.positiveDepth;
                    a.originalChi2=f.original->classificationChi2;
                    a.currentChi2=f.chi2; a.threshold=f.threshold;
                    a.trace=trace;
                    const auto pose=graph.pose->estimate().to_homogeneous_matrix();
                    for(int i=0;i<16;++i) a.pose[i]=pose(i/4,i%4);
                    // Counters are already computed by the solver; do not evaluate
                    // any additional edge or advance classification for diagnostics.
                    for(const auto& item:graph.factors) {
                        if(item->traceIndex!=std::numeric_limits<std::size_t>::max()) {
                            auto& ft=a.trace.factors[item->traceIndex];
                            ft.solveErrors=item->errors; ft.solveJacobians=item->jacobians;
                        }
                    }
                    for(const auto& item:graph.factors) {
                        ++a.finalChecksCompleted; if(item.get()==&f) break;
                    }
                    a.present=true; report.abortRound=std::move(a);
                } catch(...) {report.abortRound.captureFailed=true;}
                report.status="BASE_FINAL_INVALID_ORIGINAL_FALLBACK"; return false;
            }
            outliers[f.identity.feature]=!active || !valid;
            // Geometry and ON residuals NEVER issue original level-1 provenance.
        }
        graph.Deactivate();
        const auto afterPose=graph.pose->estimate().to_homogeneous_matrix();
        for(int i=0;i<16;++i)trace.poseAfter[i]=afterPose(i/4,i%4);
        report.rounds.push_back(std::move(trace));
        }
        if(report.rounds.back().active<10) break;
        // ON relinearizes at the just-solved pose, not at a stale initial pose.
    }
    // Snapshot actual completed private values before publication policy.
    // This does not solve again, change a level/weight, or write the Frame.
    if(commit && !baseOnly && EnvIs("ORB_SLAM2_IBGPR_PAIRED_AUDIT","1")) {
        const auto matrix=graph.pose->estimate().to_homogeneous_matrix();
        std::array<double,16> numericPose{};
        for(int i=0;i<16;++i)numericPose[i]=static_cast<float>(matrix(i/4,i%4));
        DiagnosticPairedPlusValues(numericPose,outliers);
    }
    // No surviving recovery edge means there is no recovery result to publish.
    // Leave the actual Frame untouched and reuse this same invocation's already
    // solved original estimate via OriginalPoseBridge's existing fallback.
    if(commit && !baseOnly && recoveryRequired &&
       (report.rounds.empty() ||
        std::none_of(report.rounds.back().factors.begin(),report.rounds.back().factors.end(),
                     [&outliers](const FactorTrace& factor) {
            return factor.selected && factor.observation.feature<outliers.size() &&
                   !outliers[factor.observation.feature];
        }))) {
        report.status="NO_FINAL_RECOVERY_ORIGINAL_FALLBACK";
        return false;
    }
    Stage("before_commit");
    ScopeNs committing(report.profileEnabled,Phase(report,ProfilePhase::Commit));
    cv::Mat result=Converter::toCvMat(graph.pose->estimate());
    inliers=std::count(outliers.begin(),outliers.end(),false);
    if(output) {
        for(int i=0;i<16;++i)output->pose[i]=result.at<float>(i/4,i%4);
        output->outliers=outliers;output->inliers=inliers;output->valid=true;
    }
    if(commit) {
        frame->SetPose(result); frame->mvbOutlier=outliers;
        ++report.onFrameCommits;
    }
    report.completed=true; report.status="COMPLETED";
    return true;
}
// B34 observer only. Both counterfactuals own their graphs; neither can commit.
// Shared prelude = this invocation's one real original classifier/solve.
// Invocation input is T0; both recovery stages start at its solved T_original.
static void AuditThreeArms(Frame* frame,double budget,Report& report,const ResidualProvenance& source,BasePolicy policy,
                           const CounterfactualArm* sharedBase=nullptr) {
    auto& audit=report.threeArm;audit.requested=true;audit.budgetNats=budget;
    ScopeNs duration(true,audit.durationNs);
    for(int i=0;i<16;++i) audit.invocationInput[i]=source.InputPose()[i];
    const cv::Mat original=Converter::toCvMat(source.Pose());
    for(int i=0;i<16;++i)audit.originalPose[i]=audit.recoverySeed[i]=original.at<float>(i/4,i%4);
    const cv::Mat before=frame->mTcw.clone();const auto outliers=frame->mvbOutlier;
    auto unchanged=[&] {
        if(frame->mnId!=source.FrameId() || frame->N!=static_cast<int>(source.Observations().size()) || frame->mvbOutlier!=outliers || frame->mTcw.size()!=before.size() || frame->mTcw.type()!=before.type())return false;
        for(int i=0;i<16;++i)if(frame->mTcw.at<float>(i/4,i%4)!=before.at<float>(i/4,i%4))return false;
        for(std::size_t i=0;i<source.Observations().size();++i)
            if(frame->mvpMapPoints[i]!=source.Observations()[i].association)return false;
        return true;
    };
    auto solve=[&](bool baseOnly,CounterfactualArm& arm) {
        Report local;local.profileEnabled=true;Solution result;int count=0;
        {
            ScopeNs elapsed(true,arm.durationNs);
            try { arm.solved=Solve(frame,budget,local,count,source,policy,baseOnly,false,false,&result); }
            catch(const std::exception& error){local.status=std::string("EXCEPTION:")+error.what();}
        }
        arm.status=local.status;arm.inliers=count;arm.optimizes=local.onOptimizeCalls;
        arm.commits=local.onFrameCommits;arm.constructed=local.nativeFactorsConstructed;
        arm.destroyed=local.nativeFactorsDestroyed;arm.phaseNs=local.phaseNs;
        arm.pose=result.pose;arm.outliers=std::move(result.outliers);arm.rounds=std::move(local.rounds);
    };
    if(sharedBase){audit.base=*sharedBase;audit.baseReused=true;}else solve(true,audit.base);
    if(!unchanged()){audit.status="INVALID_BASE_STATE_MUTATION";return;}
    Stage("b34_base_complete");
    solve(false,audit.plus);
    audit.isolated=unchanged() && audit.base.commits==0 && audit.plus.commits==0 &&
        audit.base.constructed==audit.base.destroyed && audit.plus.constructed==audit.plus.destroyed;
    if(!audit.isolated){audit.status="INVALID_ISOLATION";return;}
    if(!audit.base.solved || !audit.plus.solved){audit.status="INVALID_NO_PAIRED_ESTIMATE";return;}
    const auto& b=audit.base.rounds;const auto& f=audit.plus.rounds;
    audit.sameBase=b.size()==f.size() && !b.empty();
    for(std::size_t i=0;i<std::min(b.size(),f.size());++i) {
        std::vector<const FactorTrace*> ba,fa;
        for(const auto& x:b[i].factors)if(x.originalClassified && !x.candidate && x.geometry)ba.push_back(&x);
        for(const auto& x:f[i].factors)if(x.originalClassified && !x.candidate && x.geometry)fa.push_back(&x);
        if(ba.size()!=fa.size() || b[i].base!=f[i].base || ba.size()!=b[i].base){audit.sameBase=false;continue;}
        for(std::size_t j=0;j<ba.size();++j) {
            const auto& x=*ba[j];const auto& y=*fa[j];
            if(x.observation<y.observation || y.observation<x.observation ||
               x.octaveInformation!=y.octaveInformation || x.measurementInformation!=y.measurementInformation || x.originalLevel!=0 || y.originalLevel!=0)
                audit.sameBase=false;
        }
    }
    audit.sameFirstLinearization=!b.empty() && !f.empty() &&
        b[0].poseBefore==f[0].poseBefore && b[0].baseInformation==f[0].baseInformation;
    bool empty=true;for(const auto& q:f)empty=empty && q.recovered==0;
    audit.emptySExact=empty && audit.base.pose==audit.plus.pose && audit.base.outliers==audit.plus.outliers && audit.base.inliers==audit.plus.inliers;
    audit.valid=audit.sameBase && audit.sameFirstLinearization && (!empty || audit.emptySExact);
    audit.status=audit.valid?"VALID_SHARED_PRELUDE":"INVALID_BASE_OR_LINEARIZATION_MISMATCH";
}

// Diagnostic histories are owned values only, never lifetime credentials.
// They do not participate in candidate qualification, weighting or selection.
static void CaptureCandidateDiagnostics(Frame& frame,const ResidualProvenance& source,Report& report) {
    struct History {DiagnosticObservation latest,previous;bool hasPrevious=false;};
    static thread_local std::map<std::uint64_t,History> history;
    static thread_local std::string run;
    static thread_local std::uint64_t lastFrame=0;
    const char* runRaw=std::getenv("IBGPR_RUN_ID");const std::string now=runRaw?runRaw:"";
    if(now!=run || frame.mnId<lastFrame){history.clear();run=now;}
    lastFrame=frame.mnId;
    for(auto it=history.begin();it!=history.end();) {
        if(it->second.latest.identity.frame+2<frame.mnId)it=history.erase(it);else ++it;
    }
    const auto pose=source.Pose().to_homogeneous_matrix();
    // Same global -> per-point read order as original input validation/Gather.
    // Caller still supplies the existing Tracking MapUpdate lifetime boundary.
    std::unique_lock<std::mutex> guard(MapPoint::mGlobalMutex);
    for(const auto& record:source.Observations()) {
        if(!record.bound || !record.classified)continue;
        DiagnosticObservation value;value.identity=record.identity;value.level=record.level;
        value.world=record.world;value.measurement=record.measurement;
        value.camera={{record.fx,record.fy,record.cx,record.cy,record.bf}};
        value.originalChi2=record.classificationChi2;value.octaveInformation=record.octaveInformation;
        value.originalInformation=record.originalInformation;
        for(int i=0;i<16;++i)value.originalPose[i]=pose(i/4,i%4);
        const auto slot=record.identity.feature;
        if(record.level==1 && slot<frame.mvpMapPoints.size() && frame.mvpMapPoints[slot]==record.association) {
            auto* point=frame.mvpMapPoints[slot];
            if(point && !point->isBad() && !point->GetReplaced() && point->mnId==record.identity.point) {
                const auto belief=point->GetDynamicBelief();
                value.dynamicProbability=belief.dynamic_probability;value.uncertainty=belief.uncertainty;
                value.persistence=belief.conflict_persistence;value.lastObservationFrame=belief.last_observation_frame;
                value.beliefObservationCount=belief.observation_count;value.pointObservations=point->Observations();
                const cv::Mat descriptor=point->GetDescriptor();
                if(frame.mDescriptors.type()==CV_8U && frame.mDescriptors.rows>static_cast<int>(slot) &&
                   descriptor.type()==CV_8U && descriptor.rows==1 && descriptor.cols==frame.mDescriptors.cols)
                    value.descriptorHamming=static_cast<int>(cv::norm(frame.mDescriptors.row(slot),descriptor,cv::NORM_HAMMING));
                value.metadataCaptured=true;
            }
        }
        auto found=history.find(value.identity.point);
        if(record.level==1) {
            CandidateDiagnostic context;context.current=value;
            if(found!=history.end()) {
                if(found->second.latest.identity.frame!=frame.mnId){context.previous=found->second.latest;context.hasPreviousFrame=true;}
                else if(found->second.hasPrevious){context.previous=found->second.previous;context.hasPreviousFrame=true;}
            }
            report.candidateDiagnostics.push_back(std::move(context));
        }
        auto& stored=history[value.identity.point];
        if(found!=history.end() && stored.latest.identity.frame!=frame.mnId){stored.previous=stored.latest;stored.hasPrevious=true;}
        stored.latest=std::move(value);
    }
}
static std::vector<double> ExplicitAuditBudgets(const char* raw,double invocationBudget) {
    std::vector<double> values;const char* cursor=raw;
    while(cursor && *cursor) {
        errno=0;char* end=nullptr;const double value=std::strtod(cursor,&end);
        Require(end!=cursor && errno!=ERANGE && std::isfinite(value) && value>0 &&
                (*end==',' || *end=='\0'),"INVALID_EXPLICIT_AUDIT_GRID");
        Require(values.size()<8 && (values.empty() || value>values.back()),"INVALID_AUDIT_GRID_ORDER");
        values.push_back(value);
        if(*end=='\0')break;
        cursor=end+1;Require(*cursor!='\0',"INVALID_AUDIT_GRID_TRAILING_SEPARATOR");
    }
    Require(!values.empty() && values.back()==invocationBudget,"AUDIT_GRID_MUST_END_AT_EXPLICIT_INVOCATION_BUDGET");
    return values;
}

bool Run(Frame* frame,double budgetNats,Report& report,int& inliers,
         const ResidualProvenance& source) {
    if(frame && frame->mTemporalCopyAdmission.active &&
       !TrackingTemporaryMapPoints::CurrentThreadCoversActiveTemporarySlots(frame->mvpMapPoints))
        throw std::logic_error("IB-GPR temporary Frame reader is not admitted");
    const char* arm=std::getenv("ORB_SLAM2_IBGPR_ABLATION");
    Require(!arm || !*arm || !std::strcmp(arm,"FULL") || !std::strcmp(arm,"BASE_ONLY") || !std::strcmp(arm,"ORIGINAL_ONLY"),"INVALID_EXPERIMENT_ARM");
    const char* baseRaw=std::getenv("ORB_SLAM2_IBGPR_BASE_POLICY");
    Require(!baseRaw || !std::strcmp(baseRaw,"ORIGINAL_INFORMATION_V1") ||
            !std::strcmp(baseRaw,"LEGACY_RAW_OCTAVE"),"INVALID_BASE_POLICY");
    const BasePolicy basePolicy=baseRaw && !std::strcmp(baseRaw,"LEGACY_RAW_OCTAVE")
        ? BasePolicy::LegacyRawOctave : BasePolicy::OriginalInformationV1;
    report.basePolicy=PolicyName(basePolicy);
    const char* recoveryTiming=std::getenv("ORB_SLAM2_IBGPR_RECOVERY_TIMING");
    if(recoveryTiming && !std::strcmp(recoveryTiming,"ORIGINAL_CHECKPOINT_V2")) {
        report.status="STRICT_M09_V2_DISABLED";
        return false;
    }
    if(recoveryTiming && std::strcmp(recoveryTiming,"FINAL_ONLY_V1")) {
        report.status="INVALID_RECOVERY_TIMING";
        return false;
    }
    const bool baseOnly=arm && !std::strcmp(arm,"BASE_ONLY");
    const char* policy=std::getenv("ORB_SLAM2_IBGPR_COMMIT_POLICY");
    Require(!policy || !*policy || !std::strcmp(policy,"RECOVERY_REQUIRED") ||
            !std::strcmp(policy,"LEGACY_BASE_COMMIT"),"INVALID_COMMIT_POLICY");
    const bool recoveryRequired=!policy || std::strcmp(policy,"LEGACY_BASE_COMMIT")!=0;
    report.profileEnabled=EnvIs("ORB_SLAM2_IBGPR_PROFILE","1");
    if(EnvIs("ORB_SLAM2_IBGPR_THREE_ARM_AUDIT","1")) {
        // An audit must not choose the production outcome. Only ORIGINAL_ONLY
        // may host it; unknown combinations are explicit invalid diagnostics.
        report.threeArm.requested=true;
        if(!arm || std::strcmp(arm,"ORIGINAL_ONLY"))report.threeArm.status="INVALID_HOST_REQUIRES_ORIGINAL_ONLY";
        else try {
            const char* grid=std::getenv("ORB_SLAM2_IBGPR_AUDIT_BUDGET_GRID");
            if(grid) {
                const auto budgets=ExplicitAuditBudgets(grid,budgetNats);
                CaptureCandidateDiagnostics(*frame,source,report);
                for(double value:budgets) {
                    Report local;
                    const CounterfactualArm* shared=report.budgetAudits.empty()?nullptr:&report.budgetAudits.front().base;
                    AuditThreeArms(frame,value,local,source,basePolicy,shared);
                    report.budgetAudits.push_back(std::move(local.threeArm));
                }
                report.threeArm=report.budgetAudits.back();
            } else AuditThreeArms(frame,budgetNats,report,source,basePolicy);
        }
             catch(const std::exception& error) {report.threeArm.status=std::string("INVALID_AUDIT_EXCEPTION:")+error.what();}
    }
    if(arm && !std::strcmp(arm,"ORIGINAL_ONLY")) {
        // Explicit control: retain ON admission/preparation/producer ordering,
        // then commit the already solved original estimate without recovery.
        report.experimentArm="ORIGINAL_ONLY";
        report.status="ORIGINAL_ONLY_CONTROL";
        return false;
    }
    const bool paired=!baseOnly && EnvIs("ORB_SLAM2_IBGPR_PAIRED_AUDIT","1");
    report.pairedRequested=paired;
    Report counterfactual;Solution without,with;bool pairedSucceeded=false;
    if(paired) {
        report.pairedObservationCount=source.Observations().size();
        for(int i=0;i<16;++i)report.pairedInitialPose[i]=source.InputPose()[i];
        counterfactual.profileEnabled=report.profileEnabled;
        try {
            DiagnosticStage("paired_counterfactual_begin");
            int ignored=0;
            const bool solved=Solve(frame,budgetNats,counterfactual,ignored,source,basePolicy,true,false,false,&without);
            report.pairedStatus=counterfactual.status;
            Stage("paired_base_complete");
            pairedSucceeded=solved && without.valid;
        } catch(const std::exception& error) {
            report.pairedStatus=std::string("COUNTERFACTUAL_EXCEPTION:")+error.what();
        }
        report.pairedBaseOptimizes=counterfactual.onOptimizeCalls;
        report.pairedBaseCommits=counterfactual.onFrameCommits;
        report.pairedBaseConstructed=counterfactual.nativeFactorsConstructed;
        report.pairedBaseDestroyed=counterfactual.nativeFactorsDestroyed;
        report.pairedNoCommit=counterfactual.onFrameCommits==0;
        Require(report.pairedNoCommit,"COUNTERFACTUAL_COMMIT_FORBIDDEN");
        const auto sourceMatrix=source.Pose().to_homogeneous_matrix();
        std::array<double,16> originalNumeric{},seedNumeric{};
        for(int i=0;i<16;++i) {
            seedNumeric[i]=sourceMatrix(i/4,i%4);
            originalNumeric[i]=static_cast<float>(seedNumeric[i]);
        }
        DiagnosticPairedBaseValues(counterfactual,without.pose,without.outliers,
                                   without.inliers,pairedSucceeded && without.valid,originalNumeric,seedNumeric);
        DiagnosticStage("paired_counterfactual_end");
    }
    const bool ok=Solve(frame,budgetNats,report,inliers,source,basePolicy,baseOnly,true,recoveryRequired,paired?&with:nullptr);
    bool originalFallback=false;
    if(paired && !ok && report.status=="NO_FINAL_RECOVERY_ORIGINAL_FALLBACK") {
        const cv::Mat original=Converter::toCvMat(source.Pose());
        for(int i=0;i<16;++i)with.pose[i]=original.at<float>(i/4,i%4);
        with.outliers=frame->mvbOutlier;with.inliers=report.originalLevel0;with.valid=true;
        originalFallback=true;report.pairedStatus+="_FULL_ORIGINAL_FALLBACK";
    }
    if(paired && pairedSucceeded && (ok || originalFallback) && without.valid && with.valid) {
        report.pairedCompleted=true;report.pairedBasePose=without.pose;report.pairedFullPose=with.pose;
        report.pairedBaseInliers=without.inliers;report.pairedFullInliers=with.inliers;
        bool empty=true;for(const auto& q:report.rounds)empty=empty && q.recovered==0;
        report.pairedEmptySIdentical=empty && without.pose==with.pose && without.outliers==with.outliers && without.inliers==with.inliers;
    }
    return ok;
}
}} // namespace ORB_SLAM2::IBGPRPose
