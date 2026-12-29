#include "IBGPRPreGraphValueCapture.h" // PG12_ADDED
#include "IBGPRInvocationDiagnostics.h"
#include "IBGPRPoseBackend.h"
#include "Optimizer.h"
#include "Frame.h"
#include <atomic>
#include <algorithm>
#include <array>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <sstream>
#include <iomanip>
#include <thread>
#include <memory>
#include <exception>
#include <cmath>
namespace ORB_SLAM2 { namespace IBGPRPose {
namespace {
bool Enabled() noexcept {const char* e=std::getenv("ORB_SLAM2_IBGPR_INVOCATION_DIAGNOSTICS");return e && std::strcmp(e,"1")==0;}
std::atomic<std::uint64_t> calls{0},mutations{0},lost{0},mutationDrops{0};
thread_local const char* caller="Unspecified";
struct RingEntry {
 std::atomic_flag busy=ATOMIC_FLAG_INIT;
 std::atomic<std::uint64_t> sequence{0},point{0},replacement{0},thread{0};
 std::atomic<const char*> operation{nullptr},producer{nullptr};
};
constexpr std::size_t RingSize=8192;
std::array<RingEntry,RingSize> ring;
struct Mark {const char* phase;std::size_t slot;std::uint64_t point,clock;};
struct Failure {const char* reason;std::size_t slot;std::uint64_t expected,observed,clock;};
struct ProbeSummary {
 std::uint64_t calls=0,slowA=0,slowC=0,fastA=0,fastC=0,ns=0,verified=0,mismatched=0,eligible=0;
};
struct State {
 std::uint64_t ordinal=0,frame=0,start=0;double timestamp=0;int n=0;
 std::chrono::steady_clock::time_point started=std::chrono::steady_clock::now();
 std::string run,mode,budget;const char* site="Unspecified";
 CounterfactualArm privateBase;
 bool privateBaseCaptured=false,privatePlusCaptured=false;
 std::array<double,16> originalPose{},recoverySeed{},privatePlusPose{};
 std::vector<bool> privatePlusOutliers;
 int privatePlusInliers=0;
 ProbeSummary probe;const char* probeOrder=nullptr;
 std::vector<Mark> marks;std::vector<Failure> failures;bool error=false;
};
thread_local State* current=nullptr;
thread_local std::vector<Mark>* preparation=nullptr;
#ifdef IBGPR_B29_TEST_HOOKS
thread_local std::function<void(const char*)> producerHook;
#endif
thread_local std::vector<std::string> completed;
std::string Quote(const std::string& v){std::ostringstream s;s<<'"';for(unsigned char c:v){switch(c){case '"':s<<"\\\"";break;case '\\':s<<"\\\\";break;case '\n':s<<"\\n";break;case '\r':s<<"\\r";break;case '\t':s<<"\\t";break;default:if(c<32)s<<"\\u"<<std::hex<<std::setw(4)<<std::setfill('0')<<unsigned(c)<<std::dec;else s<<c;}}s<<'"';return s.str();}
const char* Env(const char* key){auto* v=std::getenv(key);return v?v:"";}
const char* Disposition(PoseOptimizationDisposition d){switch(d){case PoseOptimizationDisposition::OriginalResult:return "OriginalResult";case PoseOptimizationDisposition::RecoveryCommitted:return "RecoveryCommitted";case PoseOptimizationDisposition::OriginalFallbackCommitted:return "OriginalFallbackCommitted";case PoseOptimizationDisposition::InputRejected:return "InputRejected";default:return "NoEstimate";}}
std::uint64_t Thread() noexcept {return static_cast<std::uint64_t>(std::hash<std::thread::id>()(std::this_thread::get_id()));}

void AuditPose(std::ostream& o,const std::array<double,16>& a){o<<'[';for(int i=0;i<16;++i){if(i)o<<',';if(std::isfinite(a[i]))o<<a[i];else o<<"null";}o<<']';}
void AuditArm(std::ostream& o,const CounterfactualArm& a){
 o<<"{\"status\":"<<Quote(a.status)<<",\"solved\":"<<(a.solved?"true":"false")<<",\"inliers\":"<<a.inliers<<",\"optimizes\":"<<a.optimizes<<",\"commits\":"<<a.commits<<",\"constructed\":"<<a.constructed<<",\"destroyed\":"<<a.destroyed<<",\"duration_ns\":"<<a.durationNs<<",\"pose\":";AuditPose(o,a.pose);
 o<<",\"phase_ns\":[";for(std::size_t i=0;i<a.phaseNs.size();++i){if(i)o<<',';o<<a.phaseNs[i];}o<<"],\"rounds\":[";bool rc=false;
 for(const auto& r:a.rounds){if(rc)o<<',';rc=true;o<<"{\"round\":"<<r.round<<",\"base\":"<<r.base<<",\"eligible\":"<<r.eligible<<",\"recovered\":"<<r.recovered<<",\"active\":"<<r.active<<",\"iterations\":"<<r.actualIterations<<",\"gain\":"<<r.gain<<",\"native_gain\":"<<r.nativeGain<<",\"pose_before\":";AuditPose(o,r.poseBefore);o<<",\"pose_after\":";AuditPose(o,r.poseAfter);
 o<<",\"candidate_geometry_ns\":"<<r.candidateGeometryNs<<",\"candidate_information_ns\":"<<r.candidateInformationNs<<",\"candidate_greedy_ns\":"<<r.candidateGreedyNs<<",\"base_information\":[";for(int i=0;i<36;++i){if(i)o<<',';o<<r.baseInformation[i];}o<<"],\"selection_status\":"<<Quote(r.recovered?"SELECTED":(r.eligible?"NO_FEASIBLE_POSITIVE_MARGINAL_WITHIN_BUDGET":"NO_ELIGIBLE_GEOMETRY"))<<",\"base_identities\":[";bool c=false;for(const auto& x:r.factors)if(x.originalClassified && !x.candidate && x.geometry){if(c)o<<',';c=true;o<<'['<<x.observation.frame<<','<<x.observation.point<<','<<x.observation.feature<<','<<x.observation.stereo<<','<<x.octaveInformation<<']';}o<<"],\"selected\":[";c=false;
 for(const auto& x:r.factors)if(x.selected){if(c)o<<',';c=true;o<<"{\"slot\":"<<x.observation.feature<<",\"point\":"<<x.observation.point<<",\"stereo\":"<<(x.observation.stereo?"true":"false")<<",\"original_level\":"<<x.originalLevel<<",\"original_classified\":"<<(x.originalClassified?"true":"false")<<",\"geometry\":"<<(x.geometry?"true":"false")<<",\"positive_depth\":"<<(x.positiveDepth?"true":"false")<<",\"chi2\":"<<x.chi2<<",\"solve_errors\":"<<x.solveErrors<<",\"solve_jacobians\":"<<x.solveJacobians<<'}';}o<<"]}";
 }o<<"],\"last_selected_final_inliers\":[";bool fc=false;if(!a.rounds.empty())for(const auto& f:a.rounds.back().factors)if(f.selected){if(fc)o<<',';fc=true;o<<"{\"slot\":"<<f.observation.feature<<",\"inlier\":"<<((f.observation.feature<a.outliers.size()&&!a.outliers[f.observation.feature])?"true":"false")<<'}';}o<<"]}";
}


void Finite(std::ostream& o,double x){if(std::isfinite(x))o<<x;else o<<"null";}
void DiagnosticValue(std::ostream& o,const DiagnosticObservation& v){
 o<<"{\"frame\":"<<v.identity.frame<<",\"point\":"<<v.identity.point<<",\"slot\":"<<v.identity.feature<<",\"stereo\":"<<(v.identity.stereo?"true":"false")<<",\"level\":"<<v.level<<",\"classification_chi2\":";Finite(o,v.originalChi2);
 o<<",\"octave_information\":";Finite(o,v.octaveInformation);o<<",\"original_information\":";Finite(o,v.originalInformation);
 o<<",\"metadata_captured\":"<<(v.metadataCaptured?"true":"false")<<",\"p\":";Finite(o,v.dynamicProbability);o<<",\"u\":";Finite(o,v.uncertainty);o<<",\"h\":";Finite(o,v.persistence);
 o<<",\"belief_last_frame\":"<<v.lastObservationFrame<<",\"belief_count\":"<<v.beliefObservationCount<<",\"point_observations_weighted\":"<<v.pointObservations<<",\"descriptor_hamming\":"<<v.descriptorHamming<<",\"world\":[";
 for(int i=0;i<3;++i){if(i)o<<',';Finite(o,v.world[i]);}o<<"],\"measurement\":[";for(int i=0;i<3;++i){if(i)o<<',';Finite(o,v.measurement[i]);}o<<"],\"camera\":[";for(int i=0;i<5;++i){if(i)o<<',';Finite(o,v.camera[i]);}o<<"],\"original_pose\":";AuditPose(o,v.originalPose);o<<'}';
}
void GridAudit(std::ostream& o,const ThreeArmAudit& a){
 o<<"{\"budget_nats\":"<<a.budgetNats<<",\"valid\":"<<(a.valid?"true":"false")<<",\"isolated\":"<<(a.isolated?"true":"false")<<",\"same_base\":"<<(a.sameBase?"true":"false")<<",\"same_first_linearization\":"<<(a.sameFirstLinearization?"true":"false")<<",\"empty_s_exact\":"<<(a.emptySExact?"true":"false")<<",\"base_reused\":"<<(a.baseReused?"true":"false")<<",\"status\":"<<Quote(a.status)<<",\"duration_ns\":"<<a.durationNs<<",\"shared_invocation_input\":";AuditPose(o,a.invocationInput);o<<",\"shared_recovery_seed\":";AuditPose(o,a.recoverySeed);o<<",\"original_pose\":";AuditPose(o,a.originalPose);o<<",\"base\":";AuditArm(o,a.base);o<<",\"plus\":";AuditArm(o,a.plus);o<<'}';
}


bool LiveSameBase(const std::vector<RoundTrace>& b,const std::vector<RoundTrace>& f) {
 if(b.empty() || b.size()!=f.size())return false;
 for(std::size_t k=0;k<b.size();++k) {
  if(b[k].base!=f[k].base)return false;
  std::size_t bi=0,fi=0,count=0;
  while(true) {
   while(bi<b[k].factors.size() && !(b[k].factors[bi].originalClassified && !b[k].factors[bi].candidate && b[k].factors[bi].geometry))++bi;
   while(fi<f[k].factors.size() && !(f[k].factors[fi].originalClassified && !f[k].factors[fi].candidate && f[k].factors[fi].geometry))++fi;
   const bool be=bi==b[k].factors.size(),fe=fi==f[k].factors.size();
   if(be || fe){if(be!=fe)return false;break;}
   const auto& x=b[k].factors[bi++];const auto& y=f[k].factors[fi++];
   if(x.observation<y.observation || y.observation<x.observation ||
      x.originalLevel!=0 || y.originalLevel!=0 ||
      x.measurementInformation!=y.measurementInformation ||
      x.octaveInformation!=y.octaveInformation)return false;
   ++count;
  }
  if(count!=b[k].base)return false;
 }
 return true;
}
void LiveRounds(std::ostream& o,const std::vector<RoundTrace>& rounds) {
 o<<'[';bool comma=false;
 for(const auto& r:rounds) {
  if(comma)o<<',';comma=true;
  o<<"{\"round\":"<<r.round<<",\"base\":"<<r.base<<",\"eligible\":"<<r.eligible
   <<",\"recovered\":"<<r.recovered<<",\"active\":"<<r.active<<",\"iterations\":"<<r.actualIterations
   <<",\"gain\":"<<r.gain<<",\"native_gain\":"<<r.nativeGain<<",\"pose_before\":";
  AuditPose(o,r.poseBefore);o<<",\"pose_after\":";AuditPose(o,r.poseAfter);
  o<<",\"base_information\":[";for(int i=0;i<36;++i){if(i)o<<',';o<<r.baseInformation[i];}
  o<<"],\"actual_base\":[";bool ac=false;
  for(const auto& f:r.factors)if(f.originalClassified && !f.candidate && f.geometry) {
   if(ac)o<<',';ac=true;
   o<<"{\"frame\":"<<f.observation.frame<<",\"point\":"<<f.observation.point
    <<",\"slot\":"<<f.observation.feature<<",\"stereo\":"<<(f.observation.stereo?"true":"false")
    <<",\"original_level\":"<<f.originalLevel<<",\"omega\":[";
   for(int i=0;i<9;++i){if(i)o<<',';o<<f.measurementInformation[i];}o<<"]}";
  }
  o<<"],\"selected\":[";bool sc=false;
  for(const auto& f:r.factors)if(f.selected) {
   if(sc)o<<',';sc=true;
   o<<"{\"slot\":"<<f.observation.feature<<",\"point\":"<<f.observation.point
    <<",\"stereo\":"<<(f.observation.stereo?"true":"false")<<",\"original_level\":"<<f.originalLevel
    <<",\"original_classified\":"<<(f.originalClassified?"true":"false")
    <<",\"positive_depth\":"<<(f.positiveDepth?"true":"false")
    <<",\"geometry\":"<<(f.geometry?"true":"false")<<",\"solve_errors\":"<<f.solveErrors
    <<",\"solve_jacobians\":"<<f.solveJacobians<<'}';
  }o<<"]}";
 }o<<']';
}
void LivePair(std::ostream& o,const State& s,const Report& r,const PoseOptimizationResult& result) {
 if(!r.pairedRequested)return;
 const bool baseOK=s.privateBaseCaptured && s.privateBase.solved && s.privateBase.commits==0 &&
                   s.privateBase.constructed==s.privateBase.destroyed;
 const bool plusOK=s.privatePlusCaptured && !r.rounds.empty() &&
                   (r.status=="COMPLETED" || r.status=="NO_FINAL_RECOVERY_ORIGINAL_FALLBACK");
 const bool same=baseOK && plusOK && LiveSameBase(s.privateBase.rounds,r.rounds);
 const bool first=baseOK && plusOK && !s.privateBase.rounds.empty() &&
                  s.privateBase.rounds[0].poseBefore==r.rounds[0].poseBefore &&
                  s.privateBase.rounds[0].baseInformation==r.rounds[0].baseInformation;
 const bool seed=first && r.rounds[0].poseBefore==s.recoverySeed;
 bool empty=true;for(const auto& q:r.rounds)empty=empty && q.recovered==0;
 const bool exact=baseOK && plusOK && empty && s.privateBase.pose==s.privatePlusPose &&
                  s.privateBase.outliers==s.privatePlusOutliers && s.privateBase.inliers==s.privatePlusInliers;
 const bool valid=baseOK && plusOK && same && first && seed && (!empty || exact) &&
                  !r.invalid && !r.associationRejected && r.nativeFactorsConstructed==r.nativeFactorsDestroyed;
 const bool committed=r.onFrameCommits==1 && result.disposition==PoseOptimizationDisposition::RecoveryCommitted;
 const char* status=!baseOK?"INVALID_PRIVATE_BASE":!plusOK?"INVALID_PRIVATE_PLUS":!same?"INVALID_A_OR_OMEGA":
                    !first?"INVALID_FIRST_LINEARIZATION":!seed?"INVALID_SOURCE_SEED":
                    (empty&&!exact)?"INVALID_EMPTY_S":!valid?"INVALID_INPUT_OR_RESOURCE":
                    empty?"VALID_EMPTY_S_PRIVATE_COMPARISON":committed?"VALID_COMMITTED_RECOVERY":"VALID_PRIVATE_ONLY_NOT_PUBLISHED";
 o<<",\"live_pair\":{\"schema\":1,\"requested\":true,\"status\":"<<Quote(status)
  <<",\"private_comparison_valid\":"<<(valid?"true":"false")
  <<",\"recovery_gain_eligible\":"<<((valid&&!empty&&committed)?"true":"false")
  <<",\"same_ordered_A_and_omega\":"<<(same?"true":"false")
  <<",\"same_first_linearization\":"<<(first?"true":"false")
  <<",\"source_seed_matches\":"<<(seed?"true":"false")
  <<",\"empty_S\":"<<(empty?"true":"false")<<",\"empty_S_private_exact\":"<<(exact?"true":"false")
  <<",\"base_commits\":"<<s.privateBase.commits<<",\"base_constructed\":"<<s.privateBase.constructed
  <<",\"base_destroyed\":"<<s.privateBase.destroyed<<",\"base_captured\":"<<(s.privateBaseCaptured?"true":"false")
  <<",\"plus_captured\":"<<(s.privatePlusCaptured?"true":"false")<<",\"base_inliers\":"<<s.privateBase.inliers
  <<",\"plus_inliers\":"<<s.privatePlusInliers<<",\"original_inliers\":"<<r.originalLevel0
  <<",\"published_disposition\":"<<Quote(Disposition(result.disposition))
  <<",\"published_recovery_commits\":"<<r.onFrameCommits<<",\"shared_invocation_input\":";
 AuditPose(o,r.pairedInitialPose);o<<",\"recovery_seed\":";AuditPose(o,s.recoverySeed);
 o<<",\"original_pose\":";if(s.privateBaseCaptured)AuditPose(o,s.originalPose);else o<<"null";
 o<<",\"private_base_pose\":";if(baseOK)AuditPose(o,s.privateBase.pose);else o<<"null";
 o<<",\"private_plus_pose\":";if(plusOK)AuditPose(o,s.privatePlusPose);else o<<"null";
 o<<",\"private_plus_outliers\":[";for(std::size_t i=0;i<s.privatePlusOutliers.size();++i){if(i)o<<',';o<<(s.privatePlusOutliers[i]?"true":"false");}
 o<<"],\"base_rounds\":";LiveRounds(o,s.privateBase.rounds);o<<",\"plus_rounds\":";LiveRounds(o,r.rounds);o<<'}';
}

void ProbeJson(std::ostream& o,const State& s) {
 const auto& p=s.probe;
 o<<",\"window_probe\":{\"order\":"<<Quote(s.probeOrder?s.probeOrder:"NOT_RUN")
  <<",\"calls\":"<<p.calls<<",\"slow_A_calls\":"<<p.slowA<<",\"slow_C_calls\":"<<p.slowC
  <<",\"fast_A_calls\":"<<p.fastA<<",\"fast_C_calls\":"<<p.fastC<<",\"ns\":"<<p.ns
  <<",\"verified\":"<<p.verified<<",\"mismatched\":"<<p.mismatched<<",\"eligible\":"<<p.eligible<<'}';
}

void AbortDiagnosticJson(std::ostream& o,const State& s,const Report& r) {
 const auto& a=r.abortRound;
 o<<",\"completed_rounds_count\":"<<r.rounds.size();
 o<<",\"abort_round\":{\"enabled\":"<<(a.enabled?"true":"false")
  <<",\"present\":"<<(a.present?"true":"false")<<",\"completeness\":"
  <<Quote(a.captureFailed?"CAPTURE_FAILED":(a.present?"COMPLETE_PRE_ABORT_DIAGNOSTICS":(r.status=="BASE_FINAL_INVALID_ORIGINAL_FALLBACK"?"DISABLED":"NOT_APPLICABLE")));
 if(a.present) {
  o<<",\"diagnostic_ordinal\":"<<s.ordinal<<",\"frame\":"<<a.failed.frame<<",\"slot\":"<<a.failed.feature<<",\"point\":"<<a.failed.point
   <<",\"reason\":\"BASE_FINAL_INVALID_ORIGINAL_FALLBACK\",\"round\":"<<a.trace.round<<",\"round_completed\":false,\"early_terminated\":true"
   <<",\"active\":"<<(a.active?"true":"false")<<",\"valid\":"<<(a.valid?"true":"false")<<",\"positive_depth\":"<<(a.positiveDepth?"true":"false")
   <<",\"failed_inactive\":"<<(!a.active?"true":"false")<<",\"failed_geometry_or_inlier\":"<<(!a.valid?"true":"false")
   <<",\"original_chi2\":";if(std::isfinite(a.originalChi2))o<<a.originalChi2;else o<<"null";
  o<<",\"current_chi2\":";if(std::isfinite(a.currentChi2))o<<a.currentChi2;else o<<"null";
  o<<",\"threshold\":"<<a.threshold<<",\"final_checks_completed\":"<<a.finalChecksCompleted
   <<",\"pose_stage\":\"AFTER_OPTIMIZE_BEFORE_FALLBACK\",\"pose\":";AuditPose(o,a.pose);
  o<<",\"pre_solve_pose\":";AuditPose(o,a.trace.poseBefore);
  o<<",\"base\":"<<a.trace.base<<",\"eligible\":"<<a.trace.eligible<<",\"recovered\":"<<a.trace.recovered<<",\"gain\":"<<a.trace.gain<<",\"native_gain\":"<<a.trace.nativeGain;
  o<<",\"candidate_final_classification_complete\":false,\"candidates\":[";bool sep=false;
  for(const auto& f:a.trace.factors) if(f.candidate) {
   if(sep)o<<',';sep=true;
   o<<"{\"slot\":"<<f.observation.feature<<",\"point\":"<<f.observation.point<<",\"stereo\":"<<(f.observation.stereo?"true":"false")
    <<",\"geometry\":"<<(f.geometry?"true":"false")<<",\"selected\":"<<(f.selected?"true":"false")
    <<",\"positive_depth\":"<<(f.positiveDepth?"true":"false")<<",\"finite_residual\":"<<(f.finiteResidual?"true":"false")<<",\"residual_accepted\":"<<(f.residualAccepted?"true":"false")
    <<",\"residual_stage\":\"PRE_SOLVE\",\"chi2\":";if(std::isfinite(f.chi2))o<<f.chi2;else o<<"null";
   o<<",\"original_chi2\":";if(std::isfinite(f.originalChi2))o<<f.originalChi2;else o<<"null";
   o<<",\"original_scale\":"<<f.originalInformationScale<<",\"octave_information\":"<<f.octaveInformation<<",\"original_information\":"<<f.originalInformation
    <<",\"original_level\":"<<f.originalLevel<<",\"native_forms\":"<<f.nativeForms<<",\"solve_errors\":"<<f.solveErrors<<",\"solve_jacobians\":"<<f.solveJacobians<<'}';
  }o<<']';
 }o<<'}';
}

std::string Serialize(const State& s,const PoseOptimizationResult& result,const Report& r){
 const auto computeNs=std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now()-s.started).count();
 const char* level=std::getenv("ORB_SLAM2_IBGPR_DIAGNOSTIC_LEVEL");
 const bool summary=level && std::strcmp(level,"SUMMARY")==0;
 std::ostringstream o;o<<std::setprecision(17)<<"{\"schema\":1,\"diagnostic_ordinal\":"<<s.ordinal<<",\"identity_scope\":\"PROCESS_LOCAL_DIAGNOSTIC_ONLY\",\"run_id\":"<<(s.run.empty()?"null":Quote(s.run))<<",\"map_revision\":null,\"map_incarnation\":null,\"frame\":"<<s.frame<<",\"timestamp\":";
 if(std::isfinite(s.timestamp))o<<s.timestamp;else o<<"null";
 o<<",\"N\":"<<s.n<<",\"caller\":"<<Quote(s.site)<<",\"mode\":"<<Quote(s.mode)<<",\"budget_raw\":"<<Quote(s.budget)<<",\"mutation_start\":"<<s.start<<",\"mutation_events_dropped\":"<<mutationDrops.load()<<",\"mutation_ring_capacity\":"<<RingSize<<",\"mutation_end\":"<<mutations.load()<<",\"thread_token\":"<<Thread()<<",\"status\":"<<Quote(r.status)<<",\"disposition\":"<<Quote(Disposition(result.disposition))<<",\"inliers\":"<<result.inliers<<",\"unwinding\":"<<(std::uncaught_exception()?"true":"false")<<",\"diagnostic_error\":"<<(s.error?"true":"false")<<",\"run_calls\":"<<r.runCalls<<",\"on_optimizes\":"<<r.onOptimizeCalls<<",\"on_commits\":"<<r.onFrameCommits<<",\"original_optimizes\":"<<r.originalOptimizeCalls<<",\"original_level0\":"<<r.originalLevel0<<",\"original_level1\":"<<r.originalLevel1<<",\"association_rejected\":"<<r.associationRejected<<",\"hard_rejected\":"<<r.hardRejected<<",\"invalid\":"<<r.invalid<<",\"duplicates\":"<<r.duplicates<<",\"native_constructed\":"<<r.nativeFactorsConstructed<<",\"native_destroyed\":"<<r.nativeFactorsDestroyed;
 o<<",\"stages\":[";bool comma=false;for(const auto& m:s.marks)if(m.slot==static_cast<std::size_t>(-1)){if(comma)o<<',';comma=true;o<<"{\"phase\":"<<Quote(m.phase)<<",\"mutation_clock\":"<<m.clock<<'}';}o<<"]";
 o<<",\"prepared_slots\":[";comma=false;
 for(const auto& m:s.marks)if(!std::strncmp(m.phase,"producer_removed_",17)){if(comma)o<<',';comma=true;o<<"{\"reason\":"<<Quote(m.phase)<<",\"slot\":"<<m.slot<<",\"point\":"<<m.point<<",\"mutation_clock\":"<<m.clock<<'}';}o<<"]";
 o<<",\"failures\":[";comma=false;
 for(const auto& f:s.failures){if(comma)o<<',';comma=true;o<<"{\"reason\":"<<Quote(f.reason)<<",\"slot\":";if(f.slot==static_cast<std::size_t>(-1))o<<"null";else o<<f.slot;
 const bool expectedKnown=f.slot!=static_cast<std::size_t>(-1) && std::strcmp(f.reason,"GATHER_UNBOUND_NONNULL_SLOT");
 const bool observedKnown=expectedKnown && (!std::strncmp(f.reason,"INPUT_",6) || !std::strcmp(f.reason,"GATHER_POINT_BAD") || !std::strcmp(f.reason,"GATHER_POINT_REPLACED") || !std::strcmp(f.reason,"GATHER_POINT_ID_CHANGED") || !std::strcmp(f.reason,"GATHER_OBSERVATION_OR_CLASSIFICATION_NONFINITE") || !std::strcmp(f.reason,"GATHER_OBSERVATION_IDENTITY_CHANGED"));
 o<<",\"expected_point\":"<<(expectedKnown?std::to_string(f.expected):"null")<<",\"observed_point\":"<<(observedKnown?std::to_string(f.observed):"null")<<",\"mutation_clock\":"<<f.clock<<",\"checkpoints\":[";bool mc=false;
 for(const auto& m:s.marks)if(m.slot==f.slot&&m.slot!=static_cast<std::size_t>(-1)){if(mc)o<<',';mc=true;o<<"{\"phase\":"<<Quote(m.phase)<<",\"point\":"<<m.point<<",\"mutation_clock\":"<<m.clock<<'}';}o<<"],\"recent_mutations\":[";bool ec=false;
 for(auto& e:ring){if(e.busy.test_and_set()){continue;}auto seq=e.sequence.load();auto id=e.point.load();auto rep=e.replacement.load();auto thread=e.thread.load();auto op=e.operation.load();auto producer=e.producer.load();e.busy.clear();if(!seq || f.slot==static_cast<std::size_t>(-1) || !std::strcmp(f.reason,"GATHER_UNBOUND_NONNULL_SLOT") || id!=f.expected)continue;
 if(ec)o<<',';ec=true;o<<"{\"sequence\":"<<seq<<",\"point\":"<<id<<",\"replacement\":"<<rep<<",\"operation\":"<<Quote(op?op:"unknown")<<",\"producer\":"<<Quote(producer?producer:"unknown")<<",\"thread_token\":"<<thread<<'}';}o<<"]}";
 }o<<"],\"original_classification\":[";comma=false;for(const auto& t:r.originalClassification){if(summary)continue;if(comma)o<<',';comma=true;o<<"{\"slot\":"<<t.observation.feature<<",\"point\":"<<t.observation.point<<",\"stereo\":"<<(t.observation.stereo?"true":"false")<<",\"level\":"<<t.level<<",\"round\":"<<t.round<<",\"chi2\":";if(std::isfinite(t.chi2))o<<t.chi2;else o<<"null";o<<'}';}o<<"],\"rounds\":[";comma=false;
 for(const auto& t:r.rounds){if(comma)o<<',';comma=true;o<<"{\"round\":"<<t.round<<",\"base\":"<<t.base<<",\"eligible\":"<<t.eligible<<",\"recovered\":"<<t.recovered<<",\"active\":"<<t.active<<",\"iterations\":"<<t.actualIterations<<",\"gain\":"<<t.gain<<",\"native_gain\":"<<t.nativeGain<<",\"selected\":[";bool fc=false;for(const auto& f:t.factors)if(f.selected){if(fc)o<<',';fc=true;o<<"{\"slot\":"<<f.observation.feature<<",\"point\":"<<f.observation.point<<",\"original_level\":"<<f.originalLevel<<",\"gain\":"<<f.gainAtAcceptance<<",\"stereo\":"<<(f.observation.stereo?"true":"false")<<",\"original_classified\":"<<(f.originalClassified?"true":"false")<<",\"original_round\":"<<f.originalRound<<",\"chi2\":"<<f.chi2<<",\"original_chi2\":"<<f.originalChi2<<",\"positive_depth\":"<<(f.positiveDepth?"true":"false")<<",\"geometry\":"<<(f.geometry?"true":"false")<<",\"solve_errors\":"<<f.solveErrors<<",\"solve_jacobians\":"<<f.solveJacobians<<'}';}o<<"],\"pose_before\":[";for(int i=0;i<16;++i){if(i)o<<',';o<<t.poseBefore[i];}o<<"],\"pose_after\":[";for(int i=0;i<16;++i){if(i)o<<',';o<<t.poseAfter[i];}o<<"]";
 const char* detail=std::getenv("ORB_SLAM2_IBGPR_CANDIDATE_DIAGNOSTICS");
 if(!summary && detail && std::strcmp(detail,"1")==0){
  o<<",\"candidates\":[";bool cc=false;
  for(const auto& f:t.factors)if(f.candidate){
   if(cc)o<<',';cc=true;o<<"{\"slot\":"<<f.observation.feature<<",\"point\":"<<f.observation.point<<",\"stereo\":"<<(f.observation.stereo?"true":"false")<<",\"positive_depth\":"<<(f.positiveDepth?"true":"false")<<",\"finite_residual\":"<<(f.finiteResidual?"true":"false")<<",\"residual_accepted\":"<<(f.residualAccepted?"true":"false")<<",\"geometry\":"<<(f.geometry?"true":"false")<<",\"selected\":"<<(f.selected?"true":"false")<<",\"chi2\":";
   if(std::isfinite(f.chi2))o<<f.chi2;else o<<"null";
   o<<",\"original_chi2\":";if(std::isfinite(f.originalChi2))o<<f.originalChi2;else o<<"null";
   o<<",\"octave_information\":"<<f.octaveInformation<<",\"original_information\":"<<f.originalInformation<<",\"original_scale\":"<<f.originalInformationScale<<",\"original_level\":"<<f.originalLevel<<",\"native_forms\":"<<f.nativeForms<<",\"solve_errors\":"<<f.solveErrors<<",\"solve_jacobians\":"<<f.solveJacobians<<'}';
  }o<<']';
 }o<<'}'; }o<<"],\"detail_level\":"<<Quote(summary?"SUMMARY":"FULL")<<",\"trace_scope\":"<<Quote(std::strcmp(Env("ORB_SLAM2_IBGPR_COMPACT_TRACE"),"1")==0?"CANDIDATES_ONLY":"ALL_SLOTS")<<",\"experiment_arm\":"<<Quote(r.experimentArm)<<",\"base_policy\":"<<Quote(r.basePolicy)<<",\"backend_ns\":"<<r.backendNs<<",\"profile_enabled\":"<<(r.profileEnabled?"true":"false")<<",\"full_quadratic_callbacks\":"<<r.fullQuadraticCallbacks<<",\"fast_quadratic_calls\":"<<r.fastQuadraticCalls<<",\"phase_ns\":[";
 for(std::size_t i=0;i<r.phaseNs.size();++i){if(i)o<<',';o<<r.phaseNs[i];}o<<"],\"paired\":{\"requested\":"<<(r.pairedRequested?"true":"false")<<",\"completed\":"<<(r.pairedCompleted?"true":"false")<<",\"no_commit\":"<<(r.pairedNoCommit?"true":"false")<<",\"status\":"<<Quote(r.pairedStatus)<<",\"base_optimizes\":"<<r.pairedBaseOptimizes<<",\"base_commits\":"<<r.pairedBaseCommits<<",\"base_constructed\":"<<r.pairedBaseConstructed<<",\"base_destroyed\":"<<r.pairedBaseDestroyed<<",\"observations\":"<<r.pairedObservationCount<<",\"base_inliers\":"<<r.pairedBaseInliers<<",\"full_inliers\":"<<r.pairedFullInliers<<",\"empty_s_identical\":"<<(r.pairedEmptySIdentical?"true":"false")<<",\"base_pose\":[";
 for(int i=0;i<16;++i){if(i)o<<',';o<<r.pairedBasePose[i];}o<<"],\"full_pose\":[";for(int i=0;i<16;++i){if(i)o<<',';o<<r.pairedFullPose[i];}o<<"]},\"original_ns\":"<<r.originalNs<<",\"three_arm\":{\"requested\":"<<(r.threeArm.requested?"true":"false")<<",\"valid\":"<<(r.threeArm.valid?"true":"false")<<",\"isolated\":"<<(r.threeArm.isolated?"true":"false")<<",\"same_base\":"<<(r.threeArm.sameBase?"true":"false")<<",\"same_first_linearization\":"<<(r.threeArm.sameFirstLinearization?"true":"false")<<",\"empty_s_exact\":"<<(r.threeArm.emptySExact?"true":"false")<<",\"status\":"<<Quote(r.threeArm.status)<<",\"duration_ns\":"<<r.threeArm.durationNs<<",\"shared_invocation_input\":";AuditPose(o,r.threeArm.invocationInput);o<<",\"shared_recovery_seed\":";AuditPose(o,r.threeArm.recoverySeed);o<<",\"original_pose\":";AuditPose(o,r.threeArm.originalPose);o<<",\"base\":";AuditArm(o,r.threeArm.base);o<<",\"plus\":";AuditArm(o,r.threeArm.plus);o<<"},\"budget_grid\":[";bool gc=false;for(const auto& a:r.budgetAudits){if(gc)o<<',';gc=true;GridAudit(o,a);}o<<"],\"candidate_context\":[";bool cc=false;for(const auto& v:r.candidateDiagnostics){if(cc)o<<',';cc=true;o<<"{\"current\":";DiagnosticValue(o,v.current);o<<",\"has_previous_frame\":"<<(v.hasPreviousFrame?"true":"false")<<",\"previous\":";if(v.hasPreviousFrame)DiagnosticValue(o,v.previous);else o<<"null";o<<'}';}o<<']';LivePair(o,s,r,result);ProbeJson(o,s);AbortDiagnosticJson(o,s,r);o<<",\"compute_before_serialization_ns\":"<<computeNs<<'}';return o.str();
}
}
DiagnosticCallerScope::DiagnosticCallerScope(const char* literal) noexcept:previous_(caller){caller=literal;}
DiagnosticCallerScope::~DiagnosticCallerScope(){caller=previous_;}
DiagnosticPreparationScope::DiagnosticPreparationScope() noexcept:previous_(preparation) {
    preparation=nullptr;
    if(Enabled())try{state_=new std::vector<Mark>;preparation=static_cast<std::vector<Mark>*>(state_);}catch(...){++lost;}
}
DiagnosticPreparationScope::~DiagnosticPreparationScope() noexcept {preparation=static_cast<std::vector<Mark>*>(previous_);delete static_cast<std::vector<Mark>*>(state_);}
void DiagnosticPreparedSlot(const char* literal,std::size_t slot,std::uint64_t point) noexcept {
    if(preparation)try{preparation->push_back({literal,slot,point,mutations.load()});}catch(...){++lost;}
}
void DiagnosticProducerBoundary(const char* literal) {
#ifdef IBGPR_B29_TEST_HOOKS
    if(producerHook)producerHook(literal);
#else
    (void)literal;
#endif
}
#ifdef IBGPR_B29_TEST_HOOKS
void SetDiagnosticProducerHookForTests(const std::function<void(const char*)>& hook){producerHook=hook;}
#endif
InvocationDiagnosticScope::InvocationDiagnosticScope(const Frame* f,const PoseOptimizationResult& result,const Report& report) noexcept:result_(&result),report_(&report){
 if(!Enabled())return;active_=true;previous_=current;current=nullptr;
 try{std::unique_ptr<State> s(new State);s->ordinal=++calls;s->start=mutations.load();s->site=caller;s->run=Env("IBGPR_RUN_ID");s->mode=Env("ORB_SLAM2_IBGPR_POSE");s->budget=Env("ORB_SLAM2_IBGPR_BUDGET_NATS");if(preparation)s->marks.swap(*preparation);if(f){s->frame=f->mnId;s->timestamp=f->mTimeStamp;s->n=f->N;}state_=s.release();current=static_cast<State*>(state_);/*PG12_BEGIN*/PG_BIND(current->ordinal,current->frame);/*PG12_END*/}catch(...){++lost;}
}
InvocationDiagnosticScope::~InvocationDiagnosticScope() noexcept {
 if(!active_)return;std::unique_ptr<State> s(static_cast<State*>(state_));current=static_cast<State*>(previous_);
 if(s)try{completed.push_back(Serialize(*s,*result_,*report_));}catch(...){++lost;}
}

void DiagnosticPairedBaseValues(const Report& r,const std::array<double,16>& pose,
                               const std::vector<bool>& outliers,int inliers,bool valid,
                               const std::array<double,16>& originalPose,
                               const std::array<double,16>& recoverySeed) noexcept {
 if(!current)return;
 try {
  CounterfactualArm value;value.status=r.status;value.solved=valid;
  value.pose=pose;value.outliers=outliers;value.inliers=inliers;
  value.optimizes=r.onOptimizeCalls;value.commits=r.onFrameCommits;
  value.constructed=r.nativeFactorsConstructed;value.destroyed=r.nativeFactorsDestroyed;
  value.phaseNs=r.phaseNs;value.rounds=r.rounds;
  current->privateBase=std::move(value);current->originalPose=originalPose;
  current->recoverySeed=recoverySeed;current->privateBaseCaptured=true;
 }catch(...){current->error=true;}
}
void DiagnosticPairedPlusValues(const std::array<double,16>& pose,
                               const std::vector<bool>& outliers) noexcept {
 if(!current)return;
 try {
  current->privatePlusPose=pose;current->privatePlusOutliers=outliers;
  current->privatePlusInliers=std::count(outliers.begin(),outliers.end(),false);
  current->privatePlusCaptured=true;
 }catch(...){current->error=true;}
}

void DiagnosticWindowProbe(const char* order,std::uint64_t slowA,std::uint64_t slowC,
                           std::uint64_t fastA,std::uint64_t fastC,std::uint64_t ns,
                           bool eligible,bool verified,bool matched) noexcept {
 if(!current)return;
 current->probeOrder=order;auto& p=current->probe;++p.calls;
 p.slowA+=slowA;p.slowC+=slowC;p.fastA+=fastA;p.fastC+=fastC;p.ns+=ns;
 p.eligible+=eligible;p.verified+=verified;p.mismatched+=verified&&!matched;
}

void DiagnosticStage(const char* literal) noexcept {if(!current)return;try{current->marks.push_back({literal,static_cast<std::size_t>(-1),0,mutations.load()});}catch(...){current->error=true;}}
void DiagnosticCheckpoint(const char* literal,std::size_t slot,std::uint64_t point) noexcept {if(!current)return;try{current->marks.push_back({literal,slot,point,mutations.load()});}catch(...){current->error=true;}}
void DiagnosticFailure(const char* literal,std::size_t slot,std::uint64_t expected,std::uint64_t observed) noexcept {if(!current)return;try{current->failures.push_back({literal,slot,expected,observed,mutations.load()});}catch(...){current->error=true;}}
void DiagnosticPointMutation(std::uint64_t point,const char* literal,std::uint64_t replacement) noexcept {
 if(!Enabled())return;const auto seq=++mutations;auto& e=ring[seq%RingSize];
 if(e.busy.test_and_set()){++mutationDrops;return;}
 e.sequence.store(0);e.point.store(point);e.replacement.store(replacement);e.thread.store(Thread());e.operation.store(literal);e.producer.store(caller);e.sequence.store(seq);e.busy.clear();
}
std::vector<std::string> TakeInvocationDiagnostics(){std::vector<std::string> output;output.swap(completed);return output;}
std::uint64_t InvocationDiagnosticLossCount() noexcept {return lost.load()+mutationDrops.load();}
}}
