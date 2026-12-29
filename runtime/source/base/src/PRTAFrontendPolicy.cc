#include "PRTAFrontendPolicy.h"
#include "SemanticConfig.h"
#ifdef B57_PHASE1_POLICY_IDENTITY
#include "B57PolicyIdentity.h"
#endif
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <numeric>

namespace ORB_SLAM2 { namespace PRTA {
namespace {
thread_local std::vector<Record> records;
thread_local std::uint64_t lost=0;
bool Unit(float x) { return std::isfinite(x)&&x>=0&&x<=1; }
std::uint64_t Fingerprint(const std::vector<HistoryValue>& v,const std::vector<std::size_t>& order) {
    // Process-local order check only, not a stable Handle, Factor ID or Map revision.
    std::uint64_t x=14695981039346656037ULL;
    for(auto i:order) { x^=v[i].pointId; x*=1099511628211ULL; x^=i; x*=1099511628211ULL; }
    return x;
}
}
Mode ReadMode() noexcept {
    const char* p=std::getenv("ORB_SLAM2_PRTA_FRONTEND");
    const Mode parsed=p&&(!std::strcmp(p,"ON")||!std::strcmp(p,"1"))?Mode::On:
        p&&!std::strcmp(p,"SHADOW")?Mode::Shadow:Mode::Off;
#ifdef B57_PHASE1_POLICY_IDENTITY
    B57PolicyIdentity::ObserveMode(static_cast<int>(parsed));
#endif
    return parsed; // Missing, explicit OFF/0 and invalid input preserve original matching.
}
const char* Name(Mode m) noexcept { return m==Mode::On?"ON":m==Mode::Shadow?"SHADOW":"OFF"; }
bool TraceEnabled() noexcept {const char* p=std::getenv("ORB_SLAM2_PRTA_TRACE");return p&&!std::strcmp(p,"1");}
Plan Prepare(const std::vector<HistoryValue>& v,std::uint64_t frame,Record& r) {
    Plan p;p.size_=v.size();p.order_.resize(v.size());std::iota(p.order_.begin(),p.order_.end(),0);
    std::vector<std::size_t> known;known.reserve(v.size());
    std::vector<float> scores(v.size(),0);
    r.frameId=frame;r.inputCount=v.size();r.knownCount=0;r.proposedMoved=0;
    r.earliestHistory=0;r.latestHistory=0;r.inputOrder=Fingerprint(v,p.order_);
    if(SemanticConfig::ReliabilityEnabled()) for(std::size_t i=0;i<v.size();++i) {
        const auto& a=v[i];
        if(!a.recorded||!a.observations||a.lastFrame>=frame||!Unit(a.probability)||!Unit(a.uncertainty)||!Unit(a.persistence)) continue;
        scores[i]=SemanticConfig::BeliefReliability(a.probability,a.uncertainty);
        if(known.empty())r.earliestHistory=a.lastFrame;
        r.earliestHistory=std::min(r.earliestHistory,a.lastFrame);r.latestHistory=std::max(r.latestHistory,a.lastFrame);
        known.push_back(i);
    }
    r.knownCount=known.size();auto ranked=known;
    std::stable_sort(ranked.begin(),ranked.end(),[&](std::size_t a,std::size_t b){return scores[a]>scores[b];});
    for(std::size_t i=0;i<known.size();++i)p.order_[known[i]]=ranked[i];
    std::vector<std::size_t> at(v.size()),where(v.size());std::iota(at.begin(),at.end(),0);where=at;
    for(std::size_t i=0;i<at.size();++i) {
        if(p.order_[i]!=i)++r.proposedMoved;
        const auto j=where[p.order_[i]];
        if(j!=i){p.swaps_.emplace_back(i,j);std::swap(at[i],at[j]);where[at[i]]=i;where[at[j]]=j;}
    }
    r.proposedOrder=Fingerprint(v,p.order_);r.appliedOrder=r.inputOrder;r.planValid=true;
    return p;
}
void Complete(const Record& r) noexcept {if(TraceEnabled())try{records.push_back(r);}catch(...){++lost;}}
std::vector<Record> TakeRecords(){std::vector<Record> out;out.swap(records);return out;}
std::uint64_t LostRecords() noexcept{return lost;}
} }

namespace ORB_SLAM2 { namespace PRTA {

namespace {
thread_local std::vector<MatchReport> matchRecords;
}
MatchPolicy ReadMatchPolicy() noexcept {
    const char* p=std::getenv("ORB_SLAM2_PRTA_MATCH_POLICY");
    const MatchPolicy parsed=!p||!std::strcmp(p,"HISTORY_ORDER_V1")?
        MatchPolicy::HistoryOrderV1:!std::strcmp(p,"QUALITY_TIE_V2")?
        MatchPolicy::QualityTieV2:!std::strcmp(p,"QUALITY_DOMINANCE_V3")?
        MatchPolicy::QualityDominanceV3:MatchPolicy::Invalid;
#ifdef B57_PHASE1_POLICY_IDENTITY
    B57PolicyIdentity::ObservePolicy(static_cast<int>(parsed));
#endif
    return parsed;
}
MatchContext PrepareMatch(const std::vector<HistoryValue>& v,std::uint64_t frame,
                          Mode mode,std::size_t slots,Record& r) {
    MatchContext c;c.history.resize(v.size());c.claims.resize(slots);c.alternatives.resize(slots);
    c.allowBetterDescriptor=ReadMatchPolicy()==MatchPolicy::QualityDominanceV3;
    c.report.frame=frame;c.report.mode=mode;c.report.input=v.size();
    const char* detail=std::getenv("ORB_SLAM2_PRTA_MATCH_DETAIL");c.detail=detail&&!std::strcmp(detail,"1");
    r.frameId=frame;r.inputCount=v.size();r.knownCount=0;r.earliestHistory=0;r.latestHistory=0;
    for(std::size_t i=0;i<v.size();++i) {
        const auto& a=v[i];auto& b=c.history[i];b.id=a.pointId;b.frame=a.lastFrame;
        b.known=SemanticConfig::ReliabilityEnabled()&&a.recorded&&a.observations&&a.lastFrame<frame&&Unit(a.probability)&&Unit(a.uncertainty)&&Unit(a.persistence);
        if(b.known) {
            b.reliability=SemanticConfig::BeliefReliability(a.probability,a.uncertainty);
            if(!r.knownCount)r.earliestHistory=a.lastFrame;
            ++r.knownCount;r.earliestHistory=std::min(r.earliestHistory,a.lastFrame);r.latestHistory=std::max(r.latestHistory,a.lastFrame);
        }
    }
    c.report.known=r.knownCount;r.planValid=true;return c;
}
bool MatchContext::Offer(std::size_t source,std::size_t slot,int distance,
                         double projection,double right,bool nativeStereo) noexcept {
    ++report.occupied;
    if(slot>=claims.size()||source>=history.size()||!claims[slot].valid){++report.preexisting;return false;}
    const auto& old=claims[slot];const auto& a=history[source];const auto& b=history[old.source];
    MatchCompetition e;e.slot=slot;e.challenger=source;e.incumbent=old.source;
    e.challengerId=a.id;e.incumbentId=b.id;e.challengerFrame=a.frame;e.incumbentFrame=b.frame;
    e.distance=distance;e.incumbentDistance=old.distance;e.reliability=a.reliability;e.incumbentReliability=b.reliability;
    e.projection=std::isfinite(projection)?projection:0;e.incumbentProjection=std::isfinite(old.projection)?old.projection:0;
    e.right=std::isfinite(right)?right:0;e.incumbentRight=std::isfinite(old.right)?old.right:0;
    if(a.known&&b.known)e.checks|=1;
    if(a.reliability>b.reliability)e.checks|=2;
    if(distance==old.distance || (allowBetterDescriptor && distance<old.distance))e.checks|=4;
    if(std::isfinite(projection)&&std::isfinite(old.projection)&&projection<=old.projection)e.checks|=8;
    if(std::isfinite(right)&&std::isfinite(old.right)&&right<=old.right)e.checks|=16;
    if(nativeStereo)e.checks|=32;
    ++report.offers;const bool allowed=e.checks==63;
    if(allowed)++report.eligible;
    alternatives[slot].source=source;alternatives[slot].eligible=allowed;
    if(detail)try{report.competitions.push_back(e);}catch(...){++report.dropped;}
    return allowed;
}
bool MatchContext::Allowed(std::size_t source,std::size_t slot) const noexcept {
    return slot<alternatives.size()&&alternatives[slot].source==source&&alternatives[slot].eligible;
}
void MatchContext::Claim(std::size_t slot,std::size_t source,int distance,double projection,double right) noexcept {
    auto& q=claims[slot];q.valid=true;q.source=source;q.distance=distance;q.projection=projection;q.right=right;
}
void MatchContext::Select(std::size_t source,std::size_t slot,bool ratioPass) noexcept {
    if(ratioPass){++report.proposals;if(report.mode==Mode::On)++report.replacements;}
    else ++report.ratioRejected;
    if(detail)for(auto i=report.competitions.rbegin();i!=report.competitions.rend();++i)
        if(i->challenger==source&&i->slot==slot){i->proposed=ratioPass;i->replaced=ratioPass&&report.mode==Mode::On;i->ratioRejected=!ratioPass;break;}
}
void CompleteMatch(MatchReport&& r) noexcept {if(TraceEnabled())try{matchRecords.push_back(std::move(r));}catch(...){++lost;}}
std::vector<MatchReport> TakeMatchRecords(){std::vector<MatchReport> out;out.swap(matchRecords);return out;}
} }

namespace ORB_SLAM2 { namespace PRTA {
bool IsHistoryContender(const MatchContext& c,std::size_t source,std::size_t slot) noexcept {
    if(source>=c.history.size()||slot>=c.claims.size()||!c.claims[slot].valid)return false;
    const auto& a=c.history[source];const auto& b=c.history[c.claims[slot].source];
    return a.known&&b.known&&a.reliability>b.reliability;
}
void NoteHistoryBlocked(MatchContext& c,std::size_t source,std::size_t slot) noexcept {
    ++c.report.occupied;
    if(slot>=c.claims.size()||source>=c.history.size()||!c.claims[slot].valid){++c.report.preexisting;return;}
    ++c.report.offers;c.alternatives[slot].source=source;c.alternatives[slot].eligible=false;
    if(!c.detail)return;
    const auto& claim=c.claims[slot];const auto& a=c.history[source];const auto& b=c.history[claim.source];
    MatchCompetition e;e.slot=slot;e.challenger=source;e.incumbent=claim.source;
    e.challengerId=a.id;e.incumbentId=b.id;e.challengerFrame=a.frame;e.incumbentFrame=b.frame;
    e.distance=-1;e.incumbentDistance=claim.distance;e.projection=-1;e.right=-1;
    e.incumbentProjection=std::isfinite(claim.projection)?claim.projection:0;
    e.incumbentRight=std::isfinite(claim.right)?claim.right:0;
    e.reliability=a.reliability;e.incumbentReliability=b.reliability;
    if(a.known&&b.known)e.checks|=1;
    if(a.reliability>b.reliability)e.checks|=2;
    try{c.report.competitions.push_back(e);}catch(...){++c.report.dropped;}
}
} }

namespace ORB_SLAM2 { namespace PRTA {
namespace {
thread_local SupportContext* supportContext=nullptr;
thread_local bool semanticReadOnly=false;
thread_local std::vector<SupportReport> supportRecords;
}
Mode ReadSupportMode() noexcept {
    const char* p=std::getenv("ORB_SLAM2_PRTA_SUPPORT");
    if(p&&!std::strcmp(p,"ON")) return Mode::On;
    if(p&&!std::strcmp(p,"SHADOW")) return Mode::Shadow;
    return Mode::Off;
}
bool SupportCoordinationConfigured() noexcept {return ReadSupportMode()==Mode::On;}
bool UpstreamRelocalizationEnabled() noexcept {
    const char* p=std::getenv("ORB_SLAM2_PRTA_UPSTREAM_RELOCALIZATION");
    return SupportCoordinationConfigured() && p && !std::strcmp(p,"ON");
}
bool BackgroundCoverageEnabled() noexcept {
    const char* p=std::getenv("ORB_SLAM2_PRTA_SUPPORT_COVERAGE");
    if(!p||std::strcmp(p,"BACKGROUND_READ_V1"))return false;
    // The read-only conservativeness proof requires a real decay in [0,1].
    // SemanticConfig clamps finite configured values; NaN must fail closed.
    const float decay=SemanticConfig::DynamicScoreDecayForClass(-1);
    return std::isfinite(decay)&&decay>=0&&decay<=1;
}
void RecordSupportVisibility(std::uint64_t id) noexcept {
    // Snapshot actual first-pass credits even when background coverage is OFF.
    // The added replay cannot mutate this snapshot or manufacture evidence.
    if(!supportContext || supportContext->visibilityReplay)return;
    try{supportContext->visible.insert(id);}catch(...){supportContext->visibilityComplete=false;}
}
bool ShouldIncrementSupportVisibility(std::uint64_t id) noexcept {
    if(!supportContext || !supportContext->visibilityReplay)return true;
    return supportContext->visibilityComplete && !supportContext->visible.count(id);
}
SupportScope::SupportScope(SupportContext* c) noexcept:previous_(supportContext){supportContext=c;}
SupportScope::~SupportScope(){supportContext=previous_;}
SupportContext* CurrentSupport() noexcept{return supportContext;}
SemanticReadOnlyScope::SemanticReadOnlyScope() noexcept:previous_(semanticReadOnly){semanticReadOnly=true;}
SemanticReadOnlyScope::~SemanticReadOnlyScope(){semanticReadOnly=previous_;}
bool SemanticReadOnly() noexcept{return semanticReadOnly;}
void CompleteSupport(const SupportReport& r) noexcept {
    try {supportRecords.push_back(r);}catch(...){++lost;}
}
std::vector<SupportReport> TakeSupportRecords(){std::vector<SupportReport> out;out.swap(supportRecords);return out;}
} }

namespace ORB_SLAM2 { namespace PRTA {
namespace {
thread_local std::vector<MatchDiagnosticRow> matchDiagnostics;
thread_local std::uint64_t matchDiagnosticCall=0;
bool Bound(const char* text,std::uint64_t& value) noexcept {
    if(!text||!*text)return false;value=0;
    for(const char* p=text;*p;++p){if(*p<'0'||*p>'9'||value>100000000)return false;value=value*10+(*p-'0');}
    return value<=1000000000;
}
}
bool MatchDiagnosticsEnabled(std::uint64_t frame,bool force) noexcept {
    const char* enabled=std::getenv("ORB_SLAM2_MATCH_REJECTION_DIAGNOSTICS");
    if(!enabled||std::strcmp(enabled,"1"))return false;
    std::uint64_t begin=0,end=0;
    if(!Bound(std::getenv("ORB_SLAM2_MATCH_DIAGNOSTIC_BEGIN"),begin)
       ||!Bound(std::getenv("ORB_SLAM2_MATCH_DIAGNOSTIC_END"),end)||begin>end)return false;
    return force||(frame>=begin&&frame<=end);
}
std::uint64_t NextMatchDiagnosticCall() noexcept{return ++matchDiagnosticCall;}
void MatchDiagnosticRow::Feature(std::size_t slot,const char* why,int distance,
                                float error,float limit) noexcept {
    try{if(features.size()>=4096){++lost;return;}features.push_back({slot,why,distance,error,limit});}
    catch(...){++lost;}
}
MatchDiagnosticScope::MatchDiagnosticScope(bool active,const char* phase,
    std::uint64_t frame,std::uint64_t call,std::size_t source) noexcept:active_(active) {
    row.phase=phase;row.frame=frame;row.call=call;row.source=source;
}
MatchDiagnosticScope::~MatchDiagnosticScope(){if(active_)try{
    if(matchDiagnostics.size()>=500000){++lost;return;}
    matchDiagnostics.push_back(std::move(row));
}catch(...){++lost;}}
std::vector<MatchDiagnosticRow> TakeMatchDiagnostics(){
    std::vector<MatchDiagnosticRow> out;out.swap(matchDiagnostics);return out;
}
} }
