#pragma once
#include <cstdint>
#include <cstddef>
namespace PreGraph {
constexpr uint64_t U=UINT64_MAX;
enum Kind:uint64_t { Begin=1,End=2,Write=3,Clear=4,Proposal=5,ProposalClear=6,Consume=7,Boundary=8,Reject=9,Depth=10,Reset=11,AttemptBegin=12,AttemptTerminal=13,InvocationBegin=14,InvocationEnd=15,InvocationBind=16,OriginalReceipt=17,AttemptPending=18,ChainBegin=19,ChainEnd=20,ChainRetain=21,ChainConsume=22,ChainWrite=23,SlotSnapshot=24,BackupSlot=25,RestoreSlot=26 };
enum Outcome:uint64_t {Selected=1,Rejected=2,Skipped=3,Replaced=4,Aborted=5,Unresolved=6};
struct Context {uint64_t matcher,attempt,parent_attempt,source,target,invocation,parent_invocation,ordinal,source_frame,batch;};
struct Event { uint64_t run,call,seq,parent,kind,reason,frame,slot,business_point,instance,version,epoch; double value; Context context; uint64_t previous_business_point,identity_availability,model_dimension,link,slot_parent,slot_value,source_event; };
struct Stats { uint64_t capacity=0,written=0,dropped=0,high_watermark=0,exported=0,sequence=0,gaps=0,bad_parent=0,missing_end=0,active=0; bool closed=false,incomplete=false; };
#ifdef IBGPR_PREGRAPH_ENABLED
extern thread_local bool enabled;
void RelocKey(uint64_t index,bool save) noexcept;
void Start(uint64_t run,size_t capacity,size_t max_bytes);
uint64_t Emit(uint64_t kind,uint64_t reason=0,uint64_t frame=U,uint64_t slot=U,double value=0,uint64_t parent=U) noexcept;
class Scope {
 uint64_t id=0,prior=0,prior_call=0,reason_=0,frame_=U,outcome_=Unresolved,terminal_reason_=0,selected_slot_=U;
 double scalar_=0; Context saved_{}; void Finish() noexcept;
 public: Scope()=default; Scope(const Scope&)=delete; Scope& operator=(const Scope&)=delete;
 void Open(uint64_t reason,uint64_t frame=U,uint64_t source=U,uint64_t target=U,uint64_t source_frame=U) noexcept;
 void Result(uint64_t outcome,uint64_t reason=0,double scalar=0,uint64_t target=U) noexcept {if(id&&(outcome_!=Selected||outcome==Selected)){selected_slot_=target;outcome_=outcome;terminal_reason_=reason;scalar_=scalar;}}
 ~Scope() noexcept {if(id) Finish();}
};
class Batch {
 uint64_t id_=0,previous_=0,frame_=U;
 public: Batch()=default;Batch(const Batch&)=delete;Batch&operator=(const Batch&)=delete;
 void Open(uint64_t reason,uint64_t frame) noexcept;
 uint64_t Id()const noexcept{return id_;}
 ~Batch() noexcept;
};
void RetainBatch() noexcept;
void ConsumeBatch(uint64_t batch,uint64_t frame) noexcept;
void Snapshot(uint64_t operation,uint64_t frame,uint64_t slot,bool present,uint64_t link=U) noexcept;
void BindOrdinal(uint64_t ordinal,uint64_t frame) noexcept;
void Receipt(uint64_t frame,uint64_t slot,uint64_t point,int level,unsigned round,double chi2,unsigned dimension) noexcept;

void ResetBoundary() noexcept;
void Incomplete() noexcept;
bool Close() noexcept;
void Export(const char* path);
Stats Status() noexcept;
void Release();
#else
class Scope {};
#endif
}
#ifdef IBGPR_PREGRAPH_ENABLED
#define PG_EVENT(...) do {if(::PreGraph::enabled) ::PreGraph::Emit(__VA_ARGS__);} while(0)
#define PG_SCOPE(name,reason,frame) ::PreGraph::Scope name; if(::PreGraph::enabled) name.Open(reason,frame)
#define PG_ATTEMPT(name,reason,frame,source,target) ::PreGraph::Scope name; if(::PreGraph::enabled) name.Open(reason,frame,source,target)
#define PG_RESULT(name,...) do {if(::PreGraph::enabled) name.Result(__VA_ARGS__);}while(0)
#define PG_BIND(...) do {if(::PreGraph::enabled) ::PreGraph::BindOrdinal(__VA_ARGS__);}while(0)
#define PG_RECEIPT(...) do {if(::PreGraph::enabled) ::PreGraph::Receipt(__VA_ARGS__);}while(0)
#define PG_ATTEMPT_FROM(name,reason,frame,source,target,from) ::PreGraph::Scope name; if(::PreGraph::enabled) name.Open(reason,frame,source,target,from)
#define PG_BATCH(name,reason,frame) ::PreGraph::Batch name; if(::PreGraph::enabled) name.Open(reason,frame)
#define PG_RETAIN() do {if(::PreGraph::enabled) ::PreGraph::RetainBatch();}while(0)
#define PG_CONSUME(name,frame) do {if(::PreGraph::enabled) ::PreGraph::ConsumeBatch(name.Id(),frame);}while(0)
#define PG_SNAPSHOT(...) do {if(::PreGraph::enabled) ::PreGraph::Snapshot(__VA_ARGS__);}while(0)
#define PG_RESET() do {if(::PreGraph::enabled) ::PreGraph::ResetBoundary();} while(0)
#else
#define PG_EVENT(...) do {} while(0)
#define PG_SCOPE(...) do {} while(0)
#define PG_ATTEMPT(...) do {} while(0)
#define PG_RESULT(...) do {} while(0)
#define PG_BIND(...) do {} while(0)
#define PG_RECEIPT(...) do {} while(0)
#define PG_ATTEMPT_FROM(...) do {} while(0)
#define PG_BATCH(...) do {} while(0)
#define PG_RETAIN() do {} while(0)
#define PG_CONSUME(...) do {} while(0)
#define PG_SNAPSHOT(...) do {} while(0)
#define PG_RESET() do {} while(0)
#endif
