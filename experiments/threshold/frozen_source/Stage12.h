#pragma once
#include "runtime/source/compat/c03/CODE/Stage9Dynamic.h"
#include <opencv2/imgcodecs.hpp>
#include <chrono>
#include <thread>
#include <fstream>
#include <iomanip>
#include <stdexcept>
namespace Stage12 {
struct ThresholdLimits {int n,c,z;};
inline int readThreshold(const char* key,int fallback){const char*p=std::getenv(key);if(!p)return fallback;char*e=nullptr;long v=std::strtol(p,&e,10);if(e==p||*e||v<0||v>1000)throw std::runtime_error("invalid support threshold");return int(v);}
inline ThresholdLimits thresholdLimits(){ThresholdLimits q{readThreshold("M3_MIN_ASSOCIATIONS",30),readThreshold("M3_MIN_CELLS",6),readThreshold("M3_MIN_DEPTH",15)};bool ok=(q.n==30&&q.c==6&&(q.z==10||q.z==15||q.z==20))||(q.c==6&&q.z==15&&(q.n==20||q.n==40))||(q.n==30&&q.z==15&&(q.c==4||q.c==8));if(!ok)throw std::runtime_error("unapproved support threshold tuple");return q;}
static thread_local unsigned long thresholdInvocation=0;

static thread_local cv::Mat mask;
static thread_local bool decided=false;
static thread_local int selected=0;
static thread_local const char* caller="UNKNOWN";
inline int mode(){const char*s=getenv("STAGE12_MODE");return s?atoi(s):0;}
inline long index(){const char*s=getenv("STAGE12_INDEX");return s?atol(s):-1;}
inline bool masked(const cv::Point2f&p){int x=int(floor(p.x)),y=int(floor(p.y));return !mask.empty()&&x>=0&&y>=0&&x<mask.cols&&y<mask.rows&&mask.at<unsigned char>(y,x)>0;}
inline void loadMask(){const char*p=getenv("STAGE12_CURRENT_MASK");if(!p)throw std::runtime_error("missing mask");mask=cv::imread(p,0);if(mask.empty()||mask.cols!=640||mask.rows!=480)throw std::runtime_error("mask shape");}
inline void begin(const std::vector<std::pair<std::vector<double>,int>>&ds){Stage9::begin(ds);mask.release();decided=mode()!=3;selected=mode()==0?0:1;if(mode()==2||(mode()==4&&getenv("STAGE12_USE_MASK")&&atoi(getenv("STAGE12_USE_MASK")))){loadMask();selected=2;}}
struct Risk{int total=0,nonnull=0,inside=0,remaining=0,depth=0,cells=0,invalid=0;bool trigger=false;};
inline Risk assess(ORB_SLAM2::Frame&f,int previous,int nativeMin){Risk r;r.total=f.N;std::set<int> cells;for(int i=0;i<f.N;i++){auto*p=f.mvpMapPoints[i];if(!p)continue;r.nonnull++;bool b=Stage9::inside(f.mvKeys[i].pt);r.inside+=b;if(p->isBad()||p->GetReplaced()){r.invalid++;continue;}if(!b){r.remaining++;r.depth+=f.mvDepth[i]>0;auto k=f.mvKeys[i].pt;cells.insert(int(k.y/120)*4+int(k.x/160));}}r.cells=cells.size();r.trigger=r.inside>0&&(r.remaining<2*nativeMin||r.depth<15||r.cells<6||previous!=2);return r;}
inline void requestMask(){const char*dir=getenv("ORB_SLAM2_OUTPUT_DIR"),*image=getenv("STAGE12_IMAGE"),*stamp=getenv("STAGE12_TIMESTAMP");if(!dir||!image||!stamp)throw std::runtime_error("seg context");std::string key=std::string(dir)+"/seg_"+std::to_string(index());{std::ofstream q(key+".tmp");q<<index()<<" "<<stamp<<"\n"<<image<<"\n";if(!q.good())throw std::runtime_error("seg request write");}std::rename((key+".tmp").c_str(),(key+".request").c_str());std::ifstream in;for(int i=0;i<30000;i++){in.open(key+".response");if(in.good())break;in.clear();std::this_thread::sleep_for(std::chrono::milliseconds(1));}long id=-1;double ts=0;if(!(in>>id>>ts)||id!=index()||std::abs(ts-atof(stamp))>1e-9)throw std::runtime_error("seg response identity/timeout");setenv("STAGE12_CURRENT_MASK",(key+".mask.png").c_str(),1);loadMask();setenv("STAGE12_ACTUAL_SEG","1",1);}
struct Stats{unsigned long frame;int before=0,after=0,removed=0,rollback=0;double trigger_ms=0,wait_ms=0,filter_ms=0;unsigned long threshold_invocation=0;int tentative_n=-1,tentative_c=-1,tentative_z=-1,limit_n=30,limit_c=6,limit_z=15,fail_n=0,fail_c=0,fail_z=0;};
inline Stats filter(ORB_SLAM2::Frame&f,ORB_SLAM2::Frame&prev,int previous,int nativeMin){Stats a;a.frame=f.mnId;a.threshold_invocation=++thresholdInvocation;auto t=std::chrono::steady_clock::now();if(!decided){Risk r=assess(f,previous,nativeMin);a.trigger_ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t).count();if(r.trigger){auto w=std::chrono::steady_clock::now();requestMask();a.wait_ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-w).count();selected=2;}else selected=1;decided=true;static FILE*log=fopen("stage12_trigger.csv","wx");if(!log)throw std::runtime_error("trigger log");if(ftell(log)==0)fprintf(log,"input_index,frame,caller,total_features,nonnull,box_inside,box_remaining_valid,box_remaining_depth,box_remaining_cells,invalid,previous_state,native_min,triggered,selected,trigger_ms,wait_ms\n");fprintf(log,"%ld,%lu,%s,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%.9f,%.9f\n",index(),f.mnId,caller,r.total,r.nonnull,r.inside,r.remaining,r.depth,r.cells,r.invalid,previous,nativeMin,int(r.trigger),selected,a.trigger_ms,a.wait_ms);fflush(log);}
 t=std::chrono::steady_clock::now();for(auto*p:f.mvpMapPoints)a.before+=p!=nullptr;if(selected==1)Stage9::filter(f,prev);if(selected==2){std::vector<int> reject;std::set<int>cells;int dep=0;for(int i=0;i<f.N;i++)if(f.mvpMapPoints[i]){if(masked(f.mvKeys[i].pt))reject.push_back(i);else{auto p=f.mvKeys[i].pt;cells.insert(int(p.y/120)*4+int(p.x/160));dep+=f.mvDepth[i]>0;}}const ThresholdLimits limits=thresholdLimits();a.rollback=a.before-int(reject.size())<limits.n||cells.size()<static_cast<std::size_t>(limits.c)||dep<limits.z;
 a.tentative_n=a.before-int(reject.size());a.tentative_c=int(cells.size());a.tentative_z=dep;a.limit_n=limits.n;a.limit_c=limits.c;a.limit_z=limits.z;a.fail_n=a.tentative_n<limits.n;a.fail_c=a.tentative_c<limits.c;a.fail_z=a.tentative_z<limits.z;if(!a.rollback)for(int i:reject){f.mvpMapPoints[i]=nullptr;f.mvbOutlier[i]=false;}}
 for(auto*p:f.mvpMapPoints)a.after+=p!=nullptr;a.removed=a.before-a.after;a.filter_ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t).count();return a;}
inline void supportDiagnostics(const Stats&a,int disposition,int inliers,int nativeMin){
 const char*enabled=std::getenv("M3_THRESHOLD_DIAGNOSTICS");if(enabled&&std::string(enabled)=="0")return;
 static FILE*out=fopen("threshold_support.csv","wx");if(!out)throw std::runtime_error("support diagnostic log unavailable");
 if(ftell(out)==0)fprintf(out,"invocation,input_index,frame,caller,mode,selected,before,tentative_n,tentative_c,tentative_z,limit_n,limit_c,limit_z,fail_n,fail_c,fail_z,fail_mask,rollback,after,removed,optimizer_nonoutliers,native_disposition,native_min\n");
 const int bits=a.fail_n+2*a.fail_c+4*a.fail_z;
 fprintf(out,"%lu,%ld,%lu,%s,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\n",a.threshold_invocation,index(),a.frame,caller,mode(),selected,a.before,a.tentative_n,a.tentative_c,a.tentative_z,a.limit_n,a.limit_c,a.limit_z,a.fail_n,a.fail_c,a.fail_z,bits,a.rollback,a.after,a.removed,inliers,disposition,nativeMin);fflush(out);
}
inline void post(const Stats&a,int disp,int inliers,int nativeMin,double optms){supportDiagnostics(a,disp,inliers,nativeMin);static FILE*f=fopen("stage12_filter.csv","wx");if(!f)throw std::runtime_error("filter log");if(ftell(f)==0)fprintf(f,"input_index,frame,caller,mode,selected,before,after,removed,rollback,trigger_ms,seg_wait_ms,filter_ms,opt_ms,disposition,inliers,native_min\n");fprintf(f,"%ld,%lu,%s,%d,%d,%d,%d,%d,%d,%.9f,%.9f,%.9f,%.9f,%d,%d,%d\n",index(),a.frame,caller,mode(),selected,a.before,a.after,a.removed,a.rollback,a.trigger_ms,a.wait_ms,a.filter_ms,optms,disp,inliers,nativeMin);fflush(f);}
}
