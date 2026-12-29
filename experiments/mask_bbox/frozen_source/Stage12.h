#pragma once
#include "Stage9Dynamic.h"
#include "RegionAudit.h"
#include <opencv2/imgcodecs.hpp>
#include <chrono>
#include <thread>
#include <fstream>
#include <iomanip>
#include <stdexcept>
#include <string>
#include <vector>
namespace Stage12 {
static thread_local cv::Mat mask;
static thread_local cv::Mat personMask;
static thread_local cv::Mat personBox;
static thread_local bool decided=false;
static thread_local int selected=0;
static thread_local const char* caller="UNKNOWN";
inline int mode(){const char*s=getenv("STAGE12_MODE");return s?atoi(s):0;}
inline long index(){const char*s=getenv("STAGE12_INDEX");return s?atol(s):-1;}
inline bool hit(const cv::Mat& region,const cv::Point2f&p){int x=int(floor(p.x)),y=int(floor(p.y));return !region.empty()&&x>=0&&y>=0&&x<region.cols&&y<region.rows&&region.at<unsigned char>(y,x)>0;}
inline bool masked(const cv::Point2f&p){return hit(mask,p);}
inline void loadMask(){
 const char*p=getenv("STAGE12_CURRENT_MASK");if(!p)throw std::runtime_error("missing mask");
 const std::string suffix=".mask.png";std::string base(p);
 if(base.size()<suffix.size()||base.compare(base.size()-suffix.size(),suffix.size(),suffix)!=0)throw std::runtime_error("mask path suffix");
 personMask=cv::imread(base,0);
 if(personMask.empty()||personMask.cols!=640||personMask.rows!=480)throw std::runtime_error("mask shape");
 if(mode()!=2){mask=personMask;return;}
 const std::string boxPath=base.substr(0,base.size()-suffix.size())+".bbox.pgm";
 personBox=cv::imread(boxPath,0);
 if(personBox.empty()||personBox.size()!=personMask.size())throw std::runtime_error("box shape");
 const char*arm=getenv("M3_SELECTION_REGION");if(!arm)throw std::runtime_error("missing region arm");
 if(std::string(arm)=="MASK")mask=personMask;
 else if(std::string(arm)=="BBOX")mask=personBox;
 else throw std::runtime_error("invalid region arm");
}
inline void begin(const std::vector<std::pair<std::vector<double>,int>>&ds){Stage9::begin(ds);mask.release();personMask.release();personBox.release();decided=mode()!=3;selected=mode()==0?0:1;if(mode()==2||(mode()==4&&getenv("STAGE12_USE_MASK")&&atoi(getenv("STAGE12_USE_MASK")))){loadMask();selected=2;}}
struct Risk{int total=0,nonnull=0,inside=0,remaining=0,depth=0,cells=0,invalid=0;bool trigger=false;};
inline Risk assess(ORB_SLAM2::Frame&f,int previous,int nativeMin){Risk r;r.total=f.N;std::set<int> cells;for(int i=0;i<f.N;i++){auto*p=f.mvpMapPoints[i];if(!p)continue;r.nonnull++;bool b=Stage9::inside(f.mvKeys[i].pt);r.inside+=b;if(p->isBad()||p->GetReplaced()){r.invalid++;continue;}if(!b){r.remaining++;r.depth+=f.mvDepth[i]>0;auto k=f.mvKeys[i].pt;cells.insert(int(k.y/120)*4+int(k.x/160));}}r.cells=cells.size();r.trigger=r.inside>0&&(r.remaining<2*nativeMin||r.depth<15||r.cells<6||previous!=2);return r;}
inline void requestMask(){const char*dir=getenv("ORB_SLAM2_OUTPUT_DIR"),*image=getenv("STAGE12_IMAGE"),*stamp=getenv("STAGE12_TIMESTAMP");if(!dir||!image||!stamp)throw std::runtime_error("seg context");std::string key=std::string(dir)+"/seg_"+std::to_string(index());{std::ofstream q(key+".tmp");q<<index()<<" "<<stamp<<"\n"<<image<<"\n";if(!q.good())throw std::runtime_error("seg request write");}std::rename((key+".tmp").c_str(),(key+".request").c_str());std::ifstream in;for(int i=0;i<30000;i++){in.open(key+".response");if(in.good())break;in.clear();std::this_thread::sleep_for(std::chrono::milliseconds(1));}long id=-1;double ts=0;if(!(in>>id>>ts)||id!=index()||std::abs(ts-atof(stamp))>1e-9)throw std::runtime_error("seg response identity/timeout");setenv("STAGE12_CURRENT_MASK",(key+".mask.png").c_str(),1);loadMask();setenv("STAGE12_ACTUAL_SEG","1",1);}
struct Stats{unsigned long frame;int before=0,after=0,removed=0,rollback=0;int maskHits=0,boxHits=0,bboxOnlyBefore=0,maskOnlyBefore=0;std::vector<int> bboxOnlySlots,maskOnlySlots;double trigger_ms=0,wait_ms=0,filter_ms=0;};
inline Stats filter(ORB_SLAM2::Frame&f,ORB_SLAM2::Frame&prev,int previous,int nativeMin){Stats a;a.frame=f.mnId;auto t=std::chrono::steady_clock::now();if(!decided){Risk r=assess(f,previous,nativeMin);a.trigger_ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t).count();if(r.trigger){auto w=std::chrono::steady_clock::now();requestMask();a.wait_ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-w).count();selected=2;}else selected=1;decided=true;static FILE*log=fopen("stage12_trigger.csv","wx");if(!log)throw std::runtime_error("trigger log");if(ftell(log)==0)fprintf(log,"input_index,frame,caller,total_features,nonnull,box_inside,box_remaining_valid,box_remaining_depth,box_remaining_cells,invalid,previous_state,native_min,triggered,selected,trigger_ms,wait_ms\n");fprintf(log,"%ld,%lu,%s,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%.9f,%.9f\n",index(),f.mnId,caller,r.total,r.nonnull,r.inside,r.remaining,r.depth,r.cells,r.invalid,previous,nativeMin,int(r.trigger),selected,a.trigger_ms,a.wait_ms);fflush(log);}
 t=std::chrono::steady_clock::now();for(auto*p:f.mvpMapPoints)a.before+=p!=nullptr;
 if(selected==2)for(int i=0;i<f.N;i++)if(f.mvpMapPoints[i]){
  const bool inMask=hit(personMask,f.mvKeys[i].pt),inBox=hit(personBox,f.mvKeys[i].pt);
  a.maskHits+=inMask;a.boxHits+=inBox;
  if(inBox&&!inMask){++a.bboxOnlyBefore;a.bboxOnlySlots.push_back(i);}
  if(inMask&&!inBox){++a.maskOnlyBefore;a.maskOnlySlots.push_back(i);}
 }
 if(selected==1)Stage9::filter(f,prev);if(selected==2){std::vector<int> reject;std::set<int>cells;int dep=0;for(int i=0;i<f.N;i++)if(f.mvpMapPoints[i]){if(masked(f.mvKeys[i].pt))reject.push_back(i);else{auto p=f.mvKeys[i].pt;cells.insert(int(p.y/120)*4+int(p.x/160));dep+=f.mvDepth[i]>0;}}a.rollback=a.before-int(reject.size())<30||cells.size()<6||dep<15;if(!a.rollback)for(int i:reject){f.mvpMapPoints[i]=nullptr;f.mvbOutlier[i]=false;}}
 for(auto*p:f.mvpMapPoints)a.after+=p!=nullptr;a.removed=a.before-a.after;a.filter_ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t).count();return a;}
inline void post(const Stats&a,const ORB_SLAM2::Frame&frame,int disp,int inliers,int nativeMin,double optms){
 int bboxOnlyKept=0,bboxOnlyInliers=0,maskOnlyKept=0,maskOnlyInliers=0;
 for(int slot:a.bboxOnlySlots)if(slot>=0&&static_cast<size_t>(slot)<frame.mvpMapPoints.size()&&frame.mvpMapPoints[slot]){
  ++bboxOnlyKept;
  if(disp==static_cast<int>(ORB_SLAM2::PoseOptimizationDisposition::OriginalResult)&&static_cast<size_t>(slot)<frame.mvbOutlier.size()&&!frame.mvbOutlier[slot])++bboxOnlyInliers;
 }
 for(int slot:a.maskOnlySlots)if(slot>=0&&static_cast<size_t>(slot)<frame.mvpMapPoints.size()&&frame.mvpMapPoints[slot]){
  ++maskOnlyKept;
  if(disp==static_cast<int>(ORB_SLAM2::PoseOptimizationDisposition::OriginalResult)&&static_cast<size_t>(slot)<frame.mvbOutlier.size()&&!frame.mvbOutlier[slot])++maskOnlyInliers;
 }
 static FILE*f=fopen("stage12_filter.csv","wx");if(!f)throw std::runtime_error("filter log");
 if(ftell(f)==0)fprintf(f,"input_index,frame,caller,mode,selected,before,after,removed,rollback,trigger_ms,seg_wait_ms,filter_ms,opt_ms,disposition,inliers,native_min,mask_hits,box_hits,bbox_only_before,bbox_only_kept,bbox_only_final_inliers,mask_only_before,mask_only_kept,mask_only_final_inliers,g2o_graph_edges\n");
 fprintf(f,"%ld,%lu,%s,%d,%d,%d,%d,%d,%d,%.9f,%.9f,%.9f,%.9f,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\n",index(),a.frame,caller,mode(),selected,a.before,a.after,a.removed,a.rollback,a.trigger_ms,a.wait_ms,a.filter_ms,optms,disp,inliers,nativeMin,a.maskHits,a.boxHits,a.bboxOnlyBefore,bboxOnlyKept,bboxOnlyInliers,a.maskOnlyBefore,maskOnlyKept,maskOnlyInliers,M3RegionAudit::originalGraphEdges);fflush(f);
}
}
