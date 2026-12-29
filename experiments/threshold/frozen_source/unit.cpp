#include "Frame.h"
#include "MapPoint.h"
#include "Map.h"
#include "Optimizer.h"
#include <memory>
#include <iostream>
#include <vector>
#include <fstream>
#include <opencv2/imgcodecs.hpp>
#include "runtime/source/base/IBGPR_STAGE14_FINAL_ONLINE_VALIDATION/CODE/Stage9Dynamic.h"
#define Stage12 FrozenStage12
#include "runtime/source/base/IBGPR_STAGE14_FINAL_ONLINE_VALIDATION/CODE/Stage12.h"
#undef Stage12
#include "experiments/threshold/frozen_source/Stage12.h"
using namespace ORB_SLAM2;
#define CHECK(x) if(!(x))throw std::runtime_error(#x)
struct Fixture {
 Map map;Frame frame;std::vector<std::unique_ptr<MapPoint>> points;cv::Mat mask;
 Fixture(int n,int cells,int dep,bool removeOne=true,bool fullMask=false){
  frame.mnId=100;frame.N=256;Frame::fx=Frame::fy=500;Frame::cx=320;Frame::cy=240;
  frame.mbf=40;frame.mb=.08;frame.mvDepth.assign(256,-1);frame.mvuRight.assign(256,-1);frame.mvInvLevelSigma2={1};frame.mvLevelSigma2={1};frame.mvScaleFactors={1};frame.mnScaleLevels=1;frame.mDescriptors=cv::Mat::zeros(256,32,CV_8U);frame.mvpMapPoints.assign(256,nullptr);frame.mvbOutlier.assign(256,false);frame.mK=(cv::Mat_<float>(3,3)<<500,0,320,0,500,240,0,0,1);frame.SetPose(cv::Mat::eye(4,4,CV_32F));
  for(int i=0;i<256;i++){int c=i%16,k=i/16;frame.mvKeys.emplace_back((c%4)*160+30+4*k,(c/4)*120+30+3*(k%3),1);}
  frame.mvKeysUn=frame.mvKeys;int used=0;
  for(int i=0;i<255&&used<n;i++)if(i%16<cells){add(i,used<dep);used++;}
  CHECK(used==n);if(removeOne)add(255,true);
  mask=cv::Mat::zeros(480,640,CV_8U);if(removeOne){auto p=frame.mvKeys[255].pt;mask.at<unsigned char>(int(p.y),int(p.x))=255;}if(fullMask)mask.setTo(255);
 }
 void add(int i,bool depth){auto p=frame.mvKeys[i].pt;float z=2.0f+.01f*(i%7);cv::Mat x=(cv::Mat_<float>(3,1)<<(p.x-320)*z/500,(p.y-240)*z/500,z);points.emplace_back(new MapPoint(x,&map,&frame,i,false));frame.mvpMapPoints[i]=points.back().get();frame.mvDepth[i]=depth?z:-1;frame.mvuRight[i]=depth?p.x-40/z:-1;}
 ~Fixture(){frame.mvpMapPoints.assign(256,nullptr);}
};
void same(const Frame&a,const Frame&b){CHECK(a.mvpMapPoints==b.mvpMapPoints);CHECK(a.mvbOutlier==b.mvbOutlier);CHECK(cv::norm(a.mTcw-b.mTcw)<1e-6);}
int main(){try{
 setenv("STAGE9_DYNAMIC","1",1);setenv("STAGE12_MODE","2",1);setenv("STAGE12_INDEX","0",1);setenv("STAGE12_CURRENT_MASK","unit_mask.pgm",1);std::vector<std::pair<std::vector<double>,int>> ds;
 struct Case{int n,c,z;bool removal,full;};std::vector<Case>cases={{60,16,60,false,false},{60,12,60,true,false},{29,6,15,true,false},{30,6,15,true,false},{40,5,20,true,false},{40,6,20,true,false},{40,8,14,true,false},{40,8,15,true,false},{40,8,20,true,true}};
 int checks=0;
 for(auto q:cases){Fixture f(q.n,q.c,q.z,q.removal,q.full);CHECK(cv::imwrite("unit_mask.pgm",f.mask));
  setenv("M3_MIN_ASSOCIATIONS","30",1);setenv("M3_MIN_CELLS","6",1);setenv("M3_MIN_DEPTH","15",1);
  FrozenStage12::begin(ds);Frame original(f.frame);auto old=FrozenStage12::filter(original,f.frame,2,30);
  Stage12::begin(ds);Frame candidate(f.frame);auto a=Stage12::filter(candidate,f.frame,2,30);CHECK(a.rollback==old.rollback);same(original,candidate);
  int x=Optimizer::PoseOptimization(&original),y=Optimizer::PoseOptimization(&candidate);CHECK(x==y);same(original,candidate);checks++;
  for(auto limits:std::vector<std::vector<int>>{{30,6,15},{20,6,15},{40,6,15},{30,4,15},{30,8,15},{30,6,10},{30,6,20}}){
   setenv("M3_MIN_ASSOCIATIONS",std::to_string(limits[0]).c_str(),1);setenv("M3_MIN_CELLS",std::to_string(limits[1]).c_str(),1);setenv("M3_MIN_DEPTH",std::to_string(limits[2]).c_str(),1);
   Stage12::begin(ds);Frame on(f.frame);auto r=Stage12::filter(on,f.frame,2,30);CHECK(r.rollback==(r.tentative_n<limits[0]||r.tentative_c<limits[1]||r.tentative_z<limits[2]));CHECK(r.fail_n==(r.tentative_n<limits[0]));CHECK(r.fail_c==(r.tentative_c<limits[1]));CHECK(r.fail_z==(r.tentative_z<limits[2]));
   int oi=Optimizer::PoseOptimization(&on);setenv("M3_THRESHOLD_DIAGNOSTICS","1",1);Stage12::post(r,0,oi,30,0);
   Stage12::begin(ds);Frame off(f.frame);auto s=Stage12::filter(off,f.frame,2,30);int fi=Optimizer::PoseOptimization(&off);setenv("M3_THRESHOLD_DIAGNOSTICS","0",1);Stage12::post(s,0,fi,30,0);CHECK(fi==oi);CHECK(r.rollback==s.rollback);same(on,off);checks++;
  }
 }
 setenv("M3_MIN_ASSOCIATIONS","21",1);bool threw=false;try{Stage12::thresholdLimits();}catch(...){threw=true;}CHECK(threw);
 std::cout<<"PASS cases="<<checks<<" C0_original_filter_native_optimizer_equivalence diagnostics_on_off_pose_slots_outliers_inliers_same seven_triples_boundary_conditions unapproved_tuple_rejected CONTROLLED_ONLY_NOT_NATURAL_PERFORMANCE\n";return 0;
 }catch(std::exception&e){std::cerr<<e.what()<<"\n";return 1;}}
