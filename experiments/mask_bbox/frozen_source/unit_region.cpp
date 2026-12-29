#include "Frame.h"
#include "MapPoint.h"
#include "Map.h"
#include "Optimizer.h"
#include "Stage12.h"
#include <fstream>
#include <algorithm>
#include <memory>
#include <stdexcept>
#include <iostream>

using namespace ORB_SLAM2;
#define CHECK(x) do { if(!(x)) throw std::runtime_error(#x); } while(0)

static void pgm(const char* name,const cv::Mat& value) {
    std::ofstream f(name,std::ios::binary);
    f << "P5\n640 480\n255\n";
    f.write(reinterpret_cast<const char*>(value.data),value.total());
    CHECK(f.good());
}

static void fixture(Frame& f,Map& map,std::vector<std::unique_ptr<MapPoint>>& owned) {
    f.mnId=100;f.N=80;
    Frame::fx=Frame::fy=100;Frame::cx=Frame::cy=0;
    f.mvDepth.assign(80,2);f.mvuRight.assign(80,-1);
    f.mvInvLevelSigma2={1};f.mvScaleFactors={1};f.mnScaleLevels=1;
    f.mDescriptors=cv::Mat::zeros(80,32,CV_8U);
    f.mvpMapPoints.assign(80,nullptr);f.mvbOutlier.assign(80,false);
    f.SetPose(cv::Mat::eye(4,4,CV_32F));
    for(int i=0;i<80;++i) {
        const int cell=i%16;
        const float x=(cell%4)*160+40,y=(cell/4)*120+40;
        f.mvKeys.emplace_back(x,y,1);
    }
    f.mvKeysUn=f.mvKeys;
    // The real MapPoint constructor reads the Frame feature arrays at index i.
    for(int i=0;i<80;++i) {
        const auto p=f.mvKeys[i].pt;
        cv::Mat world=(cv::Mat_<float>(3,1)<<p.x/50,p.y/50,2);
        owned.emplace_back(new MapPoint(world,&map,&f,i,false));
        f.mvpMapPoints[i]=owned.back().get();
    }
}

static Stage12::Stats selected(const Frame& origin,const char* arm) {
    setenv("M3_SELECTION_REGION",arm,1);
    Stage12::begin({});
    Frame test(origin);
    auto stats=Stage12::filter(test,const_cast<Frame&>(origin),2,30);
    CHECK(test.N==origin.N);
    CHECK(cv::norm(test.mTcw-origin.mTcw)==0);
    CHECK(stats.after==int(std::count_if(test.mvpMapPoints.begin(),test.mvpMapPoints.end(),[](MapPoint*p){return p!=nullptr;})));
    Stage12::post(stats,test,static_cast<int>(PoseOptimizationDisposition::NoEstimate),0,30,0);
    return stats;
}

int main(){try {
    Map map;Frame original;std::vector<std::unique_ptr<MapPoint>> owned;
    fixture(original,map,owned);
    setenv("STAGE9_DYNAMIC","1",1);
    setenv("STAGE12_MODE","2",1);
    setenv("STAGE12_INDEX","0",1);
    setenv("STAGE12_CURRENT_MASK","seg_0.mask.png",1);
    cv::Mat mask=cv::Mat::zeros(480,640,CV_8U),box=mask.clone();
    mask.colRange(480,640).setTo(255);
    box.colRange(320,640).setTo(255);
    pgm("seg_0.mask.png",mask);pgm("seg_0.bbox.pgm",box);
    CHECK(Stage12::hit(mask,{520,40})&&Stage12::hit(box,{520,40}));
    CHECK(!Stage12::hit(mask,{360,40})&&Stage12::hit(box,{360,40}));
    CHECK(!Stage12::hit(mask,{200,40})&&!Stage12::hit(box,{200,40}));
    CHECK(!Stage12::hit(mask,{640,40})&&!Stage12::hit(mask,{-0.1f,40}));
    const auto m=selected(original,"MASK"),b=selected(original,"BBOX");
    CHECK(!m.rollback&&!b.rollback&&m.after==60&&b.after==40);
    CHECK(m.bboxOnlyBefore==20&&b.bboxOnlyBefore==20&&m.maskOnlyBefore==0);
    mask.colRange(0,80).setTo(255);pgm("seg_0.mask.png",mask);
    const auto mixedMask=selected(original,"MASK"),mixedBox=selected(original,"BBOX");
    CHECK(mixedMask.maskOnlyBefore==20&&mixedBox.maskOnlyBefore==20);
    CHECK(mixedMask.after==40&&mixedBox.after==40);
    mask.setTo(0);box.setTo(0);pgm("seg_0.mask.png",mask);pgm("seg_0.bbox.pgm",box);
    CHECK(selected(original,"MASK").after==80&&selected(original,"BBOX").after==80);
    box.colRange(0,320).setTo(255);box.colRange(160,480).setTo(255);
    pgm("seg_0.bbox.pgm",box);
    CHECK(Stage12::hit(box,{40,40})&&Stage12::hit(box,{360,40}));
    mask.setTo(255);pgm("seg_0.mask.png",mask);
    const auto rollback=selected(original,"MASK");
    CHECK(rollback.rollback&&rollback.after==80&&rollback.removed==0);
    original.mvpMapPoints.assign(80,nullptr);
    std::cout<<"PASS mask_inside box_only outside boundary no_person overlapping_boxes mask_only rollback; synthetic controlled fixture only\n";
    return 0;
}catch(const std::exception&e){std::cerr<<e.what()<<"\n";return 1;}}
