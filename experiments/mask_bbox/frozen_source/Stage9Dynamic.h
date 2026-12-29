#pragma once
#include <set>
#include <map>
#include <cmath>
#include <cstdio>
#include <cstdlib>
namespace Stage9 {
static thread_local std::vector<cv::Rect2d> boxes;
inline int mode(){const char* p=std::getenv("STAGE9_DYNAMIC");return p?std::atoi(p):0;}
inline void begin(const std::vector<std::pair<std::vector<double>,int>>& ds){boxes.clear();if(!mode())return;for(auto& d:ds)if(d.second==0&&d.first.size()>=4)boxes.emplace_back(d.first[0],d.first[1],d.first[2]-d.first[0],d.first[3]-d.first[1]);}
inline bool inside(const cv::Point2f& p){for(auto& b:boxes)if(b.contains(cv::Point2d(p.x,p.y)))return true;return false;}
inline bool geometry(ORB_SLAM2::Frame& f,int i,ORB_SLAM2::MapPoint* mp,double& q,double& dz){
 if(f.mTcw.empty()||!mp||mp->isBad()||mp->GetReplaced())return false;
 cv::Mat x=f.mTcw.rowRange(0,3).colRange(0,3)*mp->GetWorldPos()+f.mTcw.rowRange(0,3).col(3);double z=x.at<float>(2);if(!std::isfinite(z)||z<=0)return false;
 double u=f.fx*x.at<float>(0)/z+f.cx,v=f.fy*x.at<float>(1)/z+f.cy;auto k=f.mvKeysUn[i];double a=u-k.pt.x,b=v-k.pt.y;q=(a*a+b*b)*f.mvInvLevelSigma2[k.octave];
 double dep=f.mvDepth[i];dz=dep>0?std::abs(z-dep):-1;return std::isfinite(q);
}
inline void filter(ORB_SLAM2::Frame& f,ORB_SLAM2::Frame& prev){
 const int m=mode();if(!m)return;std::vector<int> reject;int present=0,prior=0,uncertain=0,support=0;std::set<int> cells;
 std::map<ORB_SLAM2::MapPoint*,int> old;for(size_t j=0;j<prev.mvpMapPoints.size();++j)if(prev.mvpMapPoints[j])old[prev.mvpMapPoints[j]]=j;
 for(int i=0;i<f.N;++i){auto* mp=f.mvpMapPoints[i];if(!mp)continue;++present;bool in=inside(f.mvKeys[i].pt);double q,dz;bool valid=geometry(f,i,mp,q,dz);if(!in&&valid&&q<=5.991){++support;auto p=f.mvKeys[i].pt;cells.insert(int(p.y/120)*4+int(p.x/160));}}
 for(int i=0;i<f.N;++i){auto* mp=f.mvpMapPoints[i];if(!mp||!inside(f.mvKeys[i].pt))continue;++prior;if(m==1){reject.push_back(i);continue;}
 double q,dz,oq,od;auto it=old.find(mp);bool valid=geometry(f,i,mp,q,dz);bool ref=it!=old.end()&&geometry(prev,it->second,mp,oq,od)&&oq<=5.991&&od>=0&&od<=.05+.02*prev.mvDepth[it->second];
 if(support>=30&&cells.size()>=6&&valid&&ref&&q>7.815&&dz>.05+.02*f.mvDepth[i]&&f.mvDepth[i]>0)reject.push_back(i);else if(!valid||q>5.991||dz<0)++uncertain;
 }
 std::set<int> remaining;int depths=0;std::set<int> rejected(reject.begin(),reject.end());
 for(int i=0;i<f.N;++i)if(f.mvpMapPoints[i]&&!rejected.count(i)){auto p=f.mvKeys[i].pt;remaining.insert(int(p.y/120)*4+int(p.x/160));if(f.mvDepth[i]>0)++depths;}
 bool rollback=present-int(reject.size())<30||remaining.size()<6||depths<15;
 if(!rollback)for(int i:reject){f.mvpMapPoints[i]=nullptr;f.mvbOutlier[i]=false;}
 static FILE* out=std::fopen("stage9_dynamic.csv","wx");if(out){if(std::ftell(out)==0)std::fprintf(out,"frame,mode,boxes,present,prior,proposed_reject,rejected,uncertain,background_support,background_cells,fallback,remaining,positive_depth_remaining\n");std::fprintf(out,"%lu,%d,%zu,%d,%d,%zu,%zu,%d,%d,%zu,%d,%zu,%d\n",f.mnId,m,boxes.size(),present,prior,reject.size(),rollback?size_t(0):reject.size(),uncertain,support,cells.size(),int(rollback),size_t(present)-(rollback?0:reject.size()),depths);std::fflush(out);}
}
}
