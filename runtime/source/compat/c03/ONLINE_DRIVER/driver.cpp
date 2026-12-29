#include <thread>
#include "IBGPRPreGraphValueCapture.h"
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>
#define CHECK(x) do {if(!(x))throw std::runtime_error(#x);}while(0)
#if defined(PG_UNIT_TEST)
#include <atomic>
#include <cstdlib>
#include <new>
static std::atomic<size_t> allocations{0};
void* operator new(size_t n){++allocations;if(void*p=std::malloc(n?n:1))return p;throw std::bad_alloc();}
void* operator new[](size_t n){return ::operator new(n);}
void operator delete(void*p) noexcept {std::free(p);}
void operator delete[](void*p) noexcept {std::free(p);}
void operator delete(void*p,size_t) noexcept {std::free(p);}
void operator delete[](void*p,size_t) noexcept {std::free(p);}
int main(int argc,char**argv){try{
 int evaluated=0;PG_EVENT(PreGraph::Write,++evaluated);CHECK(evaluated==0);
#ifndef IBGPR_PREGRAPH_ENABLED
 std::cout<<"T4_COMPILE_OFF PASS no support linked no argument evaluation\n";return 0;
#else
 using namespace PreGraph;CHECK(Status().capacity==0);CHECK(argc==2);std::string dir=argv[1];
 bool refused=false;try{Start(1,4,1);}catch(...){refused=true;}CHECK(refused);
 Start(1,8,8*sizeof(Event));
 {PG_SCOPE(root,1,42);PG_EVENT(Write,2,42,7,3.5);CHECK(!Close());bool blocked=false;try{Release();}catch(...){blocked=true;}CHECK(blocked);
 std::thread other([&]{PG_EVENT(Write,++evaluated);CHECK(!enabled);});other.join();CHECK(evaluated==0);}
 CHECK(Close());CHECK(Close());CHECK(Status().written==3);CHECK(!Status().incomplete);Export((dir+"/normal.csv").c_str());CHECK(Status().exported==3);Release();
 std::cout<<"T1 normal PASS\n";
 Start(2,2,2*sizeof(Event));{PG_SCOPE(root,1,42);PG_EVENT(Write,0,42,7);PG_EVENT(Write,0,42,8);}CHECK(Close());CHECK(Status().written==2);CHECK(Status().dropped==2);CHECK(Status().high_watermark==2);CHECK(Status().gaps==2);CHECK(Status().missing_end==1);CHECK(Status().incomplete);Export((dir+"/overflow.csv").c_str());Release();
 std::cout<<"T1 overflow / T2 gap missing-end PASS\n";
 Start(3,8,8*sizeof(Event));Emit(Write,0,U,U,0,99);CHECK(Close());CHECK(Status().bad_parent==1);Export((dir+"/bad_parent.csv").c_str());Release();
 Start(4,8,8*sizeof(Event));try{PG_SCOPE(root,1,0);throw std::runtime_error("injected");}catch(...){}CHECK(Close());CHECK(Status().active==0);CHECK(Status().incomplete);Export((dir+"/exception.csv").c_str());Release();
 Start(5,8,8*sizeof(Event));{PG_SCOPE(root,1,0);ResetBoundary();CHECK(!Close());}CHECK(Close());CHECK(Status().incomplete);CHECK(!enabled);auto reset_written=Status().written;PG_EVENT(Write,++evaluated);CHECK(Status().written==reset_written);CHECK(evaluated==0);Export((dir+"/reset.csv").c_str());
 bool duplicate=false;try{Export((dir+"/reset.csv").c_str());}catch(...){duplicate=true;}CHECK(duplicate);Release();
 std::cout<<"T2 parent / T3 close reset exception export-exclusivity PASS\n";
 Start(9,8,8*sizeof(Event));Emit(Begin,0,U,U,0,99);Emit(End,0,U,U,0,1);Emit(End,0,U,U,0,99);CHECK(Close());CHECK(Status().incomplete);CHECK(Status().bad_parent>0);Release();
 Start(6,16,16*sizeof(Event));auto before=allocations.load();{PG_SCOPE(root,1,0);PG_EVENT(Write,0,0,0);{PG_SCOPE(child,2,0);PG_EVENT(Clear,0,0,0);}}CHECK(allocations.load()==before);CHECK(Close());Release();
 auto off_before=allocations.load();PG_EVENT(Write,++evaluated);CHECK(evaluated==0);CHECK(allocations.load()==off_before);
 std::cout<<"T4 hot append/scope zero new allocations PASS\n";
 std::cout<<"T4 runtime OFF PASS sizeof="<<sizeof(Event)<<" alignof="<<alignof(Event)<<"\n";return 0;
#endif
}catch(const std::exception&e){std::cerr<<"FAIL "<<e.what()<<'\n';return 1;}}
#elif defined(PG_INTEGRATION_TEST)
#include "Frame.h"
#include "ORBmatcher.h"
#include "MapPoint.h"
#include "Map.h"
#include <fstream>
#include <opencv2/core.hpp>
int main(int argc,char**argv){try{
 CHECK(argc==2);using namespace ORB_SLAM2;Frame f;f.mnId=42;f.N=1;f.mbf=4;
 f.mvKeys.push_back(cv::KeyPoint(1,1,1));f.mvKeysUn=f.mvKeys;
 cv::Mat depth(3,3,CV_32F,cv::Scalar(2));f.ComputeStereoFromRGBD(depth);auto a=f.mvDepth;auto b=f.mvuRight;
 PreGraph::Start(7,128,128*sizeof(PreGraph::Event));
 {PG_SCOPE(root,1,42);f.ComputeStereoFromRGBD(depth);ORBmatcher matcher;std::vector<MapPoint*> none;CHECK(matcher.SearchByProjection(f,none,1.f)==0);}
 CHECK(a==f.mvDepth);CHECK(b==f.mvuRight);CHECK(PreGraph::Close());CHECK(!PreGraph::Status().incomplete);CHECK(PreGraph::Status().written==7);PreGraph::Export(argv[1]);PreGraph::Release();
 f.SetPose(cv::Mat::eye(4,4,CV_32F));f.mnScaleLevels=1;f.mvScaleFactors={1.f};f.mDescriptors=cv::Mat::zeros(1,32,CV_8U);f.mvpMapPoints.assign(1,nullptr);f.mvbOutlier.assign(1,false);
 Frame::mnMinX=0;Frame::mnMinY=0;Frame::mnMaxX=3;Frame::mnMaxY=3;Frame::mfGridElementWidthInv=1;Frame::mfGridElementHeightInv=1;f.mGrid[1][1].push_back(0);
 Map map;cv::Mat pos=(cv::Mat_<float>(3,1)<<0,0,2);MapPoint point(pos,&map,&f,0,false);point.mbTrackInView=true;point.mnTrackScaleLevel=0;point.mTrackViewCos=1;point.mTrackProjX=1;point.mTrackProjY=1;point.mTrackProjXR=-1;
 ORBmatcher realMatcher;std::vector<MapPoint*> source{&point};CHECK(realMatcher.SearchByProjection(f,source,1.f)==1);CHECK(f.mvpMapPoints[0]==&point);f.mvpMapPoints[0]=nullptr;
 PreGraph::Start(8,128,128*sizeof(PreGraph::Event));{PG_SCOPE(root,1,42);CHECK(realMatcher.SearchByProjection(f,source,1.f)==1);CHECK(f.mvpMapPoints[0]==&point);f.mvpMapPoints[0]=nullptr;point.mbTrackInView=false;CHECK(realMatcher.SearchByProjection(f,source,1.f)==0);}CHECK(PreGraph::Close());CHECK(!PreGraph::Status().incomplete);PreGraph::Export((std::string(argv[1])+".accepted.csv").c_str());PreGraph::Release();f.mvpMapPoints[0]=nullptr;
 point.mbTrackInView=true;point.mTrackProjXR=100;f.mvuRight[0]=1;
 PreGraph::Start(18,128,128*sizeof(PreGraph::Event));{PG_SCOPE(root,1,42);CHECK(realMatcher.SearchByProjection(f,source,1.f)==0);CHECK(f.mvpMapPoints[0]==nullptr);}
 CHECK(PreGraph::Close());CHECK(!PreGraph::Status().incomplete);PreGraph::Export((std::string(argv[1])+".stereo_reject.csv").c_str());PreGraph::Release();
 std::ifstream maps("/proc/self/maps");std::ofstream mapping(std::string(argv[1])+".maps");mapping<<maps.rdbuf();CHECK(mapping.good());
 std::cout<<"T5 actual selected MapPoint Frame slot OFF/ON PASS\n";
 std::cout<<"T5 actual Frame RGBD depth OFF/ON and actual Matcher empty-input PASS\n";return 0;
}catch(const std::exception&e){std::cerr<<"FAIL "<<e.what()<<'\n';return 1;}}
#else
#include "System.h"
#include "Tracking.h"
#include "IBGPRInvocationDiagnostics.h"
#include <opencv2/imgcodecs.hpp>
#include <fstream>
#include <sstream>
#include <iostream>
#include <iomanip>
#include <cstdlib>
#include <stdexcept>
#include <chrono>
#include "Thirdparty/DBoW2/DUtils/Random.h"

#ifdef IBGPR_PREGRAPH_ENABLED
struct CaptureOwner {
 std::string path;bool started=false,normal=false;
 explicit CaptureOwner(const char* out):path(std::string(out)+"/pregraph.csv") {
  const char* mode=std::getenv("IBGPR_PREGRAPH_CAPTURE");if(!mode||std::string(mode)=="0")return;
  if(std::string(mode)!="1")throw std::invalid_argument("capture must be 0 or 1");
  auto number=[](const char* name){const char* v=std::getenv(name);if(!v||!*v)throw std::invalid_argument("explicit capacity/max bytes required");for(const char*p=v;*p;++p)if(*p<'0'||*p>'9')throw std::invalid_argument("unsigned capacity required");return std::stoull(v);};
  auto cap=number("IBGPR_PREGRAPH_CAPACITY"),bytes=number("IBGPR_PREGRAPH_MAX_BYTES");
  PreGraph::Start(number("IBGPR_PREGRAPH_RUN_ID"),cap,bytes);started=true;
  std::cout<<"PREGRAPH capacity="<<cap<<" sizeof="<<sizeof(PreGraph::Event)<<" bytes="<<cap*sizeof(PreGraph::Event)<<'\n';
 }
 ~CaptureOwner(){if(!started)return;try{if(!normal)PreGraph::Incomplete();if(!PreGraph::Close()){std::cerr<<"PREGRAPH active producer: export prohibited\n";return;}PreGraph::Export(path.c_str());PreGraph::Release();}catch(const std::exception&e){std::cerr<<"PREGRAPH_EXPORT_FAILED "<<e.what()<<'\n';}}
 void Finish(){if(!started)return;normal=true;if(!PreGraph::Close())throw std::runtime_error("active producer at shutdown");PreGraph::Export(path.c_str());PreGraph::Release();started=false;}
};
#else
struct CaptureOwner{explicit CaptureOwner(const char*){}void Finish(){}};
#endif

int main(int argc,char**argv){std::cout.setf(std::ios::unitbuf);try{
 if(argc!=5)throw std::runtime_error("vocabulary settings dataset association required");
 const char* count=std::getenv("IBGPR_PREFLIGHT_MAX_FRAMES"),*out=std::getenv("ORB_SLAM2_OUTPUT_DIR");if(!count||!out)throw std::runtime_error("explicit bounded configuration required");
 char* end=nullptr;long limit=std::strtol(count,&end,10);if(*end||limit<3||limit>100000)throw std::runtime_error("frame count outside engineering bounds");
 const char* seedRaw=std::getenv("IBGPR_REPEAT_SEED");if(!seedRaw)throw std::runtime_error("repeat seed required");
 char* seedEnd=nullptr;long seed=std::strtol(seedRaw,&seedEnd,10);if(*seedEnd||seed<0)throw std::runtime_error("invalid repeat seed");
 std::srand(static_cast<unsigned>(seed));DUtils::Random::SeedRandOnce(static_cast<int>(seed));cv::setRNGSeed(static_cast<int>(seed));
 cv::setNumThreads(1);std::ifstream assoc(argv[4]);if(!assoc)throw std::runtime_error("association unavailable");
 std::ofstream diag(std::string(out)+"/invocations.jsonl"),frames(std::string(out)+"/frames.jsonl");if(!diag||!frames)throw std::runtime_error("new output unavailable");
 CaptureOwner capture(out);
 ORB_SLAM2::System system(argv[1],argv[2],ORB_SLAM2::System::RGBD,false);
 struct Stop{ORB_SLAM2::System&s;bool done=false;~Stop(){if(!done)try{s.Shutdown();}catch(...){std::terminate();}}}stop{system};
 auto flush=[&]{for(const auto& line:ORB_SLAM2::IBGPRPose::TakeInvocationDiagnostics())diag<<line<<'\n';diag.flush();if(!diag||ORB_SLAM2::IBGPRPose::InvocationDiagnosticLossCount())throw std::runtime_error("diagnostic record loss");};
 std::string line;long n=0,ok=0,poses=0;
 while(n<limit&&std::getline(assoc,line)){
  if(line.empty()||line[0]=='#')continue;std::istringstream input(line);double ts,td;std::string rgb,depth;if(!(input>>ts>>rgb>>td>>depth))throw std::runtime_error("association malformed");
  const auto frameStarted=std::chrono::steady_clock::now();auto image=cv::imread(std::string(argv[3])+"/"+rgb,cv::IMREAD_COLOR),d=cv::imread(std::string(argv[3])+"/"+depth,cv::IMREAD_UNCHANGED);if(image.empty()||d.empty())throw std::runtime_error("image unavailable");
  std::vector<std::pair<std::vector<double>,int>> detections;
  const auto detStart=std::chrono::steady_clock::now();
  const auto rgbdNs=std::chrono::duration_cast<std::chrono::nanoseconds>(detStart-frameStarted).count();
  const int mode=std::atoi(std::getenv("STAGE12_MODE"));std::string imgPath=std::string(argv[3])+"/"+rgb;std::ostringstream stamp;stamp<<std::setprecision(17)<<ts;setenv("STAGE12_IMAGE",imgPath.c_str(),1);setenv("STAGE12_TIMESTAMP",stamp.str().c_str(),1);setenv("STAGE12_INDEX",std::to_string(n).c_str(),1);setenv("STAGE12_ACTUAL_SEG","0",1);setenv("STAGE12_USE_MASK","0",1);
  auto request=[&](const std::string&type,bool takeBoxes){std::string key=std::string(out)+"/"+type+"_"+std::to_string(n);{std::ofstream q(key+".tmp");q<<n<<" "<<stamp.str()<<"\n"<<imgPath<<"\n";}std::rename((key+".tmp").c_str(),(key+".request").c_str());std::ifstream boxes;for(int k=0;k<30000;++k){boxes.open(key+".response");if(boxes.good())break;boxes.clear();std::this_thread::sleep_for(std::chrono::milliseconds(1));}long idx=-1;double time=0;if(!(boxes>>idx>>time)||idx!=n||std::abs(time-ts)>1e-9)throw std::runtime_error("model response identity/timeout");double x1,y1,x2,y2;int cls;while(boxes>>x1>>y1>>x2>>y2>>cls)if(takeBoxes)detections.push_back({{x1,y1,x2,y2},cls});if(!boxes.eof())throw std::runtime_error("malformed model response");if(type=="seg"){setenv("STAGE12_CURRENT_MASK",(key+".mask.png").c_str(),1);setenv("STAGE12_USE_MASK","1",1);setenv("STAGE12_ACTUAL_SEG","1",1);}};
  if(mode==1||mode==3||mode==4)request("det",true);
  if(mode==2)request("seg",true);
  if(mode==4){const char*p=std::getenv("STAGE12_PERIOD");if(!p||atoi(p)<1)throw std::runtime_error("period missing");if(n%atoi(p)==0)request("seg",false);}
  const auto detNs=std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now()-detStart).count();
  const auto started=std::chrono::steady_clock::now();const auto inputNs=std::chrono::duration_cast<std::chrono::nanoseconds>(started-frameStarted).count();cv::Mat pose;try{PG_SCOPE(pgCall,1,PreGraph::U);pose=system.TrackRGBD(image,d,ts,detections);}catch(...){flush();throw;}
  const auto trackNs=std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now()-started).count();const int state=system.GetTrackingState();ok+=state==ORB_SLAM2::Tracking::OK;poses+=!pose.empty();
  const size_t featureCount=system.GetTrackedKeyPointsUn().size();
  const auto associations=system.GetTrackedMapPoints();size_t associatedCount=0;
  for(auto point:associations) if(point) ++associatedCount;
  frames<<"{\"feature_count\":"<<featureCount<<",\"associated_slot_count\":"<<associatedCount<<",";
  frames<<"\"actual_seg\":"<<std::getenv("STAGE12_ACTUAL_SEG")<<",";
  frames<<"\"rgbd_ns\":"<<rgbdNs<<",\"det_ns\":"<<detNs<<",\"total_frame_ns\":"<<std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now()-frameStarted).count()<<",";
  frames<<std::setprecision(17)<<"\"input_index\":"<<n<<",\"track_ns\":"<<trackNs<<",\"input_load_ns\":"<<inputNs<<",\"detections\":"<<detections.size()<<",\"timestamp\":"<<ts<<",\"tracking_state\":"<<state<<",\"tracking_ok\":"<<(state==ORB_SLAM2::Tracking::OK?"true":"false")<<",\"pose_available\":"<<(!pose.empty()?"true":"false")<<",\"returned_pose\":[";
  if(!pose.empty()){if(pose.type()!=CV_32F||pose.rows!=4||pose.cols!=4)throw std::runtime_error("unexpected pose layout");for(int i=0;i<16;++i){if(i)frames<<',';frames<<pose.at<float>(i/4,i%4);}}frames<<"]}\n";++n;
  if(false)std::cout<<"FRAME,"<<n<<",state,"<<state<<'\n';
 }
 system.Shutdown();stop.done=true;capture.Finish();flush();if(n!=limit)throw std::runtime_error("short input");
 std::cout<<"DIAGNOSTIC_RGBD_COMPLETED,frames,"<<n<<",ok,"<<ok<<",poses,"<<poses<<",workers_joined,1\n";return 0;
 }catch(const std::exception&e){std::cerr<<"DIAGNOSTIC_RGBD_FAIL,"<<e.what()<<'\n';return 1;}}

#endif
