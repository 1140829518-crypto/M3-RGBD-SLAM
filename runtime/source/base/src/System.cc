#include "TemporaryMapPointAccess.h"
#include <exception>
/**
* This file is part of ORB-SLAM2.
*
* Copyright (C) 2014-2016 Raúl Mur-Artal <raulmur at unizar dot es> (University of Zaragoza)
* For more information see <https://github.com/raulmur/ORB_SLAM2>
*
* ORB-SLAM2 is free software: you can redistribute it and/or modify
* it under the terms of the GNU General Public License as published by
* the Free Software Foundation, either version 3 of the License, or
* (at your option) any later version.
*
* ORB-SLAM2 is distributed in the hope that it will be useful,
* but WITHOUT ANY WARRANTY; without even the implied warranty of
* MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
* GNU General Public License for more details.
*
* You should have received a copy of the GNU General Public License
* along with ORB-SLAM2. If not, see <http://www.gnu.org/licenses/>.
*/

//主进程的实现文件

//包含了一些自建库
#include "System.h"
#ifdef B59_LIFECYCLE_TEST_HOOKS
#include "B59LifecycleHooks.h"
#endif
#include "Converter.h"		// TODO 目前还不是很明白这个是做什么的
//包含共有库
#include "Object.h"//zt0
#include <thread>					//多线程
#include <pangolin/pangolin.h>		//可视化界面
#include <iomanip>					//主要是对cin,cout之类的一些操纵运算子
#include <unistd.h>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>
#include <cstdlib>
#ifdef B48_SYSTEM_TEST_HOOKS
#include <atomic>
#endif
namespace ORB_SLAM2
{
#ifdef B48_SYSTEM_TEST_HOOKS
namespace {
std::atomic<int> b48FailStage{-1};
std::atomic<int> b48Started{0}, b48Joined{0}, b48ReleasedAfterJoin{0};
void B48CtorFault(int stage) {
    const char* injected=std::getenv("B48_SYSTEM_FAIL_STAGE");
    const bool envMatch=injected && injected[0]==('0'+stage) && injected[1]=='\0';
    if(envMatch || b48FailStage.load(std::memory_order_relaxed)==stage)
        throw std::runtime_error("B48_TEST_CONSTRUCTOR_FAILURE");
}
}
void B48SetCtorFailStageForTests(int stage) noexcept {
    b48Started.store(0); b48Joined.store(0);
    b48ReleasedAfterJoin.store(0); b48FailStage.store(stage);
}
B48CtorStats B48CtorStatsForTests() noexcept {
    return {b48Started.load(),b48Joined.load(),b48ReleasedAfterJoin.load()};
}
#else
namespace { void B48CtorFault(int) {} }
#endif
namespace {
std::vector<System::TrackedMapPointValue> CaptureTrackedMapPointValues(
    Map* map, const std::vector<MapPoint*>& framePoints)
{
    std::vector<System::TrackedMapPointValue> result(framePoints.size());
    if(!map) return result;
    auto view = map->BorrowMapPoints();
    if(!view) return result;
    std::unordered_map<MapPoint*, MapPoint*> active;
    active.reserve(view.objects().size());
    for(MapPoint* point : view.objects())
        active.emplace(point, point);
    for(std::size_t i = 0; i < framePoints.size(); ++i) {
        const auto found = active.find(framePoints[i]);
        if(found == active.end()) continue;
        MapPoint* point = found->second; // pinned by the Map BorrowedView
        const cv::Mat position = point->GetWorldPos();
        if(position.rows != 3 || position.cols != 1 || position.type() != CV_32F)
            continue;
        result[i].available = true;
        result[i].id = point->mnId;
        result[i].x = position.at<float>(0);
        result[i].y = position.at<float>(1);
        result[i].z = position.at<float>(2);
    }
    return result;
}
}
#ifdef IBGPR_D004_TEST_HOOKS
System::System(Map* map, LocalMapping* mapper, LoopClosing* closer,
               std::thread* mappingThread, std::thread* closingThread)
    : mSensor(RGBD), mpVocabulary(NULL), mpKeyFrameDatabase(NULL),
      mpMap(map), mpTracker(NULL), mpLocalMapper(mapper), mpLoopCloser(closer),
      mpViewer(NULL), mpFrameDrawer(NULL), mpMapDrawer(NULL),
      mptLocalMapping(mappingThread), mptLoopClosing(closingThread),
      mptViewer(NULL), mbReset(false), mbActivateLocalizationMode(false),
      mbDeactivateLocalizationMode(false), mTrackingState(0)
{}
#endif

//系统的构造函数，将会启动其他的线程
System::System(const string &strVocFile,					//词典文件路径
			   const string &strSettingsFile,				//配置文件路径
			   const eSensor sensor,						//传感器类型
               const bool bUseViewer):						//是否使用可视化界面
					 mSensor(sensor), 							//初始化传感器类型
					 mpVocabulary(nullptr), mpKeyFrameDatabase(nullptr), mpMap(nullptr),
                     mpTracker(nullptr), mpLocalMapper(nullptr), mpLoopCloser(nullptr),
                     mpViewer(static_cast<Viewer*>(NULL)), mpFrameDrawer(nullptr),
					 mpMapDrawer(nullptr),		//空。。。对象指针？  TODO
					 mbReset(false),							//无复位标志
					 mbActivateLocalizationMode(false),			//没有这个模式转换标志
					 mbDeactivateLocalizationMode(false), mTrackingState(0)		//没有这个模式转换标志
{
    try {
    // Output welcome message
    cout << endl <<
    "ORB-SLAM2 Copyright (C) 2014-2016 Raul Mur-Artal, University of Zaragoza." << endl <<
    "This program comes with ABSOLUTELY NO WARRANTY;" << endl  <<
    "This is free software, and you are welcome to redistribute it" << endl <<
    "under certain conditions. See LICENSE.txt." << endl << endl;

    // 输出当前传感器类型
    cout << "Input sensor was set to: ";

    if(mSensor==MONOCULAR)
        cout << "Monocular" << endl;
    else if(mSensor==STEREO)
        cout << "Stereo" << endl;
    else if(mSensor==RGBD)
        cout << "RGB-D" << endl;

    //Check settings file
    cv::FileStorage fsSettings(strSettingsFile.c_str(), 	//将配置文件名转换成为字符串
    						   cv::FileStorage::READ);		//只读
    //如果打开失败，就输出调试信息
    if(!fsSettings.isOpened())
    {
       cerr << "Failed to open settings file at: " << strSettingsFile << endl;
       //然后退出
       throw std::runtime_error("System constructor input unavailable");
    }

    //Load ORB Vocabulary
    cout << endl << "Loading ORB Vocabulary. This could take a while..." << endl;

    //建立一个新的ORB字典
    mpVocabulary = new ORBVocabulary();
    //获取字典加载状态
    bool bVocLoad = mpVocabulary->loadFromTextFile(strVocFile);
    //如果加载失败，就输出调试信息
    if(!bVocLoad)
    {
        cerr << "Wrong path to vocabulary. " << endl;
        cerr << "Falied to open at: " << strVocFile << endl;
        //然后退出
        throw std::runtime_error("System constructor input unavailable");
    }
    //否则则说明加载成功
    cout << "Vocabulary loaded!" << endl << endl;

    //Create KeyFrame Database
    mpKeyFrameDatabase = new KeyFrameDatabase(*mpVocabulary);

    //Create the Map
    mpMap = new Map();

    //Create Drawers. These are used by the Viewer
    //这里的帧绘制器和地图绘制器将会被可视化的Viewer所使用
    mpFrameDrawer = new FrameDrawer(mpMap);
    mpMapDrawer = new MapDrawer(mpMap, strSettingsFile);

    //在本主进程中初始化追踪线程
    //Initialize the Tracking thread
    //(it will live in the main thread of execution, the one that called this constructor)
    mpTracker = new Tracking(this,						//现在还不是很明白为什么这里还需要一个this指针  TODO  
    						 mpVocabulary,				//字典
    						 mpFrameDrawer, 			//帧绘制器
    						 mpMapDrawer,				//地图绘制器
                             mpMap, 					//地图
                             mpKeyFrameDatabase, 		//关键帧地图
                             strSettingsFile, 			//设置文件路径
                             mSensor);					//传感器类型iomanip

    //初始化局部建图线程并运行
    //Initialize the Local Mapping thread and launch
    mpLocalMapper = new LocalMapping(mpMap, 				//指定使iomanip
    								 mSensor==MONOCULAR);	// TODO 为什么这个要设置成为MONOCULAR？？？
    //运行这个局部建图线程


    //Initialize the Loop Closing thread and launchiomanip
    mpLoopCloser = new LoopClosing(mpMap, 						//地图
    							   mpKeyFrameDatabase, 			//关键帧数据库
    							   mpVocabulary, 				//ORB字典
    							   mSensor!=MONOCULAR);			//当前的传感器是否是单目
    //创建回环检测线程


    //Initialize the Viewer thread and launch
    B48CtorFault(4); // private fault: before Viewer allocation
    if(bUseViewer)
    {
    	//如果指定了，程序的运行过程中需要运行可视化部分
    	//新建viewer
        mpViewer = new Viewer(this, 			//又是这个
        					  mpFrameDrawer,	//帧绘制器
        					  mpMapDrawer,		//地图绘制器
        					  mpTracker,		//追踪器
        					  strSettingsFile);	//配置文件的访问路径
        //新建viewer线程
        //给运动追踪器设置其查看器
        mpTracker->SetViewer(mpViewer);
    }
    B48CtorFault(5); // private fault: Viewer allocated, no worker started

    //Set pointers between threads
    //设置进程间的指针
    mpTracker->SetLocalMapper(mpLocalMapper);
    mpTracker->SetLoopClosing(mpLoopCloser);

    mpLocalMapper->SetTracker(mpTracker);
    mpLocalMapper->SetLoopCloser(mpLoopCloser);

    mpLoopCloser->SetTracker(mpTracker);
    mpLoopCloser->SetLocalMapper(mpLocalMapper);

    // All dependencies are wired before any worker starts. A partially
    // constructed System is not yet reachable from a Tracking caller.
    B48CtorFault(0);
    mptLocalMapping = new thread(&ORB_SLAM2::LocalMapping::Run, mpLocalMapper);
#ifdef B48_SYSTEM_TEST_HOOKS
    ++b48Started;
#endif
    B48CtorFault(1);
    mptLoopClosing = new thread(&ORB_SLAM2::LoopClosing::Run, mpLoopCloser);
#ifdef B48_SYSTEM_TEST_HOOKS
    ++b48Started;
#endif
    B48CtorFault(2);
    if(mpViewer) mptViewer = new thread(&Viewer::Run, mpViewer);
#ifdef B48_SYSTEM_TEST_HOOKS
    if(mptViewer) ++b48Started;
#endif
#ifdef B60_VIEWER_TEST_HOOKS
    B59LifecycleHooks::Fire("System.BeforeCtorFault3");
#endif
    B48CtorFault(3);
    } catch(...) {
        mTrackingFrameAccessOpen = false;
        try {
            if(mptViewer) mpViewer->RequestFinish();
            if(mptLoopClosing) mpLoopCloser->RequestFinish();
            if(mptLocalMapping) mpLocalMapper->RequestFinish();
            if(mptViewer && mptViewer->joinable()) { mptViewer->join();
#ifdef B48_SYSTEM_TEST_HOOKS
                ++b48Joined;
#endif
            }
            if(mptLocalMapping && mptLocalMapping->joinable()) { mptLocalMapping->join();
#ifdef B48_SYSTEM_TEST_HOOKS
                ++b48Joined;
#endif
            }
            if(mptLoopClosing && mptLoopClosing->joinable()) { mptLoopClosing->join();
#ifdef B48_SYSTEM_TEST_HOOKS
                ++b48Joined;
#endif
            }
        } catch(...) {
            // Never free a worker dependency while its exit is unproven.
            std::terminate();
        }
        #ifdef B48_SYSTEM_TEST_HOOKS
        b48ReleasedAfterJoin.store(b48Joined.load()==b48Started.load()?1:0);
        #endif
        delete mptViewer; delete mptLoopClosing; delete mptLocalMapping;
        delete mpViewer; delete mpLoopCloser; delete mpLocalMapper;
        delete mpTracker; delete mpMapDrawer; delete mpFrameDrawer;
        delete mpMap; delete mpKeyFrameDatabase; delete mpVocabulary;
        throw;
    }
}

//双目输入时的追踪器接口
cv::Mat System::TrackStereo(const cv::Mat &imLeft, 		//左侧图像
							const cv::Mat &imRight, 	//右侧图像
							const double &timestamp)	//时间戳
{
	//检查输入数据类型是否合法
    if(mSensor!=STEREO)
    {
    	//不合法那就退出
        cerr << "ERROR: you called TrackStereo but input sensor was not set to STEREO." << endl;
        exit(-1);
    }   

    if(TrackingTemporaryMapPoints::CurrentThreadHasReadPin())
        throw std::logic_error("Track cannot be entered by a temporary ID reader");
    unique_lock<mutex> trackingAccess(mMutexTrackingFrameAccess);
    mTrackingFinalizationChanged.wait(trackingAccess, [this] {
        return !mTrackingFinalizing || !mTrackingFrameAccessOpen;
    });
    if(!mTrackingFrameAccessOpen) return cv::Mat();
#ifdef IBGPR_P1_TEST_HOOKS
    if(mB20TrackingEnteredHook) mB20TrackingEnteredHook();
#endif

    //检查是否有运行模式的改变
    // Check mode change
    {
    	// 互斥锁，以免mbActivateLocalizationMode、mbDeactivateLocalizationMode被修改
        unique_lock<mutex> lock(mMutexMode);
        //如果激活定位模式
        if(mbActivateLocalizationMode)
        {
        	//调用局部建图器的请求停止函数
            mpLocalMapper->RequestStop();

            // Wait until Local Mapping has effectively stopped
            while(!mpLocalMapper->isStopped())
            {
                usleep(1000);
            }
            //运行到这里的时候，局部建图部分就真正地停止了
            //告知追踪器，现在 只有追踪工作
            mpTracker->InformOnlyTracking(true);// 定位时，只跟踪
            //同时清除定位标记
            mbActivateLocalizationMode = false;// 防止重复执行
        }//如果激活定位模式
        if(mbDeactivateLocalizationMode)
        {
        	//如果取消定位模式
        	//告知追踪器，现在地图构建部分也要开始工作了
            mpTracker->InformOnlyTracking(false);
            //局部建图器要开始工作呢
            mpLocalMapper->Release();
            //清楚标志
            mbDeactivateLocalizationMode = false;// 防止重复执行
        }//如果取消定位模式
    }//检查是否有模式的改变

    ConsumeReset(trackingAccess);
    if(!mTrackingFrameAccessOpen) return cv::Mat();

    cv::Mat Tcw;
    try {
        Tcw = mpTracker->GrabImageStereo(imLeft,imRight,timestamp);
    } catch(...) {
        const auto failure = std::current_exception();
        mTrackingFrameAccessOpen = false;
        ClearTrackingOutput();
        FinalizeFrontend(trackingAccess, false);
        std::rethrow_exception(failure);
    }
    FinalizeFrontend(trackingAccess, false);
    if(!mTrackingFrameAccessOpen) return cv::Mat();

    //给运动追踪状态上锁
    const auto pointValues = CaptureTrackedMapPointValues(
        mpMap, mpTracker->mCurrentFrame.mvpMapPoints);
    unique_lock<mutex> lock2(mMutexState);
    //获取运动追踪状态
    mTrackingState = mpTracker->mState;
    //获取当前帧追踪到的地图点向量指针
    mTrackedMapPoints = mpTracker->mCurrentFrame.mvpMapPoints;
    mTrackedMapPointValues = pointValues;
    //获取当前帧追踪到的关键帧特征点向量的指针
    mTrackedKeyPointsUn = mpTracker->mCurrentFrame.mvKeysUn;
    mTrackedKeyPoints = mpTracker->mCurrentFrame.mvKeys;
    //返回获得的相机运动估计
    return Tcw;
}

//当输入图像 为RGBD时进行的追踪，参数就不在一一说明了
cv::Mat System::TrackRGBD(const cv::Mat &im, 
                        const cv::Mat &depthmap, 
                        const double &timestamp,
                        const vector<std::pair<vector<double>, int>>& detect_result)
{
	//判断输入数据类型是否合法
    if(mSensor!=RGBD)
    {
        cerr << "ERROR: you called TrackRGBD but input sensor was not set to RGBD." << endl;
        exit(-1);
    }    

    if(TrackingTemporaryMapPoints::CurrentThreadHasReadPin())
        throw std::logic_error("Track cannot be entered by a temporary ID reader");
    unique_lock<mutex> trackingAccess(mMutexTrackingFrameAccess);
    mTrackingFinalizationChanged.wait(trackingAccess, [this] {
        return !mTrackingFinalizing || !mTrackingFrameAccessOpen;
    });
    if(!mTrackingFrameAccessOpen) return cv::Mat();
#ifdef IBGPR_P1_TEST_HOOKS
    if(mB20TrackingEnteredHook) mB20TrackingEnteredHook();
#endif

    // Check mode change
    //检查模式改变
    {
        unique_lock<mutex> lock(mMutexMode);
        if(mbActivateLocalizationMode)
        {
            mpLocalMapper->RequestStop();

            // Wait until Local Mapping has effectively stopped
            while(!mpLocalMapper->isStopped())
            {
                usleep(1000);
            }

            mpTracker->InformOnlyTracking(true);
            mbActivateLocalizationMode = false;
        }
        if(mbDeactivateLocalizationMode)
        {
            mpTracker->InformOnlyTracking(false);
            mpLocalMapper->Release();
            mbDeactivateLocalizationMode = false;
        }
    }

    ConsumeReset(trackingAccess);
    if(!mTrackingFrameAccessOpen) return cv::Mat();

    cv::Mat Tcw;
    try {
        Tcw = mpTracker->GrabImageRGBD(im,depthmap,timestamp,detect_result);
    } catch(...) {
        const auto failure = std::current_exception();
        mTrackingFrameAccessOpen = false;
        ClearTrackingOutput();
        FinalizeFrontend(trackingAccess, false);
        std::rethrow_exception(failure);
    }
    FinalizeFrontend(trackingAccess, false);
    if(!mTrackingFrameAccessOpen) return cv::Mat();

    const auto pointValues = CaptureTrackedMapPointValues(
        mpMap, mpTracker->mCurrentFrame.mvpMapPoints);
    unique_lock<mutex> lock2(mMutexState);
    mTrackingState = mpTracker->mState;
    mTrackedMapPoints = mpTracker->mCurrentFrame.mvpMapPoints;
    mTrackedMapPointValues = pointValues;
    mTrackedKeyPointsUn = mpTracker->mCurrentFrame.mvKeysUn;
    mTrackedKeyPoints = mpTracker->mCurrentFrame.mvKeys;
    return Tcw;
}

// cv::Mat System::TrackRGBDwithDetect(const cv::Mat &im, const cv::Mat &depthmap, const double &timestamp, const vector<std::pair<vector<double>, int>>& detect_result)
// {
// 	//判断输入数据类型是否合法
//     if(mSensor!=RGBD)
//     {
//         cerr << "ERROR: you called TrackRGBD but input sensor was not set to RGBD." << endl;
//         exit(-1);
//     }    

//     // Check mode change
//     //检查模式改变
//     {
//         unique_lock<mutex> lock(mMutexMode);
//         if(mbActivateLocalizationMode)
//         {
//             mpLocalMapper->RequestStop();

//             // Wait until Local Mapping has effectively stopped
//             while(!mpLocalMapper->isStopped())
//             {
//                 usleep(1000);
//             }

//             mpTracker->InformOnlyTracking(true);
//             mbActivateLocalizationMode = false;
//         }
//         if(mbDeactivateLocalizationMode)
//         {
//             mpTracker->InformOnlyTracking(false);
//             mpLocalMapper->Release();
//             mbDeactivateLocalizationMode = false;
//         }
//     }

//     // Check reset
//     //检查是否有复位请求
//     {
//     unique_lock<mutex> lock(mMutexReset);
//     if(mbReset)
//     {
//         mpTracker->Reset();
//         mbReset = false;
//     }
//     }
//     //****
//     vector<vector<double>> vfirst;
//     vector<int> vsecond;
//     vector<vector<double>> vperson_box;
//     vector<int> vperson_class;
    
//     // //****清除所有上一帧的残留
//     // vector <int>().swap(vperson_class);
//     // vperson_box.clear();
//     // vfirst.clear();
//     // vsecond.clear();
//     // obj->vdetect_parameter.clear();
//     // obj->ndetect_class.clear();
//     // //*****
//     for (int k=0; k<detect_result.size(); ++k){
//         vfirst.push_back(detect_result[k].first);////把所有物体检测存在了vfirst和vsecond中
//         vsecond.push_back(detect_result[k].second);

//         if (detect_result[k].second == 3){ //把人的检测存在了vperson_box和vperson_class中.  若关注其他类别则再加
//             vperson_box.push_back(detect_result[k].first);
//             vperson_class.push_back(detect_result[k].second);
//         }

//     }
//     // cout << "当前帧的人的数目: " << vperson_class.size() << endl;

//     std::shared_ptr<Object> obj = make_shared<Object>(vperson_box,vperson_class);//obj储存了人的检测框 
       
//     // cout << "obj->ndetect_class is : " << obj->ndetect_class.size() << endl;
//     //****

//     //获得相机位姿的估计
//     cv::Mat Tcw = mpTracker->GrabImageRGBD(im,depthmap,timestamp,detect_result);

//     unique_lock<mutex> lock2(mMutexState);
//     mTrackingState = mpTracker->mState;
//     mTrackedMapPoints = mpTracker->mCurrentFrame.mvpMapPoints;
//     mTrackedKeyPointsUn = mpTracker->mCurrentFrame.mvKeysUn;
//     return Tcw;
// }

//同理，输入为单目图像时的追踪器接口
cv::Mat System::TrackMonocular(const cv::Mat &im, const double &timestamp)//**在进行tracking前进行一些判断及一些状态设定
{
    if(mSensor!=MONOCULAR)
    {
        cerr << "ERROR: you called TrackMonocular but input sensor was not set to Monocular." << endl;
        exit(-1);
    }

    if(TrackingTemporaryMapPoints::CurrentThreadHasReadPin())
        throw std::logic_error("Track cannot be entered by a temporary ID reader");
    unique_lock<mutex> trackingAccess(mMutexTrackingFrameAccess);
    mTrackingFinalizationChanged.wait(trackingAccess, [this] {
        return !mTrackingFinalizing || !mTrackingFrameAccessOpen;
    });
    if(!mTrackingFrameAccessOpen) return cv::Mat();
#ifdef IBGPR_P1_TEST_HOOKS
    if(mB20TrackingEnteredHook) mB20TrackingEnteredHook();
#endif

    // Check mode change
    {
        // 独占锁，主要是为了mbActivateLocalizationMode和mbDeactivateLocalizationMode不会发生混乱
        unique_lock<mutex> lock(mMutexMode);
        // mbActivateLocalizationMode为true会关闭局部地图线程
        if(mbActivateLocalizationMode)
        {
            mpLocalMapper->RequestStop();

            // Wait until Local Mapping has effectively stopped
            while(!mpLocalMapper->isStopped())
            {
                usleep(1000);
            }

            // 局部地图关闭以后，只进行追踪的线程，只计算相机的位姿，没有对局部地图进行更新
            // 设置mbOnlyTracking为真
            mpTracker->InformOnlyTracking(true);
            // 关闭线程可以使得别的线程得到更多的资源
            mbActivateLocalizationMode = false;
        }
        // 如果mbDeactivateLocalizationMode是true，局部地图线程就被释放, 关键帧从局部地图中删除.
        if(mbDeactivateLocalizationMode)
        {
            mpTracker->InformOnlyTracking(false);
            mpLocalMapper->Release();
            mbDeactivateLocalizationMode = false;
        }
    }

    ConsumeReset(trackingAccess);
    if(!mTrackingFrameAccessOpen) return cv::Mat();

    cv::Mat Tcw;
    try {
        Tcw = mpTracker->GrabImageMonocular(im,timestamp);
    } catch(...) {
        const auto failure = std::current_exception();
        mTrackingFrameAccessOpen = false;
        ClearTrackingOutput();
        FinalizeFrontend(trackingAccess, false);
        std::rethrow_exception(failure);
    }
    FinalizeFrontend(trackingAccess, false);
    if(!mTrackingFrameAccessOpen) return cv::Mat();

    const auto pointValues = CaptureTrackedMapPointValues(
        mpMap, mpTracker->mCurrentFrame.mvpMapPoints);
    unique_lock<mutex> lock2(mMutexState);
    mTrackingState = mpTracker->mState;
    mTrackedMapPoints = mpTracker->mCurrentFrame.mvpMapPoints;
    mTrackedMapPointValues = pointValues;
    mTrackedKeyPointsUn = mpTracker->mCurrentFrame.mvKeysUn;
    mTrackedKeyPoints = mpTracker->mCurrentFrame.mvKeys;

    return Tcw;
}

//激活定位模式
void System::ActivateLocalizationMode()
{
	//上锁
    unique_lock<mutex> lock(mMutexMode);
    //设置标志
    mbActivateLocalizationMode = true;
}

//取消定位模式
void System::DeactivateLocalizationMode()
{
    unique_lock<mutex> lock(mMutexMode);
    mbDeactivateLocalizationMode = true;
}

//判断是否地图有较大的改变
bool System::MapChanged()
{
    static int n=0;
    //其实整个函数功能实现的重点还是在这个GetLastBigChangeIdx函数上
    int curn = mpMap->GetLastBigChangeIdx();
    if(n<curn)
    {
        n=curn;
        return true;
    }
    else
        return false;
}

//准备执行复位
void System::Reset()
{
    unique_lock<mutex> lock(mMutexReset);
    mbReset = true;
}

void System::FinalizeFrontend(std::unique_lock<std::mutex>& admission, bool reset)
{
    mTrackingFinalizing = true;
    if(reset) ClearTrackingOutput();
    admission.unlock();
    try {
        if(reset) mpTracker->Reset();
        else mpTracker->CompleteTemporalMapPointFinalization();
    } catch(...) {
        admission.lock();
        mTrackingFrameAccessOpen = false;
        mTrackingFinalizing = false;
        ClearTrackingOutput();
        mTrackingFinalizationChanged.notify_all();
        throw;
    }
    admission.lock();
    mTrackingFinalizing = false;
    mTrackingFinalizationChanged.notify_all();
}

void System::ClearTrackingOutput()
{
    unique_lock<mutex> state(mMutexState);
    mTrackingState = Tracking::LOST;
    mTrackedMapPoints.clear(); mTrackedMapPointValues.clear();
    mTrackedKeyPointsUn.clear(); mTrackedKeyPoints.clear();
}

void System::ConsumeReset(std::unique_lock<std::mutex>& admission)
{
    bool reset;
    {
        unique_lock<mutex> request(mMutexReset);
        reset = mbReset;
        mbReset = false;
    }
    if(reset) FinalizeFrontend(admission, true);
}

//退出
void System::Shutdown()
{
#ifdef B59_LIFECYCLE_TEST_HOOKS
    B59LifecycleHooks::Fire("System.ShutdownAttempt");
#endif
    if(TrackingTemporaryMapPoints::CurrentThreadHasReadPin())
        throw std::logic_error("Shutdown cannot wait for its own temporary ID reader");
    if((mptLoopClosing && mptLoopClosing->get_id()==std::this_thread::get_id()) ||
       (mptLocalMapping && mptLocalMapping->get_id()==std::this_thread::get_id()) ||
       (mptViewer && mptViewer->get_id()==std::this_thread::get_id()))
        throw std::logic_error("System::Shutdown from a worker");
    unique_lock<mutex> shutdown(mShutdownMutex);
#ifdef B59_LIFECYCLE_TEST_HOOKS
    B59LifecycleHooks::Fire("System.ShutdownLockAcquired");
#endif
    if(mShutdownCompleted) return;
    // A running Track call owns this mutex through Frame construction and
    // temporal cleanup. Release it before requesting worker termination.
    {
        unique_lock<mutex> trackingAccess(mMutexTrackingFrameAccess);
        mTrackingFrameAccessOpen = false;
        mTrackingFinalizationChanged.notify_all();
        mTrackingFinalizationChanged.wait(trackingAccess, [this] { return !mTrackingFinalizing; });
    }
#ifdef IBGPR_P1_TEST_HOOKS
    if(mB20AfterShutdownAdmissionHook) mB20AfterShutdownAdmissionHook();
#endif
    // Close this value-query admission and drain in-flight queries before
    // the worker shutdown sequence. No Map or Tracking lock is held here.
    {
        unique_lock<mutex> access(mValueAccessMutex);
        mValueAccessOpen = false;
    }
#ifdef IBGPR_P1_TEST_HOOKS
    if(mAfterTrackedValueCloseHook) mAfterTrackedValueCloseHook();
#endif
    {
        unique_lock<mutex> access(mValueAccessMutex);
        mValueAccessChanged.wait(access, [&] { return mValueReaders == 0; });
    }
	//对局部建图线程和回环检测线程发送终止请求
    mpLocalMapper->RequestFinish();
    mpLoopCloser->RequestFinish();
#ifdef B59_LIFECYCLE_TEST_HOOKS
    B59LifecycleHooks::Fire("System.FinishRequested");
#endif
    //如果使用了可视化窗口查看器
    if(mpViewer)
    {
    	//向查看器发送终止请求
        mpViewer->RequestFinish();
        //等到，知道真正地停止
        while(!mpViewer->isFinished())
            usleep(5000);
    }

    // Wait until all thread have effectively stopped
    while(!mpLocalMapper->isFinished() || 
    	  !mpLoopCloser->isFinished()  || 
    	   mpLoopCloser->isRunningGBA())			//说实在话不是很理解这个 TODO isRunningGBA函数是用来做什么的？
    {
        usleep(5000);
    }

    // A finished flag may be visible just before the thread returns.
    // LoopClosing::SetFinish joins GBA before publishing its finished flag;
    // join the main workers too, without holding any Map or GBA lock.
    if(mptLoopClosing && mptLoopClosing->joinable())
    {
        if(mptLoopClosing->get_id() == std::this_thread::get_id())
            throw std::logic_error("System::Shutdown self-join LoopClosing");
        mptLoopClosing->join();
    }
    if(mptLocalMapping && mptLocalMapping->joinable())
    {
        if(mptLocalMapping->get_id() == std::this_thread::get_id())
            throw std::logic_error("System::Shutdown self-join LocalMapping");
        mptLocalMapping->join();
    }

    if(mptViewer && mptViewer->joinable()) mptViewer->join();
#ifdef B59_LIFECYCLE_TEST_HOOKS
    B59LifecycleHooks::Fire("System.WorkersJoined");
#endif
    // Workers are joined; no frontend or MapUpdate lock is held. Close any
    // temporary objects left by a direct Tracking call or failed construction.
    mpTracker->ReleaseTemporalMapPoints();
    mpTracker->CompleteTemporalMapPointFinalization();
    mShutdownCompleted = true;


    if(mpViewer)
    	//如果使用了可视化的窗口查看器执行这个
    	// TODO 但是不明白这个是做什么的。如果我注释掉了呢？
        pangolin::BindToContext("ORB-SLAM2: Map Viewer");
}

bool System::CaptureShutdownComplete()
{
    std::lock_guard<std::mutex> lock(mShutdownMutex);
    return mShutdownCompleted &&
        (!mptLocalMapping || !mptLocalMapping->joinable()) &&
        (!mptLoopClosing || !mptLoopClosing->joinable()) &&
        (!mptViewer || !mptViewer->joinable());
}

//按照TUM格式保存相机运行轨迹并保存到指定的文件中
void System::SaveTrajectoryTUM(const string &filename)
{
    cout << endl << "Saving camera trajectory to " << filename << " ..." << endl;
    //只有在传感器为双目或者RGBD时才可以工作
    if(mSensor==MONOCULAR)
    {
        cerr << "ERROR: SaveTrajectoryTUM cannot be used for monocular." << endl;
        return;
    }

    //从地图中获取所有的关键帧
    auto keyframeBorrow = mpMap->BorrowKeyFrames();
    if(!keyframeBorrow) return;
    vector<KeyFrame*> vpKFs = keyframeBorrow.objects();
    //根据关键帧生成的先后顺序（id）进行排序
    sort(vpKFs.begin(),vpKFs.end(),KeyFrame::lId);

    // Transform all keyframes so that the first keyframe is at the origin.
    // After a loop closure the first keyframe might not be at the origin.
    // 到原点的转换，获取这个转换矩阵
    cv::Mat Two = vpKFs[0]->GetPoseInverse();

    //文件写入的准备工作
    ofstream f;
    f.open(filename.c_str());
    //*************这个可以理解为，在输出浮点数的时候使用0.3141592654这样的方式而不是使用科学计数法
    f << fixed;

    // Frame pose is stored relative to its reference keyframe (which is optimized by BA and pose graph).
    // We need to get first the keyframe pose and then concatenate the relative transformation.
    // Frames not localized (tracking failure) are not saved.
    // 之前的帧位姿都是基于其参考关键帧的，现在我们把它恢复

    // For each frame we have a reference keyframe (lRit), the timestamp (lT) and a flag
    // which is true when tracking failed (lbL).
    //参考关键帧列表
    list<ORB_SLAM2::KeyFrame*>::iterator lRit = mpTracker->mlpReferences.begin();
    //所有帧对应的时间戳列表
    list<long double>::iterator lT = mpTracker->mlFrameTimes.begin();
    //每帧的追踪状态组成的列表       
    list<bool>::iterator lbL = mpTracker->mlbLost.begin();
    //对于每一个mlRelativeFramePoses中的帧lit
    for(list<cv::Mat>::iterator lit=mpTracker->mlRelativeFramePoses.begin(),
        lend=mpTracker->mlRelativeFramePoses.end();
        lit!=lend;
        lit++, lRit++, lT++, lbL++)		// TODO 为什么是在这里更新参考关键帧？
    {
    	//如果该帧追踪失败，不管它，进行下一个
        if(*lbL)
            continue;

       	//获取其对应的参考关键帧
        KeyFrame* pKF = *lRit;

        //变换矩阵的初始化，初始化为一个单位阵
        cv::Mat Trw = cv::Mat::eye(4,4,CV_32F);

        // If the reference keyframe was culled（剔除）, traverse（扫描？） the spanning tree to get a suitable keyframe.
        while(pKF->isBad())
        {
        	//更新关键帧变换矩阵的初始值，
            Trw = Trw*pKF->mTcp;
            //并且更新到原关键帧的父关键帧
            pKF = pKF->GetParent();
        }//查看当前使用的参考关键帧是否为bad
        // TODO 其实我也是挺好奇，为什么在这里就能够更改掉不合适的参考关键帧了呢

        // TODO 这里的函数GetPose()和上面的mTcp有什么不同？
        //最后一个Two是原点校正
        //最终得到的是参考关键帧相对于世界坐标系的变换
        Trw = Trw*pKF->GetPose()*Two;

        //在此基础上得到相机当前帧相对于世界坐标系的变换
        cv::Mat Tcw = (*lit)*Trw;
        //然后分解出旋转矩阵
        cv::Mat Rwc = Tcw.rowRange(0,3).colRange(0,3).t();
        //以及平移向量
        cv::Mat twc = -Rwc*Tcw.rowRange(0,3).col(3);
        //用四元数表示旋转
        vector<float> q = Converter::toQuaternion(Rwc);

        //然后按照给定的格式输出到文件中
        f << setprecision(6) << *lT << " " <<  setprecision(9) << twc.at<float>(0) << " " << twc.at<float>(1) << " " << twc.at<float>(2) << " " << q[0] << " " << q[1] << " " << q[2] << " " << q[3] << endl;
    }////对于每一个mlRelativeFramePoses中的帧lit所进行的操作

    //操作完毕，关闭文件并且输出调试信息
    f.close();
    cout << endl << "trajectory saved!" << endl;
}

void System::SaveSemanticObjects(const string &filename)
{
    cout << endl << "Saving semantic objects to " << filename << " ..." << endl;
    mpMap->SaveSemanticObjects(filename);
    cout << endl << "semantic objects saved!" << endl;
}

void System::SaveSemanticDynamicStatistics(const string &filename)
{
    cout << endl << "Saving semantic dynamic statistics to " << filename << " ..." << endl;
    mpTracker->SaveSemanticDynamicStatistics(filename);
    cout << endl << "semantic dynamic statistics saved!" << endl;
}


//保存关键帧的轨迹
void System::SaveKeyFrameTrajectoryTUM(const string &filename)
{
    cout << endl << "Saving keyframe trajectory to " << filename << " ..." << endl;

    //获取关键帧vector并按照生成时间对其进行排序
    auto keyframeBorrow = mpMap->BorrowKeyFrames();
    if(!keyframeBorrow) return;
    vector<KeyFrame*> vpKFs = keyframeBorrow.objects();
    sort(vpKFs.begin(),vpKFs.end(),KeyFrame::lId);

    //本来这里需要进行原点校正，但是实际上没有做
    // Transform all keyframes so that the first keyframe is at the origin.
    // After a loop closure the first keyframe might not be at the origin.
    //cv::Mat Two = vpKFs[0]->GetPoseInverse();

    //文件写入的准备操作
    ofstream f;
    f.open(filename.c_str());
    f << fixed;

    //对于每个关键帧
    for(size_t i=0; i<vpKFs.size(); i++)
    {
    	//获取该 关键帧
        KeyFrame* pKF = vpKFs[i];

        //原本有个原点校正，这里注释掉了
       // pKF->SetPose(pKF->GetPose()*Two);

        //如果这个关键帧是bad那么就跳过
        if(pKF->isBad())
            continue;

        //抽取旋转部分和平移部分，前者使用四元数表示
        cv::Mat R = pKF->GetRotation().t();
        vector<float> q = Converter::toQuaternion(R);
        cv::Mat t = pKF->GetCameraCenter();
        //按照给定的格式输出到文件中
        f << setprecision(6) << pKF->mTimeStamp << setprecision(7) << " " << t.at<float>(0) << " " << t.at<float>(1) << " " << t.at<float>(2)
          << " " << q[0] << " " << q[1] << " " << q[2] << " " << q[3] << endl;

    }

    //关闭文件
    f.close();
    cout << endl << "trajectory saved!" << endl;
}

void System::SaveKeyFrameTrajectoryEuroc(const string &filename)//zt1
{
    cout << endl << "Saving keyframe trajectory to " << filename << " ..." << endl;

    //获取关键帧vector并按照生成时间对其进行排序
    auto keyframeBorrow = mpMap->BorrowKeyFrames();
    if(!keyframeBorrow) return;
    vector<KeyFrame*> vpKFs = keyframeBorrow.objects();
    sort(vpKFs.begin(),vpKFs.end(),KeyFrame::lId);

    //本来这里需要进行原点校正，但是实际上没有做
    // Transform all keyframes so that the first keyframe is at the origin.
    // After a loop closure the first keyframe might not be at the origin.
    //cv::Mat Two = vpKFs[0]->GetPoseInverse();

    //文件写入的准备操作
    ofstream f;
    f.open(filename.c_str());
    f << fixed;

    //对于每个关键帧
    for(size_t i=0; i<vpKFs.size(); i++)
    {
    	//获取该 关键帧
        KeyFrame* pKF = vpKFs[i];

        //原本有个原点校正，这里注释掉了
       // pKF->SetPose(pKF->GetPose()*Two);

        //如果这个关键帧是bad那么就跳过
        if(pKF->isBad())
            continue;

        //抽取旋转部分和平移部分，前者使用四元数表示
        cv::Mat R = pKF->GetRotation().t();
        vector<float> q = Converter::toQuaternion(R);
        cv::Mat t = pKF->GetCameraCenter();
        //按照给定的格式输出到文件中
        f <<setprecision(9) <<pKF->mTimeStamp << " " << t.at<float>(0) << " " << t.at<float>(1) << " " << t.at<float>(2)
          << " " << q[0] << " " << q[1] << " " << q[2] << " " << q[3] << endl;

    }

    //关闭文件
    f.close();
    cout << endl << "trajectory saved!" << endl;
}//zt1**************************

//按照KITTI数据集的格式将相机的运动轨迹保存到文件中
void System::SaveTrajectoryKITTI(const string &filename)
{
    cout << endl << "Saving camera trajectory to " << filename << " ..." << endl;
    //检查输入数据的类型
    if(mSensor==MONOCULAR)
    {
        cerr << "ERROR: SaveTrajectoryKITTI cannot be used for monocular." << endl;
        return;
    }

    //下面的操作和前面TUM数据集格式的非常相似，因此不再添加注释
    auto keyframeBorrow = mpMap->BorrowKeyFrames();
    if(!keyframeBorrow) return;
    vector<KeyFrame*> vpKFs = keyframeBorrow.objects();
    sort(vpKFs.begin(),vpKFs.end(),KeyFrame::lId);

    // Transform all keyframes so that the first keyframe is at the origin.
    // After a loop closure the first keyframe might not be at the origin.
    cv::Mat Two = vpKFs[0]->GetPoseInverse();

    ofstream f;
    f.open(filename.c_str());
    f << fixed;

    // Frame pose is stored relative to its reference keyframe (which is optimized by BA and pose graph).
    // We need to get first the keyframe pose and then concatenate the relative transformation.
    // Frames not localized (tracking failure) are not saved.

    // For each frame we have a reference keyframe (lRit), the timestamp (lT) and a flag
    // which is true when tracking failed (lbL).
    list<ORB_SLAM2::KeyFrame*>::iterator lRit = mpTracker->mlpReferences.begin();
    list<long double>::iterator lT = mpTracker->mlFrameTimes.begin();
    for(list<cv::Mat>::iterator lit=mpTracker->mlRelativeFramePoses.begin(), lend=mpTracker->mlRelativeFramePoses.end();lit!=lend;lit++, lRit++, lT++)
    {
        ORB_SLAM2::KeyFrame* pKF = *lRit;

        cv::Mat Trw = cv::Mat::eye(4,4,CV_32F);

        while(pKF->isBad())
        {
          //  cout << "bad parent" << endl;
            Trw = Trw*pKF->mTcp;
            pKF = pKF->GetParent();
        }

        Trw = Trw*pKF->GetPose()*Two;

        cv::Mat Tcw = (*lit)*Trw;
        cv::Mat Rwc = Tcw.rowRange(0,3).colRange(0,3).t();
        cv::Mat twc = -Rwc*Tcw.rowRange(0,3).col(3);

        f << setprecision(9) << Rwc.at<float>(0,0) << " " << Rwc.at<float>(0,1)  << " " << Rwc.at<float>(0,2) << " "  << twc.at<float>(0) << " " <<
             Rwc.at<float>(1,0) << " " << Rwc.at<float>(1,1)  << " " << Rwc.at<float>(1,2) << " "  << twc.at<float>(1) << " " <<
             Rwc.at<float>(2,0) << " " << Rwc.at<float>(2,1)  << " " << Rwc.at<float>(2,2) << " "  << twc.at<float>(2) << endl;
    }
    f.close();
    cout << endl << "trajectory saved!" << endl;
}

//获取追踪器状态
int System::GetTrackingState()
{
    unique_lock<mutex> lock(mMutexState);
    return mTrackingState;
}

//获取追踪到的地图点（其实实际上得到的是一个指针）
vector<MapPoint*> System::GetTrackedMapPoints()
{
    // Do not issue a fresh legacy raw-pointer copy after frontend admission
    // closes. Keep the same lock order as Track* (access before state), and
    // hold admission through the copy so Shutdown cannot retire temporaries
    // between the check and the export. Previously issued copies remain an
    // unresolved external ABI boundary.
    unique_lock<mutex> access(mMutexTrackingFrameAccess);
    if(!mTrackingFrameAccessOpen || mTrackingFinalizing)
        return {};
    unique_lock<mutex> lock(mMutexState);
    return mTrackedMapPoints;
}

vector<System::TrackedMapPointValue> System::GetTrackedMapPointValues()
{
    vector<TrackedMapPointValue> values;
    {
        unique_lock<mutex> lock(mMutexState);
        values = mTrackedMapPointValues;
    }
    const auto invalidate = [&] {
        for(auto& value : values) value = TrackedMapPointValue();
    };
    {
        unique_lock<mutex> access(mValueAccessMutex);
        if(!mValueAccessOpen) {
            invalidate();
            return values;
        }
        ++mValueReaders;
    }
    const auto release = [&] {
        unique_lock<mutex> access(mValueAccessMutex);
        --mValueReaders;
        access.unlock();
        mValueAccessChanged.notify_all();
    };
    try {
        auto view = mpMap ? mpMap->BorrowMapPoints()
                          : Map::BorrowedView<MapPoint>();
        if(!view) {
            invalidate();
        } else {
#ifdef IBGPR_P1_TEST_HOOKS
            if(mAfterTrackedValueBorrowHook) mAfterTrackedValueBorrowHook();
#endif
            std::unordered_set<long unsigned int> activeIds;
            activeIds.reserve(view.objects().size());
            for(MapPoint* point : view.objects()) activeIds.insert(point->mnId);
            for(auto& value : values)
                if(value.available && !activeIds.count(value.id))
                    value = TrackedMapPointValue();
        }
    } catch(...) {
        release();
        throw;
    }
    release();
    return values;
}

vector<System::ARMapPointValue> System::GetMapPointARValuesByIds(
    const vector<long unsigned int>& ids)
{
    vector<ARMapPointValue> values(ids.size());
    {
        unique_lock<mutex> access(mValueAccessMutex);
        if(!mValueAccessOpen) return values;
        ++mValueReaders;
    }
    const auto release = [&] {
        unique_lock<mutex> access(mValueAccessMutex);
        --mValueReaders;
        access.unlock();
        mValueAccessChanged.notify_all();
    };
    try {
        // Map::clear waits for this view before deleting active points. Points
        // removed by EraseMapPoint are not physically deleted by that path.
        auto view = mpMap ? mpMap->BorrowMapPoints()
                          : Map::BorrowedView<MapPoint>();
        if(view) {
#ifdef IBGPR_P1_TEST_HOOKS
            if(mAfterTrackedValueBorrowHook) mAfterTrackedValueBorrowHook();
#endif
            std::unordered_map<long unsigned int, MapPoint*> active;
            active.reserve(view.objects().size());
            for(MapPoint* point : view.objects())
                active.emplace(point->mnId, point);
            for(size_t i = 0; i < ids.size(); ++i) {
                const auto found = active.find(ids[i]);
                if(found == active.end()) continue;
                MapPoint* point = found->second;
                const cv::Mat position = point->GetWorldPos();
                if(position.rows != 3 || position.cols != 1 ||
                   position.type() != CV_32F) continue;
                ARMapPointValue& value = values[i];
                value.available = true;
                value.id = ids[i];
                value.x = position.at<float>(0);
                value.y = position.at<float>(1);
                value.z = position.at<float>(2);
                value.observations = point->Observations();
                value.bad = point->isBad();
            }
        }
    } catch(...) {
        release();
        throw;
    }
    release();
    return values;
}

#ifdef IBGPR_P1_TEST_HOOKS
void System::CaptureTrackedMapPointValuesForTests(
    const std::vector<MapPoint*>& points)
{
    auto values = CaptureTrackedMapPointValues(mpMap, points);
    unique_lock<mutex> lock(mMutexState);
    mTrackedMapPointValues = std::move(values);
}
#endif

//获取追踪到的关键帧的点
vector<cv::KeyPoint> System::GetTrackedKeyPointsUn()
{
    unique_lock<mutex> lock(mMutexState);
    return mTrackedKeyPointsUn;
}
vector<cv::KeyPoint> System::GetTrackedKeyPoints()
{
    unique_lock<mutex> lock(mMutexState);
    return mTrackedKeyPoints;
}
ORB_SLAM2::Frame ORB_SLAM2::System::GetTrackingFrame()//zt为了保存图片新增
{
    unique_lock<mutex> trackingAccess(mMutexTrackingFrameAccess);
    if(!mTrackingFrameAccessOpen || mTrackingFinalizing)
        throw std::logic_error("GetTrackingFrame unavailable during finalization/after Shutdown");
#ifdef IBGPR_P1_TEST_HOOKS
    if(mB20BeforeFrameCopyHook) mB20BeforeFrameCopyHook();
#endif
    return mpTracker->mCurrentFrame;
}
    //zt为了保存图片新增
} //namespace ORB_SLAM
