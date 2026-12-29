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

#ifndef MAP_H
#define MAP_H

#include "MapPoint.h"
#include "KeyFrame.h"
#include "Frame.h"//***
#include "SemanticObject.h"
#include <set>
#include <condition_variable>
#include <memory>
#include <functional>
#include <utility>
#include <map>
#include <thread>

#include <mutex>



namespace ORB_SLAM2
{

class Frame;
class MapPoint;
class KeyFrame;
class SemanticObject;

/**
 * @brief 地图
 * 
 */
class Map
{
    struct BorrowState {
        std::mutex mutex;
        std::condition_variable changed;
        size_t readers = 0;
        std::map<std::thread::id, size_t> readersByThread;
        bool closed = false;
    };
public:
    /** @brief 构造函数 */
    Map();


    // A borrowed view pins Map-owned KF/MP objects against clear(). Its raw
    // pointers must not escape the view's scope. An empty/invalid view means
    // admission is closed; callers must fail closed.
    template<class T> class BorrowedView {
    public:
        BorrowedView() = default;
        BorrowedView(const BorrowedView&) = delete;
        BorrowedView& operator=(const BorrowedView&) = delete;
        BorrowedView(BorrowedView&& other) noexcept
            : state_(std::move(other.state_)), objects_(std::move(other.objects_)),
              borrowerThread_(other.borrowerThread_) {}
        BorrowedView& operator=(BorrowedView&& other) noexcept {
            if(this != &other) {
                Release();
                state_ = std::move(other.state_);
                objects_ = std::move(other.objects_);
                borrowerThread_ = other.borrowerThread_;
            }
            return *this;
        }
        ~BorrowedView() { Release(); }
        explicit operator bool() const { return static_cast<bool>(state_); }
        const std::vector<T*>& objects() const { return objects_; }
        // A view transferred to another thread must be adopted there before
        // use or release, so self-drain detection names the real holder.
        void AdoptCurrentThread() {
            if(!state_ || borrowerThread_ == std::this_thread::get_id()) return;
            std::lock_guard<std::mutex> lock(state_->mutex);
            ++state_->readersByThread[std::this_thread::get_id()];
            auto old = state_->readersByThread.find(borrowerThread_);
            if(old != state_->readersByThread.end() && --old->second == 0)
                state_->readersByThread.erase(old);
            borrowerThread_ = std::this_thread::get_id();
        }
        void Release() noexcept {
            if(!state_) return;
            auto state = std::move(state_);
            objects_.clear();
            {
                std::lock_guard<std::mutex> lock(state->mutex);
                if(state->readers) --state->readers;
                auto holder = state->readersByThread.find(borrowerThread_);
                if(holder != state->readersByThread.end() && --holder->second == 0)
                    state->readersByThread.erase(holder);
            }
            state->changed.notify_all();
        }
    private:
        friend class Map;
        BorrowedView(std::shared_ptr<BorrowState> state, std::vector<T*> objects)
            : state_(std::move(state)), objects_(std::move(objects)),
              borrowerThread_(std::this_thread::get_id()) {}
        std::shared_ptr<BorrowState> state_;
        std::vector<T*> objects_;
        std::thread::id borrowerThread_;
    };

    BorrowedView<KeyFrame> BorrowKeyFrames();
    BorrowedView<MapPoint> BorrowMapPoints();
    BorrowedView<MapPoint> BorrowReferenceMapPoints();
    // Pins the object-center display read across Map::clear(). The returned
    // addresses must remain inside the view's lifetime.
    BorrowedView<MapPoint> BorrowObjCenters();
#ifdef IBGPR_P1_TEST_HOOKS
    void SetAfterCloseAdmissionHook(std::function<void()> hook) {
        mAfterCloseAdmissionHook = std::move(hook);
    }
#endif

    /**
     * @brief 向地图中添加关键帧
     * 
     * @param[in] pKF 关键帧
     */
    void AddKeyFrame(KeyFrame* pKF);
    /**
     * @brief 向地图中添加地图点
     * 
     * @param[in] pMP 地图点
     */
    void AddMapPoint(MapPoint* pMP);
    /**
     * @brief 从地图中擦除地图点
     * 
     * @param[in] pMP 地图点
     */
    void EraseMapPoint(MapPoint* pMP);
    /**
     * @brief 从地图中删除关键帧
     * @detials 实际上这个函数中目前仅仅是删除了在std::set中保存的地图点的指针,并且删除后
     * 之前的地图点所占用的内存其实并没有得到释放
     * @param[in] pKF 关键帧
     */
    void EraseKeyFrame(KeyFrame* pKF);
    /**
     * @brief 设置参考地图点
     * @detials 一般是指,设置当前帧中的参考地图点; 这些点将用于DrawMapPoints函数画图
     * 
     * @param[in] vpMPs 地图点们
     */
    void SetReferenceMapPoints(const std::vector<MapPoint*> &vpMPs);
    /**
     * @brief 这个函数好像没有被用到过
     * 
     */
    //REVIEW
    void InformNewBigChange();
    /**
     * @brief 获取最大改变;但是这个函数最终好像并没有被使用到
     * 
     * @return int 
     */
    int GetLastBigChangeIdx();

    /**
     * @brief 获取地图中的所有关键帧
     * 
     * @return std::vector<KeyFrame*> 获得的关键帧序列
     */
    std::vector<KeyFrame*> GetAllKeyFrames();
    /**
     * @brief 获取地图中的所有地图点
     * 
     * @return std::vector<MapPoint*> 获得的地图点序列
     */
    std::vector<MapPoint*> GetAllMapPoints();
    /**
     * @brief 获取地图中的所有参考地图点
     * 
     * @return std::vector<MapPoint*> 获得的参考地图点序列
     */
    std::vector<MapPoint*> GetReferenceMapPoints();

    /**
     * @brief 获得当前地图中的地图点个数
     * 
     * @return long unsigned int 个数
     */
    long unsigned int MapPointsInMap();
    /**
     * @brief 获取当前地图中的关键帧个数
     * 
     * @return long unsigned 关键帧个数
     */
    long unsigned  KeyFramesInMap();

    /**
     * @brief 获取关键帧的最大id
     * 
     * @return long unsigned int  id
     */
    long unsigned int GetMaxKFid();

    /** @brief 清空地图 */
    void clear();


    //*********
    void AddObjCenters(MapPoint *pMP);

    void EraseAllObjCenters();

    vector<MapPoint*> GetAllObjCenters();

    // Object-level semantic map
    SemanticObject* AddOrFuseSemanticObject(SemanticObject* pObj, const float &distTh = 0.6f);
    vector<SemanticObject*> GetAllSemanticObjects();
    void SaveSemanticObjects(const std::string &filename);
    size_t SemanticObjectsInMap();

    //**********

    // 保存了最初始的关键帧
    vector<KeyFrame*> mvpKeyFrameOrigins;

    ///当更新地图时的互斥量.回环检测中和局部BA后更新全局地图的时候会用到这个
    std::mutex mMutexMapUpdate;

    // This avoid that two points are created simultaneously in separate threads (id conflict)
    ///为了避免地图点id冲突设计的互斥量
    //? 如果插入的地图点id不同,但是由于误差等原因,产生的地图点非常相近,这个时候怎么处理?
    std::mutex mMutexPointCreation;

    //******
    std::set<MapPoint*> mspObjCenters; 

    std::set<SemanticObject*> mspSemanticObjects;
    
    //******

protected:
    // 存储所有的地图点
    std::set<MapPoint*> mspMapPoints; 
    std::set<MapPoint*> mRetiredMapPoints;

    // 存储所有的关键帧
    std::set<KeyFrame*> mspKeyFrames; 
    std::set<KeyFrame*> mRetiredKeyFrames;

    ///参考地图点
    std::vector<MapPoint*> mvpReferenceMapPoints;
    

    ///当前地图中具有最大ID的关键帧
    long unsigned int mnMaxKFid;

    // 貌似在程序中并没有被使用过
    // Index related to a big change in the map (loop closure, global BA)
    int mnBigChangeIdx;

    ///类的成员函数在对类成员变量进行操作的时候,防止冲突的互斥量
    std::mutex mMutexMap;
    std::mutex mMutexClear;
    std::shared_ptr<BorrowState> mBorrowState;
#ifdef IBGPR_P1_TEST_HOOKS
    std::function<void()> mAfterCloseAdmissionHook;
#endif
};

} //namespace ORB_SLAM

#endif // MAP_H
