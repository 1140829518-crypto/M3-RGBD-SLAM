/**
 * @file Map.cc
 * @author guoqing (1337841346@qq.com)
 * @brief 地图的实现
 * @version 0.1
 * @date 2019-02-26
 * 
 * @copyright Copyright (c) 2019
 * 
 */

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


#include "Map.h"
#include "AssociationForensics.h"

#include <iomanip>
#include <fstream>
#include<mutex>
#include <stdexcept>

namespace ORB_SLAM2
{

//构造函数,地图点中最大关键帧id归0
Map::Map():mnMaxKFid(0), mBorrowState(std::make_shared<BorrowState>())
{
}

/*
 * @brief Insert KeyFrame in the map
 * @param pKF KeyFrame
 */
//在地图中插入关键帧,同时更新关键帧的最大id
void Map::AddKeyFrame(KeyFrame *pKF)
{
    unique_lock<mutex> lock(mMutexMap);
    {
        unique_lock<mutex> admission(mBorrowState->mutex);
        if(mBorrowState->closed)
            throw std::logic_error("Map KF publication during clear");
    }
    if(mRetiredKeyFrames.count(pKF))
        throw std::logic_error("retired KF re-publication");
    mspKeyFrames.insert(pKF);
#ifdef B44_FORENSICS_ENABLED
    if(AssociationForensics::Enabled()) {
        AssociationForensics::Event event;
        event.kind=AssociationForensics::Kind::KeyFramePublished;
        event.subject_id=pKF->mnId; // already read below in the original path
        event.subject_instance=AssociationForensics::InstanceOf(pKF);
        event.source_site=301;
        AssociationForensics::TryEmit(event);
    }
#endif
    if(pKF->mnId>mnMaxKFid)
        mnMaxKFid=pKF->mnId;
}

/*
 * @brief Insert MapPoint in the map
 * @param pMP MapPoint
 */
//向地图中插入地图点
void Map::AddMapPoint(MapPoint *pMP)
{
    unique_lock<mutex> lock(mMutexMap);
    {
        unique_lock<mutex> admission(mBorrowState->mutex);
        if(mBorrowState->closed)
            throw std::logic_error("Map MP publication during clear");
    }
    if(mRetiredMapPoints.count(pMP))
        throw std::logic_error("retired MP re-publication");
    mspMapPoints.insert(pMP);
    // Map insertion itself does not establish a safe read lease for pMP.
    // Record publication without dereferencing its numeric ID here.
#ifdef B44_FORENSICS_ENABLED
    if(AssociationForensics::Enabled()) {
        AssociationForensics::Event event;
        event.kind=AssociationForensics::Kind::MapPointPublished;
        event.subject_instance=AssociationForensics::InstanceOf(pMP);
        event.value_a=1; // numeric ID intentionally not dereferenced here
        event.source_site=302;
        AssociationForensics::TryEmit(event);
    }
#endif
}

//*********
//向地图中插入ObjCenters
void Map::AddObjCenters(MapPoint *pMP)
{
    unique_lock<mutex> lock(mMutexMap);
    mspObjCenters.insert(pMP);
    // cout << "mspObjCenters size is : " << mspObjCenters.size() << endl;
}

void Map::EraseAllObjCenters(){
    unique_lock<mutex> lock(mMutexMap);

    mspObjCenters.erase(mspObjCenters.begin() , mspObjCenters.end());
}

vector<MapPoint*> Map::GetAllObjCenters(){
    unique_lock<mutex> lock(mMutexMap);
    return vector<MapPoint*>(mspObjCenters.begin(),mspObjCenters.end());
}

Map::BorrowedView<MapPoint> Map::BorrowObjCenters()
{
    unique_lock<mutex> mapLock(mMutexMap);
    vector<MapPoint*> objects(mspObjCenters.begin(), mspObjCenters.end());
    unique_lock<mutex> admission(mBorrowState->mutex);
    if(mBorrowState->closed) return BorrowedView<MapPoint>();
    ++mBorrowState->readersByThread[std::this_thread::get_id()];
    ++mBorrowState->readers;
    return BorrowedView<MapPoint>(mBorrowState, std::move(objects));
}

SemanticObject* Map::AddOrFuseSemanticObject(SemanticObject* pObj, const float &distTh)
{
    unique_lock<mutex> lock(mMutexMap);

    for(SemanticObject* pExisting : mspSemanticObjects)
    {
        if(!pExisting)
            continue;
        if(pExisting->mnClassId != pObj->mnClassId)
            continue;
        if(pExisting->DistanceTo(*pObj) > distTh)
            continue;

        pExisting->UpdateObservation(pObj->GetBBox(), pObj->GetWorldCenter(), pObj->mnObservedFrameId);
        delete pObj;
        return pExisting;
    }

    mspSemanticObjects.insert(pObj);
    return pObj;
}

vector<SemanticObject*> Map::GetAllSemanticObjects()
{
    unique_lock<mutex> lock(mMutexMap);
    return vector<SemanticObject*>(mspSemanticObjects.begin(), mspSemanticObjects.end());
}

size_t Map::SemanticObjectsInMap()
{
    unique_lock<mutex> lock(mMutexMap);
    return mspSemanticObjects.size();
}

void Map::SaveSemanticObjects(const std::string &filename)
{
    unique_lock<mutex> lock(mMutexMap);

    ofstream f(filename.c_str());
    f << fixed;
    f << "# object_id class_id class_name first_frame last_frame observations "
      << "bbox_left bbox_top bbox_right bbox_bottom center_x center_y center_z" << endl;
    for(SemanticObject* pObj : mspSemanticObjects)
    {
        if(!pObj)
            continue;
        const vector<double> bbox = pObj->GetBBox();
        const cv::Mat center = pObj->GetWorldCenter();
        if(center.empty() || bbox.size() < 4)
            continue;

        f << pObj->mnObjectId << " "
          << pObj->mnClassId << " "
          << pObj->GetClassName() << " "
          << pObj->mnFirstObservedFrameId << " "
          << pObj->mnObservedFrameId << " "
          << pObj->mnObservedCount << " "
          << setprecision(6)
          << bbox[0] << " " << bbox[1] << " " << bbox[2] << " " << bbox[3] << " "
          << setprecision(9)
          << center.at<float>(0) << " " << center.at<float>(1) << " " << center.at<float>(2)
          << endl;
    }
}

//****************

/**
 * @brief 从地图中删除地图点,但是其实这个地图点所占用的内存空间并没有被释放
 * 
 * @param[in] pMP 
 */
void Map::EraseMapPoint(MapPoint *pMP)
{
    unique_lock<mutex> lock(mMutexMap);
    if(mspMapPoints.erase(pMP))
        mRetiredMapPoints.insert(pMP);

    //下面是作者加入的注释. 实际上只是从std::set中删除了地图点的指针, 原先地图点
    //占用的内存区域并没有得到释放
    // TODO: This only erase the pointer.
    // Delete the MapPoint
}

/**
 * @brief Erase KeyFrame from the map
 * @param pKF KeyFrame
 */
void Map::EraseKeyFrame(KeyFrame *pKF)
{
    unique_lock<mutex> lock(mMutexMap);
    //是的,根据值来删除地图点
    if(mspKeyFrames.erase(pKF))
        mRetiredKeyFrames.insert(pKF);

    // TODO: This only erase the pointer.
    // Delete the MapPoint
}

/*
 * @brief 设置参考MapPoints，将用于DrawMapPoints函数画图
 * @param vpMPs Local MapPoints
 */
// 设置参考地图点用于绘图显示局部地图点（红色）
void Map::SetReferenceMapPoints(const vector<MapPoint *> &vpMPs)
{
    unique_lock<mutex> lock(mMutexMap);
    mvpReferenceMapPoints = vpMPs;
}

//REVIEW 这个好像没有用到
void Map::InformNewBigChange()
{
    unique_lock<mutex> lock(mMutexMap);
    mnBigChangeIdx++;
}

//这个在原版的泡泡机器人注释的版本中是没有这个函数和上面的函数的
//REVIEW 目测也是当前在程序中没有被被用到过
int Map::GetLastBigChangeIdx()
{
    unique_lock<mutex> lock(mMutexMap);
    return mnBigChangeIdx;
}

//获取地图中的所有关键帧
vector<KeyFrame*> Map::GetAllKeyFrames()
{
    unique_lock<mutex> lock(mMutexMap);
    return vector<KeyFrame*>(mspKeyFrames.begin(),mspKeyFrames.end());
}

//获取地图中的所有地图点
vector<MapPoint*> Map::GetAllMapPoints()
{
    unique_lock<mutex> lock(mMutexMap);
    return vector<MapPoint*>(mspMapPoints.begin(),mspMapPoints.end());
}

//获取地图点数目
long unsigned int Map::MapPointsInMap()
{
    unique_lock<mutex> lock(mMutexMap);
    return mspMapPoints.size();
}

//获取地图中的关键帧数目
long unsigned int Map::KeyFramesInMap()
{
    unique_lock<mutex> lock(mMutexMap);
    return mspKeyFrames.size();
}

//获取参考地图点
vector<MapPoint*> Map::GetReferenceMapPoints()
{
    unique_lock<mutex> lock(mMutexMap);
    return mvpReferenceMapPoints;
}

Map::BorrowedView<KeyFrame> Map::BorrowKeyFrames()
{
    unique_lock<mutex> mapLock(mMutexMap);
    vector<KeyFrame*> objects(mspKeyFrames.begin(), mspKeyFrames.end());
    unique_lock<mutex> admission(mBorrowState->mutex);
    if(mBorrowState->closed) return BorrowedView<KeyFrame>();
    ++mBorrowState->readersByThread[std::this_thread::get_id()];
    ++mBorrowState->readers;
    return BorrowedView<KeyFrame>(mBorrowState, std::move(objects));
}

Map::BorrowedView<MapPoint> Map::BorrowMapPoints()
{
    unique_lock<mutex> mapLock(mMutexMap);
    vector<MapPoint*> objects(mspMapPoints.begin(), mspMapPoints.end());
    unique_lock<mutex> admission(mBorrowState->mutex);
    if(mBorrowState->closed) return BorrowedView<MapPoint>();
    ++mBorrowState->readersByThread[std::this_thread::get_id()];
    ++mBorrowState->readers;
    return BorrowedView<MapPoint>(mBorrowState, std::move(objects));
}

Map::BorrowedView<MapPoint> Map::BorrowReferenceMapPoints()
{
    unique_lock<mutex> mapLock(mMutexMap);
    vector<MapPoint*> objects(mvpReferenceMapPoints);
    unique_lock<mutex> admission(mBorrowState->mutex);
    if(mBorrowState->closed) return BorrowedView<MapPoint>();
    ++mBorrowState->readersByThread[std::this_thread::get_id()];
    ++mBorrowState->readers;
    return BorrowedView<MapPoint>(mBorrowState, std::move(objects));
}

//获取地图中最大的关键帧id
long unsigned int Map::GetMaxKFid()
{
    unique_lock<mutex> lock(mMutexMap);
    return mnMaxKFid;
}

//清空地图中的数据
void Map::clear()
{
    unique_lock<mutex> clearLock(mMutexClear);
    {
        unique_lock<mutex> mapLock(mMutexMap);
        unique_lock<mutex> admission(mBorrowState->mutex);
        auto self = mBorrowState->readersByThread.find(std::this_thread::get_id());
        if(self != mBorrowState->readersByThread.end() && self->second != 0)
            throw std::logic_error("Map::clear would wait on caller's own borrowed view");
        mBorrowState->closed = true;
    }
#ifdef IBGPR_P1_TEST_HOOKS
    if(mAfterCloseAdmissionHook) mAfterCloseAdmissionHook();
#endif
    // Do not hold a Map lock while waiting for readers or destroying objects.
    {
        unique_lock<mutex> admission(mBorrowState->mutex);
        mBorrowState->changed.wait(admission, [&] {
            return mBorrowState->readers == 0;
        });
    }

    set<MapPoint*> activePoints;
    set<KeyFrame*> activeFrames;
    set<SemanticObject*> semanticObjects;
    {
        unique_lock<mutex> mapLock(mMutexMap);
        activePoints.swap(mspMapPoints);
        activeFrames.swap(mspKeyFrames);
        semanticObjects.swap(mspSemanticObjects);
        mnMaxKFid = 0;
        mvpReferenceMapPoints.clear();
        mvpKeyFrameOrigins.clear();
        mspObjCenters.clear();
    }
    for(MapPoint* p : activePoints) {
        MapPoint::RevokeIdBeforeDeletion(p);
        delete p;
    }
    for(KeyFrame* p : activeFrames) delete p;
    // Erased objects can still be named by legacy raw-pointer caches. Keep
    // them quarantined until those readers are migrated; this preserves the
    // old no-delete-on-Erase behavior rather than introducing a new UAF.
    for(SemanticObject* p : semanticObjects) delete p;
    {
        unique_lock<mutex> mapLock(mMutexMap);
        unique_lock<mutex> admission(mBorrowState->mutex);
        mBorrowState->closed = false; // Map is reused after Tracking reset.
    }
}

} //namespace ORB_SLAM
