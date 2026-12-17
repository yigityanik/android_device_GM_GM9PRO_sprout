/* Copyright (c) 2015-2018, The Linux Foundation. All rights reserved.
*
* Redistribution and use in source and binary forms, with or without
* modification, are permitted provided that the following conditions are
* met:
*     * Redistributions of source code must retain the above copyright
*       notice, this list of conditions and the following disclaimer.
*     * Redistributions in binary form must reproduce the above
*       copyright notice, this list of conditions and the following
*       disclaimer in the documentation and/or other materials provided
*       with the distribution.
*     * Neither the name of The Linux Foundation nor the names of its
*       contributors may be used to endorse or promote products derived
*       from this software without specific prior written permission.
*
* THIS SOFTWARE IS PROVIDED "AS IS" AND ANY EXPRESS OR IMPLIED
* WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF
* MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NON-INFRINGEMENT
* ARE DISCLAIMED.  IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS
* BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
* CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
* SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR
* BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
* WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE
* OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN
* IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
*
*/

#define LOG_TAG "QCameraPerf"

#include <stdlib.h>
#include <string>

#include <aidl/android/hardware/power/IPower.h>
#include <android/binder_manager.h>
#include <cutils/properties.h>
#include <utils/Errors.h>
#include <utils/Timers.h>

#include "QCameraPerf.h"
#include "QCameraTrace.h"
#include "QCameraCommon.h"

extern "C" {
#include "mm_camera_dbg.h"
}

namespace qcamera {

using ::aidl::android::hardware::power::IPower;
using ::aidl::google::hardware::power::extension::pixel::IPowerExt;

Mutex                QCameraPerfLockIntf::mMutex;
QCameraPerfLockIntf* QCameraPerfLockIntf::mInstance = NULL;

static const char* perfLockTypeToBoost(PerfLockEnum perfLockType)
{
    switch (perfLockType) {
        case PERF_LOCK_OPEN_CAMERA:
        case PERF_LOCK_START_PREVIEW:
            return "CAMERA_LAUNCH";
        case PERF_LOCK_TAKE_SNAPSHOT:
        case PERF_LOCK_BOKEH_SNAPSHOT:
            return "CAMERA_SHOT";
        default:
            return NULL;
    }
}

QCameraPerfLockMgr::QCameraPerfLockMgr() :
    mState(LOCK_MGR_STATE_UNINITIALIZED)
{
    for (int i = 0; i < PERF_LOCK_COUNT; ++i) {
        mPerfLock[i] = QCameraPerfLock::create((PerfLockEnum)i);

        if (mPerfLock[i] == NULL) {
            mState = LOCK_MGR_STATE_ERROR;
            LOGE("Could not allocate perf locks");

            for (int j = i + 1; j < PERF_LOCK_COUNT; ++j) {
                mPerfLock[j] = NULL;
            }
            return;
        }
    }
    mState = LOCK_MGR_STATE_READY;
}

QCameraPerfLockMgr::~QCameraPerfLockMgr()
{
    for (int i = 0; i < PERF_LOCK_COUNT; ++i) {
        if (mPerfLock[i]) {
            delete mPerfLock[i];
        }
    }
}

bool QCameraPerfLockMgr::acquirePerfLock(
        PerfLockEnum perfLockType,
        uint32_t     timer)
{
    bool ret = false;
    if ((mState == LOCK_MGR_STATE_READY) &&
        isValidPerfLockEnum(perfLockType)) {
        ret = mPerfLock[perfLockType]->acquirePerfLock(true, timer);
    }
    return ret;
}

bool QCameraPerfLockMgr::acquirePerfLockIfExpired(
        PerfLockEnum perfLockType,
        uint32_t     timer)
{
    bool ret = false;
    if ((mState == LOCK_MGR_STATE_READY) &&
        isValidPerfLockEnum(perfLockType)) {
        ret = mPerfLock[perfLockType]->acquirePerfLock(false, timer);
    }
    return ret;
}

bool QCameraPerfLockMgr::releasePerfLock(
        PerfLockEnum perfLockType)
{
    bool ret = false;
    if ((mState == LOCK_MGR_STATE_READY) &&
        isValidPerfLockEnum(perfLockType)) {
        ret = mPerfLock[perfLockType]->releasePerfLock();
    }
    return ret;
}

void QCameraPerfLockMgr::powerHintInternal(
        PerfLockEnum perfLockType,
        power_hint_t powerHint,
        bool         enable)
{
    if ((mState == LOCK_MGR_STATE_READY) &&
        isValidPerfLockEnum(perfLockType)) {
        mPerfLock[perfLockType]->powerHintInternal(powerHint, enable);
    }
}

QCameraPerfLock* QCameraPerfLock::create(
        PerfLockEnum perfLockType)
{
    QCameraPerfLock *perfLock = NULL;

    if (perfLockType < PERF_LOCK_COUNT) {
        QCameraPerfLockIntf *perfLockIntf = QCameraPerfLockIntf::createSingleton();
        if (perfLockIntf) {
            perfLock = new QCameraPerfLock(perfLockType, perfLockIntf);
        }
    }
    return perfLock;
}

QCameraPerfLock::QCameraPerfLock(
        PerfLockEnum         perfLockType,
        QCameraPerfLockIntf *perfLockIntf) :
        mAcquired(false),
        mRefCount(0),
        mTimeOut(0),
        mPerfLockType(perfLockType),
        mPerfLockIntf(perfLockIntf)
{
}

QCameraPerfLock::~QCameraPerfLock()
{
    if (mAcquired) {
        const char *boost = perfLockTypeToBoost(mPerfLockType);
        if (boost) {
            mPerfLockIntf->setBoost(boost, -1);
        }
    }
    QCameraPerfLockIntf::deleteInstance();
}

bool QCameraPerfLock::isTimedOut()
{
    if (mTimeOut && (systemTime() > mTimeOut)) {
        return true;
    }
    return false;
}

void inline QCameraPerfLock::restartTimer(
        uint32_t timer)
{
    if (timer > 0) {
        mTimeOut = systemTime() + ms2ns(timer);
    }
}

bool QCameraPerfLock::acquirePerfLock(
        bool     forceReaquirePerfLock,
        uint32_t timer)
{
    bool ret = true;
    Mutex::Autolock lock(mMutex);

    const char *boost = perfLockTypeToBoost(mPerfLockType);
    if (!boost) {
        return true;
    }

    if (isTimedOut()) {
        mAcquired = false;
        mRefCount = 0;
    }

    if ((mRefCount == 0) || forceReaquirePerfLock) {
        if (mPerfLockIntf->setBoost(boost, static_cast<int32_t>(timer))) {
            mAcquired = true;
            ++mRefCount;
            restartTimer(timer);
        } else {
            ret = false;
        }
    }

    return ret;
}

bool QCameraPerfLock::releasePerfLock()
{
    bool ret = true;
    Mutex::Autolock lock(mMutex);

    const char *boost = perfLockTypeToBoost(mPerfLockType);
    if (!boost) {
        return true;
    }

    if (mAcquired) {
        if (isTimedOut()) {
            mAcquired = false;
            mRefCount = 0;
        } else if (--mRefCount == 0) {
            mAcquired = false;
            mTimeOut = 0;
            if (!mPerfLockIntf->setBoost(boost, -1)) {
                ret = false;
            }
        }
    }

    return ret;
}

void QCameraPerfLock::powerHintInternal(
        power_hint_t powerHint,
        bool         enable)
{
    (void)powerHint;
    (void)enable;
}

void QCameraPerfLockIntf::ensurePowerExtLocked()
{
    if (mPowerExt != nullptr) {
        return;
    }

    const std::string instance = std::string() + IPower::descriptor + "/default";
    ndk::SpAIBinder pwBinder(AServiceManager_checkService(instance.c_str()));
    if (pwBinder.get() == nullptr) {
        return;
    }

    ndk::SpAIBinder extBinder;
    if (AIBinder_getExtension(pwBinder.get(), extBinder.getR()) == STATUS_OK &&
        extBinder.get() != nullptr) {
        mPowerExt = IPowerExt::fromBinder(extBinder);
    }
}

bool QCameraPerfLockIntf::setBoost(const char *boost, int32_t durationMs)
{
    Mutex::Autolock lock(mIntfMutex);

    ensurePowerExtLocked();
    if (mPowerExt == nullptr) {
        return false;
    }

    auto status = mPowerExt->setBoost(boost, durationMs);
    if (!status.isOk()) {
        mPowerExt = nullptr;
        return false;
    }

    return true;
}

QCameraPerfLockIntf* QCameraPerfLockIntf::createSingleton()
{
    Mutex::Autolock lock(mMutex);

    if (mInstance == NULL) {
        char value[PROPERTY_VALUE_MAX];
        property_get("persist.vendor.camera.perflock.enable", value, "1");
        if (atoi(value)) {
            mInstance = new QCameraPerfLockIntf();
        }
    }

    if (mInstance) {
        ++(mInstance->mRefCount);
    }

    return mInstance;
}

void QCameraPerfLockIntf::deleteInstance()
{
    Mutex::Autolock lock(mMutex);

    if (mInstance && (--(mInstance->mRefCount) == 0)) {
        delete mInstance;
        mInstance = NULL;
    }
}

QCameraPerfLockIntf::~QCameraPerfLockIntf()
{
    mPowerExt = nullptr;
}

}; // namespace qcamera
