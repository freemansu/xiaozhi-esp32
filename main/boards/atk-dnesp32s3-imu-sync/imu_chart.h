#ifndef IMU_SYNC_IMU_CHART_H_
#define IMU_SYNC_IMU_CHART_H_

#include <driver/i2c_master.h>

#include "audio_recorder.h"
#include "imu_capture.h"

namespace imu_sync {

bool StartImuChart(i2c_master_bus_handle_t i2c_bus, ImuCapture* imu,
                   AudioRecorder* recorder = nullptr);
void SetImuChartRecorder(AudioRecorder* recorder);

}  // namespace imu_sync

#endif  // IMU_SYNC_IMU_CHART_H_
