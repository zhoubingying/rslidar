#pragma once
#include <memory>

#include "cyber/cyber.h"
#include "cyber/component/component.h"
#include "modules/common_msgs/sensor_msgs/pointcloud.pb.h"
#include <gflags/gflags.h>
#include "rslidar.pb.h"

#include <mutex>
#include <queue>

#include <cstdio>
#include <string>
#include <fstream>
#include <thread>
#include <chrono>
#include <atomic>
#include <cyber/time/time.h>
#include "cyber/common/util.h"
#include <unistd.h> 
 
#include <iostream>
#include <iomanip>
#include <chrono>
#include <ctime>
#include <sstream>

namespace apollo {
class BenchmarkPointCloudReaderComponent final : public cyber::Component<> {
public:
    bool Init() override;
    void Shutdown() override;
    void OnPointCloudTopic(const std::shared_ptr<apollo::drivers::PointCloud>& cmd);

 private:    
    apollo::drivers::rs::BenchmarkTestConfig config_;
    std::shared_ptr<apollo::cyber::Reader<apollo::drivers::PointCloud>> topic_reader;
    std::ofstream output_file;
    std::mutex file_mutex; 
    int delay_time;
    int test_count;  
};

CYBER_REGISTER_COMPONENT(BenchmarkPointCloudReaderComponent)

} // namespace apollo