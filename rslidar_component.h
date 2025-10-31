/******************************************************************************
 * Copyright 2023 The Apollo Authors. All Rights Reserved.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 * http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *****************************************************************************/

/******************************************************************************
 * @file rslidar_component.h
 *****************************************************************************/

#pragma once
#include <memory>

#include <memory>
#include <atomic>
#include <string>
#include "cyber/cyber.h"
#include "cyber/component/component.h"
#include "rs_driver/api/lidar_driver.hpp"
#include "rs_driver/driver/driver_param.hpp"
#include "rs_driver/msg/packet.hpp"
#include "rs_driver/msg/point_cloud_msg.hpp"
#include "proto/rs.pb.h"
#include "proto/rslidar.pb.h"
#include "modules/common_msgs/sensor_msgs/pointcloud.pb.h"

namespace apollo {
namespace drivers {
namespace lidar {
using apollo::drivers::rs::Config;
using apollo::drivers::rs::LidarConfigBase;
using apollo::drivers::rs::LidarConfigBase_SourceType_RAW_PACKET;
using apollo::drivers::rs::LidarConfigBase_SourceType_ONLINE_LIDAR;
using PointT = PointXYZIRT ;
using PointCloudMsg = PointCloudT<PointT>;
using ::robosense::lidar::InputType;


class RsComponent final
  : public cyber::Component<> {
   public:
  bool Init() override;
  void ReadScanCallback(const std::shared_ptr<robosense::RobosenseScanPacket>& scan_message);
  void RsPacketCallback(const ::robosense::lidar::Packet& lidar_packet);
  std::shared_ptr<PointCloudMsg> RsCloudAllocateCallback();
  void RsCloudCallback(std::shared_ptr<PointCloudMsg> rs_cloud);
  void PreparePointsMsg(PointCloud& msg);
  void ProcessCloud();

 private:
  std::shared_ptr<::robosense::lidar::LidarDriver<PointCloudMsg>> driver_ptr_;
  Config conf_;
  int seq_ = 0;
  std::string frame_id_{""};
  std::atomic<int> pcd_sequence_num_{0};
  std::shared_ptr<cyber::Writer<robosense::RobosenseScanPacket>> scan_writer_{nullptr};
  std::shared_ptr<cyber::Reader<robosense::RobosenseScanPacket>> scan_reader_{nullptr};
  std::shared_ptr<cyber::Writer<PointCloud>> pcd_writer_{nullptr};

  bool InitConverter(const LidarConfigBase& lidar_config_base) {
    pcd_writer_ = this->node_->CreateWriter<PointCloud>(lidar_config_base.point_cloud_channel());
    if(pcd_writer_ == nullptr) {
      return false;
    }
    if (lidar_config_base.source_type() == 1) {
      scan_reader_ = this->node_->CreateReader<robosense::RobosenseScanPacket>(lidar_config_base.scan_channel(), std::bind(&RsComponent::ReadScanCallback, this, std::placeholders::_1));
      if(scan_reader_ == nullptr) {
        return false;
      }
    }
    frame_id_ = lidar_config_base.frame_id();
    return true;
  }

  bool InitPacket(const LidarConfigBase& lidar_config_base) {
    
   if (lidar_config_base.source_type() == 0) {
      scan_writer_ = this->node_->template CreateWriter<robosense::RobosenseScanPacket>(lidar_config_base.scan_channel());
      if(scan_writer_ == nullptr) {
        return false;
      }
    }
    
    return true;
  }

  bool InitBase(const LidarConfigBase& lidar_config_base) {
      if(!InitPacket(lidar_config_base)) {
        return false;
      }
      if(!InitConverter(lidar_config_base)) {
        return false;
      }
      return true;
  }

  bool WriteScan(const std::shared_ptr<robosense::RobosenseScanPacket>& scan_message) {
    return scan_writer_->Write(scan_message);
  }

  bool WritePointCloud(const std::shared_ptr<PointCloud>& point_cloud) {
    point_cloud->mutable_header()->set_frame_id(frame_id_);
    point_cloud->mutable_header()->set_sequence_num(pcd_sequence_num_.fetch_add(1));
    point_cloud->mutable_header()->set_timestamp_sec(cyber::Time().Now().ToSecond());
    if(!pcd_writer_->Write(point_cloud)) {
      return false;
    }
    return true;
  } 
};

CYBER_REGISTER_COMPONENT(RsComponent)
}
}
} // namespace apollo
