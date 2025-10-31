#include "benchmark_point_cloud_reader_component.h"
 
using namespace std; 
namespace apollo { 
    bool BenchmarkPointCloudReaderComponent::Init() 
    {
        CHECK(ComponentBase::GetProtoConfig(&config_))
            << "Failed to load benchmark reader config file "
            << ComponentBase::ConfigFilePath();  
            
        output_file.open(config_.output_file_path(), std::ios::out);
        if (!output_file.is_open()) {
            AERROR << "Failed to open output file: " << config_.output_file_path();
            return false;
        }

        delay_time = config_.delay_time();
        test_count = config_.test_count();

        AINFO << "** delay_time = " << delay_time << " **";
        AINFO << "** test_count = " << test_count << " ** ";
    
        // 写入文件头
        std::lock_guard<std::mutex> lock(file_mutex);
        output_file << "Delay(ms)" << std::endl;
    
        // Create a reader for the command topic
        topic_reader = node_->CreateReader<apollo::drivers::PointCloud>(
            config_.channel(),
            [this](const std::shared_ptr<apollo::drivers::PointCloud>& pointCloud) {
                this->OnPointCloudTopic(pointCloud);
            }); 
            
        test_count = config_.test_count();
    
        AINFO << "Name:" << node_->Name();
        AINFO << "Init cyber benchmark reader succeeded.";

        return true;
    }

    void BenchmarkPointCloudReaderComponent::OnPointCloudTopic(const std::shared_ptr<apollo::drivers::PointCloud>& pointCloud) {
        
        static uint64_t total_delay = 0;
        static uint32_t received_count = 0;    
        uint64_t _delay;
        char buf[100];
        
        double receive_time;
        receive_time = cyber::Time::Now().ToNanosecond();
        _delay = (receive_time - pointCloud->mutable_header()->lidar_timestamp()) / 1000;  
        AINFO << "display_in_ms:" << (float)_delay / 1000 << "ms";  

        std::lock_guard<std::mutex> lock(file_mutex);
        // 将消息数据写入文件
        output_file << (float)_delay / 1000 << "ms";
                    
        // 写入数据预览（前50个字符）
        // std::string data_preview = cmd->data();
        // if (data_preview.length() > 50) {
        //     data_preview = data_preview.substr(0, 50) + "...";
        // }
        // output_file << "\"" << data_preview << "\"" << std::endl;

        output_file << std::endl;

        received_count++;

        if(received_count >= test_count)
        {
            std::lock_guard<std::mutex> lock(file_mutex);
            if (output_file.is_open()) {
                output_file.close();
                AINFO << "Output file closed.";
            }
            Component::Shutdown();
        }

    }

    void BenchmarkPointCloudReaderComponent::Shutdown() 
    {
        std::lock_guard<std::mutex> lock(file_mutex);
        if (output_file.is_open()) {
            output_file.close();
            AINFO << "Output file closed.";
        }
        Component::Shutdown();
    }
}  // namespace apollo