#include <iostream>
#include <csignal>
#include <inno_driver/msg/data_types.hpp>
#include <inno_driver/msg/point_types.hpp>
#include <inno_driver/msg/imu_types.hpp>
#include <inno_driver/api/multi_driver.h>
#include <thread>
#include <vector>
#include <yaml-cpp/yaml.h>
#include <inno_driver/common/inno_log.hpp>
//#include "utility/common.hpp"
#ifdef POINT_TYPE_XYZI
typedef BasePointCloud DrawPointCloud;
typedef Point          DrawPoint;
#elif POINT_TYPE_TIME
typedef TimePointCloud DrawPointCloud;
typedef PointTime          DrawPoint;
#else 
typedef SourcePointCloud DrawPointCloud;
typedef PointSource          DrawPoint;
#endif

template <typename T>
inline void yamlReadAbort(const YAML::Node& yaml, const std::string& key, T& out_val)
{
  if (!yaml[key] || yaml[key].Type() == YAML::NodeType::Null)
  {
    INNO_ERROR << " : Not set " << key;
    INNO_ERROR << " value, Aborting!!!" << INNO_REND;
    exit(-1);
  }
  else
  {
    out_val = yaml[key].as<T>();
  }
}

template <typename T>
inline bool yamlRead(const YAML::Node& yaml, const std::string& key, T& out_val, const T& default_val)
{
  if (!yaml[key] || yaml[key].Type() == YAML::NodeType::Null)
  {
    out_val = default_val;
    return false;
  }
  else
  {
    out_val = yaml[key].as<T>();
    return true;
  }
}

inline YAML::Node yamlSubNodeAbort(const YAML::Node& yaml, const std::string& node)
{
  YAML::Node ret = yaml[node.c_str()];
  if (!ret)
  {
    INNO_ERROR << " : Cannot find subnode " << node << ". Aborting!!!" << INNO_REND;
    exit(-1);
  }
  return ret;
}
class RosPointCloud:public DrawPointCloud
{
public:
    RosPointCloud()
    {

    }
    virtual ~RosPointCloud()
    {

    }
};

class SourceDriver
{
public:
  typedef std::shared_ptr<SourceDriver> Ptr;
  SourceDriver()
  {

  }
  ~SourceDriver()
  {
    m_inno_driver.reset();
    m_inno_driver=nullptr;
  }

  bool Init(const YAML::Node& config)
  {
        YAML::Node lidar_config = yamlSubNodeAbort(config, "lidar");
        MultiDriverParam param=MultiDriverParam(lidar_config.size());
        for (uint8_t i = 0; i < lidar_config.size(); ++i)
        {
            YAML::Node driver_config = yamlSubNodeAbort(lidar_config[i], "driver");
            DriverParam &driver_param=param.driver_params[i];
            yamlRead<uint16_t>(driver_config, "cloud_port", driver_param.input_param.local_port, 8080);
            yamlRead<std::string>(driver_config, "local_ip", driver_param.input_param.local_ip, "0.0.0.0");
            yamlRead<std::string>(driver_config, "pcap_file", driver_param.input_param.pcap_file, "");
            //CalibrationParam
            yamlRead<std::string>(driver_config, "check_local_ip", driver_param.calibration_param.local_ip, "0.0.0.0");
            yamlRead<int>(driver_config, "check_local_port", driver_param.calibration_param.local_port, driver_param.input_param.local_port+5000);
            yamlRead<std::string>(driver_config, "check_lidar_ip", driver_param.calibration_param.remote_ip, "0.0.0.0");
            yamlRead<int>(driver_config, "check_lidar_port", driver_param.calibration_param.remote_port, 7000);
            yamlRead<std::string>(driver_config, "calibrate_folder", driver_param.calibration_param.calibration_folders, "");
        
            //DecodeParam
            yamlRead<float>(driver_config, "min_distance", driver_param.decoder_param.min_distance, 0);
            yamlRead<float>(driver_config, "max_distance", driver_param.decoder_param.max_distance, 200);
            yamlRead<float>(driver_config, "h_start_angle", driver_param.decoder_param.h_start_angle, 0);
            yamlRead<float>(driver_config, "h_end_angle", driver_param.decoder_param.h_end_angle, 360);
            yamlRead<float>(driver_config, "v_start_angle", driver_param.decoder_param.v_start_angle, 0);
            yamlRead<float>(driver_config, "v_end_angle", driver_param.decoder_param.v_end_angle, 360);

            yamlRead<bool>(driver_config, "is_device_load_calibration", driver_param.is_device_load, false);

            //yamlRead<bool>(driver_config, "pcap_repeat", m_pcap_repeat, false);
            // decoder related
            std::string lidar_type;
            yamlReadAbort<std::string>(driver_config, "lidar_type", lidar_type);
            driver_param.lidar_type = StrToLidarType(lidar_type);

            // transform
            YAML::Node extrinsic_config = yamlSubNodeAbort(driver_config, "extrinsic");
            yamlRead<bool>(extrinsic_config, "use_status", driver_param.decoder_param.transform_param.valid, false);
            yamlRead<float>(extrinsic_config, "x", driver_param.decoder_param.transform_param.x, 0);
            yamlRead<float>(extrinsic_config, "y", driver_param.decoder_param.transform_param.y, 0);
            yamlRead<float>(extrinsic_config, "z", driver_param.decoder_param.transform_param.z, 0);
            yamlRead<float>(extrinsic_config, "roll", driver_param.decoder_param.transform_param.roll, 0);
            yamlRead<float>(extrinsic_config, "pitch", driver_param.decoder_param.transform_param.pitch, 0);
            yamlRead<float>(extrinsic_config, "yaw", driver_param.decoder_param.transform_param.yaw, 0);
            driver_param.input_type = InputType::ONLINE_LIDAR;
            driver_param.Print();
        }
        m_inno_driver=std::make_shared<InnoMultiDriver<DrawPointCloud>>();
        m_inno_driver->RegisterPointCloudCallBack(std::bind(&SourceDriver::PutPointCloud,this,std::placeholders::_1),
                                                std::bind(&SourceDriver::GetPointCloud,this));
        if (!m_inno_driver->InitDriver(param))
        {
            std::cout << "Driver Initialize Error...." << std::endl;
            return false;
        }
        return true;
  }
  bool Start()
  {
    bool state=m_inno_driver->Start();
    if(state)
    {
        std::cout<<"启动成功！"<<std::endl;
        
    }
    else
    {
        std::cout<<"启动成功！"<<std::endl;
    }
    return state;
  }

  void Stop()
  {
    m_inno_driver->Stop();
  }
private:
     std::shared_ptr<DrawPointCloud>  GetPointCloud(void)
    {
        return std::make_shared<DrawPointCloud>();
    }

    //void PutPointCloud(std::shared_ptr<BasePointCloud> msg)
    void PutPointCloud(std::shared_ptr<DrawPointCloud> msg)
    {
        //m_point_cloud_queue.Push(std::static_pointer_cast<RosPointCloud>(msg));
        //m_point_cloud_queue.Push(msg);
        std::cout<<"point cloud size:"<<msg->points.size()<<std::endl;
    }   
private:
  std::shared_ptr<InnoMultiDriver<DrawPointCloud>>    m_inno_driver{nullptr};
};
bool g_exit_status{false};
static void sigHandler(int sig)
{
  g_exit_status=true;
}

int main(int argc,char **argv)
{
    if(argc==1)
    {
        std::cout<<"输入参数有误!示例:./inno_lidar /home/config.yaml"<<std::endl;
    }
    signal(SIGINT, sigHandler);
    std::string config_path=std::string(argv[1]);
    YAML::Node config;
    try
    {
        config = YAML::LoadFile(config_path);
    }
    catch (...)
    {
        std::cout << "The format of config file " << config_path 
        << " is wrong. Please check (e.g. indentation)." << std::endl;
        return -1;
    }
    SourceDriver::Ptr source_driver=std::make_shared<SourceDriver>();
    if(source_driver->Init(config)==false)
    {
        return -1;
    }
    if(source_driver->Start()==false)
    {
        return -1;
    }
    std::thread recv_cloud_thread=std::thread([]()
    {
        while(g_exit_status==false)
        {
            std::this_thread::sleep_for(std::chrono::seconds(1));
        }
    });
    recv_cloud_thread.join();
    source_driver->Stop();
    source_driver.reset();
    source_driver=nullptr;
    return 0;
}