#rslidar

## 环境变量
```shell
export GLOG_alsologtostderr=1 && source /home/zhoubingying/CyberRT/build/setup.bash && source /home/zhoubingying/CyberRT/install/setup.bash && export CYBER_IP=127.0.0.1
```

## 编译
```shell
cd build
rm -rf * && cmake .. && make && sudo make install
```
## 创建文存储目录
```shell
mkdir -p /rslidar/data/record
```

## 运行
```shell
cyber_launch start /apollo/modules/rslidar/launch/rslidar.launch
cyber_launch start /apollo/modules/rslidar/launch/benchmark_point_cloud_reader.launch
```