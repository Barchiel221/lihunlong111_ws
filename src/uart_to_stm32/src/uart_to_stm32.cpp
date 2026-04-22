#include "uart_to_stm32.h"
#include <tf2/exceptions.h>
#include <std_msgs/Int16.h>

namespace uart_to_stm32 {

UartToStm32::UartToStm32(ros::NodeHandle& nh) 
    : nh_(nh), current_yaw_(0.0), yaw_valid_(false), velocity_valid_(false) {
    
    ROS_INFO("UartToStm32 created");
}

UartToStm32::~UartToStm32() {
    if (timer_.isValid()) {
        timer_.stop();
    }
    
    // 停止协议接收并关闭串口
    if (serial_comm_) {
        serial_comm_->stop_protocol_receive();
        serial_comm_->close();
    }
}

bool UartToStm32::initialize(double update_rate, const std::string& source_frame, const std::string& target_frame) {
    try {
        // 保存参数
        update_rate_ = update_rate;
        source_frame_ = source_frame;
        target_frame_ = target_frame;
        
        ROS_INFO("UartToStm32 initialized with update rate: %.1f Hz", update_rate_);
        ROS_INFO("Looking for transform from '%s' to '%s'", source_frame_.c_str(), target_frame_.c_str());
        
        // 初始化串口通信
        serial_comm_ = std::make_unique<serial_comm::SerialComm>();
        if (!serial_comm_->initialize("/dev/ttyS6", 921600)) {
            ROS_ERROR("Failed to initialize serial port /dev/ttyS6 at 921600 baudrate");
            ROS_ERROR("Serial error: %s", serial_comm_->get_last_error().c_str());
            return false;
        }
        ROS_INFO("Serial port /dev/ttyS6 initialized at 921600 baudrate");
        
        // 创建TF缓冲区和监听器
        tf_buffer_ = std::make_unique<tf2_ros::Buffer>();
        tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
        
        // 创建定时器，定期查找变换
        timer_ = nh_.createTimer(
            ros::Duration(1.0 / update_rate_),
            [this](const ros::TimerEvent&) { this->lookupTransform(); }
        );
        
        // 订阅 FAST_LIO 发布的 /Odometry，使用其 twist.twist.linear 作为 LIO 测量速度
        odometry_sub_ = nh_.subscribe("/Odometry", 10,
            &UartToStm32::odometryCallback, this);
        
        // 创建高度发布器
        height_pub_ = nh_.advertise<std_msgs::Int16>("/height", 10);

        // 启动协议接收，回调到本类的处理函数
        serial_comm_->start_protocol_receive(
            [this](uint8_t id, const std::vector<uint8_t>& data) { this->protocolDataHandler(id, data); },
            [this](const std::string& err) { ROS_WARN("Serial protocol error: %s", err.c_str()); }
        );

        ROS_INFO("UartToStm32 initialized successfully");
        ROS_INFO("Subscribed to /Odometry topic (LIO measured velocity)");
        return true;
        
    } catch (const std::exception& e) {
        ROS_ERROR("Failed to initialize topic subscriber: %s", e.what());
        return false;
    }
}

void UartToStm32::run() {
    ROS_INFO("UartToStm32 is running...");
    ros::spin();
}

void UartToStm32::lookupTransform() {
    try {
        // 查找从source_frame到target_frame的变换
        geometry_msgs::TransformStamped transform = tf_buffer_->lookupTransform(
            source_frame_, target_frame_, ros::Time(0), ros::Duration(0.1)
        );
        
        // 处理获取到的变换
        processTfTransform(transform);
        
    } catch (tf2::TransformException& ex) {
        // 静默处理TF异常，避免日志刷屏
        // 只在调试模式下输出
        ROS_DEBUG("Transform lookup failed: %s", ex.what());
    }
}

void UartToStm32::processTfTransform(const geometry_msgs::TransformStamped& transform) {
    // 提取位置信息
    double x = transform.transform.translation.x;
    double y = transform.transform.translation.y;
    double z = transform.transform.translation.z;
    
    // 提取旋转信息
    double qx = transform.transform.rotation.x;
    double qy = transform.transform.rotation.y;
    double qz = transform.transform.rotation.z;
    double qw = transform.transform.rotation.w;
    
    // 计算欧拉角
    tf2::Quaternion q(qx, qy, qz, qw);
    tf2::Matrix3x3 m(q);
    double roll, pitch, yaw;
    m.getRPY(roll, pitch, yaw);
    
    // 更新当前yaw角度
    current_yaw_ = yaw;
    yaw_valid_ = true;
    
    // 输出变换信息（调试用）
    ROS_INFO_THROTTLE(2.0, "Transform %s -> %s: pos(%.3f, %.3f, %.3f) rot(%.3f, %.3f, %.3f)", 
                      source_frame_.c_str(), target_frame_.c_str(),
                      x, y, z, roll, pitch, yaw);
    
    // 如果有有效的速度数据，立即进行坐标转换并发送
    if (velocity_valid_ && yaw_valid_) {
        Eigen::Vector3d linear_vel(current_velocity_.linear.x, 
                                   current_velocity_.linear.y, 
                                   current_velocity_.linear.z);
        
        Eigen::Vector3d transformed_vel = transformVelocity(linear_vel, current_yaw_);
        sendVelocityToSerial(transformed_vel);
    }
}

void UartToStm32::odometryCallback(const nav_msgs::Odometry::ConstPtr& msg) {
    // 保存线/角速度到内部 Twist 缓存（map 系）
    current_velocity_.linear = msg->twist.twist.linear;
    current_velocity_.angular = msg->twist.twist.angular;
    velocity_valid_ = true;

    double linear_x = current_velocity_.linear.x;
    double linear_y = current_velocity_.linear.y;
    double linear_z = current_velocity_.linear.z;

    ROS_INFO_THROTTLE(2.0, "Measured velocity (map): linear(%.3f, %.3f, %.3f) m/s",
                      linear_x, linear_y, linear_z);

    // yaw 有效时立即 map->body 变换并下发
    if (yaw_valid_) {
        Eigen::Vector3d linear_vel(linear_x, linear_y, linear_z);
        Eigen::Vector3d transformed_vel = transformVelocity(linear_vel, current_yaw_);
        sendVelocityToSerial(transformed_vel);
    }
}

Eigen::Vector3d UartToStm32::transformVelocity(const Eigen::Vector3d& linear, double yaw) {
    // 参考odom_tran.cpp中的旋转矩阵实现
    // 创建2D旋转矩阵 (3x3矩阵，z轴旋转)
    Eigen::Matrix3d Rz;
    Rz << cos(yaw),  sin(yaw), 0,
          -sin(yaw), cos(yaw), 0,
          0,         0,        1;
    
    // 应用旋转变换
    Eigen::Vector3d transformed = Rz * linear;


    ROS_INFO_THROTTLE(2.0, "Velocity transform: yaw=%.3f, original(%.3f,%.3f,%.3f) -> transformed(%.3f,%.3f,%.3f)",
                      yaw * 180.0 / M_PI, linear.x(), linear.y(), linear.z(),
                      transformed.x(), transformed.y(), transformed.z());
    
    return transformed;
}

void UartToStm32::sendVelocityToSerial(const Eigen::Vector3d& transformed_velocity) {
    if (!serial_comm_ || !serial_comm_->is_open()) {
        ROS_WARN_THROTTLE(5.0, "Serial port is not open, cannot send velocity data");
        return;
    }
    
    try {
        // 将三个float值转换为int16_t (可以根据实际需求调整缩放因子)
        const double scale_factor = 100.0;   // 将m/s转换为cm/s（匹配STM32 Set_m_speed_now的单位）
        
        int16_t vel_x = static_cast<int16_t>(transformed_velocity.x() * scale_factor);
        int16_t vel_y = static_cast<int16_t>(transformed_velocity.y() * scale_factor);
        int16_t vel_z = static_cast<int16_t>(transformed_velocity.z() * scale_factor);
        
        // 构建数据包：3个int16_t = 6字节
        std::vector<uint8_t> data(6);
        
        // 小端序写入int16_t数据
        data[0] = static_cast<uint8_t>(vel_x & 0xFF);         // vel_x 低字节
        data[1] = static_cast<uint8_t>((vel_x >> 8) & 0xFF);  // vel_x 高字节
        data[2] = static_cast<uint8_t>(vel_y & 0xFF);         // vel_y 低字节
        data[3] = static_cast<uint8_t>((vel_y >> 8) & 0xFF);  // vel_y 高字节
        data[4] = static_cast<uint8_t>(vel_z & 0xFF);         // vel_z 低字节
        data[5] = static_cast<uint8_t>((vel_z >> 8) & 0xFF);  // vel_z 高字节
        
        // 发送协议数据
        if (serial_comm_->send_protocol_data(VELOCITY_FRAME_ID, 6, data)) {
            ROS_INFO_THROTTLE(2.0, "Sent velocity data: x=%d, y=%d, z=%d (cm/s)", vel_x, vel_y, vel_z);
        } else {
            ROS_WARN_THROTTLE(5.0, "Failed to send velocity data: %s", serial_comm_->get_last_error().c_str());
        }
        
    } catch (const std::exception& e) {
        ROS_ERROR("Exception in sendVelocityToSerial: %s", e.what());
    }
}

void UartToStm32::protocolDataHandler(uint8_t id, const std::vector<uint8_t>& data) {
    switch (id) {
        case 0x05: {
            // Height: int16_t
            if (data.size() < 2) {
                ROS_WARN("protocolDataHandler: ID 0x05 data too short");
                break;
            }
            int16_t value = static_cast<int16_t>(static_cast<uint16_t>(data[0]) | (static_cast<uint16_t>(data[1]) << 8));
            std_msgs::Int16 msg;
            msg.data = value;
            if (height_pub_) {
                height_pub_.publish(msg);
                ROS_INFO_THROTTLE(2.0, "Published /height: %d", value);
            } else {
                ROS_WARN("Height publisher not initialized");
            }
            break;
        }

        default: {
            ROS_DEBUG_THROTTLE(10.0, "Unhandled protocol ID: 0x%02X, len=%zu", id, data.size());
            break;
        }
    }
}

} // namespace uart_to_stm32