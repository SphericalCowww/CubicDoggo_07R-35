#include <iostream>
#include <chrono>
#include "rclcpp/rclcpp.hpp"
#include "my_robot_firmware/hardware_interface_cubic_leg1_st3215.hpp"

//////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
namespace cubic_leg1_namespace {
    hardware_interface::CallbackReturn HardwareInterfaceST3215_cubic_leg1::on_init(
        const hardware_interface::HardwareComponentInterfaceParams &params) 
    {
        if (hardware_interface::SystemInterface::on_init(params) != hardware_interface::CallbackReturn::SUCCESS) {
            return hardware_interface::CallbackReturn::ERROR;
        }
        RCLCPP_INFO(get_logger(), "hardware_interface:on_init()");

        try {
            port_name_ = params.hardware_info.hardware_parameters.at("port_name");
            baud_rate_ = std::stoi(params.hardware_info.hardware_parameters.at("baud_rate"));
        } catch (const std::out_of_range& errorMsg) {
            RCLCPP_ERROR(get_logger(), "hardware_interface:on_init(): missing required parameter in URDF");
            return hardware_interface::CallbackReturn::ERROR;
        }
        RCLCPP_INFO(get_logger(), "hardware_interface:on_init(): st3215 opening port %s at %d baud", 
                                  port_name_.c_str(), baud_rate_);
        if (!sts_wb_.begin(baud_rate_, port_name_.c_str())) {
            RCLCPP_ERROR(get_logger(), "hardware_interface:on_init(): failed to open the port %s!",
                                       port_name_.c_str());
            return hardware_interface::CallbackReturn::ERROR;
        }

        /////////// see: src/my_robot_description/urdf/cubic_leg1.ros2_control.xacro
        servo_channels_[0] = std::stoi(params.hardware_info.hardware_parameters.at("servo1_channel_FL"));
        servo_channels_[1] = std::stoi(params.hardware_info.hardware_parameters.at("servo2_channel_FL"));
        servo_channels_[2] = std::stoi(params.hardware_info.hardware_parameters.at("servo3_channel_FL"));
        joint_names = {"servo1_servo1_padding_FL", 
                       "servo2_servo2_padding_FL", 
                       "servo3_calfFeet_FL"};
        rad_pos_init_[0]  = 3.14;                      
        rad_pos_init_[1]  = 2.54;                      //M_PI - M_PI/4.0;
        rad_pos_init_[2]  = 4.14;                      //M_PI - M_PI/8.0;

        ///////////


        return hardware_interface::CallbackReturn::SUCCESS;     
    }
    hardware_interface::CallbackReturn HardwareInterfaceST3215_cubic_leg1::on_configure( 
        const rclcpp_lifecycle::State & previous_state) 
    {
        RCLCPP_INFO(get_logger(), "hardware_interface:on_configure()");
        (void) previous_state;
        
        for (std::size_t servo_idx = 0; servo_idx < servo_N_; servo_idx++) {
            if (!sts_wb_.Ping(servo_channels_[servo_idx])) {
                RCLCPP_ERROR(get_logger(), "hardware_interface:on_configure(): failed to ping!");
                return hardware_interface::CallbackReturn::ERROR;
            } else {
                RCLCPP_INFO(get_logger(), "hardware_interface:on_configure(): pinging id: %d",
                                          servo_channels_[servo_idx]);
            }
            // torque enable
            if (!sts_wb_.EnableTorque(servo_channels_[servo_idx], 1)) {
                RCLCPP_ERROR(get_logger(), "hardware_interface:on_configure(): failed to enable torque!");
                return hardware_interface::CallbackReturn::ERROR;
            } else {
                RCLCPP_INFO(get_logger(), "hardware_interface:on_configure(): torque enable for ch %d", 
                                          servo_channels_[servo_idx]);
            }
        }
        return hardware_interface::CallbackReturn::SUCCESS;
    }
    hardware_interface::CallbackReturn HardwareInterfaceST3215_cubic_leg1::on_activate(
        const rclcpp_lifecycle::State & previous_state) 
    {
        RCLCPP_INFO(get_logger(), "hardware_interface:on_activate()");
        (void) previous_state;
       
        for (std::size_t servo_idx = 0; servo_idx < servo_N_; servo_idx++) initialize_servo_(servo_idx);
        sts_wb_.SyncWritePosEx(&servo_channels_[0], servo_N_, &sts_pos_w_[0], &sts_vel_w_[0], &sts_acc_w_[0]);
        (void)read(rclcpp::Time(0, 0, get_clock()->get_clock_type()), rclcpp::Duration(0, 0));

        return hardware_interface::CallbackReturn::SUCCESS;
    }
    hardware_interface::CallbackReturn HardwareInterfaceST3215_cubic_leg1::on_deactivate(
        const rclcpp_lifecycle::State & previous_state) 
    {
        RCLCPP_INFO(get_logger(), "hardware_interface:on_deactivate()");
        (void) previous_state;

        for (std::size_t servo_idx = 0; servo_idx < servo_N_; servo_idx++) initialize_servo_(servo_idx);
        sts_wb_.SyncWritePosEx(&servo_channels_[0], servo_N_, &sts_pos_w_[0], &sts_vel_w_[0], &sts_acc_w_[0]);
        
        return hardware_interface::CallbackReturn::SUCCESS;
    }
//////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
    hardware_interface::return_type HardwareInterfaceST3215_cubic_leg1::read(
        const rclcpp::Time & time, const rclcpp::Duration & period) 
    {
        RCLCPP_DEBUG(get_logger(), "hardware_interface:read()");
        (void) time; 
        (void) period;
        //if (write_first_call_ == true) {
        //    start_time_ = time;
        //    write_first_call_ = false;
        //}
        //rclcpp::Duration lifetime = time - start_time_;
   

        //read_controller_range_();                                         // NOTE: sequential   read
        read_controller_range_sync_();                                      // NOTE: synchronized read


        for (std::size_t servo_idx = 0; servo_idx < servo_N_; servo_idx++) {
            rad_pos_r_[servo_idx] = (double) (sts_range_-sts_pos_r_[servo_idx])*(2.0*M_PI)/sts_range_;
            rad_vel_r_[servo_idx] = (double) -sts_vel_r_[servo_idx]            *(2.0*M_PI)/sts_range_;
            rad_eff_r_[servo_idx] = (double) static_cast<int16_t>(sts_eff_r_[servo_idx]); // for Present_Load 
            // see: src/my_robot_description/urdf/cubic_leg1.ros2_control.xacro
            set_state(joint_names[servo_idx]+"/position", rad_pos_r_[servo_idx]);
            set_state(joint_names[servo_idx]+"/velocity", rad_vel_r_[servo_idx]);
            set_state(joint_names[servo_idx]+"/effort",   rad_eff_r_[servo_idx]);
        }
        return hardware_interface::return_type::OK;
    }
    hardware_interface::return_type HardwareInterfaceST3215_cubic_leg1::write(
        const rclcpp::Time & time, const rclcpp::Duration & period) 
    {
        RCLCPP_DEBUG(get_logger(), "hardware_interface:write()");
        (void) time;  
        (void) period; 
        
        // see: src/my_robot_description/urdf/cubic_leg1.ros2_control.xacro
        for (std::size_t servo_idx = 0; servo_idx < servo_N_; servo_idx++) {
            rad_pos_w_[servo_idx] = get_command(joint_names[servo_idx]+"/position");
            if (std::isnan(rad_pos_w_[servo_idx]) == true) initialize_servo_(servo_idx); 
            sts_pos_w_[servo_idx] = static_cast<s16>(
                                        std::round((2.0*M_PI-rad_pos_w_[servo_idx])*sts_range_/(2.0*M_PI)) );
        }
        sts_wb_.SyncWritePosEx(&servo_channels_[0], servo_N_, &sts_pos_w_[0], &sts_vel_w_[0], &sts_acc_w_[0]);

        return hardware_interface::return_type::OK;
    }
    HardwareInterfaceST3215_cubic_leg1::~HardwareInterfaceST3215_cubic_leg1()
    {
        for (std::size_t servo_idx = 0; servo_idx < servo_N_; servo_idx++) {
            sts_wb_.EnableTorque(servo_channels_[servo_idx], 0);
        }
    }
//////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
    void HardwareInterfaceST3215_cubic_leg1::initialize_servo_(uint8_t servo_idx) {
        rad_pos_w_[servo_idx] = rad_pos_init_[servo_idx];
        sts_pos_w_[servo_idx] = static_cast<s16>(std::round((2.0*M_PI-rad_pos_w_[servo_idx])*sts_range_/(2.0*M_PI)));
        sts_vel_w_[servo_idx] = MAX_VEL;
        sts_acc_w_[servo_idx] = MAX_ACC;
    }
    void HardwareInterfaceST3215_cubic_leg1::read_controller_range_() {
        auto t0 = std::chrono::steady_clock::now();     

        for (std::size_t servo_idx = 0; servo_idx < servo_N_; servo_idx++) {
            uint8_t raw_data[6];
            if (sts_wb_.Read(servo_channels_[servo_idx], 56, raw_data, 6) == 6) {
                sts_pos_r_[servo_idx] = *(s16*) &raw_data[0];
                sts_vel_r_[servo_idx] = *(s16*) &raw_data[2];
                sts_eff_r_[servo_idx] = *(s16*) &raw_data[4];
            } else {
                sts_eff_r_[servo_idx] = -32768; 
            }
        }

        auto dt = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        RCLCPP_INFO(get_logger(), "READ: took %.3f ms", 1000*dt);
    }
    void HardwareInterfaceST3215_cubic_leg1::read_controller_range_sync_() {
        auto t0 = std::chrono::steady_clock::now();
        
        uint8_t raw_data[6];
        sts_wb_.syncReadBegin(servo_N_, sizeof(raw_data));
        sts_wb_.syncReadPacketTx(servo_channels_, servo_N_, SMS_STS_PRESENT_POSITION_L, sizeof(raw_data));
        for (std::size_t servo_idx = 0; servo_idx < servo_N_; servo_idx++) {
            if (sts_wb_.syncReadPacketRx(servo_channels_[servo_idx], raw_data)) {
                sts_pos_r_[servo_idx] = sts_wb_.syncReadRxPacketToWrod(15);
                sts_vel_r_[servo_idx] = sts_wb_.syncReadRxPacketToWrod(15);
                sts_eff_r_[servo_idx] = sts_wb_.syncReadRxPacketToWrod(15);
            } else {
                sts_eff_r_[servo_idx] = -32768;
            }
        }
        sts_wb_.syncReadEnd();

        auto dt = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        RCLCPP_INFO(get_logger(), "READ_SYNC: took %.3f ms", 1000*dt);
    }
}
#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(cubic_leg1_namespace::HardwareInterfaceST3215_cubic_leg1, hardware_interface::SystemInterface)
//////////////////////////////////////////////////////////////////////////////////////////////////////////////////////



