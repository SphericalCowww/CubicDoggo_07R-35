#include <iostream>
#include <chrono>
#include <thread>
#include "rclcpp/rclcpp.hpp"
#include "my_robot_firmware/hardware_interface_cubic_doggo_st3215.hpp"

//////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
namespace cubic_doggo_namespace {
    hardware_interface::CallbackReturn HardwareInterfaceST3215_cubic_doggo::on_init(
        const hardware_interface::HardwareComponentInterfaceParams &params) 
    {
        if (hardware_interface::SystemInterface::on_init(params) != hardware_interface::CallbackReturn::SUCCESS) {
            return hardware_interface::CallbackReturn::ERROR;
        }
        RCLCPP_INFO(get_logger(), "hardware_interface:on_init()");

        try {
            port_name_front_ = params.hardware_info.hardware_parameters.at("port_name_front");
            port_name_back_  = params.hardware_info.hardware_parameters.at("port_name_back");
            baud_rate_ = std::stoi(params.hardware_info.hardware_parameters.at("baud_rate"));
        } catch (const std::out_of_range& errorMsg) {
            RCLCPP_ERROR(get_logger(), "hardware_interface:on_init(): missing required parameter in URDF");
            return hardware_interface::CallbackReturn::ERROR;
        }
        RCLCPP_INFO(get_logger(), "hardware_interface:on_init(): st3215 opening port %s and %s at %d baud", 
                                  port_name_front_.c_str(), port_name_back_.c_str(), baud_rate_);
        if (!sts_wb_[0].begin(baud_rate_, port_name_front_.c_str())) {
            RCLCPP_ERROR(get_logger(), "hardware_interface:on_init(): failed to open the port %s!",
                                       port_name_front_.c_str());
            return hardware_interface::CallbackReturn::ERROR;
        }
        if (!sts_wb_[1].begin(baud_rate_, port_name_back_.c_str())) {
            RCLCPP_ERROR(get_logger(), "hardware_interface:on_init(): failed to open the port %s!",
                                       port_name_back_.c_str());
            return hardware_interface::CallbackReturn::ERROR;
        }
        RCLCPP_INFO(get_logger(), "hardware_interface:on_init(): initialize with baud rate: %d", baud_rate_);


        /////////// see: src/my_robot_description/urdf/cubic_doggo.ros2_control.xacro
        servo_channels_[0]  = std::stoi(params.hardware_info.hardware_parameters.at("servo1_channel_FL"));
        servo_channels_[1]  = std::stoi(params.hardware_info.hardware_parameters.at("servo2_channel_FL"));
        servo_channels_[2]  = std::stoi(params.hardware_info.hardware_parameters.at("servo3_channel_FL"));
        servo_channels_[3]  = std::stoi(params.hardware_info.hardware_parameters.at("servo1_channel_FR"));
        servo_channels_[4]  = std::stoi(params.hardware_info.hardware_parameters.at("servo2_channel_FR"));
        servo_channels_[5]  = std::stoi(params.hardware_info.hardware_parameters.at("servo3_channel_FR"));
        servo_channels_[6]  = std::stoi(params.hardware_info.hardware_parameters.at("servo1_channel_BL"));
        servo_channels_[7]  = std::stoi(params.hardware_info.hardware_parameters.at("servo2_channel_BL"));
        servo_channels_[8]  = std::stoi(params.hardware_info.hardware_parameters.at("servo3_channel_BL"));
        servo_channels_[9]  = std::stoi(params.hardware_info.hardware_parameters.at("servo1_channel_BR"));
        servo_channels_[10] = std::stoi(params.hardware_info.hardware_parameters.at("servo2_channel_BR"));
        servo_channels_[11] = std::stoi(params.hardware_info.hardware_parameters.at("servo3_channel_BR"));
        joint_names = {"servo1_servo1_padding_FL", 
                       "servo2_servo2_padding_FL", 
                       "servo3_calfFeet_FL",
                       "servo1_servo1_padding_FR",
                       "servo2_servo2_padding_FR",
                       "servo3_calfFeet_FR",
                       "servo1_servo1_padding_BL",
                       "servo2_servo2_padding_BL",
                       "servo3_calfFeet_BL",
                       "servo1_servo1_padding_BR",
                       "servo2_servo2_padding_BR",
                       "servo3_calfFeet_BR"};
        rad_pos_init_[0]  = 3.14;                      
        rad_pos_init_[1]  = 2.54;                      //M_PI - M_PI/4.0;
        rad_pos_init_[2]  = 4.14;                      //M_PI - M_PI/8.0;
        rad_pos_init_[3]  = 3.14;                      
        rad_pos_init_[4]  = 3.74;                      //M_PI + M_PI/4.0;
        rad_pos_init_[5]  = 2.14;                      //M_PI + M_PI/8.0;
        rad_pos_init_[6]  = 3.14;                     
        rad_pos_init_[7]  = 2.54;                      //M_PI - M_PI/4.0;
        rad_pos_init_[8]  = 4.14;                      //M_PI - M_PI/8.0;
        rad_pos_init_[9]  = 3.14;                      
        rad_pos_init_[10] = 3.74;                      //M_PI + M_PI/4.0;
        rad_pos_init_[11] = 2.14;                      //M_PI + M_PI/8.0;
        ///////////


        return hardware_interface::CallbackReturn::SUCCESS;     
    }
    hardware_interface::CallbackReturn HardwareInterfaceST3215_cubic_doggo::on_configure( 
        const rclcpp_lifecycle::State & previous_state) 
    {
        RCLCPP_INFO(get_logger(), "hardware_interface:on_configure()");
        (void) previous_state;
        
        for (std::size_t servo_idx = 0; servo_idx < servo_N_; servo_idx++) {
            std::size_t sts_idx = (servo_idx < 6) ? 0 : 1;
            if (!sts_wb_[sts_idx].Ping(servo_channels_[servo_idx])) {
                RCLCPP_ERROR(get_logger(), "hardware_interface:on_configure(): failed to ping!");
                return hardware_interface::CallbackReturn::ERROR;
            } else {
                RCLCPP_INFO(get_logger(), "hardware_interface:on_configure(): pinging id: %d",
                                          servo_channels_[servo_idx]);
            }
            // torque enable
            if (!sts_wb_[sts_idx].EnableTorque(servo_channels_[servo_idx], 1)) {
                RCLCPP_ERROR(get_logger(), "hardware_interface:on_configure(): failed to enable torque!");
                return hardware_interface::CallbackReturn::ERROR;
            } else {
                RCLCPP_INFO(get_logger(), "hardware_interface:on_configure(): torque enable for ch %d", 
                                          servo_channels_[servo_idx]);
            }
        }
        return hardware_interface::CallbackReturn::SUCCESS;
    }
    hardware_interface::CallbackReturn HardwareInterfaceST3215_cubic_doggo::on_activate(
        const rclcpp_lifecycle::State & previous_state) 
    {
        RCLCPP_INFO(get_logger(), "hardware_interface:on_activate()");
        (void) previous_state;
       
        for (std::size_t servo_idx = 0; servo_idx < servo_N_; servo_idx++) initialize_servo_(servo_idx);
        sts_wb_[0].SyncWritePosEx(&servo_channels_[0], servo_N_/2, &sts_pos_w_[0], &sts_vel_w_[0], &sts_acc_w_[0]);
        sts_wb_[1].SyncWritePosEx(&servo_channels_[servo_N_/2], servo_N_/2, 
                                  &sts_pos_w_[servo_N_/2], &sts_vel_w_[servo_N_/2], &sts_acc_w_[servo_N_/2]);
        (void)read(rclcpp::Time(0, 0, get_clock()->get_clock_type()), rclcpp::Duration(0, 0));

        return hardware_interface::CallbackReturn::SUCCESS;
    }
    hardware_interface::CallbackReturn HardwareInterfaceST3215_cubic_doggo::on_deactivate(
        const rclcpp_lifecycle::State & previous_state) 
    {
        RCLCPP_INFO(get_logger(), "hardware_interface:on_deactivate()");
        (void) previous_state;

        for (std::size_t servo_idx = 0; servo_idx < servo_N_; servo_idx++) initialize_servo_(servo_idx);
        sts_wb_[0].SyncWritePosEx(&servo_channels_[0], servo_N_/2, &sts_pos_w_[0], &sts_vel_w_[0], &sts_acc_w_[0]);
        sts_wb_[1].SyncWritePosEx(&servo_channels_[servo_N_/2], servo_N_/2,
                                  &sts_pos_w_[servo_N_/2], &sts_vel_w_[servo_N_/2], &sts_acc_w_[servo_N_/2]);
        
        return hardware_interface::CallbackReturn::SUCCESS;
    }
//////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
    hardware_interface::return_type HardwareInterfaceST3215_cubic_doggo::read(
        const rclcpp::Time & time, const rclcpp::Duration & period) 
    {
        RCLCPP_DEBUG(get_logger(), "hardware_interface:read()");
        (void) time;  
        (void) period;
   
        //auto t0_ = std::chrono::steady_clock::now();
        //std::thread thread0_(&HardwareInterfaceST3215_cubic_doggo::read_controller_range_, this, 0);
        //std::thread thread1_(&HardwareInterfaceST3215_cubic_doggo::read_controller_range_, this, 1);
        //thread0_.join(); thread1_.join();
        //auto dt_ = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0_).count();
        //RCLCPP_INFO(get_logger(), "READ: took %.3f ms", 1000*dt_);    
        
        //auto t0 = std::chrono::steady_clock::now();
        std::thread thread0(&HardwareInterfaceST3215_cubic_doggo::read_controller_range_sync_, this, 0);
        std::thread thread1(&HardwareInterfaceST3215_cubic_doggo::read_controller_range_sync_, this, 1);
        thread0.join(); thread1.join();
        //auto dt = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        //RCLCPP_INFO(get_logger(), "READ_SYNC: took %.3f ms", 1000*dt);  

        for (std::size_t servo_idx = 0; servo_idx < servo_N_; servo_idx++) {
            rad_pos_r_[servo_idx] = (double) (sts_range_-sts_pos_r_[servo_idx])*(2.0*M_PI)/sts_range_;
            rad_vel_r_[servo_idx] = (double) -sts_vel_r_[servo_idx]            *(2.0*M_PI)/sts_range_;
            rad_eff_r_[servo_idx] = (double) static_cast<int16_t>(sts_eff_r_[servo_idx]); // for Present_Load 
            // see: src/my_robot_description/urdf/cubic_doggo.ros2_control.xacro
            set_state(joint_names[servo_idx]+"/position", rad_pos_r_[servo_idx]);
            set_state(joint_names[servo_idx]+"/velocity", rad_vel_r_[servo_idx]);
            set_state(joint_names[servo_idx]+"/effort",   rad_eff_r_[servo_idx]);
        }

        //for (std::size_t servo_idx = 0; servo_idx < servo_N_; servo_idx++) {
        //    RCLCPP_INFO(get_logger(), "Joint %s | ID %d | raw position %d | rad %.5f",
        //                joint_names[servo_idx].c_str(), servo_channels_[servo_idx], sts_pos_r_[servo_idx],
        //                rad_pos_r_[servo_idx]);
        //}
        return hardware_interface::return_type::OK;
    }
    hardware_interface::return_type HardwareInterfaceST3215_cubic_doggo::write(
        const rclcpp::Time & time, const rclcpp::Duration & period) 
    {
        RCLCPP_DEBUG(get_logger(), "hardware_interface:write()");
        (void) time;  
        (void) period; 
        
        // see: src/my_robot_description/urdf/cubic_doggo.ros2_control.xacro
        for (std::size_t servo_idx = 0; servo_idx < servo_N_; servo_idx++) {
            rad_pos_w_[servo_idx] = get_command(joint_names[servo_idx]+"/position");
            if (std::isnan(rad_pos_w_[servo_idx]) == true) initialize_servo_(servo_idx);
            sts_pos_w_[servo_idx] = static_cast<s16>( std::round((2.0*M_PI-rad_pos_w_[servo_idx])*sts_range_/
                                                                 (2.0*M_PI)) );
        }
        sts_wb_[0].SyncWritePosEx(&servo_channels_[0], servo_N_/2, &sts_pos_w_[0], &sts_vel_w_[0], &sts_acc_w_[0]);
        sts_wb_[1].SyncWritePosEx(&servo_channels_[servo_N_/2], servo_N_/2,
                                  &sts_pos_w_[servo_N_/2], &sts_vel_w_[servo_N_/2], &sts_acc_w_[servo_N_/2]);

        return hardware_interface::return_type::OK;
    }
    HardwareInterfaceST3215_cubic_doggo::~HardwareInterfaceST3215_cubic_doggo()
    {
        for (std::size_t servo_idx = 0; servo_idx < servo_N_; servo_idx++) {
            std::size_t sts_idx = (servo_idx < 6) ? 0 : 1;
            sts_wb_[sts_idx].EnableTorque(servo_channels_[servo_idx], 0);
        }
    }
//////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
    void HardwareInterfaceST3215_cubic_doggo::initialize_servo_(uint8_t servo_idx) {
        rad_pos_w_[servo_idx] = rad_pos_init_[servo_idx];
        sts_pos_w_[servo_idx] = static_cast<s16>(std::round((2.0*M_PI-rad_pos_w_[servo_idx])*sts_range_/(2.0*M_PI)));
        sts_vel_w_[servo_idx] = MAX_VEL;
        sts_acc_w_[servo_idx] = MAX_ACC;
    }
    void HardwareInterfaceST3215_cubic_doggo::read_controller_range_(std::size_t sts_idx) {
        std::size_t servo_start_idx = (sts_idx == 0) ? 0 : servo_N_/2;
        std::size_t servo_end_idx   = servo_start_idx + servo_N_/2;
        for (std::size_t servo_idx = servo_start_idx; servo_idx < servo_end_idx; servo_idx++) {
            uint8_t raw_data[6];
            if (sts_wb_[sts_idx].Read(servo_channels_[servo_idx], 56, raw_data, 6) == 6) {
                sts_pos_r_[servo_idx] = *(s16*) &raw_data[0];
                sts_vel_r_[servo_idx] = *(s16*) &raw_data[2];
                sts_eff_r_[servo_idx] = *(s16*) &raw_data[4];
            } else {
                sts_eff_r_[servo_idx] = -32768; 
            }
        }
    }
    void HardwareInterfaceST3215_cubic_doggo::read_controller_range_sync_(std::size_t sts_idx) {
        std::size_t servo_start_idx = (sts_idx == 0) ? 0 : servo_N_/2;
        std::size_t servo_end_idx = servo_start_idx + servo_N_/2;
        uint8_t raw_data[6];
        sts_wb_[sts_idx].syncReadBegin(servo_N_/2, sizeof(raw_data));
        int tx_result = sts_wb_[sts_idx].syncReadPacketTx(&servo_channels_[servo_start_idx], servo_N_/2, 
                                                          SMS_STS_PRESENT_POSITION_L, sizeof(raw_data));
        if (tx_result <= 0) {
            RCLCPP_ERROR(get_logger(), 
                         "hardware_interface:read_controller_range_sync_(): transmission failed on bus %zu", sts_idx);
        }
        for (std::size_t servo_idx = servo_start_idx; servo_idx < servo_end_idx; servo_idx++) {
            if (sts_wb_[sts_idx].syncReadPacketRx(servo_channels_[servo_idx], raw_data)) {
                const int sts_pos_r = sts_wb_[sts_idx].syncReadRxPacketToWrod(0);
                const int sts_vel_r = sts_wb_[sts_idx].syncReadRxPacketToWrod(15);
                const int sts_eff_r = sts_wb_[sts_idx].syncReadRxPacketToWrod(10);
                sts_pos_r_[servo_idx] = sts_pos_r;
                sts_vel_r_[servo_idx] = sts_vel_r;
                sts_eff_r_[servo_idx] = sts_eff_r;
                //RCLCPP_INFO(get_logger(), "ID %d: pos=%d vel=%d load=%d; pos_=%d vel_=%d load_=%d",
                //                          servo_channels_[servo_idx], sts_pos_r, sts_vel_r, sts_eff_r,
                //                          sts_pos_r_[servo_idx], sts_vel_r_[servo_idx], sts_eff_r_[servo_idx]);
                
            } else {
                sts_eff_r_[servo_idx] = -32768;
            }
        }
        sts_wb_[sts_idx].syncReadEnd();
    }

}
#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(cubic_doggo_namespace::HardwareInterfaceST3215_cubic_doggo,hardware_interface::SystemInterface)
//////////////////////////////////////////////////////////////////////////////////////////////////////////////////////






