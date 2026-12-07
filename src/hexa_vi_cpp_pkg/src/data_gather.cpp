#include "rclcpp/rclcpp.hpp"
#include "hexa_vi_interfaces/msg/can.hpp"
#include "hexa_vi_interfaces/msg/patient_number.hpp"
#include <chrono>
#include <iostream>
#include <string>
#include <vector>
#include <fstream>
#include <iomanip>
#include <ctime>
#include <filesystem>

using namespace std;

using namespace std::chrono_literals;

class Data_gather_node : public rclcpp::Node
{
public:
    Data_gather_node()
    : Node("data_gather"), message_count_(0), timer_period_(1.0), data_rate_frequency_(0), flag_activation_(false)
    {
        subscription_ = this->create_subscription<hexa_vi_interfaces::msg::Can>(
            "CANdata", 10, std::bind(&Data_gather_node::listener_callback, this, std::placeholders::_1));

        subscription_1_ = this->create_subscription<hexa_vi_interfaces::msg::PatientNumber>(
            "PatientNumber", 10, std::bind(&Data_gather_node::web_listener_callback, this, std::placeholders::_1));

        timer_ = this->create_wall_timer(
            std::chrono::duration<double>(timer_period_), std::bind(&Data_gather_node::print_frequency, this));
    }
    void save_data()
    {
        std::string base_path = "records/";
        std::string path = base_path + patient_ID_ + "_" + patient_name_;
        std::filesystem::create_directories(path);

        std::string file_name = patient_ID_ + "_" + patient_name_ + "_" + timestamp_ + ".csv";
        std::ofstream file(path + "/" + file_name);

        if (file.is_open())
        {
            file << "callback_time,back_ax,back_ay,back_az,back_gx,back_gy,back_gz,SMCmr_pos,SMCmr_vel,SMCmr_trq,SMCml_pos,SMCml_vel,SMCml_trq,sampeling_Rate\n";
            for (const auto &row : data_list_)
            {
                for (size_t i = 0; i < row.size(); ++i)
                {
                    file << row[i];
                    if (i < row.size() - 1) file << ","; // Avoid trailing comma
                }
                file << "\n";
            }
            file.close();
        }
        cout << "data saved to the csv file";
    }
    bool is_activated() const
    {
        return flag_activation_;
    }
private:
    void web_listener_callback(const hexa_vi_interfaces::msg::PatientNumber::SharedPtr web_data_msg)
    {
        flag_activation_ = web_data_msg->activate;
        patient_ID_ = web_data_msg->patientid;
        patient_name_ = web_data_msg->patientname;
        timestamp_ = web_data_msg->timestamp;
    }

    void listener_callback(const hexa_vi_interfaces::msg::Can::SharedPtr data)
    {
        auto logged_time = this->now().seconds();
        
        data_list_.push_back({
            logged_time,
            data->back_ax, data->back_ay, data->back_az,
            data->back_gx, data->back_gy, data->back_gz,
            data->smcr_pos, data->smcr_vel, data->smcr_trq,
            data->smcl_pos, data->smcl_vel, data->smcl_trq,
            data_rate_frequency_
        });        
        message_count_++;
    }

    void print_frequency()
    {
        data_rate_frequency_ = message_count_ / timer_period_;
        cout << "frequency is: "<<data_rate_frequency_<< endl;
        message_count_ = 0;
    }

    

    std::string get_current_timestamp()
    {
        auto now = std::chrono::system_clock::now();
        std::time_t time_now = std::chrono::system_clock::to_time_t(now);
        std::tm *ptm = std::localtime(&time_now);
        char buffer[32];
        std::strftime(buffer, 32, "%Y-%m-%d %H:%M:%S", ptm);
        return std::string(buffer);
    }

    rclcpp::Subscription<hexa_vi_interfaces::msg::Can>::SharedPtr subscription_;
    rclcpp::Subscription<hexa_vi_interfaces::msg::PatientNumber>::SharedPtr subscription_1_;
    rclcpp::TimerBase::SharedPtr timer_;
    double timer_period_;
    std::vector<std::vector<double>> data_list_;
    int message_count_;
    double data_rate_frequency_;
    std::string patient_ID_;
    std::string patient_name_;
    std::string timestamp_;
    bool flag_activation_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<Data_gather_node>();
    rclcpp::spin(node);
    if (node->is_activated()) {
        node->save_data();
    } else {
        std::cout << "CSV not saved. Activation flag is false." << std::endl;
    }
    rclcpp::shutdown();
    return 0;
}
