#include <iostream>
#include <memory>
#include <vector>
#include <ctime>
#include <ratio>
#include <cmath>
#include <bitset>
#include <string>
#include <csignal>
#include <unistd.h>
#include <chrono>
#include <termios.h>
#include <fcntl.h>
#include <thread>
#include <sched.h>
#include <cstdlib>
#include <fstream>
#include <sys/resource.h>
#include <sys/types.h>
#include <sys/mman.h>
#include <functional>
#include <ncurses.h>
#include <filesystem>
#include "rclcpp/rclcpp.hpp"
#include "hexa_vi_interfaces/msg/can.hpp"
#include "hexa_vi_interfaces/msg/motor.hpp"
#include "rclcpp/subscription.hpp"
#include "hexa_vi_interfaces/msg/control_parameters.hpp"

#define MAX_SAFE_STACK (8 * 1024)
#define EXIT_SUCCESS 0

using namespace std::chrono_literals;
using namespace std::chrono;
using namespace std;
class FuzzySet {
public:
    std::string name;
    double k;
    double mid;
    std::string ftype;

    FuzzySet(std::string name, double k = 1, double mid = 1, std::string ftype = "one")
        : name(name), k(k), mid(mid), ftype(ftype) {}

    double membership(double x) const {
        if (ftype == "one") {
            return 1.0 / (1.0 + std::exp(-k * (mid - x)));
        } else {
            return std::exp(-std::pow(k, 2) * std::pow(mid - x, 2));
        }
    }
};
class FuzzyInput {
public:
    std::string name;
    int num_fuzzy_sets;
    std::vector<double> range;
    std::vector<FuzzySet> fuzzy_sets;

    FuzzyInput(std::string name, std::vector<double> range = {-1, 1}, int num_fuzzy_sets = 3)
        : name(name), num_fuzzy_sets(num_fuzzy_sets), range(range) {}

    void add_fuzzy_sets(const std::vector<FuzzySet>& sets) {
        fuzzy_sets.insert(fuzzy_sets.end(), sets.begin(), sets.end());
    }
};
class FuzzyOutput {
public:
    std::string name;
    int num_fuzzy_sets;
    std::vector<double> range;
    std::vector<FuzzySet> fuzzy_sets;

    FuzzyOutput(std::string name, std::vector<double> range = {-1, 1}, int num_fuzzy_sets = 3)
        : name(name), num_fuzzy_sets(num_fuzzy_sets), range(range) {}

    void add_fuzzy_sets(const std::vector<FuzzySet>& sets) {
        fuzzy_sets.insert(fuzzy_sets.end(), sets.begin(), sets.end());
    }
};
struct Rule {
    std::vector<double> if_part;
    std::string then_part;
};


high_resolution_clock::time_point lastTime = high_resolution_clock::now();


class Control_node : public rclcpp::Node 
{
public:
Control_node()
        : Node("control")
    {
        createCSV(directory, fileName);
        publisher_ = this->create_publisher<hexa_vi_interfaces::msg::Motor>("Torque", 10);
        timer_ = this->create_wall_timer(std::chrono::milliseconds(5), std::bind(&Control_node::Torque_callback, this));
        subscription_ = this->create_subscription<hexa_vi_interfaces::msg::Can>("CANdata", 10, std::bind(&Control_node::topic_callback, this, std::placeholders::_1));
        subscription_1 = this->create_subscription<hexa_vi_interfaces::msg::ControlParameters>("ControlParameters", 10, std::bind(&Control_node::webSocket_callback, this, std::placeholders::_1));
        
    }

    enum ControlAlgorithm // Modes define in hexa controller
    {
        ZERO = 0,
        AUTOMATIC = 1,
        SEMIAUTOMATIC = 2,
        MANUAL = 3,
        FUZZY = 4,    
    };
    ControlAlgorithm mode;
    ControlAlgorithm previous_mode;
    // Controller params
    bool is_left = false;
    float right_velocity_threshold = 0.0;
    float left_velocity_threshold = 0.0;
    float right_assistance = 0.0;
    float left_assistance = 0.0;
    float EPSILON = 0.05;
    float START_ASSISTANCE_ANGLE = 0.2;
    float END_ASSISTANCE_ANGLE = 0.7;
    std::vector<FuzzyInput> Inputs;
    std::vector<FuzzyOutput> Outputs;
    std::map<std::string, Rule> rules;
    std::map<std::string, std::vector<double>> TSK_terms;
    void add_inputs(const std::vector<FuzzyInput>& inputs) {
        Inputs.insert(Inputs.end(), inputs.begin(), inputs.end());
    }

    void add_output(const FuzzyOutput& output) {
        Outputs.push_back(output);
    }

    void add_TSK(const std::string& name, const std::vector<double>& coef) {
        TSK_terms[name] = coef;
    }

    void add_rule(const std::string& rule_number, const std::vector<double>& if_part, const std::string& then_part) {
        rules[rule_number] = {if_part, then_part};
    }

    double calculate_output(const std::vector<double>& x) const {
        double num = 0;
        double denum = 0;
        std::vector<double> membership;


        for (size_t input_num = 0; input_num < Inputs.size(); ++input_num) {
            for (const auto& fuzzy_set : Inputs[input_num].fuzzy_sets) {
                membership.push_back(fuzzy_set.membership(x[input_num]));
            }
        }

        std::vector<double> fires;
        for (int i = 0; i<rules.size(); i++) {
            auto rule_coef = TSK_terms.at(rules.at(std::to_string(i + 1)).then_part);
            auto mem_coef = rules.at(std::to_string(i+1)).if_part;
            double pure_torque = std::inner_product(rule_coef.begin(), rule_coef.end(), x.begin(), 0.0) + rule_coef.back();
            double fire_degree = 1.0;
            for (size_t k = 0; k < mem_coef.size(); ++k) {
                if (mem_coef[k] != 0) {
                    fire_degree *= mem_coef[k] * membership[k];
                }
            }
            num += fire_degree * pure_torque;
            denum += fire_degree;
            fires.push_back(fire_degree);
        }
        auto max_index = std::distance(fires.begin(), std::max_element(fires.begin(), fires.end()));
        auto rule_coef = TSK_terms.at(rules.at(std::to_string(max_index + 1)).then_part);
        auto mem_coef = rules.at(std::to_string(max_index + 1)).if_part;
        std::vector<double> x_extended = x;
        x_extended.push_back(1.0);
        double pure_torque = std::inner_product(rule_coef.begin(), rule_coef.end(), x_extended.begin(), 0.0);
        return pure_torque;
    }

private:

    const std::string directory = "logs"; 
    const std::string fileName = "data_log.csv";

    bool createCSV(const std::string& directory, const std::string& fileName) {
    // Ensure the directory exists or create it
    if (!std::filesystem::exists(directory)) {
        if (!std::filesystem::create_directories(directory)) {
            std::cerr << "Failed to create directory: " << directory << std::endl;
            return false;
        }
    }

    // Create the full file path
    std::string fullPath = directory + "/" + fileName;

    // Check if the file already exists
    if (std::filesystem::exists(fullPath)) {
        return true; // File already exists; no need to recreate
    }

    // Create a new CSV file with a header
    std::ofstream csvFile(fullPath, std::ios::out);
    if (!csvFile.is_open()) {
        std::cerr << "Failed to create the file: " << fullPath << std::endl;
        return false;
    }

    // Write the header
    csvFile << "IMU_ax, IMU_ay, IMU_az, IMU_gx, IMU_gy, IMU_gz, TorqueR, TorqueL, R_hip_Angle, L_hip_Angle, R_hip_Vel, L_hip_Vel, applied_torque_right, applied_torque_left , temp_right, temp_left\n";

    // Close the file
    csvFile.close();

    return true;
    }
    bool logDataToCSV(const std::string& directory, const std::string& fileName, float a, float b, float c, float d, float e, float f, float g, float h, float i, float j, float k, float l, float m, float n , float o, float p) {
    // Create the full file path
    std::string fullPath = directory + "/" + fileName;

    // Check if the file exists
    if (!std::filesystem::exists(fullPath)) {
        std::cerr << "File does not exist: " << fullPath << std::endl;
        return false;
    }

    // Open the CSV file in append mode
    std::ofstream csvFile(fullPath, std::ios::out | std::ios::app);
    if (!csvFile.is_open()) {
        std::cerr << "Failed to open the file: " << fullPath << std::endl;
        return false;
    }

    // Log data
    csvFile << a << "," << b << "," << c << "," << d << "," << e << "," << f <<  "," << g << "," << h << "," << i << "," << j << "," << k << "," << l << "," << m << "," << n << ","<< o << ","<< p << "\n";

    // Close the file
    csvFile.close();

    return true;
    }

    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Subscription<hexa_vi_interfaces::msg::Can>::SharedPtr subscription_;
    rclcpp::Publisher<hexa_vi_interfaces::msg::Motor>::SharedPtr publisher_;
    rclcpp::Subscription<hexa_vi_interfaces::msg::ControlParameters>::SharedPtr subscription_1;

    bool keep_running = true;
    // Timer sets for applying torque
    int RIGHT_TIMER = 100;
    int LEFT_TIMER = 100;
    int RIGHT_DELAY_TIMER = 200;
    int LEFT_DELAY_TIMER = 200;
    // Used for automatic mode for smoothing movement
    float torque_profile_right_value = 0.0;
    float torque_profile_left_value = 0.0;
    // Data sets from motor: position, torque, velocity
    float actual_velocity_left = 0.0;
    float actual_position_left = 0.0;
    float actual_current_left = 0.0;
    float actual_temperature_left = 0.0;
    float actual_velocity_right = 0.0;
    float actual_position_right = 0.0;
    float actual_current_right = 0.0;
    float actual_temperature_right = 0.0;
    // Torques generate from each mode logic
    float right_torque = 0.0;
    float left_torque = 0.0;


    float actual_velocity_X_IMU = 0.0;
    float actual_velocity_Y_IMU = 0.0;
    float actual_velocity_Z_IMU = 0.0;
    float actual_acceleration_X_IMU = 0.0;
    float actual_acceleration_Y_IMU = 0.0;
    float actual_acceleration_Z_IMU = 0.0;
    float previous_left_state = 0.0;
    float previous_right_state = 0.0;
    int assisted_r = 0;
    int assisted_l = 0;
    int timer_R = 1000;
    int timer_L = 1000;
    bool right_activated = false;
    bool left_activated = false;
    int turning_vel_threshold = 70;
    float RDeltaAngle = 0.0;
    float LDeltaAngle = 0.0;
    int assist_time = 100;
    int right_state = 0;
    int left_state = 0;
    int right_delay_timer;
    int left_delay_timer;
    
    
    // Control specific params used in modes logics function
    struct ControlParams
    {
        float right_timer;
        float left_timer;
        float delay_timer;
        bool R_timer_flag;
        bool R_assist_flag;
        bool L_timer_flag;
        bool L_assist_flag;
        bool activate_assistance;
        // int timer_counter;
        // bool torque_apply_flag;
        // bool torque_off_timer;
        // int torque_off_timer_counter;
        // int torque_off_delay_threshold;

    };
    
    // This function is for feed back position, veloceties and torques of motors
    void Torque_callback(){
        auto msg = hexa_vi_interfaces::msg::Motor();
        msg.motor_left_torque = float (left_torque)* (-1.0);
        msg.motor_right_torque = float (right_torque);
        // logDataToCSV(directory, fileName, actual_acceleration_X_IMU, actual_acceleration_Y_IMU, actual_acceleration_Z_IMU, actual_velocity_X_IMU, actual_velocity_Y_IMU, actual_velocity_Z_IMU, right_torque, left_torque, actual_position_right, actual_position_left, actual_velocity_right, actual_velocity_left, actual_current_right, actual_current_left, actual_temperature_right, actual_temperature_left);
        publisher_->publish(msg);
    }
    void webSocket_callback(const hexa_vi_interfaces::msg::ControlParameters::SharedPtr web_msg)
    {
        this->mode = static_cast<ControlAlgorithm>(web_msg->mode); 
        this->is_left = web_msg->is_left; 
        this->right_velocity_threshold = web_msg->right_velocity_threshold;
        this->left_velocity_threshold = web_msg->left_velocity_threshold;
        this->right_assistance = web_msg->right_assistance; 
        this->left_assistance = web_msg->left_assistance;  
        this->RIGHT_TIMER =  0.2 * (web_msg->right_assistance_time);
        this->LEFT_TIMER =  0.2 * (web_msg->left_assistance_time);
        this->RIGHT_DELAY_TIMER = 0.2 * (web_msg->right_delay);
        this->LEFT_DELAY_TIMER = 0.2 * (web_msg->left_delay);
        this->EPSILON = web_msg->epsilon;
        this->START_ASSISTANCE_ANGLE = web_msg->start_assist_angle;
        this->END_ASSISTANCE_ANGLE = web_msg->end_assist_angle;

    }

    void topic_callback(const hexa_vi_interfaces::msg::Can::SharedPtr data) 
    {
        actual_current_right = (data->smcr_trq);
        actual_temperature_right = data->smcr_temp;
        actual_position_right = (data->smcr_pos) * 0.017453;
        actual_velocity_right = (data->smcr_vel) * 0.017453;

        actual_current_left = -data->smcl_trq;
        actual_temperature_left = data->smcl_temp;
        actual_position_left = -(data->smcl_pos) * 0.017453;
        actual_velocity_left = -(data->smcl_vel * 0.017453);

        actual_velocity_X_IMU = data->back_gx;
        actual_velocity_Y_IMU = data->back_gy;
        actual_velocity_Z_IMU = data->back_gz;
        actual_acceleration_X_IMU = data->back_ax;
        actual_acceleration_Y_IMU = data->back_ay;
        actual_acceleration_Z_IMU = data->back_az;
        control(this->mode);  
    }  
    // int turning_check(float x,int treshhold){
    //     int a;
    //     if (abs(x) > treshhold){
    //         a = 1;
    //     }
    //     else{
    //         a = 0;
    //     }
    //     return a;
    // }  
    double torque_profile(double count_timer, int total_time) // Used for automatic mode for smoothing movement
    {
        double a = 0.15 * total_time;
        double b = 0.70 * total_time;
        double c = 0.15 * total_time;
        double c1 = 10 / a;
        double c2 = 10 / c;

        if (count_timer <= a && count_timer >= 0)
        {
            return 1 / (1 + exp(-c1 * (count_timer - a / 2)));
        }
        else if (count_timer > a && count_timer < a + b)
        {
            return 1;
        }
        else if (count_timer >= a + b && count_timer <= a + b + c)
        {
            return 1 / (1 + exp(c2 * (count_timer - (a + b + c / 2))));
        }
        else
        {
            return 0;
        }
    }

    double lower_zero(double theta) // Used for fuzzy
    {
        double mu = 0.0;
        double lower_bound = -0.2;
        mu = (theta >= 0.0) ? 0.0 : ((theta < 0 && theta > lower_bound) ? (theta / lower_bound) : 1.0);
        return mu;
    }

    double upper_zero(double theta, int var) // Used for fuzzy
    {
        double upper_bound = 0.0;
        double mu = 0.0;
        upper_bound = (var == 1 || var == 2) ? 0.2 : upper_bound;
        mu = (theta <= 0.0) ? 0.0 : ((theta > 0.0 && theta < upper_bound) ? (theta / upper_bound) : 1.0);
        return mu;
    }

    double small(double theta, int var) // Used for fuzzy
    {
        double mu = 0.0;
        double small_bound = 0.0;
        small_bound = (var == 1 || var == 2) ? 0.2 : small_bound;
        mu = (theta >= 0.0 && theta <= small_bound) ? (-theta / small_bound + 1.0) : ((theta <= 0.0 && theta >= -small_bound) ? (theta / small_bound + 1.0) : 0.0);
        return mu;
    }

    void zero_control(struct ControlParams &CP) // Apply default mode. Used for safety
    {
        right_torque = 0.0;
        left_torque = 0.0;
    }
    
    
    void automatic_control(struct ControlParams &CP) // Apply automatic logic
    {
    // dr Kardan 
        // if (abs(actual_velocity_right) <= 0.2 * (180 / 3.14) && abs(actual_velocity_left) <= 0.2 * (180 / 3.14)){
        //     CP.timer_counter ++;
        //     if (CP.timer_counter >= 300){
        //         CP.torque_apply_flag = true;
        //         CP.timer_counter = 0;
        //     }    
        // } else{
        //     CP.timer_counter = 0;
        // }
        if (CP.right_timer > RIGHT_TIMER) {
            CP.R_timer_flag = false;
            // CP.R_assist_flag = false;
        // } else if (actual_velocity_right >= right_velocity_threshold && CP.R_assist_flag == false && CP.torque_apply_flag == true) {
        } else if (actual_velocity_right >= right_velocity_threshold && actual_position_right < 0.0 && actual_velocity_left < 0.0 && CP.R_assist_flag == false){
            // CP.torque_apply_flag = false;
            CP.R_timer_flag = true;
            CP.R_assist_flag = true;
            CP.L_assist_flag = false;
        }

        if (CP.left_timer > LEFT_TIMER) {
            CP.L_timer_flag = false;
            // CP.L_assist_flag = false;
        } else if (actual_velocity_left >= left_velocity_threshold && actual_position_left < 0.0 && actual_velocity_right < 0.0 && CP.L_assist_flag == false) {
            // CP.torque_apply_flag = false;
            CP.L_timer_flag = true;
            CP.R_assist_flag = false;
            CP.L_assist_flag = true;
        }
        if (CP.R_timer_flag == true) {
            CP.right_timer = CP.right_timer + 1;
            torque_profile_right_value = torque_profile(CP.right_timer, RIGHT_TIMER); 
        } else if (CP.R_timer_flag == false) {
            CP.right_timer = 0;
            torque_profile_right_value = 0;
        }

        if (CP.L_timer_flag == true) {
            CP.left_timer = CP.left_timer + 1;
            torque_profile_left_value = torque_profile(CP.left_timer, LEFT_TIMER);
        } else if (CP.L_timer_flag == false) {
            CP.left_timer = 0;
            torque_profile_left_value = 0;
        }
        // cout << "CP.torque_apply_flag: " << CP.torque_apply_flag <<endl;
        // cout << "CP.R_timer_flag: " << CP.R_timer_flag << endl;
        // cout << "CP.L_timer_flag: " << CP.L_timer_flag << endl;

        right_torque = right_assistance * torque_profile_right_value;
        left_torque = left_assistance * torque_profile_left_value;
    }   
    void fuzzy_control(ControlParams &CP)
    {
        RDeltaAngle = actual_position_right - actual_position_left; 
        LDeltaAngle = actual_position_left - actual_position_right;
        // if state has changed
        if((float) calculate_output({RDeltaAngle / 0.017453, actual_velocity_right / 0.017453,previous_right_state}) != previous_right_state && timer_R > 100) {
            timer_R = 0;
            right_state = (float) calculate_output({RDeltaAngle / 0.017453, actual_velocity_right / 0.017453,previous_right_state});
        } else {
            right_state = previous_right_state;
        }
        right_activated = (right_state>0);

        if((float) calculate_output({LDeltaAngle / 0.017453, actual_velocity_left / 0.017453,previous_left_state}) != previous_left_state && timer_L > 100) {
            timer_L = 0;
            left_state = (float) calculate_output({LDeltaAngle / 0.017453, actual_velocity_left / 0.017453,previous_left_state});
            
        } else {
            left_state = previous_left_state;
        }
        if(right_state == 0 && previous_right_state != 0 ){
            left_delay_timer = 0;
        }
        if ((right_activated && right_assistance != 0) || left_delay_timer < 20){
            left_state = 0;
            if (left_state != previous_left_state){timer_L = 0;}
        }
        if(left_state == 0 && previous_left_state != 0 ){
            right_delay_timer = 0;
        }
        left_activated = (left_state > 0);
        if ((left_activated && left_assistance != 0) || right_delay_timer < 20){
            right_state = 0;
            if (right_state != previous_right_state){timer_R =0;}
         }
        previous_left_state = left_state;
        previous_right_state = right_state;
        timer_R++;
        timer_L++;
        right_delay_timer ++;
        left_delay_timer ++;
        torque_profile_right_value = torque_profile(timer_R, 200);
        torque_profile_left_value = torque_profile(timer_L, 200);
        
        right_torque = right_assistance * torque_profile_right_value * right_state; 
        left_torque =  left_assistance * torque_profile_left_value * left_state;
    }


    void semiautomatic_control(ControlParams &CP) // Apply semi automatic logic
    {
        if (!is_left) // Apply right torque
        {
            if ((actual_position_left - actual_position_right) > START_ASSISTANCE_ANGLE)
            {
                if (abs(actual_velocity_left) < EPSILON && abs(actual_velocity_right) < EPSILON)
                {
                    CP.activate_assistance = true;
                }
            }
            if (CP.activate_assistance)
            {
                CP.delay_timer++;
                if (CP.delay_timer >= RIGHT_DELAY_TIMER)
                {
                    right_torque = right_assistance;
                    CP.right_timer++;
                }
                if ((actual_position_left - actual_position_right) < -END_ASSISTANCE_ANGLE || CP.right_timer > RIGHT_TIMER)
                {
                    right_torque = 0;
                    CP.activate_assistance = false;
                    CP.right_timer = 0;
                    CP.delay_timer = 0;
                }
            }
            left_torque = 0;
        }
        if (is_left) // Apply left torque
        {
            if ((actual_position_right - actual_position_left) > START_ASSISTANCE_ANGLE)
            {
                if (abs(actual_velocity_left) < EPSILON && abs(actual_velocity_right) < EPSILON)
                {
                    CP.activate_assistance = true;
                }
            }
            if (CP.activate_assistance)
            {
                CP.delay_timer++;
                if (CP.delay_timer >= LEFT_DELAY_TIMER)
                {
                    left_torque = left_assistance;
                    CP.left_timer++;
                }
                if ((actual_position_right - actual_position_left) < -END_ASSISTANCE_ANGLE || CP.left_timer > LEFT_TIMER)
                {
                    left_torque = 0;
                    CP.activate_assistance = false;
                    CP.left_timer = 0;
                    CP.delay_timer = 0;
                }
            }
            right_torque = 0;
        }
    }

    void manual_control() // Apply manual logic
    {
        right_torque = (is_left) ? 0 : right_assistance; 
        left_torque = (is_left) ? left_assistance : 0;
        
    }

    void control(ControlAlgorithm control_algorithm) // Main control for applying different modes
    {
        static ControlParams params = {0.0, 0.0, 0.0, false, false, false, false};
        // If the different mode selected from app reinitialize the specific control params
         if(control_algorithm != previous_mode) {
            params.L_assist_flag = false;
            params.L_timer_flag = false;
            params.R_assist_flag = false;
            params.R_timer_flag = false;
            // params.torque_apply_flag = false;
            // params.torque_off_timer = false;
            // params.torque_off_timer_counter = 0;
            // params.torque_off_delay_threshold = 100;
            previous_mode = control_algorithm;
        } 

        switch (control_algorithm)
        {
        case ZERO:
            zero_control(params);
            break;
        case AUTOMATIC:
            automatic_control(params);
            break;
        case SEMIAUTOMATIC:
            semiautomatic_control(params);
            break;
        case MANUAL:
            manual_control();
            break;
        case FUZZY:
            fuzzy_control(params);
            break;
        }
    }
};

bool setupRealTimeScheduling() // Scheduling the proceses running including ROS, etc.
{
    struct sched_param param = {};
    param.sched_priority = sched_get_priority_max(SCHED_FIFO);
    printf("Using priority %i.\n", param.sched_priority);
    if (sched_getscheduler(0) == -1)
    {
        perror("sched_setscheduler failed\n");
    }
    if (mlockall(MCL_CURRENT | MCL_FUTURE) == -1)
    {
        printf("mlockall failed\n");
        return -1;
    }
}

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    auto controller = std::make_shared<Control_node>();

    FuzzyInput Hip_Angle("Hip Angle", {-15, 15}, 3);
    FuzzySet HipHigh("Negative", 1, -15);
    FuzzySet HipZero("Zero", 0.05, 0, "two");
    FuzzySet HipLow("Positive", -1, 15);
    Hip_Angle.add_fuzzy_sets({HipHigh, HipZero, HipLow});
    FuzzyInput Last_Torque("Last Torque",{-1,1},2);
    FuzzySet TorqueHigh("Positive",-50,0.1);
    FuzzySet TorqueLow("Zero",50,0.1);
    Last_Torque.add_fuzzy_sets({TorqueLow,TorqueHigh});

    FuzzyInput Hip_Velocity("Knee_Velocity", {-150, 200}, 3);
    FuzzySet HipVelHigh("Positive", -0.1, 40);
    FuzzySet HipVelMedium("Zero", 0.05, 0, "two");
    FuzzySet HipVelLow("Negative", 0.1, -40);
    Hip_Velocity.add_fuzzy_sets({HipVelLow, HipVelMedium, HipVelHigh});
    controller->add_inputs({Hip_Angle,Hip_Velocity,Last_Torque});
    FuzzyOutput Torque("Torque", {-1, 1}, 2);
    controller->add_output(Torque);
    controller->add_TSK("Zero", {0, 0, 0, 0});
    controller->add_TSK("Positive", {0, 0, 0, 1});
    controller->add_rule("1", {1, 0, 0, 1, 0, 0, 1, 0}, "Zero");
    controller->add_rule("2", {1, 0, 0, 0, 1, 0, 1, 0}, "Zero");
    controller->add_rule("3", {1, 0, 0, 0, 0, 1, 1, 0}, "Positive");
    controller->add_rule("4", {0, 1, 0, 1, 0, 0, 1, 0}, "Zero");
    controller->add_rule("5", {0, 1, 0, 0, 1, 0, 1, 0}, "Zero");
    controller->add_rule("6", {0, 1, 0, 0, 0, 1, 1, 0}, "Positive");
    controller->add_rule("7", {0, 0, 1, 1, 0, 0, 1, 0}, "Zero");
    controller->add_rule("8", {0, 0, 1, 0, 1, 0, 1, 0}, "Zero");
    controller->add_rule("9", {0, 0, 1, 0, 0, 1, 1, 0}, "Zero");
    controller->add_rule("10", {1, 0, 0, 1, 0, 0, 0, 1}, "Zero");
    controller->add_rule("11", {1, 0, 0, 0, 1, 0, 0, 1}, "Zero");
    controller->add_rule("12", {1, 0, 0, 0, 0, 1, 0, 1}, "Positive");
    controller->add_rule("13", {0, 1, 0, 1, 0, 0, 0, 1}, "Zero");
    controller->add_rule("14", {0, 1, 0, 0, 1, 0, 0, 1}, "Positive");
    controller->add_rule("15", {0, 1, 0, 0, 0, 1, 0, 1}, "Positive");
    controller->add_rule("16", {0, 0, 1, 1, 0, 0, 0, 1}, "Zero");
    controller->add_rule("17", {0, 0, 1, 0, 1, 0, 0, 1}, "Zero");
    controller->add_rule("18", {0, 0, 1, 0, 0, 1, 0, 1}, "Positive");


    rclcpp::spin(controller);
    cout<<"shutdown"<<endl;
	rclcpp::shutdown();
    return 0;
}
