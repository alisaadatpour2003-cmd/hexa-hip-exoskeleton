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
#include "MotorDriver.hpp"
#include "CANInterface.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

#define MAX_SAFE_STACK (8 * 1024)
#define EXIT_SUCCESS 0

using namespace std::chrono_literals;
using namespace std::chrono;
using namespace std;

class MinimalSubscriber : public rclcpp::Node
{
public:
    MinimalSubscriber()
        : Node("Main_node")
    {
        subscription_ = this->create_subscription<std_msgs::msg::String>(
            "topic", 10,
            std::bind(&MinimalSubscriber::topic_callback, this, std::placeholders::_1));
    }

private:
    void topic_callback(const std_msgs::msg::String::SharedPtr msg) const
    {
        RCLCPP_INFO(this->get_logger(), "I heard: '%s'", msg->data.c_str());
    }
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr subscription_;
};
high_resolution_clock::time_point lastTime = high_resolution_clock::now();

class HexaController
{
public:
    enum ControlAlgorithm
    {
        AUTOMATIC,
        SEMIAUTOMATIC,
        MANUAL
    };
    ControlAlgorithm mode;
    bool is_fuzzy = false;
    bool semi_right = false;
    bool semi_left = false;
    float assistance_value = 0.0;
    float velocity_threshold = 0.0;
    int right_assistance = 0;
    int left_assistance = 0;
    HexaController() : motor_ids({0x1, 0x2}), can_interface("can0"),
                              motor_controller(motor_ids, can_interface, motor_driver::MotorType::AK80_9_V2) {}

    void motor_activation()
    {
        cout << "Enabling Motor..." << endl;
        auto start_state = motor_controller.enableMotor(motor_ids);
        log_motor_state(start_state);

        std::this_thread::sleep_for(chrono::milliseconds(1000));

        cout << "Setting zero position..." << endl;
        auto stateZero = motor_controller.setZeroPosition(motor_ids);
        log_motor_state(stateZero);

        std::this_thread::sleep_for(chrono::milliseconds(1000));
    }

    void motor_deactivation()
    {
        cout << "Setting zero position..." << endl;
        auto stateZero = motor_controller.setZeroPosition(motor_ids);
        log_motor_state(stateZero);

        std::this_thread::sleep_for(chrono::milliseconds(1000));
        cout << "Disabling Motor..." << endl;
        auto start_state = motor_controller.disableMotor(motor_ids);
        log_motor_state(start_state);

        std::this_thread::sleep_for(chrono::milliseconds(1000));
    }

    void stop_motor()
    {
        commandMap[motor_ids[0]] = {0, 0, 0, 0, 0};
        commandMap[motor_ids[1]] = {0, 0, 0, 0, 0};
        motor_controller.sendRadCommand(commandMap);
    }

    void control_loop(ControlAlgorithm control_algorithm)
    {
        while (keep_running)
        {
            try
            {
                auto state = motor_controller.sendRadCommand(commandMap);
                process_motor_state(state);
                auto now = chrono::system_clock::now();
                auto duration = now.time_since_epoch();
                auto time_milliseconds = chrono::duration_cast<chrono::milliseconds>(
                                             duration)
                                             .count();

                control(control_algorithm);
            }
            catch (const std::exception &exc)
            {
                std::cerr << "Exception: " << exc.what() << endl;
                stop_motor();
            }
            std::this_thread::sleep_for(chrono::milliseconds(5));
        }
    }

private:
    vector<int> motor_ids;
    const char *can_interface;
    motor_driver::MotorDriver motor_controller;
    std::map<int, motor_driver::motorCommand> commandMap;
    bool keep_running = true;
    const int RIGHT_TIMER = 100;
    const int LEFT_TIMER = 100;
    float torque_profile_right_value = 0.0;
    float torque_profile_left_value = 0.0;
    float actual_velocity_left = 0.0;
    float actual_position_left = 0.0;
    float actual_current_left = 0.0;
    float actual_velocity_right = 0.0;
    float actual_position_right = 0.0;
    float actual_current_right = 0.0;
    float right_torque = 0.0;
    float left_torque = 0.0;
    struct ControlParams
    {
        float right_timer;
        float left_timer;
        float delay_timer;
        bool R_o;
        bool R_i;
        bool L_o;
        bool L_i;
        bool activate_assistance;
    };

    void log_motor_state(const std::map<int, motor_driver::motorState> &state)
    {
        for (auto const &x : state)
        {
            std::cout << "ID: " << x.first << " Position: " << x.second.position
                      << " Velocity: " << x.second.velocity << " Torque: " << x.second.torque << endl;
        }
    }

    void process_motor_state(const std::map<int, motor_driver::motorState> &state)
    {
        for (auto const &x : state)
        {
            if (x.first == 1)
            {
                actual_current_right = x.second.torque;
                actual_position_right = -x.second.position;
                actual_velocity_right = -x.second.velocity;
            }
            else
            {
                actual_current_left = x.second.torque;
                actual_position_left = -x.second.position;
                actual_velocity_left = -x.second.velocity;
            }
        }
    }

    void manual()
    {
        commandMap[motor_ids[0]] = {0, 0, 0, 0, left_torque};
        commandMap[motor_ids[1]] = {0, 0, 0, 0, right_torque};
    }

    void automatic()
    {
        commandMap[motor_ids[0]] = {0, 0, 0, 0, assistance_value * torque_profile_right_value};
        commandMap[motor_ids[1]] = {0, 0, 0, 0, assistance_value * torque_profile_left_value};
    }

    void fuzzy()
    {
        commandMap[motor_ids[0]] = {0, 0, 0, 0, right_torque};
        commandMap[motor_ids[1]] = {0, 0, 0, 0, left_torque};
    }
    void semiautomatic()
    {
        commandMap[motor_ids[0]] = {0, 0, 0, 0, right_torque};
        commandMap[motor_ids[1]] = {0, 0, 0, 0, left_torque};
    }

    double torque_profile(double count_timer)
    {
        double a = 15;
        double b = 80;
        double c = 5;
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

    void automatic_control(struct ControlParams &CP)
    {
        if (CP.left_timer == 0)
        {
            if (actual_position_right <= 0.0 && actual_velocity_right >= velocity_threshold)
                torque_profile_right_value = torque_profile(CP.right_timer);
            if (CP.right_timer > RIGHT_TIMER)
            {
                CP.R_o = false;
                torque_profile_right_value = 0.0;
            }
            else if (actual_velocity_right > 0.1 && actual_velocity_left <= 0.0 && !CP.R_i)
            {
                CP.R_o = true;
                CP.R_i = true;
                CP.L_i = false;
            }
            CP.right_timer = (CP.R_o) ? CP.right_timer + 1 : 0;
        }
        if (CP.right_timer == 0)
        {
            if (actual_position_left <= 0.0 && actual_velocity_left >= velocity_threshold)
                torque_profile_left_value = torque_profile(CP.left_timer);
            if (CP.left_timer > LEFT_TIMER)
            {
                CP.L_o = false;
                torque_profile_left_value = 0.0;
            }
            else if (actual_velocity_left > 0.1 && actual_velocity_right <= 0.0 && !CP.L_i)
            {
                CP.L_o = true;
                CP.L_i = true;
                CP.R_i = false;
            }
            CP.left_timer = (CP.L_o) ? CP.left_timer + 1 : 0;
        }
        automatic();
    }

    double lower_zero(double theta)
    {
        double mu = 0.0;
        double lower_bound = -0.2;
        mu = (theta >= 0.0) ? 0.0 : ((theta < 0 && theta > lower_bound) ? (theta / lower_bound) : 1.0);
        return mu;
    }

    double upper_zero(double theta, int var)
    {
        double upper_bound = 0.0;
        double mu = 0.0;
        upper_bound = (var == 1 || var == 2) ? 0.2 : upper_bound;
        mu = (theta <= 0.0) ? 0.0 : ((theta > 0.0 && theta < upper_bound) ? (theta / upper_bound) : 1.0);
        return mu;
    }

    double small(double theta, int var)
    {
        double mu = 0.0;
        double small_bound = 0.0;
        small_bound = (var == 1 || var == 2) ? 0.2 : small_bound;
        mu = (theta >= 0.0 && theta <= small_bound) ? (-theta / small_bound + 1.0) : ((theta <= 0.0 && theta >= -small_bound) ? (theta / small_bound + 1.0) : 0.0);
        return mu;
    }

    void fuzzy_control(ControlParams &CP)
    {
        const double ASSISTANCE_THETA_RIGHT = actual_position_right;
        const double ASSISTANCE_VELOCITY_RIGHT = actual_velocity_right;
        double g1, g2, g3, g4 = 0;

        g1 = lower_zero(ASSISTANCE_THETA_RIGHT) * small(ASSISTANCE_VELOCITY_RIGHT, 2);
        g2 = small(ASSISTANCE_THETA_RIGHT, 1) * upper_zero(ASSISTANCE_VELOCITY_RIGHT, 2);
        g3 = upper_zero(ASSISTANCE_THETA_RIGHT, 1) * upper_zero(ASSISTANCE_VELOCITY_RIGHT, 2);
        g4 = upper_zero(ASSISTANCE_THETA_RIGHT, 1) * small(ASSISTANCE_VELOCITY_RIGHT, 2);

        const double G_SUM_RIGHT = g1 + g2 + g3 + g4;
        const double Y_RIGHT = (g1 * 0.24 + g2 * 0.74 + g3 * 1.24 + g4 * 1.74) / G_SUM_RIGHT;

        const double ASSISTANCE_THETA_LEFT = actual_position_left;
        const double ASSISTANCE_VELOCITY_LEFT = actual_velocity_left;
        double g5, g6, g7, g8 = 0;

        g5 = lower_zero(ASSISTANCE_THETA_LEFT) * small(ASSISTANCE_VELOCITY_LEFT, 2);
        g6 = small(ASSISTANCE_THETA_LEFT, 1) * upper_zero(ASSISTANCE_VELOCITY_LEFT, 2);
        g7 = upper_zero(ASSISTANCE_THETA_LEFT, 1) * upper_zero(ASSISTANCE_VELOCITY_LEFT, 2);
        g8 = upper_zero(ASSISTANCE_THETA_LEFT, 1) * small(ASSISTANCE_VELOCITY_LEFT, 2);

        const double G_SUM_LEFT = g5 + g6 + g7 + g8;
        const double Y_LEFT = (g5 * 0.24 + g6 * 0.74 + g7 * 1.24 + g8 * 1.74) / G_SUM_LEFT;

        if (CP.right_timer > RIGHT_TIMER)
        {
            CP.R_o = false;
            CP.R_i = false;
        }
        else if (Y_RIGHT >= 0.5 && Y_RIGHT <= 0.74 && !CP.R_i && !CP.L_o && actual_velocity_right > 0.2)
        {
            CP.R_o = true;
            CP.R_i = true;
        }

        if (CP.left_timer > LEFT_TIMER)
        {
            CP.L_o = false;
            CP.L_i = false;
        }
        else if (Y_LEFT >= 0.5 && Y_LEFT <= 0.74 && !CP.L_i && !CP.R_o && actual_velocity_left > 0.2)
        {
            CP.L_o = true;
            CP.L_i = true;
        }

        if (CP.R_o)
        {
            CP.right_timer++;
            right_torque = right_assistance;
        }
        else
        {
            CP.right_timer = 0;
            right_torque = 0;
        }

        if (CP.L_o)
        {
            CP.left_timer++;
            left_torque = left_assistance;
        }
        else if (!CP.L_o)
        {
            CP.left_timer = 0;
            left_torque = 0;
        }
        fuzzy();
    }

    void semiautomatic_control(ControlParams &CP)
    {
        const int DELAY_TIMER = 200;
        const float START_ASSISTANCE_ANGLE = 0.2;
        const float END_ASSISTANCE_ANGLE = 0.7;
        const float EPSILON = 0.05;
        if (semi_right)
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
                if (CP.delay_timer >= DELAY_TIMER)
                {
                    right_torque = assistance_value;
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
        if (semi_left)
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
                if (CP.delay_timer >= DELAY_TIMER)
                {
                    left_torque = assistance_value;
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
        semiautomatic();
    }

    void manual_control()
    {
        initscr(); 
        cbreak();      
        noecho();             
        keypad(stdscr, TRUE); 
        halfdelay(5);
        int ch = getch();
        bool is_right_pressed = false;
        bool is_left_pressed = false;
        auto right_start_press_time = std::chrono::steady_clock::now();
        auto left_start_press_time = std::chrono::steady_clock::now();
        if (ch == KEY_LEFT)
        {
            left_start_press_time = std::chrono::steady_clock::now();
            is_left_pressed = false;
            is_right_pressed = true;
        }
        else if (ch == KEY_RIGHT)
        {
            right_start_press_time = std::chrono::steady_clock::now();
            is_right_pressed = false;
            is_left_pressed = true;
        }
        else if (ch == ERR)
        {
            is_right_pressed = false;
            is_left_pressed = false;
        }
        if (is_right_pressed && std::chrono::steady_clock::now() - right_start_press_time >= std::chrono::milliseconds(1))
        {
            is_right_pressed = false;
        }
        if (is_left_pressed && std::chrono::steady_clock::now() - left_start_press_time >= std::chrono::milliseconds(1))
        {
            is_left_pressed = false;
        }
        refresh();  
        right_torque = (is_right_pressed) ? right_assistance : 0;
        left_torque = (is_left_pressed) ? left_assistance : 0;
        manual();
    }

    void control(ControlAlgorithm control_algorithm)
    {
        static ControlParams params = {0.0, 0.0, 0.0, false, false, false, false, false};

        switch (control_algorithm)
        {
        case AUTOMATIC:
            if (!is_fuzzy)
                automatic_control(params);
            else
                fuzzy_control(params);
            break;
        case SEMIAUTOMATIC:
            semiautomatic_control(params);
            break;
        case MANUAL:
            manual_control();
            break;
        }
    }
};
HexaController *controller_ptr = nullptr;

void signalHandler(int signum)
{
    std::cout << "\nInterrupt signal (" << signum << ") received. Exiting gracefully..." << std::endl;
    if (controller_ptr != nullptr)
    {
        controller_ptr->motor_deactivation();
        endwin();
    }
    exit(signum);
}

void stack_prefault()
{
    unsigned char dummy[MAX_SAFE_STACK];
    memset(dummy, 0, MAX_SAFE_STACK);
}

bool setupRealTimeScheduling()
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

int main()
{
    signal(SIGINT, signalHandler);

    HexaController controller;
    controller_ptr = &controller;

    int choice_mode = 0;
    std::cout << "Enter the number of your desired mode:\n 1. Automatic\n 2. Semi automatic\n 3. Manual" << endl;
    std::cin >> choice_mode;

    switch (choice_mode)
    {
    case 1:
    {
        int automatic_type = 0;
        std::cout << "Enter the number of your desired type:\n 1.Both legs\n 2.Fuzzy" << endl;
        std::cin >> automatic_type;
        if (automatic_type == 1)
        {
            controller.is_fuzzy = false;
            std::cout << "Choose your assistance value (unit: n.m): ";
            std::cin >> controller.assistance_value;
            controller.assistance_value *= -1;
            std::cout << "Choose your desired velocity (unit: radian): ";
            std::cin >> controller.velocity_threshold;
        }
        else if (automatic_type == 2)
        {
            controller.is_fuzzy = true;
            std::cout << " Choose your right assistance value (unit: n.m): ";
            std::cin >> controller.right_assistance;
            controller.right_assistance *= -1;
            std::cout << " Choose your left assistance value (unit: n.m): ";
            std::cin >> controller.left_assistance;
            controller.left_assistance *= -1;
        }
        controller.mode = HexaController::AUTOMATIC;
        break;
    }
    case 2:
    {
        int weak_leg = 0;
        std::cout << "Choose your weak leg (Enter the number):\n 1.Right\n 2.Left" << endl;
        std::cin >> weak_leg;
        std::cout << " Choose your assistance value (unit: n.m): ";
        std::cin >> controller.assistance_value;
        controller.assistance_value *= -1;
        if (weak_leg == 1)
        {
            controller.semi_right = true;
            controller.semi_left = false;
        }
        else if (weak_leg == 2)
        {
            controller.semi_right = false;
            controller.semi_left = true;
        }
        controller.mode = HexaController::SEMIAUTOMATIC;
        break;
    }
    case 3:
    {
        std::cout << "Choose your right assistance value: ";
        std::cin >> controller.right_assistance;
        controller.right_assistance *= -1;
        std::cout << "Choose your left assistance value: ";
        std::cin >> controller.left_assistance;
        controller.left_assistance *= -1;
        std::cout << "Press and hold the right or left arrow key (<- or ->) for right or left movement. Release it to stop." << std::endl;
        std::cout << "Press Ctrl+c to exit" << std::endl;
        controller.mode = HexaController::MANUAL;
        break;
    }
    default:
        std::cerr << "Invalid choice." << endl;
        return -1;
    }

    setupRealTimeScheduling();
    stack_prefault();
    controller.motor_activation();
    controller.control_loop(controller.mode);

    std::cout << "Finished." << std::endl;
    return EXIT_SUCCESS;
}
