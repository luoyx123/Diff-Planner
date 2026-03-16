#include <rclcpp/rclcpp.hpp>
#include <yaml-cpp/yaml.h>
#include <Eigen/Dense>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <quadrotor_msgs/msg/position_command.hpp>
#include <quadrotor_msgs/msg/takeoff_land.hpp>

using namespace std;

// 定义结构体表示每个点的数据
struct pytStr {
    double x;
    double y;
    double z;
    double yaw = -100;
    double time;
};

enum FLIGT_TYPE{
    PP = 1,
    PP_TIME = 2,
    PP_YAW = 3,
    PP_YAW_TIME = 4
};

class MultipointPlanNode : public rclcpp::Node
{
public:
    MultipointPlanNode() : Node("multipointplan_node")
    {
        this->declare_parameter<std::string>("yaml_path", "");
        this->declare_parameter<double>("next_distance", 0.3);
        this->declare_parameter<int>("start_plan", 1);
        this->declare_parameter<int>("back_plan", 1);
        this->declare_parameter<int>("fligt_type", 1);

        std::string yaml_path;
        this->get_parameter("yaml_path", yaml_path);
        this->get_parameter("next_distance", next_distance_);
        this->get_parameter("start_plan", flag_start_plan_);
        this->get_parameter("back_plan", flag_back_plan_);
        this->get_parameter("fligt_type", fligt_type_);

        if (yaml_path.empty()) {
            RCLCPP_ERROR(this->get_logger(), "Failed to get parameter yaml_path, please check it");
            rclcpp::shutdown();
            return;
        }

        switch (fligt_type_) {
            case 1: case 2: case 3: case 4: break;
            default:
                RCLCPP_ERROR(this->get_logger(), "Failed to get a right fligt_type, please check it");
                break;
        }

        readpyt(yaml_path);

        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "odom_topic", 10,
            std::bind(&MultipointPlanNode::odom_goal_cb, this, std::placeholders::_1));

        if (flag_start_plan_) {
            startcommand_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
                "/move_base_simple/goal", 10,
                std::bind(&MultipointPlanNode::startplan_cb, this, std::placeholders::_1));
        }
        if (flag_back_plan_) {
            backcommand_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
                "/back_trigger", 10,
                std::bind(&MultipointPlanNode::backplan_cb, this, std::placeholders::_1));
        }

        takeoff_land_pub_ = this->create_publisher<quadrotor_msgs::msg::TakeoffLand>("/px4ctrl/takeoff_land", 10);
        startcommand_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("/move_base_simple/goal", 10);
        backcommand_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("/back_trigger", 10);
        point_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("/goal", 10);
        yaw_pub_ = this->create_publisher<quadrotor_msgs::msg::PositionCommand>("/planning/yaw", 10);

        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(10),
            std::bind(&MultipointPlanNode::point_send_cb, this));
    }

private:
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr point_pub_;
    rclcpp::Publisher<quadrotor_msgs::msg::PositionCommand>::SharedPtr yaw_pub_;
    rclcpp::Publisher<quadrotor_msgs::msg::TakeoffLand>::SharedPtr takeoff_land_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr backcommand_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr startcommand_pub_;

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr startcommand_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr backcommand_sub_;

    rclcpp::TimerBase::SharedPtr timer_;

    Eigen::Vector3d odom_pos_{0, 0, 0}, odom_vel_{0, 0, 0}, odom_acc_{0, 0, 0};
    geometry_msgs::msg::PoseStamped goal_;
    vector<pytStr> pytVector_, start_pytVector_, back_pytVector_;
    int counts_ = 0;
    double distance_ = 10.0;
    double next_distance_ = 0.3;
    quadrotor_msgs::msg::PositionCommand cmd_yaw_;
    bool trigger_ = false;
    int fligt_type_ = 1;
    int flag_start_plan_ = 1;
    int flag_back_plan_ = 1;

    void readpyt(const string& file_path)
    {
        if (file_path.empty()) {
            RCLCPP_ERROR(this->get_logger(), "The YAML file path is empty, Failed to load pyt!");
            return;
        }
        YAML::Node pyt_yaml = YAML::LoadFile(file_path);
        YAML::Node pyt_type;
        YAML::Node pyt_type_;

        if (pyt_yaml.IsNull()) {
            RCLCPP_ERROR(this->get_logger(), "The YAML file is empty, Failed to load pyt!");
            return;
        }

        int size_arr;
        if (fligt_type_ == FLIGT_TYPE::PP) {
            pyt_type = pyt_yaml["test1"];
            size_arr = 3;
        } else if (fligt_type_ == FLIGT_TYPE::PP_YAW || fligt_type_ == FLIGT_TYPE::PP_TIME) {
            pyt_type = (fligt_type_ == FLIGT_TYPE::PP_YAW) ? pyt_yaml["test3"] : pyt_yaml["test2"];
            size_arr = 4;
        } else {
            pyt_type = pyt_yaml["test4"];
            size_arr = 5;
        }

        pyt_type_ = pyt_yaml["test_back"];

        for (size_t i = 0; i < pyt_type.size(); i++) {
            if (pyt_type[i].size() != (size_t)size_arr) {
                RCLCPP_ERROR(this->get_logger(), "Invalid point format at index %zu. Each point should contain three elements.", i);
                return;
            }
        }
        for (size_t i = 0; i < pyt_type_.size(); i++) {
            if (pyt_type_[i].size() != 3) {
                RCLCPP_ERROR(this->get_logger(), "Invalid back_point format at index %zu. Each point should contain three elements.", i);
                return;
            }
        }

        for (size_t i = 0; i < pyt_type.size(); i++) {
            pytStr pyt;
            pyt.x = pyt_type[i][0].as<double>();
            pyt.y = pyt_type[i][1].as<double>();
            pyt.z = pyt_type[i][2].as<double>();
            if (fligt_type_ == FLIGT_TYPE::PP_YAW) {
                pyt.yaw = pyt_type[i][3].as<double>();
            } else if (fligt_type_ == FLIGT_TYPE::PP_YAW_TIME) {
                pyt.yaw = pyt_type[i][3].as<double>();
                pyt.time = pyt_type[i][4].as<double>();
                if (pyt.time < 0) {
                    RCLCPP_ERROR(this->get_logger(), "第%zu个数组传入错误的等待时间", i + 1);
                    return;
                }
            } else if (fligt_type_ == FLIGT_TYPE::PP_TIME) {
                pyt.time = pyt_type[i][3].as<double>();
                if (pyt.time < 0) {
                    RCLCPP_ERROR(this->get_logger(), "第%zu个数组传入错误的等待时间", i + 1);
                    return;
                }
            }
            start_pytVector_.push_back(pyt);
        }

        for (size_t i = 0; i < pyt_type_.size(); i++) {
            pytStr pyt;
            pyt.x = pyt_type_[i][0].as<double>();
            pyt.y = pyt_type_[i][1].as<double>();
            pyt.z = pyt_type_[i][2].as<double>();
            back_pytVector_.push_back(pyt);
        }

        RCLCPP_INFO(this->get_logger(), "Loaded pyt from YAML file:");
        for (size_t i = 0; i < start_pytVector_.size(); i++) {
            RCLCPP_INFO(this->get_logger(), "pyt %zu: [%f, %f, %f, %f, %f]",
                i + 1, start_pytVector_[i].x, start_pytVector_[i].y, start_pytVector_[i].z,
                start_pytVector_[i].yaw, start_pytVector_[i].time);
        }
        for (size_t i = 0; i < back_pytVector_.size(); i++) {
            RCLCPP_INFO(this->get_logger(), "back_pyt %zu: [%f, %f, %f]",
                i + 1, back_pytVector_[i].x, back_pytVector_[i].y, back_pytVector_[i].z);
        }
        cout << "距离判断" << next_distance_ << endl;
    }

    void odom_goal_cb(const nav_msgs::msg::Odometry::SharedPtr msg)
    {
        odom_pos_(0) = msg->pose.pose.position.x;
        odom_pos_(1) = msg->pose.pose.position.y;
        odom_pos_(2) = msg->pose.pose.position.z;
        odom_vel_(0) = msg->twist.twist.linear.x;
        odom_vel_(1) = msg->twist.twist.linear.y;
        odom_vel_(2) = msg->twist.twist.linear.z;
    }

    void point_send_cb()
    {
        if (!trigger_) return;
        if (pytVector_.empty()) {
            trigger_ = false;
            return;
        }

        if (counts_ == 0) {
            goal_.header.stamp = this->now();
            goal_.pose.position.x = pytVector_[counts_].x;
            goal_.pose.position.y = pytVector_[counts_].y;
            goal_.pose.position.z = pytVector_[counts_].z;
            point_pub_->publish(goal_);
            if (fligt_type_ == FLIGT_TYPE::PP_YAW_TIME) {
                RCLCPP_INFO(this->get_logger(), "Publish the first pyt: [x:%f, y:%f, z:%f, yaw:%f, time:%f]",
                    goal_.pose.position.x, goal_.pose.position.y, goal_.pose.position.z,
                    cmd_yaw_.yaw, pytVector_[counts_].time);
            } else if (fligt_type_ == FLIGT_TYPE::PP_TIME) {
                RCLCPP_INFO(this->get_logger(), "Publish the first pyt: [x:%f, y:%f, z:%f, time:%f]",
                    goal_.pose.position.x, goal_.pose.position.y, goal_.pose.position.z,
                    pytVector_[counts_].time);
            } else if (fligt_type_ == FLIGT_TYPE::PP_YAW) {
                RCLCPP_INFO(this->get_logger(), "Publish the first pyt: [x:%f, y:%f, z:%f, yaw:%f]",
                    goal_.pose.position.x, goal_.pose.position.y, goal_.pose.position.z,
                    pytVector_[counts_].yaw);
            } else {
                RCLCPP_INFO(this->get_logger(), "Publish the first pyt: [x:%f, y:%f, z:%f]",
                    goal_.pose.position.x, goal_.pose.position.y, goal_.pose.position.z);
            }
            counts_++;
        }

        int counts_pre = counts_ - 1;
        Eigen::Vector3d point_cur{pytVector_[counts_pre].x, pytVector_[counts_pre].y, pytVector_[counts_pre].z};
        distance_ = (point_cur - odom_pos_).norm();

        if (distance_ < next_distance_ && counts_ < (int)pytVector_.size()) {
            if (fligt_type_ == FLIGT_TYPE::PP_TIME || fligt_type_ == FLIGT_TYPE::PP_YAW_TIME) {
                timer_->cancel();
                RCLCPP_INFO(this->get_logger(), "Timer stopped.");
                rclcpp::sleep_for(std::chrono::duration_cast<std::chrono::nanoseconds>(
                    std::chrono::duration<double>(pytVector_[counts_pre].time)));
                timer_->reset();
                RCLCPP_INFO(this->get_logger(), "Timer started.");
            }

            goal_.header.stamp = this->now();
            goal_.pose.position.x = pytVector_[counts_].x;
            goal_.pose.position.y = pytVector_[counts_].y;
            goal_.pose.position.z = pytVector_[counts_].z;
            point_pub_->publish(goal_);
            if (fligt_type_ == FLIGT_TYPE::PP_YAW_TIME) {
                RCLCPP_INFO(this->get_logger(), "Publish the next pyt: [x:%f, y:%f, z:%f, yaw:%f, time:%f]",
                    goal_.pose.position.x, goal_.pose.position.y, goal_.pose.position.z,
                    cmd_yaw_.yaw, pytVector_[counts_].time);
            } else if (fligt_type_ == FLIGT_TYPE::PP_TIME) {
                RCLCPP_INFO(this->get_logger(), "Publish the next pyt: [x:%f, y:%f, z:%f, time:%f]",
                    goal_.pose.position.x, goal_.pose.position.y, goal_.pose.position.z,
                    pytVector_[counts_].time);
            } else if (fligt_type_ == FLIGT_TYPE::PP_YAW) {
                RCLCPP_INFO(this->get_logger(), "Publish the next pyt: [x:%f, y:%f, z:%f, yaw:%f]",
                    goal_.pose.position.x, goal_.pose.position.y, goal_.pose.position.z,
                    cmd_yaw_.yaw);
            } else {
                RCLCPP_INFO(this->get_logger(), "Publish the next pyt: [x:%f, y:%f, z:%f]",
                    goal_.pose.position.x, goal_.pose.position.y, goal_.pose.position.z);
            }
            counts_++;
        }

        if (distance_ > next_distance_ && counts_pre < (int)pytVector_.size()) {
            if (fligt_type_ == FLIGT_TYPE::PP_YAW || fligt_type_ == FLIGT_TYPE::PP_YAW_TIME) {
                cmd_yaw_.yaw = pytVector_[counts_pre].yaw;
                yaw_pub_->publish(cmd_yaw_);
            }
        }
    }

    void startplan_cb(const geometry_msgs::msg::PoseStamped::SharedPtr /*msg*/)
    {
        if (start_pytVector_.empty()) {
            RCLCPP_ERROR(this->get_logger(), "No pyt loaded!");
            return;
        }
        pytVector_.assign(start_pytVector_.begin(), start_pytVector_.end());
        counts_ = 0;
        trigger_ = true;
        RCLCPP_INFO(this->get_logger(), "Get start trigger.");
    }

    void backplan_cb(const geometry_msgs::msg::PoseStamped::SharedPtr /*msg*/)
    {
        if (back_pytVector_.empty()) {
            RCLCPP_ERROR(this->get_logger(), "No pyt loaded!");
            return;
        }
        pytVector_.clear();
        pytVector_.assign(back_pytVector_.begin(), back_pytVector_.end());
        counts_ = 0;
        fligt_type_ = FLIGT_TYPE::PP;
        trigger_ = true;
        RCLCPP_INFO(this->get_logger(), "Get back trigger.");
    }
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MultipointPlanNode>());
    rclcpp::shutdown();
    return 0;
}
