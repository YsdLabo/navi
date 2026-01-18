#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

class WaypointFollowerNode : public rclcpp::Node
{
public:
    WaypointFollowerNode() : Node("waypoint_follower_node")
    {
        load_parameter();
    
        // パブリッシャーの設定
        pub_start_ = this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
            "/initialpose", 
            rclcpp::QoS(1).transient_local()
        );

        while (this->count_subscribers("/initialpose") < 1) {
//            if (!rclcpp::ok()) { // Ctrl+Cなどで終了された場合のチェック
//                return ;
//            }
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            RCLCPP_INFO(this->get_logger(), "Wait for...: %d", (int)this->count_subscribers("/initialpose"));
        }

        pub_next_goal_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
            "/goal_pose",
            rclcpp::QoS(1).reliable()
        );

        // タイマーの設定
        timer_ = this->create_wall_timer(
            std::chrono::seconds(1),
            std::bind(&WaypointFollowerNode::callback_timer, this)
        );
        
        // Tf_Listenerの設定
        tf_buffer = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        tf_listener = std::make_shared<tf2_ros::TransformListener>(*tf_buffer);
        
        publish_start( );
    }

private:
    rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr  pub_start_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr  pub_next_goal_;
    rclcpp::TimerBase::SharedPtr  timer_;
    std::unique_ptr<tf2_ros::Buffer>  tf_buffer;
    std::shared_ptr<tf2_ros::TransformListener>  tf_listener;

    // Waypoint構造体
    struct Waypoint
    {
        double x;
        double y;
        double th;
        double radius;
    };
    std::vector<Waypoint>  waypoint_;
    int next_wp_;

    void callback_timer()
    {
        // tfの読み込み
        geometry_msgs::msg::TransformStamped tf;
        
        if(tf_buffer->canTransform("map", "base_footprint", tf2::TimePointZero, tf2::durationFromSec(1.0))) 
        {
            try {
                tf = tf_buffer->lookupTransform("map", "base_footprint", tf2::TimePointZero);
            }
            catch (const tf2::TransformException& ex) {
                RCLCPP_WARN(this->get_logger(), "%s", ex.what());
                return;
            }
        
            // 接近距離の計算        
            double x_now = tf.transform.translation.x;
            double y_now = tf.transform.translation.y;
            double dx = x_now - waypoint_[next_wp_].x;
            double dy = y_now - waypoint_[next_wp_].y;
            double dist = std::sqrt(dx*dx+dy*dy);
        
            // ウェイポイント到達判定
            if(dist < waypoint_[next_wp_].radius)
            {
                // ウェイポイントの切り替え
                next_wp_ ++;
                if(next_wp_ == (int)waypoint_.size()) next_wp_ = (int)waypoint_.size() - 1;
                RCLCPP_INFO(this->get_logger(), "Change waypoint: %d", next_wp_);
            }
        
            publish_next_goal();
            RCLCPP_INFO(this->get_logger(), "[%.2lf : %.2lf] dist=%.2lf", x_now, y_now, dist);
        }
    }

    void load_parameter()
    {
        for(int n = 0; ; n++)
        {
            std::string key = "wp" + std::to_string(n);
            this->declare_parameter(key, std::vector<double>{});
            std::vector<double> w;
            this->get_parameter(key, w);
            if(w.empty()) break;
            waypoint_.push_back(Waypoint({w[0], w[1], w[2], w[3]}));
            RCLCPP_INFO(rclcpp::get_logger(key), 
                "x=%.2lf y=%.2lf th=%.2lf radius=%.2lf", 
                waypoint_[n].x, waypoint_[n].y, waypoint_[n].th, waypoint_[n].radius);
        }
    }

    void  publish_start( )
    {
        next_wp_ = 0;
        
        geometry_msgs::msg::PoseWithCovarianceStamped  init_pose;
        init_pose.header.stamp = this->get_clock( )->now( );
        init_pose.header.frame_id = "map";
        init_pose.pose.pose.position.x = waypoint_[next_wp_].x;
        init_pose.pose.pose.position.y = waypoint_[next_wp_].y;
        init_pose.pose.pose.position.z = 0.0;
        tf2::Quaternion q;
        q.setRPY(0.0, 0.0, waypoint_[next_wp_].th * M_PI / 180.0);
        q.normalize();
        init_pose.pose.pose.orientation = tf2::toMsg(q);
        
        std::fill(init_pose.pose.covariance.begin(), init_pose.pose.covariance.end(), 0.);
        init_pose.pose.covariance[0] = 0.25;
        init_pose.pose.covariance[7] = 0.25;
        init_pose.pose.covariance[35] = 0.0685;
        
        pub_start_->publish( init_pose );
        RCLCPP_INFO(rclcpp::get_logger("pub_start"), 
            "%.2lf : %.2lf : %.2lf", 
            waypoint_[next_wp_].x, waypoint_[next_wp_].y, waypoint_[next_wp_].th);
    }

    void  publish_next_goal( )
    {
        geometry_msgs::msg::PoseStamped  next_point;
        next_point.header.stamp = this->get_clock( )->now( );
        next_point.header.frame_id = "map";
        next_point.pose.position.x = waypoint_[next_wp_].x;
        next_point.pose.position.y = waypoint_[next_wp_].y;
        next_point.pose.position.z = 0.0;
        tf2::Quaternion q;
        q.setRPY(0.0, 0.0, waypoint_[next_wp_].th * M_PI / 180.0);
        q.normalize();
        next_point.pose.orientation = tf2::toMsg(q);
        
        pub_next_goal_->publish( next_point );
        RCLCPP_INFO(rclcpp::get_logger("pub_goal"), 
            "%.2lf : %.2lf : %.2lf", 
            waypoint_[next_wp_].x, waypoint_[next_wp_].y, waypoint_[next_wp_].th);
    }
    
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<WaypointFollowerNode>());
    rclcpp::shutdown();
    return 0;
}

