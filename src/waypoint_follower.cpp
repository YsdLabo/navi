#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>    // Buffer, TransformListener, canTransform, lookupTransform
#include <tf2_ros/transform_listener.h>    // TransformListener
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/utils.h>  // getYaw
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav2_msgs/msg/costmap.hpp>

// 状態名を管理する列挙クラス
enum  class  STATE  { Stop,  WaitForTf,  WaitForStart,  Running };

// ウェイポイントフォロワ・クラス
class  WaypointFollowerNode  :  public  rclcpp::Node
{
public:
    // コンストラクタ
    WaypointFollowerNode( ) : Node( "waypoint_follower_node" ),
        tf_buffer_( this->get_clock( ) ), tf_listener_( tf_buffer_ )
    {
        load_parameter( );

        if( waypoints_.empty( ) ) {
            RCLCPP_WARN( this->get_logger( ), "No waypoints loaded (wp0 is missing or invalid)." );
            state_ = STATE::Stop;
            return;
        }

        // パブリッシャーの設定
        pub_start_ = this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
            "/initialpose", rclcpp::QoS( 1 ).transient_local( )
        );

        pub_next_goal_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
            "/goal_pose", rclcpp::QoS( 1 ).reliable( )
        );

        sub_global_costmap_ = this->create_subscription<nav2_msgs::msg::Costmap> (
            "/global_costmap/costmap_raw", rclcpp::Qos(10),
            [this] ( nav2_msgs::msg::Costmap::SharedPtr ) {
                global_costmap_received_ = true;
            }
        );

        sub_local_costmap_ = this->create_subscription<nav2_msgs::msg::Costmap> (
            "/local_costmap/costmap_raw", rclcpp::Qos(10),
            [this] ( nav2_msgs::msg::Costmap::SharedPtr ) {
                local_costmap_received_ = true;
            }
        );

        // タイマーの設定
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds( 100 ),
            std::bind( &WaypointFollowerNode::callback_timer, this )
        );
    }

private:
    rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr  pub_start_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr  pub_next_goal_;
    rclcpp::Subscription<nav2_msgs::msg::Costmap>::SharedPtr  sub_global_costmap_;
    rclcpp::Subscription<nav2_msgs::msg::Costmap>::SharedPtr  sub_local_costmap_;
    rclcpp::TimerBase::SharedPtr  timer_;
    tf2_ros::Buffer  tf_buffer_;
    tf2_ros::TransformListener  tf_listener_;

    // Waypoint構造体
    struct  Waypoint
    {
        double  x;
        double  y;
        double  yaw;
        double  radius;
    };
    std::vector<Waypoint>  waypoints_;

    int  current_waypoint_index_ = 0;   // 現在のウェイポイントを示す変数

    STATE  state_ = STATE::WaitForTf;
    bool  global_costmap_received_ = false;
    bool  local_costmap_received_ = false;
    bool  first_time_ = false;
    rclcpp::Time  start_time_;

    // タイマーコールバック
    void  callback_timer( )
    {
        // STATE::Stop
        if( state_ == STATE::Stop ) {
            RCLCPP_INFO_THROTTLE(
                this->get_logger( ), *this->get_clock( ), 5000, "STATE::STOP" );
            return;
        }
        // STATE::WaitForTf
        if( state_ == STATE::WaitForTf ) {
            bool  can_lookup = tf_buffer_.canTranform( "map", "base_footprint", 
                tf2::TimePointZero, tf2::durationFromSec(0.1) );    // TFの配信を確認
            if( can_lookup ) {
                RCLCPP_INFO( this->get_logger( ), "TF  received" );
                state_ = STATE::WaitForStart;
                start_time_ = this->now( );
            }
            else {
                publish_start( );    // initialposeの配信
            }
            return;
        }
        // STATE::WaitForStart
        if( state_ == STATE::WaitForStart ) {
            bool  time_chk = ( this->now( ) – start_time_ ).seconds( ) > 5.0;
            if( global_costmap_received_ && local_costmap_received_ && time_chk ) {
                RCLCPP_INFO( this->get_logger( ), "START" );
                state_ = STATE::Running;
                first_time_ = false;
            }
            return;
        }

        // STATE::Running
        // [Entry] Running状態に入ったとき，目標地点を配信する
        if( first_time_ ) {
            RCLCPP_INFO(
                this->get_logger( ), "Go to the next waypoint %d", current_waypoint_index_ );
            publish_next_goal( );    // 目標地点の設定
            first_time_ = false;
        }

        // 現在の位置・姿勢をTFから取得
        double  current_x, current_y, current_yaw;
        if( ! get_robot_pose( current_x, current_y, current_yaw ) )  return;

        // 接近距離の計算
        const  auto  &  wp = waypoints_[current_waypoint_index_];
        const  double  dx = current_x - wp.x;
        const  double  dy = current_y - wp.y;
        const  double  dist = std::hypot( dx, dy );

        RCLCPP_INFO_THROTTLE( this->get_logger( ), *this->get_clock( ), 5000,
            "[%.2lf : %.2lf] dist=%.2lf", current_x, current_y, dist );

        // ウェイポイント到達判定
        if( dist < wp.radius )
        {
            // ウェイポイントの更新
            if( current_waypoint_index_ + 1 < (int)waypoints_.size( ) ) {
                RCLCPP_INFO( this->get_logger( ), "Reached the waypoint %d", current_waypoint_index_ );
                current_waypoint_index_ ++;
                state_ = STATE::Running;
                first_time_ = true;
            }
            else {
                RCLCPP_INFO( this->get_logger( ), "Reached the final waypoint" );
                state_ = STATE::Stop;
            }
        }
    }

    // パラメータを読み込むメソッド
    void  load_parameter( )
    {
        for( int  n = 0;  ; n++ )
        {
            std::string  key = "wp" + std::to_string( n );
            this->declare_parameter( key, std::vector<double>{ } );
            std::vector<double>  w;
            this->get_parameter( key, w );
            if(w.empty()) break;
            if( w.size( ) < 4 ) break;
            waypoints_.push_back( Waypoint( {w[0], w[1], w[2], w[3]} ) );
            RCLCPP_INFO( this->get_logger( ), 
                "WP%d :  x=%.2lf  y=%.2lf  yaw=%.2lf  radius=%.2lf", n, w[0], w[1], w[2], w[3] );
        }
    }

    // スタート位置を配信するメソッド
    void  publish_start( )
    {
        current_waypoint_index_ = 0;
        const  auto  &  wp = waypoints_[current_waypoint_index_];
        
        geometry_msgs::msg::PoseWithCovarianceStamped  init_pose;
        init_pose.header.stamp = this->now( );
        init_pose.header.frame_id = "map";
        init_pose.pose.pose.position.x = wp.x;
        init_pose.pose.pose.position.y = wp.y;
        init_pose.pose.pose.position.z = 0.0;
        init_pose.pose.pose.orientation.x = 0.0;
        init_pose.pose.pose.orientation.y = 0.0;
        init_pose.pose.pose.orientation.z = std::sin( wp.yaw * 0.5 );
        init_pose.pose.pose.orientation.w = std::cos( wp.yaw * 0.5 );
        
        std::fill( init_pose.pose.covariance.begin( ), init_pose.pose.covariance.end( ), 0.0 );
        init_pose.pose.covariance[0] = 0.25;
        init_pose.pose.covariance[7] = 0.25;
        init_pose.pose.covariance[35] = 0.0685;
        
        pub_start_->publish( init_pose );
    }

    // 次のゴール（ウェイポイント）を配信するメソッド
    void  publish_next_goal( )
    {
        const  auto  &  wp = waypoints_[current_waypoint_index_];

        geometry_msgs::msg::PoseStamped  next_point;
        next_point.header.stamp = this->now( );
        next_point.header.frame_id = "map";
        next_point.pose.position.x = wp.x;
        next_point.pose.position.y = wp.y;
        next_point.pose.position.z = 0.0;
        next_point.pose.orientation.x = 0.0;
        next_point.pose.orientation.y = 0.0;
        next_point.pose.orientation.z = std::sin( wp.yaw * 0.5 );
        next_point.pose.orientation.w = std::cos( wp.yaw * 0.5 );
        
        pub_next_goal_->publish( next_point );
        RCLCPP_INFO( this->get_logger( ), "%.2lf : %.2lf : %.2lf", wp.x, wp.y, wp.yaw );
    }

    // ロボットの位置・姿勢を取得するメソッド
    bool  get_robot_pose( double  &  x, double  &  y, double  &  yaw,
            const  std::string  &  target_frame = "map",
            const  std::string  &  source_frame = "base_footprint" )
    {
        geometry_msgs::msg::TransformStamped  tf_msg;
        try {
            tf_msg = tf_buffer_.lookupTransform( target_frame, source_frame, tf2::TimePointZero );
        }  catch( const  tf2::TransformException  &  ex )  {
            RCLCPP_WARN_THROTTLE( this->get_logger( ), *this->get_clock( ), 2000,
                "Failed  to  look  up  transform  (%s  ->  %s)  :  %s",
                target_frame.c_str( ), source_frame.c_str( ), ex.what( ) );
            return  false;
        }
        x = tf_msg.transform.translation.x;
        y = tf_msg.transform.translation.y;
        yaw = tf2::getYaw( tf_msg.transform.rotation );
        return  true;
    }
};

int  main( int  argc,  char**  argv )
{
    rclcpp::init( argc, argv );
    rclcpp::spin( std::make_shared<WaypointFollowerNode>( ) );
    rclcpp::shutdown( );
    return  0;
}
