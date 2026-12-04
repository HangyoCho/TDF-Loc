#include <glob.h>
#include <chrono>
#include <thread>
#include <iostream>
#include <spdlog/spdlog.h>
#include <boost/format.hpp>
#include <ros/ros.h>
#include <ros/package.h>

#include <rosbag/bag.h>
#include <rosbag/view.h>

#include <sensor_msgs/Imu.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/CompressedImage.h>

#ifdef BUILD_WITH_CV_BRIDGE
#include <cv_bridge/cv_bridge.h>
#endif

#include <tdfloc/util/config.hpp>
#include <tdfloc/util/extension_module_ros.hpp>
#include <tdfloc_ros/tdfloc_ros.hpp>

class SpeedCounter {
public:
  SpeedCounter() : last_sim_time(0.0), last_real_time(std::chrono::high_resolution_clock::now()) {}

  void update(const double& stamp) {
    const auto now = std::chrono::high_resolution_clock::now();
    if (now - last_real_time < std::chrono::seconds(5)) {
      return;
    }

    if (last_sim_time > 0.0) {
      const auto real = now - last_real_time;
      const auto sim = stamp - last_sim_time;
      const double playback_speed = sim / (std::chrono::duration_cast<std::chrono::nanoseconds>(real).count() / 1e9);
      spdlog::info("playback speed: {:.3f}x", playback_speed);
    }

    last_sim_time = stamp;
    last_real_time = now;
  }

private:
  double last_sim_time;
  std::chrono::high_resolution_clock::time_point last_real_time;
};

int main(int argc, char** argv) {
  if (argc < 2) {
    std::cerr << "usage: tdfloc_rosbag input_rosbag_path" << std::endl;
    return 0;
  }

  ros::init(argc, argv, "tdfloc_rosbag");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");

  auto node = std::make_shared<tdfloc::TDFLocROS>(nh, pnh);

  // List topics
  tdfloc::Config config_ros(tdfloc::GlobalConfig::get_config_path("config_ros"));

  const std::string imu_topic = config_ros.param<std::string>("tdfloc_ros", "imu_topic", "/os_cloud_node/imu");
  const std::string points_topic = config_ros.param<std::string>("tdfloc_ros", "points_topic", "/points");
  const std::string image_topic = config_ros.param<std::string>("tdfloc_ros", "image_topic", "/image");
  std::vector<std::string> topics = {imu_topic, points_topic, image_topic};

  spdlog::info("topics:");
  for (const auto& topic : topics) {
    spdlog::info("- {}", topic);
  }

  //
  std::unordered_map<std::string, std::vector<tdfloc::GenericTopicSubscription::Ptr>> subscription_map;
  for (const auto& sub : node->extension_subscriptions()) {
    spdlog::info("- {} (ext)", sub->topic);
    topics.push_back(sub->topic);
    subscription_map[sub->topic].push_back(sub);
  }

  // List input rosbag filenames
  std::vector<std::string> bag_filenames;

  for (int i = 1; i < argc; i++) {
    std::vector<std::string> filenames;
    glob_t globbuf;
    int ret = glob(argv[i], 0, nullptr, &globbuf);
    (void)ret;
    for (size_t j = 0; j < globbuf.gl_pathc; j++) {
      filenames.push_back(globbuf.gl_pathv[j]);
    }
    globfree(&globbuf);

    bag_filenames.insert(bag_filenames.end(), filenames.begin(), filenames.end());
  }
  std::sort(bag_filenames.begin(), bag_filenames.end());

  spdlog::info("bag_filenames:");
  for (const auto& bag_filename : bag_filenames) {
    spdlog::info("- {}", bag_filename);
  }

  // Playback range settings
  double delay = 0.0;
  pnh.param<double>("delay", delay, 0.0);

  double start_offset = 0.0;
  pnh.param<double>("start_offset", start_offset, 0.0);

  double playback_duration = 0.0;
  pnh.param<double>("playback_duration", playback_duration, 0.0);

  double playback_until = 0.0;
  pnh.param<double>("playback_until", playback_until, 0.0);

  // Playback speed settings
  const double playback_speed = config_ros.param<double>("tdfloc_ros", "playback_speed", 100.0);
  std::chrono::high_resolution_clock::time_point real_t0;
  double bag_t0 = 0.0;
  SpeedCounter speed_counter;

  double end_time = std::numeric_limits<double>::max();
  pnh.param<double>("end_time", end_time, std::numeric_limits<double>::max());

  if (delay > 0.0) {
    spdlog::info("delaying {} sec", delay);
    std::this_thread::sleep_for(std::chrono::milliseconds(static_cast<int>(delay * 1000)));
  }

  // Bag read function
  const auto read_bag = [&](const std::string& bag_filename) {
    spdlog::info("opening {}", bag_filename);

    rosbag::Bag bag;
    try {
      bag.open(bag_filename, rosbag::bagmode::Read);
    } catch (const rosbag::BagException& e) {
      spdlog::error("failed to open bag: {}", e.what());
      return false;
    }

    rosbag::View view(bag, rosbag::TopicQuery(topics));

    bool skip_until_offset = (start_offset > 0.0);

    for (const auto& m : view) {
      if (!ros::ok()) {
        bag.close();
        return false;
      }
      ros::spinOnce();

      const double msg_time = m.getTime().toSec();

      if (real_t0.time_since_epoch().count() == 0) {
        real_t0 = std::chrono::high_resolution_clock::now();
      }

      if (bag_t0 == 0.0) {
        bag_t0 = msg_time;
      }

      spdlog::debug("msg_time: {} ({} sec)", msg_time, msg_time - bag_t0);

      if (skip_until_offset) {
        if ((msg_time - bag_t0) < start_offset) {
          spdlog::debug("skipping msg for start_offset {}", start_offset);
          continue;
        }
        skip_until_offset = false;
        bag_t0 = msg_time;
        real_t0 = std::chrono::high_resolution_clock::now();
      }

      if (playback_until > 0.0 && msg_time > playback_until) {
        spdlog::info("reached playback_until ({} < {})", msg_time, playback_until);
        bag.close();
        return false;
      }

      if (playback_duration > 0.0 && (msg_time - bag_t0) > playback_duration) {
        spdlog::info("reached playback_duration ({} > {})", msg_time - bag_t0, playback_duration);
        bag.close();
        return false;
      }

      const double bag_elapsed_sec = msg_time - bag_t0;
      while (playback_speed > 0.0) {
        const double real_elapsed = std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::high_resolution_clock::now() - real_t0).count() / 1e9;
        if (real_elapsed * playback_speed >= bag_elapsed_sec) {
          break;
        }
        spdlog::debug("throttling (real_elapsed={} bag_elapsed={} playback_speed={})", real_elapsed, bag_elapsed_sec, playback_speed);
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }

      const std::string& topic_name = m.getTopic();

      if (topic_name == imu_topic) {
        auto imu_msg = m.instantiate<sensor_msgs::Imu>();
        if (imu_msg) {
          node->imu_callback(imu_msg);
        }
      } else if (topic_name == points_topic) {
        auto points_msg = m.instantiate<sensor_msgs::PointCloud2>();
        if (points_msg) {
          const size_t workload = node->points_callback(points_msg);

          if (points_msg->header.stamp.toSec() > end_time) {
            spdlog::info("end_time reached");
            bag.close();
            return false;
          }

          if (workload > 5) {
            // Odometry estimation is behind
            const size_t sleep_msec = (workload - 4) * 5;
            spdlog::debug("throttling: {} msec (workload={})", sleep_msec, workload);
            std::this_thread::sleep_for(std::chrono::milliseconds(sleep_msec));
          }
        }
      }
#ifdef BUILD_WITH_CV_BRIDGE
      else if (topic_name == image_topic) {
        auto image_msg = m.instantiate<sensor_msgs::Image>();
        if (image_msg) {
          node->image_callback(image_msg);
        } else {
          auto compressed_msg = m.instantiate<sensor_msgs::CompressedImage>();
          if (compressed_msg) {
            auto cv_image = cv_bridge::toCvCopy(*compressed_msg, "bgr8");
            auto decoded_msg = boost::make_shared<sensor_msgs::Image>();
            cv_image->toImageMsg(*decoded_msg);
            node->image_callback(decoded_msg);
          }
        }
      }
#endif

      auto found = subscription_map.find(topic_name);
      if (found != subscription_map.end()) {
        for (const auto& sub : found->second) {
          sub->insert_message_instance(m);
        }
      }

      node->timer_callback(ros::TimerEvent());
      speed_counter.update(msg_time);

      const auto t0 = std::chrono::high_resolution_clock::now();
      while (node->needs_wait()) {
        ros::spinOnce();
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        spdlog::debug("throttling (waiting for odometry estimation)");
        if (std::chrono::high_resolution_clock::now() - t0 > std::chrono::seconds(1)) {
          spdlog::warn("throttling timeout (an extension module may be hanged)");
          break;
        }
      }
    }

    bag.close();
    return true;
  };

  // Read all rosbags
  bool auto_quit = false;
  pnh.param<bool>("auto_quit", auto_quit, false);

  std::string dump_path = "/tmp/dump";
  pnh.param<std::string>("dump_path", dump_path, std::string("/tmp/dump"));

  for (const auto& bag_filename : bag_filenames) {
    if (!read_bag(bag_filename)) {
      auto_quit = true;
      break;
    }
  }

  if (!auto_quit) {
    ros::spin();
  }

  node->wait(auto_quit);
  node->save(dump_path);

  return 0;
}
