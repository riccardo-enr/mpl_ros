#ifndef BAG_WRITTER_HPP
#define BAG_WRITTER_HPP

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>
#include <rosbag2_cpp/writer.hpp>

#include <string>
#include <vector>

template <typename T>
void write_bag(const std::string &file_name, const std::string &topic_name,
               const std::string &type_name, const std::vector<T> &msgs) {
  rosbag2_cpp::Writer writer;
  writer.open(file_name);

  rosbag2_storage::TopicMetadata topic_meta;
  topic_meta.name = topic_name;
  topic_meta.type = type_name;
  topic_meta.serialization_format = "cdr";
  writer.create_topic(topic_meta);

  rclcpp::Serialization<T> serializer;
  for (const auto &msg : msgs) {
    rclcpp::SerializedMessage serialized_msg;
    serializer.serialize_message(&msg, &serialized_msg);

    auto bag_msg = std::make_shared<rosbag2_storage::SerializedBagMessage>();
    bag_msg->topic_name = topic_name;
    bag_msg->serialized_data =
        std::make_shared<rcutils_uint8_array_t>(serialized_msg.release_rcl_serialized_message());
    bag_msg->recv_timestamp =
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::system_clock::now().time_since_epoch())
            .count();
    writer.write(bag_msg);
  }
  RCLCPP_INFO(rclcpp::get_logger("bag_writer"), "Wrote %zu messages as %s in %s",
              msgs.size(), topic_name.c_str(), file_name.c_str());
}

#endif
