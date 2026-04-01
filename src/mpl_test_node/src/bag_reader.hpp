#ifndef BAG_READER_HPP
#define BAG_READER_HPP

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <rosbag2_cpp/readers/sequential_reader.hpp>
#include <rosbag2_storage/storage_options.hpp>

#include <string>
#include <vector>

/*
 * Read up to `num` messages of type T from a rosbag2 file.
 * `topic` is the topic name to filter on; `num` == 0 means read all.
 */
template <class T>
std::vector<T> read_bag(const std::string &file_name, const std::string &topic,
                        unsigned int num) {
  rosbag2_cpp::Reader reader;
  reader.open(file_name);

  rclcpp::Serialization<T> serializer;
  std::vector<T> msgs;

  while (reader.has_next()) {
    auto bag_msg = reader.read_next();
    if (bag_msg->topic_name != topic) continue;

    T msg;
    rclcpp::SerializedMessage serialized_msg(*bag_msg->serialized_data);
    serializer.deserialize_message(&serialized_msg, &msg);
    msgs.push_back(msg);

    if (num > 0 && msgs.size() > num) break;
  }

  if (msgs.empty())
    RCLCPP_WARN(rclcpp::get_logger("bag_reader"),
                "Failed to find '%s' in '%s'.", topic.c_str(),
                file_name.c_str());
  else
    RCLCPP_INFO(rclcpp::get_logger("bag_reader"), "Got %zu message(s).",
                msgs.size());
  return msgs;
}

#endif
