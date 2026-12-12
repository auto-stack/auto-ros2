// Independent C++ oracle. One CDR request on stdin, one CDR response on stdout.
#include <cstring>
#include <iostream>
#include <iterator>
#include <string>

#include <example_interfaces/srv/add_two_ints.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <sensor_msgs/msg/imu.hpp>

int main() {
  using Service = example_interfaces::srv::AddTwoInts;
  static_assert(sizeof(Service::Request::a) == 8);
  static_assert(sizeof(Service::Response::sum) == 8);
  static_assert(sizeof(sensor_msgs::msg::Imu::orientation_covariance) == 9 * 8);
  const std::string data(std::istreambuf_iterator<char>(std::cin), {});
  if (data.size() != 20) {
    return 2;
  }
  rclcpp::SerializedMessage input(data.size());
  auto &raw = input.get_rcl_serialized_message();
  std::memcpy(raw.buffer, data.data(), data.size());
  raw.buffer_length = data.size();
  Service::Request request;
  rclcpp::Serialization<Service::Request>().deserialize_message(&input, &request);
  Service::Response response;
  if (__builtin_add_overflow(request.a, request.b, &response.sum)) {
    return 3;
  }
  rclcpp::SerializedMessage output;
  rclcpp::Serialization<Service::Response>().serialize_message(&response, &output);
  const auto &result = output.get_rcl_serialized_message();
  std::cout.write(reinterpret_cast<const char *>(result.buffer), result.buffer_length);
  return std::cout ? 0 : 4;
}
