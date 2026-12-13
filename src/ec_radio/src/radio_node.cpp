#include <rclcpp/rclcpp.hpp>
#include <serial_driver/serial_driver.hpp>
#include <ec_radio/msg/radio.hpp>

#include <algorithm>
#include <array>
#include <stdexcept>

using namespace std::chrono_literals;

class RadioBridgeNode : public rclcpp::Node {
public:
  RadioBridgeNode()
  : Node("radio_node"),
    owned_ctx_{new IoContext(2)},
    serial_driver_{new drivers::serial_driver::SerialDriver(*owned_ctx_)}
  {
    const auto port = this->declare_parameter<std::string>(
      "serial_port", "/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0");
    if (port.empty()) {
      throw std::invalid_argument("Specify the iBUS serial device with --ros-args -p serial_port:=<path>");
    }
    this->declare_parameter<int>("baud_rate", 115200);

    pub_ = this->create_publisher<ec_radio::msg::Radio>("radio", 10);

    reconnect_timer_ = this->create_wall_timer(1s, [this]() {
          if (!serial_driver_->port()->is_open()) {
            try {
              serial_driver_->port()->open();
              RCLCPP_INFO(this->get_logger(), "Reconnected");
              start_receive();
            } catch (const std::exception & e) {
              RCLCPP_WARN(this->get_logger(), "Reconnect failed: %s", e.what());
            }
          }
    });

    open_port(port);
  }

private:
  void open_port(const std::string & port)
  {
    int baud = this->get_parameter("baud_rate").as_int();

    drivers::serial_driver::SerialPortConfig config(baud,
      drivers::serial_driver::FlowControl::NONE,
      drivers::serial_driver::Parity::NONE,
      drivers::serial_driver::StopBits::ONE);

    try {
      serial_driver_->init_port(port, config);
      serial_driver_->port()->open();
      RCLCPP_INFO(this->get_logger(), "Opened %s @ %d baud", port.c_str(), baud);
      start_receive();
    } catch (const std::exception & e) {
      RCLCPP_ERROR(this->get_logger(), "Open failed: %s", e.what());
    }
  }

  void start_receive()
  {
    try {
      serial_driver_->port()->async_receive(
        std::bind(&RadioBridgeNode::on_receive, this, std::placeholders::_1,
        std::placeholders::_2));
    } catch (...) {
      try {serial_driver_->port()->close();} catch (...) {}
    }
  }

  void on_receive(const std::vector<uint8_t> & data, const size_t & len)
  {
    rx_buf_.insert(rx_buf_.end(), data.begin(), data.begin() + len);

    constexpr size_t kFrameSize = 32;
    size_t consumed = 0;
    while (rx_buf_.size() - consumed >= kFrameSize) {
      const auto * frame = rx_buf_.data() + consumed;
      if (frame[0] != 0x20 || frame[1] != 0x40) {
        ++consumed;
        continue;
      }
      consumed += kFrameSize;

      std::array<uint16_t, 7> ch;
      for (size_t i = 0; i < ch.size(); ++i) {
        const uint16_t value = ((frame[3 + 2 * i] & 0x0F) << 8) | frame[2 + 2 * i];
        ch[i] = std::clamp<uint16_t>(value, 1000, 2000);
      }

      // ±10% 死区（信号范围1000-2000，10% = ±50，即1450-1550归零）
      auto dz = [](uint16_t v) {return (v >= 1450 && v <= 1550) ? 1500 : v;};
      ch[0] = dz(ch[0]);
      ch[2] = dz(ch[2]);
      ch[3] = dz(ch[3]);

      auto msg = ec_radio::msg::Radio();
      msg.vx = (ch[2] - 1500) / 500.0f;
      msg.vy = -(ch[3] - 1500) / 500.0f;
      msg.wz = -(ch[0] - 1500) / 500.0f;

      // CH4–CH6 分别选择站姿、行走和动作播放。
      msg.mode = 1;
      for (size_t i = 4; i < ch.size(); ++i) {
        if (ch[i] > 1500) {
          msg.mode = i - 2;
          break;
        }
      }

      pub_->publish(msg);
      RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                           "vx=%.2f vy=%.2f wz=%.2f mode=%d",
                           msg.vx, msg.vy, msg.wz, msg.mode);
    }

    rx_buf_.erase(rx_buf_.begin(), rx_buf_.begin() + consumed);
    start_receive();
  }

  std::unique_ptr<IoContext> owned_ctx_;
  std::unique_ptr<drivers::serial_driver::SerialDriver> serial_driver_;
  rclcpp::Publisher<ec_radio::msg::Radio>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr reconnect_timer_;
  std::vector<uint8_t> rx_buf_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  int exit_code = 0;
  try {
    rclcpp::spin(std::make_shared<RadioBridgeNode>());
  } catch (const std::invalid_argument & error) {
    RCLCPP_ERROR(rclcpp::get_logger("radio_node"), "%s", error.what());
    exit_code = 1;
  }
  rclcpp::shutdown();
  return exit_code;
}
