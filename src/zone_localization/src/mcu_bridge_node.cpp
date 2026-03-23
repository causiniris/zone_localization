#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <errno.h>

namespace
{
constexpr uint8_t SOF1 = 0xAA;
constexpr uint8_t SOF2 = 0x55;

// 帧定义：
// [AA][55][LEN][SEQ][ZONE][SIG][FLAGS][RSV][CRC_H][CRC_L]
// LEN=4 表示 payload 长度: [SEQ ZONE SIG FLAGS]
constexpr uint8_t PAYLOAD_LEN = 4;

uint16_t crc16_ccitt(const uint8_t *data, size_t length)
{
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < length; ++i) {
    crc ^= static_cast<uint16_t>(data[i]) << 8;
    for (int j = 0; j < 8; ++j) {
      if (crc & 0x8000) crc = (crc << 1) ^ 0x1021;
      else crc <<= 1;
    }
  }
  return crc;
}

uint8_t zoneToCode(const std::string &z)
{
  if (z == "ZONE_MAIN_A" || z == "ZONE_A") return 0x01;
  if (z == "ZONE_BUFFER") return 0x02;
  if (z == "ZONE_MAIN_B" || z == "ZONE_B") return 0x03;
  return 0x00; // UNKNOWN
}

uint8_t signalToCode(const std::string &s)
{
  if (s == "PICK") return 0x11;
  if (s == "PLACE") return 0x12;
  if (s == "START") return 0x13;
  if (s == "STOP") return 0x14;
  return 0x00;
}
} // namespace

class McuBridgeNode : public rclcpp::Node
{
public:
  McuBridgeNode()
  : Node("mcu_bridge_node"), seq_(0), fd_(-1)
  {
    serial_port_ = declare_parameter<std::string>("serial_port", "/dev/ttyUSB0");
    baudrate_ = declare_parameter<int>("baudrate", 115200);
    send_period_ms_ = declare_parameter<int>("send_period_ms", 20);
    log_tx_ = declare_parameter<bool>("log_tx", true);
    log_rx_ = declare_parameter<bool>("log_rx", false);
    reconnect_period_ms_ = declare_parameter<int>("reconnect_period_ms", 1000);

    zone_topic_ = declare_parameter<std::string>("zone_topic", "/current_zone");
    task_topic_ = declare_parameter<std::string>("task_topic", "/task_signal");

    current_zone_ = "UNKNOWN";
    current_signal_ = "";

    zone_sub_ = create_subscription<std_msgs::msg::String>(
      zone_topic_, 10, std::bind(&McuBridgeNode::onZone, this, std::placeholders::_1));

    task_sub_ = create_subscription<std_msgs::msg::String>(
      task_topic_, 10, std::bind(&McuBridgeNode::onTask, this, std::placeholders::_1));

    const auto period = std::chrono::milliseconds(std::max(5, send_period_ms_));
    timer_ = create_wall_timer(period, std::bind(&McuBridgeNode::onTimer, this));

    running_.store(true);
    reader_thread_ = std::thread(&McuBridgeNode::readLoop, this);

    RCLCPP_INFO(get_logger(), "mcu_bridge_node started, port=%s baud=%d",
                serial_port_.c_str(), baudrate_);
  }

  ~McuBridgeNode() override
  {
    running_.store(false);
    if (reader_thread_.joinable()) reader_thread_.join();
    closePort();
  }

private:
  bool openPort()
  {
    closePort();

    fd_ = ::open(serial_port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0) {
      RCLCPP_ERROR(get_logger(), "open(%s) failed: %s", serial_port_.c_str(), strerror(errno));
      return false;
    }

    termios tty{};
    if (tcgetattr(fd_, &tty) != 0) {
      RCLCPP_ERROR(get_logger(), "tcgetattr failed: %s", strerror(errno));
      closePort();
      return false;
    }

    cfmakeraw(&tty);

    speed_t spd = B115200;
    if (baudrate_ == 9600) spd = B9600;
    else if (baudrate_ == 57600) spd = B57600;
    else if (baudrate_ == 115200) spd = B115200;

    cfsetispeed(&tty, spd);
    cfsetospeed(&tty, spd);

    tty.c_cflag |= (CLOCAL | CREAD);
    tty.c_cflag &= ~PARENB;
    tty.c_cflag &= ~CSTOPB;
    tty.c_cflag &= ~CSIZE;
    tty.c_cflag |= CS8;
    tty.c_cc[VMIN] = 0;
    tty.c_cc[VTIME] = 0;

    if (tcsetattr(fd_, TCSANOW, &tty) != 0) {
      RCLCPP_ERROR(get_logger(), "tcsetattr failed: %s", strerror(errno));
      closePort();
      return false;
    }

    RCLCPP_INFO(get_logger(), "Serial opened: %s (%d 8N1)", serial_port_.c_str(), baudrate_);
    return true;
  }

  void closePort()
  {
    if (fd_ >= 0) {
      ::close(fd_);
      fd_ = -1;
    }
  }

  void onZone(const std_msgs::msg::String::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lk(data_mtx_);
    current_zone_ = msg->data;
  }

  void onTask(const std_msgs::msg::String::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lk(data_mtx_);
    current_signal_ = msg->data;
  }

  std::vector<uint8_t> buildFrame()
  {
    std::string zone, sig;
    {
      std::lock_guard<std::mutex> lk(data_mtx_);
      zone = current_zone_;
      sig = current_signal_;
    }

    const uint8_t zone_code = zoneToCode(zone);
    const uint8_t sig_code = signalToCode(sig);
    const uint8_t flags = 0x01; // bit0: valid heartbeat/data

    std::vector<uint8_t> frame;
    frame.reserve(10);
    frame.push_back(SOF1);
    frame.push_back(SOF2);
    frame.push_back(PAYLOAD_LEN);
    frame.push_back(seq_++);
    frame.push_back(zone_code);
    frame.push_back(sig_code);
    frame.push_back(flags);
    frame.push_back(0x00); // reserved

    // CRC over [LEN..RSV]
    const uint16_t crc = crc16_ccitt(frame.data() + 2, 6);
    frame.push_back(static_cast<uint8_t>((crc >> 8) & 0xFF));
    frame.push_back(static_cast<uint8_t>(crc & 0xFF));
    return frame;
  }

  void onTimer()
  {
    if (fd_ < 0) {
      if ((this->now() - last_reconnect_try_).nanoseconds() / 1000000 >= reconnect_period_ms_) {
        last_reconnect_try_ = this->now();
        openPort();
      }
      return;
    }

    const auto frame = buildFrame();
    const auto n = ::write(fd_, frame.data(), frame.size());
    if (n < 0) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000,
                            "serial write failed: %s", strerror(errno));
      closePort();
      return;
    }

    if (log_tx_) {
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "TX seq=%u zone=%s sig=%s bytes=%ld",
        static_cast<unsigned>(frame[3]),
        current_zone_.c_str(), current_signal_.c_str(),
        static_cast<long>(n));
    }
  }

  void readLoop()
  {
    std::array<uint8_t, 256> buf{};
    while (running_.load()) {
      if (fd_ < 0) {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        continue;
      }

      const int n = ::read(fd_, buf.data(), buf.size());
      if (n > 0) {
        if (log_rx_) {
          std::string hex;
          hex.reserve(n * 3);
          char tmp[8];
          for (int i = 0; i < n; ++i) {
            std::snprintf(tmp, sizeof(tmp), "%02X ", buf[i]);
            hex += tmp;
          }
          RCLCPP_INFO(get_logger(), "RX(%d): %s", n, hex.c_str());
        }
      } else if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
        RCLCPP_ERROR(get_logger(), "serial read failed: %s", strerror(errno));
        closePort();
      }

      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
  }

private:
  // params
  std::string serial_port_;
  int baudrate_;
  int send_period_ms_;
  bool log_tx_;
  bool log_rx_;
  int reconnect_period_ms_;
  std::string zone_topic_;
  std::string task_topic_;

  // ros
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr zone_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr task_sub_;
  rclcpp::TimerBase::SharedPtr timer_;

  // serial
  int fd_;
  std::atomic<bool> running_;
  std::thread reader_thread_;
  uint8_t seq_;
  rclcpp::Time last_reconnect_try_{0, 0, RCL_ROS_TIME};

  // shared data
  std::mutex data_mtx_;
  std::string current_zone_;
  std::string current_signal_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<McuBridgeNode>());
  rclcpp::shutdown();
  return 0;
}