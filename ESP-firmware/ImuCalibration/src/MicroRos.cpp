#include "MicroRos.hpp"
#include "RobotConfig.hpp"
#include "WheelControl.hpp"
#include "RosOdometry.hpp"
#include "AgentDiscovery.hpp"
#include "Gyro.hpp"
#include <Arduino.h>
#include <micro_ros_platformio.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>
#include <geometry_msgs/msg/twist.h>
#include <std_msgs/msg/float64_multi_array.h>
#include <rmw/qos_profiles.h>
#include <freertos/queue.h>
#include <esp_timer.h>
#include <esp_random.h>
#if __has_include("WifiSecrets.hpp")
#include "WifiSecrets.hpp"
#else
#error "Copy include/WifiSecrets.example.hpp to include/WifiSecrets.hpp and configure Wi-Fi / Agent."
#endif

// 运动指令和校准采样都通过 Wi-Fi；串口用于日志。
namespace {
rclc_support_t support{};
rcl_allocator_t allocator{};
rcl_node_t node{};
rcl_subscription_t command_sub{};
rcl_publisher_t odom_pub{};
rcl_publisher_t gyro_pub{};
rcl_timer_t odom_timer{};
rclc_executor_t executor{};
geometry_msgs__msg__Twist command{};
RosOdometry::Message odometry;
bool support_ready = false, node_ready = false;
bool subscription_ready = false, executor_ready = false;
bool publisher_ready = false, timer_ready = false;
bool gyro_publisher_ready = false;
constexpr size_t gyro_rows_per_batch = 10;
constexpr size_t gyro_values_per_row = 7;
QueueHandle_t gyro_queue = nullptr;
double gyro_batch[gyro_rows_per_batch * gyro_values_per_row];
std_msgs__msg__Float64MultiArray gyro_message{};
bool connected = false;
uint32_t last_ping = 0;
unsigned int missed_agent_pings = 0;
uint32_t last_wifi_retry = 0;
uint32_t last_sync_attempt = 0;
bool wifi_connected = false;
bool network_config_valid = false;
micro_ros_agent_locator agent_locator{};
IPAddress fallback_agent;
WiFiUDP discovery_udp;
bool discovery_ready = false, discovered_agent = false;
uint32_t discovery_nonce = 0, last_discovery = 0, discovery_started = 0;

void restart_discovery(uint32_t now) {
  // Only called without an active ROS session; never replace a live Agent.
  agent_locator.address = fallback_agent;
  agent_locator.port = MICRO_ROS_AGENT_PORT;
  discovered_agent = false;
  discovery_nonce = 0;
  discovery_started = now;
  last_discovery = now - Config::agentDiscoveryPeriodMs;
}

void discover_agent(uint32_t now) {
  if (!Config::agentAutoDiscovery) return;
  if (!discovery_ready) discovery_ready = discovery_udp.begin(0);
  if (!discovery_ready) return; // Configured address remains usable.
  if (uint32_t(now - last_discovery) >= Config::agentDiscoveryPeriodMs) {
    last_discovery = now;
    discovery_nonce = esp_random();
    if (!discovery_nonce) discovery_nonce = 1;
    uint8_t request[AgentDiscovery::requestSize];
    AgentDiscovery::request(request, MICRO_ROS_DOMAIN_ID, discovery_nonce);
    if (discovery_udp.beginPacket(IPAddress(255, 255, 255, 255), Config::agentDiscoveryPort)) {
      discovery_udp.write(request, sizeof(request));
      discovery_udp.endPacket();
    }
  }
  // Bound work per loop; duplicate, stale, wrong-domain and off-subnet replies are ignored.
  for (unsigned i = 0; i < 4; ++i) {
    const int size = discovery_udp.parsePacket();
    if (!size) break;
    const IPAddress sender = discovery_udp.remoteIP();
    const uint16_t sender_port = discovery_udp.remotePort();
    uint8_t data[AgentDiscovery::replySize];
    const int received = discovery_udp.read(data, sizeof(data));
    discovery_udp.clear(); // A malformed long datagram must not block later packets.
    uint16_t port = 0;
    if (size != int(sizeof(data)) || received != size ||
        sender_port != Config::agentDiscoveryPort ||
        uint32_t(now - last_discovery) > Config::agentDiscoveryGraceMs ||
        (uint32_t(sender) & uint32_t(WiFi.subnetMask())) !=
        (uint32_t(WiFi.localIP()) & uint32_t(WiFi.subnetMask())) ||
        !AgentDiscovery::reply(data, received, MICRO_ROS_DOMAIN_ID, discovery_nonce, port) ||
        port == Config::agentDiscoveryPort) continue;
    if (!discovered_agent || sender != agent_locator.address || port != agent_locator.port) {
      agent_locator.address = sender;
      agent_locator.port = port;
      discovered_agent = true;
      Serial.printf("Agent discovered at %s:%u\n", sender.toString().c_str(), port);
      last_ping = now - 500;
    }
  }
}

void consume(rcl_ret_t result) {
  if (result != RCL_RET_OK) rcl_reset_error();
}

void sample_gyro(void *) {
  Gyro::begin();
  while (true) {
    Gyro::Sample sample;
    if (Gyro::poll(sample)) {
      // Keep the acquisition task independent of Agent ACKs and clock sync.
      xQueueSend(gyro_queue, &sample, 0);
    }
    delay(1);
  }
}

void publish_gyro() {
  if (!gyro_queue || uxQueueMessagesWaiting(gyro_queue) < gyro_rows_per_batch) return;
  for (size_t i = 0; i < gyro_rows_per_batch; ++i) {
    Gyro::Sample sample;
    xQueueReceive(gyro_queue, &sample, 0);
    double *row = gyro_batch + i * gyro_values_per_row;
    row[0] = sample.timeUs / 1000000.0;
    for (size_t axis = 0; axis < 3; ++axis) {
      row[1 + axis] = sample.counts[axis];
      row[4 + axis] = sample.counts[axis] * sample.radiansPerSecondPerCount;
    }
  }
  // Do not retry after an uncertain ACK. Timestamp gaps expose lost batches.
  consume(rcl_publish(&gyro_pub, &gyro_message, nullptr));
}

void on_command(const void *message) {
  const auto &twist = *static_cast<const geometry_msgs__msg__Twist *>(message);
  // 差速底盘只使用机体系 linear.x 和 angular.z；其余分量忽略。
  // 逆运动学和命令检查统一由 WheelControl 完成，无效命令会停车。
  if (!WheelControl::setBodyVelocity(twist.linear.x, twist.angular.z))
    Serial.println("Rejected cmd_vel: non-finite value or wheel speed exceeds limit");
}

void on_odometry(rcl_timer_t *, int64_t) {
  const auto sample = WheelControl::getStatus();
  if (odometry.update(sample, static_cast<uint64_t>(esp_timer_get_time())))
    consume(rcl_publish(&odom_pub, &odometry.value, nullptr));
}

void synchronize_time() {
  // 初次失败每秒重试；成功后每 30 秒校时，网络等待不进入电机任务。
  const uint32_t period = odometry.hasTimeReference() ? Config::timeSyncPeriodMs : 1000;
  if (uint32_t(millis() - last_sync_attempt) < period) return;
  last_sync_attempt = millis();
  if (rmw_uros_sync_session(250) != RMW_RET_OK || !rmw_uros_epoch_synchronized()) {
    Serial.println("Agent time sync failed; retrying (old reference expires after 120 s)");
    return;
  }
  // 对读 epoch 的调用做本地时间夹取，建立 Agent UTC 与 ESP 单调时钟的映射。
  const int64_t before = esp_timer_get_time();
  const int64_t epoch = rmw_uros_epoch_nanos();
  const int64_t after = esp_timer_get_time();
  if (odometry.synchronize(epoch, static_cast<uint64_t>(before + (after - before) / 2)))
    Serial.println("Agent time synchronized; /odom publishing at 20 Hz");
}

void destroy_entities() {
  WheelControl::stop(); // 先停车，再做可能等待网络的资源释放。
  odometry.resetClock();
  if (support_ready) {
    auto *context = rcl_context_get_rmw_context(&support.context);
    if (context) (void)rmw_uros_set_context_entity_destroy_session_timeout(context, 0);
  }
  if (executor_ready) consume(rclc_executor_fini(&executor));
  if (timer_ready) consume(rcl_timer_fini(&odom_timer));
  if (gyro_publisher_ready) consume(rcl_publisher_fini(&gyro_pub, &node));
  if (publisher_ready) consume(rcl_publisher_fini(&odom_pub, &node));
  if (subscription_ready) consume(rcl_subscription_fini(&command_sub, &node));
  if (node_ready) consume(rcl_node_fini(&node));
  if (support_ready) consume(rclc_support_fini(&support));
  support_ready = node_ready = subscription_ready = executor_ready = false;
  publisher_ready = timer_ready = gyro_publisher_ready = false;
  support = {};
  node = rcl_get_zero_initialized_node();
  command_sub = rcl_get_zero_initialized_subscription();
  odom_pub = rcl_get_zero_initialized_publisher();
  gyro_pub = rcl_get_zero_initialized_publisher();
  odom_timer = rcl_get_zero_initialized_timer();
  executor = rclc_executor_get_zero_initialized_executor();
  rcl_reset_error();
}

bool create_entities() {
  allocator = rcl_get_default_allocator();
  auto options = rcl_get_zero_initialized_init_options();
  if (rcl_init_options_init(&options, allocator) != RCL_RET_OK) return false;
  auto result = rcl_init_options_set_domain_id(&options, MICRO_ROS_DOMAIN_ID);
  if (result == RCL_RET_OK)
    result = rclc_support_init_with_options(&support, 0, nullptr, &options, &allocator);
  consume(rcl_init_options_fini(&options));
  if (result != RCL_RET_OK) return false;
  support_ready = true;

  if (rclc_node_init_default(&node, "fishbot", "", &support) != RCL_RET_OK)
    return false;
  node_ready = true;
  const auto *type = ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist);
  // Best-effort + volatile + depth=1：兼容可靠/尽力发布者，只保留最新命令。
  auto qos = rmw_qos_profile_sensor_data;
  qos.depth = 1;
  if (rclc_subscription_init(&command_sub, &node, type, "/cmd_vel", &qos) != RCL_RET_OK)
    return false;
  subscription_ready = true;
  if (rclc_publisher_init_default(&odom_pub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry), "/odom") != RCL_RET_OK)
    return false;
  publisher_ready = true;
  if (rclc_publisher_init_default(&gyro_pub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float64MultiArray), "/imu/gyro_samples") != RCL_RET_OK)
    return false;
  gyro_publisher_ready = true;
  if (rmw_uros_set_publisher_session_timeout(rcl_publisher_get_rmw_handle(&gyro_pub), 60)
      != RMW_RET_OK) return false;
  // 1024 字节 MTU 容纳一帧 Odometry，减少分片；ACK 等待最多一个发布周期。
  if (rmw_uros_set_publisher_session_timeout(rcl_publisher_get_rmw_handle(&odom_pub),
                                           Config::odomPublishPeriodMs)
      != RMW_RET_OK) return false;
  if (rclc_timer_init_default(&odom_timer, &support,
        RCL_MS_TO_NS(Config::odomPublishPeriodMs), on_odometry) != RCL_RET_OK) return false;
  timer_ready = true;
  executor = rclc_executor_get_zero_initialized_executor();
  if (rclc_executor_init(&executor, &support.context, 2, &allocator) != RCL_RET_OK)
    return false;
  executor_ready = true;
  if (rclc_executor_add_subscription(&executor, &command_sub, &command, on_command,
                                    ON_NEW_DATA) != RCL_RET_OK) return false;
  last_sync_attempt = millis() - 1000;
  if (gyro_queue) xQueueReset(gyro_queue);
  return rclc_executor_add_timer(&executor, &odom_timer) == RCL_RET_OK;
}
}  // namespace

namespace MicroRos {
void begin() {
  gyro_message.data = {gyro_batch, gyro_rows_per_batch * gyro_values_per_row,
                       gyro_rows_per_batch * gyro_values_per_row};
  gyro_queue = xQueueCreate(256, sizeof(Gyro::Sample));
  if (!gyro_queue || xTaskCreatePinnedToCore(sample_gyro, "gyro", 4096, nullptr, 2, nullptr, 1) != pdPASS) {
    Serial.println("Failed to start gyro sampling task");
    if (gyro_queue) vQueueDelete(gyro_queue);
    gyro_queue = nullptr;
  }
  if (!fallback_agent.fromString(MICRO_ROS_AGENT_IP) || !strlen(WIFI_STA_SSID) ||
      MICRO_ROS_AGENT_PORT < 1024 || MICRO_ROS_AGENT_PORT > 65535) {
    Serial.println("Invalid Wi-Fi / Agent configuration; check include/WifiSecrets.hpp");
    return;
  }
  restart_discovery(millis());
  // Register the official packet transport without its blocking Wi-Fi helper.
  // Wi-Fi connection and reconnection are handled by loop(), including startup
  // with the hotspot absent. This locator must outlive every ROS session.
  rmw_uros_set_custom_transport(false, &agent_locator, platformio_transport_open,
                               platformio_transport_close, platformio_transport_write,
                               platformio_transport_read);
  WiFi.persistent(false);
  // Set the DHCP hostname before starting Wi-Fi so the hotspot sees the board name.
  if (!WiFi.setHostname(Config::wifiHostname)) {
    Serial.println("Failed to set Wi-Fi hostname");
    return;
  }
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_STA_SSID, WIFI_STA_PASSWORD);
  last_wifi_retry = millis();
  network_config_valid = true;
  Serial.printf("Connecting Wi-Fi; fallback micro-ROS Agent %s:%u, domain %u\n",
                MICRO_ROS_AGENT_IP, MICRO_ROS_AGENT_PORT, MICRO_ROS_DOMAIN_ID);
  if (Config::agentAutoDiscovery)
    Serial.printf("Agent auto-discovery enabled on UDP %u\n", Config::agentDiscoveryPort);
}

void update() {
  if (!network_config_valid) {
    delay(100);
    return;
  }
  const uint32_t now = millis();
  if (WiFi.status() != WL_CONNECTED) {
    if (connected) {
      destroy_entities();
      connected = false;
    }
    missed_agent_pings = 0;
    if (discovery_ready) { discovery_udp.stop(); discovery_ready = false; }
    if (wifi_connected) Serial.println("Wi-Fi lost; waiting for reconnection");
    wifi_connected = false;
    if (now - last_wifi_retry >= 10000) {
      last_wifi_retry = now;
      WiFi.reconnect();
      Serial.println("Retrying Wi-Fi connection");
    }
    delay(20);
    return;
  }
  if (!wifi_connected) {
    wifi_connected = true;
    restart_discovery(now);
    Serial.printf("Wi-Fi connected; hostname %s, ESP32 IP %s, RSSI %d dBm\n",
                  WiFi.getHostname(), WiFi.localIP().toString().c_str(), WiFi.RSSI());
    last_ping = now - 500;
  }
  if (!connected) {
    discover_agent(now);
    if (Config::agentAutoDiscovery && !discovered_agent &&
        uint32_t(now - discovery_started) < Config::agentDiscoveryGraceMs) {
      delay(5);
      return;
    }
  }
  const uint32_t ping_period = connected ? 1000 : 500;
  if (now - last_ping >= ping_period) {
    last_ping = now;
    // 热点实测偶有 >50 ms 抖动；250 ms + 连续三次失败，避免误拆活跃会话。
    // 即使探测等待，独立控制任务仍按 5 s 命令超时停车。
    const bool available = rmw_uros_ping_agent(250, 1) == RMW_RET_OK;
    if (available) missed_agent_pings = 0;
    else if (connected) ++missed_agent_pings;
    if (connected && missed_agent_pings >= 3) {
      destroy_entities();
      connected = false;
      missed_agent_pings = 0;
      restart_discovery(now);
      Serial.println("Agent lost; restarting discovery and waiting for reconnection");
    } else if (!connected && available) {
      connected = create_entities();
      if (connected) {
        Serial.println("micro-ROS connected: /cmd_vel, /odom, /imu/gyro_samples");
      } else {
        Serial.println("ROS entity creation failed; retrying");
        destroy_entities();
      }
    }
  }
  if (connected) {
    synchronize_time();
    const auto result = rclc_executor_spin_some(&executor, RCL_MS_TO_NS(2));
    if (result != RCL_RET_OK && result != RCL_RET_TIMEOUT) {
      destroy_entities();
      connected = false;
      restart_discovery(now);
      Serial.println("ROS executor error; stopped and waiting for reconnection");
    } else {
      publish_gyro();
    }
  }
  delay(5);
}
} // namespace MicroRos
