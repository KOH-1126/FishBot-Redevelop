#include <Arduino.h>
#include <micro_ros_platformio.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>
#include <std_msgs/msg/int32.h>
#if __has_include("WifiSecrets.hpp")
#include "WifiSecrets.hpp"
#else
#error "Copy include/WifiSecrets.example.hpp to include/WifiSecrets.hpp and configure Wi-Fi / Agent."
#endif

// micro-ROS uses Wi-Fi UDP. UART0 is optional diagnostic output only.
// This experiment does not initialize motor drivers or encoder pins.
namespace {
rclc_support_t support{};
rcl_allocator_t allocator{};
rcl_node_t node{};
rcl_publisher_t heartbeat_pub{}, echo_pub{};
rcl_subscription_t command_sub{};
rcl_timer_t timer{};
rclc_executor_t executor{};
std_msgs__msg__Int32 heartbeat{}, command{};
bool support_ready = false, node_ready = false;
bool heartbeat_ready = false, echo_ready = false;
bool subscription_ready = false, timer_ready = false, executor_ready = false;
bool connected = false;
uint32_t last_ping = 0;
unsigned int missed_agent_pings = 0;
uint32_t last_wifi_retry = 0;
bool wifi_connected = false;
bool network_config_valid = false;
micro_ros_agent_locator agent_locator{};

void consume(rcl_ret_t result) {
  if (result != RCL_RET_OK) rcl_reset_error();
}

void on_command(const void *message) {
  const auto *received = static_cast<const std_msgs__msg__Int32 *>(message);
  consume(rcl_publish(&echo_pub, received, nullptr));
}

void on_timer(rcl_timer_t *, int64_t) {
  consume(rcl_publish(&heartbeat_pub, &heartbeat, nullptr));
  heartbeat.data = heartbeat.data == INT32_MAX ? 0 : heartbeat.data + 1;
}

void destroy_entities() {
  if (support_ready) {
    auto *context = rcl_context_get_rmw_context(&support.context);
    if (context) (void)rmw_uros_set_context_entity_destroy_session_timeout(context, 0);
  }
  if (executor_ready) consume(rclc_executor_fini(&executor));
  if (timer_ready) consume(rcl_timer_fini(&timer));
  if (subscription_ready) consume(rcl_subscription_fini(&command_sub, &node));
  if (echo_ready) consume(rcl_publisher_fini(&echo_pub, &node));
  if (heartbeat_ready) consume(rcl_publisher_fini(&heartbeat_pub, &node));
  if (node_ready) consume(rcl_node_fini(&node));
  if (support_ready) consume(rclc_support_fini(&support));
  support_ready = node_ready = heartbeat_ready = echo_ready = false;
  subscription_ready = timer_ready = executor_ready = false;
  support = {};
  node = rcl_get_zero_initialized_node();
  heartbeat_pub = rcl_get_zero_initialized_publisher();
  echo_pub = rcl_get_zero_initialized_publisher();
  command_sub = rcl_get_zero_initialized_subscription();
  timer = rcl_get_zero_initialized_timer();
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

  if (rclc_node_init_default(&node, "esp32_client", "/microros", &support) != RCL_RET_OK)
    return false;
  node_ready = true;
  const auto *type = ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32);
  if (rclc_publisher_init_best_effort(&heartbeat_pub, &node, type, "heartbeat") != RCL_RET_OK)
    return false;
  heartbeat_ready = true;
  if (rclc_publisher_init_default(&echo_pub, &node, type, "echo") != RCL_RET_OK)
    return false;
  echo_ready = true;
  if (rclc_subscription_init_default(&command_sub, &node, type, "command") != RCL_RET_OK)
    return false;
  subscription_ready = true;
  if (rclc_timer_init_default(&timer, &support, RCL_MS_TO_NS(500), on_timer) != RCL_RET_OK)
    return false;
  timer_ready = true;
  executor = rclc_executor_get_zero_initialized_executor();
  if (rclc_executor_init(&executor, &support.context, 2, &allocator) != RCL_RET_OK)
    return false;
  executor_ready = true;
  if (rclc_executor_add_subscription(&executor, &command_sub, &command, on_command,
                                   ON_NEW_DATA) != RCL_RET_OK) return false;
  return rclc_executor_add_timer(&executor, &timer) == RCL_RET_OK;
}
}  // namespace

void setup() {
  Serial.begin(115200);
  if (!agent_locator.address.fromString(MICRO_ROS_AGENT_IP) || !strlen(WIFI_STA_SSID) ||
      MICRO_ROS_AGENT_PORT < 1024 || MICRO_ROS_AGENT_PORT > 65535) {
    Serial.println("Invalid Wi-Fi / Agent configuration; check include/WifiSecrets.hpp");
    return;
  }
  agent_locator.port = MICRO_ROS_AGENT_PORT;
  // Register the official packet transport without its blocking Wi-Fi helper.
  // Wi-Fi connection and reconnection are handled by loop(), including startup
  // with the hotspot absent. This locator must outlive every ROS session.
  rmw_uros_set_custom_transport(false, &agent_locator, platformio_transport_open,
                               platformio_transport_close, platformio_transport_write,
                               platformio_transport_read);
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_STA_SSID, WIFI_STA_PASSWORD);
  last_wifi_retry = millis();
  network_config_valid = true;
  Serial.printf("Connecting Wi-Fi; micro-ROS Agent %s:%u, domain %u\n",
                MICRO_ROS_AGENT_IP, MICRO_ROS_AGENT_PORT, MICRO_ROS_DOMAIN_ID);
}

void loop() {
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
    Serial.printf("Wi-Fi connected; ESP32 IP %s, RSSI %d dBm\n",
                  WiFi.localIP().toString().c_str(), WiFi.RSSI());
    last_ping = now - 500;
  }
  const uint32_t ping_period = connected ? 1000 : 500;
  if (now - last_ping >= ping_period) {
    last_ping = now;
    // Wi-Fi/hotspot jitter can exceed the serial experiment's 100 ms timeout.
    // Require three consecutive failures before tearing down a live session.
    const bool available = rmw_uros_ping_agent(250, 1) == RMW_RET_OK;
    if (available) missed_agent_pings = 0;
    else if (connected) ++missed_agent_pings;
    if (connected && missed_agent_pings >= 3) {
      destroy_entities();
      connected = false;
      missed_agent_pings = 0;
      Serial.println("Agent lost; waiting for reconnection");
    } else if (!connected && available) {
      connected = create_entities();
      if (connected) {
        Serial.println("micro-ROS connected");
      } else {
        Serial.println("ROS entity creation failed; retrying");
        destroy_entities();
      }
    }
  }
  if (connected) consume(rclc_executor_spin_some(&executor, RCL_MS_TO_NS(5)));
  delay(5);
}
