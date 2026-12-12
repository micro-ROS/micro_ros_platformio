#include <Arduino.h>
#include <micro_ros_platformio.h>

#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <example_interfaces/srv/add_two_ints.h>

static rcl_service_t service;
static rclc_executor_t executor;
static rclc_support_t support;
static rcl_allocator_t allocator;
static rcl_node_t node;
static example_interfaces__srv__AddTwoInts_Request req;
static example_interfaces__srv__AddTwoInts_Response res;

#define RCCHECK(fn) { rcl_ret_t rc = fn; if (rc != RCL_RET_OK) { while (1) { delay(100); } } }

static void service_callback(const void * req_msg, void * res_msg) {
  const auto * req_in = (const example_interfaces__srv__AddTwoInts_Request *)req_msg;
  auto * res_out = (example_interfaces__srv__AddTwoInts_Response *)res_msg;
  res_out->sum = req_in->a + req_in->b;
}

void setup() {
  set_microros_sim_transports();
  allocator = rcl_get_default_allocator();
  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
  RCCHECK(rclc_node_init_default(&node, "sim_mcu_service_node", "", &support));
  RCCHECK(rclc_service_init_default(
    &service, &node,
    ROSIDL_GET_SRV_TYPE_SUPPORT(example_interfaces, srv, AddTwoInts),
    "sim_add_two_ints"));
  RCCHECK(rclc_executor_init(&executor, &support.context, 1, &allocator));
  RCCHECK(rclc_executor_add_service(&executor, &service, &req, &res, service_callback));
}

void loop() {
  rclc_executor_spin_some(&executor, RCL_MS_TO_NS(50));
}
