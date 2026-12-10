#include <Arduino.h>
#include <micro_ros_platformio.h>

#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rclc_parameter/rclc_parameter.h>

static rclc_support_t support;
static rcl_allocator_t allocator;
static rcl_node_t node;
static rclc_parameter_server_t param_server;
static rclc_executor_t executor;

#define RCCHECK(fn) { rcl_ret_t rc = fn; if (rc != RCL_RET_OK) { while (1) { delay(100); } } }

static bool on_parameter_changed(
  const Parameter * old_param, const Parameter * new_param, void * context)
{
  (void)old_param;
  (void)context;
  return new_param != NULL;
}

void setup() {
  set_microros_sim_transports();
  allocator = rcl_get_default_allocator();
  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
  RCCHECK(rclc_node_init_default(&node, "sim_mcu_param_node", "", &support));
  RCCHECK(rclc_parameter_server_init_default(&param_server, &node));
  RCCHECK(rclc_executor_init(
    &executor, &support.context, RCLC_EXECUTOR_PARAMETER_SERVER_HANDLES, &allocator));
  RCCHECK(rclc_executor_add_parameter_server(&executor, &param_server, on_parameter_changed));
  RCCHECK(rclc_add_parameter(&param_server, "rate_ms", RCLC_PARAMETER_INT));
  RCCHECK(rclc_parameter_set_int(&param_server, "rate_ms", 1000));
}

void loop() {
  rclc_executor_spin_some(&executor, RCL_MS_TO_NS(50));
}
