#include <Arduino.h>
#include <micro_ros_platformio.h>

#include <pthread.h>
#include <stdlib.h>
#include <unistd.h>

#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <example_interfaces/action/fibonacci.h>

static rclc_support_t support;
static rcl_allocator_t allocator;
static rcl_node_t node;
static rclc_action_server_t action_server;
static rclc_executor_t executor;
static example_interfaces__action__Fibonacci_SendGoal_Request goal_requests[4];

#define RCCHECK(fn) { rcl_ret_t rc = fn; if (rc != RCL_RET_OK) { while (1) { delay(100); } } }

static void * fibonacci_worker(void * args) {
  auto * goal_handle = (rclc_action_goal_handle_t *)args;
  auto * req = (example_interfaces__action__Fibonacci_SendGoal_Request *)goal_handle->ros_goal_request;

  example_interfaces__action__Fibonacci_GetResult_Response response = {};
  example_interfaces__action__Fibonacci_FeedbackMessage feedback = {};
  rcl_action_goal_state_t goal_state = GOAL_STATE_ABORTED;

  if (req->goal.order >= 2) {
    feedback.feedback.sequence.capacity = req->goal.order;
    feedback.feedback.sequence.data = (int32_t *)malloc(req->goal.order * sizeof(int32_t));
    feedback.feedback.sequence.data[0] = 0;
    feedback.feedback.sequence.data[1] = 1;
    feedback.feedback.sequence.size = 2;

    for (size_t i = 2; i < (size_t)req->goal.order && !goal_handle->goal_cancelled; i++) {
      feedback.feedback.sequence.data[i] =
        feedback.feedback.sequence.data[i - 1] + feedback.feedback.sequence.data[i - 2];
      feedback.feedback.sequence.size++;
      rclc_action_publish_feedback(goal_handle, &feedback);
      usleep(50000);
    }

    if (!goal_handle->goal_cancelled) {
      response.result.sequence = feedback.feedback.sequence;
      goal_state = GOAL_STATE_SUCCEEDED;
    } else {
      goal_state = GOAL_STATE_CANCELED;
    }
  }

  while (rclc_action_send_result(goal_handle, goal_state, &response) != RCL_RET_OK) {
    usleep(100000);
  }
  free(feedback.feedback.sequence.data);
  return NULL;
}

static rcl_ret_t handle_goal(rclc_action_goal_handle_t * goal_handle, void * context) {
  (void)context;
  auto * req = (example_interfaces__action__Fibonacci_SendGoal_Request *)goal_handle->ros_goal_request;
  if (req->goal.order > 50) {
    return RCL_RET_ACTION_GOAL_REJECTED;
  }
  pthread_t tid;
  pthread_create(&tid, NULL, fibonacci_worker, goal_handle);
  pthread_detach(tid);
  return RCL_RET_ACTION_GOAL_ACCEPTED;
}

static bool handle_cancel(rclc_action_goal_handle_t * goal_handle, void * context) {
  (void)goal_handle;
  (void)context;
  return true;
}

void setup() {
  set_microros_sim_transports();
  allocator = rcl_get_default_allocator();
  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
  RCCHECK(rclc_node_init_default(&node, "sim_mcu_action_node", "", &support));
  RCCHECK(rclc_action_server_init_default(
    &action_server, &node, &support,
    ROSIDL_GET_ACTION_TYPE_SUPPORT(example_interfaces, Fibonacci),
    "sim_fibonacci"));
  RCCHECK(rclc_executor_init(&executor, &support.context, 1, &allocator));
  RCCHECK(rclc_executor_add_action_server(
    &executor, &action_server, 4, goal_requests,
    sizeof(example_interfaces__action__Fibonacci_SendGoal_Request),
    handle_goal, handle_cancel, (void *)&action_server));
}

void loop() {
  rclc_executor_spin_some(&executor, RCL_MS_TO_NS(50));
}
