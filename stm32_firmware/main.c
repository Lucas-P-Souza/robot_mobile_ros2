#include "main.h"
#include "motorCommand.h"
#include "quadEncoder.h"
#include "captDistIR.h"
#include "VL53L0X.h"
#include "groveLCD.h"
#include <stdio.h>
#include <string.h>

#define ARRAY_LEN 100
#define SAMPLING_PERIOD_ms 5
#define ROS_DOMAIN_ID 3

extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart2;

void SystemClock_Config(void);
void microros_task(void *argument);

int Left_first_index_reached = 0;
int Right_first_index_reached = 0;

// ========================================================================
// GLOBAL VARIABLES - ROS2 -> STM32
// ========================================================================

char cmd_mode = 'M';
int cmd_speed_left = 0;
int cmd_speed_right = 0;

int current_speed_L = 0;
int current_speed_R = 0;
int obs_front = 0; // 1 = Obstacle, 0 = Free
int obs_back = 0;

uint32_t last_command_time = 0;

void process_ros_char_cmd(char *buffer) {
	char m;
	int sl = 0, sr = 0;
	if (sscanf(buffer, "%c %d %d", &m, &sl, &sr) == 3) {
		cmd_mode = m;
		cmd_speed_left = sl;
		cmd_speed_right = sr;
		last_command_time = HAL_GetTick();
	}
}

// ========================================================================
// TASK 1 - SENSORS (EACH 50MS)
// ========================================================================
xSemaphoreHandle sem_sensors = NULL;

int ir_left_val = 0;
int ir_right_val = 0;
uint16_t vl53_val = 0;

static void task_sensors(void *pvParameters) {
	int tab_IR[2];

	for (;;) {
		// Read Sensors
		captDistIR_Get(tab_IR);
		ir_right_val = tab_IR[0];
		ir_left_val = tab_IR[1];
		vl53_val = VL53L0X_readRangeContinuousMillimeters();

		obs_front = (ir_left_val > 1000 || ir_right_val > 1000) ? 1 : 0;
		obs_back  = (vl53_val < 150 && vl53_val > 10) ? 1 : 0;

		// Tell Task 2 (decision task) that the sensors were updated
		if (sem_sensors != NULL) {
			xSemaphoreGive(sem_sensors);
		}

		vTaskDelay(pdMS_TO_TICKS(50));
	}
}


// ========================================================================
// TASK 2 - DECISION TASK (Syncro avec Sensor Task)
// ========================================================================
// Variables used in PI calculation
int target_speed_left = 0;
int target_speed_right = 0;

static void task_decision(void *pvParameters) {
	// Random Mode Variables
	int avoid_stage = 0;
	int avoid_counter = 0;

	for (;;) {
		xSemaphoreTake(sem_sensors, portMAX_DELAY);

		// If haven't received a command for some time, stop everything
		if ((HAL_GetTick() - last_command_time) > 1000) {
			target_speed_left = 0;
			target_speed_right = 0;
			continue;
		}

		if (cmd_mode == 'A' || cmd_mode == 'a') {

			// If both obstacles in front or back
			if (obs_front && obs_back) {
				target_speed_left = 0;
				target_speed_right = 0;
				avoid_stage = 0; // Reset State Machine when unblocked
			}
			else {
				// If not blocked, run normal state machine
				if (avoid_stage == 0) // Walking freely
				{
					if (obs_front) { // Hit something
						avoid_stage = 1;
						avoid_counter = 20; // 20 * 50ms = 1 second in reverse
						target_speed_left = -1000;
						target_speed_right = -1000;
					} else {
						target_speed_left = cmd_speed_left;
						target_speed_right = cmd_speed_right;
					}
				} else if (avoid_stage == 1) // Reverse
				{
					avoid_counter--;
					if (avoid_counter <= 0 || obs_back) { // Finished reversing or will hit something behind
						avoid_stage = 2;
						avoid_counter = 15; // 15 * 50ms = 0.75 seconds turning
						target_speed_left = 1000;
						target_speed_right = -1000; // Turn
					} else {
						target_speed_left = -1000;
						target_speed_right = -1000;
					}
				} else if (avoid_stage == 2) // Turning
				{
					avoid_counter--;
					if (avoid_counter <= 0)
						avoid_stage = 0; // Goes back to walking
					else {
						target_speed_left = 1000;
						target_speed_right = -1000;
					}
				}
			}
		} else {
			// Manual Mode / Tracking
			int safe_l = cmd_speed_left;
			int safe_r = cmd_speed_right;

			// If while walking, detects an object, stop
			if ((safe_l > 0 || safe_r > 0)
					&& obs_front) {
				safe_l = 0;
				safe_r = 0;
			}
			// If while reversing detects an object, stop
			if ((safe_l < 0 || safe_r < 0)
					&& obs_back) {
				safe_l = 0;
				safe_r = 0;
			}

			target_speed_left = safe_l;
			target_speed_right = safe_r;
			avoid_stage = 0; // Reset State Machine
		}
	}
}


// ========================================================================
// MOTOR TASK (EACH 5MS)
// ========================================================================
#define MOTOR_TAU          0.1900f
#define PI_KP              0.1f

#define PWM_NEUTRAL        100.0f
#define SAMPLING_PERIOD_S  (SAMPLING_PERIOD_ms / 1000.0f)

#define PI_TI              (0.1f * MOTOR_TAU)
#define PI_KI              (SAMPLING_PERIOD_S / PI_TI)

#define PWM_MAX_FWD        200.0f
#define PWM_MAX_REV        0.0f
#define MAX_INTEGRAL_WINDUP 100.0f

typedef struct {
	float kp;
	float ki;
	float integral_term;
} PI_Controller;

float compute_pi(PI_Controller *pi, int current, int target) {
	float err = (float) (target - current);
	pi->integral_term += (pi->kp * pi->ki * err);
	if (pi->integral_term > MAX_INTEGRAL_WINDUP)
		pi->integral_term = MAX_INTEGRAL_WINDUP;
	if (pi->integral_term < -MAX_INTEGRAL_WINDUP)
		pi->integral_term = -MAX_INTEGRAL_WINDUP;
	float out = (pi->kp * err) + pi->integral_term + PWM_NEUTRAL;
	if (out > PWM_MAX_FWD)
		out = PWM_MAX_FWD;
	if (out < PWM_MAX_REV)
		out = PWM_MAX_REV;
	return out;
}

static void task_motor_control(void *pvParameters) {
	PI_Controller pi_left = { PI_KP, PI_KI, 0.0f };
	PI_Controller pi_right = { PI_KP, PI_KI, 0.0f };

	vTaskDelay(pdMS_TO_TICKS(200)); // Settling Time

	for (;;) {
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4, GPIO_PIN_SET);

		current_speed_L = quadEncoder_GetSpeedL();
		current_speed_R = quadEncoder_GetSpeedR();

		float pwm_L = compute_pi(&pi_left, current_speed_L, target_speed_left);
		float pwm_R = compute_pi(&pi_right, current_speed_R, target_speed_right);

		motorLeft_SetDuty((int) pwm_L);
		motorRight_SetDuty((int) pwm_R);

		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4, GPIO_PIN_RESET);

		vTaskDelay(pdMS_TO_TICKS(SAMPLING_PERIOD_ms));
	}

}

// ========================================================================
// TASK 4 - LCD (EACH 250MS)
// ========================================================================
static void task_lcd(void *pvParameters) {
	char linha1[17];
	char linha2[17];

	vTaskDelay(pdMS_TO_TICKS(500));
	groveLCD_clear();

	for (;;) {
		char *mode_str = "MANUAL  ";
		if (cmd_mode == 'A' || cmd_mode == 'a')
			mode_str = "AUTO    ";
		else if (cmd_mode == 'T' || cmd_mode == 't')
			mode_str = "TRACKING";

		snprintf(linha1, 17, "Mode: %-8s", mode_str);
		snprintf(linha2, 17, "E:%-4d D:%-4d", target_speed_left, target_speed_right);

		groveLCD_setCursor(0, 0);
		groveLCD_term_printf("%s", linha1);
		groveLCD_setCursor(0, 1);
		groveLCD_term_printf("%s", linha2);

		vTaskDelay(pdMS_TO_TICKS(250));
	}
}


// =========================================================================
// MAIN AND INIT
// =========================================================================
int main(void) {
	HAL_Init();
	SystemClock_Config();
	MX_GPIO_Init();
	MX_DMA_Init();
	MX_USART1_UART_Init();
	MX_USART2_UART_Init();
	MX_I2C1_Init();

	motorCommand_Init();
	quadEncoder_Init();
	captDistIR_Init();
	HAL_Delay(500);

	VL53L0X_init();
	VL53L0X_startContinuous(0);

	groveLCD_begin(16, 2, 0);
	HAL_Delay(100);
	groveLCD_display();
	groveLCD_term_printf("Robo ROS2 Ready!");

	osKernelInitialize();

	// Create Semaphore
	vSemaphoreCreateBinary(sem_sensors);
	xSemaphoreTake(sem_sensors, 0); // Empty semaphore

	// Task creation
	xTaskCreate(microros_task, "microros", 3000, NULL, 24, NULL);
	xTaskCreate(task_sensors, "sensors", 256, NULL, 26, NULL);
	xTaskCreate(task_decision, "decision", 128, NULL, 27, NULL);
	xTaskCreate(task_motor_control, "motor", 128, NULL, 28, NULL);
	xTaskCreate(task_lcd, "lcd", 256, NULL, 23, NULL);

	osKernelStart();

	while (1) {
	}
}

// =========================================================================
// MICRO-ROS TASK
// =========================================================================
bool cubemx_transport_open(struct uxrCustomTransport *transport);
bool cubemx_transport_close(struct uxrCustomTransport *transport);
size_t cubemx_transport_write(struct uxrCustomTransport *transport,
		const uint8_t *buf, size_t len, uint8_t *err);
size_t cubemx_transport_read(struct uxrCustomTransport *transport, uint8_t *buf,
		size_t len, int timeout, uint8_t *err);
void* microros_allocate(size_t size, void *state);
void microros_deallocate(void *pointer, void *state);
void* microros_reallocate(void *pointer, size_t size, void *state);
void* microros_zero_allocate(size_t number_of_elements, size_t size_of_element,
		void *state);

void subscription_callback(const void *msgin) {
	const std_msgs__msg__String * msg = (const std_msgs__msg__String *)msgin;

	if (msg->data.size < msg->data.capacity) {
		msg->data.data[msg->data.size] = '\0';
	}
	process_ros_char_cmd((char*)msg->data.data);
}

void microros_task(void *argument) {
	rmw_uros_set_custom_transport(true, (void*) &huart1, cubemx_transport_open,
			cubemx_transport_close, cubemx_transport_write,
			cubemx_transport_read);

	rcl_allocator_t freeRTOS_allocator = rcutils_get_zero_initialized_allocator();
	freeRTOS_allocator.allocate = microros_allocate;
	freeRTOS_allocator.deallocate = microros_deallocate;
	freeRTOS_allocator.reallocate = microros_reallocate;
	freeRTOS_allocator.zero_allocate = microros_zero_allocate;
	rcutils_set_default_allocator(&freeRTOS_allocator);

	rclc_support_t support;
	rcl_allocator_t allocator = rcl_get_default_allocator();
	rcl_node_t node;
	rcl_init_options_t init_options = rcl_get_zero_initialized_init_options();
	rcl_init_options_init(&init_options, allocator);
	rcl_init_options_set_domain_id(&init_options, ROS_DOMAIN_ID);

	rclc_support_init_with_options(&support, 0, NULL, &init_options, &allocator);
	rclc_node_init_default(&node, "STM32_Node", "", &support);

	rcl_publisher_t publisher;
	std_msgs__msg__String status_msg;
	rclc_publisher_init_default(&publisher, &node,
			ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String),
			"/robot/status");

	rcl_subscription_t subscriber;
	std_msgs__msg__String cmd_msg;
	rclc_subscription_init_default(&subscriber, &node,
			ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String),
			"/command/move");

	rclc_executor_t executor;
	rclc_executor_init(&executor, &support.context, 1, &allocator);
	rclc_executor_add_subscription(&executor, &subscriber, &cmd_msg,
			&subscription_callback, ON_NEW_DATA);


	cmd_msg.data.data = (char*) calloc(ARRAY_LEN, sizeof(char));
	cmd_msg.data.size = 0;
	cmd_msg.data.capacity = ARRAY_LEN;

	status_msg.data.data = (char*) calloc(ARRAY_LEN, sizeof(char));
	status_msg.data.size = 0;
	status_msg.data.capacity = ARRAY_LEN;

	for (;;) {
		snprintf(status_msg.data.data, ARRAY_LEN, "V %d %d O %d %d",
				current_speed_L, current_speed_R, obs_front, obs_back);

		status_msg.data.size = strlen(status_msg.data.data);

		rcl_publish(&publisher, &status_msg, NULL);

		rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10));

		osDelay(50);
	}
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
	if (htim->Instance == TIM4)
		HAL_IncTick();
}

void Error_Handler(void) {
	__disable_irq();
	while (1) {
	}
}
