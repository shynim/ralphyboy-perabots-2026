// #include <stdio.h>
// #include "freertos/FreeRTOS.h"
// #include "freertos/task.h"
// #include "esp_timer.h"
// #include "pins.h"
// #include "timing.h"
// #include "lidar_driver.h"

// namespace {
// LidarDriver g_lidar;
// }

// static void lidar_task(void* arg) {
//   (void)arg;
//   TickType_t last_wake = xTaskGetTickCount();
//   const TickType_t raw_period = pdMS_TO_TICKS(cfg::timing::LIDAR_STEP_MS);
//   const TickType_t period = (raw_period > 0U) ? raw_period : 1U;

//   while (true) {
//     int64_t now_us = esp_timer_get_time();
//     g_lidar.step(now_us);
//     vTaskDelayUntil(&last_wake, period);
//   }
// }

// static void monitor_task(void* arg) {
//   (void)arg;
//   TickType_t last_wake = xTaskGetTickCount();
//   const TickType_t period = pdMS_TO_TICKS(100);
//   LidarPacketSample s{};

//   while (true) {
//     if (g_lidar.latest(s)) {
//       for (uint8_t i = 0; i < s.point_count; ++i) {
//         const LidarPoint& pt = s.points[i];
//         if (pt.valid && !pt.weak && pt.strength >= 80 && pt.dist_mm >= 150 && pt.dist_mm <= 2500) {
//           printf("%u,%u,%.1f,%u,ok=%u,bad=%u\n",
//                  static_cast<unsigned>(pt.angle_deg),
//                  static_cast<unsigned>(pt.dist_mm),
//                  s.rpm,
//                  static_cast<unsigned>(pt.strength),
//                  static_cast<unsigned>(s.good_packets),
//                  static_cast<unsigned>(s.bad_checksums));
//         }
//       }
//     }
//     vTaskDelayUntil(&last_wake, period);
//   }
// }

// extern "C" void app_main(void) {
//   vTaskDelay(pdMS_TO_TICKS(500));

//   g_lidar.init(
//       cfg::pins::LIDAR_UART_NUM,
//       cfg::pins::LIDAR_RX_GPIO,
//       -1,
//       cfg::timing::LIDAR_BAUD,
//       cfg::pins::LIDAR_MOTOR_GPIO,
//       cfg::timing::LIDAR_MOTOR_PWM_HZ,
//       cfg::timing::LIDAR_MOTOR_RES_B);

//   g_lidar.set_motor_duty_8bit(255);
//   vTaskDelay(pdMS_TO_TICKS(400));
//   g_lidar.set_motor_duty_8bit(200);

//   xTaskCreatePinnedToCore(lidar_task,   "lidar_task",   cfg::timing::STACK_LIDAR, nullptr, cfg::timing::PRIO_LIDAR, nullptr, 0);
//   xTaskCreatePinnedToCore(monitor_task, "monitor_task", 4096,                      nullptr, 4,                       nullptr, 0);
// }



extern "C" void app_main(void) {
  
}
