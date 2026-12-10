// Boot: OTA first (a bad image can still be replaced), PSRAM buffers, hardware, then the tasks. See README.md for
// the module map and the Trial 1 sequence.
#include <new>

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "app.h"

using namespace perabot::app;

extern "C" void app_main(void) {
    s_dir_req.set_critical_hooks(crit_enter, crit_exit, &s_mux);
    s_dir_applied.set_critical_hooks(crit_enter, crit_exit, &s_mux);
    s_imu_mbox.set_critical_hooks(crit_enter, crit_exit, &s_mux);
    s_loc_mbox.set_critical_hooks(crit_enter, crit_exit, &s_mux);
    s_maze_lock_mbox.set_critical_hooks(crit_enter, crit_exit, &s_mux);
    s_colour_mbox.set_critical_hooks(crit_enter, crit_exit, &s_mux);
    s_colour_refs_mbox.set_critical_hooks(crit_enter, crit_exit, &s_mux);
    s_exit_mbox.set_critical_hooks(crit_enter, crit_exit, &s_mux);
    s_drive_cal_mbox.set_critical_hooks(crit_enter, crit_exit, &s_mux);
    for (size_t i = 0u; i < k_sonars; ++i) {
        s_sonar_mm[i].store(0u);
        s_sonar_ms[i].store(0u);
    }

    vTaskDelay(pdMS_TO_TICKS(300));
    const hal::ota_app_info app = hal::ota_running_info();
    ESP_LOGI(k_tag, "app %s %s, built %s, slot %s%s", app.project, app.elf_sha256, app.built, app.slot,
             app.pending_verify ? " (NEW: not confirmed yet)" : "");
    // WiFi + OTA first: whatever fails below, the robot can still take a fixed image over the air.
    s_link_ok = s_link.init(k_ssid, k_password, tuning::telem_udp_port);
    if (s_link_ok && !s_ota.start(tuning::ota_http_port, k_password, &s_ota_allow)) {
        ESP_LOGE(k_tag, "OTA server did not start");
    }
    // Something failed: no robot tasks, but keep answering tools/ota.py (discovery + uploads).
    auto serve_ota_only = []() {
        s_ota_allow.store(true);
        for (;;) {
            s_link.poll(s_clock.now_us());
            vTaskDelay(pdMS_TO_TICKS(50));
        }
    };
    // Big buffers in PSRAM: map snapshots, plans, the START scan.
    void* snaps_mem = heap_caps_malloc(sizeof(core::triple_buffer<core::map_snapshot>), MALLOC_CAP_SPIRAM);
    void* plans_mem = heap_caps_malloc(sizeof(core::triple_buffer<plan_msg>), MALLOC_CAP_SPIRAM);
    s_loc_x = static_cast<float*>(heap_caps_malloc(k_loc_points * sizeof(float), MALLOC_CAP_SPIRAM));
    s_loc_y = static_cast<float*>(heap_caps_malloc(k_loc_points * sizeof(float), MALLOC_CAP_SPIRAM));
    const bool plan_mem_ok = plan_alloc_buffers();
    const bool percept_mem_ok = percept_alloc_buffers();
    if (snaps_mem == nullptr || plans_mem == nullptr || s_loc_x == nullptr || s_loc_y == nullptr || !plan_mem_ok ||
        !percept_mem_ok) {
        ESP_LOGE(k_tag, "PSRAM buffers: allocation FAILED (is PSRAM up?). Nothing will run.");
        serve_ota_only();
    }
    s_snaps = new (snaps_mem) core::triple_buffer<core::map_snapshot>();
    s_plans = new (plans_mem) core::triple_buffer<plan_msg>();
    if (!init_hardware()) {
        s_motors.safe();
        s_expander.safe();
        s_sonars.safe();
        ESP_LOGE(k_tag, "init failed: nothing will move. Check wiring and the line above. OTA still works.");
        serve_ota_only();
    }
#if !defined(CONFIG_PERABOT_TELEM_WIFI)
    (void)hal::ota_mark_valid();  // radio-free build: it booted and found its hardware
#endif

    if (s_link_ok) {
        ESP_LOGI(k_tag, "DEBUG build: WiFi telemetry on. Start the dashboard (./run.sh --no-fake).");
    } else {
#if defined(CONFIG_PERABOT_TELEM_WIFI)
        ESP_LOGE(k_tag, "WiFi init failed (empty SSID in sdkconfig.wifi?). UART summaries only.");
#else
        ESP_LOGI(k_tag, "competition build: no radio, UART summaries only.");
#endif
    }
    ESP_LOGI(k_tag, "Trial 1: robot in the START square, any heading. Touch B7: 2 s rest, 3 s localise, exit the "
                    "corner, look-around, plan, drive to (%.3f, %.3f) through the door at %.2f m/s.",
             static_cast<double>(k_goal_x_m), static_cast<double>(k_goal_y_m), static_cast<double>(k_drive_mps));

    // SENSOR_IO first: STBY low before anything else runs, and its handle exists before CTRL can notify it. CTRL
    // next: it is the one that must exist (from 6 Dec 14:19 the LED build left too little internal RAM and CTRL,
    // created last, silently failed: buttons were seen, nothing acted on them). PERCEPT and PLAN (8 KB stacks, no
    // flash writes, no ISR work) run on PSRAM stacks to keep internal RAM free.
    bool tasks_ok = true;
    auto made = [&](BaseType_t r, const char* name) {
        if (r != pdPASS) {
            tasks_ok = false;
            ESP_LOGE(k_tag, "task %s NOT created (internal RAM %u free)", name,
                     static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)));
        }
    };
    auto made_ext = [&](TaskFunction_t fn, const char* name, uint32_t stack, UBaseType_t prio) {
        BaseType_t r = xTaskCreatePinnedToCoreWithCaps(fn, name, stack, nullptr, prio, nullptr,
                                                       timing::core_io_and_mission, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (r != pdPASS) {
            r = xTaskCreatePinnedToCore(fn, name, stack, nullptr, prio, nullptr, timing::core_io_and_mission);
        }
        made(r, name);
    };
    made(xTaskCreatePinnedToCore(sensor_io_task, "SENSOR_IO", timing::stack_bytes_sensor_io, nullptr,
                                 timing::prio_sensor_io, &s_sensor_io_handle, timing::core_io_and_mission), "SENSOR_IO");
    made(xTaskCreatePinnedToCore(ctrl_task, "CTRL", timing::stack_bytes_ctrl, nullptr, timing::prio_ctrl, nullptr,
                                 timing::core_ctrl), "CTRL");
    made(xTaskCreatePinnedToCore(imu_task, "IMU", timing::stack_bytes_imu, nullptr, timing::prio_imu, nullptr,
                                 timing::core_io_and_mission), "IMU");
    made(xTaskCreatePinnedToCore(lidar_task, "LIDAR", timing::stack_bytes_lidar, nullptr, timing::prio_lidar,
                                 nullptr, timing::core_io_and_mission), "LIDAR");
    made_ext(percept_task, "PERCEPT", timing::stack_bytes_percept, timing::prio_percept);
    made_ext(plan_task, "PLAN", timing::stack_bytes_mission, timing::prio_mission);
    made(xTaskCreatePinnedToCore(telem_task, "TELEM", timing::stack_bytes_telem, nullptr, timing::prio_telem,
                                 nullptr, timing::core_io_and_mission), "TELEM");
    s_tasks_ok.store(tasks_ok);
    vTaskDelay(pdMS_TO_TICKS(100));
    ESP_LOGI(k_tag, "internal RAM after start: %u free, largest block %u",
             static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)),
             static_cast<unsigned>(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)));
}
