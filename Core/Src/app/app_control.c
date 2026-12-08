#include <stdio.h>
#include <math.h>
#include "app_control.h"
#include "cmsis_os2.h"
#include "i2c.h"
#include "at24c02.h"
#include "ads124s08_rtd.h"
#include "spi.h"
#include "modbus_slave_reg.h"

/* 温控模块硬件定义 (匹配 MISS FengMoJiKZB-V1.0 GPIO LIST)
 * PA15 = OUTPUT_1: 加热控制，低电平有效
 *   低电平 → 加热器输出24V (开), LED402亮
 *   高电平 → 加热器输出0V  (关), LED402灭
 */
#define HEATER_PORT   GPIOA
#define HEATER_PIN    GPIO_PIN_15


/* ===================================================================
 *              EEPROM 读写接口 (AT24C02, I2C1)
 *
 *  每参数占 4 字节（uint32_t），写操作自动处理 8 字节页边界。
 * =================================================================== */

/**
 * @brief 从 EEPROM 指定地址读取 uint32_t 数据
 * @param addr EEPROM 内部地址（使用 EEPROM_ADDR_* 宏）
 * @param data 输出数据指针
 * @return HAL_OK 成功
 */
HAL_StatusTypeDef eeprom_read_u32(uint16_t addr, uint32_t *data)
{
    uint8_t buf[4];
    HAL_StatusTypeDef ret;

    if (data == NULL) return HAL_ERROR;
    if (addr + 4 > 255) return HAL_ERROR;

    ret = at24c02_read_buffer((uint8_t)addr, buf, 4);
    if (ret != HAL_OK) return ret;

    *data = ((uint32_t)buf[0] << 0)
          | ((uint32_t)buf[1] << 8)
          | ((uint32_t)buf[2] << 16)
          | ((uint32_t)buf[3] << 24);
    return HAL_OK;
}

/**
 * @brief 向 EEPROM 指定地址写入 uint32_t 数据
 * @param addr EEPROM 内部地址（使用 EEPROM_ADDR_* 宏）
 * @param data 要写入的数据
 * @return HAL_OK 成功
 */
HAL_StatusTypeDef eeprom_write_u32(uint16_t addr, uint32_t data)
{
    uint8_t buf[4];
    HAL_StatusTypeDef ret;

    if (addr + 4 > 255) {
        printf("[EEPROM_SAVE] invalid addr=0x%02X value=%lu\r\n",
               addr, (unsigned long)data);
        return HAL_ERROR;
    }

    buf[0] = (uint8_t)(data >> 0);
    buf[1] = (uint8_t)(data >> 8);
    buf[2] = (uint8_t)(data >> 16);
    buf[3] = (uint8_t)(data >> 24);

    printf("[EEPROM_SAVE] write addr=0x%02X value=%lu (0x%08lX)\r\n",
           addr, (unsigned long)data, (unsigned long)data);

    ret = at24c02_write_page((uint8_t)addr, buf, 4);
    if (ret == HAL_OK) {
        printf("[EEPROM_SAVE] OK addr=0x%02X value=%lu\r\n",
               addr, (unsigned long)data);
    } else {
        printf("[EEPROM_SAVE] FAIL addr=0x%02X value=%lu ret=%d\r\n",
               addr, (unsigned long)data, ret);
    }

    return ret;
}


/* ===================================================================
 *              温度控制
 *
 * =================================================================== */

/* ================================================
   内部变量
   ================================================ */
static volatile uint8_t g_temp_ctrl_enabled = 0; // 温控使能标志，默认关闭
static float g_setpoint = 180.0f;           // 设定温度
static volatile float g_current_temp = 0.0f; // 最近一次有效实时温度
static volatile uint8_t g_temp_valid = 0;    // 0=滤波后无效/尚未采样, 1=当前有效

/* 温度采样/滤波：
 * - 传感器每 500ms 真正读一次；
 * - PID 仍每 200ms 更新一次；
 * - 5 点滑动窗口：>=3 次无效确认无效，<=1 次无效确认有效，2/5 保持。 */
#define TEMP_SAMPLE_INTERVAL_MS   500U
#define TEMP_PID_INTERVAL_MS      200U
#define TEMP_FILTER_WINDOW        5U
#define TEMP_FILTER_BAD_CONFIRM   3U
#define TEMP_FILTER_GOOD_CONFIRM  1U

static uint32_t g_temp_last_sample_tick = 0;
static uint8_t  g_temp_sample_started = 0;
static uint32_t g_temp_last_pid_tick = 0;
static uint8_t  g_temp_pid_started = 0;
static uint8_t  g_temp_valid_hist = 0x1FU;   // 最近5次采样，1=有效
static uint8_t  g_temp_filter_valid = 1U;    // 滤波后状态，初始认为有效
static uint8_t  g_temp_has_valid = 0;        // 是否至少采到过一次有效值
static uint8_t  g_temp_raw_valid = 0;        // 最近一次原始采样是否有效

/* 达标判定与达标后监测：
 * - 达标：温度 >= 设定值 - 2.0°C，且连续稳定 30s；
 * - 达标后：连续 5 分钟低于设定值 5°C → 温度异常报警；
 * - 报警锁存：温度恢复、停止温控、改设定值都不清除，
 *   只有下一次 temp_ctrl_start()（0x0021 写 1 / 0x0011 初始化）才解除；
 * - 报警只上报，不关加热（此时 PID 已在加大输出，关加热只会让温度更低）。 */
#define TEMP_REACH_TOLERANCE_C   2.0f
#define TEMP_REACH_STABLE_MS     30000UL
#define TEMP_DROP_DELTA_C        5.0f
#define TEMP_DROP_TIMEOUT_MS     (5UL * 60UL * 1000UL)

static uint32_t g_temp_in_band_tick = 0;        // 进入达标带的时刻
static uint8_t  g_temp_in_band = 0;             // 当前是否在达标带内
static uint8_t  g_temp_reached = 0;             // 本次温控是否已达标
static uint32_t g_temp_below_tick = 0;          // 连续低于门限的起点
static uint8_t  g_temp_below_active = 0;        // 当前是否处于“低于门限”
static volatile uint8_t g_temp_drop_alarm = 0;  // 达标后持续偏低，报警中

/* PID 参数 */
static float Kp = 4.0f;
static float Ki = 0.08f;
static float Kd = 0.3f;

static float error;
static float last_error;
static float integral;
static float derivative;
static float pid_output;

static const float output_max = 100.0f;
static const float output_min = 0.0f;

static const uint32_t pwm_period = 2000;    // 毫秒
static uint32_t heat_on_time;
static uint8_t  heating_flag = 0;
static uint32_t heat_start_time;

static const float feedforward_threshold = 20.0f;
static const float anti_windup_threshold = 10.0f;

/* ================================================
   GPIO 驱动封装
   ================================================ */

static void heart_on(void)
{
    HAL_GPIO_WritePin(HEATER_PORT, HEATER_PIN, GPIO_PIN_SET);  // 高电平有效: 开加热
}

static void heart_off(void)
{
    HAL_GPIO_WritePin(HEATER_PORT, HEATER_PIN, GPIO_PIN_RESET);    // 低电平: 关加热
}

/* ================================================
   公共接口：获取/设置设定温度
   ================================================ */

void PID_SetTemperature(float setpoint)
{
    uint8_t changed = (fabsf(setpoint - g_setpoint) > 0.05f);

    g_setpoint = setpoint;

    /* 温控运行中改设定值，视为新的目标：重新判断达标/偏低。
     * 已锁存的偏低报警不在此清除，需重新开启温控才解除。 */
    if (changed && g_temp_ctrl_enabled) {
        g_temp_in_band = 0;
        g_temp_reached = 0;
        g_temp_below_active = 0;
        g_temp_below_tick = 0;
    }
}

float PID_GetSetpoint(void)
{
    return g_setpoint;
}

float PID_GetCurrentTemperature(void)
{
    return g_current_temp;
}

/**
 * @brief 当前温度采样是否有效
 * @return 1=有效, 0=无效/尚未采到有效值
 *
 * 传感器断线、短路、ADC 饱和、IDAC 两路不一致、DRDY 超时等都会由
 * ads124s08_read_sensor_temp() 返回 NAN，此时本标志为 0；
 * Modbus 0x0020 据此上报 0xFFFF，而不是继续回显上一次有效温度。
 */
uint8_t PID_IsCurrentTemperatureValid(void)
{
    return g_temp_valid;
}

/* 统计 5 位窗口里的无效点数量 */
static uint8_t temp_filter_bad_count(uint8_t hist)
{
    uint8_t bad = 0;

    for (uint8_t i = 0; i < TEMP_FILTER_WINDOW; i++) {
        if ((hist & (1U << i)) == 0U) {
            bad++;
        }
    }
    return bad;
}

/* 5 点滑动窗口：3/5 无效确认无效，<=1/5 无效确认有效，2/5 保持 */
static void temp_filter_update(uint8_t raw_valid)
{
    uint8_t bad;
    uint8_t was_valid;

    g_temp_valid_hist = (uint8_t)(((g_temp_valid_hist << 1) |
                                   (raw_valid ? 1U : 0U)) & 0x1FU);
    bad = temp_filter_bad_count(g_temp_valid_hist);
    was_valid = g_temp_filter_valid;

    if (bad >= TEMP_FILTER_BAD_CONFIRM) {
        g_temp_filter_valid = 0U;
    } else if (bad <= TEMP_FILTER_GOOD_CONFIRM) {
        g_temp_filter_valid = 1U;
    }

    if (was_valid != g_temp_filter_valid) {
        printf("[TEMP] Sensor %s (bad=%u/%u)\r\n",
               g_temp_filter_valid ? "recovered" : "invalid confirmed",
               bad, (unsigned)TEMP_FILTER_WINDOW);
    }
}

/* ================================================
   温控开关接口
   ================================================ */

/**
 * @brief 开启温度控制
 */
void temp_ctrl_start(void)
{
    /*
     * 每次“开启温控”（0x0021 写 1 或 0x0011 初始化）都视为一次新的
     * 温度监控周期：重新判断达标，并解除已锁存的“达标后持续偏低”报警。
     * 采样/滤波独立运行，不重置传感器窗口。
     */
    g_temp_pid_started = 0;
    g_temp_in_band = 0;
    g_temp_reached = 0;
    g_temp_below_active = 0;
    g_temp_below_tick = 0;
    g_temp_drop_alarm = 0;
    g_temp_ctrl_enabled = 1;

    printf("[TEMP] Temperature control started, setpoint=%.0fC\r\n", g_setpoint);
}

/**
 * @brief 关闭温度控制（立即停止加热）
 */
void temp_ctrl_stop(void)
{
    g_temp_ctrl_enabled = 0;
    g_temp_pid_started = 0;
    heart_off();
    heating_flag = 0;

    /* 温控关闭后不再监测达标/偏低；已锁存的偏低报警保留，
     * 直到下一次 temp_ctrl_start()（重新开启温控）才解除。 */
    g_temp_in_band = 0;
    g_temp_reached = 0;
    g_temp_below_active = 0;
    g_temp_below_tick = 0;

    printf("[TEMP] Temperature control stopped\r\n");
}

/**
 * @brief 查询温控是否运行中
 * @return 1=运行, 0=停止
 */
uint8_t temp_ctrl_is_running(void)
{
    return g_temp_ctrl_enabled;
}


/**
 * @brief 温度控制任务 — 双路传感器采集 + PID控制
 */
void temp_ctrl_task(void *argument)
{
    /* 一次性初始化 ADS124S08 (SPI1), 失败则重试 */
    int ads_init_ret;
    for (int retry = 0; retry < 3; retry++) {
        ads_init_ret = ads124s08_init(&hspi1);
        if (ads_init_ret == 0)
        {
            printf("[TEMP] ADS124S08 init successful\r\n");
            break;
        }
        printf("[TEMP] ADS124S08 init failed, retry %d/3\r\n", retry + 1);
        HAL_Delay(500);
    }
    if (ads_init_ret != 0) {
        printf("[TEMP] FATAL: ADS124S08 init failed\r\n");
        g_temp_valid = 0;
        modbus_reg_set_temp_fault(1);
        osThreadSuspend(NULL);
    }

    uint32_t last_print_tick = 0;

    for (;;)
    {
        uint32_t current_time = osKernelGetTickCount();
        uint8_t pid_due = 0U;

        /*
         * 传感器真正读取周期 500ms；PID 仍按 200ms 更新。
         * 两次采样之间使用最近一次采样结果，不重复读传感器。
         */
        if (!g_temp_sample_started ||
            (current_time - g_temp_last_sample_tick) >= TEMP_SAMPLE_INTERVAL_MS) {
            uint8_t raw_valid;
            float t1;

            g_temp_last_sample_tick = current_time;
            g_temp_sample_started = 1U;

            t1 = ads124s08_read_sensor_temp(&hspi1, 0);  /* 传感器1: AIN0~3 */
            raw_valid = (isnan(t1) == 0);
            g_temp_raw_valid = raw_valid;

            /* 5 点滑动窗口滤波，过滤单点/两点读取失败 */
            temp_filter_update(raw_valid);

            if (raw_valid) {
                g_current_temp = t1;
                g_temp_has_valid = 1U;
            }

            /* 0x0020 只跟滤波后的状态走：确认无效才上报 0xFFFF */
            g_temp_valid = (uint8_t)(g_temp_filter_valid && g_temp_has_valid);

            /*
             * 达标判定 + 达标后持续偏低监测（仅在本轮采样有效时评估）：
             *   达标 = 温度 >= 设定值 - 2.0°C，并连续稳定 30s；
             *   报警 = 达标后连续 5 分钟 < 设定值 - 5.0°C，报警后锁存；
             *   解除 = 只有重新开启温控（temp_ctrl_start）才清除。
             * 报警只置 0x0002 bit0，不关闭加热，PID 继续按低温加大输出。
             */
            if (g_temp_ctrl_enabled && raw_valid &&
                g_temp_filter_valid && g_temp_has_valid) {
                uint32_t now = osKernelGetTickCount();
                float current = t1;

                if (current >= g_setpoint - TEMP_REACH_TOLERANCE_C) {
                    if (!g_temp_in_band) {
                        g_temp_in_band = 1U;
                        g_temp_in_band_tick = now;
                    }
                    if (!g_temp_reached &&
                        (now - g_temp_in_band_tick) >= TEMP_REACH_STABLE_MS) {
                        g_temp_reached = 1U;
                        printf("[TEMP] Target reached: set=%.1fC current=%.1fC\r\n",
                               g_setpoint, current);
                    }
                } else {
                    g_temp_in_band = 0U;
                }

                if (g_temp_reached) {
                    if (current < g_setpoint - TEMP_DROP_DELTA_C) {
                        if (!g_temp_below_active) {
                            g_temp_below_active = 1U;
                            g_temp_below_tick = now;
                        }
                        if (g_temp_drop_alarm == 0U &&
                            g_temp_below_tick != 0U &&
                            now >= g_temp_below_tick &&
                            (now - g_temp_below_tick) >= TEMP_DROP_TIMEOUT_MS) {
                            g_temp_drop_alarm = 1U;
                            printf("[TEMP] Post-reach under-temp: set=%.1fC current=%.1fC below=%lums\r\n",
                                   g_setpoint, current,
                                   (unsigned long)(now - g_temp_below_tick));
                        }
                    } else {
                        /* 回到门限以上：连续计时结束。
                         * 报警锁存，不随温度恢复自动解除，需重新开启温控。 */
                        g_temp_below_active = 0U;
                        g_temp_below_tick = 0U;
                    }
                }
            } else {
                /* 采样无效/温控关闭：无法确认“连续”，重置连续计时（报警保持到恢复） */
                g_temp_below_active = 0U;
                g_temp_below_tick = 0U;
            }

            /* bit0 聚合：传感器确认无效 或 达标后持续偏低报警 */
            modbus_reg_set_temp_fault((!g_temp_filter_valid) || g_temp_drop_alarm);
        }

        /* 无论温控是否开启，都定期输出实时采样值 */
        if (current_time - last_print_tick >= 10000) {
            last_print_tick = current_time;
            printf("T1=%.1fC   Set=%.0fC  Ctrl=%s\r\n",
                   g_temp_valid ? g_current_temp : -999.0f,
                   g_setpoint,
                   g_temp_ctrl_enabled ? "ON" : "OFF");
        }

        /* 温控未使能时，关闭加热并等待 */
        if (!g_temp_ctrl_enabled) {
            heart_off();
            heating_flag = 0;
            osDelay(100);
            continue;
        }

        /* 最近一次原始采样无效，或滤波还没确认有效：关加热，不能用旧值继续 PID */
        if (!g_temp_raw_valid || !g_temp_filter_valid || !g_temp_has_valid) {
            heart_off();
            heating_flag = 0;
            osDelay(100);
            continue;
        }

        /* PID 仍按 200ms 更新；传感器每 500ms 才更新一次 */
        pid_due = (!g_temp_pid_started ||
                   (current_time - g_temp_last_pid_tick) >= TEMP_PID_INTERVAL_MS);
        if (!pid_due) {
            osDelay(100);
            continue;
        }

        g_temp_last_pid_tick = current_time;
        g_temp_pid_started = 1U;

        error = g_setpoint - g_current_temp;

        if (error > feedforward_threshold)
        {
            pid_output = output_max;
            integral = 0.0f;
        }
        else
        {
            if (error < anti_windup_threshold && error > -anti_windup_threshold)
                integral += error * 0.5f;

            if (integral > 100.0f) integral = 100.0f;
            if (integral < -100.0f) integral = -100.0f;

            derivative = error - last_error;
            pid_output = Kp * error + Ki * integral + Kd * derivative;

            if (pid_output > output_max) pid_output = output_max;
            if (pid_output < output_min) pid_output = output_min;
        }
        last_error = error;

        heat_on_time = (uint32_t)(pid_output * pwm_period / 100.0f);

        if (pid_output >= output_max - 1.0f)
        {
            heart_on();
            heating_flag = 0;
        }
        else if (pid_output <= output_min + 1.0f)
        {
            heart_off();
            heating_flag = 0;
        }
        else if (heating_flag == 0)
        {
            heating_flag = 1;
            heat_start_time = current_time;
            heart_on();
        }
        else
        {
            if (heating_flag == 1 && (current_time - heat_start_time) >= heat_on_time)
            {
                heart_off();
                heating_flag = 2;
            }
            if ((current_time - heat_start_time) >= pwm_period)
                heating_flag = 0;
        }

        osDelay(100);
    }
}


/**
 * @brief 上电指示灯闪烁
 */
void led_blink(void)
{
    HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_7);
}
