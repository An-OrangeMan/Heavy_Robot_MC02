#include "INS_task.h"
#include "BMI088driver.h"
#include "cmsis_os.h"
#include "task.h"
static volatile fp32 yaw_rate;
static volatile uint32_t last_ok;
static volatile bool_t ready;
void INS_feedback(feedback_t *f)
{
    f->gyro_z = yaw_rate;
    f->imu_ok = ready && f->now - last_ok < 10u;
}
void INS_task(void const *arg)
{
    fp32 gyro[3] = {0}, acc[3], temp, bias = 0;
    unsigned samples = 0;
    (void)arg;
    if (BMI088_init() != 0)
    {
        for (;;)
            osDelay(1000);
    }
    for (;;)
    {
        gyro[2] = 1000;
        BMI088_read(gyro, acc, &temp);
        if (fabsf(gyro[2]) < 36.0f)
        {
            if (samples < 500)
            {
                if (fabsf(gyro[2]) > 0.08f)
                {
                    samples = 0;
                    bias = 0;
                }
                else
                {
                    bias += gyro[2] / 500.0f;
                    samples++;
                }
            }
            else
            {
                taskENTER_CRITICAL();
                yaw_rate = IMU_Z_SIGN * (gyro[2] - bias);
                last_ok = HAL_GetTick();
                ready = 1;
                taskEXIT_CRITICAL();
            }
        }
        else
            ready = 0;
        osDelay(2);
    }
}
