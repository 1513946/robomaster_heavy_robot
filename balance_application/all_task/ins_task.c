#include "ins_task.h"
#include "main.h"
#include "stm32f4xx_hal.h"
#include "can_user.h"
#include "pid.h"
#include "cmsis_os.h"
#include "task.h"
#include "MahonyAHRS.h"
#include "FreeRTOS.h"
#include "math.h"
#define BMI088_BOARD_INSTALL_SPIN_MATRIX    \
    {0.0f, 1.0f, 0.0f},                     \
    {-1.0f, 0.0f, 0.0f},                     \
    {0.0f, 0.0f, 1.0f}                      \


#define IST8310_BOARD_INSTALL_SPIN_MATRIX   \
    {1.0f, 0.0f, 0.0f},                     \
    {0.0f, 1.0f, 0.0f},                     \
    {0.0f, 0.0f, 1.0f}                      \

fp32 ist8310_data[3]={0,0,0};
extern TIM_HandleTypeDef htim10;

static void imu_pwm_set(uint16_t pwm);
static void imu_cali_slove(fp32 gyro[3], fp32 accel[3], fp32 mag[3], bmi088_real_data_t *bmi088, ist8310_real_data_t *ist8310);
static void imu_temp_control(fp32 temp);
static void imu_cmd_spi_dma(void);
void SPI1_DMA_init(uint32_t tx_buf, uint32_t rx_buf, uint16_t num);
void SPI1_DMA_enable(uint32_t tx_buf, uint32_t rx_buf, uint16_t ndtr);
static float wrap_to_pi(float angle);


extern SPI_HandleTypeDef hspi1;
extern DMA_HandleTypeDef hdma_spi1_rx;
extern DMA_HandleTypeDef hdma_spi1_tx;

static TaskHandle_t INS_task_local_handler;

uint8_t gyro_dma_rx_buf[SPI_DMA_GYRO_LENGHT];
uint8_t gyro_dma_tx_buf[SPI_DMA_GYRO_LENGHT] = {0x82,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF};

uint8_t accel_dma_rx_buf[SPI_DMA_ACCEL_LENGHT];
uint8_t accel_dma_tx_buf[SPI_DMA_ACCEL_LENGHT] = {0x92,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF};


uint8_t accel_temp_dma_rx_buf[SPI_DMA_ACCEL_TEMP_LENGHT];
uint8_t accel_temp_dma_tx_buf[SPI_DMA_ACCEL_TEMP_LENGHT] = {0xA2,0xFF,0xFF,0xFF};



volatile uint8_t gyro_update_flag = 0;
volatile uint8_t accel_update_flag = 0;
volatile uint8_t accel_temp_update_flag = 0;
volatile uint8_t mag_update_flag = 0;
volatile uint8_t imu_start_dma_flag = 0;


bmi088_real_data_t bmi088_real_data;
fp32 gyro_scale_factor[3][3] = {BMI088_BOARD_INSTALL_SPIN_MATRIX};
fp32 gyro_offset[3];
fp32 gyro_cali_offset[3];

fp32 accel_scale_factor[3][3] = {BMI088_BOARD_INSTALL_SPIN_MATRIX};
fp32 accel_offset[3];
fp32 accel_cali_offset[3];

ist8310_real_data_t ist8310_real_data;
fp32 mag_scale_factor[3][3] = {IST8310_BOARD_INSTALL_SPIN_MATRIX};
fp32 mag_offset[3];
fp32 mag_cali_offset[3];

static uint8_t first_temperate;
static const fp32 imu_temp_PID[3] = {TEMPERATURE_PID_KP, TEMPERATURE_PID_KI, TEMPERATURE_PID_KD};
pid_type_def imu_temp_pid;

static const float timing_time = 0.001f;   //tast run time , unit s.任务运行的时间 单位 s

/* ==================== 陀螺零偏：上电标定 + 在线观测 ==================== */
/* 不标零偏时 6 轴解算的 yaw 会按零偏匀速漂移，表现出来就是云台自己慢慢转。 */

#define INS_CALI_HEAT_TIMEOUT_MS   60000    /* 等加热到温的最长时间，超时也继续标定 */
#define INS_CALI_SETTLE_MS         1000     /* 到温后再稳定 1s（结温跟上即可） */
#define INS_CALI_SAMPLE_NUM        1500     /* 采集 1500 个静止点，1kHz 约 1.5s */
#define INS_CALI_TIMEOUT_MS        20000    /* 采样超时，超时用已采到的样本 */
#define INS_CALI_MIN_SAMPLE        500      /* 超时验收所需最少样本 */
#define INS_CALI_ACC_TOL           1.5f     /* m/s2，加速度模长偏离 g 超过此值认为在动 */
#define INS_CALI_GYRO_TOL          0.10f    /* rad/s，样本偏离均值超过此值认为在动 */

/* ---- 标定保护：防止把"匀速转动 / 重力下沉"学成零偏 ---- */
#define INS_CALI_GYRO_ABS_MAX      0.06f    /* rad/s，单轴绝对门限，约 3.4 度每秒 */
#define INS_CALI_ECD_PER_SEC       80.0f    /* count/s，关节编码器变化速率门限，约 0.44 度每秒 */
#define INS_CALI_RESULT_MAX_Z      0.01f    /* rad/s，yaw 零偏可信度门限，约 0.57 度每秒 */
#define INS_CALI_RESULT_MAX_XY     0.05f    /* rad/s，pitch/roll 零偏可信度门限 */
#define INS_CALI_RETRY_MAX         3        /* 结果不可信时最多重标次数 */
#define INS_CALI_HARD_TIMEOUT_MS   90000    /* 总超时，到点无论成败都收尾 */

#define INS_BIAS_OBS_WIN           20       /* 每 20ms 统计一次，压编码器量化噪声 */
#define INS_BIAS_OBS_RATE_MAX      0.05f    /* rad/s，关节角速度门限 */
#define INS_BIAS_OBS_GYRO_MAX      0.05f    /* rad/s，世界系角速度门限 */
#define INS_BIAS_OBS_ACC_TOL       0.4f     /* m/s2，加速度门限 */
#define INS_BIAS_OBS_GAIN          0.0015f  /* 每 20ms 修正比例，时间常数约 13s */
#define INS_BIAS_OBS_LIMIT         0.02f    /* rad/s，相对标定值最大修正量 */
#define INS_BIAS_OBS_LIMIT_WIDE    0.05f    /* rad/s，没有可信标定时修正范围 */
#define INS_BIAS_OBS_SIGN          (+1.0f)  /* 关节角速度与陀螺 z 同向为 +1，反向改 -1 */

#define INS_YAW_ECD_TO_RAD         0.0000958738f  /* 9025 编码器 2*PI/65536 */
#define INS_GRAVITY                9.80665f

volatile uint8_t ins_cali_state = INS_CALI_WAIT_HEAT;
volatile uint8_t ins_cali_trusted = 0;
volatile uint8_t ins_bias_obs_active = 0;

static uint32_t ins_boot_tick = 0;
static uint32_t ins_cali_tick = 0;
static uint32_t ins_cali_start_tick = 0;
static uint32_t ins_cali_sample = 0;
static fp32     ins_cali_sum[3] = {0.0f, 0.0f, 0.0f};
static fp32     ins_cali_z_ref = 0.0f;       /* 标定后的零偏基准 */
static fp32     ins_bias_obs_limit = INS_BIAS_OBS_LIMIT;
static uint8_t  ins_cali_retry = 0;
static uint16_t ins_cali_ecd_start = 0;
static uint8_t  ins_cali_ecd_ready = 0;

static uint16_t ins_yaw_ecd_last = 0;
static int32_t  ins_yaw_ecd_delta = 0;
static uint16_t ins_yaw_ecd_n = 0;
static uint32_t ins_yaw_ecd_tick = 0;
static uint8_t  ins_yaw_ecd_ready = 0;

static void INS_gyro_cali_run(void);
static void INS_yaw_bias_observe(void);
static uint8_t INS_accel_is_still(void);
static void INS_cali_reset_window(void);
static void INS_cali_finish(uint8_t trusted);
static uint8_t INS_cali_ecd_moved(void);


void AHRS_init(fp32 quat[4], fp32 accel[3], fp32 mag[3]);
void AHRS_update(fp32 quat[4], fp32 time, fp32 gyro[3], fp32 accel[3], fp32 mag[3]);
void get_angle(fp32 quat[4], fp32 *yaw, fp32 *pitch, fp32 *roll);

//加速度计低通滤波
static fp32 accel_fliter_1[3] = {0.0f, 0.0f, 0.0f};
static fp32 accel_fliter_2[3] = {0.0f, 0.0f, 0.0f};
static fp32 accel_fliter_3[3] = {0.0f, 0.0f, 0.0f};
static const fp32 fliter_num[3] = {1.929454039488895f, -0.93178349823448126f, 0.002329458745586203f};


fp32 INS_gyro[3] = {0.0f, 0.0f, 0.0f};
static fp32 INS_accel[3] = {0.0f, 0.0f, 0.0f};
static fp32 INS_mag[3] = {0.0f, 0.0f, 0.0f};
static fp32 INS_quat[4] = {0.0f, 0.0f, 0.0f, 0.0f};
fp32 INS_angle[3] = {0.0f, 0.0f, 0.0f};      //euler angle, unit rad.欧拉角 单位 radfp32
fp32 yaw=0.0f;
fp32 pitch=0.0f;
fp32 roll=0.0f;
void Imu_Task(void const * argument)
{
	vTaskDelay(INS_TASK_INIT_TIME);
	HAL_TIM_PWM_Start(&htim10, TIM_CHANNEL_1);
	while(BMI088_init())
    {
        vTaskDelay(100);
    }
    while(ist8310_init())
    {
        vTaskDelay(100);
    }
	BMI088_read(bmi088_real_data.gyro, bmi088_real_data.accel, &bmi088_real_data.temp);
	imu_cali_slove(INS_gyro, INS_accel, INS_mag, &bmi088_real_data, &ist8310_real_data);
	pid_init(&imu_temp_pid, PID_POSITION, imu_temp_PID, TEMPERATURE_PID_MAX_OUT, TEMPERATURE_PID_MAX_IOUT);
    AHRS_init(INS_quat, INS_accel, INS_mag);
	accel_fliter_1[0] = accel_fliter_2[0] = accel_fliter_3[0] = INS_accel[0];
    accel_fliter_1[1] = accel_fliter_2[1] = accel_fliter_3[1] = INS_accel[1];
    accel_fliter_1[2] = accel_fliter_2[2] = accel_fliter_3[2] = INS_accel[2];
	INS_task_local_handler = xTaskGetHandle(pcTaskGetName(NULL));
	hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_8;
	if (HAL_SPI_Init(&hspi1) != HAL_OK)
    {
        Error_Handler();
    }
	SPI1_DMA_init((uint32_t)gyro_dma_tx_buf, (uint32_t)gyro_dma_rx_buf, SPI_DMA_GYRO_LENGHT);
    imu_start_dma_flag = 1;//dma传输开始标志
    while (1)
    {
		//等待SPI DMA传输
        while (ulTaskNotifyTake(pdTRUE, portMAX_DELAY) != pdPASS)
        {
			
        }

        if(gyro_update_flag & (1 << IMU_UPDATE_SHFITS))
        {
            gyro_update_flag &= ~(1 << IMU_UPDATE_SHFITS);
            BMI088_gyro_read_over(gyro_dma_rx_buf + BMI088_GYRO_RX_BUF_DATA_OFFSET, bmi088_real_data.gyro);
        }

        if(accel_update_flag & (1 << IMU_UPDATE_SHFITS))
        {
            accel_update_flag &= ~(1 << IMU_UPDATE_SHFITS);
            BMI088_accel_read_over(accel_dma_rx_buf + BMI088_ACCEL_RX_BUF_DATA_OFFSET, bmi088_real_data.accel, &bmi088_real_data.time);

        }

        if(accel_temp_update_flag & (1 << IMU_UPDATE_SHFITS))
        {
            accel_temp_update_flag &= ~(1 << IMU_UPDATE_SHFITS);
            BMI088_temperature_read_over(accel_temp_dma_rx_buf + BMI088_ACCEL_RX_BUF_DATA_OFFSET, &bmi088_real_data.temp);
            imu_temp_control(bmi088_real_data.temp);
        }

        //rotate and zero drift 
        imu_cali_slove(INS_gyro, INS_accel, INS_mag, &bmi088_real_data, &ist8310_real_data);
        /* 零偏标定（上电一次）与在线零偏观测（运行中） */
        INS_gyro_cali_run();
        INS_yaw_bias_observe();


        //加速度计低通滤波
        //accel low-pass filter
        accel_fliter_1[0] = accel_fliter_2[0];
        accel_fliter_2[0] = accel_fliter_3[0];

        accel_fliter_3[0] = accel_fliter_2[0] * fliter_num[0] + accel_fliter_1[0] * fliter_num[1] + INS_accel[0] * fliter_num[2];

        accel_fliter_1[1] = accel_fliter_2[1];
        accel_fliter_2[1] = accel_fliter_3[1];

        accel_fliter_3[1] = accel_fliter_2[1] * fliter_num[0] + accel_fliter_1[1] * fliter_num[1] + INS_accel[1] * fliter_num[2];

        accel_fliter_1[2] = accel_fliter_2[2];
        accel_fliter_2[2] = accel_fliter_3[2];

        accel_fliter_3[2] = accel_fliter_2[2] * fliter_num[0] + accel_fliter_1[2] * fliter_num[1] + INS_accel[2] * fliter_num[2];


        AHRS_update(INS_quat, timing_time, INS_gyro, accel_fliter_3, INS_mag);
        get_angle(INS_quat, INS_angle + INS_YAW_ADDRESS_OFFSET, INS_angle + INS_PITCH_ADDRESS_OFFSET, INS_angle + INS_ROLL_ADDRESS_OFFSET);
		yaw=*(INS_angle + INS_YAW_ADDRESS_OFFSET);
		pitch=*(INS_angle + INS_PITCH_ADDRESS_OFFSET);
		roll=*(INS_angle+ INS_ROLL_ADDRESS_OFFSET);
        //because no use ist8310 and save time, no use
        if(mag_update_flag &= 1 << IMU_DR_SHFITS)
        {
            mag_update_flag &= ~(1<< IMU_DR_SHFITS);
            mag_update_flag |= (1 << IMU_SPI_SHFITS);
//          ist8310_read_mag(ist8310_real_data.mag); 不读取磁力计数值
        }
    }
    
}

void AHRS_init(fp32 quat[4], fp32 accel[3], fp32 mag[3])
{
    quat[0] = 1.0f;
    quat[1] = 0.0f;
    quat[2] = 0.0f;
    quat[3] = 0.0f;

}

void AHRS_update(fp32 quat[4], fp32 time, fp32 gyro[3], fp32 accel[3], fp32 mag[3])//混合磁力计，加速度计，陀螺仪更新四元数
{
    MahonyAHRSupdate(quat, gyro[0], gyro[1], gyro[2], accel[0], accel[1], accel[2], mag[0], mag[1], mag[2]);
}

void get_angle(fp32 q[4], fp32 *yaw, fp32 *pitch, fp32 *roll)
{
    *pitch = asinf(-2.0f * (q[1] * q[3] - q[0] * q[2]));
    *roll = atan2f(2.0f * (q[0] * q[1] + q[2] * q[3]), 2.0f * (q[0] * q[0] + q[3] * q[3]) - 1.0f);
    *yaw = atan2f(2.0f * (q[0] * q[3] + q[1] * q[2]), 2.0f * (q[0] * q[0] + q[1] * q[1]) - 1.0f);
    *yaw = wrap_to_pi(*yaw);   /* yaw 只做限幅，零偏统一由 gyro_offset 消除 */
}

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static float wrap_to_pi(float angle) {
    const float PI = (float)M_PI;     
    const float TWO_PI = 2.0f * PI;   

    //对2π取模，先把角度压缩到 [-2π, 2π) 范围
    float wrapped = fmodf(angle, TWO_PI);

    //调整到 [-π, π] 区间
    if (wrapped > PI) {
        wrapped -= TWO_PI;  
    } else if (wrapped < -PI) {
        wrapped += TWO_PI;  
    }

    return wrapped;
}
static void imu_pwm_set(uint16_t pwm)
{
    __HAL_TIM_SetCompare(&htim10, TIM_CHANNEL_1, pwm);
}

static void imu_cali_slove(fp32 gyro[3], fp32 accel[3], fp32 mag[3], bmi088_real_data_t *bmi088, ist8310_real_data_t *ist8310)
{
    for (uint8_t i = 0; i < 3; i++)
    {
        gyro[i] = bmi088->gyro[0] * gyro_scale_factor[i][0] + bmi088->gyro[1] * gyro_scale_factor[i][1] + bmi088->gyro[2] * gyro_scale_factor[i][2] + gyro_offset[i];
        accel[i] = bmi088->accel[0] * accel_scale_factor[i][0] + bmi088->accel[1] * accel_scale_factor[i][1] + bmi088->accel[2] * accel_scale_factor[i][2] + accel_offset[i];
        mag[i] = ist8310->mag[0] * mag_scale_factor[i][0] + ist8310->mag[1] * mag_scale_factor[i][1] + ist8310->mag[2] * mag_scale_factor[i][2] + mag_offset[i];
    }
}

static uint8_t INS_accel_is_still(void)
{
    fp32 a;

    a = sqrtf(INS_accel[0] * INS_accel[0] + INS_accel[1] * INS_accel[1] + INS_accel[2] * INS_accel[2]);
    if (fabsf(a - INS_GRAVITY) > INS_CALI_ACC_TOL)
    {
        return 0;
    }
    return 1;
}

static void INS_cali_reset_window(void)
{
    ins_cali_sample = 0;
    ins_cali_sum[0] = ins_cali_sum[1] = ins_cali_sum[2] = 0.0f;
    ins_cali_ecd_start = ins_yaw_ecd_last;
    ins_cali_ecd_ready = (uint8_t)((HAL_GetTick() - ins_yaw_ecd_tick) < 50);
}

/**
  * @brief          采样期间关节编码器是否在动
  * @note           陀螺仪绝对门限抓不住"匀速慢转"，编码器能；数据不新鲜时不参与
  */
static uint8_t INS_cali_ecd_moved(void)
{
    int32_t d;
    fp32 limit;

    if ((!ins_cali_ecd_ready) || (ins_cali_sample < 100))
    {
        return 0;
    }
    if (HAL_GetTick() - ins_yaw_ecd_tick > 50)
    {
        return 0;
    }

    d = (int32_t)(int16_t)(ins_yaw_ecd_last - ins_cali_ecd_start);
    if (d < 0)
    {
        d = -d;
    }
    limit = INS_CALI_ECD_PER_SEC * (fp32)ins_cali_sample / 1000.0f;
    return (d > limit) ? 1 : 0;
}

/**
  * @brief          标定收尾
  * @note           不可信时一个字节都不写，宁可保持原值交给在线观测器
  */
static void INS_cali_finish(uint8_t trusted)
{
    uint8_t i;

    if (trusted && (ins_cali_sample > 0))
    {
        /* imu_cali_slove 里是加 gyro_offset，所以补负均值 */
        for (i = 0; i < 3; i++)
        {
            gyro_offset[i] -= ins_cali_sum[i] / (fp32)ins_cali_sample;
        }
        ins_cali_z_ref = gyro_offset[2];
        ins_bias_obs_limit = INS_BIAS_OBS_LIMIT;
        ins_cali_trusted = 1;
    }
    else
    {
        ins_bias_obs_limit = INS_BIAS_OBS_LIMIT_WIDE;
        ins_cali_trusted = 0;
    }

    ins_cali_state = INS_CALI_DONE;
}

/**
  * @brief          上电陀螺零偏标定状态机，1kHz 调用
  * @note           到温后 1s 稳定 + 1.5s 采样，静止判据四道门
  */
static void INS_gyro_cali_run(void)
{
    uint8_t i;
    uint8_t trusted;
    fp32 cand;

    if (ins_boot_tick == 0)
    {
        ins_boot_tick = HAL_GetTick();
    }

    /* 总超时：到点无论成败都收尾，保证观测器能接管 */
    if ((ins_cali_state != INS_CALI_DONE) && (HAL_GetTick() - ins_boot_tick > INS_CALI_HARD_TIMEOUT_MS))
    {
        INS_cali_finish(0);
        return;
    }

    switch (ins_cali_state)
    {
    case INS_CALI_WAIT_HEAT:
        if (first_temperate)
        {
            ins_cali_tick = HAL_GetTick();
            ins_cali_state = INS_CALI_WAIT_SETTLE;
        }
        else if (HAL_GetTick() - ins_boot_tick > INS_CALI_HEAT_TIMEOUT_MS)
        {
            /* 加热异常时退化为常温标定，不让零偏一直空着 */
            ins_cali_tick = HAL_GetTick();
            ins_cali_state = INS_CALI_WAIT_SETTLE;
        }
        break;

    case INS_CALI_WAIT_SETTLE:
        if (HAL_GetTick() - ins_cali_tick >= INS_CALI_SETTLE_MS)
        {
            ins_cali_retry = 0;
            ins_cali_start_tick = HAL_GetTick();
            INS_cali_reset_window();
            ins_cali_tick = HAL_GetTick();
            ins_cali_state = INS_CALI_SAMPLING;
        }
        break;

    case INS_CALI_SAMPLING:
        /* 门限1：任意轴角速度绝对值超限就认为在动 */
        for (i = 0; i < 3; i++)
        {
            if (fabsf(INS_gyro[i]) > INS_CALI_GYRO_ABS_MAX)
            {
                break;
            }
        }
        if ((i < 3) || (!INS_accel_is_still()) || INS_cali_ecd_moved())
        {
            INS_cali_reset_window();
            break;
        }

        /* 门限2：样本偏离当前均值，抓抖动和起停 */
        if (ins_cali_sample >= 100)
        {
            for (i = 0; i < 3; i++)
            {
                if (fabsf(INS_gyro[i] - ins_cali_sum[i] / (fp32)ins_cali_sample) > INS_CALI_GYRO_TOL)
                {
                    break;
                }
            }
            if (i < 3)
            {
                INS_cali_reset_window();
                break;
            }
        }

        ins_cali_sum[0] += INS_gyro[0];
        ins_cali_sum[1] += INS_gyro[1];
        ins_cali_sum[2] += INS_gyro[2];
        ins_cali_sample++;

        if ((ins_cali_sample >= INS_CALI_SAMPLE_NUM) ||
            ((HAL_GetTick() - ins_cali_tick > INS_CALI_TIMEOUT_MS) && (ins_cali_sample >= INS_CALI_MIN_SAMPLE)))
        {
            /* 门限3：结果可信度 */
            trusted = 1;
            for (i = 0; i < 3; i++)
            {
                cand = -ins_cali_sum[i] / (fp32)ins_cali_sample;
                if (i == 2)
                {
                    if (fabsf(cand) > INS_CALI_RESULT_MAX_Z)
                    {
                        trusted = 0;
                    }
                }
                else
                {
                    if (fabsf(cand) > INS_CALI_RESULT_MAX_XY)
                    {
                        trusted = 0;
                    }
                }
            }

            if (trusted)
            {
                INS_cali_finish(1);
            }
            else if (ins_cali_retry < INS_CALI_RETRY_MAX)
            {
                ins_cali_retry++;
                INS_cali_reset_window();
            }
            else
            {
                INS_cali_finish(0);
            }
        }
        break;

    default:
        break;
    }
}

/**
  * @brief          yaw 关节编码器输入，由 gimbal_task 每个控制周期调用
  */
void INS_yaw_ecd_update(uint16_t ecd, uint8_t fresh)
{
    if (!fresh)
    {
        ins_yaw_ecd_ready = 0;
        return;
    }

    if (!ins_yaw_ecd_ready)
    {
        ins_yaw_ecd_last = ecd;
        ins_yaw_ecd_ready = 1;
        ins_yaw_ecd_tick = HAL_GetTick();
        return;
    }

    ins_yaw_ecd_delta += (int32_t)(int16_t)(ecd - ins_yaw_ecd_last);
    ins_yaw_ecd_last = ecd;
    ins_yaw_ecd_n++;
    ins_yaw_ecd_tick = HAL_GetTick();
}

/**
  * @brief          在线零偏观测，1kHz 调用
  * @note           速度环把 INS_gyro 闭环到 0，静止时陀螺仪读数看不出零偏，
  *                 只能用关节编码器的真实角速度作参考
  */
static void INS_yaw_bias_observe(void)
{
    static uint8_t win_cnt = 0;
    static fp32 win_gyro = 0.0f;
    static fp32 win_acc = 0.0f;
    fp32 rate, gz, acc, target;

    if (ins_cali_state != INS_CALI_DONE)
    {
        return;
    }
    if (HAL_GetTick() - ins_yaw_ecd_tick > 20)
    {
        win_cnt = 0;
        win_gyro = 0.0f;
        win_acc = 0.0f;
        ins_yaw_ecd_delta = 0;
        ins_yaw_ecd_n = 0;
        ins_bias_obs_active = 0;
        return;
    }

    win_gyro += INS_gyro[2];
    win_acc += sqrtf(INS_accel[0] * INS_accel[0] + INS_accel[1] * INS_accel[1] + INS_accel[2] * INS_accel[2]);
    win_cnt++;

    if (win_cnt < INS_BIAS_OBS_WIN)
    {
        return;
    }

    if (ins_yaw_ecd_n > 0)
    {
        rate = (fp32)ins_yaw_ecd_delta * INS_YAW_ECD_TO_RAD / ((fp32)ins_yaw_ecd_n * 0.001f);
    }
    else
    {
        rate = 0.0f;
    }
    gz = win_gyro / (fp32)INS_BIAS_OBS_WIN;
    acc = win_acc / (fp32)INS_BIAS_OBS_WIN;

    if ((ins_yaw_ecd_n > 0) && (fabsf(rate) < INS_BIAS_OBS_RATE_MAX) && (fabsf(gz) < INS_BIAS_OBS_GYRO_MAX) &&
        (fabsf(acc - INS_GRAVITY) < INS_BIAS_OBS_ACC_TOL))
    {
        target = gyro_offset[2] + INS_BIAS_OBS_GAIN * (INS_BIAS_OBS_SIGN * rate - gz);
        if (target > ins_cali_z_ref + ins_bias_obs_limit)
        {
            target = ins_cali_z_ref + ins_bias_obs_limit;
        }
        else if (target < ins_cali_z_ref - ins_bias_obs_limit)
        {
            target = ins_cali_z_ref - ins_bias_obs_limit;
        }
        gyro_offset[2] = target;
        ins_bias_obs_active = 1;
    }
    else
    {
        ins_bias_obs_active = 0;
    }

    win_cnt = 0;
    win_gyro = 0.0f;
    win_acc = 0.0f;
    ins_yaw_ecd_delta = 0;
    ins_yaw_ecd_n = 0;
}

static void imu_temp_control(fp32 temp)
{
    uint16_t tempPWM;
    static uint8_t temp_constant_time = 0;
    if (first_temperate)
    {
        pid_calc(&imu_temp_pid, temp, 45);
        if (imu_temp_pid.out < 0.0f)
        {
            imu_temp_pid.out = 0.0f;
        }
        tempPWM = (uint16_t)imu_temp_pid.out;
        imu_pwm_set(tempPWM);
    }
    else
    {
        //在没有达到设置的温度，一直最大功率加热
        //in beginning, max power
        if (temp > 45)
        {
            temp_constant_time++;
            if (temp_constant_time > 200)
            {
                //达到设置温度，将积分项设置为一半最大功率，加速收敛
                //
                first_temperate = 1;
                imu_temp_pid.iout = MPU6500_TEMP_PWM_MAX / 2.0f;
            }
        }

        imu_pwm_set(MPU6500_TEMP_PWM_MAX - 1);
    }
}

void gyro_offset_calc(fp32 gyro_offset[3], fp32 gyro[3], uint16_t *offset_time_count)
{
    if (gyro_offset == NULL || gyro == NULL || offset_time_count == NULL)
    {
        return;
    }

        gyro_offset[0] = gyro_offset[0] - 0.0003f * gyro[0];
        gyro_offset[1] = gyro_offset[1] - 0.0003f * gyro[1];
        gyro_offset[2] = gyro_offset[2] - 0.0003f * gyro[2];
        (*offset_time_count)++;
}

void INS_cali_gyro(fp32 cali_scale[3], fp32 cali_offset[3], uint16_t *time_count)
{
        if( *time_count == 0)
        {
            gyro_offset[0] = gyro_cali_offset[0];
            gyro_offset[1] = gyro_cali_offset[1];
            gyro_offset[2] = gyro_cali_offset[2];
        }
        gyro_offset_calc(gyro_offset, INS_gyro, time_count);

        cali_offset[0] = gyro_offset[0];
        cali_offset[1] = gyro_offset[1];
        cali_offset[2] = gyro_offset[2];
        cali_scale[0] = 1.0f;
        cali_scale[1] = 1.0f;
        cali_scale[2] = 1.0f;

}

void INS_set_cali_gyro(fp32 cali_scale[3], fp32 cali_offset[3])
{
    gyro_cali_offset[0] = cali_offset[0];
    gyro_cali_offset[1] = cali_offset[1];
    gyro_cali_offset[2] = cali_offset[2];
    gyro_offset[0] = gyro_cali_offset[0];
    gyro_offset[1] = gyro_cali_offset[1];
    gyro_offset[2] = gyro_cali_offset[2];
}

const fp32 *get_INS_quat_point(void)
{
    return INS_quat;
}

const fp32 *get_INS_angle_point(void)
{
    return INS_angle;
}

extern const fp32 *get_gyro_data_point(void)
{
    return INS_gyro;
}

extern const fp32 *get_accel_data_point(void)
{
    return INS_accel;
}

extern const fp32 *get_mag_data_point(void)
{
    return INS_mag;
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if(GPIO_Pin == INT1_ACCEL_Pin)
    {
        accel_update_flag |= 1 << IMU_DR_SHFITS;
        accel_temp_update_flag |= 1 << IMU_DR_SHFITS;
        if(imu_start_dma_flag)
        {
            imu_cmd_spi_dma();
        }
    }
    else if(GPIO_Pin == INT1_GYRO_Pin)
    {
        gyro_update_flag |= 1 << IMU_DR_SHFITS;
        if(imu_start_dma_flag)
        {
            imu_cmd_spi_dma();
        }
    }
    else if(GPIO_Pin == IST8310_DRDY_Pin)
    {
        mag_update_flag |= 1 << IMU_DR_SHFITS;
    }
    else if(GPIO_Pin == GPIO_PIN_0)
    {

        //wake up the task
        //唤醒任务
        if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED)
        {
            static BaseType_t xHigherPriorityTaskWoken;
            vTaskNotifyGiveFromISR(INS_task_local_handler, &xHigherPriorityTaskWoken);
            portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
        }

    }


}

static void imu_cmd_spi_dma(void)
{

	//开启陀螺仪的DMA传输
	if( (gyro_update_flag & (1 << IMU_DR_SHFITS) ) && !(hspi1.hdmatx->Instance->CR & DMA_SxCR_EN) && !(hspi1.hdmarx->Instance->CR & DMA_SxCR_EN)
	&& !(accel_update_flag & (1 << IMU_SPI_SHFITS)) && !(accel_temp_update_flag & (1 << IMU_SPI_SHFITS)))
	{
		gyro_update_flag &= ~(1 << IMU_DR_SHFITS);
		gyro_update_flag |= (1 << IMU_SPI_SHFITS);

		HAL_GPIO_WritePin(CS1_GYRO_GPIO_Port, CS1_GYRO_Pin, GPIO_PIN_RESET);
		SPI1_DMA_enable((uint32_t)gyro_dma_tx_buf, (uint32_t)gyro_dma_rx_buf, SPI_DMA_GYRO_LENGHT);
		return;
	}
	//开启加速度计的DMA传输
	if((accel_update_flag & (1 << IMU_DR_SHFITS)) && !(hspi1.hdmatx->Instance->CR & DMA_SxCR_EN) && !(hspi1.hdmarx->Instance->CR & DMA_SxCR_EN)
	&& !(gyro_update_flag & (1 << IMU_SPI_SHFITS)) && !(accel_temp_update_flag & (1 << IMU_SPI_SHFITS)))
	{
		accel_update_flag &= ~(1 << IMU_DR_SHFITS);
		accel_update_flag |= (1 << IMU_SPI_SHFITS);

		HAL_GPIO_WritePin(CS1_ACCEL_GPIO_Port, CS1_ACCEL_Pin, GPIO_PIN_RESET);
		SPI1_DMA_enable((uint32_t)accel_dma_tx_buf, (uint32_t)accel_dma_rx_buf, SPI_DMA_ACCEL_LENGHT);
		return;
	}
	
	if((accel_temp_update_flag & (1 << IMU_DR_SHFITS)) && !(hspi1.hdmatx->Instance->CR & DMA_SxCR_EN) && !(hspi1.hdmarx->Instance->CR & DMA_SxCR_EN)
	&& !(gyro_update_flag & (1 << IMU_SPI_SHFITS)) && !(accel_update_flag & (1 << IMU_SPI_SHFITS)))
	{
		accel_temp_update_flag &= ~(1 << IMU_DR_SHFITS);
		accel_temp_update_flag |= (1 << IMU_SPI_SHFITS);

		HAL_GPIO_WritePin(CS1_ACCEL_GPIO_Port, CS1_ACCEL_Pin, GPIO_PIN_RESET);
		SPI1_DMA_enable((uint32_t)accel_temp_dma_tx_buf, (uint32_t)accel_temp_dma_rx_buf, SPI_DMA_ACCEL_TEMP_LENGHT);
		return;
	}
}


void DMA2_Stream2_IRQHandler(void)
{

    if(__HAL_DMA_GET_FLAG(hspi1.hdmarx, __HAL_DMA_GET_TC_FLAG_INDEX(hspi1.hdmarx)) != RESET)
    {
        __HAL_DMA_CLEAR_FLAG(hspi1.hdmarx, __HAL_DMA_GET_TC_FLAG_INDEX(hspi1.hdmarx));

        //gyro read over
        //陀螺仪读取完毕
        if(gyro_update_flag & (1 << IMU_SPI_SHFITS))
        {
            gyro_update_flag &= ~(1 << IMU_SPI_SHFITS); 
            gyro_update_flag |= (1 << IMU_UPDATE_SHFITS);

            HAL_GPIO_WritePin(CS1_GYRO_GPIO_Port, CS1_GYRO_Pin, GPIO_PIN_SET);
            
        }

        //accel read over
        //加速度计读取完毕
        if(accel_update_flag & (1 << IMU_SPI_SHFITS))
        {
            accel_update_flag &= ~(1 << IMU_SPI_SHFITS);
            accel_update_flag |= (1 << IMU_UPDATE_SHFITS);

            HAL_GPIO_WritePin(CS1_ACCEL_GPIO_Port, CS1_ACCEL_Pin, GPIO_PIN_SET);
        }
        //temperature read over
        //温度读取完毕
        if(accel_temp_update_flag & (1 << IMU_SPI_SHFITS))
        {
            accel_temp_update_flag &= ~(1 << IMU_SPI_SHFITS);
            accel_temp_update_flag |= (1 << IMU_UPDATE_SHFITS);

            HAL_GPIO_WritePin(CS1_ACCEL_GPIO_Port, CS1_ACCEL_Pin, GPIO_PIN_SET);
        }

        imu_cmd_spi_dma();

        if(gyro_update_flag & (1 << IMU_UPDATE_SHFITS))
        {
            __HAL_GPIO_EXTI_GENERATE_SWIT(GPIO_PIN_0);
        }
    }
}

void SPI1_DMA_init(uint32_t tx_buf, uint32_t rx_buf, uint16_t num)
{
    SET_BIT(hspi1.Instance->CR2, SPI_CR2_TXDMAEN);
    SET_BIT(hspi1.Instance->CR2, SPI_CR2_RXDMAEN);

    __HAL_SPI_ENABLE(&hspi1);


    //disable DMA
    //失效DMA
    __HAL_DMA_DISABLE(&hdma_spi1_rx);
    
    while(hdma_spi1_rx.Instance->CR & DMA_SxCR_EN)
    {
        __HAL_DMA_DISABLE(&hdma_spi1_rx);
    }

    __HAL_DMA_CLEAR_FLAG(&hdma_spi1_rx, DMA_LISR_TCIF2);

    hdma_spi1_rx.Instance->PAR = (uint32_t) & (SPI1->DR);
    //memory buffer 1
    //内存缓冲区1
    hdma_spi1_rx.Instance->M0AR = (uint32_t)(rx_buf);
    //data length
    //数据长度
    __HAL_DMA_SET_COUNTER(&hdma_spi1_rx, num);

    __HAL_DMA_ENABLE_IT(&hdma_spi1_rx, DMA_IT_TC);


    //disable DMA
    //失效DMA
    __HAL_DMA_DISABLE(&hdma_spi1_tx);
    
    while(hdma_spi1_tx.Instance->CR & DMA_SxCR_EN)
    {
        __HAL_DMA_DISABLE(&hdma_spi1_tx);
    }


    __HAL_DMA_CLEAR_FLAG(&hdma_spi1_tx, DMA_LISR_TCIF3);

    hdma_spi1_tx.Instance->PAR = (uint32_t) & (SPI1->DR);
    //memory buffer 1
    //内存缓冲区1
    hdma_spi1_tx.Instance->M0AR = (uint32_t)(tx_buf);
    //data length
    //数据长度
    __HAL_DMA_SET_COUNTER(&hdma_spi1_tx, num);


}

void SPI1_DMA_enable(uint32_t tx_buf, uint32_t rx_buf, uint16_t ndtr)
{
    //disable DMA
    //失效DMA
    __HAL_DMA_DISABLE(&hdma_spi1_rx);
    __HAL_DMA_DISABLE(&hdma_spi1_tx);
    while(hdma_spi1_rx.Instance->CR & DMA_SxCR_EN)
    {
        __HAL_DMA_DISABLE(&hdma_spi1_rx);
    }
    while(hdma_spi1_tx.Instance->CR & DMA_SxCR_EN)
    {
        __HAL_DMA_DISABLE(&hdma_spi1_tx);
    }
    //clear flag
    //清除标志位
    __HAL_DMA_CLEAR_FLAG (hspi1.hdmarx, __HAL_DMA_GET_TC_FLAG_INDEX(hspi1.hdmarx));
    __HAL_DMA_CLEAR_FLAG (hspi1.hdmarx, __HAL_DMA_GET_HT_FLAG_INDEX(hspi1.hdmarx));
    __HAL_DMA_CLEAR_FLAG (hspi1.hdmarx, __HAL_DMA_GET_TE_FLAG_INDEX(hspi1.hdmarx));
    __HAL_DMA_CLEAR_FLAG (hspi1.hdmarx, __HAL_DMA_GET_DME_FLAG_INDEX(hspi1.hdmarx));
    __HAL_DMA_CLEAR_FLAG (hspi1.hdmarx, __HAL_DMA_GET_FE_FLAG_INDEX(hspi1.hdmarx));

    __HAL_DMA_CLEAR_FLAG (hspi1.hdmatx, __HAL_DMA_GET_TC_FLAG_INDEX(hspi1.hdmatx));
    __HAL_DMA_CLEAR_FLAG (hspi1.hdmatx, __HAL_DMA_GET_HT_FLAG_INDEX(hspi1.hdmatx));
    __HAL_DMA_CLEAR_FLAG (hspi1.hdmatx, __HAL_DMA_GET_TE_FLAG_INDEX(hspi1.hdmatx));
    __HAL_DMA_CLEAR_FLAG (hspi1.hdmatx, __HAL_DMA_GET_DME_FLAG_INDEX(hspi1.hdmatx));
    __HAL_DMA_CLEAR_FLAG (hspi1.hdmatx, __HAL_DMA_GET_FE_FLAG_INDEX(hspi1.hdmatx));
    //set memory address
    //设置数据地址
    hdma_spi1_rx.Instance->M0AR = rx_buf;
    hdma_spi1_tx.Instance->M0AR = tx_buf;
    //set data length
    //设置数据长度
    __HAL_DMA_SET_COUNTER(&hdma_spi1_rx, ndtr);
    __HAL_DMA_SET_COUNTER(&hdma_spi1_tx, ndtr);
    //enable DMA
    //使能DMA
    __HAL_DMA_ENABLE(&hdma_spi1_rx);
    __HAL_DMA_ENABLE(&hdma_spi1_tx);
}
