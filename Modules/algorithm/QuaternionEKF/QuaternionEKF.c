/**
 ******************************************************************************
 * @file    QuaternionEKF.c
 * @author  Wang Hongxi
 * @version V1.2.0
 * @date    2022/3/8
 * @brief   attitude update with gyro bias estimate and chi-square test
 ******************************************************************************
 * @attention
 * 1st order LPF transfer function:
 *     1
 *  ———————
 *  as + 1
 * 
 ******************************************************************************
 */
#include "QuaternionEKF.h"

#include <string.h>

QEKF_INS_t QEKF_INS;

static const float kGravity = 9.81f;
static const float kAccelNormSoftLimit = 0.35f;    // m/s^2
static const float kAccelNormHardLimit = 1.5f;     // m/s^2
static const float kAccelJerkSoftLimit = 200.0f;    // m/s^3
static const float kAccelJerkHardLimit = 800.0f;    // m/s^3
static const float kAccelRecoveryTime = 0.04f;      // s
static const float kInnovationRecoveryTime = 0.05f;
static const float kReferencePeriod = 0.001f;
static const float kRadiansToDegrees = 57.295779513f;
static const float kMinHeadingProjectionSquared = 0.03015369f;  // cos²(80°)

static float last_accel[3];
static float accel_disturbance;
static float accel_trust;
static uint8_t accel_initialized;
static uint8_t accel_seen;
static uint8_t accel_measurement_ready;
static uint8_t euler_feedback_valid;
static float accel_period;
static float accel_error_time;
#ifdef INS_BMI088_BENCH
static uint32_t accel_observations;
static uint32_t accel_corrections;
#endif

const float IMU_QuaternionEKF_F[36] = {1, 0, 0, 0, 0, 0,
                                       0, 1, 0, 0, 0, 0,
                                       0, 0, 1, 0, 0, 0,
                                       0, 0, 0, 1, 0, 0,
                                       0, 0, 0, 0, 1, 0,
                                       0, 0, 0, 0, 0, 1};
float IMU_QuaternionEKF_P[36] = {100000, 0.1, 0.1, 0.1, 0.1, 0.1,
                                 0.1, 100000, 0.1, 0.1, 0.1, 0.1,
                                 0.1, 0.1, 100000, 0.1, 0.1, 0.1,
                                 0.1, 0.1, 0.1, 100000, 0.1, 0.1,
                                 0.1, 0.1, 0.1, 0.1, 100, 0.1,
                                 0.1, 0.1, 0.1, 0.1, 0.1, 100};
float IMU_QuaternionEKF_K[18];
float IMU_QuaternionEKF_H[18];

static uint8_t NormalizeQuaternion(float q[4]);
static void GravityDirection(const float q[4], float gravity[3]);
static void UpdateAccelerometer(const float accel[3], float dt, float age);
static void PublishEulerAngles(void);
static float WrapDegrees(float angle);
static void IMU_QuaternionEKF_Observe(KalmanFilter_t *kf);
static void IMU_QuaternionEKF_F_Linearization_P_Fading(KalmanFilter_t *kf);
static void IMU_QuaternionEKF_SetH(KalmanFilter_t *kf);
static void IMU_QuaternionEKF_xhatUpdate(KalmanFilter_t *kf);

/**
 * @brief Quaternion EKF initialization and some reference value
 * @param[in] process_noise1 quaternion process noise    10
 * @param[in] process_noise2 gyro bias process noise     0.001
 * @param[in] measure_noise  accel measure noise         1000000
 * @param[in] lambda         fading coefficient          0.9996
 * @param[in] lpf            lowpass filter coefficient  0
 */
void IMU_QuaternionEKF_Init(float* init_quaternion,float process_noise1, float process_noise2, float measure_noise, float lambda, float lpf)
{
    QEKF_INS.Initialized = 1;
    QEKF_INS.Q1 = process_noise1;
    QEKF_INS.Q2 = process_noise2;
    QEKF_INS.R = measure_noise;
    QEKF_INS.ChiSquareTestThreshold = 1e-8;
    QEKF_INS.ConvergeFlag = 0;
    QEKF_INS.ErrorCount = 0;
    QEKF_INS.UpdateCount = 0;
#ifdef INS_BMI088_BENCH
    accel_observations = 0;
    accel_corrections = 0;
#endif
    QEKF_INS.YawRoundCount = 0;
    QEKF_INS.YawAngleLast = 0.0f;
    QEKF_INS.YawTotalAngle = 0.0f;
    euler_feedback_valid = 0;
    memset(QEKF_INS.GyroBias, 0, sizeof(QEKF_INS.GyroBias));
    accel_initialized = 0;
    accel_seen = 0;
    accel_error_time = 0.0f;
    accel_disturbance = 0.0f;
    accel_trust = 0.0f;
    if (lambda <= 0.0f || lambda > 1.0f)
    {
        lambda = 1;
    }
    QEKF_INS.lambda = lambda;
    QEKF_INS.accLPFcoef = lpf;

    // 初始化矩阵维度信息
    Kalman_Filter_Init(&QEKF_INS.IMU_QuaternionEKF, 6, 0, 3);
    Matrix_Init(&QEKF_INS.ChiSquare, 1, 1, (float *)QEKF_INS.ChiSquare_Data);

    // 姿态初始化
    memcpy(QEKF_INS.IMU_QuaternionEKF.xhat_data, init_quaternion, sizeof(QEKF_INS.q));
    if (!NormalizeQuaternion(QEKF_INS.IMU_QuaternionEKF.xhat_data))
    {
        QEKF_INS.IMU_QuaternionEKF.xhat_data[0] = 1.0f;
        memset(&QEKF_INS.IMU_QuaternionEKF.xhat_data[1], 0, 3 * sizeof(float));
    }
    memcpy(QEKF_INS.q, QEKF_INS.IMU_QuaternionEKF.xhat_data, sizeof(QEKF_INS.q));
    PublishEulerAngles();

    // 自定义函数初始化,用于扩展或增加kf的基础功能
    QEKF_INS.IMU_QuaternionEKF.User_Func0_f = IMU_QuaternionEKF_Observe;
    QEKF_INS.IMU_QuaternionEKF.User_Func1_f = IMU_QuaternionEKF_F_Linearization_P_Fading;
    QEKF_INS.IMU_QuaternionEKF.User_Func2_f = IMU_QuaternionEKF_SetH;
    QEKF_INS.IMU_QuaternionEKF.User_Func3_f = IMU_QuaternionEKF_xhatUpdate;

    // 量测更新回调负责增益、后验状态和协方差。
    QEKF_INS.IMU_QuaternionEKF.SkipEq3 = TRUE;
    QEKF_INS.IMU_QuaternionEKF.SkipEq4 = TRUE;
    QEKF_INS.IMU_QuaternionEKF.SkipEq5 = TRUE;

    memcpy(QEKF_INS.IMU_QuaternionEKF.F_data, IMU_QuaternionEKF_F, sizeof(IMU_QuaternionEKF_F));
    memcpy(QEKF_INS.IMU_QuaternionEKF.P_data, IMU_QuaternionEKF_P, sizeof(IMU_QuaternionEKF_P));
}

/**
 * @brief Quaternion EKF update
 * @param[in]       gyro x y z in rad/s
 * @param[in]       accel x y z in m/s²
 * @param[in]       update period in s
 */
void IMU_QuaternionEKF_Update(float gx, float gy, float gz, float ax, float ay, float az, float dt)
{
    const float gyro[3] = {gx, gy, gz};
    const float accel[3] = {ax, ay, az};
    IMU_QuaternionEKF_UpdateTimed(gyro, dt, accel, dt, 0.0f);
}

void IMU_QuaternionEKF_UpdateTimed(const float gyro[3], float dt, const float accel[3],
                                   float accel_dt, float accel_age)
{
    if (!(dt > 0.0f))
    {
        return;
    }

    /*   F, number with * represent vals to be set
     0      1*     2*     3*     4     5
     6*     7      8*     9*    10    11
    12*    13*    14     15*    16    17
    18*    19*    20*    21     22    23
    24     25     26     27     28    29
    30     31     32     33     34    35
    */
    QEKF_INS.dt = dt;

    float gravity[3];
    GravityDirection(QEKF_INS.q, gravity);
    // EKF 的在线零偏只修正重力可观测的分量，避免倾斜时 XY 零偏估计改变竖直轴角速度。
    float vertical_bias = QEKF_INS.GyroBias[0] * gravity[0] + QEKF_INS.GyroBias[1] * gravity[1];
    QEKF_INS.Gyro[0] = gyro[0] - QEKF_INS.GyroBias[0] + vertical_bias * gravity[0];
    QEKF_INS.Gyro[1] = gyro[1] - QEKF_INS.GyroBias[1] + vertical_bias * gravity[1];
    QEKF_INS.Gyro[2] = gyro[2] + vertical_bias * gravity[2];

    // set F
    float halfgxdt = 0.5f * QEKF_INS.Gyro[0] * dt;
    float halfgydt = 0.5f * QEKF_INS.Gyro[1] * dt;
    float halfgzdt = 0.5f * QEKF_INS.Gyro[2] * dt;

    // 此部分设定状态转移矩阵F的左上角部分 4x4子矩阵,即0.5(Ohm-Ohm^bias)*deltaT,右下角有一个2x2单位阵已经初始化好了
    // 注意在predict步F的右上角是4x2的零矩阵,因此每次predict的时候都会调用memcpy用单位阵覆盖前一轮线性化后的矩阵
    memcpy(QEKF_INS.IMU_QuaternionEKF.F_data, IMU_QuaternionEKF_F, sizeof(IMU_QuaternionEKF_F));

    QEKF_INS.IMU_QuaternionEKF.F_data[1] = -halfgxdt;
    QEKF_INS.IMU_QuaternionEKF.F_data[2] = -halfgydt;
    QEKF_INS.IMU_QuaternionEKF.F_data[3] = -halfgzdt;

    QEKF_INS.IMU_QuaternionEKF.F_data[6] = halfgxdt;
    QEKF_INS.IMU_QuaternionEKF.F_data[8] = halfgzdt;
    QEKF_INS.IMU_QuaternionEKF.F_data[9] = -halfgydt;

    QEKF_INS.IMU_QuaternionEKF.F_data[12] = halfgydt;
    QEKF_INS.IMU_QuaternionEKF.F_data[13] = -halfgzdt;
    QEKF_INS.IMU_QuaternionEKF.F_data[15] = halfgxdt;

    QEKF_INS.IMU_QuaternionEKF.F_data[18] = halfgzdt;
    QEKF_INS.IMU_QuaternionEKF.F_data[19] = halfgydt;
    QEKF_INS.IMU_QuaternionEKF.F_data[20] = -halfgxdt;

    accel_measurement_ready = accel != NULL && accel_dt > 0.0f;
    if (accel_measurement_ready)
    {
        accel_period = accel_dt;
        UpdateAccelerometer(accel, accel_dt, accel_age);
#ifdef INS_BMI088_BENCH
        accel_observations++;
#endif
    }

    // set Q R,过程噪声和观测噪声矩阵
    QEKF_INS.IMU_QuaternionEKF.Q_data[0] = QEKF_INS.Q1 * QEKF_INS.dt;
    QEKF_INS.IMU_QuaternionEKF.Q_data[7] = QEKF_INS.Q1 * QEKF_INS.dt;
    QEKF_INS.IMU_QuaternionEKF.Q_data[14] = QEKF_INS.Q1 * QEKF_INS.dt;
    QEKF_INS.IMU_QuaternionEKF.Q_data[21] = QEKF_INS.Q1 * QEKF_INS.dt;
    QEKF_INS.IMU_QuaternionEKF.Q_data[28] = QEKF_INS.Q2 * QEKF_INS.dt;
    QEKF_INS.IMU_QuaternionEKF.Q_data[35] = QEKF_INS.Q2 * QEKF_INS.dt;
    if (accel_measurement_ready)
    {
        // 保持单位时间内的重力观测权重。漏掉样本时不提高单次观测的权重。
        float measurement_noise = QEKF_INS.R * (kReferencePeriod / fminf(accel_period, kReferencePeriod));
        QEKF_INS.IMU_QuaternionEKF.R_data[0] = measurement_noise;
        QEKF_INS.IMU_QuaternionEKF.R_data[4] = measurement_noise;
        QEKF_INS.IMU_QuaternionEKF.R_data[8] = measurement_noise;
    }

    // 调用kalman_filter.c封装好的函数,注意几个User_Funcx_f的调用
    Kalman_Filter_Update(&QEKF_INS.IMU_QuaternionEKF);

    // 获取融合后的数据,包括四元数和xy零飘值
    QEKF_INS.q[0] = QEKF_INS.IMU_QuaternionEKF.FilteredValue[0];
    QEKF_INS.q[1] = QEKF_INS.IMU_QuaternionEKF.FilteredValue[1];
    QEKF_INS.q[2] = QEKF_INS.IMU_QuaternionEKF.FilteredValue[2];
    QEKF_INS.q[3] = QEKF_INS.IMU_QuaternionEKF.FilteredValue[3];
    QEKF_INS.GyroBias[0] = QEKF_INS.IMU_QuaternionEKF.FilteredValue[4];
    QEKF_INS.GyroBias[1] = QEKF_INS.IMU_QuaternionEKF.FilteredValue[5];
    QEKF_INS.GyroBias[2] = 0; // 大部分时候z轴通天,无法观测yaw的漂移

    PublishEulerAngles();
    QEKF_INS.UpdateCount++;
}

static void PublishEulerAngles(void)
{
    float angles[3];
    IMU_QuaternionToEuler(QEKF_INS.q, angles);
    QEKF_INS.Yaw = angles[0];
    QEKF_INS.Pitch = angles[1];
    QEKF_INS.Roll = angles[2];

    // 旧版接口按每帧 Yaw 的 ±180° 换周更新圈数。
    float yaw_delta = QEKF_INS.Yaw - QEKF_INS.YawAngleLast;
    if (yaw_delta > 180.0f)
    {
        QEKF_INS.YawRoundCount--;
    }
    else if (yaw_delta < -180.0f)
    {
        QEKF_INS.YawRoundCount++;
    }
    QEKF_INS.YawTotalAngle = 360.0f * QEKF_INS.YawRoundCount + QEKF_INS.Yaw;
    QEKF_INS.YawAngleLast = QEKF_INS.Yaw;

    // 在欧拉奇点和 Pitch 的 ±180° 换周前留出余量，使用迟滞防止反馈频繁使能。
    float max_roll = euler_feedback_valid ? 80.0f : 75.0f;
    float max_pitch = euler_feedback_valid ? 170.0f : 165.0f;
    euler_feedback_valid = fabsf(QEKF_INS.Roll) < max_roll && fabsf(QEKF_INS.Pitch) < max_pitch;
}

uint8_t IMU_QuaternionEKF_EulerFeedbackValid(void)
{
    return euler_feedback_valid;
}

#ifdef INS_BMI088_BENCH
void IMU_QuaternionEKF_GetAccelCounts(uint32_t *observations, uint32_t *corrections)
{
    if (observations != NULL)
    {
        *observations = accel_observations;
    }
    if (corrections != NULL)
    {
        *corrections = accel_corrections;
    }
}
#endif

/**
 * @brief 用于更新线性化后的状态转移矩阵F右上角的一个4x2分块矩阵,稍后用于协方差矩阵P的更新;
 *        并对零漂的方差进行限制,防止过度收敛并限幅防止发散
 *
 * @param kf
 */
static void IMU_QuaternionEKF_F_Linearization_P_Fading(KalmanFilter_t *kf)
{
    if (!NormalizeQuaternion(kf->xhatminus_data))
    {
        memcpy(kf->xhatminus_data, kf->xhat_data, sizeof(QEKF_INS.q));
    }
    float q0 = kf->xhatminus_data[0];
    float q1 = kf->xhatminus_data[1];
    float q2 = kf->xhatminus_data[2];
    float q3 = kf->xhatminus_data[3];
    /*  F, number with * represent vals to be set
     0     1     2     3     4*     5*
     6     7     8     9    10*    11*
    12    13    14    15    16*    17*
    18    19    20    21    22*    23*
    24    25    26    27    28     29
    30    31    32    33    34     35
    */
    // set F
    float gravity[3];
    GravityDirection(kf->xhatminus_data, gravity);
    const float bias_derivative_x[4] = {q1, -q0, -q3, q2};
    const float bias_derivative_y[4] = {q2, q3, -q0, -q1};
    const float yaw_tangent[4] = {-q3, -q2, q1, q0};
    float half_dt = 0.5f * QEKF_INS.dt;
    for (uint8_t i = 0; i < 4; ++i)
    {
        // 与陀螺零偏的重力平面投影使用同一线性化。
        kf->F_data[i * 6 + 4] = half_dt * (bias_derivative_x[i] + gravity[0] * yaw_tangent[i]);
        kf->F_data[i * 6 + 5] = half_dt * (bias_derivative_y[i] + gravity[1] * yaw_tangent[i]);
    }

    // fading filter,防止零飘参数过度收敛
    // lambda 的配置以 1 ms 为基准。按实际预测间隔换算一阶渐消量。
    float fading = 1.0f + (1.0f / QEKF_INS.lambda - 1.0f) * QEKF_INS.dt / kReferencePeriod;
    kf->P_data[28] *= fading;
    kf->P_data[35] *= fading;

    // 限幅,防止发散
    if (kf->P_data[28] > 10000)
    {
        kf->P_data[28] = 10000;
    }
    if (kf->P_data[35] > 10000)
    {
        kf->P_data[35] = 10000;
    }
}

/**
 * @brief 在工作点处计算观测函数h(x)的Jacobi矩阵H
 *
 * @param kf
 */
static void IMU_QuaternionEKF_SetH(KalmanFilter_t *kf)
{
    if (!accel_measurement_ready || !(accel_trust > 0.0f))
    {
        return;
    }
    static float doubleq0, doubleq1, doubleq2, doubleq3;
    /* H
     0     1     2     3     4     5
     6     7     8     9    10    11
    12    13    14    15    16    17
    last two cols are zero
    */
    // set H
    doubleq0 = 2 * kf->xhatminus_data[0];
    doubleq1 = 2 * kf->xhatminus_data[1];
    doubleq2 = 2 * kf->xhatminus_data[2];
    doubleq3 = 2 * kf->xhatminus_data[3];

    memset(kf->H_data, 0, sizeof_float * kf->zSize * kf->xhatSize);

    kf->H_data[0] = -doubleq2;
    kf->H_data[1] = doubleq3;
    kf->H_data[2] = -doubleq0;
    kf->H_data[3] = doubleq1;

    kf->H_data[6] = doubleq1;
    kf->H_data[7] = doubleq0;
    kf->H_data[8] = doubleq3;
    kf->H_data[9] = doubleq2;

    kf->H_data[12] = doubleq0;
    kf->H_data[13] = -doubleq1;
    kf->H_data[14] = -doubleq2;
    kf->H_data[15] = doubleq3;
}

static void UsePrediction(KalmanFilter_t *kf)
{
    memcpy(kf->xhat_data, kf->xhatminus_data, sizeof_float * kf->xhatSize);
    memcpy(kf->P_data, kf->Pminus_data, sizeof_float * kf->xhatSize * kf->xhatSize);
    QEKF_INS.AdaptiveGainScale = 0.0f;
}

static void UpdateCovariance(KalmanFilter_t *kf, const mat *innovation_covariance)
{
    // Joseph 形式的展开式，使用实际施加的 K：P = P' - KHP' - (KHP')ᵀ + KSKᵀ。
    kf->temp_matrix.numRows = kf->H.numRows;
    kf->temp_matrix.numCols = kf->Pminus.numCols;
    Matrix_Multiply(&kf->H, &kf->Pminus, &kf->temp_matrix);
    kf->temp_matrix1.numRows = kf->K.numRows;
    kf->temp_matrix1.numCols = innovation_covariance->numCols;
    Matrix_Multiply(&kf->K, innovation_covariance, &kf->temp_matrix1);

    for (uint8_t i = 0; i < kf->xhatSize; ++i)
    {
        for (uint8_t j = i; j < kf->xhatSize; ++j)
        {
            float covariance = 0.5f * (kf->Pminus_data[i * kf->xhatSize + j] +
                                       kf->Pminus_data[j * kf->xhatSize + i]);
            for (uint8_t k = 0; k < kf->zSize; ++k)
            {
                float gain_i = kf->K_data[i * kf->zSize + k];
                float gain_j = kf->K_data[j * kf->zSize + k];
                covariance -= gain_i * kf->temp_matrix_data[k * kf->xhatSize + j];
                covariance -= gain_j * kf->temp_matrix_data[k * kf->xhatSize + i];
                covariance += kf->temp_matrix_data1[i * kf->zSize + k] * gain_j;
            }
            kf->P_data[i * kf->xhatSize + j] = covariance;
            kf->P_data[j * kf->xhatSize + i] = covariance;
        }
    }
}

/**
 * @brief 利用观测值和先验估计得到最优的后验估计
 *        加入了卡方检验以判断融合加速度的条件是否满足
 *        同时引入发散保护保证恶劣工况下的必要量测更新
 *
 * @param kf
 */
static void IMU_QuaternionEKF_xhatUpdate(KalmanFilter_t *kf)
{
    if (!accel_measurement_ready)
    {
        UsePrediction(kf);
        return;
    }
    if (!(accel_trust > 0.0f))
    {
        QEKF_INS.ErrorCount = 0;
        accel_error_time = 0.0f;
        UsePrediction(kf);
        return;
    }

    kf->MatStatus = Matrix_Transpose(&kf->H, &kf->HT); // z|x => x|z
    kf->temp_matrix.numRows = kf->H.numRows;
    kf->temp_matrix.numCols = kf->Pminus.numCols;
    kf->MatStatus = Matrix_Multiply(&kf->H, &kf->Pminus, &kf->temp_matrix); // temp_matrix = H·P'(k)
    kf->temp_matrix1.numRows = kf->temp_matrix.numRows;
    kf->temp_matrix1.numCols = kf->HT.numCols;
    kf->MatStatus = Matrix_Multiply(&kf->temp_matrix, &kf->HT, &kf->temp_matrix1); // temp_matrix1 = H·P'(k)·HT
    kf->S.numRows = kf->R.numRows;
    kf->S.numCols = kf->R.numCols;
    kf->MatStatus = Matrix_Add(&kf->temp_matrix1, &kf->R, &kf->S); // S = H P'(k) HT + R
    // CMSIS 矩阵求逆可覆盖输入矩阵，保留 S 供协方差更新使用。
    float innovation_data[9];
    memcpy(innovation_data, kf->S_data, sizeof(innovation_data));
    mat innovation_covariance = {.numRows = 3, .numCols = 3, .pData = innovation_data};
    kf->MatStatus = Matrix_Inverse(&kf->S, &kf->temp_matrix1);     // temp_matrix1 = inv(H·P'(k)·HT + R)
    if (kf->MatStatus != ARM_MATH_SUCCESS)
    {
        QEKF_INS.ErrorCount = 0;
        accel_error_time = 0.0f;
        UsePrediction(kf);
        return;
    }

    float q0 = kf->xhatminus_data[0];
    float q1 = kf->xhatminus_data[1];
    float q2 = kf->xhatminus_data[2];
    float q3 = kf->xhatminus_data[3];

    kf->temp_vector.numRows = kf->H.numRows;
    kf->temp_vector.numCols = 1;
    // 计算预测得到的重力加速度方向(通过姿态获取的)
    GravityDirection(kf->xhatminus_data, kf->temp_vector_data); // temp_vector = h(xhat'(k))

    // 计算预测值和各个轴的方向余弦
    for (uint8_t i = 0; i < 3; ++i)
    {
        QEKF_INS.OrientationCosine[i] = acosf(fminf(1.0f, fabsf(kf->temp_vector_data[i])));
    }

    // 利用加速度计数据修正
    kf->temp_vector1.numRows = kf->z.numRows;
    kf->temp_vector1.numCols = 1;
    kf->MatStatus = Matrix_Subtract(&kf->z, &kf->temp_vector, &kf->temp_vector1); // temp_vector1 = z(k) - h(xhat'(k))

    // chi-square test,卡方检验
    kf->temp_matrix.numRows = kf->temp_vector1.numRows;
    kf->temp_matrix.numCols = 1;
    kf->MatStatus = Matrix_Multiply(&kf->temp_matrix1, &kf->temp_vector1, &kf->temp_matrix); // temp_matrix = inv(H·P'(k)·HT + R)·(z(k) - h(xhat'(k)))
    kf->temp_vector.numRows = 1;
    kf->temp_vector.numCols = kf->temp_vector1.numRows;
    kf->MatStatus = Matrix_Transpose(&kf->temp_vector1, &kf->temp_vector); // temp_vector = z(k) - h(xhat'(k))'
    kf->MatStatus = Matrix_Multiply(&kf->temp_vector, &kf->temp_matrix, &QEKF_INS.ChiSquare);
    // rk is small,filter converged/converging
    float chi_square = QEKF_INS.ChiSquare_Data[0] * (kReferencePeriod / fminf(accel_period, kReferencePeriod));
    float chi_square_threshold = QEKF_INS.ChiSquareTestThreshold;
    if (accel_trust >= 0.9f && chi_square < 0.5f * chi_square_threshold)
    {
        QEKF_INS.ConvergeFlag = 1;
    }
    // rk is bigger than thre but once converged
    if (chi_square > chi_square_threshold && QEKF_INS.ConvergeFlag)
    {
        QEKF_INS.ErrorCount = QEKF_INS.StableFlag ? QEKF_INS.ErrorCount + 1 : 0;
        accel_error_time = QEKF_INS.StableFlag ? accel_error_time + fminf(accel_period, 0.002f) : 0.0f;
        if (accel_error_time < kInnovationRecoveryTime)
        {
            UsePrediction(kf);
            return;
        }
        // 连续可信的静止观测与姿态预测不符时，恢复重力修正。
        QEKF_INS.ConvergeFlag = 0;
    }
    QEKF_INS.AdaptiveGainScale = accel_trust;
    if (QEKF_INS.ConvergeFlag && chi_square > 0.1f * chi_square_threshold)
    {
        QEKF_INS.AdaptiveGainScale *= (chi_square_threshold - chi_square) / (0.9f * chi_square_threshold);
    }
    QEKF_INS.ErrorCount = 0;
    accel_error_time = 0.0f;

    // cal kf-gain K
    kf->temp_matrix.numRows = kf->Pminus.numRows;
    kf->temp_matrix.numCols = kf->HT.numCols;
    kf->MatStatus = Matrix_Multiply(&kf->Pminus, &kf->HT, &kf->temp_matrix); // temp_matrix = P'(k)·HT
    kf->MatStatus = Matrix_Multiply(&kf->temp_matrix, &kf->temp_matrix1, &kf->K);

    // implement adaptive
    for (uint8_t i = 0; i < kf->K.numRows * kf->K.numCols; ++i)
    {
        kf->K_data[i] *= QEKF_INS.AdaptiveGainScale;
    }
    for (uint8_t i = 4; i < 6; ++i)
    {
        for (uint8_t j = 0; j < 3; ++j)
        {
            kf->K_data[i * 3 + j] *= QEKF_INS.OrientationCosine[i - 4] / 1.5707963f; // 1 rad
        }
    }

    // 重力修正只更新倾角。将增益投影到保持预测 ZYX 航向的切平面。
    const float yaw_tangent[4] = {-q3, -q2, q1, q0};
    float forward_x = q0 * q0 + q1 * q1 - q2 * q2 - q3 * q3;
    float forward_y = 2.0f * (q0 * q3 + q1 * q2);
    float heading_projection_squared = forward_x * forward_x + forward_y * forward_y;
    float yaw_gradient[4] = {-q3, -q2, q1, q0};
    if (heading_projection_squared >= kMinHeadingProjectionSquared)
    {
        // atan2(forward_y, forward_x) 的梯度除以 2。
        // yaw_tangent 方向的单位变化对应 2 rad，去掉该方向上的航向增量。
        float inv_projection_squared = 1.0f / heading_projection_squared;
        yaw_gradient[0] = (forward_x * q3 - forward_y * q0) * inv_projection_squared;
        yaw_gradient[1] = (forward_x * q2 - forward_y * q1) * inv_projection_squared;
        yaw_gradient[2] = (forward_x * q1 + forward_y * q2) * inv_projection_squared;
        yaw_gradient[3] = (forward_x * q0 + forward_y * q3) * inv_projection_squared;
    }
    for (uint8_t j = 0; j < 3; ++j)
    {
        float yaw_gain = 0.0f;
        for (uint8_t i = 0; i < 4; ++i)
        {
            yaw_gain += yaw_gradient[i] * kf->K_data[i * 3 + j];
        }
        for (uint8_t i = 0; i < 4; ++i)
        {
            kf->K_data[i * 3 + j] -= yaw_tangent[i] * yaw_gain;
        }
    }

    kf->temp_vector.numRows = kf->K.numRows;
    kf->temp_vector.numCols = 1;
    kf->MatStatus = Matrix_Multiply(&kf->K, &kf->temp_vector1, &kf->temp_vector); // temp_vector = K(k)·(z(k) - H·xhat'(k))

    // 零漂修正限幅,一般不会有过大的漂移
    if (QEKF_INS.ConvergeFlag)
    {
        for (uint8_t i = 4; i < 6; ++i)
        {
            float bias_limit = 1e-2f * fminf(accel_period, 0.002f);
            if (kf->temp_vector.pData[i] > bias_limit)
            {
                kf->temp_vector.pData[i] = bias_limit;
            }
            if (kf->temp_vector.pData[i] < -bias_limit)
            {
                kf->temp_vector.pData[i] = -bias_limit;
            }
        }
    }

    kf->MatStatus = Matrix_Add(&kf->xhatminus, &kf->temp_vector, &kf->xhat);
    if (!NormalizeQuaternion(kf->xhat_data))
    {
        UsePrediction(kf);
        return;
    }
    UpdateCovariance(kf, &innovation_covariance);
#ifdef INS_BMI088_BENCH
    accel_corrections += QEKF_INS.AdaptiveGainScale > 0.0f;
#endif
}

/**
 * @brief EKF观测环节,其实就是把数据复制一下
 *
 * @param kf kf类型定义
 */
static void IMU_QuaternionEKF_Observe(KalmanFilter_t *kf)
{
    memcpy(IMU_QuaternionEKF_P, kf->P_data, sizeof(IMU_QuaternionEKF_P));
    memcpy(IMU_QuaternionEKF_K, kf->K_data, sizeof(IMU_QuaternionEKF_K));
    memcpy(IMU_QuaternionEKF_H, kf->H_data, sizeof(IMU_QuaternionEKF_H));
}

static uint8_t NormalizeQuaternion(float q[4])
{
    float norm = sqrtf(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    if (!(norm > 0.0f))
    {
        return 0;
    }
    float inv_norm = 1.0f / norm;
    for (uint8_t i = 0; i < 4; ++i)
    {
        q[i] *= inv_norm;
    }
    return 1;
}

static void GravityDirection(const float q[4], float gravity[3])
{
    gravity[0] = 2.0f * (q[1] * q[3] - q[0] * q[2]);
    gravity[1] = 2.0f * (q[0] * q[1] + q[2] * q[3]);
    gravity[2] = q[0] * q[0] - q[1] * q[1] - q[2] * q[2] + q[3] * q[3];
}

static float Norm3(const float v[3])
{
    return sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

static void RotateAccelWithGyro(const float accel[3], float dt, float rotated[3])
{
    const float *gyro = QEKF_INS.Gyro;
    // 一阶近似：机体旋转时，重力在机体系中的变化为 -ω × a。
    rotated[0] = accel[0] - dt * (gyro[1] * accel[2] - gyro[2] * accel[1]);
    rotated[1] = accel[1] - dt * (gyro[2] * accel[0] - gyro[0] * accel[2]);
    rotated[2] = accel[2] - dt * (gyro[0] * accel[1] - gyro[1] * accel[0]);
}

static void UpdateAccelerometer(const float accel[3], float dt, float age)
{
    QEKF_INS.accl_norm = Norm3(accel);
    QEKF_INS.gyro_norm = Norm3(QEKF_INS.Gyro);
    float norm_error = fabsf(QEKF_INS.accl_norm - kGravity);
    float disturbance = (norm_error - kAccelNormSoftLimit) / (kAccelNormHardLimit - kAccelNormSoftLimit);
    if (accel_seen)
    {
        float predicted_accel[3];
        RotateAccelWithGyro(last_accel, dt, predicted_accel);
        const float delta[3] = {accel[0] - predicted_accel[0], accel[1] - predicted_accel[1],
                                accel[2] - predicted_accel[2]};
        float jerk = Norm3(delta) / dt;
        float jerk_disturbance = (jerk - kAccelJerkSoftLimit) / (kAccelJerkHardLimit - kAccelJerkSoftLimit);
        disturbance = fmaxf(disturbance, jerk_disturbance);
    }
    memcpy(last_accel, accel, sizeof(last_accel));
    accel_seen = 1;

    // 瞬时冲击立即降权，可信度随时间恢复，避免周期性冲击在过零点重新进入滤波器。
    accel_disturbance = fminf(1.0f, fmaxf(disturbance, fmaxf(0.0f, accel_disturbance - dt / kAccelRecoveryTime)));
    accel_trust = 1.0f - accel_disturbance;
    QEKF_INS.StableFlag = accel_trust >= 0.9f && QEKF_INS.gyro_norm < 0.3f;
    if (!(accel_trust > 0.0f))
    {
        accel_initialized = 0;
        return;
    }

    if (!accel_initialized)
    {
        memcpy(QEKF_INS.Accel, accel, sizeof(QEKF_INS.Accel));
        accel_initialized = 1;
    }
    else
    {
        float predicted_accel[3];
        RotateAccelWithGyro(QEKF_INS.Accel, dt, predicted_accel);
        float weight = dt * accel_trust / (dt + QEKF_INS.accLPFcoef);
        for (uint8_t i = 0; i < 3; ++i)
        {
            QEKF_INS.Accel[i] = predicted_accel[i] + weight * (accel[i] - predicted_accel[i]);
        }
    }

    float filtered_norm = Norm3(QEKF_INS.Accel);
    if (!(filtered_norm > 0.0f))
    {
        accel_trust = 0.0f;
        QEKF_INS.StableFlag = 0;
        accel_initialized = 0;
        return;
    }
    float inv_norm = 1.0f / filtered_norm;
    for (uint8_t i = 0; i < 3; ++i)
    {
        QEKF_INS.IMU_QuaternionEKF.MeasuredVector[i] = QEKF_INS.Accel[i] * inv_norm;
    }
    // 在加速度计自身采样时刻做低通和突变判断，观测向量再对齐到当前陀螺仪时刻。
    float aligned[3];
    RotateAccelWithGyro(QEKF_INS.IMU_QuaternionEKF.MeasuredVector, age, aligned);
    float aligned_inv_norm = 1.0f / Norm3(aligned);
    for (uint8_t i = 0; i < 3; ++i)
    {
        QEKF_INS.IMU_QuaternionEKF.MeasuredVector[i] = aligned[i] * aligned_inv_norm;
    }
}

static float WrapDegrees(float angle)
{
    if (angle >= 180.0f)
    {
        return angle - 360.0f;
    }
    if (angle < -180.0f)
    {
        return angle + 360.0f;
    }
    return angle;
}

void IMU_QuaternionToEuler(const float q[4], float angles[3])
{
    // 齐次旋转矩阵公式。保持框架的 ZYX 约定：Yaw=Z，Pitch=X，Roll=Y。
    float r00 = q[0] * q[0] + q[1] * q[1] - q[2] * q[2] - q[3] * q[3];
    float r10 = 2.0f * (q[0] * q[3] + q[1] * q[2]);
    float r20 = 2.0f * (q[1] * q[3] - q[0] * q[2]);
    float r21 = 2.0f * (q[0] * q[1] + q[2] * q[3]);
    float r22 = q[0] * q[0] - q[1] * q[1] - q[2] * q[2] + q[3] * q[3];
    float cos_roll = sqrtf(r00 * r00 + r10 * r10);
    angles[0] = WrapDegrees(atan2f(r10, r00) * kRadiansToDegrees);
    angles[1] = WrapDegrees(atan2f(r21, r22) * kRadiansToDegrees);
    angles[2] = atan2f(-r20, cos_roll) * kRadiansToDegrees;

    if (cos_roll < 1e-6f)
    {
        // 中间轴接近 ±90° 时，只能稳定地提取 Yaw 与 Pitch 的组合。
        float r01 = 2.0f * (q[1] * q[2] - q[0] * q[3]);
        float r11 = q[0] * q[0] - q[1] * q[1] + q[2] * q[2] - q[3] * q[3];
        angles[1] = 0.0f;
        angles[0] = WrapDegrees(atan2f(-r01, r11) * kRadiansToDegrees);
    }
}
