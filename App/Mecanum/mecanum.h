/**
 * @file mecanum.h
 * @brief 麦轮正/逆解算（车体位移或速度 ↔ 轮角或轮角速度）
 *
 * 车体：X 前，Y 左，yaw 逆时针为正
 * 轮序：LF 左前，RF 右前，LB 左后，RB 右后
 * 位移模式：θ(rad)，弧长 s = θ·R
 * 速度模式：ω_wheel(rad/s) = (vx ∓ vy ∓ L·ω)/R ，与位移同构
 */
#ifndef MECANUM_H
#define MECANUM_H

#ifdef __cplusplus
extern "C" {
#endif

/** 车体位移增量：x/y(m)，yaw(rad) */
typedef struct {
  float x;
  float y;
  float yaw;
} mec_body_t;

/** 四轮转角 θ(rad)（速度模式下即 ω，rad/s） */
typedef struct {
  float LF;
  float RF;
  float LB;
  float RB;
} mec_wheel_t;

/** 几何：R 轮半径(m)，lx/ly 半轴距(m)，L = lx + ly */
typedef struct {
  float R;
  float lx;
  float ly;
} mec_t;

/**
 * 逆解：车体位移 → 四轮转角
 *   θ = (x ∓ y ∓ L·yaw) / R
 */
void Mec_Inv(const mec_t *p, const mec_body_t *in, mec_wheel_t *out);

/**
 * 速度逆解：车体 (vx,vy,omega) → 四轮角速度 (rad/s)
 * 实现上复用 Mec_Inv（把速度当「单位时间位移」）。
 */
void Mec_InvVel(const mec_t *p, float vx, float vy, float omega, mec_wheel_t *w_out);

/**
 * 轮速限幅：若 max|ω_i| > w_max，四轮同比例缩小，保持运动方向。
 * @return 缩放后的最大 |ω|
 */
float Mec_ScaleWheelVel(mec_wheel_t *w, float w_max);

/**
 * 正解：四轮转角 → 车体位移
 *   先 s = θ·R，再平均求 x/y/yaw
 */
void Mec_Fwd(const mec_t *p, const mec_wheel_t *in, mec_body_t *out);

/** 轮角 rad → 度 */
void Mec_ToDeg(const mec_wheel_t *rad, mec_wheel_t *deg);

/** 轮角 rad → 圈数 */
void Mec_ToRev(const mec_wheel_t *rad, mec_wheel_t *rev);

#ifdef __cplusplus
}
#endif

#endif /* MECANUM_H */
