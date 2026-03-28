#include "armor_tracker/trajectory.h"
#include <tinyxml2.h>

double PredictPitchXY::v0now;

PredictPitchXY PredictPitchXY::instance; // 一定要初始化静态变量

double PredictPitchXY::setBulletSpeed(float bulletSpeed) {
  if (bulletSpeed != 0) {
    return bulletSpeed;
  } else {
    return 15.7;
  }
}

void PredictPitchXY::InitPredictPitch(float bulletSpeedNow, double distance,
                                      float hrRec) {
  // 赋值初始量
  v0now = setBulletSpeed(bulletSpeedNow);
  X_r = distance;
  Y_r = hrRec;
}

// 8.27：应当以时间为单位作为步长，或者说我下面使用的步长正是时间而我理解为了距离（受到沈航代码先入为主的影响），所以才会出现角度变动如此之大和稳定的问题
double PredictPitchXY::dropshotRK45() {
  double error = 0;
  theta = 5 * 3.14 / 180.0;           // 初始化角度
  for (int i = 0; i < maxstep; i++) { // 设置最大步长
    // 初始化

    time_acc = 0;
    theta_d = theta; // 将theta赋给过程量
    X_d =
        0.107 * cos(theta_d); // 2024infantry枪管相对于云台中心的水平长度 107.83
    Y_d = 0.107 * sin(theta_d); // 2024infantry枪管相对于云台中心的垂直高度
    v0_d = v0now;

    double time_step = 0.0004; // 时间步长

    while (X_d < X_r) // 迭代
    {
      // 计算各阶

      auto k1_v = (-k * pow(v0_d, 2) - g * sin(theta_d)) * time_step;
      auto k1_theta =
          (-g * cos(theta_d) / v0_d) *
          time_step; // 由于大弹丸很难产生马格努斯效应（横向摩擦轮怎么可能产生后向旋转），故忽略升力
      // 其实这里和公式是不完全相同的，未考虑t随步长的改变，因为t在推导过程中简化约去了

      auto k1_v_2 = v0_d + k1_v / 4.0;
      auto k1_theta_2 = theta_d + k1_theta / 4.0;

      auto k2_v = (-k * pow(k1_v_2, 2) - g * sin(k1_theta_2)) * time_step;
      auto k2_theta = (-g * cos(k1_theta_2) / k1_v_2) * time_step;
      auto k12_v_3 = v0_d + 3.0 / 32.0 * k1_v + 9.0 / 32.0 * k2_v;
      auto k12_theta_3 =
          theta_d + 3.0 / 32.0 * k1_theta + 9.0 / 32.0 * k2_theta;

      auto k3_v = (-k * pow(k12_v_3, 2) - g * sin(k12_theta_3)) * time_step;
      auto k3_theta = (-g * cos(k12_theta_3) / k12_v_3) * time_step;
      auto k123_v_4 = v0_d + 1932.0 / 2179.0 * k1_v - 7200.0 / 2179.0 * k2_v +
                      7296.0 / 2179.0 * k3_v;
      auto k123_theta_4 = theta_d + 1932.0 / 2179.0 * k1_theta -
                          7200.0 / 2179.0 * k2_theta +
                          7296.0 / 2179.0 * k3_theta;

      auto k4_v = (-k * pow(k123_v_4, 2) - g * sin(k123_theta_4)) * time_step;
      auto k4_theta = (-g * cos(k123_theta_4) / k123_v_4) * time_step;
      auto k1234_v_5 = v0_d + 439.0 / 216.0 * k1_v - 8.0 * k2_v +
                       3680.0 / 513.0 * k3_v - 845.0 / 4140.0 * k4_v;
      auto k1234_theta_5 = theta_d + 439.0 / 216.0 * k1_theta - 8.0 * k2_theta +
                           3680.0 / 513.0 * k3_theta -
                           845.0 / 4140.0 * k4_theta;

      auto k5_v = (-k * pow(k1234_v_5, 2) - g * sin(k1234_theta_5)) * time_step;
      auto k5_theta = (-g * cos(k1234_theta_5) / k1234_v_5) * time_step;
      auto k12345_v_6 = v0_d - 8.0 / 27.0 * k1_v + 2.0 * k2_v -
                        3544.0 / 2565.0 * k3_v + 1859.0 / 4104.0 * k4_v -
                        11.0 / 40.0 * k5_v;
      auto k12345_theta_6 = theta_d - 8.0 / 27.0 * k1_theta + 2.0 * k2_theta -
                            3544.0 / 2565.0 * k3_theta +
                            1859.0 / 4104.0 * k4_theta - 11.0 / 40.0 * k5_theta;

      auto k6_v =
          (-k * pow(k12345_v_6, 2) - g * sin(k12345_theta_6)) * time_step;
      auto k6_theta = (-g * cos(k12345_theta_6) / k12345_v_6) * time_step;

      auto vclass_5 = v0_d + 16.0 / 135.0 * k1_v + 6656.0 / 12825.0 * k3_v +
                      28561.0 / 56430.0 * k4_v - 9.0 / 50.0 * k5_v +
                      2.0 / 55.0 * k6_v;
      auto thetaclass_5 = theta_d + 16.0 / 135.0 * k1_theta +
                          6656.0 / 12825.0 * k3_theta +
                          28561.0 / 56430.0 * k4_theta - 9.0 / 50.0 * k5_theta +
                          2.0 / 55.0 * k6_theta;

      v0_d = vclass_5;
      theta_d = thetaclass_5;
      X_d += time_step * v0_d * cos(theta_d);
      Y_d += time_step * v0_d * sin(theta_d);
      time_acc += time_step;
      if (abs(theta_d) > limit_pitch) {
        if (over_limit_judge != 0 && fabsf(theta_d) > over_limit_judge) {
          theta_d = over_limit_judge;
          std::cout << " trajectory is over limit" << std::endl;
          break;
        }
        over_limit_judge = abs(theta_d);
      }
    }
    // 评估迭代结果，修正theta
    error = Y_r - Y_d; // error可以pid调节
    if (abs(error) < minerr_y) {
      return theta;
    } // 合适则输出本次迭代使用的theta
    else {
      theta += atan((error) / X_r);
      // std::cout << "...................................................." <<
      // std::endl; std::cout << "error:" << error << std::endl; std::cout <<
      // "theta_d:" << theta_d * 180 / 3.1415 << endl; std::cout <<
      // "......................ewew.............................." <<
      // std::endl;
    }
  }

  return 0;
  // 何意味？
}

void PredictPitchXY::zero_cross_detector(float &yaw_diff) {
  if (yaw_diff > 5.7) {
    yaw_diff = 2 * pi - yaw_diff;
  }
}

void PredictPitchXY::limit_yaw_range(float &pre_yaw) {
  if (pre_yaw > pi) {
    pre_yaw -= 2 * pi;
  }
  if (pre_yaw < -pi) {
    pre_yaw += 2 * pi;
  }
}

void PredictPitchXY::predict_three_armor_model(float xw, float yw, float zw,
                                               float vxw, float vyw, float vzw,
                                               float tar_yaw, float v_yaw,
                                               float timeDelay, float r) {
  for (int i = 0; i < 3; i++) {
    float tmp_yaw = tar_yaw + i * 2 * pi / 3.0f;

    // 当前装甲板位置
    tar_position[i].x = xw - r * cos(tmp_yaw);
    tar_position[i].y = yw - r * sin(tmp_yaw);
    tar_position[i].z = zw;
    tar_position[i].yaw = tar_yaw + i * 2 * pi / 3.0f;
    limit_yaw_range(tar_position[i].yaw);

    // 预测装甲板位置
    float pre_tmp_yaw = tmp_yaw + v_yaw * timeDelay;
    pre_aim[i].x = xw + vxw * timeDelay - r * cos(pre_tmp_yaw);
    pre_aim[i].y = yw + vyw * timeDelay - r * sin(pre_tmp_yaw);
    pre_aim[i].z = tar_position[i].z;
    pre_aim[i].yaw = tar_position[i].yaw + v_yaw * timeDelay;
    limit_yaw_range(pre_aim[i].yaw);
  }
}

void PredictPitchXY::predict_four_armor_model(float xw, float yw, float zw,
                                              float vxw, float vyw, float vzw,
                                              float tar_yaw, float v_yaw,
                                              float timeDelay, float r1,
                                              float r2, float dz) {
  for (int i = 0; i < 4; i++) {
    float tmp_yaw = tar_yaw + i * pi / 2.0f;
    float r = use_1 ? r1 : r2;

    // 当前装甲板位置
    tar_position[i].x = xw - r * cos(tmp_yaw);
    tar_position[i].y = yw - r * sin(tmp_yaw);
    tar_position[i].z = use_1 ? zw : dz + zw;
    tar_position[i].yaw = tar_yaw + i * pi / 2.0f;
    limit_yaw_range(tar_position[i].yaw);

    // 预测装甲板位置
    float pre_tmp_yaw = tmp_yaw + v_yaw * timeDelay;
    pre_aim[i].x = xw + vxw * timeDelay - r * cos(pre_tmp_yaw);
    pre_aim[i].y = yw + vyw * timeDelay - r * sin(pre_tmp_yaw);
    pre_aim[i].z = tar_position[i].z;
    pre_aim[i].yaw = tar_position[i].yaw + v_yaw * timeDelay;
    limit_yaw_range(pre_aim[i].yaw);

    use_1 = !use_1;
  }
}

void PredictPitchXY::select_nearest_armor(float reference_yaw, int armor_count,
                                          int start_idx, int &idx) {
  idx = start_idx;
  yaw_diff_min = fabsf(reference_yaw - pre_aim[start_idx].yaw);
  zero_cross_detector(yaw_diff_min);

  for (int i = (start_idx == 1) ? 3 : 2; i < armor_count; i++) {
    float temp_yaw_diff = fabsf(reference_yaw - pre_aim[i].yaw);
    zero_cross_detector(temp_yaw_diff);

    if (temp_yaw_diff < yaw_diff_min) {
      yaw_diff_min = temp_yaw_diff;
      idx = i;
    }
  }
}

void PredictPitchXY::GimbalControlTransform(
    float xw, float yw, float zw, float vxw, float vyw, float vzw, float v_yaw,
    float r1, float r2, float dz, int armors_num, float yaw, float *aim_x,
    float *aim_y, float *aim_z, float *fire, float robo_yaw, float v,
    int latency_flag, float algorithm_time) {

  //      初始化
  // 距离偏置修正，一般不修，主要是角度问题
  float static_x = this->static_x_;
  float static_z = this->static_z_;

  int idx = 0;
  float center_yaw = (float)(atan2(yw, xw)); // target center yaw
  float abs_vyaw = fabsf(v_yaw);

  // TODO
  // vyaw阈值
  float vyaw_fast = this->high_speed_spin_threshold_;

  //      延时时间
  // 低速跟随
  float respond_time = this->low_speed_follow_respond_time_;

  // 高速瞄中心
  if (v_yaw > vyaw_fast)
    respond_time = this->high_speed_spin_anticlockwise_respond_time_; // 逆
  if (v_yaw < -vyaw_fast)
    respond_time = this->high_speed_spin_clockwise_respond_time_; // 顺

  // latency_flag:
  //  1: abs_vyaw>3 && vy<0.5
  //  2: abs_vyaw>3 && vy>0.5
  //  ????? someting seems to be wrong!!
  //  fix:
  //  1: abs_vyaw>3 && vy>0.5
  //  2: abs_vyaw>3 && vy<-0.5
  if (abs(v) > 0.5) {
    // this judgement is repeated!!
    if (latency_flag == 1)
      respond_time += same_direction_spin_move_respond_time_addition_;
    if (latency_flag == 2)
      respond_time += diff_direction_spin_move_respond_time_addition_;
  }

  // bias_time 作为1、上位机 图像传输、算法解算；2、通信 传输耗时；3、下位机
  // 拨弹响应、子弹加速 的趋于固定的时间损耗
  float bias_time = algorithm_time + respond_time;
  float timeDelay = bias_time / 1000.0 + time_acc; //  time_acc--子弹

  // 排除异常项
  if (abs_vyaw < 0.5 || abs_vyaw > 20)
    v_yaw = 0;

  // 当前相机观测到的装甲板相对于 odom坐标系 的坐标
  float tar_yaw = yaw;

  //      选板 状态判断
  // 2种常见决策方案：
  // 1.计算枪管到目标装甲板yaw最小的那个装甲板
  // 2.计算枪管到目标中心点yaw最小的那个装甲板

  // 根据vyaw判断，低速跟随，高速瞄中心
  if (abs_vyaw < vyaw_fast) {

    // 简单线性预测
    if (v > 0.2) {
      float vx = v_yaw * r1 * sin(tar_yaw);
      float vy = -v_yaw * r1 * cos(tar_yaw);
      pre_aim[0].x = xw + vxw * timeDelay + vx * timeDelay;
      pre_aim[0].y = yw + vyw * timeDelay + vy * timeDelay;
      pre_aim[0].z = zw;
      pre_aim[0].yaw = tar_yaw + v_yaw * timeDelay;
    }

    // 低速跟随，6-8 跳板选择
    else {
      if (armors_num == 4) {
        predict_four_armor_model(xw, yw, zw, vxw, vyw, vzw, tar_yaw, v_yaw,
                                 timeDelay, r1, r2, dz);

        // 根据vyaw 选择是否空板
        select_nearest_armor(center_yaw, armors_num, (abs_vyaw < 6.0) ? 0 : 1,
                             idx);
      }
    }
  }

  // 高速瞄中心
  else {
    if (armors_num == 3) {
      predict_three_armor_model(xw, yw, zw, vxw, vyw, vzw, tar_yaw, v_yaw,
                                timeDelay, 0.26);
    } else {
      predict_four_armor_model(xw, yw, zw, vxw, vyw, vzw, tar_yaw, v_yaw,
                               timeDelay, r1, r2, dz);
    }

    select_nearest_armor(robo_yaw, armors_num, 0, idx);
  }

  //                火控策略
  *fire = 0;

  // 开火逻辑判断 v_yaw<0.5作为一个静止误差，转动速率小于 0.5rad/s
  // 视为静止,直接击打 对于v_yaw在1.8rad/s以下的目标，主要是平移 加
  // 一些慢速旋转，全力开火
  if (fabsf(v_yaw) < 1.8)
    *fire = robo_yaw;
  else
    *fire = pre_aim[idx].yaw; // 把预测的目标装甲板相对于 odom坐标系的朝向角
                              // 发给下位机用于火控判断

  if (fabsf(v_yaw) > 5)
    static_z += 0.00;

  // 把 以为 原点的坐标系 修正到云台中心
  *aim_x = pre_aim[idx].x - static_x;
  *aim_y = pre_aim[idx].y;
  *aim_z = pre_aim[idx].z + static_z;
}
