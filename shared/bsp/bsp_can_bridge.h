/****************************************************************************
 *                                                                          *
 *  Copyright (C) 2023 RoboMaster.                                          *
 *  Illini RoboMaster @ University of Illinois at Urbana-Champaign          *
 *                                                                          *
 *  This program is free software: you can redistribute it and/or modify    *
 *  it under the terms of the GNU General Public License as published by    *
 *  the Free Software Foundation, either version 3 of the License, or       *
 *  (at your option) any later version.                                     *
 *                                                                          *
 *  This program is distributed in the hope that it will be useful,         *
 *  but WITHOUT ANY WARRANTY; without even the implied warranty of          *
 *  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the           *
 *  GNU General Public License for more details.                            *
 *                                                                          *
 *  You should have received a copy of the GNU General Public License       *
 *  along with this program. If not, see <http://www.gnu.org/licenses/>.    *
 *                                                                          *
 ****************************************************************************/

#pragma once

// 根据开发板类型包含对应的 CAN 外设封装。
#ifdef BOARD_HAS_FDCAN
#include "bsp_fdcan.h"
#else
#include "bsp_can.h"
#endif

namespace bsp {

// 统一上层使用的接口类型：支持 FDCAN 的板子选 FDCAN，其余选传统 CAN。
#ifdef BOARD_HAS_FDCAN
using CanInterface = FDCAN;
// 兼容原有库的 bsp::CAN 写法；在此配置下，该名称实际指向 FDCAN 类型。
using CAN = FDCAN;
#else
using CanInterface = CAN;
#endif

// 板间协议的业务标签，位于数据内容中，与 CAN 帧头中的收发 ID 不同。
typedef enum {
  VX,
  VY,
  RELATIVE_ANGLE,
  START,
  MODE,
  DEAD,
  SHOOTER_POWER,
  COOLING_HEAT1,
  COOLING_HEAT2,
  COOLING_LIMIT1,
  COOLING_LIMIT2,
  SPEED_LIMIT1,
  SPEED_LIMIT2,
  CHASSIS_FLAG,
  GIMBAL_POWER,
  RECALIBRATE,
  IS_MY_COLOR_BLUE,
  SELF_CHECK_FLAG,
  LOB_MODE,
  ARM_TRANSLATE,
  CHASSIS_POWER,
  CHASSIS_POWER_LIMIT,
} can_bridge_cmd;

// 每条消息携带一个业务标签及其数值；联合体共用存储，类型由双方的业务约定决定。
// 本实现直接传输结构体内存，通信双方须保持布局、字节序和类型表示一致。
typedef struct {
  uint8_t id;  // 对应上面的 can_bridge_cmd 业务标签
  union {
    float data_float;
    int data_int;
    bool data_bool;
    unsigned int data_uint;
  };
} bridge_data_t;

class CanBridge {
 public:
  // 绑定底层总线，保存本端收发 ID，并登记带有当前对象 this 指针的接收回调。
  CanBridge(bsp::CanInterface* can, uint16_t rx_id, uint16_t tx_id);
  // 根据收到的业务标签，更新当前对象中对应的属性。
  void UpdateData(const uint8_t data[]);
  // 将 cmd 中的一条业务消息交给底层 CAN/FDCAN 发送。
  void TransmitOutput();

  bridge_data_t cmd;  // 单条业务消息的工作缓冲，收发处理都会使用
  // 下列属性保存相应业务项最近一次收到的值，读取属性本身不触发通信。
  float vx = 0;
  float vy = 0;
  float relative_angle = 0;
  bool start = false;
  int mode = 0;
  bool dead = false;
  bool shooter_power = false;
  float cooling_heat1 = 0;
  float cooling_heat2 = 0;
  float cooling_limit1 = 0;
  float cooling_limit2 = 0;
  float speed_limit1 = 0;
  float speed_limit2 = 0;
  unsigned int chassis_flag = 0;
  unsigned int gimbal_power = 0;
  bool recalibrate = false;
  bool is_my_color_blue = false;
  bool self_check_flag = false;
  bool lob_mode = false;
  float arm_translate = 0;
  float chassis_power = 0;
  unsigned int chassis_power_limit = 0;
  // 原注：用位标志表示各电机的连接状态，例如第 0 位表示电机 1 的连接状态。
 private:
  bsp::CanInterface* can_;  // 使用的底层 CAN/FDCAN 对象
  uint16_t rx_id_;  // 本端接收的 CAN 报文 ID
  uint16_t tx_id_;  // 本端发送的 CAN 报文 ID
};

}  // namespace bsp
