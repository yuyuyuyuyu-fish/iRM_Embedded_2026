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

#include <map>

#include "bsp_error_handler.h"
#include "can.h"

#define MAX_CAN_DATA_SIZE 8
#define MAX_CAN_DEVICES 12

namespace bsp {

/* CAN 接收回调类型：data 为收到的字节，args 为注册时保存的附加参数（例如对象指针）。 */
typedef void (*can_rx_callback_t)(const uint8_t data[], void* args);

class CAN {
  public:
    /**
     * @brief 构造 BSP CAN 对象，配置过滤器、接收中断并启动外设
     *
     * @param hcan        HAL CAN 外设句柄
     * @param is_master   CAN1 传 true，CAN2 传 false，用于分配 bxCAN 过滤器组
     */
    CAN(CAN_HandleTypeDef* hcan, bool is_master = true);
    /**
     * @brief 判断当前对象是否绑定了指定的 HAL CAN 句柄
     *
     * @param hcan  待检查的 HAL CAN 句柄
     *
     * @return 句柄相同返回 true，否则返回 false
     */
    bool Uses(CAN_HandleTypeDef* hcan) {
      return hcan_ == hcan;
    }

    /**
     * @brief 为当前 CAN 总线上的指定接收 ID 注册回调
     *
     * @param std_id    要匹配的标准帧接收 ID
     * @param callback  收到匹配报文时执行的函数
     * @param args      调用回调时原样传回的附加参数，可传入设备对象的 this 指针
     *
     * @return 注册成功返回 0，登记表已满返回 -1；当前实现不额外检查 std_id
     */
    int RegisterRxCallback(uint32_t std_id, can_rx_callback_t callback, void* args = NULL);

    /**
     * @brief 发送一帧经典 CAN 标准数据帧，并轮询等待发送请求完成
     *
     * @param id      发送报文的标准帧 ID
     * @param data[]  待发送的数据字节
     * @param length  数据长度，接口约定为 1 至 8 字节
     *
     * @return 成功返回数据字节数，长度检查或提交发送失败时返回 -1
     */
    int Transmit(uint16_t id, const uint8_t data[], uint32_t length);

    /**
     * @brief 在中断上下文中取出一帧，并按 ID 调用已登记的接收回调
     *
     * @note 由 HAL 回调链调用，应用层不应直接调用；用户回调也在此中断上下文中执行
     */
    void RxCallback();

  private:
    void ConfigureFilter(bool is_master);

    CAN_HandleTypeDef* hcan_;  // 当前对象绑定的 HAL CAN 句柄

    can_rx_callback_t rx_callbacks_[MAX_CAN_DEVICES] = {0};  // 按登记下标保存处理函数
    void* rx_args_[MAX_CAN_DEVICES] = {NULL};  // 同一下标保存该函数对应的对象指针等参数

    std::map<uint16_t, uint8_t> id_to_index_;  // 接收 ID -> 上面两个数组的登记下标
    uint8_t callback_count_ = 0;  // 已登记数量

    static std::map<CAN_HandleTypeDef*, CAN*> ptr_map;  // HAL 外设句柄 -> CAN 包装对象
    static CAN* FindInstance(CAN_HandleTypeDef* hcan);
    static bool HandleExists(CAN_HandleTypeDef* hcan);
    static void RxFIFO0MessagePendingCallback(CAN_HandleTypeDef* hcan);
};

} /* namespace bsp */
