/****************************************************************************
 *                                                                          *
 *  Copyright (C) 2024 RoboMaster.                                          *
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
#include "fdcan.h"

#define MAX_FDCAN_DATA_SIZE 8
#define MAX_FDCAN_DEVICES 12

namespace bsp {

/* FDCAN 接收回调类型：data 为收到的字节，args 为注册时保存的附加参数。 */
typedef void (*fdcan_rx_callback_t)(const uint8_t data[], void* args);

class FDCAN {
  public:
    /**
     * @brief 构造 BSP FDCAN 对象，配置过滤器、接收通知并启动外设
     *
     * @param hfdcan      HAL FDCAN 外设句柄
     * @param filter_id   本外设的标准帧过滤器索引，范围取决于芯片和已配置的过滤器数量
     */
    FDCAN(FDCAN_HandleTypeDef* hfdcan, uint32_t filter_id = 0);

    /**
     * @brief 判断当前对象是否绑定了指定的 HAL FDCAN 句柄
     *
     * @param hfdcan  待检查的 HAL FDCAN 句柄
     *
     * @return 句柄相同返回 true，否则返回 false
     */
    bool Uses(FDCAN_HandleTypeDef* hfdcan) {
      return hfdcan_ == hfdcan;
    }

    /**
     * @brief 为当前 FDCAN 总线上的指定接收 ID 注册回调
     *
     * @param std_id    要匹配的标准帧接收 ID
     * @param callback  收到匹配报文时执行的函数
     * @param args      调用回调时原样传回的附加参数，可传入设备对象的 this 指针
     *
     * @return 注册成功返回 0，登记表已满返回 -1；当前实现不额外检查 std_id
     */
    int RegisterRxCallback(uint32_t std_id, fdcan_rx_callback_t callback, void* args = NULL);

    /**
     * @brief 通过 FDCAN 外设提交一帧经典 CAN 标准数据帧
     *
     * @param id      发送报文的标准帧 ID
     * @param data[]  待发送的数据字节
     * @param length  数据长度，必须为 1 至 8 字节
     *
     * @return 成功入队返回数据字节数，长度非法或入队失败返回 -1
     * @note 入队成功不代表电机已接收或执行命令；本函数不等待发送完成
     */
    int Transmit(uint16_t id, const uint8_t data[], uint32_t length);

    /**
     * @brief 在中断上下文中取出一帧，并按 ID 调用已登记的接收回调
     *
     * @note 由 HAL 回调链调用，应用层不应直接调用；用户回调也在此中断上下文中执行
     */
    void RxCallback();

    /**
     * @brief HAL FDCAN 接收中断的静态转发入口
     *
     * @param hfdcan      产生中断的 HAL FDCAN 句柄
     * @param RxFifo0ITs  FIFO0 中断标志位
     * 
     * @note 声明为 public，供类外的 extern "C" HAL 回调入口转发调用
     */
    static void RxFifo0Callback(FDCAN_HandleTypeDef* hfdcan, uint32_t RxFifo0ITs);

  private:
    void ConfigureFilter(uint32_t filter_id);

    FDCAN_HandleTypeDef* hfdcan_;  // 当前对象绑定的 HAL FDCAN 句柄

    fdcan_rx_callback_t rx_callbacks_[MAX_FDCAN_DEVICES] = {0};  // 按登记下标保存处理函数
    void* rx_args_[MAX_FDCAN_DEVICES] = {NULL};  // 同一下标保存对象指针等附加参数

    std::map<uint16_t, uint8_t> id_to_index_;  // 接收 ID -> 上面两个数组的登记下标
    uint8_t callback_count_ = 0;  // 已登记数量

    static std::map<FDCAN_HandleTypeDef*, FDCAN*> ptr_map;  // HAL 外设句柄 -> FDCAN 包装对象
    static FDCAN* FindInstance(FDCAN_HandleTypeDef* hfdcan);
    static bool HandleExists(FDCAN_HandleTypeDef* hfdcan);
};

} /* namespace bsp */
