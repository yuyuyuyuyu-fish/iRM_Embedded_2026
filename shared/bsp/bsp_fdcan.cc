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

#include "bsp_fdcan.h"

#include <cstring>

#include "bsp_error_handler.h"
#include "cmsis_os.h"

// 调试观察量：保存最近一次接收状态，可在调试器中查看。
volatile uint32_t fdcan_debug_fill_level = 0;
volatile uint32_t fdcan_debug_hal_status = 0;
volatile uint32_t fdcan_debug_identifier = 0;
volatile uint32_t fdcan_debug_dlc = 0;
volatile uint8_t fdcan_debug_data[8] = {0};

namespace bsp {

    std::map<FDCAN_HandleTypeDef*, FDCAN*> FDCAN::ptr_map;

    /**
     * @brief 根据 HAL FDCAN 句柄查找已经创建的 FDCAN 包装对象
     *
     * @param hfdcan  HAL FDCAN 外设句柄
     *
     * @return 找到时返回对象指针，否则返回 nullptr
     */
    FDCAN* FDCAN::FindInstance(FDCAN_HandleTypeDef* hfdcan) {
        const auto it = ptr_map.find(hfdcan);
        if (it == ptr_map.end())  return nullptr;

        return it->second;
    }

    /**
     * @brief 检查指定 HAL FDCAN 句柄是否已经绑定了包装对象
     *
     * @param hfdcan  HAL FDCAN 外设句柄
     *
     * @return 已绑定返回 true，否则返回 false
     */
    bool FDCAN::HandleExists(FDCAN_HandleTypeDef* hfdcan) {
        return FindInstance(hfdcan) != nullptr;
    }

    /**
     * @brief HAL 接收转发入口：按外设句柄找到对象，再检查 FIFO0 新报文标志
     *
     * @param hfdcan      产生接收中断的 HAL FDCAN 句柄
     * @param RxFifo0ITs  FIFO0 中断标志位
     */
    void FDCAN::RxFifo0Callback(FDCAN_HandleTypeDef* hfdcan, uint32_t RxFifo0ITs) {
        FDCAN* fdcan = FindInstance(hfdcan);
        if (!fdcan)  return;

        if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != 0) {
            fdcan->RxCallback();
        }
    }

    FDCAN::FDCAN(FDCAN_HandleTypeDef* hfdcan, uint32_t filter_id): hfdcan_(hfdcan) {
        RM_ASSERT_FALSE(HandleExists(hfdcan), "Repeated FDCAN initialization");
        // 为当前外设选择一个已分配的标准帧过滤器索引。
        // 译注：FDCAN 的索引范围由芯片和该外设的过滤器数量配置决定，不能套用 bxCAN 的 28 组划分。
        // 当前封装通过 FDCAN 外设收发经典 CAN 帧。

        ConfigureFilter(filter_id);
        
        // 开启 FIFO0 新报文通知。
        RM_ASSERT_HAL_OK(HAL_FDCAN_ActivateNotification(hfdcan, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0),
                         "Cannot activate FDCAN rx message pending notification");
        
        // 启动 FDCAN 外设。
        RM_ASSERT_HAL_OK(HAL_FDCAN_Start(hfdcan), "Cannot start FDCAN");

        // 保存当前 FDCAN 对象的 this 指针，供 HAL 回调按外设句柄查找。
        ptr_map[hfdcan] = this;
    }

    int FDCAN::RegisterRxCallback(uint32_t std_id, fdcan_rx_callback_t callback, void* args) {
        if (callback_count_ >= MAX_FDCAN_DEVICES) return -1;

        // 将函数指针和附加参数成对登记，接收时再一起取出。
        rx_args_[callback_count_] = args;
        rx_callbacks_[callback_count_] = callback;
        id_to_index_[std_id] = callback_count_;
        callback_count_++;

        return 0;
    }

    int FDCAN::Transmit(uint16_t id, const uint8_t data[], uint32_t length) {
        if (length > 8 || length == 0)
            return -1;

        // 将实际数据字节数转换为 HAL 使用的 DLC 常量。
        static const uint32_t dlc_table[9] = {
            FDCAN_DLC_BYTES_0,
            FDCAN_DLC_BYTES_1,
            FDCAN_DLC_BYTES_2,
            FDCAN_DLC_BYTES_3,
            FDCAN_DLC_BYTES_4,
            FDCAN_DLC_BYTES_5,
            FDCAN_DLC_BYTES_6,
            FDCAN_DLC_BYTES_7,
            FDCAN_DLC_BYTES_8};
        uint32_t dlc_code = dlc_table[length];

        FDCAN_TxHeaderTypeDef header = {
            .Identifier = id,
            .IdType = FDCAN_STANDARD_ID,
            .TxFrameType = FDCAN_DATA_FRAME,
            .DataLength = dlc_code,
            .ErrorStateIndicator = FDCAN_ESI_ACTIVE,
            .BitRateSwitch = FDCAN_BRS_OFF,
            .FDFormat = FDCAN_CLASSIC_CAN,
            .TxEventFifoControl = FDCAN_NO_TX_EVENTS,
            .MessageMarker = 0,
        };

        if (HAL_FDCAN_AddMessageToTxFifoQ(hfdcan_, &header, (uint8_t*)data) != HAL_OK)
            return -1;

        return length;
    }

    void FDCAN::RxCallback() {
        FDCAN_RxHeaderTypeDef header;
        memset(&header, 0, sizeof(header));
        uint8_t data[MAX_FDCAN_DATA_SIZE];
        memset(data, 0xAA, sizeof(data));  // 先填入 0xAA，便于调试时观察哪些字节被接收数据覆盖

        // 先检查 FIFO0 中是否确实存在待取出的报文。
        uint32_t fill_level = HAL_FDCAN_GetRxFifoFillLevel(hfdcan_, FDCAN_RX_FIFO0);
        fdcan_debug_fill_level = fill_level;
        if (fill_level == 0)
          return;

        HAL_StatusTypeDef status = HAL_FDCAN_GetRxMessage(hfdcan_, FDCAN_RX_FIFO0, &header, data);
        fdcan_debug_hal_status = status;
        fdcan_debug_identifier = header.Identifier;
        fdcan_debug_dlc = header.DataLength;
        for (int i = 0; i < 8; i++) {
          fdcan_debug_data[i] = data[i];
        }

        if (status != HAL_OK)
          return;
            
        uint16_t callback_id = header.Identifier;
        const auto it = id_to_index_.find(callback_id);
        if (it == id_to_index_.end())
            return;
            
        callback_id = it->second;
        
        // 按 ID 找到登记下标，再将原先保存的 args 传给对应回调。
        if (rx_callbacks_[callback_id])
            rx_callbacks_[callback_id](data, rx_args_[callback_id]);
    }

    void FDCAN::ConfigureFilter(uint32_t filter_id) {
        FDCAN_FilterTypeDef filter_config;
        
        /* 配置标准帧掩码过滤器：ID 各位均不参与匹配，标准帧进入 FIFO0。 */
        filter_config.IdType = FDCAN_STANDARD_ID;
        filter_config.FilterIndex = filter_id;
        filter_config.FilterType = FDCAN_FILTER_MASK;
        filter_config.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
        filter_config.FilterID1 = 0x0000;  // 过滤器参考 ID
        filter_config.FilterID2 = 0x0000;  // 过滤器掩码；某位为 0 表示不比较该位

        RM_EXPECT_HAL_OK(HAL_FDCAN_ConfigFilter(hfdcan_, &filter_config),
                         "FDCAN filter configuration failed.");
    }

} /* namespace bsp */

/* 重写 HAL 弱回调：此函数由中断处理链调用，再转发给 FDCAN 类。 */
extern "C" void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef* hfdcan, uint32_t RxFifo0ITs) {
    bsp::FDCAN::RxFifo0Callback(hfdcan, RxFifo0ITs);
}
