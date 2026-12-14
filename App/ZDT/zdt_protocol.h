/**
 * @file zdt_protocol.h
 * @brief ZDT 自由协议底层：组帧、USART3 DMA 收发、应答匹配、主动上报
 *
 * 手册第 4 章：主机→电机 = Addr + 数据 + 校验(默认固定 0x6B)
 *             电机→主机 = Addr + 功能码 + 数据/状态 + 校验
 */
#ifndef ZDT_PROTOCOL_H
#define ZDT_PROTOCOL_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stddef.h>
#include "main.h"

#ifndef ZDT_DEFAULT_ADDR
#define ZDT_DEFAULT_ADDR 1U
#endif

#ifndef ZDT_DEFAULT_CHECKSUM
#define ZDT_DEFAULT_CHECKSUM 0x6BU
#endif

#ifndef ZDT_DEFAULT_TIMEOUT_MS
#define ZDT_DEFAULT_TIMEOUT_MS 200U
#endif

#define ZDT_TX_BUF_SIZE 64U

/**
 * 1=每帧校验后追加 \\r\\n，方便串口助手按行看（多机帧勿开）。
 * 0=只发协议字节（默认，避免污染 00 AA 总线解析）。
 */
#ifndef ZDT_TX_APPEND_CRLF
#define ZDT_TX_APPEND_CRLF 0
#endif
#define ZDT_RX_BUF_SIZE 64U
#define ZDT_RX_RING_SIZE 256U

/** 固件类型：影响速度/位置等命令字节布局（命令层已分 Emm/X 接口） */
typedef enum {
  ZDT_FW_X = 0,
  ZDT_FW_EMM = 1
} zdt_fw_t;

typedef enum {
  ZDT_OK = 0,
  ZDT_ERR_PARAM,
  ZDT_ERR_BUSY,
  ZDT_ERR_TIMEOUT,   /**< 发命令后超时未收到匹配应答 */
  ZDT_ERR_CHECKSUM,
  ZDT_ERR_ADDR,
  ZDT_ERR_FUNC,
  ZDT_ERR_FORMAT,
  ZDT_ERR_NACK,      /**< 电机回 E2(参数错)/EE(格式错) 等 */
  ZDT_ERR_HAL
} zdt_status_t;

/** 电机主动完成上报（手册：Addr + F5/FB/FD/9A + 9F + 6B） */
typedef enum {
  ZDT_EVT_TORQUE_DONE = 0, /* F5 9F 力矩/夹爪完成 */
  ZDT_EVT_POS_DONE,        /* FB/FD 9F 到位 */
  ZDT_EVT_HOME_DONE        /* 9A 9F 回零完成 */
} zdt_async_evt_t;

typedef void (*zdt_event_cb_t)(zdt_async_evt_t evt, uint8_t addr, uint8_t func);

/* 应答状态字节（手册 4.1.2） */
#define ZDT_ACK_OK       0x02U  /* 命令正确收到 */
#define ZDT_ACK_HOME_LIM 0x12U  /* 已在零点等 */
#define ZDT_ACK_LIM      0x22U  /* 限位触发 */
#define ZDT_ACK_DONE     0x9FU  /* 动作执行完成（主动上报） */
#define ZDT_ACK_PARAM    0xE2U  /* 参数/条件错误 */
#define ZDT_ACK_FORMAT   0xEEU  /* 帧格式错误 */

/** 设置本机通讯的电机地址（写入每条命令的第一个字节） */
void zdt_set_addr(uint8_t addr);
uint8_t zdt_get_addr(void);

void zdt_set_firmware(zdt_fw_t fw);
zdt_fw_t zdt_get_firmware(void);

/** 设置帧尾校验字节；出厂自由协议为固定 0x6B */
void zdt_set_checksum_fixed(uint8_t c);
uint8_t zdt_get_checksum_fixed(void);

/** 最近一次应答的状态字节（02/E2/EE/9F 等），便于联调 */
uint8_t zdt_get_last_ack(void);

/**
 * 旁路统计：收到的 F6/F3 状态应答（不参与控制）。
 * @param ok / nack 可为 NULL
 */
void ZDT_CommStats_Get(uint32_t *ok, uint32_t *nack);
void ZDT_CommStats_Reset(void);

void zdt_put_u16_be(uint8_t *buf, uint16_t v);
void zdt_put_u32_be(uint8_t *buf, uint32_t v);
uint16_t zdt_get_u16_be(const uint8_t *buf);
uint32_t zdt_get_u32_be(const uint8_t *buf);
int32_t zdt_parse_signed_u32(uint8_t sign, uint32_t mag);
int16_t zdt_parse_signed_u16(uint8_t sign, uint16_t mag);

/** 在已填好的命令末尾追加校验字节，返回含校验的总长度 */
uint16_t zdt_frame_append_checksum(uint8_t *frame, uint16_t len_without_cs);

/**
 * 串口收到一段字节后调用（USART IDLE 回调里）。
 * 目的：把原始字节送入协议接收队列，供 zdt_poll_rx 组帧。
 */
void zdt_uart_on_bytes(const uint8_t *data, uint16_t len);

/**
 * 处理接收队列：匹配“正在等待的命令应答”，并把 9F 主动完成放入事件队列。
 * 目的：主循环中持续调用，保证异步到位/回零上报不被丢掉。
 */
void zdt_poll_rx(void);

void zdt_set_event_callback(zdt_event_cb_t cb);

/** 非阻塞取出一个异步完成事件；有事件返回 1，无则 0 */
int zdt_pop_event(zdt_async_evt_t *evt, uint8_t *addr, uint8_t *func);

/**
 * 校验一帧应答是否符合手册格式：地址、功能码、尾校验。
 * expect_addr=0 表示不检查地址（广播应答）。
 */
zdt_status_t zdt_validate_reply(const uint8_t *resp, uint16_t rlen,
                                uint8_t expect_addr, uint8_t expect_func);

/**
 * 【底层发送+等待应答】把已含校验的完整帧经 DMA 发出，并等待匹配功能码的回包。
 * 目的：一次请求-应答事务；超时返回 ZDT_ERR_TIMEOUT。
 * @param req     完整发送帧（含末尾 0x6B）
 * @param resp    收到的应答缓冲区
 * @param resp_len 输入/输出：应答实际长度
 */
zdt_status_t zdt_tx_rx(const uint8_t *req, uint16_t req_len,
                       uint8_t *resp, uint16_t *resp_len,
                       uint32_t timeout_ms);

/**
 * 同 zdt_tx_rx，但显式指定期望应答地址/功能码。
 * 多电机命令 00 AA 发出后，回包功能码是子命令的 F3/F6/FE 等，不是 AA。
 * expect_addr=0 表示不限制应答地址。
 */
zdt_status_t zdt_tx_rx_expect(const uint8_t *req, uint16_t req_len,
                              uint8_t expect_addr, uint8_t expect_func,
                              uint8_t *resp, uint16_t *resp_len,
                              uint32_t timeout_ms);

/** 非阻塞：DMA 发完整帧并开始等应答（立刻返回） */
zdt_status_t zdt_req_begin(const uint8_t *req, uint16_t req_len,
                           uint8_t expect_addr, uint8_t expect_func);

/** 1=正在等应答 */
uint8_t zdt_req_is_pending(void);

/**
 * 轮询非阻塞请求。
 * @return 1=完成；0=仍在等；-1=超时或无事务
 */
int zdt_req_poll(uint8_t *resp, uint16_t *resp_len, uint32_t timeout_ms);

/**
 * 【只发送不收】DMA 发出完整帧，不等待电机回复。
 * 目的：广播或不需要应答的场景。
 */
zdt_status_t zdt_tx_only(const uint8_t *req, uint16_t req_len);

/**
 * 【组帧发送】payload 为不含校验的命令体，内部追加 0x6B，发完并检查状态字节。
 * 目的：给使能/速度/停止等“期待 02/12/22/9F”的命令用。
 * @param expect_func 期望应答中的功能码（应与 payload[1] 一致）
 */
zdt_status_t zdt_cmd_simple(const uint8_t *payload, uint16_t payload_len,
                            uint8_t expect_func, uint32_t timeout_ms);

/**
 * 【组帧发送并取回原始应答】同 simple，但把整帧应答交给调用方解析（读位置等）。
 * 目的：读命令需要从返回数据里解出数值。
 */
zdt_status_t zdt_cmd_raw(const uint8_t *payload, uint16_t payload_len,
                         uint8_t *resp, uint16_t *resp_len,
                         uint32_t timeout_ms);

#ifdef __cplusplus
}
#endif

#endif /* ZDT_PROTOCOL_H */
