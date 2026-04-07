#include "delay.h"
#include "sys.h"
#include "usart.h"
#include "can.h"
#include "canfestival.h"
#include "canfestival_can.h"
#include "canfestival_timer.h"
#include "canfestival_master.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include "data.h"


// ====== SDO Data Type Code======
#define ODT_I8    0x02
#define ODT_I16   0x03
#define ODT_U8    0x05
#define ODT_U16   0x06
#define ODT_U32   0x07


// ===== TPDO反馈变量：定义在 canfestival_master.c =====
extern UNS16     recv_statusword;
extern INTEGER32 recv_actual_vel;
extern INTEGER32 recv_actual_pos;
extern INTEGER16 recv_actual_torque;


void usart_Init(uint32_t baudrate);
void markStartupDone(void);
static void pp_move_rel(uint8_t node, int32_t delta_pos);

// 小端写入工具
static inline void put_u16_le(uint8_t *d, uint16_t v){
    d[0] = (uint8_t)(v & 0xFF);
    d[1] = (uint8_t)((v >> 8) & 0xFF);
}
static inline void put_u32_le(uint8_t *d, uint32_t v){
    d[0] = (uint8_t)(v & 0xFF);
    d[1] = (uint8_t)((v >> 8) & 0xFF);
    d[2] = (uint8_t)((v >> 16) & 0xFF);
    d[3] = (uint8_t)((v >> 24) & 0xFF);
}

typedef struct {
    UNS32 cob_id;
    UNS8  dlc;
    UNS8  valid;
} RPDOConf;

static UNS8     g_cached_node = 0;
static RPDOConf g_rpdo[4];

// ====== RPDO COB-ID======
#define RPDO1_COBID  0x201   // 6040 + 6060 + 607A
#define RPDO2_COBID  0x301   // 60FF + 6071


// ================= CANopen RX 打印/过滤模块 =================
// 作用：
// 1) 按 CANopen 类别打印：HB/TPDO/RPDO/SDO-RX/SDO-TX/NMT/SYNC/EMCY/OTHER
// 2) 可按类别开关：默认关闭HB（防0x701刷屏）
// 3) 可按具体 COB-ID 屏蔽/取消屏蔽（blk / unblk）
// 4) 可只看某个 COB-ID（only / only 0）


// 最大屏蔽 ID 数量
#define ID_FILTER_MAX  16


//给每个类别自动编号
typedef enum {
    LOG_HB = 0,
    LOG_TPDO,
    LOG_RPDO,
    LOG_SDO_RX,
    LOG_SDO_TX,
    LOG_NMT,
    LOG_SYNC,
    LOG_EMCY,
    LOG_OTHER,
    LOG_CLASS_MAX   //类别总数，用来声明数组大小，防止越界
} LogClass;

// ---------- 全局配置 ----------
static uint8_t  g_log_enable = 1;            // 总开关
static uint16_t g_log_only_cob = 0;          // only模式：=0表示关闭；非0表示只打印该COB

// 默认：HB关(防刷屏)，TPDO/RPDO/SDO开，OTHER开
static uint8_t  g_log_class_enable[LOG_CLASS_MAX] = {
    0, // HB
    1, // TPDO
    1, // RPDO
    1, // SDO_RX
    1, // SDO_TX
    1, // NMT
    0, // SYNC
    1, // EMCY
    1  // OTHER
};


static uint16_t g_log_id_blk[ID_FILTER_MAX];  //屏蔽的 COB-ID 列表
static uint8_t  g_log_id_blk_n = 0;           //当前已屏蔽数量

// ---------- 内部工具 ----------
static LogClass classify_cob(uint16_t cob)
{
    //按位与分类

    // Heartbeat: 0x700 + node
    if ((cob & 0x780) == 0x700) return LOG_HB;

    // TPDO1..4: 0x180/0x280/0x380/0x480 + node
    if ((cob & 0x780) == 0x180 ||
        (cob & 0x780) == 0x280 ||
        (cob & 0x780) == 0x380 ||
        (cob & 0x780) == 0x480) return LOG_TPDO;

    // RPDO1..4: 0x200/0x300/0x400/0x500 + node
    if ((cob & 0x780) == 0x200 ||
        (cob & 0x780) == 0x300 ||
        (cob & 0x780) == 0x400 ||
        (cob & 0x780) == 0x500) return LOG_RPDO;

    // SDO: 0x580/0x600 + node
    if ((cob & 0x780) == 0x580) return LOG_SDO_RX;
    if ((cob & 0x780) == 0x600) return LOG_SDO_TX;

    // NMT: 0x000
    if (cob == 0x000) return LOG_NMT;


    //0x080 只能是 SYNC   0x081~0x0FF 每条都是对应节点的 EMCY
    // SYNC: 0x080
    if (cob == 0x080) return LOG_SYNC;

    // EMCY: 0x080 + node（0x081..0x0FF）
    if ((cob & 0x780) == 0x080 && cob != 0x080) return LOG_EMCY;

    return LOG_OTHER;
}

static const char* logclass_name(LogClass c)
{
    switch (c) {
        case LOG_HB:     return "HB";
        case LOG_TPDO:   return "TPDO";
        case LOG_RPDO:   return "RPDO";
        case LOG_SDO_RX: return "SDO-RX";
        case LOG_SDO_TX: return "SDO-TX";
        case LOG_NMT:    return "NMT";
        case LOG_SYNC:   return "SYNC";
        case LOG_EMCY:   return "EMCY";
        default:         return "OTHER";
    }
}

static int idblk_find(uint16_t cob)
{
    // 遍历目前已有的黑名单列表
    for (uint8_t i = 0; i < g_log_id_blk_n; i++) {
        // 如果找到就返回在数组里的下标
        if (g_log_id_blk[i] == cob) return (int)i;
    }
    return -1;
}

static uint8_t idblk_hit(uint16_t cob)
{
    // 调用上面的查找函数
    // 如果返回的下标 >= 0，说明找到了（在黑名单里）
    // 如果返回 -1，说明没找到（不在黑名单里）
    return (idblk_find(cob) >= 0);
}

// ---------- 串口命令调用 ----------
// 功能:	使能或关闭 CANLOG 打印
void canlog_enable(uint8_t en)
{
   if (en == 0)
    {
        g_log_enable = 0;
    }
    else
    {
        g_log_enable = 1;
    }
}


void canlog_only_set(uint16_t cob)   // cob=0 关闭 only
{
    //直接记录要单独查看的 COB-ID；如果传 0 表示关闭仅看模式
    g_log_only_cob = cob;
}


// 打开/关闭某一类帧
void canlog_class_enable(LogClass cls, uint8_t en)
{
    if (cls >= LOG_CLASS_MAX) {
        return;
    }

    //根据 en 决定开还是关
    if (en == 0)
    {
        g_log_class_enable[cls] = 0;
    }
    else
    {
        g_log_class_enable[cls] = 1;
    }
}

void canlog_blk_add(uint16_t cob)
{
    // 已经存在于黑名单就不再添加 
    if (idblk_find(cob) == 1) {
        return;
    }

    // 未满才添加
    if (g_log_id_blk_n < ID_FILTER_MAX) {
        g_log_id_blk[g_log_id_blk_n] = cob;
        g_log_id_blk_n += 1;
    }
}

// 从黑名单删除指定 COB-ID
void canlog_blk_del(uint16_t cob)
{
    int idx = idblk_find(cob);

     // 没找到就退出 
    if (idx < 0) {
        return;
    }

    // 向前移动覆盖删除的条目
    for (uint8_t i = (uint8_t)idx; i + 1 < g_log_id_blk_n; i++) {
        g_log_id_blk[i] = g_log_id_blk[i + 1];
    }

    // 列表长度减1
    g_log_id_blk_n--;
}

// 打印当前 CANLOG 配置状态
void canlog_status_print(void)
{
    printf("=== CANLOG STATUS ===\r\n");
    printf("enable=%u\r\n", (unsigned)g_log_enable);
    printf("only=0x%03X\r\n", (unsigned)g_log_only_cob);

    printf("class: HB=%u TPDO=%u RPDO=%u SDO_RX=%u SDO_TX=%u NMT=%u SYNC=%u EMCY=%u OTHER=%u\r\n",
           g_log_class_enable[LOG_HB],
           g_log_class_enable[LOG_TPDO],
           g_log_class_enable[LOG_RPDO],
           g_log_class_enable[LOG_SDO_RX],
           g_log_class_enable[LOG_SDO_TX],
           g_log_class_enable[LOG_NMT],
           g_log_class_enable[LOG_SYNC],
           g_log_class_enable[LOG_EMCY],
           g_log_class_enable[LOG_OTHER]);

    printf("blk list (%u/%u): \r\n", (unsigned)g_log_id_blk_n, (unsigned)ID_FILTER_MAX);

    for (uint8_t i=0; i<g_log_id_blk_n; i++) {
        printf("0x%03X ", (unsigned)g_log_id_blk[i]);
    }

}

// ---------- RX 打印核心（在中断里调用） ----------
static uint8_t canlog_should_print(uint16_t cob)
{
    // 不允许打印直接返回
    if (g_log_enable == 0 ) {
        return 0;
    }

    // only 模式下，只打印指定的 COB-ID
    if (g_log_only_cob && cob != g_log_only_cob) {
        return 0;
    }

    // 黑名单里有的 COB-ID 不打印
    if (idblk_hit(cob) != 0) {
        return 0;
    }

    //查找是否在某个类别
    LogClass cls = classify_cob(cob);

    //查配置表看该类别是否允许打印
    return g_log_class_enable[cls];
}


void canlog_on_rx_frame_print(const Message * m)
{
    if (m == NULL) {  // 检查消息指针是否有效，防止空指针访问
        return ;
    }

    // rtr=1是远程帧，用于请求发送数据，不包含实际数据，忽略不打印
    // rtr=0是数据帧，包含实际数据，打印
    if (m->rtr == 1) { 
        return; 
    }

    // 获取COB-ID并判断是否需要打印
    uint16_t cob = (uint16_t)m->cob_id;
    if (!canlog_should_print(cob)) {
        return;
    }

    // 分类并打印
    LogClass cls = classify_cob(cob);

    printf("[RX][%s] COB=0x%03X dlc=%u : \r\n", logclass_name(cls), (unsigned)cob, (unsigned)m->len);

    // 打印数据内容
    for (uint8_t i=0; i<m->len; i++) {
        printf("%02X  ", m->data[i]);
    }

    printf("\r\n");

}


/*********** 内部 SDO 读工具 ***********/
static int sdo_read_u32(uint8_t node, uint16_t idx, uint8_t sub, UNS32 *out)
{
    closeSDOtransfer(&Master_Data, node, SDO_CLIENT);

    UNS8  res;
    UNS32 size = 4, abort = 0;
    UNS32 timer_cnt = 0;

    res = readNetworkDict(&Master_Data, node, idx, sub, 0, NULL);
    if(res != 0) {
        return -1;
    }


    while(getReadResultNetworkDict(&Master_Data, node, (UNS8*)out, &size, &abort) == SDO_UPLOAD_IN_PROGRESS){
        delay_ms(2);
        timer_cnt += 2;
        if(timer_cnt > SDO_TIMEOUT_MS) {
            closeSDOtransfer(&Master_Data, node, SDO_CLIENT);
            printf("[SDO] Read Timeout: Node %d Idx 0x%04X\r\n", node, idx);
            return -3;
        }
    }

    closeSDOtransfer(&Master_Data, node, SDO_CLIENT);
    if(abort) {
        printf("[SDO] Read Abort: 0x%lX\r\n", abort);
        return -2;
    }
    return 0;
}

static int sdo_read_u8(uint8_t node, uint16_t idx, uint8_t sub, UNS8 *out)
{
    UNS32 tmp = 0;
    int r = sdo_read_u32(node, idx, sub, &tmp);
    if(r) return r;
    *out = (UNS8)(tmp & 0xFF);
    return 0;
}



/*********** 底层 CAN 发送 ***********/
static int can_send_ext(UNS32 cob_id, const uint8_t *data, uint8_t len)
{
    if(len > 8) len = 8;
    Message msg;
    msg.cob_id = (UNS16)(cob_id & 0x7FF);
    msg.rtr    = NOT_A_REQUEST;
    msg.len    = len;
    memcpy(msg.data, data, len);
    if (canSend(Master_Data.canHandle, &msg) != 0) {
        return -1;
    }
    return 0;
}

/*********** 写死 RPDO1/2 的高层封装 ***********/
// RPDO1: 6040(16) + 6060(8) + 607A(32) => 7byte
static void rpdo1_send_pp(uint8_t node, uint16_t cw, int8_t mode, int32_t pos)
{
    (void)node;
    uint8_t buf[7];
    put_u16_le(&buf[0], cw);
    buf[2] = (uint8_t)mode;
    put_u32_le(&buf[3], (uint32_t)pos);

    can_send_ext(RPDO1_COBID, buf, 7);

    printf("[RPDO1-PP] CW=0x%04X Mode=%d Pos=%ld -> COB-ID=0x%03X\r\n",
           cw, (int)mode, (long)pos, RPDO1_COBID);
}

// RPDO2: 60FF(32) + 6071(16) => 6byte
static void rpdo2_send_pv(uint8_t node, int32_t vel)
{
    (void)node;
    uint8_t buf[6];
    put_u32_le(&buf[0], (uint32_t)vel);
    put_u16_le(&buf[4], 0);

    can_send_ext(RPDO2_COBID, buf, 6);

    printf("[RPDO2-PV] Vel=%ld -> COB-ID=0x%03X\r\n",
           (long)vel, RPDO2_COBID);
}

static void rpdo2_send_pt(uint8_t node, int16_t torque)
{
    (void)node;
    uint8_t buf[6];
    put_u32_le(&buf[0], 0);
    put_u16_le(&buf[4], (uint16_t)torque);

    can_send_ext(RPDO2_COBID, buf, 6);

    printf("[RPDO2-PT] Torque=%d -> COB-ID=0x%03X\r\n",
           (int)torque, RPDO2_COBID);
}

/*********** 使用节点当前 RPDO 配置的通用函数 ***********/
int sendRPDO_conf(uint8_t node_id, uint8_t pdo_num, const uint8_t *data, uint8_t len)
{
    if (node_id < 1 || node_id > 127 || pdo_num < 1 || pdo_num > 4) {
        printf("错误: 节点ID范围1-127, PDO编号范围1-4\r\n");
        return -1;
    }

    RPDOConf *c = &g_rpdo[pdo_num - 1];
    if(!c->valid){
        printf("RPDO%d 未启用或 COB-ID 无效，请检查 0x140%u/0x160%u 配置\r\n",
               pdo_num, pdo_num-1, pdo_num-1);
        return -2;
    }

    uint8_t txlen = (len == 0) ? c->dlc : len;
    if(len != 0 && len != c->dlc){
        printf("[警告] 发送长度(%u) 与映射长度(%u) 不一致，仍按发送长度发\r\n", len, c->dlc);
    }

    int r = can_send_ext(c->cob_id, data, txlen);
    if(r) {
        printf("RPDO%d 发送失败 (COB-ID=0x%03lX)\r\n", pdo_num, (unsigned long)c->cob_id);
        return -3;
    }
    printf("RPDO%d 已发送 -> node %u, COB-ID=0x%03lX, DLC=%u\r\n",
           pdo_num, node_id, (unsigned long)c->cob_id, txlen);
    return 0;
}

/*********** NMT ***********/
void sendNMT(uint8_t node_id, uint8_t command)
{
    UNS8 ret = masterSendNMTstateChange(&Master_Data, node_id, command);
    if (ret == 0) {
        printf("[NMT] Sent -> Cmd=0x%02X Node=%u\r\n", command, node_id);
    } else {
        printf("[NMT] send failed, ret=%u (Cmd=0x%02X Node=%u)\r\n", ret, command, node_id);
    }
}

/*********** SDO 写/读 ***********/
int canopen_send_sdo(uint8_t node_id, uint16_t index, uint8_t subindex,
                     uint8_t data_type, uint32_t data, uint8_t data_size)
{
    uint8_t sdo_data[4] = {0};
    memcpy(sdo_data, &data, data_size);

    closeSDOtransfer(&Master_Data, node_id, SDO_CLIENT);

    UNS8  res;
    UNS32 abort_code = 0;
    UNS32 timer_cnt = 0;

    res = writeNetworkDict(&Master_Data, node_id, index, subindex,
                           data_size, data_type, sdo_data, 0);

    if (res != 0) {
        printf("[SDO] Write Request Failed: %u\r\n", res);
        return -1;
    }

    while (getWriteResultNetworkDict(&Master_Data, node_id, &abort_code) == SDO_DOWNLOAD_IN_PROGRESS) {
        delay_ms(2);
        timer_cnt += 2;
        if(timer_cnt > SDO_TIMEOUT_MS) {
            closeSDOtransfer(&Master_Data, node_id, SDO_CLIENT);
            printf("[SDO] Write Timeout: Node %d Idx 0x%04X\r\n", node_id, index);
            return -3;
        }
    }

    closeSDOtransfer(&Master_Data, node_id, SDO_CLIENT);

    if (abort_code != 0) {
        printf("[SDO] Write Abort: 0x%lX\r\n", abort_code);
        return -2;
    }

    return 0;
}

void canopen_read_sdo_print(uint8_t node_id, uint16_t index, uint8_t subindex)
{
    uint8_t buf[8];
    UNS32 size = sizeof(buf);
    UNS32 abort_code = 0;
    UNS32 timer_cnt = 0;

    closeSDOtransfer(&Master_Data, node_id, SDO_CLIENT);

    if (readNetworkDict(&Master_Data, node_id, index, subindex, 0, NULL) != 0) {
        printf("Read Req Fail\r\n");
        return;
    }

    while (getReadResultNetworkDict(&Master_Data, node_id, buf, &size, &abort_code) == SDO_UPLOAD_IN_PROGRESS) {
        delay_ms(2);
        timer_cnt += 2;
        if(timer_cnt > SDO_TIMEOUT_MS) {
            closeSDOtransfer(&Master_Data, node_id, SDO_CLIENT);
            printf("Read Timeout\r\n");
            return;
        }
    }

    closeSDOtransfer(&Master_Data, node_id, SDO_CLIENT);

    if (abort_code != 0) {
        printf("Read Abort: 0x%lX\r\n", abort_code);
    } else {
        unsigned long long val = 0;
        for (UNS32 i=0; i<size && i<8; ++i) val |= ((unsigned long long)buf[i]) << (8*i);
        printf("Val: 0x%llX (size=%lu)\r\n", val, (unsigned long)size);
    }
}

/*********** PV 模式 ***********/
static void pv_set_speed_sdo(uint8_t node, int32_t speed)
{
    canopen_send_sdo(node, 0x60FF, 0x00, ODT_U32, (uint32_t)speed, 4);
    printf("[PV-SDO] node=%u speed=%ld\r\n", node, (long)speed);
}

/*********** 一键 PV：初始化 + RPDO2 速度 ***********/
static void pv_run(uint8_t node, int32_t speed)
{
    canopen_send_sdo(node, 0x6060, 0x00, ODT_I8,  0x03,   1);

    canopen_send_sdo(node, 0x6040, 0x00, ODT_U16, 0x0006, 2);
    canopen_send_sdo(node, 0x6040, 0x00, ODT_U16, 0x0007, 2);
    canopen_send_sdo(node, 0x6040, 0x00, ODT_U16, 0x000F, 2);

    delay_ms(10);

    rpdo2_send_pv(node, speed);

    printf("[PV] node=%u speed=%ld via RPDO2(0x%03X)\r\n",
           node, (long)speed, RPDO2_COBID);
}

/*********** PP 模式 & 触发（通过 RPDO1） ***********/
static void pp_init_enable(uint8_t node)
{
    canopen_send_sdo(node, 0x6060, 0x00, ODT_I8, 0x01, 1);

    canopen_send_sdo(node, 0x6040, 0x00, ODT_U16, 0x0006, 2);
    delay_ms(5);
    canopen_send_sdo(node, 0x6040, 0x00, ODT_U16, 0x0007, 2);
    delay_ms(5);
    canopen_send_sdo(node, 0x6040, 0x00, ODT_U16, 0x000F, 2);
    delay_ms(10);
}

static void pp_move_trigger(uint8_t node, int32_t target, uint8_t is_relative)
{
    uint16_t cw_base = 0x000F;
    cw_base |= (1 << 5);
    if (is_relative) cw_base |= (1 << 6);

    uint16_t cw_clear = cw_base & ~(1 << 4);
    uint16_t cw_set   = cw_base |  (1 << 4);

    rpdo1_send_pp(node, cw_clear, 0x01, target);
    delay_ms(2);

    rpdo1_send_pp(node, cw_set, 0x01, target);
    delay_ms(2);

    rpdo1_send_pp(node, cw_clear, 0x01, target);

    printf("[PP] Node %u Move %s -> %ld (via RPDO1)\r\n",
           node, is_relative ? "REL" : "ABS", (long)target);
}

static void pp_move_abs(uint8_t node, int32_t target_abs)
{
    pp_move_trigger(node, target_abs, 0);
}

static void pp_move_rel(uint8_t node, int32_t distance)
{
    pp_move_trigger(node, distance, 1);
}

// 如果指定了速度，先发 SDO 设置 0x6081
static void helper_set_profile_speed(uint8_t node, long speed)
{
    // 修改 0x6081 (Profile Velocity)
    canopen_send_sdo(node, 0x6081, 0x00, ODT_U32, (uint32_t)speed, 4);
    // 稍微延时让从站和G4处理参数
    delay_ms(5); 

    printf("Set Profile Speed: %ld\r\n", speed);
}

/*********** Homing ***********/
static void homing_run(uint8_t node, int8_t method)
{
    if(canopen_send_sdo(node, 0x6060, 0x00, ODT_I8, 0x06, 1)) return;
    if(canopen_send_sdo(node, 0x6098, 0x00, ODT_I8, (uint32_t)(uint8_t)method, 1)) return;

    canopen_send_sdo(node, 0x6040, 0x00, ODT_U16, 0x0006, 2);
    delay_ms(5);
    canopen_send_sdo(node, 0x6040, 0x00, ODT_U16, 0x0007, 2);
    delay_ms(5);
    canopen_send_sdo(node, 0x6040, 0x00, ODT_U16, 0x000F, 2);
    delay_ms(10);

    canopen_send_sdo(node, 0x6040, 0x00, ODT_U16, 0x001F, 2);

    printf("[Homing] Node %u Method %d Started.\r\n", node, method);
}

/*********** Profile Torque 模式（SDO设置模式 + RPDO2写力矩） ***********/
static void pt_set_torque_sdo(uint8_t node, int16_t torque)
{
    canopen_send_sdo(node, 0x6071, 0x00, ODT_I16, (uint32_t)(uint16_t)torque, 2);
    printf("[PT-SDO] node=%u target_torque=%d\r\n", node, torque);
}

static void pt_init_enable(uint8_t node)
{
    if(canopen_send_sdo(node, 0x6060, 0x00, ODT_I8, 0x04, 1) != 0) return;

    canopen_send_sdo(node, 0x6040, 0x00, ODT_U16, 0x0006, 2);
    delay_ms(5);
    canopen_send_sdo(node, 0x6040, 0x00, ODT_U16, 0x0007, 2);
    delay_ms(5);
    canopen_send_sdo(node, 0x6040, 0x00, ODT_U16, 0x000F, 2);
    delay_ms(10);

    printf("[PT] Node %u Mode=4 (Torque) Enabled.\r\n", node);
}

static void pt_run(uint8_t node, int16_t torque)
{
    sendNMT(node, 0x01);
    delay_ms(5);

    pt_init_enable(node);
    rpdo2_send_pt(node, torque);
}

/*********** 串口命令解析 ***********/
void parse_uart_cmd(char *cmd)
{
    if (strncmp(cmd, "sdor", 4) == 0) {
        uint8_t node, sub; uint16_t index;
        if (sscanf(cmd, "sdor %hhu %hx %hhx", &node, &index, &sub) == 3) {
            canopen_read_sdo_print(node, index, sub);
        } else { printf("Err: sdor <node> <idx> <sub>\r\n"); }
        return;
    }

    else if (strncmp(cmd, "sdo ", 4) == 0) {
        uint8_t node, sub, size; uint16_t index; uint32_t val;
        if (sscanf(cmd, "sdo %hhu %hx %hhx %hhu %lx", &node, &index, &sub, &size, &val) == 5) {
            uint8_t dtype = (size==1)?ODT_U8 : (size==2)?ODT_U16 : ODT_U32;
            canopen_send_sdo(node, index, sub, dtype, val, size);
        } else { printf("Err: sdo <node> <idx> <sub> <sz> <val>\r\n"); }
        return;
    }

    else if (strncmp(cmd, "pdo", 3) == 0) {
        uint8_t node, pdo_num; uint8_t d[8]; int n;
        n = sscanf(cmd, "pdo %hhu %hhu %hhx %hhx %hhx %hhx %hhx %hhx %hhx %hhx",
                   &node, &pdo_num, &d[0], &d[1], &d[2], &d[3], &d[4], &d[5], &d[6], &d[7]);
        if (n >= 4) {
            printf("用法: pdo <node> <pdo#1-4> <b0> [b1..b7]\r\n");
        } 
        return;
    }

    else if (strncmp(cmd, "nmt", 3) == 0) {
        uint8_t node; char action[20];
        if (sscanf(cmd, "nmt %hhu %19s", &node, action) == 2) {
            uint8_t cs;
            if      (strcmp(action, "start")    == 0) cs = 0x01;
            else if (strcmp(action, "stop")     == 0) cs = 0x02;
            else if (strcmp(action, "preop")    == 0) cs = 0x80;
            else if (strcmp(action, "reset")    == 0) cs = 0x81;
            else if (strcmp(action, "resetcom") == 0) cs = 0x82;
            else { printf("未知 NMT 命令: %s\r\n", action); return; }
            sendNMT(node, cs);
        } else {
            printf("用法: nmt <node> <start|stop|preop|reset|resetcom>\r\n");
        }
        return;
    }

    else if (strncmp(cmd, "pv ", 3) == 0) {
        uint8_t node; long spd;
        if (sscanf(cmd, "pv %hhu %ld", &node, &spd) == 2) {
            sendNMT(node, 0x01);
            pv_run(node, (int32_t)spd);
        } else {
            printf("用法: pv <node> <speed>\r\n");
        }
        return;
    }

    else if (strncmp(cmd, "cv ", 3) == 0) {
        uint8_t node; long rpm;
        if (sscanf(cmd, "cv %hhu %ld", &node, &rpm) == 2) {
            rpdo2_send_pv(node, (int32_t)rpm);
        } else {
            printf("用法: cv <node> <rpm>\r\n");
        }
        return;
    }

    //  PP 命令 (绝对位置 + 初始化)
    else if (strncmp(cmd, "pp ", 3) == 0) {
        uint8_t node; long pos; long speed = 0;
        // 尝试解析 3 个参数
        int n = sscanf(cmd, "pp %hhu %ld %ld", &node, &pos, &speed);
        
        // 如果输入了第3个参数(速度)
        if (n == 3) {
            // 通过 SDO 修改 0x6081
            canopen_send_sdo(node, 0x6081, 0x00, ODT_U32, (uint32_t)speed, 4);
            delay_ms(5); // 给从站一点处理时间
        }
        
        sendNMT(node, 0x01); // NMT Start
        pp_init_enable(node);
        pp_move_abs(node, (int32_t)pos);
    }

    //  CP 命令 (绝对位置 - 直接触发)
    else if (strncmp(cmd, "cp ", 3) == 0) {
        uint8_t node; long pos; long speed = 0;
        int n = sscanf(cmd, "cp %hhu %ld %ld", &node, &pos, &speed);
        
        if (n == 3) {
            canopen_send_sdo(node, 0x6081, 0x00, ODT_U32, (uint32_t)speed, 4);
            delay_ms(5);
        }
        pp_move_abs(node, (int32_t)pos);
    }

    // PR 命令 (相对位置 + 初始化)
    else if (strncmp(cmd, "pr ", 3) == 0) {
        uint8_t node; long delta; long speed = 0;
        int n = sscanf(cmd, "pr %hhu %ld %ld", &node, &delta, &speed);
        
        if (n == 3) {
            canopen_send_sdo(node, 0x6081, 0x00, ODT_U32, (uint32_t)speed, 4);
            delay_ms(5);
        }
        
        sendNMT(node, 0x01);
        pp_init_enable(node);
        pp_move_rel(node, (int32_t)delta);
    }

    // CR 命令 (相对位置 - 直接触发)
    else if (strncmp(cmd, "cr ", 3) == 0) {
        uint8_t node; long delta; long speed = 0;
        int n = sscanf(cmd, "cr %hhu %ld %ld", &node, &delta, &speed);
        
        if (n == 3) {
            canopen_send_sdo(node, 0x6081, 0x00, ODT_U32, (uint32_t)speed, 4);
            delay_ms(5);
        }
        
        pp_move_rel(node, (int32_t)delta);
    }

    else if (strncmp(cmd, "hm ", 3) == 0) {
        uint8_t node; int method;
        if (sscanf(cmd, "hm %hhu %d", &node, &method) == 2) {
            sendNMT(node, 0x01);
            homing_run(node, (int8_t)method);
        } else {
            printf("用法: hm <node> <method>\r\n");
        }
        return;
    }

    else if (strncmp(cmd, "pt ", 3) == 0) {
        uint8_t node; long trq;
        if (sscanf(cmd, "pt %hhu %ld", &node, &trq) == 2) {
            pt_run(node, (int16_t)trq);
        } else {
            printf("用法: pt <node> <torque (1000=100%%)>\r\n");
        }
        return;
    }

    else if (strncmp(cmd, "ct ", 3) == 0) {
        uint8_t node; long trq;
        if (sscanf(cmd, "ct %hhu %ld", &node, &trq) == 2) {
            rpdo2_send_pt(node, (int16_t)trq);
        } else {
            printf("用法: ct <node> <torque>\r\n");
        }
        return;
    }

    else if (strncmp(cmd, "status", 6) == 0)
    {
        printf("=== 从站反馈 ===\r\n");
        printf("状态字: 0x%04X\r\n", (unsigned)recv_statusword);
        printf("实际速度: %ld\r\n", (long)recv_actual_vel);
        printf("实际位置: %ld\r\n", (long)recv_actual_pos);
        printf("实际力矩: %d\r\n", (int)recv_actual_torque);
        return;
    }

    else if (strncmp(cmd, "halt", 4) == 0) {
        uint8_t node=1; sscanf(cmd, "halt %hhu", &node);
        canopen_send_sdo(node, 0x6040, 0x00, ODT_U16, 0x010F, 2);
        return;
    }

    else if (strncmp(cmd, "qstop", 5) == 0) {
        uint8_t node=1; sscanf(cmd, "qstop %hhu", &node);
        canopen_send_sdo(node, 0x6040, 0x00, ODT_U16, 0x0002, 2);
        return;
    }


    else if (strncmp(cmd, "log", 3) == 0)
    {
        char a[16]={0}, b[16]={0};
        unsigned id = 0;

        //log status 
        if (sscanf(cmd, "log %15s", a) == 1 && !strcmp(a,"status")) {
            canlog_status_print();
            return;
        }

        //log on / log off 全局总开关 on表示允许任何报文通过 off表示全部屏蔽
        if (sscanf(cmd, "log %15s", a) == 1) {
            if (!strcmp(a,"on"))  { canlog_enable(1); printf("log on\r\n"); return; }
            if (!strcmp(a,"off")) { canlog_enable(0); printf("log off\r\n"); return; }
        }

        //log only <cob> 除cob以外全部屏蔽
        if (sscanf(cmd, "log only %x", &id) == 1) {
            canlog_only_set((uint16_t)id);
            printf("log only = 0x%03X\r\n", (unsigned)((uint16_t)id));
            return;
        }

        //log id <cob> <on|off> 对单个cob进行开关
        if (sscanf(cmd, "log id %x %15s", &id, a) == 2) {
            uint16_t cob = (uint16_t)id;
            if (!strcmp(a,"off")) {
                canlog_blk_add(cob);
                printf("log id 0x%03X off\r\n", (unsigned)cob);
            } else if (!strcmp(a,"on")) {
                canlog_blk_del(cob);
                printf("log id 0x%03X on\r\n", (unsigned)cob);
            } else {
                printf("Usage: log id <cob_hex> <on|off>\r\n");
            }
            return;
        }

        // log hb/sdo/tpdo/rpdo/other on/off
        if (sscanf(cmd, "log %15s %15s", a, b) == 2) {
            uint8_t en = (!strcmp(b,"on")) ? 1 : (!strcmp(b,"off")) ? 0 : 2;
            if (en==2) { printf("Usage: log <hb|sdo|tpdo|rpdo|other> <on|off>\r\n"); return; }
            if (!strcmp(a,"hb"))   { canlog_class_enable(LOG_HB, en); printf("log hb %s\r\n", b); return; }
            if (!strcmp(a,"sdo"))  { canlog_class_enable(LOG_SDO_RX, en); canlog_class_enable(LOG_SDO_TX, en); printf("log sdo %s\r\n", b); return; }
            if (!strcmp(a,"tpdo")) { canlog_class_enable(LOG_TPDO, en); printf("log tpdo %s\r\n", b); return; }
            if (!strcmp(a,"rpdo")) { canlog_class_enable(LOG_RPDO, en); printf("log rpdo %s\r\n", b); return; }
            if (!strcmp(a,"other")){ canlog_class_enable(LOG_OTHER, en); printf("log other %s\r\n", b); return; }

            printf("Unknown log class\r\n");
            return;
        }

        return;
    }

    printf("未知命令\r\n");
}


int main(void)
{
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
	
	
	SystemInit();                       // 配置 RCC，更新 SystemCoreClock
    SysTick_Config(SystemCoreClock / 1000); // 开启1 ms 中断

    delay_init();

    TIM3_Int_Init(4999, 71); // 5ms CanFestival 定时器

    usart_Init(115200);

    canfestival_can_init(CAN_SJW_1tq, CAN_BS2_5tq, CAN_BS1_6tq, 3, CAN_Mode_Normal);

    setNodeId(&Master_Data, 0x7F);
    setState(&Master_Data, Initialisation);
    setState(&Master_Data, Pre_operational);
    setState(&Master_Data, Operational);

    markStartupDone();

    delay_ms(50);

    printf("主站启动完成\r\n");

    char uart_buf[128];

    while (1)
    {
        if (USART_Gets(uart_buf, sizeof(uart_buf)))
        {
            parse_uart_cmd(uart_buf);
        }

        // 把从站回来的帧全部打印到串口助手
        can_rxlog_poll_print();
    }
}



