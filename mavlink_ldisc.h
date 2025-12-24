#ifndef MAVLINK_LDISC_H
#define MAVLINK_LDISC_H

#include <linux/types.h>

// ID của Line Discipline (Số 29 thường chưa dùng trên Linux)
#define N_MAVLINK 29

// --- CÁC STRUCT LƯU TRỮ DỮ LIỆU ĐÃ GIẢI MÃ ---

typedef struct {
    u32 roll_raw;  // Lưu dạng raw hex để tránh lỗi float trong kernel
    u32 pitch_raw;
    u32 yaw_raw;
} imu_data_t;

typedef struct {
    s32 lat;
    s32 lon;
    s32 alt;          // mm
    s32 relative_alt; // mm
} gps_data_t;

typedef struct {
    u16 voltage;
    s16 current_battery; // Tên biến khác với macro 'current' của kernel
    s8  remaining;
} bat_data_t;

// Struct chính quản lý trạng thái của 1 kết nối
typedef struct {
    // Thống kê
    u32 packets_received;
    u32 last_msg_id;
    
    // Thông tin Drone
    int sys_id;
    int comp_id;
    int base_mode;
    u32 custom_mode;
    bool armed;

    // Các thành phần con
    imu_data_t imu;
    gps_data_t gps;
    bat_data_t bat;

} drone_state_t;

#endif // MAVLINK_LDISC_H