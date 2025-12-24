#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/tty.h>
#include <linux/tty_driver.h>
#include <linux/tty_flip.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>
#include <linux/uaccess.h>
#include <linux/slab.h>
#include <linux/version.h>

#define MAVLINK_USE_MESSAGE_INFO 0
#define MAVLINK_COMM_NUM_BUFFERS 1

#ifndef __KERNEL__
#define __KERNEL__
#endif

#ifdef current
#undef current
#endif

#include "Mavlink/common/mavlink.h"

#define current get_current()

#include "mavlink_ldisc.h"

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Dwoyng");
MODULE_DESCRIPTION("MAVLink TTY Line Discipline Driver (Kernel 6.x)");

struct mav_internal_data {
    mavlink_message_t m_msg;
    mavlink_status_t m_status;
    drone_state_t state;
    unsigned long bytes_received;
};

static struct mav_internal_data *g_data = NULL;

// --- FORWARD DECLARATIONS ---
static void handle_complete_message(struct mav_internal_data *md);

// --- XỬ LÝ GÓI TIN ---
static void handle_complete_message(struct mav_internal_data *md) {
    mavlink_message_t *msg = &md->m_msg;
    drone_state_t *st = &md->state;

    st->packets_received++;
    st->last_msg_id = msg->msgid;
    st->sys_id = msg->sysid;
    st->comp_id = msg->compid;

    printk(KERN_DEBUG "MAVLINK: MSG_ID=%u from sys=%u comp=%u\n", 
           msg->msgid, msg->sysid, msg->compid);

    switch (msg->msgid) {
        case MAVLINK_MSG_ID_HEARTBEAT: {
            mavlink_heartbeat_t hb;
            mavlink_msg_heartbeat_decode(msg, &hb);
            st->custom_mode = hb.custom_mode;
            st->base_mode = hb.base_mode;
            st->armed = (hb.base_mode & MAV_MODE_FLAG_SAFETY_ARMED);
            printk(KERN_INFO "MAVLINK: HEARTBEAT (mode=%u, armed=%d)\n", 
                   hb.custom_mode, st->armed);
            break;
        }
        case MAVLINK_MSG_ID_SYS_STATUS: {
            mavlink_sys_status_t sys;
            mavlink_msg_sys_status_decode(msg, &sys);
            st->bat.voltage = sys.voltage_battery;
            st->bat.current_battery = sys.current_battery;
            st->bat.remaining = sys.battery_remaining;
            printk(KERN_INFO "MAVLINK: SYS_STATUS (bat=%umV)\n", sys.voltage_battery);
            break;
        }
        case MAVLINK_MSG_ID_ATTITUDE: {
            mavlink_attitude_t att;
            mavlink_msg_attitude_decode(msg, &att);
            memcpy(&st->imu.roll_raw,  &att.roll,  4);
            memcpy(&st->imu.pitch_raw, &att.pitch, 4);
            memcpy(&st->imu.yaw_raw,   &att.yaw,   4);
            printk(KERN_INFO "MAVLINK: ATTITUDE (R/P/Y received)\n");
            break;
        }
        case MAVLINK_MSG_ID_GLOBAL_POSITION_INT: {
            mavlink_global_position_int_t gps;
            mavlink_msg_global_position_int_decode(msg, &gps);
            st->gps.lat = gps.lat;
            st->gps.lon = gps.lon;
            st->gps.alt = gps.alt;
            st->gps.relative_alt = gps.relative_alt;
            printk(KERN_INFO "MAVLINK: GPS (lat=%d, lon=%d)\n", gps.lat, gps.lon);
            break;
        }
        default:
            if (st->packets_received % 50 == 0) {
                printk(KERN_DEBUG "MAVLINK: Unknown MSG_ID=%u\n", msg->msgid);
            }
            break;
    }
}

// --- TTY LDISC CALLBACKS ---

static int mav_tty_open(struct tty_struct *tty) {
    struct mav_internal_data *md;
    mavlink_message_t msg;
    uint8_t buf[300];
    int len;

    md = kzalloc(sizeof(*md), GFP_KERNEL);
    if (!md) return -ENOMEM;

    memset(&md->m_msg, 0, sizeof(mavlink_message_t));
    memset(&md->m_status, 0, sizeof(mavlink_status_t));
    md->bytes_received = 0;

    tty->disc_data = md;
    g_data = md;
    
    tty->receive_room = 65536;
    set_bit(TTY_NO_WRITE_SPLIT, &tty->flags);
    
    if (tty->driver->ops && tty->driver->ops->flush_chars) {
        tty->driver->ops->flush_chars(tty);
    }
    
    printk(KERN_INFO "MAVLINK_LDISC: Attached to %s (receive_room=%d)\n", 
           tty->name, tty->receive_room);
    
    // Gửi REQUEST_DATA_STREAM
    mavlink_msg_request_data_stream_pack(
        255, 0, &msg, 1, 0,
        MAV_DATA_STREAM_ALL, 10, 1
    );
    
    len = mavlink_msg_to_send_buffer(buf, &msg);
    
    if (tty->ops->write) {
        tty->ops->write(tty, buf, len);
        printk(KERN_INFO "MAVLINK: Sent REQUEST_DATA_STREAM (ALL at 10Hz)\n");
    }
    
    return 0;
}

static void mav_tty_close(struct tty_struct *tty) {
    struct mav_internal_data *md = tty->disc_data;
    if (md) {
        printk(KERN_INFO "MAVLINK_LDISC: Detached. Total bytes: %lu, packets: %u\n",
               md->bytes_received, md->state.packets_received);
        if (g_data == md) g_data = NULL;
        kfree(md);
        tty->disc_data = NULL;
    }
}

static void mav_tty_receive_buf(struct tty_struct *tty, const u8 *cp, 
                                 const u8 *fp, size_t count) {
    struct mav_internal_data *md = tty->disc_data;
    size_t i;

    if (!md) return;

    md->bytes_received += count;

    if (md->bytes_received % 1000 == 0) {
        printk(KERN_INFO "MAVLINK: receive_buf - total=%lu\n", md->bytes_received);
    }

    for (i = 0; i < count; i++) {
        if (fp && fp[i] != TTY_NORMAL) {
            continue; 
        }

        if (mavlink_parse_char(MAVLINK_COMM_0, cp[i], &md->m_msg, &md->m_status)) {
            handle_complete_message(md);
        }
    }
}

static size_t mav_tty_receive_buf2(struct tty_struct *tty, const u8 *cp,
                                    const u8 *fp, size_t count) {
    struct mav_internal_data *md = tty->disc_data;
    size_t i;

    if (!md) return 0;

    // --- DEBUG: In ra 16 byte đầu tiên để kiểm tra dữ liệu ---
    if (md->bytes_received < 200 || md->bytes_received % 1000 < count) {
        char debug_buf[64]; // Buffer để chứa chuỗi hex
        int debug_len = 0;
        int limit = (count > 16) ? 16 : count;
        
        for (int k = 0; k < limit; k++) {
            debug_len += snprintf(debug_buf + debug_len, 64 - debug_len, "%02X ", cp[k]);
        }
        printk(KERN_INFO "MAV_RAW: %s (Total: %lu)\n", debug_buf, md->bytes_received);
    }
    // --------------------------------------------------------

    md->bytes_received += count;

    for (i = 0; i < count; i++) {
        // Bỏ qua nếu có lỗi phần cứng (parity/frame error)
        if (fp && fp[i] != TTY_NORMAL) {
            continue; 
        }

        // Parse từng byte
        if (mavlink_parse_char(MAVLINK_COMM_0, cp[i], &md->m_msg, &md->m_status)) {
            // Nếu parse thành công 1 gói -> Xử lý ngay
            handle_complete_message(md);
        }
    }
    
    return count;
}

static ssize_t mav_tty_write(struct tty_struct *tty, struct file *file,
                             const u8 *buf, size_t count) {
    if (tty->ops->write) {
        return tty->ops->write(tty, buf, count);
    }
    return -EOPNOTSUPP;
}

static struct tty_ldisc_ops mav_ldisc_ops = {
    .owner = THIS_MODULE,
    .name = "n_mavlink",
    .num = N_MAVLINK,
    .open = mav_tty_open,
    .close = mav_tty_close,
    .receive_buf = mav_tty_receive_buf,
    .receive_buf2 = mav_tty_receive_buf2,
    .write = mav_tty_write,
};

// --- PROC FS ---
static int mav_proc_show(struct seq_file *m, void *v) {
    if (g_data) {
        drone_state_t *s = &g_data->state;
        
        seq_printf(m, "=== KERNEL MAVLINK MONITOR ===\n");
        seq_printf(m, "Bytes Received: %lu\n", g_data->bytes_received);
        seq_printf(m, "Packets Parsed: %u\n", s->packets_received);
        seq_printf(m, "Last Msg ID: %u\n", s->last_msg_id);
        seq_printf(m, "System ID: %d | Component ID: %d\n", s->sys_id, s->comp_id);
        seq_printf(m, "Flight Mode: %u | Armed: %s\n", 
                   s->custom_mode, s->armed ? "YES" : "NO");
        seq_printf(m, "\nBattery:\n");
        seq_printf(m, "  Voltage: %u mV\n", s->bat.voltage);
        seq_printf(m, "  Current: %d cA\n", s->bat.current_battery);
        seq_printf(m, "  Remaining: %d%%\n", s->bat.remaining);
        seq_printf(m, "\nGPS:\n");
        seq_printf(m, "  Lat: %d (1e-7 deg)\n", s->gps.lat);
        seq_printf(m, "  Lon: %d (1e-7 deg)\n", s->gps.lon);
        seq_printf(m, "  Alt: %d mm\n", s->gps.alt);
        seq_printf(m, "\nIMU (raw hex):\n");
        seq_printf(m, "  Roll:  0x%08x\n", s->imu.roll_raw);
        seq_printf(m, "  Pitch: 0x%08x\n", s->imu.pitch_raw);
        seq_printf(m, "  Yaw:   0x%08x\n", s->imu.yaw_raw);
    } else {
        seq_printf(m, "Driver loaded but not active.\n");
        seq_printf(m, "Run 'sudo ./activator' to bind to serial port.\n");
    }
    return 0;
}

static int mav_proc_open(struct inode *inode, struct file *file) {
    return single_open(file, mav_proc_show, NULL);
}

static const struct proc_ops mav_proc_fops = {
    .proc_open = mav_proc_open,
    .proc_read = seq_read,
    .proc_lseek = seq_lseek,
    .proc_release = single_release,
};

static int __init mav_init(void) {
    int ret;
    
    ret = tty_register_ldisc(&mav_ldisc_ops);
    if (ret) {
        printk(KERN_ERR "MAVLINK_LDISC: Failed to register (err %d)\n", ret);
        return ret;
    }
    
    proc_create("mavlink_info", 0444, NULL, &mav_proc_fops);
    
    printk(KERN_INFO "MAVLINK_LDISC: Loaded successfully (ID=%d)\n", N_MAVLINK);
    return 0;
}

static void __exit mav_exit(void) {
    remove_proc_entry("mavlink_info", NULL);
    tty_unregister_ldisc(&mav_ldisc_ops);
    printk(KERN_INFO "MAVLINK_LDISC: Unloaded\n");
}

module_init(mav_init);
module_exit(mav_exit);