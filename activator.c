#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <fcntl.h>
#include <termios.h>
#include <sys/ioctl.h>
#include <errno.h>
#include <string.h>
#include <signal.h>

#define N_MAVLINK 29 
#define DEVICE_1 "/dev/ttyUSB0" // Dành cho TX Backpack (ELRS/Crossfire)
#define DEVICE_2 "/dev/ttyACM0" // Dành cho kết nối dây trực tiếp

// SỬA: Kiểu trả về phải là con trỏ (const char*)
const char* check_serial_port() {
    int fd;
    // Thử mở USB0 trước
    fd = open(DEVICE_1, O_RDWR | O_NOCTTY | O_SYNC);
    if(fd < 0) {
        // Nếu không được thì dùng ACM0
        return DEVICE_2;
    }
    close(fd);
    return DEVICE_1;
}

// Global để cleanup khi Ctrl+C
static int g_fd = -1;

const speed_t COMMON_BAUDS[] = {B460800, B115200, B9600, B38400, B19200};
const char* BAUD_NAMES[] = {"460800", "115200", "9600", "38400", "19200"};
const int NUM_BAUDS = 5;

void cleanup_handler(int signum) {
    printf("\n\nCleaning up...\n");
    if (g_fd >= 0) {
        // Reset về line discipline mặc định (N_TTY = 0)
        int ldisc = 0;
        ioctl(g_fd, TIOCSETD, &ldisc);
        close(g_fd);
    }
    exit(0);
}

// SỬA: Hàm cấu hình chuẩn cho Backpack (Tắt Flow Control)
int configure_serial(int fd, speed_t baudrate) {
    struct termios tty;
    
    if (tcgetattr(fd, &tty) != 0) {
        perror("tcgetattr failed");
        return -1;
    }
    
    // 1. Đặt baudrate
    cfsetospeed(&tty, baudrate);
    cfsetispeed(&tty, baudrate);
    
    // 2. Cấu hình RAW mode (Quan trọng cho Binary MAVLink)
    tty.c_cflag &= ~CSIZE;
    tty.c_cflag |= CS8;         // 8-bit chars
    tty.c_cflag |= (CLOCAL | CREAD); // Enable READ & Ignore Ctrl lines
    
    // TẮT FLOW CONTROL (CỰC KỲ QUAN TRỌNG VỚI BACKPACK/ELRS)
    tty.c_cflag &= ~CRTSCTS; 

    // Tắt các xử lý đặc biệt khác
    tty.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL | IXON | IXOFF | IXANY);
    tty.c_lflag = 0; // No echo, no signals
    tty.c_oflag = 0; // No remapping
    
    // 3. Cấu hình Blocking Read (Đọc tối thiểu 1 byte)
    tty.c_cc[VMIN]  = 1;
    tty.c_cc[VTIME] = 0; // Block forever until data arrives
    
    if (tcsetattr(fd, TCSANOW, &tty) != 0) {
        perror("tcsetattr failed");
        return -1;
    }
    
    // Xả rác dữ liệu cũ trong buffer
    tcflush(fd, TCIOFLUSH);
    return 0;
}

int test_mavlink_data(int fd) {
    unsigned char buf[256];
    
    // Set non-blocking tạm thời để test
    int flags = fcntl(fd, F_GETFL, 0);
    fcntl(fd, F_SETFL, flags | O_NONBLOCK);
    
    usleep(200000); // Wait 200ms
    int n = read(fd, buf, sizeof(buf));
    
    // Restore blocking
    fcntl(fd, F_SETFL, flags);
    
    if (n > 0) {
        printf("  -> Received %d bytes\n", n);
        for (int i = 0; i < n; i++) {
            // 0xFE (v1) hoặc 0xFD (v2) là dấu hiệu của MAVLink
            if (buf[i] == 0xFE || buf[i] == 0xFD) {
                return 1;
            }
        }
    }
    return 0;
}

int main(int argc, char *argv[]) {
    int fd;
    int ldisc = N_MAVLINK;
    const char *device = check_serial_port();
    int force_baud = -1;
    
    signal(SIGINT, cleanup_handler);
    signal(SIGTERM, cleanup_handler);
    
    if (argc > 1) device = argv[1];
    if (argc > 2) force_baud = atoi(argv[2]);
    
    printf("=== MAVLINK KERNEL DRIVER ACTIVATOR ===\n");
    printf("Target device: %s\n", device);

    fd = open(device, O_RDWR | O_NOCTTY);
    if (fd < 0) {
        perror("Cannot open device");
        return -1;
    }
    g_fd = fd;

    // --- LOGIC CẤU HÌNH BAUDRATE (ĐÃ SỬA LỖI) ---
    if (force_baud > 0) {
        // Trường hợp người dùng ép tốc độ
        printf("\nForced baudrate: %d\n", force_baud);
        speed_t baud;
        switch(force_baud) {
            case 460800: baud = B460800; break;
            case 115200: baud = B115200; break;
            case 57600:  baud = B57600;  break;
            case 38400:  baud = B38400;  break;
            case 19200:  baud = B19200;  break;
            case 9600:   baud = B9600;   break;
            default:     baud = B57600;  break;
        }
        configure_serial(fd, baud);
    } 
    else {
        // Trường hợp tự động (SỬA LỖI LOGIC CHO BACKPACK)
        if (strcmp(device, DEVICE_1) == 0) {
            // Nếu là /dev/ttyUSB0 -> Đây là TX Backpack -> Ép 460800
            printf("\n>>> Detected TX Backpack (ttyUSB0). Forcing 460800 baud.\n");
            configure_serial(fd, B460800);
        } else {
            // Nếu là /dev/ttyACM0 -> Cắm dây trực tiếp -> Ép 115200
            printf("\n>>> Detected USB Cable (ttyACM0). Forcing 115200 baud.\n");
            configure_serial(fd, B115200);
        }
    }

    // --- GỬI GÓI TIN ĐÁNH THỨC FC (QUAN TRỌNG) ---
    // Gửi MAVLink v1 Request Data Stream để FC bắt đầu nhả dữ liệu
    // Payload: Req all streams, 5Hz, Start
    unsigned char wake_up_msg[] = {
        0xFE, 0x06, 0x00, 0xFF, 0x00, 0x42, 0x02, 0x00, 0x01, 0x01, 0x05, 0x01, 0x00, 0x00
    };
    
    // --- KHẮC PHỤC LỖI WARNING Ở ĐÂY ---
    if (write(fd, wake_up_msg, sizeof(wake_up_msg)) != sizeof(wake_up_msg)) {
        printf("Warning: Could not send full wake-up packet\n");
    }
    
    printf(">>> Sent Wake-up packet to FC...\n");
    usleep(100000); // Chờ 100ms cho gói tin đi

    // --- GẮN DRIVER KERNEL ---
    printf("\n--- ATTACHING KERNEL DRIVER ---\n");
    if (ioctl(fd, TIOCSETD, &ldisc) < 0) {
        perror("Failed to attach line discipline");
        printf("Hint: Did you run 'sudo insmod mavlink_ldisc.ko'?\n");
        close(fd);
        return -1;
    }

    printf("✓ Kernel driver attached successfully!\n");
    printf("\n=== DRIVER IS NOW ACTIVE ===\n");
    printf("Monitor data in another terminal:\n");
    printf("  watch -n 1 cat /proc/mavlink_info\n");
    printf("\nPress CTRL+C to stop.\n\n");

    // Vòng lặp hiển thị trạng thái (không đọc trực tiếp từ fd nữa)
    while(1) {
        sleep(2);
        FILE *fp = fopen("/proc/mavlink_info", "r");
        if (fp) {
            char line[256];
            int line_count = 0;
            printf("\033[2J\033[H"); // Clear screen
            printf("=== Live Monitor (Read from /proc/mavlink_info) ===\n\n");
            while (fgets(line, sizeof(line), fp) && line_count < 15) {
                printf("%s", line);
                line_count++;
            }
            fclose(fp);
        }
    }

    cleanup_handler(0);
    return 0;
}