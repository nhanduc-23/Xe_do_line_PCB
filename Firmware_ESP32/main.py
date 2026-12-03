from machine import Pin, PWM, SoftI2C
import time
import framebuf

# ==============================================================================
# 1. CẤU HÌNH PHẦN CỨNG & THÔNG SỐ TINH CHỈNH (CHỈNH SỬA TẠI ĐÂY)
# ==============================================================================
LINE_BLACK = 1          # 1 nếu cảm biến xuất mức CAO khi gặp vạch đen, 0 nếu ngược lại
INVERT_LEFT = False     # Đổi thành True nếu bánh trái quay ngược chiều
INVERT_RIGHT = False    # Đổi thành True nếu bánh phải quay ngược chiều

# Cấu hình xử lý Ngã tư & Vạch đích (khi cả 5 mắt cùng chạm vạch 11111)
FINISH_HOLD_MS = 220    # Thời gian đè vạch đen liên tục (ms) để xác nhận là VẠCH ĐÍCH
TARGET_CROSSINGS = 0    # Đặt > 0 nếu biết trước số ngã tư trước đích (0 = tự nhận diện theo độ dày vạch)

# Hành động tại từng ngã tư gặp phải: 'S' (Đi thẳng), 'L' (Rẽ trái), 'R' (Rẽ phải)
# Ví dụ: ['S', 'L', 'R'] -> Ngã tư 1 đi thẳng, ngã tư 2 rẽ trái, ngã tư 3 rẽ phải
CROSS_ACTIONS = ['S', 'S', 'S', 'S', 'S']

# Cấu hình các chế độ chạy (Thang tốc độ từ 0 đến 1000; N20 6V nên giới hạn <= 850 với pin 2S)
MODES = [
    {
        "name": "1. TEST CAM BIEN",
        "base_speed": 0,
        "kp": 0,
        "kd": 0,
        "slow_k": 0,
        "turn_speed": 0
    },
    {
        "name": "2. CHAY CHUAN",
        "base_speed": 580,   # Tốc độ nền ổn định cho sa hình nhiều cua 90 độ & ngã tư
        "kp": 240,           # Hệ số bẻ lái tỷ lệ
        "kd": 160,           # Hệ số giảm xóc chống lắc đầu
        "slow_k": 70,        # Tự động giảm tốc khi vào cua cong
        "turn_speed": 520    # Tốc độ xoay tại chỗ khi gặp góc vuông 90 độ
    },
    {
        "name": "3. TOC DO CAO",
        "base_speed": 780,   # Tốc độ cao cho đường dài, cua rộng
        "kp": 290,
        "kd": 230,
        "slow_k": 110,
        "turn_speed": 600
    }
]

# ==============================================================================
# 2. DRIVER MÀN HÌNH OLED SSD1306 TÍCH HỢP SẴN (KHÔNG CẦN CÀI THƯ VIỆN NGOÀI)
# ==============================================================================
class SSD1306_I2C(framebuf.FrameBuffer):
    def __init__(self, width, height, i2c, addr=0x3C):
        self.width = width
        self.height = height
        self.i2c = i2c
        self.addr = addr
        self.pages = self.height // 8
        self.buffer = bytearray(self.pages * self.width)
        super().__init__(self.buffer, self.width, self.height, framebuf.MONO_VLSB)
        self.init_display()

    def write_cmd(self, cmd):
        self.i2c.writeto(self.addr, bytearray([0x80, cmd]))

    def init_display(self):
        for cmd in (
            0xAE, 0x20, 0x00, 0x40, 0xA1, 0xC8, 0xDA, 0x12,
            0x81, 0xCF, 0xD9, 0xF1, 0xDB, 0x40, 0xA4, 0xA6, 0x8D, 0x14, 0xAF
        ):
            self.write_cmd(cmd)
        self.fill(0)
        self.show()

    def show(self):
        for page in range(self.pages):
            self.write_cmd(0xB0 | page)
            self.write_cmd(0x00)
            self.write_cmd(0x10)
            start = page * self.width
            self.i2c.writeto(self.addr, b'\x40' + self.buffer[start:start + self.width])

# ==============================================================================
# 3. KHỞI TẠO PHẦN CỨNG THEO SƠ ĐỒ NGUYÊN LÝ
# ==============================================================================
# 5 mắt cảm biến từ Trái (OUT1) sang Phải (OUT5)
sensor_pins = [
    Pin(32, Pin.IN),  # OUT1
    Pin(34, Pin.IN),  # OUT2
    Pin(35, Pin.IN),  # OUT3
    Pin(36, Pin.IN),  # OUT4 (VP)
    Pin(39, Pin.IN)   # OUT5 (VN)
]

# Động cơ Trái (Kênh A - TB6612FNG)
ain1 = Pin(21, Pin.OUT)
ain2 = Pin(5, Pin.OUT)
pwma = PWM(Pin(22), freq=20000, duty_u16=0)

# Động cơ Phải (Kênh B - TB6612FNG)
bin1 = Pin(16, Pin.OUT)
bin2 = Pin(4, Pin.OUT)
pwmb = PWM(Pin(18), freq=20000, duty_u16=0)

# Nút nhấn (GPIO 23 - kéo lên ngoài) & Còi chíp (GPIO 19)
button = Pin(23, Pin.IN)
buzzer = Pin(19, Pin.OUT, value=0)

# Màn hình OLED (SCL=33, SDA=25) - Có bọc try/except để xe vẫn chạy nếu tháo OLED
oled = None
try:
    i2c = SoftI2C(scl=Pin(33), sda=Pin(25), freq=400000)
    if 0x3C in i2c.scan():
        oled = SSD1306_I2C(128, 64, i2c, addr=0x3C)
except Exception:
    oled = None

# ==============================================================================
# 4. CÁC HÀM ĐIỀU KHIỂN ĐỘNG CƠ, CẢM BIẾN & HIỂN THỊ
# ==============================================================================
def set_motor(left_speed, right_speed):
    """Điều khiển tốc độ 2 bánh (-1000 đến +1000)"""
    if INVERT_LEFT:
        left_speed = -left_speed
    if INVERT_RIGHT:
        right_speed = -right_speed

    left_speed = max(-1000, min(1000, int(left_speed)))
    right_speed = max(-1000, min(1000, int(right_speed)))

    # Bánh trái
    if left_speed > 0:
        ain1.value(1)
        ain2.value(0)
        pwma.duty_u16(int(left_speed * 65.535))
    elif left_speed < 0:
        ain1.value(0)
        ain2.value(1)
        pwma.duty_u16(int(-left_speed * 65.535))
    else:
        ain1.value(0)
        ain2.value(0)
        pwma.duty_u16(0)

    # Bánh phải
    if right_speed > 0:
        bin1.value(1)
        bin2.value(0)
        pwmb.duty_u16(int(right_speed * 65.535))
    elif right_speed < 0:
        bin1.value(0)
        bin2.value(1)
        pwmb.duty_u16(int(-right_speed * 65.535))
    else:
        bin1.value(0)
        bin2.value(0)
        pwmb.duty_u16(0)

def brake_motors():
    """Phanh ngắn mạch chủ động trên TB6612FNG giúp xe dừng khựng ngay lập tức"""
    ain1.value(1)
    ain2.value(1)
    pwma.duty_u16(65535)
    bin1.value(1)
    bin2.value(1)
    pwmb.duty_u16(65535)
    time.sleep_ms(120)
    set_motor(0, 0)

def read_sensors():
    """Đọc 5 mắt và chuẩn hóa: 1 = gặp vạch đen, 0 = nền trắng"""
    vals = []
    for p in sensor_pins:
        raw = p.value()
        vals.append(1 if raw == LINE_BLACK else 0)
    return vals

def beep_blocking(duration_ms=80, count=1):
    for _ in range(count):
        buzzer.value(1)
        time.sleep_ms(duration_ms)
        buzzer.value(0)
        if count > 1:
            time.sleep_ms(60)

def update_oled(mode_idx, status_text, sensors, cross_count=0, run_sec=0.0):
    if oled is None:
        return
    oled.fill(0)
    oled.text(MODES[mode_idx]["name"], 0, 0)
    oled.text("TT: " + status_text, 0, 14)
    # Hiển thị trực quan 5 mắt cảm biến: [ # . # . . ]
    s_str = "M: " + " ".join(["#" if x else "." for x in sensors])
    oled.text(s_str, 0, 28)
    oled.text("Nga tu: {}".format(cross_count), 0, 42)
    oled.text("Time: {:.1f}s".format(run_sec), 0, 54)
    oled.show()

# ==============================================================================
# 5. BỘ NÃO THUẬT TOÁN: ADAPTIVE PD + FSM XỬ LÝ CUA, NGÃ TƯ & VẠCH ĐÍCH
# ==============================================================================
WEIGHTS = [-2.0, -1.0, 0.0, 1.0, 2.0]

def execute_90_turn(direction, turn_speed):
    """
    Xử lý cua vuông 90 độ hoặc rẽ tại ngã tư/ngã T:
    1. Tiến nhẹ để đưa trục bánh xe trùng với tâm góc cua
    2. Xoay tại chỗ đến khi thoát vạch cũ và mắt giữa bắt lại line mới
    """
    # Bước 1: Tiến lấy tâm trục (điều chỉnh 45-70ms tùy tốc độ)
    set_motor(int(turn_speed * 0.7), int(turn_speed * 0.7))
    time.sleep_ms(55)

    # Bước 2: Xoay tại chỗ (L = rẽ trái, R = rẽ phải)
    if direction == 'L':
        set_motor(-turn_speed, turn_speed)
    else:
        set_motor(turn_speed, -turn_speed)

    # Xoay mù tối thiểu 120ms để mắt giữa rời khỏi vạch cũ
    time.sleep_ms(120)

    # Tiếp tục xoay cho đến khi mắt giữa (OUT3) hoặc mắt kế cận bắt lại vạch (tối đa 800ms an toàn)
    t_start = time.ticks_ms()
    while time.ticks_diff(time.ticks_ms(), t_start) < 800:
        s = read_sensors()
        if s[2] == 1 or (direction == 'L' and s[1] == 1) or (direction == 'R' and s[3] == 1):
            break
        time.sleep_ms(2)

def run_robot():
    mode_idx = 1          # Mặc định chọn chế độ 2: CHẠY CHUẨN
    running = False       # Trạng thái chờ bấm nút khởi chạy
    
    # Biến trạng thái thuật toán
    state = "FOLLOW"
    last_error = 0.0
    cross_count = 0
    all_black_start = 0
    lost_start = 0
    run_start_ms = 0
    beep_off_time = 0
    last_oled_ms = 0

    beep_blocking(60, 2)

    while True:
        now = time.ticks_ms()
        s = read_sensors()
        active_count = sum(s)

        # Tắt còi không đồng bộ (non-blocking)
        if beep_off_time > 0 and time.ticks_diff(now, beep_off_time) >= 0:
            buzzer.value(0)
            beep_off_time = 0

        # --- XỬ LÝ NÚT NHẤN (NHẤN NHANH ĐỔI CHẾ ĐỘ / NHẤN GIỮ CHẠY-DỪNG) ---
        if button.value() == 0:
            press_t = now
            while button.value() == 0:
                time.sleep_ms(10)
            held_ms = time.ticks_diff(time.ticks_ms(), press_t)

            if held_ms >= 500:  # Nhấn giữ >= 0.5s: Bắt đầu hoặc Dừng xe
                if not running:
                    if mode_idx == 0:
                        beep_blocking(150, 1)  # Chế độ Test không chạy động cơ
                    else:
                        update_oled(mode_idx, "CHUAN BI...", s, 0, 0.0)
                        beep_blocking(80, 3)
                        time.sleep_ms(500)
                        # Reset toàn bộ biến trạng thái trước khi xuất phát
                        state = "FOLLOW"
                        last_error = 0.0
                        cross_count = 0
                        run_start_ms = time.ticks_ms()
                        running = True
                else:
                    running = False
                    brake_motors()
                    beep_blocking(200, 1)
            else:               # Nhấn nhanh: Chuyển đổi 3 chế độ
                if not running:
                    mode_idx = (mode_idx + 1) % len(MODES)
                    beep_blocking(40, 1)

        # --- NẾU ĐANG CHỜ HOẶC Ở CHẾ ĐỘ TEST CẢM BIẾN ---
        if not running:
            set_motor(0, 0)
            if time.ticks_diff(now, last_oled_ms) > 100:
                status = "TEST SENSOR" if mode_idx == 0 else "SAN SANG"
                update_oled(mode_idx, status, s, cross_count, 0.0)
                last_oled_ms = now
            time.sleep_ms(10)
            continue

        # --- ĐANG CHẠY ĐUA: THỰC THI MÁY TRẠNG THÁI HỮU HẠN (FSM) ---
        cfg = MODES[mode_idx]
        elapsed_sec = time.ticks_diff(now, run_start_ms) / 1000.0

        # 1. TRẠNG THÁI KIỂM TRA 5 MẮT CHẠM VẠCH (NGÃ TƯ VS VẠCH ĐÍCH)
        if state == "CHECK_ALL_BLACK":
            held_black_ms = time.ticks_diff(now, all_black_start)

            # Kiểm tra điều kiện về đích: đè đen đủ lâu HOẶC đủ số ngã tư mục tiêu
            is_finish_by_time = (active_count == 5 and held_black_ms >= FINISH_HOLD_MS)
            is_finish_by_count = (TARGET_CROSSINGS > 0 and cross_count >= TARGET_CROSSINGS)

            if is_finish_by_time or is_finish_by_count:
                brake_motors()
                running = False
                update_oled(mode_idx, "VE DICH!", s, cross_count, elapsed_sec)
                beep_blocking(120, 3)
                continue

            # Nếu chưa hết thời gian FINISH_HOLD_MS mà xe đã thoát khỏi 5 mắt đen -> Đây là NGÃ TƯ / NGÃ T!
            if active_count < 5:
                action = CROSS_ACTIONS[cross_count] if cross_count < len(CROSS_ACTIONS) else 'S'
                cross_count += 1
                buzzer.value(1)
                beep_off_time = time.ticks_add(now, 60)  # Bíp ngắn báo đã đếm 1 ngã tư

                if action in ('L', 'R'):
                    update_oled(mode_idx, "NGA TU RE " + action, s, cross_count, elapsed_sec)
                    execute_90_turn(action, cfg["turn_speed"])
                    last_error = -1.5 if action == 'L' else 1.5
                state = "FOLLOW"
            else:
                # Vẫn đang đè lên vạch ngang: giữ thẳng lái tiến qua
                set_motor(int(cfg["base_speed"] * 0.75), int(cfg["base_speed"] * 0.75))

        # 2. TRẠNG THÁI BÁM LINE THƯỜNG & PHÁT HIỆN GÓC CUA
        elif state == "FOLLOW":
            # A. Phát hiện cả 5 mắt chạm vạch (11111) -> Chuyển sang kiểm tra Ngã tư / Đích
            if active_count == 5:
                state = "CHECK_ALL_BLACK"
                all_black_start = now
                set_motor(int(cfg["base_speed"] * 0.75), int(cfg["base_speed"] * 0.75))

            # B. Phát hiện góc vuông 90 độ hoặc ngã rẽ chữ L (3 hoặc 4 mắt lệch hẳn 1 bên)
            elif (s[0] == 1 and s[1] == 1 and s[2] == 1 and s[4] == 0):
                update_oled(mode_idx, "CUA 90 TRAI", s, cross_count, elapsed_sec)
                execute_90_turn('L', cfg["turn_speed"])
                last_error = -1.5

            elif (s[4] == 1 and s[3] == 1 and s[2] == 1 and s[0] == 0):
                update_oled(mode_idx, "CUA 90 PHAI", s, cross_count, elapsed_sec)
                execute_90_turn('R', cfg["turn_speed"])
                last_error = 1.5

            # C. Bám line mượt bằng thuật toán Trọng số + PD Thích nghi (1 hoặc 2 mắt bắt vạch)
            elif 1 <= active_count <= 4:
                lost_start = 0
                error = sum(w * val for w, val in zip(WEIGHTS, s)) / active_count
                derivative = error - last_error

                # Tự động giảm tốc độ nền khi vào cua cong (|error| lớn)
                dynamic_base = cfg["base_speed"] - cfg["slow_k"] * abs(error)
                correction = cfg["kp"] * error + cfg["kd"] * derivative

                left_pwm = dynamic_base + correction
                right_pwm = dynamic_base - correction
                set_motor(left_pwm, right_pwm)
                last_error = error

            # D. Mất line hoàn toàn (00000 - vạch đứt đoạn hoặc văng cua)
            else:
                if lost_start == 0:
                    lost_start = now
                lost_ms = time.ticks_diff(now, lost_start)

                if lost_ms < 100:
                    # Dưới 100ms: chạy thẳng theo quán tính để vượt đoạn line đứt nét
                    set_motor(cfg["base_speed"], cfg["base_speed"])
                else:
                    # Trên 100ms: xoay đầu tìm line theo hướng lệch cuối cùng (last_error)
                    if last_error < 0:
                        set_motor(-cfg["turn_speed"], cfg["turn_speed"])
                    else:
                        set_motor(cfg["turn_speed"], -cfg["turn_speed"])

        # Cập nhật OLED định kỳ mỗi 150ms để không làm chậm vòng lặp điều khiển
        if time.ticks_diff(now, last_oled_ms) > 150:
            update_oled(mode_idx, "DANG CHAY", s, cross_count, elapsed_sec)
            last_oled_ms = now

        time.sleep_ms(2)  # Chu kỳ lấy mẫu ~500Hz

# Khởi chạy chương trình chính
run_robot()