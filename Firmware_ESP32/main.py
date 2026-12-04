from machine import Pin, PWM, SoftI2C
import time
import framebuf

# ==============================================================================
# 1. CẤU HÌNH PHẦN CỨNG & THÔNG SỐ SA HÌNH
# ==============================================================================
LINE_BLACK = 0              # 0 = mắt cảm biến xuất mức LOW (0) khi nhận vạch line
INVERT_LEFT = False         # Đổi thành True nếu bánh trái quay ngược chiều
INVERT_RIGHT = True         # Đã đảo chiều bánh phải (đổi thành False nếu đã đấu lại dây)

# --- THÔNG SỐ CHẠY NHANH (THANG PWM 0 - 1000) ---
BASE_SPEED = 780            # Tốc độ chạy thẳng
KP = 295                    # Lực bẻ lái tỷ lệ độ lệch
KD = 235                    # Lực hãm chống lắc đầu xe
SLOW_K = 115                # Tự giảm tốc khi vào cua cong
TURN_SPEED = 600            # Tốc độ xoay tại chỗ khi cua 90 độ / rẽ ngã tư

# --- CẤU HÌNH XỬ LÝ 5 MẮT CHẠM VẠCH (11111): NGÃ TƯ VS VẠCH ĐÍCH ---
FINISH_HOLD_MS = 130        # Đè vạch liên tục >= 130ms (phù hợp tốc độ cao) -> Xác nhận VẠCH ĐÍCH
CROSSINGS_BEFORE_FINISH = 0 # Đặt > 0 nếu biết trước số ngã tư (VD: 3 -> qua 3 ngã tư, vạch thứ 4 dừng)
                            # Đặt = 0 để xe tự phân biệt Ngã tư và Vạch đích theo độ dày vạch

# Kịch bản rẽ tại từng ngã tư gặp phải: 'S' (Đi thẳng), 'L' (Rẽ trái), 'R' (Rẽ phải)
CROSS_ACTIONS = ['S', 'S', 'S', 'S', 'S', 'S']
DEFAULT_T_TURN = 'L'        # Hướng rẽ mặc định nếu gặp ngã ba chữ T mà kịch bản đang để 'S'

# ==============================================================================
# 2. DRIVER MÀN HÌNH OLED SSD1306 TÍCH HỢP SẴN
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
# 3. KHỞI TẠO CHÂN GPIO THEO ĐÚNG SƠ ĐỒ NGUYÊN LÝ
# ==============================================================================
# Cảm biến 5 mắt từ Trái (OUT1) sang Phải (OUT5)
sensor_pins = [
    Pin(32, Pin.IN),  # OUT1 - Trái ngoài
    Pin(34, Pin.IN),  # OUT2 - Trái trong
    Pin(35, Pin.IN),  # OUT3 - Giữa
    Pin(36, Pin.IN),  # OUT4 - Phải trong (VP)
    Pin(39, Pin.IN)   # OUT5 - Phải ngoài (VN)
]

# Động cơ Trái (Kênh A - TB6612FNG, AIN2 nối chân TX2 = GPIO 17)
ain1 = Pin(21, Pin.OUT)
ain2 = Pin(17, Pin.OUT)
pwma = PWM(Pin(22), freq=20000, duty_u16=0)

# Động cơ Phải (Kênh B - TB6612FNG)
bin1 = Pin(16, Pin.OUT)
bin2 = Pin(4, Pin.OUT)
pwmb = PWM(Pin(18), freq=20000, duty_u16=0)

# Nút nhấn (GPIO 23) & Còi chíp (GPIO 19)
button = Pin(23, Pin.IN)
buzzer = Pin(19, Pin.OUT, value=0)

# Màn hình OLED 0.96" I2C (SCL=33, SDA=25)
oled = None
try:
    i2c = SoftI2C(scl=Pin(33), sda=Pin(25), freq=400000)
    if 0x3C in i2c.scan():
        oled = SSD1306_I2C(128, 64, i2c, addr=0x3C)
except Exception:
    oled = None

# ==============================================================================
# 4. HÀM ĐIỀU KHIỂN ĐỘNG CƠ, CẢM BIẾN & HIỂN THỊ OLED
# ==============================================================================
def set_motor(left_speed, right_speed):
    if INVERT_LEFT:
        left_speed = -left_speed
    if INVERT_RIGHT:
        right_speed = -right_speed

    left_speed = max(-1000, min(1000, int(left_speed)))
    right_speed = max(-1000, min(1000, int(right_speed)))

    if left_speed > 0:
        ain1.value(1); ain2.value(0); pwma.duty_u16(int(left_speed * 65.535))
    elif left_speed < 0:
        ain1.value(0); ain2.value(1); pwma.duty_u16(int(-left_speed * 65.535))
    else:
        ain1.value(0); ain2.value(0); pwma.duty_u16(0)

    if right_speed > 0:
        bin1.value(1); bin2.value(0); pwmb.duty_u16(int(right_speed * 65.535))
    elif right_speed < 0:
        bin1.value(0); bin2.value(1); pwmb.duty_u16(int(-right_speed * 65.535))
    else:
        bin1.value(0); bin2.value(0); pwmb.duty_u16(0)

def brake_motors():
    """Phanh ngắn mạch chủ động trên TB6612FNG giúp xe dừng khựng ngay trên vạch đích"""
    ain1.value(1); ain2.value(1); pwma.duty_u16(65535)
    bin1.value(1); bin2.value(1); pwmb.duty_u16(65535)
    time.sleep_ms(140)
    set_motor(0, 0)

def read_sensors():
    """Trả về mảng 5 phần tử chuẩn hóa: 1 = chạm vạch line, 0 = nền"""
    return [1 if p.value() == LINE_BLACK else 0 for p in sensor_pins]

def beep_blocking(duration_ms=70, count=1):
    for _ in range(count):
        buzzer.value(1)
        time.sleep_ms(duration_ms)
        buzzer.value(0)
        if count > 1:
            time.sleep_ms(55)

def update_oled(status_text, sensors, cross_count=0, run_sec=0.0):
    if oled is None:
        return
    oled.fill(0)
    oled.text("DO LINE NHANH", 0, 0)
    oled.text("TT: " + status_text, 0, 14)
    oled.text("M: " + " ".join(["#" if x else "." for x in sensors]), 0, 28)
    oled.text("Nga tu: {}".format(cross_count), 0, 42)
    oled.text("Time: {:.1f}s".format(run_sec), 0, 54)
    oled.show()

# ==============================================================================
# 5. THUẬT TOÁN CHÍNH: ADAPTIVE PD + FSM XỬ LÝ CUA, NGÃ TƯ, NGÃ BA & VẠCH ĐÍCH
# ==============================================================================
WEIGHTS = [-2.0, -1.0, 0.0, 1.0, 2.0]
CORNER_CONFIRM_MS = 28      # Thời gian xác nhận góc vuông (chống nhận nhầm khi vào ngã tư lệch)
CROSS_COOLDOWN_MS = 250     # Thời gian chống đếm lặp 1 ngã tư 2 lần

def execute_90_turn(direction, turn_speed):
    """Xoay vuông góc 90 độ có kiểm soát và tự dừng ngay khi mắt giữa bắt lại line"""
    set_motor(int(turn_speed * 0.7), int(turn_speed * 0.7))
    time.sleep_ms(50)

    if direction == 'L':
        set_motor(-turn_speed, turn_speed)
    else:
        set_motor(turn_speed, -turn_speed)

    time.sleep_ms(115)

    t_start = time.ticks_ms()
    while time.ticks_diff(time.ticks_ms(), t_start) < 800:
        s = read_sensors()
        if s[2] == 1 or (direction == 'L' and s[1] == 1) or (direction == 'R' and s[3] == 1):
            break
        time.sleep_ms(2)

def run_robot():
    running = False

    state = "FOLLOW"
    last_error = 0.0
    cross_count = 0
    all_black_start = 0
    corner_start = 0
    corner_dir = 'L'
    lost_start = 0
    cross_cooldown_until = 0
    run_start_ms = 0
    beep_off_time = 0
    last_oled_ms = 0

    beep_blocking(60, 2)

    while True:
        now = time.ticks_ms()
        s = read_sensors()
        active_count = sum(s)

        if beep_off_time > 0 and time.ticks_diff(now, beep_off_time) >= 0:
            buzzer.value(0)
            beep_off_time = 0

        # --- XỬ LÝ NÚT NHẤN (BẤM 1 LẦN CHẠY NGAY / BẤM LẦN NỮA PHANH DỪNG) ---
        if button.value() == 0:
            time.sleep_ms(25)
            if button.value() == 0:
                while button.value() == 0:
                    time.sleep_ms(10)

                if running:
                    running = False
                    brake_motors()
                    beep_blocking(180, 1)
                else:
                    update_oled("XUAT PHAT!", s, 0, 0.0)
                    beep_blocking(60, 2)
                    state = "FOLLOW"
                    last_error = 0.0
                    cross_count = 0
                    lost_start = 0
                    cross_cooldown_until = 0
                    run_start_ms = time.ticks_ms()
                    running = True

        # --- TRẠNG THÁI CHỜ ---
        if not running:
            set_motor(0, 0)
            if time.ticks_diff(now, last_oled_ms) > 80:
                update_oled("SAN SANG", s, cross_count, 0.0)
                last_oled_ms = now
            time.sleep_ms(10)
            continue

        # --- ĐANG CHẠY: MÁY TRẠNG THÁI HỮU HẠN (FSM) ---
        elapsed_sec = time.ticks_diff(now, run_start_ms) / 1000.0

        # 1. XÁC NHẬN GÓC CUA 90 ĐỘ
        if state == "CONFIRM_CORNER":
            if active_count == 5:
                state = "ALL_BLACK"
                all_black_start = now
                set_motor(int(BASE_SPEED * 0.75), int(BASE_SPEED * 0.75))
            elif time.ticks_diff(now, corner_start) >= CORNER_CONFIRM_MS:
                update_oled("CUA 90 " + corner_dir, s, cross_count, elapsed_sec)
                execute_90_turn(corner_dir, TURN_SPEED)
                last_error = -1.5 if corner_dir == 'L' else 1.5
                state = "FOLLOW"
            else:
                set_motor(int(BASE_SPEED * 0.7), int(BASE_SPEED * 0.7))

        # 2. XỬ LÝ 5 MẮT CHẠM VẠCH (NGÃ TƯ '+' / NGÃ BA 'T' / VẠCH ĐÍCH)
        elif state == "ALL_BLACK":
            held_black_ms = time.ticks_diff(now, all_black_start)

            is_finish_pad = (active_count >= 4 and held_black_ms >= FINISH_HOLD_MS)
            is_finish_count = (CROSSINGS_BEFORE_FINISH > 0 and cross_count >= CROSSINGS_BEFORE_FINISH)

            if is_finish_pad or is_finish_count:
                brake_motors()
                running = False
                update_oled("VE DICH!", s, cross_count, elapsed_sec)
                beep_blocking(120, 3)
                continue

            if active_count <= 3:
                action = CROSS_ACTIONS[cross_count] if cross_count < len(CROSS_ACTIONS) else 'S'
                cross_count += 1
                cross_cooldown_until = time.ticks_add(now, CROSS_COOLDOWN_MS)

                buzzer.value(1)
                beep_off_time = time.ticks_add(now, 55)

                if action == 'S' and active_count == 0:
                    action = DEFAULT_T_TURN

                if action in ('L', 'R'):
                    update_oled("NGA TU RE " + action, s, cross_count, elapsed_sec)
                    execute_90_turn(action, TURN_SPEED)
                    last_error = -1.5 if action == 'L' else 1.5
                else:
                    update_oled("QUA NGA TU {}".format(cross_count), s, cross_count, elapsed_sec)

                state = "FOLLOW"
            else:
                set_motor(int(BASE_SPEED * 0.75), int(BASE_SPEED * 0.75))

        # 3. BÁM LINE THƯỜNG (ADAPTIVE PD)
        elif state == "FOLLOW":
            in_cooldown = time.ticks_diff(now, cross_cooldown_until) < 0

            if active_count == 5 and not in_cooldown:
                state = "ALL_BLACK"
                all_black_start = now
                set_motor(int(BASE_SPEED * 0.75), int(BASE_SPEED * 0.75))

            elif not in_cooldown and (s[0] == 1 and s[1] == 1 and s[2] == 1 and s[4] == 0):
                state = "CONFIRM_CORNER"
                corner_dir = 'L'
                corner_start = now
                set_motor(int(BASE_SPEED * 0.7), int(BASE_SPEED * 0.7))

            elif not in_cooldown and (s[4] == 1 and s[3] == 1 and s[2] == 1 and s[0] == 0):
                state = "CONFIRM_CORNER"
                corner_dir = 'R'
                corner_start = now
                set_motor(int(BASE_SPEED * 0.7), int(BASE_SPEED * 0.7))

            elif 1 <= active_count <= 4:
                lost_start = 0
                error = sum(w * val for w, val in zip(WEIGHTS, s)) / active_count
                derivative = error - last_error

                dynamic_base = BASE_SPEED - SLOW_K * abs(error)
                correction = KP * error + KD * derivative

                set_motor(dynamic_base + correction, dynamic_base - correction)
                last_error = error

            else:
                if lost_start == 0:
                    lost_start = now
                lost_ms = time.ticks_diff(now, lost_start)

                if lost_ms < 100:
                    set_motor(BASE_SPEED, BASE_SPEED)
                else:
                    if last_error < 0:
                        set_motor(-TURN_SPEED, TURN_SPEED)
                    else:
                        set_motor(TURN_SPEED, -TURN_SPEED)

        if time.ticks_diff(now, last_oled_ms) > 150:
            update_oled("DANG CHAY", s, cross_count, elapsed_sec)
            last_oled_ms = now

        time.sleep_ms(2)

run_robot()