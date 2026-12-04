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
TURN_SPEED = 600            # Tốc độ xoay tại chỗ khi cua 90 độ / rẽ ngã tư / dò lại line

# --- CẤU HÌNH ĐƯỜNG ĐỨT QUÃNG & MẤT LINE ---
DASHED_LINE_MAX_MS = 1000    # Mất vạch < 1s (1 giây) -> Đường đứt quãng (chạy thẳng)
                            # Mất vạch >= 1s (1 giây) -> Mất line thật (xoay tự dò lại line)

# --- CẤU HÌNH XỬ LÝ NGÃ TƯ, NGÃ BA & VẠCH ĐÍCH ---
FINISH_HOLD_MS = 1500       # Đè vạch 5 mắt < 1500ms -> Ngã tư / Ngã 3 chữ T | >= 1500ms -> VẠCH ĐÍCH
CROSSINGS_BEFORE_FINISH = 0 # Đặt > 0 nếu biết trước số giao lộ (VD: 3 -> qua 3 giao lộ, vạch thứ 4 dừng)
                            # Đặt = 0 để xe tự phân biệt giao lộ và vạch đích theo thời gian 1,5s

# Kịch bản rẽ tại từng giao lộ (ngã tư / ngã ba) gặp phải: 'S' (Đi thẳng), 'L' (Rẽ trái), 'R' (Rẽ phải)
CROSS_ACTIONS = ['S', 'S', 'S', 'S', 'S', 'S']
DEFAULT_T_TURN = 'L'        # Hướng rẽ mặc định khi gặp ngã ba chữ T (phía trước hết đường)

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
# 3. KHỞI TẠO CHÂN GPIO THEO ĐÚNG SƠ ĐỒ MẠCH
# ==============================================================================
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
    oled.text("Giao lo: {}".format(cross_count), 0, 42)
    oled.text("Time: {:.1f}s".format(run_sec), 0, 54)
    oled.show()

# ==============================================================================
# 5. THUẬT TOÁN CHÍNH: ADAPTIVE PD + FSM (NGÃ TƯ, NGÃ 3, ĐỨT QUÃNG, MẤT LINE)
# ==============================================================================
WEIGHTS = [-2.0, -1.0, 0.0, 1.0, 2.0]
CORNER_CONFIRM_MS = 28      # Thời gian kiểm tra để phân biệt: Cua 90° vs Ngã 3 nhánh bên vs Ngã tư
CROSS_COOLDOWN_MS = 250     # Thời gian khóa chống đếm lặp 1 giao lộ 2 lần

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
        status_label = "DANG CHAY"

        # 1. PHÂN LOẠI GÓC NHÁNH: NGÃ TƯ/T (5 MẮT) VS NGÃ 3 NHÁNH BÊN (|- / -|) VS CUA 90°
        if state == "CONFIRM_CORNER":
            if active_count == 5:
                # Mở rộng ra cả 5 mắt -> Đây là Ngã tư (+), Ngã 3 chữ T hoặc Vạch đích
                state = "ALL_BLACK"
                all_black_start = now
                set_motor(int(BASE_SPEED * 0.75), int(BASE_SPEED * 0.75))

            elif time.ticks_diff(now, corner_start) >= CORNER_CONFIRM_MS:
                # Sau 28ms đi qua nhánh ngang, kiểm tra phía trước còn đường thẳng (s[2] == 1) hay không
                if s[2] == 1:
                    # Vẫn còn line thẳng phía trước -> NGÃ BA NHÁNH BÊN (|- hoặc -|)
                    action = CROSS_ACTIONS[cross_count] if cross_count < len(CROSS_ACTIONS) else 'S'
                    cross_count += 1
                    cross_cooldown_until = time.ticks_add(now, CROSS_COOLDOWN_MS)

                    buzzer.value(1)
                    beep_off_time = time.ticks_add(now, 55)

                    if action == corner_dir:
                        update_oled("NGA 3 RE " + action, s, cross_count, elapsed_sec)
                        execute_90_turn(action, TURN_SPEED)
                        last_error = -1.5 if action == 'L' else 1.5
                    else:
                        update_oled("NGA 3 THANG {}".format(cross_count), s, cross_count, elapsed_sec)
                        last_error = 0.0
                    state = "FOLLOW"
                else:
                    # Phía trước hết đường thẳng -> GÓC CUA VUÔNG 90°
                    update_oled("CUA 90 " + corner_dir, s, cross_count, elapsed_sec)
                    execute_90_turn(corner_dir, TURN_SPEED)
                    last_error = -1.5 if corner_dir == 'L' else 1.5
                    state = "FOLLOW"
            else:
                set_motor(int(BASE_SPEED * 0.7), int(BASE_SPEED * 0.7))

        # 2. XỬ LÝ 5 MẮT CHẠM VẠCH (NGÃ TƯ '+' / NGÃ BA CHỮ 'T' / VẠCH ĐÍCH)
        elif state == "ALL_BLACK":
            held_black_ms = time.ticks_diff(now, all_black_start)
            status_label = "CHECK VACH"

            is_finish_pad = (active_count >= 4 and held_black_ms >= FINISH_HOLD_MS)
            is_finish_count = (CROSSINGS_BEFORE_FINISH > 0 and cross_count >= CROSSINGS_BEFORE_FINISH)

            if is_finish_pad or is_finish_count:
                brake_motors()
                running = False
                update_oled("VE DICH!", s, cross_count, elapsed_sec)
                beep_blocking(120, 3)
                continue

            # Thoát khỏi vạch ngang trước 1,5 giây -> Xác nhận là Ngã tư hoặc Ngã ba chữ T
            if active_count <= 3:
                action = CROSS_ACTIONS[cross_count] if cross_count < len(CROSS_ACTIONS) else 'S'
                cross_count += 1
                cross_cooldown_until = time.ticks_add(now, CROSS_COOLDOWN_MS)

                buzzer.value(1)
                beep_off_time = time.ticks_add(now, 55)

                # Nếu sau vạch ngang không còn đường thẳng (active_count == 0) -> NGÃ BA CHỮ T
                if action == 'S' and active_count == 0:
                    action = DEFAULT_T_TURN

                if action in ('L', 'R'):
                    update_oled("NGA 3/4 RE " + action, s, cross_count, elapsed_sec)
                    execute_90_turn(action, TURN_SPEED)
                    last_error = -1.5 if action == 'L' else 1.5
                else:
                    update_oled("QUA NGA TU {}".format(cross_count), s, cross_count, elapsed_sec)

                lost_start = 0
                state = "FOLLOW"
            else:
                set_motor(int(BASE_SPEED * 0.75), int(BASE_SPEED * 0.75))

        # 3. BÁM LINE THƯỜNG, ĐƯỜNG ĐỨT QUÃNG (< 1s) & TỰ DÒ LẠI LINE (>= 1s)
        elif state == "FOLLOW":
            in_cooldown = time.ticks_diff(now, cross_cooldown_until) < 0

            # A. Cả 5 mắt chạm vạch (11111)
            if active_count == 5 and not in_cooldown:
                lost_start = 0
                state = "ALL_BLACK"
                all_black_start = now
                set_motor(int(BASE_SPEED * 0.75), int(BASE_SPEED * 0.75))

            # B. Nghi ngờ góc cua 90 độ hoặc Ngã 3 nhánh bên (|- / -|)
            elif not in_cooldown and (s[0] == 1 and s[1] == 1 and s[2] == 1 and s[4] == 0):
                lost_start = 0
                state = "CONFIRM_CORNER"
                corner_dir = 'L'
                corner_start = now
                set_motor(int(BASE_SPEED * 0.7), int(BASE_SPEED * 0.7))

            elif not in_cooldown and (s[4] == 1 and s[3] == 1 and s[2] == 1 and s[0] == 0):
                lost_start = 0
                state = "CONFIRM_CORNER"
                corner_dir = 'R'
                corner_start = now
                set_motor(int(BASE_SPEED * 0.7), int(BASE_SPEED * 0.7))

            # C. Bám line mượt bằng PD thích nghi
            elif 1 <= active_count <= 4:
                lost_start = 0
                error = sum(w * val for w, val in zip(WEIGHTS, s)) / active_count
                derivative = error - last_error

                dynamic_base = BASE_SPEED - SLOW_K * abs(error)
                correction = KP * error + KD * derivative

                set_motor(dynamic_base + correction, dynamic_base - correction)
                last_error = error

            # D. Mất vạch (00000): Phân tách bằng mốc 0,5 giây (500ms)
            else:
                if lost_start == 0:
                    lost_start = now
                lost_ms = time.ticks_diff(now, lost_start)

                if lost_ms < DASHED_LINE_MAX_MS:
                    # Dưới 1 giây -> ĐƯỜNG ĐỨT QUÃNG: giữ thẳng lái chạy qua khoảng trống
                    status_label = "DUT QUANG"
                    set_motor(BASE_SPEED, BASE_SPEED)
                else:
                    # Từ 1 giây trở lên -> MẤT LINE THẬT: tự xoay tại chỗ dò lại line
                    status_label = "DO LAI LINE"
                    if last_error < 0:
                        set_motor(-TURN_SPEED, TURN_SPEED)
                    else:
                        set_motor(TURN_SPEED, -TURN_SPEED)

        if time.ticks_diff(now, last_oled_ms) > 150:
            update_oled(status_label, s, cross_count, elapsed_sec)
            last_oled_ms = now

        time.sleep_ms(2)

run_robot()