from machine import Pin, PWM, SoftI2C
import time
import framebuf
import json

# ==============================================================================
# 1. CẤU HÌNH PHẦN CỨNG & THÔNG SỐ SA HÌNH (CHỈNH SỬA TẠI ĐÂY NẾU CẦN)
# ==============================================================================
CONFIG_FILE = "sensor_cfg.json"
LINE_BLACK = 1              # Mặc định 1 = vạch đen (sẽ tự cập nhật & lưu khi chạy Mode 1)
INVERT_LEFT = False         # Đổi thành True nếu bánh trái quay ngược chiều
INVERT_RIGHT = False        # Đổi thành True nếu bánh phải quay ngược chiều

# --- CẤU HÌNH XỬ LÝ 5 MẮT CHẠM VẠCH (11111): NGÃ TƯ VS VẠCH ĐÍCH ---
FINISH_HOLD_MS = 220        # Đè vạch đen liên tục >= 220ms -> Xác nhận là VẠCH ĐÍCH
CROSSINGS_BEFORE_FINISH = 0 # Đặt > 0 nếu biết trước số ngã tư (VD: 3 -> qua 3 ngã tư, gặp vạch thứ 4 là dừng)
                            # Đặt = 0 để xe tự phân biệt Ngã tư và Vạch đích theo độ dày vạch

# Kịch bản rẽ tại từng ngã tư gặp phải: 'S' (Đi thẳng), 'L' (Rẽ trái), 'R' (Rẽ phải)
# Ví dụ: ['S', 'L', 'R'] -> Ngã tư 1 đi thẳng, ngã tư 2 rẽ trái, ngã tư 3 rẽ phải
CROSS_ACTIONS = ['S', 'S', 'S', 'S', 'S', 'S']
DEFAULT_T_TURN = 'L'        # Hướng rẽ mặc định nếu gặp ngã ba chữ T mà kịch bản đang để 'S'

# --- THÔNG SỐ 3 CHẾ ĐỘ CHẠY (Thang PWM 0 - 1000; N20 6V dùng pin 2S nên chạy <= 850) ---
MODES = [
    {
        "name": "1. DO NGUONG",
        "base_speed": 0,
        "kp": 0,
        "kd": 0,
        "slow_k": 0,
        "turn_speed": 0
    },
    {
        "name": "2. CHAY CHUAN",
        "base_speed": 580,   # Tốc độ tối ưu cho sa hình nhiều ngã tư, ngã T, cua 90 độ
        "kp": 245,           # Lực bẻ lái tỷ lệ độ lệch
        "kd": 165,           # Lực hãm chống lắc đầu xe
        "slow_k": 75,        # Tự giảm tốc khi vào cua cong
        "turn_speed": 520    # Tốc độ xoay tại chỗ khi cua 90 độ / rẽ ngã tư
    },
    {
        "name": "3. TOC DO CAO",
        "base_speed": 780,   # Tốc độ cao cho sa hình đường dài, cua rộng
        "kp": 295,
        "kd": 235,
        "slow_k": 115,
        "turn_speed": 600
    }
]

# ==============================================================================
# 2. LƯU / ĐỌC NGƯỠNG CẢM BIẾN VÀO BỘ NHỚ FLASH ESP32
# ==============================================================================
def load_config():
    global LINE_BLACK
    try:
        with open(CONFIG_FILE, "r") as f:
            data = json.load(f)
            LINE_BLACK = int(data.get("line_black", 1))
    except Exception:
        LINE_BLACK = 1

def save_config():
    try:
        with open(CONFIG_FILE, "w") as f:
            json.dump({"line_black": LINE_BLACK}, f)
    except Exception:
        pass

load_config()

# ==============================================================================
# 3. DRIVER MÀN HÌNH OLED SSD1306 TÍCH HỢP SẴN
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
# 4. KHỞI TẠO CHÂN GPIO THEO ĐÚNG SƠ ĐỒ NGUYÊN LÝ
# ==============================================================================
# Cảm biến 5 mắt từ Trái (OUT1) sang Phải (OUT5)
sensor_pins = [
    Pin(32, Pin.IN),  # OUT1 - Trái ngoài
    Pin(34, Pin.IN),  # OUT2 - Trái trong
    Pin(35, Pin.IN),  # OUT3 - Giữa
    Pin(36, Pin.IN),  # OUT4 - Phải trong (VP)
    Pin(39, Pin.IN)   # OUT5 - Phải ngoài (VN)
]

# Động cơ Trái (Kênh A - TB6612FNG)
ain1 = Pin(21, Pin.OUT)
ain2 = Pin(5, Pin.OUT)
pwma = PWM(Pin(22), freq=20000, duty_u16=0)

# Động cơ Phải (Kênh B - TB6612FNG)
bin1 = Pin(16, Pin.OUT)
bin2 = Pin(4, Pin.OUT)
pwmb = PWM(Pin(18), freq=20000, duty_u16=0)

# Nút nhấn (GPIO 23 - kéo lên R2 10k ngoài) & Còi chíp (GPIO 19 - kích mức cao)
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
# 5. HÀM ĐIỀU KHIỂN ĐỘNG CƠ, CẢM BIẾN & HIỂN THỊ OLED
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

def read_raw_sensors():
    return [p.value() for p in sensor_pins]

def read_sensors():
    """Trả về mảng 5 phần tử chuẩn hóa: 1 = chạm vạch đen, 0 = nền trắng"""
    return [1 if raw == LINE_BLACK else 0 for raw in read_raw_sensors()]

def beep_blocking(duration_ms=70, count=1):
    for _ in range(count):
        buzzer.value(1)
        time.sleep_ms(duration_ms)
        buzzer.value(0)
        if count > 1:
            time.sleep_ms(55)

def update_oled(mode_idx, status_text, sensors, cross_count=0, run_sec=0.0):
    if oled is None:
        return
    oled.fill(0)
    oled.text(MODES[mode_idx]["name"], 0, 0)
    oled.text("TT: " + status_text, 0, 14)
    oled.text("M: " + " ".join(["#" if x else "." for x in sensors]), 0, 28)

    if mode_idx == 0:
        oled.text("Giu nut: Luu nen", 0, 42)
        oled.text("Nen={} | Den={}".format(1 - LINE_BLACK, LINE_BLACK), 0, 54)
    else:
        oled.text("Nga tu: {}".format(cross_count), 0, 42)
        oled.text("Time: {:.1f}s".format(run_sec), 0, 54)
    oled.show()

# ==============================================================================
# 6. THUẬT TOÁN CHÍNH: ADAPTIVE PD + FSM XỬ LÝ CUA, NGÃ TƯ, NGÃ BA & VẠCH ĐÍCH
# ==============================================================================
WEIGHTS = [-2.0, -1.0, 0.0, 1.0, 2.0]
CORNER_CONFIRM_MS = 28      # Thời gian xác nhận góc vuông (chống nhận nhầm khi vào ngã tư lệch)
CROSS_COOLDOWN_MS = 250     # Thời gian chống đếm lặp 1 ngã tư 2 lần

def execute_90_turn(direction, turn_speed):
    """Xoay vuông góc 90 độ có kiểm soát và tự dừng ngay khi mắt giữa bắt lại line"""
    # Bước 1: Tiến nhẹ 50ms để đưa trục bánh xe trùng với tâm góc rẽ
    set_motor(int(turn_speed * 0.7), int(turn_speed * 0.7))
    time.sleep_ms(50)

    # Bước 2: Xoay tại chỗ
    if direction == 'L':
        set_motor(-turn_speed, turn_speed)
    else:
        set_motor(turn_speed, -turn_speed)

    # Xoay qua khỏi vạch cũ
    time.sleep_ms(115)

    # Quét liên tục đến khi mắt giữa OUT3 (hoặc mắt kề) chạm lại line mới (tối đa 800ms)
    t_start = time.ticks_ms()
    while time.ticks_diff(time.ticks_ms(), t_start) < 800:
        s = read_sensors()
        if s[2] == 1 or (direction == 'L' and s[1] == 1) or (direction == 'R' and s[3] == 1):
            break
        time.sleep_ms(2)

def run_robot():
    global LINE_BLACK
    mode_idx = 1            # Mặc định vào thẳng Mode 2 (CHAY CHUAN); ấn nhanh để chọn Mode 1/3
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
    prev_sensors = [0, 0, 0, 0, 0]

    beep_blocking(60, 2)

    while True:
        now = time.ticks_ms()
        s = read_sensors()
        active_count = sum(s)

        # Tắt còi không đồng bộ
        if beep_off_time > 0 and time.ticks_diff(now, beep_off_time) >= 0:
            buzzer.value(0)
            beep_off_time = 0

        # --- XỬ LÝ NÚT NHẤN (NHẤN NHANH ĐỔI CHẾ ĐỘ / NHẤN GIỮ CHẠY-DỪNG-DÒ NGƯỠNG) ---
        if button.value() == 0:
            press_t = now
            while button.value() == 0:
                time.sleep_ms(10)
            held_ms = time.ticks_diff(time.ticks_ms(), press_t)

            if running:
                # Đang chạy mà ấn nút -> Phanh dừng khẩn cấp ngay lập tức
                running = False
                brake_motors()
                beep_blocking(200, 1)
            else:
                if held_ms >= 500:
                    if mode_idx == 0:
                        # Mode 1: Ấn giữ để tự học mức nền trắng và lưu vào Flash
                        raw = read_raw_sensors()
                        bg_level = 1 if sum(raw) >= 3 else 0
                        LINE_BLACK = 1 - bg_level
                        save_config()
                        update_oled(mode_idx, "DA LUU FLASH!", read_sensors(), 0, 0.0)
                        beep_blocking(80, 2)
                    else:
                        # Mode 2 & 3: Ấn giữ để đếm ngược xuất phát
                        update_oled(mode_idx, "CHUAN BI...", s, 0, 0.0)
                        beep_blocking(80, 3)
                        time.sleep_ms(500)
                        state = "FOLLOW"
                        last_error = 0.0
                        cross_count = 0
                        lost_start = 0
                        cross_cooldown_until = 0
                        run_start_ms = time.ticks_ms()
                        running = True
                else:
                    # Ấn nhả nhanh: Chuyển đổi 3 chế độ
                    mode_idx = (mode_idx + 1) % len(MODES)
                    beep_blocking(40, 1)

        # --- TRẠNG THÁI CHỜ HOẶC DÒ NGƯỠNG ---
        if not running:
            set_motor(0, 0)
            if mode_idx == 0 and s != prev_sensors:
                buzzer.value(1)
                beep_off_time = time.ticks_add(now, 25)
                prev_sensors = list(s)

            if time.ticks_diff(now, last_oled_ms) > 80:
                status = "VAN BIEN TRO" if mode_idx == 0 else "SAN SANG"
                update_oled(mode_idx, status, s, cross_count, 0.0)
                last_oled_ms = now
            time.sleep_ms(10)
            continue

        # --- ĐANG CHẠY: MÁY TRẠNG THÁI HỮU HẠN (FSM) ---
        cfg = MODES[mode_idx]
        elapsed_sec = time.ticks_diff(now, run_start_ms) / 1000.0

        # 1. TRẠNG THÁI XÁC NHẬN GÓC CUA 90 ĐỘ (CHỐNG NHẦM VỚI NGÃ TƯ KHI XE VÀO LỆCH)
        if state == "CONFIRM_CORNER":
            if active_count == 5:
                # Cả 5 mắt cùng chạm đen -> Thực chất là NGÃ TƯ / VẠCH ĐÍCH vào hơi lệch!
                state = "ALL_BLACK"
                all_black_start = now
                set_motor(int(cfg["base_speed"] * 0.75), int(cfg["base_speed"] * 0.75))
            elif time.ticks_diff(now, corner_start) >= CORNER_CONFIRM_MS:
                # Sau 28ms vẫn không chạm đủ 5 mắt -> Xác nhận đúng là GÓC VUÔNG 90 ĐỘ
                update_oled(mode_idx, "CUA 90 " + corner_dir, s, cross_count, elapsed_sec)
                execute_90_turn(corner_dir, cfg["turn_speed"])
                last_error = -1.5 if corner_dir == 'L' else 1.5
                state = "FOLLOW"
            else:
                set_motor(int(cfg["base_speed"] * 0.7), int(cfg["base_speed"] * 0.7))

        # 2. TRẠNG THÁI XỬ LÝ 5 MẮT CHẠM VẠCH (NGÃ TƯ '+' / NGÃ BA 'T' / VẠCH ĐÍCH)
        elif state == "ALL_BLACK":
            held_black_ms = time.ticks_diff(now, all_black_start)

            # Kiểm tra điều kiện VỀ ĐÍCH:
            # (a) Đè đen liên tục >= FINISH_HOLD_MS (ô đích dày)
            # (b) Hoặc đã đi qua đủ số ngã tư cài trước (CROSSINGS_BEFORE_FINISH)
            is_finish_pad = (active_count >= 4 and held_black_ms >= FINISH_HOLD_MS)
            is_finish_count = (CROSSINGS_BEFORE_FINISH > 0 and cross_count >= CROSSINGS_BEFORE_FINISH)

            if is_finish_pad or is_finish_count:
                brake_motors()
                running = False
                update_oled(mode_idx, "VE DICH!", s, cross_count, elapsed_sec)
                beep_blocking(120, 3)
                continue

            # Nếu xe đã vượt qua vạch ngang (số mắt đen giảm xuống <= 3) -> Đây là NGÃ TƯ hoặc NGÃ BA T!
            if active_count <= 3:
                action = CROSS_ACTIONS[cross_count] if cross_count < len(CROSS_ACTIONS) else 'S'
                cross_count += 1
                cross_cooldown_until = time.ticks_add(now, CROSS_COOLDOWN_MS)

                # Bíp ngắn báo đã đếm 1 ngã tư
                buzzer.value(1)
                beep_off_time = time.ticks_add(now, 55)

                # Nếu sau vạch ngang không còn line thẳng (active_count == 0) -> Đây là NGÃ BA CHỮ T!
                if action == 'S' and active_count == 0:
                    action = DEFAULT_T_TURN

                if action in ('L', 'R'):
                    update_oled(mode_idx, "NGA TU RE " + action, s, cross_count, elapsed_sec)
                    execute_90_turn(action, cfg["turn_speed"])
                    last_error = -1.5 if action == 'L' else 1.5
                else:
                    update_oled(mode_idx, "QUA NGA TU {}".format(cross_count), s, cross_count, elapsed_sec)

                state = "FOLLOW"
            else:
                # Đang đè qua vạch ngang: giữ thẳng lái tiến đều
                set_motor(int(cfg["base_speed"] * 0.75), int(cfg["base_speed"] * 0.75))

        # 3. TRẠNG THÁI BÁM LINE THƯỜNG (ADAPTIVE PD)
        elif state == "FOLLOW":
            in_cooldown = time.ticks_diff(now, cross_cooldown_until) < 0

            # A. Cả 5 mắt chạm vạch (11111) -> Chuyển sang phân tích Ngã tư / Ngã T / Vạch đích
            if active_count == 5 and not in_cooldown:
                state = "ALL_BLACK"
                all_black_start = now
                set_motor(int(cfg["base_speed"] * 0.75), int(cfg["base_speed"] * 0.75))

            # B. Nghi ngờ góc cua 90 độ (3 hoặc 4 mắt lệch hẳn 1 bên) -> Chuyển sang xác nhận 28ms
            elif not in_cooldown and (s[0] == 1 and s[1] == 1 and s[2] == 1 and s[4] == 0):
                state = "CONFIRM_CORNER"
                corner_dir = 'L'
                corner_start = now
                set_motor(int(cfg["base_speed"] * 0.7), int(cfg["base_speed"] * 0.7))

            elif not in_cooldown and (s[4] == 1 and s[3] == 1 and s[2] == 1 and s[0] == 0):
                state = "CONFIRM_CORNER"
                corner_dir = 'R'
                corner_start = now
                set_motor(int(cfg["base_speed"] * 0.7), int(cfg["base_speed"] * 0.7))

            # C. Bám line mượt bằng Trọng số + PD Thích nghi
            elif 1 <= active_count <= 4:
                lost_start = 0
                error = sum(w * val for w, val in zip(WEIGHTS, s)) / active_count
                derivative = error - last_error

                dynamic_base = cfg["base_speed"] - cfg["slow_k"] * abs(error)
                correction = cfg["kp"] * error + cfg["kd"] * derivative

                set_motor(dynamic_base + correction, dynamic_base - correction)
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
                    # Trên 100ms: xoay đầu tìm line theo hướng lệch cuối cùng
                    if last_error < 0:
                        set_motor(-cfg["turn_speed"], cfg["turn_speed"])
                    else:
                        set_motor(cfg["turn_speed"], -cfg["turn_speed"])

        if time.ticks_diff(now, last_oled_ms) > 150:
            update_oled(mode_idx, "DANG CHAY", s, cross_count, elapsed_sec)
            last_oled_ms = now

        time.sleep_ms(2)

run_robot()