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
SLOW_K = 125                # Giảm tốc mạnh hơn một chút khi ôm cua gắt
TURN_SPEED = 620            # Tốc độ xoay tại chỗ khi cua góc nhọn / ngã rẽ / dò lại line
MOTOR_PWM_HZ = 20000

# --- CUA GẤP 150 ĐỘ: CỤM MẮT ĐI QUA ĐỈNH TRƯỚC TRỤC BÁNH ---
CORNER_ADVANCE_MS = 1500     # Thời gian tiến từ lúc xác nhận cua; chỉnh theo khoảng mắt–trục
CORNER_WIDE_EXTRA_MS = 100  # Tiến thêm tối đa chừng này nếu còn ít nhất 3 mắt trên vạch
CORNER_OUTER_PWM = 560      # Khi tiến vào cua: bánh phía ngoài cua
CORNER_INNER_PWM = 480      # Bánh phía trong cũng quay tiến
PIVOT_GUARD_MS = 90         # Chờ sau khi bắt đầu xoay mới xét 00100 là vạch ra
BLANK_BEFORE_ARC_MS = 240   # Mất cả 5 mắt liên tục khi xoay thì thử dịch tâm quay
SEARCH_ARC_MS = 160         # Chỉ thử một lần: cho bánh ngoài tiến, ngừng cấp lực bánh trong

# --- CẤU HÌNH ĐƯỜNG ĐỨT QUÃNG & MẤT LINE ---
DASHED_LINE_MAX_MS = 1500    # Mất vạch từ mắt giữa < 1500ms (1,5s) -> Đường đứt quãng (chạy thẳng)
                            # Mất vạch từ mắt biên -> Phanh & xoay ngay theo hướng mắt cuối cùng

# --- CẤU HÌNH XỬ LÝ NGÃ TƯ, NGÃ BA & VẠCH ĐÍCH ---
FINISH_HOLD_MS = 2800       # Xe tiếp tục tiến khi cả 5 mắt trên ô đích; chỉnh từng 100 ms khi thử
CROSSINGS_BEFORE_FINISH = 0 # > 0: chỉ xét đích sau ít nhất số giao lộ này, vẫn cần đủ thời gian
BUZZER_ACTIVE = False       # False: còi thụ động phát cao độ. True: còi chủ động phát theo tiết tấu.
BIRTHDAY_BEAT_MS = 440      # Thời lượng một phách; ảnh cung cấp cao độ

# Kịch bản rẽ tại từng giao lộ (ngã tư / ngã ba) gặp phải: 'S' (Đi thẳng), 'L' (Rẽ trái), 'R' (Rẽ phải)
CROSS_ACTIONS = ['S', 'S', 'S', 'S', 'S', 'S']
DEFAULT_T_TURN = 'L'        # Hướng rẽ mặc định khi gặp ngã ba chữ T (phía trước hết đường)

# Tính riêng cho giao lộ có thanh ngang, đơn vị thời gian là ms.
JUNCTION_FULL_MS = 22       # Cả 5 mắt liên tục trên vạch: xác nhận vùng rộng
JUNCTION_GAP_MS = 45        # Xác nhận khoảng trắng phía sau thanh ngang
JUNCTION_CENTER_MS = 40     # Mắt giữa thấy vạch hẹp liên tục
JUNCTION_PROBE_MIN_MS = 70  # Đi qua mép sau trước khi xác nhận có nhánh thẳng
JUNCTION_ALIGN_MS = 180     # Thời gian tiến tối thiểu tính từ lúc vào thanh ngang
JUNCTION_FORWARD_PWM = 520  # Tiến thẳng khi thăm dò lối ra và căn trục bánh
JUNCTION_PIVOT_MIN_MS = 90  # Tránh nhận lại nhánh đi vào ngay lúc bắt đầu xoay
JUNCTION_TURN_LIMIT_MS = 2000  # Giới hạn tìm nhánh đã chọn, tính từ lúc bắt đầu xoay

# ==============================================================================
# Sa hình tam giác: chữ T -> cua 150 độ -> nhập làn.
TRIANGLE_ENTRY_CROSSING = 1  # Thứ tự giao lộ T tính từ lúc bấm chạy; 0 = tắt
MERGE_REARM_MS = 50         # Qua cua, bám vạch hẹp đủ lâu để nhận sự kiện mới
MERGE_CENTER_MS = 75        # Chỉ OUT3 nhận vạch liên tục sau khi nhập làn
MERGE_FORWARD_PWM = 530
MERGE_STEER_PWM = 170       # Giới hạn độ chênh tốc, cả hai bánh vẫn tiến
MERGE_BLANK_MS = 160        # Thời gian tối đa tiến dò khi cả năm mắt ra nền
MERGE_LIMIT_MS = 1500       # Giới hạn thời gian tìm vạch chung

# Xe hiện đã lấy đúng nhánh phải ở đầu hình thoi. Bộ nhớ dưới đây chỉ
# quan sát lần tách đó, sau đó đổi cách xử lý ở đầu nhập của hình thoi.
DIAMOND_ENTRY_MODE = "AUTO"  # AUTO, FIRST_RIGHT (thử riêng từ trước hình thoi), hoặc OFF
DIAMOND_SHARP_SIDE = False   # True nếu đỉnh bên phải cần một lần xoay gấp sang trái
DIAMOND_FORK_MS = 22         # Xác nhận hai dải vạch tách nhau (ms)
DIAMOND_ENTRY_LIMIT_MS = 3500  # Hủy dấu hiệu tách nếu chưa bám được nhánh phải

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
pwma = PWM(Pin(22), freq=MOTOR_PWM_HZ, duty_u16=0)

# Động cơ Phải (Kênh B - TB6612FNG)
bin1 = Pin(16, Pin.OUT)
bin2 = Pin(4, Pin.OUT)
pwmb = PWM(Pin(18), freq=MOTOR_PWM_HZ, duty_u16=0)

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

def brake_motors(duration_ms=140):
    """Phanh ngắn mạch chủ động trên TB6612FNG giúp xe khựng lại tức thì"""
    ain1.value(1); ain2.value(1); pwma.duty_u16(65535)
    bin1.value(1); bin2.value(1); pwmb.duty_u16(65535)
    time.sleep_ms(duration_ms)
    set_motor(0, 0)

def read_sensors():
    """Trả về mảng 5 phần tử chuẩn hóa: 1 = chạm vạch line, 0 = nền"""
    return [1 if p.value() == LINE_BLACK else 0 for p in sensor_pins]

def drive_corner(direction, outer_pwm, inner_pwm):
    """Gán lệnh bánh ngoài/trong cho bánh trái/phải theo hướng cua đã chốt."""
    if direction == 'R':
        set_motor(outer_pwm, inner_pwm)
    else:
        set_motor(inner_pwm, outer_pwm)

def beep_blocking(duration_ms=70, count=1):
    for _ in range(count):
        buzzer.value(1)
        time.sleep_ms(duration_ms)
        buzzer.value(0)
        if count > 1:
            time.sleep_ms(55)

# Ảnh cảm âm: “do” = C5, “DO” = C6. Mỗi đơn vị trường độ là 1/4 phách.
C5, D5, E5, F5, G5, A5, C6 = 523, 587, 659, 698, 784, 880, 1047
BIRTHDAY_PHRASES = (
    ((C5, 3), (C5, 1), (D5, 4), (C5, 4), (F5, 4), (E5, 8)),
    ((C5, 3), (C5, 1), (D5, 4), (C5, 4), (G5, 4), (F5, 8)),
    ((C5, 3), (C5, 1), (C6, 4), (A5, 4), (F5, 4), (E5, 4), (D5, 8)),
    ((D5, 3), (E5, 1), (F5, 4), (F5, 4), (D5, 4), (G5, 8)),
)

def wait_music_ms(duration_ms):
    """Khi bấm nút, trả quyền điều khiển ngay cho vòng xử lý nút của xe."""
    start = time.ticks_ms()
    while True:
        if button.value() == 0:
            return False
        left = duration_ms - time.ticks_diff(time.ticks_ms(), start)
        if left <= 0:
            return True
        time.sleep_ms(min(left, 10))

def play_finish_song():
    tone = None
    try:
        if not BUZZER_ACTIVE:
            try:
                tone = PWM(buzzer, freq=C5, duty_u16=0)
            except (OSError, ValueError, RuntimeError) as error:
                print("PWM coi khong san sang, phat theo nhip:", error)
                buzzer.init(Pin.OUT, value=0)
        for phrase in BIRTHDAY_PHRASES:
            for frequency, units in phrase:
                duration = BIRTHDAY_BEAT_MS * units // 4
                gap = max(1, duration // 8)
                if tone is None:
                    buzzer.value(1)
                else:
                    tone.freq(frequency)
                    tone.duty_u16(32768)
                if not wait_music_ms(duration - gap):
                    return
                if tone is None:
                    buzzer.value(0)
                else:
                    tone.duty_u16(0)
                if not wait_music_ms(gap):
                    return
    except (OSError, ValueError, RuntimeError) as error:
        print("Loi phat nhac ve dich:", error)
    finally:
        if tone is not None:
            tone.deinit()
            # Một số cấu hình PWM dùng chung bộ định thời; kiểm tra trước lượt kế.
            for motor_pwm in (pwma, pwmb):
                if motor_pwm.freq() != MOTOR_PWM_HZ:
                    motor_pwm.freq(MOTOR_PWM_HZ)
        buzzer.init(Pin.OUT, value=0)

# Tiêu đề “Đã về đích” dạng bitmap 1 bit, giữ được dấu trên OLED 128 × 64.
FINISH_TITLE_WIDTH = 118
FINISH_TITLE_HEIGHT = 24
FINISH_TITLE = (
    b"\x00\x00\xe0\xe0\xe0\xe0\x60\x60\x60\xe0\xe0\xc0\xc0\x80\x00\x00"
    b"\x00\x00\x00\x00\xc0\xf0\x30\x60\xc0\xc0\x70\x00\x00\x00\x00\x00"
    b"\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00"
    b"\x00\x00\x00\x00\x00\x80\xc0\x60\x20\x60\xc8\x98\x30\x20\x00\x00"
    b"\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\xc0\xc0\xc0"
    b"\xe0\xe0\xe0\xe0\xc0\x00\x00\x80\xc0\xe0\x70\x10\x00\x00\x00\x00"
    b"\x00\x00\x00\x00\x00\x00\x00\x00\x00\x00\xe0\xe0\xe0\x00\x00\x00"
    b"\x00\x00\x00\x00\x00\x00\x30\x30\xff\xff\xff\xff\x30\x30\x00\x00"
    b"\x00\x83\xff\xff\xff\x7c\x00\x00\xc0\xc6\xe6\xe6\x66\x66\x66\xfe"
    b"\xfe\xfc\xf8\x00\x00\x00\x00\x00\x00\x00\x00\x02\x0e\x7e\xfe\xf8"
    b"\xc0\x00\xc0\xf8\xfe\x7e\x0e\x02\x00\xf0\xfc\xfc\xfe\x66\x66\x66"
    b"\x6e\x7e\x7c\x78\x60\x00\x00\x00\x00\x00\x00\x00\x00\x00\xf0\xfc"
    b"\xfe\xfe\x0e\x06\x06\x0c\xff\xff\xff\xff\x00\x00\x00\xfe\xfe\xfe"
    b"\x00\x00\x00\xf0\xfc\xfc\xfe\x0e\x06\x06\x06\x06\x04\x00\x00\x00"
    b"\xff\xff\xff\x1c\x04\x06\x0e\xfe\xfe\xfc\xf8\x00\x00\x00\x0f\x0f"
    b"\x0f\x0f\x0c\x0c\x0c\x0e\x0e\x07\x07\x03\x01\x00\x00\x00\x07\x07"
    b"\x0f\x0f\x0c\x0c\x06\x0f\x0f\x0f\x0f\x00\x00\x00\x00\x00\x00\x00"
    b"\x00\x00\x00\x00\x01\x0f\x0f\x0f\x0f\x0f\x01\x00\x00\x00\x00\x01"
    b"\x07\x07\x0f\x0e\x0c\x0c\x0c\x0c\x0e\x06\x00\x00\x00\x00\x00\x00"
    b"\x00\x00\x00\x00\x01\x07\x0f\x0f\x0e\x0c\x0c\x06\x0f\x0f\x0f\x0f"
    b"\x00\x00\x00\x0f\x0f\x0f\x00\x00\x00\x01\x07\x07\x0f\x0e\x0c\x0c"
    b"\x0c\x0e\x06\x00\x00\x00\x0f\x0f\x0f\x00\x00\x00\x00\x0f\x0f\x0f"
    b"\x0f\x00"
)

def show_finish(elapsed_ms):
    if oled is None:
        return
    minutes, remainder = divmod(elapsed_ms, 60000)
    seconds, millis = divmod(remainder, 1000)
    result = "{:02d}:{:02d}.{:03d}".format(minutes, seconds, millis)
    title = framebuf.FrameBuffer(bytearray(FINISH_TITLE), FINISH_TITLE_WIDTH,
                                 FINISH_TITLE_HEIGHT, framebuf.MONO_VLSB)
    oled.fill(0)
    oled.blit(title, (oled.width - FINISH_TITLE_WIDTH) // 2, 6)
    oled.text(result, (oled.width - 8 * len(result)) // 2, 42)
    oled.show()

def update_oled(status_text, sensors, cross_count=0, run_sec=0.0, last_dir=1):
    if oled is None:
        return
    dir_char = "TRAI" if last_dir < 0 else "PHAI"
    oled.fill(0)
    oled.text("DO LINE NHANH", 0, 0)
    oled.text("TT: " + status_text, 0, 14)
    oled.text("M: " + " ".join(["#" if x else "." for x in sensors]), 0, 28)
    oled.text("GL:{} H:{}".format(cross_count, dir_char), 0, 42)
    oled.text("Time: {:.1f}s".format(run_sec), 0, 54)
    oled.show()

# ==============================================================================
# 5. THUẬT TOÁN CHÍNH: ADAPTIVE PD + XỬ LÝ GÓC QUÁ NHỌN & NHỚ HƯỚNG CUỐI
# ==============================================================================
WEIGHTS = [-2.0, -1.0, 0.0, 1.0, 2.0]
# Các ngưỡng khởi điểm để thử trên sa hình (đơn vị ms).
EDGE_MEMORY_MS = 300        # Tuổi tối đa của dấu hiệu mép trước khi vào vùng rộng
CENTER_CLEAR_MS = 60        # Bám giữa liên tục thì bỏ hướng nghi cua cũ
EXIT_PROBE_MS = 140         # Tiến chậm trong lúc phân biệt đường thẳng và hết đường
LINE_STABLE_MS = 30         # Thời gian xác nhận vạch liên tục trước khi trở về bám line
SHARP_TURN_LIMIT_MS = 2200  # Tổng thời gian xoay và tìm lại sau pha tiến vào cua

def on_narrow_center(s):
    return s[2] == 1 and s[0] == 0 and s[4] == 0

CORNER_CONFIRM_MS = 22      # Xác nhận nhanh đỉnh góc nhọn / góc vuông / ngã 3
CROSS_COOLDOWN_MS = 250     # Thời gian khóa chống đếm lặp 1 giao lộ 2 lần

def get_sensor_side(s):
    """
    Trả về hướng lệch của mắt đang nhận line (-1 = Trái, 1 = Phải, 0 = Chính giữa):
    Ưu tiên mắt ngoài cùng (OUT1/OUT5) để không bị nhiễu khi vào góc nhọn.
    """
    if s[0] == 1 and s[4] == 0:
        return -1
    if s[4] == 1 and s[0] == 0:
        return 1
    if s[1] == 1 and s[3] == 0:
        return -1
    if s[3] == 1 and s[1] == 0:
        return 1
    return 0

def merge_steering(s, count, previous):
    """Ưu tiên vạch gần tâm xe khi có thêm một nhánh ở mép."""
    if not count:
        return previous
    inner_offset = s[3] - s[1]
    if s[2]:
        return inner_offset * (MERGE_STEER_PWM // 3) if count == 2 else 0
    if s[1] or s[3]:
        return inner_offset * (2 * MERGE_STEER_PWM // 3)
    return (s[4] - s[0]) * MERGE_STEER_PWM

def is_acute_v_pattern(s):
    """Phát hiện mũi xe chạm đỉnh chữ V của góc nhọn (2 mắt cách quãng cùng bắt vạch)"""
    if sum(s) != 2:
        return 0
    # Đỉnh V lệch trái: (1,0,1,0,0) hoặc (1,0,0,1,0)
    if s[0] == 1 and (s[2] == 1 or s[3] == 1):
        return -1
    # Đỉnh V lệch phải: (0,0,1,0,1) hoặc (0,1,0,0,1)
    if s[4] == 1 and (s[2] == 1 or s[1] == 1):
        return 1
    return 0

def diamond_fork_pattern(s):
    """Có hai dải ở hai phía với ít nhất một mắt ở giữa nằm trên nền."""
    if not s[2]:
        return bool((s[0] and s[4]) or (s[1] and s[3]))
    return bool(s[0] and s[4] and not s[1] and not s[3])


class DiamondRoute:
    """Ghi nhớ lần lấy nhánh phải; không phát lệnh động cơ ở đầu tách."""

    def __init__(self):
        self.phase = "OUTSIDE"
        self.first_right = DIAMOND_ENTRY_MODE == "FIRST_RIGHT"
        self.fork_since = None
        self.right_since = None
        self.center_since = None
        self.entry_start = 0
        self.saw_right = False

    def observe_entry(self, now, state, s, count, triangle_phase, turn_dir):
        if DIAMOND_ENTRY_MODE == "OFF" or self.phase not in ("OUTSIDE", "ENTRY"):
            return
        if self.phase == "OUTSIDE":
            if (triangle_phase in ("LEAVE_CORNER", "EXPECT_MERGE") or state not in
                    ("FOLLOW", "CONFIRM_CORNER", "APPROACH_SHARP", "ALL_BLACK",
                     "EXIT_BLACK", "TURN_SHARP", "ALIGN_JUNCTION", "TURN_JUNCTION")):
                self.fork_since = None
                return
            split = diamond_fork_pattern(s)
            if split:
                if self.fork_since is None:
                    self.fork_since = now
            else:
                self.fork_since = None
            confirmed = self.fork_since is not None and time.ticks_diff(now, self.fork_since) >= DIAMOND_FORK_MS
            # Khi thử riêng, chỉ dẫn sa hình cũng cho phép nhớ một đầu tách
            # lệch hẳn phải mà hai mắt đối diện chưa cùng nhìn thấy hai vạch.
            right_edge = (s[4] or (s[3] and not s[2])) and not (s[0] or s[1])
            planned_right = self.first_right and (turn_dir == 'R' or right_edge)
            if not (confirmed or planned_right):
                return
            self.phase = "ENTRY"
            self.entry_start = now
            self.right_since = None
            self.center_since = None
            self.saw_right = False
            self.fork_since = None

        if turn_dir == 'L' or time.ticks_diff(now, self.entry_start) >= DIAMOND_ENTRY_LIMIT_MS:
            self.phase = "OUTSIDE"
            return
        # Chỉ nhận nhánh khi đã có lệnh rẽ phải, hoặc một dải vạch lệch
        # phải đủ lâu, rồi xe trở lại FOLLOW với đúng mắt giữa trên line.
        if turn_dir == 'R':
            self.saw_right = True
        right_line_centered = s[0] and not s[1] and s[2] and not (s[3] or s[4])
        if ((s[3] or s[4]) and not (s[0] or s[1])) or right_line_centered:
            if self.right_since is None:
                self.right_since = now
            elif time.ticks_diff(now, self.right_since) >= DIAMOND_FORK_MS:
                self.saw_right = True
        else:
            self.right_since = None
        if state == "FOLLOW" and s[2] and count == 1:
            if self.center_since is None:
                self.center_since = now
            elif time.ticks_diff(now, self.center_since) >= MERGE_REARM_MS:
                if self.saw_right:
                    self.phase = "WAIT_SIDE" if DIAMOND_SHARP_SIDE else "EXPECT_MERGE"
                    self.first_right = False
                else:
                    self.phase = "OUTSIDE"
        else:
            self.center_since = None

def execute_acute_or_90_turn(direction, turn_speed, forward_ms=0):
    """
    Xoay góc vuông 90° hoặc góc quá nhọn (< 45°):
    - Phanh hãm quán tính nếu vào góc nhọn (forward_ms == 0) để không lao lố đỉnh tam giác
    - Nếu xoay 420ms chưa thấy cạnh mới -> tự lùi nhẹ kéo đầu xe về đỉnh rồi xoay tiếp
    - Trả về True nếu đã bắt lại line, False nếu vẫn chưa thấy (để giữ nguyên cờ dò tìm)
    """
    if forward_ms > 0:
        set_motor(int(turn_speed * 0.65), int(turn_speed * 0.65))
        time.sleep_ms(forward_ms)
    else:
        # Phanh gấp 40ms triệt tiêu quán tính lao thẳng ở đỉnh góc nhọn
        brake_motors(40)

    if direction == 'L':
        set_motor(-turn_speed, turn_speed)
    else:
        set_motor(turn_speed, -turn_speed)

    # Xoay thoát khỏi nhánh cũ
    time.sleep_ms(105)

    pulled_back = False
    t_start = time.ticks_ms()
    while time.ticks_diff(time.ticks_ms(), t_start) < 1100:
        s = read_sensors()
        # Bắt lại line bằng mắt giữa hoặc mắt kề phía đang xoay tới
        if s[2] == 1 or (direction == 'L' and (s[1] == 1 or s[0] == 1)) or (direction == 'R' and (s[3] == 1 or s[4] == 1)):
            brake_motors(25)
            return True

        # Nếu đã xoay quá 420ms mà vẫn chưa chạm line -> góc quá nhọn làm mũi xe vượt đỉnh
        # Lùi nhẹ 85ms để kéo cụm cảm biến trở lại đúng đỉnh nhọn rồi xoay tiếp
        if not pulled_back and time.ticks_diff(time.ticks_ms(), t_start) >= 420:
            pulled_back = True
            set_motor(-500, -500)
            time.sleep_ms(85)
            if direction == 'L':
                set_motor(-turn_speed, turn_speed)
            else:
                set_motor(turn_speed, -turn_speed)

        time.sleep_ms(2)

    return False

def run_robot():
    running = False
    idle_label = "SAN SANG"
    finish_time_ms = None

    state = "FOLLOW"
    last_error = 0.0
    last_seen_dir = 1           # Luôn ghi nhớ hướng mắt nhận line cuối cùng: -1 = Trái, 1 = Phải
    exit_type = "CENTER"        # "EDGE" (thoát từ mắt biên -> xoay ngay) | "CENTER" (thoát từ giữa -> đứt quãng)
    center_only_start = 0

    edge_hint = None
    edge_time = 0
    centered_since = None
    probe_start = 0
    approach_start = 0
    turn_start = 0
    blank_since = None
    arc_start = 0
    arc_used = False
    cross_count = 0
    all_black_start = 0
    junction_entry = 0
    full_since = None
    full_confirmed = False
    junction_gap_since = None
    junction_dir = 'L'
    junction_center_cleared = False
    triangle_phase = "WAIT_ENTRY"
    diamond = DiamondRoute()
    merge_start = None
    merge_confirmed = False
    merge_entry_inner = None
    merge_evidence_since = None
    merge_steer = 0
    corner_start = 0
    corner_dir = 'L'
    watch_inner = False
    inner_seen = False
    lost_start = 0
    lost_braked = False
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
                was_running = running
                if was_running:
                    brake_motors(140)
                    running = False
                    idle_label = "SAN SANG"
                while button.value() == 0:
                    time.sleep_ms(10)

                if was_running:
                    beep_blocking(180, 1)
                else:
                    update_oled("XUAT PHAT!", s, 0, 0.0, last_seen_dir)
                    beep_blocking(60, 2)
                    state = "FOLLOW"
                    last_error = 0.0
                    last_seen_dir = 1
                    exit_type = "CENTER"
                    center_only_start = 0
                    edge_hint = None
                    centered_since = None
                    cross_count = 0
                    triangle_phase = "WAIT_ENTRY"
                    diamond = DiamondRoute()
                    merge_start = None
                    merge_confirmed = False
                    lost_start = 0
                    lost_braked = False
                    cross_cooldown_until = 0
                    finish_time_ms = None
                    run_start_ms = time.ticks_ms()
                    running = True
                    # Lấy mẫu mới khi bánh bắt đầu chạy, sau tiếng báo xuất phát.
                    continue

        # --- TRẠNG THÁI CHỜ ---
        if not running:
            set_motor(0, 0)
            if finish_time_ms is None and time.ticks_diff(now, last_oled_ms) > 80:
                update_oled(idle_label, s, cross_count, 0.0, last_seen_dir)
                last_oled_ms = now
            time.sleep_ms(10)
            continue

        # --- ĐANG CHẠY: MÁY TRẠNG THÁI HỮU HẠN (FSM) ---
        elapsed_sec = time.ticks_diff(now, run_start_ms) / 1000.0
        status_label = "DANG CHAY"

        turn_dir = None
        if state in ("APPROACH_SHARP", "TURN_SHARP", "SEARCH_ARC"):
            turn_dir = corner_dir
        elif state in ("ALIGN_JUNCTION", "TURN_JUNCTION"):
            turn_dir = junction_dir
        if diamond.phase == "OUTSIDE" and time.ticks_diff(now, cross_cooldown_until) < 0:
            diamond.fork_since = None
        else:
            diamond.observe_entry(now, state, s, active_count, triangle_phase, turn_dir)
        diamond_merge = diamond.phase == "EXPECT_MERGE"
        if state == "FOLLOW" and diamond.phase in ("WAIT_SIDE", "EXPECT_MERGE"):
            status_label = "NHANH PHAI"

        if state == "FOLLOW" and triangle_phase == "LEAVE_CORNER":
            if on_narrow_center(s) and active_count <= 2:
                if merge_evidence_since is None:
                    merge_evidence_since = now
                elif time.ticks_diff(now, merge_evidence_since) >= MERGE_REARM_MS:
                    triangle_phase = "EXPECT_MERGE"
            else:
                merge_evidence_since = None

        if state == "MERGE" and active_count == 5:
            # Vạch đích có ưu tiên như khi đang bám line bình thường.
            state = "ALL_BLACK"
            all_black_start = now
            junction_entry = now
            full_since = now
            centered_since = None
            blank_since = None
            merge_evidence_since = None

        # Chốt bên có mắt ngoài chạm trước. Giữ nguyên hướng này khi cả dãy
        # nằm trên vạch. Phân biệt với last_seen_dir dùng cho mất vạch thông thường.
        if state in ("FOLLOW", "CONFIRM_CORNER"):
            if edge_hint and time.ticks_diff(now, edge_time) > EDGE_MEMORY_MS:
                edge_hint = None
            if s[0] != s[4]:
                side = 'L' if s[0] else 'R'
                if edge_hint is None or edge_hint == side:
                    edge_hint = side
                    edge_time = now
                centered_since = None
            elif on_narrow_center(s):
                if centered_since is None:
                    centered_since = now
                elif time.ticks_diff(now, centered_since) >= CENTER_CLEAR_MS:
                    edge_hint = None
            else:
                centered_since = None

        state_at_sample = state

        # Trong cùng một vùng rộng, giữ kết quả xác nhận dù các mắt lần lượt
        # rời thanh ngang. Mẫu 11111 chỉ thoáng qua vẫn có thể thuộc cua gấp.
        if state not in ("ALL_BLACK", "EXIT_BLACK"):
            full_confirmed = False
            full_since = now if active_count == 5 else None
            if active_count == 5 and state in ("FOLLOW", "CONFIRM_CORNER", "APPROACH_SHARP"):
                junction_entry = now
        elif active_count == 5:
            if full_since is None:
                full_since = now
            elif time.ticks_diff(now, full_since) >= JUNCTION_FULL_MS:
                full_confirmed = True
        else:
            full_since = None

        # 1. XÁC NHẬN GÓC CUA 90° / ĐỈNH TAM GIÁC NHỌN / NGÃ 3 NHÁNH BÊN
        if state == "CONFIRM_CORNER":
            # Nhớ thứ tự OUT5 -> OUT4 (phải), hoặc OUT1 -> OUT2 (trái).
            # Mắt ngoài có thể đã nhả khi mắt trong cùng bên nhận vạch.
            outer, inner, opposite_outer = (4, 3, 0) if corner_dir == 'R' else (0, 1, 4)
            if watch_inner and s[opposite_outer]:
                watch_inner = False
                inner_seen = False
            if watch_inner and s[2] and s[inner]:
                inner_seen = True
            age = time.ticks_diff(now, corner_start)
            if active_count == 5:
                state = "ALL_BLACK"
                all_black_start = now
                set_motor(int(BASE_SPEED * 0.75), int(BASE_SPEED * 0.75))

            elif (watch_inner and not inner_seen and s[2] and
                  s[outer] and age < EDGE_MEMORY_MS):
                # Xe chậm có thể cần nhiều lần lấy mẫu để vạch tới mắt trong.
                # Dò tiếp về phía mắt ngoài đã bắt trước.
                drive_corner(corner_dir, CORNER_OUTER_PWM, CORNER_INNER_PWM)
            elif age >= CORNER_CONFIRM_MS:
                v_dir = is_acute_v_pattern(s)
                # Nếu mắt giữa còn vạch VÀ các mắt biên đều tắt -> Ngã 3 nhánh bên (|- hoặc -|)
                if not inner_seen and on_narrow_center(s) and v_dir == 0:
                    action = CROSS_ACTIONS[cross_count] if cross_count < len(CROSS_ACTIONS) else 'S'
                    cross_count += 1
                    cross_cooldown_until = time.ticks_add(now, CROSS_COOLDOWN_MS)

                    buzzer.value(1)
                    beep_off_time = time.ticks_add(now, 55)

                    if action == corner_dir:
                        last_seen_dir = -1 if action == 'L' else 1
                        update_oled("NGA 3 RE " + action, s, cross_count, elapsed_sec, last_seen_dir)
                        found = execute_acute_or_90_turn(action, TURN_SPEED, forward_ms=35)
                        exit_type = "CENTER" if found else "EDGE"
                        last_error = -1.5 if action == 'L' else 1.5
                    else:
                        update_oled("NGA 3 THANG {}".format(cross_count), s, cross_count, elapsed_sec, last_seen_dir)
                        exit_type = "CENTER"
                        last_error = 0.0
                    state = "FOLLOW"
                else:
                    # Dàn mắt gặp đỉnh trước trục bánh: chốt hướng và tiến vào cua.
                    last_seen_dir = -1 if corner_dir == 'L' else 1
                    approach_start = now
                    centered_since = None
                    state = "APPROACH_SHARP"
                    status_label = "TIEN CUA " + corner_dir
                    drive_corner(corner_dir, CORNER_OUTER_PWM, CORNER_INNER_PWM)
            else:
                set_motor(int(BASE_SPEED * 0.55), int(BASE_SPEED * 0.55))

        # 2. XỬ LÝ 5 MẮT CHẠM VẠCH (NGÃ TƯ '+' / NGÃ BA CHỮ 'T' / VẠCH ĐÍCH)
        elif state == "ALL_BLACK":
            status_label = "CHECK VACH"
            # full_since được xóa ngay khi bất kỳ mắt nào ra nền.
            if (active_count == 5 and full_since is not None and
                    time.ticks_diff(now, full_since) >= FINISH_HOLD_MS and
                    cross_count >= CROSSINGS_BEFORE_FINISH):
                finish_time_ms = time.ticks_diff(now, run_start_ms)
                brake_motors(140)
                running = False
                beep_off_time = 0
                buzzer.value(0)
                show_finish(finish_time_ms)
                play_finish_song()
                continue

            if active_count <= 3:
                probe_start = now
                centered_since = None
                junction_gap_since = None
                state = "EXIT_BLACK"
            else:
                set_motor(int(BASE_SPEED * 0.75), int(BASE_SPEED * 0.75))

        # Hai vạch có thể chồng lên nhau khi nhập làn.
        if state == "EXIT_BLACK" and (triangle_phase == "EXPECT_MERGE" or diamond_merge) and active_count <= 3:
            if merge_start is None:
                merge_start = now
                merge_steer = 0
                merge_entry_inner = None
            merge_confirmed = merge_confirmed or full_confirmed
            merge_evidence_since = None
            blank_since = None
            centered_since = None
            state = "MERGE"

        # Xử lý luôn mẫu đầu tiên vừa ra khỏi vùng rộng (kể cả 00000).
        if state == "EXIT_BLACK":
            status_label = "XET LOI RA"
            action = CROSS_ACTIONS[cross_count] if cross_count < len(CROSS_ACTIONS) else 'S'
            # Hướng mép đơn vẫn có giá trị khi cả 5 mắt chỉ chớp qua. Khi cả
            # 5 giữ vạch, quyết định tại giao lộ dựa vào lối ra và kịch bản.
            possible_corner = action == 'S' and edge_hint is not None and not full_confirmed
            probe_age = time.ticks_diff(now, probe_start)
            if on_narrow_center(s) and (possible_corner or active_count <= 2):
                if centered_since is None:
                    centered_since = now
            else:
                centered_since = None

            if active_count:
                junction_gap_since = None
            elif junction_gap_since is None:
                junction_gap_since = now
            gap = (junction_gap_since is not None and
                   time.ticks_diff(now, junction_gap_since) >= JUNCTION_GAP_MS)

            if possible_corner:
                straight = (centered_since is not None and
                            time.ticks_diff(now, centered_since) >= LINE_STABLE_MS)
            else:
                straight = (probe_age >= JUNCTION_PROBE_MIN_MS and centered_since is not None and
                            time.ticks_diff(now, centered_since) >= JUNCTION_CENTER_MS)
            expired = probe_age >= EXIT_PROBE_MS
            aligned = time.ticks_diff(now, junction_entry) >= JUNCTION_ALIGN_MS
            # Trong lúc trục bánh còn tiến tới thanh ngang, vẫn cho phép
            # mắt giữa tìm lại nhánh thẳng sau một đoạn trắng ngắn.
            no_forward_line = (not possible_corner and aligned and (
                gap or (expired and centered_since is None) or
                probe_age >= EXIT_PROBE_MS + JUNCTION_CENTER_MS))
            if active_count >= 4:
                state = "ALL_BLACK"
                all_black_start = now
            elif possible_corner and not straight and (
                    active_count == 0 or (expired and centered_since is None)):
                # Cua gấp: hướng từ trước vùng rộng quyết định chiều xoay.
                # Một góc cua đơn không tiêu thụ lệnh trong kịch bản giao lộ.
                corner_dir = edge_hint
                last_seen_dir = -1 if corner_dir == 'L' else 1
                # Xe đã tiến qua vùng rộng; tính cả thời gian đó vào pha tiến.
                approach_start = all_black_start
                centered_since = None
                state = "APPROACH_SHARP"
                status_label = "TIEN CUA " + corner_dir
                drive_corner(corner_dir, CORNER_OUTER_PWM, CORNER_INNER_PWM)
            elif action != 'S' or straight or no_forward_line:
                if action == 'S' and not straight:
                    action = DEFAULT_T_TURN
                cross_count += 1
                buzzer.value(1)
                beep_off_time = time.ticks_add(now, 55)
                edge_hint = None
                centered_since = None
                lost_start = 0
                if action in ('L', 'R'):
                    junction_dir = action
                    last_seen_dir = -1 if action == 'L' else 1
                    status_label = "CAN NGANG " + action
                    set_motor(JUNCTION_FORWARD_PWM, JUNCTION_FORWARD_PWM)
                    state = "ALIGN_JUNCTION"
                else:
                    exit_type = "CENTER"
                    last_error = 0.0
                    cross_cooldown_until = time.ticks_add(now, CROSS_COOLDOWN_MS)
                    state = "FOLLOW"
            else:
                speed = int(BASE_SPEED * 0.55) if possible_corner else JUNCTION_FORWARD_PWM
                set_motor(speed, speed)

        elif state == "ALIGN_JUNCTION":
            status_label = "CAN NGANG " + junction_dir
            if time.ticks_diff(now, junction_entry) >= JUNCTION_ALIGN_MS:
                junction_center_cleared = not s[2]
                centered_since = None
                turn_start = now
                state = "TURN_JUNCTION"
                drive_corner(junction_dir, TURN_SPEED, -TURN_SPEED)
            else:
                set_motor(JUNCTION_FORWARD_PWM, JUNCTION_FORWARD_PWM)

        elif state == "TURN_JUNCTION":
            status_label = "RE GIAO LO " + junction_dir
            age = time.ticks_diff(now, turn_start)
            if not s[2]:
                junction_center_cleared = True
            # Mắt ngoài chạm nhánh chỉ báo xe đang quét tới. Chờ mắt giữa
            # rời vạch cũ rồi bắt lại vạch hẹp liên tục mới trả lái cho PD.
            if (junction_center_cleared and age >= JUNCTION_PIVOT_MIN_MS and
                    on_narrow_center(s) and active_count <= 2):
                if centered_since is None:
                    centered_since = now
            else:
                centered_since = None

            if centered_since is not None and time.ticks_diff(now, centered_since) >= JUNCTION_CENTER_MS:
                brake_motors(25)
                last_error = sum(w * val for w, val in zip(WEIGHTS, s)) / active_count
                exit_type = "CENTER"
                center_only_start = 0
                lost_start = 0
                lost_braked = False
                centered_since = None
                cross_cooldown_until = time.ticks_add(time.ticks_ms(), CROSS_COOLDOWN_MS)
                state = "FOLLOW"
            elif age >= JUNCTION_TURN_LIMIT_MS:
                brake_motors(140)
                running = False
                idle_label = "MAT VACH T"
                update_oled(idle_label, s, cross_count, elapsed_sec, last_seen_dir)
                beep_blocking(120)
                continue
            else:
                speed = int(TURN_SPEED * 0.8) if centered_since is not None else TURN_SPEED
                drive_corner(junction_dir, speed, -speed)

        elif state == "APPROACH_SHARP" and state_at_sample == "APPROACH_SHARP":
            status_label = "TIEN CUA " + corner_dir
            age = time.ticks_diff(now, approach_start)
            if active_count == 5:
                edge_hint = corner_dir
                all_black_start = now
                state = "ALL_BLACK"
                set_motor(int(BASE_SPEED * 0.75), int(BASE_SPEED * 0.75))
            elif age >= CORNER_ADVANCE_MS and (
                    active_count < 3 or age >= CORNER_ADVANCE_MS + CORNER_WIDE_EXTRA_MS):
                # Dàn mắt đã vượt đỉnh hoặc đã hết quãng tiến cho phép.
                turn_start = now
                centered_since = None
                blank_since = None
                arc_used = False
                edge_hint = None
                state = "TURN_SHARP"
                status_label = "CUA GAP " + corner_dir
                drive_corner(corner_dir, TURN_SPEED, -TURN_SPEED)
            else:
                drive_corner(corner_dir, CORNER_OUTER_PWM, CORNER_INNER_PWM)

        elif state in ("TURN_SHARP", "SEARCH_ARC"):
            age = time.ticks_diff(now, turn_start)
            # 00100 có thể vẫn là nhánh cũ ngay đầu vòng xoay. Chỉ nhận lại
            # vạch sau PIVOT_GUARD_MS và khi mẫu giữa duy trì đủ LINE_STABLE_MS.
            if age >= PIVOT_GUARD_MS and s[2] and active_count == 1:
                if centered_since is None:
                    centered_since = now
            else:
                centered_since = None
            if centered_since is not None and time.ticks_diff(now, centered_since) >= LINE_STABLE_MS:
                brake_motors(25)
                last_error = sum(w * val for w, val in zip(WEIGHTS, s)) / active_count
                exit_type = "CENTER"
                center_only_start = 0
                lost_start = 0
                lost_braked = False
                cross_cooldown_until = time.ticks_add(time.ticks_ms(), CROSS_COOLDOWN_MS)
                centered_since = None
                state = "FOLLOW"
            elif age >= SHARP_TURN_LIMIT_MS:
                brake_motors(140)
                running = False
                idle_label = "MAT VACH"
                update_oled(idle_label, s, cross_count, elapsed_sec, last_seen_dir)
                beep_blocking(120)
                continue
            else:
                if active_count:
                    blank_since = None
                elif blank_since is None:
                    blank_since = now

                if state == "SEARCH_ARC":
                    if active_count or time.ticks_diff(now, arc_start) >= SEARCH_ARC_MS:
                        state = "TURN_SHARP"
                elif (not arc_used and blank_since is not None and
                      time.ticks_diff(now, blank_since) >= BLANK_BEFORE_ARC_MS):
                    arc_used = True
                    arc_start = now
                    state = "SEARCH_ARC"

                if state == "SEARCH_ARC":
                    status_label = "TIM VACH " + corner_dir
                    drive_corner(corner_dir, TURN_SPEED, 0)
                else:
                    status_label = "CUA GAP " + corner_dir
                    speed = int(TURN_SPEED * 0.8) if centered_since is not None else TURN_SPEED
                    drive_corner(corner_dir, speed, -speed)

        elif state == "MERGE":
            status_label = "NHAP THOI" if diamond_merge else "NHAP LAN"
            if active_count:
                blank_since = None
            elif blank_since is None:
                blank_since = now

            # Theo dõi thứ tự mắt ngoài -> mắt trong hoặc cụm mắt nằm trên vạch.
            # Một xung ngắn ở mắt ngoài rồi về 00100 chưa đủ xác nhận nhập làn.
            if (merge_entry_inner is not None and s[2] and s[merge_entry_inner]
                    and not s[0] and not s[4]):
                merge_confirmed = True
            elif is_acute_v_pattern(s) or active_count >= 3 or (diamond_merge and diamond_fork_pattern(s)):
                if merge_evidence_since is None:
                    merge_evidence_since = now
                elif time.ticks_diff(now, merge_evidence_since) >= CORNER_CONFIRM_MS:
                    merge_confirmed = True
            else:
                merge_evidence_since = None

            # 01100/00110 có thể vẫn là hai nhánh đang quét qua dàn mắt.
            if s[2] and active_count == 1:
                if centered_since is None:
                    centered_since = now
            else:
                centered_since = None

            if centered_since is not None and time.ticks_diff(now, centered_since) >= MERGE_CENTER_MS:
                if merge_confirmed:
                    if diamond_merge:
                        diamond.phase = "OUTSIDE"
                        diamond.fork_since = None
                    else:
                        triangle_phase = "DONE"
                    cross_cooldown_until = time.ticks_add(now, CROSS_COOLDOWN_MS)
                merge_confirmed = False
                merge_start = None
                centered_since = None
                edge_hint = None
                lost_start = 0
                lost_braked = False
                center_only_start = 0
                exit_type = "CENTER"
                last_error = sum(w * val for w, val in zip(WEIGHTS, s)) / active_count
                state = "FOLLOW"
            elif ((blank_since is not None and time.ticks_diff(now, blank_since) >= MERGE_BLANK_MS)
                  or time.ticks_diff(now, merge_start) >= MERGE_LIMIT_MS):
                brake_motors(140)
                running = False
                idle_label = "KIEM TRA Y"
                update_oled(idle_label, s, cross_count, elapsed_sec, last_seen_dir)
                beep_blocking(120)
                continue
            else:
                merge_steer = merge_steering(s, active_count, merge_steer)
                set_motor(MERGE_FORWARD_PWM + merge_steer, MERGE_FORWARD_PWM - merge_steer)

        # 3. BÁM LINE, ĐƯỜNG ĐỨT QUÃNG (< 1,5s) & DÒ LẠI LINE THEO HƯỚNG CUỐI
        elif state == "FOLLOW" and state_at_sample == "FOLLOW":
            in_cooldown = time.ticks_diff(now, cross_cooldown_until) < 0
            v_dir = is_acute_v_pattern(s)

            corner_pattern = v_dir != 0 or (s[2] and s[0] != s[4] and
                                            (s[1] if s[0] else s[3]))
            expecting_merge = triangle_phase == "EXPECT_MERGE" or diamond_merge

            # A. Cả 5 mắt chạm vạch (11111)
            if active_count == 5 and (not in_cooldown or expecting_merge):
                lost_start = 0
                lost_braked = False
                state = "ALL_BLACK"
                all_black_start = now
                set_motor(int(BASE_SPEED * 0.75), int(BASE_SPEED * 0.75))

            # B. Phát hiện đỉnh chữ V góc nhọn hoặc cụm 3 mắt lệch hẳn 1 bên
            elif expecting_merge and (corner_pattern or (diamond_merge and diamond_fork_pattern(s))):
                merge_start = now
                merge_evidence_since = now
                merge_confirmed = False
                merge_entry_inner = (1 if s[0] else 3) if s[0] != s[4] else None
                merge_steer = 0
                blank_since = None
                centered_since = None
                edge_hint = None
                state = "MERGE"
                status_label = "NHAP THOI" if diamond_merge else "NHAP LAN"
                set_motor(MERGE_FORWARD_PWM, MERGE_FORWARD_PWM)
            elif not in_cooldown and corner_pattern:
                lost_start = 0
                lost_braked = False
                if v_dir != 0:
                    last_seen_dir = v_dir
                elif s[0] == 1:
                    last_seen_dir = -1
                else:
                    last_seen_dir = 1

                exit_type = "EDGE"
                corner_dir = 'L' if last_seen_dir < 0 else 'R'
                # Bao gồm cả trường hợp lần đọc đầu đã thấy đồng thời mắt
                # ngoài và mắt trong cùng bên, trong khi mắt giữa vẫn nhận vạch.
                watch_inner = bool(s[2] and s[0] != s[4])
                inner_seen = bool(watch_inner and s[3 if corner_dir == 'R' else 1])
                corner_start = now
                state = "CONFIRM_CORNER"
                set_motor(int(BASE_SPEED * 0.55), int(BASE_SPEED * 0.55))

            # C. Bám line bình thường (1 - 4 mắt) & liên tục lưu hướng mắt nhận line cuối cùng
            elif 1 <= active_count <= 4:
                lost_start = 0
                lost_braked = False

                side = get_sensor_side(s)
                if side != 0:
                    # Có mắt trái hoặc phải chạm vạch -> cập nhật ngay hướng cuối cùng & đánh dấu thoát biên
                    last_seen_dir = side
                    exit_type = "EDGE"
                    center_only_start = 0
                elif s[2] == 1:
                    # Chỉ duy nhất mắt giữa OUT3 nhận line -> giữ nguyên last_seen_dir, chờ ổn định 60ms để xác nhận line thẳng
                    if center_only_start == 0:
                        center_only_start = now
                    elif time.ticks_diff(now, center_only_start) >= 60:
                        exit_type = "CENTER"

                error = sum(w * val for w, val in zip(WEIGHTS, s)) / active_count
                derivative = error - last_error

                dynamic_base = BASE_SPEED - SLOW_K * abs(error)
                correction = KP * error + KD * derivative

                left = dynamic_base + correction
                right = dynamic_base - correction
                # Một mắt ngoài vừa chạm mép cũng có thể tạo xung D lớn.
                # Giữ hai bánh tiến trong mẫu này để tránh xoay trước khi nhận diện cua.
                if active_count == 1 and (s[0] or s[4]):
                    left = max(CORNER_INNER_PWM, left)
                    right = max(CORNER_INNER_PWM, right)
                set_motor(left, right)
                last_error = error

            # D. 11111 trong khoảng khóa vẫn là vùng đen, không phải mất vạch.
            elif active_count == 5:
                set_motor(int(BASE_SPEED * 0.75), int(BASE_SPEED * 0.75))
            else:
                if lost_start == 0:
                    lost_start = now
                    lost_braked = False
                lost_ms = time.ticks_diff(now, lost_start)

                if exit_type == "EDGE":
                    # Vừa trượt khỏi mắt biên (góc quá nhọn / đỉnh tam giác) -> Phanh & xoay ngay theo hướng cuối cùng
                    status_label = "TIM GOC " + ("L" if last_seen_dir < 0 else "R")
                    if not lost_braked:
                        brake_motors(35)
                        lost_braked = True

                    # Nếu xoay quá 450ms vẫn chưa gặp line (lố đỉnh nhọn) -> lùi kéo đầu xe lại 85ms rồi xoay tiếp
                    if 450 <= lost_ms < 535:
                        set_motor(-500, -500)
                    else:
                        if last_seen_dir < 0:
                            set_motor(-TURN_SPEED, TURN_SPEED)
                        else:
                            set_motor(TURN_SPEED, -TURN_SPEED)

                elif lost_ms < DASHED_LINE_MAX_MS:
                    # Thoát line từ chính giữa < 1500ms -> Đường đứt quãng, giữ thẳng lái băng qua
                    status_label = "DUT QUANG"
                    set_motor(BASE_SPEED, BASE_SPEED)

                else:
                    # Hết thời gian cho phép vẫn chưa thấy line -> Dò tìm lại theo đúng hướng mắt nhận line cuối cùng
                    status_label = "DO LAI " + ("L" if last_seen_dir < 0 else "R")
                    if last_seen_dir < 0:
                        set_motor(-TURN_SPEED, TURN_SPEED)
                    else:
                        set_motor(TURN_SPEED, -TURN_SPEED)

        # Chỉ chuyển mốc sau khi hoàn tất thao tác rồi bám lại vạch.
        if (state == "FOLLOW" and diamond.phase == "WAIT_SIDE" and turn_dir == 'L'
                and state_at_sample in ("TURN_SHARP", "SEARCH_ARC", "TURN_JUNCTION")):
            diamond.phase = "EXPECT_MERGE"

        if state == "FOLLOW" and diamond.phase == "OUTSIDE" and TRIANGLE_ENTRY_CROSSING > 0:
            if (triangle_phase == "WAIT_ENTRY" and cross_count == TRIANGLE_ENTRY_CROSSING
                    and state_at_sample in ("CONFIRM_CORNER", "ALL_BLACK", "EXIT_BLACK", "TURN_JUNCTION")
                    and exit_type == "CENTER"):
                triangle_phase = "EXPECT_CORNER"
            elif (triangle_phase == "EXPECT_CORNER" and
                  state_at_sample in ("TURN_SHARP", "SEARCH_ARC")):
                triangle_phase = "LEAVE_CORNER"
                merge_evidence_since = None
            elif cross_count > TRIANGLE_ENTRY_CROSSING:
                triangle_phase = "DONE"

        if time.ticks_diff(now, last_oled_ms) > 150:
            update_oled(status_label, s, cross_count, elapsed_sec, last_seen_dir)
            last_oled_ms = now

        time.sleep_ms(2)

run_robot()
