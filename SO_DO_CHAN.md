# Sơ đồ chân – Robot SIC (Arduino Mega 2560)

Lấy từ `include/config.h`. Cập nhật: 27/11/2026. Cổng nạp: **COM11** (`platformio.ini`), Serial 115200.

Mọi khối dùng **chung GND** với Mega.

---

## 1. Driver động cơ XY-160D

| Chân XY-160D | Chân Mega | Ghi chú |
|---|---|---|
| ENA | **D4** | PWM (Timer0) – kênh A = động cơ **PHẢI** |
| IN1 | **D24** | |
| IN2 | **D22** | |
| ENB | **D7** | PWM (Timer4) – kênh B = động cơ **TRÁI** |
| IN3 | **D28** | |
| IN4 | **D26** | |
| GND | GND | chung với Mega |
| 12V | Pin 12V | nguồn động cơ |

Chiều quay đã chỉnh trong code: `MOTOR_L_REVERSE = false`, `MOTOR_R_REVERSE = true`, `LEFT_ON_CHANNEL_B = true`.

## 2. Encoder động cơ JGB37-520

| Encoder | C1 | C2 | Nguồn |
|---|---|---|---|
| TRÁI | **D32** | **D30** | 5V, GND |
| PHẢI | **D36** | **D34** | 5V, GND |

Đọc bằng polling ngắt Timer5 (20 kHz). Đi tới → cả hai đếm dương.

## 3. Thanh line (module 8 kênh analog quang trở)

### Thanh TRƯỚC (bám line, nút D48 lấy mẫu)

| Kênh module | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 |
|---|---|---|---|---|---|---|---|---|
| Chân Mega | **A8** | **A9** | **A10** | **A11** | **A12** | **A13** | **A14** | **A15** |

### Thanh SAU (bám line lùi – nút D42; nút D52 lấy mẫu)

| Kênh module | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 |
|---|---|---|---|---|---|---|---|---|
| Chân Mega | **A0** | **A1** | **A2** | **A3** | **A4** | **A5** | **A6** | **A7** |

Nguồn mỗi thanh: **V+ → 5V**, **G → GND**.

Đầu cắm module 2 hàng xen kẽ – cắm theo **số kênh in trên mạch**, không theo thứ tự chân:

```
Hàng trên:  1    3    5    7    G
Hàng dưới:  V+   2    4    6    8
```

Hướng lắp (chiều cua): `LF_EYES_REVERSED = false` (thanh trước), `LF_REAR_EYES_REVERSED = true` (thanh sau).

## 4. Cảm biến khoảng cách laser VL53L1X / VL53L0X (bên phải)

| Chân module | Chân Mega |
|---|---|
| VIN | 5V |
| GND | GND |
| SCL | **D21** (SCL) |
| SDA | **D20** (SDA) |
| GPIO1 | để trống |
| XSHUT | để trống |

Vật < 30 cm → dừng hẳn, khoá bánh, servo lên 2170 µs, chờ nút D40 / D42 / D44.

## 5. Cảm biến siêu âm HC-SR04 (4 cái)

| Số | Vị trí | Trig | Echo |
|---|---|---|---|
| 1 | Trước – PHẢI | **D11** | **D12** |
| 2 | Trước – TRÁI | **D10** | **D9** |
| 3 | Sau – TRÁI | **D8** | **D6** |
| 4 | Sau – PHẢI | **D3** | **D2** |

Nguồn mỗi cảm biến: **VCC → 5V**, **GND → GND** (nên cấp 5V riêng từ mạch hạ áp, không chỉ qua USB).

Đi tiến kiểm tra 1, 2; đi lùi kiểm tra 3, 4. Vật < 30 cm → dừng + khoá bánh, vật > 33 cm → tự đi tiếp.

## 6. Servo

| Servo | Chân Mega |
|---|---|
| Tín hiệu | **D5** (PWM phần cứng Timer3) |
| VCC | 5V (nguồn riêng nếu servo lớn) |
| GND | GND |

Đang chạy: 840 µs · gặp vật cản laser: 2170 µs · (1500 µs giữ lại, không dùng).
Vì servo dùng Timer3 nên **D2, D3 không dùng `analogWrite`** (vẫn dùng digital cho siêu âm được).

## 7. Nút nhấn (mỗi nút nối giữa chân và GND, `INPUT_PULLUP`)

| Chân | Chức năng |
|---|---|
| **D48** | Lấy mẫu line TRƯỚC (lần 1 trên ĐEN, lần 2 trên TRẮNG) |
| **D52** | Lấy mẫu line SAU (lần 1 trên ĐEN, lần 2 trên TRẮNG) |
| **D50** | Chạy / dừng: lùi → nửa phải thấy line → xoay phải → bám line PID |
| **D40** | Đi tiếp (đang dừng ở vật cản) / bắt đầu chạy (đang đứng yên) |
| **D42** | Bám line LÙI bằng thanh sau – mọi trường hợp |
| **D44** | Bám line TIẾN bằng thanh trước – mọi trường hợp |

## 8. Tổng hợp chân đã dùng

| Chân | Dùng cho |
|---|---|
| D2, D3 | Siêu âm 4 (echo, trig) |
| D4 | ENA (động cơ phải) |
| D5 | Servo |
| D6 | Siêu âm 3 echo |
| D7 | ENB (động cơ trái) |
| D8 | Siêu âm 3 trig |
| D9, D10 | Siêu âm 2 (echo, trig) |
| D11, D12 | Siêu âm 1 (trig, echo) |
| D20, D21 | I2C – cảm biến laser (SDA, SCL) |
| D22, D24 | IN2, IN1 (động cơ phải) |
| D26, D28 | IN4, IN3 (động cơ trái) |
| D30, D32 | Encoder TRÁI (C2, C1) |
| D34, D36 | Encoder PHẢI (C2, C1) |
| D40, D42, D44 | Nút đi tiếp / lùi / tiến |
| D48, D50, D52 | Nút lấy mẫu trước / chạy / lấy mẫu sau |
| A0 – A7 | Thanh line SAU |
| A8 – A15 | Thanh line TRƯỚC |

**Không dùng / tránh:** D0, D1 (Serial USB) · D13 (LED, nháy khi reset) · D44–D46 không xuất PWM (Timer5 dùng cho encoder; D44 làm nút thì được).

**Còn trống:** D14–D19, D23, D25, D27, D29, D31, D33, D35, D37, D38, D39, D41, D43, D45, D46, D47, D49, D51, D53.
