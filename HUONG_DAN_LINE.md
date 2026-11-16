# Hướng dẫn robot SIC

Arduino Mega 2560 (ATmega2560) · PlatformIO · cổng COM22 · Serial 115200

- 2 thanh cảm biến line analog × 8 mắt = 16 mắt, đọc qua 1 mạch CD74HC4067.
- 2 động cơ JGB37-520 có encoder, điều khiển bằng driver XY-160D.

Cập nhật: 16/11/2026. Mục đánh dấu ✅ đã kiểm tra trên robot thật.

---

## 1. Sơ đồ chân

### 1.1 CD74HC4067 (cảm biến line)

| CD74HC4067 | Arduino Mega | Ghi chú |
|---|---|---|
| VCC | 5V | |
| GND | GND | Chung GND với Mega và 2 thanh cảm biến |
| EN  | GND | Luôn bật (EN tích cực mức thấp) |
| S0 / S1 / S2 / S3 | **D2 / D3 / D4 / D5** | Chọn kênh ✅ |
| SIG | **A0** | Đọc analog 0–1023 ✅ |

Nguồn 2 thanh cảm biến: V+ → 5V, G → GND.

### 1.2 Mắt line ↔ kênh

> ⚠️ Thực tế **thanh TRƯỚC nối C8–C15**, **thanh SAU nối C0–C7**. Code đã chỉnh theo thực tế.

Nhìn từ trên xuống, đầu robot hướng lên. S1 → S8 theo thứ tự trái → phải (đã kiểm tra bằng cách che từng mắt) ✅

```
                    ▲  ĐẦU ROBOT (phía trước)

   LINE TRƯỚC   [S1][S2][S3][S4][S5][S6][S7][S8]
   Kênh 4067    C8  C9  C10 C11 C12 C13 C14 C15

                  ┌───────────────────────────┐
                  │         THÂN ROBOT        │
                  └───────────────────────────┘

   LINE SAU     [S1][S2][S3][S4][S5][S6][S7][S8]
   Kênh 4067    C0  C1  C2  C3  C4  C5  C6  C7

        TRÁI ◄─────────────────────────────► PHẢI
```

### 1.3 XY-160D (driver động cơ)

| XY-160D | Arduino Mega | Ghi chú |
|---|---|---|
| +5V | 5V | Nguồn logic của driver |
| GND | GND | **Chung GND** với Mega và nguồn 12 V |
| **ENA1** | **D8** | PWM (Timer4). ⚠️ Đã chuyển từ D9 sang D8 – xem mục 8 |
| IN1 | D6 | |
| IN2 | D7 | |
| ENA2 | **D10** | PWM (Timer2). ⚠️ Xem mục 8 (D9 hỏng; dây ENA2 đang bị kéo lên 5V) |
| IN3 | D12 | |
| IN4 | **A1** (= D55) | ⚠️ Đã chuyển từ D13 sang A1 – xem mục 8 |

Nguồn động cơ: 12 V vào XY-160D. **D9 hỏng – không dùng.** D11 tốt, đang trống. **Không dùng D44–D46 cho ENA** (Timer5 đang lấy mẫu encoder, không phát PWM được – build sẽ báo lỗi).

**Động cơ nào nối kênh nào** (xác minh bằng encoder ✅):

| Kênh XY-160D | Ngõ ra | Động cơ | Chiều trong code |
|---|---|---|---|
| Kênh A (ENA1/IN1/IN2) | OUT1/OUT2 | **PHẢI** | Đảo chiều (`MOTOR_R_REVERSE = true`) |
| Kênh B (ENA2/IN3/IN4) | OUT3/OUT4 | **TRÁI** | Không đảo |

Nếu đấu lại dây, chỉ cần sửa `LEFT_ON_CHANNEL_B`, `MOTOR_L_REVERSE`, `MOTOR_R_REVERSE` trong `include/config.h`.

### 1.4 Encoder

| Encoder | C1 | C2 | Dấu đếm |
|---|---|---|---|
| TRÁI | D28 | D22 | −1 |
| PHẢI | D26 | D24 | +1 |

- Robot **đi tới → cả hai encoder đếm dương** ✅
- Nguồn encoder 3,3–5 V, **GND encoder phải chung GND Mega**. Tín hiệu C1/C2 không được vượt 5 V.
- D22/D24/D26/D28 không có ngắt ngoài trên Mega → đọc bằng **polling trong ngắt Timer5, 20 kHz**. Không dùng `attachInterrupt()`. Không dùng Timer5 / PWM D44–D46 cho việc khác.

### 1.5 Nút học mẫu line

| Nút | Chân | Chức năng |
|---|---|---|
| Nút TRƯỚC | **D51** | Học mẫu LINE TRƯỚC (C8–C15) trong 3 s |
| Nút SAU | **D49** | Học mẫu LINE SAU (C0–C7) trong 3 s |

- Mỗi nút nối **giữa chân và GND** (không cần điện trở, code bật `INPUT_PULLUP`; nhả = HIGH, nhấn = LOW).
- D49 (ICP4, không dùng Timer4 input capture) / D51 (SPI MOSI, dự án không dùng SPI). Đã đổi từ D52/D53 sang D49/D51 theo dây thực tế. Code có kiểm tra lúc biên dịch: nếu đổi nút trùng chân đang dùng, build sẽ báo lỗi.

---

## 2. Cấu trúc mã nguồn

```
include/config.h          chân phần cứng + mọi hằng số (PWM, thời gian, hệ số PI...)
include/*.h, src/*.cpp:
  LineSensor     đọc 16 mắt qua CD74HC4067, in bảng, MIN/MAX/DELTA
  Encoder        Timer5 + ISR(TIMER5_COMPA_vect) duy nhất, giải mã quadrature, lệnh W
  Motor          XY-160D, chạy thử L/R/B, chẩn đoán G và 1..7, khoá bảo vệ chân
  SpeedControl   tự lấy mẫu K, chạy đồng bộ T
  SerialCommand  nhận lệnh Serial, dừng khẩn cấp S, stopAll()
  LineLearning   học mẫu line bằng nút D51 (trước) / D49 (sau), so khớp, chạy thử khi ARM
src/main.cpp              chỉ setup() / loop()
```

Thứ tự khởi động: **động cơ (mọi chân LOW) → line → encoder → Serial**. Động cơ không bao giờ tự chạy khi khởi động.

---

## 3. Lệnh Serial (115200)

Gõ ký tự rồi nhấn Enter, không phân biệt hoa/thường. Riêng **`S` dừng ngay khi gõ, không cần Enter**.

| Lệnh | Tác dụng | Giới hạn |
|---|---|---|
| `L` / `R` / `B` | Chạy động cơ TRÁI / PHẢI / CẢ HAI ở PWM hiện tại | Tối đa 2 s |
| `+` / `-` | Tăng / giảm PWM cho lần chạy sau (bước 20) | 40…150 |
| `S` | **DỪNG KHẨN CẤP** – mọi chân điều khiển về LOW | |
| `K` | Tự lấy mẫu PWM → tốc độ cho 2 bánh (PWM 60/80/100/150) | Mỗi mức 1,9 s, nghỉ 0,4 s, tổng ~9 s |
| `T` | Chạy đồng bộ 2 bánh (cần `K` trước, sau mỗi reset phải `K` lại) | 2 s |
| `E` | Xem số đếm encoder | |
| `Z` | Đưa encoder về 0 | |
| `W` | Theo dõi encoder khi **quay bánh bằng tay** (động cơ tắt) | 30 s |
| `G` | Bảng trạng thái GPIO driver (ghi / đọc lại) | |
| `1`…`6` | Giữ riêng 1 chân HIGH: 1=ENA1 2=IN1 3=IN2 4=ENA2 5=IN3 6=IN4 | 5 s |
| `A` | **ARM**: cho phép chạy thử khi MATCH (đang ARM: tái kích hoạt) | Cần mẫu hợp lệ |
| `N` | **DISARM** (và xoá FAULT) | |
| `M` | Trạng thái nút, mẫu, sai số từng mắt, MATCH, MOTOR, STATE | |
| `P` | Bật/tắt in 16 mắt line mỗi 200 ms (mặc định TẮT) | |
| `D` | Bật/tắt bảng MIN / MAX / DELTA line | |
| `X` | Xoá MIN / MAX line | |
| `H` | Hướng dẫn | |

> Không có lệnh dạng chữ "DISARM"/"STATUS": chữ **S** trong đó sẽ kích hoạt dừng khẩn cấp ngay khi gõ.
> Mọi lệnh L/R/B, K, T, W, 1–6, S và nút học mẫu đều **tự DISARM** để hai chế độ không cùng điều khiển động cơ.

Định dạng in line:

```text
========== LINE SENSOR ==========
LINE TRUOC (C8-C15):
S1:  ... | S2:  ... | S3:  ... | S4:  ...
S5:  ... | S6:  ... | S7:  ... | S8:  ...

LINE SAU (C0-C7):
S1:  ... | S2:  ... | S3:  ... | S4:  ...
S5:  ... | S6:  ... | S7:  ... | S8:  ...
=================================
```

---

## 4. Số liệu đo thực tế

### 4.1 Cảm biến line (ADC 0–1023)

Logic: **trắng → CAO**, **đen → THẤP**, không có bề mặt → thấp nhất.

| LINE TRƯỚC | S1 | S2 | S3 | S4 | S5 | S6 | S7 | S8 |
|---|---|---|---|---|---|---|---|---|
| Trắng | 370 | 256 | 248 | 378 | 279 | 274 | 321 | 277 |
| Đen   | 123 | 81  | 91  | 168 | 109 | 104 | 149 | 114 |
| Không có gì | 37 | 28 | 30 | 40 | 32 | 29 | 36 | 29 |

| LINE SAU | S1 | S2 | S3 | S4 | S5 | S6 | S7 | S8 |
|---|---|---|---|---|---|---|---|---|
| Trắng | 413 | 495 | 479 | 510 | 480 | 450 | 419 | 419 |
| Đen   | 64  | 72  | 79  | 85  | 100 | 78  | 80  | 57  |
| Không có gì | 37 | 33 | 36 | 43 | 50 | 33 | 41 | 46 |

Đây là số đo trên bàn, **chưa phải ngưỡng chạy thật**. Cần hiệu chuẩn lại trên đường đua thật, đúng độ cao lắp, và đặt ngưỡng riêng từng mắt. LINE TRƯỚC có độ tương phản thấp hơn LINE SAU → nên kiểm tra độ cao thanh trước.

### 4.2 Động cơ + encoder (bánh kê khỏi mặt đất)

Tốc độ ổn định đo bằng lệnh `K` (xung/s):

| PWM | TRÁI | PHẢI | PHẢI/TRÁI |
|---|---|---|---|
| 60  | 4253 | 3557 | 0,836 |
| 80  | 5374 | 4601 | 0,856 |
| 100 | 6293 | 5501 | 0,874 |
| 150 | 7189 | 6943 | 0,966 |

- Động cơ cần ~1 s để đạt tốc độ ổn định.
- Bánh phải chậm hơn bánh trái 3–16 % ở cùng PWM.

Kết quả chạy 2 s (PWM 80):

| Chế độ | Tổng xung TRÁI | Tổng xung PHẢI | Lệch |
|---|---|---|---|
| `B` (cùng PWM) | 9510 | 8222 | 13,5 % |
| `T` (đồng bộ) | 9269 | 9272 | **0,03 %** |
| `T` lần 2 | 9274 | 9282 | **0,09 %** |

"Số vòng bằng nhau" ở đây là **số xung bằng nhau**, giả định 2 động cơ cùng loại (cùng xung/vòng và tỉ số truyền). Chưa đo số xung/vòng thực tế: muốn đo, gõ `Z`, quay tay đúng 10 vòng bánh, rồi gõ `E`.

---

## 5. Nạp code và xem dữ liệu

1. **Đóng mọi Serial Monitor** trước khi nạp (nếu không: `could not open port 'COM22': Access is denied`).
2. **Kê bánh robot khỏi mặt đất** khi nạp code (chân Arduino thả nổi ~1 s trong lúc bootloader chạy).
3. Nạp: nút **→ Upload** của PlatformIO, hoặc:
   ```powershell
   cd <thư mục dự án SIC>
   pio run -t upload
   ```
4. Xem dữ liệu: nút **🔌 Serial Monitor**, hoặc `pio device monitor` (Ctrl+C để thoát).

---

## 6. Quy trình kiểm tra

**Cảm biến line**
1. Gõ `P` để bật in, `D` để xem MIN/MAX/DELTA, `X` để xoá.
2. Đặt thanh cảm biến trên giấy trắng, che lần lượt từng mắt bằng băng keo đen: chỉ mắt đó phải giảm rõ.
3. Mắt có DELTA rất nhỏ sau khi đã qua cả trắng và đen là mắt không phản hồi.

**Động cơ + encoder** (bánh đã kê khỏi mặt đất)
1. `G` – mọi chân phải `OUTPUT | ghi=LOW | doc lai=LOW`, không có `[BAO VE]`.
2. `L`, `R`, `B` – mỗi lần 2 s. `L` chỉ được làm encoder TRÁI đếm, `R` chỉ encoder PHẢI. Cả hai đếm **dương**.
3. `W` rồi quay tay từng bánh 2 chiều – count phải đi cả (+) lẫn (−).

**Đồng bộ tốc độ**
1. `K` (~9 s) – bảng phải báo `Hieu chuan HOP LE`.
2. `T` – xem dòng "Tong xung ... lech = ... %".
3. Chạy trên sàn thật thì gõ `K` lại trên sàn (tải khác với khi kê bánh).

**Học mẫu line và chạy thử theo mẫu** (xem mục 6A)

---

## 6A. Học mẫu line bằng nút D51 / D49

Đây là chế độ **kiểm tra nhận dạng mẫu**, chưa phải thuật toán bám line.

### Học mẫu

1. Đặt robot đứng yên trên mẫu cần học (ví dụ vạch xuất phát), đúng độ cao chạy.
2. Nhấn **D51** để học LINE TRƯỚC, hoặc **D49** để học LINE SAU. Mỗi lần nhấn chỉ học 1 lần (giữ nút không lặp lại; chống dội 40 ms).
3. Code dừng mọi động cơ / chế độ khác, rồi lấy mẫu liên tục **3000 ms** chỉ trên 8 kênh của thanh đó:
   ```text
   [LEARN FRONT] START 3000 ms (nut D51, kenh C8-C15) - dong co da dung, giu robot dung yen
   [LEARN FRONT] So mau = ... trong 3000 ms
   [LEARN FRONT] S1: tb=... lech chuan=... min=... max=... dung sai=...
   ...
   [LEARN FRONT] S8: ...
   [LEARN FRONT] VALID -> da luu mau moi (RAM)        hoặc   INVALID -> GIU mau hop le truoc do
   ```
4. Mẫu **VALID** khi: ≥ 100 lần đọc, mỗi mắt lệch chuẩn ≤ 12 ADC, MAX−MIN ≤ 60 ADC, trung bình trong 5…1018 (không hở dây / bão hoà). Mẫu INVALID **không ghi đè** mẫu tốt trước đó. Hai mẫu TRƯỚC / SAU lưu độc lập, **chỉ trong RAM** (mất khi reset).
5. Đang học mà nhấn nút còn lại → bỏ qua. Gõ `S` hoặc lệnh khác → huỷ học, giữ mẫu cũ.

### So khớp

- Mỗi 20 ms đọc thanh có mẫu hợp lệ. Mỗi mắt có **dung sai riêng**:
  `dung_sai = max(4 × lệch chuẩn, 15 % × trung bình, 15 ADC)`;
  sai số chuẩn hoá `e = |giá trị − trung bình| / dung_sai`.
- Một lần đọc khớp khi **mọi** mắt có `e ≤ 1`. Cần **5 lần liên tiếp** (~100 ms) để thành MATCH, 5 lần sai liên tiếp để mất MATCH.
- Khi có thay đổi, in:
  ```text
  ---- LINE PATTERN ----
  FRONT: MATCH (sai so chuan hoa lon nhat = 0.42)
  REAR: NO MATCH (chua co mau hop le)
  MOTOR: STOP
  STATE: DISARMED
  ```
- Theo dõi tạm dừng khi K/T hoặc L/R/B đang chạy.

### Chạy thử theo mẫu (chỉ khi ARM)

1. Mặc định sau reset: **DISARMED**, chưa có mẫu → động cơ luôn dừng.
2. Gõ `A` để **ARM** (cần ít nhất 1 mẫu hợp lệ, không FAULT). Nếu robot đang MATCH sẵn lúc ARM, sẽ **chưa chạy**: phải mất mẫu rồi MATCH lại, hoặc gõ `A` lần nữa.
3. Khi `MATCH TRƯỚC || MATCH SAU`: 2 bánh tiến cùng chiều, **PWM 80**, tối đa **2 s**.
4. Dừng khi: hết 2 s; mất MATCH (~100 ms xác nhận); gõ `S` / `N` / bất kỳ lệnh chế độ khác; nhấn nút học mẫu.
5. Sau mỗi lần chạy phải **mất MATCH rồi MATCH lại** (hoặc gõ `A`) mới chạy tiếp – không tự chạy liên tục.
6. Chuyển **FAULT** (dừng + khoá) khi: chân driver bị khoá bảo vệ; chân IN đọc lại sai; sau 0,6 s mà một bánh có < 150 xung tiến; một bánh < 100 xung trong cửa sổ 200 ms; > 20 chuyển trạng thái encoder lỗi. Gõ `N` để xoá FAULT.

Mọi thông số nằm trong `include/config.h` (nhóm "Hoc mau line").

---

## 7. Xử lý sự cố

| Hiện tượng | Nguyên nhân thường gặp |
|---|---|
| 16 giá trị line lặp theo chu kỳ 4 (C0=C4=C8=C12…) | Dây S2/S3 hở hoặc sai chân |
| Tất cả line ≈ 0 hoặc ≈ 1023, không đổi | SIG→A0 hở; VCC/GND của 4067; EN chưa nối GND |
| Cả 8 mắt một thanh không đổi | V+ / G của thanh đó |
| Trắng và đen gần nhau | Thanh quá cao; vật "đen" vẫn phản xạ hồng ngoại (dùng băng keo điện đen) |
| Khởi động báo `[BAO VE] ... ghi LOW nhung doc lai HIGH` | Chân bị kéo lên 5V (jumper ENA trên XY-160D, chập, hoặc chân Mega hỏng). Động cơ bên đó bị khoá đến khi sửa và reset |
| `L` làm encoder PHẢI đếm (và ngược lại) | Trái/phải bị đổi bên → sửa `LEFT_ON_CHANNEL_B` |
| Hai bánh quay ngược nhau khi `B` | Sửa `MOTOR_L_REVERSE` / `MOTOR_R_REVERSE` |
| Động cơ quay nhưng encoder 0 xung | Nguồn encoder, **GND encoder chưa chung GND Mega**, dây C1/C2 |
| Encoder chỉ có xung ở C1 hoặc C2 | Hở dây kênh còn lại |
| `K` báo `[LOI] Bang khong hop le` | Bánh kẹt, nguồn 12 V yếu |
| Nhấn D51/D49 không có `[LEARN ...] START` | Gõ `M`: nếu nút luôn `NHA (HIGH)` khi đang nhấn → dây nút hở / chưa nối GND |
| `[LEARN ...] INVALID` | Robot bị rung/di chuyển khi học, ánh sáng thay đổi, dây cảm biến lỏng |
| Không bao giờ MATCH | Độ cao / ánh sáng khác lúc học → học lại; gõ `M` xem mắt nào có sai số lớn |
| `STATE: FAULT` | Đọc dòng `[AUTO] FAULT: ...`, sửa nguyên nhân, gõ `N` |
| Upload báo `Access is denied` | Serial Monitor đang mở COM22 → đóng hết terminal Monitor |
| VS Code gạch đỏ `uint8_t`, `Serial`, hàm module… nhưng build SUCCESS | Lỗi IntelliSense → Ctrl+Shift+P → *PlatformIO: Rebuild IntelliSense Index* |

---

## 8. Ghi chú đã biết

- **D9 bị kéo lên HIGH khi ghi LOW** → ENA1 đã chuyển sang D8. Đã xác nhận D9 hỏng (xem dưới).
- **IN4 đã chuyển từ D13 sang A1** (16/11/2026). Khi còn ở D13 (trùng LED "L"), bootloader nháy LED làm bánh trái giật mỗi lần reset (encoder trái đếm ~400 xung). Sau khi chuyển sang A1: 3 lần reset liên tiếp, encoder trái đếm 0 ✅. Lệnh `G` / `6` in chân này là `D55` (= A1).
- **Kiểm tra 16/11/2026 khi rút dây ENA2:** D10, D11 đọc LOW/HIGH đúng (chân tốt); **D9 vẫn đọc HIGH khi ghi LOW dù không cắm gì → chân D9 của Mega đã hỏng** (nhiều khả năng do bị ép với 5V trước khi có cơ chế bảo vệ).
- **Dây ENA2 / XY-160D đang nối 5V:** D10, D11 chỉ bị kéo HIGH khi cắm dây ENA2. Phải tháo jumper ENA2→5V hoặc thay dây trước khi cắm ENA2 vào **D10**; nếu không, động cơ trái bị khoá bảo vệ.
- Dòng hướng dẫn của lệnh `K` trên Serial ghi "(1.8 s)" nhưng `K` thực tế chạy ~9 s.
- Bảng hiệu chuẩn `K` chỉ nằm trong RAM – mất sau mỗi lần reset.
