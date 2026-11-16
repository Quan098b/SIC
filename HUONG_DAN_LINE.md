# Hướng dẫn cảm biến dò line – Robot SIC

Arduino Mega 2560 (ATmega2560) · PlatformIO · cổng COM22 · Serial 115200
2 thanh cảm biến line analog × 8 mắt = 16 mắt, đọc qua 1 mạch CD74HC4067.

Cập nhật: 16/11/2026. Các thông tin đánh dấu ✅ đã được kiểm tra trên phần cứng thật.

---

## 1. Sơ đồ chân CD74HC4067 ↔ Arduino Mega

| CD74HC4067 | Arduino Mega | Ghi chú |
|---|---|---|
| VCC | 5V | |
| GND | GND | Chung GND với Mega và 2 thanh cảm biến |
| EN  | GND | Luôn bật (EN tích cực mức thấp) |
| S0  | **D2** | Bit 0 chọn kênh ✅ |
| S1  | **D3** | Bit 1 chọn kênh ✅ |
| S2  | **D4** | Bit 2 chọn kênh ✅ |
| S3  | **D5** | Bit 3 chọn kênh ✅ |
| SIG | **A0** | Đọc analog 0–1023 ✅ |

Nguồn 2 thanh cảm biến: V+ → 5V, G → GND.

## 2. Sơ đồ mắt line ↔ kênh

> ⚠️ Thực tế **thanh TRƯỚC nối vào C8–C15**, **thanh SAU nối vào C0–C7**
> (ngược với sơ đồ dự kiến ban đầu). Code đã được chỉnh theo thực tế, không cần đổi dây.

Nhìn từ trên xuống, đầu robot hướng lên trên. S1 → S8 theo thứ tự trái → phải
như đã kiểm tra bằng cách che từng mắt.

```
                    ▲  ĐẦU ROBOT (phía trước)

   LINE TRƯỚC   [S1][S2][S3][S4][S5][S6][S7][S8]
   Kênh 4067    C8  C9  C10 C11 C12 C13 C14 C15

                  ┌───────────────────────────┐
                  │                           │
                  │         THÂN ROBOT        │
                  │                           │
                  └───────────────────────────┘

   LINE SAU     [S1][S2][S3][S4][S5][S6][S7][S8]
   Kênh 4067    C0  C1  C2  C3  C4  C5  C6  C7

        TRÁI ◄─────────────────────────────► PHẢI
```

| Mắt | LINE TRƯỚC | LINE SAU |
|---|---|---|
| S1 | C8  | C0 |
| S2 | C9  | C1 |
| S3 | C10 | C2 |
| S4 | C11 | C3 |
| S5 | C12 | C4 |
| S6 | C13 | C5 |
| S7 | C14 | C6 |
| S8 | C15 | C7 |

Mã kênh đưa ra S3 S2 S1 S0 = số nhị phân của kênh. Ví dụ C11 = `1011`
→ S3=HIGH, S2=LOW, S1=HIGH, S0=HIGH.

## 3. Các chân khác (giữ nguyên, chương trình line chưa dùng)

| Chức năng | Chân |
|---|---|
| Encoder trái C1 / C2 | D28 / D22 |
| Encoder phải C1 / C2 | D26 / D24 |
| Động cơ JGB37-520 + driver XY-160D | Chưa cấu hình trong code |

## 4. Số liệu đo thực tế (ADC 0–1023)

Logic đã xác định: **trắng → giá trị CAO**, **đen → giá trị THẤP**,
không có bề mặt bên dưới → thấp nhất.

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

Lưu ý:
- Đây là số đo khi thử trên bàn. **Chưa phải ngưỡng chạy thật**. Cần hiệu chuẩn lại
  trên đường đua thật, ở độ cao lắp thật, và đặt ngưỡng **riêng cho từng mắt**
  (các mắt chênh nhau khá nhiều).
- LINE TRƯỚC có độ tương phản trắng/đen thấp hơn LINE SAU (≈160–250 so với ≈340–425)
  → nên kiểm tra lại độ cao của thanh trước.

## 5. Chương trình kiểm tra (`src/main.cpp`)

- Quét 16 kênh liên tục. Mỗi kênh: chọn kênh → chờ 20 µs → bỏ lần đọc ADC đầu
  → lấy trung bình 4 lần đọc.
- In ra Serial 115200 mỗi 200 ms:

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

- Lệnh gõ trong Serial Monitor (gõ rồi nhấn Enter):
  - `d` – bật/tắt bảng MIN / MAX / DELTA từng mắt
  - `r` – xóa MIN / MAX, đo lại từ đầu
- Tùy chỉnh nhanh ở đầu file:

| Hằng số | Mặc định | Dùng khi |
|---|---|---|
| `REPORT_MS` | 200 | Đặt 3000 khi cần che từng mắt cho dễ đọc |
| `SHOW_FRONT` | true | false = ẩn LINE TRƯỚC |
| `SHOW_REAR` | true | false = ẩn LINE SAU |

## 6. Nạp và xem dữ liệu

1. **Đóng mọi Serial Monitor** trước khi nạp (nếu không sẽ báo
   `could not open port 'COM22': Access is denied`).
2. Nạp: nút **→ Upload** của PlatformIO, hoặc trong terminal:
   ```powershell
   cd <thư mục dự án SIC>
   pio run -t upload
   ```
3. Xem dữ liệu: nút **🔌 Serial Monitor**, hoặc `pio device monitor` (Ctrl+C để thoát).

## 7. Cách kiểm tra lại từng mắt

1. Đặt `REPORT_MS = 3000` (tùy chọn) và nạp.
2. Đặt thanh cảm biến trên giấy trắng, ghi lại giá trị.
3. Dùng mẩu băng keo đen che lần lượt S1 → S8. Mỗi lần che, chỉ mắt đó phải giảm rõ,
   các mắt khác giữ gần mức trắng.
4. Gõ `d` để xem cột DELTA: mắt có DELTA rất nhỏ sau khi đã qua cả trắng và đen là mắt
   không phản hồi.

## 8. Xử lý sự cố

| Hiện tượng | Nguyên nhân thường gặp |
|---|---|
| 16 giá trị lặp lại theo chu kỳ 4 (C0=C4=C8=C12…) | Dây S2/S3 hở hoặc sai chân |
| Lặp theo chu kỳ 2 hoặc 8 | Dây S0/S1 hoặc S3 hở hoặc sai chân |
| Tất cả ≈ 0 hoặc ≈ 1023, không đổi | SIG→A0 hở; VCC/GND của 4067; EN chưa nối GND |
| Cả 8 mắt một thanh không đổi | V+ / G của thanh đó |
| Giá trị trắng và đen gần nhau | Thanh đặt quá cao; vật "đen" vẫn phản xạ hồng ngoại (nên dùng băng keo điện đen) |
| Upload báo `Access is denied` | Serial Monitor đang mở COM22 → đóng hết terminal Monitor |
| VS Code gạch đỏ `uint8_t`, `Serial`… nhưng build SUCCESS | Lỗi IntelliSense, không phải lỗi biên dịch → Ctrl+Shift+P → *PlatformIO: Rebuild IntelliSense Index* |
