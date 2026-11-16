# Lỗi đã gặp – Robot SIC

Nhật ký các lỗi gặp phải khi lắp ráp và lập trình robot (Arduino Mega 2560, XY-160D, JGB37-520, CD74HC4067), kèm nguyên nhân, cách xử lý và trạng thái.
Mọi kết luận dưới đây đều dựa trên số liệu đo thật trên robot (Serial 115200, COM22). Cập nhật: 16/11/2026.

## Tóm tắt

| # | Lỗi | Nguyên nhân | Trạng thái |
|---|---|---|---|
| 1 | Upload báo `could not open port 'COM22': Access is denied` | Serial Monitor đang giữ COM22 | ✅ Đóng Monitor trước khi nạp |
| 2 | VS Code gạch đỏ `uint8_t`, `Serial`, `Arduino.h not found`… | IntelliSense chưa nạp đường dẫn PlatformIO | ✅ Không ảnh hưởng build |
| 3 | 16 giá trị line lặp theo chu kỳ 4 | Dây S2/S3 của CD74HC4067 không có tác dụng (sơ đồ cũ D7/D8) | ✅ Đi dây lại S0–S3 = D2–D5 |
| 4 | Thanh line trước/sau bị đổi | Thanh TRƯỚC thực tế nối C8–C15, thanh SAU nối C0–C7 | ✅ Đổi nhãn trong code |
| 5 | Encoder 0 xung dù đã cấp PWM | Động cơ không quay: chân ENA1 bị kéo lên 5V; nghi nhầm IN2 (D7/D11) | ✅ ENA1 chuyển sang D8 |
| 6 | Lệnh `L` làm bánh phải quay, encoder phải đếm (và ngược lại) | Động cơ trái nối kênh B, động cơ phải nối kênh A | ✅ `LEFT_ON_CHANNEL_B = true` |
| 7 | Chạy `B` hai bánh quay ngược nhau | Động cơ phải lắp đối xứng | ✅ `MOTOR_R_REVERSE = true` |
| 8 | Đi tới mà encoder trái đếm âm | Encoder lắp đối xứng | ✅ `ENC_LEFT_SIGN = -1` |
| 9 | Hai bánh lệch tốc độ ~13–17 % ở cùng PWM | Khác biệt cơ khí giữa 2 động cơ | ✅ Đồng bộ `K`/`T` (lệch còn 0,03–0,09 %) |
| 10 | Hiệu chuẩn `K` lần đầu cho bảng sai (PWM cao mà tốc độ thấp hơn) | Đo khi động cơ còn đang tăng/giảm tốc (~1 s mới ổn định) | ✅ Mỗi mức PWM chạy riêng 1,9 s, đo từ 1,0 s |
| 11 | Bánh trái giật mỗi lần reset / nạp code | IN4 nối D13 trùng LED, bootloader nháy LED | ✅ IN4 chuyển sang A1 |
| 12 | Định dùng D45 làm ENA2 | D44–D46 thuộc Timer5 đang lấy mẫu encoder → không có PWM | ✅ Code chặn lúc biên dịch |
| 13 | Nút học mẫu D52/D53 không có log | Dây nút thực tế ở D49/D51 | ✅ Đổi chân nút |
| 14 | Nhấn nút "trước" lại học thanh SAU | Hai nút cắm đảo | ✅ `BUTTON_FRONT = 51`, `BUTTON_REAR = 49` |
| 15 | **Chân D9 của Mega hỏng** | Bị ép với 5V nhiều lần trước khi có cơ chế bảo vệ | ⚠️ Không dùng D9 |
| 16 | **ENA2 bị kéo lên HIGH** (động cơ trái bị khoá) | Dây ENA2 / XY-160D đang nối 5V (jumper hoặc chạm dây) | ❌ **Chưa xử lý** |

---

## Chi tiết

### 1. COM22 bị chiếm
- **Triệu chứng:** `could not open port 'COM22': PermissionError(13, 'Access is denied.')` khi upload.
- **Nguyên nhân:** một terminal VS Code vẫn chạy `pio device monitor` (có khi bị ẩn trong danh sách terminal).
- **Xử lý:** Ctrl+C hoặc đóng terminal Monitor rồi upload lại. Mỗi lần mở Monitor, bo cũng tự reset (mẫu line học trong RAM sẽ mất).

### 2. Gạch đỏ IntelliSense
- **Triệu chứng:** VS Code báo `Unknown type name 'uint8_t'`, `'Arduino.h' file not found`… nhưng `pio run` vẫn SUCCESS.
- **Xử lý:** Ctrl+Shift+P → *PlatformIO: Rebuild IntelliSense Index* / *Developer: Reload Window*. Luôn tin kết quả `pio run`.

### 3. CD74HC4067 lặp chu kỳ 4
- **Triệu chứng:** C0=C4=C8=C12 (≈79), C1=C5=C9=C13… chỉ có 4 giá trị khác nhau.
- **Phân tích:** chỉ bit S0, S1 đổi kênh; S2/S3 không có tác dụng. Chương trình test xuất D7/D8 LOW/HIGH, đọc lại đúng → lỗi nằm ở dây.
- **Xử lý:** đi dây lại S0=D2, S1=D3, S2=D4, S3=D5. Sau đó 16 kênh độc lập.

### 4. Thanh line trước/sau bị đổi
- **Phát hiện:** bỏ giấy trắng ở thanh trước thì C8–C15 thay đổi, C0–C7 đứng yên.
- **Xử lý:** code in `LINE TRUOC = C8..C15`, `LINE SAU = C0..C7`. Thứ tự S1→S8 (trái → phải) đã kiểm tra bằng cách che từng mắt.

### 5. Encoder 0 xung, động cơ không quay
- **Triệu chứng:** 15 lần chạy L/R/B (PWM 80 → 255) đều 0 xung.
- **Nguyên nhân tìm được:** lệnh `G` cho thấy ENA1 (D9) **ghi LOW nhưng đọc lại HIGH** → bị kéo lên 5V từ bên ngoài. Ngoài ra sơ đồ cũ ghi IN2 = D11, thực tế IN2 = D7.
- **Xử lý:** ENA1 chuyển sang D8; thêm **khoá bảo vệ chân**: lúc khởi động, chân nào ghi LOW mà đọc HIGH sẽ bị chuyển INPUT và khoá động cơ bên đó (`[BAO VE] ...`).

### 6–8. Trái/phải bị đổi, chiều quay, dấu encoder
- `L` (kênh A) làm encoder PHẢI đếm → động cơ trái thực tế ở kênh B: `LEFT_ON_CHANNEL_B = true`.
- `B`: bánh phải quay ngược → `MOTOR_R_REVERSE = true`.
- Đi tới: encoder trái đếm âm → `ENC_LEFT_SIGN = -1`. Hiện: đi tới cả hai encoder đều dương.

### 9–10. Lệch tốc độ, hiệu chuẩn K
- Cùng PWM 80, 2 s: TRÁI 9510 xung, PHẢI 8222 (lệch 13,5 %).
- Lần `K` đầu (mỗi mức 0,36 s) cho bảng sai vì động cơ cần ~1 s mới ổn định tốc độ. Sửa: mỗi mức chạy riêng 1,9 s, đo 1,0–1,9 s.
- Chạy đồng bộ `T`: lệch tổng xung còn −3 và −8 xung trên ~9270 (0,03–0,09 %).

### 11. Bánh trái giật khi reset
- Encoder trái đếm ~400 xung ngay sau mỗi lần reset, dù chưa có lệnh.
- Nguyên nhân: IN4 = D13 trùng LED "L"; bootloader nháy LED ~1 s đầu.
- Sau khi chuyển IN4 sang A1: 3 lần reset liên tiếp, encoder trái = 0.

### 12. Không dùng D44–D46 cho ENA
- Timer5 chạy chế độ CTC 20 kHz để lấy mẫu encoder (D22/D24/D26/D28 không có ngắt ngoài), nên `analogWrite` trên D44–D46 không ra PWM.
- `config.h` có `static_assert` chặn lúc biên dịch.

### 13–14. Nút học mẫu
- Nút thực tế nối D49/D51 (không phải D52/D53), và nút "trước" cắm D51.
- Code hiện tại: `BUTTON_FRONT = 51`, `BUTTON_REAR = 49`. Đã thử thật: mỗi lần nhấn chỉ học 1 lần, 3001 ms, ~510 lần đọc, VALID, MATCH sai số 0,05–0,09.

### 15. Chân D9 hỏng
- **Kiểm tra:** rút hết dây khỏi D9, reset → D9 vẫn **ghi LOW mà đọc HIGH**. D10, D11 trong cùng điều kiện đọc LOW/HIGH đúng.
- **Kết luận:** chân D9 của Mega đã hỏng (nhiều khả năng do bị ép với 5V khi còn làm ENA1, trước khi có khoá bảo vệ).
- **Xử lý:** không dùng D9. `config.h` cấm dùng D9 cho nút.

### 16. ENA2 bị kéo lên HIGH – CHƯA XỬ LÝ
- **Triệu chứng:** `[BAO VE] ENA2 (...): ghi LOW nhung doc lai HIGH` khi cắm dây ENA2 vào D10, D11 hoặc D9 → động cơ trái bị khoá.
- **Phân tích:** D10 và D11 tốt khi không cắm gì, chỉ bị kéo HIGH khi cắm dây ENA2 → nguồn 5V nằm ở **dây ENA2 hoặc trên XY-160D** (thường là jumper ENA→5V).
- **Cần làm:** tháo jumper / mối nối 5V ở chân ENA2 (ENB) của XY-160D, hoặc thay dây; đo ENA2 so với GND khi chưa cắm vào Mega phải ≈ 0 V. Sau đó cắm ENA2 vào **D10** (code đang dùng D10) và reset: không được còn dòng `[BAO VE]`.

---

## Bài học / quy tắc an toàn

- **Luôn đọc lại chân** (lệnh `G`) khi động cơ không phản ứng – nhiều lỗi ở đây là dây, không phải code.
- **Không để chân Arduino xuất LOW chống lại 5V**: khoá bảo vệ lúc khởi động chỉ cho phép ~50 µs rồi chuyển chân sang INPUT.
- **Kê bánh khỏi mặt đất** khi nạp code / thử động cơ.
- **Không đặt lệnh Serial có chữ S** (S = dừng khẩn cấp tức thì): vì vậy dùng `A` / `N` thay cho "ARM" / "DISARM".
- Mẫu line và bảng hiệu chuẩn `K` chỉ lưu trong RAM – mất sau mỗi lần reset / mở Serial Monitor.
