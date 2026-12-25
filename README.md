# ECU-FOTA: cập nhật firmware ECU ô tô qua BLE + UART

```
📱 nRF Connect ──┐
                 ├─BLE─► ESP32 "ECU-GW" ══UART + protocol tự làm══► Blue Pill (bootloader + app đèn xe)
💻 Bảng đồng hồ ─┘       (bộ trung tâm)                              (ECU)
```

Tài liệu đầy đủ, 51 trang: [docs/DO_AN_GTMT.pdf](docs/DO_AN_GTMT.pdf). Chỗ nào ghi `BLE_PRJ` là thư mục gốc của dự án này.

## 1. Thư mục

```
BLE_PRJ/
├─ common/                 Dùng chung 2 board: ring_buffer, crc, protocol
├─ stm32/
│  ├─ common/              Thanh ghi STM32F103, startup, clock 64MHz, UART1 ngắt, ecu_link
│  ├─ bootloader/          Bootloader 0x08000000 (16KB): nhận firmware, giữ bản dự phòng, tự quay về bản cũ
│  └─ app/                 App ECU 0x08004000: main.c + adas.c (tự phanh, tự né) + blackbox.c (hộp đen), build ra v1, v2, v3, v4-treo
├─ esp32_gateway/          Sketch Arduino cho ESP32 (BLE + console + gửi firmware)
│  ├─ fw_images.h          TỰ SINH: firmware v1, v2, v3, v4-treo dạng mảng C
│  └─ src/common/          TỰ SINH: bản chép của common/
├─ dashboard/              Bảng đồng hồ trên laptop (1 file HTML, Web Bluetooth)
│  ├─ index.html
│  └─ MO_DASHBOARD.bat     Bấm đúp để mở
├─ tools/build_all.py      Build tất cả bằng 1 lệnh
├─ tests/                  Test trên máy tính: test_common.c (protocol, CRC, ring buffer), test_adas.c (tự phanh, tự né), test_blackbox.c (hộp đen)
├─ docs/                   Tài liệu đầy đủ của đồ án (PDF)
└─ build/                  Kết quả build. Để sẵn full_v1.hex, nạp được ngay không cần build
```

Blue Pill viết thẳng thanh ghi, **không dùng HAL/CubeIDE**, build bằng Python + arm-none-eabi-gcc.

## 2. Các phiên bản firmware ECU

| | v1 "cơ bản" | v2 "an toàn" | v3 "trợ lái" | v4-treo |
|---|---|---|---|---|
| Đèn pha | Bật/tắt bằng lệnh | **Tự động** khi trời tối (mặc định) | như v2 | Bản **lỗi cố tình**: treo ngay khi khởi động, để demo ECU tự quay về bản cũ |
| Xi nhan | Sáng đứng | Nháy 1 Hz | như v2 | |
| Đèn phanh | Sáng khi giảm tốc | như v1 | như v1 | |
| An toàn | | **Phanh gấp** → tự bật đèn khẩn cấp + còi 3 tiếng; **quá 100 km/h** → còi | như v2 | |
| Trợ lái | | | **Cruise control** giữ tốc độ; **ADAS**: cảnh báo, tự phanh, tự né; **báo va chạm**; **hộp đen** nhớ 5 giây cuối | |

- **Đèn phanh** (đỏ, PB15): tốc độ giảm từ 4 km/h trong 0,4 giây → sáng; thôi giảm 0,6 giây → tắt; dừng hẳn thì giữ sáng.
- **Phanh gấp** (từ v2): trong 1 giây tốc độ tụt từ 40 km/h trở lên → đèn khẩn cấp tự bật, 2 xi nhan và đèn phanh chớp nhanh 4 Hz. Tăng tốc lại 10 km/h, hoặc tài xế bật/tắt xi nhan → hết.
- **Quá tốc độ** (từ v2): vượt 100 km/h → còi 2 tiếng, sau đó cứ 3 giây 1 tiếng; xuống dưới 95 km/h thì thôi.
- **Cruise control** (v3, lệnh `CRUISE`): ECU giữ tốc độ đặt (20–120 km/h) dù nhả biến trở; vặn biến trở vượt tốc độ đặt thì xe chạy theo biến trở (như đạp ga vượt). Tốc độ đổi dần 1 km/h mỗi 50 ms (20 km/h mỗi giây), nên tắt cruise thì xe giảm tốc êm, không bị tính là phanh gấp.
- **Báo va chạm** (v3, lệnh `VACHAM`, trò **Lái thử** tự gửi khi xe đụng vật cản): ECU bật khẩn cấp 4 giây, còi 5 tiếng, tắt cruise. Bật/tắt xi nhan thì hết sớm.
- **Hộp đen** (v3, lệnh `HOPDEN`): ECU luôn nhớ 5 giây gần nhất, có sự cố thì giữ lại đoạn đó để xem lại (chi tiết ở dưới).
- ECU v1, v2 nhận gói mới (`CRUISE`, `ALERT`, `RADAR`, `BLACKBOX`) thì trả NACK "không biết loại gói", ESP32 báo "NAP 3 de co".
- Mọi bản đều nạp watchdog đều đặn và tự xác nhận sau 3 giây chạy ổn (mục 12).

### ADAS của v3: khi nào phanh, khi nào né

Trò **Lái thử** trên bảng đồng hồ đóng vai radar + camera: 10 lần mỗi giây báo cho ECU biết **vật cản cách bao nhiêu mét** và **làn bên có trống không**. ECU tính 2 quãng đường rồi chọn cái ngắn hơn:

| Tốc độ | Cần để phanh dừng = v² / 216 | Cần để né = v / 3,6 | ECU chọn |
|---|---|---|---|
| 30 km/h | 4 m | 8 m | Phanh |
| 60 km/h | 17 m | 17 m | Bằng nhau: phanh |
| 90 km/h | 38 m | 25 m | Né |
| 120 km/h | 67 m | 33 m | Né |

- Phanh giảm 30 km/h mỗi giây nên quãng đường tăng theo bình phương tốc độ. Né thì sang làn mất 1 giây, xe đi bao nhiêu mét trong 1 giây đó là bấy nhiêu. Hai cái bằng nhau đúng ở 60 km/h.
- Làn bên bị chắn, hoặc có người băng qua: chạy nhanh mấy cũng phanh, ECU tự bắt đầu phanh sớm hơn.
- Luôn chừa thêm 3 m + quãng đường đi trong 0,3 giây.
- Trước khi can thiệp 1 giây: **cảnh báo** (còi 2 tiếng). **Phanh**: còi 4 tiếng, đèn khẩn cấp chớp 4 Hz, giữ phanh tới khi vật cản đi khỏi. **Né**: còi 2 tiếng, xi nhan bên né chớp nhanh.
- Tài xế đang đánh lái thì ECU nhường tài xế. 1 giây không có tin từ radar thì ADAS tự tắt.
- Phần quyết định nằm gọn trong hàm `decide()` của `stm32/app/adas.c`, khoảng 15 dòng.

Đo với ECU thật (máy tính giả làm con đường, gửi radar qua USB; từ lúc gửi tới lúc nhận trả lời khoảng 9 ms):

| Cảnh | ECU làm | Kết quả |
|---|---|---|
| 30 km/h | Phanh khi còn 10 m | Dừng cách vật cản 5,2 m |
| 50 km/h | Phanh khi còn 19 m | Dừng cách 6,4 m |
| 90 km/h, làn bên trống | Né khi còn 35 m | Sang làn xong khi còn 12 m |
| 90 km/h, chắn cả 2 làn | Phanh khi còn 49 m | Dừng cách 9,7 m |
| 120 km/h, chắn cả 2 làn | Phanh khi còn 78 m | Dừng cách 9,3 m |

### Hộp đen của v3

Giống hộp đen trên ô tô thật (tên tiếng Anh: EDR, Event Data Recorder): lúc nào cũng ghi, khi có chuyện thì còn lại đoạn ngay trước đó để biết xe đã làm gì.

- Mỗi 0,1 giây ECU ghi 1 dòng 2 byte: **tốc độ**, và **trạng thái** (ADAS đang làm gì, đèn phanh có sáng không, cruise có bật không).
- Có 50 dòng, tức 5 giây. Đầy thì dòng mới **đè lên dòng cũ nhất**, nên trong hộp luôn là 5 giây gần nhất.
- Khi **va chạm**, **tự phanh tới lúc dừng hẳn**, hoặc **tự né xong**: ECU chụp lại cả 50 dòng sang một chỗ khác rồi báo cho ESP32. Hộp đen vẫn ghi tiếp, bản chụp giữ tới lần sự cố sau.
- Gửi `HOPDEN` thì ECU trả bản chụp đó (3 + 50 × 2 = 103 byte, vừa 1 gói). Chưa có sự cố nào thì trả 5 giây vừa rồi.

Đây là circular buffer thứ hai của đồ án, và nó xử lý lúc đầy **ngược** với cái thứ nhất:

| | Bộ đệm UART (`common/ring_buffer.c`) | Hộp đen (`stm32/app/blackbox.c`) |
|---|---|---|
| Chứa gì | Byte vừa nhận, chờ xử lý | 5 giây chạy xe gần nhất |
| Ai ghi, ai đọc | Ngắt ghi, vòng lặp chính đọc | Vòng lặp chính vừa ghi vừa đọc |
| Đầy thì | Bỏ byte **mới**: byte cũ thuộc gói đang đọc dở, đè lên là hỏng gói | Đè dòng **cũ nhất**: chỉ cần biết chuyện vừa xảy ra |

Ghi trên ECU thật, đang giữ 50 km/h thì có rào chắn (mỗi 0,1 giây giảm đúng 3 km/h):

| 4 giây trước | 3 giây trước | 2 giây trước | 1 giây trước | Dừng hẳn |
|---|---|---|---|---|
| 50 | 50 | 50, đang cảnh báo | 29, đang tự phanh | 0 |

Giới hạn: hộp đen nằm trong RAM nên mất điện hoặc cập nhật firmware là mất. Hộp đen của xe thật ghi vào bộ nhớ không mất khi tắt nguồn.

## 3. Cài đặt (1 lần)

| Phần mềm | Dùng để | Ghi chú |
|---|---|---|
| Python 3 | Chạy `build_all.py`, mở bảng đồng hồ | Lúc cài chọn "Add python.exe to PATH" |
| arm-none-eabi-gcc | Build Blue Pill | Có sẵn trong STM32CubeIDE hoặc Simplicity Studio, script tự tìm |
| Arduino IDE 2 + core **esp32** | Nạp ESP32 | Đã thử với core esp32 3.3.12 |
| STM32CubeProgrammer **hoặc** OpenOCD | Nạp Blue Pill qua ST-Link | OpenOCD có sẵn trong core esp32 (mục 6) |
| **nRF Connect** (điện thoại) | Gửi lệnh BLE | Android/iOS |
| Chrome hoặc Edge | Bảng đồng hồ | Firefox không có Web Bluetooth |

## 4. Build

Mở terminal ở thư mục `BLE_PRJ`:

```powershell
python tools/build_all.py
```

Kết quả: `build/full_v1.hex` (bootloader + app v1), `build/app_v1.bin` … `app_v3.bin`, `build/app_v4_treo.bin`, và tự cập nhật `esp32_gateway/fw_images.h`.

> **Sửa code Blue Pill xong phải chạy lại lệnh này VÀ nạp lại ESP32**, vì ESP32 chứa bản firmware để gửi đi.

Test phần chung trên máy tính (không cần board):

```powershell
gcc -Icommon tests/test_common.c common/ring_buffer.c common/crc.c common/protocol.c -o test_common.exe; .\test_common.exe
```

Test tự phanh, tự né ở mọi tốc độ 5–120 km/h, cả khi radar tới chậm như qua Bluetooth:

```powershell
gcc -Icommon -Istm32/app tests/test_adas.c stm32/app/adas.c -o test_adas.exe; .\test_adas.exe
```

Test hộp đen (ghi vòng, đầy thì đè dòng cũ nhất, chụp đúng lúc tự phanh / tự né xong):

```powershell
gcc -Icommon -Istm32/app tests/test_blackbox.c stm32/app/blackbox.c stm32/app/adas.c common/ring_buffer.c -o test_blackbox.exe; .\test_blackbox.exe
```

## 5. Nối dây

| Linh kiện | Chân linh kiện | Nối vào |
|---|---|---|
| ESP32 | GPIO17 (TX2) | Blue Pill **PA10** |
| ESP32 | GPIO16 (RX2) | Blue Pill **PA9** |
| ESP32 | GND | Blue Pill **GND** (bắt buộc) |
| Module đèn giao thông | GND | GND |
| | Y (vàng) = xi nhan **trái** | **PB13** |
| | G (xanh lá) = xi nhan **phải** | **PB14** |
| | R (đỏ) = đèn **phanh**, chớp khi đang nạp firmware | **PB15** |
| LED xanh dương 5mm (đèn pha) | Chân dài (không cần trở) | **PB12** |
| | Chân ngắn | GND |
| Biến trở 20k (bàn đạp ga) | 2 chân ngoài | 3.3V và GND |
| | Chân giữa | **PA0** |
| Module quang trở 4 chân | VCC | **3.3V** (không cắm 5V) |
| | GND | GND |
| | AO | **PA1** (chân DO bỏ trống) |
| Còi chủ động 3V | Chân + (dài) | 3.3V |
| | Chân − | Chân **C** của S8050 |
| S8050 | E | GND |
| | B | Trở **1k** → **PB0** |
| MPU6050 / GY-521 (tùy chọn, để lái thử) | VCC | ESP32 **3V3** |
| | GND | ESP32 GND |
| | SCL | ESP32 **GPIO22** (D22) |
| | SDA | ESP32 **GPIO21** (D21) |

- Module đèn giao thông có sẵn trở, cắm thẳng vào chân Blue Pill. Chạy 3.3V nên sáng hơi yếu hơn 5V, vẫn đủ thấy.
- S8050 nhìn mặt phẳng có chữ, chân hướng xuống: thường là **E – B – C** từ trái sang. Tra lại theo mã in trên con của bạn.
- LED trắng/xanh dương cần ~3V nên cắm thẳng vào PB12, **không qua trở** (qua 470Ω gần như không sáng). LED đỏ/xanh lá rời thì phải có trở.
- Chỉ có 1 LED cho xi nhan thì đổi `ONE_TURN_LED` thành `1` trong `stm32/app/main.c`: trái hay phải đều nháy ở PB13.
- MPU6050 cắm vào **ESP32**, không phải Blue Pill (ECU chỉ lo đèn, còi, tốc độ). Chân XDA, XCL, AD0, INT bỏ trống. Cắm lúc nào cũng được: ESP32 2 giây dò lại 1 lần, thấy thì in `[MPU] Da thay MPU6050`. Không có MPU6050 thì lái bằng phím ← →.

## 6. Nạp Blue Pill (1 lần, qua ST-Link)

> Bootloader có quay về bản cũ dùng bố cục flash mới (mục 16). Board nào còn bootloader cũ thì **nạp lại `full_v1.hex` bằng ST-Link (xóa sạch chip)**, rồi nạp lại ESP32.

1. Nối ST-Link: `SWDIO → IO`, `SWCLK → CLK`, `GND → GND`. Chân 3.3V để trống nếu Blue Pill đã cắm USB.
2. Jumper **BOOT0 = 0**.
3. Mở STM32CubeProgrammer → chọn **ST-LINK** → **Connect**.
4. Tab **Erasing & Programming**: chọn file `build/full_v1.hex`, tick **Full chip erase** và **Verify**, bấm **Start Programming**.
5. Bấm nút RESET trên Blue Pill.

Dòng lệnh CubeProgrammer:

```powershell
STM32_Programmer_CLI -c port=SWD -e all -d build\full_v1.hex -v -rst
```

Hoặc OpenOCD có sẵn trong core esp32. Mở PowerShell ở thư mục `BLE_PRJ`:

```powershell
$hex = (Resolve-Path build\full_v1.hex).Path.Replace('\','/'); cd "$env:LOCALAPPDATA\Arduino15\packages\esp32\tools\openocd-esp32\*\share\openocd\scripts"; ..\..\..\bin\openocd.exe -s . -f interface/stlink.cfg -c "transport select swd" -c "set CPUTAPID 0" -f target/stm32f1x.cfg -c "adapter speed 950" -c init -c "reset halt" -c "stm32f1x mass_erase 0" -c "program {$hex} verify" -c "reset run" -c shutdown
```

**Kiểm tra bằng mắt:**

| Đèn | Nghĩa |
|---|---|
| PC13 nháy chậm (0,5 giây) | App đang chạy |
| PC13 nháy nhanh (0,1 giây) | Đang ở bootloader, chờ firmware |
| Đèn đỏ PB15 chớp liên tục | Bootloader đang ghi flash |
| Đèn đỏ PB15 **nháy 3 lần** rồi app chạy | Bootloader vừa **quay về bản cũ** vì bản mới lỗi |

Bật lên còi kêu "bíp" 1 tiếng là app đã khởi động.

**Không connect được (chip nhái CS32/GD32/APM32):** trong CubeProgrammer đổi *Mode* thành **Under reset**, giữ nút RESET trên Blue Pill, bấm Connect rồi thả nút. OpenOCD thì `set CPUTAPID 0` ở lệnh trên đã cho qua chip nhái.

## 7. Nạp ESP32

1. Arduino IDE → **File > Open** → `esp32_gateway/esp32_gateway.ino`.
2. **Tools > Board > esp32 > ESP32 Dev Module**, chọn đúng cổng COM.
3. **Upload**. Nếu kẹt ở `Connecting....`, giữ nút **BOOT** trên ESP32 tới khi bắt đầu nạp.
4. Mở **Serial Monitor**, 115200, chọn **Newline**. Phải thấy:

```
=== ECU-GW: bo trung tam ESP32 ===
[BLE] Dang quang ba ten "ECU-GW". Mo nRF Connect de ket noi.
```

Lần đầu mở cổng ngay sau khi nạp đôi khi ra một tràng ký tự `?` và vài dòng lặp: dữ liệu cũ kẹt trong chip USB, bỏ qua.

## 8. Thử không cần điện thoại

Gõ lệnh ngay trong Serial Monitor: `PHIENBAN` → phải ra `ECU dang chay v1`.

Không ra thì xem mục 15.

## 9. Dùng điện thoại (nRF Connect)

1. Tab **Scanner** → tìm **ECU-GW** → **Connect**.
2. Mở **Nordic UART Service**.
3. Characteristic **TX** (`6e400003...`): bấm nút **mũi tên xuống có gạch** (ngoài cùng bên phải) để bật notify, rồi bấm nút **"99"** để hiện chữ thay vì mã hex.
4. Characteristic **RX** (`6e400002...`): bấm **mũi tên lên** → chọn kiểu **UTF-8 / Text** → gõ lệnh, ví dụ `PHA BAT` → Write.
5. Câu trả lời đọc ở ô TX, hoặc đọc cả lịch sử ở tab **Log** (biểu tượng tờ giấy).

ESP32 cắt câu trả lời theo MTU mà điện thoại xin (iPhone tự xin 185), nên mỗi câu đi trọn trong một gói. Nếu chỉ thấy từng đoạn 20 ký tự, vào menu ⋮ → **Request MTU** → 185.

Mẹo: nRF Connect cho lưu lệnh hay dùng thành nút bấm (macro), demo nhanh hơn.

## 10. Bảng đồng hồ trên laptop

Bấm đúp `dashboard/MO_DASHBOARD.bat`: bật web server nhỏ trên máy rồi mở Chrome (không có thì Edge) ở `http://localhost:8765`. Web Bluetooth / Web Serial chỉ chạy trên trang an toàn (https hoặc localhost) nên cần bước này. Có 3 cách nối:

**A. Điện thoại điều khiển, laptop làm màn hình (nên dùng khi demo)**
1. Cắm USB của ESP32 vào laptop, đóng Serial Monitor, bấm **USB** và chọn cổng COM.
2. **Sau đó** điện thoại mở nRF Connect, kết nối **ECU-GW**, gửi lệnh như mục 9.
3. Màn hình laptop đổi theo: hiện chip **📱 Điện thoại**, mỗi lệnh từ điện thoại hiện thành thông báo tím (vd "📱 Điện thoại: Bật đèn pha"), đèn trên xe và đồng hồ đổi theo, `NAP` thì hiện sơ đồ bộ nhớ (ô A, ô B).

ESP32 in lệnh từ điện thoại ra USB (`[BLE] Lenh: PHA BAT`), trang web đọc dòng đó. Không cần sửa firmware.

**B. Chỉ dùng laptop qua Bluetooth**
1. **Ngắt nRF Connect trên điện thoại trước**: ESP32 chỉ nhận 1 kết nối BLE.
2. Bấm **Kết nối Bluetooth** → chọn **ECU-GW**. Trang gửi `DASH 1`, ESP32 hỏi ECU 4 lần mỗi giây và đẩy về 1 dòng JSON.

**C. Mô phỏng**: chạy không cần phần cứng (thanh trượt tốc độ, nút che quang trở), bắt đầu từ v1 đúng như kịch bản demo. Dùng để tập thuyết trình, hoặc dự phòng khi board hỏng. Có đủ v1–v4, kể cả tự phanh, tự né; còi giả kêu trên loa laptop.

Trang hiện: đồng hồ tốc độ 0–120 km/h (vạch đỏ trên 100), đèn báo xi nhan / pha (chữ **A** = tự động) / khẩn cấp / phanh, cảnh đường nhìn từ sau xe (ngày đêm theo quang trở, đèn pha chiếu đường, đèn phanh, xi nhan), thanh quang trở với ngưỡng, số gói gửi / gửi lại / NACK / timeout / mất, sơ đồ bộ nhớ khi nạp, đồ thị hộp đen, nhật ký. Các nút bấm thay cho gõ lệnh, kể cả 3 nút **thử cập nhật lỗi**.

**Sơ đồ bộ nhớ khi nạp**: bấm `NAP` thì giữa màn hình hiện 2 ô, đúng 2 vùng flash của Blue Pill: **ô A** (`0x08004000`) là bản xe đang chạy, **ô B** (`0x08009C00`) là bản dự phòng.
- Nạp tốt: *1. Cất v2 sang ô B* → *2. Ghi v3 vào ô A* (chạy theo %) → *3. Chạy thử v3* → *4. v3 chạy ổn, giữ lại*.
- Nạp hỏng: ô A chuyển đỏ (hỏng, bị treo, dở dang) → *Chép v3 từ ô B về ô A* → *Xe chạy lại v3*.
- Ô B đã giữ sẵn đúng bản đang chạy thì bootloader khỏi chép, màn hình ghi rõ như vậy.
- Mỗi bước lấy từ tin ESP32 gửi lên, nhưng hiện ít nhất khoảng 1 giây cho kịp nhìn (thật ra chép 1 ô chưa tới nửa giây), nên hình đi sau ECU khoảng 1 đến 4 giây (đo trên mạch thật; lâu nhất là `NAP 4`).

**Hộp đen** (nút **Đọc hộp đen**, cần ECU v3): vẽ tốc độ 5 giây cuối, bên dưới là 2 dải cho biết lúc nào ADAS cảnh báo / tự phanh / tự né và lúc nào đèn phanh sáng. Rê chuột để xem từng dòng 0,1 giây. Điện thoại gửi `HOPDEN` thì màn hình cũng hiện. Phím **Esc** để đóng.

**Khung "Gói tin trên dây UART"** (cuối trang): mỗi gói ESP32 và ECU gửi cho nhau hiện thành 1 dòng, tô màu từng phần `A5 | LEN | SEQ | TYPE | dữ liệu | CRC16`, kèm nghĩa tiếng Việt và kết quả (ACK / NACK / gửi lại / hết giờ). Bấm vào 1 dòng để xem giải thích từng byte; trang tự tính lại CRC16 để chỉ ra gói lành hay hỏng. Bật **Làm hỏng 20% gói** (`LOI 20`) thì gói bị lật 1 bit có byte tô đỏ, ngay sau là NACK và gói gửi lại. Gói hỏi trạng thái (4 lần mỗi giây) và gói radar của trò Lái thử (10 lần mỗi giây) được ẩn cho đỡ rối; gói firmware dài chỉ hiện 14 byte đầu và 2 byte CRC. Nút **Tạm dừng** giữ yên danh sách để giải thích. Chế độ mô phỏng cũng sinh gói y như thật.

**Cruise control** (hàng nút trong khung Điều khiển, cần ECU v3): nhập tốc độ → **Giữ**, **−5** / **+5**, **Tắt**. Đang giữ thì đồng hồ có chip xanh **CRUISE 80 km/h** và vạch xanh ở số 80.

**Lái thử**: bấm **Bắt đầu lái thử**. Tốc độ lấy từ ECU (biến trở hoặc cruise). Nghiêng MPU6050 để đánh lái (nghiêng 30° = đánh hết lái), không có MPU6050 thì bấm ← →. **Space** = phanh (tắt cruise).
- **Thả tay lái** = đặt MPU6050 nằm xuống bàn: xe đi thẳng, ECU được quyền tự phanh, tự né.
- **Thả vật cản** (hàng nút, hoặc phím số): **1** chắn 1 làn, **2** chắn cả 2 làn, **3** người qua đường. Để **Ngẫu nhiên** thì vật cản tự hiện ra liên tục.
- ECU **v1, v2** chưa có ADAS: không tự né thì đâm, màn hình rung, chữ **VA CHẠM!**, trang gửi `VACHAM` và ECU trả lời "chưa có, nạp v3".
- ECU **v3**: đi chậm **tự phanh**, đi nhanh **tự né** sang làn trống. Ô **ADAS** góc phải hiện 2 quãng đường ECU đang so sánh, cái được chọn có dấu ✓. Vùng quét trước xe: xanh lá = trống, vàng = cảnh báo, đỏ = phanh, xanh dương = né.
- Tự lái đâm vào vật cản khi đang v3 → gói `ALERT` → ECU bật khẩn cấp + còi, tắt cruise, hộp đen giữ 5 giây trước lúc đâm.
- Lái bằng MPU6050 lần đầu phải cân bằng: cầm MPU6050 ở tư thế đi thẳng, bấm **Cân bằng**, rồi **nghiêng sang trái** quá 20° và giữ khoảng 1 giây. Trang tự biết trục nào, chiều nào là lái, nên cắm module nằm, đứng hay lật ngược đều được. Trang nhớ lại; lần sau chỉ cần cầm thẳng rồi bấm **Bắt đầu lái thử** (tư thế lúc bấm là đi thẳng).
- **Kiểm tra dây**: gửi lệnh `I2C`, kết quả hiện ở Nhật ký.
- ESP32 chỉ gửi gia tốc 3 trục khi bảng đồng hồ đang mở: `{"g":[ax,ay,az]}`, đơn vị 0,01 g, 20 lần mỗi giây qua USB (qua Bluetooth 10 lần). Trang web tự tính góc lái.

## 11. Lệnh

| Lệnh | Việc làm |
|---|---|
| `PHA BAT` / `PHA TAT` | Đèn pha luôn bật / luôn tắt (kể cả khi trời tối) |
| `PHA TUDONG` | Đèn pha tự bật khi trời tối (**từ v2**, và là chế độ mặc định khi v2, v3 khởi động) |
| `XINHAN TRAI` / `XINHAN PHAI` / `XINHAN KHANCAP` / `XINHAN TAT` | Xi nhan trái = vàng, phải = xanh lá, khẩn cấp = cả hai (v1 sáng đứng, từ v2 nháy) |
| `TRANGTHAI` | Phiên bản, tốc độ, trời tối, chế độ đèn pha, xi nhan, đang phanh / khẩn cấp / quá tốc độ, ánh sáng / ngưỡng |
| `PHIENBAN` | Phiên bản đang chạy (0 = đang ở bootloader) |
| `NAP 1` / `NAP 2` / `NAP 3` | Cập nhật lên v1 / v2 / v3 (hoặc quay lại bản thấp hơn). Bản mới phải chạy ổn 3 giây mới được giữ |
| `NAP LOI` | Gửi v3 bị sửa 1 byte → bootloader thấy CRC32 sai, **tự quay về bản cũ** |
| `NAP TREO` (hoặc `NAP 4`) | Gửi v4 có lỗi treo → watchdog reset → **tự quay về bản cũ** |
| `NAP NGAT` | Ngừng gửi ở giữa chừng (giả mất kết nối) → 6 giây sau **tự quay về bản cũ** |
| `LOI 20` / `LOI 0` | Cố tình làm hỏng 20% gói gửi đi / tắt |
| `THONGKE` | Số gói gửi, gửi lại, NACK, timeout, mất |
| `I2C` | Kiểm tra dây MPU6050: có thì báo địa chỉ, không có thì chỉ ra dây nào hở hoặc cắm ngược |
| `NGUONG 2400` | Đặt ngưỡng trời tối (400–4000), xem mục 14 |
| `CRUISE 80` / `CRUISE +` / `CRUISE -` / `CRUISE TAT` | Cruise control (**từ v3**): giữ 80 km/h (20–120) / thêm 5 / bớt 5 / tắt (xe giảm tốc dần) |
| `VACHAM` | Báo va chạm (**từ v3**): khẩn cấp 4 giây + còi 5 tiếng, tắt cruise. Trò Lái thử tự gửi |
| `HOPDEN` | Đọc hộp đen (**từ v3**): điện thoại nhận tốc độ từng giây, vd `HOP DEN (tu phanh), km/h tung giay: 4s 50 \| 3s 50 \| 2s 50 \| 1s 29 \| 0s 0`; trang web nhận cả 50 dòng `{"bb":"..."}` để vẽ đồ thị |
| `RADAR 35 1` | Trò Lái thử tự gửi 10 lần mỗi giây (**từ v3**): vật cản cách 35 m (255 = đường trống), số sau là cộng của 1 = làn trái trống, 2 = làn phải trống, 4 = tài xế đang đánh lái. ECU trả về `{"r":[chế độ, km/h, mét cần để phanh, mét cần để né]}`, chế độ: 0 không can thiệp, 1 cảnh báo, 2 phanh, 3 né trái, 4 né phải |
| `DASH 1` / `DASH 0` | Bật / tắt luồng dữ liệu cho bảng đồng hồ (trang web tự gửi) |

## 12. Tự quay về bản cũ (rollback)

Bản mới tải về bị hỏng, nạp dở dang, hay chạy lên bị treo: ECU **tự chép bản cũ về và chạy tiếp**, không cần ST-Link.

Flash chia 2 vùng: **A** = app đang chạy, **B** = bản dự phòng (bản cũ đã chạy tốt). App luôn chạy ở vùng A.

1. `FW_START`: bootloader chép app đang chạy sang vùng B (nếu B chưa giống), rồi mới ghi đè vùng A.
2. `FW_END`: CRC32 cả image đúng → ghi metadata, đánh dấu **CHẠY THỬ** (thanh ghi backup `BKP_DR3`), khởi động lại.
3. Bootloader bật **watchdog** (IWDG, khoảng 1 giây) rồi nhảy sang app. Watchdog đã bật thì chỉ reset mới tắt được.
4. App phải nạp lại watchdog mỗi vòng lặp. Chạy ổn **3 giây** → tự xóa dấu CHẠY THỬ, báo `EV_APP_CONFIRMED` → điện thoại nhận `Phien ban: 2 -> 3 OK (chay on 3 giay, da xac nhan)`.
5. Treo → không ai nạp watchdog → reset → bootloader thấy dấu CHẠY THỬ vẫn còn → chép B về A → đèn đỏ nháy 3 lần → chạy bản cũ → bản cũ báo `EV_ROLLBACK` → điện thoại nhận `ECU TU QUAY VE BAN CU v3: ban moi v4 bi treo (watchdog reset)`.

| Tình huống | Ai phát hiện | Đo trên board |
|---|---|---|
| File tải về hỏng (`NAP LOI`) | Bootloader: CRC32 sai ở `FW_END` | Quay về bản cũ sau ~1 giây |
| Bản mới bị treo (`NAP TREO`) | Watchdog reset, bootloader thấy bản mới chưa tự xác nhận | Quay về sau ~2 giây |
| Mất kết nối giữa chừng (`NAP NGAT`, rút dây) | Bootloader: 6 giây không có gói nào | Quay về sau ~7 giây |
| Mất điện giữa lúc nạp | Bootloader lúc bật lại: vùng A hỏng, vùng B tốt | Tự chép B về A (thử bằng ST-Link: dừng chip khi ghi được khoảng 40% rồi cho chạy lại; chưa rút dây thật) |
| Vào bootloader mà không ai nạp | Bootloader: 15 giây không có gói nạp | Tự chạy lại app |

**Nạp khi đường truyền xấu** (`LOI 20`), đo trên board: 20/20 lần nạp đúng, mỗi lần 4–5 giây (gồm 3 giây chạy thử). Tổng 769 gói gửi đi có 149 lần gửi lại, không mất gói nào.

**Giới hạn** (nói khi bị hỏi):
- Dấu CHẠY THỬ nằm trong thanh ghi backup, mất khi rút điện hẳn. ECU thật lưu trong flash hoặc EEPROM.
- CRC32 chỉ bắt file hỏng, không chống file giả: muốn chống thì phải ký số firmware.
- Mỗi vùng còn 23KB (bản lớn nhất là v3, khoảng 4,8KB).

## 13. Kịch bản demo (5 cảnh, khoảng 5 phút)

**Chuẩn bị:** `NAP 1`, `LOI 0`, biến trở về 0. Laptop cắm USB ESP32, mở bảng đồng hồ, bấm **USB** (mục 10A). Điện thoại nRF Connect kết nối ECU-GW. Lệnh gửi từ điện thoại hay bấm nút trên bảng đồng hồ đều được.

| Cảnh | Làm | Thấy | Nói |
|---|---|---|---|
| **1. Xe mới, bản v1** | `PHA BAT`, `XINHAN TRAI`. Vặn biến trở lên khoảng 40, gửi `NAP 2` | Đèn pha sáng, xi nhan sáng **đứng**. ECU **từ chối** cập nhật vì xe đang chạy, còi kêu | "Đang chạy mà cập nhật thì đèn tắt giữa đường, nên ECU chặn" |
| **2. Nạp v2 khi đường truyền xấu** | Vặn về 0. `LOI 20`, `NAP 2`. Xong thì `LOI 0`, che quang trở, `XINHAN TRAI` | Khung gói tin đầy dòng NACK và gửi lại, nhưng vẫn nạp đúng: `Phien ban: 1 -> 2 OK`. Che tay thì đèn pha **tự bật**, xi nhan **nháy** | "Hỏng 20% số gói vẫn nạp đúng: CRC16 bắt gói hỏng, NACK để gửi lại, CRC32 kiểm cả file" |
| **3. v2 chưa biết tránh** | **Bắt đầu lái thử**, vặn biến trở lên khoảng 50, đặt MPU6050 xuống bàn (thả tay lái), bấm phím **1** | Xe đâm rào: **VA CHẠM!** ECU trả lời chưa có tính năng này, cần v3 | "Phần cứng y như cũ, chỉ thiếu phần mềm" |
| **4. Nạp v3, xe biết tránh** | Vặn về 0, `NAP 3`. `CRUISE 50`, phím **1**. Xe dừng thì gửi `HOPDEN`. `CRUISE 90`, phím **1**. Phím **3** | Lúc nạp: 2 ô A, B. 50 km/h: **tự phanh**, dừng trước rào; hộp đen vẽ lại 5 giây đó. 90 km/h: **tự né** sang làn bên. Người băng qua: phanh chờ người đi hết | Chỉ vào ô ADAS: "ECU so 2 quãng đường, cái nào ngắn hơn thì chọn". Chỉ vào đồ thị: "đây là số ECU tự ghi, như hộp đen ô tô" |
| **5. Bản lỗi v4** | `CRUISE TAT`, chờ xe dừng, `NAP 4` | Ô A chuyển đỏ: v4 treo (PC13 ngừng nháy). 2 giây sau đèn đỏ nháy 3 lần, màn hình chép v3 từ ô B về, ECU **tự quay về v3** | "Bản mới lỗi thì xe vẫn chạy được, không phải kéo ra xưởng" |

Còn giờ thì thêm: vặn quá 100 km/h → còi; vặn thật nhanh về 0 → **phanh gấp**; `NAP LOI` (file hỏng, CRC32 sai) và `NAP NGAT` (mất kết nối giữa chừng) → cũng tự quay về bản cũ.

## 14. Quang trở: ngưỡng trời tối

Giá trị ADC 0..4095, **càng lớn càng tối**. Ngưỡng có trễ để đèn không chập chờn:

- Vượt **ngưỡng** (mặc định 2400) liên tục 0,8 giây → trời tối.
- Xuống dưới **ngưỡng − 300** (mặc định 2100) liên tục 0,8 giây → sáng lại.

Đo thực tế với module 4 chân: phòng sáng ban ngày 900–1400, chiều tối 1650–2200, che kín tay 2900–3250.

**Chỉnh tại chỗ, không cần build lại:** gửi `TRANGTHAI` lúc để sáng và lúc che tay, xem số `anh sang`, chọn số ở giữa rồi gửi `NGUONG <số>`, ví dụ `NGUONG 2400` (hoặc ô **Ngưỡng trời tối** trên bảng đồng hồ). ECU lưu ngưỡng vào thanh ghi backup `BKP_DR2` nên giữ qua reset và qua `NAP`; rút điện thì về mặc định 2400 (`DARK_ON_DEFAULT` trong `stm32/app/main.c`).

Module mà che tay số lại **giảm** thì đổi `DARK_IS_LOW` thành `1`. Sửa code xong: `python tools/build_all.py`, nạp lại ESP32, rồi `NAP` lại bản đang dùng.

## 15. Lỗi hay gặp

| Hiện tượng | Kiểm tra |
|---|---|
| `ECU khong tra loi` | TX-RX nối **chéo** (GPIO17→PA10, GPIO16←PA9)? **GND chung**? Blue Pill có điện? |
| PC13 không nháy | Chưa nạp được, BOOT0 khác 0, hoặc chip không chạy được ở 64MHz |
| PC13 nháy nhanh mãi | Ở bootloader mà không còn bản nào chạy được (cả bản dự phòng): `NAP 3`. Còn app thì 15 giây sau tự chạy lại |
| Đèn đỏ nháy 3 lần rồi app chạy lại | Bản mới lỗi, bootloader vừa quay về bản cũ. Lý do hiện trên điện thoại / bảng đồng hồ |
| `NAP` xong mà phiên bản không đổi | Đọc hết câu trả lời (tab Log): bị từ chối vì xe đang chạy (vặn biến trở về 0), hoặc bản mới lỗi nên ECU đã tự quay về |
| ECU cứ khởi động lại khoảng mỗi giây | App không nạp watchdog: app build từ code cũ. Chạy lại `build_all.py`, nạp lại ESP32 và nạp lại app |
| Điện thoại / laptop không thấy `ECU-GW` | Đang có máy khác kết nối: ESP32 chỉ nhận 1 máy, đã kết nối thì ngừng phát, nên ngắt máy kia ra. ESP32 treo hoặc khởi động lại liên tục (Serial Monitor hiện `ets Jul 29 2019` lặp lại): bấm nút **EN** trên ESP32. iPhone không thấy thiết bị nào cả: bật Bluetooth trong Cài đặt và cho nRF Connect quyền Bluetooth |
| Bảng đồng hồ báo không có Web Bluetooth | Mở bằng `MO_DASHBOARD.bat` trong Chrome/Edge, không dùng Firefox |
| Bật notify mà không thấy chữ | Bấm lại mũi tên xuống ở TX, hoặc ngắt kết nối rồi nối lại |
| Còi không kêu | Thứ tự chân E-B-C của transistor |
| Đèn pha tự sáng khi chưa che tay | Phòng tối hơn ngưỡng: `TRANGTHAI` xem `anh sang`, đặt `NGUONG` cao hơn, hoặc `PHA TAT` |
| Xi nhan sáng đứng, không nháy | ECU đang chạy **v1** (đúng thiết kế, từ v2 mới nháy): `PHIENBAN`, rồi `NAP 2` |
| Xi nhan phải không sáng | Chưa nối chân G của module đèn giao thông vào **PB14** |
| `chua co cruise control` / `chua co canh bao va cham` / `chua co hop den` | ECU chưa phải v3: vặn biến trở về 0, `NAP 3` |
| Lái thử mà xe không tự phanh, tự né | Góc trái ghi `ADAS: chưa có, cần v3`: nạp v3. Đang nghiêng MPU6050 quá 15° hoặc giữ phím ← → thì ECU nhường tài xế: cầm thẳng lại, hoặc đặt nằm xuống bàn (thả tay lái) |
| Bảng đồng hồ ghi `chưa thấy MPU6050` | Bấm **Kiểm tra dây** hoặc gửi lệnh `I2C`: ESP32 đo từng dây rồi báo, vd `ho day SCL (D22)`. Đúng là SDA → GPIO21, SCL → GPIO22, VCC → 3V3, GND chung, chân module phải **hàn**. Cắm lại thì 2 giây sau tự nhận |
| Nghiêng MPU6050 mà xe không quay / quay ngược | Cân bằng lại: cầm thẳng, bấm **Cân bằng**, nghiêng sang **trái** và giữ khoảng 1 giây |

## 16. Bộ nhớ flash Blue Pill

| Vùng | Địa chỉ | Kích thước |
|---|---|---|
| Bootloader | 0x08000000 | 16KB |
| Vùng A: app đang chạy | 0x08004000 | 23KB |
| Vùng B: bản dự phòng | 0x08009C00 | 23KB |
| Metadata bản dự phòng | 0x0800F800 | 1KB |
| Metadata app | 0x0800FC00 | 1KB (magic, size, CRC32, version) |

Thanh ghi backup (giữ qua reset, mất khi rút điện hẳn): `BKP_DR1` = cờ xin cập nhật, `BKP_DR2` = ngưỡng trời tối, `BKP_DR3` = dấu chạy thử, `BKP_DR4` = lý do vừa quay về bản cũ.
