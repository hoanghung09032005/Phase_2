#include <Arduino.h>
#include <WiFi.h>
#include "car_bridge.h"

// =====================================================================
// [1] CẤU HÌNH CHÂN CẮM - PHẦN DUY NHẤT BẠN CẦN CHỈNH
// =====================================================================
// Camera trên ESP32-S3 đã chiếm sạch các chân: 4, 5, 6, 7, 8, 9, 10,
// 11, 12, 13, 15, 16, 17, 18 (xem ESP32_Camera.ino). Hai chân dưới đây
// nằm ngoài danh sách đó nên an toàn. Nếu board của bạn đã dùng 2 chân
// này cho việc khác, đổi sang chân trống bất kỳ (trừ 19/20 là USB và
// 43/44 là cổng Serial nạp code).
#define CAR_UART_TX_PIN   47   // ESP32-S3 TX  -->  STM32 PA10 (RX của USART1)
#define CAR_UART_RX_PIN   21   // ESP32-S3 RX  <--  STM32 PA9  (TX của USART1)

#define CAR_UART_BAUD     115200   // PHẢI trùng với USART1->BRR bên STM32
#define CAR_BRIDGE_PORT   8080     // Cổng TCP mà giao diện Python sẽ nối vào

// ĐẤU DÂY (bắt buộc) - STM32 dùng USART1 trên PA9/PA10:
//   ESP32-S3 GPIO47 (TX)  ->  STM32 PA10 (RX của USART1)  [chân D2 trên Nucleo]
//   ESP32-S3 GPIO21 (RX)  <-  STM32 PA9  (TX của USART1)  [chân D8 trên Nucleo]
//   ESP32-S3 GND          <-> STM32 GND   <-- thiếu dây này là nhiễu loạn hết
// Cả 2 board đều chạy mức logic 3.3V nên nối thẳng, KHÔNG cần mạch hạ áp.
//
// ⚠ TUYỆT ĐỐI KHÔNG cắm ESP32 vào PA2/PA3. Trên NUCLEO-F401RE, hai chân đó
//   đã bị đấu sẵn vào ST-LINK (cầu hàn SB13/SB14), cắm thêm ESP32 vào là
//   hai đầu ra đánh nhau trên cùng một dây -> lệnh tới nơi thì đã méo.
//   PA2/PA3 để dành cho test_stm32_usb.py chạy qua cáp USB.

// =====================================================================
// [2] TRẠNG THÁI NỘI BỘ
// =====================================================================
static WiFiServer bridgeServer(CAR_BRIDGE_PORT);
static WiFiClient bridgeClient;
static bool       hadClient = false;

// Đếm lưu lượng 2 chiều để in ra Serial Monitor. Nhờ đó bạn kiểm tra được
// STM32 có đáp lời hay không mà KHÔNG cần mở giao diện Python - loại trừ
// hẳn một tầng khi đi tìm lỗi.
static uint32_t bytesToStm   = 0;
static uint32_t bytesFromStm = 0;
static uint32_t lastReportMs = 0;
static bool     warnedSilent = false;

void carBridgeBegin() {
  // Nới rộng bộ đệm nhận: STM32 bắn telemetry liên tục 100 gói/giây,
  // đệm mặc định 256 byte dễ tràn khi loop() bận.
  Serial1.setRxBufferSize(2048);
  Serial1.begin(CAR_UART_BAUD, SERIAL_8N1, CAR_UART_RX_PIN, CAR_UART_TX_PIN);

  bridgeServer.begin();
  bridgeServer.setNoDelay(true);  // tắt Nagle -> lệnh lái đi ngay, không dồn gói

  Serial.printf("[BRIDGE] Cau noi STM32 mo tai cong TCP %d\n", CAR_BRIDGE_PORT);
  Serial.printf("[BRIDGE] UART1: TX=GPIO%d  RX=GPIO%d  @%d baud\n",
                CAR_UART_TX_PIN, CAR_UART_RX_PIN, CAR_UART_BAUD);
}

bool carBridgeHasClient() {
  return bridgeClient && bridgeClient.connected();
}

void carBridgeLoop() {
  // ---------------------------------------------------------------
  // [A] Nhận máy tính mới xin kết nối
  // ---------------------------------------------------------------
  if (bridgeServer.hasClient()) {
    if (carBridgeHasClient()) {
      // Đã có 1 máy đang điều khiển. Đá máy cũ ra, ưu tiên máy mới -
      // tránh tình trạng kết nối cũ bị treo làm khoá luôn cả chiếc xe.
      Serial.println("[BRIDGE] Co may tinh moi -> ngat ket noi cu");
      bridgeClient.stop();
    }
    bridgeClient = bridgeServer.available();
    bridgeClient.setNoDelay(true);
    hadClient = true;
    bridgeClient.print("[ESP32-S3] Bridge OK\n");
    Serial.println("[BRIDGE] May tinh da ket noi");
  }

  // ---------------------------------------------------------------
  // [B] Máy tính vừa rút kết nối -> PHANH XE NGAY
  // ---------------------------------------------------------------
  if (hadClient && !carBridgeHasClient()) {
    hadClient = false;
    Serial1.print("STOP\n");   // an toàn: mất giao diện thì xe phải dừng
    Serial.println("[BRIDGE] Mat ket noi -> da gui STOP xuong STM32");
  }

  // ---------------------------------------------------------------
  // [C] Bơm dữ liệu 2 chiều
  // ---------------------------------------------------------------
  if (carBridgeHasClient()) {
    uint8_t buf[256];

    // Máy tính  ->  STM32   (lệnh START / STOP / MANUAL / M,F,60 ...)
    int n = bridgeClient.available();
    while (n > 0) {
      int len = bridgeClient.read(buf, (n > (int)sizeof(buf)) ? sizeof(buf) : n);
      if (len <= 0) break;
      Serial1.write(buf, len);
      bytesToStm += len;
      n -= len;
    }

    // STM32  ->  Máy tính   (telemetry "LOG,..." và "ACK:...")
    n = Serial1.available();
    while (n > 0) {
      int len = Serial1.readBytes(buf, (n > (int)sizeof(buf)) ? sizeof(buf) : n);
      if (len <= 0) break;
      bridgeClient.write(buf, len);
      bytesFromStm += len;
      n -= len;
    }
    // -------- Báo cáo lưu lượng mỗi 3 giây --------
    if (millis() - lastReportMs > 3000) {
      lastReportMs = millis();
      Serial.printf("[BRIDGE] PC->STM32: %lu byte | STM32->PC: %lu byte\n",
                    (unsigned long)bytesToStm, (unsigned long)bytesFromStm);

      // Đã bắn lệnh xuống mà tuyệt nhiên không có byte nào vọng lại:
      // nói thẳng ra thay vì để người dùng ngồi đoán.
      if (bytesToStm > 20 && bytesFromStm == 0 && !warnedSilent) {
        warnedSilent = true;
        Serial.println("[BRIDGE] !! STM32 CHUA GUI LAI BYTE NAO.");
        Serial.println("[BRIDGE]    Kiem tra: day PA2 -> GPIO21, GND chung 2 board,");
        Serial.println("[BRIDGE]    va STM32 da nap main.c + hardware.c moi chua.");
      }
    }
  } else {
    // Không ai xem thì vẫn phải dọn bộ đệm, nếu không nó tràn rồi
    // lần kết nối sau sẽ nhận được một mớ dữ liệu cũ mèm.
    while (Serial1.available()) Serial1.read();
  }
}