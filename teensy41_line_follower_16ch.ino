#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <MPU6050.h>

// 1. Wi-Fi AP (Erişim Noktası) Bilgileri
const char* ssid = "Flix1.5-ESP32S3";
const char* password = "dronepassword";

WebServer server(80);

// 2. MPU6050 Gyro/İvmeölçer Nesnesi
MPU6050 mpu;

// 3. Motor Pinleri (NDT3055L MOSFET Gate Bağlantıları)
const int motorPins[4] = {4, 5, 6, 7}; // Ön-Sol, Ön-Sağ, Arka-Sol, Arka-Sağ

// PWM Parametreleri (ESP32 Arduino Core v3+ LEDC Yapısı)
const int pwmFreq = 20000;     // 20 kHz fırçalı motorlar için ideal frekans
const int pwmResolution = 8;   // 8-bit çözünürlük (0 - 255 arası hız kontrolü)

// Kontrol Değişkenleri
int globalThrottle = 0;

// 4. Akıllı Telefon Kontrolü İçin HTML / JS Arayüzü
const char MAIN_page[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="tr">
<head>
    <meta charset="UTF-8">
    <meta name="viewport" content="width=device-width, initial-scale=1.0">
    <title>Flix-1.5 Drone Kontrol Paneli</title>
    <style>
        body { font-family: Arial, sans-serif; text-align: center; background-color: #121212; color: #ffffff; margin-top: 40px; }
        .container { max-width: 400px; margin: auto; padding: 25px; background: #1e1e1e; border-radius: 12px; box-shadow: 0 4px 15px rgba(0,0,0,0.6); }
        h2 { color: #00ffcc; }
        input[type=range] { width: 100%; height: 35px; margin: 25px 0; accent-color: #00ffcc; }
        .value { font-size: 28px; color: #ffcc00; font-weight: bold; }
        .status { margin-top: 15px; font-size: 14px; color: #888; }
    </style>
</head>
<body>
    <div class="container">
        <h2>Flix-1.5 Drone Kontrol</h2>
        <p>Gaz Seviyesi (Throttle)</p>
        <div class="value" id="throttleVal">0</div>
        <input type="range" min="0" max="255" value="0" id="throttleRange" oninput="updateThrottle(this.value)">
        <div class="status">Bağlantı Durumu: <span style="color: #00ffcc;">Aktif</span></div>
    </div>
    <script>
        function updateThrottle(val) {
            document.getElementById("throttleVal").innerHTML = val;
            fetch("/control?throttle=" + val)
                .then(response => response.text())
                .then(data => console.log("Yanıt: " + data))
                .catch(err => console.error("Hata: " + err));
        }
    </script>
</body>
</html>
)rawliteral";

// Web Sunucu Yönlendirmeleri
void handleRoot() {
  server.send(200, "text/html", MAIN_page);
}

void handleControl() {
  if (server.hasArg("throttle")) {
    globalThrottle = server.arg("throttle").toInt();
    
    // Gelen gaz değerini tüm motorlara PWM olarak uygula
    for (int i = 0; i < 4; i++) {
      ledcWrite(motorPins[i], globalThrottle);
    }
    
    Serial.printf("[KONTROL] Gaz Seviyesi Güncellendi: %d\n", globalThrottle);
  }
  server.send(200, "text/plain", "OK");
}

// 5. BetaFPV Tarzı Gyro Test Rutini
void gyroTestSequence() {
  Serial.println("[GYRO TEST] MPU6050 bağlantısı kontrol ediliyor...");
  
  // ESP32-S3 I2C Pinleri: SDA -> GPIO 8, SCL -> GPIO 9
  Wire.begin(8, 9);
  mpu.initialize();

  if (mpu.testConnection()) {
    Serial.println("[GYRO TEST] Başarılı: MPU6050 sensörü algılandı!");
  } else {
    Serial.println("[GYRO TEST] HATA: MPU6050 bağlantısı kurulamadı! Kabloları kontrol edin.");
    while (1) {
      delay(1000); // Hata durumunda döngüyü durdur
    }
  }

  Serial.println("[GYRO TEST] Canlı sensör akışı testi başlatılıyor (3 Saniye)...");
  unsigned long startTime = millis();
  int sampleCount = 0;
  
  while (millis() - startTime < 3000) {
    int16_t ax, ay, az, gx, gy, gz;
    mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
    
    Serial.printf("AX: %d | AY: %d | AZ: %d | GX: %d | GY: %d | GZ: %d\n", ax, ay, az, gx, gy, gz);
    sampleCount++;
    delay(100);
  }
  
  if (sampleCount > 0) {
    Serial.println("[GYRO TEST] Gyro ve İvmeölçer Testi Başarıyla Tamamlandı!\n");
  }
}

void setup() {
  Serial.begin(115200);
  delay(1500);
  Serial.println("\n--- FLIX-1.5 DRONE BAŞLATILIYOR ---");

  // 1. MOSFET Motor Pinlerini PWM için Yapılandır
  for (int i = 0; i < 4; i++) {
    ledcAttach(motorPins[i], pwmFreq, pwmResolution);
    ledcWrite(motorPins[i], 0); // Güvenlik amacıyla motorları kapalı başlat
  }
  Serial.println("[MOTOR] NDT3055L MOSFET PWM çıkışları hazır.");

  // 2. Gyro Testini Çalıştır
  gyroTestSequence();

  // 3. Wi-Fi Erişim Noktası (AP) Oluştur
  WiFi.softAP(ssid, password);
  IPAddress myIP = WiFi.softAPIP();
  Serial.print("[WIFI] Erişim Noktası Başlatıldı!\n");
  Serial.print("[WIFI] Telefonunuzla Wi-Fi'ye bağlanın: ");
  Serial.println(ssid);
  Serial.print("[WIFI] Tarayıcıya Yazılacak IP Adresi: http://");
  Serial.println(myIP);

  // 4. Web Sunucu Rotalarını Ayarla ve Başlat
  server.on("/", handleRoot);
  server.on("/control", handleControl);
  server.begin();
  Serial.println("[WEB] Sunucu dinlemede...\n----------------------------------------");
}

void loop() {
  // Akıllı telefondan gelen web isteklerini sürekli dinle ve işle
  server.handleClient();
}