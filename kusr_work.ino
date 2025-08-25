#include <WiFi.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <Wire.h>
#include <Adafruit_BMP085.h>
#include <LittleFS.h>
#include <string.h>
#include "driver/spi_slave.h"

#define SDA_PIN 1
#define SCL_PIN 2

const char *ssid = "SSID";
const char *password = "PASSWORD";

// SPI PINS (MISO=4, MOSI=5, SCLK=6, CS=7)
#define PIN_NUM_MISO 4
#define PIN_NUM_MOSI 5
#define PIN_NUM_CLK 6
#define PIN_NUM_CS 7

Adafruit_BMP085 bmp;

// Using packed attribute to make serialization easier
struct __attribute__((packed)) CalibrationCoeffs
{
  int16_t AC1, AC2, AC3;
  uint16_t AC4, AC5, AC6;
  int16_t B1, B2, MB, MC, MD;
};

volatile CalibrationCoeffs calib;

void readCalibrationCoefficients()
{
  Wire.beginTransmission(0x77);
  Wire.write(0xAA);
  Wire.endTransmission();
  Wire.requestFrom(0x77, 22);

  calib.AC1 = (Wire.read() << 8) | Wire.read();
  calib.AC2 = (Wire.read() << 8) | Wire.read();
  calib.AC3 = (Wire.read() << 8) | Wire.read();
  calib.AC4 = (Wire.read() << 8) | Wire.read();
  calib.AC5 = (Wire.read() << 8) | Wire.read();
  calib.AC6 = (Wire.read() << 8) | Wire.read();
  calib.B1 = (Wire.read() << 8) | Wire.read();
  calib.B2 = (Wire.read() << 8) | Wire.read();
  calib.MB = (Wire.read() << 8) | Wire.read();
  calib.MC = (Wire.read() << 8) | Wire.read();
  calib.MD = (Wire.read() << 8) | Wire.read();
}

// TODO: Move to separate namespace
float getTemperature()
{
  return bmp.readTemperature();
}

float getPressure()
{
  return bmp.readPressure();
}

float getAltitude()
{
  const float SEA_LEVEL_PRESSURE = 101058.0; // Saint Petersburg sea lever pressure (Pa)
  return bmp.readAltitude(SEA_LEVEL_PRESSURE);
}

// TODO: Move to separate namespace
void handleTemperature(AsyncWebServerRequest *request)
{
  float temperature = getTemperature();
  String response = String(temperature, 2) + " °C";
  request->send(200, "text/plain", response);
}

void handlePressure(AsyncWebServerRequest *request)
{
  float pressure = getPressure();
  String response = String(pressure) + " Pa";
  request->send(200, "text/plain", response);
}

void handleAltitude(AsyncWebServerRequest *request)
{
  float altitude = getAltitude();
  String response = String(altitude, 2) + " m";
  request->send(200, "text/plain", response);
}

void handleReadCalib(AsyncWebServerRequest *request)
{
  readCalibrationCoefficients();
  request->send(200, "text/plain", "Calibration coefficients updated.");
}

void handleCalibDebug(AsyncWebServerRequest *request)
{
  String debugMsg = "Calibration coefficients:\n";
  debugMsg += "AC1: " + String(calib.AC1) + "\n";
  debugMsg += "AC2: " + String(calib.AC2) + "\n";
  debugMsg += "AC3: " + String(calib.AC3) + "\n";
  debugMsg += "AC4: " + String(calib.AC4) + "\n";
  debugMsg += "AC5: " + String(calib.AC5) + "\n";
  debugMsg += "AC6: " + String(calib.AC6) + "\n";
  debugMsg += "B1: " + String(calib.B1) + "\n";
  debugMsg += "B2: " + String(calib.B2) + "\n";
  debugMsg += "MB: " + String(calib.MB) + "\n";
  debugMsg += "MC: " + String(calib.MC) + "\n";
  debugMsg += "MD: " + String(calib.MD);
  request->send(200, "text/plain", debugMsg);
}

void handleStudent(AsyncWebServerRequest *request)
{
  String studentInfo = "Shaposhnikov D. 4941104_40601";
  request->send(200, "text/plain", studentInfo);
}

AsyncWebServer server(80);

// SPI slave setup
void initSPISlave()
{
  spi_bus_config_t buscfg = {
      .mosi_io_num = PIN_NUM_MOSI,
      .miso_io_num = PIN_NUM_MISO,
      .sclk_io_num = PIN_NUM_CLK,
      .quadwp_io_num = -1,
      .quadhd_io_num = -1,
      .max_transfer_sz = 64 // Maximal size
  };

  spi_slave_interface_config_t slvcfg = {};
  slvcfg.mode = 0;
  slvcfg.spics_io_num = PIN_NUM_CS;
  slvcfg.queue_size = 1;
  slvcfg.flags = 0;

  // Using SPI3_HOST as SPI slave
  esp_err_t ret = spi_slave_initialize(SPI3_HOST, &buscfg, &slvcfg, 0);
  if (ret != ESP_OK)
  {
    Serial.println("SPI slave Initialization failure");
  }
  else
  {
    Serial.println("SPI slave Initted");
  }
}

static const size_t FRAME_LEN = 33; // 1 + 32

spi_slave_transaction_t trans = {};

// TX/RX buffers
static uint8_t rx_cmd[1];
static uint8_t tx_data[FRAME_LEN];
static uint8_t rx_data[FRAME_LEN];

static void prepare_spi_response(uint8_t cmd)
{
  memset(tx_data, 0, sizeof(tx_data));
  switch (cmd)
  {
  case 0x01:
  {
    float temp = getTemperature();
    memcpy(tx_data, &temp, sizeof(temp));
    break;
  }
  case 0x02:
  {
    float pres = getPressure();
    memcpy(tx_data, &pres, sizeof(pres));
    break;
  }
  case 0x03:
  {
    float alt = getAltitude();
    memcpy(tx_data, &alt, sizeof(alt));
    break;
  }
  case 0x04:
    readCalibrationCoefficients();
    break;
  case 0x05:
    memcpy(tx_data, (const uint8_t *)&calib, sizeof(calib));
    break;
  case 0x06:
  {
    const char *info = "Shaposhnikov D. 4941104_40601";
    strncpy((char *)tx_data, info, FRAME_LEN);
    break;
  }
  default:
    tx_data[0] = 0xFF;
    break;
  }
}

void spiSlaveTask(void *pvParameters)
{
  spi_slave_transaction_t trans_cmd = {};
  spi_slave_transaction_t trans_data = {};

  trans_cmd.length = 1 * 8; // SPI Transaction size in bits
  trans_cmd.tx_buffer = NULL;
  trans_cmd.rx_buffer = rx_cmd;

  trans_data.length = FRAME_LEN * 8;
  trans_data.tx_buffer = tx_data;
  trans_data.rx_buffer = rx_data;

  const TickType_t cmdTimeout = pdMS_TO_TICKS(1000);
  const TickType_t dataTimeout = pdMS_TO_TICKS(1000);

  while (true)
  {
    // 1) Wait for a command for no more than 1000 ms
    esp_err_t ret = spi_slave_transmit(SPI3_HOST, &trans_cmd, cmdTimeout);
    if (ret == ESP_ERR_TIMEOUT)
    {
      // the master did not send a command byte within 1 s — just wait again
      continue;
    }
    else if (ret != ESP_OK)
    {
      Serial.printf("Error receiving command: %d\n", ret);
      continue;
    }

    // command received — generate a response
    uint8_t cmd = rx_cmd[0];
    prepare_spi_response(cmd);

    // 2) Wait until the master reads the full frame (also no more than 1000 ms)
    ret = spi_slave_transmit(SPI3_HOST, &trans_data, dataTimeout);
    if (ret == ESP_ERR_TIMEOUT)
    {
      Serial.println("Timeout during data transmission — returning to command wait");
      // and immediately start a new cycle: wait for the next command again
      continue;
    }
    else if (ret != ESP_OK)
    {
      Serial.printf("Error transmitting data: %d\n", ret);
    }
    // as soon as the master reads the data, start the loop over again
  }
}

void setup()
{
  Serial.begin(115200);
  if (!LittleFS.begin())
  {
    Serial.println("Can't mount LittleFS");
    while (1)
    {
    }
  }
  Wire.begin(SDA_PIN, SCL_PIN);

  WiFi.begin(ssid, password);
  Serial.print("Connecting to WiFi");
  while (WiFi.status() != WL_CONNECTED)
  {
    delay(500);
    Serial.print(".");
  }
  Serial.println();
  // DHCP acquired IP address
  Serial.print("WiFi connected, IP address: ");
  Serial.println(WiFi.localIP());

  if (!bmp.begin())
  {
    Serial.println("Can't find BMP180 sensor, check wiring");
    while (1)
    {
    }
  }
  readCalibrationCoefficients();

  // Web server initialization
  server.on("/temperature", HTTP_GET, handleTemperature);
  server.on("/pressure", HTTP_GET, handlePressure);
  server.on("/altitude", HTTP_GET, handleAltitude);
  server.on("/readCalib", HTTP_GET, handleReadCalib);
  server.on("/calibDebug", HTTP_GET, handleCalibDebug);
  server.on("/student", HTTP_GET, handleStudent);
  server.serveStatic("/", LittleFS, "/").setDefaultFile("index.html");
  server.begin();

  initSPISlave();
  xTaskCreate(spiSlaveTask, "SPI Slave Task", 4096, NULL, 1, NULL);
}

void loop()
{
  // No main code required in loop() – the rest of the functionality works via interrupt / through the ESPAsyncWebServer
}
