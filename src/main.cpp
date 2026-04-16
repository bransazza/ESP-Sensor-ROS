#include <Arduino.h>
#include <HardwareSerial.h>

// ===============================
// LIDAR UART
// ===============================
HardwareSerial lidar1(1); // belakang
HardwareSerial lidar2(2); // depan

#define RX_PIN1 4
#define TX_PIN1 5

#define RX_PIN2 6
#define TX_PIN2 7

// ===============================
// DATA GLOBAL (SHARED)
// ===============================
float yaw = 0.0;
float pitch = 0.0;
float roll = 0.0;

float left[3]  = {0.0, 0.0, 0.0};
float right[3] = {0.0, 0.0, 0.0};

float front = 0.0;
float back  = 0.0;

// ===============================
uint8_t buffer[47];

// ===============================
// MUTEX (biar aman antar task)
// ===============================
SemaphoreHandle_t dataMutex;

// ===============================
// FUNCTION BACA LIDAR
// ===============================
int ambilJarak(HardwareSerial &portLidar) {
  if (portLidar.available() >= 9) {
    if (portLidar.read() == 0x59) {
      if (portLidar.read() == 0x59) {

        int t1 = portLidar.read();
        int t2 = portLidar.read();

        for (int i = 0; i < 5; i++) {
          portLidar.read();
        }

        int dist = (t2 << 8) | t1;
        return dist;
      }
    }
  }
  return -1;
}

// ===============================
// TASK 1: BACA SENSOR
// ===============================
void taskSensor(void *pvParameters)
{
  while (1)
  {
    int belakang = ambilJarak(lidar1);
    int depan    = ambilJarak(lidar2);

    if (xSemaphoreTake(dataMutex, portMAX_DELAY))
    {
      if (belakang != -1) back = belakang;
      if (depan != -1)    front = depan;

      xSemaphoreGive(dataMutex);
    }

    vTaskDelay(10 / portTICK_PERIOD_MS); // 10ms
  }
}

// ===============================
// TASK 2: KIRIM UART KE ROS
// ===============================
void taskSend(void *pvParameters)
{
  while (1)
  {
    if (xSemaphoreTake(dataMutex, portMAX_DELAY))
    {
      // HEADER
      buffer[0] = 'A';
      buffer[1] = 'B';
      buffer[2] = 'C';

      // CMPS = 0
      memcpy(buffer + 3,  &yaw,   4);
      memcpy(buffer + 7,  &pitch, 4);
      memcpy(buffer + 11, &roll,  4);

      // WALL = 0
      for (int i = 0; i < 3; i++)
        memcpy(buffer + 15 + (i * 4), &left[i], 4);

      for (int i = 0; i < 3; i++)
        memcpy(buffer + 27 + (i * 4), &right[i], 4);

      // TOF
      memcpy(buffer + 39, &front, 4);
      memcpy(buffer + 43, &back,  4);

      xSemaphoreGive(dataMutex);
    }

    // KIRIM KE ROS
    Serial.write(buffer, 47);

    vTaskDelay(50 / portTICK_PERIOD_MS); // 50ms
  }
}

// ===============================
void setup()
{
  Serial.begin(115200);

  lidar1.begin(115200, SERIAL_8N1, RX_PIN1, TX_PIN1);
  lidar2.begin(115200, SERIAL_8N1, RX_PIN2, TX_PIN2);

  delay(1000);

  // ===============================
  // INIT MUTEX
  // ===============================
  dataMutex = xSemaphoreCreateMutex();

  // ===============================
  // CREATE TASK
  // ===============================
  xTaskCreatePinnedToCore(
    taskSensor,
    "TaskSensor",
    4096,
    NULL,
    1,
    NULL,
    0);

  xTaskCreatePinnedToCore(
    taskSend,
    "TaskSend",
    4096,
    NULL,
    1,
    NULL,
    1);

  Serial.println("RTOS SENSOR STARTED");
}

void loop()
{
  // kosong (RTOS jalan sendiri)
}