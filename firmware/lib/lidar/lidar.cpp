// Copyright (c) 2023 Thomas Chou
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
//
// Push lidar data to a UDP server, which will push laser scan message
// TODO: add PWM closed loop control the scan frequency
// TODO: add TCP for reliable data packet sequence
//
#include <Arduino.h>
#include "config.h"
#include "syslog.h"

#ifdef USE_LIDAR_UDP
#include <HardwareSerial.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#define BUFSIZE 512

HardwareSerial comm(LIDAR_SERIAL);
WiFiUDP udp;
uint8_t buf[BUFSIZE];
static volatile bool paused = false;

void pauseLidar(void)
{
  paused = true;
}

void rx_err_callback(hardwareSerial_error_t err)
{
  static uint32_t last_ms = 0, count = 0;
  count++;
  if (paused)
    return;
  const uint32_t now = millis();
  if (last_ms && now - last_ms < 1000)
    return;
  syslog(LOG_INFO, "%s err %d (x%u)", __FUNCTION__, err, (unsigned)count);
  last_ms = now;
  count = 0;
}

#ifdef ESP32
static void lidar_udp_task(void *arg)
{
  (void)arg;
  size_t len = 0;
  for (;;) {
    int avail = comm.available();
    if (avail > 0) {
      size_t want = BUFSIZE - len;
      if ((size_t)avail < want) want = (size_t)avail;
      size_t cc = comm.read(buf + len, want);
      if (paused) {
        len = 0;
        continue;
      }
      len += cc;
      if (len >= 128) {
        if (WiFi.status() == WL_CONNECTED) {
          udp.beginPacket(LIDAR_SERVER, LIDAR_PORT);
          udp.write(buf, len);
          udp.endPacket();
        }
        len = 0;
      }
    } else {
      vTaskDelay(pdMS_TO_TICKS(2));
    }
  }
}
#else
size_t len = 0;
void rx_callback(void)
{
  size_t cc = comm.read(buf + len, BUFSIZE - len);
  if (paused) {
    len = 0;
    return;
  }
  if ((len += cc) && (len > 128)) {
      if (WiFi.status() == WL_CONNECTED) {
        udp.beginPacket(LIDAR_SERVER, LIDAR_PORT);
        udp.write(buf, len);
        udp.endPacket();
      }
      len = 0;
  }
}
#endif

void poweronLidar(void)
{
#ifdef LIDAR_POWEROFF
    digitalWrite(LIDAR_POWEROFF, LOW);
#endif
}

void poweroffLidar(void)
{
#ifdef LIDAR_POWEROFF
    digitalWrite(LIDAR_POWEROFF, HIGH);
#endif
}

void initLidar(void) {
  pinMode(LIDAR_RXD, INPUT);
#ifdef LIDAR_POWEROFF
  pinMode(LIDAR_POWEROFF, OUTPUT);
#endif
  poweronLidar();
  comm.setRxBufferSize(4096);
  comm.onReceiveError(rx_err_callback);
#ifndef ESP32
  comm.onReceive(rx_callback);
#endif
  comm.begin(LIDAR_BAUDRATE, SERIAL_8N1, LIDAR_RXD);
#ifdef ESP32
  xTaskCreate(lidar_udp_task, "lidar_udp", 4096, NULL, 2, NULL);
#endif
};
#else
void initLidar(void) {};
void poweronLidar(void) {};
void poweroffLidar(void) {};
void pauseLidar(void) {};
#endif
