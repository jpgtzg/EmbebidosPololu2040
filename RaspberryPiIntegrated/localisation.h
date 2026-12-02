#pragma once

// FreeRTOS task (core 0): receives the vision UDP packets over Wi-Fi, extracts
// the robot pose and forwards it to the Zumo over CAN.
void localisation_task(void *pvParameters);
