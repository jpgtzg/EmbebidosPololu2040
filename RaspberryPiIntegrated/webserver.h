#pragma once

// Tiny HTTP server (lwIP raw TCP, port 80) that shows what the tone detector
// hears. Call once after Wi-Fi is up, from the task that polls lwIP.
void webserver_init(void);
