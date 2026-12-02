#pragma once

#include <stdbool.h>

// Minimal HTTP server (lwIP raw TCP, port 80) with the web page in web/:
//
//   GET /                          -> HTML page
//   GET /logo.png, /field.jpg      -> images
//   GET /cmd?c=<cmd>&v=<n>&r0=<mm> -> command to the Zumo (see zumo_cmd.h)
//   GET /status                    -> JSON with pose, tone, CAN bus and mode
//
// Call once after Wi-Fi is up, from the task that polls lwIP.
bool webserver_init(void);
