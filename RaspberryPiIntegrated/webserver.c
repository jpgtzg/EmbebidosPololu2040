// HTTP server for the web page; the connection handling comes from the
// gray_circle branch (web_ui.c).

#include "webserver.h"
#include "can_bus.h"
#include "localisation.h"
#include "lwip/pbuf.h"
#include "lwip/tcp.h"
#include "pico/stdlib.h"
#include "tone.h"
#include "zumo_cmd.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define HTTP_PORT 80

// The files in web/, embedded at build time by CMake as PAGE[] / PAGE_LEN,
// LOGO[] / LOGO_LEN and FIELD[] / FIELD_LEN.
#include "web_page.h"

// ---- HTTP ------------------------------------------------------------------
#define BODY_MAX 512 // largest generated (not embedded) response body

// A response is a header followed by a body. Embedded files are sent straight
// from flash; generated bodies are kept in the connection until sent.
typedef struct {
  char head[160];
  char json[BODY_MAX];
  const char *body; // NULL until a request was routed
  size_t head_len, body_len, off;
} http_conn_t;

static long query_param(const char *query, const char *key, long dflt) {
  size_t kl = strlen(key);
  const char *p = query;
  while (p && *p) {
    if (strncmp(p, key, kl) == 0 && p[kl] == '=')
      return strtol(p + kl + 1, NULL, 10);
    p = strchr(p, '&');
    if (p)
      p++;
  }
  return dflt;
}

// Returns ERR_ABRT if the pcb had to be aborted (callbacks must return it).
static err_t conn_close(struct tcp_pcb *pcb, http_conn_t *c) {
  tcp_arg(pcb, NULL);
  tcp_recv(pcb, NULL);
  tcp_sent(pcb, NULL);
  tcp_err(pcb, NULL);
  free(c);
  if (tcp_close(pcb) != ERR_OK) {
    tcp_abort(pcb);
    return ERR_ABRT;
  }
  return ERR_OK;
}

// Queue as much of the response as the send buffer accepts; the rest goes out
// from on_sent. Returns ERR_ABRT if the pcb was aborted.
static err_t send_more(struct tcp_pcb *pcb, http_conn_t *c) {
  size_t total = c->head_len + c->body_len;
  while (c->off < total) {
    u16_t room = tcp_sndbuf(pcb);
    if (room == 0)
      break;
    bool in_head = c->off < c->head_len;
    const char *src =
        in_head ? c->head + c->off : c->body + (c->off - c->head_len);
    size_t n = (in_head ? c->head_len : total) - c->off;
    if (n > room)
      n = room;
    err_t e = tcp_write(pcb, src, (u16_t)n, TCP_WRITE_FLAG_COPY);
    if (e == ERR_MEM)
      break;
    if (e != ERR_OK)
      return conn_close(pcb, c);
    c->off += n;
  }
  tcp_output(pcb);
  if (c->off >= total) // lwIP still delivers the queued data before the FIN
    return conn_close(pcb, c);
  return ERR_OK;
}

static err_t on_sent(void *arg, struct tcp_pcb *pcb, u16_t len) {
  (void)len;
  http_conn_t *c = arg;
  return c ? send_more(pcb, c) : ERR_OK;
}

static void on_err(void *arg, err_t err) {
  (void)err;
  free(arg);
}

static void respond(http_conn_t *c, const char *status, const char *type,
                    const char *body, size_t len) {
  c->head_len = (size_t)snprintf(
      c->head, sizeof c->head,
      "HTTP/1.1 %s\r\nContent-Type: %s\r\nContent-Length: %u\r\n"
      "Cache-Control: no-store\r\nConnection: close\r\n\r\n",
      status, type, (unsigned)len);
  c->body = body;
  c->body_len = len;
}

static void respond_json(http_conn_t *c, int len) {
  respond(c, "200 OK", "application/json", c->json, (size_t)len);
}

// "null" while the camera has not seen the robot.
static void format_pose(char *out, size_t size) {
  robot_pose_t p;
  if (!localisation_robot_pose(&p)) {
    snprintf(out, size, "null");
    return;
  }
  snprintf(out, size, "{\"x\":%.1f,\"y\":%.1f,\"angle\":%.1f,\"age\":%lu}",
           (double)p.x_m * 100.0, (double)p.y_m * 100.0, (double)p.angle_deg,
           (unsigned long)p.age_ms);
}

static void status_response(http_conn_t *c) {
  uint32_t now = to_ms_since_boot(get_absolute_time());
  can_stats_t can = can_bus_stats();
  char pose[96];
  format_pose(pose, sizeof pose);
  int n = snprintf(
      c->json, sizeof c->json,
      "{\"mode\":%d,\"pose\":%s,"
      "\"can\":{\"ok\":%s,\"age\":%ld,\"sent\":%lu,\"failed\":%lu},"
      "\"tone\":{\"detected\":%d,\"last\":%d,\"age\":%lu,\"calibrating\":%d,"
      "\"snr_a\":%d,\"snr_b\":%d,\"rms\":%d,\"p2p\":%d,\"blocks\":%lu,"
      "\"sent\":%lu,\"failed\":%lu,\"stack\":%d}}",
      zumo_cmd_last_mode(), pose, can.last_ok ? "true" : "false",
      can.sent ? (long)(now - can.last_ack_ms) : -1L, (unsigned long)can.sent,
      (unsigned long)can.failed, tone_status.detected, tone_status.last_tone,
      (unsigned long)(tone_status.last_tone ? now - tone_status.last_tone_ms
                                            : 0),
      tone_status.calibrating, tone_status.snr_a_db, tone_status.snr_b_db,
      tone_status.rms, tone_status.p2p, (unsigned long)tone_status.blocks,
      (unsigned long)tone_status.sent, (unsigned long)tone_status.failed,
      tone_status.stack_free);
  respond_json(c, n);
}

static void route(http_conn_t *c, const char *path, const char *query) {
  if (strcmp(path, "/") == 0 || strcmp(path, "/index.html") == 0) {
    respond(c, "200 OK", "text/html; charset=utf-8", PAGE, PAGE_LEN);
  } else if (strcmp(path, "/logo.png") == 0) {
    respond(c, "200 OK", "image/png", LOGO, LOGO_LEN);
  } else if (strcmp(path, "/field.jpg") == 0) {
    respond(c, "200 OK", "image/jpeg", FIELD, FIELD_LEN);
  } else if (strcmp(path, "/status") == 0) {
    status_response(c);
  } else if (strcmp(path, "/cmd") == 0) {
    bool ok = zumo_cmd_send((int)query_param(query, "c", -1),
                            (int)query_param(query, "v", 0),
                            (int)query_param(query, "r0", 0));
    respond_json(c, snprintf(c->json, sizeof c->json, "{\"ok\":%s}",
                             ok ? "true" : "false"));
  } else {
    respond(c, "404 Not Found", "text/plain", "", 0);
  }
}

static err_t on_recv(void *arg, struct tcp_pcb *pcb, struct pbuf *p, err_t err) {
  http_conn_t *c = arg;
  if (p == NULL) // peer closed
    return conn_close(pcb, c);
  if (err != ERR_OK) {
    pbuf_free(p);
    return err;
  }
  tcp_recved(pcb, p->tot_len);
  if (c->body) { // response already under way: ignore extra request bytes
    pbuf_free(p);
    return ERR_OK;
  }

  char req[256];
  u16_t n = pbuf_copy_partial(p, req, sizeof(req) - 1, 0);
  req[n] = '\0';
  pbuf_free(p);

  // "GET /path?query HTTP/1.1"
  if (strncmp(req, "GET ", 4) != 0)
    return conn_close(pcb, c);
  char *path = req + 4;
  char *end = strchr(path, ' ');
  if (end)
    *end = '\0';
  char *query = strchr(path, '?');
  if (query)
    *query++ = '\0';

  route(c, path, query ? query : "");
  return send_more(pcb, c);
}

static err_t on_accept(void *arg, struct tcp_pcb *pcb, err_t err) {
  (void)arg;
  if (err != ERR_OK || pcb == NULL)
    return ERR_VAL;
  http_conn_t *c = calloc(1, sizeof *c);
  if (!c) {
    tcp_abort(pcb);
    return ERR_ABRT;
  }
  tcp_arg(pcb, c);
  tcp_recv(pcb, on_recv);
  tcp_sent(pcb, on_sent);
  tcp_err(pcb, on_err);
  return ERR_OK;
}

bool webserver_init(void) {
  struct tcp_pcb *pcb = tcp_new_ip_type(IPADDR_TYPE_ANY);
  if (!pcb)
    return false;
  if (tcp_bind(pcb, IP_ANY_TYPE, HTTP_PORT) != ERR_OK) {
    tcp_close(pcb);
    return false;
  }
  struct tcp_pcb *listen = tcp_listen_with_backlog(pcb, 4);
  if (!listen) {
    tcp_close(pcb);
    return false;
  }
  tcp_accept(listen, on_accept);
  return true;
}
