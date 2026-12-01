#include "web_ui.h"
#include "lwip/pbuf.h"
#include "lwip/tcp.h"
#include "pico/stdlib.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define HTTP_PORT 80

// ---- Page ------------------------------------------------------------------
// web/index.html and web/jd_logo.png, embedded at build time by CMake as
// PAGE[] / PAGE_LEN and LOGO[] / LOGO_LEN.
#include "web_page.h"

// ---- Zumo status (from CAN 0x311) -----------------------------------------
static struct {
  bool have;
  absolute_time_t at;
  uint8_t state, band, flags;
  uint16_t r_mm;
  int16_t swept;
} zs;

static uint8_t cmd_seq = 0;

bool web_ui_handle_frame(const can_frame_t *f) {
  if (f->id != CAN_ID_GRAY_STATUS || f->dlc < 8)
    return false;
  zs.have = true;
  zs.at = get_absolute_time();
  zs.state = f->data[1];
  zs.band = f->data[2];
  zs.flags = f->data[3];
  zs.r_mm = (uint16_t)(f->data[4] | (f->data[5] << 8));
  zs.swept = (int16_t)(f->data[6] | (f->data[7] << 8));
  return true;
}

static bool send_gray_cmd(uint8_t c, uint16_t r_mm, uint16_t r0_mm) {
  can_frame_t f = {.id = CAN_ID_GRAY_CMD, .dlc = 6};
  f.data[0] = cmd_seq++;
  f.data[1] = c;
  f.data[2] = (uint8_t)(r_mm & 0xFF);
  f.data[3] = (uint8_t)(r_mm >> 8);
  f.data[4] = (uint8_t)(r0_mm & 0xFF);
  f.data[5] = (uint8_t)(r0_mm >> 8);
  bool ok = mcp2515_send_message(&f);
  printf("[UI] cmd=%u r=%u mm r0=%u mm -> CAN %s\n", c, r_mm, r0_mm,
         ok ? "ok" : "FAILED");
  return ok;
}

// ---- HTTP ------------------------------------------------------------------
typedef struct {
  char *buf;
  size_t len, off;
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
  if (c) {
    free(c->buf);
    free(c);
  }
  if (tcp_close(pcb) != ERR_OK) {
    tcp_abort(pcb);
    return ERR_ABRT;
  }
  return ERR_OK;
}

// Queue as much of the response as the send buffer accepts; the rest goes out
// from on_sent. Returns ERR_ABRT if the pcb was aborted.
static err_t send_more(struct tcp_pcb *pcb, http_conn_t *c) {
  while (c->off < c->len) {
    u16_t room = tcp_sndbuf(pcb);
    if (room == 0)
      break;
    size_t n = c->len - c->off;
    if (n > room)
      n = room;
    err_t e = tcp_write(pcb, c->buf + c->off, (u16_t)n, TCP_WRITE_FLAG_COPY);
    if (e == ERR_MEM)
      break;
    if (e != ERR_OK)
      return conn_close(pcb, c);
    c->off += n;
  }
  tcp_output(pcb);
  if (c->off >= c->len) // lwIP still delivers the queued data before the FIN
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
  http_conn_t *c = arg;
  if (c) {
    free(c->buf);
    free(c);
  }
}

static char *make_response(const char *type, const char *body, size_t body_len,
                           size_t *out_len) {
  char hdr[160];
  int hl = snprintf(hdr, sizeof hdr,
                    "HTTP/1.1 200 OK\r\nContent-Type: %s\r\nContent-Length: %u\r\n"
                    "Cache-Control: no-store\r\nConnection: close\r\n\r\n",
                    type, (unsigned)body_len);
  char *buf = malloc((size_t)hl + body_len);
  if (!buf)
    return NULL;
  memcpy(buf, hdr, (size_t)hl);
  memcpy(buf + hl, body, body_len);
  *out_len = (size_t)hl + body_len;
  return buf;
}

static char *route(const char *path, const char *query, size_t *len) {
  char body[200];
  if (strcmp(path, "/") == 0 || strcmp(path, "/index.html") == 0)
    return make_response("text/html; charset=utf-8", PAGE, PAGE_LEN, len);
  if (strcmp(path, "/logo.png") == 0)
    return make_response("image/png", LOGO, LOGO_LEN, len);

  if (strcmp(path, "/cmd") == 0) {
    long c = query_param(query, "c", 0);
    long r = query_param(query, "r", 0);
    long r0 = query_param(query, "r0", 0);
    bool ok = c >= 1 && c <= 4 && r >= 0 && r <= 2000 && r0 >= 0 && r0 <= 2000 &&
              send_gray_cmd((uint8_t)c, (uint16_t)r, (uint16_t)r0);
    int n = snprintf(body, sizeof body, "{\"ok\":%s}", ok ? "true" : "false");
    return make_response("application/json", body, (size_t)n, len);
  }

  if (strcmp(path, "/status") == 0) {
    int n;
    if (!zs.have) {
      n = snprintf(body, sizeof body, "{\"ok\":false}");
    } else {
      long age = (long)(absolute_time_diff_us(zs.at, get_absolute_time()) / 1000);
      n = snprintf(body, sizeof body,
                   "{\"ok\":true,\"age_ms\":%ld,\"state\":%u,\"band\":%u,"
                   "\"muted\":%s,\"gray\":%s,\"r_mm\":%u,\"swept\":%d}",
                   age, zs.state, zs.band, (zs.flags & 1) ? "true" : "false",
                   (zs.flags & 2) ? "true" : "false", zs.r_mm, zs.swept);
    }
    return make_response("application/json", body, (size_t)n, len);
  }

  static const char nf[] = "HTTP/1.1 404 Not Found\r\nContent-Length: 0\r\n"
                           "Connection: close\r\n\r\n";
  char *buf = malloc(sizeof nf - 1);
  if (buf) {
    memcpy(buf, nf, sizeof nf - 1);
    *len = sizeof nf - 1;
  }
  return buf;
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
  if (c->buf) { // response already under way: ignore extra request bytes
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

  c->buf = route(path, query ? query : "", &c->len);
  if (!c->buf)
    return conn_close(pcb, c);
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

bool web_ui_init(void) {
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
