// Web page with the live tone: "/" is the page, "/status" the data it polls.

#include "webserver.h"
#include "lwip/tcp.h"
#include "pico/stdlib.h"
#include "tone.h"
#include <stdio.h>
#include <string.h>

static const char PAGE[] =
    "<!doctype html><meta name=viewport content='width=device-width,"
    "initial-scale=1'><title>Tone</title>"
    "<style>body{font-family:sans-serif;text-align:center;margin:2em}"
    "#t{font-size:7em;font-weight:700}small{color:#666}</style>"
    "<h2>Tone detector</h2><div id=t>-</div><p id=s></p>"
    "<p><small id=d></small></p>"
    "<script>"
    "async function u(){try{"
    "let j=await(await fetch('/status')).json();"
    "t.textContent=j.calibrating?'...':['-','A','B'][j.detected];"
    "t.style.color=['#888','#1a7f37','#c2410c'][j.detected];"
    "s.textContent=j.calibrating?'Calibrating the silence floor, keep quiet':"
    "'Last sent: '+(j.last?['','A','B'][j.last]+' '+(j.age/1000).toFixed(1)"
    "+' s ago':'none yet');"
    "d.textContent='SNR A '+j.snr_a+' dB, B '+j.snr_b+' dB | rms '+j.rms+"
    "', p2p '+j.p2p+' | windows '+j.blocks+' | CAN sent '+j.sent+"
    "', failed '+j.failed+', stack free '+j.stack+' words'"
    "}catch(e){s.textContent='no connection'}}"
    "setInterval(u,300);u()"
    "</script>";

static err_t on_sent(void *arg, struct tcp_pcb *pcb, u16_t len) {
  (void)arg;
  (void)len;
  if (tcp_sndbuf(pcb) == TCP_SND_BUF) // everything was acknowledged
    tcp_close(pcb);
  return ERR_OK;
}

static void send_response(struct tcp_pcb *pcb, const char *type,
                          const char *body, size_t len, u8_t flags) {
  char head[128];
  int h = snprintf(head, sizeof head,
                   "HTTP/1.1 200 OK\r\nContent-Type: %s\r\nContent-Length: "
                   "%u\r\nConnection: close\r\nCache-Control: no-store\r\n\r\n",
                   type, (unsigned)len);
  tcp_write(pcb, head, h, TCP_WRITE_FLAG_COPY);
  tcp_write(pcb, body, len, flags);
  tcp_output(pcb);
}

static err_t on_recv(void *arg, struct tcp_pcb *pcb, struct pbuf *p,
                     err_t err) {
  (void)arg;
  (void)err;
  if (p == NULL) { // the browser closed the connection
    tcp_close(pcb);
    return ERR_OK;
  }

  char request[16];
  u16_t n = pbuf_copy_partial(p, request, sizeof(request) - 1, 0);
  request[n] = '\0';
  tcp_recved(pcb, p->tot_len);
  pbuf_free(p);

  tcp_sent(pcb, on_sent);
  if (strncmp(request, "GET /status", 11) == 0) {
    uint32_t now = to_ms_since_boot(get_absolute_time());
    char json[256];
    int len = snprintf(
        json, sizeof json,
        "{\"detected\":%d,\"last\":%d,\"age\":%lu,\"calibrating\":%d,"
        "\"snr_a\":%d,\"snr_b\":%d,\"rms\":%d,\"p2p\":%d,\"blocks\":%lu,"
        "\"sent\":%lu,\"failed\":%lu,\"stack\":%d}",
        tone_status.detected, tone_status.last_tone,
        (unsigned long)(tone_status.last_tone ? now - tone_status.last_tone_ms
                                              : 0),
        tone_status.calibrating, tone_status.snr_a_db, tone_status.snr_b_db,
        tone_status.rms, tone_status.p2p, (unsigned long)tone_status.blocks,
        (unsigned long)tone_status.sent, (unsigned long)tone_status.failed,
        tone_status.stack_free);
    send_response(pcb, "application/json", json, len, TCP_WRITE_FLAG_COPY);
  } else {
    send_response(pcb, "text/html", PAGE, sizeof(PAGE) - 1, 0);
  }
  return ERR_OK;
}

static err_t on_accept(void *arg, struct tcp_pcb *pcb, err_t err) {
  (void)arg;
  (void)err;
  tcp_recv(pcb, on_recv);
  return ERR_OK;
}

void webserver_init(void) {
  struct tcp_pcb *pcb = tcp_new();
  tcp_bind(pcb, IP_ADDR_ANY, 80);
  pcb = tcp_listen(pcb);
  tcp_accept(pcb, on_accept);
}
