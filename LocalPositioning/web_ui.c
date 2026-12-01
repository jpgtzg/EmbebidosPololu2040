#include "web_ui.h"
#include "lwip/pbuf.h"
#include "lwip/tcp.h"
#include "pico/stdlib.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define HTTP_PORT 80

// ---- Page ------------------------------------------------------------------
// Single quotes only inside, so the page fits in a plain C string.
static const char PAGE[] =
"<!doctype html><html lang='es'><head><meta charset='utf-8'>"
"<meta name='viewport' content='width=device-width,initial-scale=1'>"
"<title>AgroZumo - circulo de gris</title><style>"
"body{font-family:system-ui,sans-serif;margin:0;background:#f4f5f7;color:#1d2329}"
"main{max-width:760px;margin:auto;padding:16px}h1{font-size:1.3rem;margin:.2rem 0 1rem}"
".card{background:#fff;border-radius:10px;padding:14px 16px;margin-bottom:12px;"
"box-shadow:0 1px 3px #0002}.row{display:flex;gap:8px;flex-wrap:wrap;align-items:center}"
"button{font-size:1rem;padding:.55rem .9rem;border:0;border-radius:8px;cursor:pointer;"
"background:#2c5fd1;color:#fff}button.alt{background:#6b7280}button.stop{background:#c62828}"
"input{font-size:1rem;width:5.5rem;padding:.4rem;border:1px solid #bbb;border-radius:6px}"
"label{font-size:.9rem;color:#555}.big{font-size:1.6rem;font-weight:600}"
".grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(140px,1fr));gap:10px}"
".k{font-size:.8rem;color:#666}#sw{display:inline-block;width:22px;height:22px;"
"border-radius:4px;border:1px solid #888;vertical-align:middle;margin-right:6px}"
"progress{width:100%;height:14px}svg{width:100%;max-width:340px;display:block;margin:auto}"
"</style></head><body><main><h1>AgroZumo &middot; c&iacute;rculo en escala de grises</h1>"
"<div class='card'><div class='row'>"
"<button onclick='rnd()'>&#127922; Radio aleatorio</button>"
"<label>Radio objetivo <input id='r' type='number' min='30' max='130' value='60'> cm</label>"
"<button class='alt' onclick='go()'>Ir</button></div>"
"<div class='row' style='margin-top:10px'>"
"<label>Inicio de S3 desde la esquina <input id='r0' type='number' min='5' max='40' value='10'> cm</label>"
"<button class='stop' onclick='cmd(2)'>Detener</button>"
"<button class='alt' onclick='cal()'>Calibrar</button>"
"<button class='alt' id='mb' onclick='cmd(4)'>Silenciar</button></div>"
"<p class='k'>Coloca al robot con S3 sobre la diagonal, a la distancia de inicio de la esquina "
"blanca, mirando hacia afuera. Calibrar recorre la diagonal hasta 1.35 m.</p></div>"
"<div class='card grid'>"
"<div><div class='k'>Estado</div><div class='big' id='st'>-</div></div>"
"<div><div class='k'>Banda de gris</div><div class='big'><span id='sw'></span><span id='bd'>-</span></div></div>"
"<div><div class='k'>Radio por gris</div><div class='big' id='rg'>-</div></div>"
"<div><div class='k'>Objetivo</div><div class='big' id='tg'>-</div></div></div>"
"<div class='card'><div class='k'>Arco recorrido <span id='pd'></span></div>"
"<progress id='pg' max='1' value='0'></progress>"
"<svg viewBox='-8 -8 316 316'><defs><radialGradient id='g' cx='0' cy='300' r='424' "
"gradientUnits='userSpaceOnUse'><stop offset='0' stop-color='#fff'/>"
"<stop offset='1' stop-color='#3a3a3a'/></radialGradient></defs>"
"<rect width='300' height='300' fill='url(#g)' stroke='#999'/>"
"<path id='arc' fill='none' stroke='#2c5fd1' stroke-width='3' stroke-dasharray='6 4'/>"
"<path id='done' fill='none' stroke='#e65100' stroke-width='4'/>"
"<circle id='bot' r='6' fill='#e65100' stroke='#fff' stroke-width='2' visibility='hidden'/>"
"<text x='4' y='296' font-size='11'>esquina blanca</text></svg>"
"<p class='k' id='age'></p></div></main><script>"
"const S=['Esperando','Buscando radio','Giro 90\u00b0','Arco de ida','Giro 180\u00b0',"
"'Arco de regreso','Terminado','Abortado','Calibrando'];"
"const BC=['#ececec','#c8c8c8','#a6a6a6','#868686','#666','#474747'];"
"const $=i=>document.getElementById(i),K=200;let tgt=null;"
"const P=(r,a)=>[r*Math.cos(a)*K,300-r*Math.sin(a)*K];"
"function arcPath(r,a0,a1){if(a1<=a0)return '';const p=P(r,a0),q=P(r,a1);"
"return `M${p[0]},${p[1]} A${r*K},${r*K} 0 0 0 ${q[0]},${q[1]}`}"
"function geo(r){const rc=Math.sqrt(r*r-0.045*0.045),m=Math.asin(Math.min(0.06/rc,0.9)),"
"mx=Math.PI/2-m;return{rc,m,mx,out:Math.max(mx-Math.PI/4,0)}}"
"function cmd(c,q=''){fetch('/cmd?c='+c+q).catch(()=>{})}"
"function go(){const r=+$('r').value;if(!(r>=30&&r<=130)){alert('Radio entre 30 y 130 cm');return}"
"tgt=r/100;$('tg').textContent=r+' cm';const g=geo(tgt);$('arc').setAttribute('d',arcPath(tgt,g.m,g.mx));"
"cmd(1,'&r='+r*10+'&r0='+(+$('r0').value*10))}"
"function rnd(){$('r').value=Math.round(30+Math.random()*100);go()}"
"function cal(){cmd(3,'&r0='+(+$('r0').value*10))}"
"async function poll(){try{const s=await (await fetch('/status')).json();"
"if(!s.ok){$('age').textContent='Sin datos del Zumo todavia';return}"
"$('st').textContent=S[s.state]||s.state;"
"$('bd').textContent=s.gray?(s.band+1)+' de 6':'-';$('sw').style.background=s.gray?BC[s.band]:'transparent';"
"$('rg').textContent=s.gray?(s.r_mm/10).toFixed(1)+' cm':'sin lectura';"
"$('mb').textContent=s.muted?'Activar sonido':'Silenciar';"
"$('age').textContent='Ultimo estado hace '+s.age_ms+' ms';"
"if(tgt){const g=geo(tgt),sw=s.swept/10*Math.PI/180,tot=g.out+(g.mx-g.m);"
"$('pg').value=tot>0?Math.min(sw/tot,1):0;$('pd').textContent=(s.swept/10).toFixed(0)+'\u00b0';"
"let a=null,d='';if(s.state==3){a=Math.PI/4+sw;d=arcPath(tgt,Math.PI/4,a)}"
"else if(s.state==4){a=g.mx;d=arcPath(tgt,Math.PI/4,a)}"
"else if(s.state==5||s.state==6){a=g.mx-(sw-g.out);d=arcPath(tgt,Math.max(a,g.m),g.mx)}"
"$('done').setAttribute('d',d);const b=$('bot');"
"if(a!==null){const p=P(g.rc,a);b.setAttribute('cx',p[0]);b.setAttribute('cy',p[1]);"
"b.setAttribute('visibility','visible')}else b.setAttribute('visibility','hidden')}"
"}catch(e){$('age').textContent='Sin conexion con la Pico 2 W'}}"
"setInterval(poll,300);poll();"
"</script></body></html>";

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
    return make_response("text/html; charset=utf-8", PAGE, sizeof(PAGE) - 1, len);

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
