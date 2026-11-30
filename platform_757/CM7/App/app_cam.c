/* SPDX-License-Identifier: LicenseRef-Edgron-Source-Available
 * Copyright (c) 2026 Edgron. See LICENSE at the SDK root. */
/* app_cam.c — point a pan/tilt IP camera at stored presets, on a daily schedule or on command
 * (2026-11-30). Contract: docs/Camera_Control.md.
 *
 * What it does: the controller only AIMS the camera. At each scheduled time it walks a list of
 * presets ("tour"), waits at each one (dwell), then returns to a parking preset. Every arrival
 * is written to the event journal as `cam at <n> <label>`, so whatever stores the pictures can
 * tell which view a picture shows from its time stamp. The pictures themselves never pass
 * through the controller: the camera uploads them on its own (FTP / NVR / its own cloud).
 *
 * Why the controller and not the cloud: the camera sits on the site LAN behind NAT. The
 * controller is on the same LAN and already has a command channel to the cloud, so `cam goto 2`
 * from a phone needs no port forwarding and no camera-vendor account.
 *
 * Protocols (cam_proto.c): ONVIF Profile S by default — any brand; `cam proto isapi` selects
 * Hikvision's own HTTP API for the Hikvision models whose ONVIF side exposes only one preset.
 *
 * Structure: one low-priority task does all network I/O (raw lwIP TCP through tcpip_callback,
 * the app_mbtcp.c client pattern: this build has no socket timeouts). Command handlers run on
 * the watchdog-feeding main loop, so they only edit settings or leave a request for the task.
 * Replies up to 24 KB (ONVIF GetProfiles) are received into external SDRAM.
 * Settings persist in littlefs "cam.cfg". The password is stored in clear text: give the
 * controller a camera account that can do nothing but move the camera. */
#include "app_cfg.h"
#if APP_ENABLE_CAM

#include "app_user.h"
#include "app_platform.h"
#include "app_cam.h"
#include "cam_proto.h"
#include "FreeRTOS.h"
#include "task.h"
#include "lfs.h"
#include "lwip/tcp.h"
#include "lwip/tcpip.h"
#include "lwip/ip_addr.h"
#include "mbedtls/sha1.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

extern void app_log_event_src(const char *type, const char *src, const char *fmt, ...);

#define CAM_PRESETS   8U             /* presets 1..8 */
#define CAM_SLOTS     6U             /* schedule times per day */
#define CAM_RX_CAP    24576U         /* largest reply kept (GetProfiles is ~12 KB on a 2-profile camera) */
#define CAM_TIMEOUT   8000U          /* one HTTP exchange, ms */
#define CAM_GRACE_MIN 10U            /* a schedule time is still honoured this long after it passed */

enum { CAM_ONVIF = 0, CAM_ISAPI = 1 };

typedef struct {
  uint8_t  en;                       /* schedule enabled */
  uint8_t  proto;
  char     host[40];                 /* IPv4 literal */
  uint16_t port;
  char     user[24];
  char     pass[40];
  int16_t  tz_min;                   /* local time = UTC + tz_min (schedule times are local) */
  uint16_t dwell_s;                  /* stay at each tour preset */
  uint8_t  park;                     /* preset to return to after a tour; 0 = stay */
  uint8_t  nslot;
  uint16_t slot_min[CAM_SLOTS];      /* minutes after local midnight */
  uint8_t  ntour;
  uint8_t  tour[CAM_PRESETS];
  char     label[CAM_PRESETS][10];   /* what the preset shows, e.g. "nft" */
  char     tok[CAM_PRESETS][16];     /* ONVIF preset token when it is not simply the number */
} cam_cfg_t;

static cam_cfg_t s_cfg = { .port = 80, .tz_min = 720, .dwell_s = 180 };

/* state */
static volatile uint8_t s_req_goto;  /* preset requested by a command, 0 = none */
static volatile uint8_t s_req_tour;  /* `cam run` */
static char     s_req_src[6] = "cli";
static uint8_t  s_at;                /* preset the camera was last sent to (0 = unknown) */
static uint8_t  s_touring;
static uint8_t  s_fail;              /* consecutive failures (journal only the first of a streak) */
static uint32_t s_ok_ts;             /* unix time of the last successful move */
static char     s_err[48];           /* last failure reason */
static uint32_t s_done_day[CAM_SLOTS];
static uint8_t  s_disc;              /* ONVIF service paths + profile known */
static char     s_ptz_path[48], s_media_path[48], s_profile[32];

/* ---- persistence: littlefs "cam.cfg", one record per line ---- */
#define CAM_FILE "cam.cfg"
extern lfs_t *app_lfs(void);
static uint8_t s_fbuf[256];
static const struct lfs_file_config s_fcfg = { .buffer = s_fbuf };
static uint8_t s_loaded;
static char    s_text[768];          /* file image (load/save) — main loop only */

static const char *dash(const char *s) { return (s[0] != 0) ? s : "-"; }
static void undash(char *s) { if (strcmp(s, "-") == 0) { s[0] = 0; } }

static void cam_save(void)
{
  lfs_t *fs = app_lfs();
  lfs_file_t f;
  int n;
  if (fs == NULL) { return; }
  n = snprintf(s_text, sizeof s_text, "v1 %u %u %s %u %d %u %u\nu %s %s\ns %u", (unsigned)s_cfg.en, (unsigned)s_cfg.proto,
               dash(s_cfg.host), (unsigned)s_cfg.port, (int)s_cfg.tz_min, (unsigned)s_cfg.dwell_s, (unsigned)s_cfg.park,
               dash(s_cfg.user), dash(s_cfg.pass), (unsigned)s_cfg.nslot);
  for (uint8_t i = 0; i < s_cfg.nslot; i++) { n += snprintf(s_text + n, sizeof s_text - (size_t)n, " %u", (unsigned)s_cfg.slot_min[i]); }
  n += snprintf(s_text + n, sizeof s_text - (size_t)n, "\nt %u", (unsigned)s_cfg.ntour);
  for (uint8_t i = 0; i < s_cfg.ntour; i++) { n += snprintf(s_text + n, sizeof s_text - (size_t)n, " %u", (unsigned)s_cfg.tour[i]); }
  n += snprintf(s_text + n, sizeof s_text - (size_t)n, "\n");
  for (uint8_t i = 0; i < CAM_PRESETS; i++)
  {
    if ((s_cfg.label[i][0] == 0) && (s_cfg.tok[i][0] == 0)) { continue; }
    n += snprintf(s_text + n, sizeof s_text - (size_t)n, "p %u %s %s\n", (unsigned)(i + 1U), dash(s_cfg.label[i]), dash(s_cfg.tok[i]));
  }
  if (lfs_file_opencfg(fs, &f, CAM_FILE, LFS_O_WRONLY | LFS_O_CREAT | LFS_O_TRUNC, (struct lfs_file_config *)&s_fcfg) != 0) { return; }
  (void)lfs_file_write(fs, &f, s_text, (lfs_size_t)n);
  (void)lfs_file_close(fs, &f);
}

static void cam_load(void)
{
  lfs_t *fs = app_lfs();
  lfs_file_t f;
  if (s_loaded || (fs == NULL)) { return; }
  s_loaded = 1;
  if (lfs_file_opencfg(fs, &f, CAM_FILE, LFS_O_RDONLY, (struct lfs_file_config *)&s_fcfg) != 0) { return; }
  lfs_ssize_t n = lfs_file_read(fs, &f, s_text, sizeof(s_text) - 1U);
  (void)lfs_file_close(fs, &f);
  if (n <= 0) { return; }
  s_text[n] = 0;
  cam_cfg_t c = s_cfg;
  for (char *ln = s_text; (ln != NULL) && (*ln != 0); )
  {
    char *nl = strchr(ln, '\n');
    if (nl != NULL) { *nl = 0; }
    unsigned a, b, pt, dw, pk; int tz;
    if (strncmp(ln, "v1 ", 3) == 0)
    {
      if (sscanf(ln + 3, "%u %u %39s %u %d %u %u", &a, &b, c.host, &pt, &tz, &dw, &pk) != 7) { return; }
      c.en = (uint8_t)(a != 0U); c.proto = (uint8_t)((b == CAM_ISAPI) ? CAM_ISAPI : CAM_ONVIF);
      c.port = (uint16_t)pt; c.tz_min = (int16_t)tz; c.dwell_s = (uint16_t)dw; c.park = (uint8_t)pk;
      undash(c.host);
    }
    else if (strncmp(ln, "u ", 2) == 0)
    {
      if (sscanf(ln + 2, "%23s %39s", c.user, c.pass) == 2) { undash(c.user); undash(c.pass); }
    }
    else if ((strncmp(ln, "s ", 2) == 0) || (strncmp(ln, "t ", 2) == 0))
    {
      char *p = ln + 2;
      unsigned cnt = (unsigned)strtoul(p, &p, 10), k = 0;
      unsigned lim = (ln[0] == 's') ? CAM_SLOTS : CAM_PRESETS;
      if (cnt > lim) { cnt = lim; }
      for (; k < cnt; k++)
      {
        char *q = p;
        unsigned v = (unsigned)strtoul(p, &q, 10);
        if (q == p) { break; }
        p = q;
        if (ln[0] == 's') { c.slot_min[k] = (uint16_t)(v % 1440U); }
        else              { c.tour[k] = (uint8_t)(((v >= 1U) && (v <= CAM_PRESETS)) ? v : 1U); }
      }
      if (ln[0] == 's') { c.nslot = (uint8_t)k; } else { c.ntour = (uint8_t)k; }
    }
    else if (strncmp(ln, "p ", 2) == 0)
    {
      char lb[10], tk[16];
      if ((sscanf(ln + 2, "%u %9s %15s", &a, lb, tk) == 3) && (a >= 1U) && (a <= CAM_PRESETS))
      {
        undash(lb); undash(tk);
        strcpy(c.label[a - 1U], lb); strcpy(c.tok[a - 1U], tk);
      }
    }
    ln = (nl != NULL) ? (nl + 1) : NULL;
  }
  s_cfg = c;
}

/* ---- transport: one HTTP exchange over raw lwIP TCP ---- */
typedef struct {
  ip_addr_t   ip;
  uint16_t    port;
  const char *req;
  uint16_t    req_len, sent;
  uint32_t    fill, total;
  int32_t     need;                  /* header + Content-Length; -1 = not known yet */
  volatile int16_t result;           /* 0 = running, 1 = done, <0 = error */
  struct tcp_pcb *pcb;
} cam_x_t;

static cam_x_t s_x;
APP_SDRAM static char s_rx[CAM_RX_CAP];   /* reply text, NUL-terminated (touched only after the 30 s start delay) */
static char s_req[1536];                  /* request text (an ONVIF GotoPreset is ~1.1 KB) */
static char s_auth[420];                  /* HTTP Digest Authorization line */

static void x_finish(int16_t res)         /* tcpip thread */
{
  if (s_x.pcb != NULL)
  {
    tcp_arg(s_x.pcb, NULL); tcp_recv(s_x.pcb, NULL); tcp_err(s_x.pcb, NULL); tcp_sent(s_x.pcb, NULL);
    if (tcp_close(s_x.pcb) != ERR_OK) { tcp_abort(s_x.pcb); }
    s_x.pcb = NULL;
  }
  s_x.result = res;
}

/* the send buffer (2 x MSS) is smaller than one ONVIF request: feed it as it drains */
static void x_push(struct tcp_pcb *pcb)
{
  while (s_x.sent < s_x.req_len)
  {
    uint16_t room = tcp_sndbuf(pcb);
    uint16_t n = (uint16_t)(s_x.req_len - s_x.sent);
    if (n > room) { n = room; }
    if (n == 0U) { break; }
    if (tcp_write(pcb, s_x.req + s_x.sent, n, TCP_WRITE_FLAG_COPY) != ERR_OK) { break; }
    s_x.sent = (uint16_t)(s_x.sent + n);
  }
  (void)tcp_output(pcb);
}

static err_t x_sent(void *arg, struct tcp_pcb *pcb, u16_t len)
{
  (void)arg; (void)len;
  x_push(pcb);
  return ERR_OK;
}

static err_t x_recv(void *arg, struct tcp_pcb *pcb, struct pbuf *p, err_t err)
{
  (void)arg;
  if ((p == NULL) || (err != ERR_OK))        /* peer closed: done if anything arrived */
  {
    if (p != NULL) { pbuf_free(p); }
    x_finish((s_x.fill > 0U) ? 1 : -2);
    return ERR_OK;
  }
  uint32_t room = (CAM_RX_CAP - 1U) - s_x.fill;
  uint16_t n = (uint16_t)((p->tot_len < room) ? p->tot_len : room);
  if (n > 0U) { n = pbuf_copy_partial(p, &s_rx[s_x.fill], n, 0); }
  s_x.fill += n;
  s_rx[s_x.fill] = 0;
  s_x.total += p->tot_len;
  tcp_recved(pcb, p->tot_len);
  pbuf_free(p);
  if (s_x.need < 0)
  {
    int hl = cam_http_header_len(s_rx);
    if (hl > 0)
    {
      long cl = cam_http_content_length(s_rx);
      if (cl >= 0) { s_x.need = (int32_t)hl + (int32_t)cl; }
    }
  }
  if ((s_x.need >= 0) && (s_x.total >= (uint32_t)s_x.need)) { x_finish(1); }
  return ERR_OK;
}

static void x_err(void *arg, err_t err)
{
  (void)arg; (void)err;
  s_x.pcb = NULL;                            /* lwIP already freed it */
  s_x.result = -3;
}

static err_t x_connected(void *arg, struct tcp_pcb *pcb, err_t err)
{
  (void)arg;
  if (err != ERR_OK) { x_finish(-4); return ERR_OK; }
  x_push(pcb);
  return ERR_OK;
}

static void x_start_cb(void *a)
{
  (void)a;
  struct tcp_pcb *p = tcp_new();
  if (p == NULL) { s_x.result = -5; return; }
  s_x.pcb = p;
  tcp_arg(p, NULL); tcp_recv(p, x_recv); tcp_err(p, x_err); tcp_sent(p, x_sent);
  if (tcp_connect(p, &s_x.ip, s_x.port, x_connected) != ERR_OK) { x_finish(-6); }
}

static void x_abort_cb(void *a)
{
  (void)a;
  if (s_x.pcb != NULL)
  {
    tcp_arg(s_x.pcb, NULL); tcp_recv(s_x.pcb, NULL); tcp_err(s_x.pcb, NULL); tcp_sent(s_x.pcb, NULL);
    tcp_abort(s_x.pcb); s_x.pcb = NULL;
  }
  if (s_x.result == 0) { s_x.result = -7; }
}

/* Send req, receive the reply into s_rx. Returns the HTTP status, or <0:
 * -2 closed empty, -3 reset/unreachable, -4 connect, -5 no pcb, -6 connect call, -7 timeout, -11 bad address */
static int cam_xfer(const cam_cfg_t *c, uint16_t len)
{
  if (len == 0U) { return -12; }
  memset(&s_x, 0, sizeof s_x);
  if (!ipaddr_aton(c->host, &s_x.ip)) { return -11; }
  s_x.port = c->port; s_x.req = s_req; s_x.req_len = len; s_x.need = -1;
  s_rx[0] = 0;
  if (tcpip_callback(x_start_cb, NULL) != ERR_OK) { return -5; }
  uint32_t waited = 0;
  while ((s_x.result == 0) && (waited < CAM_TIMEOUT)) { vTaskDelay(pdMS_TO_TICKS(10)); waited += 10U; }
  if (s_x.result == 0)
  {
    while (tcpip_callback(x_abort_cb, NULL) != ERR_OK) { vTaskDelay(pdMS_TO_TICKS(10)); }
    while (s_x.result == 0) { vTaskDelay(pdMS_TO_TICKS(10)); }
  }
  if (s_x.result < 0) { return (int)s_x.result; }
  int st = cam_http_status(s_rx);
  return (st > 0) ? st : -2;
}

static void cam_nonce(uint8_t n[16])
{
  static uint32_t ctr;
  uint32_t seed[4];
  uint8_t sha[20];
  seed[0] = app_time_now(); seed[1] = (uint32_t)xTaskGetTickCount(); seed[2] = ++ctr; seed[3] = (uint32_t)(uintptr_t)seed ^ s_ok_ts;
  (void)mbedtls_sha1_ret((const unsigned char *)seed, sizeof seed, sha);
  memcpy(n, sha, 16);
}

static void why_set(char *why, uint16_t cap, int st)
{
  if (st == -7)       { snprintf(why, cap, "no answer (timeout)"); }
  else if (st == -11) { snprintf(why, cap, "bad address"); }
  else if (st < 0)    { snprintf(why, cap, "cannot connect (%d)", st); }
  else if (!cam_onvif_fault(s_rx, why, cap)) { snprintf(why, cap, "http %d", st); }
}

/* ---- move the camera; 0 = done, else why[] says what went wrong ---- */
static int cam_goto(const cam_cfg_t *c, uint8_t preset, char *why, uint16_t cap)
{
  uint8_t nonce[16];
  uint32_t now = app_time_now();
  int st;

  if (c->host[0] == 0) { snprintf(why, cap, "no camera set (cam host)"); return -1; }
  if (c->proto == CAM_ISAPI)
  {
    char uri[64];
    cam_digest_t d;
    st = cam_xfer(c, cam_isapi_goto_preset(s_req, sizeof s_req, c->host, preset, "", uri, sizeof uri));
    if (st == 401)
    {
      if (!cam_digest_parse(s_rx, &d)) { snprintf(why, cap, "no digest challenge"); return -1; }
      cam_nonce(nonce);
      uint32_t cn; memcpy(&cn, nonce, 4);
      if (!cam_digest_header(s_auth, sizeof s_auth, &d, c->user, c->pass, "PUT", uri, cn)) { snprintf(why, cap, "auth line too long"); return -1; }
      st = cam_xfer(c, cam_isapi_goto_preset(s_req, sizeof s_req, c->host, preset, s_auth, NULL, 0));
    }
    if (st == 200) { return 0; }
    if (st == 401)      { snprintf(why, cap, "login refused"); }
    else if (st == 403) { snprintf(why, cap, "account lacks PTZ permission"); }
    else                { why_set(why, cap, st); }
    return -1;
  }

  /* ONVIF: the WS-Security token carries our clock; without one the camera refuses it */
  if (now == 0U) { snprintf(why, cap, "controller clock not set"); return -1; }
  for (uint8_t attempt = 0; attempt < 2U; attempt++)
  {
    if (!s_disc)
    {
      cam_nonce(nonce);
      st = cam_xfer(c, cam_onvif_get_capabilities(s_req, sizeof s_req, c->host, c->user, c->pass, nonce, now));
      if (st != 200) { why_set(why, cap, st); return -1; }
      if (!cam_onvif_parse_xaddr(s_rx, "PTZ", s_ptz_path, sizeof s_ptz_path)) { snprintf(why, cap, "camera reports no PTZ service"); return -1; }
      if (!cam_onvif_parse_xaddr(s_rx, "Media", s_media_path, sizeof s_media_path)) { snprintf(why, cap, "camera reports no Media service"); return -1; }
      cam_nonce(nonce);
      st = cam_xfer(c, cam_onvif_get_profiles(s_req, sizeof s_req, c->host, s_media_path, c->user, c->pass, nonce, now));
      if (st != 200) { why_set(why, cap, st); return -1; }
      if (!cam_onvif_parse_profile(s_rx, s_profile, sizeof s_profile)) { snprintf(why, cap, "no media profile"); return -1; }
      s_disc = 1U;
    }
    char num[4];
    const char *tok = c->tok[preset - 1U];
    if (tok[0] == 0) { snprintf(num, sizeof num, "%u", (unsigned)preset); tok = num; }
    cam_nonce(nonce);
    st = cam_xfer(c, cam_onvif_goto_preset(s_req, sizeof s_req, c->host, s_ptz_path, s_profile, tok, c->user, c->pass, nonce, now));
    if ((st == 200) && !cam_onvif_fault(s_rx, NULL, 0)) { return 0; }
    why_set(why, cap, st);
    s_disc = 0U;                               /* camera may have rebooted or been replaced: rediscover once */
  }
  return -1;
}

static void cfg_snapshot(cam_cfg_t *c)
{
  taskENTER_CRITICAL();
  *c = s_cfg;
  taskEXIT_CRITICAL();
}

/* one move + its journal line; 0 = arrived */
static int cam_move(const cam_cfg_t *c, uint8_t preset, const char *src)
{
  char why[48];
  if (cam_goto(c, preset, why, sizeof why) == 0)
  {
    s_at = preset; s_fail = 0; s_err[0] = 0; s_ok_ts = app_time_now();
    app_log_event_src("ACTION", src, "cam at %u %s", (unsigned)preset, dash(c->label[preset - 1U]));
    return 0;
  }
  snprintf(s_err, sizeof s_err, "%s", why);
  if (s_fail == 0U) { app_log_event_src("FAULT", src, "cam goto %u failed: %s", (unsigned)preset, why); }
  if (s_fail < 255U) { s_fail++; }
  s_at = 0;
  return -1;
}

/* visit every tour preset, dwell at each, then park. A manual `cam goto` or `cam off` ends it. */
static void cam_tour(const char *src)
{
  cam_cfg_t c;
  cfg_snapshot(&c);
  s_touring = 1U;
  for (uint8_t i = 0; i < c.ntour; i++)
  {
    if (cam_move(&c, c.tour[i], src) != 0) { break; }       /* camera unreachable: no point trying the rest */
    for (uint16_t s = 0; s < c.dwell_s; s++)
    {
      vTaskDelay(pdMS_TO_TICKS(1000));
      if (s_req_goto != 0U) { s_touring = 0U; return; }
    }
  }
  if ((c.park >= 1U) && (c.park <= CAM_PRESETS) && (s_fail == 0U)) { (void)cam_move(&c, c.park, src); }
  s_touring = 0U;
}

static void cam_task(void *arg)
{
  (void)arg;
  vTaskDelay(pdMS_TO_TICKS(30000));          /* network, clock and the SDRAM controller must be up first */
  for (;;)
  {
    vTaskDelay(pdMS_TO_TICKS(1000));
    if (s_req_goto != 0U)
    {
      cam_cfg_t c;
      uint8_t n = s_req_goto;
      s_req_goto = 0U;
      cfg_snapshot(&c);
      (void)cam_move(&c, n, s_req_src);
      continue;
    }
    if (s_req_tour) { s_req_tour = 0U; cam_tour(s_req_src); continue; }

    uint32_t now = app_time_now();
    if (!s_cfg.en || (now == 0U) || (s_cfg.ntour == 0U) || (s_cfg.host[0] == 0)) { continue; }
    uint32_t loc = (uint32_t)((int32_t)now + (int32_t)s_cfg.tz_min * 60);
    uint32_t day = loc / 86400UL, mod = (loc % 86400UL) / 60UL;
    for (uint8_t i = 0; i < s_cfg.nslot; i++)
    {
      uint32_t t = s_cfg.slot_min[i];
      if ((mod >= t) && (mod < (t + CAM_GRACE_MIN)) && (s_done_day[i] != day))
      {
        s_done_day[i] = day;
        cam_tour("auto");
        break;
      }
    }
  }
}

/* ---- commands ---- */
static const char *skip(const char *a) { while (*a == ' ') { a++; } return a; }

static int valid_word(const char *s)        /* settings words go into a space-separated file and into XML/headers */
{
  if (s[0] == 0) { return 0; }
  for (; *s != 0; s++) { if ((*s <= ' ') || (*s == '"') || (*s == '<') || (*s == '>') || (*s == '&') || (*s == '\\')) { return 0; } }
  return 1;
}

static void status(char *out, uint16_t cap)
{
  int n = snprintf(out, cap, "cam %s %s %s:%u user=%s at=%u", s_cfg.en ? "on" : "off", (s_cfg.proto == CAM_ISAPI) ? "isapi" : "onvif",
                   dash(s_cfg.host), (unsigned)s_cfg.port, dash(s_cfg.user), (unsigned)s_at);
  if ((s_at >= 1U) && (s_cfg.label[s_at - 1U][0] != 0)) { n += snprintf(out + n, (size_t)(cap - n), "(%s)", s_cfg.label[s_at - 1U]); }
  n += snprintf(out + n, (size_t)(cap - n), " tour=");
  for (uint8_t i = 0; (i < s_cfg.ntour) && (n < (int)cap - 8); i++) { n += snprintf(out + n, (size_t)(cap - n), "%s%u", i ? "," : "", (unsigned)s_cfg.tour[i]); }
  n += snprintf(out + n, (size_t)(cap - n), " dwell=%us park=%u sched=", (unsigned)s_cfg.dwell_s, (unsigned)s_cfg.park);
  for (uint8_t i = 0; (i < s_cfg.nslot) && (n < (int)cap - 10); i++)
  {
    n += snprintf(out + n, (size_t)(cap - n), "%s%u:%02u", i ? "," : "", (unsigned)(s_cfg.slot_min[i] / 60U), (unsigned)(s_cfg.slot_min[i] % 60U));
  }
  if (n < (int)cap - 12) { n += snprintf(out + n, (size_t)(cap - n), " tz=%d", (int)s_cfg.tz_min); }
  if (n < (int)cap - 60)
  {
    if (s_err[0] != 0)     { (void)snprintf(out + n, (size_t)(cap - n), " ERR: %s", s_err); }
    else if (s_touring)    { (void)snprintf(out + n, (size_t)(cap - n), " touring"); }
    else if (s_ok_ts != 0U){ (void)snprintf(out + n, (size_t)(cap - n), " ok %lus ago", (unsigned long)(app_time_now() - s_ok_ts)); }
  }
}

int app_cam_cmd(const char *line, const char *src, char *out, uint16_t cap)
{
  if ((strncmp(line, "cam", 3) != 0) || ((line[3] != 0) && (line[3] != ' '))) { return 0; }
  const char *a = skip(line + 3);
  static cam_cfg_t c;                          /* main loop only (CLI and cloud commands share that task) */
  char w1[40], w2[40];
  unsigned v;
  cam_load();
  c = s_cfg;

  if ((*a == 0) || (strcmp(a, "stat") == 0)) { status(out, cap); return 1; }
  else if (strncmp(a, "host ", 5) == 0)
  {
    ip_addr_t ip;
    v = 80;
    if ((sscanf(a + 5, "%39s %u", w1, &v) < 1) || !ipaddr_aton(w1, &ip) || (v == 0U) || (v > 65535U)) { snprintf(out, cap, "cam host <ipv4> [port]"); return 1; }
    strcpy(c.host, w1); c.port = (uint16_t)v;
    app_log_event_src("CONFIG", src, "cam host %s:%u", c.host, (unsigned)c.port);
  }
  else if (strncmp(a, "user ", 5) == 0)
  {
    if ((sscanf(a + 5, "%39s %39s", w1, w2) != 2) || (strlen(w1) > 23U) || !valid_word(w1) || !valid_word(w2)) { snprintf(out, cap, "cam user <name> <password>  (no spaces, quotes, < > & or backslash)"); return 1; }
    strcpy(c.user, w1); strcpy(c.pass, w2);
    app_log_event_src("CONFIG", src, "cam user %s (password set)", c.user);        /* the password never reaches the journal */
  }
  else if (strncmp(a, "proto ", 6) == 0)
  {
    if (strcmp(a + 6, "onvif") == 0)      { c.proto = CAM_ONVIF; }
    else if (strcmp(a + 6, "isapi") == 0) { c.proto = CAM_ISAPI; }
    else { snprintf(out, cap, "cam proto onvif|isapi"); return 1; }
    app_log_event_src("CONFIG", src, "cam proto %s", a + 6);
  }
  else if (strncmp(a, "preset ", 7) == 0)
  {
    w2[0] = 0;
    if ((sscanf(a + 7, "%u %39s %39s", &v, w1, w2) < 2) || (v < 1U) || (v > CAM_PRESETS) || (strlen(w1) > 9U) || (strlen(w2) > 15U) ||
        !valid_word(w1) || ((w2[0] != 0) && !valid_word(w2))) { snprintf(out, cap, "cam preset <1..8> <label> [onvif-token]  (label <= 9 chars, - clears)"); return 1; }
    undash(w1); undash(w2);
    strcpy(c.label[v - 1U], w1); strcpy(c.tok[v - 1U], w2);
    app_log_event_src("CONFIG", src, "cam preset %u %s %s", v, dash(w1), dash(w2));
  }
  else if (strncmp(a, "tour ", 5) == 0)
  {
    const char *p = a + 5;
    c.ntour = 0;
    if (strcmp(p, "none") != 0)
    {
      while ((*p != 0) && (c.ntour < CAM_PRESETS))
      {
        char *q;
        v = (unsigned)strtoul(p, &q, 10);
        if ((q == p) || (v < 1U) || (v > CAM_PRESETS)) { snprintf(out, cap, "cam tour <n> [n ...] | none  (presets 1..8)"); return 1; }
        c.tour[c.ntour++] = (uint8_t)v;
        p = skip(q);
      }
    }
    app_log_event_src("CONFIG", src, "cam tour %s", a + 5);
  }
  else if (strncmp(a, "sched ", 6) == 0)
  {
    const char *p = a + 6;
    c.nslot = 0;
    if (strcmp(p, "none") != 0)
    {
      while ((*p != 0) && (c.nslot < CAM_SLOTS))
      {
        unsigned h, m; int used = 0;
        if ((sscanf(p, "%u:%u%n", &h, &m, &used) != 2) || (h > 23U) || (m > 59U)) { snprintf(out, cap, "cam sched <HH:MM> [HH:MM ...] | none  (local time, up to 6)"); return 1; }
        c.slot_min[c.nslot++] = (uint16_t)(h * 60U + m);
        p = skip(p + used);
      }
    }
    app_log_event_src("CONFIG", src, "cam sched %s", a + 6);
  }
  else if (strncmp(a, "dwell ", 6) == 0)
  {
    v = (unsigned)atoi(a + 6);
    if ((v < 5U) || (v > 3600U)) { snprintf(out, cap, "cam dwell: 5..3600 s"); return 1; }
    c.dwell_s = (uint16_t)v;
    app_log_event_src("CONFIG", src, "cam dwell %us", v);
  }
  else if (strncmp(a, "park ", 5) == 0)
  {
    v = (unsigned)atoi(a + 5);
    if (v > CAM_PRESETS) { snprintf(out, cap, "cam park: 0 (stay) or preset 1..8"); return 1; }
    c.park = (uint8_t)v;
    app_log_event_src("CONFIG", src, "cam park %u", v);
  }
  else if (strncmp(a, "tz ", 3) == 0)
  {
    int tz = atoi(a + 3);
    if ((tz < -720) || (tz > 840)) { snprintf(out, cap, "cam tz: -720..840 minutes east of UTC"); return 1; }
    c.tz_min = (int16_t)tz;
    app_log_event_src("CONFIG", src, "cam tz %d", tz);
  }
  else if (strcmp(a, "on") == 0)  { c.en = 1U; app_log_event_src("CONFIG", src, "cam schedule on"); }
  else if (strcmp(a, "off") == 0) { c.en = 0U; app_log_event_src("CONFIG", src, "cam schedule off"); }
  else if (strncmp(a, "goto ", 5) == 0)
  {
    v = (unsigned)atoi(a + 5);
    if ((v < 1U) || (v > CAM_PRESETS)) { snprintf(out, cap, "cam goto <1..8>"); return 1; }
    snprintf(s_req_src, sizeof s_req_src, "%s", src);
    s_req_goto = (uint8_t)v;
    snprintf(out, cap, "cam goto %u requested (result: `cam`, or the journal line `cam at %u`)", v, v);
    return 1;
  }
  else if (strcmp(a, "run") == 0)
  {
    if (c.ntour == 0U) { snprintf(out, cap, "cam run: no tour set (cam tour <n> ...)"); return 1; }
    snprintf(s_req_src, sizeof s_req_src, "%s", src);
    s_req_tour = 1U;
    snprintf(out, cap, "cam tour started");
    return 1;
  }
  else
  {
    snprintf(out, cap, "cam: stat|host <ip> [port]|user <n> <pw>|proto onvif|isapi|preset <n> <label> [tok]|tour <n..>|sched <HH:MM..>|dwell <s>|park <n>|tz <min>|on|off|goto <n>|run");
    return 1;
  }

  taskENTER_CRITICAL();
  s_cfg = c;
  s_disc = 0U;                                 /* address / account / protocol may have changed */
  taskEXIT_CRITICAL();
  cam_save();
  status(out, cap);
  return 1;
}

int app_cam_cli(char *line)
{
  static char out[300];
  if (!app_cam_cmd(line, "cli", out, sizeof out)) { return 0; }
  printf("%s\n\r", out);
  return 1;
}

void app_cam_init(void)
{
  cam_load();
  xTaskCreate(cam_task, "cam", 1024, NULL, APP_TASK_PRIO_LOW, NULL);
}

#endif /* APP_ENABLE_CAM */
