/* SPDX-License-Identifier: LicenseRef-Edgron-Source-Available
 * Copyright (c) 2026 Edgron. See LICENSE at the SDK root. */
/* cam_proto.c — IP-camera protocol core for app_cam (see cam_proto.h). */
#include "app_cfg.h"
#if APP_ENABLE_CAM

#include "cam_proto.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "mbedtls/sha1.h"
#include "mbedtls/md5.h"
#include "mbedtls/base64.h"

/* ---------- small helpers ---------- */
static char lower(char c) { return ((c >= 'A') && (c <= 'Z')) ? (char)(c + 32) : c; }

/* case-insensitive strstr */
static const char *find_ci(const char *hay, const char *needle)
{
  size_t n = strlen(needle);
  for (; *hay != 0; hay++)
  {
    size_t k = 0;
    while ((k < n) && (hay[k] != 0) && (lower(hay[k]) == lower(needle[k]))) { k++; }
    if (k == n) { return hay; }
  }
  return NULL;
}

static void hex32(const uint8_t md[16], char out[33])
{
  static const char h[] = "0123456789abcdef";
  for (int i = 0; i < 16; i++) { out[2 * i] = h[md[i] >> 4]; out[2 * i + 1] = h[md[i] & 15U]; }
  out[32] = 0;
}

static void md5_hex(const char *s, char out[33])
{
  uint8_t md[16];
  (void)mbedtls_md5_ret((const unsigned char *)s, strlen(s), md);
  hex32(md, out);
}

/* unix seconds -> "YYYY-MM-DDThh:mm:ssZ" (civil-from-days, proleptic Gregorian) */
static void iso_utc(uint32_t t, char out[40])
{
  uint32_t sod = t % 86400UL;
  int32_t  z = (int32_t)(t / 86400UL) + 719468;
  int32_t  era = z / 146097;
  uint32_t doe = (uint32_t)(z - era * 146097);
  uint32_t yoe = (doe - doe / 1460U + doe / 36524U - doe / 146096U) / 365U;
  int32_t  y = (int32_t)yoe + era * 400;
  uint32_t doy = doe - (365U * yoe + yoe / 4U - yoe / 100U);
  uint32_t mp = (5U * doy + 2U) / 153U;
  uint32_t d = doy - (153U * mp + 2U) / 5U + 1U;
  uint32_t m = (mp < 10U) ? (mp + 3U) : (mp - 9U);
  if (m <= 2U) { y++; }
  snprintf(out, 40, "%04ld-%02lu-%02luT%02lu:%02lu:%02luZ", (long)y, (unsigned long)m, (unsigned long)d,
           (unsigned long)(sod / 3600UL), (unsigned long)((sod / 60UL) % 60UL), (unsigned long)(sod % 60UL));
}

/* ---------- ONVIF ---------- */
#define NS_WSSE "http://docs.oasis-open.org/wss/2004/01/oasis-200401-wss-wssecurity-secext-1.0.xsd"
#define NS_WSU  "http://docs.oasis-open.org/wss/2004/01/oasis-200401-wss-wssecurity-utility-1.0.xsd"
#define T_DIGEST "http://docs.oasis-open.org/wss/2004/01/oasis-200401-wss-username-token-profile-1.0#PasswordDigest"
#define T_B64    "http://docs.oasis-open.org/wss/2004/01/oasis-200401-wss-soap-message-security-1.0#Base64Binary"

/* One SOAP 1.2 request with a WS-Security UsernameToken:
 * PasswordDigest = Base64( SHA-1( nonce + created + password ) ). */
static uint16_t onvif_request(char *out, uint16_t cap, const char *host, const char *path, const char *body,
                              const char *user, const char *pass, const uint8_t nonce[16], uint32_t utc)
{
  char created[40], nonce64[28], dig64[32];
  uint8_t cat[16 + 20 + 64], sha[20];
  size_t n64 = 0, pl = strlen(pass);
  int xl, hl;

  if (pl > 64U) { return 0; }
  iso_utc(utc, created);
  memcpy(cat, nonce, 16);
  memcpy(cat + 16, created, 20);
  memcpy(cat + 36, pass, pl);
  (void)mbedtls_sha1_ret(cat, 36U + pl, sha);
  if (mbedtls_base64_encode((unsigned char *)dig64, sizeof dig64, &n64, sha, 20) != 0) { return 0; }
  dig64[n64] = 0;
  if (mbedtls_base64_encode((unsigned char *)nonce64, sizeof nonce64, &n64, nonce, 16) != 0) { return 0; }
  nonce64[n64] = 0;

  /* body first (at an offset), so Content-Length is known before the header is written */
  if (cap < 400U) { return 0; }
  char *x = out + 256;
  xl = snprintf(x, (size_t)(cap - 256U),
                "<?xml version=\"1.0\" encoding=\"UTF-8\"?>"
                "<s:Envelope xmlns:s=\"http://www.w3.org/2003/05/soap-envelope\"><s:Header>"
                "<wsse:Security xmlns:wsse=\"" NS_WSSE "\" xmlns:wsu=\"" NS_WSU "\"><wsse:UsernameToken>"
                "<wsse:Username>%s</wsse:Username>"
                "<wsse:Password Type=\"" T_DIGEST "\">%s</wsse:Password>"
                "<wsse:Nonce EncodingType=\"" T_B64 "\">%s</wsse:Nonce>"
                "<wsu:Created>%s</wsu:Created>"
                "</wsse:UsernameToken></wsse:Security></s:Header><s:Body>%s</s:Body></s:Envelope>",
                user, dig64, nonce64, created, body);
  if ((xl <= 0) || (xl >= (int)(cap - 256U))) { return 0; }
  char hdr[256];
  hl = snprintf(hdr, sizeof hdr,
                "POST %s HTTP/1.1\r\nHost: %s\r\nContent-Type: application/soap+xml; charset=utf-8\r\n"
                "Content-Length: %d\r\nConnection: close\r\n\r\n", path, host, xl);
  if ((hl <= 0) || (hl >= (int)sizeof hdr)) { return 0; }
  memcpy(out, hdr, (size_t)hl);
  memmove(out + hl, x, (size_t)xl);
  out[hl + xl] = 0;
  return (uint16_t)(hl + xl);
}

uint16_t cam_onvif_get_capabilities(char *out, uint16_t cap, const char *host, const char *user,
                                    const char *pass, const uint8_t nonce[16], uint32_t utc)
{
  return onvif_request(out, cap, host, CAM_ONVIF_DEVICE_PATH,
                       "<GetCapabilities xmlns=\"http://www.onvif.org/ver10/device/wsdl\"><Category>All</Category></GetCapabilities>",
                       user, pass, nonce, utc);
}

uint16_t cam_onvif_get_profiles(char *out, uint16_t cap, const char *host, const char *media_path,
                                const char *user, const char *pass, const uint8_t nonce[16], uint32_t utc)
{
  return onvif_request(out, cap, host, media_path,
                       "<GetProfiles xmlns=\"http://www.onvif.org/ver10/media/wsdl\"/>", user, pass, nonce, utc);
}

uint16_t cam_onvif_goto_preset(char *out, uint16_t cap, const char *host, const char *ptz_path,
                               const char *profile, const char *preset_token, const char *user,
                               const char *pass, const uint8_t nonce[16], uint32_t utc)
{
  char body[200];
  int n = snprintf(body, sizeof body,
                   "<GotoPreset xmlns=\"http://www.onvif.org/ver20/ptz/wsdl\"><ProfileToken>%s</ProfileToken>"
                   "<PresetToken>%s</PresetToken></GotoPreset>", profile, preset_token);
  if ((n <= 0) || (n >= (int)sizeof body)) { return 0; }
  return onvif_request(out, cap, host, ptz_path, body, user, pass, nonce, utc);
}

/* GetCapabilities reply: ...<tt:PTZ><tt:XAddr>http://host[:port]/onvif/PTZ</tt:XAddr>...
 * Namespace prefixes differ between vendors, so match on the local names only. */
int cam_onvif_parse_xaddr(const char *resp, const char *service, char *path, uint16_t cap)
{
  char tag[16];
  snprintf(tag, sizeof tag, "%s>", service);
  const char *p = resp;
  while ((p = strstr(p, tag)) != NULL)
  {
    /* an opening element named exactly <service>: "<PTZ>" or "<tt:PTZ>", not "</tt:PTZ>" */
    const char *b = p;
    while ((b > resp) && (b[-1] != '<') && (b[-1] != '>')) { b--; }
    int opening = (b > resp) && (b[-1] == '<') && (*b != '/') && ((b == p) || (p[-1] == ':'));
    if (opening)
    {
      const char *x = strstr(p, "XAddr>");
      if (x != NULL)
      {
        x += 6;
        const char *e = strchr(x, '<');
        const char *s = strstr(x, "://");
        if ((e != NULL) && (s != NULL) && (s < e))
        {
          s = strchr(s + 3, '/');
          if ((s != NULL) && (s < e) && ((size_t)(e - s) < cap))
          {
            memcpy(path, s, (size_t)(e - s)); path[e - s] = 0;
            return 1;
          }
        }
      }
    }
    p += strlen(tag);
  }
  return 0;
}

/* GetProfiles reply: <trt:Profiles fixed="true" token="Profile_1">... -> first token */
int cam_onvif_parse_profile(const char *resp, char *token, uint16_t cap)
{
  const char *p = strstr(resp, "Profiles ");
  if (p == NULL) { return 0; }
  const char *gt = strchr(p, '>');
  const char *t = strstr(p, "token=\"");
  if ((t == NULL) || (gt == NULL) || (t > gt)) { return 0; }
  t += 7;
  const char *e = strchr(t, '"');
  if ((e == NULL) || ((size_t)(e - t) >= cap) || (e == t)) { return 0; }
  memcpy(token, t, (size_t)(e - t)); token[e - t] = 0;
  return 1;
}

int cam_onvif_fault(const char *resp, char *text, uint16_t cap)
{
  const char *f = strstr(resp, "Fault>");
  if (f == NULL) { return 0; }
  if ((text != NULL) && (cap > 0U))
  {
    const char *t = strstr(f, "Text");
    text[0] = 0;
    if (t != NULL)
    {
      t = strchr(t, '>');
      if (t != NULL)
      {
        const char *e = strchr(++t, '<');
        size_t n = (e != NULL) ? (size_t)(e - t) : 0U;
        if (n >= cap) { n = (size_t)cap - 1U; }
        memcpy(text, t, n); text[n] = 0;
      }
    }
    if (text[0] == 0) { snprintf(text, cap, "SOAP fault"); }
  }
  return 1;
}

/* ---------- HTTP Digest ---------- */
static int quoted(const char *h, const char *key, char *out, size_t cap)
{
  const char *p = find_ci(h, key);
  if (p == NULL) { return 0; }
  p += strlen(key);
  const char *e = strchr(p, '"');
  if ((e == NULL) || ((size_t)(e - p) >= cap)) { return 0; }
  memcpy(out, p, (size_t)(e - p)); out[e - p] = 0;
  return 1;
}

int cam_digest_parse(const char *resp, cam_digest_t *d)
{
  const char *h = find_ci(resp, "WWW-Authenticate: Digest");
  char qop[32];
  if (h == NULL) { return 0; }
  memset(d, 0, sizeof *d);
  /* confine the search to this header line */
  char line[320];
  const char *eol = strstr(h, "\r\n");
  size_t n = (eol != NULL) ? (size_t)(eol - h) : strlen(h);
  if (n >= sizeof line) { n = sizeof line - 1U; }
  memcpy(line, h, n); line[n] = 0;
  if (!quoted(line, "realm=\"", d->realm, sizeof d->realm)) { return 0; }
  if (!quoted(line, "nonce=\"", d->nonce, sizeof d->nonce)) { return 0; }
  (void)quoted(line, "opaque=\"", d->opaque, sizeof d->opaque);
  if (quoted(line, "qop=\"", qop, sizeof qop) && (find_ci(qop, "auth") != NULL)) { d->qop_auth = 1U; }
  return 1;
}

uint16_t cam_digest_header(char *out, uint16_t cap, const cam_digest_t *d, const char *user,
                           const char *pass, const char *method, const char *uri, uint32_t cnonce)
{
  char a[224], ha1[33], ha2[33], rsp[33], cn[9];
  int n;
  n = snprintf(a, sizeof a, "%s:%s:%s", user, d->realm, pass);
  if ((n <= 0) || (n >= (int)sizeof a)) { return 0; }
  md5_hex(a, ha1);
  n = snprintf(a, sizeof a, "%s:%s", method, uri);
  if ((n <= 0) || (n >= (int)sizeof a)) { return 0; }
  md5_hex(a, ha2);
  snprintf(cn, sizeof cn, "%08lx", (unsigned long)cnonce);
  if (d->qop_auth) { n = snprintf(a, sizeof a, "%s:%s:00000001:%s:auth:%s", ha1, d->nonce, cn, ha2); }
  else             { n = snprintf(a, sizeof a, "%s:%s:%s", ha1, d->nonce, ha2); }
  if ((n <= 0) || (n >= (int)sizeof a)) { return 0; }
  md5_hex(a, rsp);
  n = snprintf(out, cap, "Authorization: Digest username=\"%s\", realm=\"%s\", nonce=\"%s\", uri=\"%s\", response=\"%s\"",
               user, d->realm, d->nonce, uri, rsp);
  if ((n <= 0) || (n >= (int)cap)) { return 0; }
  if (d->qop_auth)
  {
    int m = snprintf(out + n, (size_t)(cap - n), ", qop=auth, nc=00000001, cnonce=\"%s\"", cn);
    if ((m <= 0) || (m >= (int)(cap - n))) { return 0; }
    n += m;
  }
  if (d->opaque[0] != 0)
  {
    int m = snprintf(out + n, (size_t)(cap - n), ", opaque=\"%s\"", d->opaque);
    if ((m <= 0) || (m >= (int)(cap - n))) { return 0; }
    n += m;
  }
  if ((n + 3) > (int)cap) { return 0; }
  out[n++] = '\r'; out[n++] = '\n'; out[n] = 0;
  return (uint16_t)n;
}

/* ---------- ISAPI ---------- */
uint16_t cam_isapi_goto_preset(char *out, uint16_t cap, const char *host, uint8_t preset,
                               const char *auth_line, char *uri_out, uint16_t uri_cap)
{
  char uri[64];
  int n;
  snprintf(uri, sizeof uri, "/ISAPI/PTZCtrl/channels/1/presets/%u/goto", (unsigned)preset);
  if ((uri_out != NULL) && (uri_cap > 0U)) { snprintf(uri_out, uri_cap, "%s", uri); }
  n = snprintf(out, cap, "PUT %s HTTP/1.1\r\nHost: %s\r\n%sContent-Length: 0\r\nConnection: close\r\n\r\n",
               uri, host, (auth_line != NULL) ? auth_line : "");
  return ((n > 0) && (n < (int)cap)) ? (uint16_t)n : 0U;
}

/* ---------- HTTP reply basics ---------- */
int cam_http_status(const char *resp)
{
  if (strncmp(resp, "HTTP/1.", 7) != 0) { return 0; }
  const char *sp = strchr(resp, ' ');
  return (sp != NULL) ? atoi(sp + 1) : 0;
}

long cam_http_content_length(const char *resp)
{
  const char *h = find_ci(resp, "Content-Length:");
  const char *end = strstr(resp, "\r\n\r\n");
  if ((h == NULL) || ((end != NULL) && (h > end))) { return -1; }
  return atol(h + 15);
}

int cam_http_header_len(const char *resp)
{
  const char *end = strstr(resp, "\r\n\r\n");
  return (end != NULL) ? (int)(end - resp) + 4 : 0;
}

#endif /* APP_ENABLE_CAM */
