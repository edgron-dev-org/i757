/* SPDX-License-Identifier: LicenseRef-Edgron-Source-Available
 * Copyright (c) 2026 Edgron. See LICENSE at the SDK root. */
/* cam_proto.h — IP-camera protocol core for app_cam: builds the HTTP requests and reads the
 * replies. Pure C, no RTOS, no network stack (the caller moves the bytes), so the same file
 * runs on the PC test bench against a real camera (test/host_cam).
 *
 * Two back ends, selected per camera:
 *   ONVIF  (the standard, Profile S): SOAP over HTTP, WS-Security UsernameToken digest.
 *   ISAPI  (Hikvision's own HTTP API): HTTP Digest authentication. Exists because some
 *          Hikvision firmware exposes only ONE preset through ONVIF (docs/Camera_Control.md). */
#ifndef CAM_PROTO_H
#define CAM_PROTO_H

#include <stdint.h>
#include <stddef.h>

/* ---- ONVIF ---- */
#define CAM_ONVIF_DEVICE_PATH "/onvif/device_service"   /* fixed entry point (ONVIF Core spec) */

/* Request builders: write a complete HTTP request into out, return its length (0 = no room).
 * nonce = 16 fresh bytes per request; utc = current unix time (the camera rejects stale tokens,
 * so both clocks must be roughly right). */
uint16_t cam_onvif_get_capabilities(char *out, uint16_t cap, const char *host, const char *user,
                                    const char *pass, const uint8_t nonce[16], uint32_t utc);
uint16_t cam_onvif_get_profiles(char *out, uint16_t cap, const char *host, const char *media_path,
                                const char *user, const char *pass, const uint8_t nonce[16], uint32_t utc);
uint16_t cam_onvif_goto_preset(char *out, uint16_t cap, const char *host, const char *ptz_path,
                               const char *profile, const char *preset_token, const char *user,
                               const char *pass, const uint8_t nonce[16], uint32_t utc);

/* Reply readers (resp = NUL-terminated reply text, headers included). Return 1 on success. */
int cam_onvif_parse_xaddr(const char *resp, const char *service, char *path, uint16_t cap);  /* service = "PTZ" / "Media" */
int cam_onvif_parse_profile(const char *resp, char *token, uint16_t cap);                    /* first media profile */
int cam_onvif_fault(const char *resp, char *text, uint16_t cap);                             /* 1 = SOAP fault, reason copied */

/* ---- HTTP Digest (RFC 7616, MD5, qop=auth) ---- */
typedef struct {
  char realm[48];
  char nonce[96];
  char opaque[48];
  uint8_t qop_auth;      /* server offered qop="auth" */
} cam_digest_t;

int cam_digest_parse(const char *resp, cam_digest_t *d);            /* from a 401 reply; 1 = found */
/* "Authorization: Digest ...\r\n" header line; returns its length (0 = no room) */
uint16_t cam_digest_header(char *out, uint16_t cap, const cam_digest_t *d, const char *user,
                           const char *pass, const char *method, const char *uri, uint32_t cnonce);

/* ---- ISAPI ---- */
/* PUT .../presets/<n>/goto; auth_line = "" for the first (unauthenticated) attempt, else the
 * line from cam_digest_header. uri_out receives the request URI (needed for the digest). */
uint16_t cam_isapi_goto_preset(char *out, uint16_t cap, const char *host, uint8_t preset,
                               const char *auth_line, char *uri_out, uint16_t uri_cap);

/* ---- HTTP reply basics ---- */
int  cam_http_status(const char *resp);            /* 200, 401, ... ; 0 = not an HTTP reply */
long cam_http_content_length(const char *resp);    /* -1 = header absent */
int  cam_http_header_len(const char *resp);        /* bytes up to and including the blank line; 0 = incomplete */

#endif /* CAM_PROTO_H */
