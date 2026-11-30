/* SPDX-License-Identifier: LicenseRef-Edgron-Source-Available
 * Copyright (c) 2026 Edgron. See LICENSE at the SDK root. */
/* app_cam.h — pan/tilt camera pointing (optional module, APP_ENABLE_CAM in app_cfg.h).
 * Contract: docs/Camera_Control.md. */
#ifndef APP_CAM_H
#define APP_CAM_H

#include <stdint.h>

void app_cam_init(void);                                                        /* load cam.cfg, start the "cam" task */
int  app_cam_cmd(const char *line, const char *src, char *out, uint16_t cap);   /* `cam ...`; 0 = not ours */
int  app_cam_cli(char *line);

#endif /* APP_CAM_H */
