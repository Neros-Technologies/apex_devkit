/*
 * apex_dev_app.h — APEX activation reference device application
 * (NUCLEO-G071RB / NUCLEO-H533RE).
 *
 * Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
 */
#ifndef APEX_DEV_APP_H
#define APEX_DEV_APP_H

#ifdef __cplusplus
extern "C" {
#endif

void apex_dev_app_init(void);
void apex_dev_app_tick(void);

#ifdef __cplusplus
}
#endif

#endif /* APEX_DEV_APP_H */
