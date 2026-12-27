/* Entry points for the CubeMX-generated main.c. Add to main.c:
 *
 *   USER CODE BEGIN Includes:   #include "app.h"
 *   USER CODE BEGIN 2:          app_init();
 *   USER CODE BEGIN 3 (loop):   app_loop();
 *
 * and nothing else: the timer and UART callbacks live in app.cpp.
 */
#ifndef ARM_APP_H
#define ARM_APP_H

#ifdef __cplusplus
extern "C" {
#endif

void app_init(void);
void app_loop(void);

#ifdef __cplusplus
}
#endif

#endif
