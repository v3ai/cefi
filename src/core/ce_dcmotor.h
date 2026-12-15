/* ce_dcmotor.h - the DC motor (H-bridge) interface the H-bridge GPIO chip and the dual
 * H-bridge stepper drive (universal C).
 * Translated from rusEFI firmware/controllers/system/dc_motor.h (class DcMotor) at 4185dc5,
 * (C) rusEFI contributors, GPL v3. The class with virtual methods becomes ctx plus
 * function pointers; the ETB's TwoPinDcMotor implementation is not part of this port
 * (ETB is another area), a board or the ETB code provides the ce_dcmotor. */
#ifndef CE_DCMOTOR_H
#define CE_DCMOTOR_H

#include "port.h"

P_BEGIN_DECLS

typedef struct ce_dcmotor {
    void *ctx;
    /* duty +1.0 full power forward, -1.0 full backward; returns 1 if a fault was detected
     * driving the motor, 0 if successful */
    int (*set)(void *ctx, float duty);
    float (*get)(void *ctx);                    /* the current duty setting */
    void (*disable)(void *ctx, const char *msg);
    void (*enable)(void *ctx);
} ce_dcmotor;

P_END_DECLS

#endif /* CE_DCMOTOR_H */
