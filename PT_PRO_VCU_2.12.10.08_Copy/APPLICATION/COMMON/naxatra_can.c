#include "naxatra_can.h"
#include "vehicle_config.h"
#include "pal_can_if.h"

/* Vendor-recommended running-frame ramp values: 0x14 = 2 seconds.
 * Retain the existing header values for the legacy park/stop frame. */
#define NAXATRA_RUN_ACCEL_TIME_DS (0x14U)
#define NAXATRA_RUN_DECEL_TIME_DS (0x14U)

void Naxatra_CAN_BuildCommand(uint8_t *data, uint16_t rpm,
                             uint8_t enable, uint8_t direction, uint8_t brake)
{
    uint8_t i;
    if (data == 0) { return; }
    for (i = 0U; i < 8U; i++) { data[i] = 0U; }
    data[2] = 0x01U; /* Soft response, speed mode; cruise/regen off. */
    if ((enable == 0U) || (brake != 0U) ||
        ((direction != DIR_FORWARD) && (direction != DIR_REVERSE)))
    {
        /* Preserve the existing park/brake frame and zero RPM. */
        data[1] = 0x0CU;
        data[5] = NAXATRA_ACCEL_TIME_DS;
        data[6] = NAXATRA_DECEL_TIME_DS;
        return;
    }
    /* Gear 1: forward = CCW (0x20), reverse = CW (0x30). */
    data[1] = 0x20U;
    if (direction == DIR_REVERSE) { data[1] |= 0x10U; }
    data[5] = NAXATRA_RUN_ACCEL_TIME_DS;
    data[6] = NAXATRA_RUN_DECEL_TIME_DS;
    data[3] = (uint8_t)(rpm >> 8U);
    data[4] = (uint8_t)(rpm & 0xFFU);
}

/* Called directly once per 20 ms drive iteration; no buffered command. */
void Naxatra_CAN_SendCommand(ControllerIndex_t index, uint16_t rpm,
                            uint8_t enable, uint8_t direction, uint8_t brake)
{
    static uint16_t startup_ms = 0U;
    uint8_t data[8];
    uint8_t stop;

    if (index != CTRL_ROTOR) { return; }
    stop = (uint8_t)((VS_KillSwitch == 0U) || (enable == 0U) ||
                    (brake != 0U) ||
                    ((direction != DIR_FORWARD) && (direction != DIR_REVERSE)));
    if (stop != 0U) { startup_ms = 0U; }
    if (rpm > VC_ROTOR_MAX_RPM) { rpm = VC_ROTOR_MAX_RPM; }

    if (stop != 0U)
    {
        Naxatra_CAN_BuildCommand(data, 0U, 0U, direction, brake);
    }
    else if (startup_ms < NAXATRA_STARTUP_ZERO_MS)
    {
        /* Exact unpark frame, independent of requested run direction:
         * 00 20 01 00 00 14 14 00 */
        Naxatra_CAN_BuildCommand(data, 0U, enable, DIR_FORWARD, 0U);
    }
    else
    {
        Naxatra_CAN_BuildCommand(data, rpm, enable, direction, brake);
    }
    CanMsgTransmit(NAXATRA_ROTOR_CHANNEL, data, 8U, 0U, 0U,
                   NAXATRA_COMMAND_ID);

    if ((stop == 0U) && (startup_ms < NAXATRA_STARTUP_ZERO_MS))
    {
        startup_ms += NAXATRA_TX_PERIOD_MS;
    }
}
