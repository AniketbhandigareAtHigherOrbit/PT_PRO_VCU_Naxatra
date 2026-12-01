#include "controller_can_rx.h"
#include "vehicle_config.h"
#include "naxatra_can.h"

/* ========================================================= */
#define CTRL_MSG1_BASE_ID      (0x0CF11E00UL)
#define CTRL_MSG2_BASE_ID      (0x0CF11F00UL)

#define CTRL_ID_LEFT           (4U)
#define CTRL_ID_RIGHT          (6U)
#define CTRL_ID_ROTOR          (5U)

#ifndef VC_CONTROLLER_MSG1_TIMEOUT_MS
#define VC_CONTROLLER_MSG1_TIMEOUT_MS   (300U)
#endif

#ifndef VC_CONTROLLER_MSG2_TIMEOUT_MS
#define VC_CONTROLLER_MSG2_TIMEOUT_MS   (600U)
#endif

/* Independent telemetry freshness; status3 cycle time is not in the DBC. */
#ifndef VC_NAXATRA_STATUS3_TIMEOUT_MS
#define VC_NAXATRA_STATUS3_TIMEOUT_MS (1000U)
#endif

#define NAXATRA_TELEMETRY_COUNT (3U)
#define CTRL_RX_SNAPSHOT_RETRIES         (4U)
#define CTRL_AGE_SATURATION_MS           (60000U)

/*
 * Sequence-lock guards:
 * even = stable, odd = writer updating.
 * The separate update sequence is used by the drive FSM to detect a genuinely
 * new feedback frame instead of counting the same feedback every 20 ms.
 */
static volatile uint8_t  s_msg1_guard[CTRL_COUNT];
static volatile uint8_t  s_msg2_guard[CTRL_COUNT];
static volatile uint8_t  s_msg1_update_sequence[CTRL_COUNT];
static volatile uint8_t  s_msg2_update_sequence[CTRL_COUNT];
static volatile uint16_t s_msg1_age_ms[CTRL_COUNT];
static volatile uint16_t s_msg2_age_ms[CTRL_COUNT];
static volatile uint8_t  s_msg1_received[CTRL_COUNT];
static volatile uint8_t  s_msg2_received[CTRL_COUNT];

/* Raw rotor feedback mirror for IoT: independent of operational state. */
typedef struct
{
    uint8_t data[8];
    uint8_t guard;
    uint8_t received;
    uint16_t age_ms;
} NaxatraTelemetryFrame_t;

static volatile NaxatraTelemetryFrame_t
    s_naxatra_telemetry[NAXATRA_TELEMETRY_COUNT];

/* ========================================================= */
static uint16_t Saturating_Add_ms(uint16_t value, uint16_t increment)
{
    uint32_t next_value;

    next_value = (uint32_t)value + (uint32_t)increment;

    if (next_value >= (uint32_t)CTRL_AGE_SATURATION_MS)
    {
        return CTRL_AGE_SATURATION_MS;
    }

    return (uint16_t)next_value;
}

static uint8_t Naxatra_TelemetryIndex(uint32_t can_id)
{
    switch (can_id)
    {
        case NAXATRA_STATUS1_ID: return 0U;
        case NAXATRA_STATUS2_ID: return 1U;
        case NAXATRA_STATUS3_ID: return 2U;
        default: return NAXATRA_TELEMETRY_COUNT;
    }
}

static void Naxatra_CacheTelemetry(uint32_t can_id, const uint8_t *data)
{
    uint8_t index;
    uint8_t i;
    volatile NaxatraTelemetryFrame_t *frame;

    index = Naxatra_TelemetryIndex(can_id);
    if (index >= NAXATRA_TELEMETRY_COUNT) { return; }
    frame = &s_naxatra_telemetry[index];
    frame->guard++;
    for (i = 0U; i < 8U; i++) { frame->data[i] = data[i]; }
    frame->age_ms = 0U;
    frame->received = 1U;
    frame->guard++;
}

static void Naxatra_AgeTelemetry(uint16_t task_period_ms)
{
    uint8_t i;
    uint8_t guard;
    uint16_t age;
    volatile NaxatraTelemetryFrame_t *frame;

    for (i = 0U; i < NAXATRA_TELEMETRY_COUNT; i++)
    {
        frame = &s_naxatra_telemetry[i];
        guard = frame->guard;
        if ((guard & 1U) != 0U) { continue; }
        age = Saturating_Add_ms(frame->age_ms, task_period_ms);
        frame->age_ms = age;
        /* If the RX ISR reset age during this update, retain its reset. */
        if (frame->guard != guard) { frame->age_ms = 0U; }
    }
}

uint8_t Controller_CAN_GetNaxatraFrame(uint32_t can_id, uint8_t *data)
{
    uint8_t index;
    uint8_t i;
    uint8_t attempt;
    uint8_t guard;
    uint8_t received;
    uint16_t age;
    uint16_t timeout;
    const volatile NaxatraTelemetryFrame_t *frame;

    index = Naxatra_TelemetryIndex(can_id);
    if ((data == 0) || (index >= NAXATRA_TELEMETRY_COUNT)) { return 0U; }
    if (index == 0U) { timeout = VC_CONTROLLER_MSG1_TIMEOUT_MS; }
    else if (index == 1U) { timeout = VC_CONTROLLER_MSG2_TIMEOUT_MS; }
    else { timeout = VC_NAXATRA_STATUS3_TIMEOUT_MS; }
    frame = &s_naxatra_telemetry[index];

    for (attempt = 0U; attempt < CTRL_RX_SNAPSHOT_RETRIES; attempt++)
    {
        guard = frame->guard;
        if ((guard & 1U) != 0U) { continue; }
        received = frame->received;
        age = frame->age_ms;
        for (i = 0U; i < 8U; i++) { data[i] = frame->data[i]; }
        if (frame->guard == guard)
        {
            return (uint8_t)((received != 0U) && (age <= timeout));
        }
    }
    return 0U;
}

static uint8_t Get_ControllerIndex(uint32_t can_id)
{
    uint8_t dev_id;

    dev_id = (uint8_t)(can_id & 0xFFU);

    switch (dev_id)
    {
        case CTRL_ID_LEFT:
            return (uint8_t)CTRL_WHEEL_LEFT;

        case CTRL_ID_RIGHT:
            return (uint8_t)CTRL_WHEEL_RIGHT;

        case CTRL_ID_ROTOR:
            return (uint8_t)CTRL_ROTOR;

        default:
            return (uint8_t)CTRL_COUNT;
    }
}

static void Update_ControllerAlive(uint8_t ctrl_index)
{
    /*
     * MSG1 contains speed and is the essential motion-feedback frame.
     * MSG2 freshness is checked separately by direction acknowledgement.
     */
    if ((s_msg1_received[ctrl_index] != 0U) &&
        (s_msg1_age_ms[ctrl_index] <= VC_CONTROLLER_MSG1_TIMEOUT_MS))
    {
        VS_Controller[ctrl_index].alive = 1U;
    }
    else
    {
        VS_Controller[ctrl_index].alive = 0U;
    }
}

static uint16_t Read_BE16(const uint8_t *data)
{
    return (uint16_t)(
        ((uint16_t)data[0] << 8U) |
        (uint16_t)data[1]);
}

static int16_t Read_BE16_Signed(const uint8_t *data)
{
    uint16_t raw;

    raw = Read_BE16(data);

    if (raw >= 0x8000U)
    {
        return (int16_t)((int32_t)raw - 65536L);
    }

    return (int16_t)raw;
}

/* ========================================================= */
void Controller_CAN_RxCallback(uint8_t CanNum_u8,
                               uint8_t Channel_u8,
                               uint8_t *DataBuff_pu8,
                               uint8_t Dlc_u8,
                               uint8_t CanMode_u8,
                               uint8_t Ide_u8,
                               uint32_t CanId_u32)
{
    uint8_t  ctrl_index;
    volatile ControllerState_t *state;
    uint32_t msg_base;
    uint16_t speed_rpm;
    uint16_t current_raw;
    uint16_t voltage_raw;
    uint16_t error_code;

    (void)CanNum_u8;
    (void)CanMode_u8;
    (void)Ide_u8;

    /*
     * Reject malformed and short frames before touching state.
     * Do not reject only from Ide_u8: on this PAL integration the callback is
     * reached through a casted filter callback and some SDK revisions do not
     * forward the IDE flag consistently. The 29-bit CAN-ID base check below is
     * the authoritative validation.
     */
    if ((DataBuff_pu8 == 0) || (Dlc_u8 < 8U))
    {
        return;
    }

    /* Naxatra feedback is standard-ID traffic on CAN1 for the rotor only.
     * Wheel feedback below remains on the legacy extended-ID protocol. */
    if ((Channel_u8 == NAXATRA_ROTOR_CHANNEL) &&
        
        ((CanId_u32 == NAXATRA_STATUS1_ID) ||
         (CanId_u32 == NAXATRA_STATUS2_ID) || (CanId_u32 == NAXATRA_STATUS3_ID) ))
    {
        ctrl_index = (uint8_t)CTRL_ROTOR;
        state = &VS_Controller[ctrl_index];
        if (CanId_u32 == NAXATRA_STATUS1_ID)
        {
            s_msg1_guard[ctrl_index]++;
            state->speed_rpm =
                (uint16_t)(((uint16_t)DataBuff_pu8[0] << 8U) |
                           DataBuff_pu8[1]);
            state->gear_status = DataBuff_pu8[2];
            state->status_feedback_1 = DataBuff_pu8[3];
            state->status_feedback_2 = DataBuff_pu8[4];
            state->status_feedback_3 = DataBuff_pu8[5];
            state->power_mode = DataBuff_pu8[6];
            state->handle_opening = DataBuff_pu8[7];

            /* Byte 2: Gear and reverse status */
            state->ReverseSt =
                (DataBuff_pu8[2] >> 4U) & 0x01U;
            state->GearSt =
                (DataBuff_pu8[2] >> 5U) & 0x07U;
            /* Byte 3: Controller operating status */
            state->SlideSlopeSt =
                (DataBuff_pu8[3] >> 0U) & 0x01U;
            state->LimitPowerSt =
                (DataBuff_pu8[3] >> 1U) & 0x01U;
            state->LockMotor =
                (DataBuff_pu8[3] >> 2U) & 0x01U;
            state->CruiseSt =
                (DataBuff_pu8[3] >> 3U) & 0x01U;
            state->ReverseSt1 =
                (DataBuff_pu8[3] >> 4U) & 0x01U;
            state->BrakeSt =
                (DataBuff_pu8[3] >> 5U) & 0x01U;
            state->SideSt =
                (DataBuff_pu8[3] >> 6U) & 0x01U;
            state->ReadySt =
                (DataBuff_pu8[3] >> 7U) & 0x01U;
            /* Byte 4: Controller fault flags */

            state->LostPhaseFault =
                (DataBuff_pu8[4] >> 0U) & 0x01U;
            state->SpdSensorFault =
                (DataBuff_pu8[4] >> 1U) & 0x01U;
            state->ApsFault =
                (DataBuff_pu8[4] >> 2U) & 0x01U;
            state->UnderVoltFault =
                (DataBuff_pu8[4] >> 3U) & 0x01U;
            state->OverVoltFault =
                (DataBuff_pu8[4] >> 4U) & 0x01U;
            state->McuOverTempFault =
                (DataBuff_pu8[4] >> 5U) & 0x01U;
            state->McuOverCurFault =
                (DataBuff_pu8[4] >> 6U) & 0x01U;
            state->MosFault =
                (DataBuff_pu8[4] >> 7U) & 0x01U;


            /* Byte 5: Additional status and faults */

            state->CANRevLost =
                (DataBuff_pu8[5] >> 0U) & 0x01U;
            state->RegSt =
                (DataBuff_pu8[5] >> 1U) & 0x01U;
            state->LimitSpdSt =
                (DataBuff_pu8[5] >> 2U) & 0x01U;
            state->AuxiliarySt =
                (DataBuff_pu8[5] >> 3U) & 0x01U;
            state->ApsInitFault =
                (DataBuff_pu8[5] >> 4U) & 0x01U;
            state->SelfCheckFault =
                (DataBuff_pu8[5] >> 5U) & 0x01U;
            state->MotorOverTempFault =
                (DataBuff_pu8[5] >> 6U) & 0x01U;
            state->BlockWarn =
                (DataBuff_pu8[5] >> 7U) & 0x01U;

            state->error_code =
                (uint16_t)((DataBuff_pu8[4] & 0xFEU) |
                    ((uint16_t)(DataBuff_pu8[5] & 0xF0U) << 8U));
            if (state->speed_rpm == 0U)
            {
                state->feedback_dir = DIR_STOP;
            }
            else if ((DataBuff_pu8[3] & 0x10U) != 0U)
            {
                state->feedback_dir = DIR_REVERSE;
            }
            else
            {
                state->feedback_dir = DIR_FORWARD;
            }
            state->switch_status = DataBuff_pu8[3];
            s_msg1_age_ms[ctrl_index] = 0U;
            s_msg1_received[ctrl_index] = 1U;
            s_msg1_update_sequence[ctrl_index]++;
            s_msg1_guard[ctrl_index]++;
            Update_ControllerAlive(ctrl_index);
        }
        else if (CanId_u32 == NAXATRA_STATUS2_ID)
        {
            s_msg2_guard[ctrl_index]++;
            state->controller_temp_C =
                (int16_t)DataBuff_pu8[0] - 40;
            state->motor_temp_C =
                (int16_t)DataBuff_pu8[1] - 40;
            current_raw = (uint16_t)(((uint16_t)DataBuff_pu8[2] << 8U) |
                                     DataBuff_pu8[3]);
            state->bus_current_dA =
                (int32_t)current_raw - 10000L;
            voltage_raw = (uint16_t)(((uint16_t)DataBuff_pu8[4] << 8U) |
                                     DataBuff_pu8[5]);
            state->battery_voltage_dV =
                (voltage_raw <= 6553U) ?
                (uint16_t)(voltage_raw * 10U) : 65535U;
            current_raw = (uint16_t)(((uint16_t)DataBuff_pu8[6] << 8U) |
                                     DataBuff_pu8[7]);
            state->bus_voltage_V = voltage_raw;
            state->phase_current_RMS_A = current_raw;
            /* Preserve full RMS value above; clamp legacy signed field. */
            state->motor_current_A =
                (current_raw <= 32767U) ? (int16_t)current_raw : 32767;
            s_msg2_age_ms[ctrl_index] = 0U;
            s_msg2_received[ctrl_index] = 1U;
            s_msg2_update_sequence[ctrl_index]++;
            s_msg2_guard[ctrl_index]++;
        }
        else if (CanId_u32 == NAXATRA_STATUS3_ID)
        {
            /* Bytes 0-1: Signed Iq current in A */

            state->Iq_Amp =
                Read_BE16_Signed(&DataBuff_pu8[0]);

            /* Bytes 2-3: Signed Id current in A */

            state->Id_Amp =
                Read_BE16_Signed(&DataBuff_pu8[2]);

            state->dq_age_ms = 0U;
            state->dq_received = 1U;
        }
        /* Mirror only accepted Naxatra frames, never legacy feedback. */
        Naxatra_CacheTelemetry(CanId_u32, DataBuff_pu8);
        return;
    }

    msg_base = (CanId_u32 & 0xFFFFFF00UL);

    if ((msg_base != CTRL_MSG1_BASE_ID) &&
        (msg_base != CTRL_MSG2_BASE_ID))
    {
        return;
    }

    ctrl_index = Get_ControllerIndex(CanId_u32);

    if (ctrl_index >= (uint8_t)CTRL_COUNT)
    {
        return;
    }

    state = &VS_Controller[ctrl_index];

    /* =====================================================
     * MESSAGE 1: 0x0CF11E00 + DeviceID
     * ===================================================== */
    if (msg_base == CTRL_MSG1_BASE_ID)
    {
        speed_rpm =
            (uint16_t)(((uint16_t)DataBuff_pu8[1] << 8U) |
                       (uint16_t)DataBuff_pu8[0]);

        current_raw =
            (uint16_t)(((uint16_t)DataBuff_pu8[3] << 8U) |
                       (uint16_t)DataBuff_pu8[2]);

        voltage_raw =
            (uint16_t)(((uint16_t)DataBuff_pu8[5] << 8U) |
                       (uint16_t)DataBuff_pu8[4]);

        error_code =
            (uint16_t)(((uint16_t)DataBuff_pu8[7] << 8U) |
                       (uint16_t)DataBuff_pu8[6]);

        /* Begin sequence-locked update. */
        s_msg1_guard[ctrl_index]++;

        state->speed_rpm = speed_rpm;
        state->motor_current_A =
            (int16_t)(current_raw / 10U);
        state->battery_voltage_dV = voltage_raw;
        state->error_code = error_code;

        s_msg1_age_ms[ctrl_index] = 0U;
        s_msg1_received[ctrl_index] = 1U;
        s_msg1_update_sequence[ctrl_index]++;

        s_msg1_guard[ctrl_index]++;

        Update_ControllerAlive(ctrl_index);
    }
    /* =====================================================
     * MESSAGE 2: 0x0CF11F00 + DeviceID
     * ===================================================== */
    else
    {
        uint8_t controller_temp;
        uint8_t motor_temp;

        /* Clamp below-offset raw values instead of allowing uint8 underflow. */
        controller_temp =
            (DataBuff_pu8[2] >= 40U) ?
            (uint8_t)(DataBuff_pu8[2] - 40U) : 0U;

        motor_temp =
            (DataBuff_pu8[3] >= 30U) ?
            (uint8_t)(DataBuff_pu8[3] - 30U) : 0U;

        /* Begin sequence-locked update. */
        s_msg2_guard[ctrl_index]++;

        state->controller_temp_C =
            controller_temp;
        state->motor_temp_C =
            motor_temp;

        state->feedback_dir =
            (uint8_t)(DataBuff_pu8[4] & 0x03U);

        state->command_dir =
            (uint8_t)((DataBuff_pu8[4] >> 2U) & 0x03U);

        state->switch_status = DataBuff_pu8[5];

        s_msg2_age_ms[ctrl_index] = 0U;
        s_msg2_received[ctrl_index] = 1U;
        s_msg2_update_sequence[ctrl_index]++;

        s_msg2_guard[ctrl_index]++;
    }
}

/* ========================================================= */
void Controller_CAN_TimeoutTask(uint16_t task_period_ms)
{
    uint8_t index;
    volatile ControllerState_t *state;

    Naxatra_AgeTelemetry(task_period_ms);
    for (index = 0U; index < (uint8_t)CTRL_COUNT; index++)
    {
        /*
         * Age counters intentionally remain outside the data sequence lock.
         * The CAN ISR is the only writer of guarded feedback payloads. A race
         * on age can change freshness by at most one task period, whereas
         * allowing two writers on the sequence guard could corrupt the lock.
         */
        s_msg1_age_ms[index] =
            Saturating_Add_ms(s_msg1_age_ms[index], task_period_ms);

        s_msg2_age_ms[index] =
            Saturating_Add_ms(s_msg2_age_ms[index], task_period_ms);

        state = &VS_Controller[index];
        state->dq_age_ms =
            Saturating_Add_ms(state->dq_age_ms, task_period_ms);
        Update_ControllerAlive(index);
    }
}

/* ========================================================= */
uint8_t Controller_CAN_GetSnapshot(ControllerIndex_t index,
                                   ControllerFeedbackSnapshot_t *snapshot)
{
    uint8_t msg1_guard_before;
    uint8_t msg1_guard_after;
    uint8_t msg2_guard_before;
    uint8_t msg2_guard_after;
    uint8_t attempt;
    const volatile ControllerState_t *state;

    if ((snapshot == 0) || ((uint8_t)index >= (uint8_t)CTRL_COUNT))
    {
        return 0U;
    }

    state = &VS_Controller[index];

    for (attempt = 0U; attempt < CTRL_RX_SNAPSHOT_RETRIES; attempt++)
    {
        /* Naxatra and legacy protocols assign fields to different frames.
         * Check both guards around all payload and metadata reads. */
        msg1_guard_before = s_msg1_guard[index];
        msg2_guard_before = s_msg2_guard[index];

        if (((msg1_guard_before & 0x01U) != 0U) ||
            ((msg2_guard_before & 0x01U) != 0U))
        {
            continue;
        }

        snapshot->speed_rpm = state->speed_rpm;
        snapshot->motor_current_A = state->motor_current_A;
        snapshot->battery_voltage_dV = state->battery_voltage_dV;
        snapshot->error_code = state->error_code;
        snapshot->controller_temp_C = state->controller_temp_C;
        snapshot->motor_temp_C = state->motor_temp_C;
        snapshot->bus_current_dA = state->bus_current_dA;
        snapshot->phase_current_RMS_A = state->phase_current_RMS_A;
        snapshot->feedback_dir = state->feedback_dir;
        snapshot->command_dir = state->command_dir;
        snapshot->switch_status = state->switch_status;

        snapshot->msg1_received = s_msg1_received[index];
        snapshot->msg1_sequence = s_msg1_update_sequence[index];
        snapshot->msg1_age_ms = s_msg1_age_ms[index];
        snapshot->msg2_received = s_msg2_received[index];
        snapshot->msg2_sequence = s_msg2_update_sequence[index];
        snapshot->msg2_age_ms = s_msg2_age_ms[index];

        msg1_guard_after = s_msg1_guard[index];
        msg2_guard_after = s_msg2_guard[index];

        if ((msg1_guard_before == msg1_guard_after) &&
            (msg2_guard_before == msg2_guard_after) &&
            ((msg1_guard_after & 0x01U) == 0U) &&
            ((msg2_guard_after & 0x01U) == 0U))
        {
            return 1U;
        }
    }

    return 0U;
}
