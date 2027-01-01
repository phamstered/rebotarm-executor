#ifndef MOTOR_PARAMETERS_H
#define MOTOR_PARAMETERS_H

#include <stdint.h>

/* Wire values from ReadMotorParameters.srv. Page 0 only admits a scan.
 * The request deliberately has no address, data, control mode or write flag. */
#define MOTOR_PARAMETER_COUNT 24U
enum {
    PARAMETERS_PENDING = 1, PARAMETERS_READY, PARAMETERS_BUSY, PARAMETERS_NOT_DISABLED,
    PARAMETERS_STALE, PARAMETERS_INVALID, PARAMETERS_ABORTED
};
enum { PARAMETER_OK = 1, PARAMETER_TIMEOUT, PARAMETER_TX_ERROR, PARAMETER_NONFINITE };

typedef struct {
    uint64_t snapshot_id, boot_id;
    uint32_t control_epoch, command_sequence;
    uint8_t page;
} MotorParameterQuery;

typedef struct {
    uint32_t duration_ms;
    uint8_t register_ids[MOTOR_PARAMETER_COUNT], results[MOTOR_PARAMETER_COUNT];
    uint32_t raw_values[MOTOR_PARAMETER_COUNT];
} MotorParameterPage;

uint8_t motor_bridge_read_parameters(const MotorParameterQuery *query,
                                     MotorParameterPage *page, uint32_t now_ms);
void motor_bridge_cancel_parameters(void);

#endif
