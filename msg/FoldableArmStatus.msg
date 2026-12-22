uint64 timestamp                         # time since system start (microseconds)
uint64 source_timestamp                  # timestamp of the source PWM sample
uint32 sequence                          # status publication sequence counter

uint8 deployed_mask                      # bit 0 FL, bit 1 FR, bit 2 RL, bit 3 RR
uint8 valid_mask                         # bit set when the corresponding arm state is valid
uint8 input_state                        # INPUT_STATE_* value

uint8 ARM_FL = 1
uint8 ARM_FR = 2
uint8 ARM_RL = 4
uint8 ARM_RR = 8
uint8 ALL_ARMS = 15

uint8 INPUT_STATE_DISABLED = 0
uint8 INPUT_STATE_NO_DATA = 1
uint8 INPUT_STATE_STALE = 2
uint8 INPUT_STATE_INVALID = 3
uint8 INPUT_STATE_VALID = 4
