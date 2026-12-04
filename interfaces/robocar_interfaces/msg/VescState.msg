# Telemetry decoded from the VESC COMM_GET_VALUES reply.
std_msgs/Header header

float64 temp_fet          # degC
float64 temp_motor        # degC
float64 current_motor     # A
float64 current_input     # A
float64 duty_cycle        # -1..1
float64 erpm              # electrical RPM
float64 voltage_input     # V
float64 amp_hours         # Ah drawn
float64 amp_hours_charged # Ah regenerated
float64 watt_hours
float64 watt_hours_charged
int32 tachometer          # signed, in motor steps
int32 tachometer_abs
uint8 fault_code          # 0 = none (see VESC mc_fault_code)
