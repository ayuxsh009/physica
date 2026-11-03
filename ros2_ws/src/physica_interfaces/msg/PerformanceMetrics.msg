std_msgs/Header header
string node_name
float64 command_latency_ms_mean
float64 command_latency_ms_p99
float64 message_throughput_hz
float64 control_loop_frequency_hz
float64 control_loop_jitter_ms        # mean |period - nominal| over the window
float64 control_loop_jitter_p99_ms
float64 control_loop_jitter_max_ms
uint64 control_loop_overruns          # cumulative iterations that missed their deadline
float64 control_loop_exec_time_ms
uint64 dropped_messages
float32 cpu_percent
float32 memory_mb
uint32 window_samples
