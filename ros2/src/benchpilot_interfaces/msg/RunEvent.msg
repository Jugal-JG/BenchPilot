# One line of BenchPilot's run log, as it happens. Every number is a simulation number.
builtin_interfaces/Time stamp
string run_id
string event         # e.g. "state_changed", "step_ok", "step_failed", "run_done", "run_failed"
string state         # run state when it happened: IDLE, PREFLIGHT, RUNNING, SAFE_STOP, DONE, FAILED
string step_id
string json          # the whole log line as JSON
