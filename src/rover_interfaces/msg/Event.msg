# Structured event emitted on /events for mission, safety, and screening logs.
uint8 LEVEL_INFO=0
uint8 LEVEL_WARN=1
uint8 LEVEL_ERROR=2
uint8 LEVEL_CRITICAL=3

builtin_interfaces/Time stamp
string source
uint8 level
string code
string payload_json
