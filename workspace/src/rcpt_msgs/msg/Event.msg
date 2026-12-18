# One event on telemetry/event: whatever is worth keeping that has no topic of its own (dropped phrases, language
# decisions, waits, cancels, localisation, LIO resets, per-process resources). rcpt_telemetry writes each to
# events.jsonl; the run bags record the topic. New kinds need no new message type: the details are JSON.
std_msgs/Header header   # stamp: when it happened
string source            # the emitting node (asr, people_tracker, nav2_escort, ...)
string kind              # what happened (dropped, language, wait, cancel, lost, halt, lio_reset, resources, ...)
string payload           # a JSON object with the details ('{}' if none)
