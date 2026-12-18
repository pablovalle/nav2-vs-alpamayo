std_msgs/Header header   # stamp copied from the Utterance so latency can be measured downstream
string text
string language          # ISO 639-1: eu, es, en ("" if unknown)
float32 confidence       # 0..1, 0 if the backend gives none
float32 proc_time_s      # time spent in ASR only
