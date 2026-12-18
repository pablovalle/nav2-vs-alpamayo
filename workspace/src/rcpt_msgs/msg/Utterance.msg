# One speaker utterance, cut out by the VAD.
std_msgs/Header header   # stamp = estimated moment the speaker actually stopped (VAD detection time minus the end-of-speech silence window); t0 of end-to-end latency
uint32 sample_rate       # Hz
int16[] samples          # mono PCM16
float32 duration_s
