std_msgs/Header header   # stamp propagated from the Utterance: now - stamp = end-to-end latency
string text
string language
bool append              # true: the next sentence of the reply being spoken (queue it); false: a new reply (cuts the one playing)
